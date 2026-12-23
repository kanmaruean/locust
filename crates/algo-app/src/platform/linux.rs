//! Linux: GTK 3 and WebKitGTK, with a menu bar in each window. The app ends with its last window.

use std::cell::RefCell;
use std::ffi::{c_int, c_uint, c_void};
use std::fs;
use std::path::{Path, PathBuf};

use algo_app::icon::{LEAP, LEAP_SMALL};
use gtk::gdk::{self, ModifierType};
use gtk::gdk_pixbuf::{Colorspace, Pixbuf};
use gtk::prelude::*;
use gtk::{gio, glib};
use muda::accelerator::Accelerator;
use muda::{IsMenuItem, Menu, PredefinedMenuItem, Submenu};
use tao::event_loop::{EventLoop, EventLoopBuilder, EventLoopProxy};
use tao::platform::unix::WindowExtUnix;
use tao::window::{Window, WindowBuilder};
use wry::{WebView, WebViewBuilder, WebViewBuilderExtUnix};

use crate::app::{AppEvent, item};

pub const STAYS_OPEN: bool = false;
/// The menus would take Ctrl+Z, Ctrl+W and Ctrl+R from the shell in the terminal.
pub const PAGE_SHORTCUTS: bool = true;

/// Name of the `.desktop` file and of the icon: the desktop finds both by the windows' class.
const NAME: &str = "locust-app";

thread_local! {
    /// The shortcuts of the menu items, by title: `attach_menu` writes them in the menus.
    static SHORTCUTS: RefCell<Vec<(String, u32, ModifierType)>> = const { RefCell::new(Vec::new()) };
    /// Our request to hold up logging out, while there is one.
    static HOLD: RefCell<Option<u32>> = const { RefCell::new(None) };
}

pub fn event_loop() -> EventLoop<AppEvent> {
    glib::set_prgname(Some(NAME));
    glib::set_application_name("Locust");
    if gtk::init().is_err() {
        eprintln!(
            "Locust found no screen to open its window on. `locust preview GRAPH.json` serves the same page to a browser."
        );
        std::process::exit(1);
    }
    let event_loop = EventLoopBuilder::with_user_event().build();
    // The dialogs have a thread of their own that waits to run GTK's events. It would get to
    // when the event loop ends, while this thread still tidies up. Holding on to the events until
    // the process ends keeps GTK in this thread.
    if let Ok(hold) = glib::MainContext::default().acquire() {
        std::mem::forget(hold);
    }
    // For every window, dialogs too. Each size is whole pixels of the drawing. About shows the
    // first one.
    let icons = [128, 256, 64, 32, 16].map(icon);
    gtk::Window::set_default_icon_list(&icons);
    event_loop
}

fn icon(size: usize) -> Pixbuf {
    let sprite = if size < 32 { &LEAP_SMALL } else { &LEAP };
    let pixels = glib::Bytes::from_owned(sprite.render(size));
    let side = size as i32;
    Pixbuf::from_bytes(&pixels, Colorspace::Rgb, true, 8, side, side, side * 4)
}

/// Ctrl+C in the terminal the app was started from, and the signals that end programs when the
/// user logs out, quit as the menu does: with a question about unsaved edits, and without leaving
/// session files behind.
pub fn ask_before_quitting(proxy: EventLoopProxy<AppEvent>) {
    const HANGUP: c_int = 1;
    const INTERRUPT: c_int = 2;
    const TERMINATE: c_int = 15;
    // GLib's, which the Rust bindings leave out. It calls back from the event loop, where the
    // handler of a signal could do next to nothing.
    unsafe extern "C" {
        fn g_unix_signal_add(
            signal: c_int,
            then: glib::ffi::GSourceFunc,
            data: *mut c_void,
        ) -> c_uint;
    }
    unsafe extern "C" fn quit(proxy: *mut c_void) -> glib::ffi::gboolean {
        // SAFETY: it is the proxy below, which is never freed.
        let proxy = unsafe { &*proxy.cast::<EventLoopProxy<AppEvent>>() };
        let _ = proxy.send_event(AppEvent::Quit);
        glib::ffi::GTRUE
    }
    let proxy = Box::into_raw(Box::new(proxy));
    for signal in [HANGUP, INTERRUPT, TERMINATE] {
        // SAFETY: GLib takes these three signals, and calls `quit` with the proxy in this thread.
        unsafe { g_unix_signal_add(signal, Some(quit), proxy.cast()) };
    }
}

/// Hold up logging out while there are unsaved edits, on desktops that can (GNOME and Xfce). They
/// show the user which programs do, and why.
pub fn note_unsaved(any: bool) {
    let Some(app) = gio::Application::default().and_downcast::<gtk::Application>() else {
        return;
    };
    HOLD.with_borrow_mut(|hold| {
        if any && hold.is_none() {
            let window = None::<&gtk::Window>;
            let flags = gtk::ApplicationInhibitFlags::LOGOUT;
            // It answers 0 where nothing can be held up. GNOME knows the app only by the reason: an id
            // would let only one Locust run, and it would not hear of graphs opened later.
            let id = app.inhibit(window, flags, Some("Locust has unsaved changes."));
            *hold = Some(id).filter(|id| *id != 0);
        } else if !any && let Some(id) = hold.take() {
            app.uninhibit(id);
        }
    });
}

/// The icon is every window's, see `event_loop`.
pub fn window(builder: WindowBuilder) -> WindowBuilder {
    builder
}

/// WebKitGTK paints lists to choose from light, whatever colours the page gives them, unless the
/// page says that it is dark. Their light text could not be read.
const DARK: &str = "document.documentElement.style.colorScheme = 'dark';";

pub fn view_builder() -> WebViewBuilder<'static> {
    WebViewBuilder::new().with_initialization_script(DARK)
}

/// In the window's box, where the menu bar goes on top.
pub fn build_view(view: WebViewBuilder<'static>, window: &Window) -> wry::Result<WebView> {
    let inside = window.default_vbox().expect("tao gives every window a box");
    view.build_gtk(inside)
}

pub fn mark_unsaved(window: &Window, file: &str, unsaved: bool) {
    window.set_title(&title(file, unsaved));
}

/// A star before the name, as in other Linux programs.
fn title(file: &str, unsaved: bool) -> String {
    format!("{}{file}", if unsaved { "*" } else { "" })
}

pub fn real_path(path: &Path) -> std::io::Result<PathBuf> {
    fs::canonicalize(path)
}

pub fn open_url(url: &str) {
    match std::process::Command::new("xdg-open").arg(url).spawn() {
        // Waited for, or it stays in the process list until the app ends.
        Ok(mut child) => drop(std::thread::spawn(move || child.wait())),
        Err(e) => eprintln!("could not open {url} with xdg-open: {e}"),
    }
}

/// The menu takes no shortcuts: it only shows them, once `attach_menu` finds the item by title.
pub fn shortcut(title: &str, keys: Option<&str>) -> (String, Option<Accelerator>) {
    if let Some(keys) = keys {
        let (key, modifiers) = parse_keys(keys).unwrap_or_else(|| panic!("shortcut {keys}"));
        SHORTCUTS.with_borrow_mut(|all| all.push((title.into(), *key, modifiers)));
    }
    (title.into(), None)
}

/// `CmdOrCtrl+Shift+Z` as GTK writes it.
fn parse_keys(keys: &str) -> Option<(gdk::keys::Key, ModifierType)> {
    let mut parts = keys.rsplit('+');
    let mut key = parts.next()?.chars();
    let (Some(letter), None) = (key.next(), key.next()) else {
        return None;
    };
    let mut modifiers = ModifierType::empty();
    for part in parts {
        modifiers |= match part {
            "CmdOrCtrl" | "Ctrl" => ModifierType::CONTROL_MASK,
            "Shift" => ModifierType::SHIFT_MASK,
            _ => return None,
        };
    }
    let key = gdk::keys::Key::from_unicode(letter.to_ascii_lowercase());
    Some((key, modifiers))
}

pub fn end_file_menu(file: &Submenu) {
    let _ = file.append_items(&[
        &item("close", "Close Window", Some("CmdOrCtrl+W")),
        &item("quit", "Quit", Some("CmdOrCtrl+Q")),
    ]);
}

pub fn fill_bar(
    bar: &Menu,
    [file, edit, view, _]: [&dyn IsMenuItem; 4],
    help: &Submenu,
    about: &PredefinedMenuItem,
) {
    let _ = help.append_items(&[&PredefinedMenuItem::separator(), about]);
    let _ = bar.append_items(&[file, edit, view, help]);
}

pub fn attach_menu(bar: &Menu, window: &Window) {
    let gtk_window = window.gtk_window();
    if let Err(e) = bar.init_for_gtk_window(gtk_window, window.default_vbox()) {
        eprintln!("could not show the menus: {e}");
        return;
    }
    if let Some(shown) = bar.clone().gtk_menubar_for_gtk_window(gtk_window) {
        let menus = shown.children().into_iter();
        for menu in menus.filter_map(|m| m.downcast::<gtk::MenuItem>().ok()?.submenu()) {
            if let Some(menu) = menu.downcast_ref::<gtk::Menu>() {
                show_shortcuts(menu);
            }
            // On X11 without a compositor, WebKitGTK leaves a hole in the page where a menu was,
            // until something in the page changes.
            let window = gtk_window.downgrade();
            menu.connect_unmap(move |_| {
                if let Some(window) = window.upgrade() {
                    window.queue_draw();
                }
            });
        }
    }
    // The bar keeps the menus of every window by its address, which a later window can get again.
    let bar = bar.clone();
    gtk_window.connect_destroy(move |gone| {
        let _ = bar.remove_for_gtk_window(gone);
    });
}

/// Write the shortcuts next to the items of a menu.
fn show_shortcuts(menu: &gtk::Menu) {
    SHORTCUTS.with_borrow(|all| {
        for item in menu.children() {
            let label = item
                .downcast::<gtk::MenuItem>()
                .ok()
                .and_then(|i| i.child()?.downcast::<gtk::AccelLabel>().ok());
            if let Some(label) = label
                && let Some((_, key, modifiers)) =
                    all.iter().find(|(title, ..)| label.text() == *title)
            {
                label.set_accel(*key, *modifiers);
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use algo_app::page;

    #[test]
    fn the_title_marks_unsaved_edits() {
        assert_eq!(title("tower.json", true), "*tower.json");
        assert_eq!(title("tower.json", false), "tower.json");
    }

    #[test]
    fn reads_shortcuts() {
        let control = ModifierType::CONTROL_MASK;
        let shift = ModifierType::SHIFT_MASK;
        let named = |keys| parse_keys(keys).map(|(key, m)| (key.name().unwrap().to_string(), m));
        assert_eq!(named("CmdOrCtrl+W"), Some(("w".into(), control)));
        assert_eq!(
            named("CmdOrCtrl+Shift+Z"),
            Some(("z".into(), control | shift))
        );
        assert_eq!(named("Ctrl+`"), Some(("grave".into(), control)));
        assert_eq!(named("Alt+X"), None);
        assert_eq!(named("Ctrl+F10"), None);
    }

    /// The menus find an item's shortcut by its title, so no two may share one.
    #[test]
    fn titles_with_shortcuts_differ() {
        use page::{CENTERS, REDO, RUN, SAVE, TERMINAL, UNDO};
        let items = [SAVE, UNDO, REDO, RUN, TERMINAL].into_iter().chain(CENTERS);
        let mut titles = Vec::new();
        for (title, _, keys) in items {
            assert!(keys.and_then(parse_keys).is_some(), "{title}");
            titles.push(title);
        }
        titles.extend(["New…", "Open…", "Close Window", "Quit"]);
        let all = titles.len();
        titles.sort_unstable();
        titles.dedup();
        assert_eq!(titles.len(), all);
    }
}
