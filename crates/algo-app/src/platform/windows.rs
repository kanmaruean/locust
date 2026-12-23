//! Windows: a menu bar in every graph's window, and the app ends with its last window.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, Once, OnceLock};

use algo_app::icon::{LEAP, LEAP_SMALL, Sprite};
use algo_cli::paths;
use muda::accelerator::Accelerator;
use muda::{IsMenuItem, Menu, MenuTheme, PredefinedMenuItem, Submenu};
use rfd::{MessageButtons, MessageDialog, MessageDialogResult, MessageLevel};
use tao::event_loop::{EventLoop, EventLoopBuilder, EventLoopProxy};
use tao::platform::windows::{WindowBuilderExtWindows, WindowExtWindows};
use tao::window::{Icon, Window, WindowBuilder};
use windows_sys::Win32::Foundation::{HWND, LPARAM, LRESULT, WPARAM};
use windows_sys::Win32::System::Shutdown::{ShutdownBlockReasonCreate, ShutdownBlockReasonDestroy};
use windows_sys::Win32::UI::Shell::{DefSubclassProc, RemoveWindowSubclass, SetWindowSubclass};
use windows_sys::Win32::UI::WindowsAndMessaging::{
    GetSystemMetrics, SM_CXSMICON, SetMenu, WM_DESTROY, WM_NCDESTROY, WM_QUERYENDSESSION,
};
use wry::{
    PermissionKind, PermissionResponse, Theme, WebContext, WebView, WebViewBuilder,
    WebViewBuilderExtWindows,
};

use crate::app::{AppEvent, item, send};

pub const STAYS_OPEN: bool = false;
/// Keys typed in the web view never reach the menu bar, so the page passes them on.
pub const PAGE_SHORTCUTS: bool = true;

/// Microsoft's installer for the WebView2 runtime.
const GET_WEBVIEW2: &str = "https://go.microsoft.com/fwlink/p/?LinkId=2124703";

/// Any window has unsaved edits: Windows has to wait before it ends the app.
static UNSAVED: AtomicBool = AtomicBool::new(false);
static QUIT_PROXY: OnceLock<Mutex<EventLoopProxy<AppEvent>>> = OnceLock::new();

pub fn event_loop() -> EventLoop<AppEvent> {
    need_webview2();
    EventLoopBuilder::with_user_event().build()
}

/// Without the WebView2 runtime no window can show anything, so say what to install and end.
fn need_webview2() {
    const GET: &str = "Download Installer";
    if wry::webview_version().is_ok_and(|version| !version.is_empty()) {
        return;
    }
    let text = format!(
        "Locust needs the Microsoft Edge WebView2 Runtime, which is not installed on this PC.\n\n\
         Run its installer from Microsoft, then start Locust again:\n{GET_WEBVIEW2}"
    );
    let buttons = MessageButtons::OkCancelCustom(GET.into(), "Close".into());
    if show_error(&text, buttons) == MessageDialogResult::Custom(GET.into()) {
        open_url(GET_WEBVIEW2);
    }
    std::process::exit(1);
}

/// Show an error that no window of the app can show, and wait for the answer. The window tests
/// set `LOCUST_APP_TEST`, as nobody is there to answer: then it is only printed.
fn show_error(text: &str, buttons: MessageButtons) -> MessageDialogResult {
    eprintln!("{text}");
    if std::env::var_os("LOCUST_APP_TEST").is_some() {
        return MessageDialogResult::Cancel;
    }
    MessageDialog::new()
        .set_level(MessageLevel::Error)
        .set_title("Locust")
        .set_description(text)
        .set_buttons(buttons)
        .show()
}

pub fn ask_before_quitting(proxy: EventLoopProxy<AppEvent>) {
    let _ = QUIT_PROXY.set(Mutex::new(proxy));
}

pub fn note_unsaved(any: bool) {
    UNSAVED.store(any, Ordering::SeqCst);
}

/// The icon in the title bar, and the larger one for the taskbar and Alt+Tab.
pub fn window(builder: WindowBuilder) -> WindowBuilder {
    // SAFETY: it only reads a number.
    let small = unsafe { GetSystemMetrics(SM_CXSMICON) };
    let title_bar = if small <= 16 {
        icon(&LEAP_SMALL, 16)
    } else {
        icon(&LEAP, 32)
    };
    builder
        .with_window_icon(title_bar)
        .with_taskbar_icon(icon(&LEAP, 64))
}

fn icon(sprite: &Sprite, size: usize) -> Option<Icon> {
    Icon::from_rgba(sprite.render(size), size as u32, size as u32).ok()
}

pub fn view_builder() -> WebViewBuilder<'static> {
    // A builder borrows its context, which on Windows holds nothing but the folder. It is a few
    // bytes for every window opened, so it is left behind when the window closes.
    let folder = data_folder();
    let _ = std::fs::create_dir_all(&folder);
    let context = Box::leak(Box::new(WebContext::new(Some(folder))));
    WebViewBuilder::new_with_web_context(context)
        .with_theme(Theme::Dark)
        // Reload, print, find, zoom and developer tools. Copy and paste still work.
        .with_browser_accelerator_keys(false)
        // An export is a download that no click started, so from the second one on WebView2 would
        // ask whether the page may do that.
        .with_permission_handler(|kind| match kind {
            PermissionKind::AutomaticDownloads => PermissionResponse::Allow,
            _ => PermissionResponse::Default,
        })
}

/// WebView2's folder. Its own choice is next to the .exe, where users often may not write.
fn data_folder() -> PathBuf {
    std::env::var_os("LOCALAPPDATA")
        .map(PathBuf::from)
        .filter(|folder| folder.is_absolute())
        .or_else(|| Some(std::env::home_dir()?.join(r"AppData\Local")))
        .unwrap_or_else(std::env::temp_dir)
        .join(r"Locust\WebView2")
}

/// When a web view fails there is mostly no window to show a message in, and no console to print
/// it to, so this says why, once.
pub fn build_view(view: WebViewBuilder<'static>, window: &Window) -> wry::Result<WebView> {
    static SAID: Once = Once::new();
    let built = view.build(window);
    if let Err(e) = &built {
        let text = format!(
            "Microsoft Edge WebView2 could not show the window.\n\n{e}\n\nIts data is in:\n{}",
            data_folder().display()
        );
        SAID.call_once(|| {
            show_error(&text, MessageButtons::Ok);
        });
    }
    built
}

/// A star before the name, and a reason for Windows to show if it is told to shut down meanwhile.
pub fn mark_unsaved(window: &Window, file: &str, unsaved: bool) {
    let hwnd = window.hwnd() as HWND;
    if unsaved {
        window.set_title(&format!("*{file}"));
        let reason = wide(&format!("“{file}” has unsaved changes."));
        // SAFETY: the window is alive and of this thread, and the text ends with a zero.
        unsafe { ShutdownBlockReasonCreate(hwnd, reason.as_ptr()) };
    } else {
        window.set_title(file);
        // SAFETY: as above.
        unsafe { ShutdownBlockReasonDestroy(hwnd) };
    }
}

fn wide(text: &str) -> Vec<u16> {
    text.encode_utf16().chain([0]).collect()
}

pub fn real_path(path: &Path) -> std::io::Result<PathBuf> {
    paths::canonicalize(path)
}

pub fn open_url(url: &str) {
    // Opens the browser without the console window that `cmd /C start` would flash.
    let _ = std::process::Command::new("rundll32")
        .args(["url.dll,FileProtocolHandler", url])
        .spawn();
}

/// The keys as text after a tab, which menus show on the right. The menu does not take them.
pub fn shortcut(title: &str, keys: Option<&str>) -> (String, Option<Accelerator>) {
    let title = match keys {
        Some(keys) => format!("{title}\t{}", keys.replace("CmdOrCtrl", "Ctrl")),
        None => title.into(),
    };
    (title, None)
}

pub fn end_file_menu(file: &Submenu) {
    let _ = file.append_items(&[
        &item("close", "Close Window", Some("CmdOrCtrl+W")),
        &PredefinedMenuItem::separator(),
        &item("quit", "Exit", Some("CmdOrCtrl+Q")),
    ]);
}

pub fn fill_bar(
    bar: &Menu,
    menus: [&dyn IsMenuItem; 4],
    help: &Submenu,
    about: &PredefinedMenuItem,
) {
    let _ = help.append_items(&[&PredefinedMenuItem::separator(), about]);
    let _ = bar.append_items(&menus);
}

pub fn attach_menu(bar: &Menu, window: &Window) {
    let hwnd = window.hwnd();
    // SAFETY: the window is alive, and the menu library lets go of it when it is destroyed. The
    // menu lives until the app ends.
    let _ = unsafe { bar.init_for_hwnd_with_theme(hwnd, MenuTheme::Dark) };
    // SAFETY: the window is alive and of this thread, and `on_message` is a function of the
    // program that needs no data.
    unsafe { SetWindowSubclass(hwnd as HWND, Some(on_message), ON_MESSAGE, 0) };
}

/// Tells `on_message` from the other libraries' procedures. Any number does.
const ON_MESSAGE: usize = 1;

/// Sees the messages of a graph's window before the window library does.
unsafe extern "system" fn on_message(
    hwnd: HWND,
    message: u32,
    wparam: WPARAM,
    lparam: LPARAM,
    _id: usize,
    _data: usize,
) -> LRESULT {
    match message {
        // Windows shuts down or logs out. The window library would let it, and end the app. "No"
        // makes Windows show the reason from `mark_unsaved`. If the user goes back to the app
        // then, its question about the edits is waiting.
        WM_QUERYENDSESSION if UNSAVED.load(Ordering::SeqCst) => {
            if let Some(proxy) = QUIT_PROXY.get() {
                send(proxy, AppEvent::Quit);
            }
            return 0;
        }
        // Windows destroys a window's menu with it, but this one is in the other windows too.
        // SAFETY: the window is still whole while it gets this message.
        WM_DESTROY => unsafe {
            SetMenu(hwnd, std::ptr::null_mut());
        },
        // SAFETY: a procedure may remove itself, and has to by the last message.
        WM_NCDESTROY => unsafe {
            RemoveWindowSubclass(hwnd, Some(on_message), ON_MESSAGE);
        },
        _ => {}
    }
    // SAFETY: these are the arguments this procedure got.
    unsafe { DefSubclassProc(hwnd, message, wparam, lparam) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Running at all shows that the program has its manifest: Windows stops one without it.
    #[test]
    fn shortcuts_are_text_that_the_menu_does_not_take() {
        let (title, keys) = shortcut("Redo", Some("CmdOrCtrl+Shift+Z"));
        assert_eq!(title, "Redo\tCtrl+Shift+Z");
        assert!(keys.is_none());
        assert_eq!(shortcut("GLB…", None).0, "GLB…");
    }

    #[test]
    fn webview2_keeps_its_data_in_the_users_folder() {
        let folder = data_folder();
        assert!(folder.is_absolute() && folder.ends_with(r"Locust\WebView2"));
        assert!(!folder.starts_with(std::env::current_exe().unwrap().parent().unwrap()));
    }
}
