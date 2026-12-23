//! macOS: one menu bar for the app, which stays open without windows.

use std::ffi::CStr;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, OnceLock};

use muda::accelerator::Accelerator;
use muda::{IsMenuItem, Menu, PredefinedMenuItem, Submenu};
use objc2::runtime::{AnyObject, Imp, Sel};
use objc2::{MainThreadMarker, sel};
use objc2_app_kit::NSApplication;
use tao::event_loop::{EventLoop, EventLoopBuilder, EventLoopProxy};
use tao::platform::macos::WindowExtMacOS;
use tao::window::{Window, WindowBuilder};
use wry::{WebView, WebViewBuilder};

use crate::app::{AppEvent, send};

pub const STAYS_OPEN: bool = true;
/// The menu bar takes Cmd shortcuts, which no program in the terminal uses.
pub const PAGE_SHORTCUTS: bool = false;

/// Any window has unsaved edits: macOS has to ask before the app quits.
static UNSAVED: AtomicBool = AtomicBool::new(false);
static QUIT_PROXY: OnceLock<Mutex<EventLoopProxy<AppEvent>>> = OnceLock::new();

pub fn event_loop() -> EventLoop<AppEvent> {
    EventLoopBuilder::with_user_event().build()
}

pub fn note_unsaved(any: bool) {
    UNSAVED.store(any, Ordering::SeqCst);
}

pub fn window(builder: WindowBuilder) -> WindowBuilder {
    builder
}

pub fn view_builder() -> WebViewBuilder<'static> {
    WebViewBuilder::new()
}

pub fn build_view(view: WebViewBuilder<'static>, window: &Window) -> wry::Result<WebView> {
    view.build(window)
}

/// The dot in the window's close button.
pub fn mark_unsaved(window: &Window, _file: &str, unsaved: bool) {
    window.set_is_document_edited(unsaved);
}

pub fn real_path(path: &Path) -> std::io::Result<PathBuf> {
    fs::canonicalize(path)
}

pub fn open_url(url: &str) {
    let _ = std::process::Command::new("open").arg(url).spawn();
}

pub fn shortcut(title: &str, keys: Option<&str>) -> (String, Option<Accelerator>) {
    (
        title.into(),
        keys.map(|k| k.parse().unwrap_or_else(|e| panic!("shortcut {k}: {e}"))),
    )
}

pub fn end_file_menu(file: &Submenu) {
    let _ = file.append(&PredefinedMenuItem::close_window(None));
}

/// Add the app's own menu and the Window menu to the bar, and show it.
pub fn fill_bar(
    bar: &Menu,
    [file, edit, view, _]: [&dyn IsMenuItem; 4],
    help: &Submenu,
    about: &PredefinedMenuItem,
) {
    let line = PredefinedMenuItem::separator;
    let app = Submenu::new("Locust", true);
    let _ = app.append_items(&[
        about,
        &line(),
        &PredefinedMenuItem::services(None),
        &line(),
        &PredefinedMenuItem::hide(None),
        &PredefinedMenuItem::hide_others(None),
        &PredefinedMenuItem::show_all(None),
        &line(),
        &PredefinedMenuItem::quit(None),
    ]);
    let window = Submenu::new("Window", true);
    let _ = window.append_items(&[
        &PredefinedMenuItem::minimize(None),
        &PredefinedMenuItem::maximize(None),
        &line(),
        &PredefinedMenuItem::bring_all_to_front(None),
    ]);
    let _ = bar.append_items(&[&app, file, edit, view, &window, help]);
    bar.init_for_nsapp();
    window.set_as_windows_menu_for_nsapp();
    help.set_as_help_menu_for_nsapp();
}

/// The bar is the app's, not a window's.
pub fn attach_menu(_bar: &Menu, _window: &Window) {}

/// Quit in the menu and the Dock, and logging out, all end the app at once, unless its delegate
/// answers `applicationShouldTerminate:`. The window library's delegate does not, so this adds an
/// answer to it: not now while there are unsaved edits, which the app then asks about.
pub fn ask_before_quitting(proxy: EventLoopProxy<AppEvent>) {
    extern "C-unwind" fn should_terminate(_: &AnyObject, _: Sel, _: &AnyObject) -> usize {
        const CANCEL: usize = 0;
        const NOW: usize = 1;
        if !UNSAVED.load(Ordering::SeqCst) {
            return NOW;
        }
        if let Some(proxy) = QUIT_PROXY.get() {
            send(proxy, AppEvent::Quit);
        }
        CANCEL
    }
    const TYPES: &CStr = c"Q@:@";
    let _ = QUIT_PROXY.set(Mutex::new(proxy));
    let mtm = MainThreadMarker::new().expect("the app starts on the main thread");
    let delegate = NSApplication::sharedApplication(mtm)
        .delegate()
        .expect("the event loop set a delegate");
    let object: &AnyObject = (*delegate).as_ref();
    let class = std::ptr::from_ref(object.class()).cast_mut();
    // SAFETY: the function takes and returns what `TYPES` says (an unsigned 64-bit answer; the
    // object, the selector and the application), and the class lives as long as the app.
    let added = unsafe {
        let answer = std::mem::transmute::<
            extern "C-unwind" fn(&AnyObject, Sel, &AnyObject) -> usize,
            Imp,
        >(should_terminate);
        objc2::ffi::class_addMethod(
            class,
            sel!(applicationShouldTerminate:),
            answer,
            TYPES.as_ptr(),
        )
    };
    assert!(
        added.as_bool(),
        "the window library now answers applicationShouldTerminate: itself"
    );
}
