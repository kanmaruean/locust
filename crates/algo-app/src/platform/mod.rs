//! What differs between systems. Each has a module with the same items:
//!
//! - `STAYS_OPEN`: does the app go on without windows?
//! - `PAGE_SHORTCUTS`: do the pages catch the shortcuts (`page::shortcut_script`) in place of the
//!   menus? Needed where shortcuts use Ctrl: a menu would take Ctrl+Z, Ctrl+W or Ctrl+R from the
//!   programs in the terminal, while a page never sees the keys typed in its terminal frame.
//! - `event_loop()`: the app's event loop.
//! - `ask_before_quitting(proxy)` and `note_unsaved(any)`: when the system ends the app (logging
//!   out, for one) while any window has unsaved edits, hold it up and send `AppEvent::Quit`.
//! - `window(builder)`: last changes to a window, such as its icon.
//! - `view_builder()` and `build_view(view, window)`: a web view, and putting it in its window.
//! - `mark_unsaved(window, file, unsaved)`: show whether a window has unsaved edits.
//! - `real_path(path)`: the full path of a file that is there, as people write it.
//! - `open_url(url)`: in the browser.
//! - `shortcut(title, keys)`: a menu item's title and the shortcut the menu itself takes.
//! - `end_file_menu(file)`: Close Window, and Quit where it belongs in this menu.
//! - `fill_bar(bar, [file, edit, view, help], help, about)`: put the menus in the bar.
//! - `attach_menu(bar, window)`: show the bar in a new window.

#[cfg(target_os = "macos")]
mod mac;
#[cfg(target_os = "macos")]
pub use mac::*;

#[cfg(target_os = "windows")]
mod windows;
#[cfg(target_os = "windows")]
pub use windows::*;

#[cfg(target_os = "linux")]
mod linux;
#[cfg(target_os = "linux")]
pub use linux::*;
