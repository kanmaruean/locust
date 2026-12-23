//! Locust as a desktop app: the same page and server as `locust preview`, each graph in a window
//! of its own, with menus, file dialogs and a warning before unsaved edits are lost.

// On Windows, no console window behind the app. Debug builds keep it for their messages.
#![cfg_attr(not(any(debug_assertions, test)), windows_subsystem = "windows")]

#[cfg(any(target_os = "macos", target_os = "windows", target_os = "linux"))]
mod app;
#[cfg(any(target_os = "macos", target_os = "windows", target_os = "linux"))]
mod platform;

#[cfg(any(target_os = "macos", target_os = "windows", target_os = "linux"))]
fn main() {
    app::run(std::env::args_os().skip(1).map(Into::into).collect());
}

#[cfg(not(any(target_os = "macos", target_os = "windows", target_os = "linux")))]
fn main() -> std::process::ExitCode {
    eprintln!(
        "The Locust app runs on macOS, Windows and Linux. `locust preview GRAPH.json` opens the same page in a browser."
    );
    std::process::ExitCode::FAILURE
}
