//! What only a real Windows can show, in the window tests: menus, closing, shutting down, exports
//! and the start page. Windows and dialogs are found and answered with messages, so nothing here
//! needs the mouse or the focus.

use std::fs;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use algo_cli::preview::link::PreviewLink;
use windows_sys::Win32::Foundation::{HWND, LPARAM};
use windows_sys::Win32::UI::WindowsAndMessaging::{
    EnumWindows, GetClassNameW, GetMenu, GetMenuItemCount, GetMenuItemID, GetSubMenu,
    GetWindowTextW, GetWindowThreadProcessId, HMENU, IDCANCEL, IsWindowVisible, PostMessageW,
    SMTO_ABORTIFHUNG, SendMessageTimeoutW, WM_CLOSE, WM_COMMAND, WM_QUERYENDSESSION, WM_USER,
};
use windows_sys::core::BOOL;

use super::{App, GRAPH};

/// Menus in the bar: File, Edit, View and Help.
const MENUS: i32 = 4;
/// The class of dialogs, those of `rfd` too.
const DIALOG: &str = "#32770";
/// `TDM_CLICK_BUTTON`, and the numbers `rfd` gives the buttons Save and Cancel.
const CLICK_BUTTON: u32 = WM_USER + 102;
const SAVE: usize = 1004;
const CANCEL: usize = 1001;

/// The app with folders of its own. The tests take turns: each starts a browser.
struct Run {
    app: App,
    home: PathBuf,
    _turn: MutexGuard<'static, ()>,
}

impl Run {
    fn start(name: &str, graphs: &[&str], more: &[(&str, &str)]) -> Self {
        static TURN: Mutex<()> = Mutex::new(());
        let turn = TURN.lock().unwrap_or_else(PoisonError::into_inner);
        let home = std::env::temp_dir().join(format!("locust-{name}-{}", std::process::id()));
        // File dialogs complain about a user without a desktop.
        for folder in ["temp", "Desktop", "Documents", "Downloads"] {
            fs::create_dir_all(home.join(folder)).unwrap();
        }
        let graphs: Vec<PathBuf> = graphs.iter().map(|g| home.join(g)).collect();
        for graph in &graphs {
            fs::write(graph, GRAPH).unwrap();
        }
        let app = Command::new(env!("CARGO_BIN_EXE_locust-app"))
            .args(&graphs)
            .env("HOME", &home)
            .env("USERPROFILE", &home)
            .env("LOCALAPPDATA", &home)
            .env("TMP", home.join("temp"))
            .env("TEMP", home.join("temp"))
            .env("LOCUST_APP_TEST", "1")
            .envs(more.iter().copied())
            .spawn()
            .unwrap();
        Self {
            app: App(app),
            home,
            _turn: turn,
        }
    }

    fn sessions(&self) -> PathBuf {
        self.home.join(".locust").join("previews")
    }

    /// Try until there is an answer, while the app runs.
    fn wait<T>(&mut self, what: &str, mut answer: impl FnMut(&Self) -> Option<T>) -> T {
        let deadline = Instant::now() + Duration::from_secs(60);
        loop {
            if let Some(found) = answer(self) {
                return found;
            }
            if let Some(status) = self.app.0.try_wait().unwrap() {
                panic!("the app ended ({status}) before there was {what}");
            }
            assert!(
                Instant::now() < deadline,
                "no {what}; there are {:?}",
                self.windows()
            );
            std::thread::sleep(Duration::from_millis(100));
        }
    }

    /// Wait until the page in the only window has loaded its graph.
    fn wait_for_page(&mut self) -> PreviewLink {
        self.wait("a page", |run| {
            let link = PreviewLink::discover_in(&run.sessions())?;
            let page = link.working_graph().ok()?;
            (page["source"] == "window").then_some(link)
        })
    }

    /// Title, class and handle of the windows on screen.
    fn windows(&self) -> Vec<(String, String, HWND)> {
        unsafe extern "system" fn each(hwnd: HWND, found: LPARAM) -> BOOL {
            // SAFETY: `EnumWindows` passes on the vector below, which nothing else uses meanwhile.
            unsafe { (*(found as *mut Vec<HWND>)).push(hwnd) };
            1
        }
        let mut all: Vec<HWND> = Vec::new();
        // SAFETY: the vector outlives the call.
        unsafe { EnumWindows(Some(each), &raw mut all as LPARAM) };
        let mut text = [0u16; 256];
        all.retain(|&hwnd| {
            let mut process = 0;
            // SAFETY: a window that is gone only makes these fail.
            unsafe { GetWindowThreadProcessId(hwnd, &mut process) };
            process == self.app.0.id() && unsafe { IsWindowVisible(hwnd) } != 0
        });
        all.into_iter()
            .map(|hwnd| {
                // SAFETY: the buffer is as long as said.
                let n = unsafe { GetWindowTextW(hwnd, text.as_mut_ptr(), text.len() as i32) };
                let title = String::from_utf16_lossy(&text[..n as usize]);
                // SAFETY: as above.
                let n = unsafe { GetClassNameW(hwnd, text.as_mut_ptr(), text.len() as i32) };
                (title, String::from_utf16_lossy(&text[..n as usize]), hwnd)
            })
            .collect()
    }

    fn window(&self, title: &str) -> Option<HWND> {
        let found = self.windows().into_iter().find(|w| w.0 == title);
        found.map(|w| w.2)
    }

    fn dialog(&self) -> Option<HWND> {
        let found = self.windows().into_iter().find(|w| w.1 == DIALOG);
        found.map(|w| w.2)
    }

    /// Ask a window to close until the app asks about its edits. It ignores this while it still
    /// takes in the answer to the question before.
    fn close_until_asked(&mut self, hwnd: HWND) -> HWND {
        self.wait("a question about the edits", |run| {
            run.dialog().or_else(|| {
                post(hwnd, WM_CLOSE, 0);
                std::thread::sleep(Duration::from_millis(400));
                None
            })
        })
    }

    /// The app has to end by itself and well, and leave no session behind.
    fn wait_for_end(mut self) {
        let deadline = Instant::now() + Duration::from_secs(60);
        let status = loop {
            if let Some(status) = self.app.0.try_wait().unwrap() {
                break status;
            }
            assert!(
                Instant::now() < deadline,
                "the app goes on with {:?}",
                self.windows()
            );
            std::thread::sleep(Duration::from_millis(100));
        };
        assert!(status.success(), "{status}");
        if let Ok(mut left) = fs::read_dir(self.sessions()) {
            assert!(left.next().is_none(), "a session file is left");
        }
        // The browser's processes can hold on to their files a little longer.
        let _ = fs::remove_dir_all(&self.home);
    }
}

fn post(hwnd: HWND, message: u32, wparam: usize) {
    // SAFETY: a window that is gone only makes this fail.
    unsafe { PostMessageW(hwnd, message, wparam, 0) };
}

/// Does the window let Windows shut down?
fn may_shut_down(hwnd: HWND) -> bool {
    let mut answer = usize::MAX;
    // SAFETY: `answer` outlives the call.
    let sent = unsafe {
        SendMessageTimeoutW(
            hwnd,
            WM_QUERYENDSESSION,
            0,
            0,
            SMTO_ABORTIFHUNG,
            10_000,
            &mut answer,
        )
    };
    assert!(sent != 0, "the window did not answer");
    answer != 0
}

/// The menu bar and how many menus are in it.
fn bar(hwnd: HWND) -> (HMENU, i32) {
    // SAFETY: a wrong handle only makes these fail.
    unsafe {
        let bar = GetMenu(hwnd);
        (bar, GetMenuItemCount(bar))
    }
}

fn is_there(folder: &Path) -> bool {
    fs::read_dir(folder).is_ok_and(|mut files| files.next().is_some())
}

#[test]
#[ignore = "opens windows"]
fn the_windows_share_a_menu_bar_and_the_last_one_ends_the_app() {
    let mut run = Run::start("windows", &["a.json", "b.json"], &[]);
    let [a, b] = ["a.json", "b.json"].map(|name| run.wait(name, |run| run.window(name)));
    for window in [a, b] {
        run.wait("a menu bar", |_| (bar(window).1 == MENUS).then_some(()));
    }
    run.wait_for_page();
    let data = run.home.join("Locust").join("WebView2");
    assert!(is_there(&data), "WebView2 keeps its data elsewhere");

    post(a, WM_CLOSE, 0);
    run.wait("one window less", |run| {
        run.window("a.json").is_none().then_some(())
    });
    assert_eq!(bar(b).1, MENUS, "the menu bar went with the other window");
    post(b, WM_CLOSE, 0);
    run.wait_for_end();
}

#[test]
#[ignore = "opens windows"]
fn unsaved_edits_hold_up_closing_and_shutting_down() {
    let mut run = Run::start("unsaved", &["graph.json"], &[]);
    let page = run.wait_for_page();
    let window = run.wait("a window", |run| run.window("graph.json"));
    assert!(may_shut_down(window));

    let edited = GRAPH.replace("window test", "edited");
    page.show_graph(&edited, "test", None).unwrap();
    run.wait("a mark for the edits", |run| run.window("*graph.json"));
    assert!(!may_shut_down(window));
    let question = run.wait("a question about the edits", Run::dialog);
    post(question, CLICK_BUTTON, CANCEL);
    run.wait("an answer", |run| run.dialog().is_none().then_some(()));

    let question = run.close_until_asked(window);
    post(question, CLICK_BUTTON, SAVE);
    let graph = run.home.join("graph.json");
    run.wait("a saved graph", |_| {
        fs::read_to_string(&graph)
            .is_ok_and(|text| text.contains("edited"))
            .then_some(())
    });
    run.wait_for_end();
}

/// Twice, since a browser asks before a page downloads a second file on its own.
#[test]
#[ignore = "opens windows"]
fn exports_ask_where_to_go() {
    let mut run = Run::start("export", &["graph.json"], &[]);
    run.wait_for_page();
    let window = run.wait("a window", |run| run.window("graph.json"));
    // File, then Export (after New, Open, Open Recent, a line and Save), then GLB.
    // SAFETY: a wrong handle only makes these fail.
    let glb = unsafe { GetMenuItemID(GetSubMenu(GetSubMenu(bar(window).0, 0), 5), 0) };
    assert_ne!(glb, u32::MAX, "no GLB in the menu");
    let export = |run: &Run| {
        let folders = fs::read_dir(run.home.join("temp")).unwrap();
        folders
            .map(|folder| folder.unwrap().path().join("export"))
            .find(|file| file.is_file())
    };
    for _ in 0..2 {
        post(window, WM_COMMAND, glb as usize);
        let dialog = run.wait("a dialog for the export", Run::dialog);
        let file = export(&run).expect("the exported file");
        assert!(fs::read(file).unwrap().starts_with(b"glTF"));
        run.wait("a cancelled export", |run| {
            // It ignores this while it still opens.
            post(dialog, WM_COMMAND, IDCANCEL as usize);
            (run.dialog().is_none() && export(run).is_none()).then_some(())
        });
    }
    post(window, WM_CLOSE, 0);
    run.wait_for_end();
}

/// The page has no address to ask, so this asks the browser's debugger for its title.
#[test]
#[ignore = "opens windows"]
fn the_start_page_shows() {
    let free = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let port = free.local_addr().unwrap().port();
    drop(free);
    let debug = format!("--remote-debugging-port={port}");
    let mut run = Run::start(
        "start",
        &[],
        &[("WEBVIEW2_ADDITIONAL_BROWSER_ARGUMENTS", &debug)],
    );
    run.wait("a start page", |_| {
        let pages = pages(port)?.replace(' ', "");
        pages.contains(r#""title":"Locust""#).then_some(())
    });
    let window = run.wait("a start window", |run| run.window("Locust"));
    post(window, WM_CLOSE, 0);
    run.wait_for_end();
}

/// What the debugger says about the pages that are open.
fn pages(port: u16) -> Option<String> {
    let mut stream = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).ok()?;
    stream
        .set_read_timeout(Some(Duration::from_millis(500)))
        .ok()?;
    let ask =
        format!("GET /json/list HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nConnection: close\r\n\r\n");
    stream.write_all(ask.as_bytes()).ok()?;
    let mut answer = Vec::new();
    // It may keep the connection open; what came until then is enough.
    let _ = stream.read_to_end(&mut answer);
    Some(String::from_utf8_lossy(&answer).into_owned())
}
