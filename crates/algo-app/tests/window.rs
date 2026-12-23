//! Starts the real app on a graph and asks the graph's server what the page in the window has.
//!
//! It opens a window, so it runs only when asked for:
//! `cargo test -p algo-app --test window -- --ignored`

use std::fs;
use std::process::{Child, Command};
use std::time::{Duration, Instant};

use algo_cli::preview::link::PreviewLink;

const GRAPH: &str = r#"{ "name": "window test", "nodes": [{ "id": "box", "op": "box" }], "outputs": ["box.mesh"] }"#;

#[cfg(windows)]
#[path = "window/windows.rs"]
mod windows;

/// Ends the app however the test goes.
struct App(Child);

impl Drop for App {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

#[test]
#[ignore = "opens a window"]
fn a_graph_opens_in_a_window_and_its_page_runs() {
    let home = std::env::temp_dir().join(format!("locust-window-{}", std::process::id()));
    fs::create_dir_all(&home).unwrap();
    let graph = home.join("graph.json");
    fs::write(&graph, GRAPH).unwrap();
    let mut app = App(Command::new(env!("CARGO_BIN_EXE_locust-app"))
        .arg(&graph)
        .env("HOME", &home)
        .env("USERPROFILE", &home)
        // On Windows, where the browser keeps its data, and errors in the log instead of a box.
        .env("LOCALAPPDATA", &home)
        .env("LOCUST_APP_TEST", "1")
        .spawn()
        .unwrap());

    let sessions = home.join(".locust").join("previews");
    let deadline = Instant::now() + Duration::from_secs(60);
    let page = loop {
        if let Some(status) = app.0.try_wait().unwrap() {
            panic!("the app ended: {status}");
        }
        // Only a page that loaded, ran its scripts and read the graph sends its working copy.
        let working =
            PreviewLink::discover_in(&sessions).and_then(|link| link.working_graph().ok());
        if let Some(page) = working.filter(|w| w["source"] == "window") {
            break page;
        }
        assert!(Instant::now() < deadline, "the page did not load");
        std::thread::sleep(Duration::from_millis(100));
    };
    assert!(
        page["text"].as_str().unwrap().contains("window test"),
        "{page}"
    );
    assert_eq!(page["unsaved"], false, "{page}");

    drop(app);
    // On Windows the browser holds on to its files a little longer.
    let _ = fs::remove_dir_all(&home);
}
