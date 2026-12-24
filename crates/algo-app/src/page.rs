//! How the app and the pages in its windows talk.
//!
//! A page sends JSON messages (`tellWindow` in `app.js`, `tell` in `start.html`). The app calls
//! the functions of `locustWindow` in `app.js`.

use serde::Deserialize;

/// What a page tells the app.
#[derive(Debug, PartialEq, Deserialize)]
#[serde(tag = "kind", rename_all = "kebab-case")]
pub enum Message {
    /// The graph now has unsaved edits, or none any more.
    Edited {
        unsaved: bool,
    },
    /// A save asked for by `locustWindow.saveAndClose()` ended, and may have failed.
    SaveFinished {
        unsaved: bool,
    },
    /// The download that follows is an export with this file name.
    Export {
        name: String,
    },
    /// A shortcut was pressed in the page (see [`shortcut_script`]): the menu item it stands for.
    Menu {
        id: String,
    },
    /// The buttons of the start page.
    New,
    Open,
    Recent {
        index: usize,
    },
}

impl Message {
    pub fn parse(text: &str) -> Option<Self> {
        serde_json::from_str(text).ok()
    }
}

/// Menu items that call a function of the page: their id is this and then the call.
pub const PAGE_ITEM: &str = "page:";

/// A menu item: its title, the call it makes on `locustWindow`, and its shortcut.
pub type PageItem = (&'static str, &'static str, Option<&'static str>);

pub const UNDO: PageItem = ("Undo", "undo()", Some("CmdOrCtrl+Z"));
pub const REDO: PageItem = ("Redo", "redo()", Some("CmdOrCtrl+Shift+Z"));
pub const SAVE: PageItem = ("Save", "save()", Some("CmdOrCtrl+S"));
pub const RUN: PageItem = ("Run Graph", "run()", Some("CmdOrCtrl+R"));
pub const TERMINAL: PageItem = ("Terminal", "terminal()", Some("Ctrl+`"));
pub const CENTERS: [PageItem; 3] = [
    ("Model", "center('model')", Some("CmdOrCtrl+1")),
    ("Model and Graph", "center('split')", Some("CmdOrCtrl+2")),
    ("Graph", "center('graph')", Some("CmdOrCtrl+3")),
];
pub const VIEWS: [PageItem; 5] = [
    ("Fit Model", "view('fit')", None),
    ("Perspective", "view('persp')", None),
    ("Top", "view('top')", None),
    ("Front", "view('front')", None),
    ("Right", "view('right')", None),
];
pub const EXPORTS: [PageItem; 9] = [
    ("GLB…", "exportAs('glb')", None),
    ("STEP…", "exportAs('step')", None),
    ("STL…", "exportAs('stl')", None),
    ("OBJ…", "exportAs('obj')", None),
    ("DXF Drawing…", "exportAs('dxf')", None),
    ("SVG Drawing…", "exportAs('svg')", None),
    ("PDF Drawing…", "exportAs('pdf')", None),
    ("IFC Building…", "exportAs('ifc')", None),
    ("CSV Lists…", "exportAs('csv')", None),
];
/// Saves, then answers with [`Message::SaveFinished`].
pub const SAVE_AND_CLOSE: &str = "saveAndClose()";

/// The script that makes a call on `locustWindow`, or nothing while the page still loads.
pub fn script(call: &str) -> String {
    format!("window.locustWindow && locustWindow.{call};")
}

/// Shortcuts for the page to catch where the menus cannot (see `platform`). Save, undo and redo are
/// missing: the page has those itself, in browsers too.
const PAGE_SHORTCUTS: [(&str, &str); 9] = [
    ("n", "new"),
    ("o", "open"),
    ("w", "close"),
    ("q", "quit"),
    ("r", "page:run()"),
    ("`", "page:terminal()"),
    ("1", "page:center('model')"),
    ("2", "page:center('split')"),
    ("3", "page:center('graph')"),
];

/// Runs in the page before its own scripts: Ctrl with one of the keys above does what the menu
/// item does. The terminal is a page of its own inside this one, so its keys never get here.
/// WebView2 runs the script in that page too, which has to leave the keys alone.
pub fn shortcut_script() -> String {
    let keys: std::collections::BTreeMap<_, _> = PAGE_SHORTCUTS.into_iter().collect();
    format!(
        "if (self === top) {{ const keys = {}; addEventListener('keydown', (e) => {{ \
         const id = e.ctrlKey && !e.shiftKey && !e.altKey && !e.metaKey && keys[window.keyOf ? keyOf(e) : e.key.toLowerCase()]; \
         if (id) {{ e.preventDefault(); e.stopPropagation(); window.ipc.postMessage(JSON.stringify({{ kind: 'menu', id }})); }} \
         }}, true); }}",
        serde_json::to_string(&keys).unwrap_or_default()
    )
}

/// May a window go to this address? Only its own page and the files the page makes itself.
pub fn may_open(url: &str, own: &str) -> bool {
    let own = own.trim_end_matches('/');
    let at = url.strip_prefix("blob:").unwrap_or(url);
    url == "about:blank"
        || at
            .strip_prefix(own)
            .is_some_and(|rest| rest.is_empty() || rest.starts_with('/'))
}

/// May a web view load this address? WebView2 gives a page that comes as text (the start page, whose
/// own address is `about:blank`) a `data:` address while it loads. Only the app can open one: the
/// browser stops a page that tries to go to a `data:` address.
pub fn may_load(url: &str, own: &str) -> bool {
    may_open(url, own)
        || (cfg!(windows) && own == "about:blank" && url.starts_with("data:text/html"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_messages_pages_send() {
        assert_eq!(
            Message::parse(r#"{"kind":"edited","unsaved":true}"#),
            Some(Message::Edited { unsaved: true })
        );
        assert_eq!(
            Message::parse(r#"{"kind":"save-finished","unsaved":false}"#),
            Some(Message::SaveFinished { unsaved: false })
        );
        assert_eq!(
            Message::parse(r#"{"kind":"recent","index":2}"#),
            Some(Message::Recent { index: 2 })
        );
        assert_eq!(Message::parse(r#"{"kind":"new"}"#), Some(Message::New));
        assert_eq!(
            Message::parse(r#"{"kind":"menu","id":"new"}"#),
            Some(Message::Menu { id: "new".into() })
        );
        assert_eq!(Message::parse(r#"{"kind":"rm"}"#), None);
        assert_eq!(Message::parse("hello"), None);
    }

    /// The menus call functions by name, so a renamed one in the page has to fail here.
    #[test]
    fn the_page_has_every_function_the_menus_call() {
        let js = include_str!("../../algo-cli/src/preview/ui/app.js");
        let start = js
            .find("window.locustWindow = {")
            .expect("the page's functions for the app");
        let functions = &js[start..start + js[start..].find("\n};").unwrap()];
        let items = [UNDO, REDO, SAVE, RUN, TERMINAL]
            .into_iter()
            .chain(CENTERS)
            .chain(VIEWS)
            .chain(EXPORTS);
        for call in items.map(|(_, call, _)| call).chain([SAVE_AND_CLOSE]) {
            let name = &call[..=call.find('(').unwrap()];
            assert!(
                functions.lines().any(|l| l
                    .trim_start()
                    .trim_start_matches("async ")
                    .starts_with(name)),
                "{name} is missing"
            );
        }
        let html = include_str!("../../algo-cli/src/preview/ui/index.html");
        for (_, call, _) in EXPORTS.into_iter().chain(CENTERS).chain(VIEWS) {
            let value = call.split('\'').nth(1).unwrap();
            assert!(
                html.contains(&format!("=\"{value}\"")),
                "the page has no {value}"
            );
        }
    }

    /// Every shortcut of a menu item on the page works in the page too, one way or the other.
    #[test]
    fn page_shortcuts_match_the_menus() {
        let own = [SAVE, UNDO, REDO].map(|(_, call, _)| call);
        for (_, call, keys) in [UNDO, REDO, SAVE, RUN, TERMINAL].into_iter().chain(CENTERS) {
            let key = keys.unwrap().rsplit('+').next().unwrap().to_lowercase();
            let caught = PAGE_SHORTCUTS.contains(&(key.as_str(), &format!("{PAGE_ITEM}{call}")));
            assert!(caught != own.contains(&call), "{call}");
        }
        assert!(shortcut_script().contains(r#""w":"close""#));
    }

    #[test]
    fn windows_stay_on_their_own_page() {
        let own = "http://127.0.0.1:7878/";
        for url in [
            "http://127.0.0.1:7878/?token=1",
            "http://127.0.0.1:7878",
            "blob:http://127.0.0.1:7878/ab",
            "about:blank",
        ] {
            assert!(may_open(url, own), "{url}");
        }
        for url in [
            "http://127.0.0.1:78781/",
            "http://127.0.0.1:7879/",
            "https://example.com/",
            "file:///etc/passwd",
            "blob:null/ab",
        ] {
            assert!(!may_open(url, own), "{url}");
        }
    }

    #[test]
    fn only_the_start_page_loads_from_text() {
        let text = "data:text/html;charset=utf-8;base64,PGI+";
        assert_eq!(may_load(text, "about:blank"), cfg!(windows));
        assert!(!may_load(text, "http://127.0.0.1:7878/"));
        assert!(!may_open(text, "about:blank"));
    }
}
