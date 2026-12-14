//! Live updates for the preview window: graphs pushed by an AI through Locust's MCP server
//! (`preview_show_graph`, or `eval_graph` / `render_graph` while a preview is open) reach the
//! page through a long poll, and the page reports the graph it shows, so the AI can read the
//! user's unsaved edits (`preview_get_graph`).

use std::sync::{Condvar, Mutex, PoisonError};
use std::time::{Duration, Instant};

use serde::Serialize;

/// A graph sent to the window from outside it.
#[derive(Debug, Clone, Serialize)]
pub struct Pushed {
    pub seq: u64,
    /// The graph JSON as sent.
    pub graph_text: String,
    /// Who sent it, e.g. "mcp".
    pub source: String,
    /// A short note to show with it, e.g. what changed.
    pub note: Option<String>,
}

/// The graph the window shows, as it last reported it.
#[derive(Debug, Clone, Serialize)]
pub struct Working {
    pub text: String,
    /// It has edits the file does not have.
    pub unsaved: bool,
}

#[derive(Default)]
struct Inner {
    seq: u64,
    last: Option<Pushed>,
    working: Option<Working>,
    /// Long polls waiting now.
    waiting: usize,
    last_poll: Option<Instant>,
}

#[derive(Default)]
pub struct Live {
    inner: Mutex<Inner>,
    changed: Condvar,
}

/// How recently a page must have asked for updates to count as open.
const PAGE_OPEN_WINDOW: Duration = Duration::from_secs(40);

impl Live {
    fn lock(&self) -> std::sync::MutexGuard<'_, Inner> {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Send a graph to every open window; returns its sequence number.
    pub fn push(&self, graph_text: String, source: String, note: Option<String>) -> u64 {
        let mut inner = self.lock();
        inner.seq += 1;
        let seq = inner.seq;
        inner.last = Some(Pushed {
            seq,
            graph_text,
            source,
            note,
        });
        drop(inner);
        self.changed.notify_all();
        seq
    }

    /// The newest push after `since`, waiting up to `wait` for one. `None` for `since` answers
    /// at once with no graph: a page asks that way first, to learn where the sequence stands.
    pub fn wait_after(&self, since: Option<u64>, wait: Duration) -> (u64, Option<Pushed>) {
        let mut inner = self.lock();
        inner.last_poll = Some(Instant::now());
        let Some(since) = since else {
            return (inner.seq, None);
        };
        let deadline = Instant::now() + wait;
        inner.waiting += 1;
        while inner.seq <= since {
            let now = Instant::now();
            if now >= deadline {
                break;
            }
            inner = self
                .changed
                .wait_timeout(inner, deadline - now)
                .unwrap_or_else(PoisonError::into_inner)
                .0;
        }
        inner.waiting -= 1;
        inner.last_poll = Some(Instant::now());
        let pushed = inner.last.clone().filter(|p| p.seq > since);
        (inner.seq, pushed)
    }

    /// A page is waiting for updates now, or asked for some a moment ago.
    pub fn page_open(&self) -> bool {
        let inner = self.lock();
        inner.waiting > 0
            || inner
                .last_poll
                .is_some_and(|t| t.elapsed() < PAGE_OPEN_WINDOW)
    }

    pub fn set_working(&self, working: Working) {
        self.lock().working = Some(working);
    }

    pub fn working(&self) -> Option<Working> {
        self.lock().working.clone()
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;

    #[test]
    fn a_waiting_page_gets_the_next_push() {
        let live = Arc::new(Live::default());
        let (seq, none) = live.wait_after(None, Duration::ZERO);
        assert_eq!((seq, none.is_none()), (0, true));
        assert!(live.page_open());

        let waiter = {
            let live = Arc::clone(&live);
            std::thread::spawn(move || live.wait_after(Some(0), Duration::from_secs(10)))
        };
        std::thread::sleep(Duration::from_millis(50));
        live.push("{\"nodes\":[]}".into(), "mcp".into(), Some("first".into()));
        let (seq, pushed) = waiter.join().unwrap();
        let pushed = pushed.unwrap();
        assert_eq!(
            (seq, pushed.seq, pushed.note.as_deref()),
            (1, 1, Some("first"))
        );

        // Nothing newer: the wait runs out with no graph.
        let (seq, pushed) = live.wait_after(Some(1), Duration::from_millis(30));
        assert_eq!((seq, pushed.is_none()), (1, true));
        // A page that fell behind gets the newest graph only.
        live.push("a".into(), "mcp".into(), None);
        live.push("b".into(), "mcp".into(), None);
        let (seq, pushed) = live.wait_after(Some(1), Duration::ZERO);
        assert_eq!((seq, pushed.unwrap().graph_text.as_str()), (3, "b"));
    }
}
