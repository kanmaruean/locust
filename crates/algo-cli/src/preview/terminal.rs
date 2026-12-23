//! Terminals for the preview window: shells on pseudo-terminals (openpty on Unix, ConPTY on
//! Windows) that the page shows with xterm.js, so AI command-line tools such as Claude Code or
//! Codex can run beside the model.
//!
//! The page talks to its terminals with plain requests: it sends keystrokes and size changes as
//! POSTs and reads the output of all of them with one long poll (a GET that waits until any has
//! something new). A browser opens only six connections to a server, so a waiting request per
//! terminal would leave none for keystrokes or the rest of the page. Each terminal keeps its
//! recent output, so a reloaded page picks up where it was and a program keeps running while
//! the page is closed.

use std::collections::{BTreeMap, VecDeque};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, PoisonError};
use std::time::{Duration, Instant};

use portable_pty::{native_pty_system, ChildKiller, CommandBuilder, MasterPty, PtySize};

/// Most terminals open at once.
pub const MAX_TERMINALS: usize = 8;
/// Output kept per terminal for a page that (re)attaches, in bytes.
const KEEP_BYTES: usize = 2 * 1024 * 1024;
/// Most output bytes sent in one read, shared evenly among the terminals it asks for.
const MAX_READ_BYTES: usize = 1024 * 1024;
/// Largest size accepted, in rows or columns.
const MAX_DIMENSION: u16 = 1000;
/// After the program ends, output still in flight is waited for this long at most.
const EXIT_GRACE: Duration = Duration::from_millis(300);

/// What a new terminal runs and where.
#[derive(Debug, Clone)]
pub struct Spawn {
    /// Program and arguments; `None` runs the user's login shell.
    pub program: Option<Vec<String>>,
    pub cwd: PathBuf,
    /// Extra environment variables for the program.
    pub env: Vec<(String, String)>,
    pub cols: u16,
    pub rows: u16,
}

/// Output kept for one terminal, with absolute byte offsets.
struct Output {
    /// Offset of `bytes[0]` in everything the program wrote.
    start: u64,
    bytes: VecDeque<u8>,
    /// The program's exit code, once it ended (-1 when the system gave none).
    exit_code: Option<i64>,
    exited_at: Option<Instant>,
    /// The output pipe closed: everything the program wrote is in.
    reader_done: bool,
}

impl Output {
    fn end(&self) -> u64 {
        self.start + self.bytes.len() as u64
    }

    fn finished(&self) -> bool {
        self.exit_code.is_some()
            && (self.reader_done || self.exited_at.is_some_and(|t| t.elapsed() >= EXIT_GRACE))
    }

    /// The output from offset `since`, at most `max` bytes of it.
    fn chunk(&self, since: u64, max: usize) -> Chunk {
        let dropped = since < self.start;
        let from = since.clamp(self.start, self.end());
        let skip = (from - self.start) as usize;
        let take = (self.end() - from).min(max as u64) as usize;
        let next = from + take as u64;
        Chunk {
            bytes: self.bytes.range(skip..skip + take).copied().collect(),
            next,
            dropped,
            exit_code: if next == self.end() && self.finished() {
                self.exit_code
            } else {
                None
            },
        }
    }
}

/// Counts changes in any terminal (output, an exit, a close), so that one read can wait on
/// all the terminals it asks for.
#[derive(Default)]
struct Activity {
    count: Mutex<u64>,
    changed: Condvar,
}

impl Activity {
    fn bump(&self) {
        *lock(&self.count) += 1;
        self.changed.notify_all();
    }
}

struct Shared {
    output: Mutex<Output>,
    activity: Arc<Activity>,
}

struct Terminal {
    title: String,
    shared: Arc<Shared>,
    writer: Mutex<Box<dyn Write + Send>>,
    master: Mutex<Box<dyn MasterPty + Send>>,
    killer: Mutex<Box<dyn ChildKiller + Send + Sync>>,
}

impl Terminal {
    /// Stop the program if it still runs.
    fn end(&self) {
        if lock(&self.shared.output).exit_code.is_none() {
            let _ = lock(&self.killer).kill();
        }
    }
}

/// One read of a terminal's output.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Chunk {
    pub bytes: Vec<u8>,
    /// Offset to read from next.
    pub next: u64,
    /// Output older than the kept window was asked for; what is kept is sent instead.
    pub dropped: bool,
    /// The program ended with this code and all its output has been read.
    pub exit_code: Option<i64>,
}

/// A terminal as the page lists it.
#[derive(Debug, Clone, serde::Serialize)]
pub struct Listed {
    pub id: u64,
    pub title: String,
    pub exit_code: Option<i64>,
}

/// The open terminals.
#[derive(Default)]
pub struct Terminals {
    next_id: AtomicU64,
    open: Mutex<BTreeMap<u64, Arc<Terminal>>>,
    activity: Arc<Activity>,
    /// Set by [`Self::close_all`]: no terminal opens after it.
    closed: AtomicBool,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

fn clamp_size(cols: u16, rows: u16) -> PtySize {
    PtySize {
        rows: rows.clamp(2, MAX_DIMENSION),
        cols: cols.clamp(2, MAX_DIMENSION),
        pixel_width: 0,
        pixel_height: 0,
    }
}

impl Terminals {
    /// Start a program on a new pseudo-terminal and return its id.
    pub fn spawn(&self, spawn: Spawn) -> Result<u64, String> {
        if lock(&self.open).len() >= MAX_TERMINALS {
            return Err(format!(
                "at most {MAX_TERMINALS} terminals can be open at once; close one first"
            ));
        }
        let pair = native_pty_system()
            .openpty(clamp_size(spawn.cols, spawn.rows))
            .map_err(|e| format!("could not open a terminal: {e}"))?;
        let (mut cmd, title) = match &spawn.program {
            Some(argv) if !argv.is_empty() => {
                let mut cmd = CommandBuilder::new(&argv[0]);
                cmd.args(&argv[1..]);
                (cmd, program_name(&argv[0]))
            }
            _ => {
                let cmd = CommandBuilder::new_default_prog();
                (cmd, default_shell_name())
            }
        };
        cmd.cwd(&spawn.cwd);
        cmd.env("TERM", "xterm-256color");
        cmd.env("COLORTERM", "truecolor");
        for (k, v) in &spawn.env {
            cmd.env(k, v);
        }
        let mut child = pair
            .slave
            .spawn_command(cmd)
            .map_err(|e| format!("could not start '{title}': {e}"))?;
        // The program holds its own end now; keeping ours would hide the end of its output.
        drop(pair.slave);
        let reader = pair
            .master
            .try_clone_reader()
            .map_err(|e| format!("could not read the terminal: {e}"))?;
        let writer = pair
            .master
            .take_writer()
            .map_err(|e| format!("could not write to the terminal: {e}"))?;
        let killer = child.clone_killer();

        let shared = Arc::new(Shared {
            output: Mutex::new(Output {
                start: 0,
                bytes: VecDeque::new(),
                exit_code: None,
                exited_at: None,
                reader_done: false,
            }),
            activity: Arc::clone(&self.activity),
        });
        let id = self.next_id.fetch_add(1, Ordering::Relaxed) + 1;
        let terminal = Arc::new(Terminal {
            title,
            shared: Arc::clone(&shared),
            writer: Mutex::new(writer),
            master: Mutex::new(pair.master),
            killer: Mutex::new(killer),
        });

        let for_reader = Arc::clone(&shared);
        std::thread::spawn(move || read_output(reader, for_reader));
        let for_waiter = Arc::clone(&shared);
        std::thread::spawn(move || {
            let code = match child.wait() {
                Ok(status) => i64::from(status.exit_code()),
                Err(_) => -1,
            };
            let mut out = lock(&for_waiter.output);
            out.exit_code = Some(code);
            out.exited_at = Some(Instant::now());
            drop(out);
            for_waiter.activity.bump();
        });

        let mut open = lock(&self.open);
        // Under the lock `close_all` empties the list with, so none slips in behind it.
        if self.closed.load(Ordering::SeqCst) {
            terminal.end();
            return Err("the preview is closing".into());
        }
        open.insert(id, terminal);
        Ok(id)
    }

    fn get(&self, id: u64) -> Result<Arc<Terminal>, String> {
        lock(&self.open)
            .get(&id)
            .cloned()
            .ok_or_else(|| format!("there is no terminal {id}"))
    }

    /// The open terminals, oldest first.
    pub fn list(&self) -> Vec<Listed> {
        lock(&self.open)
            .iter()
            .map(|(id, t)| Listed {
                id: *id,
                title: t.title.clone(),
                exit_code: lock(&t.shared.output).exit_code,
            })
            .collect()
    }

    /// Send keystrokes (or pasted text) to the program.
    pub fn input(&self, id: u64, data: &[u8]) -> Result<(), String> {
        let terminal = self.get(id)?;
        let mut writer = lock(&terminal.writer);
        writer
            .write_all(data)
            .and_then(|()| writer.flush())
            .map_err(|e| format!("the terminal did not take the input: {e}"))
    }

    pub fn resize(&self, id: u64, cols: u16, rows: u16) -> Result<(), String> {
        let terminal = self.get(id)?;
        let master = lock(&terminal.master);
        master
            .resize(clamp_size(cols, rows))
            .map_err(|e| format!("could not resize the terminal: {e}"))
    }

    /// What is new in the terminals asked for, each given as `(id, offset to read from)`, waiting
    /// up to `wait` while nothing is. Only terminals with news come back: output, an exit with
    /// all output read, or `None` for one that is gone. Empty when the wait ran out.
    pub fn read(&self, wants: &[(u64, u64)], wait: Duration) -> Vec<(u64, Option<Chunk>)> {
        let wants: BTreeMap<u64, u64> = wants.iter().copied().collect();
        let max_bytes = MAX_READ_BYTES / wants.len().clamp(1, MAX_TERMINALS);
        let deadline = Instant::now() + wait;
        loop {
            // Taken before looking, so a change made while looking cuts the wait short.
            let seen = *lock(&self.activity.count);
            let mut news = Vec::new();
            let mut exit_in_flight = false;
            for (&id, &since) in &wants {
                let Ok(terminal) = self.get(id) else {
                    news.push((id, None));
                    continue;
                };
                let out = lock(&terminal.shared.output);
                if out.end() > since || out.finished() {
                    news.push((id, Some(out.chunk(since, max_bytes))));
                } else if out.exit_code.is_some() {
                    exit_in_flight = true;
                }
            }
            let now = Instant::now();
            if !news.is_empty() || now >= deadline {
                return news;
            }
            // While a program has ended but its last output may be in flight, look again soon.
            let step = if exit_in_flight {
                EXIT_GRACE.min(deadline - now)
            } else {
                deadline - now
            };
            let count = lock(&self.activity.count);
            if *count == seen {
                drop(
                    self.activity
                        .changed
                        .wait_timeout(count, step)
                        .unwrap_or_else(PoisonError::into_inner),
                );
            }
        }
    }

    /// Stop the program (if it still runs) and forget the terminal.
    pub fn close(&self, id: u64) -> Result<(), String> {
        let terminal = lock(&self.open)
            .remove(&id)
            .ok_or_else(|| format!("there is no terminal {id}"))?;
        terminal.end();
        self.activity.bump();
        Ok(())
    }

    /// Close every terminal and open no more.
    pub fn close_all(&self) {
        self.closed.store(true, Ordering::SeqCst);
        for terminal in std::mem::take(&mut *lock(&self.open)).into_values() {
            terminal.end();
        }
        self.activity.bump();
    }
}

impl Drop for Terminals {
    fn drop(&mut self) {
        let ids: Vec<u64> = lock(&self.open).keys().copied().collect();
        for id in ids {
            let _ = self.close(id);
        }
    }
}

fn read_output(mut reader: Box<dyn Read + Send>, shared: Arc<Shared>) {
    let mut buf = vec![0u8; 16 * 1024];
    loop {
        match reader.read(&mut buf) {
            Ok(0) | Err(_) => break,
            Ok(n) => {
                let mut out = lock(&shared.output);
                out.bytes.extend(&buf[..n]);
                let extra = out.bytes.len().saturating_sub(KEEP_BYTES);
                if extra > 0 {
                    out.bytes.drain(..extra);
                    out.start += extra as u64;
                }
                drop(out);
                shared.activity.bump();
            }
        }
    }
    lock(&shared.output).reader_done = true;
    shared.activity.bump();
}

fn program_name(program: &str) -> String {
    Path::new(program)
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| program.to_string())
}

fn default_shell_name() -> String {
    #[cfg(windows)]
    let shell = std::env::var("ComSpec").unwrap_or_else(|_| "cmd".into());
    #[cfg(not(windows))]
    let shell = std::env::var("SHELL").unwrap_or_else(|_| "sh".into());
    program_name(&shell)
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;

    /// A read of one terminal: an empty chunk when the wait runs out, `None` once it is gone.
    fn read_one(terms: &Terminals, id: u64, since: u64, wait: Duration) -> Option<Chunk> {
        match terms.read(&[(id, since)], wait).pop() {
            Some((got, news)) => {
                assert_eq!(got, id);
                news
            }
            None => Some(Chunk {
                bytes: Vec::new(),
                next: since,
                dropped: false,
                exit_code: None,
            }),
        }
    }

    fn read_until(terms: &Terminals, id: u64, needle: &str) -> (String, Chunk) {
        let mut text = String::new();
        let mut since = 0;
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            let chunk = read_one(terms, id, since, Duration::from_millis(500)).unwrap();
            text.push_str(&String::from_utf8_lossy(&chunk.bytes));
            since = chunk.next;
            if text.contains(needle) || chunk.exit_code.is_some() || Instant::now() > deadline {
                return (text, chunk);
            }
        }
    }

    fn sh(script: &str) -> Spawn {
        Spawn {
            program: Some(vec!["/bin/sh".into(), "-c".into(), script.into()]),
            cwd: std::env::temp_dir(),
            env: vec![("LOCUST_TEST_VAR".into(), "from-preview".into())],
            cols: 80,
            rows: 24,
        }
    }

    #[test]
    fn runs_a_program_takes_input_and_reports_its_exit() {
        let terms = Terminals::default();
        let id = terms
            .spawn(sh(
                "printf 'ready %s\\n' \"$LOCUST_TEST_VAR\"; read line; echo \"got $line\"; exit 3",
            ))
            .unwrap();
        let (text, _) = read_until(&terms, id, "ready");
        assert!(text.contains("ready from-preview"), "{text:?}");
        terms.input(id, b"hello\r").unwrap();
        let mut since = 0;
        let mut all = String::new();
        let deadline = Instant::now() + Duration::from_secs(10);
        let code = loop {
            let chunk = read_one(&terms, id, since, Duration::from_millis(500)).unwrap();
            all.push_str(&String::from_utf8_lossy(&chunk.bytes));
            since = chunk.next;
            if let Some(code) = chunk.exit_code {
                break code;
            }
            assert!(
                Instant::now() < deadline,
                "the program never ended: {all:?}"
            );
        };
        assert!(all.contains("got hello"), "{all:?}");
        assert_eq!(code, 3);
        assert_eq!(terms.list()[0].exit_code, Some(3));
        terms.close(id).unwrap();
        assert!(terms.list().is_empty());
        assert!(read_one(&terms, id, 0, Duration::ZERO).is_none());
    }

    #[test]
    fn resizes_and_waits_for_output() {
        let terms = Terminals::default();
        let id = terms.spawn(sh("read line; stty size; sleep 5")).unwrap();
        terms.resize(id, 120, 40).unwrap();
        // Nothing written yet: the read waits and comes back empty.
        let started = Instant::now();
        let chunk = read_one(&terms, id, 0, Duration::from_millis(200)).unwrap();
        assert!(chunk.bytes.is_empty() && chunk.exit_code.is_none());
        assert!(started.elapsed() >= Duration::from_millis(150));
        terms.input(id, b"\r").unwrap();
        let (text, _) = read_until(&terms, id, "40 120");
        assert!(text.contains("40 120"), "{text:?}");
        // Closing stops the program that still runs.
        terms.close(id).unwrap();
    }

    #[test]
    fn keeps_a_window_of_output_and_limits_the_count() {
        let terms = Terminals::default();
        // About 3 MB, more than is kept.
        let id = terms
            .spawn(sh("i=0; while [ $i -lt 30000 ]; do printf '%0100d\\n' $i; i=$((i+1)); done; echo DONE"))
            .unwrap();
        let deadline = Instant::now() + Duration::from_secs(30);
        loop {
            let chunk = read_one(&terms, id, u64::MAX / 2, Duration::from_millis(200)).unwrap();
            if chunk.exit_code.is_some() {
                break;
            }
            assert!(Instant::now() < deadline);
        }
        let chunk = read_one(&terms, id, 0, Duration::ZERO).unwrap();
        assert!(chunk.dropped);
        assert_eq!(chunk.bytes.len(), MAX_READ_BYTES);
        // The rest of the kept window follows, up to the end of the output.
        let rest = read_one(&terms, id, chunk.next, Duration::ZERO).unwrap();
        assert!(!rest.dropped);
        assert_eq!(
            rest.next - (chunk.next - MAX_READ_BYTES as u64),
            KEEP_BYTES as u64
        );
        assert!(rest.next > 3_000_000);
        assert!(String::from_utf8_lossy(&rest.bytes)
            .trim_end()
            .ends_with("DONE"));

        let mut ids = vec![id];
        while ids.len() < MAX_TERMINALS {
            ids.push(terms.spawn(sh("sleep 5")).unwrap());
        }
        let err = terms.spawn(sh("true")).unwrap_err();
        assert!(err.contains("at most"), "{err}");
        for id in ids {
            terms.close(id).unwrap();
        }
    }

    #[test]
    fn one_read_waits_on_every_terminal_it_asks_for() {
        let terms = Terminals::default();
        // `stty -echo` keeps the typed line out of the output, so each stays quiet until asked.
        let quiet = terms.spawn(sh("stty -echo; read line; sleep 5")).unwrap();
        let talks = terms
            .spawn(sh("stty -echo; read line; echo \"said $line\"; sleep 5"))
            .unwrap();
        // Skip whatever they wrote while starting.
        std::thread::sleep(Duration::from_millis(300));
        let mut since = BTreeMap::new();
        for (id, chunk) in terms.read(&[(quiet, 0), (talks, 0)], Duration::ZERO) {
            since.insert(id, chunk.unwrap().next);
        }
        let wants = [
            (quiet, since.get(&quiet).copied().unwrap_or(0)),
            (talks, since.get(&talks).copied().unwrap_or(0)),
        ];

        std::thread::scope(|s| {
            let waiting = s.spawn(|| {
                let started = Instant::now();
                (terms.read(&wants, Duration::from_secs(10)), started.elapsed())
            });
            std::thread::sleep(Duration::from_millis(300));
            terms.input(talks, b"hi\r").unwrap();
            let (news, waited) = waiting.join().unwrap();
            assert!(waited >= Duration::from_millis(250), "it did not wait: {waited:?}");
            assert!(waited < Duration::from_secs(5), "the output did not wake it: {waited:?}");
            let mut text = String::new();
            for (id, chunk) in &news {
                assert_eq!(*id, talks, "only the terminal that wrote has news: {news:?}");
                text.push_str(&String::from_utf8_lossy(&chunk.as_ref().unwrap().bytes));
            }
            assert!(text.contains("said") || read_until(&terms, talks, "said").0.contains("said"));

            // Closing a terminal wakes a read that waits on it, which reports it gone.
            let waiting = s.spawn(|| terms.read(&[(quiet, wants[0].1)], Duration::from_secs(10)));
            std::thread::sleep(Duration::from_millis(300));
            terms.close(quiet).unwrap();
            let news = waiting.join().unwrap();
            assert_eq!(news.len(), 1, "{news:?}");
            assert_eq!(news[0].0, quiet);
            assert!(news[0].1.is_none(), "{news:?}");
        });
        terms.close(talks).unwrap();
    }
}
