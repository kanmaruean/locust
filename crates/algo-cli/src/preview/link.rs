//! How Locust's MCP server finds an open preview window and talks to it.
//!
//! A running `locust preview` is reachable by its loopback address and a random access token.
//! Programs started in the preview's own terminal get both as `LOCUST_PREVIEW_URL` and
//! `LOCUST_PREVIEW_TOKEN`. Because some AI tools start MCP servers with only a few environment
//! variables, the preview also writes them to a session file only this user can read, in
//! `~/.locust/previews/`; with no variables set, the MCP server uses the newest preview there
//! that answers. `LOCUST_PREVIEW=off` turns the link off.

use std::fs;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpStream};
use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime};

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

pub const ENV_URL: &str = "LOCUST_PREVIEW_URL";
pub const ENV_TOKEN: &str = "LOCUST_PREVIEW_TOKEN";
pub const ENV_SWITCH: &str = "LOCUST_PREVIEW";
/// The header that carries the access token.
pub const TOKEN_HEADER: &str = "x-locust-token";

/// What a session file holds.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SessionInfo {
    pub url: String,
    pub token: String,
    pub graph_path: String,
    pub pid: u32,
}

/// The folder for session files: `~/.locust/previews`.
pub fn sessions_dir() -> Option<PathBuf> {
    let home = std::env::var_os("HOME")
        .or_else(|| std::env::var_os("USERPROFILE"))
        .filter(|h| !h.is_empty())?;
    Some(PathBuf::from(home).join(".locust").join("previews"))
}

/// A session file written for as long as a preview runs.
pub struct SessionFile(PathBuf);

impl SessionFile {
    /// Write `info` into `dir`, readable by this user only (on Unix; on Windows the user's
    /// profile folder already is).
    pub fn write(dir: &Path, info: &SessionInfo, port: u16) -> std::io::Result<Self> {
        fs::create_dir_all(dir)?;
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            fs::set_permissions(dir, fs::Permissions::from_mode(0o700))?;
        }
        let path = dir.join(format!("preview-{port}.json"));
        let _ = fs::remove_file(&path);
        let mut options = fs::OpenOptions::new();
        options.write(true).create_new(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            options.mode(0o600);
        }
        let mut file = options.open(&path)?;
        file.write_all(
            serde_json::to_string_pretty(info)
                .unwrap_or_default()
                .as_bytes(),
        )?;
        Ok(Self(path))
    }
}

impl Drop for SessionFile {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

/// An open preview window's server.
#[derive(Debug, Clone)]
pub struct PreviewLink {
    pub port: u16,
    pub token: String,
}

/// A reply from the preview server.
#[derive(Debug)]
pub struct Reply {
    pub status: u16,
    pub body: Value,
}

impl PreviewLink {
    /// Parse `http://127.0.0.1:PORT[/]` (or localhost). Other hosts are refused: a preview only
    /// ever listens on this machine.
    pub fn from_url(url: &str, token: &str) -> Option<Self> {
        let rest = url.trim().strip_prefix("http://")?;
        let host_port = rest.split('/').next()?;
        let (host, port) = host_port.rsplit_once(':')?;
        if !matches!(host, "127.0.0.1" | "localhost") || token.is_empty() {
            return None;
        }
        Some(Self {
            port: port.parse().ok()?,
            token: token.to_string(),
        })
    }

    pub fn url(&self) -> String {
        format!("http://127.0.0.1:{}/", self.port)
    }

    /// Find the preview to use: from the environment, else the newest live session file.
    pub fn discover() -> Option<Self> {
        if std::env::var(ENV_SWITCH).is_ok_and(|v| {
            matches!(
                v.trim().to_ascii_lowercase().as_str(),
                "off" | "0" | "false" | "no"
            )
        }) {
            return None;
        }
        if let (Ok(url), Ok(token)) = (std::env::var(ENV_URL), std::env::var(ENV_TOKEN)) {
            return Self::from_url(&url, &token);
        }
        Self::discover_in(&sessions_dir()?)
    }

    /// The newest session in `dir` whose preview answers. Files of previews that are gone are
    /// removed.
    pub fn discover_in(dir: &Path) -> Option<Self> {
        let mut files: Vec<(SystemTime, PathBuf)> = fs::read_dir(dir)
            .ok()?
            .filter_map(Result::ok)
            .map(|e| e.path())
            .filter(|p| {
                p.file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|n| n.starts_with("preview-") && n.ends_with(".json"))
            })
            .map(|p| {
                (
                    fs::metadata(&p)
                        .and_then(|m| m.modified())
                        .unwrap_or(SystemTime::UNIX_EPOCH),
                    p,
                )
            })
            .collect();
        files.sort_by_key(|f| std::cmp::Reverse(f.0));
        for (_, path) in files {
            let Some(info) = fs::read_to_string(&path)
                .ok()
                .and_then(|t| serde_json::from_str::<SessionInfo>(&t).ok())
            else {
                continue;
            };
            let Some(link) = Self::from_url(&info.url, &info.token) else {
                continue;
            };
            match link.request("GET", "/api/ping", None) {
                Ok(reply) if reply.status == 200 => return Some(link),
                // Nothing listens there any more: the preview stopped without cleaning up.
                Err(LinkError::Unreachable) => {
                    let _ = fs::remove_file(&path);
                }
                _ => {}
            }
        }
        None
    }

    /// Send one request and read the JSON reply.
    pub fn request(
        &self,
        method: &str,
        path: &str,
        body: Option<&Value>,
    ) -> Result<Reply, LinkError> {
        let addr = SocketAddr::from((Ipv4Addr::LOCALHOST, self.port));
        let mut stream = TcpStream::connect_timeout(&addr, Duration::from_millis(500))
            .map_err(|_| LinkError::Unreachable)?;
        let _ = stream.set_read_timeout(Some(Duration::from_secs(30)));
        let _ = stream.set_write_timeout(Some(Duration::from_secs(30)));
        let body = body
            .map(|b| serde_json::to_vec(b).unwrap_or_default())
            .unwrap_or_default();
        let mut head = format!(
            "{method} {path} HTTP/1.1\r\nHost: 127.0.0.1:{}\r\n{TOKEN_HEADER}: {}\r\nConnection: close\r\n",
            self.port, self.token
        );
        if method == "POST" {
            head.push_str(&format!(
                "Content-Type: application/json\r\nContent-Length: {}\r\n",
                body.len()
            ));
        }
        head.push_str("\r\n");
        stream
            .write_all(head.as_bytes())
            .and_then(|()| stream.write_all(&body))
            .map_err(|e| LinkError::Failed(e.to_string()))?;
        let mut raw = Vec::new();
        stream
            .read_to_end(&mut raw)
            .map_err(|e| LinkError::Failed(e.to_string()))?;
        let split = raw
            .windows(4)
            .position(|w| w == b"\r\n\r\n")
            .ok_or_else(|| LinkError::Failed("the preview sent a malformed reply".into()))?;
        let head = String::from_utf8_lossy(&raw[..split]);
        let status = head
            .split_whitespace()
            .nth(1)
            .and_then(|s| s.parse::<u16>().ok())
            .ok_or_else(|| LinkError::Failed("the preview sent a malformed reply".into()))?;
        let body = serde_json::from_slice(&raw[split + 4..]).unwrap_or_else(|_| json!({}));
        Ok(Reply { status, body })
    }

    fn ok_body(reply: Reply) -> Result<Value, String> {
        if reply.status == 200 && reply.body.get("ok").and_then(Value::as_bool) != Some(false) {
            Ok(reply.body)
        } else {
            Err(reply
                .body
                .get("error")
                .and_then(Value::as_str)
                .map(str::to_string)
                .unwrap_or_else(|| format!("the preview answered with status {}", reply.status)))
        }
    }

    /// The graph the window shows (with the user's unsaved edits), or the file's when no window
    /// has reported one.
    pub fn working_graph(&self) -> Result<Value, String> {
        Self::ok_body(
            self.request("GET", "/api/working", None)
                .map_err(|e| e.to_string())?,
        )
    }

    /// Show a graph in the window, as an edit the user can undo or save.
    pub fn show_graph(
        &self,
        graph_text: &str,
        source: &str,
        note: Option<&str>,
    ) -> Result<Value, String> {
        let body = json!({ "graph_text": graph_text, "source": source, "note": note });
        Self::ok_body(
            self.request("POST", "/api/push", Some(&body))
                .map_err(|e| e.to_string())?,
        )
    }
}

#[derive(Debug)]
pub enum LinkError {
    /// Nothing listens on the port.
    Unreachable,
    Failed(String),
}

impl std::fmt::Display for LinkError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            LinkError::Unreachable => write!(f, "the preview is not running any more"),
            LinkError::Failed(e) => write!(f, "could not reach the preview: {e}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_only_loopback_urls() {
        let link = PreviewLink::from_url("http://127.0.0.1:7878/", "t").unwrap();
        assert_eq!((link.port, link.token.as_str()), (7878, "t"));
        assert!(PreviewLink::from_url("http://localhost:9000", "t").is_some());
        assert!(PreviewLink::from_url("http://example.com:7878/", "t").is_none());
        assert!(PreviewLink::from_url("https://127.0.0.1:7878/", "t").is_none());
        assert!(PreviewLink::from_url("http://127.0.0.1:7878/", "").is_none());
        assert!(PreviewLink::from_url("http://127.0.0.1:notaport/", "t").is_none());
    }
}
