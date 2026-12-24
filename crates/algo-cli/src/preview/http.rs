//! A small HTTP/1.1 server for the preview window, on the standard library alone.
//!
//! It only ever listens on the loopback interface, answers one request per connection
//! (`Connection: close`), and refuses requests whose `Host` is not this machine, so a web page
//! elsewhere cannot reach it through DNS rebinding.

use std::collections::BTreeMap;
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{Shutdown, TcpStream};
use std::time::{Duration, Instant};

/// Largest request head (request line and headers) accepted, in bytes.
const MAX_HEAD_BYTES: usize = 64 * 1024;
/// Largest request body accepted, in bytes (a graph with inline script or text inputs).
pub const MAX_BODY_BYTES: usize = 64 * 1024 * 1024;
/// The path that takes the files of import nodes, and the largest body it accepts: such a file as
/// text in a `data:` URL, which is a third longer.
const FILES_PATH: &str = "/api/file";
const MAX_FILE_BODY_BYTES: usize = (crate::text_inputs::MAX_FILE_BYTES / 3 * 4) as usize + 64 * 1024;

#[derive(Debug, Clone)]
pub struct Request {
    pub method: String,
    /// The path without the query string.
    pub path: String,
    pub query: BTreeMap<String, String>,
    /// Header names in lower case.
    pub headers: BTreeMap<String, String>,
    pub body: Vec<u8>,
}

impl Request {
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers.get(name).map(String::as_str)
    }
}

#[derive(Debug, Clone)]
pub struct Response {
    pub status: u16,
    pub content_type: String,
    pub body: Vec<u8>,
    pub extra_headers: Vec<(String, String)>,
}

impl Response {
    pub fn new(status: u16, content_type: &str, body: impl Into<Vec<u8>>) -> Self {
        Self {
            status,
            content_type: content_type.to_string(),
            body: body.into(),
            extra_headers: Vec::new(),
        }
    }

    pub fn json(status: u16, value: &serde_json::Value) -> Self {
        Self::new(status, "application/json; charset=utf-8", serde_json::to_vec(value).unwrap_or_default())
    }

    pub fn error(status: u16, message: &str) -> Self {
        Self::json(status, &serde_json::json!({ "ok": false, "error": message }))
    }

    pub fn with_status(mut self, status: u16) -> Self {
        self.status = status;
        self
    }

    pub fn with_header(mut self, name: &str, value: &str) -> Self {
        self.extra_headers.push((name.to_string(), value.to_string()));
        self
    }
}

fn reason(status: u16) -> &'static str {
    match status {
        200 => "OK",
        204 => "No Content",
        400 => "Bad Request",
        401 => "Unauthorized",
        403 => "Forbidden",
        404 => "Not Found",
        405 => "Method Not Allowed",
        409 => "Conflict",
        413 => "Payload Too Large",
        415 => "Unsupported Media Type",
        422 => "Unprocessable Entity",
        431 => "Request Header Fields Too Large",
        503 => "Service Unavailable",
        _ => "Internal Server Error",
    }
}

/// Why a request could not be read. Each maps to an error response, except a closed connection.
#[derive(Debug)]
pub enum ReadError {
    Closed,
    Io,
    Bad(u16, String),
    /// The guard turned the request down from its head, before its body was read.
    Refused(Response),
}

/// Read one request from the stream.
#[cfg(test)]
pub fn read_request<R: Read>(stream: R) -> Result<Request, ReadError> {
    read_request_guarded(stream, |_| Ok(()))
}

/// Read one request from the stream. `guard` sees the request line and headers (with an empty
/// body) first, so a request it refuses never has its body allocated or read.
pub fn read_request_guarded<R, G>(stream: R, guard: G) -> Result<Request, ReadError>
where
    R: Read,
    G: FnOnce(&Request) -> Result<(), Response>,
{
    let mut reader = BufReader::new(stream);
    let mut head = Vec::new();
    loop {
        let mut line = Vec::new();
        let n = reader
            .by_ref()
            .take((MAX_HEAD_BYTES + 1 - head.len().min(MAX_HEAD_BYTES)) as u64)
            .read_until(b'\n', &mut line)
            .map_err(|_| ReadError::Io)?;
        if n == 0 {
            if head.is_empty() {
                return Err(ReadError::Closed);
            }
            return Err(ReadError::Bad(400, "request ended inside its headers".into()));
        }
        head.extend_from_slice(&line);
        if head.len() > MAX_HEAD_BYTES {
            return Err(ReadError::Bad(431, "request headers are too large".into()));
        }
        if line == b"\r\n" || line == b"\n" {
            break;
        }
    }
    let head = String::from_utf8(head).map_err(|_| ReadError::Bad(400, "request headers are not UTF-8".into()))?;
    let mut lines = head.lines();
    let request_line = lines.next().unwrap_or_default();
    let mut parts = request_line.split_whitespace();
    let (Some(method), Some(target), Some(version)) = (parts.next(), parts.next(), parts.next()) else {
        return Err(ReadError::Bad(400, format!("malformed request line '{request_line}'")));
    };
    if !version.starts_with("HTTP/1.") {
        return Err(ReadError::Bad(400, format!("unsupported protocol '{version}'")));
    }
    let mut headers = BTreeMap::new();
    for line in lines {
        if line.is_empty() {
            continue;
        }
        let Some((name, value)) = line.split_once(':') else {
            return Err(ReadError::Bad(400, format!("malformed header line '{line}'")));
        };
        headers.insert(name.trim().to_ascii_lowercase(), value.trim().to_string());
    }
    if headers.contains_key("transfer-encoding") {
        return Err(ReadError::Bad(400, "chunked request bodies are not supported".into()));
    }
    let length = match headers.get("content-length") {
        Some(raw) => raw
            .parse::<usize>()
            .map_err(|_| ReadError::Bad(400, format!("bad Content-Length '{raw}'")))?,
        None => 0,
    };
    let (path, query_str) = target.split_once('?').unwrap_or((target, ""));
    let most = if path == FILES_PATH { MAX_FILE_BODY_BYTES } else { MAX_BODY_BYTES };
    if length > most {
        return Err(ReadError::Bad(413, format!("request body is larger than {} MB", most >> 20)));
    }

    let query = query_str
        .split('&')
        .filter(|kv| !kv.is_empty())
        .map(|kv| {
            let (k, v) = kv.split_once('=').unwrap_or((kv, ""));
            (percent_decode(k, true), percent_decode(v, true))
        })
        .collect();
    let mut request = Request {
        method: method.to_string(),
        path: percent_decode(path, false),
        query,
        headers,
        body: Vec::new(),
    };
    guard(&request).map_err(ReadError::Refused)?;
    let mut body = vec![0u8; length];
    reader.read_exact(&mut body).map_err(|_| ReadError::Io)?;
    request.body = body;
    Ok(request)
}

/// Decode `%XX` escapes (two hex digits) and, in a query string (`plus_is_space`), `+` as a space.
fn percent_decode(raw: &str, plus_is_space: bool) -> String {
    let bytes = raw.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'%' if i + 2 < bytes.len()
                && bytes[i + 1].is_ascii_hexdigit()
                && bytes[i + 2].is_ascii_hexdigit() =>
            {
                let hex = std::str::from_utf8(&bytes[i + 1..i + 3]).expect("ASCII hex digits");
                out.push(u8::from_str_radix(hex, 16).expect("two hex digits"));
                i += 3;
                continue;
            }
            b'+' if plus_is_space => out.push(b' '),
            b => out.push(b),
        }
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// Write a response and close the exchange.
pub fn write_response<W: Write>(mut stream: W, response: &Response) -> io::Result<()> {
    let mut head = format!(
        "HTTP/1.1 {} {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nConnection: close\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nReferrer-Policy: no-referrer\r\n",
        response.status,
        reason(response.status),
        response.content_type,
        response.body.len()
    );
    for (name, value) in &response.extra_headers {
        head.push_str(&format!("{name}: {value}\r\n"));
    }
    head.push_str("\r\n");
    stream.write_all(head.as_bytes())?;
    stream.write_all(&response.body)?;
    stream.flush()
}

/// True when `host` (a `Host` header) names this machine on `port`. Browsers leave out port 80,
/// so a bare name (`localhost`, `[::1]`) counts as port 80.
pub fn is_local_host(host: &str, port: u16) -> bool {
    let (name, host_port) = if host.ends_with(']') || !host.contains(':') {
        (host, 80)
    } else {
        let Some((name, raw_port)) = host.rsplit_once(':') else {
            return false;
        };
        let Ok(p) = raw_port.parse::<u16>() else {
            return false;
        };
        (name, p)
    };
    host_port == port && matches!(name, "127.0.0.1" | "localhost" | "[::1]")
}

/// Most bytes read and thrown away after answering a request whose body was not read.
const MAX_DRAIN_BYTES: u64 = MAX_BODY_BYTES as u64;
/// Longest time spent on that.
const DRAIN_TIME: Duration = Duration::from_secs(2);

/// Handle one connection: read a request, check its `Host` and then `guard` before reading its
/// body, answer it with `handler`, close.
pub fn serve_connection<G, F>(stream: TcpStream, port: u16, guard: G, handler: F)
where
    G: FnOnce(&Request) -> Result<(), Response>,
    F: FnOnce(Request) -> Response,
{
    let _ = stream.set_read_timeout(Some(Duration::from_secs(30)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(30)));
    let reader = match stream.try_clone() {
        Ok(s) => s,
        Err(_) => return,
    };
    let checked = |request: &Request| {
        let host = request.header("host").unwrap_or_default();
        if !is_local_host(host, port) {
            return Err(Response::error(403, "this preview server only answers requests addressed to this machine"));
        }
        guard(request)
    };
    let (response, unread_body) = match read_request_guarded(reader, checked) {
        Ok(request) => (handler(request), false),
        Err(ReadError::Closed) | Err(ReadError::Io) => return,
        Err(ReadError::Bad(status, message)) => (Response::error(status, &message), true),
        Err(ReadError::Refused(response)) => (response, true),
    };
    let _ = write_response(&stream, &response);
    if unread_body {
        drain(&stream);
    }
}

/// After answering early, close the sending side and read what the client still sends for a
/// short while: closing with unread data makes the system reset the connection, which can
/// throw away the answer before the client reads it.
fn drain(mut stream: &TcpStream) {
    let _ = stream.shutdown(Shutdown::Write);
    let _ = stream.set_read_timeout(Some(Duration::from_millis(250)));
    let started = Instant::now();
    let mut buf = [0u8; 64 * 1024];
    let mut total = 0u64;
    while started.elapsed() < DRAIN_TIME && total < MAX_DRAIN_BYTES {
        match stream.read(&mut buf) {
            Ok(0) | Err(_) => break,
            Ok(n) => total += n as u64,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_request_with_body_and_query() {
        let raw = b"POST /api/export?format=glb&name=a%20b+c HTTP/1.1\r\nHost: 127.0.0.1:7878\r\nContent-Type: application/json\r\nContent-Length: 4\r\n\r\n{}\n\nEXTRA";
        let req = read_request(&raw[..]).unwrap();
        assert_eq!(req.method, "POST");
        assert_eq!(req.path, "/api/export");
        assert_eq!(req.query["format"], "glb");
        assert_eq!(req.query["name"], "a b c");
        assert_eq!(req.header("content-type"), Some("application/json"));
        assert_eq!(req.body, b"{}\n\n");
    }

    #[test]
    fn rejects_bad_requests() {
        assert!(matches!(read_request(&b""[..]), Err(ReadError::Closed)));
        assert!(matches!(read_request(&b"GET\r\n\r\n"[..]), Err(ReadError::Bad(400, _))));
        // Files of import nodes may be bigger than graphs. A body that never comes is another error.
        let of = |path: &str, length: usize| {
            read_request(format!("POST {path} HTTP/1.1\r\nContent-Length: {length}\r\n\r\n").as_bytes())
        };
        assert!(matches!(of("/", MAX_BODY_BYTES + 1), Err(ReadError::Bad(413, _))));
        assert!(matches!(of(FILES_PATH, MAX_BODY_BYTES + 1), Err(ReadError::Io)));
        assert!(matches!(of(FILES_PATH, MAX_FILE_BODY_BYTES + 1), Err(ReadError::Bad(413, _))));
        let long_head = format!("GET / HTTP/1.1\r\nX: {}\r\n\r\n", "a".repeat(MAX_HEAD_BYTES));
        assert!(matches!(read_request(long_head.as_bytes()), Err(ReadError::Bad(431, _))));
        let chunked = b"POST / HTTP/1.1\r\nTransfer-Encoding: chunked\r\n\r\n";
        assert!(matches!(read_request(&chunked[..]), Err(ReadError::Bad(400, _))));
    }

    #[test]
    fn guard_refuses_before_the_body_is_read() {
        // The body is declared but never sent: reading it would fail, so a refusal shows that
        // the guard ran first.
        let raw = b"POST /a+b HTTP/1.1\r\nHost: evil.example\r\nContent-Length: 1000000\r\n\r\n";
        let seen = std::cell::RefCell::new(String::new());
        let result = read_request_guarded(&raw[..], |req| {
            *seen.borrow_mut() = req.path.clone();
            assert!(req.body.is_empty());
            Err(Response::error(403, "no"))
        });
        assert!(matches!(result, Err(ReadError::Refused(r)) if r.status == 403));
        assert_eq!(*seen.borrow(), "/a+b");
        assert!(matches!(read_request(&raw[..]), Err(ReadError::Io)));
    }

    #[test]
    fn local_host_check() {
        assert!(is_local_host("127.0.0.1:7878", 7878));
        assert!(is_local_host("localhost:7878", 7878));
        assert!(is_local_host("[::1]:7878", 7878));
        assert!(!is_local_host("127.0.0.1:7879", 7878));
        assert!(!is_local_host("evil.example:7878", 7878));
        assert!(!is_local_host("127.0.0.1", 7878));
        assert!(!is_local_host("", 7878));
        assert!(!is_local_host("[::1]", 7878));
        // Browsers leave out the default port.
        assert!(is_local_host("127.0.0.1", 80));
        assert!(is_local_host("localhost", 80));
        assert!(is_local_host("[::1]", 80));
        assert!(is_local_host("[::1]:80", 80));
        assert!(!is_local_host("evil.example", 80));
    }

    #[test]
    fn percent_decoding() {
        assert_eq!(percent_decode("a%2Fb", false), "a/b");
        assert_eq!(percent_decode("a%2f", false), "a/");
        assert_eq!(percent_decode("100%", false), "100%");
        assert_eq!(percent_decode("%zz", false), "%zz");
        assert_eq!(percent_decode("%4", false), "%4");
        assert_eq!(percent_decode("%+F", false), "%+F");
        assert_eq!(percent_decode("%-1", false), "%-1");
        // `+` is a space only in a query string.
        assert_eq!(percent_decode("a+b", false), "a+b");
        assert_eq!(percent_decode("a+b", true), "a b");
    }
}
