//! `locust preview`: a local browser window to look over a graph's model and edit its inputs
//! before finalizing it.
//!
//! A small server on the loopback interface serves the page (HTML, CSS and a WebGL viewer, all
//! compiled into the binary, nothing fetched from the internet) and a JSON API that evaluates the
//! graph as the user edits it, saves it back to its file, and exports the geometry.

pub mod http;
pub mod scene;

use std::fs::{self, File, OpenOptions};
use std::hash::{DefaultHasher, Hasher};
use std::io::{self, Write};
use std::net::{Ipv4Addr, TcpListener};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Instant, UNIX_EPOCH};

use algo_core::{DataTree, Value};
use algo_graph::{Endpoint, EvalOutput, GraphDoc, GraphError, NodeRegistry, evaluate};
use serde::Deserialize;
use serde_json::{Value as JsonValue, json};

use self::http::{Request, Response};
use self::scene::{Budget, Layer, build_layer};
use crate::export_io::{ExportKind, export_eval_output_bytes};
use crate::text_inputs;

const INDEX_HTML: &str = include_str!("ui/index.html");
const APP_JS: &str = include_str!("ui/app.js");
const STYLE_CSS: &str = include_str!("ui/style.css");

/// The port tried first when none is given; the next few are tried if it is taken.
pub const DEFAULT_PORT: u16 = 7878;
const PORTS_TO_TRY: u16 = 20;
/// Most connections answered at once; more are closed straight away.
const MAX_CONNECTIONS: usize = 64;
/// Most node outputs a client may ask to preview on top of the declared outputs.
const MAX_PREVIEW_ENDPOINTS: usize = 256;

/// Everything the request handlers share.
pub struct PreviewState {
    pub graph_path: PathBuf,
    /// `(endpoint, text)` files loaded with `--text`, injected into every evaluation.
    pub texts: Vec<(String, String)>,
    pub registry: NodeRegistry,
    pub port: u16,
    /// Held from a save's stamp check to its rename, so overlapping saves run one at a time.
    save_lock: Mutex<()>,
}

impl PreviewState {
    pub fn new(graph_path: PathBuf, texts: Vec<(String, String)>, registry: NodeRegistry, port: u16) -> Self {
        Self { graph_path, texts, registry, port, save_lock: Mutex::new(()) }
    }
}

/// Options of the `preview` command.
pub struct PreviewOptions {
    pub graph: PathBuf,
    pub text: Vec<String>,
    pub port: Option<u16>,
    pub open_browser: bool,
}

/// Bind the server, print its address, open the browser and serve until the process stops.
pub fn run(options: PreviewOptions, registry: NodeRegistry) -> Result<(), String> {
    if options.graph == Path::new("-") {
        return Err("preview needs a graph file to read and save, not stdin".into());
    }
    // Read the graph once up front, so a typo in the path fails here and not in the browser.
    let raw = fs::read_to_string(&options.graph)
        .map_err(|e| format!("failed to read '{}': {e}", options.graph.display()))?;
    serde_json::from_str::<GraphDoc>(&raw).map_err(|e| format!("failed to parse graph JSON: {e}"))?;
    let specs = options
        .text
        .iter()
        .map(|raw| text_inputs::parse_spec(raw))
        .collect::<Result<Vec<_>, _>>()?;
    let texts = text_inputs::load_texts(&specs)?;

    let listener = bind(options.port)?;
    let port = listener.local_addr().map_err(|e| e.to_string())?.port();
    let state = Arc::new(PreviewState::new(options.graph.clone(), texts, registry, port));
    let url = format!("http://127.0.0.1:{port}/");
    println!("Locust preview of '{}' at {url}", options.graph.display());
    println!("Edits are saved to the graph file only when you press Save. Press Ctrl+C to stop.");
    if options.open_browser {
        open_browser(&url);
    }
    serve(listener, state);
    Ok(())
}

fn bind(port: Option<u16>) -> Result<TcpListener, String> {
    if let Some(port) = port {
        return TcpListener::bind((Ipv4Addr::LOCALHOST, port))
            .map_err(|e| format!("cannot listen on 127.0.0.1:{port}: {e}"));
    }
    for port in DEFAULT_PORT..DEFAULT_PORT + PORTS_TO_TRY {
        if let Ok(listener) = TcpListener::bind((Ipv4Addr::LOCALHOST, port)) {
            return Ok(listener);
        }
    }
    TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).map_err(|e| format!("cannot listen on 127.0.0.1: {e}"))
}

/// Accept connections forever, answering each on its own thread, at most
/// [`MAX_CONNECTIONS`] at a time.
pub fn serve(listener: TcpListener, state: Arc<PreviewState>) {
    let open = Arc::new(AtomicUsize::new(0));
    for stream in listener.incoming() {
        let Ok(stream) = stream else { continue };
        if open.fetch_add(1, Ordering::SeqCst) >= MAX_CONNECTIONS {
            open.fetch_sub(1, Ordering::SeqCst);
            drop(stream);
            continue;
        }
        let state = Arc::clone(&state);
        let slot = ConnectionSlot(Arc::clone(&open));
        std::thread::spawn(move || {
            let _slot = slot;
            let port = state.port;
            http::serve_connection(stream, port, |req| guard(&state, req), |req| handle(&state, req));
        });
    }
}

/// One of the [`MAX_CONNECTIONS`] slots, given back when its thread ends, even by a panic:
/// otherwise every panicking request would use one up for good, until the server refused all.
struct ConnectionSlot(Arc<AtomicUsize>);

impl Drop for ConnectionSlot {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::SeqCst);
    }
}

/// Checks made from a request's head, before its body is read.
fn guard(state: &PreviewState, req: &Request) -> Result<(), Response> {
    if req.method == "POST" { check_post(state, req) } else { Ok(()) }
}

fn open_browser(url: &str) {
    #[cfg(target_os = "macos")]
    let mut cmd = std::process::Command::new("open");
    #[cfg(target_os = "windows")]
    let mut cmd = {
        let mut c = std::process::Command::new("cmd");
        c.args(["/C", "start", ""]);
        c
    };
    #[cfg(not(any(target_os = "macos", target_os = "windows")))]
    let mut cmd = std::process::Command::new("xdg-open");
    cmd.arg(url)
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null());
    if cmd.spawn().is_err() {
        println!("Open {url} in your browser.");
    }
}

/// Route one request.
pub fn handle(state: &PreviewState, req: Request) -> Response {
    match (req.method.as_str(), req.path.as_str()) {
        ("GET", "/") | ("GET", "/index.html") => html_page(),
        ("GET", "/app.js") => Response::new(200, "text/javascript; charset=utf-8", APP_JS),
        ("GET", "/style.css") => Response::new(200, "text/css; charset=utf-8", STYLE_CSS),
        ("GET", "/favicon.ico") => Response::new(204, "text/plain", ""),
        ("GET", "/api/state") => api_state(state),
        ("GET", "/api/stamp") => Response::json(200, &json!({ "ok": true, "stamp": file_stamp(&state.graph_path) })),
        ("POST", path @ ("/api/eval" | "/api/save" | "/api/export")) => {
            if let Err(resp) = check_post(state, &req) {
                return resp;
            }
            match path {
                "/api/eval" => api_eval(state, &req),
                "/api/save" => api_save(state, &req),
                _ => api_export(state, &req),
            }
        }
        (_, "/" | "/index.html" | "/app.js" | "/style.css" | "/api/state" | "/api/stamp") => {
            Response::error(405, "method not allowed")
        }
        (_, "/api/eval" | "/api/save" | "/api/export") => Response::error(405, "method not allowed"),
        _ => Response::error(404, "not found"),
    }
}

fn html_page() -> Response {
    Response::new(200, "text/html; charset=utf-8", INDEX_HTML).with_header(
        "Content-Security-Policy",
        "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self' data: blob:; connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'",
    )
}

/// A POST must carry JSON (which a page on another site cannot send without asking first) and,
/// when the browser names its origin, come from this page.
fn check_post(state: &PreviewState, req: &Request) -> Result<(), Response> {
    let is_json = req
        .header("content-type")
        .is_some_and(|ct| ct.split(';').next().unwrap_or("").trim().eq_ignore_ascii_case("application/json"));
    if !is_json {
        return Err(Response::error(415, "requests must be sent as application/json"));
    }
    if let Some(origin) = req.header("origin") {
        // Browsers leave out port 80 in the origin.
        let ok = ["127.0.0.1", "localhost", "[::1]"].iter().any(|h| {
            origin == format!("http://{h}:{}", state.port) || (state.port == 80 && origin == format!("http://{h}"))
        });
        if !ok {
            return Err(Response::error(403, "requests must come from the preview page"));
        }
    }
    Ok(())
}

/// Identifies the file's current contents (modified time, size and a hash of the bytes), to
/// notice changes on disk. The hash catches an edit that keeps the size within a coarse
/// modified-time step (2 s on FAT, 1 s on some network shares).
pub fn file_stamp(path: &Path) -> Option<String> {
    let meta = fs::metadata(path).ok()?;
    let modified = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map_or(0, |d| d.as_nanos());
    let bytes = fs::read(path).ok()?;
    let mut hasher = DefaultHasher::new();
    hasher.write(&bytes);
    Some(format!("{modified}-{}-{:016x}", bytes.len(), hasher.finish()))
}

fn api_state(state: &PreviewState) -> Response {
    let text = match fs::read_to_string(&state.graph_path) {
        Ok(t) => t,
        Err(e) => return Response::error(500, &format!("failed to read '{}': {e}", state.graph_path.display())),
    };
    let file_name = state
        .graph_path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default();
    Response::json(
        200,
        &json!({
            "ok": true,
            "path": state.graph_path.display().to_string(),
            "file_name": file_name,
            "text": text,
            "stamp": file_stamp(&state.graph_path),
            "catalog": state.registry.catalog(),
            "text_inputs": state.texts.iter().map(|(ep, t)| json!({ "endpoint": ep, "bytes": t.len() })).collect::<Vec<_>>(),
        }),
    )
}

#[derive(Deserialize)]
struct EvalRequest {
    graph: JsonValue,
    #[serde(default)]
    preview: Vec<String>,
}

/// Parse a graph sent by the page and load the `--text` files into it.
fn parse_graph(state: &PreviewState, graph: JsonValue) -> Result<GraphDoc, Response> {
    let mut doc: GraphDoc = serde_json::from_value(graph)
        .map_err(|e| Response::json(200, &json!({ "ok": false, "error": format!("the graph is not valid: {e}") })))?;
    text_inputs::inject_loaded(&mut doc, &state.texts)
        .map_err(|e| Response::json(200, &json!({ "ok": false, "error": e })))?;
    Ok(doc)
}

fn eval_error_json(err: &GraphError) -> JsonValue {
    match err {
        GraphError::Validation(report) => json!({
            "ok": false,
            "error": "the graph has problems to fix before it can run",
            "issues": report.issues,
        }),
        GraphError::Eval { node_id, op, message } => json!({
            "ok": false,
            "error": format!("node '{node_id}' ({op}) could not run"),
            "node_id": node_id,
            "op": op,
            "message": message,
        }),
        other => json!({ "ok": false, "error": other.to_string() }),
    }
}

fn api_eval(state: &PreviewState, req: &Request) -> Response {
    let body: EvalRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    let mut doc = match parse_graph(state, body.graph) {
        Ok(d) => d,
        Err(resp) => return resp,
    };

    // Node outputs the user turned on in the window, on top of the declared outputs.
    let mut notes = Vec::new();
    let mut previews: Vec<String> = Vec::new();
    for raw in body.preview.into_iter().take(MAX_PREVIEW_ENDPOINTS) {
        // The port is checked too: once previewed endpoints join the declared outputs, one the
        // node no longer has (its op changed on disk) would fail the whole graph's validation.
        let known = Endpoint::parse(&raw).is_some_and(|ep| {
            doc.nodes.iter().any(|n| {
                n.id == ep.node_id
                    && state
                        .registry
                        .get(&n.op)
                        .is_some_and(|op| op.meta().outputs.iter().any(|p| p.name == ep.port))
            })
        });
        if !known {
            notes.push(format!("'{raw}' is not a node output in this graph, so it is not shown"));
        } else if !previews.contains(&raw) && !doc.outputs.contains(&raw) {
            previews.push(raw);
        }
    }
    let declared = doc.outputs.clone();
    // With declared outputs only the nodes they need run, so the previewed ones join them for
    // this run. Without, every node runs already.
    if !declared.is_empty() {
        doc.outputs.extend(previews.iter().cloned());
    }

    let started = Instant::now();
    let result = evaluate(&doc, &state.registry);
    let eval_ms = started.elapsed().as_secs_f64() * 1000.0;
    let out = match result {
        Ok(out) => out,
        Err(err) => {
            let mut payload = eval_error_json(&err);
            payload["eval_ms"] = json!(eval_ms);
            return Response::json(200, &payload);
        }
    };

    let declared_outputs: Vec<(String, DataTree<Value>)> = if declared.is_empty() {
        out.outputs.clone()
    } else {
        out.outputs.iter().filter(|(ep, _)| declared.contains(ep)).cloned().collect()
    };
    let preview_outputs: Vec<(String, DataTree<Value>)> = previews
        .iter()
        .filter(|ep| !declared_outputs.iter().any(|(d, _)| d == *ep))
        .map(|ep| {
            let e = Endpoint::parse(ep).expect("checked above");
            let tree = out.values.get(&(e.node_id, e.port)).cloned().unwrap_or_default();
            (ep.clone(), tree)
        })
        .collect();

    let mut budget = Budget::default();
    let mut layers: Vec<Layer> = Vec::new();
    for (ep, tree) in &declared_outputs {
        layers.push(build_layer(ep, "output", tree, &mut budget));
    }
    for (ep, tree) in &preview_outputs {
        layers.push(build_layer(ep, "preview", tree, &mut budget));
    }

    let summary = |outputs: Vec<(String, DataTree<Value>)>| {
        EvalOutput {
            values: Default::default(),
            outputs,
            eval_order: out.eval_order.clone(),
            skipped_nodes: out.skipped_nodes.clone(),
        }
        .inspection_report(&doc)
    };
    Response::json(
        200,
        &json!({
            "ok": true,
            "eval_ms": eval_ms,
            "triangles": budget.triangles,
            "layers": layers,
            "report": summary(declared_outputs),
            "preview_report": summary(preview_outputs).outputs,
            "notes": notes,
        }),
    )
}

#[derive(Deserialize)]
struct SaveRequest {
    /// The graph as the page wrote it out (kept as is, so the file keeps its key order).
    text: String,
    /// The file stamp the page loaded; a save over a newer file needs `force`.
    #[serde(default)]
    base_stamp: Option<String>,
    #[serde(default)]
    force: bool,
}

fn api_save(state: &PreviewState, req: &Request) -> Response {
    let body: SaveRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    if let Err(e) = serde_json::from_str::<GraphDoc>(&body.text) {
        return Response::error(422, &format!("not saved: the graph is not valid JSON for Locust: {e}"));
    }
    // From the stamp check to the rename, one save at a time: each connection has its own thread.
    let _saving = state.save_lock.lock().unwrap_or_else(PoisonError::into_inner);
    let current = file_stamp(&state.graph_path);
    if !body.force && body.base_stamp != current {
        return Response::json(
            409,
            &json!({ "ok": false, "error": "the file changed on disk since it was loaded", "stamp": current }),
        );
    }
    let mut text = body.text;
    if !text.ends_with('\n') {
        text.push('\n');
    }
    if let Err(e) = write_atomic(&state.graph_path, text.as_bytes()) {
        return Response::error(500, &format!("not saved: {e}"));
    }
    Response::json(200, &json!({ "ok": true, "stamp": file_stamp(&state.graph_path) }))
}

/// Write `bytes` to a temporary file next to `path`, then rename it over `path`, so a failed
/// write never leaves a half-written graph. A symlinked graph keeps its link: the file it points
/// to is the one replaced.
fn write_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let target = if fs::symlink_metadata(path).is_ok_and(|m| m.file_type().is_symlink()) {
        fs::canonicalize(path)?
    } else {
        path.to_path_buf()
    };
    let dir = target.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let name = target.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let (tmp, mut file) = create_temp(dir, &name)?;
    let written = (|| {
        file.write_all(bytes)?;
        if let Ok(meta) = fs::metadata(&target) {
            file.set_permissions(meta.permissions())?;
        }
        file.sync_all()?;
        drop(file);
        fs::rename(&tmp, &target)
    })();
    if written.is_err() {
        let _ = fs::remove_file(&tmp);
    }
    written
}

/// Create a new temporary file in `dir`, under a name no other save (in this process or another)
/// is using.
fn create_temp(dir: &Path, name: &str) -> io::Result<(PathBuf, File)> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let mut tries = 0;
    loop {
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        let tmp = dir.join(format!(".{name}.locust-preview.{}.{n}.tmp", std::process::id()));
        match OpenOptions::new().write(true).create_new(true).open(&tmp) {
            Ok(file) => return Ok((tmp, file)),
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists && tries < 100 => tries += 1,
            Err(e) => return Err(e),
        }
    }
}

fn api_export(state: &PreviewState, req: &Request) -> Response {
    let kind = match req.query.get("format").map(String::as_str) {
        Some("glb") => ExportKind::Glb,
        Some("stl") => ExportKind::Stl,
        Some("obj") => ExportKind::Obj,
        Some("step" | "stp") => ExportKind::Step,
        other => return Response::error(400, &format!("unknown export format {other:?}; use glb, stl, obj or step")),
    };
    let body: EvalRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    let doc = match parse_graph(state, body.graph) {
        Ok(d) => d,
        Err(resp) => return resp.with_status(422),
    };
    let out = match evaluate(&doc, &state.registry) {
        Ok(out) => out,
        Err(err) => return Response::json(422, &eval_error_json(&err)),
    };
    let (bytes, mode) = match export_eval_output_bytes(&out, kind) {
        Ok(v) => v,
        Err(e) => return Response::error(422, &e),
    };
    let ext = match kind {
        ExportKind::Glb => "glb",
        ExportKind::Stl => "stl",
        ExportKind::Obj => "obj",
        ExportKind::Step => "step",
    };
    let stem: String = state
        .graph_path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "model".into())
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.') { c } else { '_' })
        .collect();
    let content_type = match kind {
        ExportKind::Glb => "model/gltf-binary",
        ExportKind::Obj => "text/plain; charset=utf-8",
        _ => "application/octet-stream",
    };
    let mut resp = Response::new(200, content_type, bytes)
        .with_header("Content-Disposition", &format!("attachment; filename=\"{stem}.{ext}\""));
    if let Some(mode) = mode {
        resp = resp.with_header("X-Locust-Step-Mode", mode);
    }
    resp
}

#[cfg(test)]
mod tests;
