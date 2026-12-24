use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::net::TcpStream;

use super::*;

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> Self {
        let dir = std::env::temp_dir().join(format!(
            "locust_preview_{tag}_{}_{:?}",
            std::process::id(),
            std::thread::current().id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

const GRAPH: &str = r#"{
  "version": "0.1",
  "name": "box_and_ring",
  "nodes": [
    { "id": "size", "op": "math_add", "inputs": { "a": 2.0 } },
    { "id": "c", "op": "point", "inputs": { "x": 0.0, "y": 0.0, "z": 0.0 } },
    { "id": "ring", "op": "polygon", "inputs": { "radius": 3.0, "sides": 6 } },
    { "id": "solid", "op": "extrude", "inputs": { "vector": [0.0, 0.0, 1.0] } }
  ],
  "wires": [
    { "from": "c.point", "to": "ring.center" },
    { "from": "ring.curve", "to": "solid.curve" }
  ],
  "outputs": ["solid.mesh"]
}
"#;

const TEST_TOKEN: &str = "test-token-0123456789";

fn state_with(text: &str, tag: &str) -> (TempDir, PreviewState) {
    let dir = TempDir::new(tag);
    let path = dir.0.join("graph.json");
    fs::write(&path, text).unwrap();
    let mut state = PreviewState::new(path, Vec::new(), algo_graph::default_registry(), 7878);
    assert_eq!(state.token.len(), 64, "32 random bytes as hex");
    state.token = TEST_TOKEN.into();
    (dir, state)
}

fn post(path: &str, body: JsonValue) -> Request {
    let mut headers = BTreeMap::new();
    headers.insert("content-type".to_string(), "application/json".to_string());
    headers.insert("host".to_string(), "127.0.0.1:7878".to_string());
    headers.insert(TOKEN_HEADER.to_string(), TEST_TOKEN.to_string());
    let (path, query) = path.split_once('?').unwrap_or((path, ""));
    Request {
        method: "POST".into(),
        path: path.into(),
        query: query
            .split('&')
            .filter(|s| !s.is_empty())
            .map(|kv| {
                let (k, v) = kv.split_once('=').unwrap();
                (k.to_string(), v.to_string())
            })
            .collect(),
        headers,
        body: serde_json::to_vec(&body).unwrap(),
    }
}

fn get(path: &str) -> Request {
    let (path, query) = path.split_once('?').unwrap_or((path, ""));
    Request {
        method: "GET".into(),
        path: path.into(),
        query: query
            .split('&')
            .filter(|s| !s.is_empty())
            .map(|kv| {
                let (k, v) = kv.split_once('=').unwrap();
                (k.to_string(), v.to_string())
            })
            .collect(),
        headers: [(TOKEN_HEADER.to_string(), TEST_TOKEN.to_string())].into_iter().collect(),
        body: Vec::new(),
    }
}

fn body_json(resp: &Response) -> JsonValue {
    serde_json::from_slice(&resp.body).unwrap()
}

/// The example graph's ops must exist, or the tests below test nothing.
fn graph_json() -> JsonValue {
    serde_json::from_str(GRAPH).unwrap()
}

#[test]
fn serves_page_and_state() {
    let (_dir, state) = state_with(GRAPH, "state");
    let page = handle(&state, get("/"));
    assert_eq!(page.status, 200);
    assert!(String::from_utf8_lossy(&page.body).contains("/app.js"));
    assert!(page.extra_headers.iter().any(|(k, _)| k == "Content-Security-Policy"));
    assert_eq!(handle(&state, get("/app.js")).status, 200);
    let page_text = String::from_utf8_lossy(&page.body).into_owned();
    assert!(page_text.contains("/graph.js") && page_text.contains("id=\"graph\""));
    let graph_js = handle(&state, get("/graph.js"));
    assert_eq!(graph_js.status, 200);
    assert!(String::from_utf8_lossy(&graph_js.body).contains("const graphEditor"));
    assert_eq!(handle(&state, post("/graph.js", json!({}))).status, 405);
    assert_eq!(handle(&state, get("/style.css")).status, 200);
    assert_eq!(handle(&state, get("/nope")).status, 404);
    assert_eq!(handle(&state, get("/api/eval")).status, 405);

    let st = body_json(&handle(&state, get("/api/state")));
    assert_eq!(st["ok"], true);
    assert_eq!(st["file_name"], "graph.json");
    assert_eq!(st["text"], GRAPH, "the page gets the file as written, to keep its layout");
    assert!(st["stamp"].is_string());
    assert!(st["catalog"].as_array().unwrap().len() >= 90);
}

#[test]
fn evaluates_with_layers_and_previewed_nodes() {
    let (_dir, state) = state_with(GRAPH, "eval");
    let resp = handle(&state, post("/api/eval", json!({ "graph": graph_json(), "preview": ["ring.curve", "c.point", "nope.x"] })));
    let r = body_json(&resp);
    assert_eq!(r["ok"], true, "{r}");
    let layers = r["layers"].as_array().unwrap();
    assert_eq!(layers.len(), 3);
    assert_eq!(layers[0]["endpoint"], "solid.mesh");
    assert_eq!(layers[0]["source"], "output");
    assert!(layers[0]["mesh"]["indices"].as_array().unwrap().len() >= 36);
    assert_eq!(layers[1]["endpoint"], "ring.curve");
    assert_eq!(layers[1]["source"], "preview");
    assert_eq!(layers[1]["lines"]["indices"].as_array().unwrap().len(), 12, "closed hexagon");
    assert_eq!(layers[2]["points"], json!([0.0, 0.0, 0.0]));
    assert_eq!(r["origin"], json!([0.0, 0.0, 0.0]), "a model near the origin is sent as is");
    // The report covers the declared outputs only; the shown nodes get their own.
    assert_eq!(r["report"]["outputs"].as_array().unwrap().len(), 1);
    assert_eq!(r["preview_report"].as_array().unwrap().len(), 2);
    assert_eq!(r["notes"].as_array().unwrap().len(), 1, "unknown node noted");
    assert!(r["triangles"].as_u64().unwrap() > 0);
    // `size` feeds nothing the outputs need.
    assert_eq!(r["report"]["skipped_nodes"], json!(["size"]));
}

#[test]
fn previewed_ports_the_node_lacks_are_noted_not_fatal() {
    // A Show toggle left on after the node's op changed on disk: the graph still runs.
    let (_dir, state) = state_with(GRAPH, "staleport");
    let r = body_json(&handle(&state, post("/api/eval", json!({ "graph": graph_json(), "preview": ["ring.mesh", "ring.curve"] }))));
    assert_eq!(r["ok"], true, "{r}");
    let endpoints: Vec<&str> = r["layers"].as_array().unwrap().iter().map(|l| l["endpoint"].as_str().unwrap()).collect();
    assert_eq!(endpoints, ["solid.mesh", "ring.curve"]);
    assert_eq!(r["notes"], json!(["'ring.mesh' is not a node output in this graph, so it is not shown"]));
}

#[test]
fn evaluates_graph_without_declared_outputs() {
    let mut g = graph_json();
    g.as_object_mut().unwrap().remove("outputs");
    let (_dir, state) = state_with(GRAPH, "nooutputs");
    let r = body_json(&handle(&state, post("/api/eval", json!({ "graph": g, "preview": ["ring.curve"] }))));
    assert_eq!(r["ok"], true, "{r}");
    let endpoints: Vec<&str> = r["layers"].as_array().unwrap().iter().map(|l| l["endpoint"].as_str().unwrap()).collect();
    assert!(endpoints.contains(&"solid.mesh"));
    assert!(endpoints.contains(&"size.result"));
    assert_eq!(endpoints.last(), Some(&"ring.curve"));
}

#[test]
fn reports_problems() {
    let (_dir, state) = state_with(GRAPH, "problems");
    let mut g = graph_json();
    g["wires"].as_array_mut().unwrap().pop();
    let r = body_json(&handle(&state, post("/api/eval", json!({ "graph": g }))));
    assert_eq!(r["ok"], false);
    let issues = r["issues"].as_array().unwrap();
    assert!(issues.iter().any(|i| i["node_id"] == "solid"), "{r}");

    let mut g = graph_json();
    g["nodes"][2]["inputs"]["sides"] = json!(1);
    let r = body_json(&handle(&state, post("/api/eval", json!({ "graph": g }))));
    assert_eq!(r["ok"], false);
    assert_eq!(r["node_id"], "ring", "{r}");

    let r = body_json(&handle(&state, post("/api/eval", json!({ "graph": { "nodes": "x" } }))));
    assert_eq!(r["ok"], false);
    assert_eq!(handle(&state, post("/api/eval", json!("x"))).status, 400);
}

#[test]
fn posts_need_json_from_this_page() {
    let (_dir, state) = state_with(GRAPH, "post");
    let mut req = post("/api/eval", json!({ "graph": graph_json() }));
    req.headers.insert("content-type".into(), "text/plain".into());
    assert_eq!(handle(&state, req).status, 415);
    let mut req = post("/api/eval", json!({ "graph": graph_json() }));
    req.headers.insert("origin".into(), "https://evil.example".into());
    assert_eq!(handle(&state, req).status, 403);
    let mut req = post("/api/eval", json!({ "graph": graph_json() }));
    req.headers.insert("origin".into(), "http://localhost:7878".into());
    assert_eq!(handle(&state, req).status, 200);
}

#[test]
fn saves_text_as_given_and_guards_against_changes_on_disk() {
    let (_dir, state) = state_with(GRAPH, "save");
    let stamp = file_stamp(&state.graph_path).unwrap();
    let edited = GRAPH.replace("\"radius\": 3.0", "\"radius\": 4.5");
    let r = handle(&state, post("/api/save", json!({ "text": edited, "base_stamp": stamp })));
    assert_eq!(r.status, 200, "{}", String::from_utf8_lossy(&r.body));
    assert_eq!(fs::read_to_string(&state.graph_path).unwrap(), edited);
    let new_stamp = body_json(&r)["stamp"].as_str().unwrap().to_string();

    // A save based on the old stamp is refused, unless forced. The outside edit keeps the size
    // and the modified time (as on a file system with coarse times), so only the content differs.
    let modified = fs::metadata(&state.graph_path).unwrap().modified().unwrap();
    let outside = edited.replace("6 }", "7 }");
    assert_eq!(outside.len(), edited.len());
    fs::write(&state.graph_path, &outside).unwrap();
    fs::File::options().write(true).open(&state.graph_path).unwrap().set_modified(modified).unwrap();
    assert_eq!(fs::metadata(&state.graph_path).unwrap().modified().unwrap(), modified);
    let r = handle(&state, post("/api/save", json!({ "text": edited, "base_stamp": new_stamp })));
    assert_eq!(r.status, 409);
    let r = handle(&state, post("/api/save", json!({ "text": edited, "base_stamp": new_stamp, "force": true })));
    assert_eq!(r.status, 200);
    assert_eq!(fs::read_to_string(&state.graph_path).unwrap(), edited);

    // Text that is not a graph is never written.
    let stamp = body_json(&r)["stamp"].as_str().unwrap().to_string();
    let r = handle(&state, post("/api/save", json!({ "text": "{ \"nodes\": 3 }", "base_stamp": stamp })));
    assert_eq!(r.status, 422);
    assert_eq!(fs::read_to_string(&state.graph_path).unwrap(), edited);
    // No temporary files left behind.
    let leftovers = fs::read_dir(state.graph_path.parent().unwrap()).unwrap().count();
    assert_eq!(leftovers, 1);
}

/// Graph texts that differ from `GRAPH` and from each other in length, so each save changes the
/// file stamp whatever the file system's time resolution.
fn edits(n: usize) -> Vec<String> {
    (0..n).map(|i| GRAPH.replace("\"radius\": 3.0", &format!("\"radius\": 3.{}", "5".repeat(i + 2)))).collect()
}

fn leftover_temp_files(state: &PreviewState) -> Vec<String> {
    fs::read_dir(state.graph_path.parent().unwrap())
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .filter(|n| n.ends_with(".tmp"))
        .collect()
}

#[test]
fn overlapping_saves_run_one_at_a_time() {
    let (_dir, state) = state_with(GRAPH, "concurrent");
    let stamp = file_stamp(&state.graph_path).unwrap();
    let texts = edits(8);
    let (state, stamp) = (&state, &stamp);

    // From the same base stamp, exactly one save wins and the rest see the change.
    let statuses: Vec<u16> = std::thread::scope(|s| {
        let handles: Vec<_> = texts
            .iter()
            .map(|t| s.spawn(move || handle(state, post("/api/save", json!({ "text": t, "base_stamp": stamp }))).status))
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    assert_eq!(statuses.iter().filter(|&&s| s == 200).count(), 1, "{statuses:?}");
    assert_eq!(statuses.iter().filter(|&&s| s == 409).count(), texts.len() - 1, "{statuses:?}");
    let on_disk = fs::read_to_string(&state.graph_path).unwrap();
    assert!(texts.contains(&on_disk));

    // Forced, every save lands whole, one after another.
    let statuses: Vec<u16> = std::thread::scope(|s| {
        let handles: Vec<_> = texts
            .iter()
            .map(|t| s.spawn(move || handle(state, post("/api/save", json!({ "text": t, "force": true }))).status))
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    assert!(statuses.iter().all(|&s| s == 200), "{statuses:?}");
    let on_disk = fs::read_to_string(&state.graph_path).unwrap();
    assert!(texts.contains(&on_disk));
    assert_eq!(leftover_temp_files(state), Vec::<String>::new());
}

#[cfg(unix)]
#[test]
fn saving_through_a_symlink_keeps_the_link() {
    let (dir, mut state) = state_with(GRAPH, "symlink");
    let real = state.graph_path.clone();
    let link = dir.0.join("link.json");
    std::os::unix::fs::symlink("graph.json", &link).unwrap();
    state.graph_path = link.clone();

    let stamp = file_stamp(&link).unwrap();
    let edited = edits(1).remove(0);
    let r = handle(&state, post("/api/save", json!({ "text": edited, "base_stamp": stamp })));
    assert_eq!(r.status, 200, "{}", String::from_utf8_lossy(&r.body));
    assert!(fs::symlink_metadata(&link).unwrap().file_type().is_symlink());
    assert_eq!(fs::read_to_string(&real).unwrap(), edited);
    assert_eq!(leftover_temp_files(&state), Vec::<String>::new());
}

#[test]
fn shows_and_exports_drawings() {
    let (_dir, state) = state_with(GRAPH, "drawing");
    let graph = json!({ "version": "0.1", "nodes": [
        { "id": "block", "op": "box", "inputs": { "size_x": 40.0, "size_y": 20.0, "size_z": 10.0 } },
        { "id": "plan", "op": "drawing_view" }
    ], "wires": [{ "from": "block.mesh", "to": "plan.geometry" }], "outputs": ["plan.drawing"] });
    let r = handle(&state, post("/api/eval", json!({ "graph": graph, "preview": [] })));
    assert_eq!(r.status, 200);
    let body: serde_json::Value = serde_json::from_slice(&r.body).unwrap();
    let layer = &body["layers"][0];
    assert_eq!(layer["lines"]["indices"].as_array().unwrap().len(), 8, "four sides: {layer}");
    for (format, start) in [("dxf", "999"), ("svg", "<?xml"), ("pdf", "%PDF-1.7")] {
        let r = handle(&state, post(&format!("/api/export?format={format}"), json!({ "graph": graph })));
        assert_eq!(r.status, 200, "{}", String::from_utf8_lossy(&r.body));
        assert!(String::from_utf8_lossy(&r.body).starts_with(start));
        assert!(r.extra_headers.iter().any(|(k, v)| k == "Content-Disposition" && v.contains(&format!("graph.{format}"))));
    }
}

#[test]
fn shows_and_exports_building_frames() {
    let (_dir, state) = state_with(GRAPH, "building");
    let graph = json!({ "nodes": [
        { "id": "post", "op": "line", "inputs": { "start": [0, 0, 0], "end": [0, 0, 3] } },
        { "id": "f", "op": "building_frame", "inputs": { "section": "box 100x100x5" } },
        { "id": "ball\n", "op": "sphere" }
    ], "wires": [{ "from": "post.curve", "to": "f.elements" }], "outputs": ["f.building", "ball\n.mesh"] });
    let r = handle(&state, post("/api/eval", json!({ "graph": graph, "preview": [] })));
    let body: serde_json::Value = serde_json::from_slice(&r.body).unwrap();
    assert!(body["layers"][0]["mesh"]["indices"].as_array().is_some_and(|i| !i.is_empty()), "{body}");
    let r = handle(&state, post("/api/export?format=ifc", json!({ "graph": graph })));
    assert_eq!(r.status, 200, "{}", String::from_utf8_lossy(&r.body));
    assert!(String::from_utf8_lossy(&r.body).starts_with("ISO-10303-21"));
    let note = &r.extra_headers.iter().find(|(k, _)| k == "X-Locust-Export-Note").unwrap().1;
    assert!(note.ends_with("left out: ball?.mesh"), "{note}");
    assert_eq!(handle(&state, post("/api/export?format=ifc", json!({ "graph": graph_json() }))).status, 422);
}

#[test]
fn shows_dimensions_and_their_text() {
    let (_dir, state) = state_with(GRAPH, "dimensions");
    let graph = json!({ "version": "0.1", "nodes": [
        { "id": "block", "op": "box", "inputs": { "size_x": 40.0, "size_y": 20.0, "size_z": 10.0 } },
        { "id": "plan", "op": "drawing_view" },
        { "id": "size", "op": "drawing_dimensions", "inputs": { "ends": "tick", "texts": ["1"] } }
    ], "wires": [{ "from": "block.mesh", "to": "plan.geometry" }, { "from": "plan.drawing", "to": "size.drawing" }], "outputs": ["size.drawing"] });
    let r = handle(&state, post("/api/eval", json!({ "graph": graph, "preview": [] })));
    let body: serde_json::Value = serde_json::from_slice(&r.body).unwrap();
    // Four sides; two extension lines, the dimension line and two ticks; and a filled "1".
    let lines = body["layers"][0]["lines"]["indices"].as_array().unwrap().len() / 2;
    assert_eq!(lines, 4 + 5);
    let solids = &body["layers"][0]["solids"];
    let corners = solids["positions"].as_array().unwrap().len() / 3;
    let corner = |i: &serde_json::Value| i.as_u64().unwrap() < corners as u64;
    let indices = solids["indices"].as_array().unwrap();
    assert!(corners >= 6 && indices.len() == 3 * (corners - 2) && indices.iter().all(corner), "{solids}");
}

#[test]
fn exports_geometry() {
    let (_dir, state) = state_with(GRAPH, "export");
    let r = handle(&state, post("/api/export?format=glb", json!({ "graph": graph_json() })));
    assert_eq!(r.status, 200);
    assert_eq!(&r.body[..4], b"glTF");
    assert!(r.extra_headers.iter().any(|(k, v)| k == "Content-Disposition" && v.contains("graph.glb")));
    let r = handle(&state, post("/api/export?format=step", json!({ "graph": graph_json() })));
    assert_eq!(r.status, 200);
    assert!(String::from_utf8_lossy(&r.body).starts_with("ISO-10303-21"));
    assert!(r.extra_headers.iter().any(|(k, v)| k == "X-Locust-Step-Mode" && v == "faceted_brep"));
    let faces = r.extra_headers.iter().find(|(k, _)| k == "X-Locust-Step-Faces").map(|(_, v)| v.parse::<usize>().unwrap());
    assert!(faces.is_some_and(|n| n > 0), "{faces:?}");
    let r = handle(&state, post("/api/export?format=dxf", json!({ "graph": graph_json() })));
    assert_eq!(r.status, 422, "a model without a drawing has no DXF");
    assert_eq!(handle(&state, post("/api/export?format=dwg", json!({ "graph": graph_json() }))).status, 400);
    let mut g = graph_json();
    g["outputs"] = json!(["size.result"]);
    assert_eq!(handle(&state, post("/api/export?format=stl", json!({ "graph": g }))).status, 422);
}

#[test]
fn text_files_are_injected_but_never_saved() {
    let graph = r#"{
  "nodes": [
    { "id": "s", "op": "script", "inputs": { "code": "a = 0;" } }
  ],
  "outputs": ["s.a"]
}
"#;
    let (_dir, mut state) = state_with(graph, "text");
    state.texts = Mutex::new(vec![("s.code".into(), "a = 6 * 7;".into())]);
    let g: JsonValue = serde_json::from_str(graph).unwrap();
    let r = body_json(&handle(&state, post("/api/eval", json!({ "graph": g }))));
    assert_eq!(r["ok"], true, "{r}");
    assert_eq!(r["report"]["outputs"][0]["values"], json!([42]));
    let st = body_json(&handle(&state, get("/api/state")));
    assert_eq!(st["text_inputs"], json!([{ "endpoint": "s.code", "bytes": 10 }]));
    // The page's state and a save round trip keep the graph's own value, not the file's text.
    assert!(!st["text"].as_str().unwrap().contains("6 * 7"));
    let edited = graph.replace("\"outputs\": [\"s.a\"]", "\"outputs\": [\"s.a\", \"s.out\"]");
    let stamp = st["stamp"].as_str().unwrap();
    let r = handle(&state, post("/api/save", json!({ "text": edited, "base_stamp": stamp })));
    assert_eq!(r.status, 200, "{}", String::from_utf8_lossy(&r.body));
    let saved = fs::read_to_string(&state.graph_path).unwrap();
    assert_eq!(saved, edited);
    assert!(saved.contains("\"code\": \"a = 0;\"") && !saved.contains("6 * 7"));
    let r = body_json(&handle(&state, post("/api/eval", json!({ "graph": serde_json::from_str::<JsonValue>(&saved).unwrap() }))));
    assert_eq!(r["report"]["outputs"][0]["values"], json!([42]), "the file is still injected after the save");
}

#[test]
fn serves_over_tcp_and_refuses_foreign_hosts() {
    let (_dir, mut state) = state_with(GRAPH, "tcp");
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    state.port = listener.local_addr().unwrap().port();
    let port = state.port;
    std::thread::spawn(move || serve(listener, Arc::new(state)));

    let exchange = |raw: String| {
        let mut s = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).unwrap();
        s.write_all(raw.as_bytes()).unwrap();
        let mut out = String::new();
        s.read_to_string(&mut out).unwrap();
        out
    };
    let ok = exchange(format!("GET /api/stamp HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nX-Locust-Token: {TEST_TOKEN}\r\n\r\n"));
    assert!(ok.starts_with("HTTP/1.1 200 OK"), "{ok}");
    assert!(ok.contains("\"stamp\""));
    let body = serde_json::to_string(&json!({ "graph": graph_json() })).unwrap();
    let ok = exchange(format!(
        "POST /api/eval HTTP/1.1\r\nHost: localhost:{port}\r\nX-Locust-Token: {TEST_TOKEN}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
        body.len()
    ));
    assert!(ok.starts_with("HTTP/1.1 200 OK"), "{ok}");
    assert!(ok.contains("\"ok\":true"));
    let refused = exchange(format!("GET /api/state HTTP/1.1\r\nHost: attacker.example:{port}\r\n\r\n"));
    assert!(refused.starts_with("HTTP/1.1 403"), "{refused}");

    // A POST from another origin is refused from its head: the 60 MB it declares is never
    // waited for (the exchange would hang for the read timeout otherwise).
    let started = std::time::Instant::now();
    let refused = exchange(format!(
        "POST /api/save HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nX-Locust-Token: {TEST_TOKEN}\r\nOrigin: http://attacker.example\r\nContent-Type: application/json\r\nContent-Length: 60000000\r\n\r\n{{"
    ));
    assert!(refused.starts_with("HTTP/1.1 403"), "{refused}");
    assert!(started.elapsed() < std::time::Duration::from_secs(10));

    // A body over the limit gets its 413, though the client is still sending.
    let mut s = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).unwrap();
    s.write_all(
        format!("POST /api/eval HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nX-Locust-Token: {TEST_TOKEN}\r\nContent-Type: application/json\r\nContent-Length: 70000000\r\n\r\n").as_bytes(),
    )
    .unwrap();
    let _ = s.write_all(&vec![b' '; 256 * 1024]);
    let mut out = String::new();
    s.read_to_string(&mut out).unwrap();
    assert!(out.starts_with("HTTP/1.1 413"), "{out}");
}

/// An operation that panics, standing in for a bug in a geometry kernel.
struct PanickingOp;

impl algo_graph::NodeOp for PanickingOp {
    fn meta(&self) -> algo_graph::NodeMeta {
        algo_graph::NodeMeta {
            op: "test_panic".into(),
            category: "test".into(),
            description: "Panics.".into(),
            inputs: Vec::new(),
            outputs: vec![algo_graph::OutputPortSpec {
                name: "value".into(),
                value_type: algo_core::ValueType::Number,
                description: String::new(),
            }],
        }
    }

    fn eval(
        &self,
        _inputs: &BTreeMap<String, algo_core::DataTree<algo_core::Value>>,
    ) -> Result<BTreeMap<String, algo_core::DataTree<algo_core::Value>>, algo_core::CoreError> {
        panic!("a geometry kernel bug");
    }
}

#[test]
fn an_operation_that_panics_is_an_error_in_the_page_and_frees_its_connection_slot() {
    // Before, a panic ended the connection's thread without a reply and kept its connection
    // slot for good.
    let (_dir, mut state) = state_with(GRAPH, "panic");
    state.registry.register(PanickingOp);
    let graph = json!({
        "nodes": [{ "id": "b", "op": "test_panic" }],
        "wires": [],
        "outputs": ["b.value"]
    });
    let r = body_json(&handle(&state, post("/api/eval", json!({ "graph": graph }))));
    assert_eq!(r["ok"], false, "{r}");
    assert!(r.to_string().contains("failed unexpectedly"), "{r}");

    let open = Arc::new(AtomicUsize::new(1));
    let slot = ConnectionSlot(Arc::clone(&open));
    let joined = std::thread::spawn(move || {
        let _slot = slot;
        panic!("a request handler panicked");
    })
    .join();
    assert!(joined.is_err());
    assert_eq!(open.load(Ordering::SeqCst), 0);
}

fn without_token(mut req: Request) -> Request {
    req.headers.remove(TOKEN_HEADER);
    req
}

fn csp(resp: &Response) -> String {
    resp.extra_headers
        .iter()
        .find(|(k, _)| k == "Content-Security-Policy")
        .map(|(_, v)| v.clone())
        .unwrap_or_default()
}

#[test]
fn the_api_needs_the_token_and_the_pages_do_not() {
    let (_dir, state) = state_with(GRAPH, "token");
    for path in ["/api/state", "/api/stamp", "/api/ping", "/api/working", "/api/term/list", "/api/updates"] {
        assert_eq!(handle(&state, without_token(get(path))).status, 401, "{path}");
        let mut wrong = get(path);
        wrong.headers.insert(TOKEN_HEADER.into(), "test-token-0123456780".into());
        assert_eq!(handle(&state, wrong).status, 401, "{path}");
    }
    let r = handle(&state, without_token(post("/api/term/new", json!({}))));
    assert_eq!(r.status, 401);
    // The guard refuses before a body is read.
    assert!(guard(&state, &without_token(post("/api/push", json!({})))).is_err());
    assert!(guard(&state, &post("/api/push", json!({}))).is_ok());

    for path in [
        "/",
        "/app.js",
        "/graph.js",
        "/groups.js",
        "/pull.js",
        "/style.css",
        "/terminal.html",
        "/terminal.js",
        "/vendor/xterm.js",
        "/vendor/xterm.css",
        "/vendor/addon-fit.js",
    ] {
        assert_eq!(handle(&state, without_token(get(path))).status, 200, "{path}");
    }
    let main = csp(&handle(&state, get("/")));
    assert!(main.contains("frame-src 'self'") && main.contains("style-src 'self';"), "{main}");
    let term = csp(&handle(&state, get("/terminal.html")));
    assert!(term.contains("frame-ancestors 'self'") && term.contains("script-src 'self';"), "{term}");
    assert!(handle(&state, get("/vendor/xterm.js")).body.len() > 100_000);
    let st = body_json(&handle(&state, get("/api/state")));
    assert_eq!(st["terminal"], true);
    let ping = body_json(&handle(&state, get("/api/ping")));
    assert_eq!(ping["app"], "locust-preview");
}

#[test]
fn pushed_graphs_reach_a_waiting_page_and_the_page_reports_its_graph() {
    let (_dir, state) = state_with(GRAPH, "push");
    let state = Arc::new(state);
    let first = body_json(&handle(&state, get("/api/updates")));
    assert_eq!((first["seq"].clone(), first["update"].clone()), (json!(0), JsonValue::Null));

    let waiter = {
        let state = Arc::clone(&state);
        std::thread::spawn(move || body_json(&handle(&state, get("/api/updates?since=0"))))
    };
    std::thread::sleep(std::time::Duration::from_millis(50));
    let pushed_text = GRAPH.replace("\"radius\": 3.0", "\"radius\": 5.0");
    let r = body_json(&handle(
        &state,
        post("/api/push", json!({ "graph_text": pushed_text, "note": "bigger ring" })),
    ));
    assert_eq!(r["ok"], true, "{r}");
    assert_eq!(r["page_open"], true);
    let got = waiter.join().unwrap();
    assert_eq!(got["seq"], 1);
    assert_eq!(got["update"]["graph_text"], json!(pushed_text), "sent as written");
    assert_eq!(got["update"]["source"], "mcp");
    assert_eq!(got["update"]["note"], "bigger ring");

    // A graph object is accepted too; something that is not a graph is not shown.
    let r = handle(&state, post("/api/push", json!({ "graph": graph_json() })));
    assert_eq!(r.status, 200);
    let r = handle(&state, post("/api/push", json!({ "graph_text": "{\"nodes\": 3}" })));
    assert_eq!(r.status, 422);
    assert_eq!(handle(&state, post("/api/push", json!({}))).status, 400);
    assert_eq!(body_json(&handle(&state, get("/api/updates?since=0")))["seq"], 2);
    assert_eq!(handle(&state, get("/api/updates?since=x")).status, 400);

    // Before the page reports anything, the file is what it shows.
    let w = body_json(&handle(&state, get("/api/working")));
    assert_eq!((w["source"].as_str(), w["text"].as_str()), (Some("file"), Some(GRAPH)));
    let r = handle(&state, post("/api/working", json!({ "text": pushed_text, "unsaved": true })));
    assert_eq!(r.status, 200);
    let w = body_json(&handle(&state, get("/api/working")));
    assert_eq!(w["source"], "window");
    assert_eq!(w["unsaved"], true);
    assert_eq!(w["text"], json!(pushed_text));
    // Pushing never touches the file.
    assert_eq!(fs::read_to_string(&state.graph_path).unwrap(), GRAPH);
}

#[test]
fn terminals_can_be_turned_off() {
    let (_dir, state) = state_with(GRAPH, "noterm");
    let state = state.without_terminals();
    assert_eq!(body_json(&handle(&state, get("/api/state")))["terminal"], false);
    assert_eq!(handle(&state, get("/api/term/list")).status, 403);
    assert_eq!(handle(&state, post("/api/term/new", json!({}))).status, 403);
    assert_eq!(handle(&state, get("/api/term/read?terms=1:0")).status, 403);
}

#[cfg(unix)]
#[test]
fn a_terminal_runs_the_shell_in_the_graph_folder_with_the_preview_link_set() {
    let (dir, state) = state_with(GRAPH, "term");
    let r = body_json(&handle(&state, post("/api/term/new", json!({ "cols": 90, "rows": 20 }))));
    assert_eq!(r["ok"], true, "{r}");
    let id = r["id"].as_u64().unwrap();
    assert_eq!(body_json(&handle(&state, get("/api/term/list")))["terminals"][0]["id"], id);

    let cmd = "printf '<%s|%s|%s>\\n' \"$LOCUST_PREVIEW_TOKEN\" \"$LOCUST_PREVIEW_URL\" \"$(pwd -P)\"; exit 7\r";
    let r = handle(&state, post("/api/term/input", json!({ "id": id, "data": cmd })));
    assert_eq!(r.status, 200);
    assert_eq!(handle(&state, post("/api/term/resize", json!({ "id": id, "cols": 100, "rows": 30 }))).status, 200);

    let mut out = String::new();
    let mut since = 0u64;
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
    let exit = loop {
        let r = body_json(&handle(&state, get(&format!("/api/term/read?terms={id}:{since}"))));
        assert_eq!(r["ok"], true, "{r}");
        if let Some(news) = r["terminals"].as_array().and_then(|t| t.first()) {
            assert_eq!(news["id"], id);
            let bytes = BASE64.decode(news["data"].as_str().unwrap()).unwrap();
            out.push_str(&String::from_utf8_lossy(&bytes));
            since = news["next"].as_u64().unwrap();
            if let Some(code) = news["exit_code"].as_i64() {
                break code;
            }
        }
        assert!(std::time::Instant::now() < deadline, "the shell never ended: {out:?}");
    };
    let folder = fs::canonicalize(&dir.0).unwrap();
    let expected = format!("<{TEST_TOKEN}|http://127.0.0.1:7878/|{}>", folder.display());
    assert!(out.contains(&expected), "{out:?} lacks {expected:?}");
    assert_eq!(exit, 7);

    assert_eq!(handle(&state, post("/api/term/close", json!({ "id": id }))).status, 200);
    assert_eq!(handle(&state, post("/api/term/close", json!({ "id": id }))).status, 404);
    assert_eq!(handle(&state, post("/api/term/input", json!({ "id": id, "data": "x" }))).status, 404);
    // A closed terminal is reported gone at once, without waiting.
    let r = body_json(&handle(&state, get(&format!("/api/term/read?terms={id}:{since}"))));
    assert_eq!(r["terminals"], json!([{ "id": id, "gone": true }]), "{r}");
    for bad in ["/api/term/read", "/api/term/read?terms=", "/api/term/read?terms=1", "/api/term/read?terms=1:x"] {
        assert_eq!(handle(&state, get(bad)).status, 400, "{bad}");
    }
}

/// The graph editor keeps where nodes sit in the graph file: a graph with `pos` runs, and a save
/// writes the positions as the page sent them.
#[test]
fn node_positions_run_and_save() {
    let (dir, state) = state_with(GRAPH, "positions");
    let mut graph = graph_json();
    graph["nodes"][0]["pos"] = json!([0, 0]);
    graph["nodes"][2]["pos"] = json!([300, 48]);
    let r = body_json(&handle(&state, post("/api/eval", json!({ "graph": graph.clone(), "preview": [] }))));
    assert_eq!(r["ok"], true, "{r}");
    let st = body_json(&handle(&state, get("/api/state")));
    let text = serde_json::to_string_pretty(&graph).unwrap();
    let saved = body_json(&handle(&state, post("/api/save", json!({ "text": text, "base_stamp": st["stamp"] }))));
    assert_eq!(saved["ok"], true, "{saved}");
    let on_disk: JsonValue = serde_json::from_str(&fs::read_to_string(dir.0.join("graph.json")).unwrap()).unwrap();
    assert_eq!(on_disk["nodes"][2]["pos"], json!([300, 48]));
    assert!(on_disk["nodes"][1].get("pos").is_none());
}

const TWO_SOLIDS: &str = r#"{
  "version": "0.1",
  "name": "two_solids",
  "nodes": [
    { "id": "a", "op": "brep_cylinder", "inputs": { "base": [0.0, 0.0, 0.0], "radius": 20.0, "height": 10.0 } },
    { "id": "b", "op": "brep_cylinder", "inputs": { "base": [60.0, 0.0, 0.0], "radius": 5.0, "height": 8.0 } }
  ],
  "wires": [],
  "outputs": ["a.brep", "b.brep"]
}
"#;

/// The parts of a binary `/api/eval` answer: the JSON and the arrays.
fn decode_binary(resp: &Response) -> (JsonValue, &[u8]) {
    assert_eq!(resp.content_type, "application/octet-stream");
    let b = &resp.body;
    assert_eq!(&b[..4], scene::BINARY_MAGIC);
    let len = u32::from_le_bytes(b[4..8].try_into().unwrap()) as usize;
    let meta: JsonValue = serde_json::from_slice(&b[8..8 + len]).unwrap();
    (meta, &b[(8 + len).next_multiple_of(4)..])
}

fn f32s(bin: &[u8], r: &JsonValue) -> Vec<f32> {
    let at = r["at"].as_u64().unwrap() as usize;
    let len = r["len"].as_u64().unwrap() as usize;
    assert_eq!(at % 4, 0, "arrays start 4-byte aligned");
    bin[at..at + len * 4]
        .chunks(4)
        .map(|c| f32::from_le_bytes(c.try_into().unwrap()))
        .collect()
}

fn u32s(bin: &[u8], r: &JsonValue) -> Vec<u32> {
    let at = r["at"].as_u64().unwrap() as usize;
    let len = r["len"].as_u64().unwrap() as usize;
    assert_eq!(at % 4, 0, "arrays start 4-byte aligned");
    bin[at..at + len * 4]
        .chunks(4)
        .map(|c| u32::from_le_bytes(c.try_into().unwrap()))
        .collect()
}

#[test]
fn a_second_run_keeps_unchanged_nodes_and_layers() {
    let (_dir, state) = state_with(TWO_SOLIDS, "keep");
    let graph: JsonValue = serde_json::from_str(TWO_SOLIDS).unwrap();
    let first = body_json(&handle(
        &state,
        post("/api/eval", json!({ "graph": graph })),
    ));
    assert_eq!(first["ok"], true, "{first}");
    assert_eq!(first["timing"]["nodes_run"], 2);
    assert_eq!(first["timing"]["layers_reused"], 0);
    let second = body_json(&handle(
        &state,
        post("/api/eval", json!({ "graph": graph })),
    ));
    assert_eq!(second["timing"]["nodes_run"], 0);
    assert_eq!(second["timing"]["nodes_reused"], 2);
    assert_eq!(second["timing"]["layers_reused"], 2);
    assert_eq!(
        first["layers"], second["layers"],
        "kept layers are the same geometry, under the same keys"
    );
    assert_eq!(first["triangles"], second["triangles"]);
    assert_eq!(first["report"], second["report"], "kept summaries are the same");
    assert!(first["report"]["outputs"][0]["combined_mesh_stats"].is_object());

    // Change one solid: only it runs and is tessellated again.
    let mut changed = graph.clone();
    changed["nodes"][0]["inputs"]["radius"] = json!(21.0);
    let third = body_json(&handle(
        &state,
        post("/api/eval", json!({ "graph": changed })),
    ));
    assert_eq!(third["timing"]["nodes_run"], 1);
    assert_eq!(third["timing"]["layers_reused"], 1);
    assert_ne!(third["layers"][0]["key"], second["layers"][0]["key"]);
    assert_eq!(third["layers"][1]["key"], second["layers"][1]["key"]);
    assert_ne!(third["layers"][0]["bbox"], second["layers"][0]["bbox"]);
}

#[test]
fn binary_answers_hold_the_same_geometry_and_skip_layers_the_page_has() {
    let (_dir, state) = state_with(TWO_SOLIDS, "binary");
    let graph: JsonValue = serde_json::from_str(TWO_SOLIDS).unwrap();
    let as_json = body_json(&handle(
        &state,
        post("/api/eval", json!({ "graph": graph })),
    ));
    let resp = handle(
        &state,
        post("/api/eval", json!({ "graph": graph, "format": "binary" })),
    );
    let (meta, bin) = decode_binary(&resp);
    assert_eq!(meta["ok"], true);
    assert_eq!(meta["triangles"], as_json["triangles"]);
    assert!(bin.len() < resp.body.len());
    for (lj, lb) in as_json["layers"]
        .as_array()
        .unwrap()
        .iter()
        .zip(meta["layers"].as_array().unwrap())
    {
        assert_eq!(lj["key"], lb["key"]);
        assert_eq!(lj["bbox"], lb["bbox"]);
        let pos = f32s(bin, &lb["mesh"]["positions"]);
        let idx = u32s(bin, &lb["mesh"]["indices"]);
        let json_pos: Vec<f32> = lj["mesh"]["positions"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap() as f32)
            .collect();
        let json_idx: Vec<u32> = lj["mesh"]["indices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_u64().unwrap() as u32)
            .collect();
        assert_eq!(pos, json_pos);
        assert_eq!(idx, json_idx);
        assert_eq!(
            lb["mesh"]["triangles"].as_u64().unwrap() as usize,
            idx.len() / 3
        );
        assert_eq!(
            lb["mesh"]["vertices"].as_u64().unwrap() as usize,
            pos.len() / 3
        );
        assert!(lb.get("reuse").is_none());
    }

    // The page already holds the first solid: it comes back as "reuse", counts but no arrays.
    let have = vec![meta["layers"][0]["key"].clone()];
    let resp = handle(
        &state,
        post(
            "/api/eval",
            json!({ "graph": graph, "format": "binary", "have": have }),
        ),
    );
    let (again, bin2) = decode_binary(&resp);
    let l0 = &again["layers"][0];
    assert_eq!(l0["reuse"], true);
    assert_eq!(
        l0["mesh"]["triangles"],
        meta["layers"][0]["mesh"]["triangles"]
    );
    assert!(l0["mesh"].get("positions").is_none() && l0["mesh"].get("indices").is_none());
    assert!(again["layers"][1].get("reuse").is_none());
    assert!(
        bin2.len() < bin.len(),
        "only the second solid's arrays are sent"
    );

    // A key the page made up, or one from another run, is never taken as a layer it holds.
    let resp = handle(
        &state,
        post(
            "/api/eval",
            json!({ "graph": graph, "format": "binary", "have": ["0123456789abcdef"] }),
        ),
    );
    let (fresh, _) = decode_binary(&resp);
    assert!(
        fresh["layers"]
            .as_array()
            .unwrap()
            .iter()
            .all(|l| l.get("reuse").is_none())
    );

    // Problems still come back as JSON.
    let mut broken = graph.clone();
    broken["wires"] = json!([{ "from": "nowhere.x", "to": "a.radius" }]);
    let resp = handle(
        &state,
        post("/api/eval", json!({ "graph": broken, "format": "binary" })),
    );
    assert_eq!(body_json(&resp)["ok"], false);
}

#[test]
fn draft_runs_draw_changed_solids_coarser_and_keep_the_rest_in_full() {
    let (_dir, state) = state_with(TWO_SOLIDS, "draft");
    let graph: JsonValue = serde_json::from_str(TWO_SOLIDS).unwrap();
    let full = body_json(&handle(
        &state,
        post("/api/eval", json!({ "graph": graph })),
    ));
    let mut moved = graph.clone();
    moved["nodes"][0]["inputs"]["radius"] = json!(20.5);
    let draft = body_json(&handle(
        &state,
        post("/api/eval", json!({ "graph": moved, "draft": true })),
    ));
    assert_eq!(draft["draft"], true);
    let tris =
        |r: &JsonValue, k: usize| r["layers"][k]["mesh"]["indices"].as_array().unwrap().len() / 3;
    assert!(
        tris(&draft, 0) < tris(&full, 0),
        "the dragged solid is coarse: {} vs {}",
        tris(&draft, 0),
        tris(&full, 0)
    );
    assert_eq!(
        draft["layers"][1]["key"], full["layers"][1]["key"],
        "the other solid keeps its full detail"
    );
    assert_eq!(draft["timing"]["layers_reused"], 1);

    let released = body_json(&handle(
        &state,
        post("/api/eval", json!({ "graph": moved })),
    ));
    assert_eq!(released["draft"], false);
    assert!(draft["report"]["outputs"][0]["combined_mesh_stats"].is_null(), "a quick summary while dragging");
    assert!(draft["report"]["outputs"][1]["combined_mesh_stats"].is_object(), "the unchanged one keeps its own");
    assert!(released["report"]["outputs"][0]["combined_mesh_stats"].is_object());
    assert!(tris(&released, 0) > tris(&draft, 0));
    assert_eq!(
        released["timing"]["nodes_run"], 0,
        "letting go only tessellates again"
    );
}

#[test]
fn a_loop_body_preview_follows_its_loop_when_the_loop_reruns() {
    // Editing the stop condition reruns the loop (25 passes, not 16) without touching the
    // previewed body node's own inputs; its layer must still show the new last pass.
    let text = include_str!("../../../../examples/loop_shrinking_spiral.json");
    let (_dir, state) = state_with(text, "loopbody");
    let graph: JsonValue = serde_json::from_str(text).unwrap();
    let preview = json!(["twist.curve"]);
    let eval = |state: &PreviewState, graph: &JsonValue| {
        let r = body_json(&handle(state, post("/api/eval", json!({ "graph": graph, "preview": preview }))));
        assert_eq!(r["ok"], true, "{r}");
        r
    };
    let first = eval(&state, &graph);

    let mut changed = graph.clone();
    let stop = changed["nodes"]
        .as_array_mut()
        .unwrap()
        .iter_mut()
        .find(|n| n["id"] == "small_enough")
        .unwrap();
    stop["inputs"]["b"] = json!(10.0);
    let edited = eval(&state, &changed);
    let (_fresh_dir, fresh_state) = state_with(text, "loopfresh");
    let fresh = eval(&fresh_state, &changed);

    let layer = |r: &JsonValue| {
        r["layers"]
            .as_array()
            .unwrap()
            .iter()
            .find(|l| l["endpoint"] == "twist.curve")
            .cloned()
            .unwrap()
    };
    assert_ne!(layer(&edited)["bbox"], layer(&first)["bbox"], "the ring shrank further");
    assert_eq!(layer(&edited)["bbox"], layer(&fresh)["bbox"], "same as a fresh run");
    assert_eq!(edited["preview_report"], fresh["preview_report"]);
}

const GROUPED: &str = r#"{
  "nodes": [
    { "id": "a", "op": "group:post", "inputs": { "radius": 2.0 } },
    { "id": "b", "op": "group:post" }
  ],
  "outputs": ["a.mesh"],
  "groups": { "post": {
    "inputs": [{ "name": "radius", "to": ["ring.radius"] }],
    "outputs": [{ "name": "mesh", "from": "solid.mesh" }],
    "nodes": [
      { "id": "ring", "op": "polygon", "inputs": { "radius": 1.0 } },
      { "id": "solid", "op": "extrude", "inputs": { "vector": [0.0, 0.0, 1.0] } },
      { "id": "spare", "op": "polygon" }
    ],
    "wires": [{ "from": "ring.curve", "to": "solid.curve" }]
  } }
}"#;

#[test]
fn outputs_inside_groups_can_be_shown() {
    let (_dir, state) = state_with(GROUPED, "groups");
    let graph: JsonValue = serde_json::from_str(GROUPED).unwrap();
    let show = |graph: &JsonValue, eps: &[&str]| body_json(&handle(&state, post("/api/eval", json!({ "graph": graph, "preview": eps }))));
    let width = |r: &JsonValue, ep: &str| {
        let layer = r["layers"].as_array().unwrap().iter().find(|l| l["endpoint"] == ep).unwrap_or_else(|| panic!("no layer {ep}: {}", r["notes"]));
        layer["bbox"][1][0].as_f64().unwrap() - layer["bbox"][0][0].as_f64().unwrap()
    };
    // `b` is not needed by the outputs, but showing its inside runs it.
    let r = show(&graph, &["a/ring.curve", "b/ring.curve", "b.mesh"]);
    assert_eq!(r["ok"], true, "{r}");
    assert!((width(&r, "a/ring.curve") - 4.0).abs() < 1e-6);
    assert!((width(&r, "b/ring.curve") - 2.0).abs() < 1e-6);
    assert!((width(&r, "b.mesh") - 2.0).abs() < 1e-6);
    assert_eq!(r["report"]["outputs"].as_array().unwrap().len(), 1);

    // An edit inside the group shows on the next run, for the node that leaves its input alone.
    let mut edited = graph.clone();
    edited["groups"]["post"]["nodes"][0]["inputs"]["radius"] = json!(3.0);
    let r = show(&edited, &["a/ring.curve", "b/ring.curve"]);
    assert!((width(&r, "a/ring.curve") - 4.0).abs() < 1e-6);
    assert!((width(&r, "b/ring.curve") - 6.0).abs() < 1e-6);

    // What did not run, or is not there, is a note.
    let r = show(&graph, &["a/spare.curve", "a/gone.curve", "c/ring.curve"]);
    assert_eq!((r["ok"].clone(), r["notes"].as_array().unwrap().len()), (json!(true), 3), "{r}");
}

#[test]
fn groups_are_saved_and_listed_for_other_graphs() {
    let (dir, mut state) = state_with(GROUPED, "save_groups");
    state.groups_dir = Some(dir.0.join("saved"));
    let list = |state: &PreviewState| body_json(&handle(state, get("/api/groups")));
    assert_eq!(list(&state)["groups"], json!([]));
    let file = |radius: f64| {
        let mut groups = serde_json::from_str::<JsonValue>(GROUPED).unwrap()["groups"].clone();
        groups["post"]["nodes"][0]["inputs"]["radius"] = json!(radius);
        json!({ "group": "post", "groups": groups }).to_string()
    };
    let save = |body: JsonValue| handle(&state, post("/api/groups/save", body));
    assert_eq!(save(json!({ "text": file(1.0) })).status, 200);
    assert_eq!(body_json(&save(json!({ "text": file(1.0) })))["same"], true);
    assert_eq!(save(json!({ "text": file(2.0) })).status, 409);
    assert_eq!(save(json!({ "text": file(2.0), "replace": true })).status, 200);
    assert_eq!(save(json!({ "text": "{}" })).status, 422);
    let saved = list(&state);
    assert_eq!(saved["groups"][0]["name"], "post");
    assert_eq!(saved["groups"][0]["meta"]["inputs"][0]["default"], json!(2.0));
    assert!(saved["groups"][0]["text"].as_str().unwrap().contains("\"radius\":2.0"));
    // Like every call, these need the token.
    assert_eq!(handle(&state, without_token(get("/api/groups"))).status, 401);
}

#[test]
fn a_dropped_preview_frees_its_port_and_ends_its_terminals() {
    let dir = TempDir::new("dropped");
    let path = dir.0.join("graph.json");
    fs::write(&path, r#"{ "nodes": [] }"#).unwrap();
    let preview = Preview::start(&path, Vec::new(), Some(0), true, algo_graph::default_registry()).unwrap();
    let port = preview.state.port;
    assert!(preview.address().starts_with(&format!("http://127.0.0.1:{port}/?token=")));
    assert!(TcpStream::connect((Ipv4Addr::LOCALHOST, port)).is_ok(), "it answers while open");
    let shell = || Spawn { program: None, cwd: dir.0.clone(), env: Vec::new(), cols: 80, rows: 24 };
    let state = Arc::clone(&preview.state);
    let terminals = state.terminals.as_ref().unwrap();
    terminals.spawn(shell()).unwrap();

    drop(preview);
    assert!(terminals.list().is_empty());
    assert!(terminals.spawn(shell()).is_err(), "no terminal opens in a closed preview");
    // The server's thread lets go of the port just after it is told to stop.
    let freed = (0..100).any(|_| {
        std::thread::sleep(Duration::from_millis(20));
        TcpListener::bind((Ipv4Addr::LOCALHOST, port)).is_ok()
    });
    assert!(freed, "port {port} is still taken");
}

#[test]
fn a_wrong_or_broken_graph_file_is_refused_before_serving() {
    let dir = TempDir::new("refused");
    let missing = dir.0.join("missing.json");
    assert!(check_graph_file(&missing).unwrap_err().contains("failed to read"));
    let broken = dir.0.join("broken.json");
    fs::write(&broken, "{ nodes").unwrap();
    assert!(check_graph_file(&broken).unwrap_err().contains("failed to parse"));
}

/// A square net held at its corners and pushed up, `count` x `count` quads.
fn vault(count: usize) -> JsonValue {
    json!({
        "nodes": [
            { "id": "grid", "op": "mesh_plane", "inputs": { "width": 10, "depth": 10, "u_count": count, "v_count": count } },
            { "id": "relax", "op": "form_find", "inputs": {
                "anchors": [[-5, -5, 0], [5, -5, 0], [5, 5, 0], [-5, 5, 0]], "load": [0, 0, 1], "mesh_strength": 400 } }
        ],
        "wires": [{ "from": "grid.mesh", "to": "relax.meshes" }],
        "outputs": ["relax.meshes", "relax.converged"]
    })
}

/// The vault with its corner at (5, 5, 0) pulled somewhere else.
fn pulled_to(count: usize, target: [f64; 3]) -> JsonValue {
    let mut graph = vault(count);
    graph["nodes"][1]["inputs"]["pull_points"] = json!([[5, 5, 0]]);
    graph["nodes"][1]["inputs"]["pull_targets"] = json!([target]);
    graph
}

/// What the page asks for while a point of `relax` is dragged.
fn drag_frame(state: &PreviewState, graph: &JsonValue) -> (JsonValue, [Vec<[f64; 3]>; 2]) {
    let resp = handle(
        state,
        post("/api/eval", json!({ "graph": graph, "format": "binary", "draft": true, "points_of": ["relax"], "pulling": "relax" })),
    );
    let (meta, bin) = decode_binary(&resp);
    let entry = &meta["particles"][0];
    assert_eq!(entry["node"], "relax", "{meta}");
    let points = ["start", "points"].map(|k| f64_points(bin, &entry[k]));
    (meta, points)
}

fn f64_points(bin: &[u8], r: &JsonValue) -> Vec<[f64; 3]> {
    let at = r["at"].as_u64().unwrap() as usize;
    let len = r["len"].as_u64().unwrap() as usize;
    let v: Vec<f64> = bin[at..at + len * 8].chunks(8).map(|c| f64::from_le_bytes(c.try_into().unwrap())).collect();
    v.chunks(3).map(|p| [p[0], p[1], p[2]]).collect()
}

/// A run's answer without what differs from one run to the next: times and what was kept.
fn result_of(state: &PreviewState, graph: &JsonValue) -> JsonValue {
    let mut r = body_json(&handle(state, post("/api/eval", json!({ "graph": graph }))));
    assert_eq!(r["ok"], true, "{r}");
    for key in ["eval_ms", "timing"] {
        r.as_object_mut().unwrap().remove(key);
    }
    r
}

#[test]
fn drag_frames_follow_the_pulled_point_and_settle_into_the_full_shape() {
    let (_dir, state) = state_with(GRAPH, "drag");
    result_of(&state, &vault(12));
    let corner = |p: &[f64; 3]| *p == [5.0, 5.0, 0.0];
    let mut last = Vec::new();
    for step in 1..=5 {
        let target = [5.0, 5.0, 0.4 * f64::from(step)];
        let (meta, [start, now]) = drag_frame(&state, &pulled_to(12, target));
        assert_eq!((start.len(), now.len()), (169, 169));
        let k = start.iter().position(corner).expect("the pulled point is named by where it starts");
        assert_eq!(now[k], target, "it is where the pointer has it");
        assert_ne!(now, last, "and the rest follows");
        assert_eq!(meta["draft"], true);
        last = now;
    }
    // The pointer rests: the page keeps asking until the shape has settled.
    let graph = pulled_to(12, [5.0, 5.0, 2.0]);
    let mut frames = 0;
    let settled = loop {
        let (meta, [_, now]) = drag_frame(&state, &graph);
        frames += 1;
        assert!(frames < 500, "it never settles");
        if meta["settled"] == true {
            break now;
        }
    };
    // This net has one shape in balance, so the frames end where the full run does.
    let resp = handle(&state, post("/api/eval", json!({ "graph": graph, "format": "binary", "points_of": ["relax"] })));
    let (meta, bin) = decode_binary(&resp);
    assert_eq!(meta["timing"]["nodes_run"], 1, "the full run is not the frames' result");
    for (a, b) in settled.iter().zip(f64_points(bin, &meta["particles"][0]["points"])) {
        assert!((0..3).all(|i| (a[i] - b[i]).abs() < 1e-3), "{a:?} is not {b:?}");
    }
}

#[test]
fn drag_frames_leave_later_runs_exports_and_the_file_as_they_were() {
    let graph = pulled_to(10, [6.0, 5.5, 1.5]);
    let (_fresh_dir, fresh) = state_with(GRAPH, "drag_fresh");
    let expected = result_of(&fresh, &graph);
    let export = |state: &PreviewState| handle(state, post("/api/export?format=obj", json!({ "graph": graph, "pulling": "relax" }))).body;
    let expected_file = export(&fresh);

    let (_dir, state) = state_with(GRAPH, "drag_after");
    result_of(&state, &vault(10));
    for target in [[5.0, 5.0, 3.0], [7.0, 7.0, 0.0], [6.0, 5.5, 1.5]] {
        let (_, [_, now]) = drag_frame(&state, &pulled_to(10, target));
        assert_eq!(now.len(), 121);
    }
    // Straight after a frame of the very same graph.
    assert_eq!(export(&state), expected_file);
    drag_frame(&state, &graph);
    assert_eq!(result_of(&state, &graph), expected);
    let working = body_json(&handle(&state, get("/api/working")));
    assert_eq!((working["source"].as_str(), working["text"].as_str()), (Some("file"), Some(GRAPH)));
    assert_eq!(fs::read_to_string(&state.graph_path).unwrap(), GRAPH);
}

#[test]
fn a_drag_frame_that_cannot_go_on_from_the_last_shape_runs_the_graph_as_sent() {
    let full = |graph: &JsonValue| {
        let (_dir, state) = state_with(GRAPH, "drag_full");
        drag_frame(&state, graph).1
    };
    let (_dir, state) = state_with(GRAPH, "drag_fallback");
    // Nothing has run yet.
    let graph = pulled_to(6, [5.0, 5.0, 1.0]);
    let (meta, points) = drag_frame(&state, &graph);
    assert_eq!((meta["settled"].clone(), points[1].len()), (json!(true), 49));
    // The model has other points than the last shape.
    let finer = pulled_to(8, [5.0, 5.0, 1.0]);
    let (meta, points) = drag_frame(&state, &finer);
    assert_eq!(meta["settled"], true);
    assert_eq!(points, full(&finer));
    // The iteration limit is wired, so there is no typing in another.
    let mut wired = pulled_to(8, [5.0, 5.0, 2.0]);
    wired["nodes"].as_array_mut().unwrap().push(json!({ "id": "limit", "op": "list_length", "inputs": { "list": vec![0; 5000] } }));
    wired["wires"].as_array_mut().unwrap().push(json!({ "from": "limit.length", "to": "relax.max_iterations" }));
    let (meta, points) = drag_frame(&state, &wired);
    assert_eq!(meta["settled"], true, "{meta}");
    assert_eq!(points, full(&wired));
    // A graph that can't run at all says why, as without a drag.
    let mut off = pulled_to(8, [5.0, 5.0, 2.0]);
    off["nodes"][1]["inputs"]["pull_points"] = json!([[5.2, 5, 0]]);
    let r = body_json(&handle(&state, post("/api/eval", json!({ "graph": off, "format": "binary", "pulling": "relax" }))));
    assert_eq!((r["ok"].clone(), r["node_id"].clone()), (json!(false), json!("relax")));
    assert!(r["message"].as_str().unwrap().contains("pull point 0"), "{r}");
}

#[test]
fn drag_frames_stay_short_on_a_model_that_takes_long_to_run() {
    let (_dir, state) = state_with(GRAPH, "drag_time");
    let first = body_json(&handle(&state, post("/api/eval", json!({ "graph": vault(32) }))));
    let full_ms = first["eval_ms"].as_f64().unwrap();
    let mut times: Vec<f64> = (1..=15)
        .map(|k| drag_frame(&state, &pulled_to(32, [5.0, 5.0, 0.1 * f64::from(k)])).0["eval_ms"].as_f64().unwrap())
        .collect();
    times.sort_by(f64::total_cmp);
    // 25 ms is what a frame aims at, whatever the build; the rest is room for a busy machine.
    assert!(times[7] < 100.0, "a frame takes {times:?} ms, the full run {full_ms} ms");
}

#[test]
fn nodes_that_cannot_be_pulled_say_why() {
    let (_dir, state) = state_with(GRAPH, "drag_why");
    let problem = |graph: &JsonValue| {
        let ask = json!({ "graph": graph, "format": "binary", "points_of": ["relax", "grid", "gone"] });
        let meta = decode_binary(&handle(&state, post("/api/eval", ask))).0;
        assert_eq!(meta["ok"], true, "{meta}");
        assert_eq!(meta["particles"].as_array().unwrap().len(), 1, "only form_find nodes have points to pull");
        assert!(meta["particles"][0].get("points").is_none(), "{meta}");
        meta["particles"][0]["problem"].as_str().unwrap().to_string()
    };
    let mut wired = vault(4);
    wired["nodes"].as_array_mut().unwrap().push(json!({ "id": "top", "op": "point", "inputs": { "x": 5, "y": 5, "z": 2 } }));
    wired["wires"].as_array_mut().unwrap().push(json!({ "from": "top.point", "to": "relax.pull_targets" }));
    wired["nodes"][1]["inputs"]["pull_points"] = json!([5, 5, 0]);
    assert_eq!(problem(&wired), "its pull_targets is wired from top.point");

    let mut branches = vault(4);
    branches["nodes"][0]["inputs"]["width"] = json!([10, 12]);
    branches["nodes"][1]["inputs"] = json!({});
    branches["nodes"].as_array_mut().unwrap().push(json!({ "id": "each", "op": "graft" }));
    branches["wires"] = json!([{ "from": "grid.mesh", "to": "each.data" }, { "from": "each.data", "to": "relax.meshes" }]);
    assert_eq!(problem(&branches), "it runs on 2 branches, and a pull would act on all of them");

    let mut looped = vault(4);
    looped["nodes"].as_array_mut().unwrap().extend([
        json!({ "id": "begin", "op": "loop_start", "inputs": { "iterations": 2 } }),
        json!({ "id": "end", "op": "loop_end" }),
    ]);
    looped["nodes"][1]["inputs"] = json!({});
    looped["wires"] = json!([
        { "from": "grid.mesh", "to": "begin.data_0" },
        { "from": "begin.loop", "to": "end.loop" },
        { "from": "begin.data_0", "to": "relax.meshes" },
        { "from": "relax.meshes", "to": "end.data_0" }
    ]);
    looped["outputs"] = json!(["end.data_0"]);
    assert_eq!(problem(&looped), "it runs in a loop, and a pull would act on every pass");

    let mut idle = vault(4);
    idle["outputs"] = json!(["grid.mesh"]);
    assert!(problem(&idle).contains("did not run"));

    // Without being asked, a run says nothing about them.
    let r = handle(&state, post("/api/eval", json!({ "graph": vault(4), "format": "binary" })));
    assert!(decode_binary(&r).0.get("particles").is_none());
}
