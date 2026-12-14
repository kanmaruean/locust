use std::fs;
use std::io::{self, BufRead, BufWriter, Write};
use std::path::Path;

use algo_core::{CameraView, RenderOptions, render_mesh_png};
use algo_graph::{
    GraphDoc, GraphError, NodeRegistry, OptimizeSpec, default_registry, evaluate, optimize, optimize_pareto,
    validate,
};
use base64::Engine as _;
use base64::engine::general_purpose::STANDARD as BASE64;
use serde_json::{Value, json};

use crate::export_io::{ExportKind, export_eval_output};

const SUPPORTED_PROTOCOL_VERSION: &str = "2024-11-05";

/// Run the Model Context Protocol (MCP) server over newline-delimited JSON-RPC 2.0 on stdio.
pub fn run_stdio_server() -> io::Result<()> {
    let registry = default_registry();
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = BufWriter::new(stdout.lock());

    for line_res in stdin.lock().lines() {
        let line = line_res?;
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }

        if let Some(response) = handle_jsonrpc_line(trimmed, &registry) {
            serde_json::to_writer(&mut out, &response)
                .map_err(|e| io::Error::other(e.to_string()))?;
            out.write_all(b"\n")?;
            out.flush()?;
        }
    }

    Ok(())
}

/// Process a single JSON-RPC 2.0 line; returns `None` for notifications (no `id`).
pub fn handle_jsonrpc_line(raw: &str, registry: &NodeRegistry) -> Option<Value> {
    let req: Value = match serde_json::from_str(raw) {
        Ok(v) => v,
        Err(err) => {
            return Some(json!({
                "jsonrpc": "2.0",
                "id": Value::Null,
                "error": { "code": -32700, "message": format!("Parse error: {err}") }
            }));
        }
    };

    let id = req.get("id").cloned();
    let method = match req.get("method").and_then(Value::as_str) {
        Some(m) => m,
        None => {
            return id.map(|req_id| {
                json!({
                    "jsonrpc": "2.0",
                    "id": req_id,
                    "error": { "code": -32600, "message": "Invalid Request: missing method" }
                })
            });
        }
    };

    // Notifications have no `id` and expect no response.
    let req_id = id?;
    let params = req.get("params").cloned().unwrap_or_else(|| json!({}));

    let response = match method {
        "initialize" => {
            let client_ver = params
                .get("protocolVersion")
                .and_then(Value::as_str)
                .unwrap_or(SUPPORTED_PROTOCOL_VERSION);
            json!({
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {
                    "protocolVersion": client_ver,
                    "capabilities": {
                        "tools": {}
                    },
                    "serverInfo": {
                        "name": "locust",
                        "version": env!("CARGO_PKG_VERSION")
                    }
                }
            })
        }
        "ping" => json!({
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {}
        }),
        "tools/list" => json!({
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {
                "tools": tool_definitions()
            }
        }),
        "tools/call" => handle_tool_call(req_id, &params, registry),
        other => json!({
            "jsonrpc": "2.0",
            "id": req_id,
            "error": {
                "code": -32601,
                "message": format!("Method not found: {other}")
            }
        }),
    };

    Some(response)
}

fn tool_definitions() -> Value {
    json!([
        {
            "name": "catalog",
            "description": "List all available Grasshopper-inspired parametric operators, their input/output ports, types, access modes (item/list/tree), defaults, and descriptions.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "category": {
                        "type": "string",
                        "description": "Optional category filter (e.g. list, tree, math, logic, point, vector, curve, transform, mesh, boolean, brep, structure, script)."
                    }
                }
            }
        },
        {
            "name": "validate_graph",
            "description": "Statically validate a declarative parametric graph JSON (checks unknown ops with typo hints, port names, wire types, missing required inputs, and cycles).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "graph": {
                        "description": "Declarative GraphDoc as a JSON object or JSON string."
                    }
                },
                "required": ["graph"]
            }
        },
        {
            "name": "eval_graph",
            "description": "Evaluate a parametric graph, return geometric diagnostics (B-Rep topology, bounding box, vertex/triangle counts, watertightness, surface area), and optionally export to .obj, .stl, .glb, or .step/.stp.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "graph": {
                        "description": "Declarative GraphDoc as a JSON object or JSON string."
                    },
                    "out_path": {
                        "type": "string",
                        "description": "Optional output file path (.obj, .stl, .glb, or .step/.stp)."
                    },
                    "format": {
                        "type": "string",
                        "enum": ["obj", "stl", "glb", "step"],
                        "description": "Optional explicit export format (otherwise inferred from out_path extension)."
                    }
                },
                "required": ["graph"]
            }
        },
        {
            "name": "render_graph",
            "description": "Evaluate a parametric graph and render a headless shaded+wireframe PNG preview (default 2x2 quad view: ISO, FRONT, RIGHT, TOP). Returns both JSON geometry stats and an inline PNG image for visual inspection.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "graph": {
                        "description": "Declarative GraphDoc as a JSON object or JSON string."
                    },
                    "out_path": {
                        "type": "string",
                        "description": "Optional file path to also save the rendered PNG on disk."
                    },
                    "width": {
                        "type": "integer",
                        "minimum": 32,
                        "maximum": 4096,
                        "default": 800
                    },
                    "height": {
                        "type": "integer",
                        "minimum": 32,
                        "maximum": 4096,
                        "default": 800
                    },
                    "view": {
                        "type": "string",
                        "enum": ["quad", "hero", "iso", "front", "back", "right", "left", "top"],
                        "default": "quad"
                    },
                    "wireframe": {
                        "type": "boolean",
                        "default": true
                    }
                },
                "required": ["graph"]
            }
        },
        {
            "name": "optimize_graph",
            "description": "Galapagos-style optimization: change numeric literal inputs (genes, like sliders) to minimize or maximize a numeric output, subject to bound constraints on other outputs. Methods: evolutionary (differential evolution, default) or annealing; deterministic per seed. Returns the start and best values (objective, genes, constraints), a per-generation history, and `best_graph` with the best genes written in. With two or more `objectives` instead of `objective` (Wallacei/Octopus-style), it returns the Pareto front (`report.front`, sorted by the first objective, `report.balanced` = index of the most balanced design) and `balanced_graph`; set `include_front_graphs` or `out_dir` to get every front design as a graph. If no design meets the constraints, `feasible` is false and only `least_violating_graph` is returned. See the Optimization part of docs/AI_GUIDE.md for the spec format.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "graph": {
                        "description": "Declarative GraphDoc as a JSON object or JSON string; may carry the setup in an `optimize` block."
                    },
                    "spec": {
                        "type": "object",
                        "description": "Optimization setup {genes, objective | objectives, constraints, solver}; overrides the graph's `optimize` block. Use `objective` (one output) for a single best design, or `objectives` (a list of two to four outputs, each {output, goal}) for a Pareto front; `solver.front_size` caps the front (default: population)."
                    },
                    "out_path": {
                        "type": "string",
                        "description": "Optional path to also write the best graph JSON (several objectives: the balanced design)."
                    },
                    "out_dir": {
                        "type": "string",
                        "description": "Several objectives: folder to write every front design into (front_01.json, ...)."
                    },
                    "include_front_graphs": {
                        "type": "boolean",
                        "description": "Several objectives: also return every front design as a graph in `front_graphs` (can be large)."
                    },
                    "method": {
                        "type": "string",
                        "enum": ["evolutionary", "annealing"]
                    },
                    "seed": { "type": "integer", "minimum": 0 },
                    "max_evaluations": { "type": "integer", "minimum": 1 }
                },
                "required": ["graph"]
            }
        }
    ])
}

fn handle_tool_call(req_id: Value, params: &Value, registry: &NodeRegistry) -> Value {
    let Some(name) = params.get("name").and_then(Value::as_str) else {
        return json!({
            "jsonrpc": "2.0",
            "id": req_id,
            "error": { "code": -32602, "message": "Missing tool name" }
        });
    };
    let args = params.get("arguments").cloned().unwrap_or_else(|| json!({}));

    let result = match name {
        "catalog" => call_catalog(&args, registry),
        "validate_graph" => call_validate(&args, registry),
        "eval_graph" => call_eval(&args, registry),
        "render_graph" => call_render(&args, registry),
        "optimize_graph" => call_optimize(&args, registry),
        other => {
            return json!({
                "jsonrpc": "2.0",
                "id": req_id,
                "error": { "code": -32602, "message": format!("Unknown tool: {other}") }
            });
        }
    };

    json!({
        "jsonrpc": "2.0",
        "id": req_id,
        "result": result
    })
}

fn tool_error(payload: Value) -> Value {
    json!({
        "isError": true,
        "content": [{
            "type": "text",
            "text": serde_json::to_string_pretty(&payload).unwrap_or_else(|_| payload.to_string())
        }]
    })
}

fn tool_text(payload: Value) -> Value {
    json!({
        "isError": false,
        "content": [{
            "type": "text",
            "text": serde_json::to_string_pretty(&payload).unwrap_or_else(|_| payload.to_string())
        }]
    })
}

fn parse_graph_arg(args: &Value) -> Result<GraphDoc, Value> {
    let Some(raw) = args.get("graph") else {
        return Err(json!({ "error": "missing required argument 'graph'" }));
    };
    if let Some(s) = raw.as_str() {
        serde_json::from_str::<GraphDoc>(s)
            .map_err(|e| json!({ "error": format!("failed to parse graph JSON string: {e}") }))
    } else {
        serde_json::from_value::<GraphDoc>(raw.clone())
            .map_err(|e| json!({ "error": format!("failed to deserialize graph object: {e}") }))
    }
}

fn call_catalog(args: &Value, registry: &NodeRegistry) -> Value {
    let category_filter = args.get("category").and_then(Value::as_str);
    let mut catalog = registry.catalog();
    if let Some(cat) = category_filter {
        catalog.retain(|n| n.category.eq_ignore_ascii_case(cat));
    }
    tool_text(json!({
        "count": catalog.len(),
        "operators": catalog
    }))
}

fn call_validate(args: &Value, registry: &NodeRegistry) -> Value {
    let doc = match parse_graph_arg(args) {
        Ok(d) => d,
        Err(e) => return tool_error(e),
    };
    let (report, order) = validate(&doc, registry);
    let payload = json!({
        "valid": report.valid,
        "eval_order": if report.valid { Some(order) } else { None },
        "issues": report.issues
    });
    if report.valid {
        tool_text(payload)
    } else {
        tool_error(payload)
    }
}

fn call_eval(args: &Value, registry: &NodeRegistry) -> Value {
    let doc = match parse_graph_arg(args) {
        Ok(d) => d,
        Err(e) => return tool_error(e),
    };
    let eval_output = match evaluate(&doc, registry) {
        Ok(res) => res,
        Err(GraphError::Validation(report)) => {
            return tool_error(json!({
                "error": "validation_failed",
                "issues": report.issues
            }));
        }
        Err(other) => return tool_error(json!({ "error": other.to_string() })),
    };

    let mut exported_to: Option<String> = None;
    let mut step_mode: Option<&'static str> = None;
    if let Some(out_str) = args.get("out_path").and_then(Value::as_str) {
        let out_path = Path::new(out_str);
        let explicit_fmt = args.get("format").and_then(Value::as_str);
        let kind = match ExportKind::from_str_or_ext(out_path, explicit_fmt) {
            Ok(k) => k,
            Err(e) => return tool_error(json!({ "error": e })),
        };
        match export_eval_output(&eval_output, out_path, kind) {
            Ok(mode) => {
                step_mode = mode;
                exported_to = Some(out_str.to_string());
            }
            Err(e) => return tool_error(json!({ "error": e })),
        }
    }

    tool_text(json!({
        "exported_to": exported_to,
        "step_mode": step_mode,
        "report": eval_output.inspection_report(&doc)
    }))
}

fn call_render(args: &Value, registry: &NodeRegistry) -> Value {
    let doc = match parse_graph_arg(args) {
        Ok(d) => d,
        Err(e) => return tool_error(e),
    };
    let eval_output = match evaluate(&doc, registry) {
        Ok(res) => res,
        Err(GraphError::Validation(report)) => {
            return tool_error(json!({
                "error": "validation_failed",
                "issues": report.issues
            }));
        }
        Err(other) => return tool_error(json!({ "error": other.to_string() })),
    };

    let mesh = match eval_output.collect_merged_mesh() {
        Ok(m) => m,
        Err(e) => return tool_error(json!({ "error": e })),
    };

    let width = u32::try_from(args.get("width").and_then(Value::as_u64).unwrap_or(800))
        .unwrap_or(u32::MAX);
    let height = u32::try_from(args.get("height").and_then(Value::as_u64).unwrap_or(800))
        .unwrap_or(u32::MAX);
    let wireframe = args
        .get("wireframe")
        .and_then(Value::as_bool)
        .unwrap_or(true);
    let view = match args.get("view").and_then(Value::as_str).unwrap_or("quad") {
        "quad" => CameraView::Quad,
        "hero" => CameraView::Hero,
        "iso" => CameraView::Iso,
        "front" => CameraView::Front,
        "back" => CameraView::Back,
        "right" => CameraView::Right,
        "left" => CameraView::Left,
        "top" => CameraView::Top,
        other => {
            return tool_error(json!({
                "error": format!("unknown view '{other}'; use quad, hero, iso, front, back, right, left, or top")
            }));
        }
    };

    let mut png_bytes = Vec::new();
    if let Err(e) = render_mesh_png(
        &mesh,
        RenderOptions {
            width,
            height,
            view,
            wireframe,
        },
        &mut png_bytes,
    ) {
        return tool_error(json!({ "error": e.to_string() }));
    }

    let mut saved_to: Option<String> = None;
    if let Some(out_str) = args.get("out_path").and_then(Value::as_str) {
        let out_path = Path::new(out_str);
        if let Some(parent) = out_path.parent().filter(|p| !p.as_os_str().is_empty())
            && let Err(e) = fs::create_dir_all(parent)
        {
            return tool_error(json!({ "error": format!("failed to create directory: {e}") }));
        }
        if let Err(e) = fs::write(out_path, &png_bytes) {
            return tool_error(json!({ "error": format!("failed to write PNG: {e}") }));
        }
        saved_to = Some(out_str.to_string());
    }

    let b64 = BASE64.encode(&png_bytes);
    let summary = json!({
        "saved_to": saved_to,
        "width": width,
        "height": height,
        "png_bytes": png_bytes.len(),
        "report": eval_output.inspection_report(&doc)
    });

    json!({
        "isError": false,
        "content": [
            {
                "type": "text",
                "text": serde_json::to_string_pretty(&summary).unwrap()
            },
            {
                "type": "image",
                "mimeType": "image/png",
                "data": b64
            }
        ]
    })
}

fn call_optimize(args: &Value, registry: &NodeRegistry) -> Value {
    let doc = match parse_graph_arg(args) {
        Ok(d) => d,
        Err(e) => return tool_error(e),
    };
    let mut spec = match args.get("spec") {
        Some(raw) => match serde_json::from_value::<OptimizeSpec>(raw.clone()) {
            Ok(s) => s,
            Err(e) => return tool_error(json!({ "error": format!("failed to parse spec: {e}") })),
        },
        None => match &doc.optimize {
            Some(s) => s.clone(),
            None => {
                return tool_error(json!({
                    "error": "the graph has no `optimize` block; pass `spec` or add one (see docs/AI_GUIDE.md)"
                }));
            }
        },
    };
    if let Some(m) = args.get("method") {
        match serde_json::from_value(m.clone()) {
            Ok(m) => spec.solver.method = m,
            Err(_) => return tool_error(json!({ "error": "method must be 'evolutionary' or 'annealing'" })),
        }
    }
    if let Some(seed) = args.get("seed").and_then(Value::as_u64) {
        spec.solver.seed = seed;
    }
    if let Some(n) = args.get("max_evaluations").and_then(Value::as_u64) {
        spec.solver.max_evaluations = Some(usize::try_from(n).unwrap_or(usize::MAX).max(1));
    }

    if spec.objectives.len() > 1 {
        return call_optimize_pareto(args, &doc, spec, registry);
    }
    if args.get("out_dir").is_some() || args.get("include_front_graphs").and_then(Value::as_bool) == Some(true) {
        return tool_error(json!({
            "error": "out_dir and include_front_graphs need a spec with two or more `objectives`"
        }));
    }

    let outcome = match optimize(&doc, &spec, registry) {
        Ok(o) => o,
        Err(GraphError::Validation(report)) => {
            return tool_error(json!({
                "error": "validation_failed",
                "issues": report.issues
            }));
        }
        Err(other) => return tool_error(json!({ "error": other.to_string() })),
    };
    let mut best_graph = outcome.best_graph;
    if best_graph.optimize.is_none() {
        best_graph.optimize = Some(spec);
    }

    let mut written_to: Option<String> = None;
    if let Some(out_str) = args.get("out_path").and_then(Value::as_str) {
        let text = serde_json::to_string_pretty(&best_graph).expect("graph serialization");
        if let Err(e) = fs::write(out_str, text + "\n") {
            return tool_error(json!({ "error": format!("failed to write '{out_str}': {e}") }));
        }
        written_to = Some(out_str.to_string());
    }

    tool_text(json!({
        "feasible": outcome.report.best.feasible,
        "written_to": written_to,
        "report": outcome.report,
        "best_graph": best_graph
    }))
}

fn call_optimize_pareto(args: &Value, doc: &GraphDoc, spec: OptimizeSpec, registry: &NodeRegistry) -> Value {
    let outcome = match optimize_pareto(doc, &spec, registry) {
        Ok(o) => o,
        Err(GraphError::Validation(report)) => {
            return tool_error(json!({
                "error": "validation_failed",
                "issues": report.issues
            }));
        }
        Err(other) => return tool_error(json!({ "error": other.to_string() })),
    };
    let graphs: Vec<GraphDoc> = outcome
        .front_graphs
        .into_iter()
        .map(|mut g| {
            if g.optimize.is_none() {
                g.optimize = Some(spec.clone());
            }
            g
        })
        .collect();
    let report = outcome.report;
    // Without a feasible front, the one design is the least-violating, and it is returned
    // under that name so it is never taken for a valid trade-off design.
    let chosen_graph = graphs[report.balanced.unwrap_or(0)].clone();
    let write = |path: &Path, g: &GraphDoc| -> Result<(), Value> {
        let text = serde_json::to_string_pretty(g).expect("graph serialization");
        fs::write(path, text + "\n")
            .map_err(|e| tool_error(json!({ "error": format!("failed to write '{}': {e}", path.display()) })))
    };

    let mut written_to: Option<String> = None;
    if let Some(out_str) = args.get("out_path").and_then(Value::as_str) {
        if let Err(e) = write(Path::new(out_str), &chosen_graph) {
            return e;
        }
        written_to = Some(out_str.to_string());
    }
    let mut front_files: Vec<String> = Vec::new();
    if let Some(dir) = args.get("out_dir").and_then(Value::as_str) {
        let dir = Path::new(dir);
        if let Err(e) = fs::create_dir_all(dir) {
            return tool_error(json!({ "error": format!("failed to create '{}': {e}", dir.display()) }));
        }
        // Old front files from an earlier run would mix with this one.
        if let Err(e) = crate::clear_front_dir(dir) {
            return tool_error(json!({ "error": e }));
        }
        let width = graphs.len().to_string().len().max(2);
        let front = if report.feasible { &graphs[..] } else { &[] };
        for (i, g) in front.iter().enumerate() {
            let path = dir.join(format!("front_{:0width$}.json", i + 1));
            if let Err(e) = write(&path, g) {
                return e;
            }
            front_files.push(path.display().to_string());
        }
    }
    let include = args.get("include_front_graphs").and_then(Value::as_bool).unwrap_or(false);

    let feasible = report.feasible;
    let mut payload = json!({
        "feasible": feasible,
        "written_to": written_to,
        "front_written_to": front_files,
        "report": report,
    });
    if feasible {
        payload["balanced_graph"] = json!(chosen_graph);
    } else {
        payload["least_violating_graph"] = json!(chosen_graph);
    }
    if include && feasible {
        payload["front_graphs"] = json!(graphs);
    }
    tool_text(payload)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mcp_lifecycle_and_render_tool_return_png_image() {
        let reg = default_registry();

        let init = handle_jsonrpc_line(
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05"}}"#,
            &reg,
        )
        .unwrap();
        assert_eq!(init["result"]["serverInfo"]["name"], "locust");

        // Notifications produce no response.
        assert!(
            handle_jsonrpc_line(
                r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#,
                &reg,
            )
            .is_none()
        );

        let list =
            handle_jsonrpc_line(r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#, &reg).unwrap();
        assert_eq!(list["result"]["tools"].as_array().unwrap().len(), 5);

        let render_req = json!({
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/call",
            "params": {
                "name": "render_graph",
                "arguments": {
                    "width": 160,
                    "height": 160,
                    "view": "quad",
                    "graph": {
                        "name": "mcp_cube",
                        "nodes": [
                            { "id": "b", "op": "box", "inputs": { "size_x": 2.0, "size_y": 2.0, "size_z": 2.0 } }
                        ],
                        "outputs": ["b.mesh"]
                    }
                }
            }
        });
        let render_res = handle_jsonrpc_line(&render_req.to_string(), &reg).unwrap();
        assert_eq!(render_res["result"]["isError"], false);
        let content = render_res["result"]["content"].as_array().unwrap();
        assert_eq!(content.len(), 2);
        assert_eq!(content[1]["type"], "image");
        assert_eq!(content[1]["mimeType"], "image/png");
        let decoded = BASE64
            .decode(content[1]["data"].as_str().unwrap())
            .unwrap();
        assert_eq!(&decoded[0..8], b"\x89PNG\r\n\x1a\n");
    }

    #[test]
    fn mcp_optimize_tool_returns_best_graph() {
        let reg = default_registry();
        let req = json!({
            "jsonrpc": "2.0",
            "id": 9,
            "method": "tools/call",
            "params": {
                "name": "optimize_graph",
                "arguments": {
                    "seed": 4,
                    "graph": {
                        "nodes": [
                            { "id": "dx", "op": "math_sub", "inputs": { "a": 0.0, "b": 2.0 } },
                            { "id": "sq", "op": "math_pow", "inputs": { "exponent": 2.0 } }
                        ],
                        "wires": [{ "from": "dx.result", "to": "sq.base" }],
                        "outputs": ["sq.result"],
                        "optimize": {
                            "genes": [{ "input": "dx.a", "min": -5, "max": 5, "step": 0.5 }],
                            "objective": { "output": "sq.result" },
                            "solver": { "population": 8, "generations": 15 }
                        }
                    }
                }
            }
        });
        let res = handle_jsonrpc_line(&req.to_string(), &reg).unwrap();
        assert_eq!(res["result"]["isError"], false);
        let text = res["result"]["content"][0]["text"].as_str().unwrap();
        let payload: Value = serde_json::from_str(text).unwrap();
        assert_eq!(payload["feasible"], true);
        assert_eq!(payload["report"]["best"]["objective"], 0.0);
        assert_eq!(payload["best_graph"]["nodes"][0]["inputs"]["a"], 2.0);
        assert!(payload["best_graph"]["optimize"].is_object());
    }

    #[test]
    fn mcp_optimize_tool_returns_a_pareto_front_for_several_objectives() {
        // f1 = x^2, f2 = (x - 2)^2: the front is x in [0, 2].
        let reg = default_registry();
        let req = json!({
            "jsonrpc": "2.0",
            "id": 10,
            "method": "tools/call",
            "params": {
                "name": "optimize_graph",
                "arguments": {
                    "include_front_graphs": true,
                    "graph": {
                        "nodes": [
                            { "id": "x", "op": "math_add", "inputs": { "a": 5.0, "b": 0.0 } },
                            { "id": "xm2", "op": "math_sub", "inputs": { "b": 2.0 } },
                            { "id": "f1", "op": "math_pow", "inputs": { "exponent": 2.0 } },
                            { "id": "f2", "op": "math_pow", "inputs": { "exponent": 2.0 } }
                        ],
                        "wires": [
                            { "from": "x.result", "to": "f1.base" },
                            { "from": "x.result", "to": "xm2.a" },
                            { "from": "xm2.result", "to": "f2.base" }
                        ],
                        "outputs": ["f1.result", "f2.result"],
                        "optimize": {
                            "genes": [{ "input": "x.a", "min": -5, "max": 5, "step": 0.25 }],
                            "objectives": [{ "output": "f1.result" }, { "output": "f2.result" }],
                            "solver": { "population": 10, "generations": 20, "front_size": 9 }
                        }
                    }
                }
            }
        });
        let res = handle_jsonrpc_line(&req.to_string(), &reg).unwrap();
        assert_eq!(res["result"]["isError"], false);
        let text = res["result"]["content"][0]["text"].as_str().unwrap();
        let payload: Value = serde_json::from_str(text).unwrap();
        assert_eq!(payload["feasible"], true);
        // The grid has exactly 9 designs in [0, 2]: all of them form the front.
        let front = payload["report"]["front"].as_array().unwrap();
        assert_eq!(front.len(), 9);
        assert_eq!(payload["front_graphs"].as_array().unwrap().len(), 9);
        let b = payload["report"]["balanced"].as_u64().unwrap() as usize;
        assert_eq!(front[b]["genes"][0]["value"], 1.0);
        assert_eq!(payload["balanced_graph"]["nodes"][0]["inputs"]["a"], 1.0);

        // The front options need two or more objectives.
        let mut single = req.clone();
        let opt = &mut single["params"]["arguments"]["graph"]["optimize"];
        opt["objective"] = opt["objectives"][0].clone();
        opt.as_object_mut().unwrap().remove("objectives");
        opt["solver"].as_object_mut().unwrap().remove("front_size");
        let res = handle_jsonrpc_line(&single.to_string(), &reg).unwrap();
        assert_eq!(res["result"]["isError"], true);
        let text = res["result"]["content"][0]["text"].as_str().unwrap();
        assert!(text.contains("two or more `objectives`"), "{text}");
    }
}
