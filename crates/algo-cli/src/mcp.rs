use std::fs::{self, File};
use std::io::{self, BufRead, BufWriter, Write};
use std::path::Path;

use algo_core::export::{write_glb, write_mesh_step_faceted, write_obj, write_stl_binary};
use algo_core::{CameraView, RenderOptions, render_mesh_png, write_step};
use algo_graph::{GraphDoc, GraphError, NodeRegistry, default_registry, evaluate, validate};
use base64::Engine as _;
use base64::engine::general_purpose::STANDARD as BASE64;
use serde_json::{Value, json};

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
                        "description": "Optional category filter (e.g. list, tree, math, point, vector, curve, transform, mesh, boolean)."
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
        let fmt = args
            .get("format")
            .and_then(Value::as_str)
            .map(str::to_ascii_lowercase)
            .or_else(|| {
                out_path
                    .extension()
                    .and_then(|s| s.to_str())
                    .map(str::to_ascii_lowercase)
            });

        if let Some(parent) = out_path.parent().filter(|p| !p.as_os_str().is_empty())
            && let Err(e) = fs::create_dir_all(parent)
        {
            return tool_error(json!({ "error": format!("failed to create directory: {e}") }));
        }

        let res = match fmt.as_deref() {
            Some("step" | "stp") => {
                if let Ok(breps) = eval_output.collect_breps(&doc) {
                    let file = match File::create(out_path) {
                        Ok(f) => f,
                        Err(e) => {
                            return tool_error(
                                json!({ "error": format!("failed to create file: {e}") }),
                            );
                        }
                    };
                    let mut writer = BufWriter::new(file);
                    step_mode = Some("advanced_nurbs_brep");
                    write_step(&breps, &mut writer)
                } else {
                    let mesh = match eval_output.collect_merged_mesh(&doc) {
                        Ok(m) => m,
                        Err(e) => return tool_error(json!({ "error": e })),
                    };
                    let file = match File::create(out_path) {
                        Ok(f) => f,
                        Err(e) => {
                            return tool_error(
                                json!({ "error": format!("failed to create file: {e}") }),
                            );
                        }
                    };
                    let mut writer = BufWriter::new(file);
                    step_mode = Some("faceted_brep");
                    write_mesh_step_faceted(&mesh, &mut writer)
                }
            }
            Some("obj" | "stl" | "glb") => {
                let mesh = match eval_output.collect_merged_mesh(&doc) {
                    Ok(m) => m,
                    Err(e) => return tool_error(json!({ "error": e })),
                };
                let file = match File::create(out_path) {
                    Ok(f) => f,
                    Err(e) => {
                        return tool_error(json!({ "error": format!("failed to create file: {e}") }));
                    }
                };
                let mut writer = BufWriter::new(file);
                match fmt.as_deref() {
                    Some("obj") => write_obj(&mesh, &mut writer),
                    Some("stl") => write_stl_binary(&mesh, &mut writer),
                    Some("glb") => write_glb(&mesh, &mut writer),
                    _ => unreachable!(),
                }
            }
            other => {
                return tool_error(json!({
                    "error": format!("unsupported export format {:?}; use obj, stl, glb, or step", other)
                }));
            }
        };
        if let Err(e) = res {
            return tool_error(json!({ "error": format!("export failed: {e}") }));
        }
        exported_to = Some(out_str.to_string());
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

    let mesh = match eval_output.collect_merged_mesh(&doc) {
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
        assert_eq!(list["result"]["tools"].as_array().unwrap().len(), 4);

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
}
