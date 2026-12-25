use std::fs;
use std::io::{self, BufRead, BufWriter, Write};
use std::path::{Path, PathBuf};

use algo_core::{CameraView, RenderOptions};
use algo_graph::groups::GroupFile;
use algo_graph::{
    GraphDoc, GraphError, NodeRegistry, OptimizeSpec, default_registry, evaluate, optimize, optimize_pareto,
    validate,
};
use base64::Engine as _;
use base64::engine::general_purpose::STANDARD as BASE64;
use serde_json::{Value, json};

use crate::export_io::{Picture, ExportKind, StepRequirement, StepWritten, after_export, export_eval_output};
use crate::preview::link::PreviewLink;
use crate::saved_groups::{self, Kept};

const SUPPORTED_PROTOCOL_VERSION: &str = "2024-11-05";

/// Whether tool calls reach an open `locust preview` window.
#[derive(Debug, Clone)]
pub enum PreviewMode {
    Off,
    /// Look for one on every call (environment, then session files): a preview opened after
    /// the MCP server started is still found.
    Discover,
    /// A given window (tests).
    #[cfg_attr(not(test), allow(dead_code))]
    Fixed(PreviewLink),
}

impl PreviewMode {
    fn link(&self) -> Option<PreviewLink> {
        match self {
            PreviewMode::Off => None,
            PreviewMode::Discover => PreviewLink::discover(),
            PreviewMode::Fixed(link) => Some(link.clone()),
        }
    }
}

/// Run the Model Context Protocol (MCP) server over newline-delimited JSON-RPC 2.0 on stdio.
pub fn run_stdio_server(preview: PreviewMode) -> io::Result<()> {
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

        if let Some(response) = handle_jsonrpc_line_with(trimmed, &registry, &preview) {
            serde_json::to_writer(&mut out, &response)
                .map_err(|e| io::Error::other(e.to_string()))?;
            out.write_all(b"\n")?;
            out.flush()?;
        }
    }

    Ok(())
}

/// Process a single JSON-RPC 2.0 line with no preview window linked; returns `None` for
/// notifications (no `id`).
#[cfg(test)]
pub fn handle_jsonrpc_line(raw: &str, registry: &NodeRegistry) -> Option<Value> {
    handle_jsonrpc_line_with(raw, registry, &PreviewMode::Off)
}

/// Process a single JSON-RPC 2.0 line; returns `None` for notifications (no `id`).
pub fn handle_jsonrpc_line_with(raw: &str, registry: &NodeRegistry, preview: &PreviewMode) -> Option<Value> {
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
        "tools/call" => handle_tool_call(req_id, &params, registry, preview),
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
            "description": "List all available parametric operators, their input/output ports, types, access modes (item/list/tree), defaults, and descriptions.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "category": {
                        "type": "string",
                        "description": "Optional category filter (e.g. list, tree, math, logic, point, vector, plane, curve, transform, mesh, boolean, brep, structure, script, random)."
                    }
                }
            }
        },
        {
            "name": "validate_graph",
            "description": "Statically validate a declarative parametric graph JSON (checks unknown ops with typo hints, port names, wire types, missing required inputs, cycles, and the graph's node `groups`).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "files": {
                        "type": "object",
                        "additionalProperties": { "type": "string" },
                        "description": "Optional files to load into node inputs for this run, as {\"NODE.PORT\": \"/path/to/file\"}, like `--file` on the command line: the file's text (or a base64 data URL for a binary file) becomes that input's value. Use it for `import_mesh.file` (OBJ, STL), `import_step.file` (STEP), `import_ifc.file` (IFC), `import_revit.file` (Revit families), `import_dxf.file` (DXF) and `drawing_image.file` (PNG, JPEG), or EPW weather for `weather_data.weather`."
                    },
                    "graph": {
                        "description": "Declarative GraphDoc as a JSON object or JSON string."
                    }
                },
                "required": ["graph"]
            }
        },
        {
            "name": "eval_graph",
            "description": "Evaluate a parametric graph, return geometric diagnostics (B-Rep topology, bounding box, vertex/triangle counts, watertightness, surface area), and optionally export to .obj, .stl, .glb, or .step/.stp (geometry), .dxf, .svg or .pdf (drawings from `drawing_view`, `drawing_section`, `drawing_sheet` and `drawing_layout`, or curves), or .ifc (frames, walls and slabs from the `building_` nodes, for BIM programs), or .csv (tables from `parts_list`, `cutting_sheets` and `equipment_list`).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "files": {
                        "type": "object",
                        "additionalProperties": { "type": "string" },
                        "description": "Optional files to load into node inputs for this run, as {\"NODE.PORT\": \"/path/to/file\"}, like `--file` on the command line: the file's text (or a base64 data URL for a binary file) becomes that input's value. Use it for `import_mesh.file` (OBJ, STL), `import_step.file` (STEP), `import_ifc.file` (IFC), `import_revit.file` (Revit families), `import_dxf.file` (DXF) and `drawing_image.file` (PNG, JPEG), or EPW weather for `weather_data.weather`."
                    },
                    "graph": {
                        "description": "Declarative GraphDoc as a JSON object or JSON string."
                    },
                    "out_path": {
                        "type": "string",
                        "description": "Optional output file path (.obj, .stl, .glb, .step/.stp, .dxf, .svg, .pdf, .ifc, or .csv)."
                    },
                    "show_in_preview": {
                        "type": "boolean",
                        "default": true,
                        "description": "When a `locust preview` window is open, show this graph there after it evaluates (as an unsaved edit the user can undo or save). Set false for scratch graphs."
                    },
                    "preview_note": {
                        "type": "string",
                        "description": "Optional short note shown with the graph in the preview window, e.g. what changed."
                    },
                    "format": {
                        "type": "string",
                        "enum": ["obj", "stl", "glb", "step", "dxf", "svg", "pdf", "ifc", "csv"],
                        "description": "Optional explicit export format (otherwise inferred from out_path extension)."
                    },
                    "sheet": {
                        "type": "string",
                        "description": "Optional name of one sheet of a drawing with sheets (from `drawing_layout`), to write only that one as .pdf or .svg, at the paper's size. Without it a .pdf has a page for each sheet and an .svg shows them side by side; a .dxf always holds every sheet."
                    },
                    "step": {
                        "type": "string",
                        "enum": ["auto", "exact"],
                        "default": "auto",
                        "description": "STEP files allowed: `auto` writes exact NURBS for B-Rep solids and faceted triangles (one flat face each, not editable in CAD) for meshes; `exact` fails instead of writing a faceted file. Use `exact` when the user needs an editable CAD part."
                    }
                },
                "required": ["graph"]
            }
        },
        {
            "name": "render_graph",
            "description": "Evaluate a parametric graph and render a headless shaded+wireframe PNG preview (default 2x2 quad view: ISO, FRONT, RIGHT, TOP). A graph that outputs only drawings renders its drawing, or its sheets when it has any. Returns both JSON geometry stats and an inline PNG image for visual inspection.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "files": {
                        "type": "object",
                        "additionalProperties": { "type": "string" },
                        "description": "Optional files to load into node inputs for this run, as {\"NODE.PORT\": \"/path/to/file\"}, like `--file` on the command line: the file's text (or a base64 data URL for a binary file) becomes that input's value. Use it for `import_mesh.file` (OBJ, STL), `import_step.file` (STEP), `import_ifc.file` (IFC), `import_revit.file` (Revit families), `import_dxf.file` (DXF) and `drawing_image.file` (PNG, JPEG), or EPW weather for `weather_data.weather`."
                    },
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
                    },
                    "sheet": {
                        "type": "string",
                        "description": "Optional name of one sheet of a drawing with sheets (from `drawing_layout`) to show; without it all sheets are shown side by side, which leaves little detail for each."
                    },
                    "show_in_preview": {
                        "type": "boolean",
                        "default": true,
                        "description": "When a `locust preview` window is open, show this graph there after it evaluates (as an unsaved edit the user can undo or save). Set false for scratch graphs."
                    },
                    "preview_note": {
                        "type": "string",
                        "description": "Optional short note shown with the graph in the preview window, e.g. what changed."
                    }
                },
                "required": ["graph"]
            }
        },
        {
            "name": "preview_get_graph",
            "description": "Read the graph open in the user's `locust preview` window, including edits they made there and have not saved (sliders, values). Start from this when the user asks to change 'the model' or 'what I have open'. Fails when no preview window is open.",
            "inputSchema": {
                "type": "object",
                "properties": {}
            }
        },
        {
            "name": "preview_show_graph",
            "description": "Show a graph in the user's open `locust preview` window right away: the window loads it as an unsaved edit, runs it and redraws the 3D view, so the user watches your changes live. They can undo it, or press Save to write it to their file. eval_graph and render_graph already do this after a successful run unless show_in_preview is false. Fails when no preview window is open.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "graph": {
                        "type": ["object", "string"],
                        "description": "Declarative GraphDoc as a JSON object or JSON string."
                    },
                    "note": {
                        "type": "string",
                        "description": "Optional short note shown with it, e.g. 'raised the tower to 30 m'."
                    }
                },
                "required": ["graph"]
            }
        },
        {
            "name": "list_groups",
            "description": "List the user's saved node groups: sets of nodes that work as one node, kept for use in any graph. To use one, copy its `groups` entries into the graph's own `groups` and add a node with op `group:NAME`. Without `name`, gives every group's inputs and outputs; with it, also that group's definition.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "name": {
                        "type": "string",
                        "description": "Optional: one group, with its definition."
                    }
                }
            }
        },
        {
            "name": "save_group",
            "description": "Save a group defined in a graph's `groups` (with the groups inside it) so the user can use it in other graphs. Only when the user wants to keep it: it writes a file to their folder of saved groups.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "graph": {
                        "description": "Declarative GraphDoc that defines the group, as a JSON object or JSON string."
                    },
                    "name": {
                        "type": "string",
                        "description": "The group's name in the graph."
                    },
                    "replace": {
                        "type": "boolean",
                        "default": false,
                        "description": "Replace another version saved under this name. Ask the user first."
                    }
                },
                "required": ["graph", "name"]
            }
        },
        {
            "name": "optimize_graph",
            "description": "Optimization: change numeric literal inputs (genes, like sliders) to minimize or maximize a numeric output, subject to bound constraints on other outputs. Methods: evolutionary (differential evolution, default) or annealing; deterministic per seed. Returns the start and best values (objective, genes, constraints), a per-generation history, and `best_graph` with the best genes written in. With two or more `objectives` instead of `objective`, it returns the Pareto front (`report.front`, sorted by the first objective, `report.balanced` = index of the most balanced design) and `balanced_graph`; set `include_front_graphs` or `out_dir` to get every front design as a graph. If no design meets the constraints, `feasible` is false and only `least_violating_graph` is returned. See the Optimization part of docs/AI_GUIDE.md for the spec format.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "files": {
                        "type": "object",
                        "additionalProperties": { "type": "string" },
                        "description": "Optional files to load into node inputs for this run, as {\"NODE.PORT\": \"/path/to/file\"}, like `--file` on the command line: the file's text (or a base64 data URL for a binary file) becomes that input's value. Use it for `import_mesh.file` (OBJ, STL), `import_step.file` (STEP), `import_ifc.file` (IFC), `import_revit.file` (Revit families), `import_dxf.file` (DXF) and `drawing_image.file` (PNG, JPEG), or EPW weather for `weather_data.weather`."
                    },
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

fn handle_tool_call(req_id: Value, params: &Value, registry: &NodeRegistry, preview: &PreviewMode) -> Value {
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
        "eval_graph" => call_eval(&args, registry, preview),
        "render_graph" => call_render(&args, registry, preview),
        "optimize_graph" => call_optimize(&args, registry),
        "list_groups" => call_list_groups(&args, registry, crate::saved_groups::dir()),
        "save_group" => call_save_group(&args, registry, crate::saved_groups::dir()),
        "preview_get_graph" => call_preview_get(preview),
        "preview_show_graph" => call_preview_show(&args, preview),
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

/// The `graph` argument with the files of the `files` argument ({"NODE.PORT": "/path"}) loaded
/// into their inputs, as `--file` does, and what to put back before a graph is written out.
fn parse_graph_with_files(args: &Value) -> Result<(GraphDoc, crate::text_inputs::Injected), Value> {
    let mut doc = parse_graph_arg(args)?;
    let Some(files) = args.get("files") else {
        return Ok((doc, crate::text_inputs::Injected::default()));
    };
    let Some(map) = files.as_object() else {
        return Err(json!({ "error": "'files' must be an object mapping NODE.PORT to a file path, e.g. {\"part.file\": \"/home/me/bracket.step\"}" }));
    };
    let mut specs = Vec::new();
    for (endpoint, path) in map {
        let Some(path) = path.as_str() else {
            return Err(json!({ "error": format!("files['{endpoint}'] must be a file path string") }));
        };
        specs.push((endpoint.clone(), std::path::PathBuf::from(path)));
    }
    let loaded = crate::text_inputs::load_files(&specs).map_err(|e| json!({ "error": e }))?;
    let injected = crate::text_inputs::inject_loaded(&mut doc, &loaded).map_err(|e| json!({ "error": e }))?;
    Ok((doc, injected))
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

fn call_list_groups(args: &Value, registry: &NodeRegistry, dir: Result<PathBuf, String>) -> Value {
    let dir = match dir {
        Ok(d) => d,
        Err(e) => return tool_error(json!({ "error": e })),
    };
    if let Some(name) = args.get("name").and_then(Value::as_str) {
        return match saved_groups::load(&dir, name, registry) {
            Ok(s) => tool_text(s.to_json(true)),
            Err(e) => tool_error(json!({ "error": e })),
        };
    }
    let (saved, notes) = saved_groups::list(&dir, registry);
    tool_text(json!({
        "folder": dir.display().to_string(),
        "groups": saved.iter().map(|s| s.to_json(false)).collect::<Vec<_>>(),
        "notes": notes,
    }))
}

fn call_save_group(args: &Value, registry: &NodeRegistry, dir: Result<PathBuf, String>) -> Value {
    let doc = match parse_graph_arg(args) {
        Ok(d) => d,
        Err(e) => return tool_error(e),
    };
    let Some(name) = args.get("name").and_then(Value::as_str) else {
        return tool_error(json!({ "error": "missing required argument 'name'" }));
    };
    let replace = args.get("replace").and_then(Value::as_bool).unwrap_or(false);
    let done = dir.and_then(|dir| {
        let file = GroupFile::from_groups(&doc.groups, name)?;
        saved_groups::save(&dir, &file, replace, registry)
    });
    match done {
        Ok((Kept::Taken, path)) => tool_error(json!({
            "error": format!("another version of '{name}' is saved already; ask the user, then pass `replace`: true, or give this group another name"),
            "path": path.display().to_string(),
        })),
        Ok((kept, path)) => tool_text(json!({
            "saved": name,
            "result": match kept { Kept::Replaced => "replaced", Kept::Same => "already saved", _ => "new" },
            "path": path.display().to_string(),
        })),
        Err(e) => tool_error(json!({ "error": e })),
    }
}

fn call_validate(args: &Value, registry: &NodeRegistry) -> Value {
    let (doc, _injected) = match parse_graph_with_files(args) {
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

fn call_eval(args: &Value, registry: &NodeRegistry, preview: &PreviewMode) -> Value {
    let (doc, _injected) = match parse_graph_with_files(args) {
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
    let mut step_written: Option<StepWritten> = None;
    let mut export_note: Option<String> = None;
    if let Some(out_str) = args.get("out_path").and_then(Value::as_str) {
        let out_path = Path::new(out_str);
        let explicit_fmt = args.get("format").and_then(Value::as_str);
        let kind = match ExportKind::from_str_or_ext(out_path, explicit_fmt) {
            Ok(k) => k,
            Err(e) => return tool_error(json!({ "error": e })),
        };
        let step = match StepRequirement::parse(args.get("step").and_then(Value::as_str)) {
            Ok(s) => s,
            Err(e) => return tool_error(json!({ "error": e })),
        };
        let sheet = args.get("sheet").and_then(Value::as_str);
        match export_eval_output(&eval_output, out_path, kind, step, sheet) {
            Ok(written) => {
                step_written = written;
                export_note = after_export(&eval_output, kind, out_path, sheet);
                exported_to = Some(out_str.to_string());
            }
            Err(e) => return tool_error(json!({ "error": e })),
        }
    }

    let mut payload = json!({
        "exported_to": exported_to,
        "step_mode": step_written.map(|s| s.mode),
        "step_faces": step_written.map(|s| s.faces),
        "export_note": export_note,
        "report": eval_output.inspection_report(&doc)
    });
    if let Some(shown) = show_in_preview(args, preview) {
        payload["preview"] = shown;
    }
    tool_text(payload)
}

fn call_render(args: &Value, registry: &NodeRegistry, preview: &PreviewMode) -> Value {
    let (doc, _injected) = match parse_graph_with_files(args) {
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

    let picture = match Picture::of(&eval_output, args.get("sheet").and_then(Value::as_str)) {
        Ok(p) => p,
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
    if let Err(e) = picture.write_png(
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
    let mut summary = json!({
        "saved_to": saved_to,
        "width": width,
        "height": height,
        "png_bytes": png_bytes.len(),
        "report": eval_output.inspection_report(&doc)
    });
    if let Some(shown) = show_in_preview(args, preview) {
        summary["preview"] = shown;
    }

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

/// The `graph` argument as JSON text: a string as the AI wrote it, an object pretty-printed.
fn graph_text_arg(args: &Value) -> Option<String> {
    match args.get("graph")? {
        Value::String(s) => Some(s.clone()),
        other => serde_json::to_string_pretty(other).ok(),
    }
}

/// After a graph evaluated, show it in an open preview window (unless `show_in_preview` is
/// false). `None` when no window is open; a failure to reach one is reported, never fatal.
fn show_in_preview(args: &Value, preview: &PreviewMode) -> Option<Value> {
    if args.get("show_in_preview").and_then(Value::as_bool) == Some(false) {
        return None;
    }
    let link = preview.link()?;
    let text = graph_text_arg(args)?;
    let note = args.get("preview_note").and_then(Value::as_str);
    Some(match link.show_graph(&text, "mcp", note) {
        Ok(r) => json!({
            "shown": true,
            "url": link.url(),
            "graph_path": r.get("graph_path"),
            "window_open": r.get("page_open"),
            "hint": "Shown in the user's preview window as an unsaved edit; it reaches the file only when they press Save.",
        }),
        Err(e) => json!({ "shown": false, "error": e }),
    })
}

const NO_PREVIEW: &str = "No `locust preview` window is open (or LOCUST_PREVIEW=off). Ask the user to run `locust preview GRAPH.json`; AI tools started in its terminal find it on their own.";

fn call_preview_get(preview: &PreviewMode) -> Value {
    let Some(link) = preview.link() else {
        return tool_error(json!({ "error": NO_PREVIEW }));
    };
    let body = match link.working_graph() {
        Ok(b) => b,
        Err(e) => return tool_error(json!({ "error": e })),
    };
    let text = body.get("text").and_then(Value::as_str).unwrap_or_default();
    let graph = serde_json::from_str::<Value>(text).unwrap_or_else(|_| Value::String(text.to_string()));
    tool_text(json!({
        "url": link.url(),
        "graph_path": body.get("graph_path"),
        "source": body.get("source"),
        "unsaved_edits": body.get("unsaved"),
        "graph": graph,
    }))
}

fn call_preview_show(args: &Value, preview: &PreviewMode) -> Value {
    if let Err(e) = parse_graph_arg(args) {
        return tool_error(e);
    }
    let Some(link) = preview.link() else {
        return tool_error(json!({ "error": NO_PREVIEW }));
    };
    let text = graph_text_arg(args).unwrap_or_default();
    let note = args.get("note").and_then(Value::as_str);
    match link.show_graph(&text, "mcp", note) {
        Ok(r) => tool_text(json!({
            "shown": true,
            "url": link.url(),
            "graph_path": r.get("graph_path"),
            "window_open": r.get("page_open"),
            "hint": "The window runs the graph and shows it as an unsaved edit; the user can undo it or press Save to write it to the file.",
        })),
        Err(e) => tool_error(json!({ "error": e })),
    }
}

fn call_optimize(args: &Value, registry: &NodeRegistry) -> Value {
    let (doc, injected) = match parse_graph_with_files(args) {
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
        return call_optimize_pareto(args, &doc, spec, registry, &injected);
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
    // Graphs go back out without the loaded files, as they came in.
    let mut best_graph = injected.restored(&outcome.best_graph);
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

fn call_optimize_pareto(
    args: &Value,
    doc: &GraphDoc,
    spec: OptimizeSpec,
    registry: &NodeRegistry,
    injected: &crate::text_inputs::Injected,
) -> Value {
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
        .map(|g| {
            let mut g = injected.restored(&g);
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
        assert_eq!(list["result"]["tools"].as_array().unwrap().len(), 9);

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
    fn the_tools_take_the_name_of_a_sheet() {
        let reg = default_registry();
        let call = |tool: &str, more: Value| {
            let mut arguments = json!({
                "graph": {
                    "nodes": [
                        { "id": "outline", "op": "rectangle", "inputs": { "width": 800.0, "depth": 500.0 } },
                        { "id": "plan", "op": "drawing_curves" },
                        { "id": "sheet", "op": "drawing_layout", "inputs": { "name": "P-1", "corners": [10.0, 10.0, 0.0] } }
                    ],
                    "wires": [{ "from": "outline.curve", "to": "plan.curves" }, { "from": "plan.drawing", "to": "sheet.drawing" }],
                    "outputs": ["sheet.drawing"]
                }
            });
            arguments.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
            let request = json!({ "jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": { "name": tool, "arguments": arguments } });
            handle_jsonrpc_line(&request.to_string(), &reg).unwrap()["result"].clone()
        };
        let small = |sheet: &str| json!({ "width": 160, "height": 120, "sheet": sheet });
        assert_eq!(call("render_graph", small("p-1"))["isError"], false);
        let refused = call("render_graph", small("P-2"));
        assert!(refused["isError"] == true && refused.to_string().contains("the sheets are P-1"), "{refused}");
        let path = std::env::temp_dir().join(format!("locust_mcp_sheet_{}.svg", std::process::id()));
        assert_eq!(call("eval_graph", json!({ "out_path": path, "sheet": "P-1" }))["isError"], false);
        let svg = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert!(svg.contains(r#"width="420mm" height="297mm""#));
        let path = path.with_extension("pdf");
        assert_eq!(call("eval_graph", json!({ "out_path": path }))["isError"], false);
        let pdf = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert!(String::from_utf8_lossy(&pdf).contains("/MediaBox[0 0 1190.5512 841.8898]"));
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

    /// A preview server on a free port, like `locust preview` runs it.
    fn running_preview(tag: &str) -> (std::path::PathBuf, std::sync::Arc<crate::preview::PreviewState>, PreviewLink) {
        use std::net::{Ipv4Addr, TcpListener};
        let dir = std::env::temp_dir().join(format!("locust_mcp_preview_{tag}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("model.json");
        fs::write(&path, r#"{"nodes":[{"id":"b","op":"box","inputs":{"size_x":1.0,"size_y":1.0,"size_z":1.0}}],"wires":[],"outputs":["b.mesh"]}"#).unwrap();
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let port = listener.local_addr().unwrap().port();
        let state = std::sync::Arc::new(crate::preview::PreviewState::new(path, Vec::new(), default_registry(), port));
        let link = PreviewLink { port, token: state.token.clone() };
        let served = std::sync::Arc::clone(&state);
        std::thread::spawn(move || crate::preview::serve(listener, served));
        (dir, state, link)
    }

    fn call(tool: &str, args: Value, mode: &PreviewMode) -> Value {
        let line = json!({ "jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": { "name": tool, "arguments": args } });
        handle_jsonrpc_line_with(&line.to_string(), &default_registry(), mode).unwrap()["result"].clone()
    }

    fn payload(result: &Value) -> Value {
        serde_json::from_str(result["content"][0]["text"].as_str().unwrap()).unwrap()
    }

    const BOX_GRAPH: &str = r#"{"name":"bigger","nodes":[{"id":"b","op":"box","inputs":{"size_x":3.0,"size_y":1.0,"size_z":1.0}}],"wires":[],"outputs":["b.mesh"]}"#;

    #[test]
    fn evaluated_graphs_show_live_in_an_open_preview() {
        let (dir, state, link) = running_preview("live");
        let mode = PreviewMode::Fixed(link);
        let (seq, _) = state.live.wait_after(None, std::time::Duration::ZERO);

        let r = call("eval_graph", json!({ "graph": BOX_GRAPH, "preview_note": "wider box" }), &mode);
        assert_eq!(r["isError"], false, "{r}");
        let p = payload(&r);
        assert_eq!(p["preview"]["shown"], true, "{p}");
        assert_eq!(p["preview"]["window_open"], true);
        let (_, pushed) = state.live.wait_after(Some(seq), std::time::Duration::from_secs(5));
        let pushed = pushed.unwrap();
        assert_eq!(pushed.graph_text, BOX_GRAPH, "a string graph is shown as the AI wrote it");
        assert_eq!((pushed.source.as_str(), pushed.note.as_deref()), ("mcp", Some("wider box")));

        // render_graph shows it too; show_in_preview false keeps a scratch graph out.
        let r = call("render_graph", json!({ "graph": serde_json::from_str::<Value>(BOX_GRAPH).unwrap(), "width": 64, "height": 64 }), &mode);
        assert_eq!(payload(&r)["preview"]["shown"], true);
        let r = call("eval_graph", json!({ "graph": BOX_GRAPH, "show_in_preview": false }), &mode);
        assert!(payload(&r).get("preview").is_none());
        let (seq_now, _) = state.live.wait_after(None, std::time::Duration::ZERO);
        assert_eq!(seq_now, seq + 2);
        // A graph that fails is never shown.
        let r = call("eval_graph", json!({ "graph": { "nodes": [{ "id": "x", "op": "nope" }] } }), &mode);
        assert_eq!(r["isError"], true);
        assert_eq!(state.live.wait_after(None, std::time::Duration::ZERO).0, seq + 2);

        // preview_show_graph pushes; preview_get_graph reads what the window reported, or the file.
        let r = call("preview_show_graph", json!({ "graph": BOX_GRAPH, "note": "n" }), &mode);
        assert_eq!(r["isError"], false, "{r}");
        let r = call("preview_show_graph", json!({ "graph": "{\"nodes\": 1}" }), &mode);
        assert_eq!(r["isError"], true);
        let got = payload(&call("preview_get_graph", json!({}), &mode));
        assert_eq!(got["source"], "file");
        assert_eq!(got["graph"]["outputs"], json!(["b.mesh"]));
        state.live.set_working(crate::preview::live::Working { text: BOX_GRAPH.into(), unsaved: true });
        let got = payload(&call("preview_get_graph", json!({}), &mode));
        assert_eq!((got["source"].as_str(), got["unsaved_edits"].as_bool()), (Some("window"), Some(true)));
        assert_eq!(got["graph"]["name"], "bigger");

        // The file is never written by any of this.
        assert!(fs::read_to_string(dir.join("model.json")).unwrap().contains("\"size_x\":1.0"));
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn without_a_preview_the_tools_say_so_and_eval_is_unchanged() {
        let r = call("preview_get_graph", json!({}), &PreviewMode::Off);
        assert_eq!(r["isError"], true);
        assert!(r.to_string().contains("locust preview"));
        let r = call("preview_show_graph", json!({ "graph": BOX_GRAPH }), &PreviewMode::Off);
        assert_eq!(r["isError"], true);
        let r = call("eval_graph", json!({ "graph": BOX_GRAPH }), &PreviewMode::Off);
        assert_eq!(r["isError"], false);
        assert!(payload(&r).get("preview").is_none());

        // A wrong token is refused by the preview, and eval still succeeds.
        let (dir, _state, link) = running_preview("badtoken");
        let mode = PreviewMode::Fixed(PreviewLink { port: link.port, token: "wrong".into() });
        let r = call("eval_graph", json!({ "graph": BOX_GRAPH }), &mode);
        assert_eq!(r["isError"], false);
        let p = payload(&r);
        assert_eq!(p["preview"]["shown"], false, "{p}");
        assert!(p["preview"]["error"].as_str().unwrap().contains("token"), "{p}");
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn session_files_find_the_newest_live_preview_and_drop_dead_ones() {
        use crate::preview::link::{SessionFile, SessionInfo};
        let dir = std::env::temp_dir().join(format!("locust_mcp_sessions_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        assert!(PreviewLink::discover_in(&dir).is_none());

        // A preview that stopped without removing its file: nothing listens on its port now.
        let dead_port = std::net::TcpListener::bind(("127.0.0.1", 0)).unwrap().local_addr().unwrap().port();
        let dead = SessionInfo { url: format!("http://127.0.0.1:{dead_port}/"), token: "t".into(), graph_path: "x".into(), pid: 1 };
        let dead_file = SessionFile::write(&dir, &dead, dead_port).unwrap();
        std::mem::forget(dead_file);
        assert!(PreviewLink::discover_in(&dir).is_none());
        assert!(!dir.join(format!("preview-{dead_port}.json")).exists(), "the dead preview's file is removed");

        let (graph_dir, _state, link) = running_preview("session");
        let info = SessionInfo { url: link.url(), token: link.token.clone(), graph_path: "g".into(), pid: std::process::id() };
        let file = SessionFile::write(&dir, &info, link.port).unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = fs::metadata(dir.join(format!("preview-{}.json", link.port))).unwrap().permissions().mode();
            assert_eq!(mode & 0o777, 0o600, "only this user can read the token");
        }
        let found = PreviewLink::discover_in(&dir).unwrap();
        assert_eq!((found.port, found.token.as_str()), (link.port, link.token.as_str()));
        drop(file);
        assert!(PreviewLink::discover_in(&dir).is_none(), "the file goes when the preview stops");
        let _ = fs::remove_dir_all(dir);
        let _ = fs::remove_dir_all(graph_dir);
    }

    #[test]
    fn groups_are_saved_and_read_back() {
        let reg = default_registry();
        let dir = std::env::temp_dir().join(format!("locust_mcp_groups_{}", std::process::id()));
        let text = |r: &Value| -> Value { serde_json::from_str(r["content"][0]["text"].as_str().unwrap()).unwrap() };
        let graph = |by: f64| {
            json!({
                "nodes": [{ "id": "n", "op": "group:times", "inputs": { "x": 2.0 } }],
                "groups": { "times": {
                    "inputs": [{ "name": "x", "to": ["m.a"] }],
                    "outputs": [{ "name": "out", "from": "m.result" }],
                    "nodes": [{ "id": "m", "op": "math_mul", "inputs": { "b": by } }]
                } }
            })
        };
        let save = |args: Value| call_save_group(&args, &reg, Ok(dir.clone()));
        assert_eq!(text(&save(json!({ "graph": graph(3.0), "name": "times" })))["result"], "new");
        let taken = save(json!({ "graph": graph(4.0), "name": "times" }));
        assert_eq!(taken["isError"], true);
        assert_eq!(text(&save(json!({ "graph": graph(4.0), "name": "times", "replace": true })))["result"], "replaced");
        assert_eq!(save(json!({ "graph": graph(4.0), "name": "gone" }))["isError"], true);

        let all = text(&call_list_groups(&json!({}), &reg, Ok(dir.clone())));
        assert_eq!(all["groups"][0]["name"], "times");
        assert!(all["groups"][0].get("groups").is_none(), "definitions only on request");
        // The definition goes straight into another graph.
        let one = text(&call_list_groups(&json!({ "name": "times" }), &reg, Ok(dir.clone())));
        let other = json!({ "graph": { "nodes": [{ "id": "k", "op": "group:times", "inputs": { "x": 5.0 } }], "groups": one["groups"] } });
        let out = text(&call_eval(&other, &reg, &PreviewMode::Off));
        assert_eq!(out["report"]["outputs"][0]["values"], json!([20.0]), "{out}");
        fs::remove_file(dir.join("times.json")).unwrap();
        fs::remove_dir(&dir).unwrap();
    }
}
