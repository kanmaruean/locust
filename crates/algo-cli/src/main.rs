mod export_io;
mod mcp;

use std::fs::{self, File};
use std::io::{self, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use algo_core::{CameraView, RenderOptions, render_mesh_png};
use algo_graph::{GraphDoc, GraphError, default_registry, evaluate, validate};
use clap::{Parser, Subcommand, ValueEnum};

use crate::export_io::{ExportKind, export_eval_output};

#[derive(Parser)]
#[command(
    name = "locust",
    version,
    about = "AI-first Grasshopper-inspired algorithmic design CLI & MCP server in Rust"
)]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Subcommand)]
enum Commands {
    /// Print all available parametric nodes, ports, types, and defaults.
    Catalog {
        /// Output machine-readable JSON for AI agent consumption.
        #[arg(long)]
        json: bool,
    },
    /// Statically validate a parametric graph without evaluating geometry.
    Validate {
        /// Path to graph JSON file, or '-' to read from stdin.
        graph: PathBuf,
        /// Output structured JSON validation report.
        #[arg(long)]
        json: bool,
    },
    /// Evaluate a parametric graph, print inspection metrics, and optionally export geometry.
    Eval {
        /// Path to graph JSON file, or '-' to read from stdin.
        graph: PathBuf,
        /// Output geometry path (.obj, .stl, .glb, or .step/.stp).
        #[arg(short, long)]
        out: Option<PathBuf>,
        /// Explicit export format (defaults to inferring from --out extension).
        #[arg(long, value_enum)]
        format: Option<ExportFormat>,
        /// Output structured JSON inspection report.
        #[arg(long)]
        json: bool,
    },
    /// Render a headless shaded + wireframe PNG preview (single view or 2x2 quad sheet).
    Render {
        /// Path to graph JSON file, or '-' to read from stdin.
        graph: PathBuf,
        /// Output PNG file path.
        #[arg(short, long)]
        out: PathBuf,
        /// Image width in pixels (32..=4096).
        #[arg(long, default_value_t = 800)]
        width: u32,
        /// Image height in pixels (32..=4096).
        #[arg(long, default_value_t = 800)]
        height: u32,
        /// Camera view preset.
        #[arg(long, value_enum, default_value_t = CliView::Quad)]
        view: CliView,
        /// Disable triangle wireframe edge overlay.
        #[arg(long)]
        no_wireframe: bool,
        /// Output structured JSON report.
        #[arg(long)]
        json: bool,
    },
    /// Start an MCP (Model Context Protocol) JSON-RPC 2.0 server over stdio.
    Mcp,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum ExportFormat {
    Obj,
    Stl,
    Glb,
    Step,
}

impl ExportFormat {
    fn as_str(self) -> &'static str {
        match self {
            ExportFormat::Obj => "obj",
            ExportFormat::Stl => "stl",
            ExportFormat::Glb => "glb",
            ExportFormat::Step => "step",
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliView {
    Quad,
    Hero,
    Iso,
    Front,
    Back,
    Right,
    Left,
    Top,
}

impl From<CliView> for CameraView {
    fn from(v: CliView) -> Self {
        match v {
            CliView::Quad => CameraView::Quad,
            CliView::Hero => CameraView::Hero,
            CliView::Iso => CameraView::Iso,
            CliView::Front => CameraView::Front,
            CliView::Back => CameraView::Back,
            CliView::Right => CameraView::Right,
            CliView::Left => CameraView::Left,
            CliView::Top => CameraView::Top,
        }
    }
}

fn read_graph_doc(path: &Path) -> Result<GraphDoc, String> {
    let raw = if path == Path::new("-") {
        let mut buf = String::new();
        io::stdin()
            .read_to_string(&mut buf)
            .map_err(|e| format!("failed to read stdin: {e}"))?;
        buf
    } else {
        fs::read_to_string(path)
            .map_err(|e| format!("failed to read '{}': {e}", path.display()))?
    };

    serde_json::from_str(&raw).map_err(|e| format!("failed to parse graph JSON: {e}"))
}

fn emit_error_msg(msg: &str, json: bool) {
    if json {
        let payload = serde_json::json!({
            "ok": false,
            "error": msg,
        });
        println!("{}", serde_json::to_string_pretty(&payload).unwrap());
    } else {
        eprintln!("error: {msg}");
    }
}

fn emit_eval_error(err: &GraphError, json: bool) {
    if json {
        let payload = match err {
            GraphError::Validation(report) => serde_json::json!({
                "ok": false,
                "error": "validation_failed",
                "issues": report.issues,
            }),
            other => serde_json::json!({
                "ok": false,
                "error": other.to_string(),
            }),
        };
        println!("{}", serde_json::to_string_pretty(&payload).unwrap());
    } else {
        eprintln!("error: {err}");
    }
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    let registry = default_registry();

    match cli.command {
        Commands::Catalog { json } => {
            let catalog = registry.catalog();
            if json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&catalog).expect("catalog serialization")
                );
            } else {
                println!("Available operators ({}):\n", catalog.len());
                for node in catalog {
                    let ins: Vec<String> = node
                        .inputs
                        .iter()
                        .map(|p| {
                            let req = if p.required { "*" } else { "" };
                            format!("{}{}: {}", p.name, req, p.value_type)
                        })
                        .collect();
                    let outs: Vec<String> = node
                        .outputs
                        .iter()
                        .map(|p| format!("{}: {}", p.name, p.value_type))
                        .collect();
                    println!(
                        "  [{}] {}({}) -> ({})",
                        node.category,
                        node.op,
                        ins.join(", "),
                        outs.join(", ")
                    );
                    println!("      {}", node.description);
                }
            }
            ExitCode::SUCCESS
        }

        Commands::Validate { graph, json } => {
            let doc = match read_graph_doc(&graph) {
                Ok(doc) => doc,
                Err(err) => {
                    emit_error_msg(&err, json);
                    return ExitCode::FAILURE;
                }
            };

            let (report, order) = validate(&doc, &registry);
            if json {
                let payload = serde_json::json!({
                    "valid": report.valid,
                    "eval_order": if report.valid { Some(order) } else { None },
                    "issues": report.issues,
                });
                println!("{}", serde_json::to_string_pretty(&payload).unwrap());
            } else if report.valid {
                println!(
                    "Valid graph ({} nodes, {} wires). Evaluation order: {}",
                    doc.nodes.len(),
                    doc.wires.len(),
                    order.join(" -> ")
                );
            } else {
                eprintln!("Validation failed ({} issue(s)):", report.issues.len());
                for issue in &report.issues {
                    eprintln!("  - [{}] {}", issue.code, issue.message);
                    if let Some(hint) = &issue.suggestion {
                        eprintln!("    hint: {hint}");
                    }
                }
            }

            if report.valid {
                ExitCode::SUCCESS
            } else {
                ExitCode::FAILURE
            }
        }

        Commands::Eval {
            graph,
            out,
            format,
            json,
        } => {
            let doc = match read_graph_doc(&graph) {
                Ok(doc) => doc,
                Err(err) => {
                    emit_error_msg(&err, json);
                    return ExitCode::FAILURE;
                }
            };

            let eval_output = match evaluate(&doc, &registry) {
                Ok(res) => res,
                Err(err) => {
                    emit_eval_error(&err, json);
                    return ExitCode::FAILURE;
                }
            };

            let mut exported_path: Option<String> = None;
            let mut step_mode: Option<&'static str> = None;
            if let Some(out_path) = out {
                let kind = match ExportKind::from_str_or_ext(&out_path, format.map(ExportFormat::as_str)) {
                    Ok(k) => k,
                    Err(e) => {
                        emit_error_msg(&e, json);
                        return ExitCode::FAILURE;
                    }
                };
                match export_eval_output(&eval_output, &out_path, kind) {
                    Ok(mode) => {
                        step_mode = mode;
                        exported_path = Some(out_path.display().to_string());
                    }
                    Err(e) => {
                        emit_error_msg(&e, json);
                        return ExitCode::FAILURE;
                    }
                }
            }

            let report = eval_output.inspection_report(&doc);
            if json {
                let payload = serde_json::json!({
                    "ok": true,
                    "exported_to": exported_path,
                    "step_mode": step_mode,
                    "report": report,
                });
                println!("{}", serde_json::to_string_pretty(&payload).unwrap());
            } else {
                println!(
                    "Evaluated '{}' ({} nodes, {} wires)",
                    report.graph_name.as_deref().unwrap_or("unnamed"),
                    report.node_count,
                    report.wire_count
                );
                for out_sum in &report.outputs {
                    println!(
                        "  output '{}' -> {} branch(es), {} item(s) [{}]",
                        out_sum.endpoint,
                        out_sum.branches,
                        out_sum.items,
                        out_sum.value_types.join(", ")
                    );
                    if let Some(bstats) = &out_sum.brep_stats {
                        println!(
                            "    brep: {} shell(s), {} NURBS face(s), {} edge(s), {} vertex(es)",
                            bstats.shell_count,
                            bstats.face_count,
                            bstats.edge_count,
                            bstats.vertex_count
                        );
                    }
                    if let Some([lo, hi]) = out_sum.number_range {
                        println!("    numbers: min {lo:.4}, max {hi:.4}");
                    }
                    // Text outputs (e.g. a script's `out` log) are short enough to show whole.
                    for text in out_sum.values.iter().flatten().filter_map(|v| v.as_str()) {
                        for line in text.lines() {
                            println!("    | {line}");
                        }
                    }
                    if let Some(stats) = &out_sum.combined_mesh_stats {
                        println!(
                            "    mesh: {} verts, {} tris, watertight={}, area={:.3}",
                            stats.vertex_count,
                            stats.face_count,
                            stats.is_watertight,
                            stats.surface_area
                        );
                        if let Some(size) = stats.size {
                            println!(
                                "    size: {:.3} x {:.3} x {:.3}",
                                size[0], size[1], size[2]
                            );
                        }
                    }
                }
                if let Some(path) = exported_path {
                    if let Some(mode) = step_mode {
                        println!("Exported STEP ({mode}) to {path}");
                    } else {
                        println!("Exported mesh to {path}");
                    }
                }
            }

            ExitCode::SUCCESS
        }

        Commands::Render {
            graph,
            out,
            width,
            height,
            view,
            no_wireframe,
            json,
        } => {
            let doc = match read_graph_doc(&graph) {
                Ok(doc) => doc,
                Err(err) => {
                    emit_error_msg(&err, json);
                    return ExitCode::FAILURE;
                }
            };

            let eval_output = match evaluate(&doc, &registry) {
                Ok(res) => res,
                Err(err) => {
                    emit_eval_error(&err, json);
                    return ExitCode::FAILURE;
                }
            };

            let mesh = match eval_output.collect_merged_mesh() {
                Ok(m) => m,
                Err(e) => {
                    emit_error_msg(&e, json);
                    return ExitCode::FAILURE;
                }
            };

            if let Some(parent) = out.parent().filter(|p| !p.as_os_str().is_empty())
                && let Err(e) = fs::create_dir_all(parent)
            {
                emit_error_msg(&format!("failed to create output directory: {e}"), json);
                return ExitCode::FAILURE;
            }
            let file = match File::create(&out) {
                Ok(f) => f,
                Err(e) => {
                    emit_error_msg(&format!("failed to create '{}': {e}", out.display()), json);
                    return ExitCode::FAILURE;
                }
            };
            let mut writer = BufWriter::new(file);
            if let Err(e) = render_mesh_png(
                &mesh,
                RenderOptions {
                    width,
                    height,
                    view: view.into(),
                    wireframe: !no_wireframe,
                },
                &mut writer,
            ) {
                emit_error_msg(&format!("render failed: {e}"), json);
                return ExitCode::FAILURE;
            }
            if let Err(e) = writer.flush() {
                emit_error_msg(&format!("failed to flush '{}': {e}", out.display()), json);
                return ExitCode::FAILURE;
            }

            let report = eval_output.inspection_report(&doc);
            if json {
                let payload = serde_json::json!({
                    "ok": true,
                    "rendered_to": out.display().to_string(),
                    "width": width,
                    "height": height,
                    "report": report,
                });
                println!("{}", serde_json::to_string_pretty(&payload).unwrap());
            } else {
                println!(
                    "Rendered '{}' ({}x{}) to {}",
                    report.graph_name.as_deref().unwrap_or("unnamed"),
                    width,
                    height,
                    out.display()
                );
            }
            ExitCode::SUCCESS
        }

        Commands::Mcp => {
            if let Err(e) = mcp::run_stdio_server() {
                eprintln!("mcp server error: {e}");
                return ExitCode::FAILURE;
            }
            ExitCode::SUCCESS
        }
    }
}
