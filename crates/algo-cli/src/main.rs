mod mcp;

use std::fs::{self, File};
use std::io::{self, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use algo_cli::{export_io, preview, saved_groups, text_inputs};
use algo_core::{CameraView, RenderOptions};
use algo_graph::optimize::{Goal, Method, OptimizeReport, ParetoReport, SolutionSummary};
use algo_graph::{
    GraphDoc, GraphError, NodeRegistry, OptimizeSpec, default_registry, evaluate, optimize, optimize_pareto,
    validate,
};
use clap::{Parser, Subcommand, ValueEnum};

use crate::export_io::{Picture, ExportKind, StepRequirement, StepWritten, after_export, export_eval_output};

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
        /// Load a text file into a node input for this run, as NODE.PORT=FILE (repeatable), e.g.
        /// an EPW weather file: --text weather.weather=site.epw
        #[arg(long = "text", value_name = "NODE.PORT=FILE")]
        text: Vec<String>,
        /// Load any file (OBJ, STL, STEP, IFC, Revit family, DXF, PNG, JPEG) into a node input for this run, as NODE.PORT=FILE
        /// (repeatable): --file part.file=bracket.step. Binary files go in as a base64 data URL.
        #[arg(long = "file", value_name = "NODE.PORT=FILE")]
        file: Vec<String>,
        /// Output structured JSON validation report.
        #[arg(long)]
        json: bool,
    },
    /// Evaluate a parametric graph, print inspection metrics, and optionally export geometry.
    Eval {
        /// Path to graph JSON file, or '-' to read from stdin.
        graph: PathBuf,
        /// Load a text file into a node input for this run, as NODE.PORT=FILE (repeatable), e.g.
        /// an EPW weather file: --text weather.weather=site.epw
        #[arg(long = "text", value_name = "NODE.PORT=FILE")]
        text: Vec<String>,
        /// Load any file (OBJ, STL, STEP, IFC, Revit family, DXF, PNG, JPEG) into a node input for this run, as NODE.PORT=FILE
        /// (repeatable): --file part.file=bracket.step. Binary files go in as a base64 data URL.
        #[arg(long = "file", value_name = "NODE.PORT=FILE")]
        file: Vec<String>,
        /// Output geometry path (.obj, .stl, .glb, or .step/.stp for geometry; .dxf, .svg or .pdf for drawings and curves;
        /// .ifc for buildings from `building_frame`, `building_walls` and `building_slabs`; .csv for the tables of
        /// `parts_list`, `cutting_sheets` and `equipment_list`).
        #[arg(short, long)]
        out: Option<PathBuf>,
        /// Explicit export format (defaults to inferring from --out extension).
        #[arg(long, value_enum)]
        format: Option<ExportFormat>,
        /// STEP files allowed: `auto` writes exact NURBS for B-Rep solids and faceted triangles
        /// for meshes; `exact` fails instead of writing a faceted file.
        #[arg(long, value_enum, default_value_t = CliStep::Auto)]
        step: CliStep,
        /// Show only this sheet of a drawing with sheets (from `drawing_layout`), as a PDF or SVG of the
        /// paper's size. Without it a PDF has a page for each sheet, and an SVG shows them side by side;
        /// a DXF file always holds them all.
        #[arg(long, value_name = "NAME", requires = "out")]
        sheet: Option<String>,
        /// Output structured JSON inspection report.
        #[arg(long)]
        json: bool,
    },
    /// Render a headless shaded + wireframe PNG preview (single view or 2x2 quad sheet).
    Render {
        /// Path to graph JSON file, or '-' to read from stdin.
        graph: PathBuf,
        /// Load a text file into a node input for this run, as NODE.PORT=FILE (repeatable), e.g.
        /// an EPW weather file: --text weather.weather=site.epw
        #[arg(long = "text", value_name = "NODE.PORT=FILE")]
        text: Vec<String>,
        /// Load any file (OBJ, STL, STEP, IFC, Revit family, DXF, PNG, JPEG) into a node input for this run, as NODE.PORT=FILE
        /// (repeatable): --file part.file=bracket.step. Binary files go in as a base64 data URL.
        #[arg(long = "file", value_name = "NODE.PORT=FILE")]
        file: Vec<String>,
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
        /// Show only this sheet of a drawing with sheets (from `drawing_layout`), not all of them side
        /// by side.
        #[arg(long, value_name = "NAME")]
        sheet: Option<String>,
        /// Output structured JSON report.
        #[arg(long)]
        json: bool,
    },
    /// Optimize a graph's numeric inputs for an objective under constraints.
    ///
    /// The setup (genes, objective, constraints, solver) comes from the graph's `optimize`
    /// block or from --spec. With two or more `objectives` it finds the Pareto front (the
    /// trade-off) instead of one best design. Exits with failure when
    /// no candidate meets every constraint.
    Optimize {
        /// Path to graph JSON file, or '-' to read from stdin.
        graph: PathBuf,
        /// Load a text file into a node input for this run, as NODE.PORT=FILE (repeatable), e.g.
        /// an EPW weather file: --text weather.weather=site.epw
        #[arg(long = "text", value_name = "NODE.PORT=FILE")]
        text: Vec<String>,
        /// Load any file (OBJ, STL, STEP, IFC, Revit family, DXF, PNG, JPEG) into a node input for this run, as NODE.PORT=FILE
        /// (repeatable): --file part.file=bracket.step. Binary files go in as a base64 data URL.
        #[arg(long = "file", value_name = "NODE.PORT=FILE")]
        file: Vec<String>,
        /// Optimization setup JSON (overrides the graph's `optimize` block).
        #[arg(long)]
        spec: Option<PathBuf>,
        /// Write the graph with the best gene values here (JSON). With several objectives: the
        /// most balanced design of the Pareto front.
        #[arg(short, long)]
        out: Option<PathBuf>,
        /// Several objectives: write one graph per Pareto front design into this folder
        /// (front_01.json, front_02.json, ... sorted by the first objective).
        #[arg(long)]
        front_dir: Option<PathBuf>,
        /// Several objectives: write the Pareto front as a CSV table (objectives, then genes).
        #[arg(long)]
        front_csv: Option<PathBuf>,
        /// Override the solver method.
        #[arg(long, value_enum)]
        method: Option<CliMethod>,
        /// Override the random seed.
        #[arg(long)]
        seed: Option<u64>,
        /// Override the evaluation budget.
        #[arg(long)]
        max_evaluations: Option<usize>,
        /// Output structured JSON report.
        #[arg(long)]
        json: bool,
    },
    /// Open an interactive preview window in the browser to look over the model and edit the
    /// graph's inputs (sliders, toggles, points, text) with live re-evaluation, then save the
    /// graph or export its geometry.
    ///
    /// Its node graph view adds, wires, renames, duplicates and deletes nodes; where each node
    /// sits is saved with the graph as its `pos`, which evaluation ignores.
    ///
    /// The window is served from this machine only (127.0.0.1) and needs the access token in
    /// the printed address; nothing is fetched from the internet. Edits reach the graph file only
    /// when Save is pressed.
    ///
    /// The window has a terminal (Ctrl+`) for AI command-line tools such as Claude Code or Codex
    /// CLI. Graphs an AI sends through `locust mcp` (preview_show_graph, or eval_graph /
    /// render_graph) appear in the window as they arrive, and the AI can read the window's graph
    /// with preview_get_graph.
    Preview {
        /// Path to the graph JSON file to look over and edit.
        graph: PathBuf,
        /// Load a text file into a node input for every run, as NODE.PORT=FILE (repeatable), e.g.
        /// an EPW weather file: --text weather.weather=site.epw. Saving keeps the file out of the graph.
        #[arg(long = "text", value_name = "NODE.PORT=FILE")]
        text: Vec<String>,
        /// Load any file (OBJ, STL, STEP, IFC, Revit family, DXF, PNG, JPEG) into a node input for every run, as NODE.PORT=FILE
        /// (repeatable): --file part.file=bracket.step. Saving keeps the file out of the graph.
        #[arg(long = "file", value_name = "NODE.PORT=FILE")]
        file: Vec<String>,
        /// Port to listen on (default: 7878, or the next free one).
        #[arg(long)]
        port: Option<u16>,
        /// Print the address without opening a browser.
        #[arg(long)]
        no_open: bool,
        /// Leave the terminal out of the window.
        #[arg(long)]
        no_terminal: bool,
    },
    /// Save node groups for use in other graphs, and copy saved ones into a graph.
    ///
    /// A group is a set of nodes used as one node (`"op": "group:NAME"`), defined under `groups` in
    /// the graph. Saved groups are JSON files in ~/.locust/groups, or in the folder LOCUST_GROUPS_DIR
    /// names. A graph gets its own copy, so it does not change when a saved group does.
    Group {
        #[command(subcommand)]
        action: GroupAction,
    },
    /// Start an MCP (Model Context Protocol) JSON-RPC 2.0 server over stdio.
    ///
    /// When a `locust preview` window is open (found through LOCUST_PREVIEW_URL and
    /// LOCUST_PREVIEW_TOKEN, set in its terminal, or else the newest one in ~/.locust/previews),
    /// graphs that evaluate are shown there live, and preview_get_graph reads it.
    Mcp {
        /// Never connect to a preview window (also LOCUST_PREVIEW=off).
        #[arg(long)]
        no_preview: bool,
    },
}

#[derive(Subcommand)]
enum GroupAction {
    /// List the saved groups with their inputs and outputs.
    List {
        /// Output machine-readable JSON, definitions included.
        #[arg(long)]
        json: bool,
    },
    /// Save a group of a graph, with the groups inside it.
    Save {
        /// The group's name in the graph.
        name: String,
        /// The graph JSON file that defines it.
        #[arg(long)]
        from: PathBuf,
        /// Replace another version saved under this name.
        #[arg(long)]
        replace: bool,
    },
    /// Copy a saved group into a graph file, with the groups inside it. The rest of the file stays
    /// as it is. Use it with a node like {"id": "n", "op": "group:NAME"}.
    Add {
        /// The saved group's name.
        name: String,
        /// The graph JSON file to add it to.
        #[arg(long)]
        to: PathBuf,
        /// Take the group from this graph instead of the saved ones.
        #[arg(long)]
        from: Option<PathBuf>,
        /// Replace another version the graph has; every node that uses it changes.
        #[arg(long)]
        replace: bool,
    },
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum ExportFormat {
    Obj,
    Stl,
    Glb,
    Step,
    Dxf,
    Svg,
    Pdf,
    Ifc,
    Csv,
}

impl ExportFormat {
    fn as_str(self) -> &'static str {
        match self {
            ExportFormat::Obj => "obj",
            ExportFormat::Stl => "stl",
            ExportFormat::Glb => "glb",
            ExportFormat::Step => "step",
            ExportFormat::Dxf => "dxf",
            ExportFormat::Svg => "svg",
            ExportFormat::Pdf => "pdf",
            ExportFormat::Ifc => "ifc",
            ExportFormat::Csv => "csv",
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliStep {
    Auto,
    Exact,
}

impl From<CliStep> for StepRequirement {
    fn from(s: CliStep) -> Self {
        match s {
            CliStep::Auto => StepRequirement::Auto,
            CliStep::Exact => StepRequirement::Exact,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliMethod {
    Evolutionary,
    Annealing,
}

impl From<CliMethod> for Method {
    fn from(m: CliMethod) -> Self {
        match m {
            CliMethod::Evolutionary => Method::Evolutionary,
            CliMethod::Annealing => Method::Annealing,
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

/// Read a graph and load any `--text` / `--file NODE.PORT=FILE` files into its inputs.
fn load_graph(path: &Path, text: &[String], file: &[String]) -> Result<(GraphDoc, text_inputs::Injected), String> {
    let mut doc = read_graph_doc(path)?;
    let loaded = text_inputs::load_specs(text, file)?;
    let injected = text_inputs::inject_loaded(&mut doc, &loaded)?;
    Ok((doc, injected))
}

/// `NAME(radius: number = 2.0, curve*: curve) -> (mesh: mesh)`, with a star on required inputs.
fn group_signature(name: &str, meta: &algo_graph::NodeMeta) -> String {
    let ins: Vec<String> = meta
        .inputs
        .iter()
        .map(|p| {
            let star = if p.required { "*" } else { "" };
            let default = p.default.as_ref().map(|d| format!(" = {d}")).unwrap_or_default();
            format!("{}{star}: {}{default}", p.name, p.value_type)
        })
        .collect();
    let outs: Vec<String> = meta.outputs.iter().map(|p| format!("{}: {}", p.name, p.value_type)).collect();
    format!("{name}({}) -> ({})", ins.join(", "), outs.join(", "))
}

fn run_group_action(action: GroupAction, registry: &NodeRegistry) -> Result<(), String> {
    use saved_groups::Kept;
    match action {
        GroupAction::List { json } => {
            let dir = saved_groups::dir()?;
            let (saved, notes) = saved_groups::list(&dir, registry);
            if json {
                let payload = serde_json::json!({
                    "folder": dir.display().to_string(),
                    "groups": saved.iter().map(|s| s.to_json(true)).collect::<Vec<_>>(),
                    "notes": notes,
                });
                println!("{}", serde_json::to_string_pretty(&payload).expect("plain JSON"));
                return Ok(());
            }
            println!("Saved groups in {} ({}):", dir.display(), saved.len());
            for s in &saved {
                println!("  {}", group_signature(&s.file.group, &s.meta));
                println!("      {}", s.meta.description);
            }
            for note in notes {
                eprintln!("note: {note}");
            }
        }
        GroupAction::Save { name, from, replace } => {
            let doc = read_graph_doc(&from)?;
            let file = algo_graph::groups::GroupFile::from_groups(&doc.groups, &name)?;
            let (kept, path) = saved_groups::save(&saved_groups::dir()?, &file, replace, registry)?;
            match kept {
                Kept::New => println!("Saved '{name}' to {}", path.display()),
                Kept::Replaced => println!("Replaced '{name}' in {}", path.display()),
                Kept::Same => println!("'{name}' is saved already, the same as in this graph"),
                Kept::Taken => {
                    return Err(format!(
                        "another version of '{name}' is saved in {}; pass --replace to overwrite it",
                        path.display()
                    ));
                }
            }
        }
        GroupAction::Add { name, to, from, replace } => {
            let file = match from {
                Some(path) => algo_graph::groups::GroupFile::from_groups(&read_graph_doc(&path)?.groups, &name)?,
                None => saved_groups::load(&saved_groups::dir()?, &name, registry)?.file,
            };
            file.check(registry).map_err(|e| format!("group '{name}' has problems: {e}"))?;
            let text = fs::read_to_string(&to).map_err(|e| format!("failed to read '{}': {e}", to.display()))?;
            let (new, changed) = saved_groups::add_to_text(&text, &file, replace)?;
            if changed.is_empty() {
                println!("'{}' already has this version of '{name}'", to.display());
                return Ok(());
            }
            preview::write_atomic(&to, new.as_bytes()).map_err(|e| format!("could not write '{}': {e}", to.display()))?;
            println!("Added {} to {}. Use it with \"op\": \"group:{name}\".", changed.join(", "), to.display());
        }
    }
    Ok(())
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

        Commands::Group { action } => match run_group_action(action, &registry) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                emit_error_msg(&e, false);
                ExitCode::FAILURE
            }
        },

        Commands::Validate { graph, text, file, json } => {
            let (doc, _injected) = match load_graph(&graph, &text, &file) {
                Ok(v) => v,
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
            text,
            file,
            out,
            format,
            step,
            sheet,
            json,
        } => {
            let (doc, _injected) = match load_graph(&graph, &text, &file) {
                Ok(v) => v,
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
            let mut step_written: Option<StepWritten> = None;
            let mut note = None;
            if let Some(out_path) = out {
                let kind = match ExportKind::from_str_or_ext(&out_path, format.map(ExportFormat::as_str)) {
                    Ok(k) => k,
                    Err(e) => {
                        emit_error_msg(&e, json);
                        return ExitCode::FAILURE;
                    }
                };
                match export_eval_output(&eval_output, &out_path, kind, step.into(), sheet.as_deref()) {
                    Ok(written) => {
                        step_written = written;
                        note = after_export(&eval_output, kind, &out_path, sheet.as_deref());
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
                    "step_mode": step_written.map(|s| s.mode),
                    "step_faces": step_written.map(|s| s.faces),
                    "export_note": note,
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
                    for d in out_sum.drawing_stats.iter().flatten() {
                        let size = d.corners.map_or([0.0; 2], |[lo, hi]| [hi[0] - lo[0], hi[1] - lo[1]]);
                        let layers: Vec<String> = d.layers.iter().map(|(n, k)| format!("{n} {k}")).collect();
                        println!(
                            "    drawing: {:.1} x {:.1} mm at {}, entities: {}",
                            size[0],
                            size[1],
                            algo_core::drawing::scale_label(d.plot_scale),
                            layers.join(", ")
                        );
                        for s in &d.sheets {
                            let scales: Vec<String> =
                                s.viewport_scales.iter().map(|k| algo_core::drawing::scale_label(*k)).collect();
                            println!("    sheet: '{}' on {}, viewports: {}", s.name, s.paper, scales.join(", "));
                        }
                    }
                    if let Some(b) = &out_sum.building_stats {
                        let list = |items: Vec<String>| items.join(", ");
                        let count = |parts: &[(&str, usize)]| {
                            let some = parts.iter().filter(|(_, n)| *n > 0);
                            list(some.map(|(k, n)| format!("{n} {k}{}", if *n == 1 { "" } else { "s" })).collect())
                        };
                        let plates = [("wall", b.walls), ("slab", b.slabs), ("opening", b.openings)];
                        let parts: Vec<_> = b.members.iter().map(|(k, n)| (*k, *n)).chain(plates).collect();
                        let fillings = match count(&[("door", b.doors), ("window", b.windows)]) {
                            none if none.is_empty() => none,
                            some => format!(" ({some})"),
                        };
                        println!(
                            "    building: {}{fillings}{}",
                            count(&parts),
                            b.mass_kg.map(|kg| format!("; {kg:.0} kg")).unwrap_or_default()
                        );
                        if !b.sections.is_empty() {
                            println!("    sections: {}", list(b.sections.iter().map(|(s, n)| format!("{n} x {s}")).collect()));
                        }
                        println!(
                            "    storeys: {}",
                            list(b.storeys.iter().map(|s| format!("{} at {:.3} m ({})", s.name, s.elevation_m, s.members + s.walls + s.slabs)).collect())
                        );
                    }
                    if let Some([lo, hi]) = out_sum.number_range {
                        println!("    numbers: min {lo:.4}, max {hi:.4}");
                    }
                    // Text outputs, such as a script's `out` log; the summary already cut long text.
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
                    if let Some(s) = step_written {
                        println!("Exported STEP ({}, {} faces) to {path}", s.mode, s.faces);
                        if s.is_faceted() {
                            eprintln!(
                                "note: faceted STEP: each triangle is a flat face, so CAD tools cannot edit it \
                                 and may refuse large files. End the graph in B-Rep nodes (e.g. brep_pipe) for \
                                 exact NURBS, or pass --step exact to refuse faceted files."
                            );
                        }
                    } else {
                        println!("Exported to {path}");
                    }
                    if let Some(note) = note {
                        eprintln!("note: {note}");
                    }
                }
            }

            ExitCode::SUCCESS
        }

        Commands::Render {
            graph,
            text,
            file,
            out,
            width,
            height,
            view,
            no_wireframe,
            sheet,
            json,
        } => {
            let (doc, _injected) = match load_graph(&graph, &text, &file) {
                Ok(v) => v,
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

            let picture = match Picture::of(&eval_output, sheet.as_deref()) {
                Ok(p) => p,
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
            if let Err(e) = picture.write_png(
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

        Commands::Optimize {
            graph,
            text,
            file,
            spec,
            out,
            front_dir,
            front_csv,
            method,
            seed,
            max_evaluations,
            json,
        } => {
            let (doc, injected) = match load_graph(&graph, &text, &file) {
                Ok(v) => v,
                Err(err) => {
                    emit_error_msg(&err, json);
                    return ExitCode::FAILURE;
                }
            };
            let spec = match &spec {
                Some(path) => match fs::read_to_string(path)
                    .map_err(|e| format!("failed to read '{}': {e}", path.display()))
                    .and_then(|raw| {
                        serde_json::from_str::<OptimizeSpec>(&raw)
                            .map_err(|e| format!("failed to parse optimization spec: {e}"))
                    }) {
                    Ok(s) => s,
                    Err(e) => {
                        emit_error_msg(&e, json);
                        return ExitCode::FAILURE;
                    }
                },
                None => match &doc.optimize {
                    Some(s) => s.clone(),
                    None => {
                        emit_error_msg(
                            "the graph has no `optimize` block; add one or pass --spec (see docs/AI_GUIDE.md)",
                            json,
                        );
                        return ExitCode::FAILURE;
                    }
                },
            };
            let mut spec = spec;
            if let Some(m) = method {
                spec.solver.method = m.into();
            }
            if let Some(s) = seed {
                spec.solver.seed = s;
            }
            if max_evaluations.is_some() {
                spec.solver.max_evaluations = max_evaluations;
            }

            if spec.objectives.len() > 1 {
                let files = ParetoFiles {
                    out: out.as_deref(),
                    front_dir: front_dir.as_deref(),
                    front_csv: front_csv.as_deref(),
                };
                return run_pareto(&doc, &injected, &spec, &registry, files, json);
            }
            if front_dir.is_some() || front_csv.is_some() {
                emit_error_msg(
                    "--front-dir and --front-csv need a spec with two or more `objectives`",
                    json,
                );
                return ExitCode::FAILURE;
            }

            let outcome = match optimize(&doc, &spec, &registry) {
                Ok(o) => o,
                Err(err) => {
                    emit_eval_error(&err, json);
                    return ExitCode::FAILURE;
                }
            };

            let mut written: Option<String> = None;
            if let Some(path) = &out {
                let mut best = injected.restored(&outcome.best_graph);
                if best.optimize.is_none() {
                    best.optimize = Some(spec.clone());
                }
                let text = serde_json::to_string_pretty(&best).expect("graph serialization");
                if let Err(e) = fs::write(path, text + "\n") {
                    emit_error_msg(&format!("failed to write '{}': {e}", path.display()), json);
                    return ExitCode::FAILURE;
                }
                written = Some(path.display().to_string());
            }

            let report = &outcome.report;
            if json {
                let payload = serde_json::json!({
                    "ok": report.best.feasible,
                    "best_graph_written_to": written,
                    "report": report,
                });
                println!("{}", serde_json::to_string_pretty(&payload).unwrap());
            } else {
                print_optimize_report(doc.name.as_deref(), report);
                if let Some(path) = written {
                    println!("Wrote the best graph to {path}");
                }
            }
            if report.best.feasible {
                ExitCode::SUCCESS
            } else {
                ExitCode::FAILURE
            }
        }

        Commands::Preview {
            graph,
            text,
            file,
            port,
            no_open,
            no_terminal,
        } => {
            let options = preview::PreviewOptions {
                graph,
                text,
                file,
                port,
                open_browser: !no_open,
                terminal: !no_terminal,
            };
            if let Err(e) = preview::run(options, registry) {
                eprintln!("error: {e}");
                return ExitCode::FAILURE;
            }
            ExitCode::SUCCESS
        }

        Commands::Mcp { no_preview } => {
            let mode = if no_preview { mcp::PreviewMode::Off } else { mcp::PreviewMode::Discover };
            if let Err(e) = mcp::run_stdio_server(mode) {
                eprintln!("mcp server error: {e}");
                return ExitCode::FAILURE;
            }
            ExitCode::SUCCESS
        }
    }
}

fn fmt_num(v: f64) -> String {
    if v != 0.0 && (v.abs() >= 1e6 || v.abs() < 1e-3) {
        format!("{v:.4e}")
    } else {
        format!("{v:.4}")
    }
}

fn fmt_objective(s: &SolutionSummary) -> String {
    match (s.objective, &s.error) {
        (Some(v), _) => fmt_num(v),
        (None, Some(_)) => "failed".into(),
        (None, None) => "-".into(),
    }
}

fn print_optimize_report(name: Option<&str>, r: &OptimizeReport) {
    let method = match r.method {
        Method::Evolutionary => "evolutionary",
        Method::Annealing => "annealing",
    };
    println!(
        "Optimized '{}' ({method}, seed {}): {} evaluations ({} failed), {}",
        name.unwrap_or("unnamed"),
        r.seed,
        r.evaluations,
        r.failed_evaluations,
        r.stop_reason
    );
    for note in &r.notes {
        println!("  note: {note}");
    }
    let goal = match r.goal {
        algo_graph::optimize::Goal::Minimize => "minimize",
        algo_graph::optimize::Goal::Maximize => "maximize",
    };
    println!(
        "  objective {} ({goal}): {} -> {}{}",
        r.objective_output,
        fmt_objective(&r.initial),
        fmt_objective(&r.best),
        if r.best.feasible { "" } else { "  (NO FEASIBLE SOLUTION FOUND)" }
    );
    println!("  genes:");
    for (a, b) in r.initial.genes.iter().zip(&r.best.genes) {
        println!("    {} = {} -> {}", b.name, fmt_num(a.value), fmt_num(b.value));
    }
    if !r.best.constraints.is_empty() {
        println!("  constraints at best:");
        for c in &r.best.constraints {
            let bounds = match (c.min, c.max) {
                (Some(lo), Some(hi)) => format!("in [{}, {}]", fmt_num(lo), fmt_num(hi)),
                (Some(lo), None) => format!(">= {}", fmt_num(lo)),
                (None, Some(hi)) => format!("<= {}", fmt_num(hi)),
                (None, None) => String::new(),
            };
            let value = match c.range {
                Some([lo, hi]) if lo == hi => fmt_num(lo),
                Some([lo, hi]) => format!("{} .. {}", fmt_num(lo), fmt_num(hi)),
                None => "-".into(),
            };
            println!(
                "    {} {bounds}: {value} {}",
                c.output,
                if c.satisfied { "ok" } else { "VIOLATED" }
            );
        }
    }
    if let Some(err) = &r.best.error {
        println!("  error at best: {err}");
    } else if let Some(err) = &r.first_error {
        println!("  first failed evaluation: {err}");
    }
}

/// Write a graph as pretty JSON, carrying `spec` when it has no `optimize` block of its own.
fn write_graph(path: &Path, graph: &GraphDoc, spec: &OptimizeSpec) -> Result<(), String> {
    let mut graph = graph.clone();
    if graph.optimize.is_none() {
        graph.optimize = Some(spec.clone());
    }
    let text = serde_json::to_string_pretty(&graph).expect("graph serialization");
    fs::write(path, text + "\n").map_err(|e| format!("failed to write '{}': {e}", path.display()))
}

fn csv_field(s: &str) -> String {
    if s.contains([',', '"', '\n']) {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

/// Remove `front_<digits>.json` files left in `dir` by an earlier run (nothing else).
pub(crate) fn clear_front_dir(dir: &Path) -> Result<(), String> {
    let entries = fs::read_dir(dir).map_err(|e| format!("failed to read '{}': {e}", dir.display()))?;
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(name) = name.to_str() else { continue };
        let is_front = name
            .strip_prefix("front_")
            .and_then(|rest| rest.strip_suffix(".json"))
            .is_some_and(|num| !num.is_empty() && num.bytes().all(|b| b.is_ascii_digit()));
        if is_front && entry.file_type().is_ok_and(|t| t.is_file()) {
            fs::remove_file(entry.path()).map_err(|e| format!("failed to remove '{}': {e}", entry.path().display()))?;
        }
    }
    Ok(())
}

fn pareto_csv(r: &ParetoReport) -> String {
    let mut header = vec!["design".to_string(), "balanced".to_string(), "feasible".to_string()];
    header.extend(r.objectives.iter().map(|o| csv_field(&o.output)));
    if let Some(first) = r.front.first() {
        header.extend(first.genes.iter().map(|g| csv_field(&g.name)));
    }
    let mut text = header.join(",") + "\n";
    for (i, s) in r.front.iter().enumerate() {
        let mut row = vec![(i + 1).to_string(), (r.balanced == Some(i)).to_string(), s.feasible.to_string()];
        if s.objectives.len() == r.objectives.len() {
            row.extend(s.objectives.iter().map(|v| v.to_string()));
        } else {
            // A failed evaluation has no objective values; keep the columns lined up.
            row.extend(r.objectives.iter().map(|_| "failed".to_string()));
        }
        row.extend(s.genes.iter().map(|g| g.value.to_string()));
        text += &(row.join(",") + "\n");
    }
    text
}

/// Where `optimize` writes a Pareto run's results.
struct ParetoFiles<'a> {
    out: Option<&'a Path>,
    front_dir: Option<&'a Path>,
    front_csv: Option<&'a Path>,
}

fn run_pareto(
    doc: &GraphDoc,
    injected: &text_inputs::Injected,
    spec: &OptimizeSpec,
    registry: &NodeRegistry,
    files: ParetoFiles<'_>,
    json: bool,
) -> ExitCode {
    let ParetoFiles {
        out,
        front_dir,
        front_csv,
    } = files;
    let outcome = match optimize_pareto(doc, spec, registry) {
        Ok(o) => o,
        Err(err) => {
            emit_eval_error(&err, json);
            return ExitCode::FAILURE;
        }
    };
    let r = &outcome.report;
    let fail = |msg: String| {
        emit_error_msg(&msg, json);
        ExitCode::FAILURE
    };

    let mut balanced_written: Option<String> = None;
    let mut least_violating_written: Option<String> = None;
    if let Some(path) = out {
        // Without a feasible front, write the least-violating design so it can be inspected,
        // under its own name so it is never taken for a valid trade-off design.
        let i = r.balanced.unwrap_or(0);
        if let Err(e) = write_graph(path, &injected.restored(&outcome.front_graphs[i]), spec) {
            return fail(e);
        }
        let shown = Some(path.display().to_string());
        if r.feasible {
            balanced_written = shown;
        } else {
            least_violating_written = shown;
        }
    }
    let mut front_files: Vec<String> = Vec::new();
    if let Some(dir) = front_dir {
        if let Err(e) = fs::create_dir_all(dir) {
            return fail(format!("failed to create '{}': {e}", dir.display()));
        }
        // Old front files from an earlier run would mix with this one.
        if let Err(e) = clear_front_dir(dir) {
            return fail(e);
        }
        let width = outcome.front_graphs.len().to_string().len().max(2);
        // Without a feasible front there are no front designs to write.
        let graphs = if r.feasible { &outcome.front_graphs[..] } else { &[] };
        for (i, g) in graphs.iter().enumerate() {
            let path = dir.join(format!("front_{:0width$}.json", i + 1));
            if let Err(e) = write_graph(&path, &injected.restored(g), spec) {
                return fail(e);
            }
            front_files.push(path.display().to_string());
        }
    }
    let mut csv_written: Option<String> = None;
    if let Some(path) = front_csv {
        if let Err(e) = fs::write(path, pareto_csv(r)) {
            return fail(format!("failed to write '{}': {e}", path.display()));
        }
        csv_written = Some(path.display().to_string());
    }

    if json {
        let payload = serde_json::json!({
            "ok": r.feasible,
            "balanced_graph_written_to": balanced_written,
            "least_violating_graph_written_to": least_violating_written,
            "front_graphs_written_to": front_files,
            "front_csv_written_to": csv_written,
            "report": r,
        });
        println!("{}", serde_json::to_string_pretty(&payload).unwrap());
    } else {
        print_pareto_report(doc.name.as_deref(), r);
        if let Some(path) = balanced_written {
            println!("Wrote the balanced design to {path}");
        }
        if let Some(path) = least_violating_written {
            println!("No feasible design: wrote the least-violating design to {path}");
        }
        if let Some(dir) = front_dir {
            if front_files.is_empty() {
                println!("No feasible design, so no front designs were written to {}", dir.display());
            } else {
                println!("Wrote {} front designs to {}", front_files.len(), dir.display());
            }
        }
        if let Some(path) = csv_written {
            println!("Wrote the front table to {path}");
        }
    }
    if r.feasible { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}

fn print_pareto_report(name: Option<&str>, r: &ParetoReport) {
    println!(
        "Pareto front of '{}' (seed {}): {} evaluations ({} failed), {}",
        name.unwrap_or("unnamed"),
        r.seed,
        r.evaluations,
        r.failed_evaluations,
        r.stop_reason
    );
    for note in &r.notes {
        println!("  note: {note}");
    }
    let goal = |g: Goal| match g {
        Goal::Minimize => "min",
        Goal::Maximize => "max",
    };
    let objectives: Vec<String> = r.objectives.iter().map(|o| format!("{} ({})", o.output, goal(o.goal))).collect();
    println!("  objectives: {}", objectives.join(", "));
    let start: Vec<String> = if r.initial.objectives.is_empty() {
        vec![if r.initial.error.is_some() { "failed".into() } else { "-".into() }]
    } else {
        r.initial.objectives.iter().map(|v| fmt_num(*v)).collect()
    };
    println!(
        "  start: {}{}",
        start.join(", "),
        if r.initial.feasible { "" } else { "  (violates constraints)" }
    );
    if !r.feasible {
        println!("  NO FEASIBLE DESIGN FOUND; least-violating design:");
    } else {
        println!("  {} designs on the front (* = most balanced):", r.front.len());
    }
    let gene_names: Vec<&str> = r.front.first().map_or(Vec::new(), |s| s.genes.iter().map(|g| g.name.as_str()).collect());
    let shown_genes = gene_names.len().min(6);
    let mut header: Vec<String> = vec!["  #".into()];
    header.extend(r.objectives.iter().map(|o| o.output.clone()));
    header.extend(gene_names[..shown_genes].iter().map(|n| n.to_string()));
    if gene_names.len() > shown_genes {
        header.push(format!("(+{} genes)", gene_names.len() - shown_genes));
    }
    let mut rows: Vec<Vec<String>> = vec![header];
    for (i, s) in r.front.iter().enumerate() {
        let mark = if r.balanced == Some(i) { "*" } else { " " };
        let mut row = vec![format!("{mark}{}", i + 1)];
        if s.objectives.is_empty() {
            row.extend(r.objectives.iter().map(|_| "failed".to_string()));
        } else {
            row.extend(s.objectives.iter().map(|v| fmt_num(*v)));
        }
        row.extend(s.genes[..shown_genes].iter().map(|g| fmt_num(g.value)));
        rows.push(row);
    }
    let cols = rows.iter().map(Vec::len).max().unwrap_or(0);
    let widths: Vec<usize> = (0..cols)
        .map(|c| rows.iter().filter_map(|r| r.get(c)).map(|s| s.len()).max().unwrap_or(0))
        .collect();
    for row in &rows {
        let cells: Vec<String> = row.iter().enumerate().map(|(c, s)| format!("{s:>w$}", w = widths[c])).collect();
        println!("  {}", cells.join("  "));
    }
    // Feasible: the balanced design's constraints. Otherwise the least-violating design's,
    // which shows which limit is binding and by how much.
    let (shown, label) = if r.feasible {
        (r.balanced.and_then(|i| r.front.get(i)), "the balanced design")
    } else {
        (r.front.first(), "the least-violating design")
    };
    if let Some(s) = shown
        && !s.constraints.is_empty()
    {
        println!("  constraints at {label}:");
        for c in &s.constraints {
            let value = match c.range {
                Some([lo, hi]) if lo == hi => fmt_num(lo),
                Some([lo, hi]) => format!("{} .. {}", fmt_num(lo), fmt_num(hi)),
                None => "-".into(),
            };
            println!("    {}: {value} {}", c.output, if c.satisfied { "ok" } else { "VIOLATED" });
        }
    }
    if let Some(err) = &r.first_error {
        println!("  first failed evaluation: {err}");
    }
}
