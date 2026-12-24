use std::fs::{self, File, OpenOptions};
use std::io::{self, BufWriter, Write};
use std::path::Path;
use std::sync::Arc;

use algo_core::drawing::{Drawing, Image, render_drawing_png, write_dxf, write_pdf, write_svg};
use algo_core::export::{write_glb, write_mesh_step_faceted, write_obj, write_stl_binary};
use algo_core::ifc::write_ifc;
use algo_core::{RenderOptions, render_mesh_png, write_step};
use algo_graph::EvalOutput;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportKind {
    Obj,
    Stl,
    Glb,
    Step,
    Dxf,
    Svg,
    Pdf,
    Ifc,
    /// Tables: parts lists and panel lists.
    Csv,
}

impl ExportKind {
    pub fn from_str_or_ext(out_path: &Path, explicit: Option<&str>) -> Result<Self, String> {
        let raw = explicit
            .map(str::to_ascii_lowercase)
            .or_else(|| {
                out_path
                    .extension()
                    .and_then(|s| s.to_str())
                    .map(str::to_ascii_lowercase)
            });
        match raw.as_deref() {
            Some("obj") => Ok(Self::Obj),
            Some("stl") => Ok(Self::Stl),
            Some("glb") => Ok(Self::Glb),
            Some("step" | "stp") => Ok(Self::Step),
            Some("dxf") => Ok(Self::Dxf),
            Some("svg") => Ok(Self::Svg),
            Some("pdf") => Ok(Self::Pdf),
            Some("ifc") => Ok(Self::Ifc),
            Some("csv") => Ok(Self::Csv),
            other => Err(format!(
                "unsupported or missing export format {:?}; use obj, stl, glb, step, ifc, dxf, svg, pdf, or csv",
                other
            )),
        }
    }
}

/// Which STEP files an export may write. `Auto` writes exact NURBS for B-Rep solids and falls
/// back to faceted triangles for meshes; `Exact` refuses the fallback, so a mesh graph fails
/// instead of quietly writing a file that CAD tools cannot edit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StepRequirement {
    #[default]
    Auto,
    Exact,
}

impl StepRequirement {
    pub fn parse(raw: Option<&str>) -> Result<Self, String> {
        match raw {
            None | Some("auto") => Ok(Self::Auto),
            Some("exact") => Ok(Self::Exact),
            Some(other) => Err(format!("unknown step requirement {other:?}; use auto or exact")),
        }
    }
}

/// The kind of STEP file an export wrote and how many faces it holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StepWritten {
    /// `"advanced_nurbs_brep"` (exact) or `"faceted_brep"` (one flat face per triangle).
    pub mode: &'static str,
    pub faces: usize,
}

impl StepWritten {
    pub fn is_faceted(&self) -> bool {
        self.mode == "faceted_brep"
    }
}

/// Export an evaluated graph's geometry to `out_path` and explicitly flush the file buffer.
/// `sheet` picks one sheet of a drawing for PDF and SVG, which show them all otherwise.
/// Returns what kind of STEP file was written, or `None` for the mesh formats.
pub fn export_eval_output(
    eval_output: &EvalOutput,
    out_path: &Path,
    kind: ExportKind,
    step: StepRequirement,
    sheet: Option<&str>,
) -> Result<Option<StepWritten>, String> {
    if let Some(parent) = out_path.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create output directory: {e}"))?;
    }
    // Collect the geometry before creating the file, so a graph without any leaves no empty file.
    let geometry = ExportGeometry::collect(eval_output, kind, step, sheet)?;
    let file = File::create(out_path)
        .map_err(|e| format!("failed to create '{}': {e}", out_path.display()))?;
    let mut writer = BufWriter::new(file);
    let written = geometry.write(kind, &mut writer).and_then(|mode| {
        writer
            .flush()
            .map_err(|e| format!("failed to flush '{}': {e}", out_path.display()))?;
        Ok(mode)
    });
    if written.is_err() {
        // A refused or failed export (such as STL far from the origin) leaves no broken file.
        drop(writer);
        let _ = fs::remove_file(out_path);
    }
    written
}

/// The outputs' drawing, or one sheet of it.
fn drawing_of(eval_output: &EvalOutput, sheet: Option<&str>) -> Result<Drawing, String> {
    let drawing = eval_output.collect_drawing()?;
    match sheet {
        Some(name) => drawing.with_sheet(name).map_err(|e| e.to_string()),
        None => Ok(drawing),
    }
}

/// Said when one sheet was asked for but the file holds them all.
fn sheet_note(kind: ExportKind, sheet: Option<&str>) -> Option<String> {
    sheet.filter(|_| kind == ExportKind::Dxf).map(|_| "a DXF file holds every sheet of the drawing; one alone can be written as PDF, SVG or PNG".to_string())
}

/// What a PNG render of a graph shows: its solids and meshes, or its drawing when it outputs
/// nothing solid or a sheet is asked for.
pub enum Picture {
    Model(algo_core::Mesh),
    Drawing(Drawing),
}

impl Picture {
    pub fn of(eval_output: &EvalOutput, sheet: Option<&str>) -> Result<Self, String> {
        let any = |f: fn(&algo_core::Value) -> bool| {
            eval_output.outputs.iter().flat_map(|(_, tree)| tree.iter_items()).any(f)
        };
        use algo_core::Value;
        let flat = any(|v| matches!(v, Value::Drawing(_))) && !any(|v| matches!(v, Value::Mesh(_) | Value::Brep(_)));
        if flat || sheet.is_some() {
            return drawing_of(eval_output, sheet).map(Self::Drawing);
        }
        eval_output.collect_merged_mesh().map(Self::Model)
    }

    /// `options.view` and the wireframe only matter for a model.
    pub fn write_png<W: Write>(&self, options: RenderOptions, writer: &mut W) -> Result<(), String> {
        match self {
            Self::Model(mesh) => render_mesh_png(mesh, options, writer),
            Self::Drawing(d) => render_drawing_png(d, options.width, options.height, writer),
        }
        .map_err(|e| e.to_string())
    }
}

/// Export an evaluated graph's geometry into memory (used by the preview window's downloads).
pub fn export_eval_output_bytes(
    eval_output: &EvalOutput,
    kind: ExportKind,
    step: StepRequirement,
) -> Result<(Vec<u8>, Option<StepWritten>), String> {
    let geometry = ExportGeometry::collect(eval_output, kind, step, None)?;
    let mut bytes = Vec::new();
    let mode = geometry.write(kind, &mut bytes)?;
    Ok((bytes, mode))
}

/// What an IFC file leaves out: the graph's other solids and meshes, if any (the meshes of nodes
/// that make a building don't count).
pub fn ifc_left_out(eval_output: &EvalOutput) -> Option<String> {
    use algo_core::Value;
    let node = |end: &str| end.split('.').next().unwrap_or(end).to_string();
    let holds = |f: fn(&Value) -> bool| {
        eval_output.outputs.iter().filter(move |(_, tree)| tree.iter_items().any(f)).map(|(end, _)| end.clone())
    };
    let builds = |id: &str| {
        eval_output.values.iter().any(|((n, _), tree)| n == id && tree.iter_items().any(|v| matches!(v, Value::Building(_))))
    };
    let left: Vec<String> =
        holds(|v| matches!(v, Value::Mesh(_) | Value::Brep(_))).filter(|end| !builds(&node(end))).collect();
    (!left.is_empty()).then(|| {
        format!("an IFC file holds only the parts of building_ nodes; left out: {}", left.join(", "))
    })
}

/// What else to know about a file just written to `path`: what an IFC file leaves out, that a DXF
/// has more than the `sheet` asked for, the pictures it only names, which are written next to it
/// here, and those a PDF can't show.
pub fn after_export(eval_output: &EvalOutput, kind: ExportKind, path: &Path, sheet: Option<&str>) -> Option<String> {
    let notes = match kind {
        ExportKind::Ifc => [ifc_left_out(eval_output), None],
        ExportKind::Dxf => [sheet_note(kind, sheet), write_pictures(&pictures(eval_output), path)],
        ExportKind::Pdf => [missing_pictures(eval_output, sheet), None],
        _ => [None, None],
    };
    notes.into_iter().flatten().reduce(|a, b| format!("{a}. {b}"))
}

/// The same for a file handed out as bytes, which can't bring its pictures along.
pub fn after_download(eval_output: &EvalOutput, kind: ExportKind) -> Option<String> {
    match kind {
        ExportKind::Ifc => ifc_left_out(eval_output),
        ExportKind::Pdf => missing_pictures(eval_output, None),
        ExportKind::Dxf => {
            let paths: Vec<String> = pictures(eval_output).iter().map(|p| p.path.clone()).collect();
            (!paths.is_empty()).then(|| {
                format!(
                    "the DXF only names its pictures; for a CAD program to show them, put them where it looks, seen from the DXF's folder: {}",
                    paths.join(", ")
                )
            })
        }
        _ => None,
    }
}

fn pictures(eval_output: &EvalOutput) -> Vec<Arc<Image>> {
    eval_output.collect_drawing().ok().and_then(|d| d.pictures().ok()).unwrap_or_default()
}

/// Which pictures a PDF is printed without, as nobody gave their files.
fn missing_pictures(eval_output: &EvalOutput, sheet: Option<&str>) -> Option<String> {
    let pictures = drawing_of(eval_output, sheet).ok()?.pictures().ok()?;
    let paths: Vec<&str> = pictures.iter().filter(|p| p.is_missing()).map(|p| p.path.as_str()).collect();
    (!paths.is_empty()).then(|| {
        format!(
            "these pictures were not given, so the PDF doesn't show them: {}; wire them to `pictures` of `dxf_sheet` with `drawing_image`",
            paths.join(", ")
        )
    })
}

/// Write each picture where the DXF at `dxf` looks for it, if that is in the DXF's own folder.
/// Never touches a file that is there already. Says what was done, when there are pictures.
fn write_pictures(pictures: &[Arc<Image>], dxf: &Path) -> Option<String> {
    let folder = dxf.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let (mut there, mut elsewhere, mut problems) = (Vec::new(), Vec::new(), Vec::new());
    let mut unknown = Vec::new();
    for p in pictures {
        let path = p.path.as_str();
        // A picture of a DXF that was read, whose own file nobody gave.
        if let Some(parts) = p.beside_drawing().filter(|_| p.is_missing()) {
            let is_there = parts.iter().fold(folder.to_path_buf(), |f, part| f.join(part)).is_file();
            if is_there { there.push(path) } else { unknown.push(path) }
            continue;
        }
        match p.beside_drawing().map(|parts| write_beside(folder, &parts, &p.file)) {
            None => elsewhere.push(path),
            Some(Ok(true)) => there.push(path),
            Some(Ok(false)) => problems.push(format!(
                "{path} was not written, as another file has that name there, and the drawing would show that one: move it, or give the picture another `path`"
            )),
            Some(Err(e)) => problems.push(format!("{path} could not be written: {e}")),
        }
    }
    let mut notes = Vec::new();
    if !there.is_empty() {
        notes.push(format!("the DXF only names its pictures, whose files are next to it: {}; keep them together", there.join(", ")));
    }
    if !elsewhere.is_empty() {
        notes.push(format!(
            "the DXF looks for pictures outside its own folder, where nothing was written; seen from the DXF, they have to be at {}",
            elsewhere.join(", ")
        ));
    }
    if !unknown.is_empty() {
        notes.push(format!(
            "these pictures were not given, so the DXF names them and they are not there: {}; put the files there, seen from the DXF, or wire them to `pictures` of `dxf_sheet` with `drawing_image`",
            unknown.join(", ")
        ));
    }
    notes.extend(problems);
    (!notes.is_empty()).then(|| notes.join(". "))
}

/// Write a file inside `folder`, making the folders between; false when a different file is there.
fn write_beside(folder: &Path, parts: &[&str], bytes: &[u8]) -> io::Result<bool> {
    let home = folder.canonicalize()?;
    let mut place = home.clone();
    let Some((name, folders)) = parts.split_last() else { return Ok(false) };
    for f in folders {
        place.push(f);
        if !place.exists() {
            fs::create_dir(&place)?;
        }
        // A link may lead anywhere.
        place = place.canonicalize()?;
        if !place.starts_with(&home) {
            return Err(io::Error::other(format!("`{f}` is a link out of the DXF's folder")));
        }
    }
    place.push(name);
    match OpenOptions::new().write(true).create_new(true).open(&place) {
        Ok(mut file) => file.write_all(bytes).map(|_| true),
        Err(e) if e.kind() == io::ErrorKind::AlreadyExists => Ok(fs::read(&place)? == bytes),
        Err(e) => Err(e),
    }
}

/// The geometry one export writes: a drawing for DXF, SVG and PDF, a building for IFC, exact solids
/// for STEP when there are any, otherwise one mesh.
/// A STEP export of a graph that outputs both solids and meshes is refused, since the exact
/// file can hold only the solids and the meshes would be left out without a word.
enum ExportGeometry<'a> {
    Breps(Vec<&'a algo_core::Brep>),
    Mesh(algo_core::Mesh),
    /// With the graph's name, for the title of a PDF.
    Drawing(Drawing, String),
    /// With the graph's name, for the project.
    Building(algo_core::Building, String),
    Table(String),
}

impl<'a> ExportGeometry<'a> {
    fn collect(
        eval_output: &'a EvalOutput,
        kind: ExportKind,
        step: StepRequirement,
        sheet: Option<&str>,
    ) -> Result<Self, String> {
        let name = || eval_output.graph_name.clone().unwrap_or_default();
        match (kind, sheet) {
            (ExportKind::Svg | ExportKind::Pdf, _) => return drawing_of(eval_output, sheet).map(|d| Self::Drawing(d, name())),
            (ExportKind::Dxf, _) => return eval_output.collect_drawing().map(|d| Self::Drawing(d, name())),
            (_, Some(name)) => {
                return Err(format!("sheet '{name}' can be picked for PDF, SVG and PNG only; the other formats hold no sheets"));
            }
            _ => {}
        }
        if kind == ExportKind::Ifc {
            return eval_output.collect_building().map(|b| Self::Building(b, name()));
        }
        if kind == ExportKind::Csv {
            return eval_output.collect_table().map(Self::Table);
        }
        if kind == ExportKind::Step
            && let Ok(breps) = eval_output.collect_breps()
        {
            let meshes = eval_output
                .outputs
                .iter()
                .flat_map(|(_, tree)| tree.iter_items())
                .filter(|v| matches!(v, algo_core::Value::Mesh(_)))
                .count();
            if meshes > 0 {
                return Err(format!(
                    "the graph outputs {} B-Rep solid(s) and {meshes} mesh(es), but an exact STEP file can hold only the solids; \
                     remove the mesh outputs to export the solids to STEP, or export everything to OBJ, STL or GLB",
                    breps.len()
                ));
            }
            return Ok(Self::Breps(breps));
        }
        let mesh = eval_output.collect_merged_mesh()?;
        if kind == ExportKind::Step && step == StepRequirement::Exact {
            return Err(format!(
                "an exact STEP file was required, but the graph outputs no B-Rep solids, only mesh geometry; \
                 its STEP file would be faceted ({} triangles written as flat faces), which CAD tools cannot edit. \
                 End the graph in B-Rep nodes (brep_pipe for lattices and trusses, brep_extrude, brep_union, ...), \
                 or drop the exact requirement to write the faceted file",
                mesh.faces().len()
            ));
        }
        Ok(Self::Mesh(mesh))
    }

    fn write<W: Write>(&self, kind: ExportKind, writer: &mut W) -> Result<Option<StepWritten>, String> {
        let fail = |e: algo_core::CoreError| format!("export failed: {e}");
        match (self, kind) {
            (Self::Breps(breps), _) => {
                write_step(breps, writer).map_err(fail)?;
                let faces = breps.iter().map(|b| b.stats().face_count).sum();
                Ok(Some(StepWritten { mode: "advanced_nurbs_brep", faces }))
            }
            (Self::Drawing(d, _), ExportKind::Svg) => write_svg(d, writer).map_err(fail).map(|_| None),
            (Self::Drawing(d, title), ExportKind::Pdf) => write_pdf(d, title, writer).map_err(fail).map(|_| None),
            (Self::Drawing(d, _), _) => write_dxf(d, writer).map_err(fail).map(|_| None),
            (Self::Building(b, project), _) => write_ifc(b, project, writer).map_err(fail).map(|_| None),
            (Self::Table(t), _) => {
                // Spreadsheets take a file with other letters for UTF-8 only when it starts with this mark.
                let mark = if t.is_ascii() { "" } else { "\u{feff}" };
                write!(writer, "{mark}{t}").map_err(|e| format!("export failed: {e}")).map(|_| None)
            }
            (Self::Mesh(_), ExportKind::Dxf | ExportKind::Svg | ExportKind::Pdf | ExportKind::Ifc | ExportKind::Csv) => {
                unreachable!("DXF, SVG and PDF take drawings, IFC a building, CSV a table")
            }
            (Self::Mesh(mesh), ExportKind::Step) => {
                write_mesh_step_faceted(mesh, writer).map_err(fail)?;
                Ok(Some(StepWritten { mode: "faceted_brep", faces: mesh.faces().len() }))
            }
            (Self::Mesh(mesh), ExportKind::Obj) => write_obj(mesh, writer).map_err(fail).map(|_| None),
            (Self::Mesh(mesh), ExportKind::Stl) => write_stl_binary(mesh, writer).map_err(fail).map(|_| None),
            (Self::Mesh(mesh), ExportKind::Glb) => write_glb(mesh, writer).map_err(fail).map(|_| None),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval(graph: &str) -> EvalOutput {
        let doc: algo_graph::GraphDoc = serde_json::from_str(graph).unwrap();
        algo_graph::evaluate(&doc, &algo_graph::default_registry()).unwrap()
    }

    const MIXED: &str = r#"{
      "version": "0.1",
      "nodes": [
        { "id": "solid", "op": "brep_box", "inputs": { "size_x": 2.0, "size_y": 2.0, "size_z": 2.0 } },
        { "id": "mesh", "op": "box", "inputs": { "center": [10.0, 0.0, 0.0] } }
      ],
      "wires": [],
      "outputs": ["solid.brep", "mesh.mesh"]
    }"#;

    #[test]
    fn step_refuses_breps_mixed_with_meshes() {
        let out = eval(MIXED);
        let err = export_eval_output_bytes(&out, ExportKind::Step, StepRequirement::Auto).unwrap_err();
        assert!(err.contains("1 B-Rep solid(s) and 1 mesh(es)"), "{err}");

        // No file is left behind either.
        let path = std::env::temp_dir().join(format!("locust_mixed_step_{}.step", std::process::id()));
        let _ = fs::remove_file(&path);
        assert!(export_eval_output(&out, &path, ExportKind::Step, StepRequirement::Auto, None).is_err());
        assert!(!path.exists());

        // Mesh formats still take both: the solid is tessellated next to the mesh.
        let merged = out.collect_merged_mesh().unwrap();
        let (stl, _) = export_eval_output_bytes(&out, ExportKind::Stl, StepRequirement::Auto).unwrap();
        assert_eq!(stl.len(), 84 + merged.faces().len() * 50);
        let xs = merged.vertices().iter().map(|v| v.x);
        let (lo, hi) = xs.fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)));
        assert!(lo <= -1.0 + 1e-9 && hi >= 10.5 - 1e-9, "both boxes are in the mesh: {lo}..{hi}");
    }

    #[test]
    fn refused_export_leaves_no_file() {
        let far = r#"{
          "version": "0.1",
          "nodes": [{ "id": "m", "op": "box", "inputs": { "center": [5e8, 3e8, 0.0], "size_z": 3.0 } }],
          "wires": [],
          "outputs": ["m.mesh"]
        }"#;
        let path = std::env::temp_dir().join(format!("locust_far_stl_{}.stl", std::process::id()));
        let _ = fs::remove_file(&path);
        let err = export_eval_output(&eval(far), &path, ExportKind::Stl, StepRequirement::Auto, None).unwrap_err();
        assert!(err.contains("STL stores 32-bit coordinates"), "{err}");
        assert!(!path.exists());
    }

    #[test]
    fn csv_holds_the_tables() {
        let frame = |name: &str| {
            let graph = r#"{
              "version": "0.1",
              "nodes": [
                { "id": "l", "op": "line", "inputs": { "start": [0.0, 0.0, 0.0], "end": [0.0, 0.0, 3.0] } },
                { "id": "f", "op": "building_frame", "inputs": { "section": "circle 20", "names": ["NAME"] } },
                { "id": "p", "op": "parts_list" }
              ],
              "wires": [{ "from": "l.curve", "to": "f.elements" }, { "from": "f.building", "to": "p.building" }],
              "outputs": ["p.marks", "p.table"]
            }"#;
            eval(&graph.replace("NAME", name))
        };
        let csv = |name: &str| export_eval_output_bytes(&frame(name), ExportKind::Csv, StepRequirement::Auto).unwrap().0;
        let plain = String::from_utf8(csv("Post")).unwrap();
        assert!(plain.starts_with("mark,quantity,") && plain.ends_with(",Post\n") && plain.lines().count() == 2, "{plain}");
        // Spreadsheets need the mark at the start to read other letters.
        let thai = csv("เสา");
        assert!(thai.starts_with(b"\xEF\xBB\xBFmark,") && String::from_utf8(thai).unwrap().contains("เสา"));
        let err = export_eval_output_bytes(&eval(MIXED), ExportKind::Csv, StepRequirement::Auto).unwrap_err();
        assert!(err.contains("no table"), "{err}");
    }

    #[test]
    fn step_of_only_breps_or_only_meshes_still_works() {
        let solids = MIXED.replace(r#""outputs": ["solid.brep", "mesh.mesh"]"#, r#""outputs": ["solid.brep"]"#);
        let (_, step) = export_eval_output_bytes(&eval(&solids), ExportKind::Step, StepRequirement::Auto).unwrap();
        assert_eq!(step, Some(StepWritten { mode: "advanced_nurbs_brep", faces: 6 }));

        let meshes = MIXED.replace(r#""outputs": ["solid.brep", "mesh.mesh"]"#, r#""outputs": ["mesh.mesh"]"#);
        let (_, step) = export_eval_output_bytes(&eval(&meshes), ExportKind::Step, StepRequirement::Auto).unwrap();
        assert_eq!(step, Some(StepWritten { mode: "faceted_brep", faces: 12 }));
        assert!(step.unwrap().is_faceted());
    }

    #[test]
    fn exact_step_refuses_the_faceted_fallback() {
        let solids = MIXED.replace(r#""outputs": ["solid.brep", "mesh.mesh"]"#, r#""outputs": ["solid.brep"]"#);
        let (_, step) = export_eval_output_bytes(&eval(&solids), ExportKind::Step, StepRequirement::Exact).unwrap();
        assert_eq!(step.map(|s| s.mode), Some("advanced_nurbs_brep"));

        let meshes = eval(&MIXED.replace(r#""outputs": ["solid.brep", "mesh.mesh"]"#, r#""outputs": ["mesh.mesh"]"#));
        let err = export_eval_output_bytes(&meshes, ExportKind::Step, StepRequirement::Exact).unwrap_err();
        assert!(err.contains("faceted (12 triangles"), "{err}");

        // No file is left behind.
        let path = std::env::temp_dir().join(format!("locust_exact_step_{}.step", std::process::id()));
        let _ = fs::remove_file(&path);
        assert!(export_eval_output(&meshes, &path, ExportKind::Step, StepRequirement::Exact, None).is_err());
        assert!(!path.exists());

        // The requirement is about STEP only: mesh formats ignore it.
        let (_, none) = export_eval_output_bytes(&meshes, ExportKind::Stl, StepRequirement::Exact).unwrap();
        assert_eq!(none, None);
    }

    #[test]
    fn drawings_export_to_dxf_and_svg_and_render() {
        let out = eval(r#"{
          "version": "0.1",
          "nodes": [
            { "id": "solid", "op": "brep_cylinder", "inputs": { "radius": 25.0, "height": 40.0 } },
            { "id": "view", "op": "drawing_view", "inputs": { "view": "top" } }
          ],
          "wires": [{ "from": "solid.brep", "to": "view.geometry" }],
          "outputs": ["view.drawing"]
        }"#);
        for ext in ["dxf", "svg"] {
            let kind = ExportKind::from_str_or_ext(Path::new(&format!("plan.{ext}")), None).unwrap();
            let (bytes, step) = export_eval_output_bytes(&out, kind, StepRequirement::Auto).unwrap();
            let text = String::from_utf8(bytes).unwrap();
            assert_eq!(step, None);
            assert!(text.contains("VISIBLE") && text.contains(if ext == "dxf" { "CIRCLE" } else { "<circle" }), "{text}");
        }
        let picture = Picture::of(&out, None).unwrap();
        assert!(matches!(picture, Picture::Drawing(_)));
        let mut png = Vec::new();
        picture.write_png(RenderOptions { width: 200, height: 200, ..RenderOptions::default() }, &mut png).unwrap();
        assert_eq!(&png[..4], b"\x89PNG");
        // Solids alone have no drawing: the error says how to make one.
        let solid = eval(&MIXED.replace(r#", "mesh.mesh""#, ""));
        let err = export_eval_output_bytes(&solid, ExportKind::Dxf, StepRequirement::Auto).unwrap_err();
        assert!(err.contains("drawing_view"), "{err}");
    }

    #[test]
    fn one_sheet_can_be_picked_for_svg_and_png() {
        let out = eval(r#"{
          "version": "0.1",
          "nodes": [
            { "id": "outline", "op": "rectangle", "inputs": { "width": 800.0, "depth": 500.0 } },
            { "id": "plan", "op": "drawing_curves" },
            { "id": "a", "op": "drawing_layout", "inputs": { "name": "A", "corners": [10.0, 10.0, 0.0] } },
            { "id": "b", "op": "drawing_layout", "inputs": { "name": "B", "paper": "A4 portrait", "corners": [10.0, 10.0, 0.0] } }
          ],
          "wires": [
            { "from": "outline.curve", "to": "plan.curves" }, { "from": "plan.drawing", "to": "a.drawing" },
            { "from": "a.drawing", "to": "b.drawing" }
          ],
          "outputs": ["b.drawing"]
        }"#);
        let path = |ext: &str| std::env::temp_dir().join(format!("locust_sheets_{}.{ext}", std::process::id()));
        let write = |ext: &str, sheet| {
            let kind = ExportKind::from_str_or_ext(&path(ext), None).unwrap();
            export_eval_output(&out, &path(ext), kind, StepRequirement::Auto, sheet)?;
            let text = fs::read_to_string(path(ext)).unwrap();
            fs::remove_file(path(ext)).unwrap();
            Ok::<_, String>(text)
        };
        assert!(write("svg", Some("b")).unwrap().contains(r#"width="210mm" height="297mm""#));
        assert!(write("svg", None).unwrap().contains(r#"width="670mm""#), "both side by side");
        // A PDF has a page for each, as big as its paper: A3 across and A4 upright, in points.
        let pages = |sheet: Option<&str>| {
            let mut file = Vec::new();
            ExportGeometry::collect(&out, ExportKind::Pdf, StepRequirement::Auto, sheet)?.write(ExportKind::Pdf, &mut file)?;
            let text = String::from_utf8_lossy(&file).into_owned();
            Ok::<Vec<String>, String>(text.split("/MediaBox[0 0 ").skip(1).map(|p| p[..p.find(']').unwrap()].to_string()).collect())
        };
        assert_eq!(pages(None).unwrap(), ["1190.5512 841.8898", "595.2756 841.8898"]);
        assert_eq!(pages(Some("b")).unwrap(), ["595.2756 841.8898"]);
        assert!(pages(Some("C")).unwrap_err().contains("the sheets are A, B"));
        // DXF keeps both, and says so.
        assert_eq!(write("dxf", Some("B")).unwrap().matches("AcDbPlotSettings").count(), 3, "with the model's tab");
        assert!(sheet_note(ExportKind::Dxf, Some("B")).unwrap().contains("every sheet"));
        assert_eq!((sheet_note(ExportKind::Dxf, None), sheet_note(ExportKind::Svg, Some("B"))), (None, None));
        assert!(write("svg", Some("C")).unwrap_err().contains("the sheets are A, B"));
        assert!(write("glb", Some("A")).unwrap_err().contains("PDF, SVG and PNG only"));
        assert!(!path("svg").exists() && !path("glb").exists());
        let Picture::Drawing(d) = Picture::of(&out, Some("A")).unwrap() else { panic!() };
        assert_eq!(d.layouts.len(), 1);
        assert!(Picture::of(&out, Some("C")).is_err());
    }

    /// Two pictures, a small PNG each, that a DXF calls by these paths.
    fn with_pictures(a: &str, b: &str) -> EvalOutput {
        let one = "data:;base64,iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAAAAAA6fptVAAAACklEQVR4nGOoBwAAgQCA05RTSgAAAABJRU5ErkJggg==";
        let graph = serde_json::json!({
            "version": "0.1",
            "nodes": [
                { "id": "a", "op": "drawing_image", "inputs": { "file": one, "path": a } },
                { "id": "b", "op": "drawing_image", "inputs": { "file": one, "path": b, "position": [60.0, 0.0, 0.0] } }
            ],
            "wires": [], "outputs": ["a.drawing", "b.drawing"]
        });
        eval(&graph.to_string())
    }

    /// An empty folder for one test.
    fn folder(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("locust_{name}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn pictures_are_written_next_to_a_dxf() {
        let dir = folder("pictures_next");
        let out = with_pictures("logo.png", r"shared\mark.png");
        let note = after_export(&out, ExportKind::Dxf, &dir.join("sheet.dxf"), None).unwrap();
        assert!(note.contains(r"next to it: logo.png, shared\mark.png"), "{note}");
        let logo = fs::read(dir.join("logo.png")).unwrap();
        assert!(logo.starts_with(b"\x89PNG") && fs::read(dir.join("shared").join("mark.png")).unwrap() == logo);
        // The same again is fine; a different file by that name is left alone.
        assert_eq!(after_export(&out, ExportKind::Dxf, &dir.join("sheet.dxf"), None).unwrap(), note);
        fs::write(dir.join("logo.png"), "mine").unwrap();
        let note = after_export(&out, ExportKind::Dxf, &dir.join("sheet.dxf"), None).unwrap();
        assert!(note.contains("logo.png was not written, as another file has that name"), "{note}");
        assert_eq!(fs::read(dir.join("logo.png")).unwrap(), b"mine");
        // Formats that hold their pictures bring no files.
        assert_eq!(after_export(&out, ExportKind::Svg, &dir.join("sheet.svg"), None), None);
        // A download names what to put next to it.
        assert!(after_download(&out, ExportKind::Dxf).unwrap().contains(r"logo.png, shared\mark.png"));
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn pictures_nobody_gave_are_not_written_as_empty_files() {
        let dir = folder("pictures_missing");
        let logo = [Arc::new(Image::missing(r".\art\logo.png", [40, 20]))];
        let note = write_pictures(&logo, &dir.join("sheet.dxf")).unwrap();
        assert!(note.contains("not given") && note.contains(r".\art\logo.png") && !note.contains("next to it"), "{note}");
        assert!(!dir.join("art").exists());
        fs::create_dir(dir.join("art")).unwrap();
        fs::write(dir.join("art").join("logo.png"), "the logo").unwrap();
        let note = write_pictures(&logo, &dir.join("sheet.dxf")).unwrap();
        assert!(note.contains(r"next to it: .\art\logo.png") && !note.contains("not given"), "{note}");
        fs::remove_dir_all(&dir).unwrap();
    }

    /// The office's template names a logo that isn't given: a PDF says it is printed without it.
    #[test]
    fn a_pdf_says_which_pictures_it_lacks() {
        let mut lacks = with_pictures("logo.png", "mark.png");
        assert_eq!(after_export(&lacks, ExportKind::Pdf, Path::new("sheet.pdf"), None), None);
        let Some((_, tree)) = lacks.outputs.first_mut() else { panic!() };
        let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let layer = d.layer(algo_core::drawing::Layer::new("0", 7, algo_core::drawing::Linetype::Continuous, 25));
        let image = Arc::new(Image::missing(r"..\logo.jpg", [4, 4]));
        let picture = algo_core::drawing::Picture { image, at: glam::DVec2::ZERO, across: glam::DVec2::X, up: glam::DVec2::Y, fade: 0, window: None, look: None };
        d.push(layer, algo_core::drawing::Shape::Image(picture));
        *tree = algo_core::DataTree::singleton(algo_core::Value::Drawing(d));
        for note in [after_export(&lacks, ExportKind::Pdf, Path::new("sheet.pdf"), None), after_download(&lacks, ExportKind::Pdf)] {
            let note = note.unwrap();
            assert!(note.contains(r"doesn't show them: ..\logo.jpg; wire") && !note.contains("mark.png"), "{note}");
        }
    }

    #[test]
    fn pictures_are_never_written_outside_the_dxfs_folder() {
        let dir = folder("pictures_outside");
        let inner = dir.join("drawings");
        fs::create_dir(&inner).unwrap();
        let out = with_pictures("../logo.png", r"..\..\mark.png");
        let note = after_export(&out, ExportKind::Dxf, &inner.join("sheet.dxf"), None).unwrap();
        assert!(note.contains("nothing was written") && note.contains(r"../logo.png, ..\..\mark.png"), "{note}");
        let left = |d: &Path| fs::read_dir(d).unwrap().count();
        assert_eq!((left(&dir), left(&inner)), (1, 0));
        // Nor through a link that leads out.
        #[cfg(unix)]
        {
            let away = dir.join("away");
            fs::create_dir(&away).unwrap();
            std::os::unix::fs::symlink(&away, inner.join("link")).unwrap();
            let note = after_export(&with_pictures("link/a.png", "b.png"), ExportKind::Dxf, &inner.join("sheet.dxf"), None).unwrap();
            assert!(note.contains("a link out of the DXF's folder") && inner.join("b.png").exists(), "{note}");
            assert_eq!(left(&away), 0);
        }
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn building_frames_export_to_ifc() {
        let graph = r#"{
          "name": "Shed",
          "nodes": [
            { "id": "post", "op": "line", "inputs": { "start": [0, 0, 0], "end": [0, 0, 3] } },
            { "id": "slab", "op": "brep_box", "inputs": { "size_x": 2.0, "size_y": 2.0, "size_z": 0.2 } },
            { "id": "f", "op": "building_frame", "inputs": { "section": "box 100x100x5" } }
          ],
          "wires": [{ "from": "post.curve", "to": "f.elements" }],
          "outputs": ["f.building", "f.mesh"]
        }"#;
        let kind = ExportKind::from_str_or_ext(Path::new("shed.ifc"), None).unwrap();
        let out = eval(graph);
        let (bytes, step) = export_eval_output_bytes(&out, kind, StepRequirement::Auto).unwrap();
        let text = String::from_utf8(bytes).unwrap();
        assert_eq!(step, None);
        assert!(text.contains("FILE_SCHEMA(('IFC4'));") && text.contains("=IFCCOLUMN(") && text.contains("'Shed'"));
        assert_eq!(ifc_left_out(&out), None, "the frame's own mesh is not missing from the file");
        let with_slab = eval(&graph.replace("\"f.mesh\"", "\"slab.brep\""));
        assert!(ifc_left_out(&with_slab).unwrap().ends_with("left out: slab.brep"));

        let err = export_eval_output_bytes(&eval(MIXED), kind, StepRequirement::Auto).unwrap_err();
        assert!(err.contains("building_frame"), "{err}");
    }

    #[test]
    fn step_requirement_parses() {
        assert_eq!(StepRequirement::parse(None), Ok(StepRequirement::Auto));
        assert_eq!(StepRequirement::parse(Some("auto")), Ok(StepRequirement::Auto));
        assert_eq!(StepRequirement::parse(Some("exact")), Ok(StepRequirement::Exact));
        assert!(StepRequirement::parse(Some("nurbs")).is_err());
    }
}
