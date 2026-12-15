use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;

use algo_core::export::{write_glb, write_mesh_step_faceted, write_obj, write_stl_binary};
use algo_core::write_step;
use algo_graph::EvalOutput;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportKind {
    Obj,
    Stl,
    Glb,
    Step,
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
            other => Err(format!(
                "unsupported or missing export format {:?}; use obj, stl, glb, or step",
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
/// Returns what kind of STEP file was written, or `None` for the mesh formats.
pub fn export_eval_output(
    eval_output: &EvalOutput,
    out_path: &Path,
    kind: ExportKind,
    step: StepRequirement,
) -> Result<Option<StepWritten>, String> {
    if let Some(parent) = out_path.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create output directory: {e}"))?;
    }
    // Collect the geometry before creating the file, so a graph without any leaves no empty file.
    let geometry = ExportGeometry::collect(eval_output, kind, step)?;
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

/// Export an evaluated graph's geometry into memory (used by the preview window's downloads).
pub fn export_eval_output_bytes(
    eval_output: &EvalOutput,
    kind: ExportKind,
    step: StepRequirement,
) -> Result<(Vec<u8>, Option<StepWritten>), String> {
    let geometry = ExportGeometry::collect(eval_output, kind, step)?;
    let mut bytes = Vec::new();
    let mode = geometry.write(kind, &mut bytes)?;
    Ok((bytes, mode))
}

/// The geometry one export writes: exact solids for STEP when there are any, otherwise one mesh.
/// A STEP export of a graph that outputs both solids and meshes is refused, since the exact
/// file can hold only the solids and the meshes would be left out without a word.
enum ExportGeometry<'a> {
    Breps(Vec<&'a algo_core::Brep>),
    Mesh(algo_core::Mesh),
}

impl<'a> ExportGeometry<'a> {
    fn collect(eval_output: &'a EvalOutput, kind: ExportKind, step: StepRequirement) -> Result<Self, String> {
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
        assert!(export_eval_output(&out, &path, ExportKind::Step, StepRequirement::Auto).is_err());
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
        let err = export_eval_output(&eval(far), &path, ExportKind::Stl, StepRequirement::Auto).unwrap_err();
        assert!(err.contains("STL stores 32-bit coordinates"), "{err}");
        assert!(!path.exists());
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
        assert!(export_eval_output(&meshes, &path, ExportKind::Step, StepRequirement::Exact).is_err());
        assert!(!path.exists());

        // The requirement is about STEP only: mesh formats ignore it.
        let (_, none) = export_eval_output_bytes(&meshes, ExportKind::Stl, StepRequirement::Exact).unwrap();
        assert_eq!(none, None);
    }

    #[test]
    fn step_requirement_parses() {
        assert_eq!(StepRequirement::parse(None), Ok(StepRequirement::Auto));
        assert_eq!(StepRequirement::parse(Some("auto")), Ok(StepRequirement::Auto));
        assert_eq!(StepRequirement::parse(Some("exact")), Ok(StepRequirement::Exact));
        assert!(StepRequirement::parse(Some("nurbs")).is_err());
    }
}
