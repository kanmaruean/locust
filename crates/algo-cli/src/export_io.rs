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

/// Export an evaluated graph's geometry to `out_path` and explicitly flush the file buffer.
/// Returns `Some("advanced_nurbs_brep")` or `Some("faceted_brep")` for STEP exports, `None` otherwise.
pub fn export_eval_output(
    eval_output: &EvalOutput,
    out_path: &Path,
    kind: ExportKind,
) -> Result<Option<&'static str>, String> {
    if let Some(parent) = out_path.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create output directory: {e}"))?;
    }
    // Collect the geometry before creating the file, so a graph without any leaves no empty file.
    let geometry = ExportGeometry::collect(eval_output, kind)?;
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
) -> Result<(Vec<u8>, Option<&'static str>), String> {
    let geometry = ExportGeometry::collect(eval_output, kind)?;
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
    fn collect(eval_output: &'a EvalOutput, kind: ExportKind) -> Result<Self, String> {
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
        Ok(Self::Mesh(eval_output.collect_merged_mesh()?))
    }

    fn write<W: Write>(&self, kind: ExportKind, writer: &mut W) -> Result<Option<&'static str>, String> {
        let fail = |e: algo_core::CoreError| format!("export failed: {e}");
        match (self, kind) {
            (Self::Breps(breps), _) => {
                write_step(breps, writer).map_err(fail)?;
                Ok(Some("advanced_nurbs_brep"))
            }
            (Self::Mesh(mesh), ExportKind::Step) => {
                write_mesh_step_faceted(mesh, writer).map_err(fail)?;
                Ok(Some("faceted_brep"))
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
        let err = export_eval_output_bytes(&out, ExportKind::Step).unwrap_err();
        assert!(err.contains("1 B-Rep solid(s) and 1 mesh(es)"), "{err}");

        // No file is left behind either.
        let path = std::env::temp_dir().join(format!("locust_mixed_step_{}.step", std::process::id()));
        let _ = fs::remove_file(&path);
        assert!(export_eval_output(&out, &path, ExportKind::Step).is_err());
        assert!(!path.exists());

        // Mesh formats still take both: the solid is tessellated next to the mesh.
        let merged = out.collect_merged_mesh().unwrap();
        let (stl, _) = export_eval_output_bytes(&out, ExportKind::Stl).unwrap();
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
        let err = export_eval_output(&eval(far), &path, ExportKind::Stl).unwrap_err();
        assert!(err.contains("STL stores 32-bit coordinates"), "{err}");
        assert!(!path.exists());
    }

    #[test]
    fn step_of_only_breps_or_only_meshes_still_works() {
        let solids = MIXED.replace(r#""outputs": ["solid.brep", "mesh.mesh"]"#, r#""outputs": ["solid.brep"]"#);
        let (_, mode) = export_eval_output_bytes(&eval(&solids), ExportKind::Step).unwrap();
        assert_eq!(mode, Some("advanced_nurbs_brep"));

        let meshes = MIXED.replace(r#""outputs": ["solid.brep", "mesh.mesh"]"#, r#""outputs": ["mesh.mesh"]"#);
        let (_, mode) = export_eval_output_bytes(&eval(&meshes), ExportKind::Step).unwrap();
        assert_eq!(mode, Some("faceted_brep"));
    }
}
