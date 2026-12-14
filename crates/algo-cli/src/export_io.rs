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
    let mode = geometry.write(kind, &mut writer)?;
    writer
        .flush()
        .map_err(|e| format!("failed to flush '{}': {e}", out_path.display()))?;
    Ok(mode)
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
enum ExportGeometry<'a> {
    Breps(Vec<&'a algo_core::Brep>),
    Mesh(algo_core::Mesh),
}

impl<'a> ExportGeometry<'a> {
    fn collect(eval_output: &'a EvalOutput, kind: ExportKind) -> Result<Self, String> {
        if kind == ExportKind::Step
            && let Ok(breps) = eval_output.collect_breps()
        {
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
