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

    match kind {
        ExportKind::Step => {
            if let Ok(breps) = eval_output.collect_breps() {
                let file = File::create(out_path)
                    .map_err(|e| format!("failed to create '{}': {e}", out_path.display()))?;
                let mut writer = BufWriter::new(file);
                write_step(&breps, &mut writer).map_err(|e| format!("export failed: {e}"))?;
                writer
                    .flush()
                    .map_err(|e| format!("failed to flush '{}': {e}", out_path.display()))?;
                Ok(Some("advanced_nurbs_brep"))
            } else {
                let mesh = eval_output.collect_merged_mesh()?;
                let file = File::create(out_path)
                    .map_err(|e| format!("failed to create '{}': {e}", out_path.display()))?;
                let mut writer = BufWriter::new(file);
                write_mesh_step_faceted(&mesh, &mut writer)
                    .map_err(|e| format!("export failed: {e}"))?;
                writer
                    .flush()
                    .map_err(|e| format!("failed to flush '{}': {e}", out_path.display()))?;
                Ok(Some("faceted_brep"))
            }
        }
        ExportKind::Obj | ExportKind::Stl | ExportKind::Glb => {
            let mesh = eval_output.collect_merged_mesh()?;
            let file = File::create(out_path)
                .map_err(|e| format!("failed to create '{}': {e}", out_path.display()))?;
            let mut writer = BufWriter::new(file);
            let res = match kind {
                ExportKind::Obj => write_obj(&mesh, &mut writer),
                ExportKind::Stl => write_stl_binary(&mesh, &mut writer),
                ExportKind::Glb => write_glb(&mesh, &mut writer),
                ExportKind::Step => unreachable!(),
            };
            res.map_err(|e| format!("export failed: {e}"))?;
            writer
                .flush()
                .map_err(|e| format!("failed to flush '{}': {e}", out_path.display()))?;
            Ok(None)
        }
    }
}
