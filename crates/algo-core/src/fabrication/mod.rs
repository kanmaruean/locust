//! From a design to the workshop: a list of the members to cut, with lengths and weights
//! (`members.rs`), and panels laid flat, labelled and nested on sheets of material (`panels.rs`,
//! with the packing in `nest.rs`).
//!
//! Lists are CSV text with units in the column names. Labels on drawings are made of lines
//! (`lettering.rs`), not text entities: they keep their size on the part whatever the plot scale,
//! and a machine can engrave them as they are.

mod lettering;
mod members;
mod nest;
mod panels;
#[cfg(test)]
mod tests;

pub use members::{MemberPart, MemberParts, member_parts};
pub use nest::Turning;
pub use panels::{CuttingJob, CuttingPlan, CuttingSpec, PanelResult, PanelStock, SheetUse, plan_cutting};

use glam::DVec2;

use crate::drawing::{Layer, Linetype, Path, Shape};
use crate::error::CoreError;

fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Rows of cells as CSV, quoted where a cell needs it (RFC 4180).
pub(crate) fn csv(header: &[&str], rows: impl IntoIterator<Item = Vec<String>>) -> String {
    let cell = |c: &str| {
        if c.contains([',', '"', '\n', '\r']) || c.trim() != c { format!("\"{}\"", c.replace('"', "\"\"")) } else { c.to_string() }
    };
    let line = |cells: Vec<String>| cells.join(",") + "\n";
    let mut out = line(header.iter().map(|h| cell(h)).collect());
    for row in rows {
        debug_assert_eq!(row.len(), header.len());
        out += &line(row.iter().map(|c| cell(c)).collect());
    }
    out
}

fn layer(name: &str, color: u8, linetype: Linetype) -> Layer {
    Layer::new(name, color, linetype, 25)
}

fn closed_path(points: impl IntoIterator<Item = DVec2>) -> Shape {
    Shape::Path(Path { vertices: points.into_iter().map(|p| (p, 0.0)).collect(), closed: true })
}
