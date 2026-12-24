//! Reading DXF files, text and binary, from release 12 to today, as drawings: a copy of a floor
//! plan to show where its DWG is referenced, or blocks to put on a drawing.
//!
//! Everything comes in as seen from the top, in millimetres. Blocks stay blocks, each made once
//! and shared. Dimensions, tables and leaders come in as the lines and text they show. What
//! Locust has no shape for is left out and counted in the notes.
//!
//! Files are not trusted: blocks that hold themselves, impossible numbers and blocks inside blocks
//! that multiply into millions of shapes are left out with a note, never followed.

mod build;
mod clear;
mod clips;
mod curves;
mod dimstyles;
mod exact;
mod hatch;
mod leaders;
mod letters;
mod notes;
mod outlines;
mod pairs;
mod preview;
mod sheets;
mod tables;
mod texts;

use std::sync::Arc;

use glam::DVec2;

use super::{Block, Drawing};
use crate::error::{CoreError, Result};
use build::{Build, File};
use letters::Letters;
pub(super) use letters::{coded, key_for_thai, thai_from_keys, thai_in_western};
use pairs::Pair;
pub use sheets::{DxfSheet, SheetOptions, read_dxf_sheet};
use tables::Tables;

/// What was read from a file.
#[derive(Debug, Clone)]
pub struct DxfImport {
    /// The model: what lies on paper sheets is left out.
    pub drawing: Drawing,
    /// Every named block of the file, in its order, put on the drawing or not; then the variants of
    /// dynamic blocks that are used.
    pub blocks: Vec<Arc<Block>>,
    /// What was left out or came in as something else, and what else is worth knowing.
    pub notes: Vec<String>,
    /// The program's version the file is for, such as `AutoCAD 2018 (AC1032)`.
    pub version: String,
    /// The name of the unit its numbers were taken in, and how many millimetres that is.
    pub unit: &'static str,
    pub mm_per_unit: f64,
    /// Whether the file itself says its unit.
    pub unit_known: bool,
    /// The point of the file that lands where it is referenced (`$INSBASE`), in millimetres.
    pub base: DVec2,
}

/// How to read a file.
#[derive(Debug, Clone, PartialEq)]
pub struct DxfOptions {
    /// The unit of the file's numbers, one of [`UNITS`]; `None` goes by the file, and takes
    /// millimetres where it doesn't say.
    pub unit: Option<&'static str>,
    /// Makes everything this much bigger, after the unit.
    pub scale: f64,
    /// Only what lies on these layers, all when empty; `*` stands for any letters.
    pub layers: Vec<String>,
    /// Not what lies on these.
    pub skip_layers: Vec<String>,
    /// Also what CAD programs show only at the scales it was made for.
    pub annotative: bool,
}

impl Default for DxfOptions {
    fn default() -> Self {
        Self { unit: None, scale: 1.0, layers: Vec::new(), skip_layers: Vec::new(), annotative: true }
    }
}

/// Units by their number in `$INSUNITS`, with their name and size in millimetres.
pub const UNITS: [(i64, &str, f64); 14] = [
    (4, "mm", 1.0),
    (5, "cm", 10.0),
    (6, "m", 1000.0),
    (1, "inch", 25.4),
    (2, "foot", 304.8),
    (3, "mile", 1_609_344.0),
    (7, "km", 1e6),
    (8, "microinch", 2.54e-5),
    (9, "mil", 0.0254),
    (10, "yard", 914.4),
    (13, "micron", 1e-3),
    (14, "dm", 100.0),
    (15, "dam", 1e4),
    (21, "US survey foot", 1_200_000.0 / 3937.0),
];

const VERSIONS: [(&str, &str); 9] = [
    ("AC1006", "release 10"),
    ("AC1009", "release 12"),
    ("AC1012", "release 13"),
    ("AC1014", "release 14"),
    ("AC1015", "2000"),
    ("AC1018", "2004"),
    ("AC1021", "2007"),
    ("AC1024", "2010"),
    ("AC1027", "2013"),
];

fn cannot(why: impl std::fmt::Display) -> CoreError {
    CoreError::InvalidParameter(format!("cannot read the DXF file: {why}"))
}

/// What the letters of a file are, all its tables, and which release it is for.
fn opened<'a>(sections: &pairs::Sections<'a>) -> (Letters, Tables<'a>, String) {
    let version = String::from_utf8_lossy(tables::header_text(sections, b"$ACADVER")).to_uppercase();
    let page = String::from_utf8_lossy(tables::header_text(sections, b"$DWGCODEPAGE")).into_owned();
    let all = [&sections.tables, &sections.blocks, &sections.entities, &sections.objects];
    let letters = Letters::of(&version, &page, all.into_iter().flatten().map(Pair::text));
    let tables = Tables::of(sections, &letters);
    let named = VERSIONS.iter().find(|v| v.0 == version).map_or("2018", |v| v.1);
    let version = match version.as_str() {
        "" => "an unknown version".to_string(),
        v if v > "AC1032" => format!("AutoCAD ({v})"),
        v => format!("AutoCAD {named} ({v})"),
    };
    (letters, tables, version)
}

/// Read a DXF file in its own unit, taking millimetres where it names none.
pub fn read_dxf(bytes: &[u8]) -> Result<DxfImport> {
    read_dxf_with(bytes, &DxfOptions::default())
}

/// Read a DXF file.
pub fn read_dxf_with(bytes: &[u8], options: &DxfOptions) -> Result<DxfImport> {
    if !(options.scale.is_finite() && options.scale > 0.0) {
        return Err(CoreError::InvalidParameter(format!("scale must be a number above 0, got {}", options.scale)));
    }
    let sections = pairs::read(bytes)?;
    let (letters, tables, version) = opened(&sections);

    let given = tables.number("$INSUNITS").and_then(|n| UNITS.iter().find(|u| u.0 == n as i64));
    let asked = options.unit.and_then(|name| UNITS.iter().find(|u| u.1 == name));
    let &(_, unit, mm_per_unit) = asked.or(given).unwrap_or(&UNITS[0]);
    let base = tables.point("$INSBASE").map_or(DVec2::ZERO, DVec2::from_array) * mm_per_unit * options.scale;

    let file = File::of(&sections, &letters, &tables);
    let mut build = Build::new(&file, letters, tables, mm_per_unit * options.scale, options);
    let (mut drawing, blocks) = build.all();
    drawing.dim_styles = build.dim_styles();
    let base = if base.is_finite() { base } else { DVec2::ZERO };
    Ok(DxfImport { drawing, blocks, notes: build.notes.lines(), version, unit, mm_per_unit, unit_known: given.is_some(), base })
}

#[cfg(test)]
mod sheet_tests;
#[cfg(test)]
mod tests;
