//! Dimension styles that came with a file, written under their own names with the values the file has,
//! so that CAD programs show and edit the dimensions as they do the office's own.

use std::io::Write;

use glam::DVec2;

use super::annotations::{Style, words};
use super::blocks::Definition;
use super::{Dxf, STYLE_STANDARD, dxf_text};
use crate::drawing::cad_style::VARIABLES;
use crate::drawing::{CadStyle, Dimension, InUse, Shape};
use crate::error::Result;

/// The variables of a style that DXF 2000 knows: not those of extension lines of one length.
fn variables() -> impl Iterator<Item = (u16, &'static str, bool)> {
    VARIABLES.into_iter().filter(|v| ![49, 290].contains(&v.0)).map(|(code, name, whole, _)| (code, name, whole))
}

/// Colours and line weights by layer have more than one number in files.
fn whole(code: u16, x: f64) -> i64 {
    match code {
        176..=178 if !(0.0..=256.0).contains(&x) => 256,
        371 | 372 if !(-3.0..=211.0).contains(&x) => -1,
        _ => x as i64,
    }
}

impl<W: Write> Dxf<'_, W> {
    /// The record of a style, or of what it does another way for one kind of dimensions.
    pub(super) fn cad_style(&mut self, handle: u32, table: u32, name: &str, style: &CadStyle, blocks: &[Definition]) -> Result<()> {
        self.record("DIMSTYLE", handle, table, "AcDbDimStyleTableRecord", name)?;
        self.put(70, 0)?;
        for (code, post) in [(3, &style.post), (4, &style.other_post)] {
            if !post.is_empty() {
                self.put(code, dxf_text(post))?;
            }
        }
        for (code, _, is_whole) in variables() {
            match style.values.get(&code) {
                None => {}
                Some(&v) if is_whole => self.put(code, whole(code, v))?,
                Some(&v) => self.num(code, v)?,
            }
        }
        let tables = self.tables;
        self.handle(340, style.text.as_ref().and_then(|t| tables.text_style_handle(t)).unwrap_or(STYLE_STANDARD))?;
        for (code, head) in &style.heads {
            let name = tables.block_name(head);
            if let Some(b) = blocks.iter().find(|b| b.name == name) {
                self.handle(*code, b.record)?;
            }
        }
        Ok(())
    }

    /// The style as the one new dimensions start with. All of its variables are there, or CAD programs
    /// would take those of the header for changes to it.
    pub(super) fn cad_header(&mut self, name: &str, style: &CadStyle) -> Result<()> {
        self.put(9, "$DIMSTYLE")?;
        self.put(2, name)?;
        for (code, name, is_whole) in variables().filter(|v| v.0 != 40) {
            self.put(9, name)?;
            if is_whole { self.put(70, whole(code, style.real(code)))? } else { self.num(40, style.real(code))? }
        }
        let tables = self.tables;
        let head = |code: u16| style.heads.get(&code).map_or("", |b| tables.block_name(b)).to_string();
        for (name, text) in [
            ("$DIMPOST", dxf_text(&style.post)),
            ("$DIMAPOST", dxf_text(&style.other_post)),
            ("$DIMBLK", head(342)),
            ("$DIMBLK1", head(343)),
            ("$DIMBLK2", head(344)),
            ("$DIMLDRBLK", head(341)),
        ] {
            self.put(9, name)?;
            self.put(1, text)?;
        }
        if let Some(text) = &style.text {
            self.put(9, "$DIMTXSTY")?;
            self.put(7, tables.text_style(text))?;
        }
        Ok(())
    }

    /// The text of a dimension in the block that shows it, as CAD programs write it there.
    pub(super) fn cad_text(&mut self, style: &CadStyle, at: DVec2, height: f64, text: &str, angle: f64) -> Result<()> {
        self.entity("MTEXT", "0", "AcDbMText")?;
        self.at3(10, at.extend(0.0))?;
        self.num(40, height)?;
        self.num(41, 0.0)?;
        self.put(71, 5)?;
        self.put(72, 1)?;
        self.put(1, format_args!("\\A1;{}", words(text, true)))?;
        let tables = self.tables;
        self.put(7, style.text.as_ref().map_or(super::STYLE_STANDARD_NAME.to_string(), |t| tables.text_style(t)))?;
        let way = if angle == 0.0 { DVec2::X } else { DVec2::from_angle(angle) };
        self.at3(11, way.extend(0.0))?;
        self.put(73, 1)?;
        self.num(44, 1.0)
    }

    /// What a dimension has another way than its style: the overall scale, and how much longer lengths
    /// are than they are drawn.
    pub(super) fn cad_overrides(&mut self, cad: InUse, kind: u8, times: f64, plot: f64) -> Result<()> {
        let style = cad.style.of_kind(kind);
        let scale = cad.scale.unwrap_or(plot);
        let mut own = Vec::new();
        if (scale - style.real(40)).abs() > 1e-9 * scale {
            own.push((40, scale));
        }
        if times != 1.0 {
            own.push((144, times * style.real(144)));
        }
        if own.is_empty() {
            return Ok(());
        }
        self.put(1001, "ACAD")?;
        self.put(1000, "DSTYLE")?;
        self.put(1002, "{")?;
        for (code, v) in own {
            self.put(1070, code)?;
            self.num(1040, v)?;
        }
        self.put(1002, "}")
    }
}

/// The style of an office a shape is drawn in.
pub(super) fn style_of(shape: &Shape) -> Option<&'static CadStyle> {
    if let Shape::Dimension(d) = shape { d.style().cad.map(|c| c.style) } else { None }
}

/// The number of the kind of dimensions one belongs to.
pub(super) fn kind_of(dim: &Dimension) -> u8 {
    match dim {
        Dimension::Linear { .. } => 0,
        Dimension::Angle { .. } => 2,
        Dimension::Round { diameter: true, .. } => 3,
        Dimension::Round { .. } => 4,
    }
}

impl Style {
    /// The records of a style of an office: its own, and those for kinds of dimensions.
    pub(super) fn records(style: &'static CadStyle) -> impl Iterator<Item = Self> {
        std::iter::once(None).chain(style.kinds.keys().copied().map(Some)).map(move |kind| Self::cad(style, kind))
    }
}
