//! What came with files, written as it came: their line types and text styles, texts with formatting
//! and polylines with a width.

use std::cell::Cell;
use std::io::Write;
use std::sync::Arc;

use super::tables::Tables;
use super::{Dxf, STYLE_STANDARD_NAME, T_LTYPE, T_STYLE, dxf_text};
use crate::drawing::{AttributeDef, Form, Linetype, OwnLines, Shape, StyledText, TextStyle, WidePath, layer_name};
use crate::error::Result;

/// `wanted`, or with a number after it where that is `taken`.
fn free_name(wanted: String, taken: impl Fn(&str) -> bool) -> String {
    let more = (2..).map(|k| format!("{wanted}_{k}"));
    std::iter::once(wanted.clone()).chain(more).find(|n| !taken(n)).unwrap_or(wanted)
}

/// Line types that came with files. They keep their names, and Locust's own of the same name get
/// others.
#[derive(Default)]
pub(super) struct OwnLineTypes {
    pub own: Vec<(&'static OwnLines, String)>,
    first: Cell<u32>,
}

impl OwnLineTypes {
    pub fn add(&mut self, linetype: Linetype) {
        let Linetype::Own(lines) = linetype else { return };
        if self.own.iter().any(|l| l.0 == lines) {
            return;
        }
        let usual = ["ByBlock", "ByLayer", "Continuous"];
        let taken = |n: &str| usual.iter().any(|u| u.eq_ignore_ascii_case(n)) || self.own.iter().any(|l| l.1.eq_ignore_ascii_case(n));
        let name = free_name(dxf_text(&layer_name(&lines.name)), taken);
        self.own.push((lines, name));
    }

    pub fn name(&self, linetype: Linetype) -> String {
        match linetype {
            Linetype::Own(lines) => self.own.iter().find(|l| l.0 == lines).map_or("Continuous", |l| &l.1).to_string(),
            Linetype::Continuous => linetype.name().to_string(),
            ours => free_name(ours.name().to_string(), |n| self.own.iter().any(|l| l.1.eq_ignore_ascii_case(n))),
        }
    }

    /// Take handles from `first` on; returns the next free one.
    pub fn number(&self, first: u32) -> u32 {
        self.first.set(first);
        first + self.own.len() as u32
    }
}

/// Text styles that came with files, and their names in this one.
#[derive(Default)]
pub(super) struct OwnStyles {
    styles: Vec<(Arc<TextStyle>, String)>,
    first: Cell<u32>,
}

impl OwnStyles {
    /// Add the styles of what a shape says.
    pub fn add(&mut self, shape: &Shape) {
        match shape {
            Shape::Styled(t) => self.style(&t.style),
            Shape::Note(n) => n.given.iter().filter_map(|g| g.text.as_ref()).for_each(|t| self.style(&t.style)),
            Shape::Dimension(d) => {
                let style = d.style().cad.map(|c| c.style);
                let all = style.into_iter().flat_map(|s| std::iter::once(s).chain(s.kinds.values()));
                all.filter_map(|s| s.text.as_ref()).for_each(|t| self.style(t));
            }
            Shape::Insert(i) => {
                let all = i.block.attributes.iter().chain(i.own.iter().filter_map(|o| o.1.as_ref()));
                all.filter_map(|a| a.styled.as_ref()).for_each(|t| self.style(&t.style));
            }
            _ => {}
        }
    }

    fn style(&mut self, style: &Arc<TextStyle>) {
        if self.styles.iter().any(|s| Arc::ptr_eq(&s.0, style) || s.0 == *style) {
            return;
        }
        // The usual style is Locust's; a file's own of that name is another.
        let taken = |n: &str| n.eq_ignore_ascii_case(STYLE_STANDARD_NAME) || self.styles.iter().any(|s| s.1.eq_ignore_ascii_case(n));
        let name = free_name(dxf_text(&layer_name(&style.name)), taken);
        self.styles.push((Arc::clone(style), name));
    }

    pub fn names(&self) -> Vec<String> {
        self.styles.iter().map(|s| s.1.clone()).collect()
    }

    pub fn len(&self) -> usize {
        self.styles.len()
    }

    pub fn handle(&self, style: &Arc<TextStyle>) -> Option<u32> {
        self.styles.iter().position(|s| s.0 == *style).map(|i| self.first.get() + i as u32)
    }

    pub fn name(&self, style: &Arc<TextStyle>) -> &str {
        self.styles.iter().find(|s| s.0 == *style).map_or(STYLE_STANDARD_NAME, |s| &s.1)
    }

    /// Take handles from `first` on; returns the next free one.
    pub fn number(&self, first: u32) -> u32 {
        self.first.set(first);
        first + self.len() as u32
    }
}

/// A text of a file, with letters that aren't ASCII as DXF 2000 has them. Its codes stay.
fn raw(text: &str) -> String {
    dxf_text(text)
}

impl<W: Write> Dxf<'_, W> {
    /// The records of the line types that came with files.
    pub(super) fn own_lines(&mut self) -> Result<()> {
        let tables: &Tables = self.tables;
        for ((lines, name), handle) in tables.lines.own.iter().zip(tables.lines.first.get()..) {
            self.record("LTYPE", handle, T_LTYPE, "AcDbLinetypeTableRecord", name)?;
            self.put(70, 0)?;
            self.put(3, dxf_text(&lines.about))?;
            self.put(72, 65)?;
            self.put(73, lines.pattern.len())?;
            self.num(40, lines.pattern.iter().map(|x| x.abs()).sum())?;
            for &x in &lines.pattern {
                self.num(49, x)?;
                self.put(74, 0)?;
            }
        }
        Ok(())
    }

    /// The records of the text styles that came with files.
    pub(super) fn own_styles(&mut self) -> Result<()> {
        let tables: &Tables = self.tables;
        for ((s, name), handle) in tables.own.styles.iter().zip(tables.own.first.get()..) {
            self.record("STYLE", handle, T_STYLE, "AcDbTextStyleTableRecord", name)?;
            self.put(70, s.flags[0] & 4)?;
            for (code, v) in [(40, s.height), (41, s.width), (50, s.oblique)] {
                self.num(code, v)?;
            }
            self.put(71, s.flags[1] & 6)?;
            self.num(42, if s.height > 0.0 { s.height } else { 2.5 })?;
            self.put(3, dxf_text(&s.font))?;
            self.put(4, dxf_text(&s.big_font))?;
            if let Some((family, kind)) = &s.family {
                self.put(1001, "ACAD")?;
                self.put(1000, dxf_text(family))?;
                self.put(1071, kind)?;
            }
        }
        Ok(())
    }

    /// A text with its formatting as an entity of its own.
    pub(super) fn styled(&mut self, layer: &str, text: &StyledText) -> Result<()> {
        if text.is_paragraph() {
            self.entity("MTEXT", layer, "AcDbMText")?;
            return self.styled_paragraph(text);
        }
        self.entity("TEXT", layer, "AcDbText")?;
        let up = self.styled_line(text)?;
        self.put(100, "AcDbText")?;
        self.put(73, up)
    }

    /// What an `MTEXT` says, after its start.
    pub(super) fn styled_paragraph(&mut self, text: &StyledText) -> Result<()> {
        let Form::Paragraph { width, place, spacing, .. } = text.form else { return Ok(()) };
        self.at3(10, text.at.extend(0.0))?;
        self.num(40, text.height)?;
        self.num(41, width)?;
        self.put(71, place)?;
        self.put(72, 1)?;
        // Long text goes in pieces of up to 250 characters. A letter's code (`\U+0E01`) stays in one.
        let mut piece = String::new();
        for c in text.raw.chars() {
            let next = raw(c.encode_utf8(&mut [0; 4]));
            if piece.len() + next.len() > 250 {
                self.put(3, &piece)?;
                piece.clear();
            }
            piece += &next;
        }
        self.put(1, piece)?;
        let tables: &Tables = self.tables;
        self.put(7, tables.own.name(&text.style))?;
        self.num(50, text.angle.to_degrees())?;
        self.put(73, spacing.0)?;
        self.num(44, spacing.1)
    }

    /// The groups all texts of one line have, attributes too; returns how it stands on its point,
    /// which they have under codes of their own.
    pub(super) fn styled_line(&mut self, text: &StyledText) -> Result<i64> {
        let Form::Line { to, across, up, width, oblique, drawn } = text.form else { return Ok(0) };
        self.at3(10, text.at.extend(0.0))?;
        self.num(40, text.height)?;
        self.put(1, raw(&text.raw))?;
        if text.angle != 0.0 {
            self.num(50, text.angle.to_degrees())?;
        }
        self.num(41, width)?;
        if oblique != 0.0 {
            self.num(51, oblique)?;
        }
        let tables: &Tables = self.tables;
        self.put(7, tables.own.name(&text.style))?;
        if drawn != 0 {
            self.put(71, drawn)?;
        }
        self.put(72, across)?;
        if let Some(p) = to {
            self.at3(11, p.extend(0.0))?;
        }
        Ok(up)
    }

    /// The same for an attribute, with the rest of what makes it one.
    pub(super) fn styled_attribute(&mut self, definition: bool, def: &AttributeDef, text: &StyledText, tag: &str) -> Result<()> {
        let up = self.styled_line(text)?;
        self.put(100, if definition { "AcDbAttributeDefinition" } else { "AcDbAttribute" })?;
        if definition {
            self.put(3, dxf_text(&def.prompt))?;
        }
        self.put(2, tag)?;
        self.put(70, def.invisible as u8)?;
        self.put(74, up)
    }

    pub(super) fn wide(&mut self, layer: &str, wide: &WidePath) -> Result<()> {
        self.entity("LWPOLYLINE", layer, "AcDbPolyline")?;
        self.put(90, wide.corners.len())?;
        self.put(70, wide.closed as u8)?;
        let first = wide.corners.first().map_or([0.0; 2], |c| c.widths);
        let even = first[0] == first[1] && wide.corners.iter().all(|c| c.widths == first);
        if even {
            self.num(43, first[0])?;
        }
        for c in &wide.corners {
            self.at(10, c.at)?;
            if !even {
                self.num(40, c.widths[0])?;
                self.num(41, c.widths[1])?;
            }
            if c.bulge != 0.0 {
                self.bulge(c.bulge)?;
            }
        }
        Ok(())
    }
}
