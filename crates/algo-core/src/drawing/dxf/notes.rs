//! Notes in DXF: an `MTEXT` with a `LEADER` for each point it is about, each naming the other, so
//! that CAD programs move the ends of the leaders with the text.

use std::io::Write;

use glam::{DVec2, DVec3};

use super::blocks::Definition;
use super::Dxf;
use crate::drawing::{Ink, LeaderEnd, Note, Shape};
use crate::error::Result;

// Handles of the block that shows a dot at the tip of a leader.
pub(super) const DOT: u32 = 0x30;
const DOT_BEGIN: u32 = 0x31;
const DOT_END: u32 = 0x32;
const DOT_SHAPE: u32 = 0x33;

/// The dot CAD programs know by this name, a quarter of an arrow's length across.
const DOT_NAME: &str = "_DotSmall";
pub(super) const DOT_ACROSS: f64 = 0.25;

impl<W: Write> Dxf<'_, W> {
    pub(super) fn note(&mut self, layer: &str, note: &Note, scale: f64) -> Result<()> {
        let laid = note.laid_out(scale, self.letters);
        let leaders: Vec<&Vec<DVec2>> = laid.leaders.iter().filter(|l| l.len() > 1).collect();
        let styled = note.given.as_ref().and_then(|g| g.text.as_ref());
        let text = (styled.is_some() || note.given.is_none() && !note.text.is_empty()).then(|| self.free());
        let handles: Vec<u32> = leaders.iter().map(|_| self.free()).collect();
        if let Some(text) = text {
            self.tied("MTEXT", text, &handles, self.owner, layer, &["AcDbMText"])?;
            match styled {
                Some(t) => self.styled_paragraph(t)?,
                None => self.mtext(laid.text_at, note.height * scale, &note.text, 0.0, (laid.align, laid.valign))?,
            }
        }

        let usual = (self.ink, self.pen);
        self.pen.lineweight = note.lineweight.or(self.pen.lineweight);
        if note.ink != Ink::ByLayer {
            self.ink = note.ink;
        }
        let style = self.tables.style_name(&Shape::Note(Box::new(note.clone())), scale, self.letters);
        for (points, h) in leaders.into_iter().zip(handles) {
            self.part("LEADER", h, self.owner, layer, &["AcDbLeader"])?;
            self.put(3, &style)?;
            // An arrowhead or a dot; straight; made with a text, or without anything; the line under
            // the text, to the left of the last point for text there.
            let (head, alone) = ((note.end != LeaderEnd::Plain) as u8, if text.is_some() { 0 } else { 3 });
            for (code, v) in [(71, head), (72, 0), (73, alone), (74, note.leftward as u8), (75, (laid.under != 0.0) as u8)] {
                self.put(code, v)?;
            }
            self.num(40, note.height * scale)?;
            self.num(41, laid.width)?;
            self.put(76, points.len())?;
            for p in points {
                self.at3(10, p.extend(0.0))?;
            }
            if let Some(text) = text {
                self.handle(340, text)?;
            }
            self.at3(211, DVec3::X)?;
            self.at3(210, DVec3::Z)?;
            self.at3(212, DVec3::ZERO)?;
            self.at3(213, DVec3::ZERO)?;
        }
        (self.ink, self.pen) = usual;
        Ok(())
    }

    /// The block of the dot, when a leader of the file ends in one.
    pub(super) fn dot_block(&self) -> Result<Option<Definition>> {
        if !self.tables.styles.iter().any(|s| s.has_dot()) {
            return Ok(None);
        }
        let mut body = Vec::new();
        let mut d = Dxf::inside(&mut body, self, DOT);
        d.ink = Ink::ByBlock;
        d.part("LWPOLYLINE", DOT_SHAPE, DOT, "0", &["AcDbPolyline"])?;
        d.put(90, 2)?;
        d.put(70, 1)?;
        // A ring half as wide as it is across has no hole.
        d.num(43, 0.5 * DOT_ACROSS)?;
        for x in [-0.25 * DOT_ACROSS, 0.25 * DOT_ACROSS] {
            d.at(10, DVec2::new(x, 0.0))?;
            d.num(42, 1.0)?;
        }
        Ok(Some(Definition {
            record: DOT,
            begin: DOT_BEGIN,
            end: DOT_END,
            name: DOT_NAME.into(),
            base: DVec2::ZERO,
            flags: 0,
            path: String::new(),
            body,
        }))
    }
}
