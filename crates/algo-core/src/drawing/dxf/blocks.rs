//! Block definitions, the inserts that put them in place, and their attributes.

use std::io::Write;

use glam::{DAffine2, DVec2};

use super::annotations::{DimBlock, words};
use super::{Dxf, tidy};
use crate::drawing::flat::mean_scale;
use crate::drawing::text::text_size;
use crate::drawing::{Align, AttributeDef, Block, Ink, Insert, Shape, VAlign};
use crate::error::Result;

/// A block's record and entities, ready to be written.
pub(super) struct Definition {
    pub record: u32,
    pub begin: u32,
    pub end: u32,
    pub name: String,
    pub base: DVec2,
    /// Group 70: has attributes, stands for another file, belongs to a dimension.
    pub flags: u8,
    /// The path of the file it stands for.
    pub path: String,
    pub body: Vec<u8>,
}

impl From<DimBlock> for Definition {
    fn from(b: DimBlock) -> Self {
        let DimBlock { record, begin, end, name, body } = b;
        Self { record, begin, end, name, base: DVec2::ZERO, flags: 1, path: String::new(), body }
    }
}

const HAS_ATTRIBUTES: u8 = 2;
const EXTERNAL: u8 = 4;
const OVERLAY: u8 = 8;

impl<W: Write> Dxf<'_, W> {
    /// A block's definition. `self` only gives out handles and names.
    pub(super) fn definition(&mut self, name: &str, block: &Block, dims: &mut Vec<DimBlock>) -> Result<Definition> {
        let (record, begin, end) = (self.free(), self.free(), self.free());
        let mut body = Vec::new();
        let mut flags = 0;
        let mut path = String::new();
        if let Some(link) = &block.link {
            flags |= EXTERNAL | if link.overlay { OVERLAY } else { 0 };
            path = file_path(&link.path);
        } else {
            let mut inside = Dxf::inside(&mut body, self, record);
            inside.entities(&block.drawing, block.drawing.plot_scale, dims)?;
            let names = inside.tables.layer_names(&block.drawing);
            for a in &block.attributes {
                flags |= HAS_ATTRIBUTES;
                inside.letters = block.letters_of(a);
                let layer = names.get(a.layer).map_or("0", |n| n);
                let shown = a.text(&a.default, &DAffine2::IDENTITY, false);
                inside.attribute("ATTDEF", layer, a, record, &shown, block.drawing.plot_scale)?;
            }
            self.next = inside.next;
        }
        Ok(Definition { record, begin, end, name: name.to_string(), base: block.base, flags, path, body })
    }

    pub(super) fn insert(&mut self, layer: &str, insert: &Insert, scale: f64) -> Result<()> {
        self.dictionary = self.clip(insert, scale);
        let owner = self.entity("INSERT", layer, "AcDbBlockReference")?;
        let attributes: Vec<_> = insert.attributes().filter(|_| insert.block.link.is_none()).collect();
        if !attributes.is_empty() {
            self.put(66, 1)?;
        }
        self.put(2, self.tables.block_name(&insert.block))?;
        self.at3(10, insert.at.extend(0.0))?;
        let times = if insert.on_paper { scale } else { 1.0 };
        for (code, k) in [(41, insert.scale.x), (42, insert.scale.y), (43, insert.scale.y.abs())] {
            self.num(code, k * times)?;
        }
        if insert.angle != 0.0 {
            self.put(50, format_args!("{:?}", tidy(insert.angle.to_degrees())))?;
        }
        if attributes.is_empty() {
            return Ok(());
        }
        let m = insert.transform(scale);
        let height = insert.block.drawing.plot_scale * mean_scale(&m.matrix2);
        let names = self.tables.layer_names(&insert.block.drawing);
        for (a, value) in attributes {
            self.letters = insert.block.letters_of(a);
            // What lies on layer 0 of the block goes where the insert lies.
            // One that came with a file says itself where it lies.
            let own = names.get(a.layer).filter(|n| *n != "0" || a.styled.is_some()).map_or(layer, |n| n);
            self.attribute("ATTRIB", own, a, owner, &a.text(value, &m, true), height)?;
        }
        let h = self.free();
        self.part("SEQEND", h, owner, layer, &[])
    }

    /// An attribute's definition in a block, or its value at an insert, shown as the text `shown`
    /// `scale` times bigger than on paper.
    fn attribute(&mut self, kind: &str, layer: &str, def: &AttributeDef, owner: u32, shown: &Shape, scale: f64) -> Result<()> {
        if let Shape::Styled(t) = shown {
            let h = self.free();
            let insert = (self.ink, self.pen);
            (self.ink, self.pen) = (def.ink, def.pen.unwrap_or(self.pen));
            self.part(kind, h, owner, layer, &["AcDbText"])?;
            (self.ink, self.pen) = insert;
            return self.styled_attribute(kind == "ATTDEF", def, t, &tag(&def.tag));
        }
        let Shape::Text { at, height, text, angle, align, valign } = shown else { return Ok(()) };
        let (at, height, angle) = (*at, height * scale, *angle);
        let h = self.free();
        let insert = self.ink;
        if def.ink != Ink::ByBlock {
            self.ink = def.ink;
        }
        self.part(kind, h, owner, layer, &["AcDbText"])?;
        self.ink = insert;
        let column = match align {
            Align::Left => 0,
            Align::Center => 1,
            Align::Right => 2,
        };
        let down = match valign {
            VAlign::Top => height,
            VAlign::Middle => 0.5 * height,
            VAlign::Base => 0.0,
        };
        let left = -0.5 * f64::from(column) * text_size(text).x * height * self.letters.stretch_of(text);
        let letters = self.letters.for_text(text);
        self.at3(10, (at + DVec2::from_angle(angle).rotate(DVec2::new(left, -down))).extend(0.0))?;
        self.num(40, height)?;
        self.put(1, words(text, false))?;
        if angle != 0.0 {
            self.num(50, angle.to_degrees())?;
        }
        if letters.width != 1.0 {
            self.num(41, letters.width)?;
        }
        self.put(7, self.tables.fonts.style_for(letters, text))?;
        self.put(72, column)?;
        self.at3(11, at.extend(0.0))?;
        let definition = kind == "ATTDEF";
        self.put(100, if definition { "AcDbAttributeDefinition" } else { "AcDbAttribute" })?;
        if definition {
            self.put(3, words(&def.prompt, false))?;
        }
        self.put(2, tag(&def.tag))?;
        self.put(70, def.invisible as u8)?;
        self.put(74, match valign {
            VAlign::Top => 3,
            VAlign::Middle => 2,
            VAlign::Base => 0,
        })
    }
}

/// The path of an external reference as AutoCAD writes it: backslashes, and `.\` before one that
/// starts in the drawing's own folder. Full paths of a Mac and web addresses stay as they are.
fn file_path(raw: &str) -> String {
    let raw = raw.trim();
    let path = if raw.starts_with('/') || raw.contains("://") { raw.to_string() } else { raw.replace('/', "\\") };
    let drive = path.as_bytes().get(1) == Some(&b':');
    let from_here = path.contains('\\') && !path.starts_with(['.', '\\', '/']) && !drive;
    let path = if from_here { format!(".\\{path}") } else { path };
    super::dxf_text(&path.replace('^', "^ "))
}

/// A tag as CAD programs take it: upper case, without spaces.
fn tag(raw: &str) -> String {
    let joined = raw.split_whitespace().collect::<Vec<_>>().join("_").to_uppercase();
    if joined.is_empty() { "TEXT".into() } else { super::dxf_text(&joined) }
}
