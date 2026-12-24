//! Block definitions, the inserts that put them in place, and their attributes.

use std::io::Write;

use glam::DVec2;

use super::annotations::{DimBlock, words};
use super::{Dxf, STYLE_STANDARD_NAME, tidy};
use crate::drawing::flat::mean_scale;
use crate::drawing::text::text_size;
use crate::drawing::{Align, AttributeDef, Block, Ink, Insert, VAlign};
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
                let layer = names.get(a.layer).map_or("0", |n| n);
                inside.attribute("ATTDEF", layer, a, &a.default, record, a.at, a.height * block.drawing.plot_scale, a.angle)?;
            }
            self.next = inside.next;
        }
        Ok(Definition { record, begin, end, name: name.to_string(), base: block.base, flags, path, body })
    }

    pub(super) fn insert(&mut self, layer: &str, insert: &Insert, scale: f64) -> Result<()> {
        let owner = self.entity("INSERT", layer, "AcDbBlockReference")?;
        let attributes = if insert.block.link.is_some() { &[][..] } else { &insert.block.attributes[..] };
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
        for a in attributes {
            let along = m.transform_vector2(DVec2::from_angle(a.angle));
            let at = m.transform_point2(a.at);
            self.attribute("ATTRIB", layer, a, insert.value(a), owner, at, a.height * height, along.to_angle())?;
        }
        let h = self.free();
        self.part("SEQEND", h, owner, layer, &[])
    }

    /// An attribute's definition in a block, or its value at an insert.
    #[allow(clippy::too_many_arguments)]
    fn attribute(
        &mut self,
        kind: &str,
        layer: &str,
        def: &AttributeDef,
        text: &str,
        owner: u32,
        at: DVec2,
        height: f64,
        angle: f64,
    ) -> Result<()> {
        let h = self.free();
        let insert = self.ink;
        if def.ink != Ink::ByBlock {
            self.ink = def.ink;
        }
        self.part(kind, h, owner, layer, &["AcDbText"])?;
        self.ink = insert;
        // An attribute is one line of text.
        let text = text.split_whitespace().collect::<Vec<_>>().join(" ");
        let column = match def.align {
            Align::Left => 0,
            Align::Center => 1,
            Align::Right => 2,
        };
        let down = match def.valign {
            VAlign::Top => height,
            VAlign::Middle => 0.5 * height,
            VAlign::Base => 0.0,
        };
        let left = -0.5 * f64::from(column) * text_size(&text).x * height;
        self.at3(10, (at + DVec2::from_angle(angle).rotate(DVec2::new(left, -down))).extend(0.0))?;
        self.num(40, height)?;
        self.put(1, words(&text, false))?;
        if angle != 0.0 {
            self.num(50, angle.to_degrees())?;
        }
        self.put(7, STYLE_STANDARD_NAME)?;
        self.put(72, column)?;
        self.at3(11, at.extend(0.0))?;
        let definition = kind == "ATTDEF";
        self.put(100, if definition { "AcDbAttributeDefinition" } else { "AcDbAttribute" })?;
        if definition {
            self.put(3, words(&def.prompt, false))?;
        }
        self.put(2, tag(&def.tag))?;
        self.put(70, def.invisible as u8)?;
        self.put(74, match def.valign {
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
