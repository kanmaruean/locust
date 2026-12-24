//! Named blocks: geometry kept once and put on a drawing any number of times, with attributes
//! (named texts filled in at each place) and links to drawings in other files.

use std::sync::Arc;

use glam::{DAffine2, DVec2};

use super::flat::text_under;
use super::text::text_size;
use super::{Align, Drawing, Entity, Layer, Linetype, Shape, VAlign};

/// A block: what it shows, and the point of it that lands where it is inserted.
///
/// Its drawing has layers of its own, matched by name with those of the drawing it is put on; what
/// lies on layer `0` takes the layer of the insert. Paper sizes in it (text heights, hatch
/// spacing) are multiplied by the block's own `plot_scale`, fixed when the block is made.
#[derive(Debug, Clone, PartialEq)]
pub struct Block {
    pub name: String,
    pub base: DVec2,
    pub drawing: Drawing,
    pub attributes: Vec<AttributeDef>,
    /// The file it stands for (an external reference); `drawing` is then only what it shows here.
    pub link: Option<Link>,
    /// Corners of everything it shows, attributes left out.
    corners: Option<(DVec2, DVec2)>,
}

/// An external reference: the file a CAD program loads in place of the block.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Link {
    /// As written to the file: absolute, or relative to where the drawing is saved.
    pub path: String,
    /// Left out when the drawing is itself referenced by another.
    pub overlay: bool,
}

/// A named text of a block, given a value where the block is inserted.
#[derive(Debug, Clone, PartialEq)]
pub struct AttributeDef {
    /// Its name: no spaces, upper case in CAD programs.
    pub tag: String,
    /// What a CAD program asks for when the block is inserted by hand.
    pub prompt: String,
    pub default: String,
    pub at: DVec2,
    /// Capital height in paper millimetres, as for [`Shape::Text`].
    pub height: f64,
    pub angle: f64,
    pub align: Align,
    pub valign: VAlign,
    /// Index into the layers of the block's drawing.
    pub layer: usize,
    pub invisible: bool,
}

/// A block put on a drawing.
#[derive(Debug, Clone, PartialEq)]
pub struct Insert {
    pub block: Arc<Block>,
    pub at: DVec2,
    /// Across and up; negative to mirror.
    pub scale: DVec2,
    /// Counterclockwise, in radians.
    pub angle: f64,
    /// Drawn in paper millimetres, `plot_scale` times bigger on the drawing: for symbols.
    pub on_paper: bool,
    /// Values by tag; an attribute without one shows its default.
    pub values: Vec<(String, String)>,
}

impl Block {
    /// A block of `drawing`, whose paper sizes are settled at its plot scale.
    pub fn new(name: impl Into<String>, base: DVec2, mut drawing: Drawing, attributes: Vec<AttributeDef>) -> Self {
        drawing.plot_scale = drawing.resolved_scale();
        let corners = drawing.bounds();
        Self { name: name.into(), base, drawing, attributes, link: None, corners }
    }

    /// The same block standing for the file at `link`.
    pub fn linked(self, link: Link) -> Self {
        Self { link: Some(link), ..self }
    }
}

/// The name a layer of a block has on the drawing it is put on: those of an external reference
/// carry its name, as CAD programs show them.
pub(crate) fn host_layer(link: Option<&str>, layer: &str) -> String {
    match link {
        Some(link) if layer != "0" => format!("{link}|{layer}"),
        _ => layer.to_string(),
    }
}

impl Insert {
    /// The block as it is, with its base point at `at`.
    pub fn new(block: Arc<Block>, at: DVec2) -> Self {
        Self { block, at, scale: DVec2::ONE, angle: 0.0, on_paper: false, values: Vec::new() }
    }

    /// From the block's coordinates to the drawing's, at the drawing's plot scale.
    pub fn transform(&self, plot_scale: f64) -> DAffine2 {
        let times = if self.on_paper { plot_scale } else { 1.0 };
        DAffine2::from_scale_angle_translation(self.scale * times, self.angle, self.at)
            * DAffine2::from_translation(-self.block.base)
    }

    /// What the attribute `tag` says here.
    pub fn value<'a>(&'a self, def: &'a AttributeDef) -> &'a str {
        self.values.iter().find(|(t, _)| t.eq_ignore_ascii_case(&def.tag)).map_or(&def.default, |(_, v)| v)
    }

    /// The attributes that show.
    pub(crate) fn shown(&self) -> impl Iterator<Item = &AttributeDef> + '_ {
        self.block.attributes.iter().filter(|a| !a.invisible && !self.value(a).trim().is_empty())
    }

    /// What `def` says here, as a text moved by `m`: beside the block's own lines where the block
    /// has it, but turned to be read from below or from the right however the block lies.
    pub(crate) fn written(&self, def: &AttributeDef, m: &DAffine2) -> Shape {
        def.text(self.value(def), m, true)
    }

    /// Lower and upper corners. Exact at quarter turns; at other angles the corners of the block's
    /// box are turned, which can come out a little bigger.
    pub(crate) fn bounds(&self, plot_scale: f64) -> Option<(DVec2, DVec2)> {
        let m = self.transform(plot_scale);
        let inside = &self.block.drawing;
        let texts = self.shown().filter_map(|a| {
            let text = a.text(self.value(a), &DAffine2::IDENTITY, false);
            text.bounds_in(inside.plot_scale, inside.stretch(a.layer))
        });
        self.block
            .corners
            .into_iter()
            .chain(texts)
            .flat_map(|(lo, hi)| [lo, hi, DVec2::new(lo.x, hi.y), DVec2::new(hi.x, lo.y)])
            .map(|p| m.transform_point2(p))
            .map(|p| (p, p))
            .reduce(|(lo, hi), (a, b)| (lo.min(a), hi.max(b)))
    }
}

impl AttributeDef {
    /// Upright text on the baseline at `at`, on the block's first layer.
    pub fn new(tag: impl Into<String>, at: DVec2, height: f64) -> Self {
        Self {
            tag: tag.into(),
            prompt: String::new(),
            default: String::new(),
            at,
            height,
            angle: 0.0,
            align: Align::Left,
            valign: VAlign::Base,
            layer: 0,
            invisible: false,
        }
    }

    /// `value` as a text, moved by `m`. An attribute is one line.
    pub(crate) fn text(&self, value: &str, m: &DAffine2, keep_readable: bool) -> Shape {
        let value = value.split_whitespace().collect::<Vec<_>>().join(" ");
        text_under(m, self.at, self.height, value, self.angle, self.align, self.valign, keep_readable)
    }

    /// Width and height of `value` in paper millimetres.
    pub fn size(&self, value: &str) -> DVec2 {
        text_size(value) * self.height
    }
}

impl Drawing {
    /// A drawing of nothing but `block`, its base point at the origin: how a block travels along
    /// a graph's wires.
    pub fn of_block(block: Arc<Block>) -> Self {
        let mut d = Self { plot_scale: block.drawing.plot_scale, ..Self::default() };
        let layer = d.layer(Layer::new("0", 7, Linetype::Continuous, 25));
        d.push(layer, Shape::Insert(Insert::new(block, DVec2::ZERO)));
        d
    }

    /// The insert a drawing consists of, when it holds nothing else.
    pub fn as_insert(&self) -> Option<&Insert> {
        match &self.entities[..] {
            [Entity { shape: Shape::Insert(i), .. }] => Some(i),
            _ => None,
        }
    }

    /// Every block used on the drawing and its sheets, those inside other blocks first, each once.
    pub fn blocks(&self) -> Vec<Arc<Block>> {
        fn add(d: &Drawing, out: &mut Vec<Arc<Block>>) {
            for e in &d.entities {
                if let Shape::Insert(i) = &e.shape
                    && !out.iter().any(|b| Arc::ptr_eq(b, &i.block))
                {
                    add(&i.block.drawing, out);
                    if !out.iter().any(|b| **b == *i.block) {
                        out.push(Arc::clone(&i.block));
                    }
                }
            }
        }
        let mut out = Vec::new();
        add(self, &mut out);
        self.layouts.iter().for_each(|l| add(&l.sheet, &mut out));
        out
    }

    /// The block with this name, wherever it is used.
    pub fn block_named(&self, name: &str) -> Option<Arc<Block>> {
        self.blocks().into_iter().find(|b| b.name.eq_ignore_ascii_case(name.trim()))
    }
}
