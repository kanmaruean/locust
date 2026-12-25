//! Named blocks: geometry kept once and put on a drawing any number of times, with attributes
//! (named texts filled in at each place) and links to drawings in other files.

use std::collections::HashSet;
use std::sync::Arc;

use glam::{DAffine2, DVec2};

use super::clip::Window;
use super::flat::text_under;
use super::text::text_size;
use super::{Align, Drawing, Entity, Ink, Layer, Letters, Linetype, Pen, Shape, StyledText, VAlign, bad};
use crate::error::Result;

/// A block: what it shows, and the point of it that lands where it is inserted.
///
/// Its drawing has layers of its own, matched by name with those of the drawing it is put on; what
/// lies on layer `0` takes the layer of the insert. Paper sizes in it (text heights, hatch
/// spacing) are multiplied by the block's own `plot_scale`, fixed when the block is made.
#[derive(Debug, Clone)]
pub struct Block {
    pub name: String,
    pub base: DVec2,
    pub drawing: Drawing,
    pub attributes: Vec<AttributeDef>,
    /// The file it stands for (an external reference); `drawing` is then only what it shows here.
    pub link: Option<Link>,
    /// Which piece of equipment it shows and from where, when whoever made the block knew; names alone
    /// can't always tell. Counting goes by it, and nothing that is drawn or written does.
    pub side: Option<SeenFrom>,
    /// Corners of everything it shows, attributes left out.
    corners: Option<(DVec2, DVec2)>,
}

/// One side of a piece of equipment: `SPEAKER` from its `top`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SeenFrom {
    pub of: String,
    /// One of [`super::EQUIPMENT_VIEWS`], or empty for a block that is not known to be a view.
    pub view: String,
}

/// An external reference: the file a CAD program loads in place of the block.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Link {
    /// Absolute, or relative to where the drawing is saved.
    pub path: String,
    /// Left out when the drawing is itself referenced by another.
    pub overlay: bool,
    /// One colour (an AutoCAD index) for all of it, in place of the file's own.
    pub color: Option<u8>,
    /// One line weight for all of it, in hundredths of a millimetre on paper.
    pub lineweight: Option<u16>,
}

impl Link {
    /// A layer of the file as this reference shows it.
    pub(crate) fn shown(&self, layer: &Layer) -> Layer {
        Layer {
            color: self.color.unwrap_or(layer.color),
            lineweight: self.lineweight.unwrap_or(layer.lineweight),
            ..layer.clone()
        }
    }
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
    /// Its colour: that of the insert (`ByBlock`) unless it has its own.
    pub ink: Ink,
    /// How it is written, where that is not the way of its layer.
    pub letters: Option<Letters>,
    /// Its line type and weight, where they aren't those of the insert.
    pub pen: Option<Pen>,
    pub invisible: bool,
    /// The text as a file has it, sized with the block, in place of the plain one that the fields
    /// above describe. Its values are then in the file's own letters, codes and all.
    pub styled: Option<Box<StyledText>>,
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
    /// Values by tag; an attribute without one shows its default. Of attributes that share a tag,
    /// each takes the next value with it.
    pub values: Vec<(String, String)>,
    /// Attributes that stand or look other here than the block has them: which of the block's they
    /// are, and what they are like, in the block's coordinates. Numbers past the block's are of
    /// attributes it doesn't have, and none stands for one that is not there.
    pub own: Vec<(usize, Option<AttributeDef>)>,
    /// The part of the block that shows, as the corners of an outline in the block's coordinates.
    /// One that bends inwards is only written to DXF: pictures show the whole block.
    pub clip: Option<Vec<DVec2>>,
}

impl PartialEq for Block {
    /// One and the same block is equal without a look inside: blocks used many times in each other
    /// would take forever otherwise.
    fn eq(&self, other: &Self) -> bool {
        std::ptr::eq(self, other)
            || self.name == other.name
                && self.base == other.base
                && self.link == other.link
                && self.attributes == other.attributes
                && self.drawing == other.drawing
    }
}

impl Block {
    /// A block of `drawing`, whose paper sizes are settled at its plot scale.
    pub fn new(name: impl Into<String>, base: DVec2, mut drawing: Drawing, attributes: Vec<AttributeDef>) -> Self {
        drawing.plot_scale = drawing.resolved_scale();
        let corners = drawing.bounds();
        Self { name: name.into(), base, drawing, attributes, link: None, side: None, corners }
    }

    /// How one of its attributes is written: its own way, or that of its layer.
    pub(crate) fn letters_of(&self, def: &AttributeDef) -> Letters {
        def.letters.unwrap_or_else(|| self.drawing.layers.get(def.layer).map_or_else(Letters::default, |l| l.letters))
    }

    /// The same block standing for the file at `link`.
    pub fn linked(self, link: Link) -> Self {
        Self { link: Some(link), ..self }
    }

    /// The same block, known to show a side of some equipment.
    pub fn showing(self, side: Option<SeenFrom>) -> Self {
        Self { side, ..self }
    }

    /// The middle of its lines, in its own coordinates; its base point when it has none.
    pub(super) fn middle(&self) -> DVec2 {
        self.corners.map_or(self.base, |(lo, hi)| 0.5 * (lo + hi))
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

/// The outline for [`Insert::clip`] that goes through `points`: two opposite corners of an upright
/// rectangle, or all corners of an outline that nowhere bends inwards.
pub fn clip_outline(points: &[DVec2]) -> Result<Vec<DVec2>> {
    let outline = match *points {
        [a, b] => vec![a, DVec2::new(b.x, a.y), b, DVec2::new(a.x, b.y)],
        _ => points.to_vec(),
    };
    if Window::outline(&outline).is_none() {
        return Err(bad(format!(
            "{} can't be the edge of what shows: give two opposite corners of a rectangle, or at least three corners of an outline in order that nowhere bends inwards",
            if points.len() == 1 { "1 point".into() } else { format!("{} points", points.len()) }
        )));
    }
    Ok(outline)
}

impl Insert {
    /// The block as it is, with its base point at `at`.
    pub fn new(block: Arc<Block>, at: DVec2) -> Self {
        Self { block, at, scale: DVec2::ONE, angle: 0.0, on_paper: false, values: Vec::new(), own: Vec::new(), clip: None }
    }

    /// From the block's coordinates to the drawing's, at the drawing's plot scale.
    pub fn transform(&self, plot_scale: f64) -> DAffine2 {
        let times = if self.on_paper { plot_scale } else { 1.0 };
        DAffine2::from_scale_angle_translation(self.scale * times, self.angle, self.at)
            * DAffine2::from_translation(-self.block.base)
    }

    /// What one of the block's attributes says here. Several can have the same tag, such as the lines
    /// of a room's name: the second of them has the second value with that tag, or the first when
    /// there are fewer.
    pub fn value<'a>(&'a self, def: &'a AttributeDef) -> &'a str {
        let same = |tag: &str| tag.eq_ignore_ascii_case(&def.tag);
        let before = self.block.attributes.iter().take_while(|a| !std::ptr::eq(*a, def));
        let turn = before.filter(|a| same(&a.tag)).count();
        let own = || self.values.iter().filter(|(tag, _)| same(tag)).map(|(_, value)| value);
        own().nth(turn).or_else(|| own().next()).unwrap_or(&def.default)
    }

    /// Its attributes as they are here, with what they say.
    pub(crate) fn attributes(&self) -> impl Iterator<Item = (&AttributeDef, &str)> + '_ {
        let all = &self.block.attributes;
        let value = move |n: usize| all.get(n).map_or_else(|| self.values.get(n).map_or("", |v| &v.1), |def| self.value(def));
        self.attributes_by_number().into_iter().map(move |(n, def)| (def, value(n)))
    }

    /// `words` as the block's attribute with this tag keeps them, the `turn`th of those that have it:
    /// one that came with a file can keep some letters as others.
    pub(crate) fn kept(&self, tag: &str, turn: usize, words: String) -> String {
        let def = self.block.attributes.iter().filter(|a| a.tag.eq_ignore_ascii_case(tag)).nth(turn);
        def.and_then(|d| d.styled.as_ref()).map_or(words.clone(), |t| t.saying(&words).raw)
    }

    /// Its attributes as they are here, with their places in [`Insert::all_values`].
    pub(super) fn attributes_by_number(&self) -> Vec<(usize, &AttributeDef)> {
        let all = &self.block.attributes;
        let here = |n: usize, def| self.own.iter().find(|o| o.0 == n).map_or(Some(def), |o| o.1.as_ref());
        let more = self.own.iter().filter(|o| o.0 >= all.len()).filter_map(|o| o.1.as_ref().map(|a| (o.0, a)));
        all.iter().enumerate().filter_map(|(n, def)| here(n, def).map(|a| (n, a))).chain(more).collect()
    }

    /// What its attributes say here: one value for each the block has, then those of others.
    pub(super) fn all_values(&self) -> Vec<(String, String)> {
        let all = self.block.attributes.iter().map(|a| (a.tag.clone(), self.value(a).to_string()));
        all.chain(self.values.iter().skip(self.block.attributes.len()).filter(|_| !self.own.is_empty()).cloned()).collect()
    }

    /// Those that show.
    pub(crate) fn shown(&self) -> impl Iterator<Item = (&AttributeDef, &str)> + '_ {
        self.attributes().filter(|(a, value)| !a.invisible && !value.trim().is_empty())
    }

    /// Lower and upper corners. Exact at quarter turns; at other angles the corners of the block's
    /// box are turned, which can come out a little bigger. A file that is only referenced, with
    /// nothing to show, is where it is put.
    pub(crate) fn bounds(&self, plot_scale: f64) -> Option<(DVec2, DVec2)> {
        let m = self.transform(plot_scale);
        let inside = &self.block.drawing;
        let texts = self.shown().filter_map(|(a, value)| {
            let text = a.text(value, &DAffine2::IDENTITY, false);
            text.bounds_in(inside.plot_scale, self.block.letters_of(a))
        });
        let clip = self.clip.as_ref().and_then(|c| Some((c.iter().copied().reduce(DVec2::min)?, c.iter().copied().reduce(DVec2::max)?)));
        let shows = |(lo, hi): (DVec2, DVec2)| match clip {
            Some((from, to)) => Some((lo.max(from), hi.min(to))).filter(|(lo, hi)| lo.cmple(*hi).all()),
            None => Some((lo, hi)),
        };
        self.block
            .corners
            .into_iter()
            .chain(texts)
            .filter_map(shows)
            .flat_map(|(lo, hi)| [lo, hi, DVec2::new(lo.x, hi.y), DVec2::new(hi.x, lo.y)])
            .map(|p| m.transform_point2(p))
            .map(|p| (p, p))
            .reduce(|(lo, hi), (a, b)| (lo.min(a), hi.max(b)))
            .or_else(|| self.block.link.as_ref().map(|_| (self.at, self.at)))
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
            ink: Ink::ByBlock,
            letters: None,
            pen: None,
            invisible: false,
            styled: None,
        }
    }

    /// `value` as a text, moved by `m`: beside the block's own lines where the block has it, but with
    /// `keep_readable` turned to be read from below or from the right however the block lies, unless
    /// a file says how it stands. An attribute is one line.
    pub(crate) fn text(&self, value: &str, m: &DAffine2, keep_readable: bool) -> Shape {
        if let Some(t) = &self.styled {
            return Shape::Styled(Box::new(StyledText { raw: value.into(), ..t.transformed(m) }));
        }
        let value = value.split_whitespace().collect::<Vec<_>>().join(" ");
        text_under(m, self.at, self.height, value, self.angle, self.align, self.valign, keep_readable)
    }

    /// Width and height of `value` in paper millimetres.
    pub fn size(&self, value: &str) -> DVec2 {
        text_size(value) * self.height * DVec2::new(self.letters.unwrap_or_default().stretch_of(value), 1.0)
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
        fn add(d: &Drawing, seen: &mut HashSet<*const Block>, out: &mut Vec<Arc<Block>>) {
            for e in &d.entities {
                if let Shape::Insert(i) = &e.shape
                    && seen.insert(Arc::as_ptr(&i.block))
                {
                    add(&i.block.drawing, seen, out);
                    if !out.iter().any(|b| **b == *i.block) {
                        out.push(Arc::clone(&i.block));
                    }
                }
            }
        }
        let (mut out, mut seen) = (Vec::new(), HashSet::new());
        add(self, &mut seen, &mut out);
        self.layouts.iter().for_each(|l| add(&l.sheet, &mut seen, &mut out));
        out
    }

    /// The block with this name, wherever it is used.
    pub fn block_named(&self, name: &str) -> Option<Arc<Block>> {
        self.blocks().into_iter().find(|b| b.name.eq_ignore_ascii_case(name.trim()))
    }
}
