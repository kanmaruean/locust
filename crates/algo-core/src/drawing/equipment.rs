//! Equipment as blocks: one block for each side of a 3D model, any drawing as a block, and
//! blocks put in place with the values of their attributes.

use std::sync::Arc;

use glam::{DVec2, DVec3};

use super::text::LINE_PITCH;
use super::{
    Align, AttributeDef, Block, Drawing, Entity, Ink, Insert, Layer, Linetype, SeenFrom, Shape, Source, VAlign, ViewFrame, ViewSpec, bad,
    check_text_height, layer_name, view_drawing,
};
use crate::error::Result;

/// The point of a block that lands where it is inserted, in the block's own coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BasePoint {
    /// Where it is already.
    Keep,
    /// The middle of its lines, texts left out.
    Center,
    /// The middle of their lower edge.
    Bottom,
    LowerLeft,
    At(DVec2),
}

impl BasePoint {
    pub const NAMES: [(&str, Self); 4] =
        [("keep", Self::Keep), ("center", Self::Center), ("bottom", Self::Bottom), ("lower_left", Self::LowerLeft)];

    fn of(self, drawing: &Drawing, now: DVec2) -> DVec2 {
        let Some((lo, hi)) = drawing.geometry_bounds().or_else(|| drawing.bounds()) else { return now };
        match self {
            Self::Keep => now,
            Self::Center => 0.5 * (lo + hi),
            Self::Bottom => DVec2::new(0.5 * (lo.x + hi.x), lo.y),
            Self::LowerLeft => lo,
            Self::At(p) => p,
        }
    }
}

/// Where the attributes of a block stand, clear of its lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TagSide {
    Below,
    Above,
    Left,
    Right,
    /// In the middle, for blocks with room inside.
    Center,
}

/// The attributes of a block: named texts, one under another on one side of it.
#[derive(Debug, Clone, PartialEq)]
pub struct Tags {
    pub tags: Vec<String>,
    /// What each says until an insert says something else.
    pub values: Vec<String>,
    /// Names of those kept as data and not drawn; `*` stands for any letters.
    pub hidden: Vec<String>,
    pub side: TagSide,
    /// Capital height in paper millimetres.
    pub height: f64,
}

/// An attribute's name as CAD programs take it: upper case, in one word.
fn tag_name(raw: &str) -> String {
    raw.split_whitespace().collect::<Vec<_>>().join("_").to_uppercase()
}

impl Tags {
    /// The attributes for a block whose lines `drawing` holds, on layer `layer` of it.
    fn attributes(&self, drawing: &Drawing, layer: usize) -> Result<Vec<AttributeDef>> {
        let names: Vec<String> = self.tags.iter().map(|t| tag_name(t)).collect();
        for (i, name) in names.iter().enumerate() {
            if name.is_empty() {
                return Err(bad("an attribute needs a name in `tags`, such as `ID` or `MODEL`"));
            }
            if names[..i].contains(name) {
                return Err(bad(format!("`tags` has {name} twice; every attribute of a block needs a name of its own")));
            }
        }
        if self.values.len() > names.len() {
            return Err(bad(format!("{} values for {} tag(s); give one per tag at most", self.values.len(), names.len())));
        }
        if names.is_empty() {
            return Ok(Vec::new());
        }
        check_text_height(self.height)?;
        let scale = drawing.plot_scale;
        let hidden = |name: &str| self.hidden.iter().any(|p| super::matches_name(&tag_name(p), name));
        let shown = names.iter().filter(|n| !hidden(n)).count();
        let (lo, hi) = drawing.bounds().unwrap_or_default();
        let (gap, step) = (0.8 * self.height * scale, LINE_PITCH * self.height * scale);
        // From the first line down; `top` is the top of its letters.
        let tall = self.height * scale + step * shown.saturating_sub(1) as f64;
        let middle = 0.5 * (lo + hi);
        let (x, align) = match self.side {
            TagSide::Left => (lo.x - gap, Align::Right),
            TagSide::Right => (hi.x + gap, Align::Left),
            _ => (middle.x, Align::Center),
        };
        let top = match self.side {
            TagSide::Below => lo.y - gap,
            TagSide::Above => hi.y + gap + tall,
            _ => middle.y + 0.5 * tall,
        };
        let mut line = 0;
        Ok(names
            .iter()
            .enumerate()
            .map(|(i, name)| {
                let invisible = hidden(name);
                let at = DVec2::new(x, top - step * line as f64);
                line += !invisible as usize;
                AttributeDef {
                    prompt: name.clone(),
                    default: self.values.get(i).cloned().unwrap_or_default(),
                    align,
                    valign: VAlign::Top,
                    layer,
                    invisible,
                    ..AttributeDef::new(name.clone(), at, self.height)
                }
            })
            .collect())
    }
}

/// A model to make blocks of.
#[derive(Debug, Clone)]
pub struct Equipment {
    /// Goes before the side in the names of the blocks: `SPEAKER` gives `SPEAKER-TOP`.
    pub name: String,
    /// The point of the model that is the insertion point in every view.
    pub base: DVec3,
    pub hidden_lines: bool,
    pub crease_deg: f64,
    /// The layer the blocks go on. Their lines lie on layer 0 and are drawn "by block", so they take the
    /// colour the block is put in, and the layer's weight.
    pub layer: Layer,
    pub tags: Tags,
    /// The scale text and dashes are sized for.
    pub plot_scale: f64,
}

/// The sides of a model blocks can be made of. `side` is what is seen from the right, from +x.
pub const EQUIPMENT_VIEWS: [&str; 7] = ["top", "front", "side", "back", "left", "right", "bottom"];

/// The layer a block's visible lines lie on, which takes the look of the layer it is put on.
fn zero() -> Layer {
    Layer::new("0", 7, Linetype::Continuous, 25)
}

fn tag_layer(drawing: &mut Drawing, layer: &str) -> usize {
    drawing.layer(Layer::new(format!("{layer}-TAGS"), 7, Linetype::Continuous, 18))
}

fn check_scale(scale: f64) -> Result<()> {
    if (1e-6..=1e6).contains(&scale) { Ok(()) } else { Err(bad(format!("plot_scale must be more than 0 (50 for 1:50), got {scale}"))) }
}

fn check_name(name: &str) -> Result<String> {
    if name.trim().is_empty() { Err(bad("a block needs a `name`, such as `SPEAKER`")) } else { Ok(layer_name(name)) }
}

impl Equipment {
    /// The block of the model seen from `view`, one of [`EQUIPMENT_VIEWS`], on its layer. After
    /// the name of the equipment goes `suffix`, or `-` and the view.
    pub fn block(&self, sources: &[Source], view: &str, suffix: Option<&str>) -> Result<Drawing> {
        let view = view.trim().to_ascii_lowercase();
        check_name(&self.name)?;
        let name = layer_name(&format!("{}{}", self.name.trim(), suffix.map_or(format!("-{}", view.to_uppercase()), str::to_string)));
        check_scale(self.plot_scale)?;
        if !EQUIPMENT_VIEWS.contains(&&*view) {
            return Err(bad(format!("unknown view '{view}'; use {}", EQUIPMENT_VIEWS.join(", "))));
        }
        let frame = ViewFrame::named(if view == "side" { "right" } else { &view })?;
        let spec = ViewSpec { frame, hidden: self.hidden_lines, crease_deg: self.crease_deg, prefixes: vec![] };
        let seen = view_drawing(sources, &spec)?;
        let layer = layer_name(&self.layer.name);
        let mut d = Drawing { plot_scale: self.plot_scale, ..Drawing::default() };
        let lines = d.layer(zero());
        for e in seen.entities {
            let on = match seen.layers[e.layer].linetype {
                Linetype::Continuous => lines,
                _ => d.layer(Layer { name: format!("{layer}-HIDDEN"), ..seen.layers[e.layer].clone() }),
            };
            let ink = if on == lines { Ink::ByBlock } else { e.ink };
            d.entities.push(Entity { layer: on, ink, ..e });
        }
        let attributes = if self.tags.tags.is_empty() {
            Vec::new()
        } else {
            let on = tag_layer(&mut d, &layer);
            self.tags.attributes(&d, on)?
        };
        let side = SeenFrom { of: layer_name(&self.name), view };
        let block = Block::new(name, frame.flat(self.base), d, attributes).showing(Some(side));
        Ok(Drawing::carrying(Insert::new(Arc::new(block), DVec2::ZERO), Layer { name: layer, ..self.layer.clone() }))
    }
}

/// Where blocks go; every list is one item per point, the last of a shorter one repeating.
#[derive(Debug, Clone, Default)]
pub struct Placing {
    pub points: Vec<DVec2>,
    /// Counterclockwise, in degrees.
    pub angles_deg: Vec<f64>,
    pub scales: Vec<f64>,
    /// Mirrored left to right, before turning.
    pub mirror: Vec<bool>,
    /// The layer they go on, or that of each block.
    pub layer: Option<String>,
    /// The colour of what the block draws in the colour it is put in. A layer that is new gets it,
    /// and on one that has another colour it is the block's own.
    pub color: Option<u8>,
    pub on_paper: bool,
    /// What the attributes say, such as `ID=SP-01; MODEL=X12`: none, one line for all, or one
    /// per point.
    pub values: Vec<String>,
}

/// The values in a line such as `ID=SP-01; MODEL=X12`, by the tags of `block`. A value without a
/// tag at its start is that of the first attribute, and one with a `;` in it goes on after it.
fn read_values(line: &str, block: &Block) -> Result<Vec<(String, String)>> {
    let known = &block.attributes;
    let mut out: Vec<(String, String)> = Vec::new();
    for (i, piece) in line.split([';', '\n']).enumerate() {
        let (tag, value) = match (piece.split_once('='), known.first(), out.last_mut()) {
            (Some((tag, value)), ..) => (tag_name(tag), value.trim()),
            (None, ..) if piece.trim().is_empty() => continue,
            (None, Some(first), _) if i == 0 => (first.tag.clone(), piece.trim()),
            (None, _, Some(last)) => {
                last.1 += &format!("; {}", piece.trim());
                continue;
            }
            _ => (String::new(), piece.trim()),
        };
        let Some(def) = known.iter().find(|a| a.tag.eq_ignore_ascii_case(&tag)) else {
            let names: Vec<&str> = known.iter().map(|a| a.tag.as_str()).collect();
            return Err(bad(match &names[..] {
                [] => format!("block {} has no attributes to give a value; name some in `tags` where it is made", block.name),
                names => format!("block {} has no attribute '{tag}'; it has {}. Write values as `{}=...`", block.name, names.join(", "), names[0]),
            }));
        };
        out.push((def.tag.clone(), value.to_string()));
    }
    Ok(out)
}

fn nth<T: Clone>(list: &[T], i: usize, usual: T) -> T {
    list.get(i).or(list.last()).cloned().unwrap_or(usual)
}

impl Drawing {
    /// A drawing of nothing but `insert`, on `layer`: how a block travels along a graph's wires.
    pub fn carrying(insert: Insert, layer: Layer) -> Self {
        let mut d = Self { plot_scale: insert.block.drawing.plot_scale, ..Self::default() };
        let layer = d.layer(layer);
        d.push(layer, Shape::Insert(insert));
        d
    }

    /// The drawing as a block, on layer 0. Its sheets are left out. A `plot_scale` of zero sizes
    /// its text and dashes for the scale the drawing has.
    pub fn to_block(&self, name: &str, base: BasePoint, tags: &Tags, plot_scale: f64) -> Result<Drawing> {
        let name = check_name(name)?;
        self.check()?;
        if self.entities.is_empty() && tags.tags.is_empty() {
            return Err(bad(format!("block {name} would be empty: nothing is drawn on `drawing`")));
        }
        let mut d = Drawing {
            layers: self.layers.clone(),
            entities: self.entities.clone(),
            plot_scale: self.plot_scale,
            ..Drawing::default()
        };
        if plot_scale != 0.0 {
            check_scale(plot_scale)?;
            d.plot_scale = plot_scale;
        }
        d.plot_scale = d.resolved_scale();
        let base = base.of(&d, DVec2::ZERO);
        let attributes = if tags.tags.is_empty() {
            Vec::new()
        } else {
            let on = tag_layer(&mut d, &name);
            tags.attributes(&d, on)?
        };
        Ok(Drawing::carrying(Insert::new(Arc::new(Block::new(name, base, d, attributes)), DVec2::ZERO), zero()))
    }

    /// Put blocks on the drawing: one for all points, or one per point. Each is a drawing of
    /// nothing but one insert, whose own scale, angle and values are kept.
    pub fn place_blocks(&mut self, blocks: &[&Drawing], put: &Placing) -> Result<()> {
        let count = put.points.len();
        for (many, port) in [
            (blocks.len(), "block"),
            (put.angles_deg.len(), "angles_deg"),
            (put.scales.len(), "scales"),
            (put.mirror.len(), "mirror"),
        ] {
            if many > count.max(1) {
                return Err(bad(format!("{many} items in `{port}` for {count} point(s); give one per point at most")));
            }
        }
        if put.values.len() > 1 && put.values.len() != count {
            return Err(bad(format!(
                "{} lines of `values` for {count} point(s); give one per point, or one for them all",
                put.values.len()
            )));
        }
        for (i, &p) in put.points.iter().enumerate() {
            let Some(carrier) = blocks.get(i).or(blocks.last()) else { break };
            let Some(own) = carrier.as_insert() else {
                return Err(bad("`block` takes a block, and this is a drawing of other things; make a block of it with `drawing_block`, or pick one of its blocks with `dxf_block`"));
            };
            let (angle, scale) = (nth(&put.angles_deg, i, 0.0).to_radians(), nth(&put.scales, i, 1.0));
            if !p.is_finite() || !angle.is_finite() {
                return Err(bad("blocks need finite points and angles"));
            }
            if !(scale.is_finite() && scale > 0.0) {
                return Err(bad(format!("scales must be more than 0, got {scale}; to turn a block over use `mirror`")));
            }
            // Mirrored first: turning it one way then turns what it held the other way.
            let flip = if nth(&put.mirror, i, false) { DVec2::new(-1.0, 1.0) } else { DVec2::ONE };
            let mut insert = own.clone();
            insert.scale = own.scale * flip * scale;
            insert.angle = angle + own.angle * flip.x;
            insert.at = p + DVec2::from_angle(angle).rotate(own.at * flip * scale);
            insert.on_paper |= put.on_paper;
            let given = read_values(&nth(&put.values, i, String::new()), &own.block)?;
            for (n, (tag, value)) in given.iter().cloned().enumerate() {
                // A tag given twice is that of two attributes.
                let turn = given[..n].iter().filter(|v| v.0 == tag).count();
                let value = insert.kept(&tag, turn, value);
                match insert.values.iter_mut().filter(|v| v.0.eq_ignore_ascii_case(&tag)).nth(turn) {
                    Some(v) => v.1 = value,
                    None => insert.values.push((tag, value)),
                }
            }
            let Entity { layer: usual, ink, .. } = &carrier.entities[0];
            let usual = &carrier.layers[*usual];
            let layer = match &put.layer {
                Some(name) => Layer { name: layer_name(name), frozen: false, ..usual.clone() },
                None => usual.clone(),
            };
            let layer = self.layer(Layer { color: put.color.unwrap_or(layer.color), ..layer });
            let ink = match put.color {
                None => *ink,
                Some(c) if c == self.layers[layer].color => Ink::ByLayer,
                Some(c) => Ink::Index(c),
            };
            self.entities.push(Entity { ink, ..Entity::new(layer, Shape::Insert(insert)) });
        }
        Ok(())
    }

    /// Points of the model as this drawing shows them: by its view, or x and y without one.
    pub fn points_on(&self, points: &[DVec3]) -> Vec<DVec2> {
        points.iter().map(|&p| self.place(p)).collect()
    }
}

/// Changes to a block taken from another drawing.
#[derive(Debug, Clone, PartialEq)]
pub struct Reuse {
    pub name: Option<String>,
    pub base: BasePoint,
    pub angle_deg: f64,
    pub scale: f64,
    pub layer: Option<String>,
}

impl Reuse {
    /// `block` under another name or with another base point, turned and scaled. What it shows is
    /// kept as it is: the turn and the scale are those of the insert that carries it.
    pub fn apply(&self, block: &Arc<Block>, layer: &Layer) -> Result<Drawing> {
        if !(self.scale.is_finite() && self.scale > 0.0) || !self.angle_deg.is_finite() {
            return Err(bad(format!("scale must be more than 0, got {}", self.scale)));
        }
        let name = self.name.as_deref().map(check_name).transpose()?.unwrap_or_else(|| block.name.clone());
        if block.link.is_some() && self.base != BasePoint::Keep {
            return Err(bad(format!("{name} is an external reference, which has its base point from its own file; leave `base` at `keep` and move it by the point it is inserted at")));
        }
        let base = self.base.of(&block.drawing, block.base);
        let block = if name == block.name && base == block.base {
            Arc::clone(block)
        } else {
            let mut block = (**block).clone();
            // Under another name it is whatever that name says.
            block.side = block.side.filter(|_| name == block.name);
            (block.name, block.base) = (name, base);
            Arc::new(block)
        };
        let insert = Insert { scale: DVec2::splat(self.scale), angle: self.angle_deg.to_radians(), ..Insert::new(block, DVec2::ZERO) };
        let layer = match &self.layer {
            Some(name) => Layer { name: layer_name(name), frozen: false, ..layer.clone() },
            None => layer.clone(),
        };
        Ok(Drawing::carrying(insert, layer))
    }
}

#[cfg(test)]
mod tests;
