//! From a file's entities and blocks to a drawing's.

use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

use glam::{DAffine2, DAffine3, DMat2, DMat3, DVec2, DVec3};

use super::clips::{Clips, clips};
use super::curves::chorded;
use super::exact::PictureFile;
use super::letters::Letters;
use super::notes::Notes;
use super::pairs::{Item, Pair, Sections, handle, items};
use super::tables::Tables;
use super::texts::Written;
use super::DxfOptions;
use crate::drawing::clip::Window;
use crate::drawing::flat::{even_scale, mean_scale};
use crate::drawing::{
    AttributeDef, Block, Drawing, Entity, Fill, Image, Ink, Insert, Letters as Lettering, Link, Pen, Shape, matches_name,
    standard_scale,
};

/// Blocks inside blocks followed this deep.
const MAX_DEPTH: usize = 32;

/// Most shapes one drawing or block may show once its blocks are taken apart.
const MAX_SHOWN: usize = 3_000_000;

/// Most entities looked at while a file is read, blocks taken apart included.
const MAX_WORK: usize = 5_000_000;

/// Coordinates past this are garbage.
const FARTHEST: f64 = 1e13;

const LINKED: i64 = 4;
const OVERLAID: i64 = 8;

/// A block as the file has it.
pub(super) struct RawBlock<'a, 'f> {
    name: String,
    base: DVec3,
    flags: i64,
    path: String,
    items: Vec<Item<'a, 'f>>,
}

/// The entities of a file.
pub(super) struct File<'a, 'f> {
    /// By name in upper case.
    blocks: HashMap<String, RawBlock<'a, 'f>>,
    /// Those names in the file's order.
    order: Vec<String>,
    pub model: Vec<Item<'a, 'f>>,
    /// What lies on the sheets that have blocks of their own, by the names of those in upper case.
    pub sheets: HashMap<String, Vec<Item<'a, 'f>>>,
    /// The places in which the entities of blocks are drawn, where a file notes them: by the names of
    /// the blocks in upper case and the handles of the entities.
    drawn: HashMap<String, HashMap<u64, u64>>,
    clips: Clips,
}

impl<'a, 'f> File<'a, 'f> {
    pub fn of(sections: &'f Sections<'a>, letters: &Letters, tables: &Tables) -> Self {
        let objects = items(&sections.objects);
        let mut out = Self {
            blocks: HashMap::new(),
            order: Vec::new(),
            model: items(&sections.entities),
            sheets: HashMap::new(),
            drawn: orders(&objects, letters, tables),
            clips: clips(&objects),
        };
        // What is on the sheet open in the file is among the model's.
        let (paper, mut model): (Vec<_>, Vec<_>) = std::mem::take(&mut out.model).into_iter().partition(|i| i.flags(67) == 1);
        out.sort("*MODEL_SPACE", &mut model);
        model.extend(paper);
        out.model = model;
        let mut open: Option<RawBlock> = None;
        for i in items(&sections.blocks) {
            match i.kind {
                "BLOCK" => {
                    let name = letters.name(i.text(2).unwrap_or(b""));
                    let path = letters.name(i.text(1).unwrap_or(b""));
                    open = Some(RawBlock { name, base: i.point(10).unwrap_or(DVec3::ZERO), flags: i.flags(70), path, items: Vec::new() });
                }
                "ENDBLK" => {
                    let Some(mut b) = open.take() else { continue };
                    let key = b.name.to_uppercase();
                    out.sort(&key, &mut b.items);
                    // The model and the sheets are blocks too.
                    let space = ["*MODEL_SPACE", "*PAPER_SPACE", "$MODEL_SPACE", "$PAPER_SPACE"].iter().any(|s| key.starts_with(s));
                    if space {
                        out.sheets.insert(key, b.items);
                    } else if !key.is_empty() && !out.blocks.contains_key(&key) {
                        out.order.push(key.clone());
                        out.blocks.insert(key, b);
                    }
                }
                _ => {
                    if let Some(b) = &mut open {
                        b.items.push(i);
                    }
                }
            }
        }
        out
    }

    /// Put the entities of a block in the order they are drawn in, which is that of the file unless
    /// it notes another. One it says nothing about goes by its own handle.
    pub fn sort(&self, block: &str, all: &mut [Item<'a, 'f>]) {
        let Some(places) = self.drawn.get(block) else { return };
        all.sort_by_cached_key(|i| {
            let own = i.text(5).and_then(handle).unwrap_or(0);
            // In CAD programs a place of 0 is the last one.
            places.get(&own).copied().unwrap_or(own).wrapping_sub(1)
        });
    }
}

fn orders(objects: &[Item], letters: &Letters, tables: &Tables) -> HashMap<String, HashMap<u64, u64>> {
    let mut out: HashMap<String, HashMap<u64, u64>> = HashMap::new();
    for o in objects.iter().filter(|o| o.kind == "SORTENTSTABLE") {
        // The owner of the table itself comes before its own part, that of the entities in it.
        let own = o.pairs.iter().position(|p| p.code == 100).map_or(&[][..], |n| &o.pairs[n..]);
        let record = own.iter().find(|p| p.code == 330).map(|p| letters.name(p.text()).to_uppercase());
        let Some(name) = record.and_then(|r| tables.block_names.get(&r)) else { continue };
        let places = out.entry(name.to_uppercase()).or_default();
        let mut entity = None;
        for p in own {
            match p.code {
                331 => entity = handle(p.text()),
                5 => places.extend(entity.take().zip(handle(p.text()))),
                _ => {}
            }
        }
    }
    out
}

/// Where the entities being read go: from the file's coordinates to the drawing's.
#[derive(Clone, Copy)]
pub(super) struct Place {
    pub at: DAffine3,
    /// Of a block taken apart: the layer, colour and pen of what it was put as.
    pub host: Option<(usize, Ink, Pen)>,
}

/// How an entity looks.
#[derive(Clone, Copy)]
pub(super) struct Look {
    pub layer: usize,
    pub ink: Ink,
    pub pen: Pen,
    /// How a text is written, where that is not the way of its layer.
    letters: Option<Lettering>,
}

impl Look {
    /// In another colour, where there is one.
    pub fn colored(self, ink: Option<Ink>) -> Self {
        Self { ink: ink.unwrap_or(self.ink), ..self }
    }
}

/// A drawing being made.
pub(super) struct Target {
    pub drawing: Drawing,
    /// Where the file's layers are in it.
    layers: Vec<Option<usize>>,
    attributes: Vec<AttributeDef>,
    /// Shapes it shows with its blocks taken apart.
    shown: usize,
    is_block: bool,
}

pub(super) struct Build<'a, 'f> {
    file: &'f File<'a, 'f>,
    pub letters: Letters,
    pub tables: Tables<'a>,
    /// Millimetres per unit of the file.
    pub unit: f64,
    /// The plot scale of the drawing and its blocks.
    pub plot: f64,
    options: &'f DxfOptions,
    /// Things stay as the file has them, to be written again: texts with their formatting, line types,
    /// widths of polylines, leaders.
    pub exact: bool,
    /// The picture files the drawing names, by handle, those that were given, and those in use.
    pub picture_files: HashMap<String, PictureFile>,
    pub pictures: Vec<Arc<Image>>,
    pub images: HashMap<String, Arc<Image>>,
    /// The layers the attributes of each block's inserts lie on, by its name in upper case.
    pub attribute_layers: HashMap<String, BTreeSet<usize>>,
    pub notes: Notes,
    /// Blocks made, with the shapes they show; none for those that can't be.
    done: HashMap<String, Option<(Arc<Block>, usize)>>,
    /// Blocks being made: one of them inside itself would never end.
    open: Vec<String>,
    work: usize,
}

/// The axes of the plane an entity is drawn in, from the direction square to it: DXF's "arbitrary
/// axis algorithm".
pub(super) fn plane_axes(normal: DVec3) -> DMat3 {
    let Some(z) = normal.try_normalize() else { return DMat3::IDENTITY };
    if z == DVec3::Z {
        return DMat3::IDENTITY;
    }
    let x = if z.x.abs() < 1.0 / 64.0 && z.y.abs() < 1.0 / 64.0 { DVec3::Y.cross(z) } else { DVec3::Z.cross(z) };
    let x = x.normalize();
    DMat3::from_cols(x, z.cross(x), z)
}

/// What a transform of space does to a plane at height `z` of it, seen from the top.
fn seen(m: &DAffine3, z: f64) -> DAffine2 {
    let a = m.matrix3;
    DAffine2 {
        matrix2: DMat2::from_cols(a.x_axis.truncate(), a.y_axis.truncate()),
        translation: m.transform_point3(DVec3::Z * z).truncate(),
    }
}

/// Lower and upper corners of the plain points of some entities, blocks left out.
fn reach(items: &[Item]) -> Option<(DVec2, DVec2)> {
    let mut out: Option<(DVec2, DVec2)> = None;
    for i in items.iter().filter(|i| i.flags(67) == 0 && !matches!(i.kind, "VIEWPORT" | "XLINE" | "RAY" | "MTEXT")) {
        for own in std::iter::once(i).chain(&i.parts) {
            let mut x = None;
            for p in own.pairs {
                match p.code {
                    10 | 11 => x = p.real(),
                    20 | 21 => {
                        if let (Some(x), Some(y)) = (x.take(), p.real())
                            && x.abs().max(y.abs()) < FARTHEST
                        {
                            let at = DVec2::new(x, y);
                            out = Some(out.map_or((at, at), |(lo, hi)| (lo.min(at), hi.max(at))));
                        }
                    }
                    _ => {}
                }
            }
        }
    }
    out.filter(|(lo, hi)| hi != lo)
}

impl<'a, 'f> Build<'a, 'f> {
    /// For the model of a file and its blocks.
    pub fn new(file: &'f File<'a, 'f>, letters: Letters, tables: Tables<'a>, unit: f64, options: &'f DxfOptions) -> Self {
        let mut b = Self::plain(file, letters, tables, unit, options);
        let model = file.model.iter().filter(|i| i.flags(67) != 1);
        b.letter_layers(model.chain(file.order.iter().flat_map(|key| &file.blocks[key].items)));
        b.plot = b.plot_scale();
        b
    }

    /// For anything of a file, at a plot scale of 1.
    pub fn plain(file: &'f File<'a, 'f>, letters: Letters, tables: Tables<'a>, unit: f64, options: &'f DxfOptions) -> Self {
        let mut notes = Notes::default();
        letters.note.iter().for_each(|n| notes.say(n.clone()));
        Self {
            file,
            letters,
            tables,
            unit,
            plot: 1.0,
            options,
            exact: false,
            picture_files: HashMap::new(),
            pictures: Vec::new(),
            images: HashMap::new(),
            attribute_layers: HashMap::new(),
            notes,
            done: HashMap::new(),
            open: Vec::new(),
            work: MAX_WORK,
        }
    }

    /// The entities of all blocks.
    pub fn in_blocks(&self) -> impl Iterator<Item = &'f Item<'a, 'f>> + use<'a, 'f> {
        self.file.blocks.values().flat_map(|b| &b.items)
    }

    /// The scale the file was drawn to be plotted at: what its dimensions are sized for, where that
    /// can be, or the one at which it fits A3. It only sizes dashes and line widths.
    fn plot_scale(&self) -> f64 {
        let corner = |name: &str| self.tables.point(name).map(DVec2::from_array).filter(|p| p.abs().max_element() < FARTHEST);
        let blocks = || {
            let sizes = self.file.blocks.values().filter_map(|b| reach(&b.items));
            sizes.max_by(|a, b| (a.1 - a.0).length().total_cmp(&(b.1 - b.0).length()))
        };
        let (lo, hi) = reach(&self.file.model)
            .or_else(|| Some((corner("$EXTMIN")?, corner("$EXTMAX")?)).filter(|(lo, hi)| lo.cmplt(*hi).all()))
            .or_else(blocks)
            .unwrap_or((DVec2::ZERO, DVec2::ONE));
        let size = (hi - lo) * self.unit;
        let fits = standard_scale((size.max_element() / 380.0).max(size.min_element() / 260.0));
        let sized = self.tables.number("$DIMSCALE").filter(|s| *s > 0.0 && *s != 1.0).map(|s| s * self.unit);
        sized.filter(|s| (0.05..=20.0).contains(&(s / fits))).unwrap_or(fits)
    }

    /// The model and the named blocks.
    pub fn all(&mut self) -> (Drawing, Vec<Arc<Block>>) {
        let file = self.file;
        let mut model = self.target(false);
        // The model has every layer of the file, used or not.
        for global in 0..self.tables.layers.len() {
            if self.wanted(global) {
                self.local(&mut model, global);
            }
        }
        let place = self.place();
        let (sheets, model_items): (Vec<&Item>, Vec<&Item>) = file.model.iter().partition(|i| i.flags(67) == 1);
        if !sheets.is_empty() {
            let n = sheets.iter().filter(|i| i.kind != "VIEWPORT").count();
            if n > 0 {
                self.notes.say(format!("{n} entities on the file's paper sheets are left out: only its model is read"));
            }
        }
        for i in model_items {
            self.entity(i, &place, &mut model);
        }
        let mut blocks = Vec::new();
        for key in file.order.iter().filter(|k| !k.starts_with('*')) {
            blocks.extend(self.block(key).map(|b| b.0));
        }
        for key in file.order.iter().filter(|k| k.starts_with('*') && self.tables.shows.contains_key(*k)) {
            if let Some(Some((b, _))) = self.done.get(key) {
                self.notes.name("variants of dynamic blocks, each a block of its own here: #", &b.name);
                blocks.push(Arc::clone(b));
            }
        }
        (model.drawing, blocks)
    }

    pub fn target(&self, is_block: bool) -> Target {
        let drawing = Drawing { plot_scale: self.plot, ..Drawing::default() };
        Target { drawing, layers: Vec::new(), attributes: Vec::new(), shown: 0, is_block }
    }

    /// Straight from the file's coordinates to millimetres.
    fn place(&self) -> Place {
        Place { at: DAffine3::from_scale(DVec3::splat(self.unit)), host: None }
    }

    /// Whether a layer is asked for.
    fn wanted(&self, layer: usize) -> bool {
        let name = &self.tables.layers[layer].name;
        let among = |list: &[String]| list.iter().any(|p| matches_name(p, name));
        (self.options.layers.is_empty() || among(&self.options.layers)) && !among(&self.options.skip_layers)
    }

    pub fn local(&self, target: &mut Target, layer: usize) -> usize {
        if target.layers.len() <= layer {
            target.layers.resize(layer + 1, None);
        }
        *target.layers[layer].get_or_insert_with(|| {
            target.drawing.layers.push(self.tables.layers[layer].clone());
            target.drawing.layers.len() - 1
        })
    }

    /// How an entity looks, and whether it is to be seen at all.
    pub fn look(&mut self, i: &Item<'a, 'f>, place: &Place, target: &Target) -> Option<Look> {
        let layer = self.tables.layer_named(self.letters.name(i.text(8).unwrap_or(b"0")));
        let (ink, pen) = self.tables.look(i, &self.letters);
        let zero = self.tables.layers[layer].name == "0";
        let pen = if self.exact {
            // Dashes are as long as the file makes them all, times what it says of this one.
            let own = |k: Option<f64>| k.filter(|k| *k > 0.0).unwrap_or(1.0);
            Pen { dashes: Some(own(self.tables.number("$LTSCALE")) * own(i.real(48))), ..pen }
        } else {
            pen
        };
        let look = match place.host {
            None => Look { layer, ink, pen, letters: None },
            Some((host, host_ink, host_pen)) => {
                let layer = if zero { host } else { layer };
                let ink = match (ink, host_ink) {
                    (Ink::ByBlock, Ink::ByLayer) if layer != host => Ink::Index(self.tables.layers[host].color),
                    (Ink::ByBlock, ink) => ink,
                    (ink, _) => ink,
                };
                let pen = if zero && (Pen { dashes: None, ..pen }) == Pen::default() {
                    host_pen
                } else {
                    pen.in_block(host_pen, (layer != host).then(|| Pen::of(&self.tables.layers[host])))
                };
                Look { layer, ink, pen, letters: None }
            }
        };
        if i.flags(60) == 1 {
            self.notes.count("# entities marked invisible in the file are left out");
            return None;
        }
        // Layer 0 of a block shows on the layer the block is put on.
        let inherited = zero && target.is_block && place.host.is_none();
        if !inherited && !self.wanted(look.layer) {
            return None;
        }
        // The definition of an attribute shows nothing by itself.
        let seen = i.kind != "ATTDEF" || !(target.is_block || place.host.is_some());
        (!seen || !self.is_annotative(i) || self.shows_annotative()).then_some(look)
    }

    /// Whether CAD programs show an entity only in views of the scales it was made for.
    fn is_annotative(&self, i: &Item<'a, 'f>) -> bool {
        i.is_annotative()
            || i.kind == "INSERT" && self.tables.annotative.contains(&self.letters.name(i.text(2).unwrap_or(b"")).to_uppercase())
    }

    /// Count something annotative, and say whether it is to be shown.
    fn shows_annotative(&mut self) -> bool {
        self.notes.count(if self.options.annotative {
            "# annotative objects (texts, dimensions, blocks) are shown; AutoCAD shows each only at the scales it was made for: `annotative` false leaves them out"
        } else {
            "# annotative objects (texts, dimensions, blocks) are left out, as `annotative` is false"
        });
        self.options.annotative
    }

    /// Put a shape on the drawing, unless it is nothing or nonsense.
    pub fn put(&mut self, target: &mut Target, look: Look, shape: Shape, scale: Option<f64>) {
        let sound = |(lo, hi): (DVec2, DVec2)| lo.is_finite() && hi.is_finite() && lo.abs().max(hi.abs()).max_element() < FARTHEST;
        if !shape.bounds(1.0).is_none_or(sound) {
            self.notes.count("# shapes with impossible coordinates are left out");
            return;
        }
        if target.shown >= MAX_SHOWN {
            self.notes.count("# shapes past the first three million are left out (`skip_layers` can leave out what isn't needed)");
            return;
        }
        target.shown += 1;
        let layer = self.local(target, look.layer);
        target.drawing.entities.push(Entity { ink: look.ink, pen: look.pen, scale, letters: look.letters, ..Entity::new(layer, shape) });
    }

    /// Put a shape drawn in millimetres on the drawing.
    pub fn add(&mut self, target: &mut Target, look: Look, shape: Shape) {
        let scale = matches!(shape, Shape::Text { .. }).then_some(self.plot);
        self.put(target, look, shape, scale);
    }

    /// Put shapes drawn in an entity's own plane, `height` above it, on the drawing.
    pub fn add_flat(&mut self, target: &mut Target, look: Look, i: &Item, place: &Place, height: f64, shapes: Vec<Shape>) {
        let m = self.plane(i, place, height);
        for s in shapes {
            self.add_moved(target, look, s, &m);
        }
    }

    /// From an entity's own plane to the drawing.
    pub fn plane(&self, i: &Item, place: &Place, height: f64) -> DAffine2 {
        self.normal_plane(i.point(210).unwrap_or(DVec3::Z), place, height)
    }

    pub fn normal_plane(&self, normal: DVec3, place: &Place, height: f64) -> DAffine2 {
        seen(&(place.at * DAffine3::from_mat3(plane_axes(normal))), height)
    }

    pub fn add_moved(&mut self, target: &mut Target, look: Look, shape: Shape, m: &DAffine2) {
        if *m == DAffine2::IDENTITY {
            // Numbers stay as they were typed.
            let shape = match shape {
                Shape::Text { at, height, text, angle, align, valign } => {
                    Shape::Text { at, height: height / self.plot, text, angle, align, valign }
                }
                s => s,
            };
            return self.add(target, look, shape);
        }
        let (x, y) = (m.matrix2.x_axis, m.matrix2.y_axis);
        if x.perp_dot(y).abs() <= 1e-9 * x.length().max(y.length()).powi(2) {
            // Seen along its plane, everything is a line.
            if let Some((a, b)) = edge_on(&shape, m) {
                self.add(target, look, Shape::Line(a, b));
            }
            return;
        }
        // Arcs stretched one way are no arcs any more.
        let shape = if even_scale(&m.matrix2).is_some() {
            shape
        } else {
            let k = x.length().max(y.length());
            match shape {
                Shape::Path(p) => Shape::Path(chorded(&p, k)),
                Shape::Fill(f) => Shape::Fill(Fill { loops: f.loops.iter().map(|l| chorded(l, k)).collect(), ..f }),
                s => s,
            }
        };
        let shape = match shape.transformed(m, 0.0) {
            Shape::Text { at, height, text, angle, align, valign } => {
                Shape::Text { at, height: height * mean_scale(&m.matrix2) / self.plot, text, angle, align, valign }
            }
            s => s,
        };
        self.add(target, look, shape);
    }

    /// Put one entity of the file on the drawing.
    pub fn entity(&mut self, i: &Item<'a, 'f>, place: &Place, target: &mut Target) {
        if self.work == 0 {
            self.notes.count("# entities are left out: the file's blocks inside blocks make too many");
            return;
        }
        self.work -= 1;
        let Some(look) = self.look(i, place, target) else { return };
        match i.kind {
            "LINE" | "CIRCLE" | "ARC" | "ELLIPSE" | "LWPOLYLINE" | "POLYLINE" | "SPLINE" | "HELIX" | "SOLID" | "TRACE"
            | "3DFACE" | "POINT" | "MLINE" | "MESH" => self.outline(i, place, look, target),
            "HATCH" => self.hatch(i, place, look, target),
            "TEXT" | "ATTRIB" | "MTEXT" if self.exact && self.write_styled(i, place, look, target) => {}
            "TEXT" | "ATTRIB" => {
                if let Some(t) = self.text(i) {
                    self.write(t, i, place, look, target);
                }
            }
            "MTEXT" => {
                if let Some(t) = self.paragraph(i) {
                    self.write(t, i, place, look, target);
                }
            }
            "ATTDEF" => self.attribute(i, place, look, target),
            "IMAGE" if self.exact => self.picture(i, place, look, target),
            "INSERT" => self.insert(i, place, look, target),
            "DIMENSION" | "ARC_DIMENSION" | "LARGE_RADIAL_DIMENSION" => {
                self.notes.count("# dimensions came in as the lines and text they show");
                let axes = plane_axes(i.point(210).unwrap_or(DVec3::Z));
                let at = place.at * DAffine3::from_mat3(axes) * DAffine3::from_translation(i.point(12).unwrap_or(DVec3::ZERO));
                self.drawn_by_block(i, &Place { at, ..*place }, look, target);
            }
            "ACAD_TABLE" => {
                self.notes.count("# tables came in as the lines and text they show");
                let along = i.point(11).and_then(|d| d.try_normalize()).unwrap_or(DVec3::X);
                let up = i.point(210).unwrap_or(DVec3::Z);
                let turn = DMat3::from_cols(along, up.cross(along), up);
                let at = place.at * DAffine3::from_mat3_translation(turn, i.point(10).unwrap_or(DVec3::ZERO));
                self.drawn_by_block(i, &Place { at, ..*place }, look, target);
            }
            "LEADER" => self.leader(i, place, look, target),
            "MULTILEADER" | "MLEADER" => self.multileader(i, place, look, target),
            // Windows on sheets, and the ends of things.
            "VIEWPORT" | "SEQEND" | "" => {}
            kind => self.notes.left_out(kind),
        }
    }

    pub fn write(&mut self, t: Written, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        self.note_letters(&t);
        let height = t.at.z;
        let look = Look { letters: self.own_letters(i, &t, look.layer), ..look };
        self.add_flat(target, look, i, place, height, vec![t.shape()]);
    }

    /// How a text is written, where that is not the way of the layer it goes on.
    fn own_letters(&self, i: &Item<'a, 'f>, t: &Written, layer: usize) -> Option<Lettering> {
        Some(self.lettering(i, t.stored)).filter(|l| *l != self.tables.layers[layer].letters)
    }

    /// An attribute's definition: part of a block, or in the model its tag, as CAD programs show it.
    fn attribute(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        const CONSTANT: i64 = 2;
        const INVISIBLE: i64 = 1;
        let tag = self.letters.name(i.text(2).unwrap_or(b""));
        let flags = i.flags(70);
        if self.exact && (flags & CONSTANT != 0 || place.host.is_none() && target.is_block) {
            if flags & CONSTANT == 0 {
                let layer = self.local(target, look.layer);
                target.attributes.extend(self.styled_attribute(i, place, layer, look));
            } else if flags & INVISIBLE == 0 {
                self.write_styled(i, place, look, target);
            }
            return;
        }
        let Some(mut t) = self.text_of(i, true) else { return };
        if flags & CONSTANT != 0 {
            return if flags & INVISIBLE == 0 && !t.text.trim().is_empty() { self.write(t, i, place, look, target) };
        }
        if place.host.is_some() {
            return;
        }
        if !target.is_block {
            t.text = tag;
            self.notes.count("# attribute definitions outside blocks show their tags");
            return self.write(t, i, place, look, target);
        }
        let m = self.plane(i, place, t.at.z);
        let default = t.text.clone();
        let Shape::Text { at, height, angle, align, valign, .. } = t.shape().transformed(&m, 0.0) else { return };
        let letters = self.own_letters(i, &t, look.layer);
        let layer = self.local(target, look.layer);
        let height = height * mean_scale(&m.matrix2) / self.plot;
        if !(at.is_finite() && at.abs().max_element() < FARTHEST && height.is_finite()) {
            return;
        }
        target.attributes.push(AttributeDef {
            prompt: self.letters.line(i.text(3).unwrap_or(b"")),
            default,
            angle,
            align,
            valign,
            layer,
            ink: look.ink,
            letters,
            invisible: flags & INVISIBLE != 0,
            ..AttributeDef::new(tag, at, height)
        });
    }

    /// A block by its name, made when it is first asked for, with the number of shapes it shows.
    fn block(&mut self, key: &str) -> Option<(Arc<Block>, usize)> {
        if let Some(d) = self.done.get(key) {
            return d.clone();
        }
        let raw = self.enter(key)?;
        let mut target = self.target(true);
        let mut link = None;
        if raw.flags & LINKED != 0 {
            link = Some(Link { path: raw.path.clone(), overlay: raw.flags & OVERLAID != 0, ..Link::default() });
            let foreign = self.tables.foreign.iter().filter(|f| f.reference == key);
            target.drawing.layers = foreign.map(|f| f.layer.clone()).collect();
            let file = if raw.path.is_empty() { &raw.name } else { &raw.path };
            self.notes.name("files this one references, which are not read (give each its own `import_dxf`): #", file);
        } else {
            let place = self.place();
            for i in &raw.items {
                self.entity(i, &place, &mut target);
            }
            for layer in self.attribute_layers.get(key).cloned().unwrap_or_default() {
                self.local(&mut target, layer);
            }
        }
        self.open.pop();
        let block = Block::new(self.shown_name(key, &raw.name), raw.base.truncate() * self.unit, target.drawing, target.attributes);
        let block = Arc::new(match link {
            Some(l) => block.linked(l),
            None => block,
        });
        let made = Some((block, target.shown));
        self.done.insert(key.to_string(), made.clone());
        made
    }

    /// A block as the file has it: in its own unit, whatever layers of the drawing are asked for.
    pub fn whole_block(&mut self, key: &str) -> Option<Arc<Block>> {
        static ALL: DxfOptions = DxfOptions { unit: None, scale: 1.0, layers: Vec::new(), skip_layers: Vec::new(), annotative: true };
        if !self.has_block(key) {
            return None;
        }
        let usual = (self.unit, self.options, self.exact, std::mem::take(&mut self.done), std::mem::take(&mut self.notes));
        (self.unit, self.options, self.exact) = (1.0, &ALL, true);
        let mut block = self.block(key).map(|b| b.0);
        if let Some(b) = &mut block {
            // Its dashes say what the file says of them alone.
            let all = self.tables.number("$LTSCALE").filter(|k| *k > 0.0).unwrap_or(1.0);
            for e in &mut Arc::make_mut(b).drawing.entities {
                e.pen.dashes = e.pen.dashes.map(|k| k / all).filter(|k| (k - 1.0).abs() > 1e-9);
            }
        }
        (self.unit, self.options, self.exact, self.done, self.notes) = usual;
        block
    }

    pub fn has_block(&self, key: &str) -> bool {
        self.file.blocks.contains_key(key)
    }

    /// Start on a block, unless it is missing, inside itself or too deep.
    fn enter(&mut self, key: &str) -> Option<&'f RawBlock<'a, 'f>> {
        let Some(raw) = self.file.blocks.get(key) else {
            self.notes.name("blocks that are used but not in the file: #", key);
            return None;
        };
        if self.open.iter().any(|b| b == key) {
            self.notes.name("blocks that hold themselves, left out there: #", &raw.name);
            return None;
        }
        if self.open.len() >= MAX_DEPTH {
            self.notes.count("# blocks more than 32 deep inside each other are left out");
            return None;
        }
        self.open.push(key.to_string());
        Some(raw)
    }

    /// A block's name. Nameless ones (`*U12`), which CAD programs clear away and count anew as they
    /// like, get a proper one; those of dynamic blocks are told by the block they come from.
    pub fn shown_name(&self, key: &str, name: &str) -> String {
        let Some(number) = name.strip_prefix('*') else { return name.to_string() };
        let known = self.tables.shows.get(key).and_then(|h| self.tables.block_names.get(h)).or(self.tables.true_names.get(key));
        let name = match known {
            Some(of) if !of.starts_with('*') => format!("{of}_{number}"),
            _ => number.to_string(),
        };
        let taken = |n: &String| self.file.blocks.contains_key(&n.to_uppercase());
        let others = (2..1000).map(|k| format!("{name}_{k}"));
        std::iter::once(name.clone()).chain(others).find(|n| !taken(n)).unwrap_or(name)
    }

    /// Put what the entity's block shows on the drawing, as part of it.
    fn drawn_by_block(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        match i.text(2).map(|n| self.letters.name(n)) {
            Some(name) if !name.is_empty() => self.explode(&name.to_uppercase(), place, look, target),
            _ => self.notes.left_out(&format!("{} without a drawn block", i.kind)),
        }
    }

    /// Put a block's entities on the drawing one by one. `place` is that of the block's origin.
    fn explode(&mut self, key: &str, place: &Place, look: Look, target: &mut Target) {
        self.explode_with(key, place, look, &[], target);
    }

    /// The same, with the values of its attributes in their order.
    pub fn explode_with(&mut self, key: &str, place: &Place, look: Look, values: &[&'a [u8]], target: &mut Target) {
        let Some(raw) = self.enter(key) else { return };
        let place = Place { at: place.at * DAffine3::from_translation(-raw.base), host: Some((look.layer, look.ink, look.pen)) };
        let mut values = values.iter();
        for i in &raw.items {
            self.entity(i, &place, target);
            if i.kind == "ATTDEF"
                && i.flags(70) & 2 == 0
                && let Some(value) = values.next()
                && let (Some(t), Some(look)) = (self.text_of(i, true), self.look(i, &place, target))
            {
                let text = self.letters.line(value);
                self.write(Written { text, ..t }, i, &place, look, target);
            }
        }
        self.open.pop();
    }

    fn insert(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        let key = self.letters.name(i.text(2).unwrap_or(b"")).to_uppercase();
        let size = |code: i32| i.real(code).filter(|k| *k != 0.0).unwrap_or(1.0);
        let (sx, sy, sz) = (size(41), size(42), size(43));
        let angle = i.real(50).unwrap_or(0.0).to_radians();
        let origin = i.point(10).unwrap_or(DVec3::ZERO);
        let axes = plane_axes(i.point(210).unwrap_or(DVec3::Z));
        // From the insert's own turned axes to the drawing.
        let turned = place.at * DAffine3::from_mat3(axes) * DAffine3::from_translation(origin) * DAffine3::from_rotation_z(angle);
        let whole = turned * DAffine3::from_scale(DVec3::new(sx, sy, sz));

        let count = |code: i32| i.whole(code).unwrap_or(1).clamp(1, 32_767) as usize;
        let (columns, rows) = (count(70), count(71));
        let step = DVec3::new(i.real(44).unwrap_or(0.0), i.real(45).unwrap_or(0.0), 0.0);
        let places = (0..rows).flat_map(|r| (0..columns).map(move |c| DVec3::new(c as f64, r as f64, 0.0)));

        let plain = axes == DMat3::IDENTITY && place.host.is_none();
        let clip = self.clip(i);
        let Some((scale, angle)) = self.level(&whole, [sx, sy], angle, plain) else {
            if clip.is_some() {
                self.notes.count("# clipped inserts that are tilted show their whole block");
            }
            for at in places {
                if self.work == 0 {
                    break;
                }
                self.work -= 1;
                let by = DAffine3::from_translation(turned.transform_vector3(at * step));
                self.explode(&key, &Place { at: by * whole, ..*place }, look, target);
            }
            return self.loose_attributes(i.parts.iter(), place, target);
        };
        let Some((block, shown)) = self.block(&key) else {
            return self.loose_attributes(i.parts.iter(), place, target);
        };
        let mut insert = Insert { scale, angle, clip, ..Insert::new(block, whole.translation.truncate()) };
        let moved = if self.exact {
            self.exact_values(i, place, &mut insert, target);
            Vec::new()
        } else {
            self.values(i, place, &mut insert)
        };
        for at in places {
            if target.shown + shown > MAX_SHOWN {
                self.notes.count("# inserts are left out: their blocks inside blocks show more than three million shapes (`skip_layers` can leave out what isn't needed)");
                break;
            }
            let at = insert.at + turned.transform_vector3(at * step).truncate();
            self.put(target, look, Shape::Insert(Insert { at, ..insert.clone() }), None);
            target.shown += shown;
        }
        self.loose_attributes(moved.into_iter(), place, target);
    }

    /// The part of its block that an insert shows, if the file clips it.
    fn clip(&mut self, i: &Item<'a, 'f>) -> Option<Vec<DVec2>> {
        let Some(edge) = self.file.clips.get(&i.dictionary()?)? else {
            self.notes.count("# inserts show their whole block: the edges they are clipped at have broken numbers");
            return None;
        };
        let edge: Vec<DVec2> = edge.iter().map(|p| *p * self.unit).collect();
        if Window::outline(&edge).is_none() {
            self.notes.count("# inserts are clipped by an outline that bends inwards: a DXF keeps that, but pictures show the whole block");
        }
        Some(edge)
    }

    /// Scale and angle of an insert that lies flat, for the drawing's own millimetres; `None` when
    /// it is tilted, or stretched by the blocks around it into a slant.
    fn level(&self, whole: &DAffine3, scale: [f64; 2], angle: f64, plain: bool) -> Option<(DVec2, f64)> {
        if plain {
            return Some((DVec2::from_array(scale), angle));
        }
        let a = whole.matrix3;
        let (x, y, z) = (a.x_axis.truncate(), a.y_axis.truncate(), a.z_axis.truncate());
        let (lx, ly) = (x.length(), y.length());
        let small = 1e-9 * lx.max(ly);
        if lx <= small || ly <= small || x.dot(y).abs() > 1e-9 * lx * ly || z.length() > small {
            return None;
        }
        // Mirrored left to right, rather than upside down.
        let (x, lx) = if x.perp_dot(y) < 0.0 { (-x, -lx) } else { (x, lx) };
        Some((DVec2::new(lx, ly) / self.unit, x.to_angle()))
    }

    /// Give an insert the values of its attributes. Those that were moved away from where the block
    /// has them, or that it doesn't have, are given back.
    fn values<'i>(&mut self, i: &'i Item<'a, 'f>, place: &Place, insert: &mut Insert) -> Vec<&'i Item<'a, 'f>> {
        let mut moved = Vec::new();
        let block = Arc::clone(&insert.block);
        let m = insert.transform(1.0);
        for def in &block.attributes {
            // One the insert says nothing about does not show, whatever its usual text is.
            insert.values.push((def.tag.clone(), String::new()));
        }
        // Turned with the block, or so that it can be read, as Locust and people do.
        let at = |s: &Shape| if let Shape::Text { at, .. } = s { *at } else { DVec2::ZERO };
        let places: Vec<[Shape; 2]> =
            block.attributes.iter().map(|def| [false, true].map(|readable| def.text("", &m, readable))).collect();
        let texts: Vec<_> = i.parts.iter().filter_map(|a| {
            let t = self.text_of(a, true)?;
            let plane = self.plane(a, place, t.at.z);
            let tag = self.letters.name(a.text(2).unwrap_or(b"")).to_uppercase();
            Some((a, tag, t.shape().transformed(&plane, 0.0), mean_scale(&plane.matrix2), t.text))
        }).collect();
        let tags: Vec<String> = block.attributes.iter().map(|d| d.tag.to_uppercase()).collect();
        let stand: Vec<[DVec2; 2]> = places.iter().map(|p| p.each_ref().map(at)).collect();
        let found = matched(&texts.iter().map(|t| (t.1.as_str(), at(&t.2))).collect::<Vec<_>>(), &tags, &stand);
        for ((a, _, here, size, text), n) in texts.into_iter().zip(found) {
            let Some(n) = n else {
                moved.push(a);
                continue;
            };
            let hidden = a.flags(70) & 1 == 1;
            let same = block.attributes[n].invisible == hidden
                && places[n].iter().any(|there| same_place(&here, size, there, self.plot * mean_scale(&m.matrix2)));
            if same && !hidden && !text.trim().is_empty() && a.is_annotative() && !self.shows_annotative() {
                continue;
            }
            if same || hidden {
                insert.values[n].1 = text;
            } else {
                moved.push(a);
            }
        }
        moved
    }

    /// Show attributes that are not where their block has them as plain texts.
    fn loose_attributes<'i>(&mut self, attributes: impl Iterator<Item = &'i Item<'a, 'f>>, place: &Place, target: &mut Target)
    where
        'a: 'i,
        'f: 'i,
    {
        for a in attributes.filter(|a| a.flags(70) & 1 == 0) {
            let Some(look) = self.look(a, place, target) else { continue };
            let Some(t) = self.text(a) else { continue };
            self.notes.count("# attribute texts stand apart from where their blocks have them, and came in as plain text");
            self.write(t, a, place, look, target);
        }
    }

    /// Every value of `code`, as one text.
    pub fn joined(&self, pairs: &[Pair<'a>], codes: &[i32]) -> Vec<u8> {
        pairs.iter().filter(|p| codes.contains(&p.code)).flat_map(|p| p.text().iter().copied()).collect()
    }
}

/// Which of a block's attributes each text of an insert is the value of: one with its tag, and where
/// several have that tag, the one it stands nearest to. Each is given once.
pub(super) fn matched(texts: &[(&str, DVec2)], tags: &[String], places: &[[DVec2; 2]]) -> Vec<Option<usize>> {
    const MOST_COMPARED: usize = 100_000;
    let mut with: HashMap<&str, Vec<usize>> = HashMap::new();
    tags.iter().enumerate().for_each(|(n, tag)| with.entry(tag).or_default().push(n));
    let mut pairs = Vec::new();
    for (k, (tag, text)) in texts.iter().enumerate() {
        for &n in with.get(tag).into_iter().flatten() {
            let off = places[n].iter().map(|p| p.distance(*text)).fold(f64::INFINITY, f64::min);
            // By their order alone in files that have more than people can have made.
            pairs.push((if pairs.len() < MOST_COMPARED { off } else { f64::INFINITY }, k, n));
        }
        if pairs.len() > 10 * MOST_COMPARED {
            break;
        }
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut out, mut taken) = (vec![None; texts.len()], vec![false; tags.len()]);
    for (_, k, n) in pairs {
        if out[k].is_none() && !taken[n] {
            (out[k], taken[n]) = (Some(n), true);
        }
    }
    out
}

/// Whether two texts, whose heights are for these scales, stand at the same place.
fn same_place(a: &Shape, a_scale: f64, b: &Shape, b_scale: f64) -> bool {
    let (
        Shape::Text { at: p, height: h, angle: s, align: i, valign: v, .. },
        Shape::Text { at: q, height: k, angle: t, align: j, valign: w, .. },
    ) = (a, b)
    else {
        return false;
    };
    let (h, k) = (h * a_scale, k * b_scale);
    let turn = DVec2::from_angle(*s).dot(DVec2::from_angle(*t));
    p.distance(*q) <= 0.05 * h && (h - k).abs() <= 0.02 * h && turn > 0.9999 && (i, v) == (j, w)
}

/// The line a flat shape is seen as from its side.
fn edge_on(shape: &Shape, m: &DAffine2) -> Option<(DVec2, DVec2)> {
    let points: Vec<DVec2> = shape.outlines(0.0).into_iter().flat_map(|o| o.0).map(|p| m.transform_point2(p)).collect();
    let (lo, hi) = points.iter().fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
    let along = |p: &DVec2| if hi.x - lo.x >= hi.y - lo.y { p.x } else { p.y };
    let a = points.iter().copied().min_by(|a, b| along(a).total_cmp(&along(b)))?;
    let b = points.iter().copied().max_by(|a, b| along(a).total_cmp(&along(b)))?;
    (a != b).then_some((a, b))
}
