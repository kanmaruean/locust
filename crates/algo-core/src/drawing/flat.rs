//! A drawing taken apart to plain shapes: blocks replaced by what they show, for everything that
//! draws one (SVG, PDF, PNG, the preview, the sheets' viewports).

use std::borrow::Cow;
use std::collections::HashMap;
use std::f64::consts::TAU;
use std::rc::Rc;

use glam::{DAffine2, DMat2, DVec2, DVec3};

use super::annotate::readable;
use super::clip::Window;
use super::{
    Dimension, Align, Block, Drawing, Entity, Fill, Ink, Insert, Layer, Letters, Path, PatternLine, Pen, Shape, VAlign, host_layer,
};
use crate::geometry::Polyline;

/// Blocks this deep inside each other are as many as a drawing can use.
const MAX_DEPTH: usize = 64;

/// The one factor a transform makes every length bigger by, when there is one.
pub(crate) fn even_scale(m: &DMat2) -> Option<f64> {
    let (x, y) = (m.x_axis, m.y_axis);
    let k = x.length();
    ((y.length() - k).abs() <= 1e-9 * k && x.dot(y).abs() <= 1e-9 * k * k).then_some(k)
}

/// The size paper sizes take under a transform: the square root of what it does to areas.
pub(crate) fn mean_scale(m: &DMat2) -> f64 {
    even_scale(m).unwrap_or_else(|| m.determinant().abs().sqrt())
}

/// An ellipse from any two arms `p cos t + q sin t`, as a long arm, its ratio, and how far the
/// parameter runs ahead of the arms'.
fn main_axes(p: DVec2, q: DVec2) -> (DVec2, f64, f64) {
    let ahead = 0.5 * (2.0 * p.dot(q)).atan2(p.length_squared() - q.length_squared());
    let (s, c) = ahead.sin_cos();
    let (major, minor) = (p * c + q * s, q * c - p * s);
    let ratio = if major.length_squared() > 0.0 { minor.length() / major.length() } else { 1.0 };
    (major, ratio, ahead)
}

fn path(p: &Path, m: &DAffine2, tol: f64) -> Path {
    let flip = if m.matrix2.determinant() < 0.0 { -1.0 } else { 1.0 };
    if even_scale(&m.matrix2).is_some() || p.vertices.iter().all(|v| v.1 == 0.0) {
        return Path {
            vertices: p.vertices.iter().map(|&(at, b)| (m.transform_point2(at), b * flip)).collect(),
            closed: p.closed,
        };
    }
    // Arcs stretched one way are no arcs any more.
    let grown = m.matrix2.x_axis.length().max(m.matrix2.y_axis.length()).max(f64::MIN_POSITIVE);
    let vertices = p.flatten(tol / grown).into_iter().map(|at| (m.transform_point2(at), 0.0)).collect();
    Path { vertices, closed: p.closed }
}

/// A text at `at` under `m`, covering the place it had: where it is turned round to be read
/// from below or from the right, its position lies at its other end. Letters are never mirrored.
#[allow(clippy::too_many_arguments)]
pub(crate) fn text_under(
    m: &DAffine2,
    at: DVec2,
    height: f64,
    text: String,
    angle: f64,
    align: Align,
    valign: VAlign,
    keep_readable: bool,
) -> Shape {
    let along = m.transform_vector2(DVec2::from_angle(angle)).normalize_or_zero();
    let way = if keep_readable { readable(along) } else { along };
    let (back, mirrored) = (way != along, m.matrix2.determinant() < 0.0);
    let align = match align {
        Align::Left if back => Align::Right,
        Align::Right if back => Align::Left,
        a => a,
    };
    let valign = match valign {
        VAlign::Top if back != mirrored => VAlign::Base,
        VAlign::Base if back != mirrored => VAlign::Top,
        v => v,
    };
    Shape::Text { at: m.transform_point2(at), height, text, angle: way.to_angle(), align, valign }
}

impl Shape {
    /// The shape moved, turned, mirrored and stretched by `m`. Paper sizes keep their numbers: they
    /// are to be drawn [`mean_scale`] times bigger. Arcs that become no arcs are cut into chords at
    /// most `tol` off. Dimensions, notes and inserts must be taken apart first.
    pub(crate) fn transformed(&self, m: &DAffine2, tol: f64) -> Shape {
        let on = |p: DVec2| m.transform_point2(p);
        let way = |v: DVec2| m.transform_vector2(v);
        let mirrored = m.matrix2.determinant() < 0.0;
        // An arc of the ellipse with these arms, counterclockwise again after a mirror.
        let ellipse = |center: DVec2, p: DVec2, q: DVec2, start: f64, end: f64| {
            let (q, start, end) = if mirrored { (-q, -end, -start) } else { (q, start, end) };
            let (major, ratio, ahead) = main_axes(p, q);
            let whole = end - start >= TAU - 1e-9;
            let (start, end) = if whole { (0.0, TAU) } else { (start - ahead, end - ahead) };
            Shape::Ellipse { center, major, ratio, start, end }
        };
        match self {
            Self::Line(a, b) => Self::Line(on(*a), on(*b)),
            Self::Circle { center, radius } => match even_scale(&m.matrix2) {
                Some(k) => Self::Circle { center: on(*center), radius: radius * k },
                None => ellipse(on(*center), way(DVec2::X * *radius), way(DVec2::Y * *radius), 0.0, TAU),
            },
            Self::Arc { center, radius, start, end } => match even_scale(&m.matrix2) {
                Some(k) => {
                    let (from, to) = if mirrored { (*end, *start) } else { (*start, *end) };
                    let first = way(DVec2::from_angle(from)).to_angle();
                    Self::Arc { center: on(*center), radius: radius * k, start: first, end: first + (to - from).abs() }
                }
                None => ellipse(on(*center), way(DVec2::X * *radius), way(DVec2::Y * *radius), *start, *end),
            },
            Self::Ellipse { center, major, ratio, start, end } => {
                ellipse(on(*center), way(*major), way(major.perp() * *ratio), *start, *end)
            }
            Self::Path(p) => Self::Path(path(p, m, tol)),
            Self::Hatch(loops) => Self::Hatch(loops.iter().map(|p| path(p, m, tol)).collect()),
            Self::Fill(f) => Self::Fill(Fill {
                name: f.name.clone(),
                loops: f.loops.iter().map(|p| path(p, m, tol)).collect(),
                lines: f.lines.iter().map(|l| l.transformed(m)).collect(),
                size: f.size.map(|s| s.transformed(m)),
            }),
            Self::Solid(p) => Self::Solid(p.map(on)),
            Self::Text { at, height, text, angle, align, valign } => {
                text_under(m, *at, *height, text.clone(), *angle, *align, *valign, mirrored)
            }
            Self::Curve(c) => {
                let at = |p: &DVec3| on(p.truncate()).extend(p.z);
                Self::Curve(Polyline::new(c.points().iter().map(at).collect(), c.is_closed()).unwrap_or_else(|_| c.clone()))
            }
            Self::Image(p) => Self::Image(p.placed(on)),
            Self::Styled(t) => Self::Styled(Box::new(t.transformed(m))),
            Self::Wide(w) => Self::Wide(Box::new(w.transformed(m))),
            Self::Dimension(_) | Self::Leader { .. } | Self::Note(_) | Self::Insert(_) => self.clone(),
        }
    }
}

/// One of the shapes an entity is drawn with, and its look.
struct Piece<'a> {
    shape: Cow<'a, Shape>,
    ink: Ink,
    pen: Pen,
    letters: Letters,
}

impl Entity {
    /// What it is drawn with at a plot scale. `letters` are those of the entity.
    fn pieces<'a>(&'a self, scale: f64, letters: Letters) -> Vec<Piece<'a>> {
        if let Shape::Dimension(d) = &self.shape
            && let Some(letters) = d.own_letters()
        {
            return self.of_dimension(d, scale, letters);
        }
        let formatted = match &self.shape {
            Shape::Styled(t) => Some(&**t),
            Shape::Note(n) => n.given.as_ref().and_then(|g| g.text.as_ref()),
            _ => None,
        };
        let parts: Vec<Cow<'a, Shape>> = match self.shape.drawn_in(scale, letters) {
            Cow::Borrowed(all) => all.iter().map(Cow::Borrowed).collect(),
            Cow::Owned(all) => all.into_iter().map(Cow::Owned).collect(),
        };
        let piece = |shape: Cow<'a, Shape>| {
            let (ink, pen) = self.shape.look_of(&shape, self.ink, self.pen);
            Piece { shape, ink, pen, letters }
        };
        let mut out: Vec<Piece<'a>> = parts.into_iter().map(piece).collect();
        if let Some(t) = formatted {
            out.retain(|p| !matches!(*p.shape, Shape::Text { .. }));
            out.extend(t.runs().into_iter().map(|r| {
                let (ink, letters) = (r.ink.unwrap_or(self.ink), r.letters);
                Piece { shape: Cow::Owned(r.shape(scale)), ink, pen: self.pen, letters }
            }));
        }
        out
    }

    /// The lines, arrows and text of a dimension in a style of an office.
    fn of_dimension(&self, dimension: &Dimension, scale: f64, letters: Letters) -> Vec<Piece<'static>> {
        let mut out = Vec::new();
        for drawn in dimension.drawn(scale, letters) {
            for (k, part) in drawn.parts.iter().enumerate() {
                let (own, pen) = drawn.look(k).unwrap_or_default();
                // `ByBlock` is what the dimension itself has.
                let (ink, pen) = (if own == Ink::ByBlock { self.ink } else { own }, pen.in_block(self.pen, None));
                let Shape::Insert(head) = part else {
                    out.push(Piece { shape: Cow::Owned(part.clone()), ink, pen, letters });
                    continue;
                };
                let m = head.transform(scale);
                let block = head.block.drawing.flat();
                for e in &block.entities {
                    let layer = &block.layers[e.layer];
                    let on_host = layer.name == "0";
                    for p in e.pieces(1.0, letters) {
                        let ink = match p.ink {
                            Ink::ByBlock => ink,
                            Ink::ByLayer if !on_host => Ink::Index(layer.color),
                            own => own,
                        };
                        let own = if on_host { p.pen } else { Pen { lineweight: p.pen.lineweight.or(Some(layer.lineweight)), ..p.pen } };
                        let shape = p.shape.transformed(&m, 1e-3 * mean_scale(&m.matrix2));
                        out.push(Piece { shape: Cow::Owned(shape), ink, pen: own.in_block(pen, None), letters });
                    }
                }
            }
        }
        out
    }

    /// A formatted text as plain ones, sized with the drawing.
    fn taken_apart(&self, out: &mut Vec<Entity>) {
        let part = |Piece { shape, ink, pen, letters }: Piece| {
            Entity { ink, pen, scale: Some(1.0), letters: Some(letters), shape: shape.into_owned(), ..*self }
        };
        out.extend(self.pieces(1.0, Letters::default()).into_iter().map(part));
    }
}

impl PatternLine {
    fn transformed(&self, m: &DAffine2) -> Self {
        let along = m.transform_vector2(DVec2::from_angle(self.angle));
        let k = along.length();
        Self {
            angle: along.to_angle(),
            base: m.transform_point2(self.base),
            step: m.transform_vector2(self.step),
            dashes: self.dashes.iter().map(|d| d * k).collect(),
        }
    }
}

/// Where the entities of one layer of a block go, `None` for those of a frozen one.
#[derive(Debug, Clone, Copy)]
enum Spot {
    /// The layer of the insert: what lies on layer `0`.
    Host,
    At(usize),
}

/// Where a block is put: what holds for everything it shows.
struct Put<'a> {
    /// The entity it is drawn as, on a layer of the finished drawing.
    host: &'a Entity,
    /// The external reference it lies in.
    link: Option<&'a Block>,
    /// Where the block it lies in was put, and that one's plot scale.
    outer: DAffine2,
    scale: f64,
    /// The plot scale of the drawing itself, for line widths and dashes: CAD programs size those
    /// for the sheet, however much a block is stretched.
    pens: f64,
    depth: usize,
}

/// A drawing being taken apart.
struct Flattening<'a> {
    out: Drawing,
    /// Whether nothing on a layer of `out` is to be seen, blocks put on it included.
    gone: Vec<bool>,
    /// The layers to hide besides the frozen ones, by the names they have on the drawing.
    hidden: &'a dyn Fn(&str) -> bool,
    /// Place of a layer by its name in upper case.
    layers: HashMap<String, usize>,
    /// Where the layers of a block went, by the block and the external reference it lies in.
    known: HashMap<(*const Block, *const Block), Rc<[Option<Spot>]>>,
    /// How far curves that turn into chords may be off.
    tol: f64,
}

impl Flattening<'_> {
    fn layer(&mut self, layer: Layer) -> usize {
        *self.layers.entry(layer.name.to_ascii_uppercase()).or_insert_with(|| {
            self.gone.push(layer.frozen || (self.hidden)(&layer.name));
            self.out.layers.push(layer);
            self.out.layers.len() - 1
        })
    }

    /// The letters a text of a block needs of its own on a layer of the finished drawing.
    fn own_letters(&self, shape: &Shape, letters: Letters, layer: usize) -> Option<Letters> {
        Some(letters).filter(|l| shape.on_paper() && *l != self.out.layers[layer].letters)
    }

    fn spots(&mut self, block: &Block, link: Option<&Block>) -> Rc<[Option<Spot>]> {
        let key = (std::ptr::from_ref(block), link.map_or(std::ptr::null(), std::ptr::from_ref));
        if let Some(known) = self.known.get(&key) {
            return Rc::clone(known);
        }
        let spots = block.drawing.layers.iter().map(|l| match l.name.as_str() {
            _ if l.frozen => None,
            "0" => Some(Spot::Host),
            name => {
                let shown = link.and_then(|b| b.link.as_ref()).map_or_else(|| l.clone(), |k| k.shown(l));
                let place = self.layer(Layer { name: host_layer(link.map(|b| b.name.as_str()), name), ..shown });
                (!self.gone[place]).then_some(Spot::At(place))
            }
        });
        let spots: Rc<[Option<Spot>]> = spots.collect();
        self.known.insert(key, Rc::clone(&spots));
        spots
    }

    /// Add what an insert shows.
    fn explode(&mut self, insert: &Insert, put: &Put) {
        let block = &*insert.block;
        let host = put.host;
        let link = if block.link.is_some() { Some(block) } else { put.link };
        if put.depth >= MAX_DEPTH {
            return;
        }
        let m = put.outer * insert.transform(put.scale);
        let own = block.drawing.plot_scale;
        let times = mean_scale(&m.matrix2);
        let spots = self.spots(block, link);
        // A reference can be shown in one colour and line weight.
        let all = link.and_then(|b| b.link.as_ref());
        let (one_color, one_weight) = all.map_or((None, None), |l| (l.color, l.lineweight));
        // `ByBlock` is the colour the insert is seen in, which can be that of its layer.
        let outside = match host.ink {
            Ink::ByLayer => Ink::Index(self.out.layers[host.layer].color),
            ink => ink,
        };
        let under = Pen::of(&self.out.layers[host.layer]);
        let look = |ink: Ink, pen: Pen, spot: Spot| {
            let layer = match spot {
                Spot::Host => host.layer,
                Spot::At(layer) => layer,
            };
            let ink = match (one_color, ink) {
                (Some(_), _) if matches!(spot, Spot::At(_)) => Ink::ByLayer,
                (Some(c), _) => Ink::Index(c),
                (None, Ink::ByBlock) if host.ink == Ink::ByLayer && layer == host.layer => Ink::ByLayer,
                (None, Ink::ByBlock) => outside,
                (None, ink) => ink,
            };
            let pen = pen.in_block(host.pen, (layer != host.layer).then_some(under));
            (layer, ink, Pen { lineweight: one_weight.or(pen.lineweight), ..pen })
        };
        let before = self.out.entities.len();
        for e in &block.drawing.entities {
            let Some(spot) = spots[e.layer] else { continue };
            let (layer, ink, pen) = look(e.ink, e.pen, spot);
            let paper = e.scale.unwrap_or(own);
            if let Shape::Insert(i) = &e.shape {
                let host = Entity { ink, pen, ..Entity::new(layer, Shape::Line(DVec2::ZERO, DVec2::ZERO)) };
                self.explode(i, &Put { host: &host, link, outer: m, scale: paper, pens: put.pens, depth: put.depth + 1 });
                continue;
            }
            if self.out.layers[layer].off {
                continue;
            }
            for Piece { shape, ink, pen, letters } in e.pieces(paper, block.drawing.letters_of(e)) {
                let (_, ink, pen) = look(ink, pen, spot);
                let sized = matches!(*shape, Shape::Text { .. } | Shape::Hatch(_));
                let scale = Some(if sized { paper * times } else { put.pens });
                let letters = self.own_letters(&shape, letters, layer);
                self.out.entities.push(Entity { layer, ink, pen, scale, letters, shape: shape.transformed(&m, self.tol) });
            }
        }
        for (def, value) in insert.shown() {
            // A block of nothing but attributes may have no layers at all.
            let Some(spot) = spots.get(def.layer).copied().unwrap_or(Some(Spot::Host)) else { continue };
            // One that came with a file has the insert's colour, any other what the insert says.
            let ink = if def.ink == Ink::ByBlock && def.styled.is_none() { host.ink } else { def.ink };
            let (layer, ink, pen) = look(ink, def.pen.unwrap_or(host.pen), spot);
            if self.out.layers[layer].off {
                continue;
            }
            let shape = def.text(value, &m, true);
            let own_letters = self.own_letters(&shape, block.letters_of(def), layer);
            let text = Entity { layer, shape, ink, pen, scale: Some(own * times), letters: own_letters };
            if def.styled.is_some() { text.taken_apart(&mut self.out.entities) } else { self.out.entities.push(text) }
        }
        let corners = |c: &Vec<DVec2>| c.iter().map(|p| m.transform_point2(*p)).collect::<Vec<_>>();
        if let Some(window) = insert.clip.as_ref().and_then(|c| Window::outline(&corners(c))) {
            for e in self.out.entities.split_off(before) {
                let letters = self.out.letters_of(&e);
                let seen = window.cut_in(&e.shape, e.scale.unwrap_or(1.0), letters);
                self.out.entities.extend(seen.into_iter().map(|shape| Entity { shape, ..e }));
            }
        }
    }
}

impl Drawing {
    /// The drawing with every block replaced by what it shows, and what lies on layers that are
    /// frozen or off left out. Shapes of blocks carry the plot scale they are drawn at. Notes with
    /// leaders in a colour or line weight of their own are taken apart too.
    pub fn flat(&self) -> Cow<'_, Drawing> {
        self.flat_without(&|_| false, None)
    }

    /// [`Drawing::flat`] with the layers `hidden` names left out too, those of blocks and external
    /// references by the names they have here. As in CAD programs, hiding the layer a block is put
    /// on hides all of it. `tol` is how far chords may lie off an arc that a block stretches.
    pub(super) fn flat_without(&self, hidden: &dyn Fn(&str) -> bool, tol: Option<f64>) -> Cow<'_, Drawing> {
        let plain = self.layers.iter().all(|l| !l.frozen && !l.off && !hidden(&l.name))
            && self.entities.iter().all(|e| match &e.shape {
                Shape::Insert(_) => false,
                Shape::Note(n) => n.ink == Ink::ByLayer && n.lineweight.is_none() && n.given.is_none(),
                Shape::Styled(_) => false,
                Shape::Dimension(d) => d.style().cad.is_none(),
                _ => true,
            });
        if plain {
            return Cow::Borrowed(self);
        }
        let scale = self.resolved_scale();
        let mut layers = HashMap::new();
        for (i, l) in self.layers.iter().enumerate() {
            layers.entry(l.name.to_ascii_uppercase()).or_insert(i);
        }
        let mut flat = Flattening {
            out: Drawing {
                layers: self.layers.clone(),
                plot_scale: scale,
                frame: self.frame,
                page: self.page,
                ..Drawing::default()
            },
            gone: self.layers.iter().map(|l| l.frozen || hidden(&l.name)).collect(),
            hidden,
            layers,
            known: HashMap::new(),
            tol: tol.unwrap_or_else(|| 1e-4 * self.bounds_at(scale, |_| true).map_or(1.0, |(lo, hi)| (hi - lo).length())),
        };
        for e in &self.entities {
            if flat.gone[e.layer] {
                continue;
            }
            match &e.shape {
                Shape::Insert(i) => {
                    let scale = e.scale.unwrap_or(scale);
                    let put = Put { host: e, link: None, outer: DAffine2::IDENTITY, scale, pens: scale, depth: 0 };
                    flat.explode(i, &put);
                }
                _ if self.layers[e.layer].off => {}
                Shape::Note(n) if n.ink != Ink::ByLayer || n.lineweight.is_some() || n.given.is_some() => {
                    for Piece { shape, ink, pen, letters } in e.pieces(e.scale.unwrap_or(scale), self.letters_of(e)) {
                        flat.out.entities.push(Entity { ink, pen, letters: Some(letters), shape: shape.into_owned(), ..*e });
                    }
                }
                Shape::Styled(_) => e.taken_apart(&mut flat.out.entities),
                Shape::Dimension(d) if d.style().cad.is_some() => {
                    for Piece { shape, ink, pen, letters } in e.pieces(e.scale.unwrap_or(scale), self.letters_of(e)) {
                        let letters = flat.own_letters(&shape, letters, e.layer);
                        flat.out.entities.push(Entity { ink, pen, letters, shape: shape.into_owned(), ..*e });
                    }
                }
                _ => flat.out.entities.push(e.clone()),
            }
        }
        Cow::Owned(flat.out)
    }
}
