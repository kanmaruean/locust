//! A drawing taken apart to plain shapes: blocks replaced by what they show, for everything that
//! draws one (SVG, PNG, the preview, the sheets' viewports).

use std::borrow::Cow;
use std::f64::consts::TAU;

use glam::{DAffine2, DMat2, DVec2, DVec3};

use super::annotate::readable;
use super::{Align, Drawing, Entity, host_layer, Fill, Ink, Insert, Layer, Path, PatternLine, Picture, Shape, VAlign};
use crate::geometry::Polyline;

/// Blocks this deep inside each other are as many as a drawing can use.
const MAX_DEPTH: usize = 64;

/// The one factor a transform makes every length bigger by, when there is one.
fn even_scale(m: &DMat2) -> Option<f64> {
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
            }),
            Self::Solid(p) => Self::Solid(p.map(on)),
            Self::Text { at, height, text, angle, align, valign } => {
                text_under(m, *at, *height, text.clone(), *angle, *align, *valign, mirrored)
            }
            Self::Curve(c) => {
                let at = |p: &DVec3| on(p.truncate()).extend(p.z);
                Self::Curve(Polyline::new(c.points().iter().map(at).collect(), c.is_closed()).unwrap_or_else(|_| c.clone()))
            }
            Self::Image(p) => {
                Self::Image(Picture { at: on(p.at), across: way(p.across), up: way(p.up), ..p.clone() })
            }
            Self::Dimension(_) | Self::Leader { .. } | Self::Note(_) | Self::Insert(_) => self.clone(),
        }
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

impl Drawing {
    /// The drawing with every block replaced by what it shows, and what lies on frozen layers left
    /// out. Shapes of blocks carry the plot scale they are drawn at. Notes with leaders in a colour
    /// of their own are taken apart too.
    pub fn flat(&self) -> Cow<'_, Drawing> {
        self.flat_without(&|_| false, None)
    }

    /// [`Drawing::flat`] with the layers `hidden` names left out too, those of blocks and external
    /// references by the names they have here. As in CAD programs, hiding the layer a block is put
    /// on hides all of it. `tol` is how far chords may lie off an arc that a block stretches.
    pub(super) fn flat_without(&self, hidden: &dyn Fn(&str) -> bool, tol: Option<f64>) -> Cow<'_, Drawing> {
        let plain = self.layers.iter().all(|l| !l.frozen && !hidden(&l.name))
            && self.entities.iter().all(|e| match &e.shape {
                Shape::Insert(_) => false,
                Shape::Note(n) => n.ink == Ink::ByLayer,
                _ => true,
            });
        if plain {
            return Cow::Borrowed(self);
        }
        let scale = self.resolved_scale();
        let tol = tol.unwrap_or_else(|| 1e-4 * self.bounds_at(scale, |_| true).map_or(1.0, |(lo, hi)| (hi - lo).length()));
        let mut out = Drawing {
            layers: self.layers.clone(),
            plot_scale: scale,
            frame: self.frame,
            page: self.page,
            ..Drawing::default()
        };
        // Hidden layers count as frozen while the blocks are taken apart, and no longer.
        let mut thaw = Vec::new();
        for l in self.all_layers().into_iter().filter(|l| hidden(&l.name)) {
            let i = out.layer(l);
            if !std::mem::replace(&mut out.layers[i].frozen, true) {
                thaw.push(i);
            }
        }
        for e in &self.entities {
            if out.layers[e.layer].frozen {
                continue;
            }
            match &e.shape {
                Shape::Insert(i) => {
                    let scale = e.scale.unwrap_or(scale);
                    out.explode(i, e, None, &DAffine2::IDENTITY, scale, scale, tol, 0);
                }
                Shape::Note(n) if n.ink != Ink::ByLayer => {
                    for part in e.shape.drawn(e.scale.unwrap_or(scale)).iter() {
                        out.entities.push(Entity { ink: e.shape.ink_of(part, e.ink), shape: part.clone(), ..*e });
                    }
                }
                _ => out.entities.push(e.clone()),
            }
        }
        thaw.into_iter().for_each(|i| out.layers[i].frozen = false);
        Cow::Owned(out)
    }

    /// Add what an insert shows. `host` is the entity it was drawn as, on a layer of this drawing;
    /// `link` the external reference it lies in; `outer` where the block it lies in was put, whose
    /// plot scale is `scale`. Lines are as thick as on the drawing itself, whose plot scale is
    /// `pen`, however big the block is put.
    #[allow(clippy::too_many_arguments)]
    fn explode(
        &mut self,
        insert: &Insert,
        host: &Entity,
        link: Option<&str>,
        outer: &DAffine2,
        scale: f64,
        pen: f64,
        tol: f64,
        depth: usize,
    ) {
        let block = &*insert.block;
        let link = if block.link.is_some() { Some(block.name.as_str()) } else { link };
        if depth >= MAX_DEPTH {
            return;
        }
        let m = *outer * insert.transform(scale);
        let own = block.drawing.plot_scale;
        let times = mean_scale(&m.matrix2);
        // What lies on layer 0 goes where the insert lies.
        let layers: Vec<Option<usize>> = block
            .drawing
            .layers
            .iter()
            .map(|l| match l.name.as_str() {
                _ if l.frozen => None,
                "0" => Some(host.layer),
                name => Some(self.layer(Layer { name: host_layer(link, name), ..l.clone() })).filter(|&i| !self.layers[i].frozen),
            })
            .collect();
        let ink = |ink: Ink, layer: &Layer| match ink {
            Ink::ByBlock => host.ink,
            Ink::ByLayer if layer.name == "0" => host.ink,
            ink => ink,
        };
        for e in &block.drawing.entities {
            let Some(layer) = layers[e.layer] else { continue };
            let ink = ink(e.ink, &block.drawing.layers[e.layer]);
            let paper = e.scale.unwrap_or(own);
            if let Shape::Insert(i) = &e.shape {
                let host = Entity { layer, ink, ..e.clone() };
                self.explode(i, &host, link, &m, paper, pen, tol, depth + 1);
                continue;
            }
            for shape in e.shape.drawn(paper).iter() {
                let scale = if matches!(shape, Shape::Text { .. } | Shape::Hatch(_)) { paper * times } else { pen };
                let ink = e.shape.ink_of(shape, ink);
                self.entities.push(Entity { layer, ink, scale: Some(scale), shape: shape.transformed(&m, tol) });
            }
        }
        for def in insert.shown() {
            // A block of nothing but attributes may have no layers at all.
            let layer = match layers.get(def.layer) {
                Some(Some(l)) => *l,
                Some(None) => continue,
                None => host.layer,
            };
            self.entities.push(Entity { layer, ink: host.ink, scale: Some(own * times), shape: insert.written(def, &m) });
        }
    }
}
