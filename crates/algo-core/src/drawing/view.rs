//! Views of solids, meshes and curves on a plane, with hidden lines worked out exactly: every
//! edge piece is cut where it passes behind a triangle, so there is no raster and no resolution.
//!
//! What hides what is decided on the mesh, whose edges follow the exact edges chord by chord.
//! What is drawn is the exact line, arc or ellipse that the chord stands for.

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};

use glam::{DMat3, DVec2, DVec3};

use super::merge::{Piece, Rank, chain, ellipse_angle, ellipse_axes, join};
use super::source::{SharpEdge, Source, Surf, extent};
use super::{Drawing, Layer, Linetype, Path, Shape, bad, layer_name, unit};
use crate::brep_bool::analytic::AnalyticSurface;
use crate::error::Result;
use crate::geometry::Polyline;

/// Where a drawing's axes point in space. The drawing's origin is the world origin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ViewFrame {
    /// The drawing's x axis.
    pub right: DVec3,
    /// The drawing's y axis.
    pub up: DVec3,
    /// From the model towards the viewer.
    pub eye: DVec3,
}

/// Whether a direction runs along x, y or z.
pub(super) fn along_axis(v: DVec3) -> bool {
    v.to_array().iter().filter(|x| x.abs() < 1e-6).count() == 2
}

impl ViewFrame {
    pub const NAMES: [&str; 7] = ["top", "bottom", "front", "back", "left", "right", "iso"];

    /// Looking along `direction`, with world z up, or world y for a view straight up or down.
    pub fn looking(direction: DVec3) -> Result<Self> {
        let mut eye = -unit(direction, "a view direction")?;
        // Snap directions that are along an axis but for rounding, so plans come out exact.
        for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
            if eye.dot(axis).abs() > 1.0 - 1e-14 {
                eye = axis * eye.dot(axis).signum();
            }
        }
        let vertical = eye.z.abs() > 1.0 - 1e-9;
        let right = if vertical { DVec3::Y } else { DVec3::Z }.cross(eye).normalize();
        Ok(Self { right, up: eye.cross(right).normalize(), eye })
    }

    pub fn named(name: &str) -> Result<Self> {
        let eye = match name.trim().to_ascii_lowercase().as_str() {
            "top" | "plan" => DVec3::Z,
            "bottom" => DVec3::NEG_Z,
            "front" => DVec3::NEG_Y,
            "back" => DVec3::Y,
            "left" => DVec3::NEG_X,
            "right" => DVec3::X,
            "iso" => DVec3::new(1.0, -1.0, 1.0),
            _ => return Err(bad(format!("unknown view '{name}'; use {}", Self::NAMES.join(", ")))),
        };
        Self::looking(-eye)
    }

    /// `p` as drawing x and y, and height towards the viewer.
    pub(crate) fn project(&self, p: DVec3) -> DVec3 {
        DVec3::new(p.dot(self.right), p.dot(self.up), p.dot(self.eye))
    }

    pub(crate) fn flat(&self, p: DVec3) -> DVec2 {
        self.project(p).truncate()
    }

    /// The point in space at drawing position `p` and height `h`.
    pub(crate) fn lift(&self, p: DVec2, h: f64) -> DVec3 {
        self.right * p.x + self.up * p.y + self.eye * h
    }
}

/// What a view shows.
#[derive(Debug, Clone)]
pub struct ViewSpec {
    pub frame: ViewFrame,
    /// Draw hidden lines, dashed, on their own layer.
    pub hidden: bool,
    /// Mesh edges are drawn where the surface turns more than this.
    pub crease_deg: f64,
    /// Put before the layer names, one per item (the last repeats).
    pub prefixes: Vec<String>,
}

/// The exact shape a chord stands for, and where on it the chord's ends lie.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Exact {
    Line(DVec2, DVec2),
    Circle { center: DVec2, radius: f64, from: f64, to: f64 },
    Ellipse { center: DVec2, major: DVec2, ratio: f64, from: f64, to: f64 },
}

impl Exact {
    /// The part between `s` and `t`, as fractions of the chord.
    fn part(&self, s: f64, t: f64) -> Piece {
        let span = |from: f64, to: f64| {
            let (a, b) = (from + (to - from) * s, from + (to - from) * t);
            (a.min(b), a.max(b))
        };
        match *self {
            Self::Line(a, b) => Piece::Line(a.lerp(b, s), a.lerp(b, t)),
            Self::Circle { center, radius, from, to } => {
                let (start, end) = span(from, to);
                Piece::Circle { center, radius, start, end }
            }
            Self::Ellipse { center, major, ratio, from, to } => {
                let (start, end) = span(from, to);
                Piece::Ellipse { center, major, ratio, start, end }
            }
        }
    }
}

/// A straight piece of an edge on the mesh, in view coordinates.
pub(crate) struct Chord {
    pub a: DVec3,
    pub b: DVec3,
    pub exact: Exact,
    pub item: usize,
    /// For the outline of a round surface (or an edge crossing it), that surface, which can never hide its own outline
    /// (its mesh can, by a hair).
    pub round: Option<u32>,
    /// Known to be hidden by the solid it belongs to.
    pub turned_away: bool,
}

/// A curve on the drawing plane recognized from points on it.
#[derive(Debug, Clone, Copy)]
pub(crate) enum FlatCurve {
    Line,
    Circle { center: DVec2, radius: f64 },
    Ellipse { center: DVec2, major: DVec2, ratio: f64 },
    Free,
}

/// The circle through points of a plane curve, if they all lie on one to within `tol`.
pub(crate) fn fit_circle(p: &[DVec2], tol: f64) -> Option<(DVec2, f64)> {
    if p.len() < 4 {
        return None;
    }
    let mid = p.iter().sum::<DVec2>() / p.len() as f64;
    let spread = p.iter().map(|q| q.distance(mid)).fold(0.0, f64::max);
    if spread <= tol {
        return None;
    }
    let (mut m, mut rhs) = (DMat3::ZERO, DVec3::ZERO);
    for &q in p {
        let q = (q - mid) / spread;
        let row = q.extend(1.0);
        m += DMat3::from_cols(row * row.x, row * row.y, row * row.z);
        rhs -= row * q.length_squared();
    }
    if m.determinant().abs() < 1e-14 {
        return None;
    }
    let s = m.inverse() * rhs;
    let c = -0.5 * s.truncate();
    let radius = (c.length_squared() - s.z).max(0.0).sqrt() * spread;
    let center = mid + c * spread;
    p.iter().all(|q| (q.distance(center) - radius).abs() <= tol).then_some((center, radius))
}

/// The circle in space through points, as its centre and two radii square to each other.
fn fit_circle_3d(p: &[DVec3], tol: f64) -> Option<(DVec3, DVec3, DVec3)> {
    let o = p[0];
    let far = *p.iter().max_by(|a, b| a.distance(o).total_cmp(&b.distance(o)))?;
    let e1 = (far - o).try_normalize()?;
    let off = |q: DVec3| (q - o) - e1 * (q - o).dot(e1);
    let side = p.iter().map(|&q| off(q)).max_by(|a, b| a.length().total_cmp(&b.length()))?;
    if side.length() <= 10.0 * tol {
        return None;
    }
    let e2 = side.normalize();
    let n = e1.cross(e2);
    if p.iter().any(|&q| (q - o).dot(n).abs() > tol) {
        return None;
    }
    let flat: Vec<DVec2> = p.iter().map(|&q| DVec2::new((q - o).dot(e1), (q - o).dot(e2))).collect();
    let (c, r) = fit_circle(&flat, tol)?;
    Some((o + e1 * c.x + e2 * c.y, e1 * r, e2 * r))
}

/// Whether points lie on one straight line to within `tol`.
pub(crate) fn is_straight(p: &[DVec2], tol: f64) -> bool {
    let Some(&far) = p.iter().max_by(|a, b| a.distance(p[0]).total_cmp(&b.distance(p[0]))) else { return true };
    let Some(d) = (far - p[0]).try_normalize() else { return true };
    p.iter().all(|&q| d.perp_dot(q - p[0]).abs() <= tol)
}

/// What a curve through `samples` looks like in the view.
fn recognize(frame: &ViewFrame, samples: &[DVec3], tol: f64) -> FlatCurve {
    let flat: Vec<DVec2> = samples.iter().map(|&p| frame.flat(p)).collect();
    if is_straight(&flat, tol) {
        return FlatCurve::Line;
    }
    if let Some((center, radius)) = fit_circle(&flat, tol) {
        return FlatCurve::Circle { center, radius };
    }
    if let Some((c, u, v)) = fit_circle_3d(samples, tol) {
        let (major, ratio) = ellipse_axes(frame.flat(u), frame.flat(v));
        if ratio > 1e-6 {
            return FlatCurve::Ellipse { center: frame.flat(c), major, ratio };
        }
    }
    FlatCurve::Free
}

/// `to` moved by full turns to within half a turn of `from`.
fn unwrap_to(from: f64, to: f64) -> f64 {
    from + (to - from + PI).rem_euclid(TAU) - PI
}

impl FlatCurve {
    /// The part of the curve between two points on it, less than half a turn apart.
    fn between(&self, p: DVec2, q: DVec2) -> Exact {
        match *self {
            Self::Line | Self::Free => Exact::Line(p, q),
            Self::Circle { center, radius } => {
                let from = (p - center).to_angle();
                Exact::Circle { center, radius, from, to: unwrap_to(from, (q - center).to_angle()) }
            }
            Self::Ellipse { center, major, ratio } => {
                let from = ellipse_angle(center, major, ratio, p);
                let to = unwrap_to(from, ellipse_angle(center, major, ratio, q));
                Exact::Ellipse { center, major, ratio, from, to }
            }
        }
    }
}

/// The exact outline of a curved face seen edge-on.
enum Rim {
    Line(DVec3, DVec3),
    Circle(DVec3, f64),
}

/// Where `surf` turns away from the viewer near `p`.
fn rim(surf: &Surf, eye: DVec3, p: DVec3) -> Option<Rim> {
    let Surf::Known(s) = surf else { return None };
    match *s {
        AnalyticSurface::Cylinder { origin, axis, radius, .. } => {
            let side = axis.cross(eye).try_normalize().filter(|_| axis.cross(eye).length() > 1e-6)?;
            let side = if (p - origin).dot(side) < 0.0 { -side } else { side };
            Some(Rim::Line(origin + side * radius, axis))
        }
        AnalyticSurface::Sphere { center, radius, .. } => Some(Rim::Circle(center, radius)),
        AnalyticSurface::Cone { apex, axis, half_angle, .. } => {
            let flat = eye - axis * eye.dot(axis);
            let e1 = flat.try_normalize()?;
            let e2 = axis.cross(e1);
            let cos = half_angle.tan() * eye.dot(axis) / flat.length();
            if cos.abs() >= 1.0 {
                return None;
            }
            let sin = (1.0 - cos * cos).sqrt();
            let sin = if (p - apex).dot(e2) < 0.0 { -sin } else { sin };
            Some(Rim::Line(apex, axis * half_angle.cos() + (e1 * cos + e2 * sin) * half_angle.sin()))
        }
        AnalyticSurface::Plane { .. } => None,
    }
}

/// `p` moved along a rim until it meets the faces around it, so an outline ends exactly at the
/// edge that bounds it.
fn on_rim(rim: &Rim, eye: DVec3, p: DVec3, ends_at: &[&Surf], reach: f64) -> DVec3 {
    let at = |p: DVec3| match *rim {
        Rim::Line(o, d) => o + d * (p - o).dot(d),
        Rim::Circle(c, r) => {
            let rel = p - c;
            c + (rel - eye * rel.dot(eye)).normalize_or_zero() * r
        }
    };
    let tangent = |p: DVec3| match *rim {
        Rim::Line(_, d) => d,
        Rim::Circle(c, _) => eye.cross(p - c).normalize_or_zero(),
    };
    let start = at(p);
    let mut best: Option<DVec3> = None;
    for s in ends_at {
        let mut x = start;
        let mut done = false;
        for _ in 0..20 {
            let Some((d, n)) = s.eval(x) else { break };
            if d.abs() <= 1e-10 * (1.0 + reach) {
                done = true;
                break;
            }
            let along = n.dot(tangent(x));
            if along.abs() < 1e-3 {
                break;
            }
            x = at(x - tangent(x) * (d / along));
            if !x.is_finite() || x.distance(start) > reach {
                break;
            }
        }
        if done && best.is_none_or(|b| x.distance(start) < b.distance(start)) {
            best = Some(x);
        }
    }
    best.unwrap_or(start)
}

/// A solid's edge, chord by chord. Where a round face beside it turns away from the viewer inside
/// a chord, the chord is split at the exact point, so the edge ends where that face's outline does.
fn edge_chords(source: &Source, edge: &SharpEdge, item: usize, frame: &ViewFrame, size: f64, out: &mut Vec<Chord>) {
    let SharpEdge { points, samples, sides, convex } = edge;
    let curve = recognize(frame, samples, 1e-7 * size);
    let surfs = sides.map(|s| &source.surfs[s as usize]);
    let faces = |s: &Surf, p: DVec3| s.eval(p).map_or(0.0, |e| e.1.dot(frame.eye));
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let along = b - a;
        let mut cuts: Vec<(f64, DVec3, u32)> = Vec::new();
        for k in 0..2 {
            let (surf, other) = (surfs[k], surfs[1 - k]);
            if surf.is_flat() || matches!(surf, Surf::General(..)) || sides[0] == sides[1] {
                continue;
            }
            let (from, to) = (faces(surf, a), faces(surf, b));
            if from * to >= 0.0 || from.abs().min(to.abs()) <= 1e-9 {
                continue;
            }
            let mid = a.lerp(b, from / (from - to));
            let Some(rim) = rim(surf, frame.eye, mid) else { continue };
            let p = on_rim(&rim, frame.eye, mid, &[other], along.length());
            let t = (p - a).dot(along) / along.length_squared();
            let met = other.eval(p).is_some_and(|e| e.0.abs() <= 1e-7 * size);
            if met && t > 1e-6 && t < 1.0 - 1e-6 {
                cuts.push((t, p, sides[k]));
            }
        }
        cuts.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut from = (0.0, a);
        for (t, p) in cuts.iter().map(|c| (c.0, c.1)).chain([(1.0, b)]) {
            let middle = a.lerp(b, 0.5 * (from.0 + t));
            out.push(Chord {
                a: frame.project(a.lerp(b, from.0)),
                b: frame.project(a.lerp(b, t)),
                exact: curve.between(frame.flat(from.1), frame.flat(p)),
                item,
                round: cuts.first().map(|c| c.2),
                // On an outward edge one face towards the viewer shows it; an inward edge needs both.
                turned_away: !cuts.is_empty()
                    && if *convex {
                        surfs.iter().all(|s| faces(s, middle) <= 1e-7)
                    } else {
                        surfs.iter().any(|s| faces(s, middle) < -1e-7)
                    },
            });
            from = (t, p);
        }
    }
}

/// Every line that a view of `source` may draw, whether or not something hides it.
pub(crate) fn feature_chords(source: &Source, item: usize, frame: &ViewFrame, crease_deg: f64, size: f64) -> Vec<Chord> {
    let mut out = Vec::new();
    for edge in &source.edges {
        edge_chords(source, edge, item, frame, size, &mut out);
    }
    let chord = |a: DVec3, b: DVec3, exact: Exact, round: Option<u32>| Chord {
        a: frame.project(a),
        b: frame.project(b),
        exact,
        item,
        round,
        turned_away: false,
    };
    if let Some(c) = &source.curve {
        for (a, b) in c.segments() {
            out.push(chord(a, b, Exact::Line(frame.flat(a), frame.flat(b)), None));
        }
        return out;
    }

    // Mesh edges with the triangles on either side.
    let mut sides: HashMap<(u32, u32), Vec<u32>> = HashMap::with_capacity(source.faces.len() * 3 / 2);
    for (t, f) in source.faces.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (f[k], f[(k + 1) % 3]);
            sides.entry((a.min(b), a.max(b))).or_default().push(t as u32);
        }
    }
    let mut sides: Vec<((u32, u32), Vec<u32>)> = sides.into_iter().collect();
    sides.sort_unstable();
    let normals: Vec<DVec3> = source
        .faces
        .iter()
        .map(|f| {
            let [a, b, c] = f.map(|i| source.vertices[i as usize]);
            (b - a).cross(c - a).normalize_or_zero()
        })
        .collect();
    let exact = !source.surfs.is_empty();
    // A flat face's own normal says which way it faces: its triangles' normals carry rounding,
    // which matters for a wall seen exactly edge-on.
    let facing = |t: u32| {
        let n = match source.surf(t as usize) {
            Some(Surf::Known(AnalyticSurface::Plane { normal, .. })) => *normal,
            _ => normals[t as usize],
        };
        n.dot(frame.eye) > if exact { 1e-7 } else { 1e-9 }
    };
    let min_cos = crease_deg.to_radians().cos();
    if !exact {
        for ((i, j), tris) in &sides {
            let drawn = match tris[..] {
                [s, t] => normals[s as usize].dot(normals[t as usize]) < min_cos - 1e-12 || facing(s) != facing(t),
                _ => true,
            };
            if drawn {
                let (a, b) = (source.vertices[*i as usize], source.vertices[*j as usize]);
                out.push(chord(a, b, Exact::Line(frame.flat(a), frame.flat(b)), None));
            }
        }
        return out;
    }

    let mut faces_at: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    let mut outline = Vec::new();
    for ((i, j), tris) in &sides {
        let [s, t] = tris[..] else { continue };
        if facing(s) == facing(t) {
            continue;
        }
        let (fs, ft) = (source.face_of[s as usize], source.face_of[t as usize]);
        if let (Some(f), Some(g)) = (fs, ft) {
            let flat = |f: u32| source.surfs[f as usize].is_flat();
            if (f == g && flat(f)) || source.sharp_pairs.contains(&(f.min(g), f.max(g))) {
                continue;
            }
        }
        faces_at.entry(*i).or_default();
        faces_at.entry(*j).or_default();
        outline.push((*i, *j, s, t));
    }
    for (f, tag) in source.faces.iter().zip(&source.face_of) {
        for v in f {
            if let (Some(list), Some(tag)) = (faces_at.get_mut(v), tag)
                && !list.contains(tag)
            {
                list.push(*tag);
            }
        }
    }
    let mut balls: BTreeMap<u32, Ball> = BTreeMap::new();
    for (i, j, s, t) in outline {
        let (a, b) = (source.vertices[i as usize], source.vertices[j as usize]);
        let mid = 0.5 * (a + b);
        let on = [s, t]
            .into_iter()
            .filter_map(|t| source.face_of[t as usize])
            .find_map(|f| Some((f, rim(&source.surfs[f as usize], frame.eye, mid)?)));
        let Some((round, rim)) = on else {
            // A cylinder seen along its axis has no outline of its own: its ends are drawn.
            let along_axis = [s, t].into_iter().any(|t| {
                matches!(source.surf(t as usize), Some(Surf::Known(AnalyticSurface::Cylinder { axis, .. }))
                    if axis.cross(frame.eye).length() <= 1e-6)
            });
            if !along_axis {
                out.push(chord(a, b, Exact::Line(frame.flat(a), frame.flat(b)), None));
            }
            continue;
        };
        let reach = 0.25 * size;
        let snap = |v: u32, p: DVec3| {
            let bounds: Vec<&Surf> = faces_at[&v]
                .iter()
                .filter(|&&f| f != round)
                .map(|&f| &source.surfs[f as usize])
                .collect();
            on_rim(&rim, frame.eye, p, &bounds, reach)
        };
        let (p, q) = (snap(i, a), snap(j, b));
        let curve = match rim {
            Rim::Line(..) => FlatCurve::Line,
            Rim::Circle(center, radius) => FlatCurve::Circle { center: frame.flat(center), radius },
        };
        if let Rim::Circle(center, radius) = rim {
            let Exact::Circle { from, to, .. } = curve.between(frame.flat(p), frame.flat(q)) else { continue };
            let entry = balls.entry(round).or_insert_with(|| (frame.project(center), radius, Vec::new()));
            entry.2.push((from.min(to), from.max(to)));
        } else {
            out.push(chord(p, q, curve.between(frame.flat(p), frame.flat(q)), Some(round)));
        }
    }
    for (round, ball) in balls {
        ball_chords(ball, |a, b, exact| {
            out.push(Chord { a, b, exact, item, round: Some(round), turned_away: false });
        });
    }
    out
}

/// A sphere's centre in view coordinates, its radius, and the angles its outline covers.
type Ball = (DVec3, f64, Vec<(f64, f64)>);

/// Chords along the outline of a sphere, over the angles its mesh's outline covers. The mesh zigzags along the outline; joining the angles first draws each part once.
///
/// Where the outline ends it touches the edge it ends on, and a straight chord there falls on the
/// wrong side of that edge. So chords start short and grow, and the very end is judged by what
/// comes just after it.
fn ball_chords((center, radius, mut spans): Ball, mut add: impl FnMut(DVec3, DVec3, Exact)) {
    const TIP: f64 = 1e-3;
    const STEP: f64 = PI / 90.0;
    const SAME: f64 = 1e-7;
    // Every span starts within one turn; those running past its end also cover the start.
    for s in &mut spans {
        let from = s.0.rem_euclid(TAU);
        *s = (from, from + s.1 - s.0);
    }
    let past: Vec<_> = spans.iter().filter(|s| s.1 > TAU).map(|s| (0.0, s.1 - TAU)).collect();
    spans.extend(past);
    spans.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut arcs: Vec<(f64, f64)> = Vec::new();
    for (from, to) in spans {
        match arcs.last_mut() {
            Some(l) if from <= l.1 + SAME => l.1 = l.1.max(to),
            _ => arcs.push((from, to)),
        }
    }
    arcs.retain(|(from, to)| to - from > SAME);
    if let [first, .., last] = arcs[..]
        && first.0 <= SAME
        && last.1 >= TAU - SAME
    {
        arcs.pop();
        arcs[0] = (last.0, first.1.max(last.1 - TAU) + TAU);
    }
    let at = |t: f64| center + (DVec2::from_angle(t) * radius).extend(0.0);
    for (from, to) in arcs {
        let whole = to - from >= TAU - SAME;
        let (from, to) = if whole { (0.0, TAU) } else { (from, to) };
        let half = 0.5 * (to - from);
        // Distances from an end to the middle, the same from both ends.
        let mut stops = vec![0.0];
        let mut next = if whole { STEP } else { 2.0 * TIP };
        while next < half - 0.5 * TIP {
            stops.push(next);
            next += if whole { STEP } else { next.min(STEP) };
        }
        stops.push(half);
        for w in stops.windows(2) {
            let judged = if w[0] == 0.0 && !whole { 0.5 * w[1] } else { w[0] };
            for (end, way) in [(from, 1.0), (to, -1.0)] {
                let angle = |d: f64| end + way * d;
                let exact = Exact::Circle { center: center.truncate(), radius, from: angle(w[0]), to: angle(w[1]) };
                add(at(angle(judged)), at(angle(w[1])), exact);
            }
        }
    }
}

/// The item and surface a triangle belongs to.
pub(crate) type Owner = (usize, Option<u32>);

/// A triangle that may hide things, in view coordinates.
#[derive(Clone, Copy)]
struct Blind {
    owner: Owner,
    /// `inside[k] · (x, y, 1)` is the distance inside edge `k`.
    inside: [DVec3; 3],
    /// Height at `(x, y)`: `height · (x, y, 1)`.
    height: DVec3,
    top: f64,
    /// Heights must differ by more than this to hide.
    slack: f64,
}

/// Everything that hides, sorted into a grid over the drawing.
pub(crate) struct Blinds {
    items: Vec<Blind>,
    lo: DVec2,
    cell: f64,
    nx: usize,
    ny: usize,
    /// For each cell, `starts[c]..starts[c + 1]` of `index`.
    starts: Vec<u32>,
    index: Vec<u32>,
    edge_slack: f64,
}

impl Blinds {
    /// `triangles` in view coordinates; `size` is the extent of everything drawn.
    pub fn new(triangles: &[(Owner, [DVec3; 3])], size: f64) -> Self {
        let edge_slack = 1e-9 * size;
        let height_slack = (1e-6 * size).max(5e-6_f64.min(1e-4 * size));
        let mut items = Vec::new();
        let mut boxes = Vec::new();
        for &(owner, [a, b, c]) in triangles {
            let n = (b - a).cross(c - a);
            let area = n.length();
            // Seen edge-on, it hides nothing.
            if area <= 1e-18 * size * size || n.z.abs() <= 1e-6 * area {
                continue;
            }
            let (b, c) = if n.z > 0.0 { (b, c) } else { (c, b) };
            let side = |p: DVec3, q: DVec3| {
                let d = (q - p).truncate().normalize_or_zero();
                DVec3::new(-d.y, d.x, d.y * p.x - d.x * p.y)
            };
            let slope = DVec2::new(-n.x / n.z, -n.y / n.z);
            items.push(Blind {
                owner,
                inside: [side(a, b), side(b, c), side(c, a)],
                height: slope.extend(a.z - slope.dot(a.truncate())),
                top: a.z.max(b.z).max(c.z),
                slack: height_slack + edge_slack * slope.length(),
            });
            boxes.push((a.min(b).min(c).truncate(), a.max(b).max(c).truncate()));
        }
        let lo = boxes.iter().fold(DVec2::splat(f64::INFINITY), |m, b| m.min(b.0));
        let hi = boxes.iter().fold(DVec2::splat(f64::NEG_INFINITY), |m, b| m.max(b.1));
        if items.is_empty() {
            return Self { items, lo: DVec2::ZERO, cell: 1.0, nx: 0, ny: 0, starts: vec![0], index: Vec::new(), edge_slack };
        }
        let span = (hi - lo).max(DVec2::splat(1e-6 * size));
        let cell = (span.x * span.y / items.len() as f64).sqrt().max(span.max_element() / 1024.0);
        let nx = (span.x / cell).ceil().max(1.0) as usize;
        let ny = (span.y / cell).ceil().max(1.0) as usize;
        let mut grid = Self { items, lo, cell, nx, ny, starts: vec![0; nx * ny + 1], index: Vec::new(), edge_slack };
        for b in &boxes {
            grid.cells(b.0, b.1).for_each(|c| grid.starts[c + 1] += 1);
        }
        for c in 0..nx * ny {
            grid.starts[c + 1] += grid.starts[c];
        }
        let mut next = grid.starts.clone();
        let mut index = vec![0u32; grid.starts[nx * ny] as usize];
        for (i, b) in boxes.iter().enumerate() {
            for c in grid.cells(b.0, b.1) {
                index[next[c] as usize] = i as u32;
                next[c] += 1;
            }
        }
        grid.index = index;
        grid
    }

    /// Cells touched by a box (grown a little, so nothing on a cell line is missed).
    fn cells(&self, lo: DVec2, hi: DVec2) -> impl Iterator<Item = usize> + use<> {
        let pad = DVec2::splat(1e-6 * self.cell);
        let a = ((lo - pad - self.lo) / self.cell).floor();
        let b = ((hi + pad - self.lo) / self.cell).floor();
        let nx = self.nx;
        let range = move |a: f64, b: f64, n: usize| {
            let first = a.max(0.0) as usize;
            let last = if b < 0.0 { 0 } else { (b as usize + 1).min(n) };
            first..last.max(first)
        };
        let xs = range(a.x, b.x, self.nx);
        range(a.y, b.y, self.ny).flat_map(move |y| xs.clone().map(move |x| y * nx + x))
    }

    /// The parts of the segment `a` to `b` that something hides, as fractions, sorted and joined.
    /// `seen` marks triangles already tried (one entry per triangle, stamped with `stamp`).
    fn hidden(&self, chord: &Chord, seen: &mut [u32], stamp: u32) -> Vec<(f64, f64)> {
        let Chord { a, b, item, round, .. } = *chord;
        let mut out = Vec::new();
        if self.items.is_empty() {
            return out;
        }
        let low = a.z.min(b.z);
        let (pa, pb) = (a.truncate().extend(1.0), b.truncate().extend(1.0));
        // Walk the cells along the segment, not its whole box, by cutting it into short steps.
        let len = a.truncate().distance(b.truncate());
        let steps = (len / (2.0 * self.cell)).ceil().max(1.0) as usize;
        for k in 0..steps {
            let p = a.lerp(b, k as f64 / steps as f64).truncate();
            let q = a.lerp(b, (k + 1) as f64 / steps as f64).truncate();
            for c in self.cells(p.min(q), p.max(q)) {
                for &i in &self.index[self.starts[c] as usize..self.starts[c + 1] as usize] {
                    if std::mem::replace(&mut seen[i as usize], stamp) == stamp {
                        continue;
                    }
                    let t = &self.items[i as usize];
                    if t.top <= low + t.slack || (round.is_some() && t.owner == (item, round)) {
                        continue;
                    }
                    let (mut from, mut to) = (0.0f64, 1.0f64);
                    // Keep where `at_a + (at_b - at_a) t` is above zero.
                    let mut keep = |at_a: f64, at_b: f64| {
                        if at_a <= 0.0 && at_b <= 0.0 {
                            to = -1.0;
                        } else if at_a <= 0.0 {
                            from = from.max(at_a / (at_a - at_b));
                        } else if at_b <= 0.0 {
                            to = to.min(at_a / (at_a - at_b));
                        }
                    };
                    for side in &t.inside {
                        keep(side.dot(pa) + self.edge_slack, side.dot(pb) + self.edge_slack);
                    }
                    keep(t.height.dot(pa) - a.z - t.slack, t.height.dot(pb) - b.z - t.slack);
                    if to > from {
                        out.push((from, to));
                    }
                }
            }
        }
        out
    }
}

/// Flat regions in front of everything (the cut faces of a section), filled by the even-odd rule.
pub(crate) struct Caps {
    /// Closed loops per solid, as segments bucketed by rows of y.
    solids: Vec<CapRows>,
}

struct CapRows {
    lo: f64,
    hi: f64,
    row: f64,
    rows: Vec<Vec<(DVec2, DVec2)>>,
}

impl Caps {
    pub fn new(solids: Vec<Vec<Vec<DVec2>>>) -> Self {
        let solids = solids
            .into_iter()
            .filter_map(|loops| {
                let segs: Vec<(DVec2, DVec2)> = loops
                    .iter()
                    .flat_map(|l| (0..l.len()).map(move |i| (l[i], l[(i + 1) % l.len()])))
                    .collect();
                let lo = segs.iter().map(|s| s.0.y).fold(f64::INFINITY, f64::min);
                let hi = segs.iter().map(|s| s.0.y).fold(f64::NEG_INFINITY, f64::max);
                if hi.partial_cmp(&lo) != Some(std::cmp::Ordering::Greater) {
                    return None;
                }
                let n = (segs.len() / 2).clamp(1, 4096);
                let row = (hi - lo) / n as f64;
                let mut rows = vec![Vec::new(); n];
                for s in segs {
                    let at = |y: f64| (((y - lo) / row) as usize).min(n - 1);
                    for r in &mut rows[at(s.0.y.min(s.1.y))..=at(s.0.y.max(s.1.y))] {
                        r.push(s);
                    }
                }
                Some(CapRows { lo, hi, row, rows })
            })
            .collect();
        Self { solids }
    }

    fn hidden(&self, a: DVec2, b: DVec2, out: &mut Vec<(f64, f64)>) {
        for s in &self.solids {
            let (y0, y1) = (a.y.min(b.y), a.y.max(b.y));
            if y1 < s.lo || y0 > s.hi {
                continue;
            }
            let at = |y: f64| (((y - s.lo) / s.row).max(0.0) as usize).min(s.rows.len() - 1);
            let mut cuts = vec![0.0, 1.0];
            for r in &s.rows[at(y0)..=at(y1)] {
                for &(p, q) in r {
                    let (da, db) = ((q - p).perp_dot(a - p), (q - p).perp_dot(b - p));
                    if (da > 0.0) != (db > 0.0) {
                        cuts.push(da / (da - db));
                    }
                }
            }
            cuts.sort_by(f64::total_cmp);
            for w in cuts.windows(2) {
                if w[1] - w[0] > 1e-9 && s.contains(a.lerp(b, 0.5 * (w[0] + w[1]))) {
                    out.push((w[0], w[1]));
                }
            }
        }
    }
}

impl CapRows {
    fn contains(&self, p: DVec2) -> bool {
        if p.y < self.lo || p.y > self.hi {
            return false;
        }
        let r = (((p.y - self.lo) / self.row) as usize).min(self.rows.len() - 1);
        self.rows[r]
            .iter()
            .filter(|(a, b)| (a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y))
            .count()
            % 2
            == 1
    }
}

/// Join spans, taking visible gaps and hidden slivers no longer than `least` for rounding.
fn tidy_spans(mut spans: Vec<(f64, f64)>, least: f64) -> Vec<(f64, f64)> {
    spans.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut joined: Vec<(f64, f64)> = Vec::with_capacity(spans.len());
    for (s, t) in spans {
        match joined.last_mut() {
            Some(l) if s <= l.1 + least => l.1 = l.1.max(t),
            _ => joined.push((s, t)),
        }
    }
    joined.retain(|(s, t)| t - s > least);
    for span in &mut joined {
        if span.0 <= least {
            span.0 = 0.0;
        }
        if span.1 >= 1.0 - least {
            span.1 = 1.0;
        }
    }
    joined
}

/// The visible and hidden pieces of `chords`; `size` is the extent of everything drawn.
pub(crate) fn split_visible(
    chords: &[Chord],
    blinds: &Blinds,
    caps: Option<&Caps>,
    size: f64,
    mut visible: impl FnMut(&Chord, Piece),
    mut hidden: impl FnMut(&Chord, Piece),
) {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(16);
    let per = chords.len().div_ceil(threads).max(256);
    let found: Vec<Vec<Vec<(f64, f64)>>> = std::thread::scope(|scope| {
        let work: Vec<_> = chords
            .chunks(per)
            .map(|part| {
                scope.spawn(move || {
                    let mut seen = vec![u32::MAX; blinds.items.len()];
                    part.iter()
                        .enumerate()
                        .map(|(i, c)| {
                            if c.turned_away {
                                return vec![(0.0, 1.0)];
                            }
                            let mut spans = blinds.hidden(c, &mut seen, i as u32);
                            if let Some(caps) = caps {
                                caps.hidden(c.a.truncate(), c.b.truncate(), &mut spans);
                            }
                            let length = c.a.truncate().distance(c.b.truncate());
                            tidy_spans(spans, (1e-5 * size / length.max(f64::MIN_POSITIVE)).clamp(1e-9, 0.5))
                        })
                        .collect()
                })
            })
            .collect();
        work.into_iter().map(|w| w.join().expect("visibility worker")).collect()
    });
    for (c, spans) in chords.iter().zip(found.into_iter().flatten()) {
        let mut at = 0.0;
        for (s, t) in spans {
            if s > at {
                visible(c, c.exact.part(at, s));
            }
            hidden(c, c.exact.part(s, t));
            at = t;
        }
        if at < 1.0 {
            visible(c, c.exact.part(at, 1.0));
        }
    }
}

/// `prefix-NAME`, or just `NAME` without a prefix.
pub(crate) fn prefixed(prefix: &str, name: &str) -> String {
    let prefix = prefix.trim();
    if prefix.is_empty() { name.into() } else { layer_name(&format!("{prefix}-{name}")) }
}

pub(crate) fn prefix_of(prefixes: &[String], item: usize) -> &str {
    prefixes.get(item).or(prefixes.last()).map_or("", String::as_str)
}

pub(crate) const VISIBLE: u8 = 1;
pub(crate) const HIDDEN: u8 = 2;

/// Size used for tolerances: the extent of everything drawn.
pub(crate) fn drawing_size(sources: &[Source]) -> Result<f64> {
    let (lo, hi) = extent(sources).ok_or_else(|| bad("there is no geometry to draw"))?;
    let size = (hi - lo).length();
    if size > 0.0 { Ok(size) } else { Err(bad("the geometry to draw has no size")) }
}

pub(crate) fn check_crease(deg: f64) -> Result<()> {
    if (0.0..=180.0).contains(&deg) {
        Ok(())
    } else {
        Err(bad(format!("crease_angle_deg must be from 0 to 180, got {deg}")))
    }
}

/// An end of what a view shows, across or up the drawing, that is seen as it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SquareEnd {
    /// Place across or up the drawing.
    at: f64,
    /// How far towards the viewer it reaches, from least to greatest.
    depth: [f64; 2],
    /// Depth gained per step up (or across) the drawing, for outlines of round surfaces that lean
    /// towards the viewer. Their depth is the one at the drawing's origin.
    lean: f64,
}

impl SquareEnd {
    pub(super) fn moved(self, by: f64) -> Self {
        Self { at: self.at + by, ..self }
    }

    pub(super) fn is_at(&self, place: f64, near: f64) -> bool {
        (self.at - place).abs() <= near
    }

    /// Whether the two are equally far from the viewer somewhere, so the size between them on the
    /// drawing is their real distance.
    pub(super) fn level_with(&self, other: &Self, near: f64) -> bool {
        (self.lean - other.lean).abs() <= 1e-6
            && self.depth[0] <= other.depth[1] + near
            && other.depth[0] <= self.depth[1] + near
    }
}

/// The least and greatest x, and y, of a view's edges, where those are seen as they are: an edge
/// ends there that runs along the drawing or straight away from the viewer, or a round surface
/// has its outline there, square to the way measured. A block seen across its corner has only
/// slanted edges at its ends, so its width on the drawing is none of its sizes.
///
/// Edges are in view coordinates, each with whether it is the outline of a round surface.
pub(crate) fn square_ends(edges: &[(DVec3, DVec3, bool)]) -> [Vec<SquareEnd>; 2] {
    // Room for corners typed to a few decimals.
    const STRAIGHT: f64 = 1e-4;
    [0, 1].map(|k| {
        let reach = edges.iter().flat_map(|e| [e.0[k], e.1[k]]);
        let (lo, hi) = reach.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
        let near = 1e-6 * (hi - lo);
        let mut ends: Vec<SquareEnd> = Vec::new();
        for &(a, b, round) in edges {
            for end in [lo, hi] {
                let way = b - a;
                let slack = STRAIGHT * way.length();
                let there = [a, b].map(|p| (p[k] - end).abs() <= near);
                let flat = way.z.abs() <= slack && way[k].abs() > 100.0 * slack;
                let away = way.z != 0.0 && way.truncate().length() <= slack;
                let found = if round && there[0] && there[1] && way[1 - k] != 0.0 {
                    let lean = way.z / way[1 - k];
                    let depth = a.z - a[1 - k] * lean;
                    SquareEnd { at: end, depth: [depth; 2], lean }
                } else if (there[0] || there[1]) && (flat || away) {
                    SquareEnd { at: end, depth: [a.z.min(b.z), a.z.max(b.z)], lean: 0.0 }
                } else {
                    continue;
                };
                if !ends.contains(&found) {
                    ends.push(found);
                }
            }
        }
        ends
    })
}

/// Draw `sources` as seen in `spec.frame`.
pub fn view_drawing(sources: &[Source], spec: &ViewSpec) -> Result<Drawing> {
    check_crease(spec.crease_deg)?;
    let size = drawing_size(sources)?;
    let frame = &spec.frame;
    let triangles: Vec<(Owner, [DVec3; 3])> = sources
        .iter()
        .enumerate()
        .flat_map(|(item, s)| {
            s.faces.iter().enumerate().map(move |(t, f)| {
                ((item, s.face_of.get(t).copied().flatten()), f.map(|i| frame.project(s.vertices[i as usize])))
            })
        })
        .collect();
    let chords: Vec<Chord> = sources
        .iter()
        .enumerate()
        .flat_map(|(i, s)| feature_chords(s, i, frame, spec.crease_deg, size))
        .collect();
    let edges: Vec<_> = chords.iter().map(|c| (c.a, c.b, c.round.is_some())).collect();
    let mut drawing = Drawing { frame: Some(*frame), square_ends: square_ends(&edges), ..Drawing::default() };
    let pieces = edge_pieces(&mut drawing, &chords, &Blinds::new(&triangles, size), None, spec, size);
    finish(&mut drawing, pieces, size);
    Ok(drawing)
}

/// Visible and hidden pieces with their layers, which are added to `drawing`.
pub(crate) fn edge_pieces(
    drawing: &mut Drawing,
    chords: &[Chord],
    blinds: &Blinds,
    caps: Option<&Caps>,
    spec: &ViewSpec,
    size: f64,
) -> Vec<(Rank, Piece)> {
    let items = chords.iter().map(|c| c.item + 1).max().unwrap_or(0);
    let mut layers = Vec::with_capacity(items);
    for i in 0..items {
        let prefix = prefix_of(&spec.prefixes, i);
        let visible = drawing.layer(Layer::new(prefixed(prefix, "VISIBLE"), 7, Linetype::Continuous, 25));
        let hidden = spec
            .hidden
            .then(|| drawing.layer(Layer::new(prefixed(prefix, "HIDDEN"), 8, Linetype::Hidden, 18)));
        layers.push((visible, hidden));
    }
    let pieces = std::cell::RefCell::new(Vec::new());
    split_visible(
        chords,
        blinds,
        caps,
        size,
        |c, p| pieces.borrow_mut().push((Rank { level: VISIBLE, layer: Some(layers[c.item].0) }, p)),
        |c, p| {
            if let Some(layer) = layers[c.item].1 {
                pieces.borrow_mut().push((Rank { level: HIDDEN, layer: Some(layer) }, p));
            }
        },
    );
    pieces.into_inner()
}

/// Join pieces and add them to the drawing, layer by layer.
pub(crate) fn finish(drawing: &mut Drawing, pieces: Vec<(Rank, Piece)>, size: f64) {
    let tol = 1e-6 * size;
    let mut shapes = chain(join(pieces, tol, size), tol);
    shapes.sort_by_key(|s| s.0);
    for (layer, shape) in shapes {
        drawing.push(layer, shape);
    }
    // Leave out layers nothing was drawn on.
    let mut used = vec![false; drawing.layers.len()];
    drawing.entities.iter().for_each(|e| used[e.layer] = true);
    let mut map = vec![0; used.len()];
    let mut kept = Vec::new();
    for (i, layer) in std::mem::take(&mut drawing.layers).into_iter().enumerate() {
        if used[i] {
            map[i] = kept.len();
            kept.push(layer);
        }
    }
    drawing.layers = kept;
    drawing.entities.iter_mut().for_each(|e| e.layer = map[e.layer]);
}

/// Curves projected onto the drawing plane, unchanged otherwise.
pub fn curves_drawing(curves: &[&Polyline], frame: &ViewFrame, layer: Layer) -> Drawing {
    let edges: Vec<_> =
        curves.iter().flat_map(|c| c.segments()).map(|(a, b)| (frame.project(a), frame.project(b), false)).collect();
    let mut drawing = Drawing { frame: Some(*frame), square_ends: square_ends(&edges), ..Drawing::default() };
    let layer = drawing.layer(Layer { name: layer_name(&layer.name), ..layer });
    for c in curves {
        let mut pts: Vec<DVec2> = c.points().iter().map(|&p| frame.flat(p)).collect();
        pts.dedup();
        if c.is_closed() && pts.len() > 1 && pts.first() == pts.last() {
            pts.pop();
        }
        match pts[..] {
            [] | [_] => {}
            [a, b] => drawing.push(layer, Shape::Line(a, b)),
            _ => drawing.push(
                layer,
                Shape::Path(Path { vertices: pts.into_iter().map(|p| (p, 0.0)).collect(), closed: c.is_closed() }),
            ),
        }
    }
    drawing
}
