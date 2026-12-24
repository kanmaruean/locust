//! Splines, worked out exactly and cut into chords.

use glam::{DVec2, DVec3};

use super::build::{Build, Look, Place, Target};
use super::pairs::{Item, Pair};
use crate::drawing::{Path, Shape, bulge_arc};

/// Highest degree worked out; CAD programs go to 11 at most.
const MAX_DEGREE: usize = 25;

/// Each piece between two knots is halved this often at most.
const MAX_HALVINGS: u32 = 9;

/// A rational B-spline.
pub(super) struct Spline {
    pub degree: usize,
    pub knots: Vec<f64>,
    /// Control points times their weights, with the weights.
    pub points: Vec<(DVec3, f64)>,
}

impl Spline {
    /// `None` when the numbers don't make a spline.
    pub fn new(degree: usize, knots: Vec<f64>, points: &[DVec3], weights: &[f64]) -> Option<Self> {
        let whole = weights.len() == points.len() && weights.iter().all(|w| *w > 0.0);
        let weight = |k: usize| if whole { weights[k] } else { 1.0 };
        let points: Vec<(DVec3, f64)> = points.iter().enumerate().map(|(k, p)| (*p * weight(k), weight(k))).collect();
        let fits = (1..=MAX_DEGREE).contains(&degree) && points.len() > degree && knots.len() == points.len() + degree + 1;
        let rising = knots.windows(2).all(|w| w[0] <= w[1]);
        let s = Self { degree, knots, points };
        (fits && rising && s.range().1 > s.range().0).then_some(s)
    }

    /// The parameters it runs between.
    fn range(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.points.len()])
    }

    /// The point at a parameter, by de Boor's rule.
    pub fn at(&self, t: f64) -> DVec3 {
        let p = self.degree;
        // The last piece that starts at or before `t` and is no point.
        let k = self.knots.partition_point(|k| *k <= t).clamp(p + 1, self.points.len()) - 1;
        let mut d: Vec<(DVec3, f64)> = self.points[k - p..=k].to_vec();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let (lo, hi) = (self.knots[j + k - p], self.knots[j + 1 + k - r]);
                let a = if hi > lo { (t - lo) / (hi - lo) } else { 0.0 };
                d[j] = (d[j - 1].0 * (1.0 - a) + d[j].0 * a, d[j - 1].1 * (1.0 - a) + d[j].1 * a);
            }
        }
        d[p].0 / d[p].1
    }

    /// Points along it, seen through `on`, whose chords lie within `tol` of it.
    pub fn chords(&self, tol: f64, on: impl Fn(DVec3) -> DVec2) -> Vec<DVec2> {
        let (from, to) = self.range();
        let mut stops: Vec<f64> = self.knots.iter().copied().filter(|k| (from..=to).contains(k)).collect();
        stops.dedup();
        let at = |t: f64| on(self.at(t));
        let mut out = vec![at(from)];
        for w in stops.windows(2) {
            if self.degree == 1 {
                out.push(at(w[1]));
                continue;
            }
            // Halved until the curve stays near the chord at three places.
            let mut todo = vec![(w[0], w[1], 0)];
            while let Some((a, b, depth)) = todo.pop() {
                let start = out[out.len() - 1];
                let end = at(b);
                let near = |s: f64| off_chord(at(a + (b - a) * s), start, end) <= tol;
                if depth >= MAX_HALVINGS || (depth > 0 && [0.25, 0.5, 0.75].into_iter().all(near)) {
                    out.push(end);
                } else {
                    let mid = 0.5 * (a + b);
                    todo.push((mid, b, depth + 1));
                    todo.push((a, mid, depth + 1));
                }
            }
        }
        out
    }
}

fn off_chord(p: DVec2, a: DVec2, b: DVec2) -> f64 {
    let ab = b - a;
    let t = if ab.length_squared() > 0.0 { ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
    p.distance(a + ab * t)
}

/// The cubic spline through points, setting off and arriving along the tangents given or, without
/// them, ending straight.
pub(super) fn through(points: &[DVec3], start: Option<DVec3>, end: Option<DVec3>) -> Option<Spline> {
    let mut p: Vec<DVec3> = points.to_vec();
    p.dedup();
    let n = p.len();
    if n < 2 {
        return None;
    }
    let mut t = vec![0.0; n];
    for k in 1..n {
        t[k] = t[k - 1] + p[k].distance(p[k - 1]);
    }
    let h: Vec<f64> = t.windows(2).map(|w| w[1] - w[0]).collect();
    let slope = |k: usize| (p[k + 1] - p[k]) / h[k];
    // The slopes at the points, for pieces that bend alike where they meet: a row of equations each
    // with its neighbours, solved downwards and back up.
    let (mut above, mut right) = (vec![0.0; n], vec![DVec3::ZERO; n]);
    let unit = |v: Option<DVec3>| v.and_then(|v| v.try_normalize());
    match unit(start) {
        Some(v) => right[0] = v,
        None => (above[0], right[0]) = (0.5, slope(0) * 1.5),
    }
    for k in 1..n - 1 {
        let (a, b, c) = (h[k], 2.0 * (h[k - 1] + h[k]), h[k - 1]);
        let d = (slope(k - 1) * h[k] + slope(k) * h[k - 1]) * 3.0;
        let m = b - a * above[k - 1];
        above[k] = c / m;
        right[k] = (d - right[k - 1] * a) / m;
    }
    right[n - 1] = match unit(end) {
        Some(v) => v,
        None => (slope(n - 2) * 1.5 - right[n - 2] * 0.5) / (1.0 - 0.5 * above[n - 2]),
    };
    for k in (0..n - 1).rev() {
        right[k] = right[k] - right[k + 1] * above[k];
    }
    // The same curve as a B-spline with double knots.
    let mut knots = vec![t[0]; 4];
    let mut control = vec![p[0]];
    for k in 0..n - 1 {
        control.push(p[k] + right[k] * (h[k] / 3.0));
        control.push(p[k + 1] - right[k + 1] * (h[k] / 3.0));
        knots.extend([t[k + 1]; 2]);
    }
    control.push(p[n - 1]);
    knots.extend([t[n - 1]; 2]);
    Spline::new(3, knots, &control, &[])
}

/// How far chords may lie off a curve this big, in millimetres. It goes by the curve alone: a sheet can
/// show any small part of a big drawing, and a block can be put many times bigger than it is drawn.
pub(super) fn chord_tolerance(size: f64) -> f64 {
    (2e-4 * size).min(1.0)
}

/// A path with its arcs cut into chords, each fine enough for its own size; `k` is how many
/// millimetres one of its units comes to.
pub(super) fn chorded(p: &Path, k: f64) -> Path {
    let mut vertices = Vec::with_capacity(p.vertices.len());
    for (a, b, bulge) in p.segments() {
        if bulge == 0.0 || a == b {
            vertices.push((a, 0.0));
            continue;
        }
        let across = 2.0 * bulge_arc(a, b, bulge).1;
        let arc = Path { vertices: vec![(a, bulge), (b, 0.0)], closed: false };
        let mut points = arc.flatten(chord_tolerance(across * k) / k);
        points.pop();
        vertices.extend(points.into_iter().map(|p| (p, 0.0)));
    }
    if !p.closed {
        vertices.extend(p.vertices.last().map(|v| (v.0, 0.0)));
    }
    Path { vertices, closed: p.closed }
}

impl<'a, 'f> Build<'a, 'f> {
    pub fn spline(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        const CLOSED: i64 = 1;
        let all = |code: i32| i.pairs.iter().filter(|p| p.code == code).filter_map(Pair::real).collect::<Vec<f64>>();
        let (control, fit) = (i.points(10), i.points(11));
        let degree = i.whole(71).unwrap_or(3).clamp(0, 1000) as usize;
        let on = |p: DVec3| place.at.transform_point3(p).truncate();
        let spline = Spline::new(degree, all(40), &control, &all(41)).or_else(|| through(&fit, i.point(12), i.point(13)));
        let points: Vec<DVec2> = match &spline {
            Some(s) => s.chords(chord_tolerance(size(control.iter().chain(&fit).copied().map(on))), on),
            None => {
                self.notes.count("# damaged splines are shown as lines between their points");
                control.iter().chain(&fit).copied().map(on).collect()
            }
        };
        let mut points = points;
        points.dedup();
        let closed = i.flags(70) & CLOSED != 0 && points.len() > 2;
        // Closed ones end where they start.
        if closed && points[0].distance(points[points.len() - 1]) <= 1e-6 * size(points.iter().copied()) {
            points.pop();
        }
        if points.len() > 1 {
            let vertices = points.into_iter().map(|p| (p, 0.0)).collect();
            self.add(target, look, Shape::Path(Path { vertices, closed }));
        }
    }
}

/// The diagonal of the box round some points.
pub(super) fn size(points: impl Iterator<Item = DVec2>) -> f64 {
    let (lo, hi) = points.fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(lo, hi), p| (lo.min(p), hi.max(p)));
    if hi.x >= lo.x { (hi - lo).length() } else { 0.0 }
}
