//! Parallel copies of flat curves at a fixed distance.
//!
//! Every segment is shifted sideways; at an outside corner the shifted pieces are joined by the
//! corner style, and at an inside corner by going through the original corner point. The loop this
//! gives crosses itself wherever the offset runs into itself, so it is cut at every crossing and
//! only the pieces with the offset shape on their left and nothing on their right are kept (by
//! winding number), and of those only what is the full distance from the whole curve. They join up into the clean result, which can be several curves: a dumbbell
//! offset inward gives two.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::f64::consts::PI;

use glam::{DVec2, DVec3};

use crate::error::{CoreError, Result};
use crate::geometry::Polyline;
use crate::plane::Plane;

/// How an offset turns an outside corner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Corners {
    /// The shifted sides run on until they meet. A corner sharper than about 11 degrees is rounded
    /// instead, since its point would lie more than ten times the distance away.
    Sharp,
    /// An arc around the original corner, as short sides that touch its circle from outside, one
    /// for every 10 degrees or less.
    Round,
}

impl Corners {
    pub fn parse(name: &str) -> Result<Self> {
        match name.trim().to_ascii_lowercase().as_str() {
            "sharp" => Ok(Self::Sharp),
            "round" => Ok(Self::Round),
            _ => Err(bad(format!("unknown corner style {name:?}; use `sharp` or `round`"))),
        }
    }
}

/// The largest turn one step of a rounded corner covers; gentler corners stay pointed.
const ROUND_STEP_DEG: f64 = 10.0;
/// Longest pointed corner, as a multiple of the offset distance.
const MITRE_LIMIT: f64 = 10.0;

fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

fn cross(a: DVec2, b: DVec2) -> f64 {
    a.x * b.y - a.y * b.x
}

/// The direction square to a flat curve: up for a level curve, and for an upright one toward the
/// front (-Y) or, when it runs along Y, to the right (+X), like the named planes.
fn curve_normal(points: &[DVec3], size: f64) -> Result<DVec3> {
    let p0 = points[0];
    let farthest = |key: &dyn Fn(DVec3) -> f64| {
        points.iter().copied().fold((p0, 0.0), |best, p| {
            let k = key(p);
            if k > best.1 { (p, k) } else { best }
        })
    };
    let (far, reach) = farthest(&|p| p.distance(p0));
    if reach <= 1e-12 * size {
        return Err(bad("the curve to offset has zero length"));
    }
    let along = (far - p0) / reach;
    let (side, off) = farthest(&|p| (p - p0).cross(along).length());
    let n = if off > 1e-9 * size {
        along.cross((side - p0).normalize()).normalize()
    } else {
        // A straight line: offset it on the level.
        let n = DVec3::Z - along * along.z;
        if n.length() < 1e-6 {
            return Err(bad("the curve is a vertical line, so which way to offset it is open; wire a `plane` that holds the line"));
        }
        n.normalize()
    };
    let flip = if n.z.abs() > 1e-6 {
        n.z < 0.0
    } else if n.y.abs() > 1e-6 {
        n.y > 0.0
    } else {
        n.x < 0.0
    };
    Ok(if flip { -n } else { n })
}

/// Edges sorted into horizontal bands, to find crossings and count windings without looking at
/// every edge.
struct Bands<'a> {
    edges: &'a [(DVec2, DVec2)],
    rows: Vec<Vec<u32>>,
    low: f64,
    step: f64,
}

impl<'a> Bands<'a> {
    fn new(edges: &'a [(DVec2, DVec2)]) -> Self {
        let (low, high) = edges
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), (a, b)| (lo.min(a.y.min(b.y)), hi.max(a.y.max(b.y))));
        let count = ((edges.len() as f64).sqrt() * 2.0).ceil().max(1.0);
        let step = ((high - low) / count).max(f64::MIN_POSITIVE);
        let mut out = Self { edges, rows: vec![Vec::new(); count as usize], low, step };
        for (i, (a, b)) in edges.iter().enumerate() {
            for r in out.row(a.y.min(b.y))..=out.row(a.y.max(b.y)) {
                out.rows[r].push(i as u32);
            }
        }
        out
    }

    fn row(&self, y: f64) -> usize {
        (((y - self.low) / self.step).max(0.0) as usize).min(self.rows.len() - 1)
    }

    /// Calls `found(i, j)` once for each pair of edges whose boxes come within `tol`.
    fn pairs(&self, tol: f64, mut found: impl FnMut(usize, usize)) {
        let span = |i: u32| {
            let (a, b) = self.edges[i as usize];
            (a.min(b) - DVec2::splat(tol), a.max(b) + DVec2::splat(tol))
        };
        for (r, row) in self.rows.iter().enumerate() {
            let mut by_x: Vec<(u32, DVec2, DVec2)> = row.iter().map(|&i| (i, span(i).0, span(i).1)).collect();
            by_x.sort_by(|a, b| a.1.x.total_cmp(&b.1.x));
            for (k, (i, lo, hi)) in by_x.iter().enumerate() {
                for (j, lo2, hi2) in by_x[k + 1..].iter().take_while(|e| e.1.x <= hi.x) {
                    if lo.y > hi2.y || lo2.y > hi.y {
                        continue;
                    }
                    // Each pair in one band only: the first both reach.
                    let first = |lo: DVec2| self.row(lo.y + tol);
                    if first(*lo).max(first(*lo2)) == r {
                        found(*i as usize, *j as usize);
                    }
                }
            }
        }
    }

    /// How many times the edges run around `p`, counter-clockwise positive.
    fn winding(&self, p: DVec2) -> i32 {
        if p.y < self.low || p.y > self.low + self.step * self.rows.len() as f64 {
            return 0;
        }
        self.rows[self.row(p.y)]
            .iter()
            .map(|&i| {
                let (a, b) = self.edges[i as usize];
                let left = || cross(b - a, p - a);
                if a.y <= p.y && b.y > p.y {
                    i32::from(left() > 0.0)
                } else if b.y <= p.y && a.y > p.y {
                    -i32::from(left() < 0.0)
                } else {
                    0
                }
            })
            .sum()
    }
}

/// Points merged when closer than `tol`, numbered in the order they are met.
struct Nodes {
    tol: f64,
    cells: HashMap<(i64, i64), Vec<usize>>,
    points: Vec<DVec2>,
}

impl Nodes {
    fn id(&mut self, p: DVec2) -> usize {
        let cell = |x: f64| (x / self.tol).floor() as i64;
        let (cx, cy) = (cell(p.x), cell(p.y));
        for dx in -1..=1 {
            for dy in -1..=1 {
                for &n in self.cells.get(&(cx + dx, cy + dy)).into_iter().flatten() {
                    if self.points[n].distance(p) <= self.tol {
                        return n;
                    }
                }
            }
        }
        self.points.push(p);
        self.cells.entry((cx, cy)).or_default().push(self.points.len() - 1);
        self.points.len() - 1
    }
}

/// Where edges `(a, b)` and `(c, d)` meet, as shares along each: the crossing, or the ends of the
/// stretch they share.
fn meetings((a, b): (DVec2, DVec2), (c, d): (DVec2, DVec2), tol: f64) -> Vec<(f64, f64)> {
    let (u, v) = (b - a, d - c);
    let (lu, lv) = (u.length(), v.length());
    let den = cross(u, v);
    if den.abs() > 1e-9 * lu * lv {
        let (s, t) = (cross(c - a, v) / den, cross(c - a, u) / den);
        let (es, et) = (tol / lu, tol / lv);
        let hit = (-es..=1.0 + es).contains(&s) && (-et..=1.0 + et).contains(&t);
        return if hit { vec![(s.clamp(0.0, 1.0), t.clamp(0.0, 1.0))] } else { Vec::new() };
    }
    let on = |p: DVec2, q: DVec2, dir: DVec2, len: f64| {
        let t = (p - q).dot(dir) / (len * len);
        ((0.0..=1.0).contains(&t) && (cross(dir, p - q) / len).abs() <= tol).then_some(t)
    };
    let mut out = Vec::new();
    for (p, t) in [(c, 0.0), (d, 1.0)] {
        out.extend(on(p, a, u, lu).map(|s| (s, t)));
    }
    for (p, s) in [(a, 0.0), (b, 1.0)] {
        out.extend(on(p, c, v, lv).map(|t| (s, t)));
    }
    out
}

/// The share of the edge `a`..`b` that lies nearer than `r` to the segment `c`..`d`, as a range.
fn too_near(a: DVec2, b: DVec2, c: DVec2, d: DVec2, r: f64) -> Option<(f64, f64)> {
    let (u, v) = (b - a, d - c);
    let mut range: Option<(f64, f64)> = None;
    let mut add = |lo: f64, hi: f64| {
        if hi > lo {
            range = Some(range.map_or((lo, hi), |(l, h)| (l.min(lo), h.max(hi))));
        }
    };
    // Around each end point: a disc.
    for q in [c, d] {
        let (w, uu) = (a - q, u.length_squared());
        let (half_b, k) = (w.dot(u), w.length_squared() - r * r);
        let disc = half_b * half_b - uu * k;
        if disc > 0.0 {
            add((-half_b - disc.sqrt()) / uu, (-half_b + disc.sqrt()) / uu);
        }
    }
    // Along the segment: a strip, `along` in 0..1 and `off` in -r..r, both linear on the edge.
    let len = v.length();
    if len > 0.0 {
        let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
        let mut clip = |at: f64, rate: f64, min: f64, max: f64| {
            if rate == 0.0 {
                if at <= min || at >= max {
                    (lo, hi) = (1.0, 0.0);
                }
            } else {
                let (s, t) = ((min - at) / rate, (max - at) / rate);
                (lo, hi) = (lo.max(s.min(t)), hi.min(s.max(t)));
            }
        };
        clip((a - c).dot(v) / len, u.dot(v) / len, 0.0, len);
        clip(cross(v, a - c) / len, cross(v, u) / len, -r, r);
        add(lo, hi);
    }
    range.map(|(lo, hi)| (lo.max(0.0), hi.min(1.0))).filter(|(lo, hi)| hi > lo)
}

/// Where an edge of the raw offset loop comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    /// The shifted copy of a segment, with the runs to its pointed corners.
    Side(usize),
    /// A step of a rounded corner.
    Corner,
    /// Through the original curve; never part of the result.
    Link,
}

/// The raw offset loop: `d` to the right of `pts` (left when negative), and for an open curve
/// back along the curve itself. Each point comes with the kind of the edge that leaves it.
fn raw_loop(pts: &[DVec2], closed: bool, d: f64, corners: Corners) -> Vec<(DVec2, Kind)> {
    let n = pts.len();
    let sides = if closed { n } else { n - 1 };
    let dir: Vec<DVec2> = (0..sides).map(|i| (pts[(i + 1) % n] - pts[i]).normalize()).collect();
    let right = |i: usize| DVec2::new(dir[i].y, -dir[i].x) * d;
    let mut out: Vec<(DVec2, Kind)> = Vec::with_capacity(3 * n);
    for (k, &p) in pts.iter().enumerate() {
        if !closed && k == 0 {
            out.push((p + right(0), Kind::Side(0)));
            continue;
        }
        if !closed && k == n - 1 {
            out.push((p + right(k - 1), Kind::Link));
            continue;
        }
        let (i, j) = ((k + sides - 1) % sides, k);
        let turn = cross(dir[i], dir[j]).atan2(dir[i].dot(dir[j]));
        let back = PI - turn.abs() < 1e-9;
        if turn.abs() > 1e-9 && turn * d < 0.0 && !back {
            out.extend([(p + right(i), Kind::Link), (p, Kind::Link), (p + right(j), Kind::Side(j))]);
            continue;
        }
        // A pointed corner lies `d / cos(turn / 2)` out; a rounded one is several gentle ones.
        let turn = turn.abs() * d.signum();
        let steps = match corners {
            Corners::Sharp if (0.5 * turn).cos() * MITRE_LIMIT >= 1.0 => 1.0,
            _ => (turn.abs() / ROUND_STEP_DEG.to_radians()).ceil().max(1.0),
        };
        let half = 0.5 * turn / steps;
        let steps = steps as usize;
        out.extend((0..steps).map(|s| {
            let at = DVec2::from_angle(half * (2 * s + 1) as f64).rotate(right(i)) / half.cos();
            (p + at, if s + 1 == steps { Kind::Side(j) } else { Kind::Corner })
        }));
    }
    if !closed {
        out.extend(pts.iter().rev().map(|&p| (p, Kind::Link)));
    }
    out
}

/// One curve of the result: node numbers, and whether it closes.
type Chain = (Vec<usize>, bool);

/// Joins directed edges end to start. Where several leave a node, the leftmost turn is taken, so
/// shapes that only touch at a point come out apart.
fn chain(edges: &[(usize, usize)], nodes: &[DVec2]) -> Vec<Chain> {
    let mut leaving: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut entered = BTreeSet::new();
    for (e, &(a, b)) in edges.iter().enumerate() {
        leaving.entry(a).or_default().push(e);
        entered.insert(b);
    }
    let mut used = vec![false; edges.len()];
    let free_ends = (0..edges.len()).filter(|&e| !entered.contains(&edges[e].0));
    let mut out = Vec::new();
    for first in free_ends.chain(0..edges.len()).collect::<Vec<_>>() {
        if used[first] {
            continue;
        }
        let start = edges[first].0;
        let mut line = vec![start];
        let mut at = first;
        let closed = loop {
            used[at] = true;
            let (a, b) = edges[at];
            if b == start {
                break true;
            }
            line.push(b);
            let dir = nodes[b] - nodes[a];
            let next = leaving.get(&b).into_iter().flatten().copied().filter(|&e| !used[e]).max_by(|&e, &f| {
                let turn = |e: usize| {
                    let v = nodes[edges[e].1] - nodes[b];
                    cross(dir, v).atan2(dir.dot(v))
                };
                turn(e).total_cmp(&turn(f))
            });
            match next {
                Some(e) => at = e,
                None => break false,
            }
        };
        out.push((line, closed));
    }
    out
}

fn area(points: &[DVec2]) -> f64 {
    let o = points[0];
    (0..points.len()).map(|i| cross(points[i] - o, points[(i + 1) % points.len()] - o)).sum::<f64>() * 0.5
}

/// Parallel copies of `curve` at `distance`. A closed curve grows when it is positive and shrinks
/// when it is negative; an open one moves to its right, seen with the plane's normal toward you,
/// when it is positive. The result runs the same way as `curve`; closed results come largest first.
pub fn offset_curve(curve: &Polyline, distance: f64, plane: Option<&Plane>, corners: Corners) -> Result<Vec<Polyline>> {
    if !distance.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context: "offset distance" });
    }
    let points = curve.points();
    let bbox = curve.bbox().expect("a curve has points");
    let size = DVec3::from_array(bbox.size()).length();
    let normal = match plane {
        Some(p) => p.normal(),
        None => curve_normal(points, size)?,
    };
    let base = Plane::new(points[0], normal, None)?;
    let (x, y) = (base.x_axis(), base.y_axis());
    let off = points.iter().map(|&p| (p - points[0]).dot(normal).abs()).fold(0.0, f64::max);
    if off > 1e-6 * size {
        return Err(bad(format!(
            "the curve to offset must be flat{}, but it strays {off:.3e} from its plane",
            if plane.is_some() { " and parallel to `plane`" } else { "" }
        )));
    }
    if distance == 0.0 {
        return Ok(vec![curve.clone()]);
    }

    let scale = size + distance.abs();
    let tol = 1e-10 * scale;
    let closed = curve.is_closed();
    let mut pts: Vec<DVec2> = Vec::with_capacity(points.len());
    for &p in points {
        let q = DVec2::new((p - points[0]).dot(x), (p - points[0]).dot(y));
        if pts.last().is_none_or(|l| l.distance(q) > tol) {
            pts.push(q);
        }
    }
    while closed && pts.len() > 1 && pts[0].distance(pts[pts.len() - 1]) <= tol {
        pts.pop();
    }
    if pts.len() < if closed { 3 } else { 2 } {
        return Err(bad("the curve to offset has zero length"));
    }
    let first = pts[0];

    // Work counter-clockwise, or for an open curve to the right, and turn the result back after.
    let (turned, d) = if closed { (area(&pts) < 0.0, distance) } else { (distance < 0.0, distance.abs()) };
    if turned {
        pts.reverse();
    }
    if closed {
        check_simple(&pts, tol)?;
    }

    let raw = raw_loop(&pts, closed, d, corners);
    let m = raw.len();
    let (mut edges, mut kinds) = (Vec::with_capacity(m), Vec::with_capacity(m));
    for i in 0..m {
        let (a, b) = (raw[i].0, raw[(i + 1) % m].0);
        if a.distance(b) > tol {
            edges.push((a, b));
            kinds.push(raw[i].1);
        }
    }
    let bands = Bands::new(&edges);
    let mut cuts: Vec<Vec<f64>> = vec![vec![0.0, 1.0]; edges.len()];
    bands.pairs(tol, |i, j| {
        for (s, t) in meetings(edges[i], edges[j], tol) {
            cuts[i].push(s);
            cuts[j].push(t);
        }
    });

    let mut nodes = Nodes { tol: 4.0 * tol, cells: HashMap::new(), points: Vec::new() };
    // The corners first, so a crossing beside one takes its exact place.
    let corner_nodes: BTreeSet<usize> = edges.iter().map(|e| nodes.id(e.0)).collect();
    let mut kept: Vec<(usize, usize)> = Vec::new();
    // Which pieces hold or touch part of a side itself, not only its run to a pointed corner.
    let mut seen: BTreeMap<(usize, usize), bool> = BTreeMap::new();
    for (i, &(a, b)) in edges.iter().enumerate() {
        if kinds[i] == Kind::Link {
            continue;
        }
        let len = a.distance(b);
        let across = DVec2::new(b.y - a.y, a.x - b.x) / len;
        cuts[i].sort_by(f64::total_cmp);
        let at = |t: f64| if t >= 1.0 { b } else { a + (b - a) * t };
        for w in cuts[i].windows(2) {
            let (s, t) = (w[0], w[1]);
            if (t - s) * len <= tol {
                continue;
            }
            let mid = at(0.5 * (s + t));
            let aside = across * ((t - s) * len * 1e-6).clamp(1e-12 * scale, 1e-7 * scale);
            if bands.winding(mid - aside) < 1 || bands.winding(mid + aside) > 0 {
                continue;
            }
            for (s, t) in clear_of(&pts, closed, (at(s), at(t)), d.abs() - 4.0 * tol) {
                let (p, q) = (nodes.id(s), nodes.id(t));
                let on_side = match kinds[i] {
                    Kind::Side(k) => {
                        let (c, e) = (pts[k], pts[(k + 1) % pts.len()]);
                        let along = (e - c).normalize();
                        (t - c).dot(along) > -1e-6 * scale && (e - s).dot(along) > -1e-6 * scale
                    }
                    _ => true,
                };
                if p != q {
                    seen.entry((p, q)).and_modify(|on| *on |= on_side).or_insert_with(|| {
                        kept.push((p, q));
                        on_side
                    });
                }
            }
        }
    }

    if closed && drop_loose_ends(&mut kept, &nodes.points) > 1e-4 * scale {
        return Err(bad("the offset could not be closed; try a slightly different distance"));
    }

    let mut curves: Vec<(f64, Polyline)> = Vec::new();
    for (line, loops) in chain(&kept, &nodes.points) {
        // The tip of a pointed corner can stand clear of the curve where the sides it joins do not.
        if !closed && !line.windows(2).any(|w| seen[&(w[0], w[1])]) {
            continue;
        }
        let mut line = without_flat_cuts(&line, loops, &nodes.points, &corner_nodes, tol);
        // Slivers left where the shape just closes, or where an open curve just touches the reach.
        let sliver = if loops {
            line.len() < 3 || area(&line).abs() < 10.0 * tol * scale
        } else {
            line.windows(2).map(|w| w[0].distance(w[1])).sum::<f64>() < 1e-6 * scale
        };
        if sliver {
            continue;
        }
        if turned {
            line.reverse();
        }
        if loops {
            // Start where the original curve does.
            let start = (0..line.len()).min_by(|&i, &j| line[i].distance(first).total_cmp(&line[j].distance(first)));
            line.rotate_left(start.unwrap_or(0));
        }
        let points = line.iter().map(|p| points[0] + x * p.x + y * p.y).collect();
        curves.push((if loops { area(&line).abs() } else { 0.0 }, Polyline::new(points, loops)?));
    }
    if curves.is_empty() {
        return Err(bad(format!(
            "an offset of {distance} leaves nothing of the curve (it is narrower than that); use a smaller distance"
        )));
    }
    if closed {
        curves.sort_by(|a, b| b.0.total_cmp(&a.0));
    } else if turned {
        curves.reverse();
    }
    Ok(curves.into_iter().map(|(_, c)| c).collect())
}

/// A closed curve has to have an inside.
fn check_simple(pts: &[DVec2], tol: f64) -> Result<()> {
    let edges: Vec<(DVec2, DVec2)> = (0..pts.len()).map(|i| (pts[i], pts[(i + 1) % pts.len()])).collect();
    let mut crossing = None;
    Bands::new(&edges).pairs(tol, |i, j| {
        let ((a, b), (c, d)) = (edges[i], edges[j]);
        let side = |p: DVec2, q: DVec2, r: DVec2| {
            let s = cross(q - p, r - p) / p.distance(q);
            if s.abs() <= tol { 0.0 } else { s.signum() }
        };
        if side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0 {
            crossing = Some((i.min(j), i.max(j)));
        }
    });
    match crossing {
        Some((i, j)) => Err(bad(format!("the closed curve crosses itself (sides {i} and {j}), so it has no clear inside to offset from"))),
        None => Ok(()),
    }
}

/// The parts of the edge `a`..`b` that are at least `r` from every segment of the curve.
fn clear_of(pts: &[DVec2], closed: bool, (a, b): (DVec2, DVec2), r: f64) -> Vec<(DVec2, DVec2)> {
    let n = pts.len();
    let (lo, hi) = (a.min(b) - DVec2::splat(r), a.max(b) + DVec2::splat(r));
    let mut near: Vec<(f64, f64)> = (0..if closed { n } else { n - 1 })
        .filter_map(|j| {
            let (c, d) = (pts[j], pts[(j + 1) % n]);
            let apart = c.x.max(d.x) < lo.x || c.y.max(d.y) < lo.y || c.x.min(d.x) > hi.x || c.y.min(d.y) > hi.y;
            if apart { None } else { too_near(a, b, c, d, r) }
        })
        .collect();
    if near.is_empty() {
        return vec![(a, b)];
    }
    near.sort_by(|p, q| p.0.total_cmp(&q.0));
    let at = |t: f64| if t >= 1.0 { b } else { a + (b - a) * t };
    let mut out = Vec::new();
    let mut from = 0.0f64;
    for (lo, hi) in near {
        if lo > from {
            out.push((at(from), at(lo)));
        }
        from = from.max(hi);
    }
    if from < 1.0 {
        out.push((at(from), b));
    }
    out
}

/// Drops edges that lead nowhere or come from nowhere, again and again until none is left: a
/// closed offset has only loops. Gives back the length dropped.
fn drop_loose_ends(edges: &mut Vec<(usize, usize)>, nodes: &[DVec2]) -> f64 {
    let mut dropped = 0.0;
    loop {
        let (starts, ends): (BTreeSet<usize>, BTreeSet<usize>) = edges.iter().copied().unzip();
        let before = edges.len();
        edges.retain(|(a, b)| {
            let keep = ends.contains(a) && starts.contains(b);
            if !keep {
                dropped += nodes[*a].distance(nodes[*b]);
            }
            keep
        });
        if edges.len() == before {
            return dropped;
        }
    }
}

/// The points of a chain, less those left on a straight side by a crossing that was cut away.
fn without_flat_cuts(line: &[usize], closed: bool, nodes: &[DVec2], corners: &BTreeSet<usize>, tol: f64) -> Vec<DVec2> {
    let n = line.len();
    (0..n)
        .filter(|&i| {
            if corners.contains(&line[i]) || (!closed && (i == 0 || i == n - 1)) {
                return true;
            }
            let (a, p, b) = (nodes[line[(i + n - 1) % n]], nodes[line[i]], nodes[line[(i + 1) % n]]);
            cross(b - a, p - a).abs() > 10.0 * tol * a.distance(b)
        })
        .map(|i| nodes[line[i]])
        .collect()
}

#[cfg(test)]
mod tests;
