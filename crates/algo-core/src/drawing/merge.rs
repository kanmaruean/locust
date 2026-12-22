//! Joining and de-duplicating flat pieces: overlapping and touching lines on one line, arcs on
//! one circle and arcs on one ellipse become single entities, and a piece already drawn by a
//! more important one (a cut over a visible edge, a visible edge over a hidden one) is dropped.

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};

use glam::DVec2;

use super::{Path, Shape};

/// A piece's geometry. Arc angles are counterclockwise, at most a full turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Piece {
    Line(DVec2, DVec2),
    Circle { center: DVec2, radius: f64, start: f64, end: f64 },
    /// In the canonical form of [`ellipse_axes`].
    Ellipse { center: DVec2, major: DVec2, ratio: f64, start: f64, end: f64 },
}

/// What a piece counts as: lower ranks hide higher ones. `layer: None` hides others without
/// being drawn itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct Rank {
    pub level: u8,
    pub layer: Option<usize>,
}

/// The canonical major axis and axis ratio of `center + p cos t + q sin t`.
pub(crate) fn ellipse_axes(p: DVec2, q: DVec2) -> (DVec2, f64) {
    let t0 = 0.5 * (2.0 * p.dot(q)).atan2(p.length_squared() - q.length_squared());
    let a = p * t0.cos() + q * t0.sin();
    let b = q * t0.cos() - p * t0.sin();
    let (mut major, minor) = if a.length() >= b.length() { (a, b) } else { (b, a) };
    let small = 1e-9 * major.length();
    if major.x < -small || (major.x.abs() <= small && major.y < 0.0) {
        major = -major;
    }
    (major, minor.length() / major.length().max(f64::MIN_POSITIVE))
}

/// The ellipse parameter of a point (projected onto the ellipse along its own axes).
pub(crate) fn ellipse_angle(center: DVec2, major: DVec2, ratio: f64, p: DVec2) -> f64 {
    let rel = p - center;
    (rel.dot(major.perp()) / ratio).atan2(rel.dot(major))
}

/// Sorted, disjoint intervals.
#[derive(Debug, Clone, Default)]
struct Spans(Vec<(f64, f64)>);

impl Spans {
    fn union(mut raw: Vec<(f64, f64)>, gap: f64) -> Self {
        raw.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        let mut out: Vec<(f64, f64)> = Vec::with_capacity(raw.len());
        for (a, b) in raw {
            match out.last_mut() {
                Some(last) if a <= last.1 + gap => last.1 = last.1.max(b),
                _ => out.push((a, b)),
            }
        }
        Self(out)
    }

    /// The parts of `self` outside `cover`, less leftovers no longer than `least`.
    fn minus(&self, cover: &Self, least: f64) -> Self {
        let mut out = Vec::new();
        let mut from = 0;
        for &(a, b) in &self.0 {
            while from < cover.0.len() && cover.0[from].1 <= a {
                from += 1;
            }
            let mut at = a;
            for &(c, d) in &cover.0[from..] {
                if c >= b {
                    break;
                }
                if c - at > least {
                    out.push((at, c));
                }
                at = at.max(d);
            }
            if b - at > least {
                out.push((at, b));
            }
        }
        Self(out)
    }
}

/// Pieces on one line, circle or ellipse, as intervals along it.
struct Group {
    base: Base,
    spans: BTreeMap<Rank, Vec<(f64, f64)>>,
}

#[derive(Clone, Copy)]
enum Base {
    Line { origin: DVec2, dir: DVec2 },
    Circle { center: DVec2, radius: f64 },
    Ellipse { center: DVec2, major: DVec2, ratio: f64 },
}

type Key = [i64; 5];

/// Every cell next to `key` in its first `n` places.
fn around(key: Key, n: usize) -> impl Iterator<Item = Key> {
    (0..3usize.pow(n as u32)).map(move |mut code| {
        let mut k = key;
        for slot in k.iter_mut().take(n) {
            *slot += (code % 3) as i64 - 1;
            code /= 3;
        }
        k
    })
}

const ANGLE_CELLS: i64 = 2000;

/// Join `pieces` into shapes. Pieces closer than `tol` count as touching, and leftovers shorter
/// than a few `tol` are dropped. `size` is the drawing's extent.
pub(crate) fn join(pieces: Vec<(Rank, Piece)>, tol: f64, size: f64) -> Vec<(usize, Shape)> {
    let least = 4.0 * tol;
    let mut order: Vec<usize> = (0..pieces.len()).collect();
    // Long lines first: each group takes its direction from its first, most precise line.
    let length = |p: &Piece| match p {
        Piece::Line(a, b) => a.distance(*b),
        _ => f64::INFINITY,
    };
    order.sort_by(|&a, &b| length(&pieces[b].1).total_cmp(&length(&pieces[a].1)).then(a.cmp(&b)));

    let mut groups: Vec<Group> = Vec::new();
    let mut lookup: HashMap<Key, Vec<usize>> = HashMap::new();
    let cell = 1e-3 * size.max(f64::MIN_POSITIVE);
    let near = 8.0 * tol;
    let quant = |x: f64, step: f64| (x / step).round() as i64;
    for i in order {
        let (rank, piece) = pieces[i];
        let (key, wild) = match piece {
            Piece::Line(a, b) => {
                let len = a.distance(b);
                if len <= tol {
                    continue;
                }
                let dir = (b - a) / len;
                let angle = dir.to_angle().rem_euclid(PI);
                let dir = DVec2::from_angle(angle);
                ([quant(angle, PI / ANGLE_CELLS as f64), quant(dir.perp_dot(0.5 * (a + b)), cell), 0, 0, 0], 2)
            }
            Piece::Circle { center, radius, .. } => {
                ([quant(center.x, near), quant(center.y, near), quant(radius, near), 1, 0], 3)
            }
            Piece::Ellipse { center, major, .. } => {
                ([quant(center.x, near), quant(center.y, near), quant(major.length(), near), 2, 0], 3)
            }
        };
        let fits = |g: &Group| match (g.base, piece) {
            (Base::Line { origin, dir }, Piece::Line(a, b)) => {
                dir.perp_dot(a - origin).abs() <= tol && dir.perp_dot(b - origin).abs() <= tol
            }
            (Base::Circle { center, radius }, Piece::Circle { center: c, radius: r, .. }) => {
                center.distance(c) <= tol && (radius - r).abs() <= tol
            }
            (Base::Ellipse { center, major, ratio }, Piece::Ellipse { center: c, major: m, ratio: r, .. }) => {
                center.distance(c) <= tol
                    && major.distance(m).min(major.distance(-m)) <= tol
                    && (ratio - r).abs() * major.length() <= tol
            }
            _ => false,
        };
        let mut found = None;
        'cells: for mut k in around(key, wild) {
            if wild == 2 && (k[0] < 0 || k[0] > ANGLE_CELLS) {
                // Directions wrap at half a turn, where the offset changes sign.
                k[0] = k[0].rem_euclid(ANGLE_CELLS);
                k[1] = -k[1];
            }
            for &g in lookup.get(&k).into_iter().flatten() {
                if fits(&groups[g]) {
                    found = Some(g);
                    break 'cells;
                }
            }
        }
        let g = found.unwrap_or_else(|| {
            let base = match piece {
                Piece::Line(a, b) => Base::Line { origin: a, dir: (b - a).normalize() },
                Piece::Circle { center, radius, .. } => Base::Circle { center, radius },
                Piece::Ellipse { center, major, ratio, .. } => Base::Ellipse { center, major, ratio },
            };
            groups.push(Group { base, spans: BTreeMap::new() });
            let g = groups.len() - 1;
            lookup.entry(key).or_default().push(g);
            if wild == 2 && (key[0] == 0 || key[0] == ANGLE_CELLS) {
                lookup.entry([ANGLE_CELLS - key[0], -key[1], 0, 0, 0]).or_default().push(g);
            }
            g
        });
        let base = groups[g].base;
        let spans = groups[g].spans.entry(rank).or_default();
        match (base, piece) {
            (Base::Line { origin, dir }, Piece::Line(a, b)) => {
                let (s, t) = (dir.dot(a - origin), dir.dot(b - origin));
                spans.push((s.min(t), s.max(t)));
            }
            (Base::Ellipse { major, .. }, Piece::Ellipse { major: m, start, end, .. }) => {
                let turn = if major.dot(m) < 0.0 { PI } else { 0.0 };
                push_turn(spans, start + turn, end + turn);
            }
            (_, Piece::Circle { start, end, .. }) => push_turn(spans, start, end),
            _ => unreachable!("pieces only join groups of their own kind"),
        }
    }

    let mut out = Vec::new();
    for g in groups {
        let per_length = match g.base {
            Base::Line { .. } => 1.0,
            Base::Circle { radius, .. } => 1.0 / radius,
            Base::Ellipse { major, .. } => 1.0 / major.length(),
        };
        let mut covered = Spans::default();
        for (rank, raw) in g.spans {
            let mine = Spans::union(raw, tol * per_length);
            let left = mine.minus(&covered, least * per_length);
            if let Some(layer) = rank.layer {
                out.extend(emit(g.base, left.0, tol * per_length).into_iter().map(|s| (layer, s)));
            }
            covered = Spans::union(covered.0.into_iter().chain(mine.0).collect(), tol * per_length);
        }
    }
    out
}

/// Add an angle range, split where it passes a full turn, so ranges lie in `[0, TAU]`.
fn push_turn(spans: &mut Vec<(f64, f64)>, start: f64, end: f64) {
    let sweep = (end - start).min(TAU);
    let start = start.rem_euclid(TAU);
    let end = start + sweep;
    if end > TAU {
        spans.push((start, TAU));
        spans.push((0.0, end - TAU));
    } else {
        spans.push((start, end));
    }
}

fn emit(base: Base, mut spans: Vec<(f64, f64)>, tol: f64) -> Vec<Shape> {
    if let Base::Line { origin, dir } = base {
        return spans.into_iter().map(|(s, t)| Shape::Line(origin + dir * s, origin + dir * t)).collect();
    }
    // Rejoin the range that was split at zero.
    if spans.len() > 1 && spans[0].0 <= tol && spans[spans.len() - 1].1 >= TAU - tol {
        let (_, end) = spans.remove(0);
        let last = spans.len() - 1;
        spans[last].1 = end + TAU;
    }
    let whole = |s: f64, e: f64| e - s >= TAU - 2.0 * tol;
    spans
        .into_iter()
        .map(|(start, end)| match base {
            Base::Circle { center, radius } if whole(start, end) => Shape::Circle { center, radius },
            Base::Circle { center, radius } => Shape::Arc { center, radius, start, end },
            Base::Ellipse { center, major, ratio } if whole(start, end) => {
                Shape::Ellipse { center, major, ratio, start: 0.0, end: TAU }
            }
            Base::Ellipse { center, major, ratio } => Shape::Ellipse { center, major, ratio, start, end },
            Base::Line { .. } => unreachable!("lines are written above"),
        })
        .collect()
}

/// Sharpest turn, in degrees, at which two short lines still read as one curve.
const CHAIN_TURN_DEG: f64 = 40.0;

/// Join lines of one layer that meet two at a point with a slight turn into polylines, so a
/// freeform curve drawn in chords is one entity. Straight lines meeting at corners stay lines.
pub(crate) fn chain(shapes: Vec<(usize, Shape)>, tol: f64) -> Vec<(usize, Shape)> {
    let step = 8.0 * tol;
    let cell = |p: DVec2| ((p.x / step).round() as i64, (p.y / step).round() as i64);
    // Ends of lines by layer and place, each point taking the cell of a neighbour already there.
    let mut nodes: HashMap<(usize, i64, i64), Vec<(usize, bool)>> = HashMap::new();
    let mut node_of: Vec<[(usize, i64, i64); 2]> = vec![[(0, 0, 0); 2]; shapes.len()];
    let mut ends = |layer: usize, p: DVec2, i: usize, far: bool| {
        let (x, y) = cell(p);
        let key = (-1..=1)
            .flat_map(|dx| (-1..=1).map(move |dy| (layer, x + dx, y + dy)))
            .find(|k| nodes.contains_key(k))
            .unwrap_or((layer, x, y));
        nodes.entry(key).or_default().push((i, far));
        key
    };
    for (i, (layer, s)) in shapes.iter().enumerate() {
        if let Shape::Line(a, b) = s {
            node_of[i] = [ends(*layer, *a, i, false), ends(*layer, *b, i, true)];
        }
    }
    let line = |i: usize| match shapes[i].1 {
        Shape::Line(a, b) => (a, b),
        _ => unreachable!("only lines have nodes"),
    };
    let min_cos = CHAIN_TURN_DEG.to_radians().cos();
    // The line that carries on from line `i` at its `far` (or near) end, and which end it enters.
    let next = |i: usize, far: bool| -> Option<(usize, bool)> {
        let at = &nodes[&node_of[i][far as usize]];
        if at.len() != 2 {
            return None;
        }
        let &(j, end) = at.iter().find(|&&(j, _)| j != i)?;
        let dir = |k: usize, to_far: bool| {
            let (a, b) = line(k);
            if to_far { b - a } else { a - b }.normalize_or_zero()
        };
        (dir(i, far).dot(dir(j, !end)) >= min_cos).then_some((j, end))
    };
    let mut used = vec![false; shapes.len()];
    let mut out = Vec::with_capacity(shapes.len());
    for i in 0..shapes.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let (layer, shape) = &shapes[i];
        let Shape::Line(a, b) = *shape else {
            out.push((*layer, shape.clone()));
            continue;
        };
        let mut pts = std::collections::VecDeque::from([a, b]);
        let mut closed = false;
        for forward in [true, false] {
            let (mut k, mut far) = (i, forward);
            while let Some((j, end)) = next(k, far) {
                if used[j] {
                    closed = j == i && pts.len() > 3;
                    break;
                }
                used[j] = true;
                let (p, q) = line(j);
                let beyond = if end { p } else { q };
                if forward { pts.push_back(beyond) } else { pts.push_front(beyond) }
                (k, far) = (j, !end);
            }
            if closed {
                pts.pop_back();
                break;
            }
        }
        out.push((
            *layer,
            if pts.len() == 2 {
                Shape::Line(a, b)
            } else {
                Shape::Path(Path { vertices: pts.into_iter().map(|p| (p, 0.0)).collect(), closed })
            },
        ));
    }
    out
}
