//! Cutting shapes off at the edges of a rectangle, for what is seen through a viewport. Arcs stay
//! arcs, and hatches and fills stay regions.

use std::f64::consts::TAU;

use glam::DVec2;

use super::text::{advance, lay_lines};
use super::{Align, Fill, Letters, Path, Picture, Shape, VAlign, bulge_arc};

/// Points this far over an edge count as on it, in the drawing's millimetres: less than files are
/// written with.
const ON_EDGE: f64 = 1e-10;

/// What lies on one side of a line: the points with `normal . p >= from`.
#[derive(Clone, Copy)]
struct Half {
    normal: DVec2,
    from: f64,
}

impl Half {
    fn depth(&self, p: DVec2) -> f64 {
        self.normal.dot(p) - self.from
    }
}

/// A rectangle or another outline that nowhere bends inwards, as its sides and the box around it.
#[derive(Clone)]
pub(super) struct Window {
    lo: DVec2,
    hi: DVec2,
    sides: Vec<Half>,
}

/// `center + p cos t + q sin t`: a circle or an ellipse.
struct Round {
    center: DVec2,
    p: DVec2,
    q: DVec2,
}

impl Round {
    fn circle(center: DVec2, radius: f64) -> Self {
        Self { center, p: DVec2::X * radius, q: DVec2::Y * radius }
    }

    fn at(&self, t: f64) -> DVec2 {
        self.center + self.p * t.cos() + self.q * t.sin()
    }

    /// The pieces of `start..end` (a turn at most) that lie on all the given sides.
    fn inside(&self, sides: &[Half], start: f64, end: f64) -> Vec<(f64, f64)> {
        let mut cuts = vec![start, end];
        for s in sides {
            let (c, d) = (s.normal.dot(self.p), s.normal.dot(self.q));
            let (reach, need) = (c.hypot(d), -s.depth(self.center));
            if need.abs() < reach {
                let (peak, off) = (d.atan2(c), (need / reach).acos());
                for t in [peak - off, peak + off] {
                    let t = start + (t - start).rem_euclid(TAU);
                    if t < end {
                        cuts.push(t);
                    }
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        let mut out: Vec<(f64, f64)> = Vec::new();
        for w in cuts.windows(2) {
            let (a, b) = (w[0], w[1]);
            let middle = self.at(0.5 * (a + b));
            if b - a < 1e-12 || sides.iter().any(|s| s.depth(middle) < 0.0) {
                continue;
            }
            match out.last_mut() {
                Some(last) if a - last.1 < 1e-12 => last.1 = b,
                _ => out.push((a, b)),
            }
        }
        // A whole turn begins anywhere: its first and last pieces are one.
        if out.len() > 1 && end - start >= TAU - 1e-9 && out[0].0 == start && out[out.len() - 1].1 == end {
            let first = out.remove(0);
            if let Some(last) = out.last_mut() {
                last.1 = first.1 + (end - start);
            }
        }
        out
    }
}

/// The part of a line on all the given sides, as places from 0 at `a` to 1 at `b`.
fn line_inside(sides: &[Half], a: DVec2, b: DVec2) -> Option<(f64, f64)> {
    let (mut from, mut to) = (0.0f64, 1.0f64);
    for s in sides {
        let (x, y) = (s.depth(a), s.depth(b));
        match (x < 0.0, y < 0.0) {
            (true, true) => return None,
            (true, false) => from = from.max(x / (x - y)),
            (false, true) => to = to.min(x / (x - y)),
            (false, false) => {}
        }
    }
    // A line that only touches a corner leaves a speck, which is nothing.
    let is_seen = to > from && (a == b || (to - from) * a.distance(b) > 10.0 * ON_EDGE);
    is_seen.then_some((from, to))
}

/// The pieces of a path's segment on all the given sides, in order, as start, end and bulge.
fn segment_inside(sides: &[Half], (a, b, bulge): (DVec2, DVec2, f64)) -> Vec<(DVec2, DVec2, f64)> {
    let at = |t: f64| if t <= 0.0 { a } else if t >= 1.0 { b } else { a.lerp(b, t) };
    if bulge == 0.0 || a == b {
        return line_inside(sides, a, b).map(|(s, t)| (at(s), at(t), 0.0)).into_iter().collect();
    }
    let (center, radius, start, sweep) = bulge_arc(a, b, bulge);
    let round = Round::circle(center, radius);
    let (lo, hi) = (start.min(start + sweep), start.max(start + sweep));
    let on = |t: f64| if t == start { a } else if t == start + sweep { b } else { round.at(t) };
    let mut out: Vec<_> = round
        .inside(sides, lo, hi)
        .into_iter()
        .map(|(s, t)| {
            let turn = (0.25 * (t - s)).tan();
            match (s, t) {
                (s, t) if s == lo && t == hi => (a, b, bulge),
                _ if sweep > 0.0 => (on(s), on(t), turn),
                _ => (on(t), on(s), -turn),
            }
        })
        .collect();
    if sweep < 0.0 {
        out.reverse();
    }
    out
}

/// A closed path cut off at one side: what lies beyond is replaced by a straight run along it, so
/// what is inside an odd number of loops before is so after.
fn loop_inside(side: Half, path: &Path) -> Option<Path> {
    let closed = Path { vertices: path.vertices.clone(), closed: true };
    let pieces: Vec<_> = closed.segments().flat_map(|s| segment_inside(&[side], s)).collect();
    let mut vertices = Vec::with_capacity(pieces.len() + 2);
    for (i, &(a, b, bulge)) in pieces.iter().enumerate() {
        vertices.push((a, bulge));
        if pieces[(i + 1) % pieces.len()].0 != b {
            vertices.push((b, 0.0));
        }
    }
    (vertices.len() > 1).then_some(Path { vertices, closed: true })
}

impl Window {
    pub(super) fn new(lo: DVec2, hi: DVec2) -> Self {
        let sides = [(DVec2::X, lo.x), (-DVec2::X, -hi.x), (DVec2::Y, lo.y), (-DVec2::Y, -hi.y)];
        Self { lo, hi, sides: sides.map(|(normal, from)| Half { normal, from: from - ON_EDGE }).to_vec() }
    }

    /// An outline by its corners, either way round; none when it bends inwards or has no area.
    pub(super) fn outline(corners: &[DVec2]) -> Option<Self> {
        let n = corners.len();
        let area: f64 = (0..n).map(|i| (corners[i] - corners[0]).perp_dot(corners[(i + 1) % n] - corners[0])).sum();
        let way = area.signum();
        let runs = (0..n).map(|i| (corners[i], corners[(i + 1) % n])).filter(|(a, b)| a != b);
        let sides = runs.map(|(a, b)| {
            let normal = way * (b - a).perp().normalize();
            Half { normal, from: normal.dot(a) - ON_EDGE }
        });
        let window = Self {
            lo: corners.iter().copied().reduce(DVec2::min)?,
            hi: corners.iter().copied().reduce(DVec2::max)?,
            sides: sides.collect(),
        };
        let near = 1e-9 * (window.hi - window.lo).length();
        let bends_out = window.sides.iter().all(|s| corners.iter().all(|c| s.depth(*c) >= -near));
        (area != 0.0 && window.sides.len() > 2 && bends_out).then_some(window)
    }

    pub(super) fn holds(&self, p: DVec2) -> bool {
        self.sides.iter().all(|s| s.depth(p) >= 0.0)
    }

    /// The parts of a path inside, a closed one that is cut as open ones.
    fn path(&self, path: &Path) -> Vec<Path> {
        let mut out: Vec<Vec<(DVec2, f64)>> = Vec::new();
        let mut end = None;
        for (a, b, bulge) in path.segments().flat_map(|s| segment_inside(&self.sides, s)) {
            match out.last_mut() {
                Some(run) if end == Some(a) => {
                    run.pop();
                    run.extend([(a, bulge), (b, 0.0)]);
                }
                _ => out.push(vec![(a, bulge), (b, 0.0)]),
            }
            end = Some(b);
        }
        let begins = path.vertices.first().map(|v| v.0);
        if path.closed && begins.is_some() && end == begins && out.first().is_some_and(|r| Some(r[0].0) == begins) {
            let mut last = out.pop().unwrap_or_default();
            last.pop();
            match out.first_mut() {
                Some(first) => {
                    last.append(first);
                    *first = last;
                }
                None => return vec![Path { vertices: last, closed: true }],
            }
        }
        out.into_iter().map(|vertices| Path { vertices, closed: false }).collect()
    }

    /// Regions cut off at the edges.
    pub(super) fn loops(&self, loops: &[Path]) -> Vec<Path> {
        let cut = |l: &Path| self.sides.iter().try_fold(l.clone(), |l, side| loop_inside(*side, &l));
        loops.iter().filter_map(cut).collect()
    }

    /// The letters of a text that are whole inside, line by line.
    fn text(&self, shape: &Shape, scale: f64, letters: Letters) -> Vec<Shape> {
        let Shape::Text { at, height, text, angle, align, valign } = shape else { return Vec::new() };
        let stretch = letters.stretch_of(text);
        let turn = DVec2::from_angle(*angle) * height * scale;
        let place = |x: f64, y: f64| *at + turn.rotate(DVec2::new(x * stretch, y));
        let mut out = Vec::new();
        let mut all = true;
        for (start, line) in lay_lines(text, *align, *valign) {
            let mut x = start.x;
            let (mut first, mut kept) = (0.0, String::new());
            for c in line.chars() {
                let next = x + advance(c);
                let whole = [(x, 0.0), (next, 0.0), (x, 1.0), (next, 1.0)].iter().all(|&(x, y)| self.holds(place(x, start.y + y)));
                if whole {
                    if kept.is_empty() {
                        first = x;
                    }
                    kept.push(c);
                }
                all &= whole;
                x = next;
            }
            if !kept.trim().is_empty() {
                out.push(Shape::Text {
                    at: place(first, start.y),
                    height: *height,
                    text: kept,
                    angle: *angle,
                    align: Align::Left,
                    valign: VAlign::Base,
                });
            }
        }
        if all { vec![shape.clone()] } else { out }
    }

    /// The picture with only the part inside shown.
    fn picture(&self, p: &Picture) -> Option<Picture> {
        let window = p.window.map_or([self.lo, self.hi], |[lo, hi]| [lo.max(self.lo), hi.min(self.hi)]);
        if !window[0].cmplt(window[1]).all() {
            return None;
        }
        let cut = Picture { window: Some(window), ..p.clone() };
        (!cut.outline().is_empty()).then_some(cut)
    }

    /// The parts of a shape inside. `scale` is what its paper sizes are multiplied by. Dimensions,
    /// notes and inserts must be taken apart first.
    #[cfg(test)]
    pub(super) fn cut(&self, shape: &Shape, scale: f64) -> Vec<Shape> {
        self.cut_in(shape, scale, Letters::default())
    }

    /// The same for texts in `letters`.
    pub(super) fn cut_in(&self, shape: &Shape, scale: f64, letters: Letters) -> Vec<Shape> {
        match shape {
            Shape::Line(a, b) => line_inside(&self.sides, *a, *b)
                .map(|(s, t)| Shape::Line(a.lerp(*b, s), a.lerp(*b, t)))
                .into_iter()
                .collect(),
            Shape::Circle { center, radius } => Round::circle(*center, *radius)
                .inside(&self.sides, 0.0, TAU)
                .into_iter()
                .map(|(start, end)| match end - start >= TAU {
                    true => shape.clone(),
                    false => Shape::Arc { center: *center, radius: *radius, start, end },
                })
                .collect(),
            Shape::Arc { center, radius, start, end } => Round::circle(*center, *radius)
                .inside(&self.sides, *start, *end)
                .into_iter()
                .map(|(start, end)| Shape::Arc { center: *center, radius: *radius, start, end })
                .collect(),
            Shape::Ellipse { center, major, ratio, start, end } => {
                Round { center: *center, p: *major, q: major.perp() * *ratio }
                    .inside(&self.sides, *start, *end)
                    .into_iter()
                    .map(|(start, end)| Shape::Ellipse { center: *center, major: *major, ratio: *ratio, start, end })
                    .collect()
            }
            Shape::Path(p) => self.path(p).into_iter().map(Shape::Path).collect(),
            Shape::Curve(c) => {
                let vertices = c.points().iter().map(|p| (p.truncate(), 0.0)).collect();
                self.path(&Path { vertices, closed: c.is_closed() }).into_iter().map(Shape::Path).collect()
            }
            Shape::Hatch(loops) => some(self.loops(loops)).map(Shape::Hatch).into_iter().collect(),
            Shape::Fill(f) => {
                some(self.loops(&f.loops)).map(|loops| Shape::Fill(Fill { loops, ..f.clone() })).into_iter().collect()
            }
            Shape::Solid(p) => {
                let corners = Path { vertices: p.map(|p| (p, 0.0)).to_vec(), closed: true };
                some(self.loops(&[corners])).map(|loops| Shape::Fill(Fill::solid(loops))).into_iter().collect()
            }
            Shape::Text { .. } => self.text(shape, scale, letters),
            Shape::Image(p) => self.picture(p).map(Shape::Image).into_iter().collect(),
            // Wide lines are drawn as what they fill.
            Shape::Wide(w) => self.path(&w.middle()).into_iter().map(Shape::Path).collect(),
            Shape::Dimension(_) | Shape::Leader { .. } | Shape::Note(_) | Shape::Styled(_) | Shape::Insert(_) => vec![shape.clone()],
        }
    }
}

fn some(loops: Vec<Path>) -> Option<Vec<Path>> {
    (!loops.is_empty()).then_some(loops)
}
