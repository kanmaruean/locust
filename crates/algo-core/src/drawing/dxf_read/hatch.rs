//! Hatches: regions with their islands, filled solid or with a pattern.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4, PI, TAU};

use glam::{DVec2, DVec3};

use super::build::{Build, Look, Place, Target};
use super::curves::{Spline, chord_tolerance, chorded, size, through};
use super::outlines::sweep;
use super::pairs::{Item, Pair, points};
use crate::drawing::{Fill, Ink, Path, PatternLine, PatternSize, Shape, nearest_index};

/// Loops of one hatch looked at for lying inside each other.
const MOST_NESTED: usize = 400;

/// A piece of a boundary: points with the bulge to the next, the last one with none.
type Piece = Vec<(DVec2, f64)>;

/// The colour between those a gradient runs through; the hatch's own says nothing about them.
fn gradient_ink(pairs: &[Pair]) -> Option<Ink> {
    let colors: Vec<i64> = pairs.iter().filter(|p| p.code == 421).filter_map(Pair::whole).collect();
    let mean = |shift: u32| colors.iter().map(|c| (c >> shift) & 0xFF).sum::<i64>().checked_div(colors.len() as i64);
    Some(Ink::Index(nearest_index([mean(16)? as u8, mean(8)? as u8, mean(0)? as u8])))
}

fn reversed(piece: &[(DVec2, f64)]) -> Piece {
    let n = piece.len();
    (0..n).map(|k| (piece[n - 1 - k].0, if k + 1 < n { -piece[n - 2 - k].1 } else { 0.0 })).collect()
}

/// An arc as pieces of half a turn at most.
fn arc(center: DVec2, radius: f64, start: f64, turn: f64) -> Piece {
    let n = (turn.abs() / PI - 1e-9).ceil().max(1.0);
    let bulge = (turn / n / 4.0).tan();
    (0..=n as usize).map(|k| (center + DVec2::from_angle(start + turn * k as f64 / n) * radius, if k as f64 == n { 0.0 } else { bulge })).collect()
}

/// Where an arc of an edge starts and how far it goes. Those that run clockwise have their angles
/// counted clockwise too.
fn turn_of(edge: &Item) -> (f64, f64) {
    let angle = |code: i32| edge.real(code).unwrap_or(0.0).to_radians();
    let turn = sweep(angle(50), if edge.has(51) { angle(51) } else { TAU });
    if edge.whole(73) == Some(0) { (-angle(50), -turn) } else { (angle(50), turn) }
}

impl<'a, 'f> Build<'a, 'f> {
    pub fn hatch(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        let from = i.pairs.iter().position(|p| p.code == 91);
        let Some(from) = from else { return self.notes.left_out("HATCH without a boundary") };
        let to = i.pairs[from..].iter().position(|p| p.code == 75).map_or(i.pairs.len(), |n| from + n);
        let mut loops: Vec<Path> = Vec::new();
        for path in split(&i.pairs[from..to], 92) {
            loops.extend(self.boundary(path));
        }
        if loops.is_empty() {
            return self.notes.left_out("HATCH without a boundary");
        }
        loops.retain(encloses);
        if loops.is_empty() {
            return self.notes.left_out("HATCH with an empty boundary");
        }
        let after = Item { kind: "", pairs: &i.pairs[to..], extra: &[], parts: Vec::new() };
        // Islands: every other one is filled; or only the outer ring; or everything inside.
        let depth = match after.whole(75) {
            Some(1) => 1,
            Some(2) => 0,
            _ => usize::MAX,
        };
        if depth < usize::MAX && loops.len() <= MOST_NESTED {
            let corners = |l: &Path| chorded(l, self.unit).vertices.into_iter().map(|v| v.0).collect();
            let flat: Vec<Vec<DVec2>> = loops.iter().map(corners).collect();
            let inside = |k: usize| (0..flat.len()).filter(|o| *o != k && holds(&flat[*o], &flat[k])).count();
            let keep: Vec<bool> = (0..flat.len()).map(|k| inside(k) <= depth).collect();
            let mut keep = keep.into_iter();
            loops.retain(|_| keep.next().unwrap_or(true));
        }
        let solid = i.flags(70) == 1 || after.has(450) && after.flags(450) == 1;
        let mut look = look;
        if after.flags(450) == 1 {
            self.notes.count("# colour gradients are shown as one colour");
            look = look.colored(gradient_ink(after.pairs));
        }
        let name = self.letters.name(i.text(2).unwrap_or(b"")).to_uppercase();
        let fill = if solid {
            Fill::solid(loops)
        } else {
            let mut lines = pattern(after.pairs);
            if lines.is_empty() {
                self.notes.count("# hatches don't say what their pattern looks like: they are shown with 45 degree lines");
                let step = 3.175 * after.real(41).filter(|s| *s > 0.0).unwrap_or(1.0) * FRAC_1_SQRT_2;
                let angle = after.real(52).unwrap_or(0.0).to_radians();
                let turned = DVec2::from_angle(angle);
                let line = PatternLine { angle: FRAC_PI_4 + angle, base: DVec2::ZERO, step: turned.rotate(DVec2::new(-step, step)), dashes: Vec::new() };
                lines.push(line);
            }
            let size = PatternSize { angle: after.real(52).unwrap_or(0.0).to_radians(), scale: after.real(41).unwrap_or(1.0) };
            Fill { name: if name.is_empty() { "USER".into() } else { name }, loops, lines, size: Some(size) }
        };
        let height = i.point(10).map_or(0.0, |p| p.z);
        self.add_flat(target, look, i, place, height, vec![Shape::Fill(fill)]);
    }

    /// The loops of one boundary path: a polyline, or edges end to end.
    fn boundary(&mut self, path: &[Pair<'a>]) -> Vec<Path> {
        const POLYLINE: i64 = 2;
        if path[0].whole().unwrap_or(0) & POLYLINE != 0 {
            let mut vertices: Vec<(DVec2, f64)> = Vec::new();
            for p in path {
                let v = p.real().unwrap_or(0.0);
                match (p.code, vertices.last_mut()) {
                    (10, _) => vertices.push((DVec2::new(v, 0.0), 0.0)),
                    (20, Some(c)) => c.0.y = v,
                    (42, Some(c)) => c.1 = v,
                    _ => {}
                }
            }
            return vec![closed(vertices)];
        }
        let edges: Vec<Piece> = split(path, 72).into_iter().filter_map(|e| self.edge(e)).filter(|e| e.len() > 1).collect();
        chained(edges)
    }

    fn edge(&mut self, pairs: &[Pair<'a>]) -> Option<Piece> {
        let e = Item { kind: "", pairs, extra: &[], parts: Vec::new() };
        let center = || e.point(10).map(DVec3::truncate);
        match e.whole(72)? {
            1 => Some(vec![(center()?, 0.0), (e.point(11)?.truncate(), 0.0)]),
            2 => {
                let (start, turn) = turn_of(&e);
                Some(arc(center()?, e.real(40)?.abs(), start, turn))
            }
            3 => {
                let (start, turn) = turn_of(&e);
                let major = e.point(11)?.truncate();
                let ratio = e.real(40)?;
                let whole = Shape::Ellipse { center: center()?, major, ratio, start: start.min(start + turn), end: start.max(start + turn) };
                let tol = chord_tolerance(2.0 * major.length() * self.unit) / self.unit;
                let (mut points, round) = whole.outlines(tol).pop()?;
                if round {
                    points.push(points[0]);
                }
                if turn < 0.0 {
                    points.reverse();
                }
                Some(points.into_iter().map(|p| (p, 0.0)).collect())
            }
            4 => {
                let all = |code: i32| pairs.iter().filter(|p| p.code == code).filter_map(Pair::real).collect::<Vec<f64>>();
                let control = points(pairs, 10);
                let fit = points(pairs, 11);
                let spline = Spline::new(e.whole(94)?.clamp(0, 1000) as usize, all(40), &control, &all(42))
                    .or_else(|| through(&fit, e.point(12), e.point(13)));
                let flat = |p: DVec3| p.truncate();
                let tol = chord_tolerance(size(control.iter().chain(&fit).copied().map(flat)) * self.unit) / self.unit;
                let points = match spline {
                    Some(s) => s.chords(tol, flat),
                    None => control.into_iter().map(flat).collect(),
                };
                Some(points.into_iter().map(|p| (p, 0.0)).collect())
            }
            _ => None,
        }
    }
}

/// The values from each `code` up to the next.
fn split<'p, 'a>(pairs: &'p [Pair<'a>], code: i32) -> Vec<&'p [Pair<'a>]> {
    let starts: Vec<usize> = pairs.iter().enumerate().filter(|(_, p)| p.code == code).map(|(n, _)| n).collect();
    starts.iter().enumerate().map(|(n, &s)| &pairs[s..starts.get(n + 1).copied().unwrap_or(pairs.len())]).collect()
}

fn closed(mut vertices: Piece) -> Path {
    if vertices.len() > 1 && vertices[0].0.distance(vertices[vertices.len() - 1].0) <= noise(&vertices) {
        vertices.pop();
    }
    Path { vertices, closed: true }
}

/// How far apart numbers that mean one point can be: files round them, and the ends of arcs are
/// worked out.
fn noise(points: &[(DVec2, f64)]) -> f64 {
    let farthest = points.iter().map(|v| v.0.abs().max_element()).fold(0.0, f64::max);
    1e-6 * size(points.iter().map(|v| v.0)) + 1e-12 * farthest
}

/// Whether a loop has anything inside: not when all its points are one, or lie on one line.
fn encloses(l: &Path) -> bool {
    let Some(&(from, _)) = l.vertices.first() else { return false };
    let small = noise(&l.vertices);
    if l.segments().any(|(a, b, bulge)| bulge != 0.0 && a.distance(b) > small) {
        return true;
    }
    let far = l.vertices.iter().map(|v| v.0 - from).max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()));
    let along = far.unwrap_or_default().normalize_or_zero();
    l.vertices.iter().any(|v| (v.0 - from).perp_dot(along).abs() > small)
}

/// Edges a loop looks through for the one that goes on; past that it takes them as they come.
const MOST_SEARCHED: usize = 2000;

/// Edges joined end to end into loops. They follow each other in most files, some of them the
/// wrong way round; where one doesn't, the nearest of the rest goes on.
fn chained(mut edges: Vec<Piece>) -> Vec<Path> {
    let start = |e: &Piece| e[0].0;
    let end = |e: &Piece| e[e.len() - 1].0;
    // By the size of the hatch itself, which can be a small thing on a big drawing.
    let all: Piece = edges.iter().flatten().copied().collect();
    let tol = noise(&all);
    let mut out = Vec::new();
    edges.reverse();
    while let Some(mut path) = edges.pop() {
        if let Some(next) = edges.last() {
            let from = |p: DVec2| p.distance(start(next)).min(p.distance(end(next)));
            if start(&path) != end(&path) && from(start(&path)) < from(end(&path)) {
                path = reversed(&path);
            }
        }
        while !edges.is_empty() {
            let here = end(&path);
            let off = |e: &Piece| here.distance(start(e)).min(here.distance(end(e)));
            let last = edges.len() - 1;
            // Closed, unless the next edge starts nearer: sides can be as short as the noise.
            let gap = here.distance(start(&path));
            if path.len() > 2 && gap <= tol && gap <= off(&edges[last]) {
                break;
            }
            let next = if off(&edges[last]) <= tol || edges.len() > MOST_SEARCHED {
                last
            } else {
                (0..edges.len()).rev().min_by(|a, b| off(&edges[*a]).total_cmp(&off(&edges[*b]))).unwrap_or(last)
            };
            let mut edge = edges.remove(next);
            if here.distance(end(&edge)) < here.distance(start(&edge)) {
                edge = reversed(&edge);
            }
            // The end of one is the start of the next.
            path.pop();
            path.extend(edge);
        }
        // Files repeat the point a loop ends at, but not always to the last digit.
        if path.len() > 2 && start(&path).distance(end(&path)) <= tol {
            path.pop();
        }
        out.push(Path { vertices: path, closed: true });
    }
    out
}

/// Whether the loop `inner` lies in `outer`, told by most of its corners.
fn holds(outer: &[DVec2], inner: &[DVec2]) -> bool {
    let inside = |p: DVec2| {
        let crossings = (0..outer.len()).filter(|&k| {
            let (a, b) = (outer[k], outer[(k + 1) % outer.len()]);
            (a.y <= p.y) != (b.y <= p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y)
        });
        crossings.count() % 2 == 1
    };
    let step = (inner.len() / 9).max(1);
    let some: Vec<DVec2> = inner.iter().copied().step_by(step).collect();
    2 * some.iter().filter(|p| inside(**p)).count() > some.len()
}

/// The rows of lines of a pattern, which files give scaled and turned already.
fn pattern(pairs: &[Pair]) -> Vec<PatternLine> {
    let Some(from) = pairs.iter().position(|p| p.code == 78) else { return Vec::new() };
    let rows = split(&pairs[from..], 53).into_iter().filter_map(|row| {
        let row = Item { kind: "", pairs: row, extra: &[], parts: Vec::new() };
        let at = |x: i32, y: i32| Some(DVec2::new(row.real(x)?, row.real(y)?));
        let count = row.flags(79).clamp(0, 100) as usize;
        let line = PatternLine {
            angle: row.real(53)?.to_radians(),
            base: at(43, 44).unwrap_or_default(),
            step: at(45, 46)?,
            dashes: row.pairs.iter().filter(|p| p.code == 49).take(count).filter_map(Pair::real).collect(),
        };
        // Rows on top of each other fill nothing.
        let apart = line.step.dot(DVec2::from_angle(line.angle).perp()).abs();
        (apart > 1e-9 && line.base.length() / apart < 1e12).then_some(line)
    });
    rows.take(100).collect()
}
