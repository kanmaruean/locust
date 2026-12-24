//! Hatching: regions filled with rows of lines, dashed or not, or with solid colour.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

use glam::{DAffine2, DVec2};

use super::flat::mean_scale;
use super::{Drawing, Entity, Path, Shape};

/// Paper distance between the lines of a [`super::Shape::Hatch`], in millimetres.
pub(crate) const HATCH_SPACING: f64 = 2.5;

/// Most rows of lines one hatch is drawn with; a finer hatch gets wider spacing.
const MAX_HATCH_LINES: f64 = 5000.0;

/// Most dashes one hatch is drawn with; past that its lines are drawn whole.
const MAX_DASHES: f64 = 200_000.0;

/// A region filled with solid colour or a pattern, sized with the drawing, not on paper.
#[derive(Debug, Clone, PartialEq)]
pub struct Fill {
    /// The pattern's name in CAD programs; `SOLID` for solid colour.
    pub name: String,
    /// Outlines, islands and holes: a point is filled when it lies inside an odd number of them.
    pub loops: Vec<Path>,
    /// The pattern's rows of lines; none for solid colour.
    pub lines: Vec<PatternLine>,
    /// What a file says its pattern was made with.
    pub size: Option<PatternSize>,
}

/// How a pattern came to be from its lines in a CAD program's list of patterns.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PatternSize {
    /// Turned counterclockwise, in radians.
    pub angle: f64,
    pub scale: f64,
}

impl PatternSize {
    pub(super) fn transformed(self, m: &DAffine2) -> Self {
        Self { angle: self.angle + m.transform_vector2(DVec2::X).to_angle(), scale: self.scale * mean_scale(&m.matrix2) }
    }
}

/// One family of parallel lines of a pattern, in the drawing's coordinates.
#[derive(Debug, Clone, PartialEq)]
pub struct PatternLine {
    /// Direction of the lines, in radians.
    pub angle: f64,
    /// A point one of the lines starts its dashes at.
    pub base: DVec2,
    /// From there to the same point of the next line.
    pub step: DVec2,
    /// Dash (positive), gap (negative) and dot (zero) lengths; empty for unbroken lines.
    pub dashes: Vec<f64>,
}

impl Fill {
    /// Solid colour inside `loops`.
    pub fn solid(loops: Vec<Path>) -> Self {
        Self { name: "SOLID".into(), loops, lines: Vec::new(), size: None }
    }

    /// Lines at 45 degrees inside `loops`, `spacing` apart in the drawing's units.
    pub fn lines(loops: Vec<Path>, spacing: f64) -> Self {
        Self { name: "ANSI31".into(), loops, lines: vec![hatch_pattern(spacing)], size: None }
    }

    /// The same lines both ways.
    pub fn cross(loops: Vec<Path>, spacing: f64) -> Self {
        let one = hatch_pattern(spacing);
        let other = PatternLine { angle: one.angle + FRAC_PI_2, step: one.step.perp(), ..one.clone() };
        Self { name: "ANSI37".into(), loops, lines: vec![one, other], size: None }
    }

    /// The pattern of this fill inside other `loops`. Its lines are `spacing` apart, or as they are
    /// when that is 0.
    pub fn like(&self, loops: Vec<Path>, spacing: f64) -> Self {
        let apart = |l: &PatternLine| l.step.dot(DVec2::from_angle(l.angle).perp()).abs();
        let own = self.lines.first().map_or(0.0, apart);
        let k = if spacing > 0.0 && own > 0.0 { spacing / own } else { 1.0 };
        let lines = self.lines.iter().map(|l| PatternLine {
            base: l.base * k,
            step: l.step * k,
            dashes: l.dashes.iter().map(|d| d * k).collect(),
            ..*l
        });
        let size = self.size.map(|s| PatternSize { scale: s.scale * k, ..s });
        Self { name: self.name.clone(), loops, lines: lines.collect(), size }
    }

    pub fn is_solid(&self) -> bool {
        self.lines.is_empty()
    }

    /// The pattern's lines inside the region; none for solid colour.
    pub(crate) fn pattern(&self, tol: f64) -> Vec<(DVec2, DVec2)> {
        self.lines.iter().flat_map(|l| l.inside(&self.loops, tol)).collect()
    }
}

impl Drawing {
    /// The first fill of each pattern on the drawing, its blocks and its sheets.
    pub fn patterns(&self) -> Vec<Fill> {
        let blocks = self.blocks();
        let all = std::iter::once(self).chain(self.layouts.iter().map(|l| &l.sheet)).chain(blocks.iter().map(|b| &b.drawing));
        let mut out: Vec<Fill> = Vec::new();
        for e in all.flat_map(|d| &d.entities) {
            if let Shape::Fill(f) = &e.shape
                && !f.is_solid()
                && !out.iter().any(|o| o.name.eq_ignore_ascii_case(&f.name))
            {
                out.push(Fill { loops: Vec::new(), ..f.clone() });
            }
        }
        out
    }

    /// Fill what each closed path goes round, on the path's layer and under all lines. Paths that
    /// overlap are each filled whole.
    pub fn fill_paths(&mut self, fill: impl Fn(Vec<Path>) -> Fill) {
        let filled = |e: &Entity| match &e.shape {
            Shape::Path(p) if p.closed => Some(Entity { shape: Shape::Fill(fill(vec![p.clone()])), ..e.clone() }),
            _ => None,
        };
        let fills: Vec<Entity> = self.entities.iter().filter_map(filled).collect();
        self.entities.splice(0..0, fills);
    }
}

/// The 45 degree lines that fill a region, `spacing` apart and in step with the drawing's origin,
/// so regions that touch line up.
pub(crate) fn hatch_lines(loops: &[Path], spacing: f64, tol: f64) -> Vec<(DVec2, DVec2)> {
    let along = DVec2::from_angle(FRAC_PI_4);
    let (rows, _) = rows(loops, along, 0.0, spacing, tol);
    rows.into_iter().map(|r| (along * r.from + along.perp() * r.y, along * r.to + along.perp() * r.y)).collect()
}

/// The lines of a [`super::Shape::Hatch`] as a pattern, which can be turned.
pub(crate) fn hatch_pattern(spacing: f64) -> PatternLine {
    let across = DVec2::from_angle(FRAC_PI_4).perp();
    PatternLine { angle: FRAC_PI_4, base: DVec2::ZERO, step: across * spacing, dashes: Vec::new() }
}

/// A piece of a line inside a region, in coordinates along and across the lines.
struct Row {
    number: i64,
    y: f64,
    from: f64,
    to: f64,
}

/// The pieces of the lines at `base + k * spacing` across `along` that lie inside, and how many
/// lines each one stands for where there would be too many.
fn rows(loops: &[Path], along: DVec2, base: f64, spacing: f64, tol: f64) -> (Vec<Row>, i64) {
    let across = along.perp();
    let mut edges = Vec::new();
    for l in loops {
        let pts = l.flatten(tol);
        for i in 0..pts.len() {
            let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
            edges.push((DVec2::new(a.dot(along), a.dot(across)), DVec2::new(b.dot(along), b.dot(across))));
        }
    }
    let lo = edges.iter().fold(f64::INFINITY, |m, e| m.min(e.0.y));
    let hi = edges.iter().fold(f64::NEG_INFINITY, |m, e| m.max(e.0.y));
    if !(hi > lo && spacing > 0.0) {
        return (Vec::new(), 1);
    }
    let every = ((hi - lo) / spacing / MAX_HATCH_LINES).ceil().max(1.0);
    let spacing = spacing * every;
    let first = ((lo - base) / spacing).ceil() as i64;
    let last = ((hi - base) / spacing).floor() as i64;
    let mut hits: Vec<Vec<f64>> = vec![Vec::new(); (last - first + 1).max(0) as usize];
    for (a, b) in edges {
        let (y0, y1) = (a.y.min(b.y), a.y.max(b.y));
        // Half-open, so a line through a shared corner counts it once.
        let mut k = (((y0 - base) / spacing).ceil() as i64).max(first);
        while k <= last && base + (k as f64) * spacing < y1 {
            let y = base + k as f64 * spacing;
            if y >= y0 {
                hits[(k - first) as usize].push(a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y));
            }
            k += 1;
        }
    }
    let mut out = Vec::new();
    for (row, mut xs) in hits.into_iter().enumerate() {
        let k = first + row as i64;
        let y = base + k as f64 * spacing;
        xs.sort_by(f64::total_cmp);
        for &[from, to] in xs.as_chunks().0 {
            if to - from > 1e-3 * spacing {
                out.push(Row { number: k, y, from, to });
            }
        }
    }
    (out, every as i64)
}

impl PatternLine {
    /// The dashes of these lines inside a region.
    fn inside(&self, loops: &[Path], tol: f64) -> Vec<(DVec2, DVec2)> {
        let along = DVec2::from_angle(self.angle);
        let across = along.perp();
        // Rows count upwards whichever way the pattern steps.
        let step = if self.step.dot(across) < 0.0 { -self.step } else { self.step };
        let (found, every) = rows(loops, along, self.base.dot(across), step.dot(across), tol);
        let at = |x: f64, y: f64| along * x + across * y;
        let period: f64 = self.dashes.iter().map(|d| d.abs()).sum();
        let length: f64 = found.iter().map(|r| r.to - r.from).sum();
        if period <= 0.0 || length / period * self.dashes.len() as f64 > MAX_DASHES {
            return found.into_iter().map(|r| (at(r.from, r.y), at(r.to, r.y))).collect();
        }
        let mut out = Vec::new();
        for r in found {
            let start = self.base.dot(along) + r.number as f64 * every as f64 * step.dot(along);
            let first = start + ((r.from - start) / period).floor() * period;
            // Counted, not walked: far from the origin a small step can get lost in rounding.
            for n in 0..((r.to - first) / period).ceil().max(0.0) as usize {
                let mut x = first + n as f64 * period;
                for d in &self.dashes {
                    let end = x + d.abs();
                    if *d >= 0.0 && end >= r.from && x <= r.to {
                        out.push((at(x.max(r.from), r.y), at(end.min(r.to), r.y)));
                    }
                    x = end;
                }
            }
        }
        out
    }
}
