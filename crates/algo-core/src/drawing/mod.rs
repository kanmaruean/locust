//! 2D drawings: sections, plan and elevation views with hidden lines removed, laid out side by
//! side and written as DXF or SVG.
//!
//! A [`Drawing`] is flat geometry at real size (1 unit = 1 mm) on named layers. Lines, arcs,
//! circles and ellipses of exact solids stay exact entities; only freeform curves become
//! polylines. Text heights, hatch spacing and dash lengths are paper sizes, multiplied by the
//! drawing's plot scale when it is written.

mod dxf;
mod merge;
mod png;
mod section;
mod source;
mod svg;
mod view;

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use glam::{DVec2, DVec3};

use crate::error::{CoreError, Result};
use crate::geometry::Polyline;

pub use dxf::write_dxf;
pub use png::render_drawing_png;
pub use section::{SectionSpec, contour_curves, section_curves, section_drawing};
pub use source::Source;
pub use svg::write_svg;
pub use view::{ViewFrame, ViewSpec, curves_drawing, view_drawing};

/// How a layer's lines are dashed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Linetype {
    Continuous,
    Hidden,
    Dashed,
    Center,
}

impl Linetype {
    pub const ALL: [Self; 4] = [Self::Continuous, Self::Hidden, Self::Dashed, Self::Center];

    pub fn name(self) -> &'static str {
        match self {
            Self::Continuous => "Continuous",
            Self::Hidden => "HIDDEN",
            Self::Dashed => "DASHED",
            Self::Center => "CENTER",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        let name = name.trim();
        Self::ALL.into_iter().find(|l| l.name().eq_ignore_ascii_case(name))
    }

    /// Dash (positive) and gap (negative) lengths in paper millimetres; empty for a solid line.
    pub fn pattern(self) -> &'static [f64] {
        match self {
            Self::Continuous => &[],
            Self::Hidden => &[3.0, -1.5],
            Self::Dashed => &[6.0, -3.0],
            Self::Center => &[16.0, -3.0, 3.0, -3.0],
        }
    }
}

/// A drawing layer.
#[derive(Debug, Clone, PartialEq)]
pub struct Layer {
    pub name: String,
    /// AutoCAD colour index, 1 to 255 (7 is black on white and white on black).
    pub color: u8,
    pub linetype: Linetype,
    /// Line thickness on paper in hundredths of a millimetre.
    pub lineweight: u16,
}

impl Layer {
    pub fn new(name: impl Into<String>, color: u8, linetype: Linetype, lineweight: u16) -> Self {
        Self { name: name.into(), color, linetype, lineweight }
    }
}

/// Line and arc segments joined end to end. Each vertex carries the bulge of the segment that
/// leaves it: `tan(sweep / 4)`, positive counterclockwise, zero for a straight segment.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Path {
    pub vertices: Vec<(DVec2, f64)>,
    pub closed: bool,
}

/// The circle a bulged segment lies on: centre, radius, start angle and signed sweep.
fn bulge_arc(a: DVec2, b: DVec2, bulge: f64) -> (DVec2, f64, f64, f64) {
    let sweep = 4.0 * bulge.atan();
    let chord = b - a;
    let half = 0.5 * chord.length();
    let radius = half * (1.0 + bulge * bulge) / (2.0 * bulge.abs());
    // Signed distance from the chord's midpoint to the centre, to the left of the chord.
    let h = half * (1.0 - bulge * bulge) / (2.0 * bulge);
    let center = 0.5 * (a + b) + chord.perp().normalize_or_zero() * h;
    let start = (a - center).to_angle();
    (center, radius, start, sweep)
}

impl Path {
    /// The segments as `(start, end, bulge)`, the closing one included.
    pub fn segments(&self) -> impl Iterator<Item = (DVec2, DVec2, f64)> + '_ {
        let n = self.vertices.len();
        let count = if self.closed { n } else { n.saturating_sub(1) };
        (0..count).map(move |i| {
            let (a, bulge) = self.vertices[i];
            (a, self.vertices[(i + 1) % n].0, bulge)
        })
    }

    /// Centre and radius, when the path is one whole circle.
    pub fn as_circle(&self) -> Option<(DVec2, f64)> {
        if !self.closed || self.vertices.len() < 2 || self.vertices.iter().any(|v| v.1 == 0.0) {
            return None;
        }
        let arcs: Vec<_> = self.segments().map(|(a, b, k)| bulge_arc(a, b, k)).collect();
        let (c, r, ..) = arcs[0];
        let turn: f64 = arcs.iter().map(|a| a.3).sum();
        let tol = 1e-9 * (r + c.length());
        ((turn.abs() - TAU).abs() < 1e-9
            && arcs.iter().all(|a| a.0.distance(c) <= tol && (a.1 - r).abs() <= tol))
        .then_some((c, r))
    }

    /// Points along the path with arcs cut into chords at most `tol` off the arc.
    pub fn flatten(&self, tol: f64) -> Vec<DVec2> {
        let mut out = Vec::with_capacity(self.vertices.len() + 1);
        for (a, b, bulge) in self.segments() {
            out.push(a);
            if bulge != 0.0 && a != b {
                let (c, r, start, sweep) = bulge_arc(a, b, bulge);
                let n = arc_steps(r, sweep, tol);
                out.extend((1..n).map(|k| c + DVec2::from_angle(start + sweep * k as f64 / n as f64) * r));
            }
        }
        if !self.closed
            && let Some(&(last, _)) = self.vertices.last()
        {
            out.push(last);
        }
        out
    }

    /// Signed area: positive when the closed path runs counterclockwise.
    pub fn area(&self) -> f64 {
        let Some(&(o, _)) = self.vertices.first() else { return 0.0 };
        self.segments()
            .map(|(a, b, bulge)| {
                let flat = 0.5 * (a - o).perp_dot(b - o);
                if bulge == 0.0 {
                    return flat;
                }
                let (_, r, _, sweep) = bulge_arc(a, b, bulge);
                flat + 0.5 * r * r * (sweep - sweep.sin())
            })
            .sum()
    }

    fn moved(&self, by: DVec2) -> Self {
        Self { vertices: self.vertices.iter().map(|&(p, k)| (p + by, k)).collect(), closed: self.closed }
    }
}

/// Chords needed to keep within `tol` of an arc.
fn arc_steps(radius: f64, sweep: f64, tol: f64) -> usize {
    let step = if tol > 0.0 && radius > tol { 2.0 * (1.0 - tol / radius).acos() } else { FRAC_PI_2 };
    let step = step.clamp(TAU / 720.0, FRAC_PI_2 / 3.0);
    ((sweep.abs() / step) - 1e-9).ceil().max(1.0) as usize
}

/// One drawn thing. Angles are in radians, arcs run counterclockwise from `start` to `end`.
#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    Line(DVec2, DVec2),
    Circle { center: DVec2, radius: f64 },
    Arc { center: DVec2, radius: f64, start: f64, end: f64 },
    /// `center + major cos t + ratio * perp(major) sin t`, for `t` from `start` to `end`.
    Ellipse { center: DVec2, major: DVec2, ratio: f64, start: f64, end: f64 },
    Path(Path),
    /// A region filled with 45 degree lines: its outline first, then its holes.
    Hatch(Vec<Path>),
    /// Text with its top centre at `at` and its capital height in paper millimetres.
    Text { at: DVec2, height: f64, text: String },
    /// A curve in space, for writing a graph's own curves to DXF without flattening them.
    Curve(Polyline),
}

/// Paper distance between hatch lines, in millimetres.
pub(crate) const HATCH_SPACING: f64 = 2.5;

fn arc_points(start: f64, end: f64, n: usize) -> impl Iterator<Item = f64> {
    (0..=n).map(move |k| start + (end - start) * k as f64 / n as f64)
}

impl Shape {
    /// The shape's outlines as point lists (`true` when closed), arcs within `tol`. Text gives none;
    /// a hatch gives its boundary.
    pub fn outlines(&self, tol: f64) -> Vec<(Vec<DVec2>, bool)> {
        match self {
            Self::Line(a, b) => vec![(vec![*a, *b], false)],
            Self::Circle { center, radius } => {
                let n = arc_steps(*radius, TAU, tol).max(8);
                vec![(arc_points(0.0, TAU, n).take(n).map(|t| *center + DVec2::from_angle(t) * *radius).collect(), true)]
            }
            Self::Arc { center, radius, start, end } => {
                let n = arc_steps(*radius, end - start, tol);
                vec![(arc_points(*start, *end, n).map(|t| *center + DVec2::from_angle(t) * *radius).collect(), false)]
            }
            Self::Ellipse { center, major, ratio, start, end } => {
                let n = arc_steps(major.length(), end - start, tol).max(2);
                let minor = major.perp() * *ratio;
                let full = end - start >= TAU - 1e-9;
                let take = if full { n } else { n + 1 };
                let at = |t: f64| *center + *major * t.cos() + minor * t.sin();
                vec![(arc_points(*start, *end, n).take(take).map(at).collect(), full)]
            }
            Self::Path(p) => vec![(p.flatten(tol), p.closed)],
            Self::Hatch(loops) => loops.iter().map(|p| (p.flatten(tol), true)).collect(),
            Self::Text { .. } => Vec::new(),
            Self::Curve(c) => vec![(c.points().iter().map(|p| p.truncate()).collect(), c.is_closed())],
        }
    }

    fn moved(&self, by: DVec2) -> Self {
        match self.clone() {
            Self::Line(a, b) => Self::Line(a + by, b + by),
            Self::Circle { center, radius } => Self::Circle { center: center + by, radius },
            Self::Arc { center, radius, start, end } => Self::Arc { center: center + by, radius, start, end },
            Self::Ellipse { center, major, ratio, start, end } => {
                Self::Ellipse { center: center + by, major, ratio, start, end }
            }
            Self::Path(p) => Self::Path(p.moved(by)),
            Self::Hatch(loops) => Self::Hatch(loops.iter().map(|p| p.moved(by)).collect()),
            Self::Text { at, height, text } => Self::Text { at: at + by, height, text },
            Self::Curve(c) => {
                let moved = c.translate(by.extend(0.0));
                Self::Curve(moved.unwrap_or(c))
            }
        }
    }

    /// Lower and upper corners, exact for arcs. Text is sized by `scale`, its width estimated.
    fn bounds(&self, scale: f64) -> Option<(DVec2, DVec2)> {
        let mut lo = DVec2::splat(f64::INFINITY);
        let mut hi = DVec2::splat(f64::NEG_INFINITY);
        let mut add = |p: DVec2| {
            lo = lo.min(p);
            hi = hi.max(p);
        };
        let quarter_turns = |start: f64, end: f64| {
            let first = (start / FRAC_PI_2).ceil() as i64;
            let last = (end / FRAC_PI_2).floor() as i64;
            (first..=last).map(|k| k as f64 * FRAC_PI_2)
        };
        let mut add_path = |p: &Path| {
            for (a, b, bulge) in p.segments() {
                add(a);
                add(b);
                if bulge != 0.0 && a != b {
                    let (c, r, start, sweep) = bulge_arc(a, b, bulge);
                    for t in quarter_turns(start.min(start + sweep), start.max(start + sweep)) {
                        add(c + DVec2::from_angle(t) * r);
                    }
                }
            }
        };
        match self {
            Self::Path(p) => add_path(p),
            Self::Hatch(loops) => loops.iter().for_each(add_path),
            Self::Circle { center, radius } => {
                add(*center - DVec2::splat(*radius));
                add(*center + DVec2::splat(*radius));
            }
            Self::Arc { center, radius, start, end } => {
                for t in [*start, *end].into_iter().chain(quarter_turns(*start, *end)) {
                    add(*center + DVec2::from_angle(t) * *radius);
                }
            }
            Self::Ellipse { center, major, ratio, start, end } => {
                let minor = major.perp() * *ratio;
                let at = |t: f64| *center + *major * t.cos() + minor * t.sin();
                add(at(*start));
                add(at(*end));
                for peak in [minor.x.atan2(major.x), minor.y.atan2(major.y)] {
                    let first = ((start - peak) / PI).ceil() as i64;
                    let last = ((end - peak) / PI).floor() as i64;
                    (first..=last).for_each(|k| add(at(peak + k as f64 * PI)));
                }
            }
            Self::Text { at, height, text } => {
                let half = 0.45 * height * scale * text.chars().count() as f64;
                add(*at - DVec2::new(half, height * scale));
                add(*at + DVec2::new(half, 0.0));
            }
            Self::Line(..) | Self::Curve(_) => {
                self.outlines(0.0).into_iter().flat_map(|o| o.0).for_each(add);
            }
        }
        (lo.x <= hi.x).then_some((lo, hi))
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Entity {
    /// Index into [`Drawing::layers`].
    pub layer: usize,
    pub shape: Shape,
}

/// Flat geometry at real size on named layers.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Drawing {
    pub layers: Vec<Layer>,
    pub entities: Vec<Entity>,
    /// Model millimetres per paper millimetre (50 for 1:50); zero picks one that fits A3.
    pub plot_scale: f64,
}

/// The usual drawing scales, as model millimetres per paper millimetre.
fn standard_scale(at_least: f64) -> f64 {
    let decade = 10f64.powf(at_least.max(1e-9).log10().floor());
    [1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .map(|m| m * decade)
        .find(|s| *s >= at_least * (1.0 - 1e-9))
        .unwrap_or(at_least)
}

/// A layer name CAD programs accept: control characters and `<>/\":;?*|,=` and backquotes become `_`.
pub fn layer_name(raw: &str) -> String {
    let clean: String = raw
        .trim()
        .chars()
        .map(|c| if c.is_control() || "<>/\\\":;?*|,=`".contains(c) { '_' } else { c })
        .take(200)
        .collect();
    if clean.is_empty() { "0".into() } else { clean }
}

impl Drawing {
    /// The index of the layer named like `layer`, added when there is none yet.
    pub fn layer(&mut self, layer: Layer) -> usize {
        match self.layers.iter().position(|l| l.name.eq_ignore_ascii_case(&layer.name)) {
            Some(i) => i,
            None => {
                self.layers.push(layer);
                self.layers.len() - 1
            }
        }
    }

    pub fn push(&mut self, layer: usize, shape: Shape) {
        self.entities.push(Entity { layer, shape });
    }

    /// Lower and upper corners of everything drawn.
    pub fn bounds(&self) -> Option<(DVec2, DVec2)> {
        let scale = if self.plot_scale > 0.0 { self.plot_scale } else { self.auto_scale() };
        self.bounds_at(scale, |_| true)
    }

    fn bounds_at(&self, scale: f64, keep: impl Fn(&Shape) -> bool) -> Option<(DVec2, DVec2)> {
        self.entities
            .iter()
            .filter(|e| keep(&e.shape))
            .filter_map(|e| e.shape.bounds(scale))
            .reduce(|(lo, hi), (a, b)| (lo.min(a), hi.max(b)))
    }

    /// The first usual scale at which the geometry fits an A3 sheet with margins.
    fn auto_scale(&self) -> f64 {
        let Some((lo, hi)) = self.bounds_at(1.0, |s| !matches!(s, Shape::Text { .. })) else { return 1.0 };
        let size = hi - lo;
        let need = (size.max_element() / 380.0).max(size.min_element() / 260.0);
        if need > 0.0 { standard_scale(need) } else { 1.0 }
    }

    /// The plot scale the drawing is written with.
    pub fn resolved_scale(&self) -> f64 {
        if self.plot_scale > 0.0 { self.plot_scale } else { self.auto_scale() }
    }

    fn add_moved(&mut self, other: &Drawing, by: DVec2) {
        let map: Vec<usize> = other.layers.iter().map(|l| self.layer(l.clone())).collect();
        for e in &other.entities {
            let shape = if by == DVec2::ZERO { e.shape.clone() } else { e.shape.moved(by) };
            self.push(map[e.layer], shape);
        }
    }

    /// Whether the drawing only holds finite, writable numbers.
    pub fn check(&self) -> Result<()> {
        let finite = self
            .entities
            .iter()
            .all(|e| e.shape.bounds(1.0).is_none_or(|(lo, hi)| lo.is_finite() && hi.is_finite()));
        if finite { Ok(()) } else { Err(CoreError::NonFiniteCoordinate { context: "drawing" }) }
    }

    /// The straight pieces to show on screen: arcs as chords, hatches as their lines.
    pub fn display_lines(&self) -> Vec<(Vec<DVec2>, bool)> {
        let Some((lo, hi)) = self.bounds() else { return Vec::new() };
        let tol = 2e-4 * (hi - lo).length();
        let spacing = HATCH_SPACING * self.resolved_scale();
        self.entities
            .iter()
            .flat_map(|e| match &e.shape {
                Shape::Hatch(loops) => {
                    hatch_lines(loops, spacing, tol).into_iter().map(|(a, b)| (vec![a, b], false)).collect()
                }
                s => s.outlines(tol),
            })
            .collect()
    }
}

/// Most lines one hatch is drawn with; a finer hatch gets wider spacing.
const MAX_HATCH_LINES: f64 = 5000.0;

/// The 45 degree lines that fill a region, `spacing` apart and in step with the drawing's origin,
/// so regions that touch line up.
pub(crate) fn hatch_lines(loops: &[Path], spacing: f64, tol: f64) -> Vec<(DVec2, DVec2)> {
    let along = DVec2::from_angle(FRAC_PI_2 / 2.0);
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
        return Vec::new();
    }
    let spacing = spacing * ((hi - lo) / spacing / MAX_HATCH_LINES).ceil().max(1.0);
    let first = (lo / spacing).ceil() as i64;
    let last = (hi / spacing).floor() as i64;
    let mut hits: Vec<Vec<f64>> = vec![Vec::new(); (last - first + 1).max(0) as usize];
    for (a, b) in edges {
        let (y0, y1) = (a.y.min(b.y), a.y.max(b.y));
        // Half-open, so a line through a shared corner counts it once.
        let mut k = ((y0 / spacing).ceil() as i64).max(first);
        while k <= last && (k as f64) * spacing < y1 {
            let y = k as f64 * spacing;
            if y >= y0 {
                hits[(k - first) as usize].push(a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y));
            }
            k += 1;
        }
    }
    let mut out = Vec::new();
    for (row, mut xs) in hits.into_iter().enumerate() {
        let y = across * ((first + row as i64) as f64 * spacing);
        xs.sort_by(f64::total_cmp);
        for pair in xs.chunks_exact(2) {
            if pair[1] - pair[0] > 1e-3 * spacing {
                out.push((along * pair[0] + y, along * pair[1] + y));
            }
        }
    }
    out
}

/// How [`sheet`] places its drawings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Arrange {
    /// Left to right, bottoms level.
    Row,
    /// Top to bottom, left edges level.
    Column,
    /// On top of each other, unmoved.
    Overlay,
}

impl Arrange {
    pub fn from_name(name: &str) -> Option<Self> {
        match name.trim().to_ascii_lowercase().as_str() {
            "row" => Some(Self::Row),
            "column" => Some(Self::Column),
            "overlay" => Some(Self::Overlay),
            _ => None,
        }
    }
}

const TITLE_HEIGHT: f64 = 5.0;
const SCALE_HEIGHT: f64 = 3.0;

/// Put drawings on one sheet with titles under them. The first drawing keeps its coordinates.
/// `gap` and `plot_scale` of zero pick a 20 mm paper gap and a usual scale that fits A3.
pub fn sheet(drawings: &[&Drawing], arrange: Arrange, gap: f64, titles: &[&str], plot_scale: f64) -> Result<Drawing> {
    for (value, what) in [(gap, "gap"), (plot_scale, "plot_scale")] {
        if !value.is_finite() || value < 0.0 {
            return Err(CoreError::InvalidParameter(format!("sheet {what} must be zero or more, got {value}")));
        }
    }
    let lay_out = |scale: f64| {
        let gap = if gap > 0.0 { gap } else { 20.0 * scale };
        let mut out = Drawing { plot_scale, ..Drawing::default() };
        // The sheet so far: its corners with titles.
        let mut used: Option<(DVec2, DVec2)> = None;
        let mut first: Option<(DVec2, DVec2)> = None;
        for (i, d) in drawings.iter().enumerate() {
            let Some((lo, hi)) = d.bounds_at(scale, |_| true) else { continue };
            let title = titles.get(i).map(|t| t.trim()).filter(|t| !t.is_empty());
            let by = match (arrange, used, first) {
                (Arrange::Row, Some((_, right)), Some((base, _))) => DVec2::new(right.x + gap - lo.x, base.y - lo.y),
                (Arrange::Column, Some((bottom, _)), Some((base, _))) => {
                    DVec2::new(base.x - lo.x, bottom.y - gap - hi.y)
                }
                _ => DVec2::ZERO,
            };
            out.add_moved(d, by);
            let (mut lo, hi) = (lo + by, hi + by);
            first.get_or_insert((lo, hi));
            if let Some(title) = title {
                let layer = out.layer(Layer::new("TEXT", 7, Linetype::Continuous, 25));
                let x = 0.5 * (lo.x + hi.x);
                let mut y = lo.y - 6.0 * scale;
                out.push(layer, Shape::Text { at: DVec2::new(x, y), height: TITLE_HEIGHT, text: title.to_string() });
                y -= (TITLE_HEIGHT + 2.0) * scale;
                out.push(
                    layer,
                    Shape::Text { at: DVec2::new(x, y), height: SCALE_HEIGHT, text: format!("SCALE {}", scale_label(scale)) },
                );
                lo.y = y - SCALE_HEIGHT * scale;
            }
            used = Some(used.map_or((lo, hi), |(a, b)| (a.min(lo), b.max(hi))));
        }
        out
    };
    if plot_scale > 0.0 {
        return Ok(lay_out(plot_scale));
    }
    // Gaps and titles grow with the scale, so try the usual scales until the sheet fits.
    let mut scale = drawings.iter().map(|d| d.auto_scale()).fold(0.0, f64::max);
    if scale <= 0.0 {
        scale = 1.0;
    }
    let mut out = lay_out(scale);
    for _ in 0..12 {
        let need = out.auto_scale();
        if need <= scale * (1.0 + 1e-9) {
            break;
        }
        scale = need;
        out = lay_out(scale);
    }
    out.plot_scale = scale;
    Ok(out)
}

/// `1:50`, or `2:1` for an enlargement.
pub fn scale_label(scale: f64) -> String {
    let short = |x: f64| {
        let rounded = (x * 1000.0).round() / 1000.0;
        format!("{rounded}")
    };
    if scale >= 1.0 { format!("1:{}", short(scale)) } else { format!("{}:1", short(1.0 / scale)) }
}

/// A point of the drawing plane as written to files: rounded to a nanometre-scale grid so exact
/// sizes read back as typed.
pub(crate) fn tidy(x: f64) -> f64 {
    let r = (x * 1e9).round() / 1e9;
    if !r.is_finite() {
        x
    } else if r == 0.0 {
        0.0
    } else {
        r
    }
}

fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

fn unit(v: DVec3, what: &str) -> Result<DVec3> {
    if !v.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context: "drawing direction" });
    }
    v.try_normalize().ok_or_else(|| bad(format!("{what} cannot be a zero vector")))
}

#[cfg(test)]
mod tests;
