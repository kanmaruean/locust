//! Dimensions and notes: what they measure, and the lines, arrows and text they are drawn with.
//!
//! Points measured are at real size; everything else (how far a dimension line stands off, text
//! and arrow sizes) is in paper millimetres, so a drawing's plot scale changes how its
//! dimensions look, never what they say.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use glam::{DVec2, DVec3};

use super::text::{line_width, text_size};
use super::view::along_axis;
use super::cad_dims;
use super::cad_style::InUse;
use super::{Align, Drawing, Entity, Ink, Layer, Letters, Linetype, Pen, Shape, VAlign, ViewFrame, bad, bulge_arc};
use crate::error::{CoreError, Result};

/// How the ends of a linear dimension line are marked.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ends {
    Arrow,
    /// Short 45 degree strokes, as on building drawings.
    Tick,
}

/// How a dimension is written: a dimension style in CAD.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DimStyle {
    pub ends: Ends,
    /// Most decimals; zeros at the end are left out.
    pub decimals: u8,
    /// Capital height in paper millimetres. Arrows and gaps keep in proportion.
    pub text_height: f64,
    /// A style of an office, which decides all of this and more instead.
    pub cad: Option<InUse>,
}

impl DimStyle {
    pub fn check(&self) -> Result<()> {
        if self.cad.is_some() {
            return Ok(());
        }
        if self.decimals > 8 {
            return Err(bad(format!("decimals must be from 0 to 8, got {}", self.decimals)));
        }
        check_text_height(self.text_height)
    }
    /// A length as it is written.
    fn length(&self, x: f64) -> String {
        self.cad.map_or_else(|| size_text(x, self.decimals), |c| c.style.of_kind(0).length(x, ""))
    }

    /// The same style on a drawing made `k` times bigger.
    fn scaled(&mut self, k: f64) {
        if let Some(scale) = self.cad.as_mut().and_then(|c| c.scale.as_mut()) {
            *scale *= k;
        }
    }

    pub(crate) fn arrow(&self) -> f64 {
        self.text_height
    }
    /// Between text and line, and between the drawing and an extension line.
    pub(crate) fn gap(&self) -> f64 {
        0.25 * self.text_height
    }
    /// How far extension lines run past the dimension line.
    pub(crate) fn beyond(&self) -> f64 {
        0.5 * self.text_height
    }
    /// Half the width and height of a tick.
    pub(crate) fn tick(&self) -> f64 {
        0.5 * self.text_height
    }
}

/// The smallest text and arrows on paper, in mm. Offices do plot text too small to read on paper: the
/// ports of a schematic at 0.39 mm on A3, to be zoomed into on screen. A height given in metres is still caught.
pub(crate) const SMALLEST: f64 = 0.1;

pub fn check_text_height(h: f64) -> Result<()> {
    if (SMALLEST..=100.0).contains(&h) { Ok(()) } else { Err(bad(format!("text_height_mm must be from {SMALLEST} to 100, got {h}"))) }
}

/// A size as it is written: at most `decimals` places, no zeros at the end.
pub fn size_text(x: f64, decimals: u8) -> String {
    let text = format!("{x:.*}", decimals as usize);
    let text = if text.contains('.') { text.trim_end_matches('0').trim_end_matches('.') } else { &text };
    if text == "-0" { "0".into() } else { text.into() }
}

#[derive(Debug, Clone, PartialEq)]
pub enum Dimension {
    /// Sizes along one line, between neighbouring stations.
    Linear {
        /// The points measured, in order along `dir`.
        stations: Vec<DVec2>,
        /// Unit direction measured along, pointing the way the text reads.
        dir: DVec2,
        /// The dimension line passes `out` paper millimetres from this point.
        line: DVec2,
        out: DVec2,
        /// Real size over size on the drawing: more than 1 for lengths a slanted view shows short.
        times: f64,
        /// Text in place of each size, `<>` standing for the size itself; missing or empty: the size.
        texts: Vec<String>,
        style: DimStyle,
    },
    /// The radius or diameter of a circle or arc, written beside it.
    Round {
        center: DVec2,
        radius: f64,
        diameter: bool,
        /// The direction from the centre to the arrow and the text.
        toward: f64,
        /// The text starts `out` paper millimetres past the first of these distances from the
        /// centre, or past the second when the first is more than [`REACH`] away on paper.
        clear: [f64; 2],
        out: f64,
        text: String,
        style: DimStyle,
    },
    /// The angle at `vertex`, counterclockwise from `from` to `to`.
    Angle { vertex: DVec2, from: DVec2, to: DVec2, radius_mm: f64, text: String, style: DimStyle },
}

/// Longest leader, in paper millimetres, a radius gets to bring its text out of the drawing.
const REACH: f64 = 45.0;

/// What one dimension measures, as CAD programs store it.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Measure {
    /// The two points, a point on the dimension line, and the angle measured along.
    Linear { a: DVec2, b: DVec2, line: DVec2, angle: f64 },
    Radius { center: DVec2, on: DVec2 },
    Diameter { far: DVec2, on: DVec2 },
    /// A point on each side, and where the arc crosses the middle.
    Angle { vertex: DVec2, a: DVec2, b: DVec2, arc: DVec2 },
}

/// One dimension, drawn.
#[derive(Debug, Clone)]
pub(crate) struct Drawn {
    pub measure: Measure,
    pub size: f64,
    /// Text in place of the size (with `<>` for it), or empty.
    pub text: String,
    pub text_at: DVec2,
    /// The text is not where a CAD program would put it by itself.
    pub moved: bool,
    pub parts: Vec<Shape>,
    /// Colour and pen of each part, where a style of an office gives them; none has the dimension's.
    pub looks: Vec<(Ink, Pen)>,
}

impl Drawn {
    /// The colour and pen of a part, `ByBlock` standing for the dimension's own.
    pub fn look(&self, part: usize) -> Option<(Ink, Pen)> {
        self.looks.get(part).copied()
    }
}

/// A filled arrowhead with its tip at `tip`, pointing along `dir`.
pub(super) fn arrow(tip: DVec2, dir: DVec2, size: f64) -> Shape {
    let back = tip - dir * size;
    let side = dir.perp() * (size / 6.0);
    Shape::Solid([tip, back + side, back - side])
}

pub(super) fn label(custom: &str, size: &str) -> String {
    if custom.trim().is_empty() { size.to_string() } else { custom.replace("<>", size) }
}

fn turned_text(at: DVec2, height: f64, text: String, angle: f64) -> Shape {
    Shape::Text { at, height, text, angle, align: Align::Center, valign: VAlign::Middle }
}

/// The angle at which text along `dir` reads from below or from the right.
pub(crate) fn readable(dir: DVec2) -> DVec2 {
    if dir.x < -1e-9 || (dir.x.abs() <= 1e-9 && dir.y < 0.0) { -dir } else { dir }
}

impl Dimension {
    /// How its texts are written where its style decides that.
    pub(crate) fn own_letters(&self) -> Option<Letters> {
        let kind = match self {
            Self::Linear { .. } => 0,
            Self::Angle { .. } => 2,
            Self::Round { diameter, .. } => if *diameter { 3 } else { 4 },
        };
        self.style().cad.map(|c| c.style.of_kind(kind).letters)
    }

    pub(crate) fn style(&self) -> DimStyle {
        match self {
            Self::Linear { style, .. } | Self::Round { style, .. } | Self::Angle { style, .. } => *style,
        }
    }

    /// What its texts say in place of the sizes, one per line.
    pub(crate) fn own_texts(&self) -> String {
        match self {
            Self::Linear { texts, .. } => texts.join("\n"),
            Self::Round { text, .. } | Self::Angle { text, .. } => text.clone(),
        }
    }

    /// Real size over size on the drawing.
    pub(crate) fn times(&self) -> f64 {
        if let Self::Linear { times, .. } = self { *times } else { 1.0 }
    }

    pub(crate) fn moved(&self, by: DVec2) -> Self {
        let mut d = self.clone();
        match &mut d {
            Self::Linear { stations, line, .. } => {
                stations.iter_mut().for_each(|p| *p += by);
                *line += by;
            }
            Self::Round { center, .. } => *center += by,
            Self::Angle { vertex, from, to, .. } => [vertex, from, to].into_iter().for_each(|p| *p += by),
        }
        d
    }

    /// `self` drawn `k` times bigger, still saying what it said.
    pub(crate) fn scaled(&self, k: f64) -> Self {
        let mut d = self.clone();
        match &mut d {
            Self::Linear { stations, dir, line, times, texts, style, .. } => {
                *texts = stations
                    .windows(2)
                    .enumerate()
                    .map(|(i, w)| label(texts.get(i).map_or("", |t| t), &style.length((w[1] - w[0]).dot(*dir).abs() * *times)))
                    .collect();
                stations.iter_mut().for_each(|p| *p *= k);
                *line *= k;
                style.scaled(k);
            }
            Self::Round { center, radius, diameter, clear, text, style, .. } => {
                *text = label(text, &round_text(*radius, *diameter, *style));
                *center *= k;
                *radius *= k;
                style.scaled(k);
                clear.iter_mut().for_each(|c| *c *= k);
            }
            Self::Angle { vertex, from, to, style, .. } => {
                [vertex, from, to].into_iter().for_each(|p| *p *= k);
                style.scaled(k);
            }
        }
        d
    }

    /// The dimensions at a plot scale (real millimetres per paper millimetre), written in `letters`.
    pub(crate) fn drawn(&self, scale: f64, letters: Letters) -> Vec<Drawn> {
        match self {
            Self::Linear { stations, dir, line, out, times, texts, style: DimStyle { cad: Some(cad), .. } } => {
                cad_dims::linear(stations, *dir, *line + *out * scale, *times, texts, *cad, scale)
            }
            Self::Linear { stations, dir, line, out, times, texts, style } => {
                linear(stations, *dir, *line + *out * scale, *times, texts, *style, scale, letters)
            }
            Self::Round { center, radius, diameter, toward, clear, out, text, style } => {
                let u = DVec2::from_angle(*toward);
                let clear = if clear[0] <= REACH * scale { clear[0] } else { clear[1] };
                let tip = *center + u * *radius;
                if let Some(cad) = style.cad {
                    let reach = clear.max(*radius) + out * scale;
                    return vec![cad_dims::round(*center, *radius, *diameter, u, reach, text, cad, scale)];
                }
                let elbow = *center + u * (clear.max(*radius) + out * scale);
                let size = round_text(*radius, *diameter, *style);
                let written = label(text, &size);
                let side = if u.x < -1e-9 { -1.0 } else { 1.0 };
                let h = style.text_height;
                let end = elbow + DVec2::X * (side * h * scale);
                let half = 0.5 * h * text_size(&written).x * letters.stretch_of(&written);
                let text_at = end + DVec2::X * (side * (style.gap() + half) * scale);
                let parts = vec![
                    Shape::Line(tip, elbow),
                    Shape::Line(elbow, end),
                    arrow(tip, -u, style.arrow() * scale),
                    turned_text(text_at, h, written, 0.0),
                ];
                let measure = if *diameter {
                    Measure::Diameter { far: *center - u * *radius, on: tip }
                } else {
                    Measure::Radius { center: *center, on: tip }
                };
                let size = if *diameter { 2.0 * radius } else { *radius };
                vec![Drawn { measure, size, text: text.clone(), text_at, moved: true, parts, looks: Vec::new() }]
            }
            Self::Angle { vertex, from, to, radius_mm, text, style: DimStyle { cad: Some(cad), .. } } => {
                vec![cad_dims::angular(*vertex, *from, *to, *radius_mm * scale, text, *cad, scale)]
            }
            Self::Angle { vertex, from, to, radius_mm, text, style } => {
                vec![angular(*vertex, *from, *to, *radius_mm, text, *style, scale, letters)]
            }
        }
    }
}

fn round_text(radius: f64, diameter: bool, style: DimStyle) -> String {
    if let Some(cad) = style.cad {
        let s = cad.style.of_kind(if diameter { 3 } else { 4 });
        return if diameter { s.length(2.0 * radius, "Ø") } else { s.length(radius, "R") };
    }
    if diameter {
        format!("Ø{}", size_text(2.0 * radius, style.decimals))
    } else {
        format!("R{}", size_text(radius, style.decimals))
    }
}

/// A chain of dimensions with their line through `through`.
#[allow(clippy::too_many_arguments)]
fn linear(
    stations: &[DVec2],
    dir: DVec2,
    through: DVec2,
    times: f64,
    texts: &[String],
    style: DimStyle,
    scale: f64,
    letters: Letters,
) -> Vec<Drawn> {
    let up = dir.perp();
    let foot = |p: DVec2| p + up * (through - p).dot(up);
    let h = style.text_height * scale;
    let gap = style.gap() * scale;
    let n = stations.len().saturating_sub(1);
    let along = |p: DVec2| p.dot(dir);
    let sizes: Vec<f64> = stations.windows(2).map(|w| (w[1] - w[0]).dot(dir).abs()).collect();
    let written: Vec<String> = (0..n)
        .map(|i| label(texts.get(i).map_or("", |t| t), &size_text(sizes[i] * times, style.decimals)))
        .collect();
    let widths: Vec<f64> = written.iter().map(|t| line_width(t) * h * letters.stretch_of(t)).collect();
    let spans: Vec<(f64, f64)> =
        stations.windows(2).map(|w| (along(w[0]).min(along(w[1])), along(w[0]).max(along(w[1])))).collect();

    // Text that fits stands over its own span. Text that does not moves past the end of the
    // chain, or up a row where nothing else stands.
    let fits: Vec<bool> = (0..n).map(|i| widths[i] + 2.0 * gap <= sizes[i]).collect();
    let mut taken: Vec<(usize, f64, f64)> = Vec::new();
    let mut places = vec![(0.0, 0usize); n];
    for i in (0..n).filter(|&i| fits[i]) {
        let mid = 0.5 * (spans[i].0 + spans[i].1);
        places[i] = (mid, 0);
        taken.push((0, mid - 0.5 * widths[i], mid + 0.5 * widths[i]));
    }
    let past = (style.arrow() * scale).max(style.beyond() * scale) + gap;
    for i in (0..n).filter(|&i| !fits[i]) {
        let half = 0.5 * widths[i];
        if n > 1 && (i == 0 || i == n - 1) {
            let mid = if i == 0 { spans[i].0 - past - half } else { spans[i].1 + past + half };
            places[i] = (mid, 0);
            taken.push((0, mid - half, mid + half));
            continue;
        }
        let mid = 0.5 * (spans[i].0 + spans[i].1);
        let row = (1..)
            .find(|r| taken.iter().all(|t| t.0 != *r || mid + half + gap <= t.1 || mid - half - gap >= t.2))
            .unwrap_or(1);
        places[i] = (mid, row);
        taken.push((row, mid - half, mid + half));
    }

    (0..n)
        .map(|i| {
            let (a, b) = if along(stations[i]) <= along(stations[i + 1]) {
                (stations[i], stations[i + 1])
            } else {
                (stations[i + 1], stations[i])
            };
            let (p, q) = (foot(a), foot(b));
            let mut parts = Vec::new();
            for (s, f) in [(a, p), (b, q)] {
                // From just off the drawing to just past the dimension line.
                let reach = (f - s).length();
                if reach > gap {
                    let way = (f - s) / reach;
                    parts.push(Shape::Line(s + way * gap, f + way * (style.beyond() * scale)));
                }
            }
            let (mid, row) = places[i];
            let text_at = p + dir * (mid - along(p)) + up * (gap + 0.5 * h + (row as f64) * 1.5 * h);
            let size = style.arrow() * scale;
            // The line runs on under text that stands past the end of the chain.
            let (mut from, mut to) = (p, q);
            if row == 0 && mid + 0.5 * widths[i] < along(p) {
                from = p + dir * (mid - 0.5 * widths[i] - along(p));
            } else if row == 0 && mid - 0.5 * widths[i] > along(q) {
                to = q + dir * (mid + 0.5 * widths[i] - along(q));
            }
            match style.ends {
                Ends::Tick => {
                    let t = (dir + up) * (style.tick() * scale);
                    parts.push(Shape::Line(from, to));
                    parts.extend([Shape::Line(p - t, p + t), Shape::Line(q - t, q + t)]);
                }
                Ends::Arrow if sizes[i] >= 2.5 * size => {
                    parts.push(Shape::Line(from, to));
                    parts.extend([arrow(p, -dir, size), arrow(q, dir, size)]);
                }
                // No room between the arrows: they point in from outside.
                Ends::Arrow => {
                    let tail = dir * (2.0 * size);
                    let from = if along(from) < along(p - tail) { from } else { p - tail };
                    let to = if along(to) > along(q + tail) { to } else { q + tail };
                    parts.push(Shape::Line(from, to));
                    parts.extend([arrow(p, dir, size), arrow(q, -dir, size)]);
                }
            }
            parts.push(turned_text(text_at, style.text_height, written[i].clone(), dir.to_angle()));
            Drawn {
                measure: Measure::Linear { a, b, line: q, angle: dir.to_angle() },
                size: sizes[i] * times,
                text: texts.get(i).map(|t| t.trim().to_string()).unwrap_or_default(),
                text_at,
                moved: !fits[i],
                parts,
                looks: Vec::new(),
            }
        })
        .collect()
}

#[allow(clippy::too_many_arguments)]
fn angular(
    vertex: DVec2,
    from: DVec2,
    to: DVec2,
    radius_mm: f64,
    text: &str,
    style: DimStyle,
    scale: f64,
    letters: Letters,
) -> Drawn {
    let r = radius_mm * scale;
    let h = style.text_height * scale;
    let gap = style.gap() * scale;
    let start = (from - vertex).to_angle();
    let sweep = ((to - vertex).to_angle() - start).rem_euclid(TAU);
    let on = |t: f64| vertex + DVec2::from_angle(t) * r;
    let mut parts = Vec::new();
    for p in [from, to] {
        let len = p.distance(vertex);
        if len + gap < r {
            let u = (p - vertex) / len;
            parts.push(Shape::Line(p + u * gap, vertex + u * (r + style.beyond() * scale)));
        }
    }
    let size = style.arrow() * scale;
    let turn = size / r;
    // Arrows lie along the arc's chord, inside it or, when there is no room, outside.
    let inside = sweep >= 2.5 * turn;
    for (t, way) in [(start, -1.0), (start + sweep, 1.0)] {
        let way = if inside { way } else { -way };
        let back = on(t - way * turn);
        parts.push(arrow(on(t), (on(t) - back).normalize_or_zero(), size));
    }
    let extra = if inside { 0.0 } else { 2.0 * turn };
    parts.push(Shape::Arc { center: vertex, radius: r, start: start - extra, end: start + sweep + extra });
    let written = label(text, &format!("{}°", size_text(sweep.to_degrees(), style.decimals)));
    let mid = start + 0.5 * sweep;
    let width = line_width(&written) * h * letters.stretch_of(&written);
    // Far enough out to stand between the two sides, where that is not too far.
    let usual = r + gap + 0.5 * h;
    let out = if sweep >= PI { usual } else { usual.max((0.5 * width + gap) / (0.5 * sweep).tan()).min(3.0 * r + usual) };
    let radial = DVec2::from_angle(mid);
    let read = readable(radial.perp());
    // Along the arc on its outer side.
    let text_at = vertex + radial * out;
    parts.push(turned_text(text_at, style.text_height, written, read.to_angle()));
    Drawn {
        measure: Measure::Angle { vertex, a: from, b: to, arc: on(mid) },
        size: sweep,
        text: text.trim().to_string(),
        text_at,
        moved: out > usual + 1e-9 * r,
        parts,
        looks: Vec::new(),
    }
}

/// An arrow at `tip` with a line to its text, `out` paper millimetres away: the bend of the line,
/// its end and where the text starts, and the text's side.
pub(crate) fn leader_line(tip: DVec2, out: DVec2, height: f64, scale: f64) -> ([DVec2; 3], DVec2, Align) {
    let left = out.x < 0.0;
    let side = if left { -1.0 } else { 1.0 };
    let elbow = tip + out * scale;
    let end = elbow + DVec2::X * (side * height * scale);
    let text = end + DVec2::X * (side * 0.25 * height * scale);
    ([tip, elbow, end], text, if left { Align::Right } else { Align::Left })
}

pub(crate) fn leader_parts(tip: DVec2, out: DVec2, height: f64, text: &str, scale: f64) -> Vec<Shape> {
    let ([tip, elbow, end], at, align) = leader_line(tip, out, height, scale);
    let way = (tip - elbow).try_normalize().unwrap_or(DVec2::X);
    vec![
        Shape::Line(tip, elbow),
        Shape::Line(elbow, end),
        arrow(tip, way, height.min(3.5) * scale),
        Shape::Text { at, height, text: text.to_string(), angle: 0.0, align, valign: VAlign::Middle },
    ]
}

/// Which way sizes are measured.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Along {
    Horizontal,
    Vertical,
    /// Along the line from the first point to the last.
    Aligned,
}

/// Which side of the points the dimension line stands on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    /// Below, or to the left of vertical sizes.
    Auto,
    Below,
    Above,
    Left,
    Right,
}

/// Which sizes a run of points gives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sizes {
    /// Between neighbouring points.
    Chain,
    /// From the first to the last.
    Total,
    /// The chain, and the total outside it when there are three points or more.
    Both,
}

#[derive(Debug, Clone)]
pub struct LinearSpec {
    /// The points to measure between; none measures the whole drawing.
    pub points: Vec<DVec3>,
    pub along: Along,
    pub side: Side,
    pub sizes: Sizes,
    /// From the drawing's edge (or an aligned size's points) to the first dimension line, in
    /// paper millimetres; zero stands clear of the drawing and of dimensions already there.
    pub offset: f64,
    /// A point the first dimension line passes through instead.
    pub at: Option<DVec3>,
    pub texts: Vec<String>,
    pub style: DimStyle,
}

const FIRST_ROW: f64 = 10.0;

fn dimension_layer(d: &mut Drawing) -> usize {
    d.layer(Layer::new("DIMENSIONS", 4, Linetype::Continuous, 18))
}

fn one_spot() -> CoreError {
    bad("`aligned` measures from the first point to the last, and here they fall on one spot of the drawing")
}

fn foreshortened(what: &str, instead: &str) -> CoreError {
    bad(format!("{what} would come out foreshortened on this slanted view; {instead}"))
}

impl Drawing {
    /// A point of the model as the drawing's view sees it, with its height towards the viewer,
    /// or as it is when the drawing holds several views.
    fn seen(&self, p: DVec3) -> DVec3 {
        self.frame.map_or(p, |f| f.project(p))
    }

    pub(super) fn place(&self, p: DVec3) -> DVec2 {
        self.seen(p).truncate()
    }

    /// The view, when it does not look along an axis of the model as plans and elevations do.
    fn slanted(&self) -> Option<ViewFrame> {
        self.frame.filter(|f| !along_axis(f.eye))
    }

    /// Add linear dimensions.
    pub fn add_linear(&mut self, spec: &LinearSpec) -> Result<()> {
        spec.style.check()?;
        if !(0.0..=1e4).contains(&spec.offset) {
            return Err(bad(format!("offset_mm must be from 0 to 10000, got {}", spec.offset)));
        }
        if self.page.is_some() && spec.at.is_none() {
            return Err(bad("this drawing is already on a framed sheet, with no room outside it: dimension each view before it goes to `drawing_sheet`, or give `line_at`"));
        }
        let (lo, hi) = self
            .geometry_bounds()
            .or_else(|| spec.points.iter().map(|&p| self.place(p)).map(|p| (p, p)).reduce(|a, b| (a.0.min(b.0), a.1.max(b.1))))
            .ok_or_else(|| bad("the drawing is empty: there is nothing to measure"))?;
        let mut stations: Vec<DVec3> = spec.points.iter().map(|&p| self.seen(p)).collect();
        let dir = match spec.along {
            Along::Horizontal => DVec2::X,
            Along::Vertical => DVec2::Y,
            Along::Aligned => {
                let (Some(a), Some(b)) = (stations.first(), stations.last()) else {
                    return Err(bad("`aligned` measures along a line through points: wire at least two to `points`"));
                };
                let way = (*b - *a).truncate().try_normalize().ok_or_else(one_spot)?;
                readable(way)
            }
        };
        let up = dir.perp();
        let wanted = match (spec.side, spec.along) {
            (Side::Auto, Along::Horizontal) | (Side::Below, _) => DVec2::NEG_Y,
            (Side::Auto, Along::Vertical) | (Side::Left, _) => DVec2::NEG_X,
            (Side::Auto, Along::Aligned) => up,
            (Side::Above, _) => DVec2::Y,
            (Side::Right, _) => DVec2::X,
        };
        let lean = up.dot(wanted);
        if lean.abs() < 1e-6 {
            return Err(bad("`side` must be `below` or `above` for horizontal sizes, and `left` or `right` for vertical ones"));
        }
        let out = up * lean.signum();
        // Heights on an elevation are true whichever way it looks, and so are widths on a view
        // tilted straight down. Other sizes are only true between points equally far away.
        let skewed = self.slanted().is_some_and(|f| spec.along == Along::Aligned || !along_axis(f.lift(dir, 0.0)));
        if stations.is_empty() {
            let ends = self.extremes(dir, out)?;
            let square = &self.square_ends[usize::from(spec.along == Along::Vertical)];
            let near = 1e-5 * (hi - lo).length();
            let [from, to] = [0, 1].map(|i| {
                let place = ends[i].dot(dir);
                square.iter().filter(|s| s.is_at(place, near)).collect::<Vec<_>>()
            });
            if skewed && !from.iter().any(|a| to.iter().any(|b| a.level_with(b, near))) {
                return Err(foreshortened(
                    "the overall size",
                    "give `points` with `along: \"aligned\"` for true lengths, or dimension a plan, elevation or section",
                ));
            }
            stations = ends.into_iter().map(|p| p.extend(0.0)).collect();
        }
        if !stations.iter().all(|p| p.is_finite()) {
            return Err(CoreError::NonFiniteCoordinate { context: "dimension points" });
        }
        let along = |p: DVec3| p.truncate().dot(dir);
        stations.sort_by(|&a, &b| along(a).total_cmp(&along(b)));
        // Points above one another count once: the one nearest the dimension line.
        let near = 1e-7 * (hi - lo).length().max(1e-6);
        let mut kept: Vec<DVec3> = Vec::new();
        for p in stations {
            match kept.last_mut() {
                Some(last) if along(p - *last) <= near => {
                    if p.truncate().dot(out) > last.truncate().dot(out) {
                        *last = p;
                    }
                }
                _ => kept.push(p),
            }
        }
        if kept.len() < 2 {
            let way = match spec.along {
                Along::Horizontal => "horizontally",
                Along::Vertical => "vertically",
                Along::Aligned => "along their line",
            };
            return Err(bad(format!("dimensions need two points or more that are apart {way} on the drawing")));
        }
        // Points typed to a few decimals are not quite equally far away.
        let short = |w: &[DVec3]| along(w[1] - w[0]) < (1.0 - 1e-6) * along(w[1] - w[0]).hypot(w[1].z - w[0].z);
        let mut times = 1.0;
        if skewed && kept.windows(2).any(short) {
            if spec.along != Along::Aligned {
                return Err(foreshortened(
                    "these sizes",
                    "`along: \"aligned\"` gives the true length between points, or measure points equally far from the viewer",
                ));
            }
            let from = kept[0];
            let run = kept[kept.len() - 1] - from;
            times = run.length() / along(run);
            if times > 1e3 {
                return Err(one_spot());
            }
            // Beside the line, a point's place on the drawing is not its place along the line.
            if kept.iter().any(|&p| (p - from).cross(run.normalize()).length() > 1e-4 * run.length()) {
                return Err(bad("`aligned` on a slanted view needs points on one line in space; dimension the others by themselves"));
            }
            // Dimensions of parallel lines share a style in CAD, so rounding must not part them.
            times = (times * 1e9).round() / 1e9;
        }
        let kept: Vec<DVec2> = kept.into_iter().map(DVec3::truncate).collect();
        let total = vec![kept[0], kept[kept.len() - 1]];
        let rows = match spec.sizes {
            Sizes::Chain => vec![kept],
            Sizes::Total => vec![total],
            Sizes::Both if kept.len() == 2 => vec![kept],
            Sizes::Both => vec![kept, total],
        };
        let count: usize = rows.iter().map(|r| r.len() - 1).sum();
        if spec.texts.len() > count {
            return Err(bad(format!("{} texts for {count} dimension(s); give one per dimension at most", spec.texts.len())));
        }

        let step = 3.2 * spec.style.height_at(self.resolved_scale());
        let (line, mut stand) = match spec.at {
            Some(p) => (self.place(p), 0.0),
            None => {
                let line = if spec.along == Along::Aligned {
                    rows[0].iter().copied().max_by(|a, b| a.dot(out).total_cmp(&b.dot(out))).unwrap_or(lo)
                } else {
                    // The drawing's own corner on that side.
                    DVec2::new(if out.x > 0.0 { hi.x } else { lo.x }, if out.y > 0.0 { hi.y } else { lo.y })
                };
                (line, if spec.offset > 0.0 { spec.offset } else { self.next_row(line, out, step, &rows) })
            }
        };
        let layer = dimension_layer(self);
        let mut texts = spec.texts.iter().map(|t| t.trim().to_string());
        for stations in rows {
            let texts: Vec<String> = texts.by_ref().take(stations.len() - 1).collect();
            let shape = Dimension::Linear { stations, dir, line, out: out * stand, times, texts, style: spec.style };
            self.push(layer, Shape::Dimension(shape));
            stand += step;
        }
        Ok(())
    }

    /// Paper distance from `line` to the next free row of dimensions on that side.
    fn next_row(&self, line: DVec2, out: DVec2, step: f64, rows: &[Vec<DVec2>]) -> f64 {
        let dir = out.perp();
        let span = |s: &[DVec2]| {
            s.iter().map(|p| p.dot(dir)).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)))
        };
        let mine = rows.iter().map(|r| span(r)).reduce(|a, b| (a.0.min(b.0), a.1.max(b.1))).unwrap_or((0.0, 0.0));
        let near = 1e-6 * (1.0 + line.length());
        self.entities
            .iter()
            .filter_map(|e| match &e.shape {
                Shape::Dimension(Dimension::Linear { stations, line: l, out: o, .. })
                    if (*l - line).dot(out).abs() <= near && o.dot(out) > 0.0 && o.perp_dot(out).abs() < 1e-6 =>
                {
                    let theirs = span(stations);
                    // Runs beside each other may share a row.
                    (theirs.0 < mine.1 - near && theirs.1 > mine.0 + near).then(|| o.dot(out) + step)
                }
                _ => None,
            })
            .fold(FIRST_ROW, f64::max)
    }

    /// The points of the drawing furthest each way along `dir`, nearest the `out` side.
    fn extremes(&self, dir: DVec2, out: DVec2) -> Result<Vec<DVec2>> {
        let shapes = || {
            self.entities
                .iter()
                .filter(|e| self.layers[e.layer].linetype != Linetype::Center && !matches!(e.shape, Shape::Hatch(_)))
                .map(|e| &e.shape)
                .filter(|s| !s.on_paper())
        };
        let (lo, hi) = shapes()
            .filter_map(|s| s.bounds(1.0))
            .reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
            .ok_or_else(|| bad("the drawing has nothing to measure; wire `points`"))?;
        let near = 1e-6 * (hi - lo).length();
        let points: Vec<DVec2> = shapes().flat_map(|s| s.outlines(0.0)).flat_map(|o| o.0).collect();
        Ok([lo, hi]
            .into_iter()
            .map(|corner| {
                let want = corner.dot(dir);
                let across = points
                    .iter()
                    .filter(|p| (p.dot(dir) - want).abs() <= near)
                    .map(|p| p.dot(out))
                    .fold(f64::NEG_INFINITY, f64::max);
                let across = if across.is_finite() { across } else { (0.5 * (lo + hi)).dot(out) };
                dir * want + out * across
            })
            .collect())
    }

    /// The circles and arcs drawn, each once, with the arcs shown of it.
    fn rounds(&self) -> Vec<Round> {
        let mut found: Vec<Round> = Vec::new();
        let size = self.geometry_bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let near = 1e-6 * size;
        let mut add = |center: DVec2, radius: f64, start: f64, end: f64| {
            let i = found.iter().position(|r| r.center.distance(center) <= near && (r.radius - radius).abs() <= near);
            let i = i.unwrap_or_else(|| {
                found.push(Round { center, radius, arcs: Vec::new() });
                found.len() - 1
            });
            found[i].arcs.push((start.min(end), start.max(end)));
        };
        for e in self.entities.iter().filter(|e| self.layers[e.layer].linetype == Linetype::Continuous) {
            match &e.shape {
                Shape::Circle { center, radius } => add(*center, *radius, 0.0, TAU),
                Shape::Arc { center, radius, start, end } => add(*center, *radius, *start, *end),
                Shape::Path(p) => {
                    for (a, b, bulge) in p.segments().filter(|(a, b, k)| *k != 0.0 && a != b) {
                        let (center, radius, start, sweep) = bulge_arc(a, b, bulge);
                        add(center, radius, start, start + sweep);
                    }
                }
                _ => {}
            }
        }
        found
    }

    /// Add the radius or diameter of circles and arcs: of those nearest `points`, or of every
    /// size on the drawing once, with how often it comes.
    pub fn add_round(&mut self, spec: &RoundSpec) -> Result<()> {
        spec.style.check()?;
        for &o in &spec.offsets {
            if !(0.0..=1e4).contains(&o) {
                return Err(bad(format!("offset_mm must be from 0 to 10000, got {o}")));
            }
        }
        if !spec.angles_deg.iter().all(|a| a.is_finite()) {
            return Err(bad("angle_deg must be a number"));
        }
        let rounds = self.rounds();
        if rounds.is_empty() {
            return Err(bad("the drawing has no circles or arcs: round parts show as circles only when seen along their axis, and only `brep_*` solids give true ones (a mesh gives straight pieces)"));
        }
        let (lo, hi) = self.geometry_bounds().unwrap_or_default();
        let near = 1e-6 * (hi - lo).length();
        // Which circles to dimension, and how many are alike.
        let mut chosen: Vec<(usize, usize)> = Vec::new();
        if spec.points.is_empty() {
            let mut order: Vec<usize> = (0..rounds.len()).collect();
            order.sort_by(|&a, &b| rounds[a].radius.total_cmp(&rounds[b].radius).then(a.cmp(&b)));
            for i in order {
                let same = chosen.last_mut().filter(|c| {
                    (rounds[c.0].radius - rounds[i].radius).abs() <= near && rounds[c.0].whole() == rounds[i].whole()
                });
                match same {
                    Some(c) => {
                        c.1 += 1;
                        // The one furthest to the upper right has the most room.
                        let far = |r: &Round| r.center.x + r.center.y;
                        if far(&rounds[i]) > far(&rounds[c.0]) + near {
                            c.0 = i;
                        }
                    }
                    None => chosen.push((i, 1)),
                }
            }
        } else {
            for &p in &spec.points {
                let p = self.place(p);
                let off = |r: &Round| (r.center.distance(p) - r.radius).abs().min(r.center.distance(p));
                let best = (0..rounds.len()).min_by(|&a, &b| off(&rounds[a]).total_cmp(&off(&rounds[b]))).unwrap_or(0);
                if !chosen.iter().any(|c| c.0 == best) {
                    chosen.push((best, 1));
                }
            }
        }
        if spec.texts.len() > chosen.len() {
            return Err(bad(format!("{} texts for {} circle(s) and arc(s)", spec.texts.len(), chosen.len())));
        }
        let layer = dimension_layer(self);
        let mut centers: Vec<DVec2> = Vec::new();
        for (k, &(i, count)) in chosen.iter().enumerate() {
            let r = &rounds[i];
            // Circles round one centre get their text in different directions.
            let before = centers.iter().filter(|c| c.distance(r.center) <= near).count();
            centers.push(r.center);
            let given = spec.angles_deg.get(k).or(spec.angles_deg.last());
            let fan = [0.0, 25.0, -25.0, 90.0, -90.0, 115.0, -115.0, 180.0][before % 8];
            let toward = match given {
                Some(a) if spec.angles_deg.len() > 1 => *a,
                a => a.copied().unwrap_or(45.0) + fan,
            };
            let toward = r.nearest_shown(toward.to_radians());
            let u = DVec2::from_angle(toward);
            let ring = rounds.iter().filter(|o| o.center.distance(r.center) <= near).map(|o| o.radius).fold(0.0, f64::max);
            let exit = [(u.x, lo.x, hi.x, r.center.x), (u.y, lo.y, hi.y, r.center.y)]
                .into_iter()
                .filter(|(way, ..)| way.abs() > 1e-9)
                .map(|(way, lo, hi, c)| (if way > 0.0 { hi - c } else { lo - c }) / way)
                .fold(f64::INFINITY, f64::min)
                .max(r.radius);
            let offset = spec.offsets.get(k).or(spec.offsets.last()).copied().unwrap_or(0.0);
            let (clear, out) = if offset > 0.0 { ([r.radius; 2], offset) } else { ([exit, ring], 6.0) };
            let diameter = match spec.kind {
                RoundKind::Auto => r.whole(),
                RoundKind::Diameter => true,
                RoundKind::Radius => false,
            };
            let text = match spec.texts.get(k).map(|t| t.trim()) {
                Some(t) if !t.is_empty() => t.to_string(),
                _ if count > 1 => format!("{count}x <>"),
                _ => String::new(),
            };
            let dim = Dimension::Round {
                center: r.center,
                radius: r.radius,
                diameter,
                toward,
                clear,
                out,
                text,
                style: DimStyle { ends: Ends::Arrow, ..spec.style },
            };
            self.push(layer, Shape::Dimension(dim));
        }
        Ok(())
    }

    /// Add the angle at `vertex`, counterclockwise from `from` to `to` as the drawing shows it.
    pub fn add_angle(&mut self, [vertex, from, to]: [DVec3; 3], radius_mm: f64, text: &str, style: DimStyle) -> Result<()> {
        style.check()?;
        if !(1.0..=1e4).contains(&radius_mm) {
            return Err(bad(format!("radius_mm must be from 1 to 10000, got {radius_mm}")));
        }
        let real = (from - vertex).angle_between(to - vertex);
        let [vertex, from, to] = [vertex, from, to].map(|p| self.place(p));
        let near = 1e-9 * (1.0 + vertex.length());
        if from.distance(vertex) <= near || to.distance(vertex) <= near {
            return Err(bad("an angle needs `from` and `to` away from `vertex` on the drawing"));
        }
        let sweep = (from - vertex).angle_to(to - vertex).rem_euclid(TAU);
        if !(1e-6..TAU - 1e-6).contains(&sweep) {
            return Err(bad("`from` and `to` lie in one direction from `vertex` on the drawing: there is no angle between them"));
        }
        if self.slanted().is_some() && (sweep.min(TAU - sweep) - real).abs() > 1e-6 {
            return Err(foreshortened("this angle", "dimension it on a view square to it"));
        }
        let layer = dimension_layer(self);
        let style = DimStyle { ends: Ends::Arrow, ..style };
        let shape = Dimension::Angle { vertex, from, to, radius_mm, text: text.trim().to_string(), style };
        self.push(layer, Shape::Dimension(shape));
        Ok(())
    }

    /// Write `text` at a point of the model: at the end of an arrow to it `out` paper
    /// millimetres away, or centred on it.
    pub fn add_note(&mut self, at: DVec3, text: &str, out: Option<DVec2>, height: f64) -> Result<()> {
        check_text_height(height)?;
        let at = self.place(at);
        let text = text.trim().to_string();
        if text.is_empty() {
            return Ok(());
        }
        if !at.is_finite() || out.is_some_and(|o| !o.is_finite() || o.length() < 1.0 || o.length() > 1e4) {
            return Err(bad("a note's arrow must be from 1 to 10000 mm long on paper"));
        }
        let layer = self.layer(Layer::new("NOTES", 7, Linetype::Continuous, 18));
        self.push(layer, match out {
            Some(out) => Shape::Leader { tip: at, out, height, text },
            None => Shape::Text { at, height, text, angle: 0.0, align: Align::Center, valign: VAlign::Middle },
        });
        Ok(())
    }

    /// Write `text` level with a point of the model: beginning there, ending there or centred on it.
    pub fn add_label(&mut self, at: DVec3, text: &str, height: f64, align: Align) -> Result<()> {
        self.add_note(at, text, None, height)?;
        if let Some(Entity { shape: Shape::Text { align: how, .. }, .. }) = self.entities.last_mut().filter(|_| !text.trim().is_empty()) {
            *how = align;
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RoundKind {
    /// Diameters of whole circles, radii of arcs.
    Auto,
    Diameter,
    Radius,
}

#[derive(Debug, Clone)]
pub struct RoundSpec {
    pub points: Vec<DVec3>,
    pub kind: RoundKind,
    pub angles_deg: Vec<f64>,
    pub offsets: Vec<f64>,
    pub texts: Vec<String>,
    pub style: DimStyle,
}

struct Round {
    center: DVec2,
    radius: f64,
    arcs: Vec<(f64, f64)>,
}

impl Round {
    /// Whether the arcs shown make the whole circle, but for gaps too small to see.
    fn whole(&self) -> bool {
        let turns = self.arcs.iter().flat_map(|&(a, b)| {
            let from = a.rem_euclid(TAU);
            [(from, from + b - a), (from - TAU, from - TAU + b - a)]
        });
        let mut turns: Vec<(f64, f64)> = turns.collect();
        turns.sort_by(|p, q| p.0.total_cmp(&q.0));
        let (reached, gaps) =
            turns.iter().fold((0.0, 0.0), |(at, gaps): (f64, f64), t| (t.1.max(at), gaps + (t.0.min(TAU) - at).max(0.0)));
        gaps + (TAU - reached).max(0.0) <= 0.01 * TAU
    }

    /// `angle`, or the middle of the longest arc when nothing is drawn there.
    fn nearest_shown(&self, angle: f64) -> f64 {
        let on = |&(a, b): &(f64, f64)| (angle - a).rem_euclid(TAU) <= b - a + 1e-9;
        if self.whole() || self.arcs.iter().any(on) {
            return angle;
        }
        let longest = self.arcs.iter().copied().max_by(|p, q| (p.1 - p.0).total_cmp(&(q.1 - q.0)));
        longest.map_or(FRAC_PI_2, |(a, b)| 0.5 * (a + b))
    }
}
