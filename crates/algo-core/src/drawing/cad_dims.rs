//! Dimensions laid out by a style of an office, as CAD programs do it: every distance is one of
//! the style's variables.

use std::f64::consts::TAU;
use std::sync::Arc;

use glam::DVec2;

use super::annotate::{Drawn, Measure, arrow, label, readable};
use super::cad_style::{CadStyle, InUse};
use super::text::{line_width, text_size};
use super::{Align, Block, Ink, Insert, Path, Pen, Shape, VAlign};

/// Heads of dimension lines that the line runs through, past the end by `DIMDLE`. Before all others it
/// stops: their blocks bring the rest of it.
const THROUGH: [&str; 6] = ["_ARCHTICK", "_OBLIQUE", "_NONE", "_INTEGRAL", "_SMALL", "_DOTSMALL"];

/// How an end of a dimension line is marked.
enum Head<'a> {
    Arrow,
    /// A slanted stroke this far each way.
    Stroke(f64),
    Block(&'a Arc<Block>),
    Nothing,
}

impl Head<'_> {
    fn lets_through(&self) -> bool {
        match self {
            Self::Arrow => false,
            Self::Stroke(_) | Self::Nothing => true,
            Self::Block(b) => THROUGH.contains(&b.name.to_uppercase().as_str()),
        }
    }
}

/// A style at the scale of a drawing.
pub(super) struct Office<'a> {
    pub style: &'a CadStyle,
    /// Model millimetres for one of its units.
    pub scale: f64,
    /// Those of a paper millimetre, which texts are sized by.
    plot: f64,
}

impl<'a> Office<'a> {
    pub fn of(cad: InUse, kind: u8, plot: f64) -> Self {
        Self { style: cad.style.of_kind(kind), scale: cad.scale.unwrap_or(plot), plot }
    }

    /// A distance in the model.
    fn far(&self, code: u16) -> f64 {
        self.style.real(code) * self.scale
    }

    fn arrow(&self) -> f64 {
        self.far(41).max(0.0)
    }

    /// Capital height in the model. A height of the text style itself holds at any scale.
    fn text_height(&self) -> f64 {
        let own = self.style.text.as_ref().map_or(0.0, |t| t.height);
        if own > 0.0 { own } else { self.far(140) }
    }

    fn head(&self, second: bool) -> Head<'a> {
        let stroke = self.far(142);
        if stroke > 0.0 {
            return Head::Stroke(stroke);
        }
        if self.arrow() == 0.0 {
            return Head::Nothing;
        }
        let code = match (self.style.is_on(173), second) {
            (false, _) => 342,
            (true, false) => 343,
            (true, true) => 344,
        };
        self.style.heads.get(&code).map_or(Head::Arrow, Head::Block)
    }

    /// The colour and line weight two variables give: 0 and -2 for those of the dimension, 256 and -1
    /// for those of its layer.
    fn look(&self, color: u16, weight: Option<u16>) -> (Ink, Pen) {
        let ink = match self.style.whole(color) {
            0 => Ink::ByBlock,
            c @ 1..=255 => Ink::Index(c as u8),
            _ => Ink::ByLayer,
        };
        let pen = match weight.map(|w| self.style.whole(w)) {
            Some(-2) => Pen { weight_by_block: true, ..Pen::default() },
            Some(-3) => Pen { lineweight: Some(25), usual_weight: true, ..Pen::default() },
            Some(w) => Pen { lineweight: u16::try_from(w).ok().filter(|w| *w <= 211), ..Pen::default() },
            None => Pen::default(),
        };
        (ink, pen)
    }

    /// An arrow with its tip at `tip`, pointing along `way`.
    fn mark(&self, head: &Head, tip: DVec2, way: DVec2, up: DVec2) -> Option<Shape> {
        let size = self.arrow();
        match head {
            Head::Arrow => Some(arrow(tip, way, size)),
            Head::Stroke(t) => {
                let t = (up - up.perp()) * *t;
                Some(Shape::Line(tip - t, tip + t))
            }
            Head::Block(b) => {
                let angle = way.to_angle().rem_euclid(TAU);
                Some(Shape::Insert(Insert { scale: DVec2::splat(size), angle, ..Insert::new(Arc::clone(b), tip) }))
            }
            Head::Nothing => None,
        }
    }
}

/// What a dimension is drawn with, each part with its look.
#[derive(Default)]
struct Parts {
    shapes: Vec<Shape>,
    looks: Vec<(Ink, Pen)>,
}

impl Parts {
    fn add(&mut self, look: (Ink, Pen), shape: Shape) {
        self.shapes.push(shape);
        self.looks.push(look);
    }
}

/// Where the text of a dimension goes.
#[derive(Clone, Copy, PartialEq)]
enum Place {
    /// Between the two extension lines.
    Between,
    /// Past the first or the second of them.
    Before,
    After,
    /// Over the line, this many rows up.
    Over(usize),
}

/// A chain of dimensions with their line through `through`. `times` is how much longer the sizes are
/// than they are drawn.
pub(super) fn linear(stations: &[DVec2], dir: DVec2, through: DVec2, times: f64, texts: &[String], cad: InUse, plot: f64) -> Vec<Drawn> {
    let o = Office::of(cad, 0, plot);
    let s = o.style;
    let up = dir.perp();
    let along = |p: DVec2| p.dot(dir);
    let foot = |p: DVec2| p + up * (through - p).dot(up);
    let (h, size) = (o.text_height(), o.arrow());
    let gap = o.far(147).abs();
    let n = stations.len().saturating_sub(1);
    let heads = [o.head(false), o.head(true)];
    let runs_through = [heads[0].lets_through(), heads[1].lets_through()];

    let spans: Vec<(f64, f64)> = stations.windows(2).map(|w| (along(w[0]).min(along(w[1])), along(w[0]).max(along(w[1])))).collect();
    let written: Vec<String> =
        (0..n).map(|i| label(texts.get(i).map_or("", |t| t), &s.length((spans[i].1 - spans[i].0) * times, ""))).collect();
    let widths: Vec<f64> = written.iter().map(|t| line_width(t) * h * s.letters.stretch_of(t)).collect();
    let tall: Vec<f64> = written.iter().map(|t| text_size(t).y * h).collect();

    // What stays between the extension lines where there isn't room for everything.
    let level = |inside: bool| s.is_on(if inside { 73 } else { 74 }) && dir.y.abs() > 1e-9;
    let on_line = |inside: bool| s.whole(77) == 0 || level(inside);
    // Half of what a text takes of the line, its gap included.
    let half = |i: usize, inside: bool| {
        let (a, b) = (0.5 * widths[i] + gap, 0.5 * tall[i] + gap);
        if level(inside) { (a / dir.x.abs().max(1e-12)).min(b / dir.y.abs()) } else { a }
    };
    let fit = |i: usize| -> (bool, bool) {
        let span = spans[i].1 - spans[i].0;
        let (text, arrows) = (2.0 * half(i, true) <= span, 2.0 * size <= span);
        match s.whole(289) {
            _ if 2.0 * (half(i, true) + size) <= span => (true, true),
            _ if s.is_on(174) => (true, false),
            0 => (false, false),
            1 => (text, false),
            2 => (false, arrows),
            _ if text => (true, false),
            _ => (false, arrows),
        }
    };
    let fits: Vec<(bool, bool)> = (0..n).map(fit).collect();
    // How far the line goes on past an end.
    let tail = |i: usize, end: usize| match (fits[i].1, runs_through[end]) {
        (true, true) => o.far(46),
        (true, false) => 0.0,
        (false, true) => size,
        (false, false) => 2.0 * size,
    };
    // Texts without room between go past the end of the chain, or over the line where nothing stands.
    let mut places = vec![Place::Between; n];
    let mut taken: Vec<(usize, f64, f64)> = Vec::new();
    let middle = |i: usize| 0.5 * (spans[i].0 + spans[i].1);
    for i in (0..n).filter(|&i| !fits[i].0) {
        let beside = s.whole(279) == 0;
        places[i] = match i {
            _ if beside && i == n - 1 => Place::After,
            0 if beside => Place::Before,
            _ => {
                let (a, b) = (middle(i) - half(i, false), middle(i) + half(i, false));
                let row = (1..).find(|r| taken.iter().all(|t| t.0 != *r || b <= t.1 || a >= t.2)).unwrap_or(1);
                taken.push((row, a, b));
                Place::Over(row)
            }
        };
    }

    let (line_look, extension_look, text_look) = (o.look(176, Some(371)), o.look(177, Some(372)), o.look(178, None));
    (0..n)
        .map(|i| {
            let (a, b) = if along(stations[i]) <= along(stations[i + 1]) { (stations[i], stations[i + 1]) } else { (stations[i + 1], stations[i]) };
            let (p, q) = (foot(a), foot(b));
            let mut parts = Parts::default();
            for (from, to, off) in [(a, p, 75), (b, q, 76)] {
                let reach = from.distance(to);
                // Some are only as long as `DIMFXL` says.
                let start = if s.is_on(290) { (reach - o.far(49)).max(o.far(42)) } else { o.far(42) };
                if reach > start && !s.is_on(off) {
                    let way = (to - from) / reach;
                    parts.add(extension_look, Shape::Line(from + way * start, to + way * o.far(44)));
                }
            }

            let (inside, arrows_in) = fits[i];
            let place = places[i];
            let (left, right) = (along(p), along(q));
            let room = half(i, inside);
            let mid = match place {
                Place::Between => match s.whole(280) {
                    1 | 3 => left + size + room,
                    2 | 4 => right - size - room,
                    _ => middle(i),
                },
                Place::Before => left - tail(i, 0) - room,
                Place::After => right + tail(i, 1) + room,
                Place::Over(_) => middle(i),
            };
            let turned = !level(inside);
            let away = if (through - a).dot(up) < 0.0 { -1.0 } else { 1.0 };
            let beside = gap + 0.5 * tall[i];
            let raised = match (place, s.whole(77)) {
                (Place::Over(row), _) => beside + row as f64 * 1.5 * tall[i],
                _ if on_line(inside) => o.far(145) * s.real(140),
                (_, 2) => away * beside,
                (_, 4) => -beside,
                _ => beside,
            };
            let text_at = p + dir * (mid - left) + up * raised;
            // The line stops for a text that stands on it.
            let cut = (on_line(inside) && !matches!(place, Place::Over(_)) && raised.abs() < 0.5 * tall[i] + gap).then_some((mid - room, mid + room));

            let mut line: Vec<(f64, f64)> = Vec::new();
            let shown = arrows_in || !(s.is_on(174) && s.is_on(175));
            // Between the ends, and past each of them.
            let ends = if arrows_in { runs_through.map(|t| if t { 0.0 } else { size }) } else { [0.0; 2] };
            let halfway = middle(i);
            if arrows_in || s.is_on(172) {
                line.push((left + ends[0], if s.is_on(281) { left + ends[0] } else { halfway }));
                line.push((if s.is_on(282) { right - ends[1] } else { halfway }, right - ends[1]));
            }
            let start = |end: usize| if arrows_in || runs_through[end] { 0.0 } else { size };
            let far = |t: f64| if on_line(false) { t } else { t + 2.0 * room - gap };
            let before = if place == Place::Before { far(tail(i, 0)) } else { tail(i, 0) };
            let after = if place == Place::After { far(tail(i, 1)) } else { tail(i, 1) };
            if shown && !s.is_on(281) {
                line.push((left - before, left - start(0)));
            }
            if shown && !s.is_on(282) {
                line.push((right + start(1), right + after));
            }
            for (from, to) in joined(line, cut) {
                parts.add(line_look, Shape::Line(p + dir * (from - left), p + dir * (to - left)));
            }
            if shown {
                let out = if arrows_in { 1.0 } else { -1.0 };
                for (head, tip, way, off) in [(&heads[0], p, -dir * out, 281), (&heads[1], q, dir * out, 282)] {
                    parts.add_some(line_look, o.mark(head, tip, way, up).filter(|_| !s.is_on(off)));
                }
            }
            let angle = if turned { dir.to_angle() } else { 0.0 };
            if s.real(147) < 0.0 {
                // A frame round the text.
                let half = DVec2::new(0.5 * widths[i], 0.5 * tall[i]) + gap;
                let turn = DVec2::from_angle(angle);
                let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
                let vertices = corners.map(|(x, y)| (text_at + turn.rotate(half * DVec2::new(x, y)), 0.0)).to_vec();
                parts.add(line_look, Shape::Path(Path { vertices, closed: true }));
            }
            let (align, valign) = (Align::Center, VAlign::Middle);
            parts.add(text_look, Shape::Text { at: text_at, height: h / o.plot, text: written[i].clone(), angle, align, valign });
            Drawn {
                measure: Measure::Linear { a, b, line: q, angle: dir.to_angle() },
                size: (spans[i].1 - spans[i].0) * times,
                text: texts.get(i).map(|t| t.trim().to_string()).unwrap_or_default(),
                text_at,
                moved: matches!(place, Place::Before | Place::Over(_)),
                parts: parts.shapes,
                looks: parts.looks,
            }
        })
        .collect()
}

impl Parts {
    fn add_some(&mut self, look: (Ink, Pen), shape: Option<Shape>) {
        shape.into_iter().for_each(|s| self.add(look, s));
    }
}

/// Pieces of one line, those that touch made one, without what `cut` takes out.
fn joined(mut pieces: Vec<(f64, f64)>, cut: Option<(f64, f64)>) -> Vec<(f64, f64)> {
    pieces.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<(f64, f64)> = Vec::new();
    for (a, b) in pieces.into_iter().filter(|p| p.1 - p.0 > 1e-9) {
        match out.last_mut() {
            Some(last) if a - last.1 <= 1e-9 => last.1 = last.1.max(b),
            _ => out.push((a, b)),
        }
    }
    let Some((from, to)) = cut else { return out };
    out.into_iter().flat_map(|(a, b)| [(a, b.min(from)), (a.max(to), b)]).filter(|p| p.1 - p.0 > 1e-9).collect()
}

/// The radius or diameter of a circle, its line going out from the edge along `u` to `reach` from the
/// centre, and its text there.
#[allow(clippy::too_many_arguments)]
pub(super) fn round(center: DVec2, radius: f64, diameter: bool, u: DVec2, reach: f64, text: &str, cad: InUse, plot: f64) -> Drawn {
    let o = Office::of(cad, if diameter { 3 } else { 4 }, plot);
    let s = o.style;
    let size = if diameter { 2.0 * radius } else { radius };
    let written = label(text, &s.length(size, if diameter { "Ø" } else { "R" }));
    let (h, gap) = (o.text_height(), o.far(147).abs());
    let room = 0.5 * line_width(&written) * h * s.letters.stretch_of(&written) + gap;
    let beside = gap + 0.5 * text_size(&written).y * h;
    let tip = center + u * radius;
    let head = o.head(false);
    let start = if head.lets_through() { tip } else { tip + u * o.arrow() };
    let elbow = center + u * reach.max(radius + 2.0 * o.arrow());
    let mut parts = Parts::default();
    let (line_look, text_look) = (o.look(176, Some(371)), o.look(178, None));
    // Inside the circle too, from the centre or right across, if the style wants its line there.
    if s.is_on(172) {
        let far = center - u * radius;
        let other = o.head(true);
        let from = match diameter {
            false => center,
            true if other.lets_through() => far,
            true => far + u * o.arrow().min(radius),
        };
        parts.add(line_look, Shape::Line(from, tip));
        if diameter {
            parts.add_some(line_look, o.mark(&other, far, -u, u.perp()));
        }
    }
    // Along the line, or level after a bend.
    let level = s.is_on(74);
    let over = s.whole(77) != 0;
    let way = if level { DVec2::X * if u.x < -1e-9 { -1.0 } else { 1.0 } } else { u };
    let read = readable(way);
    let from = if level { elbow + way * o.arrow() } else { elbow };
    let end = if over { from + way * (2.0 * room - gap) } else { from };
    let text_at = from + way * room + read.perp() * if over { beside } else { 0.0 };
    if level {
        parts.add(line_look, Shape::Line(start, elbow));
        parts.add(line_look, Shape::Line(elbow, end));
    } else {
        parts.add(line_look, Shape::Line(start, end));
    }
    parts.add_some(line_look, o.mark(&head, tip, -u, u.perp()));
    let (align, valign) = (Align::Center, VAlign::Middle);
    parts.add(text_look, Shape::Text { at: text_at, height: h / o.plot, text: written, angle: read.to_angle(), align, valign });
    let measure = if diameter { Measure::Diameter { far: center - u * radius, on: tip } } else { Measure::Radius { center, on: tip } };
    Drawn { measure, size, text: text.trim().to_string(), text_at, moved: true, parts: parts.shapes, looks: parts.looks }
}

/// The angle at `vertex` from `a` counterclockwise to `b`, its arc `r` from the corner.
pub(super) fn angular(vertex: DVec2, a: DVec2, b: DVec2, r: f64, text: &str, cad: InUse, plot: f64) -> Drawn {
    let o = Office::of(cad, 2, plot);
    let s = o.style;
    let start = (a - vertex).to_angle();
    let sweep = ((b - vertex).to_angle() - start).rem_euclid(TAU);
    let written = label(text, &s.angle(sweep.to_degrees()));
    let (h, gap, size) = (o.text_height(), o.far(147).abs(), o.arrow());
    let room = 0.5 * line_width(&written) * h * s.letters.stretch_of(&written) + gap;
    let on = |t: f64| vertex + DVec2::from_angle(t) * r;
    let (line_look, extension_look, text_look) = (o.look(176, Some(371)), o.look(177, Some(372)), o.look(178, None));
    let mut parts = Parts::default();
    for (p, off) in [(a, 75), (b, 76)] {
        let far = p.distance(vertex);
        if far + o.far(42) < r && !s.is_on(off) {
            let u = (p - vertex) / far;
            parts.add(extension_look, Shape::Line(p + u * o.far(42), vertex + u * (r + o.far(44))));
        }
    }
    let mid = start + 0.5 * sweep;
    let radial = DVec2::from_angle(mid);
    // Level text stands on the arc, wherever others do.
    let level = s.is_on(73);
    let over = s.whole(77) != 0 && !level;
    let read = if level { DVec2::X } else { readable(radial.perp()) };
    // What it takes of the arc.
    let room = if level { (room / radial.y.abs().max(1e-12)).min((gap + 0.5 * h) / radial.x.abs().max(1e-12)) } else { room };
    let turn = size / r;
    let inside = sweep * r >= 2.0 * size + if over { 0.0 } else { 2.0 * room };
    let heads = [o.head(false), o.head(true)];
    let mut arc = [start, start + sweep];
    for (k, (t, way)) in [(start, -1.0), (start + sweep, 1.0)].into_iter().enumerate() {
        let through = heads[k].lets_through();
        // A straight arrow lies along the chord it takes of the arc.
        let way = if inside { way } else { -way };
        let chord = (on(t) - on(t - way * turn)).normalize_or_zero();
        if inside && !through {
            arc[k] -= way * turn;
        }
        parts.add_some(line_look, o.mark(&heads[k], on(t), if through { DVec2::from_angle(t).perp() * way } else { chord }, DVec2::from_angle(t)));
        if !inside {
            let far = t - way * turn * if through { 1.0 } else { 2.0 };
            let near = if through { t } else { t - way * turn };
            let (from, to) = (far.min(near), far.max(near));
            parts.add(line_look, Shape::Arc { center: vertex, radius: r, start: from, end: to });
        }
    }
    // Far enough out to stand between the sides, when it doesn't fit on the arc.
    let free = over || !inside;
    let out = if free { r + gap + 0.5 * h } else { r };
    if inside || s.is_on(172) {
        let cut = (!free).then_some((mid - room / r, mid + room / r));
        for (from, to) in joined(vec![(arc[0], arc[1])], cut) {
            parts.add(line_look, Shape::Arc { center: vertex, radius: r, start: from, end: to });
        }
    }
    let text_at = vertex + radial * out;
    let (align, valign) = (Align::Center, VAlign::Middle);
    parts.add(text_look, Shape::Text { at: text_at, height: h / o.plot, text: written, angle: read.to_angle(), align, valign });
    let measure = Measure::Angle { vertex, a, b, arc: on(mid) };
    Drawn { measure, size: sweep, text: text.trim().to_string(), text_at, moved: false, parts: parts.shapes, looks: parts.looks }
}
