//! Notes at the end of bent leaders: several lines of text, one leader or more to each, and
//! notes lined up in a column so that no two leaders cross.

use std::f64::consts::FRAC_PI_2;

use glam::{DAffine2, DVec2, DVec3};

use super::annotate::{SMALLEST, arrow};
use super::text::{LINE_PITCH, line_width, text_size, wrap};
use super::{Align, Drawing, Entity, Fill, Ink, Layer, Letters, Linetype, Path, Shape, StyledText, VAlign, bad, check_text_height};
use crate::error::Result;

/// What a leader has at its tip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeaderEnd {
    Arrow,
    /// A filled dot, for a leader that ends on a surface rather than at an edge.
    Dot,
    Plain,
}

/// Where the leaders of a note end.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeaderMeets {
    /// Before the first line of the text, level with its middle.
    FirstLine,
    /// In a line under the text, which stands on it.
    Underline,
    /// In a line between the first line of the text and the rest, which are centred on it.
    Between,
}

/// A text with leaders to the points it is about. A leader runs from its tip to its bend, then
/// level to the text. Without a text there are just the leaders.
#[derive(Debug, Clone, PartialEq)]
pub struct Note {
    pub tips: Vec<DVec2>,
    /// A point each leader passes on its way, one per tip; none for leaders that only bend once.
    pub via: Vec<DVec2>,
    /// The leaders end, and the text begins, `out` paper millimetres from this point.
    pub from: DVec2,
    pub out: DVec2,
    /// The text runs to the left from there, instead of to the right.
    pub leftward: bool,
    /// Its lines start below each other also when it runs to the left, where they would end so.
    pub flush_left: bool,
    /// The angle from level, in radians, at which a leader leaves its tip until it is level with
    /// the text: a quarter turn is straight up or down; zero runs straight to just before the text.
    pub lean: f64,
    /// The least level part before the text, in paper millimetres.
    pub landing: f64,
    pub end: LeaderEnd,
    /// Length of an arrow in paper millimetres; a dot is half that across.
    pub arrow: f64,
    pub meets: LeaderMeets,
    /// Between a leader and the text in paper millimetres, where it is not to go by the text's height.
    pub gap: Option<f64>,
    /// Colour of the leaders, where that is not the text's.
    pub ink: Ink,
    /// Thickness of their lines in hundredths of a millimetre, where it is not the layer's.
    pub lineweight: Option<u16>,
    /// Capital height in paper millimetres.
    pub height: f64,
    pub text: String,
    /// Leaders and text as a file has them, in place of those the fields above would give.
    pub given: Option<Box<Given>>,
}

/// The leaders and the text of a note that came with a file.
#[derive(Debug, Clone, PartialEq)]
pub struct Given {
    /// The corners of each leader, from its tip.
    pub leaders: Vec<Vec<DVec2>>,
    pub text: Option<StyledText>,
}

impl Note {
    /// Leaders and a text as a file has them, sized with the drawing: the text's own size is its own,
    /// and an arrow is `arrow` long.
    pub(crate) fn as_given(leaders: Vec<Vec<DVec2>>, text: Option<StyledText>, end: LeaderEnd, arrow: f64) -> Self {
        let from = leaders.first().and_then(|l| l.last().copied()).unwrap_or_default();
        Self {
            tips: leaders.iter().filter_map(|l| l.first().copied()).collect(),
            via: Vec::new(),
            from,
            out: DVec2::ZERO,
            leftward: leaders.first().is_some_and(|l| l.len() > 1 && l[l.len() - 1].x < l[l.len() - 2].x),
            flush_left: false,
            lean: 0.0,
            landing: 0.0,
            end,
            arrow,
            meets: LeaderMeets::FirstLine,
            gap: None,
            ink: Ink::ByLayer,
            lineweight: None,
            height: text.as_ref().map_or(arrow, |t| t.height),
            text: text.as_ref().map(StyledText::words).unwrap_or_default(),
            given: Some(Box::new(Given { leaders, text })),
        }
    }
}

impl Given {
    fn transformed(&self, m: &DAffine2) -> Self {
        let on = |l: &Vec<DVec2>| l.iter().map(|p| m.transform_point2(*p)).collect();
        Self { leaders: self.leaders.iter().map(on).collect(), text: self.text.as_ref().map(|t| t.transformed(m)) }
    }
}

/// A note at a plot scale.
pub(crate) struct Laid {
    /// From each tip to the text.
    pub leaders: Vec<Vec<DVec2>>,
    /// Where the leaders end.
    pub end: DVec2,
    pub text_at: DVec2,
    pub align: Align,
    pub valign: VAlign,
    /// How far the line under the text runs on, or zero.
    pub under: f64,
    /// Width of the text.
    pub width: f64,
}

/// `points` without those that change nothing: repeated ones, and those on the straight line
/// between their neighbours.
fn bends(points: impl IntoIterator<Item = DVec2>, near: f64) -> Vec<DVec2> {
    let mut out: Vec<DVec2> = Vec::new();
    for p in points {
        if out.last().is_some_and(|q| q.distance(p) <= near) {
            continue;
        }
        if let [.., a, b] = out[..]
            && (b - a).normalize_or_zero().perp_dot(p - a).abs() <= near
            && (b - a).dot(p - b) > 0.0
        {
            out.pop();
        }
        out.push(p);
    }
    out
}

/// Where a leader gets level on its way from `tip` to `end`, x running towards the text. It leaves
/// the tip at the angle `lean`, or flatter if it would not be `least` long until then, which is
/// the room an arrow needs; the last `landing` is always level.
fn bend(tip: DVec2, end: DVec2, landing: f64, lean: f64, least: f64) -> f64 {
    let last = end.x - landing;
    let rise = (end.y - tip.y).abs();
    if lean == 0.0 {
        return last;
    }
    let run = if lean > FRAC_PI_2 - 1e-9 { 0.0 } else { rise / lean.tan() };
    let run = if rise > 1e-9 * least && rise.hypot(run) < least { (least * least - rise * rise).sqrt() } else { run };
    last.min(tip.x + run)
}

impl Note {
    /// Between the leaders and the text, in paper millimetres.
    pub(crate) fn gap(&self) -> f64 {
        self.gap.unwrap_or(if self.meets == LeaderMeets::FirstLine { 0.5 * self.height } else { 0.25 * self.height })
    }

    /// The least length of a leader's first piece in paper millimetres. CAD programs leave out an
    /// arrow on a piece less than twice as long.
    fn least(&self) -> f64 {
        if self.end == LeaderEnd::Plain { 0.0 } else { 2.0 * self.arrow }
    }

    /// What a column leaves free next to it, in paper millimetres: more than the empty lines a
    /// text may have.
    fn space(&self) -> f64 {
        if self.text.contains("\n\n") { 3.5 * self.height } else { 1.5 * self.height }
    }

    fn flush(&self) -> bool {
        self.flush_left && self.leftward && self.meets != LeaderMeets::Between
    }

    /// How far the text reaches above and below the end of its leaders, in paper millimetres.
    fn reach(&self) -> (f64, f64) {
        let tall = text_size(&self.text).y * self.height;
        let above = match self.meets {
            LeaderMeets::FirstLine => 0.5 * self.height,
            LeaderMeets::Underline => self.gap() + tall,
            LeaderMeets::Between => FIRST * self.height,
        };
        (above, (tall - above).max(0.0))
    }

    pub(crate) fn laid_out(&self, scale: f64, letters: Letters) -> Laid {
        if let Some(g) = &self.given {
            let end = g.leaders.first().and_then(|l| l.last().copied()).unwrap_or(self.from);
            let (align, valign) = (Align::Left, VAlign::Top);
            return Laid { leaders: g.leaders.clone(), end, text_at: end, align, valign, under: 0.0, width: 0.0 };
        }
        let side = if self.leftward { -1.0 } else { 1.0 };
        let gap = self.gap() * scale;
        let wide = self.height * scale * letters.stretch_of(&self.text);
        let width = text_size(&self.text).x * wide;
        // The near edge of the text; a first line that starts at the far one can end before it.
        let edge = self.from + self.out * scale;
        let flush = self.flush();
        let first = line_width(self.text.split('\n').next().unwrap_or_default()) * wide;
        let end = if flush && self.meets == LeaderMeets::FirstLine { edge - DVec2::X * (width - first) } else { edge };
        let mut leaders: Vec<Vec<DVec2>> = Vec::with_capacity(self.tips.len());
        for (i, &tip) in self.tips.iter().enumerate() {
            let via = self.via.get(i).copied();
            let (start, least) = via.map_or((tip, self.least() * scale), |v| (v, 0.0));
            let on = |p: DVec2| DVec2::new(p.x * side, p.y);
            let x = bend(on(start), on(edge), self.landing * scale, self.lean, least);
            let level = via.is_some() && (edge.y - start.y).abs() <= 1e-6 * scale;
            let elbow = (!level).then_some(DVec2::new(x * side, edge.y));
            leaders.push(bends([Some(tip), via, elbow, Some(end)].into_iter().flatten(), 1e-6 * scale));
        }
        let mut laid = Laid {
            leaders,
            end,
            text_at: edge + DVec2::new(side * gap - if flush { width } else { 0.0 }, 0.5 * self.height * scale),
            align: if self.leftward && !flush { Align::Right } else { Align::Left },
            valign: VAlign::Top,
            under: 0.0,
            width,
        };
        match self.meets {
            _ if self.text.is_empty() => {}
            LeaderMeets::FirstLine => {}
            LeaderMeets::Underline => {
                laid.text_at.y = edge.y + gap;
                laid.valign = VAlign::Base;
                laid.under = side * (gap + width);
            }
            LeaderMeets::Between => {
                laid.text_at = edge + DVec2::new(side * (gap + 0.5 * width), FIRST * self.height * scale);
                laid.align = Align::Center;
                // The first leader runs on between the lines.
                let past = [end, edge + DVec2::X * (side * (2.0 * gap + width))];
                if let Some(l) = laid.leaders.first_mut() {
                    *l = bends(l.iter().copied().chain(past), 1e-6 * scale);
                }
            }
        }
        laid
    }

    /// The lines, arrows and text it is drawn with at a plot scale, in `letters`.
    pub(crate) fn parts(&self, scale: f64, letters: Letters) -> Vec<Shape> {
        let laid = self.laid_out(scale, letters);
        let mut out: Vec<Shape> = Vec::new();
        for l in &laid.leaders {
            for w in l.windows(2) {
                // Leaders of one note can share their level part.
                let line = Shape::Line(w[0], w[1]);
                if !out.contains(&line) {
                    out.push(line);
                }
            }
            match (self.end, &l[..]) {
                (LeaderEnd::Arrow, [tip, next, ..]) => {
                    out.push(arrow(*tip, (*tip - *next).normalize_or_zero(), self.arrow * scale));
                }
                (LeaderEnd::Dot, [tip, ..]) => out.push(dot(*tip, self.dot() * scale)),
                _ => {}
            }
        }
        if laid.under != 0.0 {
            out.push(Shape::Line(laid.end, laid.end + DVec2::X * laid.under));
        }
        if let Some(g) = &self.given {
            out.extend(g.text.iter().flat_map(StyledText::runs).map(|r| r.shape(scale)));
        } else if !self.text.is_empty() {
            let (at, align, valign) = (laid.text_at, laid.align, laid.valign);
            out.push(Shape::Text { at, height: self.height, text: self.text.clone(), angle: 0.0, align, valign });
        }
        out
    }

    /// Diameter of the dot at a tip, in paper millimetres.
    pub(crate) fn dot(&self) -> f64 {
        0.5 * self.arrow
    }

    pub(crate) fn moved(&self, by: DVec2) -> Self {
        let on = |p: &[DVec2]| p.iter().map(|p| *p + by).collect();
        let given = self.given.as_ref().map(|g| Box::new(g.transformed(&DAffine2::from_translation(by))));
        Self { tips: on(&self.tips), via: on(&self.via), from: self.from + by, given, ..self.clone() }
    }

    pub(crate) fn scaled(&self, k: f64) -> Self {
        let on = |p: &[DVec2]| p.iter().map(|p| *p * k).collect();
        let given = self.given.as_ref().map(|g| Box::new(g.transformed(&DAffine2::from_scale(DVec2::splat(k)))));
        Self { tips: on(&self.tips), via: on(&self.via), from: self.from * k, given, ..self.clone() }
    }
}

fn dot(at: DVec2, across: f64) -> Shape {
    let half = DVec2::X * (0.5 * across);
    Shape::Fill(Fill::solid(vec![Path { vertices: vec![(at - half, 1.0), (at + half, 1.0)], closed: true }]))
}

/// Where the notes of a [`NotesSpec`] stand.
#[derive(Debug, Clone, PartialEq)]
pub enum NotePlace {
    /// Paper millimetres from each note's first point to the end of its leader (the last repeats).
    Offset(Vec<DVec2>),
    /// The end of each note's leader, as points of the model.
    At(Vec<DVec3>),
    /// Under one another beside the drawing, or with their leaders ending at this x of it.
    Column(Option<f64>),
    /// In columns on both sides of the drawing, each note on the side it is nearer to.
    Columns,
}

/// Notes to add to a drawing.
#[derive(Debug, Clone)]
pub struct NotesSpec {
    /// The points of the model the notes are about.
    pub points: Vec<DVec3>,
    /// What they say, one per note (the last repeats). Empty ones are left out, or, `bare`, are
    /// leaders without a text.
    pub texts: Vec<String>,
    pub bare: bool,
    /// How many of the points each note takes, in order; none for one each.
    pub counts: Vec<usize>,
    /// A point each leader passes on its way, or none.
    pub via: Vec<DVec3>,
    pub place: NotePlace,
    /// Whether the text goes to the left of the points, or by where it is put.
    pub leftward: Option<bool>,
    /// Whether lines start below each other on either side of the points.
    pub flush_left: bool,
    pub lean_deg: f64,
    pub end: LeaderEnd,
    /// Length of arrows in paper millimetres; zero makes them as long as letters are high.
    pub arrow: f64,
    pub meets: LeaderMeets,
    /// Between a leader and the text, and the least level part before it, in paper millimetres; none
    /// go by the text's height.
    pub gap: Option<f64>,
    pub landing: Option<f64>,
    pub ink: Ink,
    pub lineweight: Option<u16>,
    /// Longest line in paper millimetres; zero breaks lines only where the text does.
    pub width: f64,
    pub height: f64,
    pub letters: Letters,
}

/// `text` broken into lines no wider than `width` paper millimetres, unless that is zero.
pub fn note_text(text: &str, width: f64, height: f64, letters: Letters) -> Result<String> {
    check_text_height(height)?;
    if width == 0.0 {
        return Ok(text.trim().to_string());
    }
    if !width.is_finite() || width < 4.0 * height {
        return Err(bad(format!("width_mm must be at least four times the text height ({} mm here), or 0 to leave lines as they are; got {width}", 4.0 * height)));
    }
    Ok(wrap(text.trim(), width / height / letters.stretch_of(text)).join("\n"))
}

/// From the line between the first line of a text and the rest, up to the top of the first: in the
/// middle of the space between the two. In letter heights.
const FIRST: f64 = 0.5 * (LINE_PITCH + 1.0);
/// Between the drawing and a column of notes beside it, in paper millimetres.
const BESIDE: f64 = 15.0;

impl Drawing {
    /// Add notes on layer `NOTES`.
    pub fn add_notes(&mut self, spec: &NotesSpec) -> Result<()> {
        let NotesSpec { points, texts, counts, height, .. } = spec;
        if !(0.0..=90.0).contains(&spec.lean_deg) {
            return Err(bad(format!("elbow_angle_deg must be from 0 to 90, got {}", spec.lean_deg)));
        }
        if spec.arrow != 0.0 && !(SMALLEST..=20.0).contains(&spec.arrow) {
            return Err(bad(format!("arrow_mm must be from {SMALLEST} to 20, or 0 for arrows as long as the text is high; got {}", spec.arrow)));
        }
        for (what, v) in [("gap_mm", spec.gap), ("dogleg_mm", spec.landing)] {
            if let Some(v) = v.filter(|v| !(0.0..=200.0).contains(v)) {
                return Err(bad(format!("{what} must be from 0 to 200, got {v}")));
            }
        }
        let counts = if counts.is_empty() { vec![1; points.len()] } else { counts.clone() };
        let total: usize = counts.iter().sum();
        if total != points.len() || counts.contains(&0) {
            return Err(bad(format!(
                "`tips_per_note` must count each of the {} point(s) once, with at least one for a note; {counts:?} counts {total}",
                points.len()
            )));
        }
        if texts.len() > counts.len() {
            return Err(bad(format!("{} texts for {} note(s); give one per note at most", texts.len(), counts.len())));
        }
        let place = |p: &[DVec3], what: &str, many: usize, each: &str| {
            if !p.is_empty() && p.len() != many {
                return Err(bad(format!("{} points in `{what}` for {many} {each}(s); give one per {each}", p.len())));
            }
            let p: Vec<DVec2> = p.iter().map(|&p| self.place(p)).collect();
            if p.iter().all(|p| p.is_finite()) { Ok(p) } else { Err(bad("a note needs finite points")) }
        };
        let tips = place(points, "points", points.len(), "point")?;
        let via = place(&spec.via, "elbow_at", points.len(), "point")?;
        let ends = match &spec.place {
            NotePlace::At(p) => place(p, "text_at", counts.len(), "note")?,
            _ => Vec::new(),
        };
        let mut notes: Vec<Note> = Vec::new();
        let mut first = 0;
        for (i, &count) in counts.iter().enumerate() {
            let mine = first..first + count;
            first += count;
            let Some(text) = texts.get(i).or(texts.last()) else { break };
            let text = note_text(text, spec.width, *height, spec.letters)?;
            if text.is_empty() && !spec.bare {
                continue;
            }
            let tips = tips[mine.clone()].to_vec();
            let (from, out) = match &spec.place {
                NotePlace::Offset(offsets) => {
                    let mut out = offsets.get(i).or(offsets.last()).copied().unwrap_or(DVec2::splat(12.0));
                    if let Some(left) = spec.leftward {
                        out.x = if left { -out.x.abs() } else { out.x.abs() };
                    }
                    if !(1.0..=1e4).contains(&out.length()) {
                        return Err(bad("a note's leader must be from 1 to 10000 mm long on paper"));
                    }
                    (tips[0], out)
                }
                NotePlace::At(_) => (ends[i], DVec2::ZERO),
                NotePlace::Column(_) | NotePlace::Columns => (DVec2::ZERO, DVec2::ZERO),
            };
            let middle = tips.iter().map(|t| t.x).sum::<f64>() / tips.len() as f64;
            let leftward = spec.leftward.unwrap_or(if out == DVec2::ZERO { from.x < middle } else { out.x < 0.0 });
            notes.push(Note {
                via: if via.is_empty() { Vec::new() } else { via[mine].to_vec() },
                tips,
                from,
                out,
                leftward,
                flush_left: spec.flush_left,
                lean: spec.lean_deg.to_radians(),
                // A letter's height.
                landing: spec.landing.unwrap_or(if text.is_empty() { 0.0 } else { *height }),
                end: spec.end,
                arrow: if spec.arrow == 0.0 { height.min(3.5) } else { spec.arrow },
                meets: spec.meets,
                gap: spec.gap,
                ink: spec.ink,
                lineweight: spec.lineweight,
                height: *height,
                text,
                given: None,
            });
        }
        match spec.place {
            NotePlace::Column(x) => self.line_up(notes.iter_mut().collect(), x, spec.leftward, spec)?,
            NotePlace::Columns => {
                let (left, right) = self.by_side(&mut notes);
                self.line_up(left, None, Some(true), spec)?;
                self.line_up(right, None, Some(false), spec)?;
            }
            _ => {}
        }
        if !notes.is_empty() {
            let layer = self.layer(Layer::new("NOTES", 7, Linetype::Continuous, 18));
            let letters = spec.letters.unless(self.layers[layer].letters);
            let on_layer = |n| Entity { letters, ..Entity::new(layer, Shape::Note(Box::new(n))) };
            self.entities.extend(notes.into_iter().map(on_layer));
        }
        Ok(())
    }

    /// Notes for the left and the right of the drawing: each on the side its points are nearer
    /// to, but for those in the middle where one column would be taller than the drawing.
    fn by_side<'a>(&self, notes: &'a mut [Note]) -> (Vec<&'a mut Note>, Vec<&'a mut Note>) {
        let scale = self.resolved_scale();
        let across = |n: &Note| n.tips.iter().map(|t| t.x).sum::<f64>() / n.tips.len() as f64;
        let bounds = self.geometry_bounds().or_else(|| self.bounds());
        let ends = |(lo, hi): (f64, f64), n: &Note| (lo.min(across(n)), hi.max(across(n)));
        let (from, to) = bounds.map_or_else(
            || notes.iter().fold((f64::INFINITY, f64::NEG_INFINITY), ends),
            |(lo, hi)| (lo.x, hi.x),
        );
        let room = bounds.map_or(f64::INFINITY, |(lo, hi)| (hi.y - lo.y) / scale);
        let mut order: Vec<&mut Note> = notes.iter_mut().collect();
        order.sort_by(|a, b| across(a).total_cmp(&across(b)));
        let tall = |n: &[&mut Note]| n.iter().map(|n| n.reach().0 + n.reach().1 + n.space()).sum::<f64>();
        let mut split = order.partition_point(|n| across(n) < 0.5 * (from + to));
        while let (left, right) = order.split_at(split)
            && tall(left).max(tall(right)) > room
        {
            let next = if tall(left) > tall(right) { split - 1 } else { split + 1 };
            let (a, b) = order.split_at(next);
            if tall(a).max(tall(b)) >= tall(left).max(tall(right)) {
                break;
            }
            split = next;
        }
        let right = order.split_off(split);
        (order, right)
    }

    /// Put notes under one another beside the drawing (`leftward`: on its left), or with their
    /// leaders ending at `x`.
    fn line_up(&self, mut notes: Vec<&mut Note>, x: Option<f64>, leftward: Option<bool>, spec: &NotesSpec) -> Result<()> {
        let scale = self.resolved_scale();
        let tips = || notes.iter().flat_map(|n| n.tips.iter().copied());
        let Some((lo, hi)) = tips().map(|p| (p, p)).reduce(|(a, b), (c, d)| (a.min(c), b.max(d))) else {
            return Ok(());
        };
        let (left, x, out) = match x {
            Some(x) if x > hi.x => (false, x, 0.0),
            Some(x) if x < lo.x => (true, x, 0.0),
            Some(x) => {
                return Err(bad(format!(
                    "`column_x` {x} lies among the points, which go from x {} to {}; put the column to the left or right of them all, or leave `column_x` out",
                    lo.x, hi.x
                )));
            }
            None => {
                let (from, to) = self.bounds_at(scale, |_| true).unwrap_or((lo, hi));
                if leftward == Some(true) { (true, from.x.min(lo.x), -BESIDE) } else { (false, to.x.max(hi.x), BESIDE) }
            }
        };
        let side = if left { -1.0 } else { 1.0 };
        // In paper millimetres, x towards the notes.
        let on_paper = |p: DVec2| DVec2::new((p.x - x) * side, p.y) / scale;
        let mut column = Column {
            end: out.abs(),
            notes: notes
                .iter()
                .map(|n| Row {
                    tips: n.tips.iter().map(|&t| on_paper(t)).collect(),
                    reach: n.reach(),
                    space: n.space(),
                    lean: n.lean,
                    least: n.least(),
                    landing: spec.landing.unwrap_or(n.height),
                    height: n.height,
                })
                .collect(),
        };
        let (faults, mut levels) = column.levels();
        // Points one above the other can be too close for leaders that leave them all at an angle.
        if faults >= CROSSED && notes[0].lean > 0.0 {
            column.notes.iter_mut().for_each(|n| n.lean = 0.0);
            let straight = column.levels();
            if straight.0 < faults {
                notes.iter_mut().for_each(|n| n.lean = 0.0);
                levels = straight.1;
            }
        }
        let middle = 0.5 * (lo.y + hi.y);
        // Lines that start below each other do so all down the column.
        let width = |n: &Note| text_size(&n.text).x * n.height * spec.letters.stretch_of(&n.text);
        let widest = notes.iter().map(|n| width(n)).fold(0.0, f64::max);
        for (n, level) in notes.iter_mut().zip(levels) {
            n.leftward = left;
            let further = if n.flush() { widest - width(n) } else { 0.0 };
            n.from = DVec2::new(x, middle);
            n.out = DVec2::new(out + side * further, level - middle / scale);
            // Where the column has the leaders bend.
            n.landing = spec.landing.unwrap_or(n.height) + further;
            n.via.clear();
        }
        Ok(())
    }
}

/// A note of a column, in paper millimetres.
struct Row {
    tips: Vec<DVec2>,
    /// Above and below the end of its leader.
    reach: (f64, f64),
    /// Between it and the next.
    space: f64,
    lean: f64,
    least: f64,
    /// The least level part before its text.
    landing: f64,
    height: f64,
}

/// What two leaders that cross count among the faults of a column.
const CROSSED: usize = 100;

/// Notes that end at one x, right of all their tips.
struct Column {
    end: f64,
    notes: Vec<Row>,
}

impl Row {
    fn middle(&self) -> DVec2 {
        self.tips.iter().sum::<DVec2>() / self.tips.len() as f64
    }
}

/// Whether two straight pieces meet.
fn meet((a, b): (DVec2, DVec2), (c, d): (DVec2, DVec2)) -> bool {
    let side = |p: DVec2, q: DVec2, r: DVec2| {
        let s = (q - p).perp_dot(r - p);
        if s.abs() <= 1e-9 { 0.0 } else { s.signum() }
    };
    let within = |p: DVec2, q: DVec2, r: DVec2| {
        let (lo, hi) = (p.min(q), p.max(q));
        r.cmpge(lo - 1e-9).all() && r.cmple(hi + 1e-9).all()
    };
    let s = [side(a, b, c), side(a, b, d), side(c, d, a), side(c, d, b)];
    (s[0] * s[1] < 0.0 && s[2] * s[3] < 0.0)
        || (s[0] == 0.0 && within(a, b, c))
        || (s[1] == 0.0 && within(a, b, d))
        || (s[2] == 0.0 && within(c, d, a))
        || (s[3] == 0.0 && within(c, d, b))
}

fn off(p: DVec2, (a, b): (DVec2, DVec2)) -> f64 {
    let t = ((p - a).dot(b - a) / (b - a).length_squared().max(1e-30)).clamp(0.0, 1.0);
    p.distance(a.lerp(b, t))
}

impl Column {
    /// The leaders of note `i` when they end at `level`.
    fn leaders(&self, i: usize, level: f64) -> Vec<(DVec2, DVec2)> {
        let n = &self.notes[i];
        let end = DVec2::new(self.end, level);
        let mut out = Vec::new();
        for &t in &n.tips {
            let bend = DVec2::new(bend(t, end, n.landing, n.lean, n.least), level);
            out.extend([(t, bend), (bend, end)]);
        }
        out
    }

    /// How bad an arrangement is: leaders that cross count most, then those that run over the
    /// tip of another.
    fn faults(&self, levels: &[f64]) -> usize {
        let leaders: Vec<_> = levels.iter().enumerate().map(|(i, &l)| self.leaders(i, l)).collect();
        let mut out = 0;
        for i in 0..leaders.len() {
            for j in 0..leaders.len() {
                if i < j {
                    out += CROSSED * leaders[i].iter().map(|&a| leaders[j].iter().filter(|&&b| meet(a, b)).count()).sum::<usize>();
                }
                if i != j {
                    out += self.notes[j].tips.iter().filter(|t| leaders[i].iter().any(|&s| off(**t, s) < 1.2)).count();
                }
            }
        }
        out
    }

    /// The levels nearest `wanted` that keep the notes of `order`, from the top down, clear of
    /// each other.
    fn spread(&self, order: &[usize], wanted: impl Fn(usize) -> f64) -> Vec<f64> {
        // Below the top note by at least `down`; what is left over must never shrink going down,
        // so neighbours that would come too close share their mean.
        let mut down = 0.0;
        let mut groups: Vec<(f64, usize)> = Vec::new();
        let mut downs = Vec::with_capacity(order.len());
        for (k, &i) in order.iter().enumerate() {
            if k > 0 {
                let (above, own) = (&self.notes[order[k - 1]], &self.notes[i]);
                down += above.reach.1 + above.space.max(own.space) + own.reach.0;
            }
            downs.push(down);
            groups.push((-wanted(k) - down, 1));
            while let [.., (a, n), (b, m)] = groups[..]
                && a > b
            {
                groups.truncate(groups.len() - 2);
                groups.push(((a * n as f64 + b * m as f64) / (n + m) as f64, n + m));
            }
        }
        let mut out = vec![0.0; order.len()];
        let mut k = 0;
        for (v, n) in groups {
            for _ in 0..n {
                out[order[k]] = -(v + downs[k]);
                k += 1;
            }
        }
        out
    }

    /// The notes in the order in which straight leaders to these levels don't cross: each level,
    /// from the top down, takes the tip whose leader leaves all other tips below it.
    fn untangled(&self, order: &[usize], levels: &[f64]) -> Vec<usize> {
        let mut left: Vec<usize> = order.to_vec();
        let mut slots: Vec<f64> = order.iter().map(|&i| levels[i]).collect();
        slots.sort_by(|a, b| b.total_cmp(a));
        slots
            .into_iter()
            .map(|level| {
                let up = |i: usize| {
                    let t = self.notes[i].middle();
                    (t.y - level).atan2((self.end - self.notes[i].landing - t.x).max(1e-6))
                };
                let k = (0..left.len()).max_by(|&a, &b| up(left[a]).total_cmp(&up(left[b])).then(b.cmp(&a))).unwrap_or(0);
                left.remove(k)
            })
            .collect()
    }

    /// `order` with the first two notes whose leaders cross in each other's place, which makes
    /// leaders that leave their tips at an angle shorter, so that this comes to an end.
    fn swapped(&self, order: &[usize], levels: &[f64]) -> Option<Vec<usize>> {
        let leaders: Vec<_> = order.iter().map(|&i| self.leaders(i, levels[i])).collect();
        let cross = |i: usize, j: usize| leaders[i].iter().any(|&a| leaders[j].iter().any(|&b| meet(a, b)));
        let (i, j) = (0..order.len()).flat_map(|i| (i + 1..order.len()).map(move |j| (i, j))).find(|&(i, j)| cross(i, j))?;
        let mut out = order.to_vec();
        out.swap(i, j);
        Some(out)
    }

    /// The order in which leaders that go straight up or down from their tips, then level, never
    /// cross: each level, from the top down, takes the last of the tips above it, or the first of
    /// those left when there are none.
    fn squared(&self, order: &[usize], levels: &[f64]) -> Vec<usize> {
        let mut left: Vec<usize> = order.to_vec();
        let mut slots: Vec<f64> = order.iter().map(|&i| levels[i]).collect();
        slots.sort_by(|a, b| b.total_cmp(a));
        let at = |i: usize| self.notes[i].middle();
        slots
            .into_iter()
            .map(|level| {
                let above = (0..left.len()).filter(|&k| at(left[k]).y >= level).max_by(|&a, &b| at(left[a]).x.total_cmp(&at(left[b]).x));
                let k = above.or_else(|| (0..left.len()).min_by(|&a, &b| at(left[a]).x.total_cmp(&at(left[b]).x)));
                left.remove(k.unwrap_or(0))
            })
            .collect()
    }

    /// The level at which each note's leaders end, and how bad that is.
    fn levels(&self) -> (usize, Vec<f64>) {
        let n = self.notes.len();
        let own: Vec<DVec2> = self.notes.iter().map(Row::middle).collect();
        // From the top down, the farthest of those equally high first.
        let mut by_height: Vec<usize> = (0..n).collect();
        by_height.sort_by(|&a, &b| own[b].y.total_cmp(&own[a].y).then(own[a].x.total_cmp(&own[b].x)));
        let (top, bottom) = match (by_height.first(), by_height.last()) {
            (Some(&a), Some(&b)) => (own[a].y, own[b].y),
            _ => return (0, Vec::new()),
        };
        let pitch = 2.0 * self.notes[0].height;
        let bent = self.notes[0].lean > 0.0;
        let mut best: Option<(usize, Vec<f64>)> = None;
        // Each note level with its points, or all a little higher or lower, or spread evenly.
        for shift in [Some(0.0), Some(pitch), Some(-pitch), None] {
            let level = |order: &[usize]| {
                self.spread(order, |k| match shift {
                    Some(s) => own[order[k]].y + s,
                    None => top + (bottom - top) * k as f64 / (n - 1).max(1) as f64,
                })
            };
            let mut order = by_height.clone();
            // Leaders at an angle first change places two by two, which moves the fewest notes.
            let swaps = if bent { 4 * n } else { 0 };
            for k in 0..swaps + 8 {
                let levels = level(&order);
                let faults = self.faults(&levels);
                let next = match () {
                    _ if k < swaps => self.swapped(&order, &levels).unwrap_or_else(|| order.clone()),
                    _ if bent => self.squared(&order, &levels),
                    _ => self.untangled(&order, &levels),
                };
                if best.as_ref().is_none_or(|b| faults < b.0) {
                    best = Some((faults, levels));
                }
                if faults == 0 || next == order {
                    break;
                }
                order = next;
            }
            if best.as_ref().is_some_and(|b| b.0 == 0) {
                break;
            }
        }
        best.unwrap_or_default()
    }
}

#[cfg(test)]
mod tests;
