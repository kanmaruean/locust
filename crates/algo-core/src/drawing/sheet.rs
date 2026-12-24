//! Putting drawings together on one sheet: side by side with titles, and framed on paper with a
//! title block and general notes.

use glam::DVec2;

use super::text::{line_width, text_size, wrap};
use super::{Align, Drawing, Layer, Linetype, Path, Shape, VAlign, bad, scale_label, standard_scale, tidy};
use crate::error::Result;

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

/// A sheet of paper, in millimetres.
#[derive(Debug, Clone, PartialEq)]
pub struct Paper {
    pub name: String,
    pub size: DVec2,
}

impl Paper {
    /// `A0` to `A4`, lying unless followed by `portrait`, or `WIDTHxHEIGHT` in millimetres.
    pub fn from_name(name: &str) -> Option<Self> {
        let lower = name.trim().to_ascii_lowercase();
        let mut words = lower.split_whitespace();
        let first = words.next()?;
        let size = match first {
            "a0" => (1189.0, 841.0),
            "a1" => (841.0, 594.0),
            "a2" => (594.0, 420.0),
            "a3" => (420.0, 297.0),
            "a4" => (297.0, 210.0),
            custom => {
                let (w, h) = custom.split_once('x')?;
                let (w, h) = (w.parse().ok()?, h.parse().ok()?);
                if words.next().is_some() || !(100.0..=5000.0).contains(&w) || !(100.0..=5000.0).contains(&h) {
                    return None;
                }
                return Some(Self { name: format!("{}x{}", tidy(w), tidy(h)), size: DVec2::new(w, h) });
            }
        };
        let size = match (words.next(), words.next()) {
            (None | Some("landscape"), None) => DVec2::new(size.0, size.1),
            (Some("portrait"), None) => DVec2::new(size.1, size.0),
            _ => return None,
        };
        Some(Self { name: first.to_ascii_uppercase(), size })
    }
}

/// The frame round a sheet and what goes in it besides the drawings.
#[derive(Debug, Clone, PartialEq)]
pub struct Page {
    pub paper: Paper,
    /// Drawn in paper millimetres, put in the lower right corner. `<SCALE>` and `<PAPER>` in its
    /// text become the sheet's.
    pub title_block: Option<Drawing>,
    /// General notes, numbered in order.
    pub notes: Vec<String>,
}

const TITLE_HEIGHT: f64 = 5.0;
const SCALE_HEIGHT: f64 = 3.0;

fn text_layer(d: &mut Drawing) -> usize {
    d.layer(Layer::new("TEXT", 7, Linetype::Continuous, 25))
}

/// Put drawings on one sheet with titles under them. The first drawing keeps its coordinates.
/// `gap` of zero is 20 mm on paper; `plot_scale` of zero picks a usual scale that fits the page,
/// or A3 without one.
pub fn sheet(
    drawings: &[&Drawing],
    arrange: Arrange,
    gap: f64,
    titles: &[&str],
    plot_scale: f64,
    page: Option<&Page>,
) -> Result<Drawing> {
    for (value, what) in [(gap, "gap"), (plot_scale, "plot_scale")] {
        if !value.is_finite() || value < 0.0 {
            return Err(bad(format!("sheet {what} must be zero or more, got {value}")));
        }
    }
    let lay_out = |scale: f64| lay_out(drawings, arrange, if gap > 0.0 { gap } else { 20.0 * scale }, titles, scale);
    if let Some(page) = page {
        return framed(lay_out, plot_scale, drawings, page);
    }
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
        // As if nothing were known of the scale the sheet was laid out for.
        out.plot_scale = 0.0;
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

fn lay_out(drawings: &[&Drawing], arrange: Arrange, gap: f64, titles: &[&str], scale: f64) -> Drawing {
    let mut out = Drawing { plot_scale: scale, ..Drawing::default() };
    // Drawings line up by their geometry and keep clear of each other's dimensions.
    let mut first: Option<DVec2> = None;
    let mut used: Option<(DVec2, DVec2)> = None;
    let mut under: Vec<(f64, f64, &str)> = Vec::new();
    let mut frames = Vec::new();
    for (i, d) in drawings.iter().enumerate() {
        let Some((lo, hi)) = d.bounds_at(scale, |_| true) else { continue };
        let (line_up, right) = d.geometry_bounds().unwrap_or((lo, hi));
        let title = titles.get(i).map(|t| t.trim()).filter(|t| !t.is_empty());
        let by = match (arrange, used, first) {
            (Arrange::Row, Some((_, corner)), Some(base)) => DVec2::new(corner.x + gap - lo.x, base.y - line_up.y),
            (Arrange::Column, Some((corner, _)), Some(base)) => {
                DVec2::new(base.x - line_up.x, corner.y - gap - hi.y)
            }
            _ => DVec2::ZERO,
        };
        out.add_moved(d, by);
        frames.push(d.frame);
        first.get_or_insert(line_up);
        let (mut lo, mut hi) = (lo + by, hi + by);
        if let Some(title) = title {
            let x = 0.5 * (line_up.x + right.x) + by.x;
            under.push((x, lo.y, title));
            if arrange != Arrange::Row {
                lo.y -= (6.0 + TITLE_HEIGHT + 2.0 + SCALE_HEIGHT) * scale;
            }
            let half = 0.5 * TITLE_HEIGHT * scale * line_width(title);
            lo.x = lo.x.min(x - half);
            hi.x = hi.x.max(x + half);
        }
        used = Some(used.map_or((lo, hi), |(a, b)| (a.min(lo), b.max(hi))));
    }
    // Titles of a row stand on one line, below whatever hangs lowest.
    if arrange == Arrange::Row {
        let lowest = used.map_or(0.0, |u| u.0.y);
        under.iter_mut().for_each(|t| t.1 = lowest);
    }
    for (x, bottom, title) in under {
        let layer = text_layer(&mut out);
        let y = bottom - 6.0 * scale;
        out.push(layer, Shape::title(DVec2::new(x, y), TITLE_HEIGHT, title.to_string()));
        let y = y - (TITLE_HEIGHT + 2.0) * scale;
        out.push(layer, Shape::title(DVec2::new(x, y), SCALE_HEIGHT, format!("SCALE {}", scale_label(scale))));
    }
    // Drawings that kept their place and view can still be dimensioned in the model's coordinates.
    let one_view = frames.windows(2).all(|w| w[0] == w[1]) && (arrange == Arrange::Overlay || frames.len() == 1);
    out.frame = frames.first().copied().flatten().filter(|_| one_view);
    out
}

/// Border margins on paper: a filing edge on the left.
const MARGIN: [f64; 2] = [20.0, 10.0];
/// Clear space kept inside the border.
const INSET: f64 = 6.0;
const NOTE_HEIGHT: f64 = 2.5;
const NOTE_HEADING: f64 = 3.5;

/// A place for the drawings and one for the notes, as lower and upper corners in paper
/// millimetres from the sheet's corner.
struct Plan {
    drawings: (DVec2, DVec2),
    /// Upper left corner of the notes, and their lines.
    notes: Option<(DVec2, String)>,
}

fn plans(page: &Page, block: DVec2) -> Result<Vec<Plan>> {
    let lo = DVec2::new(MARGIN[0], MARGIN[1]);
    let hi = page.paper.size - DVec2::splat(MARGIN[1]);
    let inner = hi - lo;
    if block.x > inner.x + 1e-6 || block.y > 0.7 * inner.y {
        return Err(bad(format!(
            "the title block is {} x {} mm, too big for {} paper; use a bigger sheet",
            tidy(block.x.round()),
            tidy(block.y.round()),
            page.paper.name
        )));
    }
    let notes: Vec<&str> = page.notes.iter().map(|n| n.trim()).filter(|n| !n.is_empty()).collect();
    // The notes wrapped to a column, and the height they take with their heading.
    let set = |width: f64| {
        let lines: Vec<String> = notes
            .iter()
            .enumerate()
            .flat_map(|(i, n)| {
                let n = if notes.len() > 1 { format!("{}. {n}", i + 1) } else { n.to_string() };
                wrap(&n, (width - 2.0 * INSET) / NOTE_HEIGHT)
            })
            .collect();
        let text = lines.join("\n");
        let height = if notes.is_empty() {
            0.0
        } else {
            2.0 * INSET + NOTE_HEADING + 3.0 + NOTE_HEIGHT * text_size(&text).y
        };
        (text, height)
    };
    let some = |at: DVec2, text: String| (!notes.is_empty()).then_some((at, text));
    let mut out = Vec::new();
    // A strip along the bottom, with the notes left of the title block or, without room, on it.
    let beside = inner.x - block.x;
    let (strip, placed) = if block.x == 0.0 || beside >= 90.0 {
        let (text, height) = set(beside.min(200.0));
        let strip = block.y.max(height);
        (strip, some(DVec2::new(lo.x, lo.y + strip), text))
    } else {
        let (text, height) = set(block.x);
        (block.y + height, some(DVec2::new(hi.x - block.x, lo.y + block.y + height), text))
    };
    out.push(Plan { drawings: (DVec2::new(lo.x, lo.y + strip), hi), notes: placed });
    // A column on the right.
    let wide = if block.x > 0.0 { block.x } else { 100.0 };
    let (text, height) = set(wide);
    if block.y + height > 0.0 && block.y + height <= inner.y {
        let left = hi.x - wide;
        out.push(Plan { drawings: (lo, DVec2::new(left, hi.y)), notes: some(DVec2::new(left, hi.y), text) });
    }
    for p in &mut out {
        p.drawings = (p.drawings.0 + INSET, p.drawings.1 - INSET);
    }
    out.retain(|p| (p.drawings.1 - p.drawings.0).min_element() > 20.0);
    if out.is_empty() {
        return Err(bad(format!(
            "the title block and notes leave no room for drawings on {} paper; use a bigger sheet or fewer notes",
            page.paper.name
        )));
    }
    Ok(out)
}

fn framed(lay_out: impl Fn(f64) -> Drawing, plot_scale: f64, drawings: &[&Drawing], page: &Page) -> Result<Drawing> {
    let block = page.title_block.as_ref().and_then(|d| Some((d, d.bounds_at(1.0, |_| true)?)));
    let plans = plans(page, block.map_or(DVec2::ZERO, |(_, (lo, hi))| hi - lo))?;
    // The first plan the drawings fit at a scale.
    let try_scale = |scale: f64| {
        let out = lay_out(scale);
        let Some((lo, hi)) = out.bounds_at(scale, |_| true) else { return Some((out, 0, DVec2::ZERO)) };
        let size = (hi - lo) / scale;
        let i = plans.iter().position(|p| (p.drawings.1 - p.drawings.0 - size).min_element() >= -1e-6)?;
        Some((out, i, 0.5 * (lo + hi)))
    };
    let room = plans.iter().map(|p| (p.drawings.1 - p.drawings.0).max_element()).fold(0.0, f64::max);
    let biggest = drawings
        .iter()
        .filter_map(|d| d.geometry_bounds())
        .map(|(lo, hi)| (hi - lo).max_element())
        .fold(0.0, f64::max);
    let start = if biggest > 0.0 { standard_scale(biggest / room) } else { 1.0 };
    // The next usual scale up, each time.
    let usual = || std::iter::successors(Some(start), |s| Some(standard_scale(s * 1.5))).take(24);
    let (scale, (mut out, plan, middle)) = if plot_scale > 0.0 {
        let found = try_scale(plot_scale).ok_or_else(|| {
            let hint = usual()
                .find(|&s| try_scale(s).is_some())
                .map_or(String::new(), |s| format!("; {} fits (`plot_scale` {})", scale_label(s), tidy(s)));
            bad(format!(
                "the drawings do not fit {} paper at {}{hint}. Set `plot_scale` to 0 to pick a scale that fits, or use a bigger `paper`",
                page.paper.name,
                scale_label(plot_scale)
            ))
        })?;
        (plot_scale, found)
    } else {
        usual().find_map(|s| Some((s, try_scale(s)?))).ok_or_else(|| {
            bad(format!("the drawings and their titles do not fit {} paper at any scale; use a bigger `paper`", page.paper.name))
        })?
    };

    let plan = &plans[plan];
    let corner = middle - 0.5 * (plan.drawings.0 + plan.drawings.1) * scale;
    let on = |p: DVec2| corner + p * scale;
    let paper = page.paper.size;
    let edge = out.layer(Layer::new("PAPER", 8, Linetype::Continuous, 0));
    out.push(edge, rectangle(on(DVec2::ZERO), on(paper)));
    let border = out.layer(Layer::new("BORDER", 7, Linetype::Continuous, 70));
    let inner = (DVec2::new(MARGIN[0], MARGIN[1]), paper - DVec2::splat(MARGIN[1]));
    out.push(border, rectangle(on(inner.0), on(inner.1)));
    if let Some((block, (lo, hi))) = block {
        // Lower right corner on the border's.
        let by = on(DVec2::new(inner.1.x, inner.0.y)) - DVec2::new(hi.x, lo.y) * scale;
        let mut block = Drawing {
            entities: block.entities.iter().map(|e| super::Entity { shape: e.shape.scaled(scale), ..e.clone() }).collect(),
            ..block.clone()
        };
        for e in &mut block.entities {
            let fill = |t: &mut String| {
                if t.contains('<') {
                    *t = t.replace("<SCALE>", &scale_label(scale)).replace("<PAPER>", &page.paper.name);
                }
            };
            match &mut e.shape {
                Shape::Text { text, .. } => fill(text),
                Shape::Insert(i) => {
                    // What a block says by default can hold them as well as what it was given.
                    let given = |tag: &str| i.values.iter().any(|v| v.0.eq_ignore_ascii_case(tag));
                    let attributes = i.block.attributes.iter().filter(|a| a.default.contains('<') && !given(&a.tag));
                    let defaults: Vec<_> = attributes.map(|a| (a.tag.clone(), a.default.clone())).collect();
                    i.values.extend(defaults);
                    i.values.iter_mut().for_each(|v| fill(&mut v.1));
                }
                _ => {}
            }
        }
        out.add_moved(&block, by);
    }
    if let Some((at, text)) = &plan.notes {
        let layer = text_layer(&mut out);
        let at = *at + DVec2::new(INSET, -INSET);
        let line = |at, height, text: &str| Shape::Text {
            at: on(at),
            height,
            text: text.to_string(),
            angle: 0.0,
            align: Align::Left,
            valign: VAlign::Top,
        };
        out.push(layer, line(at, NOTE_HEADING, "NOTES"));
        out.push(layer, line(at - DVec2::new(0.0, NOTE_HEADING + 3.0), NOTE_HEIGHT, text));
    }
    out.page = Some((corner, paper));
    Ok(out)
}

pub(super) fn rectangle(lo: DVec2, hi: DVec2) -> Shape {
    let corners = [lo, DVec2::new(hi.x, lo.y), hi, DVec2::new(lo.x, hi.y)];
    Shape::Path(Path { vertices: corners.map(|p| (p, 0.0)).to_vec(), closed: true })
}

/// What a title block says. Empty fields keep their box, to fill in later.
#[derive(Debug, Clone, Default)]
pub struct TitleBlock {
    pub company: String,
    pub project: String,
    pub title: String,
    pub number: String,
    pub revision: String,
    pub drawn_by: String,
    pub checked_by: String,
    pub date: String,
    /// More boxes, as label and value.
    pub more: Vec<(String, String)>,
}

/// The usual width of a title block: what fits between the margins of upright A4.
const BLOCK_WIDTH: f64 = 180.0;

impl TitleBlock {
    /// The block in paper millimetres, its lower left corner at the origin.
    pub fn drawing(&self) -> Drawing {
        struct Cell<'a>(f64, &'a str, &'a str, f64);
        let mut rows: Vec<(f64, Vec<Cell>)> = Vec::new();
        if !self.company.trim().is_empty() {
            rows.push((13.0, vec![Cell(BLOCK_WIDTH, "COMPANY", &self.company, 5.0)]));
        }
        rows.push((
            13.0,
            vec![Cell(120.0, "PROJECT", &self.project, 3.5), Cell(60.0, "DRAWING NO.", &self.number, 5.0)],
        ));
        rows.push((
            13.0,
            vec![
                Cell(120.0, "TITLE", &self.title, 5.0),
                Cell(36.0, "SCALE", "<SCALE>", 3.5),
                Cell(24.0, "REV.", &self.revision, 3.5),
            ],
        ));
        for three in self.more.chunks(3) {
            let width = BLOCK_WIDTH / three.len() as f64;
            rows.push((11.0, three.iter().map(|(label, value)| Cell(width, label, value, 3.0)).collect()));
        }
        rows.push((
            11.0,
            vec![
                Cell(50.0, "DRAWN BY", &self.drawn_by, 3.0),
                Cell(50.0, "CHECKED BY", &self.checked_by, 3.0),
                Cell(44.0, "DATE", &self.date, 3.0),
                Cell(36.0, "PAPER", "<PAPER>", 3.0),
            ],
        ));

        let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let border = d.layer(Layer::new("BORDER", 7, Linetype::Continuous, 70));
        let thin = d.layer(Layer::new("TITLE-BLOCK", 7, Linetype::Continuous, 25));
        let words = text_layer(&mut d);
        let height: f64 = rows.iter().map(|r| r.0).sum();
        d.push(border, rectangle(DVec2::ZERO, DVec2::new(BLOCK_WIDTH, height)));
        let mut top = height;
        for (i, (tall, cells)) in rows.iter().enumerate() {
            if i > 0 {
                d.push(thin, Shape::Line(DVec2::new(0.0, top), DVec2::new(BLOCK_WIDTH, top)));
            }
            let mut left = 0.0;
            for (j, Cell(width, label, value, size)) in cells.iter().enumerate() {
                if j > 0 {
                    d.push(thin, Shape::Line(DVec2::new(left, top), DVec2::new(left, top - tall)));
                }
                // Text too long for its box is written smaller.
                let mut write = |text: &str, at: DVec2, height: f64, valign: VAlign| {
                    let text = text.split_whitespace().collect::<Vec<_>>().join(" ");
                    if !text.is_empty() {
                        let height = height.min((width - 3.0) / line_width(&text));
                        d.push(words, Shape::Text { at, height, text, angle: 0.0, align: Align::Left, valign });
                    }
                };
                write(label, DVec2::new(left + 1.5, top - 1.5), 1.8, VAlign::Top);
                write(value, DVec2::new(left + 1.5, top - tall + 2.2), *size, VAlign::Base);
                left += width;
            }
            top -= tall;
        }
        d
    }
}
