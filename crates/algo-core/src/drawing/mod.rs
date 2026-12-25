//! 2D drawings: sections, plan and elevation views with hidden lines removed, laid out side by
//! side and written as DXF, SVG or PDF.
//!
//! A [`Drawing`] is flat geometry at real size (1 unit = 1 mm) on named layers. Lines, arcs,
//! circles and ellipses of exact solids stay exact entities; only freeform curves become
//! polylines. Text heights, hatch spacing, dash lengths and how far dimensions stand off are paper
//! sizes, multiplied by the drawing's plot scale when it is written.
//!
//! Besides geometry a drawing can hold blocks put in place ([`Insert`]), pictures ([`Picture`]) and
//! sheets of paper with viewports ([`Layout`]). [`Drawing::flat`] takes the blocks apart, so what
//! draws a drawing only has to know plain shapes.

mod annotate;
mod blocks;
mod cad_dims;
mod cad_style;
mod clip;
mod color;
mod dxf;
mod dxf_read;
mod equipment;
mod equipment_list;
mod fill;
mod flat;
mod font;
mod glyphs;
mod image;
mod layers;
mod layouts;
mod merge;
mod model_space;
mod notes;
mod own_lines;
mod pdf;
mod png;
mod section;
mod reword;
mod sheet;
mod sheet_view;
mod source;
mod styled;
mod svg;
mod symbols;
mod table;
mod template;
mod text;
mod view;
mod wide;

use std::borrow::Cow;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use glam::{DAffine2, DVec2, DVec3};

use crate::error::{CoreError, Result};
use crate::geometry::Polyline;

use annotate::leader_parts;
use text::text_size;

pub use annotate::{
    Along, DimStyle, Dimension, Ends, LinearSpec, RoundKind, RoundSpec, Side, Sizes, check_text_height, size_text,
};
pub use blocks::{AttributeDef, Block, Insert, Link, SeenFrom, clip_outline};
pub(crate) use blocks::host_layer;
pub use cad_style::{CadStyle, InUse};
pub use color::{Ink, Pen, index_rgb, nearest_index};
pub use dxf::write_dxf;
pub use dxf_read::{DxfImport, DxfOptions, DxfSheet, SheetOptions, UNITS, read_dxf, read_dxf_sheet, read_dxf_with};
pub use equipment::{BasePoint, EQUIPMENT_VIEWS, Equipment, Placing, Reuse, TagSide, Tags};
pub use equipment_list::{CountSpec, EquipmentLine, EquipmentList, equipment_list};
pub use fill::{Fill, PatternLine, PatternSize};
pub(crate) use fill::{HATCH_SPACING, hatch_lines};
pub use font::Font;
pub use glyphs::Solid;
pub use image::{Image, Picture, PictureLook};
pub use layers::Relayer;
pub use layouts::{Layout, PageSetup, Plotting, Viewport, matches_name};
pub use model_space::{join_sheets, model_space};
pub use notes::{LeaderEnd, LeaderMeets, Note, NotePlace, NotesSpec, note_text};
pub use pdf::write_pdf;
pub use png::render_drawing_png;
pub use reword::Said;
pub use section::{SectionSpec, contour_curves, section_curves, section_drawing};
pub use sheet::{Arrange, Page, Paper, TitleBlock, sheet};
pub use own_lines::OwnLines;
pub use source::Source;
pub use styled::{Form, Stored, StyledText, TextStyle};
pub use svg::write_svg;
pub use symbols::{MarkSizes, Pointer, SectionMark, TitleSizes, elevation_symbol, scale_text, symbol_layer, title_symbol};
pub use table::{Cell, Column, Laid, LegendItem, LegendStyle, Table, check_letters, layer_sample, legend};
pub use template::{KeyPlanAt, Labelled, Section, SideBlock, Template};
pub use text::{Align, VAlign};
pub use view::{SquareEnd, ViewFrame, ViewSpec, curves_drawing, view_drawing};
pub use wide::{Corner, WidePath};

/// How a layer's lines are dashed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Linetype {
    Continuous,
    Hidden,
    Dashed,
    Center,
    /// One that came with a file.
    Own(&'static OwnLines),
}

impl Linetype {
    /// Those every drawing has.
    pub const ALL: [Self; 4] = [Self::Continuous, Self::Hidden, Self::Dashed, Self::Center];

    pub fn name(self) -> &'static str {
        match self {
            Self::Continuous => "Continuous",
            Self::Hidden => "HIDDEN",
            Self::Dashed => "DASHED",
            Self::Center => "CENTER",
            Self::Own(l) => &l.name,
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
            Self::Own(l) => &l.pattern,
        }
    }
}

/// How thick a line of thickness 0 is drawn, in hundredths of a millimetre: as thin as they come.
pub(crate) const THINNEST: u16 = 5;

/// A drawing layer.
#[derive(Debug, Clone, PartialEq)]
pub struct Layer {
    pub name: String,
    /// AutoCAD colour index, 1 to 255 (7 is black on white and white on black).
    pub color: u8,
    pub linetype: Linetype,
    /// Line thickness on paper in hundredths of a millimetre; 0 for the thinnest there is.
    pub lineweight: u16,
    /// The file it came with leaves its thickness to the CAD program, which usually takes the 0.25 mm
    /// `lineweight` then says.
    pub usual_weight: bool,
    /// Shown nowhere, and neither is any block put on it.
    pub frozen: bool,
    /// Turned off: what lies on it is not shown, but a block put on it still shows what the block
    /// has on other layers.
    pub off: bool,
    /// Shown on screen only when false, such as the edges of viewports.
    pub plotted: bool,
    /// How texts on it are written.
    pub letters: Letters,
}

/// How texts are written: those of a layer, or a single one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Letters {
    /// None for the usual one: Arial, or a font like it with Thai letters where a file needs them.
    pub font: Option<Font>,
    pub bold: bool,
    /// Their width: 1 as the font has them, 0.85 for the narrow ones usual in tables.
    pub width: f64,
}

impl Default for Letters {
    fn default() -> Self {
        Self { font: None, bold: false, width: 1.0 }
    }
}

impl Layer {
    pub fn new(name: impl Into<String>, color: u8, linetype: Linetype, lineweight: u16) -> Self {
        let letters = Letters::default();
        Self { name: name.into(), color, linetype, lineweight, usual_weight: false, frozen: false, off: false, plotted: true, letters }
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
    /// A region filled with solid colour or a pattern of its own.
    Fill(Fill),
    /// A filled triangle.
    Solid([DVec2; 3]),
    /// Text of one or more lines, turned by `angle`, its capital height in paper millimetres.
    Text { at: DVec2, height: f64, text: String, angle: f64, align: Align, valign: VAlign },
    Dimension(Dimension),
    /// Text at the end of a line with an arrow at `tip`, `out` paper millimetres away.
    Leader { tip: DVec2, out: DVec2, height: f64, text: String },
    /// Text with bent leaders to one point or more.
    Note(Box<Note>),
    /// Text as a file has it, with formatting of its own.
    Styled(Box<StyledText>),
    /// A polyline with a width.
    Wide(Box<WidePath>),
    /// A curve in space, for writing a graph's own curves to DXF without flattening them.
    Curve(Polyline),
    /// A block put in place.
    Insert(Insert),
    Image(Picture),
}

fn arc_points(start: f64, end: f64, n: usize) -> impl Iterator<Item = f64> {
    (0..=n).map(move |k| start + (end - start) * k as f64 / n as f64)
}

impl Shape {
    /// Upright text with its top centre at `at`.
    fn title(at: DVec2, height: f64, text: String) -> Self {
        Self::Text { at, height, text, angle: 0.0, align: Align::Center, valign: VAlign::Top }
    }

    /// Whether the shape is sized on paper: text, dimensions and notes, not the model's geometry.
    fn on_paper(&self) -> bool {
        matches!(self, Self::Text { .. } | Self::Dimension(_) | Self::Leader { .. } | Self::Note(_))
    }

    /// Dimensions, notes and what a file formatted as the lines, arrows and text they are drawn
    /// with at a plot scale; any other shape as it is. The width of `letters` decides where some
    /// texts stand.
    fn drawn_in(&self, scale: f64, letters: Letters) -> Cow<'_, [Shape]> {
        match self {
            Self::Dimension(d) => d.drawn(scale, letters).into_iter().flat_map(|d| d.parts).collect(),
            Self::Leader { tip, out, height, text } => leader_parts(*tip, *out, *height, text, scale).into(),
            Self::Note(n) => n.parts(scale, letters).into(),
            Self::Styled(t) => t.runs().into_iter().map(|r| r.shape(scale)).collect(),
            Self::Wide(w) => w.parts().into(),
            s => Cow::Borrowed(std::slice::from_ref(s)),
        }
    }

    /// How its texts are written where it says so itself, by its dimension style.
    fn own_letters(&self) -> Option<Letters> {
        if let Self::Dimension(d) = self { d.own_letters() } else { None }
    }

    /// The colour and pen of one of the shapes it is [drawn](Self::drawn_in) with, when its own are
    /// `ink` and `pen`.
    fn look_of(&self, part: &Shape, ink: Ink, pen: Pen) -> (Ink, Pen) {
        match self {
            Self::Note(n) if !matches!(part, Self::Text { .. }) => {
                let ink = if n.ink == Ink::ByLayer { ink } else { n.ink };
                (ink, Pen { lineweight: n.lineweight.or(pen.lineweight), ..pen })
            }
            _ => (ink, pen),
        }
    }

    /// The shape's outlines as point lists (`true` when closed), arcs within `tol`. Text,
    /// dimensions, notes and inserts give none; a hatch gives its boundary.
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
            Self::Fill(f) => f.loops.iter().map(|p| (p.flatten(tol), true)).collect(),
            Self::Solid(p) => vec![(p.to_vec(), true)],
            Self::Image(p) => vec![(p.outline(), true)],
            Self::Wide(w) => vec![(w.middle().flatten(tol), w.closed)],
            Self::Text { .. } | Self::Styled(_) | Self::Dimension(_) | Self::Leader { .. } | Self::Note(_) | Self::Insert(_) => Vec::new(),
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
            Self::Fill(f) => Self::Fill(Fill {
                loops: f.loops.iter().map(|p| p.moved(by)).collect(),
                lines: f.lines.into_iter().map(|l| PatternLine { base: l.base + by, ..l }).collect(),
                ..f
            }),
            Self::Solid(p) => Self::Solid(p.map(|p| p + by)),
            Self::Insert(i) => Self::Insert(Insert { at: i.at + by, ..i }),
            Self::Image(p) => Self::Image(p.placed(|p| p + by)),
            Self::Text { at, height, text, angle, align, valign } => {
                Self::Text { at: at + by, height, text, angle, align, valign }
            }
            Self::Dimension(d) => Self::Dimension(d.moved(by)),
            Self::Leader { tip, out, height, text } => Self::Leader { tip: tip + by, out, height, text },
            Self::Note(n) => Self::Note(Box::new(n.moved(by))),
            Self::Styled(t) => Self::Styled(Box::new(t.transformed(&DAffine2::from_translation(by)))),
            Self::Wide(w) => Self::Wide(Box::new(w.transformed(&DAffine2::from_translation(by)))),
            Self::Curve(c) => {
                let moved = c.translate(by.extend(0.0));
                Self::Curve(moved.unwrap_or(c))
            }
        }
    }

    /// The shape drawn `k` times bigger about the origin, text at the height it had on paper.
    fn scaled(&self, k: f64) -> Self {
        let path = |p: &Path| Path { vertices: p.vertices.iter().map(|&(p, b)| (p * k, b)).collect(), closed: p.closed };
        match self.clone() {
            Self::Line(a, b) => Self::Line(a * k, b * k),
            Self::Circle { center, radius } => Self::Circle { center: center * k, radius: radius * k },
            Self::Arc { center, radius, start, end } => Self::Arc { center: center * k, radius: radius * k, start, end },
            Self::Ellipse { center, major, ratio, start, end } => {
                Self::Ellipse { center: center * k, major: major * k, ratio, start, end }
            }
            Self::Path(p) => Self::Path(path(&p)),
            Self::Hatch(loops) => Self::Hatch(loops.iter().map(path).collect()),
            Self::Fill(f) => Self::Fill(Fill {
                loops: f.loops.iter().map(path).collect(),
                lines: f
                    .lines
                    .into_iter()
                    .map(|l| PatternLine {
                        base: l.base * k,
                        step: l.step * k,
                        dashes: l.dashes.iter().map(|d| d * k).collect(),
                        ..l
                    })
                    .collect(),
                size: f.size.map(|s| PatternSize { scale: s.scale * k, ..s }),
                ..f
            }),
            Self::Solid(p) => Self::Solid(p.map(|p| p * k)),
            Self::Insert(i) => {
                let scale = if i.on_paper { i.scale } else { i.scale * k };
                Self::Insert(Insert { at: i.at * k, scale, ..i })
            }
            Self::Image(p) => Self::Image(p.placed(|p| p * k)),
            Self::Text { at, height, text, angle, align, valign } => {
                Self::Text { at: at * k, height, text, angle, align, valign }
            }
            Self::Dimension(d) => Self::Dimension(d.scaled(k)),
            Self::Leader { tip, out, height, text } => Self::Leader { tip: tip * k, out, height, text },
            Self::Note(n) => Self::Note(Box::new(n.scaled(k))),
            Self::Styled(t) => Self::Styled(Box::new(t.transformed(&DAffine2::from_scale(DVec2::splat(k))))),
            Self::Wide(w) => Self::Wide(Box::new(w.transformed(&DAffine2::from_scale(DVec2::splat(k))))),
            Self::Curve(c) => {
                let points = c.points().iter().map(|p| *p * k).collect();
                Self::Curve(Polyline::new(points, c.is_closed()).unwrap_or(c))
            }
        }
    }

    /// Lower and upper corners, exact for arcs. Text is sized by `scale`, its width estimated.
    fn bounds(&self, scale: f64) -> Option<(DVec2, DVec2)> {
        self.bounds_in(scale, Letters::default())
    }

    /// The same for letters `stretch` times as wide as plain ones.
    fn bounds_in(&self, scale: f64, letters: Letters) -> Option<(DVec2, DVec2)> {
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
            Self::Fill(f) => f.loops.iter().for_each(add_path),
            Self::Insert(i) => {
                if let Some((lo, hi)) = i.bounds(scale) {
                    add(lo);
                    add(hi);
                }
            }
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
            Self::Text { at, height, text, angle, align, valign } => {
                let h = height * scale;
                let size = text_size(text) * h * DVec2::new(letters.stretch_of(text), 1.0);
                let x = match align {
                    Align::Left => 0.0,
                    Align::Center => -0.5 * size.x,
                    Align::Right => -size.x,
                };
                let top = match valign {
                    VAlign::Top => 0.0,
                    VAlign::Middle => 0.5 * size.y,
                    VAlign::Base => size.y,
                };
                let turn = DVec2::from_angle(*angle);
                for (x, y) in [(x, top), (x + size.x, top), (x, top - size.y), (x + size.x, top - size.y)] {
                    add(*at + turn.rotate(DVec2::new(x, y)));
                }
            }
            Self::Styled(t) => {
                if let Some((lo, hi)) = t.bounds() {
                    add(lo);
                    add(hi);
                }
            }
            Self::Dimension(_) | Self::Leader { .. } | Self::Note(_) | Self::Wide(_) => {
                let letters = self.own_letters().unwrap_or(letters);
                for (a, b) in self.drawn_in(scale, letters).iter().filter_map(|s| s.bounds_in(scale, letters)) {
                    add(a);
                    add(b);
                }
            }
            Self::Line(..) | Self::Solid(_) | Self::Curve(_) | Self::Image(_) => {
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
    pub ink: Ink,
    /// Its own line type and weight, when it has them.
    pub pen: Pen,
    /// The plot scale its paper sizes are for, where that is not the drawing's: views drawn for
    /// different scales can lie in one model.
    pub scale: Option<f64>,
    /// How its texts are written, where that is not the way of its layer.
    pub letters: Option<Letters>,
}

impl Entity {
    /// In its layer's colour, at the drawing's plot scale.
    pub fn new(layer: usize, shape: Shape) -> Self {
        Self { layer, shape, ink: Ink::ByLayer, pen: Pen::default(), scale: None, letters: None }
    }
}

/// Flat geometry at real size on named layers.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Drawing {
    pub layers: Vec<Layer>,
    pub entities: Vec<Entity>,
    /// Model millimetres per paper millimetre (50 for 1:50); zero picks one that fits A3.
    pub plot_scale: f64,
    /// The view it was drawn with, by which points of the model find their place on it; none
    /// for a sheet of several views.
    pub frame: Option<ViewFrame>,
    /// Where its geometry ends across (x) and up (y), for ends that slanted views show as they
    /// are. Sizes between two that are equally deep are the model's.
    pub square_ends: [Vec<SquareEnd>; 2],
    /// The sheet of paper drawn round it: lower left corner, and its size on paper.
    pub page: Option<(DVec2, DVec2)>,
    /// Sheets of paper that show the drawing through viewports.
    pub layouts: Vec<Layout>,
    /// How the sheet of a file is plotted, for a drawing that is what lies on one.
    pub plotting: Option<Arc<Plotting>>,
    /// The dimension styles of the file it was read from, for new dimensions to use.
    pub dim_styles: Arc<Vec<CadStyle>>,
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
        self.entities.push(Entity::new(layer, shape));
    }

    /// The drawing moved by `by`.
    pub fn at(&self, by: DVec2) -> Self {
        let mut out = Self { plot_scale: self.plot_scale, ..Self::default() };
        out.add_moved(self, by);
        out
    }

    /// Lower and upper corners of everything drawn.
    pub fn bounds(&self) -> Option<(DVec2, DVec2)> {
        let scale = if self.plot_scale > 0.0 { self.plot_scale } else { self.auto_scale() };
        self.bounds_at(scale, |_| true)
    }

    fn bounds_at(&self, scale: f64, keep: impl Fn(&Shape) -> bool) -> Option<(DVec2, DVec2)> {
        // What doesn't show takes no room.
        let shows = |e: &Entity| {
            let hidden = |l: &Layer| l.frozen || (l.off && !matches!(e.shape, Shape::Insert(_)));
            !self.layers.get(e.layer).is_some_and(hidden)
        };
        self.entities
            .iter()
            .filter(|e| keep(&e.shape) && shows(e))
            .filter_map(|e| e.shape.bounds_in(e.scale.unwrap_or(scale), self.letters_of(e)))
            .reduce(|(lo, hi), (a, b)| (lo.min(a), hi.max(b)))
    }

    /// How the texts of an entity are written: its own way, or that of its layer.
    pub fn letters_of(&self, e: &Entity) -> Letters {
        e.letters.unwrap_or_else(|| self.layers.get(e.layer).map_or_else(Letters::default, |l| l.letters))
    }

    /// The letters an entity must have of its own to look the same on the layer `onto`.
    fn letters_on(&self, e: &Entity, onto: &Layer) -> Option<Letters> {
        Some(self.letters_of(e)).filter(|own| e.shape.on_paper() && *own != onto.letters)
    }

    /// Corners of the geometry alone, without text, dimensions and notes.
    fn geometry_bounds(&self) -> Option<(DVec2, DVec2)> {
        self.bounds_at(1.0, |s| !s.on_paper())
    }

    /// The first usual scale at which the geometry, dimensions and notes fit an A3 sheet with
    /// margins.
    fn auto_scale(&self) -> f64 {
        let need = |scale: f64| {
            let (lo, hi) = self.bounds_at(scale, |s| !matches!(s, Shape::Text { .. }))?;
            let size = hi - lo;
            Some((size.max_element() / 380.0).max(size.min_element() / 260.0)).filter(|n| *n > 0.0)
        };
        let from = self.geometry_bounds().map_or(1.0, |(lo, hi)| (hi - lo).max_element() / 380.0);
        let mut scale = match need(if from > 0.0 { standard_scale(from) } else { 1.0 }) {
            Some(n) => standard_scale(n),
            None => return 1.0,
        };
        // Dimensions keep their size on paper, so they grow with the scale.
        for _ in 0..12 {
            match need(scale) {
                Some(n) if n > scale * (1.0 + 1e-9) => scale = standard_scale(n),
                _ => break,
            }
        }
        scale
    }

    /// The plot scale the drawing is written with.
    pub fn resolved_scale(&self) -> f64 {
        if self.plot_scale > 0.0 { self.plot_scale } else { self.auto_scale() }
    }

    fn add_moved(&mut self, other: &Drawing, by: DVec2) {
        let map: Vec<usize> = other.layers.iter().map(|l| self.layer(l.clone())).collect();
        for e in &other.entities {
            let shape = if by == DVec2::ZERO { e.shape.clone() } else { e.shape.moved(by) };
            let layer = map[e.layer];
            self.entities.push(Entity { layer, shape, letters: other.letters_on(e, &self.layers[layer]), ..*e });
        }
        for l in &other.layouts {
            let mut l = l.clone();
            l.viewports.iter_mut().for_each(|v| v.look_at += by);
            self.layouts.push(l);
        }
        for (k, ends) in other.square_ends.iter().enumerate() {
            self.square_ends[k].extend(ends.iter().map(|e| e.moved(by[k])));
        }
    }

    /// Whether the drawing only holds finite, writable numbers.
    pub fn check(&self) -> Result<()> {
        let finite = self
            .entities
            .iter()
            .all(|e| e.shape.bounds(1.0).is_none_or(|(lo, hi)| lo.is_finite() && hi.is_finite()));
        if finite && self.layouts_are_sound() { Ok(()) } else { Err(CoreError::NonFiniteCoordinate { context: "drawing" }) }
    }

    /// What to show on screen: arcs as chords, hatches as their lines, letters and arrowheads
    /// filled, blocks as what they show. A drawing with sheets shows those, side by side.
    pub fn display(&self) -> Display {
        if !self.layouts.is_empty() {
            return self.shown().display();
        }
        let mut out = Display::default();
        let Some((lo, hi)) = self.bounds() else { return out };
        let tol = 2e-4 * (hi - lo).length();
        let usual = self.resolved_scale();
        let flat = self.flat();
        for e in &flat.entities {
            let scale = e.scale.unwrap_or(usual);
            let letters = flat.letters_of(e);
            let parts = e.shape.drawn_in(scale, letters);
            // Triangles of a drawing's own can lie under other things, so only arrowheads are filled.
            let own = matches!(parts, Cow::Borrowed(_));
            for shape in parts.iter() {
                let mut pieces = |lines: Vec<(DVec2, DVec2)>| out.lines.extend(lines.into_iter().map(|(a, b)| (vec![a, b], false)));
                match shape {
                    Shape::Hatch(loops) => pieces(hatch_lines(loops, HATCH_SPACING * scale, tol)),
                    Shape::Fill(f) if !f.is_solid() => pieces(f.pattern(tol)),
                    Shape::Text { at, height, text, angle, align, valign } => {
                        let turn = DVec2::from_angle(*angle) * height * scale;
                        let (mut corners, triangles) = glyphs::solid(text, *align, *valign, letters);
                        corners.iter_mut().for_each(|p| *p = *at + turn.rotate(*p));
                        out.solids.push((corners, triangles));
                    }
                    Shape::Solid(p) if !own => out.solids.push((p.to_vec(), vec![[0, 1, 2]])),
                    s => out.lines.extend(s.outlines(tol)),
                }
            }
        }
        out
    }
}

/// A drawing as the preview shows it.
#[derive(Debug, Clone, Default)]
pub struct Display {
    /// Points to join up, and whether the last is joined to the first.
    pub lines: Vec<(Vec<DVec2>, bool)>,
    /// Texts and arrowheads, each as corners and the triangles between them.
    pub solids: Vec<Solid>,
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
mod annotate_tests;
#[cfg(test)]
mod block_tests;
#[cfg(test)]
mod cad_dims_tests;
#[cfg(test)]
mod equipment_list_tests;
#[cfg(test)]
mod font_tests;
#[cfg(test)]
mod image_tests;
#[cfg(test)]
mod layout_tests;
#[cfg(test)]
mod template_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod xref_tests;
