//! The template of a sheet: a frame with a column down its right side that holds everything a sheet
//! says about itself, and the room left for drawings.
//!
//! The frame and the boxes are one block, whose texts are attributes: in a CAD program a double
//! click on the block lists them for editing. An attribute is a single line, so longer texts take
//! several (`TITLE`, `TITLE_2`). Notes, the legend and the revision table are plain text and lines
//! on top of the block, which are edited where they stand.

use std::sync::Arc;

use glam::DVec2;

use super::annotate::SMALLEST;
use super::sheet::rectangle;
use super::table::{Cell, Column, LEAST_TEXT, Laid, Table, check_letters, place, text, text_layer, too_long, write};
use super::text::{Fit, LINE_PITCH, Set, fit, line_width};
use super::{Align, AttributeDef, Block, Drawing, Insert, Layer, Letters, Linetype, Paper, Shape, VAlign, bad, tidy};
use crate::error::Result;

/// What the column can hold, in the usual order from top to bottom.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Section {
    Logo,
    Company,
    Client,
    Project,
    Fields,
    Notes,
    Legend,
    KeyPlan,
    Revisions,
    Status,
    Title,
    People,
    Scale,
    Number,
    /// Empty paper that takes the height the others leave.
    Space,
    /// One of [`SideBlock::rows`].
    Row(usize),
}

impl Section {
    /// Those with a place of their own in the usual order.
    pub const ALL: [Self; 14] = [
        Self::Logo,
        Self::Company,
        Self::Client,
        Self::Project,
        Self::Fields,
        Self::Notes,
        Self::Legend,
        Self::KeyPlan,
        Self::Revisions,
        Self::Status,
        Self::Title,
        Self::People,
        Self::Scale,
        Self::Number,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Logo => "logo",
            Self::Company => "company",
            Self::Client => "client",
            Self::Project => "project",
            Self::Fields => "fields",
            Self::Notes => "notes",
            Self::Legend => "legend",
            Self::KeyPlan => "key_plan",
            Self::Revisions => "revisions",
            Self::Status => "status",
            Self::Title => "title",
            Self::People => "people",
            Self::Scale => "scale",
            Self::Number => "number",
            Self::Space => "space",
            Self::Row(_) => "row",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        let name = name.trim().to_ascii_lowercase().replace([' ', '-'], "_");
        Self::ALL.into_iter().chain([Self::Space]).find(|s| s.name() == name)
    }
}

/// A box the user made up, one or more of them side by side in a row.
#[derive(Debug, Clone, PartialEq)]
pub struct Labelled {
    pub label: String,
    pub value: String,
    /// The value beside its label instead of under it. A row is one or the other.
    pub beside: bool,
}

/// Where a key plan goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KeyPlanAt {
    /// In a box of the column.
    Column,
    /// In a corner of the drawing area, its name under it.
    Corner { top: bool, right: bool },
}

impl KeyPlanAt {
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name.trim().to_ascii_lowercase().replace([' ', '-'], "_").as_str() {
            "column" => Self::Column,
            "top_left" => Self::Corner { top: true, right: false },
            "top_right" => Self::Corner { top: true, right: true },
            "bottom_left" => Self::Corner { top: false, right: false },
            "bottom_right" => Self::Corner { top: false, right: true },
            _ => return None,
        })
    }
}

/// The words over the boxes, by the name each is changed with.
const LABELS: [(&str, &str); 15] = [
    ("client", "CLIENT"),
    ("project", "PROJECT"),
    ("notes", "GENERAL NOTES"),
    ("key_plan", "KEY PLAN"),
    ("revisions", ""),
    ("title", "DRAWING TITLE"),
    ("drawn_by", "DRAWN BY"),
    ("checked_by", "CHECKED BY"),
    ("approved_by", "APPROVED BY"),
    ("scale", "SCALE"),
    ("paper", "PAPER"),
    ("date", "DATE"),
    ("number", "DRAWING NO."),
    ("sheet", "SHEET"),
    ("revision", "REV."),
];

/// A sheet's template: sizes in paper millimetres, and what it says. `<PAPER>` in any text becomes
/// the paper's name; `<SCALE>` and `<SHEET>` stay for [`super::Layout::new`] to fill in, with room
/// for `AS SHOWN`, what a sheet of several scales says, and for a short name.
#[derive(Debug, Clone, PartialEq)]
pub struct SideBlock {
    pub paper: Paper,
    /// From the paper's edge to the frame; the left one apart, for filing.
    pub margin: f64,
    pub left_margin: f64,
    /// Width of the column.
    pub width: f64,
    pub sections: Vec<Section>,
    /// The section that takes the height the others leave.
    pub free_room: Option<Section>,
    pub logos: Vec<Drawing>,
    pub logo_height: f64,
    /// The name on the first line, then the address.
    pub company: String,
    pub client: String,
    pub project: String,
    /// More rows of boxes, all in one section.
    pub fields: Vec<Vec<Labelled>>,
    /// The same as sections of their own.
    pub rows: Vec<Vec<Labelled>>,
    pub notes: Vec<String>,
    pub notes_height: f64,
    /// Legends and other tables, one under the other.
    pub legends: Vec<Drawing>,
    /// Room kept over them for a legend that is put on the finished sheet; zero for none.
    pub legend_height: f64,
    pub key_plan_at: KeyPlanAt,
    /// Of a key plan in a corner; in the column it is as wide as that.
    pub key_plan_width: f64,
    /// Zero for no key plan.
    pub key_plan_height: f64,
    /// Headings of the revision table, then its rows, oldest first.
    pub revision_headings: Vec<String>,
    pub revisions: Vec<Vec<String>>,
    /// Rows the table has at least, the empty ones to fill in later.
    pub revision_rows: usize,
    /// The newest revision over the older ones, with the headings at the bottom.
    pub newest_on_top: bool,
    pub status: String,
    /// Thickness of the lines round the sheet, in 1/100 mm.
    pub frame_lineweight: u16,
    /// Colour index of the status stamp.
    pub status_color: u8,
    pub title: String,
    pub drawn_by: String,
    pub checked_by: String,
    pub approved_by: String,
    pub scale: String,
    pub date: String,
    pub number: String,
    pub sheet: String,
    /// Empty for that of the newest revision.
    pub revision: String,
    /// Other words over the boxes, by the names of [`LABELS`].
    pub labels: Vec<(String, String)>,
    pub watermark: Option<Drawing>,
    /// Texts of the boxes in their middle.
    pub centered: bool,
    /// Double lines round the sheet and the stamp.
    pub double_frame: bool,
    /// Of the lines between the boxes, in hundredths of a millimetre.
    pub lineweight: u16,
    /// How it is written, and its labels and headings where that is another way.
    pub letters: Letters,
    pub heading: Option<Letters>,
    /// Capital heights of some of its texts, by the names of [`HEIGHTS`] or the label of a box of the
    /// user's own. Those are written exactly so, and refused where they don't fit.
    pub heights: Vec<(String, f64)>,
    /// The same for all the others, at their usual heights, instead of making them smaller to fit.
    pub exact: bool,
}

/// The texts whose heights can be set.
const HEIGHTS: [&str; 22] = [
    "labels", "headings", "company", "address", "client", "project", "title", "drawn_by", "checked_by", "approved_by", "scale",
    "paper", "date", "number", "sheet", "revision", "notes", "revisions", "revision_headings", "key_plan", "status", "fields",
];

/// A name as people write it: `Drawn by` is `drawn_by`.
fn plain_name(name: &str) -> String {
    name.trim().to_lowercase().replace([' ', '-'], "_")
}

/// A template drawn, and the rectangles left for viewports: lower left corner and size.
#[derive(Debug, Clone, PartialEq)]
pub struct Template {
    pub drawing: Drawing,
    pub area: (DVec2, DVec2),
    pub key_plan: Option<(DVec2, DVec2)>,
    /// The room kept for a legend: its upper left corner, and its size.
    pub legend: Option<(DVec2, DVec2)>,
}

impl Default for SideBlock {
    fn default() -> Self {
        let none = String::new;
        Self {
            paper: Paper { name: "A3".into(), size: DVec2::new(420.0, 297.0) },
            margin: 10.0,
            left_margin: 10.0,
            width: 60.0,
            sections: Section::ALL.to_vec(),
            free_room: None,
            logos: Vec::new(),
            logo_height: 16.0,
            company: none(),
            client: none(),
            project: none(),
            fields: Vec::new(),
            rows: Vec::new(),
            notes: Vec::new(),
            notes_height: 2.0,
            legends: Vec::new(),
            legend_height: 0.0,
            key_plan_at: KeyPlanAt::Column,
            key_plan_width: 75.0,
            key_plan_height: 0.0,
            revision_headings: ["REV.", "DATE", "DESCRIPTION", "BY"].map(String::from).to_vec(),
            revisions: Vec::new(),
            revision_rows: 3,
            newest_on_top: true,
            status: none(),
            frame_lineweight: 70,
            status_color: 1,
            title: none(),
            drawn_by: none(),
            checked_by: none(),
            approved_by: none(),
            scale: "<SCALE>".into(),
            date: none(),
            number: none(),
            sheet: none(),
            revision: none(),
            labels: Vec::new(),
            watermark: None,
            centered: false,
            double_frame: false,
            lineweight: 25,
            letters: Letters::default(),
            heading: None,
            heights: Vec::new(),
            exact: false,
        }
    }
}

/// What stands for the signs a sheet fills in while the room for them is worked out, each in one
/// piece: `<SCALE>` is as wide as `AS SHOWN`, `<SHEET>` as a short name such as `A-101`.
const ROOM_FOR: [(&str, &str); 2] = [("<SCALE>", "AS_SHOWN"), ("<SHEET>", "A_101")];

/// Clear space beside what is in the column.
const INSET: f64 = 2.0;
/// Down a box: clear space, its label, clear space, the text, clear space.
const OVER_LABEL: f64 = 1.5;
const LABEL: f64 = 1.8;
const UNDER_LABEL: f64 = 1.7;
const UNDER_TEXT: f64 = 2.0;
/// Between the company's name and its address.
const UNDER_NAME: f64 = 2.2;
/// The smallest a label is written.
const LEAST_LABEL: f64 = 1.2;

/// Between a label and what is right of it.
const LABEL_CLEAR: f64 = 1.5;
/// Headings of notes and the key plan, as big as a legend's title.
const HEADING: f64 = 2.2;

/// Clear space over and under the text of a row with labels beside it.
const BESIDE_PAD: f64 = 1.4;
/// Where texts beside labels start, in widths of the box, so those of several rows line up.
const BESIDE: f64 = 0.4;
/// Between the two lines of a double frame.
const DOUBLE: f64 = 1.0;

/// A text to go in a box.
struct Field {
    tag: String,
    label: String,
    text: String,
    /// Part of the row's width.
    share: f64,
    /// The capital height wanted, and the smallest that will do.
    height: f64,
    least: f64,
    lines: usize,
    bold: bool,
    beside: bool,
}

/// A box with its label and text, ready to be drawn.
struct Filled {
    tag: String,
    label: Set,
    set: Set,
    /// The capital height wanted for it.
    height: f64,
    /// From the row's left end.
    left: f64,
    width: f64,
    bold: bool,
    /// Where the text starts when it is beside its label, from the box's left side.
    beside: Option<f64>,
}

/// What a section shows, once it is known how much room that takes.
enum Part {
    Logos,
    Company(Set, Option<Set>),
    /// Rows of boxes side by side.
    Boxes(Vec<Vec<Filled>>),
    Notes(Vec<Set>, f64),
    /// How far each legend stands in from the column's edges, and its corners.
    Legends(Vec<(f64, DVec2, DVec2)>),
    KeyPlan,
    Revisions(Box<Laid>),
    Status(Set),
    Space,
}

/// The capital height the first lines of a row of boxes have room for: they stand on one line.
fn first_line(row: &[Filled]) -> f64 {
    row.iter().map(|f| f.height).fold(0.0, f64::max)
}

/// The height a row of boxes takes, `head` from its top to its text.
fn row_height(row: &[Filled], head: f64) -> f64 {
    if row.iter().any(|f| f.beside.is_some()) {
        return row.iter().map(|f| f.set.size().y).fold(0.0, f64::max) + 2.0 * BESIDE_PAD;
    }
    let more = row.iter().map(|f| f.set.size().y - f.set.height).fold(0.0, f64::max);
    head + first_line(row) + more + UNDER_TEXT
}

/// A name for the attribute of a box the user named: letters and digits of its label.
fn tag_of(label: &str) -> String {
    let words: Vec<String> = label
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|w| !w.is_empty())
        .map(str::to_ascii_uppercase)
        .collect();
    if words.is_empty() { "FIELD".into() } else { words.join("_") }
}

impl SideBlock {
    /// Draw the template.
    pub fn draw(&self) -> Result<Template> {
        self.check()?;
        let lo = DVec2::new(self.left_margin, self.margin);
        let hi = self.paper.size - DVec2::splat(self.margin);
        let left = hi.x - self.width;
        let (head, under_heading) = (self.under(self.label_height()), self.under(self.heading_height()));
        let usual = self.asked("notes").unwrap_or(self.notes_height);
        let may_shrink = !self.exact && self.asked("notes").is_none();
        let mut parts = self.parts(usual)?;
        let tall = |parts: &[(Section, f64, Part)]| parts.iter().map(|p| p.1).sum::<f64>();
        // Notes give way first when the column is too full.
        let mut smaller = usual;
        while may_shrink && tall(&parts) > hi.y - lo.y + 1e-6 && smaller - 0.1 >= LEAST_TEXT - 1e-9 {
            smaller -= 0.1;
            parts = self.parts(smaller)?;
        }
        let spare = hi.y - lo.y - tall(&parts);
        if spare < -1e-6 {
            let list: Vec<String> = parts.iter().map(|(s, h, _)| format!("{} {}", self.name_of(*s), h.ceil())).collect();
            return Err(bad(format!(
                "the title block's column needs {} mm of height, and {} paper has {}: {}. Shorten the longest, leave a section out, or make the column wider (`width_mm`) or the paper bigger",
                tall(&parts).ceil(),
                self.paper.name,
                tidy(hi.y - lo.y),
                list.join(", ")
            )));
        }
        if let Some(p) = parts.iter_mut().find(|p| Some(p.0) == self.free()) {
            p.1 += spare;
        }

        let mut block = Boxes::new(self);
        let mut out = Drawing { plot_scale: 1.0, page: Some((DVec2::ZERO, self.paper.size)), ..Drawing::default() };
        if let Some(mark) = &self.watermark {
            self.put_watermark(&mut out, mark, (lo, DVec2::new(left, hi.y)))?;
        }
        let mut inner = block.border;
        if self.double_frame {
            block.drawing.push(block.border, rectangle(lo - DOUBLE, hi + DOUBLE));
            inner = block.thin;
        }
        block.drawing.push(inner, rectangle(lo, hi));
        block.drawing.push(inner, Shape::Line(DVec2::new(left, lo.y), DVec2::new(left, hi.y)));
        let mut over = Drawing { plot_scale: 1.0, ..Drawing::default() };
        text_layer(&mut over, self.letters(false));
        let mut key_plan = self.corner_plan(&mut block, (lo, DVec2::new(left, hi.y)))?;
        let mut legend_room = None;
        let hi_x = hi.x;
        let mut y = hi.y;
        for (i, (_, height, part)) in parts.iter().enumerate() {
            if *height < 1e-6 {
                continue;
            }
            if i > 0 {
                block.rule(DVec2::new(left, y), DVec2::new(hi.x, y));
            }
            let top = DVec2::new(left, y);
            match part {
                Part::Logos => {
                    let wide = self.width / self.logos.len() as f64;
                    for (k, logo) in self.logos.iter().enumerate() {
                        let middle = top + DVec2::new((k as f64 + 0.5) * wide, -0.5 * height);
                        place(&mut block.drawing, logo, middle, DVec2::new(wide - 2.0 * INSET, self.logo_height), true)?;
                    }
                }
                Part::Company(name, address) => {
                    let mut at = top + DVec2::new(self.anchor(self.width), -INSET - name.height);
                    block.lines("COMPANY", "Company", name, at, (self.align(), true));
                    at.y -= name.size().y - name.height;
                    if let Some(a) = address {
                        at.y -= UNDER_NAME + a.height;
                        block.lines("ADDRESS", "Address", a, at, (self.align(), false));
                    }
                }
                Part::Boxes(rows) => {
                    let mut at = top;
                    for (r, row) in rows.iter().enumerate() {
                        if r > 0 {
                            block.rule(at, DVec2::new(hi_x, at.y));
                        }
                        let bottom = if r + 1 == rows.len() { y - height } else { at.y - row_height(row, head) };
                        for f in row {
                            let corner = DVec2::new(left + f.left, at.y);
                            if f.left > 0.0 {
                                block.rule(corner, DVec2::new(corner.x, bottom));
                            }
                            let prompt = f.label.lines.concat();
                            if let Some(x) = f.beside {
                                let line = corner - DVec2::new(0.0, BESIDE_PAD + f.height);
                                let label = text(line + DVec2::new(INSET, 0.0), &f.label, Align::Left, VAlign::Base);
                                write(&mut block.drawing, block.heading[0], label);
                                block.lines(&f.tag, &prompt, &f.set, line + DVec2::new(x, 0.0), (Align::Left, f.bold));
                                continue;
                            }
                            let x = self.anchor(f.width);
                            block.label(corner + DVec2::new(x, -OVER_LABEL), &f.label, (self.align(), false));
                            let line = corner + DVec2::new(x, -head - first_line(row));
                            block.lines(&f.tag, &prompt, &f.set, line, (self.align(), f.bold));
                        }
                        at.y = bottom;
                    }
                }
                Part::Notes(notes, indent) => {
                    self.put_heading(&mut block, "notes", top)?;
                    let mut at = top + DVec2::new(INSET, -under_heading);
                    for (k, note) in notes.iter().enumerate() {
                        if *indent > 0.0 {
                            let number = Set { lines: vec![format!("{}.", k + 1)], height: note.height };
                            write(&mut over, self.letters(false), text(at, &number, Align::Left, VAlign::Top));
                        }
                        write(&mut over, self.letters(false), text(at + DVec2::new(*indent, 0.0), note, Align::Left, VAlign::Top));
                        at.y -= note.size().y + note.height;
                    }
                }
                Part::Legends(places) => {
                    let mut at = top;
                    if self.legend_height > 0.0 {
                        let tall = if places.is_empty() { *height } else { self.legend_height };
                        legend_room = Some((top, DVec2::new(self.width, tall)));
                        at.y -= tall;
                        if !places.is_empty() {
                            block.rule(at, DVec2::new(hi_x, at.y));
                        }
                    }
                    for (k, (legend, &(inset, lo, hi))) in self.legends.iter().zip(places).enumerate() {
                        let scale = legend.resolved_scale();
                        let mut legend = legend.clone();
                        legend.entities.iter_mut().for_each(|e| _ = e.scale.get_or_insert(scale));
                        if inset == 0.0 {
                            // As wide as the column, whose lines are its frame.
                            legend.entities.retain(|e| !is_frame(&e.shape, lo, hi));
                            if k > 0 {
                                block.rule(at, DVec2::new(hi_x, at.y));
                            }
                        }
                        over.add_moved(&legend, at + DVec2::new(inset, -inset) - DVec2::new(lo.x, hi.y));
                        at.y -= hi.y - lo.y + 2.0 * inset;
                    }
                    if places.last().is_some_and(|p| p.0 == 0.0) && at.y > y - height + 1e-6 {
                        block.rule(at, DVec2::new(hi_x, at.y));
                    }
                }
                Part::KeyPlan => {
                    self.put_heading(&mut block, "key_plan", top)?;
                    let size = DVec2::new(self.width - 2.0 * INSET, height - under_heading - INSET);
                    key_plan = Some((DVec2::new(left + INSET, y - height + INSET), size));
                }
                Part::Revisions(table) => {
                    // An empty strip over a table that grows upwards, under one that grows downwards.
                    let gap = if self.newest_on_top { height - table.size.y } else { 0.0 };
                    if gap > 1e-6 {
                        block.rule(top - DVec2::new(0.0, gap), DVec2::new(hi.x, y - gap));
                    } else if height - table.size.y > 1e-6 {
                        let bottom = y - table.size.y;
                        block.rule(DVec2::new(left, bottom), DVec2::new(hi.x, bottom));
                    }
                    over.add_moved(&table.drawing, top - DVec2::new(0.0, gap));
                }
                Part::Status(set) => {
                    let frame = DVec2::new(self.width - 2.0 * INSET, set.size().y + 2.0 * STAMP_PAD);
                    let middle = top + DVec2::new(0.5 * self.width, -0.5 * height);
                    block.drawing.push(block.status, rectangle(middle - 0.5 * frame, middle + 0.5 * frame));
                    if self.double_frame {
                        let inside = 0.5 * frame - DOUBLE;
                        block.drawing.push(block.status, rectangle(middle - inside, middle + inside));
                    }
                    block.stamp(set, middle);
                }
                Part::Space => {}
            }
            y -= height;
        }
        block.insert(&format!("TITLE-BLOCK-{}", self.paper.name), &mut out);
        out.add_moved(&over, DVec2::ZERO);
        Ok(Template { drawing: out, area: (lo, DVec2::new(left, hi.y) - lo), key_plan, legend: legend_room })
    }

    fn check(&self) -> Result<()> {
        let inner = self.paper.size - DVec2::new(self.left_margin + self.margin, 2.0 * self.margin);
        for (what, v) in [("margin_mm", self.margin), ("left_margin_mm", self.left_margin)] {
            if !(0.0..=100.0).contains(&v) {
                return Err(bad(format!("{what} must be from 0 to 100, got {v}")));
            }
        }
        if self.double_frame && self.margin.min(self.left_margin) < DOUBLE + 1.0 {
            return Err(bad(format!("the outer line of a double frame needs margins of {} mm at least", tidy(DOUBLE + 1.0))));
        }
        check_letters(self.letters.width)?;
        if !(self.width >= 40.0 && self.width <= 0.6 * inner.x) {
            return Err(bad(format!(
                "the column can be 40 to {} mm wide on {} paper, got {}",
                (0.6 * inner.x).floor(),
                self.paper.name,
                self.width
            )));
        }
        if let KeyPlanAt::Corner { .. } = self.key_plan_at
            && self.key_plan_height > 0.0
        {
            let room = inner - DVec2::new(self.width, 0.0) - 2.0 * CORNER - DVec2::new(0.0, UNDER_PLAN + self.caption_height());
            if self.key_plan_width < 10.0 || self.key_plan_width > room.x || self.key_plan_height > room.y {
                return Err(bad(format!(
                    "a key plan in the corner can be 10 to {} mm wide and up to {} high here, got {} x {}",
                    room.x.floor(),
                    room.y.floor(),
                    self.key_plan_width,
                    self.key_plan_height
                )));
            }
        }
        for (what, v, range) in [
            ("logo_height_mm", self.logo_height, 3.0..=200.0),
            ("notes_text_height_mm", self.notes_height, SMALLEST..=10.0),
            ("key_plan_height_mm", self.key_plan_height, 0.0..=1000.0),
            ("legend_height_mm", self.legend_height, 0.0..=1000.0),
        ] {
            if !range.contains(&v) {
                return Err(bad(format!("{what} must be from {} to {}, got {v}", range.start(), range.end())));
            }
        }
        if self.revision_rows > 100 || self.revisions.len() > 100 {
            return Err(bad("a revision table can have at most 100 rows"));
        }
        for (i, s) in self.sections.iter().enumerate() {
            if self.sections[..i].contains(s) {
                return Err(bad(format!("the section `{}` is listed twice", self.name_of(*s))));
            }
        }
        for (name, _) in &self.labels {
            if !LABELS.iter().any(|l| l.0 == name) {
                let names: Vec<&str> = LABELS.iter().map(|l| l.0).collect();
                return Err(bad(format!("there is no box named `{name}` to give another label; use {}", names.join(", "))));
            }
        }
        for (name, height) in &self.heights {
            let own = || self.rows.iter().chain(&self.fields).flatten().any(|b| plain_name(&b.label) == *name);
            if !HEIGHTS.contains(&name.as_str()) && !own() {
                return Err(bad(format!(
                    "there is no text named `{name}` in the title block to give a height; use {}, or the label of a box of your own",
                    HEIGHTS.join(", ")
                )));
            }
            if !(SMALLEST..=20.0).contains(height) {
                return Err(bad(format!("the height of `{name}` must be from {SMALLEST} to 20 mm, got {height}")));
            }
        }
        if let Some(s) = self.free_room.filter(|s| !self.shown(*s)) {
            return Err(bad(format!(
                "`{}` can't take the free room, as it is not on the sheet: it is empty or not among the sections",
                self.name_of(s)
            )));
        }
        Ok(())
    }

    /// The height asked for a text.
    fn asked(&self, name: &str) -> Option<f64> {
        let name = plain_name(name);
        self.heights.iter().find(|h| h.0 == name).map(|h| h.1)
    }

    /// The height of a text, and the smallest it may get to fit.
    fn height(&self, name: &str, usual: f64, least: f64) -> (f64, f64) {
        match self.asked(name) {
            Some(h) => (h, h),
            None => (usual, if self.exact { usual } else { least }),
        }
    }

    fn label_height(&self) -> f64 {
        self.asked("labels").unwrap_or(LABEL)
    }

    fn heading_height(&self) -> f64 {
        self.asked("headings").unwrap_or(HEADING)
    }

    fn caption_height(&self) -> f64 {
        self.asked("key_plan").unwrap_or(CAPTION)
    }

    /// From the top of a box to what is under its label, and of a section to what is under its heading.
    fn under(&self, words: f64) -> f64 {
        OVER_LABEL + words + UNDER_LABEL
    }

    /// Set the words over a box.
    fn set_label(&self, label: &str, height: f64, width: f64, letters: Letters, asked: bool) -> Result<Set> {
        let least = if asked || self.exact { height } else { LEAST_LABEL };
        let room = Fit { width: width - INSET - LABEL_CLEAR, height, least, lines: 1, stretch: letters.stretch_of(label) };
        fit(label, room).ok_or_else(|| too_long("a label", label, room))
    }

    fn letters(&self, bold: bool) -> Letters {
        Letters { bold: bold || self.letters.bold, ..self.letters }
    }

    /// The letters of labels and headings.
    fn heading(&self, bold: bool) -> Letters {
        let own = self.heading.unwrap_or(self.letters);
        Letters { bold: bold || own.bold, ..own }
    }

    fn align(&self) -> Align {
        if self.centered { Align::Center } else { Align::Left }
    }

    /// Where the texts of a box this wide stand, from its left side.
    fn anchor(&self, width: f64) -> f64 {
        if self.centered { 0.5 * width } else { INSET }
    }

    /// What to call a section in messages: rows by their first label.
    fn name_of(&self, s: Section) -> String {
        match s {
            Section::Row(i) => match self.rows.get(i).and_then(|r| r.first()) {
                Some(b) if !b.label.is_empty() => format!("\"{}\"", b.label),
                _ => "a row".into(),
            },
            s => s.name().into(),
        }
    }

    /// Whether a section is on the sheet. Boxes stay when empty, to fill in later.
    fn shown(&self, s: Section) -> bool {
        self.sections.contains(&s)
            && match s {
                Section::Logo => !self.logos.is_empty(),
                Section::Company => !self.company.trim().is_empty(),
                Section::Fields => !self.fields.is_empty(),
                Section::Notes => self.notes.iter().any(|n| !n.trim().is_empty()),
                Section::Legend => !self.legends.is_empty() || self.legend_height > 0.0,
                Section::KeyPlan => self.key_plan_height > 0.0 && self.key_plan_at == KeyPlanAt::Column,
                Section::Revisions => self.revision_rows > 0 || !self.revisions.is_empty(),
                Section::Status => !self.status.trim().is_empty(),
                _ => true,
            }
    }

    /// The section that takes what height is left: as asked, else one that looks right with it.
    fn free(&self) -> Option<Section> {
        let usual = [Section::Space, Section::Notes, Section::Legend, Section::KeyPlan, Section::Title, Section::Project];
        self.free_room
            .or_else(|| usual.into_iter().find(|s| self.shown(*s)))
            .or_else(|| self.sections.iter().copied().find(|s| self.shown(*s)))
    }

    fn filled_in(&self, text: &str) -> String {
        text.replace("<PAPER>", &self.paper.name)
    }

    fn label_text(&self, name: &str) -> &str {
        let usual = LABELS.iter().find(|l| l.0 == name).map_or("", |l| l.1);
        self.labels.iter().find(|l| l.0 == name).map_or(usual, |l| &l.1)
    }

    /// The heading of a section over the whole width.
    fn put_heading(&self, block: &mut Boxes, name: &str, top: DVec2) -> Result<()> {
        let set = self.set_label(self.label_text(name), self.heading_height(), self.width, self.heading(true), self.asked("headings").is_some())?;
        block.label(top + DVec2::new(self.anchor(self.width), -OVER_LABEL), &set, (self.align(), true));
        Ok(())
    }

    /// The place of a key plan in a corner of the drawing area, whose name is written under it.
    fn corner_plan(&self, block: &mut Boxes, (lo, hi): (DVec2, DVec2)) -> Result<Option<(DVec2, DVec2)>> {
        let KeyPlanAt::Corner { top, right } = self.key_plan_at else { return Ok(None) };
        if self.key_plan_height == 0.0 {
            return Ok(None);
        }
        let size = DVec2::new(self.key_plan_width, self.key_plan_height);
        let under = UNDER_PLAN + self.caption_height();
        let at = DVec2::new(
            if right { hi.x - CORNER - size.x } else { lo.x + CORNER },
            if top { hi.y - CORNER - size.y } else { lo.y + CORNER + under },
        );
        let caption = self.set_label(self.label_text("key_plan"), self.caption_height(), size.x, self.heading(false), self.asked("key_plan").is_some())?;
        block.label(at + DVec2::new(0.5 * size.x, -UNDER_PLAN), &caption, (Align::Center, false));
        Ok(Some((at, size)))
    }

    /// The sections shown, from the top, each with the height it needs.
    fn parts(&self, notes_height: f64) -> Result<Vec<(Section, f64, Part)>> {
        let mut out = Vec::new();
        for &s in self.sections.iter().filter(|s| self.shown(**s)) {
            let (height, part) = self.part(s, notes_height)?;
            out.push((s, height, part));
        }
        if out.is_empty() {
            return Err(bad("the title block has no sections to show"));
        }
        Ok(out)
    }

    fn part(&self, s: Section, notes_height: f64) -> Result<(f64, Part)> {
        let wide = self.width - 2.0 * INSET;
        let field = |name: &str, text: &str, share: f64, height: f64, lines: usize| {
            let (height, least) = self.height(name, height, LEAST_TEXT);
            Field {
                tag: name.to_uppercase(),
                label: self.label_text(name).to_string(),
                text: self.filled_in(text),
                share,
                height,
                least,
                lines,
                bold: false,
                beside: false,
            }
        };
        let (head, under_heading) = (self.under(self.label_height()), self.under(self.heading_height()));
        let bold = |f: Field| Field { bold: true, ..f };
        let boxes = |rows: Vec<Vec<Field>>| {
            let rows = rows.into_iter().map(|r| self.boxes(r)).collect::<Result<Vec<_>>>()?;
            Ok((rows.iter().map(|r| row_height(r, head)).sum(), Part::Boxes(rows)))
        };
        match s {
            Section::Logo => Ok((self.logo_height + 2.0 * INSET, Part::Logos)),
            Section::Company => {
                let all = self.filled_in(self.company.trim());
                let (name, address) = all.split_once('\n').unwrap_or((&all, ""));
                let set = |text: &str, (height, least): (f64, f64), lines: usize, bold: bool| {
                    let stretch = self.letters(bold).stretch_of(text);
                    let room = Fit { width: wide, height, least, lines, stretch };
                    fit(text, room).ok_or_else(|| too_long("the company", text, room))
                };
                let name = set(name, self.height("company", 3.0, LEAST_TEXT), 2, true)?;
                let address = if address.trim().is_empty() { None } else { Some(set(address, self.height("address", 2.0, LEAST_TEXT), 8, false)?) };
                let below = address.as_ref().map_or(0.0, |a| UNDER_NAME + a.size().y);
                Ok((INSET + name.size().y + below + UNDER_TEXT, Part::Company(name, address)))
            }
            Section::Client => boxes(vec![vec![field("client", &self.client, 1.0, 3.0, 4)]]),
            Section::Project => boxes(vec![vec![bold(field("project", &self.project, 1.0, 3.0, 4))]]),
            Section::Title => boxes(vec![vec![bold(field("title", &self.title, 1.0, 3.5, 4))]]),
            Section::Fields => {
                boxes(self.fields.iter().map(|r| self.made_up(r)).collect())
            }
            Section::People => boxes(vec![vec![
                field("drawn_by", &self.drawn_by, 1.0, 2.5, 2),
                field("checked_by", &self.checked_by, 1.0, 2.5, 2),
                field("approved_by", &self.approved_by, 1.0, 2.5, 2),
            ]]),
            Section::Scale => boxes(vec![vec![
                field("scale", &self.scale, 1.1, 2.5, 2),
                field("paper", &self.paper.name, 0.8, 2.5, 1),
                field("date", &self.date, 1.1, 2.5, 2),
            ]]),
            Section::Number => {
                let newest = self.revisions.last().and_then(|r| r.first());
                let revision = if self.revision.trim().is_empty() { newest.map_or("", |r| r) } else { &self.revision };
                let mut row = vec![bold(field("number", &self.number, 1.0, 5.0, 1)), bold(field("revision", revision, 0.3, 5.0, 1))];
                if !self.sheet.trim().is_empty() {
                    row.insert(1, field("sheet", &self.sheet, 0.42, 3.5, 1));
                }
                boxes(vec![row])
            }
            Section::Notes => {
                let notes: Vec<&str> = self.notes.iter().map(|n| n.trim()).filter(|n| !n.is_empty()).collect();
                let indent = if notes.len() > 1 {
                    (line_width(&format!("{}.", notes.len())) + 0.8) * notes_height * self.letters.stretch().max(1.0)
                } else {
                    0.0
                };
                let least = if self.exact || self.asked("notes").is_some() { notes_height } else { LEAST_TEXT };
                let sets = notes
                    .iter()
                    .map(|n| {
                        let n = self.filled_in(n);
                        let stretch = self.letters(false).stretch_of(&n);
                        let room = Fit { width: wide - indent, height: notes_height, least, lines: 1000, stretch };
                        fit(&n, room).ok_or_else(|| too_long("a general note", &n, room))
                    })
                    .collect::<Result<Vec<_>>>()?;
                let text: f64 = sets.iter().map(|s| s.size().y).sum();
                let between = (sets.len() - 1) as f64 * notes_height;
                Ok((under_heading + text + between + UNDER_TEXT, Part::Notes(sets, indent)))
            }
            Section::Legend => {
                let mut places = Vec::new();
                for l in &self.legends {
                    let (lo, hi) = l.bounds().ok_or_else(|| bad("the legend is an empty drawing"))?;
                    let spare = self.width - (hi.x - lo.x);
                    if spare < -0.01 {
                        return Err(bad(format!(
                            "the legend is {} mm wide, and the column has {}: give its `drawing_legend` or `drawing_table` a `width_mm` of {} with lines, {} without, or make the column wider",
                            ((hi.x - lo.x) * 10.0).round() / 10.0,
                            tidy(self.width),
                            tidy(self.width),
                            tidy(wide)
                        )));
                    }
                    places.push((if spare < 0.01 { 0.0 } else { INSET.min(0.5 * spare) }, lo, hi));
                }
                let drawn: f64 = places.iter().map(|(inset, lo, hi)| hi.y - lo.y + 2.0 * inset).sum();
                Ok((self.legend_height + drawn, Part::Legends(places)))
            }
            Section::KeyPlan => {
                if self.key_plan_height < under_heading + INSET + 5.0 {
                    return Err(bad(format!(
                        "a key plan needs a `key_plan_height_mm` of {} at least, or 0 for none",
                        (under_heading + INSET + 5.0).ceil()
                    )));
                }
                Ok((self.key_plan_height, Part::KeyPlan))
            }
            Section::Revisions => {
                let table = self.revision_table()?;
                Ok((table.size.y, Part::Revisions(Box::new(table))))
            }
            Section::Status => {
                let status = self.filled_in(&self.status);
                let stretch = self.letters(true).stretch_of(&status);
                let (height, least) = self.height("status", 5.0, 2.5);
                let room = Fit { width: wide - 2.0 * STAMP_PAD, height, least, lines: 2, stretch };
                let set = one_line_first(&status, room).ok_or_else(|| too_long("the status", &status, room))?;
                Ok((set.size().y + 2.0 * STAMP_PAD + 2.0 * INSET, Part::Status(set)))
            }
            Section::Space => Ok((0.0, Part::Space)),
            Section::Row(i) => boxes(vec![self.made_up(&self.rows[i])])
        }
    }

    /// The boxes of a row the user made up.
    fn made_up(&self, row: &[Labelled]) -> Vec<Field> {
        let beside = row.iter().all(|b| b.beside);
        row.iter()
            .map(|b| {
                let name = if self.asked(&b.label).is_some() { b.label.as_str() } else { "fields" };
                let (height, least) = self.height(name, if beside { 2.0 } else { 2.5 }, LEAST_TEXT);
                Field {
                    tag: tag_of(&b.label),
                    label: self.filled_in(&b.label),
                    text: self.filled_in(&b.value),
                    share: 1.0,
                    height,
                    least,
                    lines: 4,
                    bold: false,
                    beside,
                }
            })
            .collect()
    }

    /// A row of boxes across the column, their texts set to fit.
    fn boxes(&self, row: Vec<Field>) -> Result<Vec<Filled>> {
        let all: f64 = row.iter().map(|f| f.share).sum();
        let labels = self.asked("labels");
        let mut left = 0.0;
        let mut out = Vec::new();
        for f in row {
            let width = self.width * f.share / all;
            let letters = self.letters(f.bold);
            if f.beside {
                let height = labels.unwrap_or(f.height);
                let label = self.set_label(&f.label, height, width, self.heading(false), labels.is_some())?;
                let wide = line_width(&f.label) * label.height * self.heading(false).stretch_of(&f.label);
                let x = (BESIDE * width).max(INSET + wide + LABEL_CLEAR);
                let (height, lines) = (f.height, f.lines);
                let room = Fit { width: width - x - INSET, height, least: f.least, lines, stretch: letters.stretch_of(&f.text) };
                let set = fit_signs(&f.text, room).ok_or_else(|| too_long(&f.tag.to_lowercase(), &f.text, room))?;
                out.push(Filled { label, tag: f.tag, set, height, left, width, bold: f.bold, beside: Some(x) });
                left += width;
                continue;
            }
            let room = Fit {
                width: width - 2.0 * INSET,
                height: f.height,
                least: f.least,
                lines: f.lines,
                stretch: letters.stretch_of(&f.text),
            };
            // Names and dates read best on one line, longer texts in big letters.
            let set = if all > f.share { one_line_first(&f.text, room) } else { fit_signs(&f.text, room) };
            let set = set.ok_or_else(|| too_long(&f.tag.to_lowercase(), &f.text, room))?;
            let label = self.set_label(&f.label, self.label_height(), width, self.heading(false), labels.is_some())?;
            out.push(Filled { label, tag: f.tag, set, height: f.height, left, width, bold: f.bold, beside: None });
            left += width;
        }
        // The labels of a row are all as big as the smallest had to be.
        let named = out.iter().filter(|f| f.beside.is_none() && !f.label.lines.concat().is_empty());
        let least = named.map(|f| f.label.height).fold(self.label_height(), f64::min);
        out.iter_mut().filter(|f| f.beside.is_none()).for_each(|f| f.label.height = least);
        // The boxes' edges are lines of the sheet: keep them on whole tenths.
        for k in 1..out.len() {
            out[k].left = (out[k].left * 10.0).round() / 10.0;
            out[k - 1].width = out[k].left - out[k - 1].left;
        }
        Ok(out)
    }

    /// The layer of the lines between boxes.
    fn thin(&self) -> Layer {
        Layer::new("TITLE-BLOCK", 7, Linetype::Continuous, self.lineweight)
    }

    fn revision_table(&self) -> Result<Laid> {
        let columns: Vec<Column> = self
            .revision_headings
            .iter()
            .enumerate()
            .map(|(i, h)| {
                // Descriptions run on from the left, marks, dates and names stand in the middle.
                let wide = h.to_ascii_lowercase().contains("desc") || (i == 2 && self.revision_headings.len() > 3);
                Column { heading: h.clone(), width: 0.0, align: if wide { Align::Left } else { Align::Center } }
            })
            .collect();
        if columns.is_empty() {
            return Err(bad("the revision table has no headings"));
        }
        let mut rows: Vec<Vec<Cell>> = self
            .revisions
            .iter()
            .map(|r| r.iter().map(|c| Cell::Text(self.filled_in(c))).collect())
            .collect();
        rows.resize(rows.len().max(self.revision_rows), Vec::new());
        Table {
            title: self.label_text("revisions").to_string(),
            letters: self.letters,
            heading: self.heading,
            heading_height: self.asked("revision_headings"),
            exact: self.exact || self.asked("revisions").is_some(),
            columns,
            rows,
            width: self.width,
            text_height: self.asked("revisions").unwrap_or(1.8),
            row_height: 5.0,
            upward: self.newest_on_top,
            frame: false,
            lines: self.thin(),
            ..Table::default()
        }
        .draw()
    }

    /// The watermark in the middle of the room for drawings, at its own size unless that is too big.
    fn put_watermark(&self, out: &mut Drawing, mark: &Drawing, (lo, hi): (DVec2, DVec2)) -> Result<()> {
        let size = mark.bounds().map(|(a, b)| b - a).ok_or_else(|| bad("the watermark is an empty drawing"))?;
        let room = (0.95 * (hi - lo)).min(size);
        let first = out.entities.len();
        place(out, mark, 0.5 * (lo + hi), room, true)?;
        if out.entities[first..].iter().all(|e| matches!(e.shape, Shape::Image(_))) {
            // A picture gets a layer that says what it is, to switch it off by.
            out.layers = Vec::new();
            let layer = out.layer(Layer::new("WATERMARK", 8, Linetype::Continuous, 0));
            out.entities[first..].iter_mut().for_each(|e| e.layer = layer);
        }
        Ok(())
    }
}

/// Between a key plan in a corner and the frame.
const CORNER: f64 = 4.0;
/// Its name: how far under it, and how high.
const UNDER_PLAN: f64 = 2.0;
const CAPTION: f64 = 2.5;

/// Whether a shape is the rectangle with these corners.
fn is_frame(shape: &Shape, lo: DVec2, hi: DVec2) -> bool {
    let corner = |p: DVec2| {
        ((p.x - lo.x).abs() < 1e-6 || (p.x - hi.x).abs() < 1e-6) && ((p.y - lo.y).abs() < 1e-6 || (p.y - hi.y).abs() < 1e-6)
    };
    matches!(shape, Shape::Path(p) if p.closed && p.vertices.len() == 4 && p.vertices.iter().all(|v| v.1 == 0.0 && corner(v.0)))
}

/// Clear space round the text of the status stamp.
const STAMP_PAD: f64 = 2.0;

/// [`fit`] for a text that may hold signs a sheet fills in, with [`ROOM_FOR`] them.
fn fit_signs(text: &str, room: Fit) -> Option<Set> {
    let signs = || ROOM_FOR.into_iter().filter(|(sign, _)| text.contains(sign));
    let mut set = fit(&signs().fold(text.to_string(), |t, (sign, word)| t.replace(sign, word)), room)?;
    for line in &mut set.lines {
        *line = signs().fold(std::mem::take(line), |t, (sign, word)| t.replace(word, sign));
    }
    Some(set)
}

/// Set a text on one line if it fits in somewhat smaller letters, else on more.
fn one_line_first(text: &str, room: Fit) -> Option<Set> {
    let one = Fit { lines: 1, least: room.least.max(0.75 * room.height), ..room };
    let one = if text.contains('\n') { None } else { fit_signs(text, one) };
    one.or_else(|| fit_signs(text, room))
}

/// The block of the frame and the boxes while it is made.
struct Boxes {
    drawing: Drawing,
    attributes: Vec<AttributeDef>,
    values: Vec<(String, String)>,
    border: usize,
    thin: usize,
    status: usize,
    /// Letters of the texts, and of labels and headings: plain, and bold.
    letters: [Letters; 2],
    heading: [Letters; 2],
}

impl Boxes {
    fn new(of: &SideBlock) -> Self {
        let mut drawing = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let border = drawing.layer(Layer::new("BORDER", 7, Linetype::Continuous, of.frame_lineweight));
        let thin = drawing.layer(of.thin());
        let letters = [false, true].map(|b| of.letters(b));
        for l in letters {
            text_layer(&mut drawing, l);
        }
        let usual = Letters { font: None, ..letters[1] };
        let status = drawing.layer(Layer { letters: usual, ..Layer::new("STATUS", of.status_color, Linetype::Continuous, 50) });
        let heading = [false, true].map(|b| of.heading(b));
        Self { drawing, attributes: Vec::new(), values: Vec::new(), border, thin, status, letters, heading }
    }

    fn rule(&mut self, a: DVec2, b: DVec2) {
        self.drawing.push(self.thin, Shape::Line(a, b));
    }

    /// Fixed words, `at` their top.
    fn label(&mut self, at: DVec2, label: &Set, (align, bold): (Align, bool)) {
        if label.lines.iter().any(|l| !l.is_empty()) {
            write(&mut self.drawing, self.heading[bold as usize], text(at, label, align, VAlign::Top));
        }
    }

    /// An attribute for each line of a text, the first one's letters standing on `at`. Two boxes
    /// with one label get different names: `DATE` and `DATE_B`.
    fn lines(&mut self, tag: &str, prompt: &str, set: &Set, at: DVec2, (align, bold): (Align, bool)) {
        let name = |tag: &str, i: usize| if i == 0 { tag.to_string() } else { format!("{tag}_{}", i + 1) };
        let free = |tag: &String| {
            (0..set.lines.len()).all(|i| self.attributes.iter().all(|a| a.tag != name(tag, i)))
        };
        let others = (0..).map(|k| match k {
            0 => tag.to_string(),
            1..=25 => format!("{tag}_{}", char::from(b'A' + k as u8)),
            k => format!("{tag}_X{k}"),
        });
        let tag = others.into_iter().find(free).unwrap_or_default();
        let layer = text_layer(&mut self.drawing, self.letters[bold as usize]);
        for (i, line) in set.lines.iter().enumerate() {
            let down = i as f64 * LINE_PITCH * set.height;
            self.attribute(AttributeDef {
                prompt: if i == 0 { prompt.to_string() } else { format!("{prompt}, line {}", i + 1) },
                align,
                layer,
                letters: self.letters[bold as usize].unless(self.drawing.layers[layer].letters),
                ..AttributeDef::new(name(&tag, i), at - DVec2::new(0.0, down), set.height)
            }, line);
        }
    }

    fn stamp(&mut self, set: &Set, middle: DVec2) {
        for (i, line) in set.lines.iter().enumerate() {
            let more = if i == 0 { String::new() } else { format!("_{}", i + 1) };
            let up = 0.5 * set.size().y - set.height - i as f64 * LINE_PITCH * set.height;
            self.attribute(AttributeDef {
                prompt: "Status".into(),
                align: Align::Center,
                layer: self.status,
                letters: self.letters[1].unless(self.drawing.layers[self.status].letters),
                ..AttributeDef::new(format!("STATUS{more}"), middle + DVec2::new(0.0, up), set.height)
            }, line);
        }
    }

    fn attribute(&mut self, def: AttributeDef, value: &str) {
        self.values.push((def.tag.clone(), value.to_string()));
        self.attributes.push(def);
    }

    /// Put the block on a drawing, its base at the paper's corner.
    fn insert(self, name: &str, out: &mut Drawing) {
        let layer = self.drawing.layers[self.thin].clone();
        let block = Block::new(name, DVec2::ZERO, self.drawing, self.attributes);
        let layer = out.layer(layer);
        out.push(layer, Shape::Insert(Insert { values: self.values, ..Insert::new(Arc::new(block), DVec2::ZERO) }));
    }
}
