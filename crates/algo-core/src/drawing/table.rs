//! Tables on paper: rows and columns of text and small drawings, for revisions, schedules and
//! legends. Everything is in paper millimetres, the upper left corner at the origin.

use glam::DVec2;

use super::annotate::SMALLEST;
use super::text::{Fit, Set, fit, line_width, longest_piece, text_size};
use super::{Align, Drawing, Entity, Fill, Layer, Letters, Linetype, Path, Shape, VAlign, bad, tidy};
use crate::error::Result;

/// Clear space left and right of what is in a cell.
const PAD: f64 = 1.5;
/// Clear space above and below text, in its capital heights: room for the tails of letters and for
/// the marks above Thai ones.
const PAD_TEXT: f64 = 0.7;
/// The height of a table's title, in heights of its text.
const TITLE: f64 = 1.1;
/// Clear space above and below a drawing in a cell.
const PAD_DRAWING: f64 = 1.0;
/// Text that has to be made smaller stops at this height.
pub(crate) const LEAST_TEXT: f64 = 1.8;
/// The same for headings, short words over narrow columns.
const LEAST_HEADING: f64 = 1.4;
/// Columns that share a table without a width of its own are no wider than this many letters.
const WIDEST: f64 = 40.0;

/// What a cell holds.
#[derive(Debug, Clone, PartialEq)]
pub enum Cell {
    Text(String),
    /// A drawing or block, scaled to fit the column and the table's `drawing_height`.
    Drawing(Box<Drawing>),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Column {
    pub heading: String,
    /// In millimetres; zero to share what the other columns leave, by what they hold.
    pub width: f64,
    pub align: Align,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Table {
    /// Written over the table; empty for none.
    pub title: String,
    pub columns: Vec<Column>,
    pub rows: Vec<Vec<Cell>>,
    /// The whole width in millimetres; zero for as wide as its columns need.
    pub width: f64,
    pub text_height: f64,
    /// Rows are at least this high.
    pub row_height: f64,
    /// The most height a drawing in a cell takes.
    pub drawing_height: f64,
    /// The heading at the bottom and the rows upwards from it, as revision tables grow.
    pub upward: bool,
    /// Lines between rows and columns, and round the whole.
    pub rules: bool,
    pub frame: bool,
    /// What its lines are drawn on.
    pub lines: Layer,
    /// How it is written, and its title and headings where that is another way.
    pub letters: Letters,
    pub heading: Option<Letters>,
    /// Capital heights of the title and the headings, where they are not to go by the texts'.
    pub title_height: Option<f64>,
    pub heading_height: Option<f64>,
    /// Write every text exactly as high as asked, and refuse one that doesn't fit, instead of making
    /// it smaller.
    pub exact: bool,
}

impl Default for Table {
    fn default() -> Self {
        Self {
            title: String::new(),
            columns: Vec::new(),
            rows: Vec::new(),
            width: 0.0,
            text_height: 2.5,
            row_height: 0.0,
            drawing_height: 8.0,
            upward: false,
            rules: true,
            frame: true,
            lines: Layer::new("TABLE", 7, Linetype::Continuous, 18),
            letters: Letters::default(),
            heading: None,
            title_height: None,
            heading_height: None,
            exact: false,
        }
    }
}

/// A table drawn: its upper left corner at the origin.
#[derive(Debug, Clone, PartialEq)]
pub struct Laid {
    pub drawing: Drawing,
    pub size: DVec2,
}

/// The layer writing on a sheet goes on: `TEXT`, or `TEXT-BOLD`, `TEXT-W85` and `TEXT-BOLD-W85` for
/// bold and narrow letters. Fonts share these: a text says itself which one it is in.
pub(crate) fn text_layer(d: &mut Drawing, letters: Letters) -> usize {
    let letters = Letters { font: None, ..letters };
    let mut name = String::from(if letters.bold { "TEXT-BOLD" } else { "TEXT" });
    if letters.width != 1.0 {
        name += &format!("-W{}", (100.0 * letters.width).round());
    }
    d.layer(Layer { letters, ..Layer::new(name, 7, Linetype::Continuous, 25) })
}

/// Put a text on its [`text_layer`].
pub(crate) fn write(d: &mut Drawing, letters: Letters, text: Shape) {
    let layer = text_layer(d, letters);
    let own = letters.unless(d.layers[layer].letters);
    d.entities.push(Entity { letters: own, ..Entity::new(layer, text) });
}

/// Checks a `letter_width`: whole hundredths, so a layer's name tells it.
pub(crate) fn check_letters(width: f64) -> Result<()> {
    if (0.5..=1.5).contains(&width) && (100.0 * width - (100.0 * width).round()).abs() < 1e-6 {
        return Ok(());
    }
    Err(bad(format!("letter_width is 1 for the usual letters and 0.5 to 1.5 for others, in whole hundredths such as 0.85; got {width}")))
}

/// Upright text of one or more lines.
pub(crate) fn text(at: DVec2, set: &Set, align: Align, valign: VAlign) -> Shape {
    Shape::Text { at, height: set.height, text: set.lines.join("\n"), angle: 0.0, align, valign }
}

/// Put a drawing in a box, in its middle: as big as fits with `fill`, else only made smaller to fit,
/// or bigger where it would look lost: a symbol 5 mm across stays 5 mm.
pub(crate) fn place(out: &mut Drawing, d: &Drawing, middle: DVec2, room: DVec2, fill: bool) -> Result<()> {
    let (lo, hi, k) = scaled_to(d, room, fill)?;
    let own = d.resolved_scale();
    let copy = Drawing {
        layers: d.layers.clone(),
        entities: d
            .entities
            .iter()
            .map(|e| Entity { shape: e.shape.scaled(k), scale: Some(e.scale.unwrap_or(own) * k), ..*e })
            .collect(),
        ..Drawing::default()
    };
    out.add_moved(&copy, middle - 0.5 * (lo + hi) * k);
    Ok(())
}

/// The corners of a drawing, and how many times bigger [`place`] draws it.
fn scaled_to(d: &Drawing, room: DVec2, fill: bool) -> Result<(DVec2, DVec2, f64)> {
    let (lo, hi) = d.bounds().ok_or_else(|| bad("a drawing put in a table or title block is empty"))?;
    let part = ((hi - lo) / room).max_element();
    if !(part.is_finite() && part > 0.0) {
        return Err(bad("a drawing put in a table or title block has no size"));
    }
    Ok((lo, hi, if fill { 1.0 / part } else { part.clamp(0.5, 1.0) / part }))
}

/// What goes in a cell once its column's width is known.
enum Content<'a> {
    Text(Set),
    Drawing(&'a Drawing),
}

struct Row<'a> {
    height: f64,
    /// Height of its tallest text.
    text: f64,
    letters: Letters,
    cells: Vec<Content<'a>>,
}

impl Table {
    /// Lay the table out and draw it.
    pub fn draw(&self) -> Result<Laid> {
        let n = self.columns.len();
        if n == 0 || (self.rows.is_empty() && self.columns.iter().all(|c| c.heading.trim().is_empty())) {
            return Err(bad("the table has no rows and no headings"));
        }
        for (what, v) in [("width_mm", self.width), ("row_height_mm", self.row_height)] {
            if !(0.0..=5000.0).contains(&v) {
                return Err(bad(format!("{what} of a table must be from 0 to 5000, got {v}")));
            }
        }
        for h in [Some(self.text_height), self.title_height, self.heading_height].into_iter().flatten() {
            if !(SMALLEST..=50.0).contains(&h) {
                return Err(bad(format!("the text of a table must be {SMALLEST} to 50 mm high, got {h}")));
            }
        }
        if !(1.0..=1000.0).contains(&self.drawing_height) {
            return Err(bad(format!("drawings in a table can be 1 to 1000 mm high, got {}", self.drawing_height)));
        }
        if let Some((i, row)) = self.rows.iter().enumerate().find(|(_, r)| r.len() > n) {
            return Err(bad(format!(
                "row {} of the table has {} cells, but the table has {n} column{}",
                i + 1,
                row.len(),
                if n == 1 { "" } else { "s" }
            )));
        }
        check_letters(self.letters.width)?;
        let widths = self.widths()?;
        // Rows with drawings are all as high as the biggest of them needs, so they stand evenly;
        // a mere piece of line asks for no height.
        let mut tallest: f64 = 0.0;
        for (cell, width) in self.rows.iter().flat_map(|r| r.iter().zip(&widths)) {
            if let Cell::Drawing(d) = cell {
                let (lo, hi, k) = scaled_to(d, self.room(*width), false)?;
                tallest = tallest.max((hi.y - lo.y) * k);
            }
        }
        let headed = self.columns.iter().any(|c| !c.heading.trim().is_empty());
        let headings: Vec<Cell> = self.columns.iter().map(|c| Cell::Text(c.heading.clone())).collect();
        let mut rows = Vec::new();
        if headed {
            rows.push(self.row(&headings, &widths, 0.0, LEAST_HEADING, "the headings", (self.heading(), self.heading_height()))?);
        }
        for (i, r) in self.rows.iter().enumerate() {
            rows.push(self.row(r, &widths, tallest, LEAST_TEXT, &format!("row {}", i + 1), (self.letters, self.text_height))?);
        }
        // Rows from here on run down the paper.
        if self.upward {
            rows.reverse();
        }

        let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let lines = d.layer(self.lines.clone());
        text_layer(&mut d, self.letters);
        let width: f64 = widths.iter().sum();
        let edges: Vec<f64> = std::iter::once(0.0)
            .chain(widths.iter().scan(0.0, |x, w| {
                *x += w;
                Some(*x)
            }))
            .collect();
        let mut y = 0.0;
        if !self.title.trim().is_empty() {
            let height = self.title_height();
            let letters = Letters { bold: true, ..self.heading() };
            let room =
                Fit { width: width - 2.0 * PAD, height, least: self.least(LEAST_TEXT, height), lines: 2, stretch: letters.stretch_of(&self.title) };
            let set = fit(&self.title, room).ok_or_else(|| too_long("the title", &self.title, room))?;
            let (x, align) = if self.rules || self.frame { (0.5 * width, Align::Center) } else { (0.0, Align::Left) };
            write(&mut d, letters, text(DVec2::new(x, y - PAD_TEXT * height), &set, align, VAlign::Top));
            y -= set.size().y + 2.0 * PAD_TEXT * height;
        }
        let top = y;
        for (i, r) in rows.iter().enumerate() {
            if self.rules && (i > 0 || top < 0.0) {
                d.push(lines, Shape::Line(DVec2::new(0.0, y), DVec2::new(width, y)));
            }
            let middle = y - 0.5 * r.height;
            for (j, cell) in r.cells.iter().enumerate() {
                let (left, right) = (edges[j], edges[j + 1]);
                match cell {
                    Content::Text(set) if set.lines.iter().all(|l| l.is_empty()) => {}
                    Content::Text(set) => {
                        let (x, align) = match self.columns[j].align {
                            Align::Left if self.rules || self.frame || j > 0 => (left + PAD, Align::Left),
                            Align::Left => (left, Align::Left),
                            Align::Center => (0.5 * (left + right), Align::Center),
                            Align::Right => (right - PAD, Align::Right),
                        };
                        // First lines are level in all cells of a row.
                        write(&mut d, r.letters, text(DVec2::new(x, middle + 0.5 * r.text), set, align, VAlign::Top));
                    }
                    Content::Drawing(drawing) => {
                        place(&mut d, drawing, DVec2::new(0.5 * (left + right), middle), self.room(right - left), false)?;
                    }
                }
            }
            y -= r.height;
        }
        if self.rules {
            for &x in &edges[1..n] {
                d.push(lines, Shape::Line(DVec2::new(x, top), DVec2::new(x, y)));
            }
        }
        if self.frame {
            d.push(lines, super::sheet::rectangle(DVec2::new(0.0, y), DVec2::new(width, 0.0)));
        }
        Ok(Laid { drawing: d, size: DVec2::new(width, -y) })
    }

    /// The letters of the title and the headings.
    fn heading(&self) -> Letters {
        self.heading.unwrap_or(self.letters)
    }

    fn heading_height(&self) -> f64 {
        self.heading_height.unwrap_or(self.text_height)
    }

    fn title_height(&self) -> f64 {
        self.title_height.unwrap_or(TITLE * self.text_height)
    }

    /// How small a text `height` high may get to fit.
    fn least(&self, usual: f64, height: f64) -> f64 {
        if self.exact { height } else { usual.min(height) }
    }

    /// The room for a drawing in a cell of a column this wide.
    fn room(&self, width: f64) -> DVec2 {
        DVec2::new(width - 2.0 * PAD_DRAWING, self.drawing_height)
    }

    /// Set the texts of a row. A row that holds a drawing has room for one `drawing` high.
    fn row<'a>(
        &self,
        cells: &'a [Cell],
        widths: &[f64],
        drawing: f64,
        least: f64,
        what: &str,
        (letters, height): (Letters, f64),
    ) -> Result<Row<'a>> {
        let mut row = Row { height: self.row_height, text: height, letters, cells: Vec::new() };
        for (cell, width) in cells.iter().zip(widths) {
            match cell {
                Cell::Text(t) => {
                    let least = self.least(least, height);
                    let stretch = letters.stretch_of(t);
                    let room = Fit { width: width - 2.0 * PAD, height, least, lines: 1000, stretch };
                    let set = fit(t, room).ok_or_else(|| too_long(what, t, room))?;
                    row.text = row.text.max(set.size().y);
                    row.cells.push(Content::Text(set));
                }
                Cell::Drawing(d) => {
                    if d.bounds().is_some_and(|(lo, hi)| hi.y - lo.y > 1e-6) {
                        row.height = row.height.max(drawing + 2.0 * PAD_DRAWING);
                    }
                    row.cells.push(Content::Drawing(d));
                }
            }
        }
        row.height = row.height.max(row.text + 2.0 * PAD_TEXT * height);
        Ok(row)
    }

    /// The width of each column: as given, the others sharing the rest by what they hold.
    fn widths(&self) -> Result<Vec<f64>> {
        let h = self.text_height * self.letters.stretch();
        let high = |letters: Letters, text: &str| self.text_height * letters.stretch_of(text);
        // What a column needs at least, and to have nothing wrapped.
        let needs = |j: usize| {
            let heading = &self.columns[j].heading;
            let of_heading = self.heading_height() * self.heading().stretch_of(heading);
            let mut least = longest_piece(heading) * of_heading;
            let mut most = heading.split('\n').map(line_width).fold(0.0, f64::max) * of_heading;
            for cell in self.rows.iter().filter_map(|r| r.get(j)) {
                match cell {
                    Cell::Text(t) => {
                        least = least.max(longest_piece(t) * high(self.letters, t));
                        most = most.max(text_size(t).x * high(self.letters, t));
                    }
                    Cell::Drawing(d) => {
                        let size = d.bounds().map_or(DVec2::ONE, |(lo, hi)| hi - lo);
                        let wide = (self.drawing_height * size.x / size.y.max(1e-9)).min(2.0 * self.drawing_height);
                        least = least.max(0.5 * self.drawing_height);
                        most = most.max(wide);
                    }
                }
            }
            let least = least.max(2.0 * h);
            (least + 2.0 * PAD, most.max(least) + 2.0 * PAD)
        };
        if let Some(c) = self.columns.iter().find(|c| !(c.width == 0.0 || (3.0..=5000.0).contains(&c.width))) {
            return Err(bad(format!("a table's column can be 3 to 5000 mm wide, or 0 to share the room; got {}", c.width)));
        }
        let given: f64 = self.columns.iter().map(|c| c.width).sum();
        let shared: Vec<usize> = (0..self.columns.len()).filter(|&j| self.columns[j].width == 0.0).collect();
        let needs: Vec<(f64, f64)> = shared.iter().map(|&j| needs(j)).collect();
        let sum = |f: fn(&(f64, f64)) -> f64| needs.iter().map(f).sum::<f64>();
        let (least, most) = (sum(|n| n.0), sum(|n| n.1));
        let mut widths: Vec<f64> = self.columns.iter().map(|c| c.width).collect();
        if shared.is_empty() {
            if self.width > 0.0 && (self.width - given).abs() > 0.01 {
                return Err(bad(format!(
                    "the columns are {} mm wide together, but the table's width is {}; leave one of them 0 to take what is left",
                    tidy(given),
                    tidy(self.width)
                )));
            }
            return Ok(widths);
        }
        let room = self.width - given;
        if self.width > 0.0 && room < least - 1e-9 {
            return Err(bad(format!(
                "the table needs to be at least {} mm wide for its longest words at {} mm high, and its width is {}; make it wider or its text smaller",
                (given + least).ceil(),
                tidy(self.text_height),
                tidy(self.width)
            )));
        }
        for (&j, &(lo, hi)) in shared.iter().zip(&needs) {
            widths[j] = if self.width == 0.0 {
                hi.min(lo.max(WIDEST * h))
            } else if room >= most {
                // Room to spare goes where the text is.
                hi + (room - most) * hi / most
            } else {
                lo + (room - least) * (hi - lo) / (most - least)
            };
        }
        Ok(widths)
    }
}

/// Text that doesn't fit however small it is written.
/// Says that a text doesn't fit its room.
pub(crate) fn too_long(what: &str, text: &str, room: Fit) -> crate::error::CoreError {
    let short: String = text.chars().take(40).collect();
    let more = if text.chars().count() > 40 { "..." } else { "" };
    let (letters, or) = if room.least < room.height {
        ("even in the smallest letters".to_string(), "")
    } else {
        (format!("written {} mm high", tidy(room.height)), ", or a smaller height")
    };
    bad(format!(
        "{what}: \"{short}{more}\" is too long for the {} mm there is, {letters}; shorten it or give it more width{or}",
        (room.width * 10.0).round() / 10.0
    ))
}

/// One line of a legend.
#[derive(Debug, Clone, PartialEq)]
pub struct LegendItem {
    /// None for a line of the legend without a symbol.
    pub symbol: Option<Drawing>,
    pub description: String,
    /// How many there are, as it should read.
    pub quantity: String,
}

/// How a legend is drawn, in paper millimetres.
#[derive(Debug, Clone, PartialEq)]
pub struct LegendStyle {
    pub title: String,
    pub width: f64,
    /// The most room a symbol takes.
    pub symbol: DVec2,
    pub text_height: f64,
    /// Whether it has a frame and lines.
    pub rules: bool,
    /// How it is written, and its title and headings where that is another way.
    pub letters: Letters,
    pub heading: Option<Letters>,
    /// As for a [`Table`].
    pub title_height: Option<f64>,
    pub heading_height: Option<f64>,
    pub exact: bool,
}

/// Symbols with what they stand for.
pub fn legend(items: Vec<LegendItem>, style: &LegendStyle) -> Result<Laid> {
    if items.is_empty() {
        return Err(bad("a legend needs symbols with descriptions, or a drawing whose layers it can show"));
    }
    if !(3.0..=500.0).contains(&style.symbol.x) {
        return Err(bad(format!("symbols of a legend can be 3 to 500 mm wide, got {}", style.symbol.x)));
    }
    let counted = items.iter().any(|i| !i.quantity.trim().is_empty());
    let column = |heading: &str, width: f64, align: Align| Column { heading: heading.into(), width, align };
    let mut columns =
        vec![column("", style.symbol.x + 2.0 * PAD_DRAWING, Align::Center), column("", 0.0, Align::Left)];
    if counted {
        columns.push(column("", 0.0, Align::Right));
    }
    if style.rules {
        for (c, heading) in columns.iter_mut().zip(["SYMBOL", "DESCRIPTION", "QTY"]) {
            c.heading = heading.into();
        }
    }
    if counted {
        // Just wide enough for the numbers; descriptions get the rest.
        let wide = |l: Letters, height: f64, text: &str| line_width(text) * height * l.stretch_of(text);
        let widest = items.iter().map(|i| wide(style.letters, style.text_height, &i.quantity)).fold(0.0, f64::max);
        let high = style.heading_height.unwrap_or(style.text_height);
        let heading = wide(style.heading.unwrap_or(style.letters), high, &columns[2].heading);
        columns[2].width = (widest.max(heading) + 2.0 * PAD).max(3.0);
    }
    let rows = items
        .into_iter()
        .map(|i| {
            let symbol = i.symbol.map_or(Cell::Text(String::new()), |d| Cell::Drawing(Box::new(d)));
            let mut row = vec![symbol, Cell::Text(i.description)];
            if counted {
                row.push(Cell::Text(i.quantity));
            }
            row
        })
        .collect();
    let mut laid = Table {
        title: style.title.clone(),
        columns,
        rows,
        width: style.width,
        text_height: style.text_height,
        drawing_height: style.symbol.y,
        rules: style.rules,
        frame: style.rules,
        letters: style.letters,
        heading: style.heading,
        title_height: style.title_height,
        heading_height: style.heading_height,
        exact: style.exact,
        ..Table::default()
    }
    .draw()?;
    if counted && !style.rules && !style.title.trim().is_empty() {
        // Beside the title, over the numbers: without lines there is no row of headings.
        let height = style.title_height.unwrap_or(TITLE * style.text_height);
        let at = DVec2::new(laid.size.x - PAD, -PAD_TEXT * height);
        let heading = Set { lines: vec!["QTY".into()], height: style.heading_height.unwrap_or(style.text_height) };
        write(&mut laid.drawing, style.heading.unwrap_or(style.letters), text(at, &heading, Align::Right, VAlign::Top));
    }
    Ok(laid)
}

/// A piece of a layer's look, `length` long: a line, or with `bar` over zero a filled bar that wide,
/// as trunking and other things of some width look on a plan. The dashes are lines of their own: a
/// real dashed line this short would show as an unbroken one.
pub fn layer_sample(layer: &Layer, length: f64, bar: f64) -> Drawing {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let on = d.layer(Layer { frozen: false, plotted: true, ..layer.clone() });
    let pattern = layer.linetype.pattern();
    let period: f64 = pattern.iter().map(|p| p.abs()).sum();
    if bar > 0.0 {
        let corners = [(0.0, 0.0), (length, 0.0), (length, bar), (0.0, bar)].map(|(x, y)| (DVec2::new(x, y), 0.0));
        d.push(on, Shape::Fill(Fill::solid(vec![Path { vertices: corners.to_vec(), closed: true }])));
        return d;
    }
    if period == 0.0 {
        d.push(on, Shape::Line(DVec2::ZERO, DVec2::new(length, 0.0)));
        return d;
    }
    // Whole patterns and the first dash again, so both ends are drawn, with gaps wide enough to see.
    let gap = pattern.iter().filter(|p| **p < 0.0).fold(f64::INFINITY, |m, p| m.min(-p));
    let times = ((length * gap / 0.9 - pattern[0]) / period).floor().clamp(1.0, 4.0);
    let k = length / (times * period + pattern[0]);
    let mut x = 0.0;
    while x < length - 1e-6 {
        for p in pattern {
            let end = (x + p.abs() * k).min(length);
            if *p > 0.0 && end - x > 1e-6 {
                d.push(on, Shape::Line(DVec2::new(x, 0.0), DVec2::new(end, 0.0)));
            }
            x = end;
        }
    }
    d
}
