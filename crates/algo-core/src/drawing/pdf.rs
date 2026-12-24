//! Writing a drawing as PDF, ready to print: each sheet is a page of its own, as big as its paper.
//!
//! Everything is drawn in millimetres of paper, and lines, arcs, fills and letters stay what they
//! are: nothing but the pictures is made of pixels. A page shows what the PNG of its sheet does.

mod file;
mod fonts;
mod pictures;

use std::borrow::Cow;
use std::collections::BTreeSet;
use std::f64::consts::{FRAC_PI_4, TAU};
use std::fmt::Write as _;
use std::io::Write;

use glam::DVec2;

use super::sheet::PAPER_EDGE;
use super::{Align, Drawing, HATCH_SPACING, Ink, Letters, Path, Picture, Shape, THINNEST, VAlign, bulge_arc, color::paper_rgb, glyphs, hatch_lines};
use crate::error::{CoreError, Result};
use file::{File, number, words};
use fonts::Fonts;
use pictures::Pictures;

/// PDF counts in points.
const POINTS: f64 = 72.0 / 25.4;
/// The longest side of a page in points that every program takes; a longer one is counted in
/// bigger units.
const LONGEST: f64 = 14_400.0;

/// Write `drawing` as PDF: a page for each of its sheets, in their order and named like them, or
/// one with all of a drawing without any, at its plot scale. Pages have the size of the paper, so
/// they print to scale at 100%. `title` is what the file says it is about.
pub fn write_pdf<W: Write>(drawing: &Drawing, title: &str, w: &mut W) -> Result<()> {
    drawing.check()?;
    // Sheets as they come out of a plotter; other drawings in colours that read well on white.
    let plotted = !drawing.layouts.is_empty();
    let views: Box<dyn Iterator<Item = Cow<Drawing>>> = match plotted {
        true => Box::new(drawing.sheet_views().map(Cow::Owned)),
        false => Box::new(std::iter::once(Cow::Borrowed(drawing))),
    };
    let mut file = File::start(w)?;
    let [catalog, info, tree] = [file.reserve(), file.reserve(), file.reserve()];
    let (mut fonts, mut pictures) = (Fonts::default(), Pictures::default());
    let mut pages = Vec::new();
    for view in views {
        let (page, content) = (file.reserve(), file.reserve());
        let area = Area::of(&view)?;
        let mut on_page = Page::new(&area, &mut fonts, &mut pictures);
        on_page.draw(&view, plotted);
        let (drawn, resources) = on_page.finish(&mut file);
        file.stream(content, "", drawn.as_bytes())?;
        let unit = area.unit();
        let [w, h] = [area.size.x, area.size.y].map(|x| number(x * POINTS / unit));
        // Bigger units came with PDF 1.6.
        let unit = if unit > 1.0 { format!("/UserUnit {unit}") } else { String::new() };
        file.object(
            page,
            &format!("<</Type/Page/Parent {tree} 0 R/MediaBox[0 0 {w} {h}]{unit}/Resources<<{resources}>>/Contents {content} 0 R>>"),
        )?;
        pages.push(page);
    }
    fonts.write(&mut file)?;
    pictures.write(&mut file)?;
    let kids: String = pages.iter().map(|p| format!("{p} 0 R ")).collect();
    file.object(tree, &format!("<</Type/Pages/Count {}/Kids[{}]>>", pages.len(), kids.trim_end()))?;
    let names: Vec<&str> = drawing.layouts.iter().map(|l| l.name.as_str()).collect();
    let outlines = bookmarks(&mut file, &pages, &names)?;
    // Printing starts out at 100%, on paper as big as the page where the printer has it.
    file.object(
        catalog,
        &format!("<</Type/Catalog/Pages {tree} 0 R{outlines}/ViewerPreferences<</PrintScaling/None/PickTrayByPDFSize true/DisplayDocTitle true>>>>"),
    )?;
    // No date, so that the same drawing always gives the same file.
    file.object(info, &format!("<</Title{}/Producer(Locust)>>", words(title)))?;
    file.finish(catalog, info)
}

/// A list of the sheets by name, for the side of the window a PDF is read in.
fn bookmarks<W: Write>(file: &mut File<W>, pages: &[usize], names: &[&str]) -> Result<String> {
    if names.is_empty() {
        return Ok(String::new());
    }
    let list = file.reserve();
    let entries: Vec<usize> = names.iter().map(|_| file.reserve()).collect();
    for (k, (name, page)) in names.iter().zip(pages).enumerate() {
        let near = |key: &str, k: Option<usize>| k.and_then(|k| entries.get(k)).map_or(String::new(), |e| format!("/{key} {e} 0 R"));
        let (before, after) = (near("Prev", k.checked_sub(1)), near("Next", Some(k + 1)));
        file.object(entries[k], &format!("<</Title{}/Parent {list} 0 R{before}{after}/Dest[{page} 0 R/Fit]>>", words(name)))?;
    }
    let (first, last) = (entries[0], entries[entries.len() - 1]);
    file.object(list, &format!("<</Type/Outlines/First {first} 0 R/Last {last} 0 R/Count {}>>", entries.len()))?;
    let open = if names.len() > 1 { "/PageMode/UseOutlines" } else { "" };
    Ok(format!("/Outlines {list} 0 R{open}"))
}

/// The part of a drawing a page shows.
struct Area {
    /// The page's lower left corner on the drawing, and its size in millimetres of paper.
    corner: DVec2,
    size: DVec2,
    /// Units of the drawing to a millimetre of paper.
    scale: f64,
}

impl Area {
    fn of(drawing: &Drawing) -> Result<Self> {
        let scale = drawing.resolved_scale();
        if let Some((corner, size)) = drawing.page {
            return Ok(Self { corner, size, scale });
        }
        let (lo, hi) = drawing.bounds().ok_or_else(|| CoreError::InvalidParameter("the drawing is empty".into()))?;
        let margin = DVec2::splat(10.0);
        Ok(Self { corner: lo - margin * scale, size: (hi - lo) / scale + 2.0 * margin, scale })
    }

    /// The unit the page is counted in, in points: 1 but for pages longer than programs take.
    fn unit(&self) -> f64 {
        (self.size.max_element() * POINTS / LONGEST).ceil().max(1.0)
    }

    /// A point of the drawing on the page.
    fn on(&self, p: DVec2) -> DVec2 {
        (p - self.corner) / self.scale
    }
}

/// What the page has set for lines and fills, so that it is only said when it changes.
#[derive(Default)]
struct Look {
    stroke: Option<[u8; 3]>,
    fill: Option<[u8; 3]>,
    width: Option<String>,
    dashes: String,
}

/// A page as it is drawn on, in millimetres from its lower left corner.
struct Page<'a> {
    area: &'a Area,
    out: String,
    look: Look,
    fonts: &'a mut Fonts,
    pictures: &'a mut Pictures,
    /// What of those this page uses, and how strongly pictures are drawn on it, in hundredths.
    uses: [BTreeSet<usize>; 2],
    strengths: BTreeSet<u8>,
}

/// A colour as a PDF sets it; greys as such, which most printers make of black ink alone.
fn colour([r, g, b]: [u8; 3], grey: &str, rgb: &str) -> String {
    let part = |c: u8| number(f64::from(c) / 255.0);
    if r == g && g == b { format!("{} {grey}\n", part(r)) } else { format!("{} {} {} {rgb}\n", part(r), part(g), part(b)) }
}

/// Dash and gap lengths in turn, as PDF wants them, and how far along them a line starts. Empty for
/// an unbroken line.
fn dashes(pattern: &[f64]) -> (Vec<f64>, f64) {
    let mut turns: Vec<(bool, f64)> = Vec::new();
    for x in pattern {
        let (dash, long) = (*x >= 0.0, x.abs());
        match turns.last_mut() {
            Some(last) if last.0 == dash => last.1 += long,
            _ => turns.push((dash, long)),
        }
    }
    if turns.len() < 2 {
        return (Vec::new(), 0.0);
    }
    // It has to start with a dash and end with a gap: what is in the way goes to the other end.
    let mut start = 0.0;
    if turns[0].0 == turns[turns.len() - 1].0 {
        let (dash, moved) = if turns[0].0 { turns.pop() } else { Some(turns.remove(0)) }.unwrap_or_default();
        let (end, all) = if dash { (0, moved) } else { (turns.len() - 1, turns.iter().map(|t| t.1).sum()) };
        turns[end].1 += moved;
        start = all;
    } else if !turns[0].0 {
        turns.rotate_left(1);
        start = turns[..turns.len() - 1].iter().map(|t| t.1).sum();
    }
    (turns.into_iter().map(|t| t.1).collect(), start)
}

impl<'a> Page<'a> {
    fn new(area: &'a Area, fonts: &'a mut Fonts, pictures: &'a mut Pictures) -> Self {
        let k = POINTS / area.unit();
        // Lines with round ends and corners, as in the PNG and SVG.
        let out = format!("{k:.9} 0 0 {k:.9} 0 0 cm\n1 J 1 j\n");
        Self { area, out, look: Look::default(), fonts, pictures, uses: Default::default(), strengths: BTreeSet::new() }
    }

    /// Its content, and what it needs to be there for it.
    fn finish<W: Write>(self, file: &mut File<W>) -> (String, String) {
        let mut needs = String::new();
        let mut list = |kind: &str, entries: String| {
            if !entries.is_empty() {
                let _ = write!(needs, "/{kind}<<{entries}>>");
            }
        };
        let [fonts, pictures] = &self.uses;
        list("Font", fonts.iter().map(|&k| format!("/F{k} {} 0 R", self.fonts.object(k, file))).collect());
        list("XObject", pictures.iter().map(|&k| format!("/P{k} {} 0 R", self.pictures.object(k, file))).collect());
        list("ExtGState", self.strengths.iter().map(|s| format!("/S{s}<</ca {}>>", number(f64::from(*s) / 100.0))).collect());
        (self.out, needs)
    }

    fn draw(&mut self, drawing: &Drawing, plotted: bool) {
        let usual = self.area.scale;
        let flat = drawing.flat();
        let (pictures, rest) = flat.pictures_behind();
        for e in pictures.into_iter().chain(rest) {
            let layer = &flat.layers[e.layer];
            // The paper ends where the page does.
            if !layer.plotted || layer.name == PAPER_EDGE {
                continue;
            }
            let scale = e.scale.unwrap_or(usual);
            let index = if let Ink::Index(c) = e.ink { c } else { layer.color };
            let color = paper_rgb(index, plotted);
            let k = scale / usual;
            let thick = f64::from(e.pen.lineweight.unwrap_or(layer.lineweight).max(THINNEST)) / 100.0 * k;
            let pattern: Vec<f64> = e.pen.dashed(e.pen.linetype.unwrap_or(layer.linetype)).iter().map(|x| x * k).collect();
            let letters = flat.letters_of(e);
            for shape in e.shape.drawn_in(scale, letters).iter() {
                if self.shows(shape, scale, letters, thick) {
                    self.shape(shape, scale, letters, color, thick, &pattern);
                }
            }
        }
    }

    /// Whether any of a shape is on the page: what lies beside it is no part of what is printed.
    fn shows(&self, shape: &Shape, scale: f64, letters: Letters, thick: f64) -> bool {
        let Some((lo, hi)) = shape.bounds_in(scale, letters) else { return false };
        let (lo, hi) = (self.area.on(lo) - thick, self.area.on(hi) + thick);
        // Letters can reach past what is reckoned for a text.
        let more = if matches!(shape, Shape::Text { .. }) { 0.5 * (hi - lo).min_element() } else { 0.0 };
        (lo - more).cmple(self.area.size).all() && (hi + more).cmpge(DVec2::ZERO).all()
    }

    fn shape(&mut self, shape: &Shape, scale: f64, letters: Letters, color: [u8; 3], thick: f64, pattern: &[f64]) {
        // Rows of lines are laid as finely as anything can be printed.
        let tol = 0.002 * self.area.scale;
        match shape {
            Shape::Solid(p) => {
                self.filled(color);
                p.iter().enumerate().for_each(|(i, p)| self.point(*p, if i == 0 { "m" } else { "l" }));
                self.out += "f\n";
            }
            Shape::Fill(f) if f.is_solid() => {
                self.filled(color);
                let mut any = false;
                for l in &f.loops {
                    any |= self.path(l);
                }
                self.out += if any { "f*\n" } else { "" };
            }
            Shape::Fill(f) => self.rows(f.pattern(tol), color, thick),
            Shape::Hatch(loops) => self.rows(hatch_lines(loops, HATCH_SPACING * scale, tol), color, thick),
            Shape::Text { at, height, text, angle, align, valign } => {
                self.text(self.area.on(*at), height * scale / self.area.scale, *angle, text, (*align, *valign), letters, color);
            }
            Shape::Image(p) => self.picture(p),
            Shape::Dimension(_) | Shape::Leader { .. } | Shape::Note(_) | Shape::Styled(_) | Shape::Wide(_) | Shape::Insert(_) => {
                unreachable!("drawn as lines and text above")
            }
            Shape::Line(a, b) => {
                self.stroked(color, thick, pattern);
                self.line(*a, *b);
                self.out += "S\n";
            }
            Shape::Circle { center, radius } => {
                self.stroked(color, thick, pattern);
                self.arc(*center, DVec2::X * *radius, DVec2::Y * *radius, 0.0, TAU, true);
                self.out += "s\n";
            }
            Shape::Arc { center, radius, start, end } => {
                self.stroked(color, thick, pattern);
                self.arc(*center, DVec2::X * *radius, DVec2::Y * *radius, *start, *end, true);
                self.out += if end - start >= TAU - 1e-9 { "s\n" } else { "S\n" };
            }
            Shape::Ellipse { center, major, ratio, start, end } => {
                self.stroked(color, thick, pattern);
                self.arc(*center, *major, major.perp() * *ratio, *start, *end, true);
                self.out += if end - start >= TAU - 1e-9 { "s\n" } else { "S\n" };
            }
            Shape::Path(p) => {
                self.stroked(color, thick, pattern);
                if self.path(p) {
                    self.out += if p.closed { "s\n" } else { "S\n" };
                }
            }
            Shape::Curve(_) => {
                self.stroked(color, thick, pattern);
                for (points, closed) in shape.outlines(0.0) {
                    points.iter().enumerate().for_each(|(i, p)| self.point(*p, if i == 0 { "m" } else { "l" }));
                    self.out += if closed { "s\n" } else { "S\n" };
                }
            }
        }
    }

    fn stroked(&mut self, color: [u8; 3], thick: f64, pattern: &[f64]) {
        if self.look.stroke != Some(color) {
            self.look.stroke = Some(color);
            self.out += &colour(color, "G", "RG");
        }
        let width = number(thick);
        if self.look.width.as_ref() != Some(&width) {
            let _ = writeln!(self.out, "{width} w");
            self.look.width = Some(width);
        }
        let (lengths, start) = dashes(pattern);
        let lengths: Vec<String> = lengths.into_iter().map(number).collect();
        // Dashes too short to be written make a whole line.
        let dashes = match lengths.iter().any(|l| l != "0") {
            true => format!("[{}] {} d\n", lengths.join(" "), number(start)),
            false => "[] 0 d\n".to_string(),
        };
        if self.look.dashes != dashes && !(self.look.dashes.is_empty() && dashes.starts_with("[]")) {
            self.out += &dashes;
            self.look.dashes = dashes;
        }
    }

    fn filled(&mut self, color: [u8; 3]) {
        if self.look.fill != Some(color) {
            self.look.fill = Some(color);
            self.out += &colour(color, "g", "rg");
        }
    }

    /// Whole lines, as the rows of a hatch are: dashes are lines of their own among them.
    fn rows(&mut self, lines: Vec<(DVec2, DVec2)>, color: [u8; 3], thick: f64) {
        self.stroked(color, thick, &[]);
        for some in lines.chunks(500) {
            some.iter().for_each(|(a, b)| self.line(*a, *b));
            self.out += "S\n";
        }
    }

    fn line(&mut self, a: DVec2, b: DVec2) {
        self.point(a, "m");
        self.point(b, "l");
    }

    /// A point of the drawing, and what the page does with it.
    fn point(&mut self, p: DVec2, what: &str) {
        let p = self.area.on(p);
        let _ = writeln!(self.out, "{} {} {what}", number(p.x), number(p.y));
    }

    /// A path to be drawn or filled, not closed yet; false when there is nothing of it.
    fn path(&mut self, p: &Path) -> bool {
        let mut open = false;
        for (a, b, bulge) in p.segments() {
            if !open {
                self.point(a, "m");
                open = true;
            }
            if bulge == 0.0 || a == b {
                self.point(b, "l");
            } else {
                let (c, r, start, sweep) = bulge_arc(a, b, bulge);
                self.arc(c, DVec2::X * r, DVec2::Y * r, start, start + sweep, false);
            }
        }
        open
    }

    /// `center + x cos t + y sin t` for `t` from `start` to `end`, as curves of at most an eighth of
    /// a turn: less than a hundred-thousandth of the radius off. `new` moves to where it starts.
    fn arc(&mut self, center: DVec2, x: DVec2, y: DVec2, start: f64, end: f64, new: bool) {
        let on = |t: f64| center + x * t.cos() + y * t.sin();
        let way = |t: f64| y * t.cos() - x * t.sin();
        let n = ((end - start).abs() / FRAC_PI_4 - 1e-9).ceil().max(1.0) as usize;
        let step = (end - start) / n as f64;
        let reach = 4.0 / 3.0 * (0.25 * step).tan();
        if new {
            self.point(on(start), "m");
        }
        for k in 0..n {
            let (from, to) = (start + step * k as f64, start + step * (k + 1) as f64);
            let [a, b, c] = [on(from) + way(from) * reach, on(to) - way(to) * reach, on(to)].map(|p| self.area.on(p));
            let all = [a.x, a.y, b.x, b.y, c.x, c.y].map(number);
            let _ = writeln!(self.out, "{} c", all.join(" "));
        }
    }

    /// Text with capitals `height` millimetres high, `at` a point of the page.
    #[allow(clippy::too_many_arguments)]
    fn text(&mut self, at: DVec2, height: f64, angle: f64, text: &str, (align, valign): (Align, VAlign), letters: Letters, color: [u8; 3]) {
        let set = glyphs::set(text, align, valign, letters);
        let mut set = set.iter().filter(|s| !s.text.trim().is_empty() && !s.glyphs.is_empty()).peekable();
        if set.peek().is_none() || height <= 0.0 {
            return;
        }
        self.filled(color);
        self.out += "BT\n";
        let turn = DVec2::from_angle(angle);
        for s in set {
            let font = self.fonts.uses(s);
            self.uses[0].insert(font);
            // An em is this wide and high, in millimetres.
            let em = s.font.unit * f64::from(s.font.face.units_per_em()) * height * DVec2::new(s.wide, 1.0);
            let from = s.glyphs[0].1;
            let start = at + turn.rotate(from * height);
            let across = turn * (em.x / em.y);
            // What it says, for searching and copying, where the glyphs don't tell letter by letter.
            let said = fonts::says_more(s);
            if said {
                let _ = writeln!(self.out, "/Span<</ActualText{}>>BDC", words(s.text));
            }
            let _ = writeln!(self.out, "/F{font} {} Tf", number(em.y));
            let place = [across.x, across.y, -turn.y, turn.x].map(|x| format!("{:.6}", x + 0.0));
            let _ = writeln!(self.out, "{} {} {} Tm", place.join(" "), number(start.x), number(start.y));
            // The glyphs in a row, with what each is off the place the one before leaves it at, in
            // thousandths of an em.
            let (mut reached, mut rise) = (0.0, 0.0);
            let mut row = String::from("[<");
            for (glyph, place, _) in &s.glyphs {
                let up = (place.y - from.y) * height;
                if (up - rise).abs() > 1e-4 {
                    let _ = write!(row, ">]TJ {} Ts [<", number(up));
                    rise = up;
                }
                let here = (place.x - from.x) * height / em.x * 1000.0;
                let off = (reached - here).round();
                if off != 0.0 {
                    let _ = write!(row, ">{off}<");
                    reached -= off;
                }
                let _ = write!(row, "{:04X}", glyph.0);
                reached += fonts::width(s.font, *glyph);
            }
            let _ = writeln!(self.out, "{row}>]TJ");
            if rise != 0.0 {
                self.out += "0 Ts\n";
            }
            if said {
                self.out += "EMC\n";
            }
        }
        self.out += "ET\n";
    }

    fn picture(&mut self, p: &Picture) {
        if p.image.is_missing() || p.fade >= 100 {
            return;
        }
        let corner = self.area.on(p.at);
        let [across, up] = [p.across, p.up].map(|v| v / self.area.scale);
        let name = self.pictures.uses(p, [across.length(), up.length()]);
        self.uses[1].insert(name);
        self.out += "q\n";
        if let Some(window) = p.window {
            let [a, b] = window.map(|p| self.area.on(p));
            let (lo, size) = (a.min(b), (b - a).abs());
            let _ = writeln!(self.out, "{} re W n", [lo.x, lo.y, size.x, size.y].map(number).join(" "));
        }
        if p.fade > 0 {
            let strength = 100 - p.fade;
            self.strengths.insert(strength);
            let _ = writeln!(self.out, "/S{strength} gs");
        }
        let place = [across.x, across.y, up.x, up.y, corner.x, corner.y].map(number);
        let _ = writeln!(self.out, "{} cm /P{name} Do\nQ", place.join(" "));
    }
}

#[cfg(test)]
mod tests;
