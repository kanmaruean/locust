//! Texts as the file of a CAD program has them: in a style of that file, with fonts, sizes, widths
//! and colours that change inside one text. They go back into a DXF as they came, and only their
//! words can be changed. For showing them they are laid out in pieces of one look each.

mod codes;
mod setting;

pub(super) use setting::break_lines;

use std::sync::Arc;

use glam::{DAffine2, DVec2};

use super::dxf_read::{key_for_thai, thai_from_keys, thai_in_western};
use super::flat::mean_scale;
use super::text::text_size;
use super::font::is_bold_file;
use super::{Align, Font, Ink, Letters, Shape, VAlign};
use codes::{Token, What, tokens};

/// A text style of a file.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TextStyle {
    pub name: String,
    /// The font's file, such as `arialn.ttf` or `romans.shx`, and one for Asian letters.
    pub font: String,
    pub big_font: String,
    /// The font's name in Windows, with a number that holds whether it is bold (bit 25) or italic
    /// (bit 24) and what kind of font it is.
    pub family: Option<(String, i64)>,
    /// The height all its texts have, or zero.
    pub height: f64,
    pub width: f64,
    /// Slant to the right in degrees.
    pub oblique: f64,
    /// Groups 70 and 71 of its record: upright lines, backwards, upside down.
    pub flags: [i64; 2],
}

/// How a file holds the letters of a text.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Stored {
    #[default]
    Plainly,
    /// Thai as the Western letters with the same codes.
    AsWestern,
    /// Thai as the keys it was typed with.
    AsKeys,
}

/// A text with its formatting, sized with the drawing: its height is in the drawing's units.
#[derive(Debug, Clone, PartialEq)]
pub struct StyledText {
    /// Where it stands: the first point of the entity in the file.
    pub at: DVec2,
    /// Capital height, unless a code in the text says another.
    pub height: f64,
    pub angle: f64,
    pub style: Arc<TextStyle>,
    /// What the file says, codes and all, in the file's own letters.
    pub raw: String,
    pub stored: Stored,
    pub form: Form,
}

/// The two kinds of text in files.
#[derive(Debug, Clone, PartialEq)]
pub enum Form {
    /// One line: `TEXT`, or an attribute.
    Line {
        /// The point it is lined up with, when that is not its left end.
        to: Option<DVec2>,
        /// Where that point lies across the text and up it, as DXF numbers it (groups 72 and 73).
        across: i64,
        up: i64,
        width: f64,
        /// Slant to the right in degrees.
        oblique: f64,
        /// Backwards (2) and upside down (4).
        drawn: i64,
    },
    /// Lines wrapped to a width: `MTEXT`.
    Paragraph {
        /// Zero for lines that only break where the text says so.
        width: f64,
        /// Which point of the text `at` is, counted from 1 by rows from the upper left.
        place: i64,
        /// Lines at least (1) or exactly (2) this many usual distances apart.
        spacing: (i64, f64),
        /// How high the text comes out in the program that wrote the file.
        tall: Option<f64>,
    },
}

/// A piece of a styled text in one look, on one line.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Run {
    pub text: String,
    /// Its left end on the baseline.
    pub at: DVec2,
    pub height: f64,
    pub angle: f64,
    pub letters: Letters,
    pub italic: bool,
    /// Slant to the right in degrees.
    pub oblique: f64,
    /// None for the colour of the text.
    pub ink: Option<Ink>,
}

impl Run {
    /// As a plain text at a plot scale.
    pub fn shape(self, scale: f64) -> Shape {
        let Self { text, at, height, angle, .. } = self;
        Shape::Text { at, height: height / scale, text, angle, align: Align::Left, valign: VAlign::Base }
    }
}

/// How far letters such as `g` reach under the line, in capital heights.
const BELOW_LINE: f64 = 1.0 / 3.0;

/// Where a single line of text stands, from what a file says about it: a point of it, its direction,
/// and which point of the text that is. Texts drawn backwards or upside down stay readable, in the
/// same place.
pub(crate) fn stand(at: DVec2, to: Option<DVec2>, [across, up, drawn]: [i64; 3], height: f64, angle: f64) -> (DVec2, f64, Align, VAlign) {
    let (mut at, first, mut angle) = (at, at, angle);
    let (mut align, mut valign) = match across {
        1 | 4 => (Align::Center, VAlign::Base),
        2 => (Align::Right, VAlign::Base),
        _ => (Align::Left, VAlign::Base),
    };
    match (across, to) {
        // Stretched between two points: here in the middle between them.
        (3 | 5, Some(end)) => {
            let along = end - first;
            angle = if along.length() > 0.0 { along.to_angle() } else { angle };
            at = 0.5 * (first + end);
            align = Align::Center;
        }
        (4, Some(p)) => {
            at = p;
            valign = VAlign::Middle;
        }
        (1 | 2, Some(p)) => at = p,
        (0, Some(p)) if up > 0 => at = p,
        _ => {}
    }
    if matches!(across, 0..=2) {
        match up {
            3 => valign = VAlign::Top,
            2 => valign = VAlign::Middle,
            1 => at += DVec2::from_angle(angle).perp() * BELOW_LINE * height,
            _ => {}
        }
    }
    if drawn & 2 != 0 {
        align = match align {
            Align::Left => Align::Right,
            Align::Center => Align::Center,
            Align::Right => Align::Left,
        };
    }
    if drawn & 4 != 0 {
        valign = match valign {
            VAlign::Top => VAlign::Base,
            VAlign::Middle => VAlign::Middle,
            VAlign::Base => VAlign::Top,
        };
    }
    (at, angle, align, valign)
}

impl TextStyle {
    pub(crate) fn letters(&self) -> Letters {
        const BOLD: i64 = 1 << 25;
        let noted = self.family.as_ref().is_some_and(|f| f.1 & BOLD != 0);
        // The font as people know it: its name in Windows, or its file.
        let name = self.family.as_ref().map(|f| f.0.as_str()).filter(|f| !f.is_empty()).unwrap_or(&self.font);
        Letters { font: Font::named(name).ok().flatten(), bold: noted || is_bold_file(&self.font), width: self.width }
    }

    fn is_italic(&self) -> bool {
        self.family.as_ref().is_some_and(|f| f.1 & (1 << 24) != 0)
    }
}

/// Letters as they are seen, one for each of the file's.
fn seen(text: &str, stored: Stored) -> String {
    let thai = match stored {
        Stored::Plainly => None,
        Stored::AsWestern => thai_in_western(text),
        Stored::AsKeys => thai_from_keys(text),
    };
    thai.filter(|t| t.chars().count() == text.chars().count()).unwrap_or_else(|| text.to_string())
}

/// A letter as the file's text holds it, codes escaped.
fn written(c: char, stored: Stored, many: bool) -> String {
    let c = match stored {
        Stored::Plainly => c,
        Stored::AsWestern => match c as u32 {
            n @ 0x0E01..=0x0E5B => char::from_u32(n - 0x0E00 + 0xA0).unwrap_or(c),
            _ => c,
        },
        Stored::AsKeys => key_for_thai(c).unwrap_or(c),
    };
    match c {
        '\\' | '{' | '}' if many => format!("\\{c}"),
        'Ø' | '⌀' => "%%c".into(),
        '°' => "%%d".into(),
        '±' => "%%p".into(),
        '^' => "^ ".into(),
        c if c.is_control() => " ".into(),
        c => c.to_string(),
    }
}

impl StyledText {
    pub fn is_paragraph(&self) -> bool {
        matches!(self.form, Form::Paragraph { .. })
    }

    /// The same with how its letters are stored worked out; `keys` where its font draws the letters of
    /// a Thai keyboard's keys.
    pub(super) fn found_stored(self, keys: bool) -> Self {
        let letter = |t: Token| if let What::Letter(c) = t.what { Some(c) } else { None };
        let all: String = tokens(&self.raw, self.is_paragraph()).into_iter().filter_map(letter).collect();
        let stored = if keys && thai_from_keys(&all).is_some() {
            Stored::AsKeys
        } else if thai_in_western(&all).is_some() {
            Stored::AsWestern
        } else {
            Stored::Plainly
        };
        Self { stored, ..self }
    }

    fn tokens(&self) -> Vec<Token> {
        let mut all = tokens(&self.raw, self.is_paragraph());
        if self.stored != Stored::Plainly {
            // Letters are told by their neighbours, so all of a text at once.
            let letters: String = all.iter().filter_map(|t| if let What::Letter(c) = t.what { Some(c) } else { None }).collect();
            let mut shown = seen(&letters, self.stored).chars().collect::<Vec<_>>().into_iter();
            for t in &mut all {
                if let What::Letter(c) = &mut t.what {
                    *c = shown.next().unwrap_or(*c);
                }
            }
        }
        all
    }

    /// Its words without any formatting; a new line for every one the text itself starts.
    pub fn words(&self) -> String {
        let mut out = String::new();
        for t in self.tokens() {
            match t.what {
                What::Letter(c) => out.push(c),
                What::Break => out.push('\n'),
                What::Stack(over, under) => {
                    out.push_str(&over);
                    if !over.is_empty() && !under.is_empty() {
                        out.push('/');
                    }
                    out.push_str(&under);
                }
                _ => {}
            }
        }
        out
    }

    /// The same text saying something else. Each new line looks as the old one did, and what a line
    /// starts and ends with in both keeps its own look, as the name of a value before it.
    pub fn saying(&self, words: &str) -> Self {
        let many = self.is_paragraph();
        let mut lines: Vec<Vec<Token>> = vec![Vec::new()];
        for t in self.tokens() {
            let ends = matches!(t.what, What::Break);
            lines.last_mut().expect("never empty").push(t);
            if ends {
                lines.push(Vec::new());
            }
        }
        let new: Vec<&str> = if many { words.split('\n').collect() } else { vec![words] };
        let last = lines.len() - 1;
        let mut raw = String::new();
        for (n, line) in lines.iter().enumerate() {
            match new.get(n) {
                // More lines than before: they go on like the last one.
                Some(first) if n == last => {
                    let rest: Vec<&str> = new[n..].iter().skip(1).copied().collect();
                    raw += &reworded(line, first, &rest, self.stored, many);
                }
                Some(words) => {
                    // The line's own end goes when nothing follows it any more.
                    let ends = new.len() == n + 1;
                    let line = if ends { &line[..line.len() - 1] } else { &line[..] };
                    raw += &reworded(line, words, &[], self.stored, many);
                }
                None => raw.extend(line.iter().filter(|t| t.is_code()).map(|t| t.raw.as_str())),
            }
        }
        Self { raw, ..self.clone() }
    }

    /// Moved, turned and made bigger by `m`.
    pub(crate) fn transformed(&self, m: &DAffine2) -> Self {
        let k = mean_scale(&m.matrix2);
        let form = match &self.form {
            Form::Line { to, across, up, width, oblique, drawn } => {
                Form::Line { to: to.map(|p| m.transform_point2(p)), across: *across, up: *up, width: *width, oblique: *oblique, drawn: *drawn }
            }
            Form::Paragraph { width, place, spacing, tall } => {
                Form::Paragraph { width: width * k, place: *place, spacing: *spacing, tall: tall.map(|t| t * k) }
            }
        };
        let level = m.matrix2 == glam::DMat2::IDENTITY;
        let angle = if level { self.angle } else { m.transform_vector2(DVec2::from_angle(self.angle)).to_angle() };
        // Sizes that codes in the text say outright grow with it.
        let raw = if (k - 1.0).abs() > 1e-12 && self.is_paragraph() { codes::resized(&self.raw, k) } else { self.raw.clone() };
        Self { at: m.transform_point2(self.at), height: self.height * k, angle, raw, form, ..self.clone() }
    }

    /// The corners of the space it takes; none when it says nothing.
    pub(crate) fn bounds(&self) -> Option<(DVec2, DVec2)> {
        let corners = self.runs().into_iter().flat_map(|r| {
            let size = text_size(&r.text).x * r.height * r.letters.stretch_of(&r.text);
            let turn = DVec2::from_angle(r.angle);
            [(0.0, 0.0), (size, 0.0), (0.0, r.height), (size, r.height)].map(|(x, y)| r.at + turn.rotate(DVec2::new(x, y)))
        });
        corners.map(|p| (p, p)).reduce(|(lo, hi), (a, b)| (lo.min(a), hi.max(b)))
    }

    /// The pieces it is shown in.
    pub(crate) fn runs(&self) -> Vec<Run> {
        setting::runs(self, self.tokens())
    }
}

/// A line with other words, and more lines after it in the look of its end.
fn reworded(line: &[Token], words: &str, more: &[&str], stored: Stored, many: bool) -> String {
    let old: Vec<(usize, String)> = line
        .iter()
        .enumerate()
        .filter_map(|(i, t)| match &t.what {
            What::Letter(c) => Some((i, c.to_string())),
            What::Stack(over, under) => Some((i, format!("{over}/{under}"))),
            _ => None,
        })
        .collect();
    let new: Vec<char> = words.chars().collect();
    let said: String = old.iter().map(|o| o.1.as_str()).collect();
    let mut out = String::new();
    let add = |out: &mut String, words: &[char]| words.iter().for_each(|c| out.push_str(&written(*c, stored, many)));
    let ending: Vec<Vec<char>> = more.iter().map(|l| l.chars().collect()).collect();
    if said == words && more.is_empty() {
        return line.iter().map(|t| t.raw.as_str()).collect();
    }
    // Letters that stay, at the start and at the end.
    let single = |k: usize| if let What::Letter(c) = line[old[k].0].what { Some(c) } else { None };
    let mut before = (0..old.len().min(new.len())).take_while(|&k| single(k) == Some(new[k])).count();
    let mut after = (0..old.len().min(new.len()) - before)
        .take_while(|&k| single(old.len() - 1 - k) == Some(new[new.len() - 1 - k]))
        .count();
    // Thai marks belong to the letter before them, and changed numbers are easier to read in one look.
    let part_of_word = |c: char| c.is_alphanumeric() || ('\u{0E31}'..='\u{0E4E}').contains(&c);
    while before > 0 && before < new.len() && part_of_word(new[before - 1]) && part_of_word(new[before]) {
        before -= 1;
    }
    while after > 0 && after < new.len() && part_of_word(new[new.len() - after]) && part_of_word(new[new.len() - after - 1]) {
        after -= 1;
    }
    let (from, to) = (before, old.len() - after);
    let middle = &new[before..new.len() - after];
    // Where the new words go: at the first of those that leave, or after the last that stays.
    let place = old.get(from).filter(|_| from < to).map(|o| o.0);
    let place = place.or_else(|| from.checked_sub(1).map(|k| old[k].0 + 1));
    let place = place.or_else(|| old.get(to).map(|o| o.0));
    let place = place.unwrap_or_else(|| line.iter().rposition(|t| !t.closes()).map_or(0, |n| n + 1));
    let gone: Vec<usize> = old[from..to].iter().map(|o| o.0).collect();
    let end = old.last().map_or(place, |o| o.0 + 1).max(place);
    for i in 0..=line.len() {
        if i == place {
            add(&mut out, middle);
        }
        if i == end {
            for l in &ending {
                out.push_str("\\P");
                add(&mut out, l);
            }
        }
        if let Some(t) = line.get(i).filter(|_| !gone.contains(&i)) {
            out.push_str(&t.raw);
        }
    }
    out
}

#[cfg(test)]
mod tests;
