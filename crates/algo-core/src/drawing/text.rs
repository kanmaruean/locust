//! Text on drawings: how wide it runs, wrapping it, and drawing it as lines where there is no
//! font (the preview).

use glam::DVec2;

use super::thai;
use crate::render::glyph_5x7;

/// Where a text's position lies across it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Align {
    Left,
    #[default]
    Center,
    Right,
}

/// Which height of a text its position is at.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VAlign {
    /// The top of the first line's capitals.
    #[default]
    Top,
    Middle,
    /// The line the last line's letters stand on.
    Base,
}

/// The capital height of Arial and its like, as a part of the font size.
pub(crate) const CAPITAL: f64 = 0.716;

/// From one line of text to the next, in capital heights: what CAD programs use for `MTEXT`.
pub(crate) const LINE_PITCH: f64 = 5.0 / 3.0;

/// A zero-width space: put between Thai words, it is where a line may end.
pub(crate) const BREAK: char = '\u{200B}';

/// The width of a character in Arial, as a part of its capital height.
pub(crate) fn advance(c: char) -> f64 {
    let em = match c {
        '\u{0E01}'..='\u{0E5B}' => 0.556 * thai::width(c).unwrap_or(1.0),
        // Marks a place to break a line at, and shows nothing.
        BREAK => 0.0,
        'i' | 'j' | 'l' | '\'' | '|' => 0.24,
        ' ' | '.' | ',' | ':' | ';' | '!' | 'I' | '/' | '\\' | 'f' | 't' => 0.28,
        '(' | ')' | '-' | 'r' | '`' | '"' => 0.34,
        '°' | '*' => 0.40,
        'c' | 'k' | 's' | 'v' | 'x' | 'y' | 'z' | 'J' => 0.50,
        'm' | 'M' | 'W' | '%' | '@' => 0.90,
        'w' | 'C' | 'D' | 'H' | 'N' | 'R' | 'U' => 0.72,
        'G' | 'O' | 'Q' | 'Ø' => 0.78,
        '+' | '=' | '×' | '±' | '<' | '>' => 0.584,
        'A'..='Z' | '&' => 0.66,
        '\u{1100}'..='\u{11FF}' | '\u{2E80}'..='\u{D7FF}' | '\u{F900}'..='\u{FAFF}' | '\u{FF00}'..='\u{FF60}' => 1.0,
        _ => 0.556,
    };
    em / CAPITAL
}

/// The width of one line of text, in capital heights.
pub(crate) fn line_width(line: &str) -> f64 {
    line.chars().map(advance).sum()
}

/// Width and height of a text of one or more lines, in capital heights.
pub(crate) fn text_size(text: &str) -> DVec2 {
    let lines = text.split('\n').count().max(1);
    let width = text.split('\n').map(line_width).fold(0.0, f64::max);
    DVec2::new(width, 1.0 + LINE_PITCH * (lines - 1) as f64)
}

/// Whether a line may end between two letters of a word, as in scripts written without spaces.
/// Thai words can't be told apart without a dictionary, so this only keeps syllables' signs with
/// their letters; a zero-width space between words says where to break instead.
pub(super) fn may_part(a: char, b: char) -> bool {
    let is_thai = |c: char| ('\u{0E01}'..='\u{0E5B}').contains(&c);
    let wide = |c: char| ('\u{2E80}'..='\u{D7FF}').contains(&c) || ('\u{F900}'..='\u{FAFF}').contains(&c);
    if is_thai(a) && is_thai(b) {
        return thai::parts_between(Some(a), b);
    }
    (wide(a) || wide(b)) && !"、。，．）」』！？：；".contains(b) && !"（「『".contains(a)
}

/// A word in the pieces a line may end between.
fn pieces(word: &str) -> Vec<String> {
    let marked = word.contains(BREAK);
    let mut out: Vec<String> = vec![String::new()];
    let mut last = None;
    for c in word.chars() {
        if c == BREAK || (!marked && last.is_some_and(|l| may_part(l, c))) {
            out.push(String::new());
        }
        if c != BREAK {
            out.last_mut().expect("never empty").push(c);
        }
        last = Some(c);
    }
    out.retain(|p| !p.is_empty());
    out
}

/// The longest piece of text a line can't be broken in, in capital heights.
pub(crate) fn longest_piece(text: &str) -> f64 {
    text.split_whitespace().flat_map(pieces).map(|p| line_width(&p)).fold(0.0, f64::max)
}

/// Break `text` into lines no wider than `width` capital heights: between words (Thai and Chinese
/// ones too, see [`may_part`]), or inside a word longer than a line.
pub(crate) fn wrap(text: &str, width: f64) -> Vec<String> {
    let mut out = Vec::new();
    for paragraph in text.split('\n') {
        let mut line = String::new();
        for word in paragraph.split_whitespace() {
            for (i, piece) in pieces(word).into_iter().enumerate() {
                let space = if i == 0 && !line.is_empty() { " " } else { "" };
                let joined = format!("{line}{space}{piece}");
                if line_width(&joined) <= width {
                    line = joined;
                    continue;
                }
                if !line.is_empty() {
                    out.push(std::mem::take(&mut line));
                }
                for c in piece.chars() {
                    // Marks and vowels of a letter stay with it.
                    if !line.is_empty() && thai::parts_between(line.chars().next_back(), c) && line_width(&line) + advance(c) > width {
                        out.push(std::mem::take(&mut line));
                    }
                    line.push(c);
                }
            }
        }
        out.push(line);
    }
    out
}

/// Text set to go in a box: its lines, and the capital height they are written with.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Set {
    pub lines: Vec<String>,
    pub height: f64,
}

impl Set {
    /// Width and height in millimetres; an empty text takes the room of one line.
    pub fn size(&self) -> DVec2 {
        text_size(&self.lines.join("\n")) * self.height
    }
}

/// How text goes in a box, in paper millimetres.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Fit {
    pub width: f64,
    /// The capital height wanted, and the smallest one that will do.
    pub height: f64,
    pub least: f64,
    pub lines: usize,
    /// How much wider than plain letters these run.
    pub stretch: f64,
}

/// Set `text` in a box: broken into as many lines as it may have, then written smaller. A word is
/// never cut. None when it is too long even so.
pub(crate) fn fit(text: &str, room: Fit) -> Option<Set> {
    let tidy: Vec<String> =
        text.trim().split('\n').map(|l| l.split_whitespace().collect::<Vec<_>>().join(" ")).collect();
    let text = tidy.join("\n");
    let steps = ((room.height - room.least) / 0.1 + 1e-9).max(0.0) as usize;
    (0..=steps).map(|k| room.height - 0.1 * k as f64).find_map(|height| {
        let width = room.width / room.stretch / height;
        let lines = wrap(&text, width);
        (lines.len() <= room.lines && longest_piece(&text) <= width).then_some(Set { lines, height })
    })
}

/// One line of a text: its left end on the baseline, in capital heights from the text's position,
/// before the text is turned.
pub(crate) fn lay_lines(text: &str, align: Align, valign: VAlign) -> Vec<(DVec2, &str)> {
    let size = text_size(text);
    let top = match valign {
        VAlign::Top => 0.0,
        VAlign::Middle => 0.5 * size.y,
        VAlign::Base => size.y,
    };
    text.split('\n')
        .enumerate()
        .map(|(i, line)| {
            let x = match align {
                Align::Left => 0.0,
                Align::Center => -0.5 * line_width(line),
                Align::Right => -line_width(line),
            };
            (DVec2::new(x, top - 1.0 - LINE_PITCH * i as f64), line)
        })
        .collect()
}

/// The text's letters as straight strokes, in capital heights from its position: the lit points
/// of the 5 x 7 font joined to their neighbours.
pub(crate) fn strokes(text: &str, align: Align, valign: VAlign) -> Vec<(DVec2, DVec2)> {
    let mut out = Vec::new();
    for (start, line) in lay_lines(text, align, valign) {
        let mut x = start.x;
        // The font has only capitals: squeeze them evenly into the room the text takes.
        let capital = |c: char| if advance(c) > 0.0 { advance(c.to_ascii_uppercase()) } else { 0.0 };
        let squeeze = line_width(line) / line.chars().map(capital).sum::<f64>().max(1e-9);
        let mut thai = thai::Pen::default();
        let mut letters = line.chars().peekable();
        while let Some(c) = letters.next() {
            let wide = capital(c) * squeeze;
            let unit = 0.556 / CAPITAL / 12.0;
            let is_thai = thai.draw(c, letters.peek().copied(), DVec2::new(x, start.y), DVec2::new(unit * squeeze, unit), &mut out);
            if wide > 0.0 && !is_thai {
                let glyph = glyph_5x7(c.to_ascii_uppercase());
                let lit = |col: i32, row: i32| {
                    (0..5).contains(&col) && (0..7).contains(&row) && glyph[row as usize] >> (4 - col) & 1 == 1
                };
                let at = |col: i32, row: i32| {
                    DVec2::new(x + wide * (0.12 + 0.76 * f64::from(col) / 4.0), start.y + 1.0 - f64::from(row) / 6.0)
                };
                for (dx, dy) in [(1, 0), (0, 1), (1, 1), (-1, 1)] {
                    // Diagonals only where the points don't already meet round a corner.
                    let joined = |c: i32, r: i32| {
                        lit(c, r)
                            && lit(c + dx, r + dy)
                            && (dx == 0 || dy == 0 || !(lit(c + dx, r) || lit(c, r + dy)))
                    };
                    for row in 0..7 {
                        for col in 0..5 {
                            if !joined(col, row) || joined(col - dx, row - dy) {
                                continue;
                            }
                            let (mut c2, mut r2) = (col, row);
                            while joined(c2, r2) {
                                (c2, r2) = (c2 + dx, r2 + dy);
                            }
                            out.push((at(col, row), at(c2, r2)));
                        }
                    }
                }
                // A point with no neighbours, such as the dot of a colon.
                for row in 0..7 {
                    for col in 0..5 {
                        let alone = lit(col, row)
                            && (-1..=1).all(|a| (-1..=1).all(|b| (a, b) == (0, 0) || !lit(col + a, row + b)));
                        if alone {
                            let p = at(col, row);
                            out.push((p, p - DVec2::new(0.0, 0.12)));
                        }
                    }
                }
            }
            x += wide;
        }
    }
    out
}
