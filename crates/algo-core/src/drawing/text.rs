//! Text on drawings: how wide it runs, wrapping it, and drawing it as lines where there is no
//! font (the preview).

use glam::DVec2;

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

/// The width of a character in Arial, as a part of its capital height.
pub(crate) fn advance(c: char) -> f64 {
    let em = match c {
        // Thai vowels and tone marks above and below a letter.
        '\u{0E31}' | '\u{0E34}'..='\u{0E3A}' | '\u{0E47}'..='\u{0E4E}' => 0.0,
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

/// Break `text` into lines no wider than `width` capital heights: between words, or inside a
/// word longer than a line (Thai and Chinese have no spaces to break at).
pub(crate) fn wrap(text: &str, width: f64) -> Vec<String> {
    let mut out = Vec::new();
    for paragraph in text.split('\n') {
        let mut line = String::new();
        for word in paragraph.split_whitespace() {
            let joined = if line.is_empty() { word.to_string() } else { format!("{line} {word}") };
            if line_width(&joined) <= width {
                line = joined;
                continue;
            }
            if !line.is_empty() {
                out.push(std::mem::take(&mut line));
            }
            for c in word.chars() {
                // A mark on a letter stays with it.
                if !line.is_empty() && advance(c) > 0.0 && line_width(&line) + advance(c) > width {
                    out.push(std::mem::take(&mut line));
                }
                line.push(c);
            }
        }
        out.push(line);
    }
    out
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
        for c in line.chars() {
            let wide = capital(c) * squeeze;
            if wide > 0.0 {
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
