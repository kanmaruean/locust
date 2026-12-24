//! Setting a styled text: which letters stand on which line, and where.

use glam::DVec2;

use super::codes::{Side, Token, What};
use super::{Form, Run, Stored, StyledText, stand};
use crate::drawing::glyphs::letter_room;
use crate::drawing::text::{BREAK, LINE_PITCH, is_thai, may_part};
use crate::drawing::{Align, Font, Ink, Letters, VAlign};

/// How letters look.
#[derive(Debug, Clone, PartialEq)]
struct Look {
    height: f64,
    bold: bool,
    italic: bool,
    width: f64,
    oblique: f64,
    font: Option<Font>,
    ink: Option<Ink>,
}

/// A letter with its look and room.
struct Glyph {
    c: char,
    look: usize,
    /// How far the next one is, and how much of that is empty before and behind the letter.
    wide: f64,
    empty: [f64; 2],
}

/// A line of the text itself, before it is wrapped.
struct Paragraph {
    glyphs: Vec<Glyph>,
    side: Option<Side>,
    first: f64,
    left: f64,
    tabs: Vec<f64>,
    /// The height of its letters, for one that has none.
    height: f64,
}

/// Room for a tab where the text sets no stops, in heights of the text.
const TAB: f64 = 4.0;

fn letters(look: &Look) -> Letters {
    Letters { font: look.font, bold: look.bold, width: look.width }
}

fn glyph(c: char, look: usize, looks: &Look) -> Glyph {
    let (wide, empty) = letter_room(c, letters(looks));
    Glyph { c, look, wide: wide * looks.height, empty: empty.map(|e| e * looks.height) }
}

pub(super) fn runs(text: &StyledText, tokens: Vec<Token>) -> Vec<Run> {
    let base = text.style.letters();
    // Thai stored for a font that shows other letters as Thai is Thai here, and needs another font.
    let keeps = |f: &Font| text.stored == Stored::Plainly || !f.is_shx();
    let usual = Look {
        height: text.height,
        bold: base.bold,
        italic: text.style.is_italic(),
        width: base.width,
        oblique: text.style.oblique,
        font: base.font.filter(keeps),
        ink: None,
    };
    if let Form::Line { to, across, up, width, oblique, drawn } = text.form {
        return line(text, tokens, Look { width, oblique, ..usual }, to, [across, up, drawn]);
    }
    let Form::Paragraph { width, place, spacing, tall } = text.form else { return Vec::new() };
    let (looks, paragraphs) = parted(tokens, usual, text.height);
    // Letters here are a little wider or narrower than the font's: no more lines than the program
    // that wrote the file made of it, told by their height.
    let heights = |lines: &[Vec<&[Glyph]>]| -> Vec<f64> {
        let tallest = |p: &Paragraph, l: &&[Glyph]| l.iter().map(|g| looks[g.look].height).reduce(f64::max).unwrap_or(p.height);
        paragraphs.iter().zip(lines).flat_map(|(p, l)| l.iter().map(move |l| tallest(p, l))).collect()
    };
    let factor = if (0.25..=4.0).contains(&spacing.1) { spacing.1 } else { 1.0 };
    let pitch = |h: f64| LINE_PITCH * factor * if spacing.0 == 2 { text.height } else { h };
    let total = |h: &[f64]| h.first().copied().unwrap_or(0.0) + h.iter().skip(1).map(|h| pitch(*h)).sum::<f64>();
    let wrapped = |k: f64| -> Vec<Vec<&[Glyph]>> { paragraphs.iter().map(|p| wrap(p, width * k)).collect() };
    let mut lines = wrapped(1.0);
    if let Some(tall) = tall.filter(|t| *t > 0.0 && width > 0.0) {
        for k in [1.05, 1.1, 1.2, 1.35, 1.5, 1.75, 2.0] {
            if total(&heights(&lines)) <= tall + 0.6 * pitch(text.height) {
                break;
            }
            lines = wrapped(k);
        }
    }
    let heights = heights(&lines);
    let place = place.clamp(1, 9) - 1;
    let own = [Side::Left, Side::Middle, Side::Right][place as usize % 3];
    let long = |l: &[Glyph]| length(trimmed(l));
    let widest = lines.iter().flatten().map(|l| long(l)).fold(0.0, f64::max);
    let room = if width > 0.0 { width } else { widest };
    let share = |s: Side| match s {
        Side::Left => 0.0,
        Side::Middle => 0.5,
        Side::Right => 1.0,
    };
    let left = -room * share(own);
    let up = [0.0, 0.5, 1.0][place as usize / 3] * total(&heights);
    let mut base_line = up - heights.first().copied().unwrap_or(0.0);
    let turn = DVec2::from_angle(text.angle);
    let mut out = Vec::new();
    let mut number = 0;
    for (p, lines) in paragraphs.iter().zip(&lines) {
        for (n, line) in lines.iter().enumerate() {
            if number > 0 {
                base_line -= pitch(heights[number]);
            }
            number += 1;
            let line = trimmed(line);
            let side = p.side.unwrap_or(own);
            let indent = if side == Side::Left { p.left + if n == 0 { p.first } else { 0.0 } } else { 0.0 };
            // Letters stand at the edge themselves, without what is empty before them.
            let mut x = left + indent + share(side) * (room - long(line)) - line.first().map_or(0.0, |g| g.empty[0]);
            // What follows a tab stands by itself.
            for piece in line.chunk_by(|a, b| a.look == b.look && a.c != '\t' && b.c != '\t') {
                let look = &looks[piece[0].look];
                let said: String = piece.iter().map(|g| if g.c == '\u{00A0}' { ' ' } else { g.c }).collect();
                if !said.trim().is_empty() {
                    out.push(Run {
                        text: said,
                        at: text.at + turn.rotate(DVec2::new(x, base_line)),
                        height: look.height,
                        angle: text.angle,
                        letters: letters(look),
                        italic: look.italic,
                        oblique: look.oblique,
                        ink: look.ink,
                    });
                }
                x += piece.iter().map(|g| g.wide).sum::<f64>();
            }
        }
    }
    out
}

/// From where the first letter of a line begins to where the last one ends.
fn length(line: &[Glyph]) -> f64 {
    let ends = line.first().zip(line.last()).map_or(0.0, |(a, b)| a.empty[0] + b.empty[1]);
    line.iter().map(|g| g.wide).sum::<f64>() - ends
}

/// A text of one line. What is empty beside its letters counts here, as in CAD programs.
fn line(text: &StyledText, tokens: Vec<Token>, look: Look, to: Option<DVec2>, how: [i64; 3]) -> Vec<Run> {
    let said: String = tokens.into_iter().filter_map(|t| if let What::Letter(c) = t.what { Some(c) } else { None }).collect();
    if said.trim().is_empty() {
        return Vec::new();
    }
    let (at, angle, align, valign) = stand(text.at, to, how, text.height, text.angle);
    let letters = letters(&look);
    let wide: f64 = said.chars().map(|c| glyph(c, 0, &look).wide).sum();
    let x = match align {
        Align::Left => 0.0,
        Align::Center => -0.5 * wide,
        Align::Right => -wide,
    };
    let y = match valign {
        VAlign::Top => -text.height,
        VAlign::Middle => -0.5 * text.height,
        VAlign::Base => 0.0,
    };
    let at = at + DVec2::from_angle(angle).rotate(DVec2::new(x, y));
    vec![Run { text: said, at, height: text.height, angle, letters, italic: look.italic, oblique: look.oblique, ink: None }]
}

/// The looks of a text's letters, and its lines.
fn parted(tokens: Vec<Token>, usual: Look, height: f64) -> (Vec<Look>, Vec<Paragraph>) {
    let mut looks = vec![usual.clone()];
    let mut now = usual;
    let mut outside: Vec<Look> = Vec::new();
    let start = |last: Option<&Paragraph>, h: f64| Paragraph {
        glyphs: Vec::new(),
        side: last.and_then(|p| p.side),
        first: last.map_or(0.0, |p| p.first),
        left: last.map_or(0.0, |p| p.left),
        tabs: last.map_or_else(Vec::new, |p| p.tabs.clone()),
        height: h,
    };
    let mut out = vec![start(None, now.height)];
    let put = |p: &mut Paragraph, looks: &mut Vec<Look>, now: &Look, said: &str| {
        let look = looks.iter().rposition(|l| l == now).unwrap_or_else(|| {
            looks.push(now.clone());
            looks.len() - 1
        });
        p.glyphs.extend(said.chars().map(|c| glyph(c, look, now)));
    };
    for t in tokens {
        let p = out.last_mut().expect("never empty");
        match t.what {
            What::Letter(c) => put(p, &mut looks, &now, c.encode_utf8(&mut [0; 4])),
            What::Tab => {
                let before = p.glyphs.first().map_or(0.0, |g| g.empty[0]);
                let x: f64 = p.left + p.first - before + p.glyphs.iter().map(|g| g.wide).sum::<f64>();
                let stop = p.tabs.iter().copied().find(|t| *t > x + 1e-9);
                let stop = stop.unwrap_or_else(|| ((x / (TAB * height)).floor() + 1.0) * TAB * height);
                put(p, &mut looks, &now, "\t");
                p.glyphs.last_mut().expect("just put").wide = stop - x;
            }
            What::Stack(over, under) => {
                let between = if over.is_empty() || under.is_empty() { "" } else { "/" };
                put(p, &mut looks, &now, &format!("{over}{between}{under}"));
            }
            What::Break => {
                let next = start(Some(p), now.height);
                out.push(next);
            }
            What::Open => outside.push(now.clone()),
            What::Close => now = outside.pop().unwrap_or(now),
            What::Font(name, bold, italic) => {
                let font = Font::named(&name).ok().flatten().or(now.font);
                (now.font, now.bold, now.italic) = (font, bold, italic);
            },
            What::Height(h, times) => now.height = if times { now.height * h } else { h },
            What::Width(w, times) => now.width = if times { now.width * w } else { w },
            What::Oblique(q) => now.oblique = q,
            What::Color(ink) => now.ink = Some(ink),
            What::Edges(e) => {
                p.side = e.side.or(p.side);
                p.first = e.first.map_or(p.first, |v| v * height);
                p.left = e.left.map_or(p.left, |v| v * height);
                p.tabs = e.tabs.map_or_else(|| p.tabs.clone(), |t| t.into_iter().map(|v| v * height).collect());
            }
            What::Other => {}
        }
        if let Some(p) = out.last_mut().filter(|p| p.glyphs.is_empty()) {
            p.height = now.height;
        }
    }
    (looks, out)
}

/// Plain text in lines as wide as CAD programs make them, `width` in capital heights.
pub(in crate::drawing) fn break_lines(text: &str, width: f64, letters: Letters) -> Vec<String> {
    let look = Look { height: 1.0, bold: letters.bold, italic: false, width: letters.width, oblique: 0.0, font: letters.font, ink: None };
    let mut out = Vec::new();
    for paragraph in text.split('\n') {
        let glyphs = paragraph.trim_end().chars().map(|c| glyph(c, 0, &look)).collect();
        let p = Paragraph { glyphs, side: None, first: 0.0, left: 0.0, tabs: Vec::new(), height: 1.0 };
        out.extend(wrap(&p, width).iter().map(|l| trimmed(l).iter().map(|g| g.c).collect::<String>()));
    }
    out
}

/// A line without the spaces at its end, which take no room.
fn trimmed(line: &[Glyph]) -> &[Glyph] {
    let end = line.iter().rposition(|g| g.c != ' ').map_or(0, |n| n + 1);
    &line[..end]
}

/// Break a paragraph into lines no wider than `width`, unless that is zero. As in CAD programs, a word
/// too long for a line sticks out, and what is empty beside the letters at its ends doesn't count.
fn wrap(p: &Paragraph, width: f64) -> Vec<&[Glyph]> {
    let all = &p.glyphs[..];
    if width <= 0.0 {
        return vec![all];
    }
    // Numbers in files are rounded, and so are the widths CAD programs reckon with.
    let near = 5e-4 * width;
    let mut out = Vec::new();
    let (mut start, mut part, mut x) = (0, None, p.left + p.first);
    let mut i = 0;
    while i < all.len() {
        let g = &all[i];
        if i > start && g.c != ' ' && (all[i - 1].c == ' ' || all[i - 1].c == BREAK || !is_thai(g.c) && may_part(all[i - 1].c, g.c)) {
            part = Some(i);
        }
        if g.c != ' ' && x + g.wide - g.empty[1] - all[start].empty[0] > width + near && let Some(at) = part {
            out.push(&all[start..at]);
            (start, part, x, i) = (at, None, p.left, at);
            continue;
        }
        x += g.wide;
        i += 1;
    }
    out.push(&all[start..]);
    out
}
