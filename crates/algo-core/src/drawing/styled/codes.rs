//! The codes in the texts of CAD files: `\fArial|b1;`, `\H1.5x;`, `%%c`.

use crate::drawing::dxf_read::coded;
use crate::drawing::{Ink, nearest_index};

/// A piece of a text: a letter, or a code of any length.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Token {
    /// As the file has it.
    pub raw: String,
    pub what: What,
}

/// Which side of the text's space its lines start at.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Side {
    Left,
    Middle,
    Right,
}

/// Settings of a paragraph, each only when a code says it, in heights of the text.
#[derive(Debug, Clone, Default, PartialEq)]
pub(super) struct Edges {
    pub side: Option<Side>,
    pub first: Option<f64>,
    pub left: Option<f64>,
    pub tabs: Option<Vec<f64>>,
}

#[derive(Debug, Clone, PartialEq)]
pub(super) enum What {
    Letter(char),
    /// The end of a line.
    Break,
    Tab,
    /// Two texts over each other.
    Stack(String, String),
    Open,
    Close,
    /// A font, and whether it is bold and italic.
    Font(String, bool, bool),
    /// A height, or with `true` one times the height before.
    Height(f64, bool),
    Width(f64, bool),
    Oblique(f64),
    Color(Ink),
    Edges(Edges),
    /// Changes nothing that is shown here.
    Other,
}

impl Token {
    pub fn is_code(&self) -> bool {
        !matches!(self.what, What::Letter(_) | What::Break | What::Tab | What::Stack(..))
    }

    pub fn closes(&self) -> bool {
        self.what == What::Close
    }
}

/// A number, times what was there before when an `x` follows it.
fn number(value: &str) -> Option<(f64, bool)> {
    let value = value.trim();
    let plain = value.trim_end_matches(['x', 'X']);
    plain.trim().parse::<f64>().ok().filter(|n| n.is_finite()).map(|n| (n, plain.len() < value.len()))
}

fn font(value: &str) -> What {
    let mut parts = value.split('|');
    let name = parts.next().unwrap_or("").trim().to_string();
    let (mut bold, mut italic) = (false, false);
    for p in parts {
        match p.trim() {
            "b1" | "B1" => bold = true,
            "i1" | "I1" => italic = true,
            _ => {}
        }
    }
    What::Font(name, bold, italic)
}

/// Paragraph settings: `xqc`, `i-2,l2,t2`.
fn edges(value: &str) -> Edges {
    let mut out = Edges::default();
    let mut tabs: Option<Vec<f64>> = None;
    for part in value.split(',') {
        let mut part = part.trim().trim_start_matches('x');
        // The side may stand right before or after another setting.
        while let Some(at) = part.find('q') {
            out.side = match part[at + 1..].chars().next() {
                Some('c') => Some(Side::Middle),
                Some('r') => Some(Side::Right),
                Some(_) => Some(Side::Left),
                None => out.side,
            };
            part = part[..at].trim_end_matches('x');
        }
        let first = part.chars().next();
        let value = |n: usize| part.get(n..).and_then(|v| v.parse::<f64>().ok()).filter(|v| v.is_finite());
        match first {
            Some('i') => out.first = value(1).or(out.first),
            Some('l') => out.left = value(1).or(out.left),
            Some('t') => tabs = Some(value(1).into_iter().collect()),
            // More tab stops, some with a letter for their kind.
            Some(c) if tabs.is_some() => {
                let stop = if c.is_ascii_alphabetic() { value(1) } else { value(0) };
                tabs.as_mut().expect("just looked").extend(stop);
            }
            _ => {}
        }
    }
    out.tabs = tabs;
    out
}

/// Two texts over each other, as a fraction or a tolerance.
fn stack(value: &str) -> What {
    let (over, under) = match value.find(['^', '/', '#']) {
        Some(i) => (&value[..i], &value[i + 1..]),
        None => (value, ""),
    };
    let plain = |t: &str| -> String {
        let letter = |t: Token| if let What::Letter(c) = t.what { Some(c) } else { None };
        tokens(t.trim(), true).into_iter().filter_map(letter).collect()
    };
    What::Stack(plain(over), plain(under))
}

/// What a code with a value up to a `;` says.
fn valued(code: char, value: &str) -> What {
    match code {
        'f' | 'F' => font(value),
        'H' => number(value).filter(|n| n.0 > 0.0).map_or(What::Other, |(h, times)| What::Height(h, times)),
        'W' => number(value).filter(|n| n.0 > 0.0).map_or(What::Other, |(w, times)| What::Width(w, times)),
        'Q' => number(value).map_or(What::Other, |(q, _)| What::Oblique(q)),
        'C' => match value.trim().parse::<i64>() {
            Ok(0) => What::Color(Ink::ByBlock),
            Ok(n @ 1..=255) => What::Color(Ink::Index(n as u8)),
            Ok(256) => What::Color(Ink::ByLayer),
            _ => What::Other,
        },
        // Blue comes first here.
        'c' => match value.trim().parse::<u32>().map(u32::to_be_bytes) {
            Ok([_, b, g, r]) => What::Color(Ink::Index(nearest_index([r, g, b]))),
            Err(_) => What::Other,
        },
        'S' => stack(value),
        'p' => What::Edges(edges(value)),
        _ => What::Other,
    }
}

/// A sign written as `%%c` or with `^`, and how many bytes it takes.
fn sign(text: &str) -> Option<(What, usize)> {
    if let Some(rest) = text.strip_prefix("%%") {
        return Some(match rest.chars().next()?.to_ascii_lowercase() {
            'c' => (What::Letter('Ø'), 3),
            'd' => (What::Letter('°'), 3),
            'p' => (What::Letter('±'), 3),
            '%' => (What::Letter('%'), 3),
            'u' | 'o' | 'k' => (What::Other, 3),
            _ => {
                let number: u8 = rest.get(..3).filter(|d| d.bytes().all(|b| b.is_ascii_digit()))?.parse().ok()?;
                (What::Letter(char::from(number)), 5)
            }
        });
    }
    match text.strip_prefix('^')?.chars().next()? {
        ' ' => Some((What::Letter('^'), 2)),
        'J' => Some((What::Break, 2)),
        'I' => Some((What::Tab, 2)),
        'M' => Some((What::Other, 2)),
        _ => None,
    }
}

/// Split a text; `many` for one of several lines, which has codes that start with a backslash.
pub(super) fn tokens(text: &str, many: bool) -> Vec<Token> {
    let mut out = Vec::new();
    let mut rest = text;
    while let Some(c) = rest.chars().next() {
        let after = &rest[c.len_utf8()..];
        // Only letters that would start a code are still written this way.
        let coded = coded(rest).map(|(c, n)| (What::Letter(c), n));
        let (what, n) = coded.or_else(|| sign(rest)).unwrap_or_else(|| match c {
            '{' if many => (What::Open, 1),
            '}' if many => (What::Close, 1),
            '\\' if many => code(after),
            c if c.is_control() => (What::Letter(' '), c.len_utf8()),
            c => (What::Letter(c), c.len_utf8()),
        });
        out.push(Token { raw: rest[..n].to_string(), what });
        rest = &rest[n..];
    }
    out
}

/// What stands after a backslash, and the length of all of it.
fn code(after: &str) -> (What, usize) {
    let Some(c) = after.chars().next() else { return (What::Letter('\\'), 1) };
    let n = 1 + c.len_utf8();
    match c {
        'P' | 'N' | 'X' => (What::Break, n),
        '~' => (What::Letter('\u{00A0}'), n),
        'L' | 'l' | 'O' | 'o' | 'K' | 'k' => (What::Other, n),
        'A' | 'C' | 'c' | 'F' | 'f' | 'H' | 'Q' | 'T' | 'W' | 'p' | 'S' => match after.find(';') {
            Some(end) => (valued(c, &after[1..end]), end + 2),
            None => (What::Letter(c), n),
        },
        c => (What::Letter(c), n),
    }
}

/// The text with the heights it says outright `k` times bigger.
pub(super) fn resized(raw: &str, k: f64) -> String {
    let each = |t: Token| match t.what {
        What::Height(h, false) => format!("\\H{};", crate::drawing::tidy(h * k)),
        _ => t.raw,
    };
    tokens(raw, true).into_iter().map(each).collect()
}
