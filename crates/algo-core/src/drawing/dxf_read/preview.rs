//! The picture of an object that a file can hold next to its data, for programs that don't know such
//! objects. Files converted from DWG can lose words of multileaders, which these pictures still have.

use glam::{DVec2, DVec3};

use super::leaders::raw_color;
use super::pairs::Item;
use crate::drawing::glyphs::letter_room;
use crate::drawing::{Font, Ink, Letters};

/// A line of text as it is shown.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct SeenLine {
    pub at: DVec3,
    pub way: DVec3,
    pub words: String,
    pub height: f64,
    pub width: f64,
    /// The font family; empty for a font of a CAD program.
    pub family: String,
    pub bold: bool,
    pub italic: bool,
    /// A colour as multileaders keep it.
    pub color: Option<i64>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub(super) struct Preview {
    pub texts: Vec<SeenLine>,
    /// Lines and filled outlines with their colours.
    pub lines: Vec<(Vec<DVec3>, Option<i64>)>,
    pub filled: Vec<(Vec<DVec3>, Option<i64>)>,
}

struct Bytes<'a>(&'a [u8]);

impl<'a> Bytes<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let (part, rest) = self.0.split_at_checked(n)?;
        self.0 = rest;
        Some(part)
    }

    fn whole(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }

    fn real(&mut self) -> Option<f64> {
        let x = f64::from_le_bytes(self.take(8)?.try_into().ok()?);
        x.is_finite().then_some(x)
    }

    fn point(&mut self) -> Option<DVec3> {
        Some(DVec3::new(self.real()?, self.real()?, self.real()?))
    }

    fn points(&mut self) -> Option<Vec<DVec3>> {
        let n = self.whole()? as usize;
        (n <= self.0.len() / 24).then(|| (0..n).map_while(|_| self.point()).collect())
    }

    /// Letters of two bytes up to a zero, filled up to four bytes.
    fn text(&mut self) -> Option<String> {
        let end = self.0.as_chunks::<2>().0.iter().position(|c| *c == [0, 0])?;
        let raw = self.take((2 * (end + 1)).next_multiple_of(4).min(self.0.len()))?;
        let letters = raw[..2 * end].as_chunks::<2>().0.iter().map(|c| u16::from_le_bytes(*c));
        Some(char::decode_utf16(letters).map(|c| c.unwrap_or(char::REPLACEMENT_CHARACTER)).collect())
    }
}

/// The picture of an entity, when it has one that shows something.
pub(super) fn preview(i: &Item) -> Option<Preview> {
    let mut data = Vec::new();
    // It stands before the entity's own data.
    let before = i.pairs.iter().take_while(|p| p.code != 100 || p.text().trim_ascii() == b"AcDbEntity");
    for p in before.filter(|p| p.code == 310) {
        let raw = p.text().trim_ascii();
        let digits: Option<Vec<u32>> = raw.iter().map(|b| char::from(*b).to_digit(16)).collect();
        // Text files have two digits for a byte.
        match digits {
            Some(all) => data.extend(all.as_chunks::<2>().0.iter().map(|[a, b]| (16 * a + b) as u8)),
            None => data.extend_from_slice(raw),
        }
    }
    records(&data)
}

fn records(data: &[u8]) -> Option<Preview> {
    let mut rest = Bytes(data);
    // Its size and the number of records.
    rest.take(8)?;
    let mut out = Preview::default();
    let mut color = None;
    while let (Some(size), Some(kind)) = (rest.whole(), rest.whole()) {
        let Some(own) = (size as usize).checked_sub(8).and_then(|n| rest.take(n)) else { break };
        let mut own = Bytes(own);
        match kind {
            6 | 32 => out.lines.extend(own.points().filter(|l| l.len() > 1).map(|l| (l, color))),
            7 => out.filled.extend(own.points().filter(|l| l.len() > 2).map(|l| (l, color))),
            22 => color = own.whole().map(i64::from),
            38 => out.texts.extend(line(&mut own, color)),
            _ => {}
        }
    }
    (!out.texts.is_empty() || !out.lines.is_empty()).then_some(out)
}

fn line(own: &mut Bytes, color: Option<i64>) -> Option<SeenLine> {
    let (at, _, way) = (own.point()?, own.point()?, own.point()?);
    let words = own.text()?;
    own.take(8)?;
    let (height, width) = (own.real()?, own.real()?);
    // Its slant and tracking, then five marks.
    own.take(16 + 20)?;
    let (bold, italic) = (own.whole()? != 0, own.whole()? != 0);
    own.take(8)?;
    let family = own.text().unwrap_or_default();
    Some(SeenLine { at, way, words, height, width, family, bold, italic, color })
}

/// Where a text read from a picture stands: its anchor, counted from 1 row by row as in `MTEXT`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Stand {
    pub at: DVec2,
    pub place: i64,
}

impl SeenLine {
    fn letters(&self) -> Letters {
        Letters { font: Font::named(&self.family).ok().flatten(), bold: self.bold, width: self.width }
    }

    /// Where its ink begins and ends along the line.
    fn ink(&self) -> [f64; 2] {
        let rooms: Vec<_> = self.words.trim_end().chars().map(|c| letter_room(c, self.letters())).collect();
        let x = self.at.dot(self.way);
        let Some((first, last)) = rooms.first().zip(rooms.last()) else { return [x; 2] };
        let wide: f64 = rooms.iter().map(|r| r.0).sum();
        [x + self.height * first.1[0], x + self.height * (wide - last.1[1])]
    }
}

impl Preview {
    /// The pieces of each line of its text from the top; none for the empty lines there is room for.
    pub fn rows(&self) -> Vec<Vec<&SeenLine>> {
        let Some(first) = self.texts.first() else { return Vec::new() };
        let up = DVec3::Z.cross(first.way).normalize_or(DVec3::Y);
        let gaps: Vec<f64> = self.texts.windows(2).map(|w| (w[0].at - w[1].at).dot(up)).collect();
        let pitch = gaps.iter().copied().filter(|g| *g > 1.2 * first.height).fold(f64::INFINITY, f64::min);
        let mut out = vec![vec![first]];
        for (t, gap) in self.texts[1..].iter().zip(gaps) {
            if gap.abs() < 0.5 * first.height {
                out.last_mut().expect("never empty").push(t);
                continue;
            }
            let empty = if pitch.is_finite() { ((gap / pitch).round() - 1.0).clamp(0.0, 20.0) as usize } else { 0 };
            out.extend(std::iter::repeat_n(Vec::new(), empty));
            out.push(vec![t]);
        }
        out
    }

    /// Its text with the codes of an `MTEXT`, for letters `usual` wide.
    pub fn paragraph(&self, usual: f64) -> String {
        let Some(first) = self.texts.first() else { return String::new() };
        let mut out = String::new();
        let mut now = SeenLine { family: String::new(), width: usual, ..first.clone() };
        for (n, row) in self.rows().into_iter().enumerate() {
            if n > 0 {
                out.push_str("\\P");
            }
            for t in row {
                if !t.family.is_empty() && (&t.family, t.bold, t.italic) != (&now.family, now.bold, now.italic) {
                    out += &format!("\\f{}|b{}|i{}|c0|p34;", t.family, u8::from(t.bold), u8::from(t.italic));
                }
                if (t.height - now.height).abs() > 1e-6 * now.height {
                    out += &format!("\\H{};", t.height);
                }
                if (t.width - now.width).abs() > 1e-6 {
                    out += &format!("\\W{};", t.width);
                }
                if t.color != now.color && let Some(Ink::Index(c)) = raw_color(t.color) {
                    out += &format!("\\C{c};");
                }
                for c in t.words.chars() {
                    if matches!(c, '\\' | '{' | '}') {
                        out.push('\\');
                    }
                    out.push(c);
                    // What follows it would be a code.
                    if c == '^' {
                        out.push(' ');
                    }
                }
                now = t.clone();
            }
        }
        out
    }

    /// Where its text stands, by the edge its lines share. A single line starts at the leader, which
    /// `leftward` ones end at.
    pub fn stand(&self, leftward: bool) -> Option<Stand> {
        let first = self.texts.first()?;
        let rows = self.rows();
        let ends = |row: &Vec<&SeenLine>| Some([row.first()?.ink()[0], row.last()?.ink()[1]]);
        let inks: Vec<[f64; 2]> = rows.iter().filter_map(ends).collect();
        let edge = |share: f64| {
            let all = inks.iter().map(|[a, b]| a + share * (b - a));
            let (lo, hi) = all.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x), hi.max(x)));
            (hi - lo, 0.5 * (lo + hi))
        };
        let edges = [edge(0.0), edge(0.5), edge(1.0)];
        let n = match inks.len() {
            1 => 2 * usize::from(leftward),
            _ => (0..3).min_by(|a, b| edges[*a].0.total_cmp(&edges[*b].0))?,
        };
        let up = DVec3::Z.cross(first.way);
        let at = first.at + first.way * (edges[n].1 - first.at.dot(first.way)) + up * first.height;
        Some(Stand { at: at.truncate(), place: n as i64 + 1 })
    }

    /// Its lines, those that go on from each other as one.
    pub fn joined(&self) -> Vec<(Vec<DVec3>, Option<i64>)> {
        let mut out: Vec<(Vec<DVec3>, Option<i64>)> = Vec::new();
        for (line, color) in &self.lines {
            match out.last_mut() {
                Some((last, c)) if c == color && last.last().is_some_and(|p| p.distance(line[0]) < 1e-6) => last.extend(&line[1..]),
                _ => out.push((line.clone(), *color)),
            }
        }
        out
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;

    fn record(kind: u32, data: &[u8]) -> Vec<u8> {
        [&(data.len() as u32 + 8).to_le_bytes()[..], &kind.to_le_bytes(), data].concat()
    }

    fn reals(all: &[f64]) -> Vec<u8> {
        all.iter().flat_map(|x| x.to_le_bytes()).collect()
    }

    fn letters(text: &str) -> Vec<u8> {
        let mut out: Vec<u8> = text.encode_utf16().chain([0]).flat_map(u16::to_le_bytes).collect();
        out.resize(out.len().next_multiple_of(4), 0);
        out
    }

    /// A picture of a leader and the lines of a text, each with its place, as the digits of a file.
    pub fn picture(leader: &[[f64; 2]], texts: &[(&str, [f64; 2])], height: f64) -> String {
        let mut all = vec![record(22, &0xC300_0001u32.to_le_bytes())];
        let points: Vec<f64> = leader.iter().flat_map(|p| [p[0], p[1], 0.0]).collect();
        all.push(record(6, &[&(leader.len() as u32).to_le_bytes()[..], &reals(&points)].concat()));
        all.push(record(22, &0xC300_0005u32.to_le_bytes()));
        for (words, [x, y]) in texts {
            let marks: Vec<u8> = [0u32, 0, 0, 0, 0, 1, 0, 0, 34].iter().flat_map(|n| n.to_le_bytes()).collect();
            let place = reals(&[*x, *y, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0]);
            let sizes = reals(&[height, 1.0, 0.0, 1.0]);
            all.push(record(38, &[place, letters(words), vec![0; 8], sizes, marks, letters("Arial"), letters("arialbd.ttf"), letters("")].concat()));
        }
        let body = all.concat();
        let whole = [&(body.len() as u32 + 8).to_le_bytes()[..], &(all.len() as u32).to_le_bytes(), &body].concat();
        whole.iter().map(|b| format!("{b:02X}")).collect()
    }

    pub fn bytes(digits: &str) -> Vec<u8> {
        (0..digits.len() / 2).map(|k| u8::from_str_radix(&digits[2 * k..2 * k + 2], 16).unwrap()).collect()
    }

    #[test]
    fn a_picture_gives_back_its_lines_and_words() {
        let texts = [("HALL:", [40.0, 100.0]), ("(2X) LAMPS – 95", [40.0, 93.0]), ("BY OTHERS", [40.0, 89.5])];
        let data = bytes(&picture(&[[0.0, 0.0], [30.0, 101.0]], &texts, 2.0));
        let got = records(&data).unwrap();
        assert_eq!(got.lines, [(vec![DVec3::ZERO, DVec3::new(30.0, 101.0, 0.0)], Some(0xC300_0001))]);
        // The gap after the first line has room for one more.
        assert_eq!(got.paragraph(1.0), r"\fArial|b1|i0|c0|p34;HALL:\P\P(2X) LAMPS – 95\PBY OTHERS");
        let first = &got.texts[0];
        assert_eq!((first.at, first.height, first.width), (DVec3::new(40.0, 100.0, 0.0), 2.0, 1.0));
        assert_eq!((first.family.as_str(), first.bold, first.italic, first.color), ("Arial", true, false, Some(0xC300_0005)));
        // Its lines begin together: the first letter of each less what is empty before it.
        let stand = got.stand(true).unwrap();
        assert!(stand.place == 1 && (stand.at - DVec2::new(40.2, 102.0)).length() < 0.05, "{stand:?}");
        // Cut anywhere, it gives what is whole.
        for n in 0..data.len() {
            let part = records(&data[..n]).unwrap_or_default();
            assert!(part.texts.len() <= 3 && part.texts.iter().zip(&got.texts).all(|(a, b)| a == b), "{n}");
        }
    }
}
