//! Texts: single lines, paragraphs and attributes.

use std::collections::BTreeMap;

use glam::{DVec2, DVec3};

use super::build::{Build, plane_axes};
use super::letters::{thai_from_keys, thai_in_western};
use super::pairs::Item;
use super::tables::letter_width;
use crate::drawing::text::{LINE_PITCH, wrap};
use crate::drawing::{Align, Font, Letters as Lettering, Shape, VAlign};

/// A text in its own plane, in the file's unit.
#[derive(Debug, Clone)]
pub(super) struct Written {
    pub at: DVec3,
    pub height: f64,
    pub text: String,
    pub angle: f64,
    pub align: Align,
    pub valign: VAlign,
    pub stored: Stored,
    /// The odd SHX font it is in.
    pub font: Option<String>,
}

/// How a file holds the letters of a text.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Stored {
    Plainly,
    /// Thai as the Western letters with the same codes.
    AsWestern,
    /// Thai as the keys it was typed with.
    AsKeys,
}

impl Written {
    pub fn shape(&self) -> Shape {
        let Self { at, height, angle, align, valign, .. } = *self;
        Shape::Text { at: at.truncate(), height, text: self.text.clone(), angle, align, valign }
    }
}

/// How far letters such as `g` reach under the line, in capital heights.
const BELOW_LINE: f64 = 1.0 / 3.0;

/// Whether a paragraph's codes set a font.
fn holds_font(raw: &[u8]) -> bool {
    raw.windows(2).any(|w| w == b"\\f" || w == b"\\F")
}

/// Wrap a text to its width, but into no more lines than CAD made of it, told by the height it takes
/// there: with narrower fonts than Locust counts with, more fits on a line.
fn wrap_as_shown(text: &str, width: f64, height: Option<f64>) -> String {
    let most = height.filter(|h| *h > 0.0).map(|h| ((h - 1.0) / LINE_PITCH).round().max(0.0) as usize + 1);
    let most = most.unwrap_or(usize::MAX).max(text.split('\n').count());
    let tries = [1.0, 1.1, 1.2, 1.35, 1.5, 1.75, 2.0];
    let lines = tries.into_iter().map(|k| wrap(text, width * k)).find(|l| l.len() <= most);
    lines.unwrap_or_else(|| wrap(text, width * 1.1)).join("\n")
}

impl<'a, 'f> Build<'a, 'f> {
    /// How a text is written, by its style and, for single lines, its own width.
    fn style_letters(&self, i: &Item<'a, 'f>) -> Lettering {
        let style = self.letters.name(i.text(7).unwrap_or(b"Standard")).to_uppercase();
        let style = self.tables.styles.get(&style).map(|s| s.lettering).unwrap_or_default();
        match i.kind {
            "MTEXT" => style,
            "TEXT" | "ATTRIB" | "ATTDEF" => Lettering { width: letter_width(i.real(41)), ..style },
            _ => Lettering::default(),
        }
    }

    /// The same for the letters as they are here: Thai that was stored as other letters, for a font
    /// that shows those as Thai, is Thai now and needs another font.
    pub fn lettering(&self, i: &Item<'a, 'f>, stored: Stored) -> Lettering {
        let own = self.style_letters(i);
        let keeps = |f: &Font| stored == Stored::Plainly || !f.is_shx();
        Lettering { font: own.font.filter(keeps), ..own }
    }

    /// How the letters of a text are stored, without all else about it.
    fn stored(&self, i: &Item<'a, 'f>) -> Stored {
        let text = match i.kind {
            "MTEXT" => self.letters.paragraph(&self.joined(i.pairs, &[3, 1])).text,
            _ => self.letters.line(i.text(1).unwrap_or(b"")),
        };
        self.seen_letters(i, text).1
    }

    /// Give every layer whose texts all have the same letters those letters, so that what is added to
    /// it looks like them. On other layers each text says for itself how it is written.
    pub fn letter_layers(&mut self, texts: impl Iterator<Item = &'f Item<'a, 'f>>) {
        let mut layers: BTreeMap<usize, Option<Lettering>> = BTreeMap::new();
        for i in texts.filter(|i| ["TEXT", "MTEXT", "ATTRIB", "ATTDEF"].contains(&i.kind)) {
            let layer = self.tables.layer_named(self.letters.name(i.text(8).unwrap_or(b"0")));
            let own = self.lettering(i, self.stored(i));
            let all = layers.entry(layer).or_insert(Some(own));
            if *all != Some(own) {
                *all = None;
            }
        }
        for (layer, letters) in layers {
            self.tables.layers[layer].letters = letters.unwrap_or_default();
        }
    }

    /// The letters of a text of `i` as they are seen, how they were stored, and the odd font they are
    /// in, if that matters.
    fn seen_letters(&self, i: &Item<'a, 'f>, text: String) -> (String, Stored, Option<String>) {
        let style = self.letters.name(i.text(7).unwrap_or(b"Standard")).to_uppercase();
        let style = self.tables.styles.get(&style);
        // A paragraph can say another font than its style.
        let other_font = i.kind == "MTEXT" && i.pairs.iter().any(|p| [1, 3].contains(&p.code) && holds_font(p.text()));
        if !other_font
            && style.is_some_and(|s| s.thai_keys)
            && let Some(thai) = thai_from_keys(&text)
        {
            return (thai, Stored::AsKeys, None);
        }
        let font = style.and_then(|s| s.odd_font.clone());
        match thai_in_western(&text) {
            Some(thai) => (thai, Stored::AsWestern, font),
            None => (text, Stored::Plainly, font),
        }
    }

    /// Say what is worth knowing about a text's letters.
    pub fn note_letters(&mut self, t: &Written) {
        match t.stored {
            Stored::Plainly => {}
            Stored::AsWestern => {
                self.notes.count("# Thai texts were stored as Western letters (they need a Thai SHX font in CAD) and were read as Thai");
            }
            Stored::AsKeys => self.notes.count(
                "# texts in Thai SHX fonts were stored as the keys of a Thai keyboard (Kedmanee) and were read as Thai",
            ),
        }
        if let Some(font) = t.font.as_ref().filter(|_| t.text.chars().any(|c| c.is_ascii_alphabetic())) {
            self.notes.name(
                "texts are shown in Locust's own letters. If one of these SHX fonts shows Latin letters as Thai or as symbols, the Latin letters are seen here: #",
                font,
            );
        }
    }

    /// `TEXT`, unless it is empty.
    pub fn text(&self, i: &Item<'a, 'f>) -> Option<Written> {
        self.text_of(i, false).filter(|t| !t.text.trim().is_empty())
    }

    /// `TEXT`, or with `attribute` an `ATTRIB` or `ATTDEF`, which keep the height of their anchor
    /// under another code.
    pub fn text_of(&self, i: &Item<'a, 'f>, attribute: bool) -> Option<Written> {
        let attribute = attribute || i.kind == "ATTRIB";
        let first = i.point(10)?;
        let height = i.real(40).filter(|h| *h > 0.0)?;
        let (text, stored, font) = self.seen_letters(i, self.letters.line(i.text(1).unwrap_or(b"")));
        let across = i.flags(72);
        let up = i.flags(if attribute { 74 } else { 73 });
        let mut angle = i.real(50).unwrap_or(0.0).to_radians();
        let mut at = first;
        let second = i.point(11);
        let (mut align, mut valign) = match across {
            1 | 4 => (Align::Center, VAlign::Base),
            2 => (Align::Right, VAlign::Base),
            _ => (Align::Left, VAlign::Base),
        };
        match (across, second) {
            // Stretched between two points: here in the middle between them.
            (3 | 5, Some(end)) => {
                let along = (end - first).truncate();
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
                1 => at += (DVec2::from_angle(angle).perp() * BELOW_LINE * height).extend(0.0),
                _ => {}
            }
        }
        // Drawn backwards or upside down: here it stays readable, in the same place.
        let drawn = i.flags(71);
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
        Some(Written { at, height, text, angle, align, valign, stored, font })
    }

    /// `MTEXT`, unless it is empty.
    pub fn paragraph(&self, i: &Item<'a, 'f>) -> Option<Written> {
        let axes = plane_axes(i.point(210).unwrap_or(DVec3::Z)).transpose();
        // The direction given last counts.
        let turned = i.pairs.iter().rev().find(|p| p.code == 50 || p.code == 11).map(|p| p.code);
        let angle = match (turned, i.point(11)) {
            (Some(11), Some(way)) => (axes * way).truncate().to_angle(),
            _ => i.real(50).unwrap_or(0.0).to_radians(),
        };
        let place = i.whole(71).unwrap_or(1);
        self.wrapped(i, &self.joined(i.pairs, &[3, 1]), axes * i.point(10)?, i.real(40), i.real(41), angle, place)
    }

    /// A text of several lines, wrapped to its width. `place` counts its anchors from 1, row by row.
    #[allow(clippy::too_many_arguments)]
    pub fn wrapped(
        &self,
        i: &Item<'a, 'f>,
        raw: &[u8],
        at: DVec3,
        height: Option<f64>,
        width: Option<f64>,
        angle: f64,
        place: i64,
    ) -> Option<Written> {
        let read = self.letters.paragraph(raw);
        let usual = height.filter(|h| *h > 0.0).unwrap_or(1.0);
        let height = match read.height {
            Some((h, false)) => h,
            Some((k, true)) => k * usual,
            None => usual,
        };
        let (text, stored, font) = self.seen_letters(i, read.text);
        if text.trim().is_empty() {
            return None;
        }
        let text = match width.filter(|w| *w > 0.0) {
            Some(w) => wrap_as_shown(&text, w / height / self.lettering(i, stored).stretch_of(&text), i.real(43).filter(|_| i.kind == "MTEXT").map(|h| h / height)),
            None => text.lines().map(str::trim_end).collect::<Vec<_>>().join("\n"),
        };
        let place = place.clamp(1, 9) - 1;
        let align = [Align::Left, Align::Center, Align::Right][place as usize % 3];
        let valign = [VAlign::Top, VAlign::Middle, VAlign::Base][place as usize / 3];
        // Lines set to another side of the text's own box.
        let mut at = at;
        let align = match (read.align, width.filter(|w| *w > 0.0)) {
            (Some(own), Some(w)) if own != align => {
                let step = |a: Align| match a {
                    Align::Left => 0.0,
                    Align::Center => 0.5,
                    Align::Right => 1.0,
                };
                at += (DVec2::from_angle(angle) * w * (step(own) - step(align))).extend(0.0);
                own
            }
            _ => align,
        };
        Some(Written { at, height, text, angle, align, valign, stored, font })
    }
}
