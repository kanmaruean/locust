//! The fonts of a file's texts: the `Standard` style, and one more for each other way letters are
//! written.

use std::cell::{Cell, RefCell};
use std::io::Write;

use super::tables::FileLayer;
use super::{Dxf, STYLE_STANDARD, STYLE_STANDARD_NAME, T_STYLE, dxf_text};
use crate::drawing::font::is_thai;
use crate::drawing::{Font, Letters, TextStyle, layer_name};
use crate::error::Result;

/// The text styles a file needs besides `Standard`: those of its layers, then the ones its texts turn
/// out to have while they are written.
#[derive(Default)]
pub(super) struct Fonts {
    kinds: RefCell<Vec<Letters>>,
    /// How many are those of layers, and the handles of the first of each sort.
    of_layers: usize,
    first: Cell<u32>,
    rest: Cell<u32>,
    /// A text in the usual font has Thai letters.
    thai: Cell<bool>,
    /// Names that text styles from files have.
    taken: Vec<String>,
}

impl Fonts {
    pub fn of(layers: &[FileLayer], taken: Vec<String>) -> Self {
        let mut kinds: Vec<Letters> = Vec::new();
        for l in layers.iter().filter(|l| !l.linked && l.layer.letters != Letters::default()) {
            let letters = l.layer.letters.for_text("");
            if letters != Letters::default() && !kinds.contains(&letters) {
                kinds.push(letters);
            }
        }
        Self { of_layers: kinds.len(), kinds: RefCell::new(kinds), taken, ..Self::default() }
    }

    /// Take handles for the styles of layers from `first` on; returns the next free one.
    pub fn number(&self, first: u32) -> u32 {
        self.first.set(first);
        first + self.of_layers as u32
    }

    /// The same for the other styles, once everything that uses one is written.
    pub fn number_rest(&self, first: u32) -> u32 {
        self.rest.set(first);
        first + (self.kinds.borrow().len() - self.of_layers) as u32
    }

    /// The name of the text style for `letters`, which the file will have.
    pub fn style(&self, letters: Letters) -> String {
        if letters != Letters::default() && !self.kinds.borrow().contains(&letters) {
            self.kinds.borrow_mut().push(letters);
        }
        self.name(letters)
    }

    /// The same for a text written in it.
    pub fn style_for(&self, letters: Letters, text: &str) -> String {
        if letters.font.is_none() && is_thai(text) {
            self.thai.set(true);
        }
        self.style(letters)
    }

    /// The name of a style, with a number where an earlier one has the same.
    fn name(&self, letters: Letters) -> String {
        let name = style_name(letters);
        let kinds = self.kinds.borrow();
        let before = kinds.iter().take_while(|k| **k != letters).filter(|k| style_name(**k) == name).count();
        let all = std::iter::once(name.clone()).chain((2..).map(|k| format!("{name}_{k}")));
        all.filter(|n| !self.taken.iter().any(|t| t.eq_ignore_ascii_case(n))).nth(before).unwrap_or(name)
    }

    pub fn handle(&self, letters: Letters) -> u32 {
        match self.kinds.borrow().iter().position(|k| *k == letters) {
            Some(i) if i < self.of_layers => self.first.get() + i as u32,
            Some(i) => self.rest.get() + (i - self.of_layers) as u32,
            None => STYLE_STANDARD,
        }
    }
}

/// `Standard`, `BOLD`, `NARROW-85` or `BOLD-NARROW-85`, and for fonts of their own `ARIAL-NARROW-BOLD`
/// or `ROMANS-W85`.
pub(super) fn style_name(letters: Letters) -> String {
    let width = (letters.width * 100.0).round();
    let mut words = Vec::new();
    if let Some(font) = letters.font {
        let stem = if font.is_file() { font.name().rsplit_once('.').map_or(font.name(), |n| n.0) } else { font.name() };
        words.push(layer_name(stem).split_whitespace().collect::<Vec<_>>().join("-").to_uppercase());
    }
    if letters.bold {
        words.push("BOLD".to_string());
    }
    if letters.width != 1.0 {
        words.push(match letters.font {
            Some(_) => format!("W{width}"),
            None => format!("{}-{width}", if letters.width < 1.0 { "NARROW" } else { "WIDE" }),
        });
    }
    if words.is_empty() { STYLE_STANDARD_NAME.to_string() } else { dxf_text(&words.join("-")) }
}

/// The file and the family of the text style for `letters`; in the usual font where nothing is Thai.
fn font_of(letters: Letters) -> (&'static str, Option<(&'static str, u32)>) {
    let class = |font: Font| font.class() | (letters.bold as u32) << 25;
    match (letters.font, letters.bold) {
        (Some(font), bold) => (font.file(bold), (!font.is_file()).then(|| (font.name(), class(font)))),
        (None, false) => ("arial.ttf", None),
        (None, true) => ("arialbd.ttf", None),
    }
}

/// The letters whose text style here is just like one that came with a file, name and all.
pub(super) fn same_style(style: &TextStyle) -> Option<Letters> {
    let own = style.letters();
    let plain = style.height == 0.0 && style.oblique == 0.0 && style.flags == [0, 0] && style.big_font.is_empty();
    let family = style.family.as_ref().map(|f| (f.0.as_str(), f.1));
    let same = |l: &Letters| {
        let (file, name) = font_of(*l);
        style.font.eq_ignore_ascii_case(file) && family == name.map(|n| (n.0, i64::from(n.1))) && style.name.eq_ignore_ascii_case(&style_name(*l))
    };
    [own, Letters { font: None, ..own }].into_iter().filter(|_| plain).find(same)
}

impl<W: Write> Dxf<'_, W> {
    /// The table of text styles. The usual font is Arial, unless something written into `bodies` in it
    /// has Thai letters, which Arial lacks: AutoCAD would show them as boxes. Microsoft Sans Serif has
    /// them as well as Latin ones as wide as Arial's, and Tahoma has bold ones; both come with every
    /// Windows. Fonts that were chosen stay what they are.
    pub(super) fn text_styles<'b>(&mut self, bodies: impl IntoIterator<Item = &'b [u8]>) -> Result<()> {
        let fonts = &self.tables.fonts;
        let kinds = fonts.kinds.borrow().clone();
        // Thai is U+0E01 to U+0E5B, written as `\U+0E01`.
        let written = |body: &[u8]| body.windows(6).any(|w| w.starts_with(b"\\U+0E") && w[5] < b'8');
        let chosen = kinds.iter().any(|k| k.font.is_some());
        let thai = fonts.thai.get() || !chosen && bodies.into_iter().any(written);
        self.table("STYLE", T_STYLE, 1 + kinds.len() + self.tables.own.len())?;
        for letters in std::iter::once(Letters::default()).chain(kinds) {
            self.record("STYLE", fonts.handle(letters), T_STYLE, "AcDbTextStyleTableRecord", &fonts.name(letters))?;
            self.put(70, 0)?;
            for (code, v) in [(40, 0.0), (41, letters.width), (50, 0.0)] {
                self.num(code, v)?;
            }
            self.put(71, 0)?;
            self.num(42, 2.5)?;
            let (file, family) = match (letters.font, letters.bold) {
                (None, false) if thai => ("micross.ttf", Some(("Microsoft Sans Serif", 34))),
                (None, true) if thai => ("tahomabd.ttf", Some(("Tahoma", 34 | 1 << 25))),
                _ => font_of(letters),
            };
            self.put(3, dxf_text(file))?;
            self.put(4, "")?;
            if let Some((family, kind)) = family {
                // The name too, which AutoCAD goes by before the file.
                self.put(1001, "ACAD")?;
                self.put(1000, dxf_text(family))?;
                self.put(1071, kind)?;
            }
        }
        self.own_styles()?;
        self.put(0, "ENDTAB")
    }
}
