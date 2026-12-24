//! The fonts of a file's texts: the `Standard` style, and one more for each other way letters are
//! written on some layer.

use std::cell::Cell;
use std::collections::BTreeMap;
use std::io::Write;

use super::tables::FileLayer;
use super::{Dxf, STYLE_STANDARD, STYLE_STANDARD_NAME, T_STYLE};
use crate::drawing::Letters;
use crate::error::Result;

/// The text styles a file needs besides `Standard`.
#[derive(Default)]
pub(super) struct Fonts {
    /// How letters are written on the layers where that is not the usual way, by the layer's name.
    layers: BTreeMap<String, Letters>,
    kinds: Vec<Letters>,
    /// Handle of the first style.
    first: Cell<u32>,
}

impl Fonts {
    pub fn of(layers: &[FileLayer]) -> Self {
        let mut f = Self::default();
        for l in layers.iter().filter(|l| !l.linked && l.layer.letters != Letters::default()) {
            f.layers.insert(l.name.clone(), l.layer.letters);
            if !f.kinds.contains(&l.layer.letters) {
                f.kinds.push(l.layer.letters);
            }
        }
        f
    }

    /// Take handles from `first` on; returns the next free one.
    pub fn number(&self, first: u32) -> u32 {
        self.first.set(first);
        first + self.kinds.len() as u32
    }

    /// How letters are written on a layer.
    pub fn on(&self, layer: &str) -> Letters {
        self.layers.get(layer).copied().unwrap_or_default()
    }

    /// The text style for a layer.
    pub fn style(&self, layer: &str) -> String {
        style_name(self.on(layer))
    }
}

/// `Standard`, `BOLD`, `NARROW-85` or `BOLD-NARROW-85`.
fn style_name(letters: Letters) -> String {
    let mut words = Vec::new();
    if letters.bold {
        words.push("BOLD".to_string());
    }
    if letters.width != 1.0 {
        let name = if letters.width < 1.0 { "NARROW" } else { "WIDE" };
        words.push(format!("{name}-{}", (letters.width * 100.0).round()));
    }
    if words.is_empty() { STYLE_STANDARD_NAME.to_string() } else { words.join("-") }
}

impl<W: Write> Dxf<'_, W> {
    /// The table of text styles. The font is Arial, unless something written into `bodies` has Thai
    /// letters, which Arial lacks: AutoCAD would show them as boxes. Microsoft Sans Serif has them
    /// as well as Latin ones as wide as Arial's, and Tahoma has bold ones; both come with every
    /// Windows.
    pub(super) fn text_styles<'b>(&mut self, bodies: impl IntoIterator<Item = &'b [u8]>) -> Result<()> {
        // Thai is U+0E01 to U+0E5B, written as `\U+0E01`.
        let thai = |body: &[u8]| body.windows(6).any(|w| w.starts_with(b"\\U+0E") && w[5] < b'8');
        let thai = bodies.into_iter().any(thai);
        let first = self.tables.fonts.first.get();
        let kinds = self.tables.fonts.kinds.iter().copied().zip(first..);
        let all: Vec<(Letters, u32)> = std::iter::once((Letters::default(), STYLE_STANDARD)).chain(kinds).collect();
        self.table("STYLE", T_STYLE, all.len() + self.tables.own.len())?;
        for (letters, handle) in all {
            self.record("STYLE", handle, T_STYLE, "AcDbTextStyleTableRecord", &style_name(letters))?;
            self.put(70, 0)?;
            for (code, v) in [(40, 0.0), (41, letters.width), (50, 0.0)] {
                self.num(code, v)?;
            }
            self.put(71, 0)?;
            self.num(42, 2.5)?;
            self.put(3, match (thai, letters.bold) {
                (false, false) => "arial.ttf",
                (false, true) => "arialbd.ttf",
                (true, false) => "micross.ttf",
                (true, true) => "tahomabd.ttf",
            })?;
            self.put(4, "")?;
            if thai {
                // The name too, for systems that call the file something else; 34: letters of any
                // width, and bit 25: bold.
                self.put(1001, "ACAD")?;
                self.put(1000, if letters.bold { "Tahoma" } else { "Microsoft Sans Serif" })?;
                self.put(1071, 34 | (letters.bold as u32) << 25)?;
            }
        }
        self.own_styles()?;
        self.put(0, "ENDTAB")
    }
}
