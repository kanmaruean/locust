//! The tables of a DXF file: layers, line types, text and dimension styles, and the settings of its
//! header.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;

use super::dimstyles::Record;
use super::letters::Letters;
use super::pairs::{Item, Pair, Sections, items};
use crate::drawing::font::{CAD_FONTS, is_bold_file};
use crate::drawing::{Font, Ink, Layer, Letters as Lettering, Linetype, Pen, TextStyle, nearest_index};

/// A text style.
#[derive(Debug, Clone, Default)]
pub(super) struct Style {
    /// The `.shx` font it is drawn in, when it is none of AutoCAD's own.
    pub odd_font: Option<String>,
    /// Its font draws the letters of a Thai keyboard's keys.
    pub thai_keys: bool,
    /// Its font, and how bold and wide it is.
    pub lettering: Lettering,
}

/// What a dimension style says about the arrows of leaders.
#[derive(Debug, Clone, Default)]
pub(super) struct DimSizes {
    pub scale: Option<f64>,
    pub arrow: Option<f64>,
    /// The handle of the block drawn in place of an arrow.
    pub head: Option<Vec<u8>>,
}

/// A layer that belongs to another file (`PLAN|WALLS`).
pub(super) struct Foreign {
    pub reference: String,
    pub layer: Layer,
}

#[derive(Default)]
pub(super) struct Tables<'a> {
    header: HashMap<&'a [u8], Vec<Pair<'a>>>,
    pub layers: Vec<Layer>,
    /// Place in `layers` by name in upper case.
    pub layer_index: HashMap<String, usize>,
    pub foreign: Vec<Foreign>,
    linetypes: HashMap<String, Linetype>,
    pub styles: HashMap<String, Style>,
    /// The same as the file has them, by name in upper case and by handle.
    pub text_styles: HashMap<String, Arc<TextStyle>>,
    pub style_handles: HashMap<String, Arc<TextStyle>>,
    /// Layer names by handle.
    pub layer_handles: HashMap<String, String>,
    /// Line types and weights stay the file's own.
    exact: bool,
    /// How much of what is behind shows through what lies on a layer, from 0 to 1, by its place.
    pub see_through: HashMap<usize, f64>,
    pub dimstyles: HashMap<String, DimSizes>,
    /// Everything dimension styles say.
    pub dim_records: Vec<Record<'a>>,
    /// Block names by the handle of their record.
    pub block_names: HashMap<String, String>,
    /// For the nameless blocks CAD programs make of a dynamic block, the handle of the block they
    /// show.
    pub shows: HashMap<String, String>,
    /// The same where the file has the name of that block.
    pub true_names: HashMap<String, String>,
    /// Blocks, by name in upper case, that are shown only at the scales they were made for.
    pub annotative: HashSet<String>,
    colors: BTreeMap<i64, u8>,
}

/// The nearest line type Locust has, by the lengths of its dashes and, between two of the same
/// kind, its name.
fn nearest_linetype(name: &str, dashes: &[f64]) -> Linetype {
    if let Some(l) = Linetype::from_name(name) {
        return l;
    }
    let name = name.to_uppercase();
    let says = |words: &[&str]| words.iter().any(|w| name.contains(w));
    let marks: Vec<f64> = dashes.iter().copied().filter(|d| *d >= 0.0).collect();
    let longest = marks.iter().copied().fold(0.0, f64::max);
    if dashes.len() < 2 {
        // Without its pattern only the name tells.
        return if says(&["CENTER", "CENTRE", "DASHDOT", "PHANTOM", "DIVIDE", "AXIS"]) {
            Linetype::Center
        } else if says(&["HIDDEN", "DOT"]) {
            Linetype::Hidden
        } else if says(&["DASH"]) {
            Linetype::Dashed
        } else {
            Linetype::Continuous
        };
    }
    if marks.iter().any(|m| *m < 0.6 * longest) {
        Linetype::Center
    } else if says(&["DASH"]) {
        Linetype::Dashed
    } else {
        // Rows of dots, and dashes of one length.
        Linetype::Hidden
    }
}

/// The font's name without folders and ending, when it is an SHX font AutoCAD doesn't come with.
fn odd_font(file: &str) -> Option<String> {
    let name = file.rsplit(['\\', '/']).next().unwrap_or(file).trim();
    let lower = name.to_lowercase();
    if lower.is_empty() || lower.ends_with(".ttf") || lower.ends_with(".ttc") || lower.ends_with(".otf") {
        return None;
    }
    let stem = lower.strip_suffix(".shx").unwrap_or(&lower);
    (!CAD_FONTS.contains(&stem)).then(|| format!("{}.shx", name.get(..stem.len()).unwrap_or(name)))
}

/// Whether a text style's font is a bold one, by what CAD programs note next to it or by the name of
/// its file (`arialbd.ttf`).
fn is_bold(style: &Item, file: &str) -> bool {
    const BOLD: i64 = 1 << 25;
    let noted = |p: &Pair| p.code == 1071 && p.whole().is_some_and(|n| n & BOLD != 0);
    style.extra.iter().any(noted) || is_bold_file(file)
}

/// A text style's font: the family CAD programs note next to it, which they go by themselves, or the
/// one its file has. None for the usual font as Locust writes it: Arial without a note, and in files
/// with Thai texts one of two others, in styles with names of Locust's.
fn font(style: &Item, name: &str, file: &str, letters: &Letters) -> Option<Font> {
    let own = name == "STANDARD" || ["BOLD", "NARROW-", "WIDE-"].iter().any(|start| name.starts_with(start));
    if own && ["micross.ttf", "tahomabd.ttf"].contains(&file) {
        return None;
    }
    let mut under = b"".as_slice();
    let family = style.extra.iter().find_map(|p| {
        if p.code == 1001 {
            under = p.text().trim_ascii();
        }
        (p.code == 1000 && under == b"ACAD").then(|| letters.name(p.text()))
    });
    let named = |name: &str| Font::named(name).ok().flatten();
    family.and_then(|f| named(&f)).or_else(|| named(file).filter(|f| f.name() != "Arial"))
}

/// Transparency as files keep it, from 0 to 1: a kind in the first byte, 2 for a value of its own,
/// and in the last one how solid it is.
pub(super) fn seen_through(raw: i64) -> Option<f64> {
    let [kind, _, _, solid] = (raw as u32).to_be_bytes();
    (kind == 2).then(|| 1.0 - f64::from(solid) / 255.0)
}

/// How wide letters are, as a part of their usual width: in hundredths, so that styles made from it
/// have names of their own.
pub(super) fn letter_width(k: Option<f64>) -> f64 {
    k.filter(|k| (0.1..=10.0).contains(k)).map_or(1.0, |k| (100.0 * k).round() / 100.0)
}

impl<'a> Tables<'a> {
    /// With `exact`, line types and weights stay the file's own.
    pub fn of(sections: &Sections<'a>, letters: &Letters, exact: bool) -> Self {
        let mut t = Self { header: header(&sections.header), exact, ..Self::default() };
        let all = items(&sections.tables);
        // Layers name line types, which can come after them.
        for i in all.iter().filter(|i| i.kind == "LTYPE") {
            let name = letters.name(i.text(2).unwrap_or(b""));
            let dashes: Vec<f64> = i.pairs.iter().filter(|p| p.code == 49).filter_map(Pair::real).collect();
            let about = letters.name(i.text(3).unwrap_or(b""));
            let own = Linetype::own(&name, &about, &dashes).filter(|_| exact);
            t.linetypes.insert(name.to_uppercase(), own.unwrap_or_else(|| nearest_linetype(&name, &dashes)));
        }
        for i in &all {
            match i.kind {
                "LAYER" => t.layer(i, letters),
                "STYLE" => {
                    let fonts = [3, 4].map(|c| i.text(c).map(|f| letters.name(f)).unwrap_or_default());
                    let odd_font = fonts.iter().find_map(|f| odd_font(f));
                    let thai_keys = odd_font.as_ref().is_some_and(|f| f.to_lowercase().starts_with("thai"));
                    let name = letters.name(i.text(2).unwrap_or(b"")).to_uppercase();
                    let lettering = Lettering {
                        font: font(i, &name, &fonts[0], letters),
                        bold: is_bold(i, &fonts[0]),
                        width: letter_width(i.real(41)),
                    };
                    t.text_style(i, name.clone(), fonts, letters);
                    t.styles.insert(name, Style { odd_font, thai_keys, lettering });
                }
                "DIMSTYLE" => {
                    let name = letters.name(i.text(2).unwrap_or(b""));
                    t.dim_records.push(Record { name: name.clone(), pairs: i.pairs.to_vec() });
                    let sizes = DimSizes { scale: i.real(40), arrow: i.real(41), head: i.text(341).map(<[u8]>::to_vec) };
                    t.dimstyles.insert(name.to_uppercase(), sizes);
                }
                "BLOCK_RECORD" => t.block_record(i, letters),
                _ => {}
            }
        }
        if t.layer_index.is_empty() || !t.layer_index.contains_key("0") {
            t.place(Layer::new("0", 7, Linetype::Continuous, 25));
        }
        t
    }

    fn layer(&mut self, i: &Item<'a, '_>, letters: &Letters) {
        let name = letters.name(i.text(2).unwrap_or(b""));
        let color = i.whole(62).unwrap_or(7);
        let color = match i.whole(420) {
            Some(rgb) => self.color(rgb),
            None => u8::try_from(color.unsigned_abs()).ok().filter(|c| *c > 0).unwrap_or(7),
        };
        let layer = Layer {
            linetype: i.text(6).map_or(Linetype::Continuous, |l| self.linetype(&letters.name(l)).unwrap_or(Linetype::Continuous)),
            lineweight: i.whole(370).and_then(|w| u16::try_from(w).ok()).filter(|w| *w <= 211).unwrap_or(25),
            frozen: i.flags(70) & 1 == 1,
            off: i.whole(62).is_some_and(|c| c < 0),
            usual_weight: self.exact && i.whole(370).is_none_or(|w| w < 0),
            plotted: i.whole(290) != Some(0) && !name.eq_ignore_ascii_case("DEFPOINTS"),
            ..Layer::new(name.clone(), color, Linetype::Continuous, 25)
        };
        if let Some(handle) = i.text(5) {
            self.layer_handles.insert(letters.name(handle).to_uppercase(), name.clone());
        }
        match name.split_once('|') {
            Some((reference, own)) if i.flags(70) & 16 == 16 => {
                let layer = Layer { name: own.to_string(), ..layer };
                self.foreign.push(Foreign { reference: reference.to_uppercase(), layer });
            }
            _ => {
                let place = self.place(layer);
                let mut under = b"".as_slice();
                for p in i.extra {
                    match p.code {
                        1001 => under = p.text().trim_ascii(),
                        1071 if under == b"AcCmTransparency" => {
                            self.see_through.extend(p.whole().and_then(seen_through).filter(|t| *t > 0.0).map(|t| (place, t)));
                        }
                        _ => {}
                    }
                }
            }
        }
    }

    fn text_style(&mut self, i: &Item<'a, '_>, key: String, fonts: [String; 2], letters: &Letters) {
        let mut under = b"".as_slice();
        let mut family = None;
        for p in i.extra {
            match p.code {
                1001 => under = p.text().trim_ascii(),
                1000 if under == b"ACAD" => family = Some((letters.name(p.text()), 0)),
                1071 if under == b"ACAD" => family = Some((family.map_or(String::new(), |f| f.0), p.whole().unwrap_or(0))),
                _ => {}
            }
        }
        let [font, big_font] = fonts;
        let style = Arc::new(TextStyle {
            name: letters.name(i.text(2).unwrap_or(b"")),
            font,
            big_font,
            family,
            height: i.real(40).unwrap_or(0.0).max(0.0),
            width: i.real(41).filter(|w| *w > 0.0).unwrap_or(1.0),
            oblique: i.real(50).unwrap_or(0.0),
            flags: [i.flags(70), i.flags(71)],
        });
        if let Some(handle) = i.text(5) {
            self.style_handles.insert(letters.name(handle).to_uppercase(), Arc::clone(&style));
        }
        self.text_styles.insert(key, style);
    }

    /// The place of a layer, added when there is none of its name.
    fn place(&mut self, layer: Layer) -> usize {
        *self.layer_index.entry(layer.name.to_uppercase()).or_insert_with(|| {
            self.layers.push(layer);
            self.layers.len() - 1
        })
    }

    /// The layer an entity names; one that is in no table is an ordinary black one.
    pub fn layer_named(&mut self, name: String) -> usize {
        let name = if name.is_empty() { "0".into() } else { name };
        self.place(Layer::new(name, 7, Linetype::Continuous, 25))
    }

    /// The nearest line type of a name; `None` for `ByLayer` and `ByBlock`.
    fn linetype(&self, name: &str) -> Option<Linetype> {
        let name = name.to_uppercase();
        match name.as_str() {
            "" | "BYLAYER" | "BYBLOCK" => None,
            _ => Some(self.linetypes.get(&name).copied().unwrap_or_else(|| nearest_linetype(&name, &[]))),
        }
    }

    fn block_record(&mut self, i: &Item<'a, '_>, letters: &Letters) {
        let Some(handle) = i.text(5) else { return };
        let handle = letters.name(handle).to_uppercase();
        let name = letters.name(i.text(2).unwrap_or(b""));
        if i.is_annotative() {
            self.annotative.insert(name.to_uppercase());
        }
        let mut under = b"".as_slice();
        for p in i.extra {
            match p.code {
                1001 => under = p.text().trim_ascii(),
                1005 if under == b"AcDbBlockRepBTag" => {
                    self.shows.insert(name.to_uppercase(), letters.name(p.text()).to_uppercase());
                }
                1000 if under == b"AcDbDynamicBlockTrueName" => {
                    self.true_names.insert(name.to_uppercase(), letters.name(p.text()));
                }
                _ => {}
            }
        }
        self.block_names.insert(handle, name);
    }

    /// The index nearest a true colour.
    fn color(&mut self, rgb: i64) -> u8 {
        let [_, r, g, b] = (rgb as u32).to_be_bytes();
        *self.colors.entry(rgb).or_insert_with(|| nearest_index([r, g, b]))
    }

    /// An entity's own colour, line type and line weight.
    pub fn look(&mut self, i: &Item<'a, '_>, letters: &Letters) -> (Ink, Pen) {
        let ink = match (i.whole(420), i.whole(62)) {
            (Some(rgb), _) => Ink::Index(self.color(rgb)),
            (_, Some(0)) => Ink::ByBlock,
            (_, Some(c @ 1..=255)) => Ink::Index(c as u8),
            _ => Ink::ByLayer,
        };
        let pen = Pen {
            linetype: i.text(6).and_then(|l| self.linetype(&letters.name(l))),
            lineweight: i.whole(370).and_then(|w| u16::try_from(w).ok()).filter(|w| *w <= 211),
            // -3 stands for the CAD program's usual one, and -1 and -2 for that of the layer or block.
            usual_weight: self.exact && i.whole(370) == Some(-3),
            linetype_by_block: i.text(6).is_some_and(|l| l.trim_ascii().eq_ignore_ascii_case(b"BYBLOCK")),
            weight_by_block: i.whole(370) == Some(-2),
            dashes: None,
        };
        (ink, pen)
    }

    /// A number of the header, such as `$INSUNITS`.
    pub fn number(&self, name: &str) -> Option<f64> {
        self.header.get(name.as_bytes())?.first()?.real()
    }

    pub fn point(&self, name: &str) -> Option<[f64; 2]> {
        let v = self.header.get(name.as_bytes())?;
        Some([v.first()?.real()?, v.get(1)?.real()?])
    }
}

/// The header's variables and their values.
fn header<'a>(pairs: &[Pair<'a>]) -> HashMap<&'a [u8], Vec<Pair<'a>>> {
    let mut out: HashMap<&[u8], Vec<Pair>> = HashMap::new();
    let mut name = b"".as_slice();
    for p in pairs {
        if p.code == 9 {
            name = p.text().trim_ascii();
        } else {
            out.entry(name).or_default().push(*p);
        }
    }
    out
}

/// A text of the header, before anything else about the file is known.
pub(super) fn header_text<'a>(sections: &Sections<'a>, name: &[u8]) -> &'a [u8] {
    let at = sections.header.iter().position(|p| p.code == 9 && p.text().trim_ascii() == name);
    at.and_then(|i| sections.header.get(i + 1)).map_or(b"", |p| p.text().trim_ascii())
}
