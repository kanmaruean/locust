//! The fonts texts are written in: what CAD programs and Windows call them, and how high and wide
//! their letters are, measured from their files. Locust doesn't have those: its own pictures show
//! letters like them (`glyphs.rs`).

use std::collections::{BTreeSet, HashMap};
use std::sync::{Arc, Mutex};

use super::text::{CAPITAL, line_width};
use super::{Block, Drawing, Letters, Shape, bad};
use crate::error::Result;

/// A font: a family as Windows calls it (`Arial Narrow`), or the file of one (`romans.shx`,
/// `drawing.ttf`).
///
/// Names are kept once for as long as the program runs, so that a font is as easy to pass around as
/// a colour.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Font(&'static str);

/// What is known of a family.
struct Family {
    name: &'static str,
    /// Its files on Windows, plain and bold; empty where that depends on the version of Windows, as
    /// AutoCAD leaves them empty too.
    files: [&'static str; 2],
    /// Capital height as a part of the font size.
    capital: f64,
    /// Width of its letters, plain and bold, beside Arial's plain ones at the same capital height.
    latin: [f64; 2],
    /// The same for Thai letters beside those of Microsoft Sans Serif; none when it has no Thai ones.
    thai: Option<[f64; 2]>,
}

const fn family(name: &'static str, files: [&'static str; 2], capital: f64, latin: [f64; 2], thai: Option<[f64; 2]>) -> Family {
    Family { name, files, capital, latin, thai }
}

/// A Thai font of Windows, as Browallia New was measured. The others were not at hand: that they are
/// as high and wide is an estimate.
const fn thai_family(name: &'static str) -> Family {
    family(name, ["", ""], THAI_CAPITAL, [1.02, 1.08], Some([1.155, 1.254]))
}

/// The Thai fonts of Windows have small letters for their size.
const THAI_CAPITAL: f64 = 0.4673;

const FAMILIES: [Family; 19] = [
    family("Arial", ["arial.ttf", "arialbd.ttf"], CAPITAL, [1.0, 1.08], None),
    family("Arial Narrow", ["ARIALN.TTF", "ARIALNB.TTF"], CAPITAL, [0.82, 0.886], None),
    family("Times New Roman", ["times.ttf", "timesbd.ttf"], 0.662, [1.02, 1.08], None),
    family("Verdana", ["verdana.ttf", "verdanab.ttf"], 0.727, [1.13, 1.29], None),
    family("Tahoma", ["tahoma.ttf", "tahomabd.ttf"], 0.727, [0.99, 1.12], Some([1.078, 1.185])),
    family("Microsoft Sans Serif", ["micross.ttf", "micross.ttf"], CAPITAL, [1.0, 1.0], Some([1.0, 1.0])),
    thai_family("Browallia New"),
    thai_family("BrowalliaUPC"),
    thai_family("Cordia New"),
    thai_family("CordiaUPC"),
    thai_family("Angsana New"),
    thai_family("AngsanaUPC"),
    thai_family("DilleniaUPC"),
    thai_family("EucrosiaUPC"),
    thai_family("FreesiaUPC"),
    thai_family("IrisUPC"),
    thai_family("JasmineUPC"),
    thai_family("KodchiangUPC"),
    thai_family("LilyUPC"),
];

/// Files some versions of Windows have those families in.
const OTHER_FILES: [(&str, &str); 10] = [
    ("browa.ttf", "Browallia New"),
    ("browab.ttf", "Browallia New"),
    ("browau.ttf", "BrowalliaUPC"),
    ("cordia.ttf", "Cordia New"),
    ("cordiab.ttf", "Cordia New"),
    ("cordiau.ttf", "CordiaUPC"),
    ("angsa.ttf", "Angsana New"),
    ("angsab.ttf", "Angsana New"),
    ("angsau.ttf", "AngsanaUPC"),
    ("isocpeur.ttf", "ISOCPEUR"),
];

/// Other families of Windows, Office and AutoCAD that have no Thai letters.
const WITHOUT_THAI: [&str; 14] = [
    "Arial Black", "Bahnschrift", "Book Antiqua", "Calibri", "Cambria", "Century Gothic", "Consolas", "Courier New",
    "Garamond", "Georgia", "ISOCPEUR", "ISOCTEUR", "Segoe UI", "Trebuchet MS",
];

/// The `.shx` fonts AutoCAD comes with that show Latin letters as what they are.
pub(crate) const CAD_FONTS: [&str; 32] = [
    "txt", "simplex", "complex", "monotxt", "romans", "romanc", "romand", "romant", "italic", "italicc", "italict", "scriptc",
    "scripts", "gothice", "gothicg", "gothici", "isocp", "isocp2", "isocp3", "isoct", "isoct2", "isoct3", "iso3098b", "bold",
    "ltypeshp", "extfont", "extfont2", "bigfont", "whgtxt", "gbcbig", "chineset", "standard",
];

/// How far the pen moves on for each letter from the space to `~` in the simple Roman letters of
/// A. V. Hershey; capitals are 21 high. `simplex.shx` and `romans.shx` look like them, so this is an
/// estimate for those: CAD programs draw such texts from their own files.
const SIMPLEX: [u8; 95] = [
    16, 10, 16, 21, 20, 24, 26, 10, 14, 14, 16, 26, 10, 26, 10, 22, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 10, 10, 24, 26, 24,
    18, 27, 18, 21, 21, 21, 19, 18, 21, 22, 8, 16, 21, 17, 24, 22, 22, 21, 22, 21, 20, 16, 22, 18, 24, 20, 18, 20, 14, 14, 14,
    16, 16, 10, 19, 19, 18, 19, 18, 12, 19, 19, 8, 10, 17, 8, 30, 19, 19, 19, 19, 13, 17, 12, 19, 16, 22, 17, 16, 17, 14, 8, 14,
    24,
];

/// Whether a font's file has its bold letters.
pub(crate) fn is_bold_file(file: &str) -> bool {
    let name = file.rsplit(['/', '\\']).next().unwrap_or(file).to_ascii_lowercase();
    let of_family = |f: &Family| f.files[0] != f.files[1] && f.files[1].eq_ignore_ascii_case(&name);
    FAMILIES.iter().any(of_family)
        || ["browab.ttf", "cordiab.ttf", "angsab.ttf"].contains(&name.as_str())
        || name.ends_with("bd.ttf")
        || name.ends_with("bold.ttf")
}

/// Whether a text has Thai letters.
pub(crate) fn is_thai(text: &str) -> bool {
    text.chars().any(super::text::is_thai)
}

impl Font {
    /// The font of this name; none for an empty one. `romans` is AutoCAD's `romans.shx`.
    pub fn named(name: &str) -> Result<Option<Self>> {
        static KEPT: Mutex<BTreeSet<&str>> = Mutex::new(BTreeSet::new());
        // A font's file is found by its name, whatever folder it was in.
        let name = name.rsplit(['/', '\\']).next().unwrap_or(name).trim();
        if name.is_empty() {
            return Ok(None);
        }
        if name.chars().count() > 64 || name.chars().any(|c| c.is_control() || "<>\":;?*|,='`".contains(c)) {
            return Err(bad(format!(
                "`{}` can't be a font: give a family as Windows calls it, such as `Arial Narrow` or `Browallia New`, or a font file such as `romans.shx`",
                name.chars().take(64).collect::<String>()
            )));
        }
        let same = |a: &str| a.eq_ignore_ascii_case(name);
        let known = FAMILIES.iter().map(|f| f.name).chain(WITHOUT_THAI).find(|n| same(n));
        let known = known.or_else(|| FAMILIES.iter().find(|f| f.files.iter().any(|n| same(n))).map(|f| f.name));
        let known = known.or_else(|| OTHER_FILES.iter().find(|(file, _)| same(file)).map(|(_, family)| *family));
        if let Some(name) = known {
            return Ok(Some(Self(name)));
        }
        let lower = name.to_ascii_lowercase();
        let own = CAD_FONTS.contains(&lower.strip_suffix(".shx").unwrap_or(&lower));
        let name = match (own, lower.ends_with(".shx")) {
            (true, true) => lower,
            (true, false) => lower + ".shx",
            (false, _) => name.to_string(),
        };
        let mut kept = KEPT.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(known) = kept.get(name.as_str()) {
            return Ok(Some(Self(known)));
        }
        let name: &'static str = Box::leak(name.into_boxed_str());
        kept.insert(name);
        Ok(Some(Self(name)))
    }

    pub fn name(self) -> &'static str {
        self.0
    }

    fn family(self) -> Option<&'static Family> {
        FAMILIES.iter().find(|f| f.name == self.0)
    }

    fn ends_with(self, ending: &str) -> bool {
        self.0.to_ascii_lowercase().ends_with(ending)
    }

    /// Drawn in lines by a CAD program, from a file of its own kind.
    pub(crate) fn is_shx(self) -> bool {
        self.ends_with(".shx")
    }

    /// Named by its file, as its family isn't known.
    pub(crate) fn is_file(self) -> bool {
        [".shx", ".ttf", ".ttc", ".otf"].iter().any(|e| self.ends_with(e))
    }

    /// Its file on Windows, or nothing where only the family says which font it is.
    pub(crate) fn file(self, bold: bool) -> &'static str {
        if self.is_file() { self.0 } else { self.family().map_or("", |f| f.files[bold as usize]) }
    }

    /// The sort of font Windows takes instead when it is missing: 34 for letters of any width without
    /// serifs, 18 with them.
    pub(crate) fn class(self) -> u32 {
        if self.0 == "Times New Roman" { 18 } else { 34 }
    }

    /// One of the Thai fonts of Windows, whose lines are thinner than Arial's.
    pub(crate) fn is_thin_thai(self) -> bool {
        self.family().is_some_and(|f| f.capital == THAI_CAPITAL)
    }

    /// Whether it has Thai letters. A font that isn't known was chosen by somebody who knows it.
    pub(crate) fn has_thai(self) -> bool {
        if let Some(f) = self.family() {
            return f.thai.is_some();
        }
        let of_cad = || CAD_FONTS.contains(&self.0.trim_end_matches(".shx"));
        !(WITHOUT_THAI.contains(&self.0) || self.is_shx() && of_cad())
    }
}

/// The widest line of a text by `width`.
fn widest(text: &str, width: impl Fn(&str) -> f64) -> f64 {
    text.split('\n').map(width).fold(0.0, f64::max)
}

/// The width of a line in the letters of [`SIMPLEX`], in capital heights.
fn simplex_width(line: &str) -> f64 {
    let units = |c: char| SIMPLEX.get((c as usize).wrapping_sub(32)).copied().unwrap_or(20);
    line.chars().map(|c| f64::from(units(c)) / 21.0).sum()
}

impl Letters {
    /// The letters of a font by its name, with ` Bold` after it for bold ones: `Arial Narrow Bold`.
    pub fn named(name: &str) -> Result<Self> {
        let name = name.trim();
        // The one family of Windows whose own name ends so.
        let whole = name.eq_ignore_ascii_case("Arial Rounded MT Bold");
        let end = name.len().saturating_sub(" bold".len());
        match name.get(end..) {
            Some(last) if !whole && last.eq_ignore_ascii_case(" bold") => Ok(Self { bold: true, ..Self::of(Font::named(&name[..end])?) }),
            _ => Ok(Self::of(Font::named(name)?)),
        }
    }

    /// What a text in these letters says of them itself on a layer for `usual` ones.
    pub(crate) fn unless(self, usual: Self) -> Option<Self> {
        Some(self).filter(|l| *l != usual)
    }

    /// Plain letters of a font.
    pub fn of(font: Option<Font>) -> Self {
        Self { font, ..Self::default() }
    }

    /// Bold, unless its font is one of lines, which has no bold letters.
    pub(crate) fn is_bold(self) -> bool {
        self.bold && !self.font.is_some_and(Font::is_shx)
    }

    /// How much wider than plain letters of Arial these run, for Latin ones.
    pub(crate) fn stretch(self) -> f64 {
        // Arial's bold letters are 8 % wider than its others.
        let by_font = self.font.and_then(Font::family).map_or([1.0, 1.08], |f| f.latin);
        by_font[self.is_bold() as usize] * self.width
    }

    /// The same for a text: Thai letters have widths of their own.
    pub(crate) fn stretch_of(self, text: &str) -> f64 {
        let Some(font) = self.font else { return self.stretch() };
        if is_thai(text) {
            let bold = self.is_bold() as usize;
            return match font.family().and_then(|f| f.thai) {
                Some(thai) => thai[bold] * self.width,
                // Written in another font: see `for_text`.
                None => self.stretch(),
            };
        }
        let usual = widest(text, line_width);
        if ["romans.shx", "simplex.shx"].contains(&font.name()) && usual > 0.0 {
            return widest(text, simplex_width) / usual * self.width;
        }
        self.stretch()
    }

    /// Capital height as a part of the font size.
    pub(crate) fn capital(self) -> f64 {
        self.font.and_then(Font::family).map_or(CAPITAL, |f| f.capital)
    }

    /// The letters a CAD program is told to write `text` with. Thai in a font without Thai letters
    /// goes in the usual one, which then has them, as wide as it would have been.
    pub(crate) fn for_text(self, text: &str) -> Self {
        let plain = Self { bold: false, ..self };
        match self.font {
            Some(font) if is_thai(text) && !font.has_thai() => {
                let width = if font.is_shx() { self.width } else { (100.0 * plain.stretch()).round() / 100.0 };
                Self { font: None, bold: self.is_bold(), width }
            }
            _ => Self { bold: self.is_bold(), ..self },
        }
    }

    /// For fonts whose capitals are not known to be as high as Arial's: letters of whatever font is
    /// used in the end come out with capitals of the height wanted.
    pub(crate) fn css_adjust(self) -> String {
        let as_arial = |f: Font| f.family().is_some_and(|f| f.capital == CAPITAL);
        match self.font {
            Some(f) if !as_arial(f) => format!(r#" font-size-adjust="cap-height {}""#, self.capital()),
            _ => String::new(),
        }
    }

    /// The font's family and what to use where it is missing, as CSS says it.
    pub(crate) fn css_family(self) -> String {
        let usual = "Arial, Helvetica, sans-serif";
        let Some(font) = self.font.filter(|f| f.name() != "Arial") else { return usual.into() };
        let name = font.name();
        if font.is_shx() {
            // AutoCAD also puts its own fonts among those of Windows, for other programs to use.
            let own = match name {
                "romans.shx" => "RomanS, ",
                "romanc.shx" => "RomanC, ",
                "romand.shx" => "RomanD, ",
                "romant.shx" => "RomanT, ",
                "simplex.shx" => "Simplex, ",
                "txt.shx" => "Txt, ",
                "isocp.shx" => "ISOCP, ",
                _ => "",
            };
            return format!("{own}{usual}");
        }
        let stem = if font.is_file() { name.rsplit_once('.').map_or(name, |n| n.0) } else { name };
        let like = match font.family() {
            _ if name == "Arial Narrow" => "'Liberation Sans Narrow', ",
            _ if name == "Times New Roman" => "Times, serif, ",
            Some(f) if f.capital == THAI_CAPITAL => "'Browallia New', 'Cordia New', Thonburi, ",
            _ => "",
        };
        format!("'{stem}', {}{usual}", like.replace(&format!("'{stem}', "), ""))
    }
}

/// Blocks in another font, by the address of the first.
type Changed = HashMap<*const Block, Arc<Block>>;

impl Drawing {
    /// The drawing, its sheets and its blocks with every text that has no font of its own in `usual`.
    /// External references stay as they are: what they show is in another file.
    pub fn with_font(&self, usual: Letters) -> Drawing {
        self.in_font(usual, &mut Changed::new())
    }

    fn in_font(&self, usual: Letters, known: &mut Changed) -> Drawing {
        let mut out = self.clone();
        let change = |l: &mut Letters| {
            if l.font.is_none() {
                *l = Letters { font: usual.font, bold: l.bold || usual.bold, width: l.width };
            }
        };
        out.layers.iter_mut().for_each(|l| change(&mut l.letters));
        for e in &mut out.entities {
            if let Some(l) = &mut e.letters {
                change(l);
            }
            if let Shape::Insert(i) = &mut e.shape
                && i.block.link.is_none()
            {
                let key = Arc::as_ptr(&i.block);
                if !known.contains_key(&key) {
                    let old = &*i.block;
                    let mut attributes = old.attributes.clone();
                    attributes.iter_mut().filter_map(|a| a.letters.as_mut()).for_each(change);
                    let block = Block::new(old.name.clone(), old.base, old.drawing.in_font(usual, known), attributes)
                        .showing(old.side.clone());
                    known.insert(key, Arc::new(block));
                }
                i.block = Arc::clone(&known[&key]);
            }
        }
        for l in &mut out.layouts {
            l.sheet = l.sheet.in_font(usual, known);
        }
        out
    }
}
