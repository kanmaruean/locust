//! The fonts of a PDF: those of Locust, cut down to the glyphs that are used.

use std::collections::{BTreeMap, BTreeSet};
use std::io::Write;

use rustybuzz::ttf_parser::{GlyphId, Tag};

use super::super::glyphs::{FontFile, Stretch, alike};
use super::super::text::is_thai;
use super::file::{File, utf16};
use crate::error::Result;

/// A font and what each glyph used of it says.
struct Used {
    font: &'static FontFile,
    glyphs: BTreeMap<u16, String>,
    object: Option<usize>,
}

#[derive(Default)]
pub(super) struct Fonts(Vec<Used>);

/// The width of a glyph in thousandths of an em.
pub(super) fn width(font: &FontFile, glyph: GlyphId) -> f64 {
    f64::from(font.face.glyph_hor_advance(glyph).unwrap_or(0)) * 1000.0 / f64::from(font.face.units_per_em())
}

/// Whether a row of glyphs says something that can't be read off them one by one: Thai, whose
/// vowels are glyphs of two letters or in another order, and signs the font lacks.
pub(super) fn says_more(s: &Stretch) -> bool {
    s.text.chars().any(|c| is_thai(c) || !c.is_control() && s.font.face.glyph_index(c).is_none())
}

impl Fonts {
    /// The number of the font of these letters, whose glyphs are noted.
    pub fn uses(&mut self, s: &Stretch) -> usize {
        let known = self.0.iter().position(|u| u.font.name == s.font.name);
        let k = known.unwrap_or_else(|| {
            self.0.push(Used { font: s.font, glyphs: BTreeMap::new(), object: None });
            self.0.len() - 1
        });
        let own = |c: char| s.font.face.glyph_index(c);
        for (glyph, _, from) in &s.glyphs {
            self.0[k].glyphs.entry(glyph.0).or_insert_with(|| {
                let letters = s.text[*from..].chars();
                let to = s.glyphs.iter().map(|g| g.2).filter(|n| n > from).min().unwrap_or(s.text.len());
                // The letter the glyph is for, or, for another form of one, the first its group has
                // no plain glyph for.
                let group: Vec<char> = letters.take(s.text[*from..to].chars().count()).collect();
                let there = |c: &&char| own(**c).is_some_and(|g| s.glyphs.iter().any(|h| h.0 == g));
                let plain = group.iter().find(|c| own(**c) == Some(*glyph)).or_else(|| group.iter().find(|c| !there(c)));
                // A sign drawn as another, ⌀ as Ø, leaves the glyph to that one, which other texts can
                // have: what those with the sign say stands beside them.
                let drawn = |c: char| if own(c).is_some() { c } else { alike(c).unwrap_or(c) };
                plain.or(group.first()).map_or(String::new(), |c| if c.is_control() { " ".into() } else { drawn(*c).to_string() })
            });
        }
        k
    }

    /// The number its object has in the file.
    pub fn object<W: Write>(&mut self, k: usize, file: &mut File<W>) -> usize {
        *self.0[k].object.get_or_insert_with(|| file.reserve())
    }

    pub fn write<W: Write>(&self, file: &mut File<W>) -> Result<()> {
        self.0.iter().filter_map(|u| Some((u, u.object?))).try_for_each(|(u, object)| u.write(object, file))
    }
}

impl Used {
    fn write<W: Write>(&self, object: usize, file: &mut File<W>) -> Result<()> {
        let [below, about, data, says] = [(); 4].map(|()| file.reserve());
        let face = &self.font.face;
        let per_em = 1000.0 / f64::from(face.units_per_em());
        let size = |x: i16| (f64::from(x) * per_em).round();
        // Fonts with part of their glyphs have a mark before their name, another for other glyphs.
        let mut hash = self.glyphs.keys().fold(0xcbf2_9ce4_8422_2325, |h: u64, g| (h ^ u64::from(*g)).wrapping_mul(0x100_0000_01b3));
        let mark: String = std::iter::repeat_with(|| {
            let letter = char::from(b'A' + (hash % 26) as u8);
            hash /= 26;
            letter
        })
        .take(6)
        .collect();
        let name = format!("{mark}+{}", self.font.name);
        file.object(
            object,
            &format!("<</Type/Font/Subtype/Type0/BaseFont/{name}/Encoding/Identity-H/DescendantFonts[{below} 0 R]/ToUnicode {says} 0 R>>"),
        )?;
        let widths: String = self.glyphs.keys().map(|&g| format!("{g}[{}]", super::number(width(self.font, GlyphId(g))))).collect();
        file.object(
            below,
            &format!(
                "<</Type/Font/Subtype/CIDFontType2/BaseFont/{name}/CIDSystemInfo<</Registry(Adobe)/Ordering(Identity)/Supplement 0>>/FontDescriptor {about} 0 R/CIDToGIDMap/Identity/DW 0/W[{widths}]>>"
            ),
        )?;
        let room = face.global_bounding_box();
        let [x0, y0, x1, y1] = [room.x_min, room.y_min, room.x_max, room.y_max].map(size);
        let stem = if self.font.name.ends_with("Bold") { 140 } else { 80 };
        file.object(
            about,
            &format!(
                "<</Type/FontDescriptor/FontName/{name}/Flags 4/FontBBox[{x0} {y0} {x1} {y1}]/ItalicAngle 0/Ascent {}/Descent {}/CapHeight {}/StemV {stem}/FontFile2 {data} 0 R>>",
                size(face.ascender()),
                size(face.descender()),
                size(face.capital_height().unwrap_or(0)),
            ),
        )?;
        let part = self.cut_down();
        file.stream(data, &format!("/Length1 {}", part.len()), &part)?;
        file.stream(says, "", self.says().as_bytes())
    }

    /// The table that turns glyphs back into letters.
    fn says(&self) -> String {
        let mut out = String::from(
            "/CIDInit/ProcSet findresource begin\n12 dict begin\nbegincmap\n/CIDSystemInfo<</Registry(Adobe)/Ordering(UCS)/Supplement 0>>def\n\
             /CMapName/Adobe-Identity-UCS def\n/CMapType 2 def\n1 begincodespacerange\n<0000><FFFF>\nendcodespacerange\n",
        );
        let known: Vec<_> = self.glyphs.iter().filter(|g| !g.1.is_empty()).collect();
        for some in known.chunks(100) {
            out += &format!("{} beginbfchar\n", some.len());
            some.iter().for_each(|(g, says)| out += &format!("<{g:04X}><{}>\n", utf16(says)));
            out += "endbfchar\n";
        }
        out + "endcmap\nCMapName currentdict/CMap defineresource pop\nend\nend\n"
    }

    /// The font's file with only the glyphs used, which keep their numbers, and only the tables that
    /// drawing them takes.
    fn cut_down(&self) -> Vec<u8> {
        let face = &self.font.face;
        let table = |name: &[u8; 4]| face.raw_face().table(Tag::from_bytes(name)).unwrap_or_default();
        let (head, glyf, loca) = (table(b"head"), table(b"glyf"), table(b"loca"));
        let short = |t: &[u8], at: usize| t.get(at..at + 2).map_or(0, |b| u16::from_be_bytes([b[0], b[1]]));
        let long = |t: &[u8], at: usize| t.get(at..at + 4).map_or(0, |b| u32::from_be_bytes([b[0], b[1], b[2], b[3]]));
        let start = |g: usize| if short(head, 50) == 0 { 2 * usize::from(short(loca, 2 * g)) } else { long(loca, 4 * g) as usize };
        let outline = |g: u16| glyf.get(start(g.into())..start(usize::from(g) + 1)).unwrap_or_default();
        // Glyphs such as é are put together from others.
        let mut keep: BTreeSet<u16> = self.glyphs.keys().copied().chain([0]).collect();
        let mut look: Vec<u16> = keep.iter().copied().collect();
        while let Some(g) = look.pop() {
            look.extend(parts(outline(g)).into_iter().filter(|p| keep.insert(*p)));
        }
        let count = keep.last().map_or(1, |g| g + 1);
        let (mut places, mut outlines, mut widths) = (vec![0; 4], Vec::new(), Vec::new());
        for g in 0..count {
            if keep.contains(&g) {
                outlines.extend_from_slice(outline(g));
                outlines.resize(outlines.len().next_multiple_of(4), 0);
                widths.extend(face.glyph_hor_advance(GlyphId(g)).unwrap_or(0).to_be_bytes());
                widths.extend(face.glyph_hor_side_bearing(GlyphId(g)).unwrap_or(0).to_be_bytes());
            } else {
                widths.extend([0; 4]);
            }
            places.extend((outlines.len() as u32).to_be_bytes());
        }
        let with = |name: &[u8; 4], changes: &[(usize, u16)]| {
            let mut t = table(name).to_vec();
            for (at, value) in changes {
                t[*at..at + 2].copy_from_slice(&value.to_be_bytes());
            }
            t
        };
        // Without its check sum, which counts for the whole file; places are 4 bytes each.
        let head = with(b"head", &[(8, 0), (10, 0), (50, 1)]);
        let tables = [
            (b"cvt ", table(b"cvt ").to_vec()),
            (b"fpgm", table(b"fpgm").to_vec()),
            (b"glyf", outlines),
            (b"head", head),
            (b"hhea", with(b"hhea", &[(34, count)])),
            (b"hmtx", widths),
            (b"loca", places),
            (b"maxp", with(b"maxp", &[(4, count)])),
            (b"prep", table(b"prep").to_vec()),
        ];
        font_file(tables.into_iter().filter(|t| !t.1.is_empty()).collect())
    }
}

/// The glyphs a glyph is put together from.
fn parts(outline: &[u8]) -> Vec<u16> {
    let short = |at: usize| outline.get(at..at + 2).map(|b| u16::from_be_bytes([b[0], b[1]]));
    let mut out = Vec::new();
    // Fewer than no outlines of its own.
    if short(0).is_none_or(|n| n < 0x8000) {
        return out;
    }
    let mut at = 10;
    while let (Some(flags), Some(glyph)) = (short(at), short(at + 2)) {
        out.push(glyph);
        let place = if flags & 0x0001 != 0 { 4 } else { 2 };
        let turn = match flags {
            f if f & 0x0008 != 0 => 2,
            f if f & 0x0040 != 0 => 4,
            f if f & 0x0080 != 0 => 8,
            _ => 0,
        };
        at += 4 + place + turn;
        if flags & 0x0020 == 0 {
            break;
        }
    }
    out
}

/// A font file of these tables, which are in the order of their names.
fn font_file(tables: Vec<(&[u8; 4], Vec<u8>)>) -> Vec<u8> {
    let sum = |bytes: &[u8]| {
        bytes.chunks(4).fold(0u32, |sum, b| {
            let mut word = [0; 4];
            word[..b.len()].copy_from_slice(b);
            sum.wrapping_add(u32::from_be_bytes(word))
        })
    };
    let count = tables.len() as u16;
    let power = count.ilog2() as u16;
    let range = 16 << power;
    let mut out = vec![0, 1, 0, 0];
    [count, range, power, 16 * count - range].iter().for_each(|n| out.extend(n.to_be_bytes()));
    let mut at = 12 + 16 * tables.len();
    let mut head = 0;
    for (name, data) in &tables {
        if *name == b"head" {
            head = at;
        }
        out.extend(*name);
        [sum(data), at as u32, data.len() as u32].iter().for_each(|n| out.extend(n.to_be_bytes()));
        at += data.len().next_multiple_of(4);
    }
    for (_, data) in &tables {
        out.extend(data);
        out.resize(out.len().next_multiple_of(4), 0);
    }
    let whole = 0xB1B0_AFBA_u32.wrapping_sub(sum(&out));
    out[head + 8..head + 12].copy_from_slice(&whole.to_be_bytes());
    out
}
