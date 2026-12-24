//! Letters as filled outlines, for where Locust draws text itself: PNG pictures and the preview. A
//! PDF gets the same letters in the same places, as text in the fonts themselves.
//!
//! The fonts come with Locust (`fonts/`), so a picture is the same on every computer: Liberation
//! Sans, whose letters are exactly as wide as Arial's, and Noto Sans Thai Looped, whose letters
//! have the loops that those of the Thai fonts of Windows have.

use std::sync::{LazyLock, OnceLock};

use glam::DVec2;
use rustybuzz::ttf_parser::{GlyphId, OutlineBuilder};
use rustybuzz::{Direction, Face, GlyphInfo, GlyphPosition, ShapePlan, UnicodeBuffer, script};

use super::text::{Align, CAPITAL, VAlign, advance, is_thai, lay_lines, line_width};
use super::{Font, Letters};
use crate::ring_fill::fill;

/// How far the preview's letters may be off their curves, in capital heights.
const PREVIEW_TOL: f64 = 0.015;

/// The fonts of Locust, plain and then bold.
struct Fonts {
    latin: [FontFile; 2],
    thai: [FontFile; 2],
    /// For the Thai fonts of Windows, whose lines are thinner than those of its other fonts.
    thin_thai: FontFile,
}

macro_rules! font {
    ($name:literal) => {
        FontFile::new($name, include_bytes!(concat!("../../fonts/", $name, ".ttf")))
    };
}

static FONTS: LazyLock<Fonts> = LazyLock::new(|| Fonts {
    latin: [font!("LiberationSans-Regular"), font!("LiberationSans-Bold")],
    thai: [font!("NotoSansThaiLooped-Regular"), font!("NotoSansThaiLooped-Bold")],
    thin_thai: font!("NotoSansThaiLooped-Light"),
});

/// The sign to draw in place of one the fonts lack.
pub(crate) fn alike(c: char) -> Option<char> {
    Some(match c {
        '⌀' | '∅' => 'Ø',
        '\u{2011}' => '-',
        '\u{FEFF}' => '\u{200B}',
        c if c.is_control() => ' ',
        _ => return None,
    })
}

pub(crate) struct FontFile {
    /// Its name in the way of PostScript.
    pub name: &'static str,
    pub face: Face<'static>,
    /// How the font sets Thai: gathered once, as that takes longer than setting a text.
    plan: OnceLock<ShapePlan>,
    /// One unit of the font, across and up, in capital heights. A text is as wide as Arial's at
    /// its size, and its capitals are as high as it says: Liberation's own are a little lower.
    pub unit: DVec2,
    /// Every glyph's outline, read when it is first drawn.
    glyphs: Vec<OnceLock<Glyph>>,
}

/// A glyph on a line, in capital heights.
struct Step {
    glyph: GlyphId,
    /// How far it is off its place, and the room it takes.
    off: DVec2,
    room: f64,
    /// Where in the text the letters start that it belongs to.
    from: usize,
}

/// The outline of a letter in capital heights, from its left end on the line it stands on.
#[derive(Default)]
struct Glyph {
    /// Closed loops of curves, each a control point and an end; it starts where the last one ends.
    loops: Vec<Vec<[DVec2; 2]>>,
    /// Corners and triangles, for the preview.
    solid: OnceLock<Solid>,
}

/// A filled shape as corners and triangles.
pub type Solid = (Vec<DVec2>, Vec<[u32; 3]>);

impl FontFile {
    fn new(name: &'static str, file: &'static [u8]) -> Self {
        let face = Face::from_slice(file, 0).expect("the fonts of Locust can be read");
        let capital = face.capital_height().expect("the fonts of Locust have capitals");
        let unit = DVec2::new(1.0 / (CAPITAL * f64::from(face.units_per_em())), 1.0 / f64::from(capital));
        let glyphs = (0..face.number_of_glyphs()).map(|_| OnceLock::new()).collect();
        Self { name, face, plan: OnceLock::new(), unit, glyphs }
    }

    fn advance(&self, glyph: GlyphId) -> f64 {
        self.unit.x * f64::from(self.face.glyph_hor_advance(glyph).unwrap_or(0))
    }

    /// The glyphs of a stretch of letters.
    fn run(&self, letters: &str) -> Vec<Step> {
        let own = |c| self.face.glyph_index(c);
        let glyph = |(from, c)| match own(c).or_else(|| own(alike(c)?)) {
            Some(glyph) => Step { glyph, off: DVec2::ZERO, room: self.advance(glyph), from },
            // A sign the font lacks shows as the font's box, so it is seen to be there.
            None => {
                let off = DVec2::new(0.5 * (advance(c) - self.advance(GlyphId(0))), 0.0);
                Step { glyph: GlyphId(0), off, room: advance(c), from }
            }
        };
        letters.char_indices().map(glyph).collect()
    }

    /// The same for a stretch of Thai: the font's own rules put the marks above and below the
    /// letters, and on each other.
    fn thai_run(&self, letters: &str) -> Vec<Step> {
        let plan = self.plan.get_or_init(|| ShapePlan::new(&self.face, Direction::LeftToRight, Some(script::THAI), None, &[]));
        let mut buffer = UnicodeBuffer::new();
        buffer.push_str(letters);
        buffer.set_direction(Direction::LeftToRight);
        buffer.set_script(script::THAI);
        let set = rustybuzz::shape_with_plan(&self.face, plan, buffer);
        let step = |(g, p): (&GlyphInfo, &GlyphPosition)| Step {
            glyph: GlyphId(g.glyph_id as u16),
            off: DVec2::new(p.x_offset.into(), p.y_offset.into()) * self.unit,
            room: self.unit.x * f64::from(p.x_advance),
            from: g.cluster as usize,
        };
        set.glyph_infos().iter().zip(set.glyph_positions()).map(step).collect()
    }

    fn glyph(&self, id: GlyphId) -> &Glyph {
        self.glyphs[usize::from(id.0)].get_or_init(|| {
            let mut pen = Pen { unit: self.unit, ..Pen::default() };
            // None for a space, which has no outline.
            let _ = self.face.outline_glyph(id, &mut pen);
            Glyph { loops: pen.loops, solid: OnceLock::new() }
        })
    }
}

/// Takes down a glyph's outline as the font file is read.
#[derive(Default)]
struct Pen {
    unit: DVec2,
    loops: Vec<Vec<[DVec2; 2]>>,
    start: DVec2,
    at: DVec2,
}

impl Pen {
    fn point(&self, x: f32, y: f32) -> DVec2 {
        DVec2::new(x.into(), y.into()) * self.unit
    }

    fn curve(&mut self, control: DVec2, end: DVec2) {
        // Some loops come back to their start and then have a last side of no length.
        let moves = control != self.at || end != self.at;
        if let Some(last) = self.loops.last_mut().filter(|_| moves) {
            last.push([control, end]);
        }
        self.at = end;
    }
}

impl OutlineBuilder for Pen {
    fn move_to(&mut self, x: f32, y: f32) {
        self.start = self.point(x, y);
        self.at = self.start;
        self.loops.push(Vec::new());
    }

    fn line_to(&mut self, x: f32, y: f32) {
        let end = self.point(x, y);
        self.curve(0.5 * (self.at + end), end);
    }

    fn quad_to(&mut self, x1: f32, y1: f32, x: f32, y: f32) {
        self.curve(self.point(x1, y1), self.point(x, y));
    }

    fn curve_to(&mut self, _: f32, _: f32, _: f32, _: f32, _: f32, _: f32) {
        unreachable!("TrueType outlines have no cubic curves");
    }

    fn close(&mut self) {
        if self.at != self.start {
            self.curve(0.5 * (self.at + self.start), self.start);
        }
    }
}

impl Glyph {
    /// Its loops as points, no further than `tol` off the curves.
    fn points(&self, tol: f64) -> impl Iterator<Item = Vec<DVec2>> + '_ {
        self.loops.iter().map(move |curves| {
            let mut points = Vec::new();
            let mut from = curves.last().map_or(DVec2::ZERO, |c| c[1]);
            for &[control, end] in curves {
                // The middle of a curve is this far off its chord, and a quarter of it for halves.
                let bend = 0.25 * (from - 2.0 * control + end).length();
                let steps = (bend / tol).sqrt().ceil().clamp(1.0, 64.0) as u32;
                points.extend((1..=steps).map(|k| {
                    let t = f64::from(k) / f64::from(steps);
                    from.lerp(control, t).lerp(control.lerp(end, t), t)
                }));
                from = end;
            }
            points
        })
    }

    /// The letter as triangles for the preview.
    fn filled(&self) -> Solid {
        let whole = |loops: &[Vec<DVec2>]| fill(loops, |p| turns_around(loops, p) != 0);
        let loops: Vec<_> = self.points(PREVIEW_TOL).collect();
        if let Some(triangles) = whole(&loops) {
            return (loops.concat(), triangles);
        }
        // The hook of a `Ç` lies over the letter: fill each part by itself, with its own holes.
        let (holes, parts): (Vec<_>, Vec<_>) = loops.into_iter().partition(|l| area(l) > 0.0);
        let mut out = Solid::default();
        for part in parts {
            let part = [part];
            let its = holes.iter().filter(|h| h.iter().all(|&p| turns_around(&part, p) != 0));
            let loops: Vec<_> = part.iter().chain(its).cloned().collect();
            let base = out.0.len() as u32;
            out.1.extend(whole(&loops).unwrap_or_default().iter().map(|t| t.map(|i| base + i)));
            out.0.extend(loops.concat());
        }
        out
    }
}

/// Positive for a loop that runs counterclockwise: a hole, in these fonts.
fn area(l: &[DVec2]) -> f64 {
    l.iter().zip(l.iter().cycle().skip(1)).map(|(a, b)| 0.5 * a.perp_dot(*b)).sum()
}

/// How many times the loops go round a point: not at all when it is in a letter's hole.
fn turns_around(loops: &[Vec<DVec2>], p: DVec2) -> i32 {
    let sides = loops.iter().flat_map(|l| l.iter().zip(l.iter().cycle().skip(1)));
    sides
        .filter(|(a, b)| (a.y <= p.y) != (b.y <= p.y) && ((*b - *a).perp_dot(p - *a) > 0.0) == (b.y > a.y))
        .map(|(a, b)| if b.y > a.y { 1 } else { -1 })
        .sum()
}

/// Letters of one font in a row, in capital heights from the text's position, before it is turned.
pub(crate) struct Stretch<'a> {
    pub font: &'static FontFile,
    /// How many times as wide as the font has them they are.
    pub wide: f64,
    pub text: &'a str,
    /// Each glyph, where its left end stands on its line, and where in `text` its letters start.
    pub glyphs: Vec<(GlyphId, DVec2, usize)>,
}

impl Stretch<'_> {
    /// The outlines of its glyphs, a point of each put where it stands.
    fn outlines(&self) -> impl Iterator<Item = (&'static Glyph, impl Fn(DVec2) -> DVec2 + use<>)> + '_ {
        let (font, wide) = (self.font, self.wide);
        self.glyphs.iter().map(move |&(id, at, _)| (font.glyph(id), move |p: DVec2| at + DVec2::new(wide * p.x, p.y)))
    }
}

/// The letters of a text in capital heights from its position, before it is turned. Every picture
/// of a text is made from this, so this is where its font is chosen.
pub(crate) fn set(text: &str, align: Align, valign: VAlign, letters: Letters) -> Vec<Stretch<'_>> {
    let bold = letters.is_bold();
    let latin = &FONTS.latin[usize::from(bold)];
    let thin = !bold && letters.font.is_some_and(Font::is_thin_thai);
    let thai = if thin { &FONTS.thin_thai } else { &FONTS.thai[usize::from(bold)] };
    let arial = Letters { bold, ..Letters::default() }.stretch();
    let mut out: Vec<Stretch> = Vec::new();
    for (start, line) in lay_lines(text, Align::Left, valign) {
        let first = out.len();
        let mut at = start;
        let mut rest = line;
        while let Some(c) = rest.chars().next() {
            let (run, after) = rest.split_at(rest.find(|d| is_thai(d) != is_thai(c)).unwrap_or(rest.len()));
            rest = after;
            let font = if is_thai(c) { thai } else { latin };
            let steps = if is_thai(c) { font.thai_run(run) } else { font.run(run) };
            let natural: f64 = steps.iter().map(|g| g.room).sum();
            // The letters stand in for those of the font a CAD program takes, in the room those
            // have: Liberation's are as wide as Arial's, and Noto's Thai is a little wider than most.
            let own = if is_thai(c) { natural / line_width(run).max(1e-9) } else { arial };
            let wide = if own > 0.0 { letters.stretch_of(run) / own } else { letters.width };
            let place = |s: Step| {
                let here = at + s.off * DVec2::new(wide, 1.0);
                at.x += wide * s.room;
                (s.glyph, here, s.from)
            };
            out.push(Stretch { font, wide, text: run, glyphs: steps.into_iter().map(place).collect() });
        }
        let before = match align {
            Align::Left => 0.0,
            Align::Center => 0.5 * at.x,
            Align::Right => at.x,
        };
        out[first..].iter_mut().flat_map(|s| &mut s.glyphs).for_each(|g| g.1.x -= before);
    }
    out
}

/// The room a letter takes on a line, and how much of it is empty before and behind the letter, in
/// capital heights and by the font's own widths.
pub(crate) fn letter_room(c: char, letters: Letters) -> (f64, [f64; 2]) {
    let mut own = [0; 4];
    let word = &*c.encode_utf8(&mut own);
    if is_thai(c) {
        return (advance(c) * letters.stretch_of(word), [0.0; 2]);
    }
    let bold = letters.is_bold();
    let font = &FONTS.latin[usize::from(bold)];
    let wide = letters.stretch_of(word) / Letters { bold, ..Letters::default() }.stretch();
    let Some(&Step { glyph, off, room, .. }) = font.run(word).first() else { return (0.0, [0.0; 2]) };
    let xs = || font.glyph(glyph).loops.iter().flatten().map(|c| off.x + c[1].x);
    let empty = xs().reduce(f64::min).zip(xs().reduce(f64::max)).map_or([0.0; 2], |(from, to)| [from, room - to]);
    (room * wide, empty.map(|e| e * wide))
}

/// The outlines of a text's letters, each a few closed loops around what is inked (a loop the
/// other way round leaves a hole), curves within `tol`; in capital heights from the text's position.
pub(crate) fn outlines(text: &str, align: Align, valign: VAlign, letters: Letters, tol: f64) -> Vec<Vec<Vec<DVec2>>> {
    let set = set(text, align, valign, letters);
    let glyphs = set.iter().flat_map(Stretch::outlines);
    glyphs.map(|(glyph, on)| glyph.points(tol).map(|l| l.into_iter().map(&on).collect()).collect()).collect()
}

/// The same letters as triangles.
pub(crate) fn solid(text: &str, align: Align, valign: VAlign, letters: Letters) -> Solid {
    let mut out = Solid::default();
    let set = set(text, align, valign, letters);
    for (glyph, on) in set.iter().flat_map(Stretch::outlines) {
        let (corners, triangles) = glyph.solid.get_or_init(|| glyph.filled());
        let base = out.0.len() as u32;
        out.0.extend(corners.iter().map(|&q| on(q)));
        out.1.extend(triangles.iter().map(|t| t.map(|i| base + i)));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn all() -> impl Iterator<Item = &'static FontFile> {
        FONTS.latin.iter().chain(&FONTS.thai).chain([&FONTS.thin_thai])
    }

    /// The corners of a text's letters, taken together.
    fn points(text: &str, letters: Letters) -> Vec<DVec2> {
        outlines(text, Align::Left, VAlign::Base, letters, 0.01).concat().concat()
    }

    fn sizes(text: &str, letters: Letters) -> [DVec2; 2] {
        let points = points(text, letters);
        [points.iter().copied().fold(DVec2::INFINITY, DVec2::min), points.iter().copied().fold(DVec2::NEG_INFINITY, DVec2::max)]
    }

    #[test]
    fn capitals_are_as_high_as_the_text_says_and_as_wide_as_arials() {
        let plain = Letters::default();
        for letters in [plain, Letters { bold: true, ..plain }] {
            let [lo, hi] = sizes("H", letters);
            assert!(lo.y.abs() < 1e-9 && (hi.y - 1.0).abs() < 1e-9, "{letters:?}: {lo} to {hi}");
        }
        // Arial's letters are 1479 (H), 1139 (0) and 1706 (M) of 2048 wide, at a size of 1 / 0.716.
        let from = |text: &str| sizes(text, plain)[0].x;
        for (c, units) in [('H', 1479.0), ('0', 1139.0), ('M', 1706.0)] {
            let step = from(&format!("{c}I")) - from("I");
            assert!(step <= 1e-9, "the first letter is further left");
            let second = points(&format!("{c}I"), plain).iter().map(|p| p.x).fold(f64::MIN, f64::max);
            let alone = sizes("I", plain)[1].x;
            assert!((second - alone - units / 2048.0 / 0.716).abs() < 1e-9, "{c}");
        }
        let named = |name: &str, bold: bool| Letters { font: Font::named(name).unwrap(), bold, width: 1.0 };
        let wide = |letters: Letters, times: f64, of: Letters| {
            let [a, b] = [letters, of].map(|l| sizes("WALL 200", l)[1]);
            assert!((a.x - times * b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9, "{letters:?}: {a} and {b}");
        };
        wide(Letters { width: 0.85, ..plain }, 0.85, plain);
        wide(named("Arial", false), 1.0, plain);
        wide(named("Arial Narrow", false), 0.82, plain);
        wide(named("Arial Narrow", true), 0.886 / 1.08, Letters { bold: true, ..plain });
        // A font of lines has no bold letters.
        assert_eq!(points("A", named("isocp.shx", true)), points("A", plain));
    }

    #[test]
    fn small_letters_and_signs_are_their_own() {
        let plain = Letters::default();
        let shape = |c: char| points(&c.to_string(), plain);
        assert!(shape('m') != shape('M'));
        // Drawn as what they look like, or as a box when nothing does.
        assert_eq!(shape('⌀'), shape('Ø'));
        let boxed = shape('漢').len();
        assert_eq!(boxed, 8);
        for c in "–×Ø²³°±“”‘’…•µ½éüñЖΩ≤≥→฿".chars() {
            assert!(shape(c).len() >= 4 && shape(c).len() != boxed || "–".contains(c), "{c}");
        }
        for c in [' ', '\u{A0}', '\u{200B}', '\t'] {
            assert!(shape(c).is_empty(), "{c:?}");
        }
        assert_eq!(points("a\u{200B}b", plain), points("ab", plain));
    }

    #[test]
    fn thai_marks_stand_on_each_other_and_take_no_room() {
        let plain = Letters::default();
        let top = |text: &str| sizes(text, plain)[1].y;
        let low = |text: &str| sizes(text, plain)[0].y;
        assert_eq!(line_width("ที่"), line_width("ท"));
        // As wide in the picture as in the file, whatever stands on the letters.
        let end = |text: &str| sizes(&format!("{text}I"), plain)[1].x - sizes("I", plain)[1].x;
        for text in ["ห้องประชุมชั้นที่", "น้ำ", "ปู่"] {
            assert!((end(text) - line_width(text)).abs() < 1e-9, "{text}");
        }
        // The Thai fonts of Windows run wider at the same capital height.
        let browallia = Letters::of(Font::named("Browallia New").unwrap());
        let [a, b] = [browallia, plain].map(|l| sizes("ห้อง", l)[1]);
        assert!(a.x > 1.1 * b.x && (a.y - b.y).abs() < 0.1);
        // And their lines are thinner: less is inked, though the letters are wider.
        let ink = |l| solid("ห้อง", Align::Left, VAlign::Base, l);
        let inked = |(corners, triangles): Solid| triangles.iter().map(|t| area(&t.map(|i| corners[i as usize]))).sum::<f64>();
        assert!(inked(ink(browallia)) < 0.85 * inked(ink(plain)));
        // A tone mark goes up for a vowel under it, and for the ring of the vowel after it.
        assert!(top("ที่") > top("ท่") + 0.1 && top("น้ำ") > top("น้") + 0.1);
        // Beside a tall stem, not across it: the mark moves left.
        let mark = |text: &str| outlines(text, Align::Left, VAlign::Base, plain, 0.01).pop().unwrap().concat().iter().map(|p| p.x).fold(f64::MIN, f64::max);
        assert!(mark("ป่") < mark("บ่") - 0.05);
        // A letter with a foot loses it to the vowel below.
        assert!(outlines("ญุ", Align::Left, VAlign::Base, plain, 0.01).len() == 2 && low("ญุ") <= low("กุ") + 1e-9);
        // Every letter and mark of Thai is in the font.
        for c in ('\u{0E01}'..='\u{0E3A}').chain('\u{0E3F}'..='\u{0E5B}') {
            assert!(all().skip(2).all(|f| f.face.glyph_index(c).is_some()), "U+{:04X}", c as u32);
        }
        // Its lines start where they should, whatever its letters are.
        let [lo, hi] = [Align::Left, Align::Right].map(|a| outlines("ห้อง 12", a, VAlign::Base, plain, 0.01).concat().concat());
        assert!(lo.iter().all(|p| p.x > -0.2) && hi.iter().all(|p| p.x < 0.2));
    }

    #[test]
    fn letters_are_filled_for_the_preview() {
        let mut left_out = Vec::new();
        for font in all() {
            for id in (0..font.face.number_of_glyphs()).map(GlyphId) {
                let glyph = font.glyph(id);
                let (corners, triangles) = glyph.filled();
                let filled: f64 = triangles.iter().map(|t| area(&t.map(|i| corners[i as usize]))).sum();
                let loops: Vec<_> = glyph.points(1e-4).collect();
                let around = loops.iter().map(|l| area(l)).sum::<f64>().abs();
                let sides = loops.iter().flat_map(|l| l.iter().zip(l.iter().cycle().skip(1)));
                let outline: f64 = sides.map(|(a, b)| a.distance(*b)).sum();
                // An accent that lies over its letter counts twice.
                if (filled - around).abs() > PREVIEW_TOL * outline {
                    left_out.extend((' '..='\u{FFFF}').filter(|&c| font.face.glyph_index(c) == Some(id)));
                }
            }
        }
        // A circle whose outline touches itself.
        assert_eq!(left_out, ['◕']);
    }
}
