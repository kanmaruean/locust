//! Lettering made of single lines, for marking parts.

use glam::DVec2;

use super::bad;
use crate::drawing::{Path, Shape};
use crate::error::Result;

/// Shows which way is up on a part.
pub(super) const UP: char = '\u{2191}';

/// Units a capital is high and a letter with the space after it is wide.
const HIGH: f64 = 6.0;
const PITCH: f64 = 6.0;
const WIDE: f64 = 4.0;

/// The strokes of a letter: points `xy` with x from 0 to 4 and y from 0 to 6, strokes parted by
/// a space.
fn strokes(c: char) -> Option<&'static str> {
    Some(match c.to_ascii_uppercase() {
        'A' => "0004264440 0242",
        'B' => "00063645443303 3342413000",
        'C' => "4536160501103041",
        'D' => "00062644422000",
        'E' => "46060040 0333",
        'F' => "460600 0333",
        'G' => "45361605011030414323",
        'H' => "0006 4046 0343",
        'I' => "1030 2026 1636",
        'J' => "0110304146",
        'K' => "0006 460340",
        'L' => "060040",
        'M' => "0006234640",
        'N' => "00064046",
        'O' => "100105163645413010",
        'P' => "00063645443303",
        'Q' => "100105163645413010 2240",
        'R' => "00063645443303 2340",
        'S' => "453616050413334241301001",
        'T' => "0646 2620",
        'U' => "060110304146",
        'V' => "062046",
        'W' => "0610243046",
        'X' => "0046 0640",
        'Y' => "062346 2320",
        'Z' => "06460040",
        // Struck through, so it isn't taken for an O.
        '0' => "100105163645413010 0145",
        '1' => "152620 1030",
        '2' => "05163645440040",
        '3' => "0516364544334241301001 1333",
        '4' => "30360242",
        '5' => "460604344341301001",
        '6' => "453616050110304142331302",
        '7' => "064610",
        '8' => "13040516364544331302011030414233",
        '9' => "011030414536160504133344",
        '-' => "1333",
        '_' => "0040",
        '.' => "2021",
        ',' => "2110",
        ':' => "2122 2425",
        '/' => "0046",
        '+' => "1333 2224",
        '=' => "0242 0444",
        '#' => "1016 3036 0242 0444",
        '(' => "36252130",
        ')' => "16252110",
        '?' => "051636454422 2021",
        ' ' => "",
        UP => "2026 042644",
        _ => return None,
    })
}

/// Refuse a label that can't be lettered.
pub(super) fn check_label(label: &str) -> Result<()> {
    if label.trim().is_empty() {
        return Err(bad("a label is empty; every part needs one"));
    }
    match label.chars().find(|&c| c == UP || strokes(c).is_none()) {
        Some(c) => Err(bad(format!(
            "label '{label}' has the character '{c}', which can't be engraved; use letters A to Z, digits, spaces and - _ . , : / + = # ( ) ?"
        ))),
        None => Ok(()),
    }
}

/// How wide `text` runs at a capital height of 1.
pub(super) fn width(text: &str) -> f64 {
    (PITCH * text.chars().count() as f64 - (PITCH - WIDE)).max(WIDE) / HIGH
}

/// `text` as lines, its middle at `at`, `height` high, its baseline along `along` (a unit
/// vector). A letter the font lacks shows as a question mark.
pub(super) fn letter(text: &str, at: DVec2, height: f64, along: DVec2) -> Vec<Shape> {
    let unit = height / HIGH;
    let left = -0.5 * width(text) * height;
    let mut out = Vec::new();
    for (k, c) in text.chars().enumerate() {
        for stroke in strokes(c).or(strokes('?')).unwrap_or_default().split(' ').filter(|s| !s.is_empty()) {
            let digits: Vec<f64> = stroke.bytes().map(|b| f64::from(b - b'0')).collect();
            let vertices = digits
                .as_chunks::<2>()
                .0
                .iter()
                .map(|&[x, y]| {
                    let p = DVec2::new(left + (PITCH * k as f64 + x) * unit, (y - 0.5 * HIGH) * unit);
                    (at + along.rotate(p), 0.0)
                })
                .collect();
            out.push(Shape::Path(Path { vertices, closed: false }));
        }
    }
    out
}

/// The largest height, up to `most`, at which `text` fits inside `outline` and outside `holes`
/// with some room round it, and where its middle then is. The text runs along x.
pub(super) fn fit(text: &str, outline: &[DVec2], holes: &[Vec<DVec2>], most: f64) -> (DVec2, f64) {
    // Squeezed so that the text's box, with a quarter of its height round it, is a square.
    let aspect = (width(text) + 0.5) / 1.5;
    let squeeze = |p: DVec2| DVec2::new(p.x / aspect, p.y);
    let loops: Vec<Vec<DVec2>> =
        std::iter::once(outline).chain(holes.iter().map(Vec::as_slice)).map(|l| l.iter().map(|&p| squeeze(p)).collect()).collect();
    let (lo, hi) = super::nest::corners(&loops[0]);
    // Half the side of the largest square about `p` that no line crosses; negative outside.
    let room = |p: DVec2| {
        let inside = loops.iter().filter(|l| contains(l, p)).count() == 1 && contains(&loops[0], p);
        let near = loops
            .iter()
            .flat_map(|l| (0..l.len()).map(move |i| (l[i], l[(i + 1) % l.len()])))
            .map(|(a, b)| square_reach(a - p, b - p))
            .fold(f64::INFINITY, f64::min);
        if inside { near } else { -near }
    };
    // Where there is enough room anyway, stay near the middle.
    let enough = 0.75 * most;
    let middle = squeeze(super::nest::centroid(outline));
    let score = |p: DVec2| (room(p).min(enough), -p.distance(middle));
    let better = |a: (f64, f64), b: (f64, f64)| a.0 > b.0 + 1e-9 || (a.0 > b.0 - 1e-9 && a.1 > b.1 + 1e-9);
    let mut best = (score(middle), middle);
    let mut step = (hi - lo) / 16.0;
    let mut from = lo;
    for n in [16, 8, 8, 8] {
        for i in 0..=n {
            for j in 0..=n {
                let p = from + step * DVec2::new(f64::from(i), f64::from(j));
                let s = score(p);
                if better(s, best.0) {
                    best = (s, p);
                }
            }
        }
        step /= 4.0;
        from = best.1 - 4.0 * step;
    }
    let ((room, _), p) = best;
    (DVec2::new(p.x * aspect, p.y), (room / 0.75).clamp(0.0, most))
}

/// Half the side of the smallest square about the origin that meets segment `a`-`b`.
fn square_reach(a: DVec2, b: DVec2) -> f64 {
    let d = b - a;
    let size = |t: f64| (a + d * t.clamp(0.0, 1.0)).abs().max_element();
    // The size is a convex function of t with corners where |x| = |y| or a coordinate is zero.
    let zero = |at: f64, slope: f64| if slope.abs() > 0.0 { -at / slope } else { 0.0 };
    [0.0, 1.0, zero(a.x, d.x), zero(a.y, d.y), zero(a.x - a.y, d.x - d.y), zero(a.x + a.y, d.x + d.y)]
        .into_iter()
        .map(size)
        .fold(f64::INFINITY, f64::min)
}

/// Whether `p` is inside a closed outline.
pub(super) fn contains(outline: &[DVec2], p: DVec2) -> bool {
    let mut inside = false;
    for (i, &a) in outline.iter().enumerate() {
        let b = outline[(i + 1) % outline.len()];
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            inside = !inside;
        }
    }
    inside
}
