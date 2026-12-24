//! Thai letters as single lines, for where Locust draws text itself (PNG, the preview): the letters
//! of a pen plotter, with the marks above and below them.
//!
//! A letter is lines from point to point, two characters a point: across and up in twelfths of an
//! ordinary letter's width, `0` to `9`, then `a` (10) and on, with capitals for what is left of the
//! letter or under the line (`A` is -1). `*` before a point puts a small ring there.

use std::f64::consts::TAU;

use glam::DVec2;

/// Points to an ordinary letter's width.
const UNITS: f64 = 12.0;

/// Radius of the rings.
const RING: f64 = 1.6;

/// How far a tone mark moves up to stand on a vowel.
const RAISED: f64 = 4.0;

/// How far marks stay off their letter, on top of what their lines say.
const OFF: f64 = 0.9;

/// The lines of a letter, and its width.
fn drawn(c: char) -> Option<(&'static str, f64)> {
    Some(match c {
        'ก' => ("20 27 49 1a 3c 8c aa a0", 12.0),
        'ข' => ("*39 19 2b 4c 6b 69 46 40 30 a0 ac", 12.0),
        'ฃ' => ("*39 19 2b 3c 4b 5c 7b 79 46 40 30 a0 ac", 12.0),
        'ค' => ("*69 48 20 18 2b 4c 8c aa a0", 12.0),
        'ฅ' => ("*69 48 20 18 2b 4c 6b 8c aa a0", 12.0),
        'ฆ' => ("*39 19 2b 3c 4b 5c 7b 79 46 43/*32 43 64 a0 ac", 12.0),
        'ง' => ("*79 99 90 56 17", 11.0),
        'จ' => ("1a 3c 8c aa 90 65/*47", 12.0),
        'ฉ' => ("1a 3c 8c aa a3/*92/*37 57 50 83", 12.0),
        'ช' => ("*39 19 2b 4c 6b 69 46 40 30 a0 a8 8a cc", 12.0),
        'ซ' => ("*39 19 2b 3c 4b 5c 7b 79 46 40 30 a0 a8 8a cc", 12.0),
        'ฌ' => ("*32 13 17 39 0a 2c 6c 8a 83/*72 83 a4 e0 ec", 16.0),
        'ญ' => ("*32 13 17 39 0a 2c 6c 8a 80 d0 dc/*9C 9E cE dC dB", 15.0),
        'ฎ' => ("*22 43 47 59 2a 4c 8c aa aF 7D 6B/*5D", 12.0),
        'ฏ' => ("*22 43 47 59 2a 4c 8c aa aF 8D 7F 5D 4B/*3D", 12.0),
        'ฐ' => ("1a 3c 8b ac/1a 89 98 80 54/*46/*3E 4C/5E 6D 7E 9E 9B/*8B", 12.0),
        'ฑ' => ("*39 19 2b 3c 4b 5c 7b 79 46 40 8b 9c ab a0", 12.0),
        'ฒ' => ("*58 78 75 20 18 2b 3c 5b 7c 9a 93/*82 93 b4 e0 ec", 16.0),
        'ณ' => ("*32 13 17 39 0a 2c 6c 8a 80 b3/*c2 dc d3", 15.0),
        'ด' => ("*58 78 75 20 18 2b 4c 8c aa a0", 12.0),
        'ต' => ("*58 78 75 20 18 2b 4c 6b 8c aa a0", 12.0),
        'ถ' => ("*42 23 27 49 1a 3c 8c aa a0", 12.0),
        'ท' => ("*2a 4a 40 8b 9c ab a0", 12.0),
        'ธ' => ("19 3c 8b ac/19 89 a7 a0 20/30 36", 12.0),
        'น' => ("*2a 4a 40 83/*92 a3 ac", 12.0),
        'บ' => ("*2a 4a 40 30 a0 ac", 12.0),
        'ป' => ("*2a 4a 40 30 a0 ag", 12.0),
        'ผ' => ("*4a 2a 20 65 a0 ac", 12.0),
        'ฝ' => ("*4a 2a 20 65 a0 ag", 12.0),
        'พ' => ("*2a 4a 40 7a a0 ac", 12.0),
        'ฟ' => ("*2a 4a 40 7a a0 ag", 12.0),
        'ภ' => ("*22 43 47 59 2a 4c 8c aa a0", 12.0),
        'ม' => ("*2a 4a 43/*32 43 64 a0 ac", 12.0),
        'ย' => ("*4a 2a 28 46 66/46 24 20 a0 ac", 12.0),
        'ร' => ("19 3c 8b ac/19 79 97 93/*82", 11.0),
        'ฤ' => ("*42 23 27 49 1a 3c 8c aa aE", 12.0),
        'ล' => ("1a 3c 8c aa a0 67 47 25 23/*42", 12.0),
        'ฦ' => ("*22 43 47 59 2a 4c 8c aa aE", 12.0),
        'ว' => ("1a 3c 7c 9a 93/*82", 11.0),
        'ศ' => ("*69 48 20 18 2b 4c 8c cd/8c aa a0", 12.0),
        'ษ' => ("*2a 4a 40 30 a0 ac/*76 84 a5 c8", 12.0),
        'ส' => ("1a 3c 8c cd/8c aa a0 67 47 25 23/*42", 12.0),
        'ห' => ("*2a 4a 40 77 97 a5 a0/77 89/*9a", 12.0),
        'ฬ' => ("*2a 4a 40 7a a0 aa/*9b bb cd", 13.0),
        'อ' => ("1a 3c 8c aa a0 20/*57 37 30", 12.0),
        'ฮ' => ("*46 26 20 a0 a8 89 39 1a 3c 7c 9a cd", 12.0),
        'ฯ' => ("*2a 38 78 aa/ac a1 80", 12.0),
        'ะ' => ("*29 37 67 8a/*23 31 61 84", 10.0),
        'า' => ("1a 3c 6c 8a 80", 10.0),
        'ำ' => ("1a 3c 6c 8a 80/*Be", 10.0),
        '฿' => ("1f 10 70 92 95 78 18/78 9a 9d 7f 1f/5h 5B", 11.0),
        'เ' => ("2c 22/*42", 7.0),
        'แ' => ("2c 22/*42/8c 82/*a2", 13.0),
        'โ' => ("1d 3g 7f 9g/1d 4d 5b 52/*72", 10.0),
        'ใ' => ("*3d 1d 2f 4g 6f 7d 5b 52/*72", 10.0),
        'ไ' => ("1g 3c 5g 52/*72", 10.0),
        'ๅ' => ("1a 3c 6c 8a 8E", 10.0),
        'ๆ' => ("*39 19 2b 3c 5b 7c 9a 9E", 11.0),
        'ั' => ("*7e 9d bd dg", 0.0),
        'ิ' => ("1d 3f 6g 9f bd 1d", 0.0),
        'ี' => ("1d 3f 6g 9f bd 1d/bd bh", 0.0),
        'ึ' => ("1d 3f 6g 9f bd 1d/*ag", 0.0),
        'ื' => ("1d 3f 6g 9f bd 1d/bd bh/8f 8h", 0.0),
        '็' => ("2d 3f 5g 9g bi/2d 4e 6d/*8e", 0.0),
        'ุ' => ("*7C 9C 9F", 0.0),
        'ู' => ("*6C 8C 8E bE bB", 0.0),
        'ฺ' => ("9C 9D", 0.0),
        '่' => ("ad ag", 0.0),
        '้' => ("*7g 9f 7d bf ch", 0.0),
        '๊' => ("*6e 4f 5g 7f 9g ad ch", 0.0),
        '๋' => ("7f bf/9d 9h", 0.0),
        '์' => ("*8e 8g ci", 0.0),
        'ํ' => ("*ae", 0.0),
        '๎' => ("bh 8h 8f af/8f 7e 8d bd", 0.0),
        '๐' => ("30 12 17 39 79 97 92 70 30", 11.0),
        '๑' => ("*54 41 23 17 39 79 97 94 71 5B", 11.0),
        '๒' => ("0b 29 20 a0 a7 98 77 58 46 44/*64", 12.0),
        '๓' => ("*32 13 17 39 58 55/58 89 a7 a3 80", 12.0),
        '๔' => ("bb 98 48 16 12 30 52 a0/*75 54 52", 12.0),
        '๕' => ("bb 98 48 16 12 30 52 a0/*75 54 52/*6a", 12.0),
        '๖' => ("0b 29 36 68 88 a6 a2 80 40 23/*43", 12.0),
        '๗' => ("*32 13 17 39 57 55/57 79 97 92 80/bb c7 a2 80", 13.0),
        '๘' => ("bb 98 48 16 11 30 43 60 90 a2/*83", 12.0),
        '๙' => ("*42 13 17 39 59 66 90/66 88 a5 b8 bb", 12.0),
        _ => return None,
    })
}

/// A letter's width, in widths of an ordinary one: nothing for the marks above and below others.
pub(super) fn width(c: char) -> Option<f64> {
    drawn(c).map(|(_, w)| w / UNITS)
}

pub(super) fn is_mark(c: char) -> bool {
    width(c) == Some(0.0)
}

/// Whether a line of text can end between two letters: not between a letter and its marks or the
/// vowels that follow it, nor after a vowel written before its letter.
pub(super) fn parts_between(before: Option<char>, after: char) -> bool {
    let leads = matches!(before, Some('เ'..='ไ'));
    let follows = is_mark(after) || matches!(after, 'ะ' | 'า' | 'ำ' | 'ๅ' | 'ๆ' | 'ฯ');
    !leads && !follows
}

/// Where the marks of a letter go: on the last one that is no mark itself.
#[derive(Default)]
pub(super) struct Pen {
    start: DVec2,
    letter: Option<char>,
    /// A vowel stands on it already.
    vowel: bool,
}

impl Pen {
    /// Add the lines of `c` to `out`, its left end on the line at `at`, `unit` the width and height
    /// of a point. `next` is the letter after it. False when it is no Thai letter.
    pub fn draw(&mut self, c: char, next: Option<char>, at: DVec2, unit: DVec2, out: &mut Vec<(DVec2, DVec2)>) -> bool {
        let Some((lines, width)) = drawn(c) else {
            *self = Self::default();
            return false;
        };
        let mut by = DVec2::ZERO;
        if width > 0.0 {
            *self = Self { start: at, letter: Some(c), vowel: false };
        } else if let Some((letter, wide)) = self.letter.and_then(|l| Some((l, drawn(l)?.1))) {
            by.x = wide - UNITS;
            match c {
                'ุ' | 'ู' | 'ฺ' => {
                    by.y = -OFF;
                    if matches!(letter, 'ญ' | 'ฎ' | 'ฏ' | 'ฐ' | 'ฤ' | 'ฦ') {
                        by.y -= RAISED;
                    }
                }
                _ => {
                    by.y = OFF;
                    // Beside a tall stem, not across it.
                    if matches!(letter, 'ป' | 'ฝ' | 'ฟ' | 'ฬ') {
                        by.x -= 3.0;
                    }
                    let vowel = matches!(c, 'ั' | 'ิ'..='ื' | '็' | 'ํ');
                    if !vowel && (self.vowel || next == Some('ำ')) {
                        by.y += RAISED;
                    }
                    self.vowel |= vowel;
                }
            }
        }
        let start = self.start;
        let on = |p: DVec2| start + (p + by) * unit;
        for line in lines.split('/') {
            let mut last = None;
            for word in line.split(' ') {
                let ring = word.strip_prefix('*');
                let mut marks = ring.unwrap_or(word).bytes().map(|b| match b {
                    b'0'..=b'9' => f64::from(b - b'0'),
                    b'a'..=b'z' => f64::from(b - b'a') + 10.0,
                    _ => -f64::from(b.saturating_sub(b'A')) - 1.0,
                });
                let p = DVec2::new(marks.next().unwrap_or(0.0), marks.next().unwrap_or(0.0));
                if ring.is_some() {
                    let corner = |k: u32| on(p + DVec2::from_angle(TAU * (f64::from(k) + 0.5) / 8.0) * RING);
                    out.extend((0..8).map(|k| (corner(k), corner(k + 1))));
                    continue;
                }
                if let Some(from) = last {
                    out.push((on(from), on(p)));
                }
                last = Some(p);
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::text::{line_width, strokes, wrap};
    use crate::drawing::{Align, VAlign};

    fn lines(text: &str) -> Vec<(DVec2, DVec2)> {
        strokes(text, Align::Left, VAlign::Base)
    }

    fn top(text: &str) -> f64 {
        lines(text).iter().flat_map(|l| [l.0.y, l.1.y]).fold(f64::MIN, f64::max)
    }

    fn bottom(text: &str) -> f64 {
        lines(text).iter().flat_map(|l| [l.0.y, l.1.y]).fold(f64::MAX, f64::min)
    }

    #[test]
    fn every_thai_letter_has_lines() {
        let given = |c: &char| matches!(c, '\u{0E01}'..='\u{0E3A}' | '\u{0E3F}'..='\u{0E4E}' | '\u{0E50}'..='\u{0E59}');
        for c in ('\u{0E01}'..='\u{0E59}').filter(given) {
            assert!(drawn(c).is_some(), "{c} U+{:04X}", c as u32);
            let on = lines(&format!("ก{c}"));
            assert!(on.len() > lines("ก").len(), "{c}");
            assert!(on.iter().all(|(a, b)| a.is_finite() && b.is_finite() && a.y > -1.0 && b.y < 2.0), "{c}");
        }
    }

    #[test]
    fn marks_take_no_room_and_stand_on_each_other() {
        assert_eq!(line_width("ที่"), line_width("ท"));
        // A tone mark goes up for a vowel under it, and for the ring of the vowel after it.
        assert!(top("ที่") > top("ท่") + 0.1);
        assert!(top("น้ำ") > top("น้") + 0.1);
        // A vowel below goes under the foot of a letter that has one.
        assert!(bottom("ญุ") < bottom("กุ") - 0.05);
    }

    #[test]
    fn lines_end_between_whole_letters() {
        let text = "ห้องประชุมใหญ่ชั้นที่";
        let broken = wrap(text, 3.0);
        assert!(broken.len() > 3 && broken.concat() == text, "{broken:?}");
        for line in &broken {
            assert!(!is_mark(line.chars().next().unwrap()) && !line.ends_with('ใ'), "{broken:?}");
        }
    }
}
