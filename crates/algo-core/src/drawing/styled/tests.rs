use super::*;
use crate::drawing::text::LINE_PITCH;

fn style() -> Arc<TextStyle> {
    Arc::new(TextStyle { name: "OFFICE".into(), font: "arial.ttf".into(), width: 1.0, ..TextStyle::default() })
}

fn paragraph(raw: &str, width: f64) -> StyledText {
    let form = Form::Paragraph { width, place: 1, spacing: (1, 1.0), tall: None };
    StyledText { at: DVec2::new(10.0, 50.0), height: 2.0, angle: 0.0, style: style(), raw: raw.into(), stored: Stored::Plainly, form }
}

fn line(raw: &str) -> StyledText {
    let form = Form::Line { to: None, across: 0, up: 0, width: 1.0, oblique: 0.0, drawn: 0 };
    StyledText { form, ..paragraph(raw, 0.0) }
}

/// How long a line in Arial is, and what of it is empty before its first and behind its last letter.
fn room(words: &str, height: f64) -> (f64, [f64; 2]) {
    let all: Vec<_> = words.chars().map(|c| crate::drawing::glyphs::letter_room(c, Letters::default())).collect();
    (height * all.iter().map(|r| r.0).sum::<f64>(), [height * all[0].1[0], height * all[all.len() - 1].1[1]])
}

/// The same without what is empty at its ends.
fn long(words: &str, height: f64) -> f64 {
    let (wide, [before, behind]) = room(words, height);
    wide - before - behind
}

/// Where the first letter of a piece begins, which is not where its room does.
fn begins(r: &Run) -> f64 {
    let first = r.text.chars().next().unwrap();
    r.at.x + r.height * crate::drawing::glyphs::letter_room(first, r.letters).1[0]
}

/// The pieces of a text: what they say, how high, wide, bold and in what colour.
fn looks(t: &StyledText) -> Vec<(String, f64, f64, bool, Option<Ink>)> {
    t.runs().into_iter().map(|r| (r.text, r.height, r.letters.width, r.letters.bold, r.ink)).collect()
}

#[test]
fn words_come_without_their_codes() {
    for (raw, words) in [
        (r"\pxqc;{\fArial Narrow|b1|i0|c0|p34;\C7;SHEET NO.}", "SHEET NO."),
        (r"{\fArial|b1|i0;\H1.5x;HILL HOUSE\P\fArial|b0|i0;\H0.5x;4 Mill Lane}", "HILL HOUSE\n4 Mill Lane"),
        (r"\A1;50 %%c \H0.7x;\S+0.1^ -0.2;", "50 Ø +0.1/-0.2"),
        (r"A \{B\} C:\\D", r"A {B} C:\D"),
        (r"\LUNDER\l and \W0.85;narrow", "UNDER and narrow"),
        ("ONE^JTWO^ THREE", "ONE\nTWO^THREE"),
        // What only looks like a code.
        (r"50% \Hfull", "50% Hfull"),
    ] {
        assert_eq!(paragraph(raw, 0.0).words(), words, "{raw}");
    }
    // One line has no codes but the signs.
    assert_eq!(line(r"{A}\P %%d").words(), r"{A}\P °");
}

#[test]
fn a_text_changes_its_words_and_keeps_its_look() {
    for (raw, words, after) in [
        (r"\pxqc;{\fArial Narrow|b1|i0|c0|p34;\C7;SHEET 5}", "SHEET 17", r"\pxqc;{\fArial Narrow|b1|i0|c0|p34;\C7;SHEET 17}"),
        // The name of a value stays bold.
        (r"{\fArial|b1;DATE:} 1 MAY", "DATE: 12 JUNE", r"{\fArial|b1;DATE:} 12 JUNE"),
        (r"{\fArial|b1;\H1.5x;HILL HOUSE\P\fArial|b0;\H0.5x;4 Mill Lane}", "MILL\n9 Hill Road", r"{\fArial|b1;\H1.5x;MILL\P\fArial|b0;\H0.5x;9 Hill Road}"),
        // One line more, one less, and none.
        (r"{\C1;A\PB}", "A\nB\nC", r"{\C1;A\PB\PC}"),
        (r"{\C1;A\PB\PC}", "A\nB", r"{\C1;A\PB}"),
        (r"{\C1;A}", "", r"{\C1;}"),
        (r"{\C1;}", "A", r"{\C1;A}"),
        (r"\H3;A", r"{B\C}", r"\H3;\{B\\C\}"),
        (r"\A1;5 \S1/2;", "6", r"\A1;6"),
        ("SAME", "SAME", "SAME"),
    ] {
        let new = paragraph(raw, 0.0).saying(words);
        assert_eq!(new.raw, after, "{raw} to {words}");
        assert_eq!(new.words(), words, "{raw} to {words}");
    }
    let new = line("NO. 5").saying("NO. 6 {NEW}");
    assert_eq!((new.raw.as_str(), new.words().as_str()), ("NO. 6 {NEW}", "NO. 6 {NEW}"));
}

#[test]
fn thai_goes_back_the_way_it_was_stored() {
    let said = "แผนผังไฟ";
    let western: String = said.chars().map(|c| char::from_u32(c as u32 - 0x0E00 + 0xA0).unwrap()).collect();
    let keys: String = said.chars().map(|c| key_for_thai(c).unwrap()).collect();
    for (stored, raw) in [(Stored::Plainly, said.to_string()), (Stored::AsWestern, western), (Stored::AsKeys, keys)] {
        let t = StyledText { stored, ..line(&raw) };
        assert_eq!(t.words(), said, "{stored:?}");
        let new = t.saying("แผนไฟ");
        assert_eq!(new.words(), "แผนไฟ", "{stored:?}");
        assert_eq!(new.raw.is_ascii(), stored == Stored::AsKeys);
        assert_eq!(new.raw.chars().any(|c| c > '\u{0E00}'), stored == Stored::Plainly);
    }
}

#[test]
fn every_piece_has_its_own_look_and_place() {
    let t = paragraph(r"\H3;A{\fArial|b1;\C1;\W0.5;B}\P\H0.5x;C", 0.0);
    let ink = |n| Some(Ink::Index(n));
    assert_eq!(
        looks(&t),
        [("A".into(), 3.0, 1.0, false, None), ("B".into(), 3.0, 0.5, true, ink(1)), ("C".into(), 1.5, 1.0, false, None)]
    );
    let runs = t.runs();
    // The first line hangs from the top; the next is as far down as its own height asks for.
    assert_eq!((runs[0].at.y, runs[1].at.y), (47.0, 47.0));
    assert!((begins(&runs[0]) - 10.0).abs() < 1e-9 && (begins(&runs[2]) - 10.0).abs() < 1e-9, "{runs:?}");
    assert!(runs[1].at.x > 11.0, "{}", runs[1].at);
    assert!((runs[2].at.y - (47.0 - LINE_PITCH * 1.5)).abs() < 1e-9, "{}", runs[2].at);
}

#[test]
fn lines_start_where_paragraphs_say() {
    let at = |raw: &str, place: i64| {
        let form = Form::Paragraph { width: 40.0, place, spacing: (2, 1.5), tall: None };
        StyledText { form, ..paragraph(raw, 0.0) }.runs().into_iter().map(|r| DVec2::new(begins(&r), r.at.y)).collect::<Vec<_>>()
    };
    let middle = at(r"\pxqc;AB", 1);
    let wide = long("AB", 2.0);
    assert!((middle[0].x - (30.0 - 0.5 * wide)).abs() < 1e-9, "{}", middle[0]);
    // Anchored at the lower right, set to the left of its own space.
    let left = at(r"\pql;AB\PCD", 9);
    assert!((left[0].x - (10.0 - 40.0)).abs() < 1e-9 && (left[1].y - 50.0).abs() < 1e-9, "{left:?}");
    assert!((left[0].y - left[1].y - LINE_PITCH * 1.5 * 2.0).abs() < 1e-9);
    // Indents count in heights of the text.
    let indented = at(r"\pxi-1,l3,t3;1^IAB", 1);
    assert!((indented[0].x - 14.0).abs() < 1e-9 && (indented[1].x - 16.0).abs() < 0.01, "{indented:?}");
}

#[test]
fn long_lines_wrap_as_often_as_the_file_says() {
    let words = "FIVE WORDS ON TWO LINES";
    let wide = long(words, 2.0);
    let wrapped = |tall: Option<f64>, width: f64| {
        let form = Form::Paragraph { width, place: 1, spacing: (1, 1.0), tall };
        StyledText { form, ..paragraph(words, 0.0) }.runs().into_iter().map(|r| r.text).collect::<Vec<_>>()
    };
    assert_eq!(wrapped(None, 0.6 * wide), ["FIVE WORDS ON", "TWO LINES"]);
    // A narrower font than the one counted with here put it all on one line.
    assert_eq!(wrapped(Some(2.0), 0.9 * wide), [words]);
    assert_eq!(wrapped(None, 0.9 * wide).len(), 2);
}

/// As CAD programs do: a word is never parted, and what is empty behind the last letter of a line
/// doesn't count.
#[test]
fn words_stay_whole_and_lines_fit_to_the_letter() {
    let set = |raw: &str, height: f64, width: f64, place: i64| {
        let form = Form::Paragraph { width, place, spacing: (1, 1.0), tall: None };
        StyledText { form, height, ..paragraph(raw, 0.0) }.runs()
    };
    let lines = |raw: &str, height: f64, width: f64| set(raw, height, width, 5).into_iter().map(|r| r.text).collect::<Vec<_>>();
    // A column narrower than the word, which sticks out on both sides.
    let notes = set("NOTES", 2.0, 0.3, 5);
    assert_eq!((notes.len(), notes[0].text.as_str()), (1, "NOTES"));
    assert!((begins(&notes[0]) - (10.0 - 0.5 * long("NOTES", 2.0))).abs() < 1e-9, "{}", notes[0].at);
    assert_eq!(lines("NOTES AND MORE", 2.0, 0.3), ["NOTES", "AND", "MORE"]);
    // Columns as wide as Arial makes these lines, less what is empty behind their last letters.
    for (words, height, column) in [(r"\W0.85;SITE PLAN", 2.5, 14.93), ("LOWER HALL & STAGE MACHINERY", 1.5, 36.3)] {
        let whole = lines(words, height, column);
        assert_eq!(whole.len(), 1, "{whole:?} in {column}");
        assert_eq!(lines(words, height, 0.99 * column).len(), 2, "{words}");
    }
}

#[test]
fn moves_and_scales_hold_for_every_part() {
    let t = paragraph(r"\H3;A\H2x;B", 20.0);
    let m = DAffine2::from_scale_angle_translation(DVec2::splat(10.0), 0.5, DVec2::new(1.0, 2.0));
    let big = t.transformed(&m);
    assert_eq!((big.raw.as_str(), big.height), (r"\H30;A\H2x;B", 20.0));
    assert!(matches!(big.form, Form::Paragraph { width, .. } if (width - 200.0).abs() < 1e-9));
    for (a, b) in t.runs().iter().zip(big.runs()) {
        assert!(m.transform_point2(a.at).distance(b.at) < 1e-9 && (b.angle - 0.5).abs() < 1e-12);
        assert!((b.height - 10.0 * a.height).abs() < 1e-9);
    }
    let back = big.transformed(&m.inverse());
    assert!(back.at.distance(t.at) < 1e-12 && (back.height - 2.0).abs() < 1e-12 && back.raw == t.raw, "{back:?}");
}

/// Unlike those of paragraphs, what is empty beside its letters counts.
#[test]
fn a_single_line_stands_as_its_file_says() {
    let to = Some(DVec2::new(30.0, 40.0));
    let at = |across, up, drawn| StyledText { form: Form::Line { to, across, up, width: 0.8, oblique: 15.0, drawn }, ..line("AB") }.runs().remove(0);
    let wide = room("AB", 2.0).0 * 0.8;
    let r = at(1, 2, 0);
    assert!(r.at.distance(DVec2::new(30.0 - 0.5 * wide, 39.0)) < 1e-9 && r.oblique == 15.0 && r.letters.width == 0.8, "{r:?}");
    assert!(at(2, 0, 0).at.distance(DVec2::new(30.0 - wide, 40.0)) < 1e-9);
    // Drawn backwards from its left end it reaches to the left; here it can be read there.
    let r = StyledText { form: Form::Line { to: None, across: 0, up: 0, width: 1.0, oblique: 0.0, drawn: 2 }, ..line("AB") }.runs().remove(0);
    assert!((r.at.x - (10.0 - room("AB", 2.0).0)).abs() < 1e-9);
}
