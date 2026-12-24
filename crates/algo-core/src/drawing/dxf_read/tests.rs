use std::f64::consts::{FRAC_PI_2, PI};

use super::*;
use crate::drawing::{
    Align, AttributeDef, DimStyle, Dimension, Ends, Entity, Fill, Form, Ink, Insert, Layer, Layout, LeaderEnd, LeaderMeets, Linetype, Link, Note, Paper,
    Path, Pen, Placing, Plotting, Shape, VAlign, Viewport, nearest_index, render_drawing_png, write_dxf,
};
use crate::random::Rng;

/// Group codes and values, one pair a line and the code first, as a DXF file.
pub(super) fn pairs(text: &str) -> String {
    let lines = text.lines().map(str::trim).filter(|l| !l.is_empty());
    lines.map(|l| l.split_once(' ').unwrap_or((l, ""))).map(|(code, value)| format!("{code}\n{value}\n")).collect()
}

/// A file with these header variables, table records, blocks and entities.
pub(super) fn file(header: &str, tables: &str, blocks: &str, entities: &str) -> String {
    let sections = [("HEADER", header), ("TABLES", tables), ("BLOCKS", blocks), ("ENTITIES", entities)];
    let all: String = sections.iter().map(|(name, body)| format!("0 SECTION\n2 {name}\n{body}\n0 ENDSEC\n")).collect();
    pairs(&format!("{all}0 EOF"))
}

/// A newer file of nothing but these entities.
fn model(entities: &str) -> DxfImport {
    read(&file("9 $ACADVER\n1 AC1032\n9 $INSUNITS\n70 4", "", "", entities))
}

fn read(text: &str) -> DxfImport {
    read_dxf(text.as_bytes()).unwrap()
}

/// The same file in the binary form, with two byte codes.
fn binary(text: &str) -> Vec<u8> {
    let mut out = b"AutoCAD Binary DXF\r\n\x1a\0".to_vec();
    let lines: Vec<&str> = text.lines().collect();
    for pair in lines.as_chunks::<2>().0 {
        let code: i16 = pair[0].parse().unwrap();
        out.extend(code.to_le_bytes());
        match code {
            10..=59 | 140..=147 | 210..=239 => out.extend(pair[1].parse::<f64>().unwrap().to_le_bytes()),
            60..=79 | 170..=175 | 370..=379 => out.extend(pair[1].parse::<i16>().unwrap().to_le_bytes()),
            90..=99 => out.extend(pair[1].parse::<i32>().unwrap().to_le_bytes()),
            _ => out.extend([pair[1].as_bytes(), b"\0"].concat()),
        }
    }
    out
}

fn texts(d: &Drawing) -> Vec<String> {
    let text = |e: &Entity| if let Shape::Text { text, .. } = &e.shape { Some(text.clone()) } else { None };
    d.flat().entities.iter().filter_map(text).collect()
}

fn near(a: DVec2, b: DVec2) -> bool {
    a.distance(b) < 1e-6
}

/// Length of everything drawn on a layer, and its corners.
fn measure(d: &Drawing, layer: &str) -> (f64, DVec2, DVec2) {
    let flat = d.flat();
    let mut out = (0.0, DVec2::INFINITY, DVec2::NEG_INFINITY);
    for e in flat.entities.iter().filter(|e| flat.layers[e.layer].name == layer) {
        for shape in e.shape.drawn_in(e.scale.unwrap_or(flat.resolved_scale()), flat.letters_of(e)).iter() {
            for (points, closed) in shape.outlines(1e-4) {
                out.0 += points.windows(2).map(|w| w[0].distance(w[1])).sum::<f64>();
                out.0 += if closed { points[0].distance(points[points.len() - 1]) } else { 0.0 };
                for p in points {
                    out = (out.0, out.1.min(p), out.2.max(p));
                }
            }
        }
    }
    out
}

#[test]
fn simple_shapes_come_in_exactly() {
    let got = model(
        "0 LINE\n8 A\n10 1\n20 2\n11 4\n21 6
         0 CIRCLE\n8 A\n10 5\n20 5\n40 3
         0 ARC\n8 A\n10 0\n20 0\n40 2\n50 270\n51 90
         0 ELLIPSE\n8 A\n10 1\n20 1\n11 4\n21 0\n40 0.5\n41 0\n42 6.283185307179586
         0 LWPOLYLINE\n8 A\n90 2\n70 0\n10 0\n20 0\n42 1\n10 2\n20 0
         0 SOLID\n8 A\n10 0\n20 0\n11 2\n21 0\n12 0\n22 1\n13 2\n23 1",
    );
    let shapes: Vec<&Shape> = got.drawing.entities.iter().map(|e| &e.shape).collect();
    assert_eq!(shapes[0], &Shape::Line(DVec2::new(1.0, 2.0), DVec2::new(4.0, 6.0)));
    assert_eq!(shapes[1], &Shape::Circle { center: DVec2::splat(5.0), radius: 3.0 });
    let Shape::Arc { start, end, .. } = shapes[2] else { panic!("{:?}", shapes[2]) };
    assert!((end - start - PI).abs() < 1e-9 && near(DVec2::from_angle(*start), -DVec2::Y));
    assert!(matches!(shapes[3], Shape::Ellipse { ratio, .. } if (ratio - 0.5).abs() < 1e-12));
    let Shape::Path(p) = shapes[4] else { panic!("{:?}", shapes[4]) };
    assert_eq!((p.vertices[0].1, p.closed), (1.0, false));
    // Its corners are stored in zigzag order; the area tells whether they were put right.
    let area = |s: &Shape| match s {
        Shape::Solid([a, b, c]) => 0.5 * (*b - *a).perp_dot(*c - *a).abs(),
        Shape::Fill(f) => f.loops[0].area().abs(),
        _ => 0.0,
    };
    assert!((shapes[5..].iter().map(|s| area(s)).sum::<f64>() - 2.0).abs() < 1e-9);
    assert!(got.notes.is_empty(), "{:?}", got.notes);
}

#[test]
fn mirrored_and_raised_planes_are_seen_from_the_top() {
    // Seen from below: x runs the other way.
    let got = model("0 CIRCLE\n8 A\n10 5\n20 2\n30 0\n40 1\n210 0\n220 0\n230 -1\n0 ARC\n8 A\n10 5\n20 2\n40 1\n50 0\n51 90\n210 0\n220 0\n230 -1");
    let Shape::Circle { center, .. } = got.drawing.entities[0].shape else { panic!() };
    assert!(near(center, DVec2::new(-5.0, 2.0)));
    let (length, lo, hi) = measure(&got.drawing, "A");
    assert!((length - 2.5 * PI).abs() < 1e-2, "{length}");
    assert!(near(lo.round(), DVec2::new(-6.0, 1.0)) && near(hi.round(), DVec2::new(-4.0, 3.0)));
}

#[test]
fn text_and_binary_files_of_all_ages_read_the_same() {
    let body = "0 LINE\n8 WALLS\n10 0\n20 0\n30 0\n11 4\n21 3\n31 0\n0 TEXT\n8 NOTES\n10 1\n20 1\n30 0\n40 0.25\n1 Bar\n50 30";
    let of = |version: &str| file(&format!("9 $ACADVER\n1 {version}\n9 $INSUNITS\n70 6"), "", "", body);
    let new = read(&of("AC1032"));
    assert_eq!((new.unit, new.unit_known), ("m", true));
    assert_eq!(measure(&new.drawing, "WALLS").0, 5000.0);
    for version in ["AC1009", "AC1012", "AC1014", "AC1015", "AC1018", "AC1021", "AC1024", "AC1027"] {
        assert_eq!(read(&of(version)).drawing, new.drawing, "{version}");
        if version != "AC1009" {
            assert_eq!(read_dxf(&binary(&of(version))).unwrap().drawing, new.drawing, "{version} in binary");
        }
    }
    let windows = of("AC1032").replace('\n', "\r\n");
    assert_eq!(read(&windows).drawing, new.drawing);
}

#[test]
fn units_can_be_missing_or_given() {
    let of = |header: &str| file(header, "", "", "0 LINE\n8 0\n10 0\n20 0\n11 10\n21 0");
    let size = |text: &str, unit| {
        let got = read_dxf_with(text.as_bytes(), &DxfOptions { unit, ..DxfOptions::default() }).unwrap();
        (measure(&got.drawing, "0").0, got.unit_known)
    };
    assert_eq!(size(&of(""), None), (10.0, false));
    assert_eq!(size(&of("9 $INSUNITS\n70 0"), None), (10.0, false));
    assert_eq!(size(&of("9 $INSUNITS\n70 1"), None), (254.0, true));
    assert_eq!(size(&of("9 $INSUNITS\n70 1"), Some("m")), (10_000.0, true));
    let base = read_dxf_with(of("9 $INSBASE\n10 3\n20 4\n30 0\n9 $INSUNITS\n70 5").as_bytes(), &DxfOptions::default()).unwrap().base;
    assert_eq!(base, DVec2::new(30.0, 40.0));
}

#[test]
fn letters_of_every_kind_of_file() {
    let line = |text: &str| texts(&model(&format!("0 TEXT\n8 0\n10 0\n20 0\n40 1\n1 {text}")).drawing).remove(0);
    assert_eq!(line(r"\U+0E2B\U+0E49\U+0E2D\U+0E07"), "ห้อง");
    assert_eq!(line("%%c20 %%p1 45%%d %%uTITLE%%u"), "\u{D8}20 \u{B1}1 45\u{B0} TITLE");
    let old = |page: &str, bytes: &[u8]| {
        let text = file(&format!("9 $ACADVER\n1 AC1015\n9 $DWGCODEPAGE\n3 {page}"), "", "", "0 TEXT\n8 0\n10 0\n20 0\n40 1\n1 HERE");
        let at = text.find("HERE").unwrap();
        let all = [&text.as_bytes()[..at], bytes, &text.as_bytes()[at + 4..]].concat();
        texts(&read_dxf(&all).unwrap().drawing).remove(0)
    };
    assert_eq!(old("ANSI_874", b"\xCB\xE9\xCD\xA7"), "ห้อง");
    assert_eq!(old("ANSI_1252", b"Caf\xE9"), "Café");
    assert_eq!(old("ANSI_1251", b"\xCF\xEB\xE0\xED"), "План");
}

#[test]
fn thai_font_files_hold_keyboard_letters() {
    let style = "0 TABLE\n2 STYLE\n0 STYLE\n2 T\n3 thaiplan.shx\n0 STYLE\n2 L\n3 romans.shx\n0 ENDTAB";
    let text = |style: &str| format!("0 TEXT\n8 0\n10 0\n20 0\n40 1\n7 {style}\n1 shk,\n");
    let got = read(&file("9 $ACADVER\n1 AC1032", style, "", &(text("T") + &text("L"))));
    assert_eq!(texts(&got.drawing), ["ห้าม", "shk,"]);
    assert!(got.notes.iter().any(|n| n.starts_with("1 text") && n.contains("Kedmanee")), "{:?}", got.notes);
}

#[test]
fn paragraphs_lose_their_codes_and_keep_their_lines() {
    let got = model(r"0 MTEXT
8 0
10 0
20 0
40 2.5
41 100
71 1
1 {\fArial|b1|i0|c0|p34;Main\Pdoor} \pxqc;\W0.85;\C1;2.4 \S1/2; m \{x\}");
    let Shape::Styled(text) = &got.drawing.entities[0].shape else { panic!("{:?}", got.drawing.entities) };
    assert_eq!(text.words(), "Main\ndoor 2.4 1/2 m {x}");
    // Every piece keeps its look: the first two lines are bold, the rest is red and narrow.
    let looks: Vec<_> = text.runs().iter().map(|r| (r.letters.bold, r.letters.width, r.ink)).collect();
    assert_eq!(looks, [(true, 1.0, None), (true, 1.0, None), (false, 0.85, Some(Ink::Index(1)))]);
}

/// A door of 900 on layer 0 and a leaf on `DOORS`, put in a row, mirrored and turned.
const DOOR: &str = "0 BLOCK\n8 0\n2 DOOR\n70 0\n10 0\n20 0\n3 DOOR\n1\n0 LINE\n8 0\n10 0\n20 0\n11 900\n21 0
    0 ARC\n8 DOORS\n10 0\n20 0\n40 900\n50 0\n51 90\n0 ENDBLK\n8 0";

#[test]
fn blocks_are_shared_and_stand_where_they_were_put() {
    let rows = "0 INSERT\n8 PLAN\n2 DOOR\n10 1000\n20 0\n41 -1\n50 90\n0 INSERT\n8 PLAN\n2 door\n10 0\n20 5000\n70 3\n71 2\n44 2000\n45 -1500";
    let got = read(&file("", "", DOOR, rows));
    assert_eq!(got.blocks.len(), 1);
    let inserts: Vec<&Insert> =
        got.drawing.entities.iter().filter_map(|e| if let Shape::Insert(i) = &e.shape { Some(i) } else { None }).collect();
    assert_eq!(inserts.len(), 7);
    assert!(inserts.iter().all(|i| Arc::ptr_eq(&i.block, &got.blocks[0])));
    assert!(near(inserts[6].at, DVec2::new(4000.0, 3500.0)));
    // What lies on layer 0 shows on the layer of the insert.
    assert!((measure(&got.drawing, "PLAN").0 - 7.0 * 900.0).abs() < 1e-6);
    assert!((measure(&got.drawing, "DOORS").0 - 7.0 * 900.0 * FRAC_PI_2).abs() < 0.1);
    // Mirrored, then turned: the leaf points down from the hinge.
    let flat = got.drawing.flat();
    let Shape::Line(a, b) = flat.entities[0].shape else { panic!() };
    assert!(near(a, DVec2::new(1000.0, 0.0)) && near(b, DVec2::new(1000.0, -900.0)), "{a} {b}");
}

/// The two diagonals of a box and a white fill over them, which the file says to draw first, and the
/// box itself, about which it says nothing.
#[test]
fn things_are_drawn_in_the_order_a_file_notes() {
    let line = |handle: &str, x: f64| format!("0 LINE\n5 {handle}\n8 0\n10 {x}\n20 0\n11 50\n21 100\n");
    let things = |k: u32| {
        let h = |n: u32| format!("{:X}", 16 * k + n);
        let fill = "8 0\n62 255\n2 SOLID\n70 1\n91 1\n92 3\n72 0\n73 1\n93 4\n10 0\n20 0\n10 100\n20 0\n10 100\n20 100\n10 0\n20 100";
        let circle = format!("0 CIRCLE\n5 {}\n8 0\n10 50\n20 50\n40 9\n", h(1));
        format!("{circle}{}{}0 HATCH\n5 {}\n{fill}\n", line(&h(2), 0.0), line(&h(3), 100.0), h(4))
    };
    // The fill takes the place of the first line, and each line moves up by one.
    let table = |k: u32, owner: &str| {
        let h = |n: u32| format!("{:X}", 16 * k + n);
        let rows = [(4, 2), (2, 3), (3, 4)].map(|(own, place)| format!("331 {}\n5 {}\n", h(own), h(place)));
        format!("0 SORTENTSTABLE\n5 FF{k}\n330 EE\n100 AcDbSortentsTable\n330 {owner}\n{}", rows.concat())
    };
    let records = "0 BLOCK_RECORD\n5 A1\n2 *Model_Space\n0 BLOCK_RECORD\n5 A2\n2 *Paper_Space\n0 BLOCK_RECORD\n5 A3\n2 BOX\n";
    let block = format!("0 BLOCK\n2 BOX\n10 0\n20 0\n{}0 ENDBLK", things(3));
    let paper = things(2).replace("8 0\n", "67 1\n8 0\n");
    let model = format!("{}{paper}0 INSERT\n5 1F\n8 0\n2 BOX\n10 0\n20 0", things(1));
    let layout = "0 LAYOUT\n5 B1\n100 AcDbPlotSettings\n44 420\n45 297\n100 AcDbLayout\n1 S-1\n71 1\n330 A2\n";
    let objects = [table(1, "A1"), table(2, "A2"), "331 21\n5 0\n".into(), table(3, "A3"), layout.into()].concat();
    let text = file("9 $ACADVER\n1 AC1032", &format!("0 TABLE\n2 BLOCK_RECORD\n{records}0 ENDTAB"), &block, &model);
    let text = text.replace("0\nEOF\n", &pairs(&format!("0 SECTION\n2 OBJECTS\n{objects}0 ENDSEC\n0 EOF")));
    let kinds = |d: &Drawing| -> String {
        let kind = |e: &Entity| match &e.shape {
            Shape::Circle { .. } => 'o',
            Shape::Fill(_) => '#',
            Shape::Line(a, _) if a.x == 0.0 => '/',
            Shape::Line(..) => '\\',
            Shape::Insert(_) => 'B',
            _ => '?',
        };
        d.entities.iter().map(kind).collect()
    };
    let got = read(&text);
    assert_eq!((kinds(&got.drawing).as_str(), kinds(&got.blocks[0].drawing).as_str()), ("o#/\\B", "o#/\\"));
    let sheet = read_dxf_sheet(text.as_bytes(), &SheetOptions::default()).unwrap();
    // A place of 0 is the last, and then only comes the edge of the paper.
    assert_eq!(kinds(&sheet.drawing), "#/\\o?");
}

/// A multileader from a tip over a bend, with a level piece of 8 to the left or right, its words, how
/// it meets them, and a picture of it.
fn multileader(tip: [f64; 2], bend: [f64; 2], way: f64, words: &str, meets: i64, seen: &str, scale: &str) -> String {
    let [(tx, ty), (bx, by)] = [tip, bend].map(|p| (p[0], p[1]));
    let (at, place) = if words.is_empty() { (0.0, 1) } else { (bx + way * 9.0, if way > 0.0 { 1 } else { 3 }) };
    let y = if words.is_empty() { 0.0 } else { by + 1.0 };
    let seen = if seen.is_empty() { String::new() } else { format!("160 {}\n310 {}\n310 {}\n", seen.len() / 2, &seen[..100], &seen[100..]) };
    format!(
        "0 MULTILEADER\n5 77\n100 AcDbEntity\n8 0\n{seen}100 AcDbMLeader\n270 2\n300 CONTEXT_DATA{{\n40 {scale}\n10 {bx}\n20 {by}\n30 0\n41 2\n140 3\n145 1\n\
         174 {meets}\n175 {meets}\n290 1\n304 {words}\n11 0\n21 0\n31 1\n340 0\n12 {at}\n22 {y}\n32 0\n13 1\n23 0\n33 0\n43 0\n45 1\n170 1\n171 {place}\n296 0\n\
         302 LEADER{{\n290 1\n291 1\n10 {bx}\n20 {by}\n30 0\n11 {way}\n21 0\n31 0\n90 0\n40 8\n304 LEADER_LINE{{\n10 {tx}\n20 {ty}\n30 0\n91 0\n305 }}\n271 0\n303 }}\n301 }}\n\
         170 1\n91 -1023410175\n171 9\n291 1\n41 8\n42 3\n92 -1023410171\n"
    )
}

#[test]
fn multileaders_are_notes_and_get_lost_words_from_their_picture() {
    let texts = [("(2X) LAMPS", [20.0, 99.0]), ("BY OTHERS", [22.0, 95.0])];
    let picture = super::preview::tests::picture;
    let under = picture(&[[8.0, 40.0], [33.0, 40.0]], &[("HALL", [8.0, 42.0])], 2.0);
    let lost = picture(&[[60.0, 70.0], [60.0, 100.0]], &texts, 2.0);
    let all = [
        multileader([0.0, 0.0], [20.0, 30.0], 1.0, r"{\C1;TWO}\PLINES", 1, "", "1"),
        multileader([0.0, 0.0], [0.0, 40.0], 1.0, "HALL", 6, &under, "1"),
        multileader([0.0, 0.0], [0.0, 40.0], 1.0, "HALL", 6, "", "1"),
        multileader([60.0, 70.0], [60.0, 100.0], -1.0, "", 1, &lost, "1"),
        multileader([60.0, 70.0], [60.0, 100.0], -1.0, "", 1, &lost, "-9.2E+226"),
        multileader([60.0, 70.0], [60.0, 100.0], -1.0, "", 1, "", "1"),
        // Its first piece is shorter than two arrows.
        multileader([0.0, 0.0], [0.0, 5.0], 1.0, "NEAR", 1, "", "1"),
    ];
    let got = model(&all.concat());
    let note = |n: usize| match &got.drawing.entities[n].shape {
        Shape::Note(note) => (note, note.given.as_ref().unwrap()),
        other => panic!("{n}: {other:?}"),
    };
    let v = DVec2::new;
    let (first, given) = note(0);
    assert_eq!(given.leaders, [vec![v(0.0, 0.0), v(20.0, 30.0), v(28.0, 30.0)]]);
    let text = given.text.as_ref().unwrap();
    assert_eq!((text.raw.as_str(), text.at, text.height), (r"{\C1;TWO}\PLINES", v(29.0, 31.0), 2.0));
    assert_eq!((first.end, first.arrow, first.ink, first.lineweight), (LeaderEnd::Arrow, 3.0, Ink::Index(1), Some(9)));
    assert_eq!(got.drawing.entities[0].ink, Ink::Index(5));
    // The line under the words: as long as in the picture, or as the words.
    assert_eq!(note(1).1.leaders[0].last(), Some(&v(33.0, 40.0)));
    let far = note(2).1.leaders[0].last().unwrap();
    assert!(far.y == 40.0 && (15.0..18.0).contains(&far.x), "{far}");
    // Words the file lost, ending together one gap before the leader.
    let text = note(3).1.text.as_ref().unwrap();
    assert_eq!((text.words().as_str(), text.at.y), ("(2X) LAMPS\nBY OTHERS", 101.0));
    assert!(text.raw.starts_with(r"\fArial|b1|i0|"), "{}", text.raw);
    // Drawn from the picture: a line and a text of its own.
    let rest = &got.drawing.entities[4..];
    assert!(matches!(&rest[0].shape, Shape::Path(p) if p.vertices.len() == 2), "{:?}", rest[0].shape);
    assert!(matches!(&rest[1].shape, Shape::Styled(t) if t.words() == "(2X) LAMPS\nBY OTHERS"), "{:?}", rest[1].shape);
    assert!(note(6).1.text.is_none() && note(7).0.end == LeaderEnd::Plain);
    let told = |what: &str| got.notes.iter().any(|n| n.contains(what));
    assert!(told("1 multileaders lack words") && told("1 multileaders have no words") && told("1 multileaders have broken"), "{:?}", got.notes);
}

#[test]
fn inserts_show_the_part_a_file_clips_them_to() {
    let block = "0 BLOCK\n2 HALL\n70 0\n10 5\n20 5\n0 LINE\n8 0\n10 0\n20 7\n11 40\n21 7\n0 ENDBLK\n";
    let put = |own: &str| format!("0 INSERT\n5 {own}0\n102 {{ACAD_XDICTIONARY\n360 {own}1\n102 }}\n8 0\n2 HALL\n10 100\n20 50\n41 2\n42 2\n50 90\n");
    // From the drawing to the block, and from the drawing to a plane that starts at 90, 50.
    let matrices = "40 0\n40 0.5\n40 0\n40 -20\n40 -0.5\n40 0\n40 0\n40 55\n40 0\n40 0\n40 1\n40 0\n\
                    40 1\n40 0\n40 0\n40 -90\n40 0\n40 1\n40 0\n40 -50\n40 0\n40 0\n40 1\n40 0\n";
    let filter = |own: &str, points: &str, front: &str, on: u8| {
        let dictionary = |n: u8, name: &str| format!("0 DICTIONARY\n5 {own}{n}\n330 0\n100 AcDbDictionary\n3 OTHER\n360 99\n3 {name}\n360 {own}{}\n", n + 1);
        let edge = format!("100 AcDbFilter\n100 AcDbSpatialFilter\n{points}210 0\n220 0\n230 1\n11 90\n21 50\n31 0\n71 {on}\n{front}73 0\n{matrices}");
        format!("{}{}0 SPATIAL_FILTER\n5 {own}3\n330 {own}2\n{edge}", dictionary(1, "ACAD_FILTER"), dictionary(2, "SPATIAL"))
    };
    let two = "70 2\n10 0\n20 0\n10 10\n20 20\n";
    let three = "70 3\n10 0\n20 0\n10 10\n20 0\n10 0\n20 20\n";
    let bent = "70 4\n10 0\n20 0\n10 10\n20 0\n10 2\n20 2\n10 0\n20 20\n";
    let objects = [
        filter("A", two, "72 0\n", 1),
        filter("B", three, "72 1\n40 12.5\n", 1),
        filter("C", two, "72 0\n", 0),
        filter("D", bent, "72 0\n", 1),
        filter("E", "70 1\n10 0\n20 0\n", "72 0\n", 1),
    ];
    let model = ["A", "B", "C", "D", "E"].map(put).concat() + "0 INSERT\n5 F0\n8 0\n2 HALL\n10 0\n20 0";
    let text = file("", "", &block.trim_end().replace("ENDBLK\n", "ENDBLK"), &model);
    let text = text.replace("0\nEOF\n", &pairs(&format!("0 SECTION\n2 OBJECTS\n{}0 ENDSEC\n0 EOF", objects.concat())));
    let got = read(&text);
    let edges: Vec<Option<Vec<DVec2>>> = got.drawing.entities.iter().map(|e| match &e.shape {
        Shape::Insert(i) => i.clip.clone(),
        other => panic!("{other:?}"),
    }).collect();
    let v = DVec2::new;
    // Two points are a rectangle in the plane, and a turned one in the block.
    assert_eq!(edges[0], Some(vec![v(5.0, 10.0), v(5.0, 5.0), v(15.0, 5.0), v(15.0, 10.0)]));
    assert_eq!(edges[1], Some(vec![v(5.0, 10.0), v(5.0, 5.0), v(15.0, 10.0)]));
    assert_eq!(edges[3].as_ref().map(Vec::len), Some(4));
    assert_eq!((&edges[2], &edges[4], &edges[5]), (&None, &None, &None));
    let told = |what: &str| got.notes.iter().any(|n| n.starts_with("1 insert") && n.contains(what));
    assert!(told("bends inwards") && told("broken numbers"), "{:?}", got.notes);
    // The line of the block, from 0 to 40, shows from 5 to 15: 20 mm on the drawing.
    let first = Drawing { entities: got.drawing.entities[..1].to_vec(), ..got.drawing.clone() };
    let Shape::Line(a, b) = first.flat().entities[0].shape else { panic!("{:?}", first.flat().entities) };
    assert!((a.distance(b) - 20.0).abs() < 1e-9, "{a} to {b}");
    // Written and read again it is the same.
    let mut out = Vec::new();
    write_dxf(&got.drawing, &mut out).unwrap();
    let again = read_dxf(&out).unwrap();
    for (e, edge) in again.drawing.entities.iter().zip(&edges) {
        let Shape::Insert(i) = &e.shape else { panic!("{:?}", e.shape) };
        assert_eq!(i.clip.is_some(), edge.is_some());
        let far = i.clip.iter().flatten().zip(edge.iter().flatten()).map(|(a, b)| a.distance(*b)).fold(0.0, f64::max);
        assert!(far < 1e-9, "{:?} and {edge:?}", i.clip);
    }
}

/// Texts of blocks keep their style, codes, column and anchor, and attributes stand as the file has
/// them, mirrored ones too: in the drawing, in a file made of it, and where the block is put again.
#[test]
fn texts_of_blocks_go_from_file_to_file_unchanged() {
    let style = "0 TABLE\n2 STYLE\n0 STYLE\n2 OFFICE\n70 0\n40 0\n41 0.9\n50 0\n71 0\n3 arialn.ttf\n4\n1001 ACAD\n1000 Arial Narrow\n1071 34\n0 ENDTAB";
    let attribute = |kind: &str, at: [f64; 2], more: &str| {
        format!("0 {kind}\n8 0\n10 {}\n20 {}\n40 2.5\n1 G-1\n41 0.9\n51 0\n7 OFFICE\n2 NO\n70 0\n{more}", at[0], at[1])
    };
    let block = format!(
        "0 BLOCK\n2 GATE\n70 2\n10 0\n20 0\n0 MTEXT\n8 0\n10 20\n20 10\n40 3\n41 30\n71 5\n7 OFFICE\n1 {{\\fArial|b1|i0|c0|p34;\\C1;GATE}}\\PNORTH\n{}0 ENDBLK",
        attribute("ATTDEF", [5.0, 2.0], "3 Number\n")
    );
    // Turned over, and its attribute with it: written backwards.
    let model = format!("0 INSERT\n8 0\n66 1\n2 GATE\n10 100\n20 0\n41 -1\n42 1\n{}0 SEQEND\n8 0", attribute("ATTRIB", [95.0, 2.0], "71 2\n"));
    let got = read(&file("9 $ACADVER\n1 AC1032", style, &block, &model));
    let put = |d: &Drawing| match &d.entities[0].shape {
        Shape::Insert(i) => i.clone(),
        other => panic!("{other:?}"),
    };
    let first = put(&got.drawing);
    let Shape::Styled(sign) = &first.block.drawing.entities[0].shape else { panic!("{:?}", first.block.drawing.entities) };
    assert_eq!((sign.raw.as_str(), sign.style.name.as_str()), (r"{\fArial|b1|i0|c0|p34;\C1;GATE}\PNORTH", "OFFICE"));
    assert!(matches!(sign.form, Form::Paragraph { width: 30.0, place: 5, .. }), "{:?}", sign.form);
    let runs = sign.runs();
    assert_eq!(runs.iter().map(|r| (r.letters.bold, r.ink)).collect::<Vec<_>>(), [(true, Some(Ink::Index(1))), (false, None)]);

    let mut out = Vec::new();
    write_dxf(&got.drawing, &mut out).unwrap();
    let second = put(&read_dxf(&out).unwrap().drawing);
    assert_eq!(second.block.drawing.entities[0].shape, first.block.drawing.entities[0].shape);
    for insert in [&first, &second] {
        let on_drawing = insert.attributes().next().unwrap().0.styled.as_ref().unwrap().transformed(&insert.transform(1.0));
        let Form::Line { drawn, .. } = on_drawing.form else { panic!("{:?}", on_drawing.form) };
        assert!(on_drawing.at.distance(DVec2::new(95.0, 2.0)) < 1e-9 && drawn == 2, "{on_drawing:?}");
    }

    // Put again with other words, on a layer and in a colour.
    let mut d = Drawing::default();
    let put_again = Placing {
        points: vec![DVec2::new(300.0, 0.0)],
        angles_deg: vec![0.0],
        scales: vec![2.0],
        mirror: vec![false],
        layer: Some("SIGNS".into()),
        color: Some(3),
        on_paper: false,
        values: vec!["NO=G-7".into()],
    };
    d.place_blocks(&[&Drawing::of_block(Arc::clone(&first.block))], &put_again).unwrap();
    let flat = d.flat();
    let said: Vec<_> = flat.entities.iter().filter_map(|e| if let Shape::Text { text, .. } = &e.shape { Some((text.as_str(), e.ink, flat.layers[e.layer].name.as_str())) } else { None }).collect();
    let own = |t: &str| said.iter().find(|s| s.0 == t).unwrap_or_else(|| panic!("{t}: {said:?}"));
    assert_eq!((own("G-7").2, own("GATE").2, own("GATE").1, own("NORTH").2), ("SIGNS", "SIGNS", Ink::Index(1), "SIGNS"));
    let (lo, hi) = d.bounds().unwrap();
    assert!(lo.x > 300.0 && hi.x < 400.0 && hi.y < 60.0, "{lo} to {hi}");
}

#[test]
fn attributes_say_what_each_copy_says() {
    let block = "0 BLOCK\n8 0\n2 TAG\n70 2\n10 0\n20 0\n0 CIRCLE\n8 0\n10 0\n20 0\n40 5\n0 ATTDEF\n8 0\n10 0\n20 0\n40 2\n1 ?\n3 Number\n2 NO\n70 0\n0 ENDBLK";
    let put = "0 INSERT\n8 0\n66 1\n2 TAG\n10 50\n20 0\n0 ATTRIB\n8 0\n10 50\n20 0\n40 2\n1 D-07\n2 NO\n70 0\n0 SEQEND\n8 0";
    let got = read(&file("", "", block, put));
    assert_eq!(texts(&got.drawing), ["D-07"]);
    let [Entity { shape: Shape::Insert(i), .. }] = &got.drawing.entities[..] else { panic!("{:?}", got.drawing.entities) };
    assert_eq!((i.block.attributes[0].tag.as_str(), i.block.attributes[0].prompt.as_str()), ("NO", "Number"));
    assert_eq!(i.values, [("NO".to_string(), "D-07".to_string())]);
}

#[test]
fn values_go_to_the_attribute_they_stand_on() {
    // Two lines of a room's name with one tag, and the inserts say the lower one first.
    let attribute = |kind: &str, y: f64, text: &str| format!("0 {kind}\n8 0\n10 0\n20 {y}\n40 2\n1 {text}\n2 NAME\n70 0\n");
    let block = "0 BLOCK\n8 0\n2 ROOM\n70 2\n10 0\n20 0\n0 CIRCLE\n8 0\n10 0\n20 0\n40 9\n".to_string()
        + &attribute("ATTDEF", 5.0, "?")
        + &attribute("ATTDEF", -5.0, "?")
        + "0 ENDBLK";
    let put = |x: i32| format!("0 INSERT\n8 0\n66 1\n2 ROOM\n10 {x}\n20 0\n");
    let at = |x: i32, y: i32, text: &str| format!("0 ATTRIB\n8 0\n10 {x}\n20 {y}\n40 2\n1 {text}\n2 NAME\n70 0\n");
    let end = "0 SEQEND\n8 0\n";
    let all = [
        put(100) + &at(100, -5, "room") + &at(100, 5, "Green") + end,
        // Moved a little by hand: a text of its own, and the other keeps its place.
        put(200) + &at(203, -4, "low") + &at(200, 5, "High") + end,
        put(300) + &at(300, -5, "only") + end,
    ];
    let got = read(&file("", "", &block, &all.concat()));
    let placed = |d: &Drawing| {
        let flat = d.flat();
        let of = |e: &Entity| if let Shape::Text { at, text, .. } = &e.shape { Some((text.clone(), at.x.round() as i64, at.y.round() as i64)) } else { None };
        let mut all: Vec<_> = flat.entities.iter().filter_map(of).collect();
        all.sort();
        all
    };
    let want = [("Green", 100, 5), ("High", 200, 5), ("low", 203, -4), ("only", 300, -5), ("room", 100, -5)].map(|(t, x, y)| (t.to_string(), x, y));
    assert_eq!(placed(&got.drawing), want);
    let mut out = Vec::new();
    write_dxf(&got.drawing, &mut out).unwrap();
    let back = read_dxf(&out).unwrap();
    assert_eq!(placed(&back.drawing), want);
    // Empty and hidden ones come back as they are, not as texts beside their block.
    assert_eq!(back.drawing.entities.len(), got.drawing.entities.len());
}

#[test]
fn annotative_objects_are_told_apart_and_can_be_left_out() {
    let note = |on: i32| format!("1001 OTHER\n1070 1\n1070 1\n1001 AcadAnnotative\n1000 AnnotativeData\n1002 {{\n1070 1\n1070 {on}\n1002 }}\n");
    let text = |says: &str, on: i32| format!("0 TEXT\n8 A\n10 0\n20 0\n40 2\n1 {says}\n{}", note(on));
    let line = "0 LINE\n8 A\n10 0\n20 0\n11 9\n21 0\n";
    let block = |name: &str, more: &str| format!("0 BLOCK\n8 0\n2 {name}\n70 0\n10 0\n20 0\n{line}{more}0 ENDBLK\n");
    let attribute = |kind: &str, on: i32| format!("0 {kind}\n8 0\n10 0\n20 0\n40 2\n1 K-{on}\n2 CODE\n70 0\n{}", note(on));
    let records = "0 TABLE\n2 BLOCK_RECORD\n0 BLOCK_RECORD\n5 A1\n2 MARK\n".to_string() + &note(1) + "0 ENDTAB";
    let blocks = block("CHAIR", &attribute("ATTDEF", 1)) + &block("MARK", "");
    let put = |name: &str, more: &str| format!("0 INSERT\n8 0\n66 1\n2 {name}\n10 0\n20 0\n{more}0 SEQEND\n8 0\n");
    let all = [
        text("always", 0),
        text("at 1:50", 1),
        put("CHAIR", &attribute("ATTRIB", 1)),
        put("CHAIR", &attribute("ATTRIB", 0)),
        put("MARK", ""),
        text("elsewhere", 1).replace("8 A", "8 B"),
    ];
    let whole = file("", &records, &blocks, &all.concat());
    let read = |annotative: bool| {
        let options = DxfOptions { annotative, skip_layers: vec!["B".into()], ..DxfOptions::default() };
        let got = read_dxf_with(whole.as_bytes(), &options).unwrap();
        let mut texts = texts(&got.drawing);
        texts.sort();
        let note = got.notes.iter().find(|n| n.contains("annotative")).unwrap().clone();
        (texts, got.drawing.entities.len(), note)
    };
    let (texts, count, note) = read(true);
    assert_eq!((texts, count), (["K-0", "K-1", "always", "at 1:50"].map(String::from).to_vec(), 5));
    assert!(note.starts_with("3 annotative") && note.contains("`annotative` false"), "{note}");
    // The chair whose code is left out still shows.
    let (texts, count, note) = read(false);
    assert_eq!((texts, count), (["K-0", "always"].map(String::from).to_vec(), 3));
    assert!(note.starts_with("3 annotative") && note.contains("left out"), "{note}");
}

#[test]
fn odd_block_names_come_through_a_drawing_and_back() {
    let named = |name: &str, body: &str| format!("0 BLOCK\n8 0\n2 {name}\n70 0\n10 0\n20 0\n{body}\n0 ENDBLK\n");
    let line = |to: i32| format!("0 LINE\n8 0\n10 0\n20 0\n11 {to}\n21 0");
    let put = |name: &str| format!("0 INSERT\n8 0\n2 {name}\n10 0\n20 0\n");
    let names = ["SITE$0$CHAIR", "เก้าอี้ 1", "a|b"];
    let blocks = named("*U12", &line(7)) + &named("*U13", &line(11)) + &named(names[0], &put("*U12")) + &named(names[1], &put("*U13")) + &named(names[2], &line(13));
    let got = read(&file("9 $ACADVER\n1 AC1032", "", &blocks, &names.map(put).concat()));
    let length = |d: &Drawing| measure(d, "0").0;
    assert_eq!(length(&got.drawing), 31.0);

    let mut out = Vec::new();
    write_dxf(&got.drawing, &mut out).unwrap();
    let back = read_dxf(&out).unwrap();
    assert_eq!(length(&back.drawing), 31.0);
    let mut seen: Vec<&str> = back.blocks.iter().map(|b| b.name.as_str()).collect();
    assert!(seen.contains(&names[0]) && seen.contains(&names[1]), "{seen:?}");
    assert!(seen.iter().all(|n| !n.contains(['*', '|'])), "{seen:?}");
    seen.sort();
    seen.dedup();
    assert_eq!(seen.len(), back.blocks.len());
}

#[test]
fn layers_keep_their_looks() {
    let layers = "0 TABLE\n2 LAYER
        0 LAYER\n2 COLD\n70 1\n62 3\n6 DASHED\n370 50
        0 LAYER\n2 DARK\n70 0\n62 -5\n6 CONTINUOUS
        0 LAYER\n2 LIT\n70 0\n62 1\n6 CENTER\n0 ENDTAB";
    let on = |layer: &str, to: i32| format!("0 LINE\n8 {layer}\n10 0\n20 0\n11 {to}\n21 0\n");
    // A block on each: frozen hides all of it, off only what takes its layer.
    let block = format!("0 BLOCK\n8 0\n2 B\n70 0\n10 0\n20 0\n{}{}0 ENDBLK", on("0", 10), on("LIT", 100));
    let all = on("COLD", 1) + &on("DARK", 1) + &on("LIT", 1000) + "0 INSERT\n8 COLD\n2 B\n10 0\n20 0\n0 INSERT\n8 DARK\n2 B\n10 0\n20 0";
    let got = read(&file("", layers, &block, &all)).drawing;
    let layer = |name: &str| got.layers.iter().find(|l| l.name == name).unwrap();
    let cold = layer("COLD");
    assert!(cold.frozen && !cold.off && cold.color == 3 && cold.lineweight == 50 && cold.linetype == Linetype::Dashed);
    assert!(layer("DARK").off && !layer("DARK").frozen && layer("DARK").color == 5);
    assert_eq!(layer("LIT").linetype, Linetype::Center);
    let shown = ["COLD", "DARK", "LIT"].map(|l| measure(&got, l).0);
    assert_eq!(shown, [0.0, 0.0, 1100.0]);

    let mut out = Vec::new();
    write_dxf(&got, &mut out).unwrap();
    let back = read_dxf(&out).unwrap().drawing;
    let looks = |d: &Drawing| {
        let mut all: Vec<_> = d.layers.iter().map(|l| (l.name.clone(), l.color, l.frozen, l.off, l.linetype.name())).collect();
        all.sort();
        all
    };
    assert_eq!(looks(&back), looks(&got));
}

#[test]
fn layers_can_be_picked() {
    let on = |layer: &str| format!("0 LINE\n8 {layer}\n10 0\n20 0\n11 1\n21 0\n");
    let text = file("", "", "", &["A-WALL", "A-DOOR", "E-POWER"].map(on).concat());
    let names = |layers: &[&str], skip: &[&str]| {
        let list = |l: &[&str]| l.iter().map(|s| s.to_string()).collect();
        let options = DxfOptions { layers: list(layers), skip_layers: list(skip), ..DxfOptions::default() };
        let d = read_dxf_with(text.as_bytes(), &options).unwrap().drawing;
        d.entities.iter().map(|e| d.layers[e.layer].name.clone()).collect::<Vec<_>>()
    };
    assert_eq!(names(&["a-*"], &[]), ["A-WALL", "A-DOOR"]);
    assert_eq!(names(&[], &["*DOOR", "E-POWER"]), ["A-WALL"]);
}

#[test]
fn patterns_fill_what_their_outline_holds() {
    let square = |lo: f64, hi: f64| {
        let corners = [(lo, lo), (hi, lo), (hi, hi), (lo, hi)];
        format!("92 3\n72 0\n73 1\n93 4\n{}", corners.map(|(x, y)| format!("10 {x}\n20 {y}\n")).concat())
    };
    let hatch = |name: &str, solid: i32, tail: &str| {
        format!("0 HATCH\n8 {name}\n10 0\n20 0\n2 {name}\n70 {solid}\n91 2\n{}{}75 0\n76 1\n{tail}\n", square(0.0, 10.0), square(4.0, 6.0))
    };
    let lines = "52 0\n41 1\n77 0\n78 1\n53 0\n43 0\n44 0\n45 0\n46 2\n79 0";
    let got = model(&(hatch("SOLID", 1, "") + &hatch("ROWS", 0, lines)));
    let fills: Vec<&Fill> =
        got.drawing.entities.iter().filter_map(|e| if let Shape::Fill(f) = &e.shape { Some(f) } else { None }).collect();
    assert_eq!(fills.len(), 2, "{:?}", got.drawing.entities);
    assert!(fills[0].is_solid() && fills[0].loops.len() == 2);
    // Rows 2 apart across 10, those through the hole less its 2.
    let drawn: f64 = fills[1].pattern(1e-6).iter().map(|(a, b)| a.distance(*b)).sum();
    assert!((38.0..=60.0).contains(&drawn), "{drawn}");
}

#[test]
fn gradients_are_shown_in_the_colour_between_theirs() {
    let hatch = |tail: &str| {
        let square = "92 2\n72 0\n73 1\n93 4\n10 0\n20 0\n10 9\n20 0\n10 9\n20 9\n10 0\n20 9\n97 0\n";
        format!("0 HATCH\n8 A\n62 1\n2 SOLID\n70 1\n91 1\n{square}75 0\n76 1\n{tail}")
    };
    let ink = |tail: &str| model(&hatch(tail)).drawing.entities[0].ink;
    // From black to a light blue, on a hatch that itself says red.
    let blue = "450 1\n451 0\n452 0\n453 2\n463 0\n63 0\n421 0\n463 1\n63 256\n421 39372\n470 CYLINDER\n";
    assert_eq!(ink(blue), Ink::Index(nearest_index([0, 76, 102])));
    assert_eq!(ink("450 0\n"), Ink::Index(1));
    assert_eq!(ink("450 1\n453 0\n"), Ink::Index(1));
}

/// A solid hatch whose boundary is edges from point to point, all of them in one path.
fn edged_hatch(layer: &str, loops: &[&[(f64, f64)]]) -> String {
    let edges = loops.iter().flat_map(|l| (0..l.len()).map(|k| (l[k], l[(k + 1) % l.len()])));
    let edges: Vec<String> = edges.map(|(a, b)| format!("72 1\n10 {}\n20 {}\n11 {}\n21 {}\n", a.0, a.1, b.0, b.1)).collect();
    format!("0 HATCH\n8 {layer}\n10 0\n20 0\n2 SOLID\n70 1\n91 1\n92 1\n93 {}\n{}97 0\n75 0\n76 1\n", edges.len(), edges.concat())
}

/// The corners of a rectangle, its short side first.
fn upright(x: f64, y: f64, w: f64, h: f64) -> [(f64, f64); 4] {
    [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]
}

#[test]
fn small_things_on_a_big_drawing_keep_their_shape() {
    // A sofa drawn in metres: a cushion, a round foot, a rounded back.
    let sofa = [
        "0 BLOCK\n8 0\n2 SOFA\n70 0\n10 0\n20 0\n".to_string(),
        edged_hatch("CUSHION", &[&upright(0.0, 0.0, 0.07, 0.2)]),
        "0 CIRCLE\n8 FOOT\n10 1\n20 1\n40 0.05\n".to_string(),
        "0 LWPOLYLINE\n8 BACK\n90 2\n70 1\n10 2\n20 0\n42 1\n10 2.1\n20 0\n42 1\n".to_string(),
        "0 SPLINE\n8 CORD\n70 0\n71 2\n72 6\n73 3\n40 0\n40 0\n40 0\n40 1\n40 1\n40 1\n10 3\n20 0\n10 3.05\n20 0.1\n10 3.1\n20 0\n".to_string(),
        "0 ENDBLK\n".to_string(),
    ];
    let (far, wide) = (500_000.0, 400_000.0);
    let whole = [
        "0 LINE\n8 SITE\n10 0\n20 0\n11 700000\n21 0\n".to_string(),
        edged_hatch("POST", &[&upright(far, wide, 70.0, 200.0)]),
        edged_hatch("PIN", &[&upright(far, wide, 0.5, 5.0)]),
        edged_hatch("KERB", &[&[(0.0, 0.0), (0.001, 0.0), (0.002, 0.001), (600_000.0, 0.0), (0.0, 100_000.0)]]),
        edged_hatch("FRAME", &[&upright(far, wide, 60.0, 90.0), &upright(far + 20.0, wide + 20.0, 10.0, 30.0)]),
        edged_hatch("NOTHING", &[&[(far, wide), (far, wide), (far, wide)]]),
        edged_hatch("NOTHING", &[&[(far, wide), (far + 9.0, wide)]]),
        edged_hatch("NOTHING", &[&[(far, wide), (far + 9.0, wide + 9.0), (far + 5.0, wide + 5.0)]]),
        format!("0 INSERT\n8 0\n2 SOFA\n10 {far}\n20 0\n41 1000\n42 1000\n"),
    ];
    let got = read(&file("", "", &sofa.concat(), &whole.concat()));
    let flat = got.drawing.flat();
    let fills = |layer: &str| -> Vec<Vec<f64>> {
        let on = flat.entities.iter().filter(|e| flat.layers[e.layer].name == layer);
        on.filter_map(|e| if let Shape::Fill(f) = &e.shape { Some(f.loops.iter().map(|l| l.area().abs()).collect()) } else { None }).collect()
    };
    for (layer, areas) in [("POST", vec![14_000.0]), ("PIN", vec![2.5]), ("KERB", vec![3e10]), ("FRAME", vec![5400.0, 300.0]), ("CUSHION", vec![14_000.0])] {
        let found = fills(layer);
        assert_eq!((found.len(), found[0].len()), (1, areas.len()), "{layer}: {found:?}");
        assert!(found[0].iter().zip(&areas).all(|(a, b)| (a - b).abs() < 1e-5 * b), "{layer}: {found:?}");
    }
    assert!(fills("NOTHING").is_empty());
    assert!(got.notes.iter().any(|n| n.contains("HATCH with an empty boundary 3")), "{:?}", got.notes);
    let around = |d: &Drawing, layer: &str| measure(d, layer).0;
    assert!((around(&got.drawing, "FOOT") - 100.0 * PI).abs() < 0.1);
    assert!((around(&got.drawing, "BACK") - 100.0 * PI).abs() < 0.1);
    // A parabola 100 wide and 50 high.
    let cord = 50.0 * (5f64.sqrt() + 2f64.asinh() / 2.0);
    assert!((around(&got.drawing, "CORD") - cord).abs() < 0.1, "{} for {cord}", around(&got.drawing, "CORD"));

    // Taken apart and stretched where it is read, as a tilted block is: its arcs are chords now.
    let tilted = format!("0 INSERT\n8 0\n2 SOFA\n10 {far}\n20 0\n41 1000\n42 1000\n43 1000\n210 0\n220 0.6\n230 0.8\n");
    let got = read(&file("", "", &sofa.concat(), &(whole[0].clone() + &tilted)));
    assert!(got.blocks.len() == 1 && got.drawing.entities.iter().all(|e| !matches!(e.shape, Shape::Insert(_))));
    // An ellipse of 50 by 40, by Ramanujan's formula.
    let h = (10.0f64 / 90.0).powi(2);
    let ellipse = PI * 90.0 * (1.0 + 3.0 * h / (10.0 + (4.0 - 3.0 * h).sqrt()));
    for layer in ["FOOT", "BACK"] {
        let long = around(&got.drawing, layer);
        assert!((long - ellipse).abs() < 0.3, "{layer}: {long} for {ellipse}");
    }
}

#[test]
fn what_cannot_be_shown_is_counted() {
    let got = model("0 REGION\n8 A\n1 acis\n0 REGION\n8 A\n0 3DSOLID\n8 A\n0 LINE\n8 A\n10 0\n20 0\n11 1\n21 0\n0 WHATNOT\n8 A");
    assert_eq!(got.drawing.entities.len(), 1);
    let note = got.notes.iter().find(|n| n.starts_with("left out")).unwrap();
    assert!(note.contains("REGION 2") && note.contains("3DSOLID 1") && note.contains("WHATNOT 1"), "{note}");
}

#[test]
fn blocks_inside_themselves_and_without_end_are_left_out() {
    let named = |name: &str, inside: &str| format!("0 BLOCK\n8 0\n2 {name}\n70 0\n10 0\n20 0\n0 LINE\n8 0\n10 0\n20 0\n11 1\n21 0\n{inside}0 ENDBLK\n");
    let put = |name: &str| format!("0 INSERT\n8 0\n2 {name}\n10 0\n20 0\n");
    let round = named("A", &put("B")) + &named("B", &put("A")) + &named("C", &put("NOWHERE"));
    let got = read(&file("", "", &round, &["A", "B", "C"].map(put).concat()));
    assert!(measure(&got.drawing, "0").0 >= 3.0);
    assert!(!got.notes.is_empty());

    // Each block holds the last one a hundred times: ten of them would be more than any memory holds.
    let hundred = |name: &str| format!("0 INSERT\n8 0\n2 {name}\n10 0\n20 0\n70 10\n71 10\n44 1\n45 1\n");
    let mut deep = named("D0", "");
    for i in 1..=10 {
        deep += &named(&format!("D{i}"), &hundred(&format!("D{}", i - 1)));
    }
    let got = read(&file("", "", &deep, &put("D10")));
    assert!(got.notes.iter().any(|n| n.contains("skip_layers") || n.contains("million")), "{:?}", got.notes);
}

#[test]
fn files_that_are_no_dxf_say_what_to_do() {
    let error = |bytes: &[u8]| read_dxf(bytes).unwrap_err().to_string();
    let dwg = error(b"AC1032\0\0\0\0\0binary");
    assert!(dwg.contains("DWG") && dwg.to_lowercase().contains("save"), "{dwg}");
    assert!(error(b"").contains("empty"));
    assert!(error(b"solid part\nfacet normal 0 0 1\n").contains("no DXF file"));
    let whole = file("", "", DOOR, "0 INSERT\n8 0\n2 DOOR\n10 0\n20 0");
    let cut = error(&whole.as_bytes()[..whole.len() / 2]);
    assert!(cut.contains("missing"), "{cut}");
}

#[test]
fn damaged_files_never_stop_the_reader() {
    let style = "0 TABLE\n2 LAYER\n0 LAYER\n2 A\n70 0\n62 3\n6 DASHED\n0 ENDTAB";
    let entities = "0 INSERT\n8 A\n2 DOOR\n10 0\n20 0\n70 2\n71 2\n44 5\n45 5\n0 SPLINE\n8 A\n70 8\n71 3\n72 8\n73 4\n40 0\n40 0\n40 0\n40 0\n40 1\n40 1\n40 1\n40 1
        10 0\n20 0\n10 1\n20 2\n10 3\n20 2\n10 4\n20 0\n0 MTEXT\n8 A\n10 0\n20 0\n40 1\n41 20\n1 {\\fArial;One\\PTwo}
        0 HATCH\n8 A\n2 SOLID\n70 1\n91 1\n92 2\n72 0\n73 1\n93 3\n10 0\n20 0\n10 1\n20 0\n10 1\n20 1\n75 0\n76 1\n0 LWPOLYLINE\n8 A\n90 2\n70 1\n10 0\n20 0\n42 0.5\n10 5\n20 5";
    let whole = file("9 $ACADVER\n1 AC1032", style, DOOR, entities);
    assert_eq!(read(&whole).notes, Vec::<String>::new());
    let mut rng = Rng::new(7);
    for whole in [whole.clone().into_bytes(), binary(&whole)] {
        for cut in (0..whole.len()).step_by(3) {
            let _ = read_dxf(&whole[..cut]);
        }
        for _ in 0..2000 {
            let mut bytes = whole.clone();
            for _ in 0..=rng.below(3) {
                let at = rng.below(bytes.len() as u64) as usize;
                bytes[at] = b"0123456789-.eAZ\n\0\xff"[rng.below(18) as usize];
            }
            if let Ok(got) = read_dxf(&bytes) {
                got.drawing.check().unwrap();
                got.drawing.flat();
            }
        }
    }
}

/// Everything Locust can put on a drawing comes back the same from its own files.
#[test]
fn locusts_own_files_come_back_the_same() {
    let v = DVec2::new;
    let mut lamp = Drawing { plot_scale: 10.0, ..Drawing::default() };
    let (zero, body) = (lamp.layer(Layer::new("0", 7, Linetype::Continuous, 25)), lamp.layer(Layer::new("BODY", 1, Linetype::Continuous, 25)));
    lamp.push(body, Shape::Circle { center: v(20.0, 0.0), radius: 20.0 });
    lamp.push(zero, Shape::Line(DVec2::ZERO, v(40.0, 0.0)));
    lamp.push(body, Shape::Text { at: v(0.0, 5.0), height: 2.5, text: "โคม".into(), angle: 0.0, align: Align::Left, valign: VAlign::Base });
    let tag = AttributeDef { default: "?".into(), ..AttributeDef::new("NO", v(20.0, -30.0), 3.0) };
    let lamp = Arc::new(Block::new("LAMP", v(20.0, 0.0), lamp, vec![tag]));

    let mut d = Drawing { plot_scale: 20.0, ..Drawing::default() };
    let mut on = |name: &str, shape: Shape| {
        let layer = d.layer(Layer::new(name, 3, Linetype::Hidden, 35));
        d.push(layer, shape);
    };
    let ring = |r: f64| Path { vertices: vec![(v(-r, 0.0), 1.0), (v(r, 0.0), 1.0)], closed: true };
    on("LINE", Shape::Line(v(1.0, 2.0), v(300.0, 40.0)));
    on("CIRCLE", Shape::Circle { center: v(50.0, 60.0), radius: 25.0 });
    on("ARC", Shape::Arc { center: v(50.0, 60.0), radius: 25.0, start: 5.5, end: 7.5 });
    on("ELLIPSE", Shape::Ellipse { center: v(9.0, 9.0), major: v(30.0, 40.0), ratio: 0.3, start: 1.0, end: 4.0 });
    on("PATH", Shape::Path(Path { vertices: vec![(v(0.0, 0.0), 0.4), (v(80.0, 0.0), 0.0), (v(80.0, 50.0), -0.2)], closed: true }));
    on("SOLID", Shape::Solid([v(0.0, 0.0), v(9.0, 0.0), v(0.0, 7.0)]));
    on("FILL", Shape::Fill(Fill::solid(vec![ring(30.0), ring(10.0)])));
    on("TEXT", Shape::Text { at: v(10.0, 20.0), height: 3.5, text: "ห้อง 1\nØ20".into(), angle: 0.4, align: Align::Center, valign: VAlign::Middle });
    on("DIM", Shape::Dimension(Dimension::Linear {
        stations: vec![v(0.0, 0.0), v(120.0, 0.0), v(500.0, 0.0)],
        dir: v(1.0, 0.0),
        line: v(0.0, -10.0),
        out: v(0.0, -12.0),
        times: 1.0,
        texts: Vec::new(),
        style: DimStyle { ends: Ends::Tick, decimals: 1, text_height: 2.5, cad: None },
    }));
    on("LAMPS", Shape::Insert(Insert { scale: v(-2.0, 2.0), angle: 0.7, values: vec![("NO".into(), "L-7".into())], ..Insert::new(Arc::clone(&lamp), v(400.0, 100.0)) }));
    for turn in [1.0, 2.0, 3.0, 4.0, 5.0] {
        let values = vec![("NO".to_string(), format!("T-{turn}"))];
        on("TURNED", Shape::Insert(Insert { angle: turn, values, ..Insert::new(Arc::clone(&lamp), v(1000.0, 100.0 * turn)) }));
    }
    let note = Note {
        tips: vec![v(0.0, 0.0), v(60.0, 20.0)],
        via: Vec::new(),
        from: v(100.0, 100.0),
        out: v(8.0, 0.0),
        leftward: false,
        flush_left: false,
        lean: 1.0,
        landing: 3.0,
        end: LeaderEnd::Arrow,
        arrow: 2.5,
        meets: LeaderMeets::FirstLine,
        gap: None,
        ink: Ink::Index(5),
        lineweight: None,
        height: 2.5,
        text: "two\nlines".into(),
        given: None,
    };
    on("NOTE", Shape::Note(Box::new(note.clone())));
    on("DOT", Shape::Note(Box::new(Note { end: LeaderEnd::Dot, ink: Ink::ByLayer, ..note })));
    on("SYMBOLS", Shape::Insert(Insert { on_paper: true, ..Insert::new(lamp, v(100.0, 400.0)) }));
    let bold = d.layers.iter().position(|l| l.name == "TEXT").unwrap();
    d.layers[bold].letters = crate::drawing::Letters { font: None, bold: true, width: 0.85 };
    let own = d.entities[0].layer;
    d.entities.push(Entity { ink: Ink::Index(6), pen: Pen { linetype: Some(Linetype::Center), lineweight: Some(70), ..Pen::default() }, ..Entity::new(own, Shape::Line(v(0.0, 0.0), v(0.0, 9.0))) });

    let mut out = Vec::new();
    write_dxf(&d, &mut out).unwrap();
    let back = read_dxf(&out).unwrap();
    for layer in &d.layers {
        let (a, b) = (measure(&d, &layer.name), measure(&back.drawing, &layer.name));
        assert!((a.0 - b.0).abs() < 1e-3 * a.0.max(1.0), "{}: {} long, {} back", layer.name, a.0, b.0);
        assert!(a.0 == 0.0 || a.1.distance(b.1).max(a.2.distance(b.2)) < 0.01, "{}: {a:?} and {b:?}", layer.name);
        let same = back.drawing.layers.iter().find(|l| l.name == layer.name).unwrap();
        assert_eq!((same.color, same.linetype, same.lineweight, same.letters), (3, Linetype::Hidden, 35, layer.letters));
    }
    let sizes = |d: &Drawing| {
        let mut all: Vec<(String, i64)> = Vec::new();
        let flat = d.flat();
        for e in &flat.entities {
            let scale = e.scale.unwrap_or(20.0);
            for shape in e.shape.drawn_in(scale, flat.letters_of(e)).iter() {
                if let Shape::Text { height, text, .. } = shape {
                    // Texts of a file are shown line by line.
                    all.extend(text.lines().map(|l| (l.to_string(), (height * scale * 1e3).round() as i64)));
                }
            }
        }
        all.sort();
        all
    };
    assert_eq!(sizes(&d), sizes(&back.drawing));
    let values = |d: &Drawing| {
        let of = |e: &Entity| if let Shape::Insert(i) = &e.shape { Some(i.value(&i.block.attributes[0]).to_string()) } else { None };
        d.entities.iter().filter_map(of).collect::<Vec<_>>()
    };
    assert_eq!(values(&d), values(&back.drawing));
    let last = back.drawing.entities.iter().find(|e| e.ink == Ink::Index(6)).unwrap();
    assert_eq!(last.pen, Pen { linetype: Some(Linetype::Center), lineweight: Some(70), ..Pen::default() });
}

#[test]
fn a_layer_takes_the_letters_its_texts_agree_on() {
    let styles = "0 TABLE\n2 STYLE\n0 STYLE\n2 HEADS\n70 0\n41 0.8\n3 arialbd.ttf\n0 STYLE\n2 SLIM\n70 0\n41 0.8\n3 arial.ttf\n0 STYLE\n2 NOTED\n70 0\n41 1\n3 letters.ttf\n1001 ACAD\n1000 Letters\n1071 33554466\n0 ENDTAB";
    let text = |layer: &str, style: &str, width: f64| format!("0 TEXT\n8 {layer}\n10 0\n20 0\n40 1\n1 ROOM\n7 {style}\n41 {width}\n");
    let note = "0 MTEXT\n8 NOTES\n10 0\n20 0\n40 1\n1 ROOM\n7 SLIM\n";
    let all = [
        text("HEADS", "HEADS", 0.8),
        text("SAME", "SLIM", 0.8001),
        text("SAME", "SLIM", 0.8),
        text("MIXED", "SLIM", 0.8),
        text("MIXED", "SLIM", 1.0),
        text("NONSENSE", "SLIM", 0.0),
        text("NOTED", "NOTED", 1.0),
        note.to_string(),
    ];
    let got = read(&file("", styles, "", &all.concat())).drawing;
    let letters = |name: &str| {
        let l = got.layers.iter().find(|l| l.name == name).unwrap().letters;
        (l.bold, l.width)
    };
    assert_eq!(["HEADS", "SAME", "NOTES", "NOTED"].map(letters), [(true, 0.8), (false, 0.8), (false, 0.8), (true, 1.0)]);
    assert_eq!(["MIXED", "NONSENSE"].map(letters), [(false, 1.0); 2]);
}

#[test]
fn references_inside_a_file_stay_references() {
    let block = "0 BLOCK\n8 0\n2 SITE\n70 12\n10 0\n20 0\n1 ..\\plans\\site.dwg\n0 ENDBLK";
    let got = read(&file("9 $ACADVER\n1 AC1032", "", block, "0 INSERT\n8 0\n2 SITE\n10 5\n20 5"));
    let link = got.blocks[0].link.as_ref().unwrap();
    assert_eq!((link.path.as_str(), link.overlay), ("..\\plans\\site.dwg", true));
    assert_eq!(link, &Link { path: link.path.clone(), overlay: true, ..Link::default() });
}

/// Dashes of a plan are as long as the sheet says that shows it, and like Locust's own where none does.
#[test]
fn dashes_of_a_plan_go_by_the_sheet_that_shows_it() {
    let line = |name: &str, dashes: &[f64]| {
        let all: String = dashes.iter().map(|d| format!("49 {d}\n74 0\n")).collect();
        format!("0 LTYPE\n2 {name}\n70 0\n3 made up\n72 65\n73 {}\n40 {}\n{all}", dashes.len(), dashes.iter().map(|d| d.abs()).sum::<f64>())
    };
    let axis = [1.25, -0.25, 0.25, -0.25];
    let tables = format!(
        "0 TABLE\n2 LTYPE\n{}{}0 ENDTAB\n0 TABLE\n2 LAYER\n0 LAYER\n2 GRID\n70 0\n62 1\n6 AXIS\n0 ENDTAB",
        line("AXIS", &axis),
        line("FINE", &[0.125, -0.0625])
    );
    let model = "0 LINE\n8 GRID\n10 0\n20 0\n11 6000\n21 0\n0 LINE\n8 GRID\n6 FINE\n48 0.2\n10 0\n20 600\n11 6000\n21 600";
    let plan = read(&file("9 $ACADVER\n1 AC1032", &tables, "", model)).drawing;
    let on = |plotting: Option<Plotting>| {
        let mut d = plan.clone();
        let paper = Paper::from_name("A3").unwrap();
        let view = Viewport {
            at: DVec2::new(100.0, 100.0),
            size: DVec2::new(200.0, 100.0),
            look_at: DVec2::new(3000.0, 300.0),
            scale: 60.0,
            turn: 0.0,
            frozen: Vec::new(),
            border: true,
            edge: None,
        };
        d.add_layout(Layout { name: "S-1".into(), paper, sheet: Drawing::default(), viewports: vec![view], plotting: plotting.map(Arc::new) }).unwrap();
        d
    };
    // The dashes of the axis and of the fine line, in mm on paper.
    let dashes = |d: &Drawing| -> [Vec<f64>; 2] {
        let seen = d.sheet_view(0).unwrap();
        let of = |nth: usize| {
            let e = seen.entities.iter().filter(|e| matches!(&e.shape, Shape::Line(..))).nth(nth).unwrap();
            let linetype = e.pen.linetype.unwrap_or(seen.layers[e.layer].linetype);
            linetype.pattern().iter().map(|p| p.abs() * e.pen.longer(linetype)).collect()
        };
        [of(0), of(1)]
    };
    let near = |a: &[f64], b: &[f64]| a.len() == b.len() && a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-9);
    let sheet = |dashes: f64, dashes_on_paper: bool| Plotting {
        device: Default::default(),
        styles: String::new(),
        with_styles: true,
        with_weights: true,
        scaled_weights: false,
        weights_on_screen: false,
        dashes,
        dashes_on_paper,
        page: None,
    };
    let [grid, fine] = dashes(&on(Some(sheet(300.0, false))));
    assert!(near(&grid, &[6.25, 1.25, 1.25, 1.25]) && near(&fine, &[0.125, 0.0625]), "{grid:?} {fine:?}");
    let [grid, fine] = dashes(&on(Some(sheet(4.0, true))));
    assert!(near(&grid, &[5.0, 1.0, 1.0, 1.0]) && near(&fine, &[0.1, 0.05]), "{grid:?} {fine:?}");
    let fine = Pen { dashes: Some(1e-4), ..Pen::default() };
    assert!(fine.dashed(Linetype::Center).is_empty(), "drawn as a line, not as thousands of dashes");
    // In a picture of 8 pixels a millimetre the axis is 20 dashes, long and short by turns.
    let mut png = Vec::new();
    render_drawing_png(&on(Some(sheet(300.0, false))), 3360, 2376, &mut png).unwrap();
    let mut reader = ::png::Decoder::new(&png[..]).read_info().unwrap();
    let mut rgb = vec![0; reader.output_buffer_size()];
    reader.next_frame(&mut rgb).unwrap();
    // The view is 200 x 100 mm at 100, 100, and the axis 5 mm below its middle.
    let row = 2376 - 8 * 145;
    let dark = |x: usize| (row - 3..row + 3).any(|y| rgb[3 * (y * 3360 + x) + 1] < 200);
    let starts = (1201..1999).filter(|x| dark(*x) && !dark(x - 1)).count();
    assert!((19..=21).contains(&starts), "{starts} dashes in 100 mm");
    // Without a word on it they repeat as often as Locust's own kinds.
    let [grid, fine] = dashes(&on(None));
    let long = |l: Linetype| l.pattern().iter().map(|p| p.abs()).sum::<f64>();
    let same = |a: &[f64], l: Linetype| (a.iter().sum::<f64>() - long(l)).abs() < 1e-9;
    assert!(same(&grid, Linetype::Center) && same(&fine, Linetype::Hidden), "{grid:?} {fine:?}");

    // And a file made of it says the same of each line as the one it came from.
    let mut out = Vec::new();
    write_dxf(&on(Some(sheet(300.0, false))), &mut out).unwrap();
    let out = String::from_utf8(out).unwrap();
    let scale = out.split("$LTSCALE").nth(1).and_then(|r| r.lines().nth(2)).map(|n| n.trim().parse::<f64>());
    assert_eq!(scale, Some(Ok(300.0)));
    let back = read_dxf(out.as_bytes()).unwrap().drawing;
    let pens = |d: &Drawing| d.flat().entities.iter().map(|e| (e.pen.linetype.map(|l| l.name().to_string()), e.pen.dashes)).collect::<Vec<_>>();
    assert_eq!(pens(&back), pens(&plan));
}
