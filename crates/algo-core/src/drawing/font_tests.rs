//! Texts in fonts of their own: in DXF, SVG and blocks, and read back from a file.

use std::sync::Arc;

use glam::DVec2;

use super::*;

fn dxf(d: &Drawing) -> String {
    let mut out = Vec::new();
    write_dxf(d, &mut out).unwrap();
    String::from_utf8(out).unwrap()
}

fn svg(d: &Drawing) -> String {
    let mut out = Vec::new();
    write_svg(d, &mut out).unwrap();
    String::from_utf8(out).unwrap()
}

/// The group code and value pairs of a file's records of one kind.
fn records<'a>(text: &'a str, kind: &str) -> Vec<Vec<(&'a str, &'a str)>> {
    let lines: Vec<&str> = text.lines().collect();
    let mut out: Vec<Vec<(&str, &str)>> = Vec::new();
    for pair in lines.as_chunks::<2>().0 {
        if pair[0].trim() == "0" {
            out.push(Vec::new());
        }
        if let Some(last) = out.last_mut() {
            last.push((pair[0].trim(), pair[1]));
        }
    }
    out.retain(|r| r[0].1 == kind);
    out
}

fn value<'a>(record: &[(&str, &'a str)], code: &str) -> &'a str {
    record.iter().find(|p| p.0 == code).map_or("", |p| p.1)
}

fn in_font(name: &str) -> Letters {
    Letters::of(Font::named(name).unwrap())
}

fn bold(l: Letters) -> Letters {
    Letters { bold: true, ..l }
}

fn words(text: &str) -> Shape {
    Shape::Text { at: DVec2::ZERO, height: 2.5, text: text.into(), angle: 0.0, align: Align::Left, valign: VAlign::Base }
}

/// Each text on one and the same layer, in letters of its own.
fn says(texts: &[(&str, Letters)]) -> Drawing {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let layer = d.layer(Layer::new("WORDS", 7, Linetype::Continuous, 25));
    for (text, letters) in texts {
        d.entities.push(Entity { letters: Some(*letters), ..Entity::new(layer, words(text)) });
    }
    d
}

/// Name, font file, and the family and flags CAD programs go by, of each text style.
fn styles(file: &str) -> Vec<[String; 4]> {
    records(file, "STYLE").iter().map(|r| ["2", "3", "1000", "1071"].map(|c| value(r, c).to_string())).collect()
}

fn wide(d: &Drawing) -> f64 {
    let (lo, hi) = d.bounds().unwrap();
    hi.x - lo.x
}

#[test]
fn a_font_goes_by_its_family_or_its_file() {
    let name = |n: &str| Font::named(n).unwrap().map(Font::name);
    assert_eq!(["", "  "].map(name), [None, None]);
    assert_eq!(name("arial narrow"), Some("Arial Narrow"));
    assert_eq!(name("C:\\Windows\\Fonts\\ARIALNB.TTF"), Some("Arial Narrow"));
    assert_eq!(name("browa.ttf"), Some("Browallia New"));
    assert_eq!(["romans", "RomanS.shx", "txt"].map(name), [Some("romans.shx"), Some("romans.shx"), Some("txt.shx")]);
    assert_eq!(name("Office Sans"), Some("Office Sans"));
    assert_eq!(Font::named("Office Sans").unwrap(), Font::named(" Office Sans ").unwrap());
    let refused = Font::named("Arial, Helvetica").unwrap_err().to_string();
    assert!(refused.contains("such as `Arial Narrow`"), "{refused}");
}

#[test]
fn every_font_in_use_is_a_text_style_with_a_name_people_know() {
    let narrow = in_font("Arial Narrow");
    let d = says(&[
        ("usual", Letters::default()),
        ("heading", bold(narrow)),
        ("value", narrow),
        ("value", narrow),
        ("note", Letters { width: 0.85, ..in_font("Arial") }),
        ("size", in_font("romans.shx")),
        ("size", bold(in_font("romans.shx"))),
        ("name", in_font("Browallia New")),
        ("own", bold(in_font("Office Sans"))),
    ]);
    let file = dxf(&d);
    let expected = [
        ["Standard", "arial.ttf", "", ""],
        ["ARIAL-NARROW-BOLD", "ARIALNB.TTF", "Arial Narrow", "33554466"],
        ["ARIAL-NARROW", "ARIALN.TTF", "Arial Narrow", "34"],
        ["ARIAL-W85", "arial.ttf", "Arial", "34"],
        ["ROMANS", "romans.shx", "", ""],
        ["BROWALLIA-NEW", "", "Browallia New", "34"],
        ["OFFICE-SANS-BOLD", "", "Office Sans", "33554466"],
    ];
    assert_eq!(styles(&file), expected);
    let used: Vec<&str> = records(&file, "TEXT").iter().map(|r| value(r, "7")).collect();
    let names = ["", "ARIAL-NARROW-BOLD", "ARIAL-NARROW", "ARIAL-NARROW", "ARIAL-W85", "ROMANS", "ROMANS", "BROWALLIA-NEW", "OFFICE-SANS-BOLD"];
    assert_eq!(used, names);
    // Their handles are free ones, under the next one the file names.
    let hex = |s: &str| u32::from_str_radix(s, 16).unwrap();
    let lines: Vec<&str> = file.lines().map(str::trim).collect();
    let seed = hex(lines[lines.iter().position(|l| *l == "$HANDSEED").unwrap() + 2]);
    let after_header = lines.as_chunks::<2>().0.iter().skip_while(|p| p[1] != "TABLES");
    let mut handles: Vec<u32> = after_header.filter(|p| p[0] == "5").map(|p| hex(p[1])).collect();
    let all = handles.len();
    handles.sort();
    handles.dedup();
    assert!(handles.len() == all && handles.last().unwrap() < &seed, "{} of {all}, next {seed}", handles.len());
}

#[test]
fn thai_stays_in_a_font_that_has_it_and_leaves_one_that_has_not() {
    // Its own font has Thai letters: the usual one has nothing to do with it.
    let own = dxf(&says(&[("แปลน", in_font("Browallia New")), ("Plan", Letters::default())]));
    assert_eq!(styles(&own)[0][1], "arial.ttf");
    assert_eq!(value(&records(&own, "TEXT")[0], "7"), "BROWALLIA-NEW");
    // Arial Narrow has none: that text goes in the usual font, as wide, and only that one.
    let file = dxf(&says(&[("แปลน", in_font("Arial Narrow")), ("Plan", in_font("Arial Narrow"))]));
    assert_eq!(styles(&file)[0][1..3], ["micross.ttf", "Microsoft Sans Serif"]);
    let texts = records(&file, "TEXT");
    assert_eq!([0, 1].map(|i| (value(&texts[i], "7"), value(&texts[i], "41"))), [("NARROW-82", "0.82"), ("ARIAL-NARROW", "1.0")]);
}

#[test]
fn widths_are_those_of_the_font() {
    let latin = |l: Letters| wide(&says(&[("Width of words 123", l)])) / wide(&says(&[("Width of words 123", Letters::default())]));
    assert!((latin(in_font("Arial Narrow")) - 0.82).abs() < 1e-9);
    assert!((latin(bold(in_font("Arial Narrow"))) - 0.886).abs() < 1e-9);
    assert!(latin(in_font("romans.shx")) > 1.15);
    let thai = |l: Letters| wide(&says(&[("แปลนพื้น", l)])) / wide(&says(&[("แปลนพื้น", Letters::default())]));
    assert!((thai(in_font("Browallia New")) - 1.155).abs() < 1e-9);
}

#[test]
fn svg_names_the_family_and_sizes_it_by_its_capitals() {
    let text = svg(&says(&[("แปลน A", in_font("Browallia New"))]));
    // Capitals 2.5 high in a font whose capitals are 0.4673 of its size.
    assert!(text.contains(r#"font-size="5.349882303""#), "{text}");
    assert!(text.contains("font-family=\"'Browallia New', ") && text.contains(r#"font-size-adjust="cap-height 0.4673""#), "{text}");
    let text = svg(&says(&[("A", in_font("Arial Narrow")), ("B", in_font("romans.shx"))]));
    assert!(text.contains("font-family=\"'Arial Narrow', 'Liberation Sans Narrow', Arial, Helvetica, sans-serif\" text-anchor"), "{text}");
    assert!(text.contains("font-family=\"RomanS, Arial, Helvetica, sans-serif\""), "{text}");
    // Another font in place of it is as wide, near enough: a `B` as wide as it is high.
    let [_, wide] = text.split("textLength=\"").collect::<Vec<_>>()[..] else { panic!("{text}") };
    let wide: f64 = wide.split('"').next().unwrap().parse().unwrap();
    assert!((wide - 2.5).abs() < 0.05 && text.contains(r#"lengthAdjust="spacingAndGlyphs">B<"#), "{text}");
    // Spaces that begin a piece of a line are there.
    let text = svg(&says(&[(" A", in_font("")), ("A  B", in_font("")), ("A B", in_font(""))]));
    assert_eq!(text.matches(r#"xml:space="preserve""#).count(), 2, "{text}");
}

#[test]
fn dimensions_are_written_and_laid_out_in_their_font() {
    let size = |letters: Letters| {
        let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let layer = d.layer(Layer::new("DIMENSIONS", 4, Linetype::Continuous, 18));
        let style = DimStyle { ends: Ends::Tick, decimals: 0, text_height: 2.5, cad: None };
        let stations = vec![DVec2::ZERO, DVec2::new(14.0, 0.0)];
        let (dir, out) = (DVec2::X, DVec2::new(0.0, 10.0));
        let shape = Dimension::Linear { stations, dir, line: DVec2::ZERO, out, times: 1.0, texts: vec!["1200 mm".into()], style };
        d.entities.push(Entity { letters: Some(letters), ..Entity::new(layer, Shape::Dimension(shape)) });
        d
    };
    let narrow = dxf(&size(in_font("Arial Narrow")));
    let style = records(&narrow, "DIMSTYLE").into_iter().find(|r| value(r, "2").ends_with("ARIAL-NARROW")).unwrap();
    let text_style = records(&narrow, "STYLE").into_iter().find(|r| value(r, "2") == "ARIAL-NARROW").unwrap();
    assert_eq!(value(&style, "340"), value(&text_style, "5"));
    assert_eq!(value(&records(&narrow, "DIMENSION")[0], "3"), value(&style, "2"));
    // In its block, too.
    assert_eq!(value(&records(&narrow, "TEXT")[0], "7"), "ARIAL-NARROW");
    // Letters that fit between the ends stay there; wider ones move up a row.
    let moved = |file: &str| value(&records(file, "DIMENSION")[0], "70") == "160";
    assert!(!moved(&narrow) && moved(&dxf(&size(in_font("Verdana")))));
}

#[test]
fn texts_of_blocks_and_sheets_keep_the_font_they_were_made_with() {
    let narrow = in_font("Arial Narrow");
    let mut inside = says(&[("in a block", narrow)]);
    // On layer 0, which takes the look of the layer the block is put on, and an attribute.
    let zero = inside.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    inside.entities.push(Entity { letters: Some(bold(narrow)), ..Entity::new(zero, words("on layer 0")) });
    let tag = AttributeDef { default: "L1".into(), letters: Some(in_font("romans")), ..AttributeDef::new("NO", DVec2::ZERO, 2.5) };
    let block = Arc::new(Block::new("LAMP", DVec2::ZERO, inside, vec![tag]));
    let mut d = says(&[("beside it", in_font("Tahoma"))]);
    d.push(0, Shape::Insert(Insert::new(block, DVec2::ZERO)));
    let wanted = [("beside it", "Tahoma"), ("in a block", "Arial Narrow"), ("on layer 0", "Arial Narrow"), ("L1", "romans.shx")];
    let fonts = |d: &Drawing| -> Vec<(String, &str)> {
        let flat = d.flat();
        let font = |e: &Entity| flat.letters_of(e).font.map_or("", Font::name);
        let text = |e: &Entity| if let Shape::Text { text, .. } = &e.shape { Some((text.clone(), font(e))) } else { None };
        flat.entities.iter().filter_map(text).collect()
    };
    let has_all = |d: &Drawing| {
        let got = fonts(d);
        wanted.iter().for_each(|(t, f)| assert!(got.contains(&(t.to_string(), f)), "{t} in {f}: {got:?}"));
    };
    has_all(&d);
    // On a drawing whose layer of the same name writes another way.
    let mut other = Drawing { plot_scale: 1.0, ..Drawing::default() };
    other.layer(Layer { letters: in_font("Verdana"), ..Layer::new("WORDS", 7, Linetype::Continuous, 25) });
    other.add_moved(&d, DVec2::new(5.0, 0.0));
    has_all(&other);
    let view = Viewport { at: DVec2::new(40.0, 40.0), size: DVec2::splat(60.0), look_at: DVec2::ZERO, scale: 1.0, turn: 0.0, frozen: vec![], border: false, edge: None };
    let sheet = Layout::new("S1", Paper::from_name("A4").unwrap(), None, &[&says(&[("on the sheet", narrow)])], vec![view]).unwrap();
    d.add_layout(sheet).unwrap();
    let file = dxf(&d);
    has_all(&d.shown());
    assert_eq!(fonts(&d.shown()).iter().find(|t| t.0 == "on the sheet").unwrap().1, "Arial Narrow");
    assert_eq!(value(&records(&file, "ATTRIB")[0], "7"), "ROMANS");
    assert_eq!(value(&records(&file, "ATTDEF")[0], "7"), "ROMANS");
}

#[test]
fn fonts_come_back_from_a_file_text_by_text() {
    let narrow = in_font("Arial Narrow");
    let mut d = says(&[("usual", Letters::default()), ("one", bold(narrow)), ("two", Letters { width: 0.85, ..in_font("Arial") }), ("three", in_font("romans.shx"))]);
    let all = d.layer(Layer::new("ALIKE", 7, Linetype::Continuous, 25));
    for _ in 0..2 {
        d.entities.push(Entity { letters: Some(narrow), ..Entity::new(all, words("alike")) });
    }
    let tag = AttributeDef { default: "?".into(), letters: Some(in_font("Cordia New")), ..AttributeDef::new("NO", DVec2::ZERO, 2.5) };
    let block = Arc::new(Block::new("TAG", DVec2::ZERO, says(&[("in it", in_font("Browallia New"))]), vec![tag]));
    d.push(0, Shape::Insert(Insert::new(block, DVec2::ZERO)));
    let back = read_dxf(dxf(&d).as_bytes()).unwrap();
    let texts = |d: &Drawing| -> Vec<(String, Letters)> {
        let text = |e: &Entity| match &e.shape {
            Shape::Text { text, .. } => Some((text.clone(), d.letters_of(e))),
            Shape::Styled(t) => Some((t.words(), t.style.letters())),
            _ => None,
        };
        d.entities.iter().filter_map(text).collect()
    };
    // A text comes back with the font the file names, also where that is the usual one.
    let named = |all: Vec<(String, Letters)>| -> Vec<_> {
        all.into_iter().map(|(t, l)| (t, Letters { font: l.font.or(in_font("Arial").font), ..l })).collect()
    };
    assert_eq!(texts(&back.drawing), named(texts(&d)));
    // A layer whose texts are all alike says so itself, for what is added to it.
    let layer = |n: &str| back.drawing.layers.iter().find(|l| l.name == n).unwrap().letters;
    assert_eq!((layer("ALIKE"), layer("WORDS")), (narrow, Letters::default()));
    let block = &back.blocks[0];
    assert_eq!(texts(&block.drawing)[0].1, in_font("Browallia New"));
    assert_eq!(block.attributes[0].styled.as_ref().unwrap().style.letters(), in_font("Cordia New"));
    // And out again, as they came.
    let again = styles(&dxf(&back.drawing));
    let mut first = styles(&dxf(&d));
    first.sort();
    let mut again = again;
    again.sort();
    assert_eq!(first, again);
}

#[test]
fn a_usual_font_reaches_blocks_once_each_and_leaves_references() {
    let usual = Letters::named("Verdana Bold").unwrap();
    assert_eq!((usual.font.map(Font::name), usual.bold), (Some("Verdana"), true));
    assert_eq!(Letters::named("Arial Rounded MT Bold").unwrap().font.map(Font::name), Some("Arial Rounded MT Bold"));
    let lamp = Arc::new(Block::new("LAMP", DVec2::ONE, says(&[("in it", Letters::default())]), vec![]));
    let mut outer = says(&[]);
    outer.push(0, Shape::Insert(Insert::new(Arc::clone(&lamp), DVec2::ZERO)));
    let outer = Arc::new(Block::new("OUTER", DVec2::ZERO, outer, vec![]));
    let plan = Block::new("PLAN", DVec2::ZERO, says(&[("elsewhere", Letters::default())]), vec![]);
    let plan = Arc::new(plan.linked(Link { path: "plan.dwg".into(), ..Link::default() }));
    let mut d = says(&[("own", in_font("Tahoma"))]);
    for block in [&lamp, &outer, &plan, &lamp] {
        d.push(0, Shape::Insert(Insert::new(Arc::clone(block), DVec2::ZERO)));
    }
    let changed = d.with_font(usual);
    let font = |block: &Block, i: usize| block.drawing.letters_of(&block.drawing.entities[i]).font.map(Font::name);
    let blocks = changed.blocks();
    assert_eq!(blocks.iter().map(|b| b.name.as_str()).collect::<Vec<_>>(), ["LAMP", "OUTER", "PLAN"]);
    assert_eq!((font(&blocks[0], 0), blocks[0].base, font(&blocks[2], 0)), (Some("Verdana"), DVec2::ONE, None));
    assert_eq!(changed.letters_of(&changed.entities[0]), in_font("Tahoma"));
    assert_eq!(changed.with_font(in_font("Georgia")), changed, "what has a font keeps it");
}
