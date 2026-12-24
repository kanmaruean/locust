use std::sync::Arc;

use glam::DVec2;

use super::text::text_size;
use super::*;

fn at(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

fn near(a: DVec2, b: DVec2) -> bool {
    a.distance(b) < 1e-6
}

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

/// Texts of a drawing with where they stand and how high they are, blocks taken apart.
fn texts(d: &Drawing) -> Vec<(String, DVec2, f64)> {
    let of = |e: &Entity| match &e.shape {
        Shape::Text { at, height, text, .. } => Some((text.clone(), *at, *height)),
        _ => None,
    };
    d.flat().entities.iter().filter_map(of).collect()
}

fn find(d: &Drawing, word: &str) -> (String, DVec2, f64) {
    texts(d).into_iter().find(|t| t.0.contains(word)).unwrap_or_else(|| panic!("no `{word}` in {:?}", texts(d)))
}

/// Every text lies inside the rectangle, and no two of them touch.
fn check_apart(d: &Drawing, lo: DVec2, hi: DVec2) {
    let flat = d.flat();
    let boxes: Vec<(&str, DVec2, DVec2)> = flat
        .entities
        .iter()
        .filter_map(|e| {
            let Shape::Text { text, .. } = &e.shape else { return None };
            let (a, b) = e.shape.bounds_in(1.0, flat.letters_of(e))?;
            Some((text.as_str(), a, b))
        })
        .collect();
    for (i, (t, a, b)) in boxes.iter().enumerate() {
        assert!(a.cmpge(lo - 0.01).all() && b.cmple(hi + 0.01).all(), "`{t}` at {a} to {b} is outside {lo} to {hi}");
        for (u, c, d) in &boxes[i + 1..] {
            assert!(!(a.cmplt(*d - 0.01).all() && c.cmplt(*b - 0.01).all()), "`{t}` and `{u}` overlap");
        }
    }
}

fn symbol(size: f64) -> Drawing {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let layer = d.layer(Layer::new("SYMBOL", 5, Linetype::Continuous, 30));
    d.push(layer, Shape::Circle { center: at(100.0, 50.0), radius: 0.5 * size });
    d
}

fn words(rows: &[&[&str]]) -> Vec<Vec<Cell>> {
    rows.iter().map(|r| r.iter().map(|c| Cell::Text(c.to_string())).collect()).collect()
}

fn columns(list: &[(&str, f64)]) -> Vec<Column> {
    list.iter().map(|&(heading, width)| Column { heading: heading.into(), width, align: Align::Left }).collect()
}

fn block() -> SideBlock {
    let same = |s: &str| s.to_string();
    SideBlock {
        company: same("PINE & OTTER SOUND LTD.\n1 Example Lane"),
        client: same("Meadow School"),
        project: same("Assembly Hall"),
        notes: vec![same("All dimensions are in millimetres."), same("Check them on site before making anything.")],
        revisions: vec![vec![same("A"), same("2026-01-05"), same("First issue"), same("PO")], vec![same("B"), same("2026-02-01"), same("Rack moved"), same("PO")]],
        status: same("FOR APPROVAL"),
        title: same("Loudspeaker layout"),
        drawn_by: same("P. Otter"),
        date: same("2026-02-01"),
        number: same("PO-101"),
        sheet: same("<SHEET>"),
        ..SideBlock::default()
    }
}

/// The text of an attribute of the block `draw` made.
fn attribute(d: &Drawing, tag: &str) -> Option<String> {
    let of = |e: &Entity| if let Shape::Insert(i) = &e.shape { i.values.iter().find(|v| v.0 == tag).map(|v| v.1.clone()) } else { None };
    d.entities.iter().find_map(of)
}

#[test]
fn table_rows_grow_with_wrapped_text() {
    let table = Table {
        columns: columns(&[("NO.", 10.0), ("TEXT", 0.0)]),
        rows: words(&[&["1", "short"], &["2", "a text that is much too long for a column this narrow"]]),
        width: 50.0,
        ..Table::default()
    };
    let laid = table.draw().unwrap();
    assert!((laid.size.x - 50.0).abs() < 1e-9);
    let (lo, hi) = laid.drawing.bounds().unwrap();
    assert!(near(lo, at(0.0, -laid.size.y)) && near(hi, at(50.0, 0.0)), "{lo} {hi} {}", laid.size);
    let long = find(&laid.drawing, "much too").0;
    assert!(long.lines().count() > 1 && long.lines().all(|l| text::line_width(l) * 2.5 <= 40.0 - 3.0 + 1e-6), "{long}");
    check_apart(&laid.drawing, at(0.0, -laid.size.y), at(50.0, 0.0));
    // Without a width of its own the table is as wide as the words need.
    let free = Table { width: 0.0, rows: words(&[&["1", "short"]]), ..table }.draw().unwrap();
    assert!(free.size.x < 40.0, "{}", free.size.x);
}

#[test]
fn a_revision_table_grows_upwards_from_its_headings() {
    let table = Table {
        columns: columns(&[("REV.", 10.0), ("DESCRIPTION", 40.0)]),
        rows: words(&[&["A", "first"], &["B", "second"], &["", ""]]),
        upward: true,
        ..Table::default()
    };
    let up = table.draw().unwrap();
    let y = |d: &Drawing, t: &str| find(d, t).1.y;
    assert!(y(&up.drawing, "REV.") < y(&up.drawing, "first") && y(&up.drawing, "first") < y(&up.drawing, "second"));
    let down = Table { upward: false, ..table }.draw().unwrap();
    assert!(y(&down.drawing, "REV.") > y(&down.drawing, "first") && y(&down.drawing, "first") > y(&down.drawing, "second"));
    assert!((up.size - down.size).length() < 1e-9);
}

#[test]
fn drawings_in_cells_fit_and_stand_in_the_middle() {
    let table = Table {
        columns: columns(&[("", 12.0), ("", 30.0)]),
        rows: vec![vec![Cell::Drawing(Box::new(symbol(400.0))), Cell::Text("big".into())], vec![Cell::Drawing(Box::new(symbol(4.0))), Cell::Text("as it is".into())]],
        drawing_height: 6.0,
        ..Table::default()
    };
    let laid = table.draw().unwrap();
    let circles: Vec<(DVec2, f64)> = laid
        .drawing
        .entities
        .iter()
        .filter_map(|e| if let Shape::Circle { center, radius } = e.shape { Some((center, radius)) } else { None })
        .collect();
    assert_eq!(circles.len(), 2);
    assert!((circles[0].1 - 3.0).abs() < 1e-9 && (circles[1].1 - 2.0).abs() < 1e-9, "{circles:?}");
    assert!(circles.iter().all(|c| (c.0.x - 6.0).abs() < 1e-9));
    assert!((circles[0].0.y - circles[1].0.y - 0.5 * laid.size.y).abs() < 1e-9, "rows with drawings are equally high");
}

#[test]
fn tables_say_what_does_not_fit() {
    let table = |columns: Vec<Column>, rows: &[&[&str]]| Table { columns, rows: words(rows), ..Table::default() }.draw().unwrap_err().to_string();
    assert!(table(Vec::new(), &[]).contains("no rows and no headings"));
    assert!(table(columns(&[("A", 20.0)]), &[&["1", "2"]]).contains("row 1 of the table has 2 cells, but the table has 1 column"));
    let e = table(columns(&[("A", 8.0)]), &[&["Unbreakableword"]]);
    assert!(e.contains("Unbreakableword") && e.contains("row 1"), "{e}");
    let odd = Table { letters: Letters { width: 0.853, ..Letters::default() }, columns: columns(&[("A", 9.0)]), ..Table::default() };
    assert!(odd.draw().unwrap_err().to_string().contains("whole hundredths"));
}

#[test]
fn legends_list_symbols_and_the_look_of_layers() {
    let duct = Layer::new("DUCT", 30, Linetype::Continuous, 35);
    let cable = Layer::new("CABLE", 5, Linetype::Dashed, 35);
    let item = |symbol, text: &str, n: &str| LegendItem { symbol: Some(symbol), description: text.into(), quantity: n.into() };
    let items = vec![item(symbol(5.0), "Loudspeaker", "4"), item(layer_sample(&cable, 9.0, 0.0), "Cable", ""), item(layer_sample(&duct, 9.0, 1.5), "Duct", "")];
    let style = LegendStyle { title: "LEGEND".into(), width: 60.0, symbol: at(12.0, 6.0), text_height: 2.0, rules: true, letters: Letters::default(), heading: None, title_height: None, heading_height: None, exact: false };
    let laid = legend(items, &style).unwrap();
    assert!((laid.size.x - 60.0).abs() < 1e-9);
    check_apart(&laid.drawing, at(0.0, -laid.size.y), at(60.0, 0.0));
    for word in ["LEGEND", "SYMBOL", "DESCRIPTION", "Loudspeaker", "Cable", "Duct"] {
        find(&laid.drawing, word);
    }
    // The samples are on the layers they show; the duct is a bar of its true width.
    let on = |name: &str| {
        let layer = laid.drawing.layers.iter().position(|l| l.name == name).unwrap();
        laid.drawing.entities.iter().find(|e| e.layer == layer).unwrap()
    };
    assert_eq!(laid.drawing.layers[on("CABLE").layer].linetype, Linetype::Dashed);
    let (lo, hi) = on("DUCT").shape.bounds(1.0).unwrap();
    assert!(near(hi - lo, at(9.0, 1.5)), "{}", hi - lo);
    assert!(lo.x > 0.0 && hi.x < 12.0);
}

#[test]
fn the_template_reports_the_room_it_leaves() {
    let t = SideBlock { margin: 5.0, left_margin: 20.0, sheet: "3".into(), ..block() }.draw().unwrap();
    assert!(near(t.area.0, at(20.0, 5.0)) && near(t.area.1, at(420.0 - 20.0 - 5.0 - 60.0, 287.0)), "{:?}", t.area);
    assert_eq!(t.key_plan, None);
    let (lo, hi) = t.drawing.page.unwrap();
    assert!(near(lo, DVec2::ZERO) && near(hi, at(420.0, 297.0)));
    // Everything it says is in the column, and nothing overlaps.
    check_apart(&t.drawing, at(355.0, 5.0), at(415.0, 292.0));

    // A key plan in the column, and one in a corner of the drawing area with its name under it.
    let column = SideBlock { key_plan_height: 40.0, ..block() }.draw().unwrap();
    let (corner, size) = column.key_plan.unwrap();
    assert!(size.x <= 60.0 && size.x > 50.0 && corner.x >= 350.0, "{corner} {size}");
    let corner_at = KeyPlanAt::Corner { top: true, right: true };
    let t = SideBlock { key_plan_at: corner_at, key_plan_height: 56.0, ..block() }.draw().unwrap();
    let (corner, size) = t.key_plan.unwrap();
    assert!(near(size, at(75.0, 56.0)));
    let (area, room) = t.area;
    assert!((corner + size).cmplt(area + room).all() && corner.cmpgt(area + 0.5 * room).all(), "{corner}");
    let (_, name, _) = find(&t.drawing, "KEY PLAN");
    assert!(name.y < corner.y && (name.x - corner.x - 37.5).abs() < 1e-6);
}

#[test]
fn boxes_are_attributes_of_a_block() {
    let mut b = block();
    b.title = "Loudspeaker layout for the hall, the stage and the foyer".into();
    b.rows = vec![
        vec![Labelled { label: "CONSULTANT".into(), value: "J. Doe".into(), beside: false }, Labelled { label: "DATE".into(), value: "one".into(), beside: false }],
        vec![Labelled { label: "DATE".into(), value: "two".into(), beside: true }],
    ];
    b.sections = vec![Section::Title, Section::Row(0), Section::Space, Section::Row(1), Section::Number];
    let t = b.draw().unwrap();
    let get = |tag: &str| attribute(&t.drawing, tag);
    assert_eq!(get("CONSULTANT").as_deref(), Some("J. Doe"));
    // Two boxes with one label can both be edited.
    let dates: Vec<String> = ["DATE", "DATE_B"].iter().filter_map(|t| get(t)).collect();
    assert_eq!(dates, ["one", "two"]);
    let title: Vec<String> = ["TITLE", "TITLE_2", "TITLE_3"].iter().filter_map(|t| get(t)).filter(|t| !t.is_empty()).collect();
    assert!(title.len() > 1, "a long title is several lines, an attribute each");
    assert_eq!(title.join(" "), b.title);
    // In the order asked for, from the top; the space pushes the rest down.
    let y = |word: &str| find(&t.drawing, word).1.y;
    assert!(y("DRAWING TITLE") > y("CONSULTANT") && y("CONSULTANT") > y("two") && y("two") > y("PO-101"));
    assert!(y("one") - y("two") > 100.0);
    let text = dxf(&t.drawing);
    for word in ["ATTDEF", "ATTRIB", "TITLE-BLOCK-A3"] {
        assert!(text.lines().any(|l| l == word), "{word}");
    }
}

#[test]
fn a_template_says_what_does_not_fit() {
    let fails = |b: SideBlock| b.draw().unwrap_err().to_string();
    let e = fails(SideBlock { notes: vec!["A note that goes on and on. ".repeat(12); 12], ..block() });
    assert!(e.contains("mm") && e.contains("notes"), "{e}");
    let e = fails(SideBlock { number: "PO-101-".repeat(20), ..block() });
    assert!(e.contains("number") && e.contains("PO-101-"), "{e}");
    let e = fails(SideBlock { width: 400.0, ..block() });
    assert!(e.contains("40 to 240 mm wide"), "{e}");
}

#[test]
fn a_sheet_gets_one_border_and_its_scale() {
    let template = block().draw().unwrap().drawing;
    let paper = Paper::from_name("A3").unwrap();
    let view = |scale: f64| Viewport { at: at(20.0, 20.0), size: at(100.0, 100.0), look_at: DVec2::ZERO, scale, turn: 0.0, frozen: vec![], border: false, edge: None };
    let borders = |l: &Layout| {
        let wide = |e: &&Entity| e.shape.bounds(1.0).is_some_and(|(lo, hi)| (hi - lo).x > 390.0 && !matches!(e.shape, Shape::Image(_)));
        l.sheet.flat().entities.iter().filter(wide).count()
    };
    // As the title block and as the sheet's drawing: the same sheet.
    let as_block = Layout::new("AV-1", paper.clone(), Some(&template), &[], vec![view(50.0)]).unwrap();
    let as_sheet = Layout::new("AV-1", paper.clone(), None, &[&template], vec![view(50.0)]).unwrap();
    assert_eq!(borders(&as_block), 1);
    assert_eq!(as_block.sheet, as_sheet.sheet);
    assert_eq!(attribute(&as_block.sheet, "SCALE").as_deref(), Some("1:50"));
    assert_eq!(attribute(&as_block.sheet, "SHEET").as_deref(), Some("AV-1"));
    let two = Layout::new("AV-1", paper.clone(), Some(&template), &[], vec![view(50.0), view(200.0)]).unwrap();
    assert_eq!(attribute(&two.sheet, "SCALE").as_deref(), Some("AS SHOWN"));

    let twice = Layout::new("AV-1", paper.clone(), Some(&template), &[&template], vec![view(50.0)]).unwrap_err();
    assert!(twice.to_string().contains("two borders"), "{twice}");
    let page = Page { paper, title_block: Some(template), notes: Vec::new() };
    let e = sheet(&[&symbol(5.0)], Arrange::Row, 0.0, &[], 1.0, Some(&page)).unwrap_err().to_string();
    assert!(e.contains("drawing_layout"), "{e}");
}

#[test]
fn a_double_frame_is_two_lines() {
    let count = |double_frame| {
        let d = SideBlock { double_frame, ..block() }.draw().unwrap().drawing.flat().into_owned();
        let outline = |e: &&Entity| e.shape.bounds(1.0).is_some_and(|(lo, hi)| (hi - lo).x > 390.0);
        d.entities.iter().filter(outline).count()
    };
    assert_eq!((count(false), count(true)), (1, 2));
}

fn says(text: &str, letters: Letters) -> Drawing {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let layer = d.layer(Layer { letters, ..Layer::new("WORDS", 7, Linetype::Continuous, 25) });
    d.push(layer, Shape::Text { at: DVec2::ZERO, height: 5.0, text: text.into(), angle: 0.0, align: Align::Left, valign: VAlign::Base });
    d
}

#[test]
fn thai_and_bold_letters_get_a_font_that_has_them() {
    let plain = Letters::default();
    let bold = Letters { bold: true, ..plain };
    let fonts = |d: &Drawing| -> Vec<String> {
        let text = dxf(d);
        text.lines().map(str::trim).filter(|l| l.ends_with(".ttf")).map(String::from).collect()
    };
    // Files without Thai or bold letters stay as they always were.
    assert_eq!(fonts(&says("Plan", plain)), ["arial.ttf"]);
    assert_eq!(fonts(&says("แปลน", plain)), ["micross.ttf"]);
    assert_eq!(fonts(&says("Plan", bold)), ["arial.ttf", "arialbd.ttf"]);
    assert_eq!(fonts(&says("แปลน", bold)), ["micross.ttf", "tahomabd.ttf"]);
    // Thai that is only on the last sheet counts too.
    let mut d = says("Plan", plain);
    let view = Viewport { at: at(20.0, 20.0), size: at(50.0, 50.0), look_at: DVec2::ZERO, scale: 1.0, turn: 0.0, frozen: vec![], border: false, edge: None };
    for (name, words) in [("S1", "Plan"), ("S2", "แปลน")] {
        let sheet = Layout::new(name, Paper::from_name("A4").unwrap(), None, &[&says(words, plain)], vec![view.clone()]).unwrap();
        d.add_layout(sheet).unwrap();
        assert_eq!(fonts(&d), [if name == "S1" { "arial.ttf" } else { "micross.ttf" }]);
    }
}

#[test]
fn narrow_and_bold_letters_are_drawn_and_measured_so() {
    let narrow = Letters { width: 0.8, ..Letters::default() };
    let width = |l: Letters| {
        let (lo, hi) = says("Width of words", l).bounds().unwrap();
        (hi - lo).x
    };
    let usual = width(Letters::default());
    assert!((width(narrow) / usual - 0.8).abs() < 1e-9);
    assert!(width(Letters { font: None, bold: true, width: 1.0 }) > 1.05 * usual);
    let text = svg(&says("Width", narrow));
    assert!(text.contains("matrix(0.8 0 0 1"), "{text}");
    assert!(svg(&says("Width", Letters { font: None, bold: true, width: 1.0 })).contains(r#"font-weight="bold""#));
    // The text itself carries the width, so it doesn't hang on the style.
    let file = dxf(&says("Width", narrow));
    let entity = file.split("ENTITIES").nth(1).unwrap();
    let lines: Vec<&str> = entity.lines().map(str::trim).collect();
    assert!(lines.windows(2).any(|w| w == ["41", "0.8"]) && lines.windows(2).any(|w| w == ["7", "NARROW-80"]), "{entity}");
}

#[test]
fn narrow_letters_at_a_viewports_edge_are_cut_where_they_stand() {
    let mut d = says("IIIIIIIIIIIIIIIIIIII", Letters { width: 0.5, ..Letters::default() });
    let (_, hi) = d.bounds().unwrap();
    // One window ends just past the narrow text, the other just past its tenth letter.
    for (width, want) in [(2.0 * hi.x + 1.0, 20), (hi.x + 0.1, 10)] {
        let view = Viewport { at: at(20.0, 20.0), size: at(width, 50.0), look_at: DVec2::ZERO, scale: 1.0, turn: 0.0, frozen: vec![], border: false, edge: None };
        d.layouts.clear();
        d.add_layout(Layout::new("S", Paper::from_name("A4").unwrap(), None, &[], vec![view]).unwrap()).unwrap();
        let shown = d.sheet_view(0).unwrap();
        let letters: usize = texts(&shown).iter().map(|t| t.0.matches('I').count()).sum();
        assert_eq!(letters, want);
    }
}

#[test]
fn breaks_marked_in_thai_are_used() {
    let table = |text: &str| Table { columns: columns(&[("", 30.0)]), rows: words(&[&[text]]), ..Table::default() }.draw().unwrap();
    let laid = table("ตรวจสอบ\u{200b}ขนาด\u{200b}ที่หน้างาน\u{200b}ก่อนติดตั้ง");
    let set = &texts(&laid.drawing)[0].0;
    let lines: Vec<&str> = set.lines().collect();
    assert!(lines.len() > 1);
    let pieces = ["ตรวจสอบ", "ขนาด", "ที่หน้างาน", "ก่อนติดตั้ง"];
    assert!(lines.iter().all(|l| pieces.iter().any(|p| l.starts_with(p)) && pieces.iter().any(|p| l.ends_with(p))), "{lines:?}");
    assert!(!set.contains('\u{200b}'), "the marks aren't written");
    assert!(text_size(set).x * 2.5 <= 27.0 + 1e-6);
}

#[test]
fn a_logo_can_be_a_picture_or_a_drawing() {
    let picture = {
        let mut file = Vec::new();
        let mut e = ::png::Encoder::new(&mut file, 4, 2);
        e.set_color(::png::ColorType::Grayscale);
        e.write_header().unwrap().write_image_data(&[9; 8]).unwrap();
        let image = Arc::new(Image::read("logo.png", file).unwrap());
        let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let layer = d.layer(Layer::new("LOGO", 7, Linetype::Continuous, 0));
        d.push(layer, Shape::Image(Picture { image, at: DVec2::ZERO, across: at(40.0, 0.0), up: at(0.0, 20.0), fade: 0, window: None, look: None }));
        d
    };
    let t = SideBlock { logos: vec![picture.clone(), symbol(20.0)], watermark: Some(picture), ..block() }.draw().unwrap().drawing;
    let flat = t.flat();
    let shapes: Vec<(DVec2, DVec2)> = flat.entities.iter().filter(|e| matches!(e.shape, Shape::Image(_) | Shape::Circle { .. })).map(|e| e.shape.bounds(1.0).unwrap()).collect();
    assert_eq!(shapes.len(), 3);
    assert_eq!(t.pictures().unwrap().len(), 1, "one file for the logo and the watermark");
    // Two logos in the column side by side, the watermark in the middle of the drawing area.
    let logos: Vec<_> = shapes.iter().filter(|b| b.0.x > 350.0).collect();
    assert_eq!(logos.len(), 2);
    assert!(logos[0].1.x < logos[1].0.x || logos[1].1.x < logos[0].0.x);
    let mark = shapes.iter().find(|b| b.1.x < 350.0).unwrap();
    assert!(near(0.5 * (mark.0 + mark.1), at(180.0, 148.5)), "{mark:?}");
}
