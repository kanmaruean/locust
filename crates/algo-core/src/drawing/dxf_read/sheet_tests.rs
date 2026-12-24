//! Paper sheets of a made-up office's file.

use std::sync::Arc;

use glam::DVec2;

use super::tests::{file, pairs};
use super::{DxfSheet, SheetOptions, read_dxf_sheet};
use crate::drawing::{Drawing, Form, Image, Ink, Insert, Layout, Shape, StyledText, Viewport, write_dxf};

const V: fn(f64, f64) -> DVec2 = DVec2::new;

/// Two sheets: `HR-01` with a title block, a logo, notes and views, and the empty `HR-02`. The first
/// has its paper's corner at -5, -7.
fn office() -> String {
    let layer = |handle: &str, name: &str, more: &str| format!("0 LAYER\n5 {handle}\n2 {name}\n70 0\n62 3\n6 Continuous\n{more}");
    let tables = [
        "0 TABLE\n2 STYLE\n0 STYLE\n2 HERON\n70 0\n40 0\n41 0.8\n50 0\n71 0\n3 arialn.ttf\n4\n0 ENDTAB\n0 TABLE\n2 LAYER\n".to_string(),
        layer("L1", "FRAME", "370 35\n"),
        layer("L2", "VIEWS", "290 0\n"),
        layer("L3", "CEILING", ""),
        layer("L4", "GLASS", "1001 AcCmTransparency\n1071 33554559\n"),
        "0 ENDTAB\n0 TABLE\n2 BLOCK_RECORD\n".to_string(),
        "0 BLOCK_RECORD\n5 A1\n2 *Model_Space\n0 BLOCK_RECORD\n5 A2\n2 *Paper_Space\n0 BLOCK_RECORD\n5 A3\n2 *Paper_Space0\n0 BLOCK_RECORD\n5 A4\n2 TITLE\n0 ENDTAB".to_string(),
    ];
    let attribute = |kind: &str, tag: &str, x: f64, says: &str| {
        format!("0 {kind}\n8 FRAME\n10 {x}\n20 12\n40 3\n1 {says}\n41 0.8\n7 HERON\n2 {tag}\n70 0\n")
    };
    let line = |a: [f64; 2], b: [f64; 2], more: &str| format!("0 LINE\n67 1\n8 FRAME\n{more}10 {}\n20 {}\n11 {}\n21 {}\n", a[0], a[1], b[0], b[1]);
    let title = [
        "0 BLOCK\n2 TITLE\n70 2\n10 0\n20 0\n0 LINE\n8 FRAME\n10 200\n20 0\n11 200\n21 180\n".to_string(),
        "0 MTEXT\n8 FRAME\n10 240\n20 150\n40 4\n41 60\n71 5\n7 HERON\n1 {\\fArial|b1|i0|c0|p34;HERON & REED}\\PSOUND AND LIGHT\n".to_string(),
        "0 IMAGE\n8 FRAME\n10 210\n20 160\n30 0\n11 0.5\n21 0\n31 0\n12 0\n22 0.5\n32 0\n13 40\n23 20\n340 D1\n70 7\n280 0\n281 50\n282 50\n283 0\n".to_string(),
        attribute("ATTDEF", "NUMBER", 210.0, "XX-00"),
        attribute("ATTDEF", "TITLE", 240.0, "TITLE"),
        "0 ENDBLK\n".to_string(),
        "0 BLOCK\n2 *Paper_Space0\n10 0\n20 0\n0 ENDBLK".to_string(),
    ];
    let view = |id: i64, status: i64, middle: [f64; 2], size: [f64; 2], tall: f64, more: &str| {
        format!(
            "0 VIEWPORT\n5 F{id}\n67 1\n8 VIEWS\n10 {}\n20 {}\n40 {}\n41 {}\n68 {id}\n69 {id}\n12 1000\n22 500\n16 0\n26 0\n36 1\n17 200\n27 0\n45 {tall}\n90 {status}\n{more}",
            middle[0], middle[1], size[0], size[1]
        )
    };
    let paper = [
        view(1, 0, [143.5, 98.0], [297.0, 210.0], 210.0, ""),
        view(2, 0, [95.0, 93.0], [180.0, 120.0], 6000.0, "331 L3\n"),
        view(3, 0, [235.0, 60.0], [60.0, 40.0], 4000.0, "51 90\n").replace("8 VIEWS", "8 FRAME"),
        view(4, 0x20000, [235.0, 60.0], [60.0, 40.0], 4000.0, ""),
        format!("0 INSERT\n67 1\n66 1\n8 0\n2 TITLE\n10 0\n20 0\n{}{}0 SEQEND\n8 0\n", attribute("ATTRIB", "NUMBER", 210.0, "HR-01"), attribute("ATTRIB", "TITLE", 240.0, "HALL PLAN")),
        line([0.0, 0.0], [280.0, 0.0], ""),
        line([0.0, 5.0], [280.0, 5.0], "440 33554559\n"),
        line([10.0, 170.0], [20.0, 170.0], "").replace("8 FRAME", "8 GLASS"),
        line([400.0, 0.0], [500.0, 0.0], ""),
        "0 TEXT\n67 1\n8 FRAME\n62 1\n10 10\n20 20\n40 2.5\n1 HR-01\n41 0.8\n7 HERON\n".to_string(),
    ];
    let setup = |name: &str, order: u8, space: &str| {
        format!(
            "0 LAYOUT\n5 B{order}\n100 AcDbPlotSettings\n2 Office Plotter\n4 A4\n7 heron.ctb\n40 5\n41 7\n42 5\n43 7\n44 297\n45 210\n46 0\n47 0\n\
             70 160\n72 1\n73 0\n74 5\n75 16\n142 1\n143 1\n100 AcDbLayout\n1 {name}\n70 1\n71 {order}\n330 {space}\n"
        )
    };
    let objects = [
        setup("HR-02", 2, "A3"),
        setup("HR-01", 1, "A2"),
        "0 IMAGEDEF\n5 D1\n1 .\\pictures\\heron.png\n10 40\n20 20\n".to_string(),
    ];
    let header = "9 $ACADVER\n1 AC1032\n9 $INSUNITS\n70 4\n9 $LTSCALE\n40 300\n9 $PSLTSCALE\n70 0";
    let text = file(header, &tables.concat(), &title.concat(), &paper.concat());
    text.replace("0\nEOF\n", &pairs(&format!("0 SECTION\n2 OBJECTS\n{}0 ENDSEC\n0 EOF", objects.concat())))
}

fn sheet(options: &SheetOptions) -> DxfSheet {
    read_dxf_sheet(office().as_bytes(), options).unwrap()
}

fn title(d: &Drawing) -> &Insert {
    d.entities.iter().find_map(|e| if let Shape::Insert(i) = &e.shape { Some(i) } else { None }).expect("the title block")
}

fn styled(d: &Drawing) -> Vec<&StyledText> {
    d.entities.iter().filter_map(|e| if let Shape::Styled(t) = &e.shape { Some(&**t) } else { None }).collect()
}

fn said(d: &Drawing) -> Vec<String> {
    d.said().into_iter().map(|s| s.tag.map_or(String::new(), |t| format!("#{t}=")) + &s.words).collect()
}

fn near(a: DVec2, b: DVec2) -> bool {
    a.distance(b) < 1e-9
}

#[test]
fn a_sheet_lies_on_its_paper_as_it_plots() {
    let s = sheet(&SheetOptions::default());
    assert_eq!((s.name.as_str(), s.names.join(" "), s.paper.name.as_str()), ("HR-01", "HR-01 HR-02".into(), "A4"));
    let plotting = s.drawing.plotting.as_ref().unwrap();
    assert_eq!((plotting.styles.as_str(), plotting.dashes, plotting.dashes_on_paper), ("heron.ctb", 300.0, false));
    assert!(near(title(&s.drawing).at, V(5.0, 7.0)), "moved by the margins the plotter leaves");
    let note = styled(&s.drawing)[0];
    assert!(near(note.at, V(15.0, 27.0)) && note.style.name == "HERON" && note.style.font == "arialn.ttf");
    assert_eq!(said(&s.drawing), ["#NUMBER=HR-01", "#TITLE=HALL PLAN", "HERON & REED\nSOUND AND LIGHT", "HR-01"]);

    let got = |what: &str| s.notes.iter().any(|n| n == what) || panic!("{what} in {:?}", s.notes);
    assert!(got("1 of the things on the sheet lie wholly outside the paper and are left out"));
    assert!(got("1 viewports that are turned off are left out"));
    assert!(got("2 lines, texts and fills that show what is behind them are solid here"), "one by its layer");

    let [plan, side] = &s.viewports[..] else { panic!("{:?}", s.viewports) };
    assert!(near(plan.at, V(10.0, 40.0)) && plan.size == V(180.0, 120.0) && plan.scale == 50.0 && plan.turn == 0.0);
    assert!(near(plan.look_at, V(1200.0, 500.0)), "its middle counts from its target");
    assert_eq!((plan.frozen.join(" "), plan.edge.as_deref(), plan.border), ("CEILING?".into(), Some("VIEWS"), false));
    assert!(side.scale == 100.0 && (side.turn.to_degrees() - 90.0).abs() < 1e-9 && near(side.look_at, V(700.0, -1000.0)), "{side:?}");
}

/// Into a sheet, written as DXF and read again: the same things in the same places.
#[test]
fn a_sheet_goes_from_file_to_file_unchanged() {
    let once = sheet(&SheetOptions::default());
    let again = |s: &DxfSheet| {
        let mut d = Drawing::default();
        let layout = Layout::new(&s.name, s.paper.clone(), None, &[&s.drawing], s.viewports.clone()).unwrap();
        d.add_layout(layout).unwrap();
        let mut out = Vec::new();
        write_dxf(&d, &mut out).unwrap();
        (read_dxf_sheet(&out, &SheetOptions::default()).unwrap(), String::from_utf8(out).unwrap())
    };
    let (twice, text) = again(&once);
    assert_eq!((twice.name.as_str(), twice.paper.name.as_str()), ("HR-01", "A4"));
    assert_eq!(said(&twice.drawing), said(&once.drawing));
    let (a, b) = (styled(&once.drawing)[0], styled(&twice.drawing)[0]);
    assert!(near(a.at, b.at) && a.raw == b.raw && a.style == b.style && a.form == b.form, "{a:?} {b:?}");
    let (a, b) = (title(&once.drawing), title(&twice.drawing));
    assert!(near(a.at, b.at));
    let inside = |i: &Insert| styled(&i.block.drawing).into_iter().cloned().collect::<Vec<_>>();
    assert_eq!(inside(a), inside(b));
    let views = |s: &DxfSheet| s.viewports.iter().map(|v| (v.at, v.size, v.look_at, v.scale, v.border, v.edge.clone())).collect::<Vec<_>>();
    for (a, b) in views(&once).iter().zip(&views(&twice)) {
        assert!(near(a.0, b.0) && near(a.1, b.1) && a.2.distance(b.2) < 1e-6 && a.3 == b.3 && (a.4, &a.5) == (b.4, &b.5), "{a:?} {b:?}");
    }
    assert_eq!(twice.viewports.len(), 2);
    assert!(text.contains("heron.ctb") && text.contains("pictures\\heron.png"));
}

#[test]
fn a_view_has_its_edge_on_the_layer_the_file_says() {
    let s = sheet(&SheetOptions::default());
    let edges: Vec<(Option<&str>, bool)> = s.viewports.iter().map(|v| (v.edge.as_deref(), v.border)).collect();
    // The layer of the first isn't plotted.
    assert_eq!(edges, [(Some("VIEWS"), false), (Some("FRAME"), true)]);
    let shown = |border: bool| {
        let viewports = vec![Viewport { border, ..s.viewports[0].clone() }];
        let mut d = Drawing::default();
        d.add_layout(Layout::new("HR-01", s.paper.clone(), None, &[&s.drawing], viewports).unwrap()).unwrap();
        let view = d.sheet_view(0).unwrap();
        let layer = view.layers.iter().position(|l| l.name == "VIEWS");
        view.entities.iter().filter(|e| Some(e.layer) == layer).count()
    };
    assert_eq!((shown(false), shown(true)), (0, 1));
}

#[test]
fn views_end_where_the_paper_does() {
    // The first view goes 20 mm to the left, 10 of them off the paper; the second one leaves it.
    let moved = |text: String, from: &str, to: &str| {
        assert_eq!(text.matches(from).count(), 1, "{from:?}");
        text.replace(from, to)
    };
    let text = moved(office(), "10\n95\n20\n93\n40\n180\n", "10\n75\n20\n93\n40\n180\n");
    let text = moved(text, "51\n90\n", "51\n30\n");
    let read = |text: &str| read_dxf_sheet(text.as_bytes(), &SheetOptions::default()).unwrap();
    let s = read(&text);
    let view = &s.viewports[0];
    assert!(near(view.at, V(0.0, 40.0)) && near(view.size, V(170.0, 120.0)) && view.scale == 50.0, "{view:?}");
    // Its left end is cut off, so its middle is 5 mm further right, 250 mm in the model.
    assert!(near(view.look_at, V(1450.0, 500.0)), "{view:?}");
    assert!(s.notes.iter().any(|n| n == "1 viewports that reach off the paper end at its edge here"), "{:?}", s.notes);
    // Turned, the middle moves along the turned view.
    let turned = &read(&text.replace("10\n235\n20\n60\n40\n60\n", "10\n280\n20\n60\n40\n60\n")).viewports[1];
    let whole = &s.viewports[1];
    let same = |v: &Viewport, p: DVec2| v.transform().inverse().transform_point2(p);
    assert!(turned.size.x < 60.0 && near(same(turned, turned.at) - same(whole, turned.at), same(whole, V(0.0, 0.0)) - same(whole, V(45.0, 0.0))));
    let gone = read(&text.replace("10\n235\n20\n60\n40\n60\n", "10\n935\n20\n60\n40\n60\n"));
    assert_eq!(gone.viewports.len(), 1);
    assert!(gone.notes.iter().any(|n| n == "1 viewports that lie outside the paper are left out"), "{:?}", gone.notes);
}

/// The title block with a row of a revision table: its lines, a number, a name in a block of its own
/// and a date, which also stands further down. The other sheet has the same title block.
fn office_with_revision() -> String {
    let text = |x: f64, y: f64, says: &str| format!("0 MTEXT\n8 FRAME\n10 {x}\n20 {y}\n40 2\n41 30\n71 7\n7 HERON\n1 {says}\n");
    let line = |a: [f64; 2], b: [f64; 2]| format!("0 LINE\n8 FRAME\n10 {}\n20 {}\n11 {}\n21 {}\n", a[0], a[1], b[0], b[1]);
    let row = [
        line([205.0, 100.0], [285.0, 100.0]),
        line([205.0, 106.0], [285.0, 106.0]),
        line([218.0, 100.0], [218.0, 106.0]),
        text(207.0, 102.0, "A"),
        text(260.0, 102.0, "2026-03-02"),
        text(240.0, 60.0, "2026-03-02"),
        "0 INSERT\n8 0\n2 WHO\n10 220\n20 102\n".into(),
    ];
    let who = format!("0 BLOCK\n2 WHO\n70 0\n10 0\n20 0\n{}0 ENDBLK\n", text(0.0, 0.0, "J. REED"));
    let title = "0 INSERT\n8 0\n2 TITLE\n10 0\n20 0\n";
    let at = "0\nENDBLK\n0\nBLOCK\n2\n*Paper_Space0\n10\n0\n20\n0\n";
    let whole = office();
    assert_eq!(whole.matches(at).count(), 1);
    whole.replace(at, &pairs(&format!("{}0 ENDBLK\n{who}0 BLOCK\n2 *Paper_Space0\n10 0\n20 0\n{title}", row.concat())))
}

#[test]
fn a_row_of_a_title_block_can_be_emptied() {
    let text = office_with_revision();
    let read = |sheet: &str, clear: &[[DVec2; 2]]| {
        read_dxf_sheet(text.as_bytes(), &SheetOptions { sheet: sheet.into(), clear: clear.to_vec(), ..Default::default() }).unwrap()
    };
    let lines = |s: &DxfSheet| title(&s.drawing).block.drawing.entities.iter().filter(|e| matches!(e.shape, Shape::Line(..))).count();
    let count = |s: &DxfSheet, what: &str| said(&s.drawing).iter().filter(|t| *t == what).count();
    let whole = read("HR-01", &[]);
    assert_eq!((count(&whole, "A"), count(&whole, "J. REED"), count(&whole, "2026-03-02")), (1, 1, 2));
    // The row, whose block lies 5 mm to the right and 7 up.
    let row = [V(210.0, 107.0), V(290.0, 113.0)];
    let cleared = read("HR-01", &[row]);
    assert_eq!((count(&cleared, "A"), count(&cleared, "J. REED"), count(&cleared, "2026-03-02")), (0, 0, 1));
    assert_eq!((lines(&cleared), lines(&whole)), (4, 4), "the table keeps its lines");
    assert_eq!(said(&cleared.drawing).len() + 3, said(&whole.drawing).len());
    let note = |s: &DxfSheet| s.notes.iter().find(|n| n.contains("`clear`")).cloned().unwrap_or_default();
    assert_eq!(note(&cleared), "3 texts inside its blocks, whose lines stay, lie wholly in the parts of the paper to `clear` and are left out");
    // Attributes too, with something on the sheet itself; what is only partly inside stays.
    let more = read("HR-01", &[[V(213.0, 17.0), V(240.0, 24.0)], [V(10.0, 20.0), V(60.0, 40.0)], [V(210.0, 107.0), V(215.0, 109.5)]]);
    assert!(!said(&more.drawing).iter().any(|t| t == "#NUMBER=HR-01" || t == "HR-01"), "{:?}", said(&more.drawing));
    assert!(said(&more.drawing).contains(&"#TITLE=HALL PLAN".to_string()) && count(&more, "A") == 1);
    assert!(note(&more).starts_with("1 of the things on the sheet and 1 texts inside its blocks"), "{}", note(&more));

    // Both sheets in one file: only the first one's title block is another.
    let mut d = Drawing::default();
    for s in [&cleared, &read("HR-02", &[])] {
        d.add_layout(Layout::new(&s.name, s.paper.clone(), None, &[&s.drawing], vec![]).unwrap()).unwrap();
    }
    let mut out = Vec::new();
    write_dxf(&d, &mut out).unwrap();
    let again = |sheet: &str| read_dxf_sheet(&out, &SheetOptions { sheet: sheet.into(), ..Default::default() }).unwrap();
    let (first, second) = (again("HR-01"), again("HR-02"));
    assert_eq!((count(&first, "2026-03-02"), count(&first, "J. REED"), lines(&first)), (1, 0, 4));
    assert_eq!((count(&second, "2026-03-02"), count(&second, "J. REED"), lines(&second)), (2, 1, 4));
}

#[test]
fn parts_of_a_sheet_can_stay_away() {
    let with = |options: SheetOptions| sheet(&options);
    let bare = with(SheetOptions { skip_blocks: vec!["TIT*".into()], ..Default::default() });
    assert!(!bare.drawing.entities.iter().any(|e| matches!(e.shape, Shape::Insert(_))));
    assert!(bare.notes.iter().any(|n| n == "1 of the things on the sheet are blocks to skip and are left out"));
    let bare = with(SheetOptions { skip_layers: vec!["frame".into()], ..Default::default() });
    assert!(styled(&bare.drawing).is_empty());
    // The box holds the note and only a part of the lines.
    let bare = with(SheetOptions { clear: vec![[V(60.0, 40.0), V(10.0, 20.0)]], ..Default::default() });
    assert!(styled(&bare.drawing).is_empty() && bare.drawing.entities.len() + 1 == sheet(&SheetOptions::default()).drawing.entities.len());

    let error = |name: &str, text: &str| {
        read_dxf_sheet(text.as_bytes(), &SheetOptions { sheet: name.into(), ..Default::default() }).unwrap_err().to_string()
    };
    assert!(error("HR-9", &office()).contains("no sheet called 'HR-9'; its sheets are HR-01, HR-02"));
    assert!(error("", &file("9 $ACADVER\n1 AC1032", "", "", "")).contains("no paper sheets"));
    let empty = with(SheetOptions { sheet: " hr-02 ".into(), ..Default::default() });
    assert_eq!((empty.name.as_str(), empty.viewports.len()), ("HR-02", 0));
}

#[test]
fn pictures_of_a_sheet_are_found_by_their_names() {
    let picture = |s: &DxfSheet| {
        let inside = &title(&s.drawing).block.drawing;
        inside.entities.iter().find_map(|e| if let Shape::Image(p) = &e.shape { Some(p.clone()) } else { None }).unwrap()
    };
    let without = picture(&sheet(&SheetOptions::default()));
    assert!(without.image.is_missing() && without.image.path == r".\pictures\heron.png");
    assert_eq!((without.across, without.up), (V(20.0, 0.0), V(0.0, 10.0)));
    let mut data = Vec::new();
    let mut encoder = ::png::Encoder::new(&mut data, 4, 2);
    encoder.set_color(::png::ColorType::Grayscale);
    encoder.write_header().unwrap().write_image_data(&[90; 8]).unwrap();
    let given = Arc::new(Image::read("Heron.PNG", data).unwrap());
    let with = picture(&sheet(&SheetOptions { pictures: vec![given], ..Default::default() }));
    assert!(!with.image.is_missing() && with.image.path == r".\pictures\heron.png");
    assert_eq!((with.at, with.across, with.up), (without.at, without.across, without.up), "its size is the file's");
}

#[test]
fn texts_get_other_words_and_keep_their_look() {
    let s = sheet(&SheetOptions::default());
    let changes = [r"HR-01=HR-07", "#title=STAGE\\PSECTION", "HERON & REED SOUND AND LIGHT=REED\\PLIGHT", "NOWHERE=X"].map(String::from);
    let (new, unfit) = s.drawing.reworded(&changes);
    assert_eq!(unfit, ["NOWHERE=X"]);
    assert_eq!(said(&s.drawing)[3], "HR-01", "the sheet itself stays");
    // An attribute of one line has no second one.
    assert_eq!(said(&new), ["#NUMBER=HR-07", "#TITLE=STAGE SECTION", "REED\nLIGHT", "HR-07"]);
    let raw = &styled(&title(&new).block.drawing)[0].raw;
    assert!(raw.contains(r"\fArial|b1|") && raw.contains("REED"), "still bold: {raw}");
    let (a, b) = (styled(&s.drawing)[0], styled(&new)[0]);
    assert!(a.at == b.at && a.style == b.style && a.height == b.height && matches!(b.form, Form::Line { .. }));
    assert_eq!(new.entities.iter().map(|e| e.ink).collect::<Vec<_>>(), s.drawing.entities.iter().map(|e| e.ink).collect::<Vec<_>>());
    assert!(new.entities.iter().any(|e| e.ink == Ink::Index(1)));
}
