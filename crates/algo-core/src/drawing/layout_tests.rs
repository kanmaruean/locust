use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use glam::DVec2;

use super::clip::Window;
use super::*;

fn at(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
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

/// The group code and value pairs of a file, entity by entity.
fn records(text: &str) -> Vec<Vec<(&str, &str)>> {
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
    out
}

fn all<'a>(record: &[(&str, &'a str)], code: &str) -> Vec<&'a str> {
    record.iter().filter(|p| p.0 == code).map(|p| p.1).collect()
}

fn value<'a>(record: &[(&str, &'a str)], code: &str) -> &'a str {
    all(record, code).first().copied().unwrap_or("")
}

fn num(record: &[(&str, &str)], code: &str) -> f64 {
    value(record, code).trim().parse().unwrap()
}

fn text(p: DVec2, height: f64, words: &str) -> Shape {
    Shape::Text { at: p, height, text: words.into(), angle: 0.0, align: Align::Left, valign: VAlign::Base }
}

fn rectangle(lo: DVec2, hi: DVec2) -> Path {
    Path { vertices: vec![(lo, 0.0), (at(hi.x, lo.y), 0.0), (hi, 0.0), (at(lo.x, hi.y), 0.0)], closed: true }
}

pub(super) fn viewport(corner: DVec2, size: DVec2, look_at: DVec2, scale: f64) -> Viewport {
    Viewport { at: corner, size, look_at, scale, turn: 0.0, frozen: Vec::new(), border: false, edge: None }
}

fn frozen(names: &[&str], v: Viewport) -> Viewport {
    Viewport { frozen: names.iter().map(|n| n.to_string()).collect(), ..v }
}

fn a3() -> Paper {
    Paper::from_name("A3").unwrap()
}

fn sheet_of(name: &str, viewports: Vec<Viewport>) -> Layout {
    Layout::new(name, a3(), None, &[], viewports).unwrap()
}

/// The shapes on a layer of a sheet as it plots.
fn on_layer<'a>(d: &'a Drawing, layer: &str) -> Vec<&'a Entity> {
    d.entities.iter().filter(|e| d.layers[e.layer].name == layer).collect()
}

fn length(points: &[DVec2]) -> f64 {
    points.windows(2).map(|w| w[0].distance(w[1])).sum()
}

/// Whether a point lies in an odd number of loops.
fn holds(loops: &[Path], p: DVec2) -> bool {
    let sides = loops.iter().flat_map(|l| {
        let points = l.flatten(1e-5);
        (0..points.len()).map(move |i| (points[i], points[(i + 1) % points.len()])).collect::<Vec<_>>()
    });
    let crossed = |(a, b): &(DVec2, DVec2)| (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
    sides.filter(crossed).count() % 2 == 1
}

/// Where the drawings of a set can lie: at the origin, and as far off as a site's coordinates.
const PLACES: [DVec2; 2] = [DVec2::ZERO, DVec2::new(-352_000.0, 118_000.0)];

#[test]
fn a_cut_line_or_arc_is_what_lies_inside() {
    for o in PLACES {
        let window = Window::new(o + at(-10.0, -6.0), o + at(10.0, 6.0));
        let bulged = |closed| Path {
            vertices: vec![(o + at(-14.0, 0.0), 0.4), (o + at(3.0, -8.0), 0.0), (o + at(8.0, 2.0), -0.9), (o + at(0.0, 9.0), 0.0)],
            closed,
        };
        let shapes = [
            Shape::Line(o + at(-30.0, -7.0), o + at(30.0, 5.0)),
            Shape::Circle { center: o + at(1.0, 0.0), radius: 7.0 },
            Shape::Circle { center: o + at(12.0, 7.0), radius: 5.0 },
            Shape::Arc { center: o + at(-9.0, 0.0), radius: 6.5, start: 2.0, end: 7.5 },
            Shape::Ellipse { center: o, major: at(9.0, 8.0), ratio: 0.5, start: 0.0, end: TAU },
            Shape::Ellipse { center: o, major: at(-9.0, 8.0), ratio: 0.3, start: 1.0, end: 6.0 },
            Shape::Path(bulged(false)),
            Shape::Path(bulged(true)),
        ];
        for s in &shapes {
            let parts = window.cut(s, 1.0);
            let mut got = 0.0;
            for (points, closed) in parts.iter().flat_map(|p| p.outlines(1e-6)) {
                assert!(!closed, "{s:?} is cut open");
                let inside = |p: &DVec2| ((*p - o).abs() - at(10.0, 6.0)).max_element() < 1e-5;
                assert!(points.iter().all(inside), "{s:?} at {o}");
                got += length(&points);
            }
            let mut want = 0.0;
            for (mut points, closed) in s.outlines(1e-6) {
                if closed {
                    points.push(points[0]);
                }
                for w in points.windows(2) {
                    let steps = (2000.0 * w[0].distance(w[1])).ceil() as usize;
                    let inside = (0..steps).filter(|k| window.holds(w[0].lerp(w[1], (*k as f64 + 0.5) / steps as f64))).count();
                    want += w[0].distance(w[1]) * inside as f64 / steps as f64;
                }
            }
            assert!(want > 3.0 && (got - want).abs() < 0.01, "{s:?} at {o}: {got} is not {want}");
            let kind = |s: &Shape| matches!(s, Shape::Arc { .. } | Shape::Circle { .. });
            assert!(!kind(s) || parts.iter().all(kind), "arcs stay arcs");
        }
        // What touches nothing goes, and what lies wholly inside stays as it is.
        assert!(window.cut(&Shape::Line(o + at(-30.0, 7.0), o + at(30.0, 7.0)), 1.0).is_empty());
        assert!(window.cut(&Shape::Circle { center: o + at(20.0, 0.0), radius: 5.0 }, 1.0).is_empty());
        for s in [Shape::Circle { center: o, radius: 5.0 }, Shape::Path(rectangle(o - 2.0, o + 5.0)), Shape::Line(o - 6.0, o + 6.0)] {
            assert_eq!(window.cut(&s, 1.0), [s]);
        }
    }
}

#[test]
fn a_cut_hatch_covers_the_same_places() {
    for o in PLACES {
        let window = Window::new(o + at(-10.0, -6.0), o + at(10.0, 6.0));
        // A big outline with arcs, a hole over an edge, one inside, and one beyond.
        let circle = |c: DVec2, r: f64| Path { vertices: vec![(o + c - at(r, 0.0), 1.0), (o + c + at(r, 0.0), 1.0)], closed: true };
        let outline = Path {
            vertices: vec![(o + at(-15.0, -9.0), 0.5), (o + at(14.0, -5.0), 0.0), (o + at(6.0, 9.0), 0.6), (o + at(-8.0, 3.0), 0.0)],
            closed: true,
        };
        let loops = vec![outline, circle(at(9.0, 0.0), 3.0), circle(at(-2.0, 1.0), 2.0), circle(at(40.0, 0.0), 3.0)];
        for shape in [Shape::Hatch(loops.clone()), Shape::Fill(Fill::solid(loops.clone()))] {
            let parts = window.cut(&shape, 1.0);
            let ([Shape::Hatch(cut)] | [Shape::Fill(Fill { loops: cut, .. })]) = &parts[..] else { panic!("{parts:?}") };
            assert_eq!(cut.len(), 3);
            let mut held = 0;
            for i in 0..60 {
                for j in 0..40 {
                    let p = o + at(-15.0 + 0.5 * i as f64 + 0.013, -10.0 + 0.5 * j as f64 + 0.017);
                    let want = window.holds(p) && holds(&loops, p);
                    assert_eq!(holds(cut, p), want, "{}", p - o);
                    held += usize::from(want);
                }
            }
            assert!(held > 300, "{held}");
        }
    }
}

#[test]
fn a_text_over_an_edge_keeps_its_whole_letters() {
    let window = Window::new(DVec2::ZERO, at(20.0, 10.0));
    let said = |s: &Shape| -> Vec<String> {
        let words = |s: &Shape| if let Shape::Text { text, .. } = s { text.clone() } else { panic!("{s:?}") };
        window.cut(s, 1.0).iter().map(words).collect()
    };
    assert_eq!(said(&text(at(1.0, 1.0), 2.0, "HALL")), ["HALL"]);
    assert_eq!(said(&text(at(30.0, 1.0), 2.0, "HALL")), [""; 0]);
    let cut = said(&text(at(15.0, 1.0), 2.0, "HALL"));
    assert!(cut.len() == 1 && "HALL".starts_with(&cut[0]) && cut[0].len() < 4, "{cut:?}");
    let cut = window.cut(&text(at(-3.0, 1.0), 2.0, "HALL"), 1.0);
    let [part @ Shape::Text { text: words, .. }] = &cut[..] else { panic!("{cut:?}") };
    let (lo, hi) = part.bounds(1.0).unwrap();
    let whole = text(at(-3.0, 1.0), 2.0, "HALL").bounds(1.0).unwrap();
    assert!("HALL".ends_with(words) && lo.x >= 0.0 && (hi.x - whole.1.x).abs() < 0.5, "{words} {lo} {hi}");
}

/// A plan as an external reference with walls and seats, four times 150 m apart far from the
/// origin, and equipment over the first, whose middle is given too.
fn site() -> (Drawing, DVec2) {
    let mut seat = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let l = seat.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    seat.push(l, Shape::Circle { center: DVec2::ZERO, radius: 250.0 });
    let seat = Arc::new(Block::new("SEAT", DVec2::ZERO, seat, Vec::new()));
    let mut plan = Drawing { plot_scale: 100.0, ..Drawing::default() };
    let walls = plan.layer(Layer::new("WALLS", 7, Linetype::Continuous, 50));
    let seats = plan.layer(Layer::new("SEATS", 8, Linetype::Continuous, 13));
    plan.push(walls, Shape::Path(rectangle(DVec2::ZERO, at(40_000.0, 24_000.0))));
    plan.push(seats, Shape::Insert(Insert::new(seat, at(8_000.0, 6_000.0))));
    let link = Link { path: "plan.dwg".into(), ..Link::default() };
    let plan = Arc::new(Block::new("PLAN", DVec2::ZERO, plan, Vec::new()).linked(link));
    let mut d = Drawing { plot_scale: 200.0, ..Drawing::default() };
    let under = d.layer(Layer::new("UNDERLAY", 8, Linetype::Continuous, 25));
    let [speakers, cables] = ["SPEAKERS", "CABLES"].map(|n| d.layer(Layer::new(n, 3, Linetype::Continuous, 25)));
    let o = at(-348_000.0, 102_500.0);
    for i in 0..4 {
        d.push(under, Shape::Insert(Insert::new(Arc::clone(&plan), o + at(150_000.0 * i as f64, 0.0))));
    }
    d.push(speakers, Shape::Path(rectangle(o + at(19_000.0, 11_000.0), o + at(20_200.0, 11_600.0))));
    d.push(cables, Shape::Line(o + at(19_600.0, 11_600.0), o + at(19_600.0, 23_000.0)));
    (d, o + at(20_000.0, 12_000.0))
}

/// The set most drawings of equipment ask for, with sizes off the round ones.
fn set() -> (Drawing, DVec2) {
    let (mut d, middle) = site();
    let second = middle + at(150_000.0, 0.0);
    let v = |x, y, w, h, look_at, scale| viewport(at(x, y), at(w, h), look_at, scale);
    d.add_layout(sheet_of("S-1", vec![frozen(&["CABLES", "PLAN|SEATS"], v(12.0, 40.0, 349.3, 239.8, middle, 200.0))])).unwrap();
    let key = Viewport { border: true, ..frozen(&["SPEAKERS", "CABLES", "*|SEATS"], v(300.0, 200.0, 75.0, 56.0, middle, 1000.0)) };
    let detail = frozen(&["UNDERLAY"], v(12.0, 100.0, 202.4, 155.2, middle + at(0.0, 1000.0), 60.0));
    d.add_layout(sheet_of("S-2", vec![detail, key])).unwrap();
    let two = [120.0, 30.0].map(|y| v(20.0, y, 236.0, 76.0, second, 50.0));
    d.add_layout(sheet_of("S-3", vec![v(20.0, 200.0, 231.9, 94.0, second, 40.0), two[0].clone(), two[1].clone()])).unwrap();
    (d, middle)
}

#[test]
fn sheets_show_the_model_at_their_scale_far_from_the_origin() {
    let (d, middle) = set();
    let near = |a: DVec2, b: DVec2| assert!(a.distance(b) < 1e-9, "{a} is not {b}");
    let one = d.sheet_view(0).unwrap();
    assert_eq!((one.plot_scale, one.page), (1.0, Some((DVec2::ZERO, at(420.0, 297.0)))));
    // The walls of 40 x 24 m are 200 x 120 mm about the viewport's middle; the next plan is out.
    let center = at(12.0, 40.0) + 0.5 * at(349.3, 239.8);
    let [walls] = on_layer(&one, "PLAN|WALLS")[..] else { panic!() };
    let Shape::Path(p) = &walls.shape else { panic!() };
    near(p.vertices[0].0, center - at(100.0, 60.0));
    near(p.vertices[2].0, center + at(100.0, 60.0));
    assert!(on_layer(&one, "PLAN|SEATS").is_empty() && on_layer(&one, "CABLES").is_empty());
    let (lo, hi) = on_layer(&one, "SPEAKERS")[0].shape.bounds(1.0).unwrap();
    near(hi - lo, at(6.0, 3.0));

    // The cable is hidden in the key plan and cut at the top of the detail beside it.
    let two = d.sheet_view(1).unwrap();
    let [cable] = on_layer(&two, "CABLES")[..] else { panic!() };
    let Shape::Line(a, b) = cable.shape else { panic!() };
    near(a, at(12.0, 100.0) + 0.5 * at(202.4, 155.2) + at(-400.0, -1400.0) / 60.0);
    near(b, at(a.x, 255.2));
    let [speaker] = on_layer(&two, "SPEAKERS")[..] else { panic!() };
    let (lo, hi) = speaker.shape.bounds(1.0).unwrap();
    near(hi - lo, at(20.0, 10.0));
    let [walls] = on_layer(&two, "PLAN|WALLS")[..] else { panic!("only in the key plan") };
    let (lo, hi) = walls.shape.bounds(1.0).unwrap();
    near(hi - lo, at(40.0, 24.0));
    near(0.5 * (lo + hi), at(337.5, 228.0));
    let edges: Vec<_> = on_layer(&two, "VIEWPORT-BORDERS").iter().map(|e| e.shape.bounds(1.0).unwrap()).collect();
    assert_eq!(edges, [(at(300.0, 200.0), at(375.0, 256.0))]);
    assert!(two.layers.iter().all(|l| l.name != "VIEWPORTS"), "edges that don't plot are not shown");
    // The second place of the plan, in the third sheet, is bigger than any of its viewports.
    let three = d.sheet_view(2).unwrap();
    assert!(on_layer(&three, "PLAN|WALLS").is_empty() && on_layer(&three, "PLAN|SEATS").is_empty(), "{middle}");
    assert!(d.sheet_view(3).unwrap_err().to_string().contains("has 3"));
}

#[test]
fn dxf_keeps_scale_middle_and_hidden_layers_of_every_viewport() {
    let (d, middle) = set();
    let text = dxf(&d);
    let records = records(&text);
    let kind = |k: &str| records.iter().filter(|r| r[0].1 == k).collect::<Vec<_>>();
    let layers: BTreeMap<&str, &str> = kind("LAYER").iter().map(|r| (value(r, "5"), value(r, "2"))).collect();
    let ports = kind("VIEWPORT");
    // The first sheet's lie in the block table's paper space, which is written last.
    let mut seen = Vec::new();
    for r in &ports {
        assert_eq!((value(r, "67").trim(), value(r, "68"), value(r, "51")), ("1", value(r, "69"), "0.0"));
        let number: usize = value(r, "69").trim().parse().unwrap();
        let flags: u32 = value(r, "90").trim().parse().unwrap();
        assert_eq!(flags & 0x4000 != 0, number > 1, "all but the main viewport are locked");
        assert_eq!(flags & 0x20000, 0, "on");
        let hidden: Vec<&str> = all(r, "331").iter().map(|h| layers[h]).collect();
        seen.push((num(r, "40"), num(r, "41"), num(r, "45") / num(r, "41"), at(num(r, "12"), num(r, "22")), value(r, "8"), hidden));
    }
    let second = middle + at(150_000.0, 0.0);
    let main = (420.0, 297.0, 1.0, at(210.0, 148.5), "VIEWPORTS", vec![]);
    let hidden = [vec!["CABLES", "PLAN|SEATS"], vec!["UNDERLAY"], vec!["SPEAKERS", "CABLES", "PLAN|SEATS"]];
    let want = [
        main.clone(),
        (202.4, 155.2, 60.0, middle + at(0.0, 1000.0), "VIEWPORTS", hidden[1].clone()),
        (75.0, 56.0, 1000.0, middle, "VIEWPORT-BORDERS", hidden[2].clone()),
        main.clone(),
        (231.9, 94.0, 40.0, second, "VIEWPORTS", vec![]),
        (236.0, 76.0, 50.0, second, "VIEWPORTS", vec![]),
        (236.0, 76.0, 50.0, second, "VIEWPORTS", vec![]),
        main,
        (349.3, 239.8, 200.0, middle, "VIEWPORTS", hidden[0].clone()),
    ];
    assert_eq!(seen.len(), want.len());
    for (got, want) in seen.iter().zip(&want) {
        assert!((got.2 - want.2).abs() < 1e-9 && got.3.distance(want.3) < 1e-6, "{got:?} is not {want:?}");
        assert_eq!((got.0, got.1, got.4, &got.5), (want.0, want.1, want.4, &want.5));
    }
    // Edges only plot where asked.
    let plots = |name: &str| kind("LAYER").iter().find(|r| value(r, "2") == name).map(|r| value(r, "290").trim() != "0");
    assert_eq!((plots("VIEWPORTS"), plots("VIEWPORT-BORDERS")), (Some(false), Some(true)));
}

#[test]
fn dxf_has_a_tab_for_every_sheet_with_a_paper_space_of_its_own() {
    let (mut d, middle) = site();
    let mut paper = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let l = paper.layer(Layer::new("TITLES", 7, Linetype::Continuous, 25));
    paper.push(l, text(at(20.0, 10.0), 3.5, "<SHEET> <SCALE> <PAPER>"));
    for (name, size) in [("AV/1", "A3"), ("AV:1", "A1 portrait"), ("Cover", "500x200")] {
        let size = Paper::from_name(size).unwrap();
        let views = if name == "Cover" { vec![] } else { vec![viewport(at(10.0, 20.0), at(100.0, 100.0), middle, 50.0)] };
        d.add_layout(Layout::new(name, size, None, &[&paper], views).unwrap()).unwrap();
    }
    let text = dxf(&d);
    let records = records(&text);
    let mut handles = BTreeSet::new();
    let tables = ["TABLE", "DIMSTYLE", "SECTION"];
    for r in records.iter().filter(|r| !tables.contains(&r[0].1)) {
        let h = value(r, "5");
        assert!(h.is_empty() || handles.insert(h), "handle {h} is used twice");
    }
    let layouts: Vec<_> = records.iter().filter(|r| r[0].1 == "LAYOUT").collect();
    let names: Vec<_> = layouts.iter().map(|r| (all(r, "1")[1], value(r, "71").trim().to_string())).collect();
    let want = [("Model", "0"), ("AV_1", "1"), ("AV_1 (2)", "2"), ("Cover", "3")];
    assert_eq!(names, want.map(|(n, k)| (n, k.to_string())));
    let sizes = ["ISO_full_bleed_A3_(420.00_x_297.00_MM)", "ISO_full_bleed_A1_(594.00_x_841.00_MM)", "Custom_(500.00_x_200.00_MM)"];
    let blocks: BTreeMap<&str, &str> = records.iter().filter(|r| r[0].1 == "BLOCK_RECORD").map(|r| (value(r, "5"), value(r, "2"))).collect();
    let spaces = ["*Paper_Space", "*Paper_Space0", "*Paper_Space1"];
    let owners: BTreeMap<&str, &str> = records.iter().filter(|r| r[0].1 == "VIEWPORT").map(|r| (value(r, "5"), value(r, "330"))).collect();
    let mut open = "";
    let mut titles = Vec::new();
    for r in &records {
        match r[0].1 {
            "SECTION" | "BLOCK" => open = value(r, "2"),
            "TEXT" | "MTEXT" if value(r, "67").trim() == "1" => titles.push((open, value(r, "1"))),
            _ => {}
        }
    }
    // Blocks come before the entities.
    assert_eq!(titles, [("*Paper_Space0", "AV:1 1:50 A1"), ("*Paper_Space1", "Cover  500x200"), ("ENTITIES", "AV/1 1:50 A3")]);
    for (i, r) in layouts[1..].iter().enumerate() {
        assert_eq!((value(r, "4"), num(r, "142"), num(r, "143"), value(r, "72").trim()), (sizes[i], 1.0, 1.0, "1"));
        let block = all(r, "330")[1];
        assert_eq!((blocks[block], owners[value(r, "331")]), (spaces[i], block));
    }
    for (name, says) in [("$TILEMODE", "0"), ("$PSLTSCALE", "1"), ("$LTSCALE", "1.0")] {
        let after = text.split(name).nth(1).unwrap().lines().nth(2).unwrap();
        assert_eq!(after.trim(), says, "{name}");
    }
    // Without sheets nothing of this is there.
    d.layouts.clear();
    let plain = dxf(&d);
    assert!(!plain.contains("VIEWPORT\r\n") && !plain.contains("VIEWPORTS") && !plain.contains("*Paper_Space0"));
}

#[test]
fn text_dimensions_and_hatching_have_their_paper_size_in_the_viewport_of_their_scale() {
    let part = |scale: f64| {
        let mut d = Drawing { plot_scale: scale, ..Drawing::default() };
        let l = d.layer(Layer::new("PART", 7, Linetype::Hidden, 25));
        d.push(l, Shape::Hatch(vec![rectangle(DVec2::ZERO, at(1000.0, 500.0))]));
        d.push(l, text(at(100.0, 600.0), 3.0, "PART"));
        d
    };
    let (big, small) = (part(20.0), part(50.0));
    let (mut d, centers) = model_space(&[(&big, None), (&small, None), (&big, Some(10.0))], Some(0.0)).unwrap();
    assert_eq!((d.plot_scale, centers.len()), (20.0, 3));
    let v = |x: f64, c: DVec2, scale| viewport(at(x, 20.0), at(100.0, 100.0), c, scale);
    let turned = Viewport { turn: FRAC_PI_2, ..v(230.0, centers[2], 10.0) };
    d.add_layout(sheet_of("1", vec![v(10.0, centers[0], 20.0), v(120.0, centers[1], 50.0), turned])).unwrap();
    let view = d.sheet_view(0).unwrap();
    let texts: Vec<_> = view.entities.iter().filter(|e| matches!(e.shape, Shape::Text { .. })).collect();
    assert_eq!(texts.len(), 3);
    for (e, angle) in texts.iter().zip([0.0, 0.0, FRAC_PI_2]) {
        let Shape::Text { height, angle: a, .. } = e.shape else { panic!() };
        assert!((height * e.scale.unwrap_or(1.0) - 3.0).abs() < 1e-12 && (a - angle).abs() < 1e-12);
    }
    // Hatch lines lie 2.5 mm apart on paper in all three.
    let gaps: Vec<f64> = view
        .entities
        .iter()
        .filter_map(|e| if let Shape::Fill(f) = &e.shape { Some(&f.lines[0]) } else { None })
        .map(|l| l.step.dot(DVec2::from_angle(l.angle).perp()).abs())
        .collect();
    assert!(gaps.len() == 3 && gaps.iter().all(|g| (g - 2.5).abs() < 1e-9), "{gaps:?}");
    // Lines keep the width and dashes of their layer.
    assert!(view.entities.iter().all(|e| e.scale.is_none() || matches!(e.shape, Shape::Text { .. })));
    // In the file, text is as high in the model as its scale makes it.
    let file = dxf(&d);
    let heights: Vec<f64> = records(&file).iter().filter(|r| value(r, "1") == "PART").map(|r| num(r, "40")).collect();
    assert_eq!(heights, [60.0, 150.0, 30.0]);
}

#[test]
fn drawings_in_one_model_stand_clear_of_each_other() {
    let (site, _) = site();
    let mut other = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let l = other.layer(Layer::new("OTHER", 7, Linetype::Continuous, 25));
    other.push(l, Shape::Line(at(5.0, 7.0), at(1005.0, 207.0)));
    let (d, centers) = model_space(&[(&site, None), (&other, None), (&site, None)], Some(0.0)).unwrap();
    // The first stays; the rest are 420 mm of paper away at the bigger scale, bottoms level.
    let (lo, hi) = site.bounds().unwrap();
    assert_eq!(centers[0], 0.5 * (lo + hi));
    let Shape::Line(a, _) = on_layer(&d, "OTHER")[0].shape else { panic!() };
    assert!((a.x - hi.x - 84_000.0).abs() <= 1.0 && (a.y - lo.y).abs() <= 1.0, "{a}");
    assert_eq!(centers[1], a + at(500.0, 100.0));
    // Blocks are there once, however often they are put.
    let blocks: BTreeSet<_> = d.entities.iter().filter_map(|e| if let Shape::Insert(i) = &e.shape { Some(Arc::as_ptr(&i.block)) } else { None }).collect();
    assert_eq!(blocks.len(), 1);
    // Left where they are, they lie over each other.
    let (d, centers) = model_space(&[(&other, None), (&other, Some(20.0))], None).unwrap();
    assert_eq!((centers[0], d.entities[1].scale), (centers[1], Some(20.0)));
    assert!(model_space(&[(&other, Some(-1.0))], None).is_err() && model_space(&[(&other, None)], Some(f64::NAN)).is_err());
}

#[test]
fn drawings_with_sheets_join_into_one_set() {
    let (site, middle) = site();
    let with = |d: &Drawing, name: &str, look_at| {
        let mut d = d.clone();
        d.add_layout(sheet_of(name, vec![viewport(at(10.0, 10.0), at(200.0, 200.0), look_at, 200.0)])).unwrap();
        d
    };
    let names = |d: &Drawing| d.layouts.iter().map(|l| l.name.clone()).collect::<Vec<_>>();
    // The same model is there once, and a chain of sheets given in part again adds nothing.
    let one = with(&site, "1", middle);
    let both = with(&one, "2", middle);
    let joined = join_sheets(&[&one, &both, &with(&site, "3", middle)]).unwrap();
    assert_eq!((names(&joined), joined.entities.len()), (vec!["1".into(), "2".into(), "3".into()], site.entities.len()));
    // Another model stands beside it, and its sheets look at it there.
    let mut other = Drawing { plot_scale: 200.0, ..Drawing::default() };
    let l = other.layer(Layer::new("OTHER", 7, Linetype::Continuous, 25));
    other.push(l, Shape::Line(DVec2::ZERO, at(1000.0, 0.0)));
    let joined = join_sheets(&[&one, &with(&other, "1", at(500.0, 0.0))]).unwrap();
    assert_eq!(names(&joined), ["1", "1 (2)"]);
    let view = joined.sheet_view(1).unwrap();
    let Shape::Line(a, b) = on_layer(&view, "OTHER")[0].shape else { panic!() };
    assert!(a.distance(at(107.5, 110.0)) < 0.01 && b.distance(at(112.5, 110.0)) < 0.01, "{a} {b}");
    assert!(on_layer(&view, "PLAN|WALLS").is_empty());
}

#[test]
fn sheets_are_in_the_colours_of_a_plotter() {
    let square = |k: f64| rectangle(at(k, k), at(100.0 - k, 100.0 - k));
    let mut sheet = Drawing { plot_scale: 1.0, ..Drawing::default() };
    // Red, with white in the middle that covers it.
    for (color, k) in [(1, 10.0), (255, 40.0)] {
        let layer = sheet.layer(Layer::new(format!("C{color}"), color, Linetype::Continuous, 5));
        sheet.push(layer, Shape::Fill(Fill::solid(vec![square(k)])));
    }
    // Red again on the first layer, over the white; and a line over the edge of the paper.
    let first = sheet.layer(Layer::new("C1", 1, Linetype::Continuous, 5));
    sheet.push(first, Shape::Fill(Fill::solid(vec![square(48.0)])));
    sheet.push(first, Shape::Line(at(50.0, 90.0), at(50.0, 300.0)));
    let paper = Paper::from_name("100x100").unwrap();
    let on_sheet = Drawing { layouts: vec![Layout { sheet: sheet.clone(), paper, ..sheet_of("A", Vec::new()) }], ..Drawing::default() };
    let (plotted, screen) = (svg(&on_sheet), svg(&sheet));
    assert!(plotted.contains("#ff0000") && !plotted.contains("#606060"), "{plotted}");
    assert!(screen.contains("#606060"), "{screen}");
    let layers = |svg: &str| svg.split("data-layer=\"").skip(1).map(|s| s[..s.find('"').unwrap()].to_string()).collect::<Vec<_>>();
    assert!(layers(&plotted).ends_with(&["C1".into(), "C255".into(), "C1".into()]), "drawn in order: {:?}", layers(&plotted));
    assert_eq!(layers(&screen), ["C1", "C255"]);

    let mut file = Vec::new();
    render_drawing_png(&on_sheet, 200, 200, &mut file).unwrap();
    let mut reader = ::png::Decoder::new(std::io::Cursor::new(file)).read_info().unwrap();
    let mut rgb = vec![0; reader.output_buffer_size()];
    reader.next_frame(&mut rgb).unwrap();
    let pixel = |x: usize, y: usize| [0, 1, 2].map(|c| rgb[(y * 200 + x) * 3 + c]);
    // Two pixels for a millimetre, whatever sticks out.
    assert_eq!([pixel(50, 100), pixel(90, 100), pixel(100, 100)], [[255, 0, 0], [255; 3], [255, 0, 0]]);
    assert_eq!([pixel(19, 100), pixel(20, 100), pixel(179, 100), pixel(180, 100)], [[255; 3], [255, 0, 0], [255, 0, 0], [255; 3]]);
}

#[test]
fn pictures_of_a_set_show_its_sheets() {
    let (d, _) = set();
    let whole = svg(&d);
    assert!(whole.contains(r#"width="1320mm""#), "three sheets, 20 mm apart and 10 from the edge: {}", &whole[..300]);
    let one = d.clone().with_sheet("s-2").unwrap();
    let text = svg(&one);
    assert!(text.contains(r#"width="420mm" height="297mm" viewBox="0 0 420 297""#), "{}", &text[..300]);
    assert!(text.contains(r#"data-layer="CABLES""#) && !text.contains(r#"data-layer="UNDERLAY""#));
    // The preview's lines are the sheet's.
    let lines = one.display().lines;
    let (lo, hi) = lines.iter().flat_map(|l| &l.0).fold((DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
    assert_eq!((lo, hi), (DVec2::ZERO, at(420.0, 297.0)));
    let err = d.with_sheet("S-9").unwrap_err().to_string();
    assert!(err.contains("S-1, S-2, S-3"), "{err}");
    let err = Drawing::default().with_sheet("S-9").unwrap_err().to_string();
    assert!(err.contains("drawing_layout"), "{err}");
}

#[test]
fn hiding_the_layer_a_block_is_put_on_hides_the_block() {
    let (mut d, middle) = site();
    let port = |names: &[&str]| frozen(names, viewport(at(10.0, 10.0), at(250.0, 200.0), middle, 200.0));
    for (i, names) in [&["UNDERLAY"][..], &["PLAN|*"], &["plan|walls"], &["*SEATS"]].into_iter().enumerate() {
        d.add_layout(sheet_of(&format!("{i}"), vec![port(names)])).unwrap();
        let view = d.sheet_view(i).unwrap();
        let shown = [on_layer(&view, "PLAN|WALLS").len(), on_layer(&view, "PLAN|SEATS").len(), on_layer(&view, "SPEAKERS").len()];
        assert_eq!(shown, [[0, 0, 1], [0, 0, 1], [0, 1, 1], [1, 0, 1]][i], "{names:?}");
    }
    // The model itself still has them.
    assert!(d.layers.iter().all(|l| !l.frozen));
}

#[test]
fn what_is_on_the_paper_comes_from_drawings_in_paper_millimetres() {
    let block = TitleBlock { title: "Plan".into(), ..TitleBlock::default() }.drawing();
    let words = |l: &Layout| -> Vec<String> {
        l.sheet.entities.iter().filter_map(|e| if let Shape::Text { text, .. } = &e.shape { Some(text.clone()) } else { None }).collect()
    };
    let port = |scale| viewport(at(20.0, 60.0), at(100.0, 100.0), DVec2::ZERO, scale);
    let l = Layout::new("A", a3(), Some(&block), &[], vec![port(50.0), port(50.0)]).unwrap();
    assert!(words(&l).contains(&"1:50".to_string()) && words(&l).contains(&"A3".to_string()));
    let (lo, hi) = l.sheet.bounds().unwrap();
    assert_eq!((lo, hi), (at(20.0, 10.0), at(410.0, 287.0)), "the border, and not the paper's edge");
    let l = Layout::new("A", a3(), Some(&block), &[], vec![port(50.0), port(20.0)]).unwrap();
    assert!(words(&l).contains(&"AS SHOWN".to_string()));
    // A framed sheet of the same paper goes on corner to corner.
    let page = Page { paper: a3(), title_block: None, notes: vec!["Check on site.".into()] };
    let (site, _) = site();
    let framed = sheet(&[&site], Arrange::Row, 0.0, &[], 2000.0, Some(&page)).unwrap();
    let l = Layout::new("A", a3(), None, &[&framed], vec![]).unwrap();
    assert_eq!((l.sheet.plot_scale, l.sheet.bounds().unwrap()), (1.0, (at(20.0, 10.0), at(410.0, 287.0))));
    for (paper, drawing, says) in [("A4", &framed, "give both the same `paper`"), ("A3", &site, "plot scale of 1:200")] {
        let err = Layout::new("A", Paper::from_name(paper).unwrap(), None, &[drawing], vec![]).unwrap_err().to_string();
        assert!(err.contains(says), "{err}");
    }
    assert!(Layout::new("A", a3(), None, &[&set().0], vec![]).unwrap_err().to_string().contains("sheets of its own"));
    // An attribute that asks for the scale gets it, and the block stays the same for all sheets.
    let tag = AttributeDef { default: "<SCALE>".into(), ..AttributeDef::new("SCALE", DVec2::ZERO, 3.0) };
    let block = Arc::new(Block::new("TITLE", DVec2::ZERO, Drawing { plot_scale: 1.0, ..Drawing::default() }, vec![tag]));
    let l = Layout::new("A", a3(), None, &[&Drawing::of_block(Arc::clone(&block))], vec![port(25.0)]).unwrap();
    let Shape::Insert(i) = &l.sheet.entities[0].shape else { panic!() };
    assert_eq!((i.value(&block.attributes[0]), Arc::ptr_eq(&i.block, &block)), ("1:25", true));
}

#[test]
fn sheets_that_can_not_be_are_refused_with_the_way_out() {
    let (mut d, middle) = site();
    let port = viewport(at(10.0, 10.0), at(200.0, 200.0), middle, 200.0);
    d.add_layout(sheet_of("One", vec![port.clone()])).unwrap();
    let mut refused = |name: &str, v: Viewport| d.add_layout(sheet_of(name, vec![v])).unwrap_err().to_string();
    for (err, says) in [
        (refused("one", port.clone()), "every sheet needs a `name` of its own (so far: One)"),
        (refused("Model", port.clone()), "drawing number"),
        (refused("2", Viewport { at: at(300.0, 10.0), ..port.clone() }), "to 500, 210 mm, off the 420 x 297 mm of A3"),
        (refused("2", Viewport { scale: 0.0, ..port.clone() }), "must be more than 0"),
        (refused("2", Viewport { look_at: at(f64::NAN, 0.0), ..port.clone() }), "viewport 1"),
        (refused("2", frozen(&["SPEAKERS", "LIGHTS"], port.clone())), "can't freeze 'LIGHTS'"),
        (refused("2", frozen(&["LIGHTS*"], port.clone())), "CABLES, PLAN|SEATS, PLAN|WALLS, SPEAKERS, UNDERLAY"),
    ] {
        assert!(err.contains(says), "{err}");
    }
    assert_eq!(d.layouts.len(), 1);
}

#[test]
fn a_viewport_finds_its_middle_and_scale() {
    let (d, middle) = site();
    let blank = Viewport { scale: 0.0, look_at: DVec2::ZERO, ..viewport(at(10.0, 10.0), at(250.0, 130.0), DVec2::ZERO, 1.0) };
    // Without the plan only the speaker and its cable are left, 12 m high in all.
    let mut v = frozen(&["UNDERLAY"], blank.clone());
    d.aim(&mut v, None);
    assert_eq!((v.scale, v.look_at), (100.0, middle + at(-400.0, 5000.0)));
    // Turned a quarter, the 1.2 m across are up and the height lies along the longer side.
    let mut v = Viewport { turn: FRAC_PI_2, ..frozen(&["UNDERLAY"], blank.clone()) };
    d.aim(&mut v, None);
    assert_eq!(v.scale, 50.0);
    // A point given is kept, and with a scale nothing else is looked for.
    let mut v = Viewport { scale: 75.0, ..blank.clone() };
    d.aim(&mut v, Some(at(1.0, 2.0)));
    assert_eq!((v.scale, v.look_at), (75.0, at(1.0, 2.0)));
    let mut v = blank;
    Drawing::default().aim(&mut v, None);
    assert_eq!(v.scale, 1.0);
    // A drawing without a scale takes that of its first viewport.
    let mut d = Drawing { plot_scale: 0.0, ..d };
    d.add_layout(sheet_of("1", vec![viewport(at(10.0, 10.0), at(100.0, 100.0), middle, 75.0)])).unwrap();
    assert_eq!(d.plot_scale, 75.0);
}

#[test]
fn a_layer_of_the_model_can_be_called_viewports() {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let l = d.layer(Layer::new("Viewports", 1, Linetype::Continuous, 25));
    d.push(l, Shape::Line(DVec2::ZERO, at(50.0, 50.0)));
    d.add_layout(sheet_of("1", vec![viewport(at(10.0, 10.0), at(100.0, 100.0), DVec2::ZERO, 1.0)])).unwrap();
    let file = dxf(&d);
    let plots: Vec<_> = records(&file)
        .iter()
        .filter(|r| r[0].1 == "LAYER" && value(r, "2").to_uppercase().starts_with("VIEWPORTS"))
        .map(|r| (value(r, "2").to_string(), value(r, "290").trim() != "0"))
        .collect();
    assert_eq!(plots, [("Viewports".to_string(), true), ("VIEWPORTS_2".to_string(), false)]);
}
