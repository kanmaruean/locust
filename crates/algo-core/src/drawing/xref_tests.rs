//! External references: how they are written and shown.

use std::sync::Arc;

use glam::DVec2;

use super::*;

const V: fn(f64, f64) -> DVec2 = DVec2::new;

/// A plan with a wall, a chair on layer 0 in a block, a red line of its own colour, and a note.
fn plan() -> Drawing {
    let mut chair = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let zero = chair.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    chair.push(zero, Shape::Circle { center: DVec2::ZERO, radius: 250.0 });
    let chair = Arc::new(Block::new("CHAIR", DVec2::ZERO, chair, vec![]));

    let mut d = Drawing { plot_scale: 200.0, ..Drawing::default() };
    let walls = d.layer(Layer::new("WALLS", 4, Linetype::Continuous, 50));
    let seats = d.layer(Layer::new("SEATS", 2, Linetype::Hidden, 18));
    d.push(walls, Shape::Line(DVec2::ZERO, V(9000.0, 0.0)));
    d.entities.push(Entity { ink: Ink::Index(1), ..Entity::new(walls, Shape::Line(DVec2::ZERO, V(0.0, 5000.0))) });
    d.push(seats, Shape::Insert(Insert::new(chair, V(3000.0, 2000.0))));
    d.push(seats, Shape::Text { at: V(3000.0, 1000.0), height: 2.0, text: "seat".into(), angle: 0.0, align: Align::Left, valign: VAlign::Base });
    d
}

fn linked(name: &str, link: Link) -> Arc<Block> {
    Arc::new(Block::new(name, DVec2::ZERO, plan(), vec![]).linked(link))
}

fn placed(blocks: &[(&Arc<Block>, DVec2)]) -> Drawing {
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let l = d.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    blocks.iter().for_each(|(b, at)| d.push(l, Shape::Insert(Insert::new(Arc::clone(b), *at))));
    d
}

/// The records of the DXF file, each a line of `code value` words.
fn written(d: &Drawing) -> Vec<Vec<(i32, String)>> {
    let mut out = Vec::new();
    write_dxf(d, &mut out).unwrap();
    let text = String::from_utf8(out).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    let mut records: Vec<Vec<(i32, String)>> = vec![Vec::new()];
    for pair in lines.as_chunks::<2>().0 {
        let code = pair[0].trim().parse().unwrap();
        if code == 0 || code == 9 {
            records.push(Vec::new());
        }
        records.last_mut().unwrap().push((code, pair[1].to_string()));
    }
    records
}

fn of<'a>(records: &'a [Vec<(i32, String)>], kind: &str) -> Vec<&'a Vec<(i32, String)>> {
    records.iter().filter(|r| r.first().is_some_and(|p| p.1 == kind)).collect()
}

fn get(record: &[(i32, String)], code: i32) -> &str {
    record.iter().find(|p| p.0 == code).map_or("", |p| &p.1)
}

fn path_of(path: &str) -> String {
    let d = placed(&[(&linked("PLAN", Link { path: path.into(), ..Link::default() }), DVec2::ZERO)]);
    let records = written(&d);
    let block = of(&records, "BLOCK").into_iter().find(|b| get(b, 2) == "PLAN").unwrap();
    get(block, 1).to_string()
}

#[test]
fn a_plan_put_four_times_is_one_block() {
    let plan = linked("PLAN", Link { path: "plans/level-1.dwg".into(), ..Link::default() });
    let d = placed(&[0.0, 1.0, 2.0, 3.0].map(|i| (&plan, V(i * 20_000.0, 0.0))));
    let records = written(&d);
    let blocks: Vec<&str> = of(&records, "BLOCK").iter().map(|b| get(b, 2)).collect();
    assert_eq!(blocks, ["*Model_Space", "*Paper_Space", "PLAN"]);
    let inserts = of(&records, "INSERT");
    assert_eq!(inserts.iter().map(|i| get(i, 10).parse::<f64>().unwrap()).collect::<Vec<_>>(), [0.0, 20e3, 40e3, 60e3]);
    // Its own look for each layer is kept when the plan is loaded again.
    assert_eq!(get(of(&records, "$VISRETAIN")[0], 70).trim(), "1");
    assert!(of(&written(&self::plan()), "$VISRETAIN").is_empty());

    let overlaid = linked("PLAN", Link { path: "a.dwg".into(), overlay: true, ..Link::default() });
    let records = written(&placed(&[(&overlaid, DVec2::ZERO)]));
    let block = of(&records, "BLOCK").into_iter().find(|b| get(b, 2) == "PLAN").unwrap();
    assert_eq!(get(block, 70).trim(), "12");
}

#[test]
fn a_file_without_a_copy_is_referenced_all_the_same() {
    let empty = Block::new("PLAN", DVec2::ZERO, Drawing::default(), vec![]).linked(Link { path: "plan.dwg".into(), ..Link::default() });
    let d = placed(&[(&Arc::new(empty), V(5.0, 6.0))]);
    let records = written(&d);
    assert_eq!((get(of(&records, "INSERT")[0], 2), get(of(&records, "INSERT")[0], 10)), ("PLAN", "5.0"));
    assert_eq!(get(of(&records, "BLOCK")[2], 1), "plan.dwg");
}

#[test]
fn paths_are_written_as_cad_programs_write_them() {
    for (given, want) in [
        ("plan.dwg", "plan.dwg"),
        ("xref/plan.dwg", r".\xref\plan.dwg"),
        ("./plan.dwg", r".\plan.dwg"),
        ("../plans/level 1.dwg", r"..\plans\level 1.dwg"),
        (r"C:\work\plan.dwg", r"C:\work\plan.dwg"),
        (r"\\server\work\plan.dwg", r"\\server\work\plan.dwg"),
        ("/Volumes/work/plan.dwg", "/Volumes/work/plan.dwg"),
        ("../แปลน.dwg", r"..\\U+0E41\U+0E1B\U+0E25\U+0E19.dwg"),
    ] {
        assert_eq!(path_of(given), want, "{given}");
    }
}

#[test]
fn a_reference_can_be_shown_in_one_colour() {
    let grey = Link { path: "plan.dwg".into(), color: Some(8), lineweight: Some(9), ..Link::default() };
    let d = placed(&[(&linked("PLAN", grey), DVec2::ZERO)]);
    let flat = d.flat();
    assert_eq!(flat.entities.len(), 4);
    for e in &flat.entities {
        let layer = &flat.layers[e.layer];
        let color = if let Ink::Index(c) = e.ink { c } else { layer.color };
        assert_eq!((color, e.pen.lineweight.unwrap_or(layer.lineweight)), (8, 9), "{} {:?}", layer.name, e.shape);
    }
    let records = written(&d);
    let layers: Vec<[&str; 3]> =
        of(&records, "LAYER").iter().filter(|l| get(l, 2).contains('|')).map(|l| [get(l, 2), get(l, 62).trim(), get(l, 370).trim()]).collect();
    assert_eq!(layers, [["PLAN|WALLS", "8", "9"], ["PLAN|SEATS", "8", "9"]]);

    // Left as it is, everything keeps the look of its file.
    let flat = placed(&[(&linked("PLAN", Link { path: "plan.dwg".into(), ..Link::default() }), DVec2::ZERO)]).flat().into_owned();
    let inks: Vec<(u8, Ink)> = flat.entities.iter().map(|e| (flat.layers[e.layer].color, e.ink)).collect();
    assert_eq!(inks, [(4, Ink::ByLayer), (4, Ink::Index(1)), (2, Ink::ByLayer), (2, Ink::ByLayer)]);
}

#[test]
fn two_files_of_one_name_are_told_apart() {
    let link = |path: &str| Link { path: path.into(), ..Link::default() };
    let (a, b) = (linked("PLAN", link("a/plan.dwg")), linked("plan", link("b/plan.dwg")));
    let records = written(&placed(&[(&a, DVec2::ZERO), (&b, DVec2::ZERO)]));
    let blocks: Vec<(&str, &str)> = of(&records, "BLOCK")[2..].iter().map(|r| (get(r, 2), get(r, 1))).collect();
    assert_eq!(blocks, [("PLAN", r".\a\plan.dwg"), ("plan_2", r".\b\plan.dwg")]);
    let layers: Vec<&str> = of(&records, "LAYER").iter().map(|r| get(r, 2)).filter(|n| n.contains('|')).collect();
    assert_eq!(layers, ["PLAN|WALLS", "PLAN|SEATS", "plan_2|WALLS", "plan_2|SEATS"]);
}

#[test]
fn lines_are_as_thick_as_the_sheet_wants_them() {
    // The plan is made for 1:200 and shown at 1:50: its texts keep their size on the plan, its
    // lines are thin or thick on the paper, as in CAD.
    let d = placed(&[(&linked("PLAN", Link { path: "plan.dwg".into(), ..Link::default() }), DVec2::ZERO)]);
    let flat = d.flat();
    let scales: Vec<Option<f64>> = flat.entities.iter().map(|e| e.scale).collect();
    assert_eq!(scales, [Some(50.0), Some(50.0), Some(50.0), Some(200.0)]);
    let mut svg = Vec::new();
    write_svg(&d, &mut svg).unwrap();
    let svg = String::from_utf8(svg).unwrap();
    // 0.5 mm walls at 1:50.
    assert!(svg.contains(r#"stroke-width="25""#) && !svg.contains(r#"stroke-width="100""#));
}

#[test]
fn layers_that_are_off_hide_only_their_own() {
    let mut d = placed(&[(&linked("PLAN", Link { path: "plan.dwg".into(), ..Link::default() }), DVec2::ZERO)]);
    d.layers[0].off = true;
    // All of the plan lies on layers of its own, so a reference on a layer that is off still shows.
    assert_eq!(d.flat().entities.len(), 4);
    d.layers[0].off = false;
    d.layers[0].frozen = true;
    assert_eq!(d.flat().entities.len(), 0);
    let records = written(&{
        d.layers[0].frozen = false;
        d.layers[0].off = true;
        d
    });
    let zero = of(&records, "LAYER").into_iter().find(|l| get(l, 2) == "0").unwrap();
    assert_eq!((get(zero, 62).trim(), get(zero, 70).trim()), ("-7", "0"));
}

#[test]
fn mirrored_texts_stay_readable_where_they_were() {
    let covers = |scale: DVec2, angle: f64| {
        let mut inside = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let l = inside.layer(Layer::new("T", 7, Linetype::Continuous, 25));
        let at = V(10.0, 5.0);
        inside.push(l, Shape::Text { at, height: 3.0, text: "EXIT".into(), angle: 0.0, align: Align::Left, valign: VAlign::Base });
        let (lo, hi) = inside.bounds().unwrap();
        let insert = Insert { scale, angle, ..Insert::new(Arc::new(Block::new("B", DVec2::ZERO, inside, vec![])), DVec2::ZERO) };
        let m = insert.transform(1.0);
        let corners = [lo, hi, V(lo.x, hi.y), V(hi.x, lo.y)].map(|p| m.transform_point2(p));
        let want = corners.iter().fold((corners[0], corners[0]), |(a, b), p| (a.min(*p), b.max(*p)));
        let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let l = d.layer(Layer::new("0", 7, Linetype::Continuous, 25));
        d.push(l, Shape::Insert(insert));
        let flat = d.flat();
        let got = flat.entities[0].shape.bounds(1.0).unwrap();
        let Shape::Text { angle, .. } = flat.entities[0].shape else { panic!() };
        assert!(got.0.distance(want.0) < 1e-6 && got.1.distance(want.1) < 1e-6, "{scale} {got:?} is not {want:?}");
        angle.cos()
    };
    assert!(covers(V(-1.0, 1.0), 0.0) > 0.99);
    assert!(covers(V(1.0, -1.0), 0.0) > 0.99);
    assert!(covers(V(1.0, 1.0), 0.0) > 0.99);
}

/// A reference to lines every 10 mm from (0, 0) to (100, 100), of which only a part shows.
fn clipped(clip: &[DVec2], insert: impl Fn(Insert) -> Insert) -> Drawing {
    let mut grid = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let l = grid.layer(Layer::new("GRID", 8, Linetype::Continuous, 5));
    for k in 0..=10 {
        let x = 10.0 * f64::from(k);
        grid.push(l, Shape::Line(V(x, 0.0), V(x, 100.0)));
    }
    let block = Arc::new(Block::new("GRID", DVec2::ZERO, grid, vec![]).linked(Link { path: "grid.dwg".into(), ..Link::default() }));
    let mut d = Drawing::default();
    let l = d.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    d.push(l, Shape::Insert(insert(Insert { clip: Some(clip_outline(clip).unwrap()), ..Insert::new(block, V(1000.0, 0.0)) })));
    d
}

fn lines_of(d: &Drawing) -> Vec<(DVec2, DVec2)> {
    d.flat().entities.iter().map(|e| if let Shape::Line(a, b) = e.shape { (a, b) } else { panic!("{:?}", e.shape) }).collect()
}

#[test]
fn only_the_clipped_part_of_a_reference_shows() {
    let d = clipped(&[V(55.0, 20.0), V(15.0, 70.0)], |i| i);
    let lines = lines_of(&d);
    assert_eq!(lines.len(), 4, "20, 30, 40 and 50");
    assert!(lines[0].0.abs_diff_eq(V(1020.0, 20.0), 1e-9) && lines[0].1.abs_diff_eq(V(1020.0, 70.0), 1e-9), "{lines:?}");
    assert_eq!(d.bounds().unwrap(), (V(1015.0, 20.0), V(1055.0, 70.0)));
    // A triangle, twice as big and a quarter turned: (x, y) goes to (1000 - 2y, 2x).
    let d = clipped(&[V(0.0, 0.0), V(100.0, 0.0), V(0.0, 100.0)], |i| Insert { scale: DVec2::splat(2.0), angle: FRAC_PI_2, ..i });
    let lines = lines_of(&d);
    assert_eq!(lines.len(), 10);
    let (a, b) = lines[4];
    assert!(a.abs_diff_eq(V(1000.0, 80.0), 1e-6) && b.abs_diff_eq(V(1000.0 - 2.0 * 60.0, 80.0), 1e-6), "{a} {b}");
}

#[test]
fn a_clip_is_written_as_cad_programs_have_it() {
    let d = clipped(&[V(15.0, 20.0), V(55.0, 70.0)], |i| i);
    let records = written(&d);
    let all = |r: &[(i32, String)], code: i32| -> Vec<String> { r.iter().filter(|p| p.0 == code).map(|p| p.1.trim().to_string()).collect() };
    let insert = of(&records, "INSERT")[0];
    let by_handle = |h: &str| records.iter().find(|r| r[0].1 != "INSERT" && get(r, 5).trim() == h).unwrap();
    let own = by_handle(get(insert, 360).trim());
    assert_eq!((all(own, 3), all(own, 330)), (vec!["ACAD_FILTER".to_string()], all(insert, 5)));
    let filters = by_handle(get(own, 360).trim());
    assert_eq!((all(filters, 3), all(filters, 330)), (vec!["SPATIAL".to_string()], all(own, 5)));
    let filter = by_handle(get(filters, 360).trim());
    assert_eq!(filter[0].1, "SPATIAL_FILTER");
    // The corners on the drawing, and the way back to the block.
    assert_eq!((get(filter, 70).trim(), all(filter, 10), all(filter, 20)), ("2", vec!["1015.0".into(), "1055.0".into()], vec!["20.0".into(), "70.0".into()]));
    let numbers: Vec<f64> = all(filter, 40).iter().map(|v| v.parse().unwrap()).collect();
    let straight = |x: f64| [1.0, 0.0, 0.0, x, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0];
    assert_eq!(numbers, [straight(-1000.0), straight(0.0)].concat());
    assert!(of(&records, "CLASS").iter().any(|c| get(c, 1).trim() == "SPATIAL_FILTER"));
    // A turned rectangle has four corners, and a drawing without clips no such class.
    let turned = written(&clipped(&[V(15.0, 20.0), V(55.0, 70.0)], |i| Insert { angle: 0.3, ..i }));
    assert_eq!(get(of(&turned, "SPATIAL_FILTER")[0], 70).trim(), "4");
    // So has one that is turned until it stands upright on the drawing: with two corners programs
    // disagree on the rectangle.
    let back = glam::DAffine2::from_angle(-0.3);
    let slanted: Vec<_> = [V(15.0, 20.0), V(35.0, 20.0), V(35.0, 40.0), V(15.0, 40.0)].iter().map(|p| back.transform_point2(*p)).collect();
    let upright = written(&clipped(&slanted, |i| Insert { angle: 0.3, ..i }));
    assert_eq!(get(of(&upright, "SPATIAL_FILTER")[0], 70).trim(), "4");
    let plain = written(&placed(&[(&linked("plan", Link { path: "plan.dwg".into(), ..Link::default() }), DVec2::ZERO)]));
    assert!(!plain.iter().any(|r| r.iter().any(|p| p.1.contains("SPATIAL") || p.1.contains("XDICTIONARY"))));
}

#[test]
fn outlines_that_can_not_clip_are_told() {
    for points in [&[V(0.0, 0.0)][..], &[V(0.0, 0.0), V(0.0, 9.0)], &[V(0.0, 0.0), V(9.0, 0.0), V(1.0, 1.0), V(0.0, 9.0)], &[]] {
        let err = clip_outline(points).unwrap_err().to_string();
        assert!(err.contains("opposite corners"), "{err}");
    }
}
