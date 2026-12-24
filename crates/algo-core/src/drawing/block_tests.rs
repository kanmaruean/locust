use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_4, TAU};
use std::sync::Arc;

use glam::{DAffine2, DVec2};

use super::*;

fn dxf(d: &Drawing) -> String {
    let mut out = Vec::new();
    write_dxf(d, &mut out).unwrap();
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

fn value<'a>(record: &[(&str, &'a str)], code: &str) -> &'a str {
    record.iter().find(|p| p.0 == code).map_or("", |p| p.1)
}

fn bulged() -> Path {
    Path { vertices: vec![(DVec2::ZERO, 0.0), (DVec2::new(40.0, 0.0), 0.5), (DVec2::new(40.0, 30.0), -0.2)], closed: true }
}

/// A lamp 40 wide on layers of its own, one line on layer 0, with a name under it.
fn lamp() -> Arc<Block> {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let (body, zero) = (d.layer(Layer::new("BODY", 1, Linetype::Continuous, 25)), d.layer(Layer::new("0", 7, Linetype::Continuous, 25)));
    d.push(body, Shape::Circle { center: DVec2::new(20.0, 0.0), radius: 20.0 });
    d.push(zero, Shape::Line(DVec2::ZERO, DVec2::new(40.0, 0.0)));
    let name = AttributeDef { default: "L-?".into(), prompt: "Name".into(), ..AttributeDef::new("name", DVec2::new(20.0, -30.0), 5.0) };
    Arc::new(Block::new("LAMP", DVec2::new(20.0, 0.0), d, vec![name]))
}

fn put(block: &Arc<Block>, at: DVec2) -> Drawing {
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let l = d.layer(Layer::new("LIGHTS", 3, Linetype::Continuous, 25));
    d.push(l, Shape::Insert(Insert::new(Arc::clone(block), at)));
    d
}

#[test]
fn transformed_shapes_are_the_transform_of_their_points() {
    let shapes = [
        Shape::Line(DVec2::new(1.0, 2.0), DVec2::new(30.0, -4.0)),
        Shape::Circle { center: DVec2::new(5.0, 6.0), radius: 12.0 },
        Shape::Arc { center: DVec2::new(5.0, 6.0), radius: 12.0, start: 0.3, end: 4.1 },
        Shape::Ellipse { center: DVec2::new(-3.0, 1.0), major: DVec2::new(9.0, 4.0), ratio: 0.4, start: 0.0, end: TAU },
        Shape::Ellipse { center: DVec2::new(-3.0, 1.0), major: DVec2::new(9.0, 4.0), ratio: 0.4, start: 5.9, end: 8.3 },
        Shape::Path(bulged()),
        Shape::Solid([DVec2::ZERO, DVec2::X * 5.0, DVec2::Y * 3.0]),
    ];
    let moves = [
        DAffine2::from_scale_angle_translation(DVec2::splat(2.5), 0.7, DVec2::new(100.0, -20.0)),
        DAffine2::from_scale_angle_translation(DVec2::new(-1.0, 1.0), 2.0, DVec2::new(3.0, 4.0)),
        DAffine2::from_scale_angle_translation(DVec2::new(3.0, 0.5), 1.1, DVec2::new(-7.0, 9.0)),
        DAffine2::from_scale_angle_translation(DVec2::new(2.0, -0.7), -0.4, DVec2::ZERO),
    ];
    for s in &shapes {
        for m in &moves {
            let got = s.transformed(m, 1e-5).outlines(1e-6);
            let want: Vec<(Vec<DVec2>, bool)> = s
                .outlines(1e-7)
                .into_iter()
                .map(|(p, c)| (p.into_iter().map(|p| m.transform_point2(p)).collect(), c))
                .collect();
            assert_eq!(got.len(), want.len());
            for ((a, closed), (b, _)) in got.iter().zip(&want) {
                let length = |p: &[DVec2]| {
                    p.windows(2).map(|w| w[0].distance(w[1])).sum::<f64>() + if *closed { p[0].distance(p[p.len() - 1]) } else { 0.0 }
                };
                assert!((length(a) - length(b)).abs() < 1e-3 * length(b), "{s:?} by {m:?}: {} is not {}", length(a), length(b));
                if !closed {
                    let ends = |p: &[DVec2]| (p[0], p[p.len() - 1]);
                    let ((a0, a1), (b0, b1)) = (ends(a), ends(b));
                    let same = |p: DVec2, q: DVec2| p.distance(q) < 1e-6;
                    assert!((same(a0, b0) && same(a1, b1)) || (same(a0, b1) && same(a1, b0)), "{s:?} by {m:?}");
                }
                let nearest = |p: &DVec2| b.iter().map(|q| p.distance(*q)).fold(f64::INFINITY, f64::min);
                assert!(a.iter().map(nearest).fold(0.0, f64::max) < 0.5, "{s:?} by {m:?}");
            }
        }
    }
}

#[test]
fn inserts_show_their_block_moved_turned_and_on_the_right_layers() {
    let mut d = put(&lamp(), DVec2::new(1000.0, 500.0));
    let Shape::Insert(i) = &mut d.entities[0].shape else { panic!() };
    (i.scale, i.angle, i.values) = (DVec2::splat(2.0), FRAC_PI_2, vec![("NAME".into(), "L-07".into())]);
    let flat = d.flat();
    let names: Vec<&str> = flat.entities.iter().map(|e| flat.layers[e.layer].name.as_str()).collect();
    assert_eq!(names, ["BODY", "LIGHTS", "BODY"], "layer 0 takes the insert's layer");
    assert!(matches!(flat.entities[0].shape, Shape::Circle { center, radius } if center.distance(DVec2::new(1000.0, 500.0)) < 1e-9 && (radius - 40.0).abs() < 1e-9));
    assert!(matches!(flat.entities[1].shape, Shape::Line(a, b) if a.distance(DVec2::new(1000.0, 460.0)) < 1e-9 && b.distance(DVec2::new(1000.0, 540.0)) < 1e-9));
    let Shape::Text { at, height, text, angle, .. } = &flat.entities[2].shape else { panic!() };
    assert_eq!((text.as_str(), *height, flat.entities[2].scale), ("L-07", 5.0, Some(2.0)));
    assert!(at.distance(DVec2::new(1060.0, 500.0)) < 1e-9 && (angle - FRAC_PI_2).abs() < 1e-9);
    let (lo, hi) = d.bounds().unwrap();
    assert!(lo.distance(DVec2::new(960.0, 460.0)) < 1e-9 && hi.x >= 1060.0 - 1e-9 && hi.y > 540.0 - 1e-9, "{lo} {hi}");
}

#[test]
fn attributes_that_share_a_tag_have_values_of_their_own() {
    let mut mark = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let l = mark.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    mark.push(l, Shape::Circle { center: DVec2::ZERO, radius: 9.0 });
    let line = |tag: &str, y: f64| AttributeDef { default: "<SCALE>".into(), ..AttributeDef::new(tag, DVec2::new(0.0, y), 2.5) };
    let mark = Arc::new(Block::new("ROOM", DVec2::ZERO, mark, vec![line("NAME", 5.0), line("NO", 0.0), line("NAME", -5.0)]));
    let says = |values: &[(&str, &str)]| {
        let mut d = put(&mark, DVec2::ZERO);
        let Shape::Insert(i) = &mut d.entities[0].shape else { panic!() };
        i.values = values.iter().map(|(t, v)| (t.to_string(), v.to_string())).collect();
        let flat = d.flat();
        let shown = flat.entities.iter().filter_map(|e| if let Shape::Text { text, .. } = &e.shape { Some(text.clone()) } else { None });
        let shown: Vec<String> = shown.collect();
        let all = records(&dxf(&d)).iter().filter(|r| r[0].1 == "ATTRIB").map(|r| value(r, "1").to_string()).collect::<Vec<_>>();
        assert_eq!(all, shown);
        shown
    };
    assert_eq!(says(&[("NO", "7"), ("NAME", "Green"), ("name", "room")]), ["Green", "7", "room"]);
    assert_eq!(says(&[("NAME", "Store")]), ["Store", "<SCALE>", "Store"]);

    // The same written as people do, and on a sheet, whose scale goes in where a text asks for it.
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let values = vec!["NAME=Green; NO=7; NAME=room".to_string()];
    d.place_blocks(&[&Drawing::of_block(Arc::clone(&mark))], &Placing { points: vec![DVec2::ZERO], values, ..Placing::default() }).unwrap();
    let Shape::Insert(i) = &d.entities[0].shape else { panic!() };
    let all = |i: &Insert| i.block.attributes.iter().map(|a| i.value(a).to_string()).collect::<Vec<_>>();
    assert_eq!(all(i), ["Green", "7", "room"]);
    let mut shape = Shape::Insert(Insert { values: vec![("NAME".into(), "At".into()), ("NAME".into(), "<SCALE>".into())], ..i.clone() });
    layouts::fill_in(&mut shape, &[("<SCALE>", "1:50")]);
    let Shape::Insert(i) = &shape else { panic!() };
    assert_eq!(all(i), ["At", "1:50", "1:50"]);
}

#[test]
fn symbols_keep_their_size_on_paper() {
    let mut d = put(&lamp(), DVec2::ZERO);
    let Shape::Insert(i) = &mut d.entities[0].shape else { panic!() };
    i.on_paper = true;
    let radius = |d: &Drawing| match d.flat().entities[0].shape {
        Shape::Circle { radius, .. } => radius,
        _ => panic!(),
    };
    assert_eq!(radius(&d), 20.0 * 50.0);
    d.plot_scale = 10.0;
    assert_eq!(radius(&d), 20.0 * 10.0);
    assert!(records(&dxf(&d)).iter().any(|r| r[0].1 == "INSERT" && value(r, "41") == "10.0"));
}

#[test]
fn dxf_has_blocks_once_with_attributes_and_nested_ones() {
    let lamp = lamp();
    let mut rig = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let l = rig.layer(Layer::new("TRUSS", 5, Linetype::Continuous, 35));
    for x in [0.0, 100.0, 200.0] {
        rig.push(l, Shape::Insert(Insert::new(Arc::clone(&lamp), DVec2::new(x, 0.0))));
    }
    rig.push(l, Shape::Fill(Fill::solid(vec![bulged()])));
    let rig = Arc::new(Block::new("RIG", DVec2::ZERO, rig, vec![]));
    let mut d = put(&rig, DVec2::ZERO);
    d.push(0, Shape::Insert(Insert { angle: FRAC_PI_3, ..Insert::new(Arc::clone(&rig), DVec2::new(0.0, 900.0)) }));
    // The same block made twice is one block; another with its name gets a name of its own.
    d.push(0, Shape::Insert(Insert::new(Arc::new((*lamp).clone()), DVec2::ZERO)));
    d.push(0, Shape::Insert(Insert::new(Arc::new(Block::new("Lamp", DVec2::ZERO, lamp.drawing.clone(), vec![])), DVec2::ZERO)));
    let text = dxf(&d);
    let records = records(&text);
    let blocks: Vec<(&str, &str)> =
        records.iter().filter(|r| r[0].1 == "BLOCK").map(|r| (value(r, "2"), value(r, "70"))).collect();
    assert_eq!(blocks, [("*Model_Space", "0"), ("*Paper_Space", "0"), ("LAMP", "2"), ("RIG", "0"), ("Lamp_2", "0")]);
    let count = |kind: &str| records.iter().filter(|r| r[0].1 == kind).count();
    assert_eq!((count("INSERT"), count("ATTDEF"), count("ATTRIB"), count("SEQEND")), (7, 1, 4, 4));
    // Every handle is used once, and all lie under the next free one.
    let mut handles: Vec<u32> = records
        .iter()
        .flat_map(|r| r.iter().filter(|p| p.0 == "5" || (p.0 == "105" && r[0].1 == "DIMSTYLE")))
        .filter_map(|p| u32::from_str_radix(p.1, 16).ok())
        .collect();
    let seed = u32::from_str_radix(value(&records.concat(), "5"), 16).unwrap();
    let all = handles.len();
    handles.sort_unstable();
    handles.dedup();
    // The seed itself is a group 5 of the header.
    assert_eq!((handles.len(), *handles.last().unwrap()), (all, seed));
}

#[test]
fn external_references_name_their_file_and_layers_only() {
    let mut plan = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let walls = plan.layer(Layer::new("WALLS", 7, Linetype::Continuous, 50));
    plan.push(walls, Shape::Line(DVec2::ZERO, DVec2::X * 9000.0));
    plan.push(walls, Shape::Insert(Insert::new(lamp(), DVec2::ZERO)));
    let plan = Block::new("PLAN", DVec2::ZERO, plan, vec![]).linked(Link { path: "xref/plan.dwg".into(), ..Link::default() });
    let d = put(&Arc::new(plan), DVec2::ZERO);
    let flat = d.flat();
    let names: Vec<&str> = flat.layers.iter().map(|l| l.name.as_str()).collect();
    assert_eq!(names, ["LIGHTS", "PLAN|WALLS", "PLAN|BODY"]);
    let text = dxf(&d);
    let records = records(&text);
    let block = records.iter().find(|r| r[0].1 == "BLOCK" && value(r, "2") == "PLAN").unwrap();
    assert_eq!((value(block, "70"), value(block, "1")), ("4", r".\xref\plan.dwg"));
    let layers: Vec<(&str, &str)> =
        records.iter().filter(|r| r[0].1 == "LAYER").map(|r| (value(r, "2"), value(r, "70"))).collect();
    assert_eq!(layers, [("0", "0"), ("LIGHTS", "0"), ("PLAN|WALLS", "16"), ("PLAN|BODY", "16")]);
    assert!(!text.contains("LAMP") && !records.iter().any(|r| r[0].1 == "LINE"), "what the file holds stays in it");
}

#[test]
fn views_for_other_scales_keep_their_text_size() {
    let style = DimStyle { ends: Ends::Arrow, decimals: 0, text_height: 2.5, cad: None };
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let l = d.layer(Layer::new("DIM", 1, Linetype::Continuous, 18));
    let size = |line: f64| {
        Shape::Dimension(Dimension::Linear {
            stations: vec![DVec2::ZERO, DVec2::X * 4000.0],
            dir: DVec2::X,
            line: DVec2::Y * line,
            out: DVec2::Y * 10.0,
            times: 1.0,
            texts: vec![],
            style,
        })
    };
    d.push(l, size(0.0));
    d.entities.push(Entity { scale: Some(200.0), ..Entity::new(l, size(9000.0)) });
    let text = dxf(&d);
    let styles: Vec<(&str, &str)> = records(&text)
        .iter()
        .filter(|r| r[0].1 == "DIMSTYLE")
        .map(|r| (value(r, "2"), value(r, "40")))
        .collect();
    assert_eq!(styles[1..], [("LOCUST-ARROW-0-2_5MM", "50.0"), ("LOCUST-ARROW-0-2_5MM-AT200", "200.0")]);
    let (_, hi) = d.bounds().unwrap();
    assert!(hi.y > 9000.0 + 12.0 * 200.0);
}

#[test]
fn patterns_keep_step_inside_their_region() {
    let square = |side: f64| Path { vertices: [(0.0, 0.0), (side, 0.0), (side, side), (0.0, side)].map(|(x, y)| (DVec2::new(x, y), 0.0)).to_vec(), closed: true };
    // Bricks: every other row starts half a brick on.
    let line = PatternLine { angle: 0.0, base: DVec2::new(0.0, 1.0), step: DVec2::new(5.0, 2.0), dashes: vec![6.0, -4.0] };
    let fill = Fill { name: "BRICK".into(), loops: vec![square(20.0)], lines: vec![line], size: None };
    let dashes = fill.pattern(1e-3);
    assert_eq!(dashes.iter().filter(|d| d.0.y == 1.0).map(|d| (d.0.x, d.1.x)).collect::<Vec<_>>(), [(0.0, 6.0), (10.0, 16.0)]);
    assert_eq!(dashes.iter().filter(|d| d.0.y == 3.0).map(|d| (d.0.x, d.1.x)).collect::<Vec<_>>(), [(0.0, 1.0), (5.0, 11.0), (15.0, 20.0)]);
    let turned = Shape::Fill(fill).transformed(&DAffine2::from_angle(FRAC_PI_4), 1e-3);
    let Shape::Fill(turned) = turned else { panic!() };
    let length = |d: &[(DVec2, DVec2)]| d.iter().map(|(a, b)| a.distance(*b)).sum::<f64>();
    assert!((length(&turned.pattern(1e-3)) - length(&dashes)).abs() < 1e-6);
}

#[test]
fn frozen_layers_and_names_with_stars() {
    let mut d = put(&lamp(), DVec2::ZERO);
    let l = d.layer(Layer { frozen: true, ..Layer::new("HIDE", 7, Linetype::Continuous, 25) });
    d.push(l, Shape::Line(DVec2::ZERO, DVec2::X));
    assert_eq!(d.flat().entities.len(), 3);
    for (pattern, name, hit) in [
        ("PLAN|*", "plan|walls", true),
        ("PLAN|*", "PLAN", false),
        ("*-TEXT", "A-TEXT", true),
        ("*-TEXT", "A-TEXTS", false),
        ("A*B*C", "aXbYc", true),
        ("A*B*C", "AXC", false),
        ("*", "anything", true),
        ("DIM", "DIM", true),
        ("DIM", "DIMS", false),
    ] {
        assert_eq!(matches_name(pattern, name), hit, "{pattern} {name}");
    }
}

#[test]
fn colour_indices_are_the_ones_cad_programs_show() {
    for (index, rgb) in [(1, [255, 0, 0]), (8, [128; 3]), (11, [255, 127, 127]), (22, [165, 41, 0]), (150, [0, 127, 255]), (250, [51; 3])] {
        assert_eq!(index_rgb(index), rgb, "{index}");
        assert_eq!(nearest_index(rgb), index, "{index}");
    }
    assert_eq!((nearest_index([0; 3]), nearest_index([254, 2, 1])), (7, 1));
    // White hides what is behind it on paper: 7 would be black there.
    assert_eq!([[255; 3], [240, 245, 250], [12; 3]].map(nearest_index), [255, 255, 7]);
}
