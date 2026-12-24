use std::f64::consts::{FRAC_PI_2, PI};

use super::*;
use crate::Value;
use crate::brep::Brep;
use crate::drawing::text::text_size;
use crate::drawing::write_dxf;

fn tags(names: &[&str], side: TagSide) -> Tags {
    Tags { tags: names.iter().map(|s| s.to_string()).collect(), values: vec![], hidden: vec![], side, height: 2.5 }
}

fn placing(points: &[(f64, f64)]) -> Placing {
    Placing { points: points.iter().map(|&p| p.into()).collect(), ..Placing::default() }
}

/// An L-shaped bracket, no two sides of which look alike: a foot along x, a leg at its left end
/// that is less deep, and a peg near the far right corner.
fn bracket() -> (Equipment, Vec<Source>) {
    let solids = [
        Brep::box_centered(DVec3::new(150.0, 50.0, 10.0), DVec3::new(300.0, 100.0, 20.0)).unwrap(),
        Brep::box_centered(DVec3::new(10.0, 40.0, 110.0), DVec3::new(20.0, 80.0, 180.0)).unwrap(),
        Brep::cylinder(DVec3::new(250.0, 80.0, 20.0), 12.0, 50.0).unwrap(),
    ];
    let sources = solids.into_iter().map(|b| Source::new(&Value::Brep(b), 0.0).unwrap()).collect();
    let equipment = Equipment {
        name: "BRACKET".into(),
        base: DVec3::new(20.0, 30.0, 5.0),
        hidden_lines: false,
        crease_deg: 30.0,
        layer: Layer::new("STEEL", 5, Linetype::Continuous, 35),
        tags: tags(&[], TagSide::Below),
        plot_scale: 10.0,
    };
    (equipment, sources)
}

/// Every point of the lines of a drawing.
fn outline(d: &Drawing) -> Vec<DVec2> {
    d.flat().entities.iter().flat_map(|e| e.shape.outlines(1e-3)).flat_map(|o| o.0).collect()
}

fn corners(points: &[DVec2]) -> [f64; 4] {
    let (lo, hi) = points.iter().map(|&p| (p, p)).reduce(|(a, b), (c, d)| (a.min(c), b.max(d))).unwrap();
    [lo.x, hi.x, lo.y, hi.y].map(|v| (v * 100.0).round() / 100.0)
}

#[test]
fn sides_of_a_model_share_its_base_point_and_none_is_mirrored() {
    let (equipment, sources) = bracket();
    // Across and up from the base point: everything, then what is highest on the page.
    let want = [
        ("top", [-20.0, 280.0, -30.0, 70.0], [-20.0, 280.0]),
        ("front", [-20.0, 280.0, -5.0, 195.0], [-20.0, 0.0]),
        ("side", [-30.0, 70.0, -5.0, 195.0], [-30.0, 50.0]),
        ("right", [-30.0, 70.0, -5.0, 195.0], [-30.0, 50.0]),
        ("left", [-70.0, 30.0, -5.0, 195.0], [-50.0, 30.0]),
        ("back", [-280.0, 20.0, -5.0, 195.0], [0.0, 20.0]),
        // From below with y still up, x runs to the left.
        ("bottom", [-280.0, 20.0, -30.0, 70.0], [-280.0, 20.0]),
    ];
    for (view, all, top) in want {
        let d = equipment.block(&sources, view, None).unwrap();
        let insert = d.as_insert().unwrap();
        assert_eq!(insert.block.name, format!("BRACKET-{}", view.to_uppercase()));
        assert_eq!((insert.at, d.layers[d.entities[0].layer].name.as_str()), (DVec2::ZERO, "STEEL"));
        let points = outline(&d);
        assert_eq!(corners(&points), all, "{view}");
        let high: Vec<DVec2> = points.iter().copied().filter(|p| p.y > all[3] - 1e-6).collect();
        assert_eq!(corners(&high)[..2], top, "{view}");
    }
    // The peg is seen from above, right of the base point and behind it; from below it is hidden.
    let round = |e: &Entity| if let Shape::Circle { center, radius } = e.shape { Some((center, radius)) } else { None };
    for (view, x, hidden_lines) in [("top", 230.0, false), ("bottom", -230.0, true)] {
        let d = Equipment { hidden_lines, ..equipment.clone() }.block(&sources, view, None).unwrap();
        let (center, radius) = d.flat().entities.iter().find_map(round).unwrap();
        assert!(center.distance(DVec2::new(x, 50.0)) < 1e-6 && (radius - 12.0).abs() < 1e-6, "{view}: {center}");
    }

    let named = equipment.block(&sources, "front", Some("_FV")).unwrap();
    assert_eq!(named.as_insert().unwrap().block.name, "BRACKET_FV");
    let err = equipment.block(&sources, "behind", None).unwrap_err().to_string();
    assert!(err.contains("top, front, side"), "{err}");
}

#[test]
fn hidden_lines_go_on_a_layer_of_their_own() {
    let (mut equipment, sources) = bracket();
    equipment.hidden_lines = true;
    let d = equipment.block(&sources, "bottom", None).unwrap();
    let block = &d.as_insert().unwrap().block.drawing;
    let on = |name: &str| block.entities.iter().filter(|e| block.layers[e.layer].name == name).count();
    assert!(on("0") > 0 && on("STEEL-HIDDEN") > 0);
    assert_eq!(on("0") + on("STEEL-HIDDEN"), block.entities.len());
}

#[test]
fn attributes_stand_clear_of_the_lines_on_every_side() {
    let (mut equipment, sources) = bracket();
    for side in [TagSide::Below, TagSide::Above, TagSide::Left, TagSide::Right] {
        let values = ["B-01", "a secret", "L-20"].map(String::from).into();
        equipment.tags = Tags { values, hidden: vec!["PR*".into()], ..tags(&["id", "price", "model no"], side) };
        let d = equipment.block(&sources, "front", None).unwrap();
        let attributes = &d.as_insert().unwrap().block.attributes;
        let names: Vec<_> = attributes.iter().map(|a| (a.tag.as_str(), a.invisible)).collect();
        assert_eq!(names, [("ID", false), ("PRICE", true), ("MODEL_NO", false)]);
        let flat = d.flat();
        let shown = flat.entities.iter().filter(|e| matches!(e.shape, Shape::Text { .. }));
        let texts: Vec<_> = shown.map(|e| e.shape.bounds(e.scale.unwrap()).unwrap()).collect();
        let [x0, x1, y0, y1] = corners(&outline(&d));
        assert_eq!(texts.len(), 2, "the price does not show");
        for (lo, hi) in &texts {
            // At least half a letter away: 2.5 mm letters at 1:10.
            let apart = (x0 - hi.x).max(lo.x - x1).max(y0 - hi.y).max(lo.y - y1);
            assert!(apart > 12.5, "{side:?}: {apart}");
        }
        assert!(texts[0].0.y > texts[1].1.y, "one under another");
    }
}

/// The group codes of every entity of one kind in a DXF file.
fn records(d: &Drawing, kind: &str) -> Vec<Vec<(i32, String)>> {
    let mut out = Vec::new();
    write_dxf(d, &mut out).unwrap();
    let text = String::from_utf8(out).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    let mut found: Vec<Vec<(i32, String)>> = Vec::new();
    let mut inside = false;
    for pair in lines.as_chunks::<2>().0 {
        let code = pair[0].trim().parse().unwrap();
        if code == 0 {
            inside = pair[1] == kind;
            if inside {
                found.push(Vec::new());
            }
        } else if inside {
            found.last_mut().unwrap().push((code, pair[1].to_string()));
        }
    }
    found
}

#[test]
fn attributes_lie_in_dxf_where_they_are_drawn_however_a_block_is_put() {
    let (mut equipment, sources) = bracket();
    let mut host = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let ways = [
        (0.0, 1.0, false),
        (90.0, 1.0, false),
        (180.0, 2.0, false),
        (215.0, 0.5, false),
        (0.0, 1.0, true),
        (90.0, 1.0, true),
        (180.0, 1.5, true),
        (35.0, 3.0, true),
    ];
    for side in [TagSide::Below, TagSide::Left, TagSide::Right] {
        equipment.name = format!("BRACKET {side:?}");
        equipment.tags = Tags { values: vec!["B-01".into(), "L-20".into()], ..tags(&["ID", "MODEL"], side) };
        let block = equipment.block(&sources, "front", None).unwrap();
        let put = Placing {
            points: (0..ways.len()).map(|i| DVec2::new(2000.0 * i as f64, 700.0)).collect(),
            angles_deg: ways.map(|w| w.0).into(),
            scales: ways.map(|w| w.1).into(),
            mirror: ways.map(|w| w.2).into(),
            ..Placing::default()
        };
        host.place_blocks(&[&block], &put).unwrap();
    }
    let flat = host.flat();
    let drawn: Vec<&Entity> = flat.entities.iter().filter(|e| matches!(e.shape, Shape::Text { .. })).collect();
    let written = records(&host, "ATTRIB");
    assert_eq!((drawn.len(), written.len()), (48, 48));
    let mut each = drawn.iter().zip(&written);
    for e in &host.entities {
        let Shape::Insert(insert) = &e.shape else { unreachable!() };
        let m = insert.transform(50.0);
        for def in &insert.block.attributes {
            let (e, r) = each.next().unwrap();
            let Shape::Text { at, height, text, angle, align, valign } = &e.shape else { unreachable!() };
            let get = |code: i32| r.iter().find(|p| p.0 == code).map_or(0.0, |p| p.1.parse::<f64>().unwrap());
            assert_eq!(&r.iter().find(|p| p.0 == 1).unwrap().1, text);
            assert!(DVec2::new(get(11), get(21)).distance(*at) < 1e-6);
            assert!((get(40) - height * e.scale.unwrap()).abs() < 1e-6);
            let off = (get(50) - angle.to_degrees()).rem_euclid(360.0);
            assert!(off.min(360.0 - off) < 1e-6);
            let (column, row) = match (align, valign) {
                (a, VAlign::Top) => (*a as i32, 3.0),
                (a, VAlign::Middle) => (*a as i32, 2.0),
                (a, VAlign::Base) => (*a as i32, 0.0),
            };
            assert_eq!((get(72), get(74)), (f64::from(column), row));
            // Read from below or from the right.
            assert!(*angle > -FRAC_PI_2 - 1e-9 && *angle <= FRAC_PI_2 + 1e-9, "{angle}");

            // Beside the block's lines where the block has it, not on them.
            let middle = |at: DVec2, turn: f64, align: Align, valign: VAlign, size: DVec2| {
                let x = [0.5, 0.0, -0.5][align as usize];
                let y = match valign {
                    VAlign::Top => -0.5,
                    VAlign::Middle => 0.0,
                    VAlign::Base => 0.5,
                };
                at + DVec2::from_angle(turn).rotate(DVec2::new(x, y) * size)
            };
            let size = text_size(insert.value(def)) * def.height * 10.0;
            let want = m.transform_point2(middle(def.at, 0.0, def.align, def.valign, size));
            let got = middle(*at, *angle, *align, *valign, size * insert.scale.y);
            assert!(got.distance(want) < 1e-6, "{got} {want}");
        }
    }
}

fn hook() -> Drawing {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let pen = |name: &str, color| Layer::new(name, color, Linetype::Continuous, 25);
    let (body, zero) = (d.layer(pen("BODY", 1)), d.layer(pen("0", 7)));
    d.push(body, Shape::Line(DVec2::new(10.0, 10.0), DVec2::new(50.0, 10.0)));
    d.push(zero, Shape::Line(DVec2::new(50.0, 10.0), DVec2::new(50.0, 30.0)));
    d
}

#[test]
fn any_drawing_becomes_a_block_with_the_base_point_asked_for() {
    let none = tags(&[], TagSide::Below);
    for (base, at) in [
        (BasePoint::Keep, (0.0, 0.0)),
        (BasePoint::Center, (30.0, 20.0)),
        (BasePoint::Bottom, (30.0, 10.0)),
        (BasePoint::LowerLeft, (10.0, 10.0)),
        (BasePoint::At(DVec2::new(7.0, 8.0)), (7.0, 8.0)),
    ] {
        let block = hook().to_block("HOOK", base, &none, 0.0).unwrap();
        assert_eq!(block.as_insert().unwrap().block.base, DVec2::from(at));
        let start = outline(&block)[0];
        assert!((start - (DVec2::new(10.0, 10.0) - DVec2::from(at))).length() < 1e-12);
    }
    let err = |r: Result<Drawing>| r.unwrap_err().to_string();
    assert!(err(hook().to_block(" ", BasePoint::Keep, &none, 0.0)).contains("needs a `name`"));
    assert!(err(Drawing::default().to_block("X", BasePoint::Keep, &none, 0.0)).contains("would be empty"));
    assert!(err(hook().to_block("X", BasePoint::Keep, &tags(&["ID", "id"], TagSide::Below), 0.0)).contains("ID twice"));
}

#[test]
fn a_block_is_reused_as_it_is_and_written_once() {
    let block = hook().to_block("HOOK", BasePoint::Keep, &tags(&["ID"], TagSide::Below), 0.0).unwrap();
    let block = &block.as_insert().unwrap().block;
    let same = Reuse { name: None, base: BasePoint::Keep, angle_deg: 90.0, scale: 25.4, layer: Some("AV".into()) };
    let d = same.apply(block, &zero()).unwrap();
    let insert = d.as_insert().unwrap();
    assert!(Arc::ptr_eq(&insert.block, block), "nothing is copied");
    assert_eq!((insert.scale, insert.angle, d.layers[0].name.as_str()), (DVec2::splat(25.4), FRAC_PI_2, "AV"));
    let other = Reuse { name: Some("HOOK 2".into()), base: BasePoint::LowerLeft, ..same }.apply(block, &zero()).unwrap();
    let other = &other.as_insert().unwrap().block;
    assert_eq!((other.name.as_str(), other.base), ("HOOK 2", DVec2::splat(10.0)));
    assert_eq!((&other.drawing, &other.attributes), (&block.drawing, &block.attributes));

    let mut host = Drawing { plot_scale: 1.0, ..Drawing::default() };
    host.place_blocks(&[&d], &placing(&[(0.0, 0.0), (900.0, 0.0), (0.0, 900.0)])).unwrap();
    let blocks = records(&host, "BLOCK");
    let mut names: Vec<&str> = blocks.iter().map(|b| b.iter().find(|p| p.0 == 2).unwrap().1.as_str()).collect();
    names.retain(|n| !n.starts_with('*'));
    assert_eq!((names, records(&host, "INSERT").len()), (vec!["HOOK"], 3));
}

#[test]
fn blocks_are_mirrored_then_turned_then_put_in_place() {
    let block = hook().to_block("HOOK", BasePoint::Keep, &tags(&[], TagSide::Below), 0.0).unwrap();
    // One that is turned by 30 degrees and twice as big already.
    let turned = Reuse { name: None, base: BasePoint::Keep, angle_deg: 30.0, scale: 2.0, layer: None };
    let turned = turned.apply(&block.as_insert().unwrap().block, &zero()).unwrap();
    let mut host = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let put = Placing {
        angles_deg: vec![70.0],
        scales: vec![1.5],
        mirror: vec![true],
        layer: Some("RIG".into()),
        ..placing(&[(100.0, -40.0)])
    };
    host.place_blocks(&[&turned], &put).unwrap();
    let want: Vec<DVec2> = outline(&hook())
        .into_iter()
        .map(|p| DVec2::from_angle(PI / 6.0).rotate(p * 2.0) * DVec2::new(-1.0, 1.0) * 1.5)
        .map(|p| DVec2::new(100.0, -40.0) + DVec2::from_angle(70f64.to_radians()).rotate(p))
        .collect();
    let got = outline(&host);
    assert!(got.len() == want.len() && got.iter().zip(&want).all(|(a, b)| a.distance(*b) < 1e-9), "{got:?} {want:?}");
    let flat = host.flat();
    let layers: Vec<&str> = flat.entities.iter().map(|e| flat.layers[e.layer].name.as_str()).collect();
    assert_eq!(layers, ["BODY", "RIG"], "only what lies on layer 0 takes the layer of the insert");
}

#[test]
fn values_are_read_by_tag() {
    let block = hook().to_block("HOOK", BasePoint::Keep, &tags(&["ID", "MODEL", "NOTE"], TagSide::Below), 0.0).unwrap();
    let block = &block.as_insert().unwrap().block;
    let read = |line: &str| {
        read_values(line, block).map(|v| v.into_iter().map(|(t, v)| format!("{t}:{v}")).collect::<Vec<_>>())
    };
    assert_eq!(read("SP-01").unwrap(), ["ID:SP-01"]);
    assert_eq!(read("id = SP-01; Model=X12").unwrap(), ["ID:SP-01", "MODEL:X12"]);
    assert_eq!(read("SP-01; NOTE=a; b; ").unwrap(), ["ID:SP-01", "NOTE:a; b"]);
    assert_eq!(read("NOTE=1 = one").unwrap(), ["NOTE:1 = one"]);
    assert!(read("").unwrap().is_empty());
    let err = read("COLOUR=red").unwrap_err().to_string();
    assert!(err.contains("no attribute 'COLOUR'; it has ID, MODEL, NOTE"), "{err}");

    let d = Drawing::of_block(Arc::clone(block));
    let two = placing(&[(0.0, 0.0), (900.0, 0.0)]);
    let fails = |put: Placing, d: &Drawing| Drawing::default().place_blocks(&[d], &put).unwrap_err().to_string();
    assert!(fails(Placing { values: vec!["A".into(); 3], ..two.clone() }, &d).contains("3 lines of `values` for 2 point(s)"));
    assert!(fails(Placing { scales: vec![-1.0], ..two.clone() }, &d).contains("use `mirror`"));
    assert!(fails(two, &hook()).contains("`drawing_block`"));
}
