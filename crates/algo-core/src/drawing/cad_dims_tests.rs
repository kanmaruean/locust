//! Dimensions in a made-up office's style: laid out by its variables, and written and read back.

use std::collections::BTreeMap;
use std::sync::Arc;

use glam::{DVec2, DVec3};

use super::*;

/// The architectural tick as CAD programs have it: a wide line across.
fn tick(name: &str) -> Arc<Block> {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let on = d.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    let corner = |x: f64| Corner { at: DVec2::splat(x), widths: [0.15; 2], bulge: 0.0 };
    let line = Shape::Wide(Box::new(WidePath { corners: vec![corner(-0.5), corner(0.5)], closed: false }));
    d.entities.push(Entity { ink: Ink::ByBlock, pen: Pen { lineweight: Some(5), ..Pen::default() }, ..Entity::new(on, line) });
    Arc::new(Block::new(name, DVec2::ZERO, d, Vec::new()))
}

fn office(more: &[(u16, f64)]) -> CadStyle {
    let text = TextStyle {
        name: "HERON TEXT".into(),
        font: "arial.ttf".into(),
        family: Some(("Arial".into(), 34)),
        width: 1.0,
        ..TextStyle::default()
    };
    let mut values: BTreeMap<u16, f64> = [
        (40, 30.0), (41, 2.0), (42, 1.5), (43, 1.5), (44, 1.5), (46, 1.5), (140, 2.5), (147, 1.0), (73, 0.0), (74, 0.0), (77, 1.0), (78, 12.0),
        (172, 1.0), (174, 1.0), (176, 1.0), (177, 256.0), (178, 0.0), (271, 1.0), (278, 46.0), (279, 2.0), (371, 30.0), (372, -1.0),
    ]
    .into();
    values.extend(more.iter().copied());
    CadStyle {
        name: "HERON 1-60".into(),
        values,
        post: "MM".into(),
        heads: [(342, tick("_ArchTick"))].into(),
        text: Some(Arc::new(text)),
        letters: Letters { font: Font::named("Arial").unwrap(), ..Letters::default() },
        ..CadStyle::default()
    }
}

/// A chain through x 0, 7200 and 7400 on y 0, its line at y 600, on a drawing at 1:60.
fn chain(style: &CadStyle, to_plot: bool) -> Drawing {
    let mut d = Drawing { plot_scale: 60.0, ..Drawing::default() };
    let on = d.layer(Layer::new("WALLS", 7, Linetype::Continuous, 13));
    d.push(on, Shape::Line(DVec2::ZERO, DVec2::new(7400.0, 0.0)));
    d.add_linear(&LinearSpec {
        points: [0.0, 7200.0, 7400.0].map(|x| DVec3::new(x, 0.0, 0.0)).to_vec(),
        along: Along::Horizontal,
        side: Side::Above,
        sizes: Sizes::Chain,
        offset: 10.0,
        at: None,
        texts: Vec::new(),
        style: DimStyle::from_cad(style, to_plot).unwrap(),
    })
    .unwrap();
    d
}

/// Lines, inserts and texts of each dimension: ends, places with size and angle, and what is said.
type Seen = (Vec<[f64; 4]>, Vec<[f64; 3]>, Vec<(String, f64, [f64; 2])>);

fn drawn(d: &Drawing) -> Vec<Seen> {
    let round = |x: f64| (x * 1e6).round() / 1e6 + 0.0;
    let Some(Shape::Dimension(dim)) = d.entities.iter().map(|e| &e.shape).find(|s| matches!(s, Shape::Dimension(_))) else { panic!("no dimension") };
    dim.drawn(d.plot_scale, Letters::default())
        .iter()
        .map(|one| {
            let mut seen: Seen = Default::default();
            for part in &one.parts {
                match part {
                    Shape::Line(a, b) => seen.0.push([a.x, a.y, b.x, b.y].map(round)),
                    Shape::Insert(i) => seen.1.push([i.at.x, i.scale.x, i.angle.to_degrees()].map(round)),
                    Shape::Text { at, height, text, .. } => seen.2.push((text.clone(), round(height * d.plot_scale), [at.x, at.y].map(round))),
                    _ => {}
                }
            }
            seen
        })
        .collect()
}

#[test]
fn a_dimension_is_laid_out_by_the_variables_of_its_style() {
    let all = drawn(&chain(&office(&[]), false));
    // Extension lines 1.5 x 30 off the points and past the line, which runs as far past the ticks.
    assert_eq!(all[0].0, [[0.0, 45.0, 0.0, 645.0], [7200.0, 45.0, 7200.0, 645.0], [-45.0, 600.0, 7245.0, 600.0]]);
    assert_eq!(all[0].1, [[0.0, 60.0, 180.0], [7200.0, 60.0, 0.0]]);
    assert_eq!(all[0].2, [("7200MM".to_string(), 75.0, [3600.0, 667.5])]);
    // Without room the line only goes on by a tick's length, and the text stays.
    assert_eq!(all[1].0[2], [7140.0, 600.0, 7460.0, 600.0]);
    assert_eq!(all[1].2, [("200MM".to_string(), 75.0, [7300.0, 667.5])]);
    // Sized for the plot scale, everything on it is twice as big.
    let plot = drawn(&chain(&office(&[]), true));
    assert_eq!((plot[0].0[0], plot[0].1[0]), ([0.0, 90.0, 0.0, 690.0], [0.0, 120.0, 180.0]));
    assert_eq!(plot[0].2[0].1, 150.0);
}

#[test]
fn texts_and_lines_follow_where_the_style_says() {
    // On the line, which stops for it.
    let on = &drawn(&chain(&office(&[(77, 0.0)]), false))[0];
    assert_eq!((on.0.len(), on.2[0].2), (4, [3600.0, 600.0]));
    assert!(on.0[2][2] < 3600.0 - 100.0 && on.0[3][0] > 3600.0 + 100.0, "{on:?}");
    // The usual arrows, where the line stops, and below the line.
    let plain = CadStyle { heads: BTreeMap::new(), ..office(&[(77, 4.0), (75, 1.0)]) };
    let below = &drawn(&chain(&plain, false))[0];
    assert_eq!(below.0, [[7200.0, 45.0, 7200.0, 645.0], [60.0, 600.0, 7140.0, 600.0]]);
    assert_eq!(below.2[0].2, [3600.0, 532.5]);
    // Not forced between the lines, the text of the small one goes over it, or past the end.
    for (moved, at) in [(2.0, [7300.0, 780.0]), (0.0, [7460.0 + 30.0, 667.5])] {
        let free = &drawn(&chain(&office(&[(174, 0.0), (279, moved)]), false))[1].2[0].2;
        assert!((free[1] - at[1]).abs() < 1e-6 && free[0] >= at[0], "{free:?}");
    }
    // Extension lines of one length.
    let short = &drawn(&chain(&office(&[(290, 1.0), (49, 5.0)]), false))[0];
    assert_eq!(short.0[0], [0.0, 450.0, 0.0, 645.0]);
}

#[test]
fn round_sizes_have_a_line_inside_the_circle_where_the_style_wants_it() {
    let lines = |style: &CadStyle, diameter: bool| {
        let cad = DimStyle::from_cad(style, false).unwrap().cad.unwrap();
        let one = cad_dims::round(DVec2::ZERO, 1200.0, diameter, DVec2::X, 1500.0, "", cad, 60.0);
        let line = |s: &Shape| if let Shape::Line(a, b) = s { Some([a.x, b.x].map(f64::round)) } else { None };
        (one.parts.iter().filter_map(line).collect::<Vec<_>>(), one.parts.iter().filter(|s| matches!(s, Shape::Insert(_))).count())
    };
    let (across, ticks) = lines(&office(&[]), true);
    assert_eq!((across.len(), across[0], across[1][0], ticks), (2, [-1200.0, 1200.0], 1200.0, 2));
    let (out, ticks) = lines(&office(&[]), false);
    assert_eq!((out[0], out[1][0], ticks), ([0.0, 1200.0], 1200.0, 1));
    let (only, ticks) = lines(&office(&[(172, 0.0)]), true);
    assert_eq!((only.len(), only[0][0], ticks), (1, 1200.0, 1));
}

#[test]
fn numbers_are_written_as_the_style_has_them() {
    let s = office(&[]);
    assert_eq!([s.length(7200.0, ""), s.length(0.52, "R"), s.length(12.0, "Ø")], ["7200MM", "R.5MM", "Ø12MM"]);
    let s = CadStyle { post: "~<> mm".into(), ..office(&[(78, 0.0), (278, 44.0), (144, 0.1), (45, 0.5)]) };
    assert_eq!([s.length(7206.0, ""), s.length(12.0, "R")], ["~720,5 mm", "~1,0 mm"]);
    assert_eq!(office(&[(179, 2.0), (79, 2.0)]).angle(22.5), "22.5°");
}

#[test]
fn the_style_goes_into_the_file_and_comes_back_the_same() {
    let mut style = office(&[]);
    style.kinds.insert(0, CadStyle { name: "HERON 1-60$0".into(), kinds: BTreeMap::new(), ..office(&[(46, 0.0)]) });
    let d = chain(&style, false);
    let mut out = Vec::new();
    write_dxf(&d, &mut out).unwrap();
    let back = read_dxf(&out).unwrap().drawing.dim_styles;
    let read = CadStyle::named(&back, "heron 1-60").unwrap();
    // What is seen here is the same; the file has the arrow, the text style and all values by name.
    assert_eq!((&read.name, &read.values, &read.post, &read.text, &read.letters), (&style.name, &style.values, &style.post, &style.text, &style.letters));
    assert_eq!(read.kinds[&0].values, style.kinds[&0].values);
    assert_eq!((&read.heads[&342].name, &read.heads[&342].drawing.entities), (&style.heads[&342].name, &style.heads[&342].drawing.entities));
    let text = String::from_utf8(out).unwrap().replace("\r\n", "\n");
    assert_eq!(text.matches("\n  2\n_ArchTick\n").count(), 2 + 4, "its record, its block, and four inserts");
    assert!(text.contains("$DIMSTYLE\n  2\nHERON 1-60\n") && text.contains("\\A1;7200MM"));
    // An office's own `Standard` is the only one of that name.
    let mut out = Vec::new();
    write_dxf(&chain(&CadStyle { name: "Standard".into(), ..office(&[]) }, true), &mut out).unwrap();
    let text = String::from_utf8(out).unwrap().replace("\r\n", "\n");
    assert_eq!(text.matches("AcDbDimStyleTableRecord\n  2\nStandard").count(), 1);
    // Sized otherwise than its style, it says so.
    assert_eq!(text.matches("\nDSTYLE\n1002\n{\n1070\n40\n1040\n60.0\n1002\n}\n").count(), 2);
}

#[test]
fn colours_weights_and_ticks_show_in_flat_drawings() {
    let d = chain(&office(&[]), false);
    let flat = d.flat();
    assert!(flat.entities.iter().all(|e| !matches!(e.shape, Shape::Dimension(_) | Shape::Insert(_))));
    let texts: Vec<&Entity> = flat.entities.iter().filter(|e| matches!(e.shape, Shape::Text { .. })).collect();
    assert!(texts.iter().all(|e| flat.letters_of(e).font.map(|f| f.name()) == Some("Arial")));
    let red = |weight: u16| flat.entities.iter().filter(|e| e.ink == Ink::Index(1) && e.pen.lineweight == Some(weight)).count();
    // The dimension lines, and the ticks with a weight of their own.
    assert_eq!(red(30), 2);
    assert!(red(5) >= 4, "{}", red(5));
    // On a drawing made smaller, as sheets of several views do, sizes on it get smaller with it.
    let Some(e) = d.entities.iter().find(|e| matches!(e.shape, Shape::Dimension(_))) else { panic!() };
    let small = Drawing { plot_scale: 1.0, entities: vec![Entity { shape: e.shape.scaled(1.0 / 60.0), ..e.clone() }], ..d.clone() };
    let all = drawn(&small);
    assert_eq!((all[0].2[0].0.as_str(), all[0].2[0].1), ("7200MM", 1.25));
}

#[test]
fn styles_locust_cannot_draw_say_what_to_change() {
    for (code, value, says) in [(277, 4.0, "set its unit format to Decimal"), (71, 1.0, "tolerance method to None"), (170, 1.0, "turn off its alternate units"), (140, -1.0, "impossible sizes")] {
        let e = DimStyle::from_cad(&office(&[(code, value)]), false).unwrap_err().to_string();
        assert!(e.contains(says) && e.contains("HERON 1-60"), "{e}");
    }
    let all = [office(&[])];
    assert!(CadStyle::named(&all, "HERON").unwrap_err().to_string().contains("it has `HERON 1-60`"));
    assert!(CadStyle::named(&[], "HERON").unwrap_err().to_string().contains("import_dxf"));
}
