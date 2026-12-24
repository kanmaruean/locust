//! Dimensions, notes, title blocks and framed sheets.

use std::f64::consts::PI;

use glam::{DVec2, DVec3};

use super::annotate::Measure;
use super::text::{line_width, wrap};
use super::*;
use crate::Value;
use crate::brep::Brep;
use crate::finish::{edge_list, fillet, select_edges};

fn near(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} is not {b}");
}

/// A 100 x 60 plate from above, with holes of radius 5 at (-30, 0) and (30, 0) and one of 12 in the
/// middle, as `view_drawing` gives it.
fn plate() -> Drawing {
    let mut d = Drawing { frame: Some(ViewFrame::named("top").unwrap()), ..Drawing::default() };
    let l = d.layer(Layer::new("VISIBLE", 7, Linetype::Continuous, 25));
    let corners = [(-50.0, -30.0), (50.0, -30.0), (50.0, 30.0), (-50.0, 30.0)].map(DVec2::from);
    for i in 0..4 {
        d.push(l, Shape::Line(corners[i], corners[(i + 1) % 4]));
    }
    for (x, radius) in [(-30.0, 5.0), (30.0, 5.0), (0.0, 12.0)] {
        d.push(l, Shape::Circle { center: DVec2::new(x, 0.0), radius });
    }
    d
}

fn seen(b: Brep, view: &str) -> Drawing {
    let spec = ViewSpec { frame: ViewFrame::named(view).unwrap(), hidden: false, crease_deg: 30.0, prefixes: vec![] };
    view_drawing(&[Source::new(&Value::Brep(b), 0.0).unwrap()], &spec).unwrap()
}

const STYLE: DimStyle = DimStyle { ends: Ends::Arrow, decimals: 2, text_height: 2.5, cad: None };

fn linear(points: &[[f64; 3]], along: Along) -> LinearSpec {
    LinearSpec {
        points: points.iter().map(|&p| p.into()).collect(),
        along,
        side: Side::Auto,
        sizes: Sizes::Chain,
        offset: 0.0,
        at: None,
        texts: vec![],
        style: STYLE,
    }
}

fn round(points: &[[f64; 3]]) -> RoundSpec {
    RoundSpec {
        points: points.iter().map(|&p| p.into()).collect(),
        kind: RoundKind::Auto,
        angles_deg: vec![45.0],
        offsets: vec![0.0],
        texts: vec![],
        style: STYLE,
    }
}

fn drawn(d: &Drawing) -> Vec<annotate::Drawn> {
    let scale = d.resolved_scale();
    d.entities.iter().filter_map(|e| if let Shape::Dimension(x) = &e.shape { Some(x.drawn(scale, Letters::default())) } else { None }).flatten().collect()
}

fn texts(parts: &[Shape]) -> Vec<String> {
    parts.iter().filter_map(|s| if let Shape::Text { text, .. } = s { Some(text.clone()) } else { None }).collect()
}

fn dxf(d: &Drawing) -> String {
    let mut out = Vec::new();
    write_dxf(d, &mut out).unwrap();
    String::from_utf8(out).unwrap()
}

#[test]
fn sizes_read_as_typed() {
    for (x, decimals, text) in [
        (8000.0, 2, "8000"),
        (17.5, 2, "17.5"),
        (184.3909, 1, "184.4"),
        (99.999, 2, "100"),
        (0.5, 0, "0"),
        (-0.001, 2, "0"),
        (1200.0, 0, "1200"),
    ] {
        assert_eq!(size_text(x, decimals), text);
    }
}

#[test]
fn a_chain_measures_between_points_in_any_order() {
    let mut d = plate();
    let mut spec = linear(&[[30.0, 0.0, 0.0], [-50.0, -30.0, 5.0], [50.0, 30.0, 0.0], [-30.0, 0.0, 0.0], [30.0, 20.0, 9.0]], Along::Horizontal);
    spec.sizes = Sizes::Both;
    d.add_linear(&spec).unwrap();
    let dims = drawn(&d);
    assert_eq!(dims.iter().map(|x| x.size).collect::<Vec<_>>(), [20.0, 60.0, 20.0, 100.0]);
    // Rows stand 10 and 18 mm of paper below the plate, and nothing is measured from the wrong side.
    let scale = d.resolved_scale();
    for (dim, stand) in dims.iter().zip([10.0, 10.0, 10.0, 18.0]) {
        let Measure::Linear { a, b, line, angle } = &dim.measure else { panic!() };
        near(line.y, -30.0 - stand * scale, 1e-9);
        assert!(a.x < b.x && *angle == 0.0);
    }
    // Of the two points at x = 30 the lower one carries the extension line.
    let Measure::Linear { b, .. } = dims[1].measure else { panic!() };
    assert_eq!(b, DVec2::new(30.0, 0.0));
    assert_eq!(d.layers.iter().filter(|l| l.name == "DIMENSIONS").count(), 1);
}

#[test]
fn rows_stack_and_sizes_do_not_change_with_scale() {
    let mut d = plate();
    let all = linear(&[], Along::Horizontal);
    d.add_linear(&all).unwrap();
    d.add_linear(&all).unwrap();
    d.add_linear(&linear(&[], Along::Vertical)).unwrap();
    for scale in [0.5, 1.0, 20.0] {
        d.plot_scale = scale;
        let dims = drawn(&d);
        assert_eq!(dims.iter().map(|x| x.size).collect::<Vec<_>>(), [100.0, 100.0, 60.0]);
        let place = |i: usize| if let Measure::Linear { line, .. } = dims[i].measure { line } else { panic!() };
        near(place(0).y, -30.0 - 10.0 * scale, 1e-9);
        near(place(1).y, -30.0 - 18.0 * scale, 1e-9);
        near(place(2).x, -50.0 - 10.0 * scale, 1e-9);
    }
}

#[test]
fn text_that_does_not_fit_moves_clear_of_the_rest() {
    // Walls 200 thick at 1:100 are 2 mm on paper: no room for "200".
    let mut d = Drawing { plot_scale: 100.0, ..Drawing::default() };
    let l = d.layer(Layer::new("CUT", 7, Linetype::Continuous, 50));
    d.push(l, Shape::Line(DVec2::ZERO, DVec2::new(8000.0, 0.0)));
    let xs = [0.0, 200.0, 3000.0, 3100.0, 3200.0, 3300.0, 7800.0, 8000.0];
    d.add_linear(&linear(&xs.map(|x| [x, 0.0, 0.0]), Along::Horizontal)).unwrap();
    let dims = drawn(&d);
    assert_eq!(dims.iter().map(|x| x.moved).collect::<Vec<_>>(), [true, false, true, true, true, false, true]);
    // No two texts touch.
    let boxes: Vec<(DVec2, DVec2)> =
        dims.iter().map(|x| x.parts.iter().find(|s| matches!(s, Shape::Text { .. })).unwrap().bounds(100.0).unwrap()).collect();
    for (i, a) in boxes.iter().enumerate() {
        for b in &boxes[i + 1..] {
            assert!(a.1.x < b.0.x || b.1.x < a.0.x || a.1.y < b.0.y || b.1.y < a.0.y, "{a:?} {b:?}");
        }
    }
}

#[test]
fn elevations_take_the_models_points() {
    let block = || Brep::box_centered(DVec3::new(0.0, 500.0, 20.0), DVec3::new(30.0, 10.0, 40.0)).unwrap();
    // Seen from the back, x runs the other way and heights are the model's z.
    let mut d = seen(block(), "back");
    d.add_linear(&linear(&[[-15.0, 505.0, 0.0], [0.0, 505.0, 12.5], [15.0, 495.0, 40.0]], Along::Vertical)).unwrap();
    assert_eq!(drawn(&d).iter().map(|x| x.size).collect::<Vec<_>>(), [12.5, 27.5]);
    let mut d = seen(block(), "iso");
    let err = d.add_linear(&linear(&[], Along::Horizontal)).unwrap_err().to_string();
    assert!(err.contains("foreshortened"), "{err}");
    d.add_note(DVec3::ZERO, "BLOCK", Some(DVec2::splat(10.0)), 2.5).unwrap();
}

#[test]
fn slanted_views_give_true_sizes_or_none() {
    // A 100 x 60 x 40 block, and the same block turned 45 degrees in plan.
    let block = |look: [f64; 3], turned: bool| {
        let r = 0.5f64.sqrt();
        let turn = |x: f64, y: f64| if turned { [r * (x - y), r * (x + y), 0.0] } else { [x, y, 0.0] };
        let base = Polyline::new([turn(0.0, 0.0), turn(100.0, 0.0), turn(100.0, 60.0), turn(0.0, 60.0)].map(DVec3::from).to_vec(), true).unwrap();
        let solid = Brep::extrude_curve(&base, DVec3::Z * 40.0).unwrap();
        let spec = ViewSpec { frame: ViewFrame::looking(look.into()).unwrap(), hidden: false, crease_deg: 30.0, prefixes: vec![] };
        view_drawing(&[Source::new(&Value::Brep(solid), 0.0).unwrap()], &spec).unwrap()
    };
    let sizes = |mut d: Drawing, points: &[[f64; 3]], along: Along| {
        d.add_linear(&linear(points, along)).map(|()| drawn(&d).iter().map(|x| x.size).collect::<Vec<_>>())
    };
    let shows = |r: Result<Vec<f64>>, want: &[f64]| {
        let got = r.unwrap();
        assert!(got.len() == want.len() && got.iter().zip(want).all(|(a, b)| (a - b).abs() < 2e-3), "{got:?} is not {want:?}");
    };
    let refused = |r: Result<Vec<f64>>| assert!(r.as_ref().is_err_and(|e| e.to_string().contains("foreshortened")), "{r:?}");
    let (corner, length, height) = ([0.0; 3], [100.0, 0.0, 0.0], [0.0, 0.0, 40.0]);

    // Seen across its corner, the block shows true heights and no true widths.
    let across = [1.0, 1.0, 0.0];
    refused(sizes(block(across, false), &[corner, length], Along::Horizontal));
    refused(sizes(block(across, false), &[], Along::Horizontal));
    shows(sizes(block(across, false), &[corner, height], Along::Vertical), &[40.0]);
    shows(sizes(block(across, false), &[], Along::Vertical), &[40.0]);
    // A rod leaning away is as high as it looks, but longer.
    let rod = [corner, [30.0, 30.0, 40.0]];
    shows(sizes(block(across, false), &rod, Along::Vertical), &[40.0]);

    // Looking down at it, only what runs across is true.
    let down = [0.0, 1.0, -1.0];
    refused(sizes(block(down, false), &[corner, height], Along::Vertical));
    refused(sizes(block(down, false), &[], Along::Vertical));
    shows(sizes(block(down, false), &[corner, length], Along::Horizontal), &[100.0]);
    shows(sizes(block(down, false), &[], Along::Horizontal), &[100.0]);

    // Seen square to the wall of the turned block, points of the wall are true, also when typed
    // to three decimals. A point further back is not.
    let square = [-1.0, 1.0, 0.0];
    let wall = [corner, [35.355, 35.355, 40.0], [70.711, 70.711, 0.0]];
    shows(sizes(block(square, true), &wall, Along::Horizontal), &[50.0, 50.0]);
    shows(sizes(block(square, true), &[corner, [70.711, 70.711, 0.0]], Along::Aligned), &[100.0]);
    refused(sizes(block(square, true), &[corner, [28.284, 113.137, 0.0]], Along::Horizontal));
    // So its overall width is true as well, alone or under a drawing of something smaller.
    shows(sizes(block(square, true), &[], Along::Horizontal), &[100.0]);
    let frame = block(square, true).frame.unwrap();
    let mark = Polyline::new(vec![DVec3::ZERO, DVec3::new(10.0, 0.0, 10.0)], false).unwrap();
    let mark = curves_drawing(&[&mark], &frame, Layer::new("MARK", 1, Linetype::Continuous, 13));
    let both = sheet(&[&mark, &block(square, true)], Arrange::Overlay, 0.0, &[], 1.0, None).unwrap();
    shows(sizes(both, &[], Along::Horizontal), &[100.0]);

    // An angle is true when the view shows it as it is.
    let angle = |d: &mut Drawing, from: [f64; 3], to: [f64; 3]| d.add_angle([DVec3::ZERO, from.into(), to.into()], 15.0, "", STYLE);
    let mut d = block(across, false);
    angle(&mut d, length, height).unwrap();
    let shown = drawn(&d)[0].size;
    near(shown.min(2.0 * PI - shown), 0.5 * PI, 1e-9);
    assert!(angle(&mut d, length, [100.0, 0.0, 40.0]).unwrap_err().to_string().contains("foreshortened"));
    angle(&mut block(square, true), [70.711, 70.711, 0.0], [70.711, 70.711, 40.0]).unwrap();
}

#[test]
fn aligned_sizes_are_true_on_slanted_views() {
    let iso = || seen(Brep::box_centered(DVec3::splat(50.0), DVec3::splat(100.0)).unwrap(), "iso");
    let mut d = iso();
    for to in [[100.0, 0.0, 0.0], [0.0, 100.0, 0.0], [0.0, 0.0, 100.0], [100.0, 100.0, 100.0 * 2f64.sqrt()], [40.0, 0.0, 30.0]] {
        d.add_linear(&linear(&[[0.0; 3], to], Along::Aligned)).unwrap();
    }
    // Drawn as short as the view shows them, and saying how long they are.
    let dims = drawn(&d);
    let long = |x: &annotate::Drawn| if let Measure::Linear { a, b, .. } = x.measure { a.distance(b) } else { panic!() };
    for (x, (size, shown)) in dims.iter().zip([(100.0, 100.0 * (2.0f64 / 3.0).sqrt()); 3]) {
        near(x.size, size, 1e-6);
        near(long(x), shown, 1e-9);
        assert_eq!(texts(&x.parts), ["100"]);
    }
    assert_eq!(dims[3..].iter().map(|x| texts(&x.parts)[0].clone()).collect::<Vec<_>>(), ["200", "50"]);

    // CAD programs measure the drawing and multiply by the style's factor. New dimensions start
    // without one.
    let text = dxf(&d);
    let lines: Vec<&str> = text.lines().map(str::trim).collect();
    let pairs: Vec<(&str, &str)> = lines.chunks(2).map(|p| (p[0], p[1])).collect();
    let mut factors = std::collections::BTreeMap::new();
    let mut name = "";
    for p in pairs.iter().skip_while(|p| **p != ("100", "AcDbDimStyleTableRecord")) {
        match p.0 {
            "2" => name = p.1,
            "144" => _ = factors.insert(name, p.1.parse::<f64>().unwrap()),
            "0" if p.1 == "ENDTAB" => break,
            _ => {}
        }
    }
    let first = pairs.iter().position(|p| *p == ("9", "$DIMSTYLE")).unwrap();
    assert!(!factors.contains_key(pairs[first + 1].1));
    let mut measured = Vec::new();
    for (i, _) in pairs.iter().enumerate().filter(|(_, p)| **p == ("0", "DIMENSION")) {
        let of = |code: &str| pairs[i..].iter().find(|p| p.0 == code).unwrap().1;
        measured.push(of("42").parse::<f64>().unwrap() * factors.get(of("3")).unwrap_or(&1.0));
        assert_ne!(pairs[i..].iter().find(|p| ["1", "3"].contains(&p.0)).unwrap().0, "1", "the size is measured, not typed");
    }
    assert_eq!(measured.len(), 5);
    measured.iter().zip([100.0, 100.0, 100.0, 200.0, 50.0]).for_each(|(a, b)| near(*a, b, 1e-6));

    // Points along one line share it. A point beside the line has no place on it.
    let chain = |mid: [f64; 3]| {
        let mut d = iso();
        let spec = LinearSpec { sizes: Sizes::Both, ..linear(&[[0.0; 3], mid, [100.0, 0.0, 0.0]], Along::Aligned) };
        d.add_linear(&spec).map(|()| drawn(&d).iter().map(|x| x.size.round()).collect::<Vec<_>>())
    };
    assert_eq!(chain([30.0, 0.0, 0.0]).unwrap(), [30.0, 70.0, 100.0]);
    assert!(chain([30.0, 20.0, 0.0]).unwrap_err().to_string().contains("one line"));
    // A line straight at the viewer shows as a spot.
    assert!(iso().add_linear(&linear(&[[0.0; 3], [50.0, -50.0, 50.0]], Along::Aligned)).unwrap_err().to_string().contains("one spot"));
    // Put on a sheet and drawn bigger, it says the same.
    let Shape::Dimension(dim) = &d.entities.iter().find(|e| matches!(e.shape, Shape::Dimension(_))).unwrap().shape else { panic!() };
    assert_eq!(texts(&dim.scaled(3.0).drawn(1.0, Letters::default())[0].parts), ["100"]);
}

#[test]
fn overall_sizes_on_slanted_views_need_square_ends() {
    let look = ViewFrame::looking(DVec3::new(-1.0, 1.0, 0.0)).unwrap();
    let across = |solid: Brep, frame: ViewFrame| {
        let spec = ViewSpec { frame, hidden: false, crease_deg: 30.0, prefixes: vec![] };
        let mut d = view_drawing(&[Source::new(&Value::Brep(solid), 0.0).unwrap()], &spec).unwrap();
        d.add_linear(&linear(&[], Along::Horizontal)).map(|()| drawn(&d)[0].size)
    };
    // A column is as wide from every side.
    let column = || Brep::cylinder(DVec3::new(5.0, 7.0, 0.0), 15.0, 40.0).unwrap();
    near(across(column(), look).unwrap(), 30.0, 1e-6);
    near(across(column(), ViewFrame::named("iso").unwrap()).unwrap(), 30.0, 1e-6);
    // A block across its corner is not, and neither is a pipe lying at a slant.
    let block = Brep::box_centered(DVec3::ZERO, DVec3::new(100.0, 60.0, 40.0)).unwrap();
    assert!(across(block.clone(), look).is_err());
    let pipe = Brep::cylinder(DVec3::ZERO, 5.0, 80.0).unwrap().rotate_axis(DVec3::ZERO, DVec3::Y, 90.0).unwrap();
    assert!(across(pipe, look).is_err());

    // Two columns are as far apart as they look only when they are equally deep.
    let two = |turn: f64| {
        let far = column().translate(DVec3::X * 100.0).unwrap();
        column().union(&far, 0.05).unwrap().rotate_axis(DVec3::ZERO, DVec3::Z, turn).unwrap()
    };
    let down = ViewFrame::looking(DVec3::new(-1.0, 1.0, -1.0)).unwrap();
    for frame in [look, down] {
        near(across(two(45.0), frame).unwrap(), 130.0, 1e-6);
        assert!(across(two(0.0), frame).is_err());
        assert!(across(two(20.0), frame).is_err());
    }
    let raised = Brep::cylinder(DVec3::new(105.0, 107.0, 25.0), 15.0, 10.0).unwrap();
    near(across(column().union(&raised, 0.05).unwrap(), ViewFrame::looking(DVec3::new(-1.0, 1.0, -1.0)).unwrap()).unwrap(), 100.0 * 2f64.sqrt() + 30.0, 1e-6);
    let ball = Brep::sphere(DVec3::new(5.0, 7.0, 0.0), 15.0).unwrap();
    near(across(ball, down).unwrap(), 30.0, 1e-6);

    // Drawings laid over each other keep the depths of what they show.
    let ring = |at: DVec3| {
        let far = Brep::cylinder(at, 15.0, 40.0).unwrap();
        let spec = ViewSpec { frame: look, hidden: false, crease_deg: 30.0, prefixes: vec![] };
        view_drawing(&[Source::new(&Value::Brep(far), 0.0).unwrap()], &spec).unwrap()
    };
    let over = |other: DVec3| {
        let mut d = sheet(&[&ring(DVec3::ZERO), &ring(other)], Arrange::Overlay, 0.0, &[], 1.0, None).unwrap();
        d.add_linear(&linear(&[], Along::Horizontal)).map(|()| drawn(&d)[0].size)
    };
    near(over(DVec3::new(100.0, 100.0, 0.0)).unwrap(), 100.0 * 2f64.sqrt() + 30.0, 1e-6);
    assert!(over(DVec3::new(100.0, 0.0, 0.0)).is_err());

    // A cut face lies in the drawing, so its own width is true; what stands behind it is not.
    let cut = |beyond: bool| {
        let view = ViewSpec { frame: look, hidden: false, crease_deg: 30.0, prefixes: vec![] };
        let spec = SectionSpec { view, origin: DVec3::ZERO, beyond, depth: 0.0, hatch: false };
        let mut d = section_drawing(&[Source::new(&Value::Brep(block.clone()), 0.0).unwrap()], &spec).unwrap();
        d.add_linear(&linear(&[], Along::Horizontal)).map(|()| drawn(&d)[0].size)
    };
    near(cut(false).unwrap(), 60.0 * 2f64.sqrt(), 1e-6);
    assert!(cut(true).is_err());
}

#[test]
fn aligned_sizes_follow_the_slope() {
    let mut d = plate();
    // Given right to left, the text still reads from below.
    d.add_linear(&linear(&[[40.0, 30.0, 0.0], [0.0, 0.0, 0.0]], Along::Aligned)).unwrap();
    let dims = drawn(&d);
    near(dims[0].size, 50.0, 1e-9);
    let Measure::Linear { angle, line, .. } = dims[0].measure else { panic!() };
    near(angle, (30.0f64).atan2(40.0), 1e-12);
    // The line stands 10 mm of paper off the points, on the upper side.
    near(DVec2::new(-0.6, 0.8).dot(line), 10.0 * d.resolved_scale(), 1e-9);
    assert!(d.add_linear(&linear(&[[1.0, 0.0, 0.0], [1.0, 0.0, 5.0]], Along::Aligned)).is_err());
}

#[test]
fn circles_give_their_diameters_and_arcs_their_radii() {
    let mut d = plate();
    d.add_round(&round(&[])).unwrap();
    let dims = drawn(&d);
    assert_eq!(dims.iter().map(|x| x.size).collect::<Vec<_>>(), [10.0, 24.0]);
    assert_eq!(dims.iter().map(|x| texts(&x.parts)[0].clone()).collect::<Vec<_>>(), ["2x Ø10", "Ø24"]);
    let Measure::Diameter { far, on } = dims[0].measure else { panic!() };
    near(far.distance(on), 10.0, 1e-9);
    assert!((0.5 * (far + on)).distance(DVec2::new(30.0, 0.0)) < 1e-9);

    // Picked by a point near its rim, with a fit added.
    let mut d = plate();
    d.add_round(&RoundSpec { texts: vec!["<> H7".into()], ..round(&[[11.0, 0.0, 99.0]]) }).unwrap();
    assert_eq!(texts(&drawn(&d)[0].parts), ["Ø24 H7"]);

    // A rounded corner is an arc: a radius, written where the arc is.
    let slab = Brep::box_centered(DVec3::ZERO, DVec3::new(100.0, 60.0, 10.0)).unwrap();
    let edges = select_edges(&edge_list(&slab).unwrap(), "parallel:z", &[]).unwrap();
    let slab = fillet(&slab, &edges, 8.0).unwrap();
    let mut d = seen(slab, "top");
    d.add_round(&RoundSpec { angles_deg: vec![90.0], ..round(&[[-48.0, -28.0, 0.0]]) }).unwrap();
    let dims = drawn(&d);
    assert_eq!(texts(&dims[0].parts), ["R8"]);
    let Measure::Radius { center, on } = dims[0].measure else { panic!() };
    assert!(center.distance(DVec2::new(-42.0, -22.0)) < 1e-6 && on.x < center.x && on.y < center.y);

    let mut flat = seen(Brep::box_centered(DVec3::ZERO, DVec3::ONE).unwrap(), "top");
    assert!(flat.add_round(&round(&[])).unwrap_err().to_string().contains("no circles"));
}

#[test]
fn angles_run_counterclockwise() {
    let corner = |from: [f64; 3], to: [f64; 3]| {
        let mut d = plate();
        d.add_angle([DVec3::ZERO, from.into(), to.into()], 15.0, "", STYLE).unwrap();
        drawn(&d).remove(0)
    };
    let small = corner([10.0, 0.0, 0.0], [10.0, 10.0, 3.0]);
    near(small.size, 0.25 * PI, 1e-12);
    assert_eq!(texts(&small.parts), ["45°"]);
    let wide = corner([10.0, 10.0, 0.0], [10.0, 0.0, 0.0]);
    near(wide.size, 1.75 * PI, 1e-12);
    assert!(plate().add_angle([DVec3::ZERO, DVec3::X, DVec3::X * 2.0], 15.0, "", STYLE).is_err());
}

#[test]
fn dxf_dimensions_are_complete() {
    let mut d = plate();
    d.add_linear(&linear(&[[-50.0, 0.0, 0.0], [-30.0, 0.0, 0.0], [50.0, 0.0, 0.0]], Along::Horizontal)).unwrap();
    d.add_round(&round(&[])).unwrap();
    d.add_angle([DVec3::ZERO, DVec3::X, DVec3::Y], 15.0, "", STYLE).unwrap();
    d.add_angle([DVec3::ZERO, DVec3::Y, DVec3::X], 15.0, "", STYLE).unwrap();
    d.add_note(DVec3::ZERO, "100% {S275}\n5° ± 1°", Some(DVec2::splat(10.0)), 2.5).unwrap();
    let text = dxf(&d);
    let lines: Vec<&str> = text.lines().collect();
    let pairs: Vec<(&str, &str)> = lines.chunks(2).map(|p| (p[0].trim(), p[1])).collect();
    let count = |kind: &str| pairs.iter().filter(|p| **p == ("0", kind)).count();
    assert_eq!((count("DIMENSION"), count("LEADER"), count("MTEXT")), (6, 1, 1));
    // Every dimension shows a block of its own, which is in the table and the section.
    for i in 1..=6 {
        assert_eq!(pairs.iter().filter(|p| **p == ("2", &format!("*D{i}"))).count(), 3);
    }
    // Every style named is defined.
    let styles: Vec<&str> = pairs.windows(2).filter(|w| w[0] == ("100", "AcDbDimStyleTableRecord")).map(|w| w[1].1).collect();
    assert_eq!(styles.len(), 3, "{styles:?}");
    assert!(pairs.iter().filter(|p| p.0 == "3" && p.1.starts_with("LOCUST")).all(|p| styles.contains(&p.1)));
    assert!(text.contains("100% \\{S275\\}\\P5%%d %%p 1%%d"));
    assert!(text.contains("2x <>"));
    // Handles stay unique, and below the next free one.
    let mut handles: Vec<u32> = Vec::new();
    for (i, p) in pairs.iter().enumerate() {
        if matches!(p.0, "5" | "105") && pairs[i - 1] != ("9", "$HANDSEED") {
            handles.push(u32::from_str_radix(p.1, 16).unwrap());
        }
    }
    let seed = pairs.iter().position(|p| *p == ("9", "$HANDSEED")).unwrap();
    let seed = u32::from_str_radix(pairs[seed + 1].1, 16).unwrap();
    let n = handles.len();
    handles.sort_unstable();
    handles.dedup();
    assert_eq!((handles.len(), handles[n - 1] < seed), (n, true));
}

#[test]
fn long_notes_are_cut_between_codes() {
    let mut d = Drawing::default();
    d.add_note(DVec3::ZERO, &"ผนัง\n".repeat(60), None, 2.5).unwrap();
    let text = dxf(&d);
    let lines: Vec<&str> = text.lines().collect();
    let pieces: Vec<&str> = lines.chunks(2).filter(|p| matches!(p[0].trim(), "1" | "3") && p[1].contains("\\U+")).map(|p| p[1]).collect();
    assert!(pieces.len() > 5 && pieces.iter().all(|p| p.len() <= 250));
    assert_eq!(pieces.concat(), vec!["\\U+0E1C\\U+0E19\\U+0E31\\U+0E07"; 60].join("\\P"));
    assert!(pieces.iter().all(|p| p.starts_with('\\') && p.rfind("\\U+").is_none_or(|i| p.len() - i >= 7)));
}

fn a3(title_block: bool, notes: &[&str]) -> Page {
    Page {
        paper: Paper::from_name("A3").unwrap(),
        title_block: title_block.then(|| {
            TitleBlock { project: "House".into(), title: "Plan".into(), more: vec![("CLIENT".into(), "ACME".into())], ..TitleBlock::default() }
                .drawing()
        }),
        notes: notes.iter().map(|n| n.to_string()).collect(),
    }
}

#[test]
fn a_framed_sheet_keeps_everything_apart() {
    let mut d = plate();
    d.add_linear(&linear(&[], Along::Horizontal)).unwrap();
    let page = a3(true, &["All sizes in mm.", "Break sharp edges."]);
    let s = sheet(&[&d, &d], Arrange::Row, 0.0, &["FRONT", "BACK"], 0.0, Some(&page)).unwrap();
    let scale = s.plot_scale;
    let (corner, paper) = s.page.unwrap();
    assert_eq!(paper, DVec2::new(420.0, 297.0));
    let (lo, hi) = s.bounds().unwrap();
    assert!(lo.distance(corner) < 1e-9 && hi.distance(corner + paper * scale) < 1e-9);
    // The scale is the largest usual one that fits: half as much paper per part would not.
    assert!(sheet(&[&d, &d], Arrange::Row, 0.0, &["FRONT", "BACK"], scale / 2.0, Some(&page)).is_err());
    // The first drawing keeps its coordinates, and drawings, notes and block do not overlap.
    assert!(s.entities.iter().any(|e| e.shape == d.entities[0].shape));
    let on = |name: &str| s.layers.iter().position(|l| l.name == name).unwrap();
    let text: Vec<String> = s.entities.iter().flat_map(|e| texts(std::slice::from_ref(&e.shape))).collect();
    assert!(text.contains(&scale_label(scale)) && text.contains(&"A3".to_string()) && text.contains(&"ACME".to_string()));
    assert!(text.iter().any(|t| t.starts_with("1. All sizes in mm.\n2. Break")));
    let block = s.entities.iter().filter(|e| e.layer == on("BORDER")).nth(1).unwrap().shape.bounds(scale).unwrap();
    near((block.1.x - block.0.x) / scale, 180.0, 1e-9);
    for e in s.entities.iter().filter(|e| e.layer == on("VISIBLE") || e.layer == on("DIMENSIONS")) {
        let (a, b) = e.shape.bounds(scale).unwrap();
        assert!(a.y > block.1.y || b.x < block.0.x, "{:?}", e.shape);
    }
    // Nothing more can be stood outside a frame.
    assert!(s.clone().add_linear(&linear(&[], Along::Horizontal)).is_err());
}

#[test]
fn sheets_say_what_would_fit() {
    let d = plate();
    let err = sheet(&[&d], Arrange::Row, 0.0, &[], 0.1, Some(&a3(true, &[]))).unwrap_err().to_string();
    assert!(err.contains("do not fit A3 paper at 10:1") && err.contains("fits"), "{err}");
    let small = Page { paper: Paper::from_name("150x150").unwrap(), ..a3(true, &[]) };
    assert!(sheet(&[&d], Arrange::Row, 0.0, &[], 0.0, Some(&small)).unwrap_err().to_string().contains("too big"));
    for (name, size) in [("a4 portrait", Some((210.0, 297.0))), ("A1", Some((841.0, 594.0))), ("600x300", Some((600.0, 300.0))), ("A9", None), ("A3 sideways", None), ("5x5", None)] {
        assert_eq!(Paper::from_name(name).map(|p| (p.size.x, p.size.y)), size, "{name}");
    }
    // Upright A4 has just the block's width.
    let tall = Page { paper: Paper::from_name("A4 portrait").unwrap(), ..a3(true, &["One note."]) };
    assert!(sheet(&[&d], Arrange::Row, 0.0, &["PLATE"], 0.0, Some(&tall)).is_ok());
}

#[test]
fn bottoms_stay_level_and_titles_clear_the_dimensions() {
    let plain = plate();
    let mut sized = plate();
    let mut spec = linear(&[[-50.0, 0.0, 0.0], [0.0; 3], [50.0, 0.0, 0.0]], Along::Horizontal);
    spec.sizes = Sizes::Both;
    sized.add_linear(&spec).unwrap();
    let s = sheet(&[&sized, &plain], Arrange::Row, 0.0, &["A", "B"], 1.0, None).unwrap();
    let bottoms = s.entities.iter().filter(|e| matches!(e.shape, Shape::Line(a, b) if a.y == b.y && (a.y + 30.0).abs() < 1e-9)).count();
    assert_eq!(bottoms, 2);
    let titles: Vec<f64> = s.entities.iter().filter_map(|e| if let Shape::Text { at, height: 5.0, .. } = e.shape { Some(at.y) } else { None }).collect();
    assert!(titles.len() == 2 && titles[0] == titles[1] && titles[0] < -30.0 - 18.0 - 5.0, "{titles:?}");
}

#[test]
fn a_framed_svg_is_the_papers_size() {
    let s = sheet(&[&plate()], Arrange::Row, 0.0, &[], 2.0, Some(&a3(false, &[]))).unwrap();
    let mut out = Vec::new();
    write_svg(&s, &mut out).unwrap();
    let text = String::from_utf8(out).unwrap();
    assert!(text.contains(r#"width="420mm" height="297mm" viewBox="0 0 840 594""#), "{}", &text[..400]);
}

#[test]
fn text_wraps_and_is_drawn_inside_its_room() {
    assert_eq!(wrap("one two three", line_width("one two") + 0.1), ["one two", "three"]);
    let thai = "ตรวจสอบขนาดที่หน้างานก่อนก่อสร้าง";
    let lines = wrap(thai, 8.0);
    assert!(lines.len() > 2 && lines.iter().all(|l| line_width(l) <= 8.0));
    assert_eq!(lines.concat(), thai);
    let marks = |c: char| matches!(c, '\u{0E31}' | '\u{0E34}'..='\u{0E3A}' | '\u{0E47}'..='\u{0E4E}');
    assert!(lines.iter().all(|l| !l.starts_with(marks)));
    let leading = "ห้องประชุมใหญ่ชั้นที่";
    let lines = wrap(leading, 3.0);
    assert!(lines.len() > 3 && lines.concat() == leading, "{lines:?}");
    assert!(lines.iter().all(|l| !l.starts_with(marks) && !l.ends_with('ใ')), "{lines:?}");
    let set = |letters| super::glyphs::outlines("Ø12.5 (4x)", Align::Center, VAlign::Middle, letters, 0.01).concat().concat();
    let half = 0.5 * line_width("Ø12.5 (4x)");
    // Brackets reach under the line.
    assert!(set(Letters::default()).iter().all(|p| p.x.abs() <= half && p.y.abs() <= 0.85));
    assert!(set(Letters { width: 0.5, ..Letters::default() }).iter().all(|p| p.x.abs() <= 0.5 * half));
}
