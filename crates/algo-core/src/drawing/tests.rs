use std::f64::consts::{FRAC_PI_2, PI, TAU};

use glam::{DVec2, DVec3};

use super::*;
use crate::brep::Brep;
use crate::geometry::Mesh;
use crate::value::Value;

fn view(name: &str) -> ViewSpec {
    ViewSpec { frame: ViewFrame::named(name).unwrap(), hidden: true, crease_deg: 30.0, prefixes: vec![] }
}

fn src(v: impl Into<Value2>) -> Source {
    Source::new(&v.into().0, 0.0).unwrap()
}

struct Value2(Value);
impl From<Brep> for Value2 {
    fn from(b: Brep) -> Self {
        Self(Value::Brep(b))
    }
}
impl From<Mesh> for Value2 {
    fn from(m: Mesh) -> Self {
        Self(Value::Mesh(m))
    }
}

fn on<'a>(d: &'a Drawing, layer: &str) -> Vec<&'a Shape> {
    let i = d.layers.iter().position(|l| l.name == layer);
    d.entities.iter().filter(|e| Some(e.layer) == i).map(|e| &e.shape).collect()
}

fn total_length(shapes: &[&Shape]) -> f64 {
    shapes
        .iter()
        .flat_map(|s| s.outlines(1e-6))
        .map(|(p, closed)| {
            let open: f64 = p.windows(2).map(|w| w[0].distance(w[1])).sum();
            open + if closed { p[0].distance(p[p.len() - 1]) } else { 0.0 }
        })
        .sum()
}

fn near(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} is not {b}");
}

/// A plate with a round hole through it.
fn plate(w: f64, d: f64, h: f64, r: f64) -> Brep {
    let block = Brep::box_centered(DVec3::new(0.0, 0.0, 0.5 * h), DVec3::new(w, d, h)).unwrap();
    let hole = Brep::cylinder(DVec3::new(0.0, 0.0, -1.0), r, h + 2.0).unwrap();
    block.difference(&hole, 0.01).unwrap()
}

#[test]
fn box_front_view_is_four_lines() {
    for source in [
        src(Mesh::box_centered(DVec3::ZERO, DVec3::new(100.0, 60.0, 40.0)).unwrap()),
        src(Brep::box_centered(DVec3::ZERO, DVec3::new(100.0, 60.0, 40.0)).unwrap()),
    ] {
        let d = view_drawing(&[source], &view("front")).unwrap();
        // The back edges lie right behind the front ones, so nothing hidden is left to draw.
        assert_eq!(d.layers.iter().map(|l| l.name.as_str()).collect::<Vec<_>>(), ["VISIBLE"]);
        assert_eq!(d.entities.len(), 4, "{:?}", d.entities);
        near(total_length(&on(&d, "VISIBLE")), 280.0, 1e-9);
        let (lo, hi) = d.bounds().unwrap();
        assert!(lo.distance(DVec2::new(-50.0, -20.0)) < 1e-9 && hi.distance(DVec2::new(50.0, 20.0)) < 1e-9);
    }
}

#[test]
fn iso_box_has_nine_visible_and_three_hidden_edges() {
    for source in [
        src(Mesh::box_centered(DVec3::ZERO, DVec3::new(30.0, 20.0, 10.0)).unwrap()),
        src(Brep::box_centered(DVec3::ZERO, DVec3::new(30.0, 20.0, 10.0)).unwrap()),
    ] {
        let d = view_drawing(&[source], &view("iso")).unwrap();
        assert_eq!(on(&d, "VISIBLE").len(), 9);
        assert_eq!(on(&d, "HIDDEN").len(), 3);
        // Isometric edges are foreshortened by sqrt(2/3).
        near(total_length(&on(&d, "VISIBLE")), 3.0 * 60.0 * (2.0f64 / 3.0).sqrt(), 1e-9);
    }
}

#[test]
fn plate_with_hole_keeps_the_exact_circle() {
    let d = view_drawing(&[src(plate(100.0, 60.0, 10.0, 12.5))], &view("top")).unwrap();
    let visible = on(&d, "VISIBLE");
    assert_eq!(visible.len(), 5, "{visible:?}");
    let (c, r) = visible
        .iter()
        .find_map(|s| if let Shape::Circle { center, radius } = s { Some((*center, *radius)) } else { None })
        .expect("a circle");
    assert!(c.length() < 1e-9);
    near(r, 12.5, 1e-9);
    assert!(on(&d, "HIDDEN").is_empty());

    // From the front the hole shows as two hidden lines at its sides, exactly 25 apart.
    let d = view_drawing(&[src(plate(100.0, 60.0, 10.0, 12.5))], &view("front")).unwrap();
    assert_eq!(on(&d, "VISIBLE").len(), 4);
    let mut xs: Vec<f64> = on(&d, "HIDDEN")
        .iter()
        .map(|s| if let Shape::Line(a, b) = s { assert!((a.x - b.x).abs() < 1e-9); near((a.y - b.y).abs(), 10.0, 1e-9); a.x } else { panic!("{s:?}") })
        .collect();
    xs.sort_by(f64::total_cmp);
    assert_eq!(xs.len(), 2);
    near(xs[0], -12.5, 1e-9);
    near(xs[1], 12.5, 1e-9);
}

#[test]
fn cylinder_and_sphere_outlines_are_exact() {
    let d = view_drawing(&[src(Brep::cylinder(DVec3::ZERO, 10.0, 40.0).unwrap())], &view("right")).unwrap();
    let (lo, hi) = d.bounds().unwrap();
    assert!(lo.distance(DVec2::new(-10.0, 0.0)) < 1e-9 && hi.distance(DVec2::new(10.0, 40.0)) < 1e-9, "{lo} {hi}");
    assert_eq!(d.entities.len(), 4, "{:?}", d.entities);

    let d = view_drawing(&[src(Brep::sphere(DVec3::new(1.0, 2.0, 3.0), 7.0).unwrap())], &view("iso")).unwrap();
    assert_eq!(d.entities.len(), 1, "{:?}", d.entities);
    let Shape::Circle { center, radius } = d.entities[0].shape else { panic!("{:?}", d.entities) };
    near(radius, 7.0, 1e-9);
    assert!(center.distance(ViewFrame::named("iso").unwrap().flat(DVec3::new(1.0, 2.0, 3.0))) < 1e-9);
}

#[test]
fn iso_cylinder_rims_are_ellipses_and_sides_touch_them() {
    let d = view_drawing(&[src(Brep::cylinder(DVec3::ZERO, 10.0, 40.0).unwrap())], &view("iso")).unwrap();
    let visible = on(&d, "VISIBLE");
    let full = visible.iter().filter(|s| matches!(s, Shape::Ellipse { start, end, .. } if end - start > TAU - 1e-9)).count();
    let half: Vec<_> = visible
        .iter()
        .filter_map(|s| if let Shape::Ellipse { major, ratio, start, end, .. } = s { Some((major.length(), *ratio, end - start)) } else { None })
        .filter(|e| e.2 < TAU - 1e-6)
        .collect();
    assert_eq!((full, half.len(), visible.len()), (1, 1, 4), "{visible:?}");
    near(half[0].0, 10.0, 1e-9);
    // sin(35.26 degrees): how far an isometric view looks down.
    near(half[0].1, 1.0 / 3.0f64.sqrt(), 1e-9);
    near(half[0].2, PI, 0.1);
    for s in &visible {
        if let Shape::Line(a, b) = s {
            near((a.x - b.x).abs(), 0.0, 1e-9);
            near(a.x.abs(), 10.0, 1e-9);
            near(a.distance(*b), 40.0 * (2.0f64 / 3.0).sqrt(), 1e-9);
        }
    }
}

#[test]
fn a_box_in_front_hides_part_of_one_behind() {
    // Seen from the front, the near box covers x from 0 to 10 of a far box from -20 to 20.
    let near_box = Mesh::box_centered(DVec3::new(5.0, -30.0, 5.0), DVec3::new(10.0, 10.0, 30.0)).unwrap();
    let far_box = Mesh::box_centered(DVec3::ZERO, DVec3::new(40.0, 10.0, 10.0)).unwrap();
    let d = view_drawing(&[src(near_box), src(far_box)], &view("front")).unwrap();
    near(total_length(&on(&d, "HIDDEN")), 20.0, 1e-6);
    near(total_length(&on(&d, "VISIBLE")), 80.0 + 100.0 - 20.0, 1e-6);
}

#[test]
fn a_cup_in_a_block_hides_its_own_far_side() {
    let block = Brep::box_centered(DVec3::ZERO, DVec3::new(60.0, 50.0, 30.0)).unwrap();
    let cup = block.difference(&Brep::sphere(DVec3::new(0.0, 0.0, 20.0), 18.0).unwrap(), 0.01).unwrap();
    let d = view_drawing(&[src(cup)], &view("iso")).unwrap();
    // The rim and nine edges show; the cup's round underside and three edges don't.
    let (visible, hidden) = (on(&d, "VISIBLE"), on(&d, "HIDDEN"));
    assert_eq!((visible.len(), hidden.len()), (10, 4), "{visible:?} {hidden:?}");
    assert!(!visible.iter().any(|s| matches!(s, Shape::Arc { .. })));
}

#[test]
fn a_drilled_cylinder_shows_where_the_drill_comes_out() {
    let post = Brep::cylinder(DVec3::ZERO, 20.0, 60.0).unwrap();
    let drill = Brep::cylinder(DVec3::new(0.0, 0.0, -40.0), 8.0, 80.0).unwrap();
    let drill = drill.rotate_axis(DVec3::ZERO, DVec3::Y, 90.0).unwrap().translate(DVec3::new(0.0, 0.0, 30.0)).unwrap();
    let d = view_drawing(&[src(post.difference(&drill, 0.01).unwrap())], &view("front")).unwrap();
    // The drill takes the sides away between its two hidden lines, 16 apart and 40 long.
    near(total_length(&on(&d, "HIDDEN")), 80.0, 1e-6);
    let (lo, hi) = d.bounds().unwrap();
    assert!(lo.distance(DVec2::new(-20.0, 0.0)) < 1e-9 && hi.distance(DVec2::new(20.0, 60.0)) < 1e-9);
    let upright = |a: DVec2, b: DVec2| if (a.x - b.x).abs() < 1e-4 { a.distance(b) } else { 0.0 };
    let sides: f64 = on(&d, "VISIBLE")
        .iter()
        .map(|s| match s {
            Shape::Line(a, b) => upright(*a, *b),
            Shape::Path(p) => p.segments().map(|(a, b, _)| upright(a, b)).sum(),
            _ => 0.0,
        })
        .sum();
    near(sides, 2.0 * (60.0 - 16.0), 1e-3);
}

fn section(origin: DVec3, look: DVec3, beyond: bool) -> SectionSpec {
    SectionSpec {
        origin,
        view: ViewSpec { frame: ViewFrame::looking(look).unwrap(), hidden: false, crease_deg: 30.0, prefixes: vec![] },
        beyond,
        depth: 0.0,
        hatch: true,
    }
}

#[test]
fn plan_cut_through_the_hole_has_exact_outlines_and_area() {
    let d = section_drawing(&[src(plate(100.0, 60.0, 10.0, 12.5))], &section(DVec3::new(0.0, 0.0, 5.0), DVec3::NEG_Z, false)).unwrap();
    let cut = on(&d, "CUT");
    assert_eq!(cut.len(), 2, "{cut:?}");
    assert!(cut.iter().any(|s| matches!(s, Shape::Circle { center, radius } if center.length() < 1e-9 && (radius - 12.5).abs() < 1e-9)));
    assert!(cut.iter().any(|s| matches!(s, Shape::Path(p) if p.closed && p.vertices.len() == 4 && (p.area().abs() - 6000.0).abs() < 1e-6)));
    let hatch = on(&d, "HATCH");
    let [Shape::Hatch(loops)] = hatch[..] else { panic!("{hatch:?}") };
    assert_eq!(loops.len(), 2, "outline and hole");
    near(loops[0].area().abs() - loops[1].area().abs(), 6000.0 - PI * 12.5 * 12.5, 1e-6);
}

#[test]
fn vertical_section_shows_the_hole_wall_behind() {
    let d = section_drawing(&[src(plate(100.0, 60.0, 10.0, 12.5))], &section(DVec3::ZERO, DVec3::Y, true)).unwrap();
    assert_eq!(on(&d, "CUT").len(), 2);
    assert_eq!(on(&d, "HATCH").len(), 2);
    // Between the two cut halves only the hole's far rims show: two lines 25 long.
    let beyond = on(&d, "VISIBLE");
    assert_eq!(beyond.len(), 2, "{beyond:?}");
    near(total_length(&beyond), 50.0, 1e-6);
}

#[test]
fn section_of_a_sphere_and_a_slanted_cylinder() {
    let ball = src(Brep::sphere(DVec3::ZERO, 10.0).unwrap());
    let d = section_drawing(&[ball], &section(DVec3::new(0.0, 0.0, 6.0), DVec3::NEG_Z, false)).unwrap();
    let Shape::Circle { radius, .. } = on(&d, "CUT")[0] else { panic!("{:?}", d.entities) };
    near(*radius, 8.0, 1e-9);

    // A plane at 45 degrees cuts a cylinder in an ellipse of area pi r^2 sqrt(2).
    let rod = src(Brep::cylinder(DVec3::new(0.0, 0.0, -50.0), 10.0, 100.0).unwrap());
    let curves = section_curves(&rod, DVec3::ZERO, DVec3::new(1.0, 0.0, 1.0), 1e-4).unwrap();
    assert_eq!(curves.len(), 1);
    assert!(curves[0].is_closed());
    for p in curves[0].points() {
        near(p.truncate().length(), 10.0, 1e-9);
        near(p.x + p.z, 0.0, 1e-9);
    }
}

#[test]
fn mesh_sections_close_and_follow_vertices() {
    // A plane through a tetrahedron's vertices and edges still gives clean closed outlines.
    let cube = src(Mesh::box_centered(DVec3::ZERO, DVec3::splat(2.0)).unwrap());
    let diagonal = section_curves(&cube, DVec3::ZERO, DVec3::new(1.0, -1.0, 0.0), 0.0).unwrap();
    assert_eq!(diagonal.len(), 1);
    assert!(diagonal[0].is_closed());
    assert_eq!(diagonal[0].points().len(), 4);
    near(diagonal[0].length().unwrap(), 2.0 * (2.0 + 8.0f64.sqrt()), 1e-9);
    // The cut takes the material behind the plane: present under the top face, absent under the bottom.
    let at = |z: f64| section_curves(&cube, DVec3::new(0.0, 0.0, z), DVec3::Z, 0.0).unwrap().len();
    assert_eq!((at(1.0), at(-1.0), at(1.5)), (1, 0, 0));
    // An open sheet is cut in an open curve.
    let sheet = src(Mesh::plane(DVec3::ZERO, 4.0, 4.0, 3, 3).unwrap());
    let c = section_curves(&sheet, DVec3::new(0.3, 0.0, 0.0), DVec3::X, 0.0).unwrap();
    assert_eq!((c.len(), c[0].is_closed(), c[0].points().len()), (1, false, 2));
    near(c[0].length().unwrap(), 4.0, 1e-9);
}

#[test]
fn contours_are_evenly_spaced() {
    let cone = src(Mesh::cylinder(DVec3::ZERO, 5.0, 10.0, 24).unwrap());
    let levels = contour_curves(&cone, DVec3::ZERO, DVec3::Z, 2.5, 0.0).unwrap();
    assert_eq!(levels.iter().map(|l| l.0).collect::<Vec<_>>(), [2.5, 5.0, 7.5, 10.0]);
    assert!(levels.iter().all(|l| l.1.len() == 1 && l.1[0].points().iter().all(|p| (p.z - l.0).abs() < 1e-12)));
    assert!(contour_curves(&cone, DVec3::ZERO, DVec3::Z, 1e-6, 0.0).is_err());
}

#[test]
fn bulges_measure_and_flatten_like_arcs() {
    // A half disc: a straight diameter and a half turn.
    let p = Path { vertices: vec![(DVec2::new(-2.0, 0.0), 0.0), (DVec2::new(2.0, 0.0), 1.0)], closed: true };
    near(p.area(), 2.0 * PI, 1e-12);
    assert!(p.flatten(1e-3).iter().all(|q| q.y >= -1e-12 && q.length() <= 2.0 + 1e-9));
    let (lo, hi) = Shape::Path(p.clone()).bounds(1.0).unwrap();
    assert!(lo.distance(DVec2::new(-2.0, 0.0)) < 1e-12 && hi.distance(DVec2::new(2.0, 2.0)) < 1e-12);
    let circle = Path { vertices: vec![(DVec2::X, 1.0), (DVec2::NEG_X, 1.0)], closed: true };
    let (c, r) = circle.as_circle().unwrap();
    assert!(c.length() < 1e-12);
    near(r, 1.0, 1e-12);
    assert!(p.as_circle().is_none());
}

#[test]
fn hatch_lines_stay_inside_and_skip_holes() {
    let rect = |s: f64| Path {
        vertices: [(-s, -s), (s, -s), (s, s), (-s, s)].map(|(x, y)| (DVec2::new(x, y), 0.0)).to_vec(),
        closed: true,
    };
    let lines = hatch_lines(&[rect(10.0), rect(4.0)], 0.5, 1e-3);
    // Lines spaced s apart cover an area of about s times their length.
    near(lines.iter().map(|(a, b)| a.distance(*b)).sum::<f64>() * 0.5, 400.0 - 64.0, 4.0);
    assert!(lines.iter().all(|(a, b)| {
        let m = 0.5 * (*a + *b);
        m.abs().max_element() <= 10.0 && m.abs().max_element() >= 4.0 - 1e-9
    }));
}

#[test]
fn scales_and_sheets() {
    let big = view_drawing(&[src(Mesh::box_centered(DVec3::ZERO, DVec3::new(8000.0, 6000.0, 3000.0)).unwrap())], &view("top")).unwrap();
    assert_eq!(big.resolved_scale(), 50.0);
    assert_eq!(scale_label(50.0), "1:50");
    assert_eq!(scale_label(0.5), "2:1");
    let front = view_drawing(&[src(Mesh::box_centered(DVec3::ZERO, DVec3::new(8000.0, 6000.0, 3000.0)).unwrap())], &view("front")).unwrap();
    let s = sheet(&[&big, &front], Arrange::Row, 0.0, &["PLAN", "FRONT"], 0.0, None).unwrap();
    assert_eq!(s.plot_scale, 50.0);
    let (lo, hi) = s.bounds().unwrap();
    near(lo.x, -4000.0, 1e-6);
    assert!(hi.x - lo.x <= 380.0 * s.plot_scale);
    let texts: Vec<_> = on(&s, "TEXT").iter().map(|t| if let Shape::Text { text, .. } = t { text.clone() } else { panic!() }).collect();
    assert_eq!(texts[0], "PLAN");
    assert_eq!(texts[1], format!("SCALE {}", scale_label(s.plot_scale)));
    // Bottoms are level in a row, and lines stay 1:1.
    let bottoms: Vec<f64> = s.entities.iter().filter_map(|e| match e.shape { Shape::Line(a, b) if a.y == b.y => Some(a.y), _ => None }).collect();
    assert!(bottoms.iter().filter(|y| (**y + 3000.0).abs() < 1e-6).count() == 2, "{bottoms:?}");
    let over = sheet(&[&big, &front], Arrange::Overlay, 0.0, &[], 20.0, None).unwrap();
    assert_eq!((over.plot_scale, over.entities.len()), (20.0, big.entities.len() + front.entities.len()));
}

#[test]
fn dxf_is_complete_and_escapes_text() {
    let mut d = Drawing::default();
    let l = d.layer(Layer::new("แปลน", 7, Linetype::Hidden, 24));
    d.push(l, Shape::Arc { center: DVec2::ZERO, radius: 5.0, start: -FRAC_PI_2, end: 0.0 });
    d.push(l, Shape::title(DVec2::ZERO, 5.0, "ชั้น 1 (A)".into()));
    let mut out = Vec::new();
    write_dxf(&d, &mut out).unwrap();
    let text = String::from_utf8(out).unwrap();
    assert!(text.is_ascii());
    assert!(text.contains("\\U+0E41\\U+0E1B\\U+0E25\\U+0E19"));
    assert!(text.contains("\\U+0E0A\\U+0E31\\U+0E49\\U+0E19 1 (A)"));
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.len() % 2, 0);
    // The arc keeps its direction: from 270 to 0 degrees.
    let arc = lines.iter().position(|l| *l == "AcDbArc").unwrap();
    assert_eq!(&lines[arc + 1..arc + 5], &[" 50", "270.0", " 51", "0.0"]);
    // Handles are unique.
    let mut handles: Vec<&str> = lines.chunks(2).filter(|p| matches!(p[0].trim(), "5" | "105")).map(|p| p[1]).skip(1).collect();
    let n = handles.len();
    handles.sort_unstable();
    handles.dedup();
    assert_eq!(handles.len(), n);
}

#[test]
fn svg_is_real_size() {
    let mut d = view_drawing(&[src(Mesh::box_centered(DVec3::ZERO, DVec3::new(100.0, 60.0, 40.0)).unwrap())], &view("top")).unwrap();
    d.plot_scale = 1.0;
    let mut out = Vec::new();
    write_svg(&d, &mut out).unwrap();
    let text = String::from_utf8(out).unwrap();
    assert!(text.contains(r#"width="120mm" height="80mm" viewBox="0 0 120 80""#), "{text}");
    assert!(text.contains(r#"data-layer="VISIBLE""#));
}

#[test]
fn svg_lines_have_their_true_width() {
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    for (name, weight) in [("ZERO", 0), ("THIN", 5), ("THICK", 50)] {
        let layer = d.layer(Layer::new(name, 7, Linetype::Continuous, weight));
        d.push(layer, Shape::Line(DVec2::ZERO, DVec2::new(1000.0, 500.0)));
    }
    let mut out = Vec::new();
    write_svg(&d, &mut out).unwrap();
    let text = String::from_utf8(out).unwrap();
    // On a drawing 1:50, in its own millimetres. A width of 0 would not be drawn at all.
    for (name, width) in [("ZERO", "2.5"), ("THIN", "2.5"), ("THICK", "25")] {
        let group = text.lines().find(|l| l.contains(&format!(r#"data-layer="{name}""#))).unwrap();
        assert!(group.contains(&format!(r#"stroke-width="{width}""#)), "{group}");
    }
}

#[test]
fn refuses_bad_input() {
    let cube = || src(Mesh::box_centered(DVec3::ZERO, DVec3::ONE).unwrap());
    assert!(ViewFrame::named("sideways").is_err());
    assert!(ViewFrame::looking(DVec3::ZERO).is_err());
    assert!(view_drawing(&[], &view("top")).is_err());
    let missed = section_drawing(&[cube()], &section(DVec3::new(0.0, 0.0, -9.0), DVec3::NEG_Z, true)).unwrap_err();
    assert!(missed.to_string().contains("misses the geometry"), "{missed}");
    assert!(Source::new(&Value::Number(1.0), 0.0).is_err());
    assert!(write_dxf(&Drawing::default(), &mut Vec::new()).is_err());
    assert_eq!(layer_name(" A/B:C* "), "A_B_C_");
}
