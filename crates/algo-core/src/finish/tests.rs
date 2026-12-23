//! Reference values marked "OpenCascade" come from OpenCascade 7.8 (through the OCP bindings):
//! `BRepFilletAPI_MakeFillet` / `MakeChamfer` / `BRepOffsetAPI_MakeOffsetShape` on the same
//! solid and edges, measured with `BRepGProp` at 1e-9. The others are exact by hand.

use std::f64::consts::PI;

use glam::DVec3;

use super::*;
use crate::geometry::Polyline;

fn bx() -> Brep {
    Brep::box_centered(DVec3::splat(5.0), DVec3::splat(10.0)).unwrap()
}

fn sel(b: &Brep, s: &str) -> Vec<usize> {
    select_edges(&edge_list(b).unwrap(), s, &[]).unwrap()
}

fn vol(b: &Brep) -> f64 {
    measure(b, None).unwrap().volume
}

fn poly(p: &[(f64, f64)]) -> Polyline {
    Polyline::new(p.iter().map(|&(x, y)| DVec3::new(x, y, 0.0)).collect(), true).unwrap()
}

fn l_prism() -> Brep {
    Brep::extrude_curve(
        &poly(&[(0., 0.), (10., 0.), (10., 3.), (3., 3.), (3., 10.), (0., 10.)]),
        DVec3::new(0., 0., 4.),
    )
    .unwrap()
}

fn hex_prism(lean: f64) -> Brep {
    let pts = (0..6)
        .map(|i| {
            let a = i as f64 * PI / 3.0;
            DVec3::new(5.0 * a.cos(), 5.0 * a.sin(), 0.0)
        })
        .collect();
    Brep::extrude_curve(&Polyline::new(pts, true).unwrap(), DVec3::new(lean, 0., 6.)).unwrap()
}

fn close(a: f64, b: f64, rel: f64) {
    assert!((a - b).abs() <= rel * b.abs(), "{a} vs {b} (rel {:e})", (a - b).abs() / b.abs());
}

fn err_of(r: Result<Brep>) -> String {
    r.unwrap_err().to_string()
}

#[test]
fn measure_box_cylinder_and_centroid() {
    let b = Brep::box_centered(DVec3::new(1.0, 2.0, 3.0), DVec3::new(2.0, 3.0, 4.0)).unwrap();
    let m = measure(&b, None).unwrap();
    close(m.volume, 24.0, 1e-14);
    close(m.area, 52.0, 1e-14);
    assert!((m.centroid - DVec3::new(1.0, 2.0, 3.0)).length() < 1e-12);
    let c = Brep::cylinder(DVec3::new(0.0, 0.0, 1e6), 3.5, 6.0).unwrap();
    let m = measure(&c, None).unwrap();
    close(m.volume, PI * 3.5 * 3.5 * 6.0, 2e-7);
    close(m.area, 2.0 * PI * 3.5 * 3.5 + 2.0 * PI * 3.5 * 6.0, 2e-7);
    assert!((m.centroid - DVec3::new(0.0, 0.0, 1e6 + 3.0)).length() < 1e-5);
    // An L: the centre of mass of two rectangles.
    let m = measure(&l_prism(), None).unwrap();
    close(m.volume, (30.0 + 21.0) * 4.0, 1e-14);
    let cx = (30.0 * 5.0 + 21.0 * 1.5) / 51.0;
    assert!((m.centroid - DVec3::new(cx, cx, 2.0)).length() < 1e-12);
    assert!(measure(&c, Some(-1.0)).is_err());
}

/// A profile in radius and height, revolved around Z.
fn revolved(profile: &[(f64, f64)]) -> Brep {
    let pts = profile.iter().map(|&(r, z)| DVec3::new(r, 0.0, z)).collect();
    Brep::revolve_curve(&Polyline::new(pts, true).unwrap(), DVec3::ZERO, DVec3::Z, 360.0).unwrap()
}

fn block(lo: [f64; 3], hi: [f64; 3]) -> Brep {
    let (lo, hi) = (DVec3::from(lo), DVec3::from(hi));
    Brep::box_centered((lo + hi) * 0.5, hi - lo).unwrap()
}

fn assert_props(b: &Brep, area: f64, volume: f64, centroid: DVec3, rel: f64) {
    let m = measure(b, None).unwrap();
    close(m.area, area, rel);
    close(m.volume, volume, rel);
    let off = (m.centroid - centroid).length();
    assert!(off < 10.0 * rel * (1.0 + centroid.length()), "{} vs {centroid} ({off:e})", m.centroid);
}

/// A straight cut across a revolved ring's flat end runs in one piece from rim to rim and is
/// bent in the end's radius and angle.
#[test]
fn measure_ring_cut_by_a_box() {
    let ring = revolved(&[(3.0, 0.0), (5.0, 0.0), (5.0, 2.0), (3.0, 2.0)]);
    let cut = ring.difference(&block([2.0, -1.5, -1.0], [6.0, 1.5, 3.0]), 0.01).unwrap();
    // By hand: the band |y| < 1.5 takes strip(5) - strip(3) out of each end.
    let h: f64 = 1.5;
    let strip = |r: f64| h * (r * r - h * h).sqrt() + r * r * (h / r).asin();
    let side = |r: f64| (r * r - h * h).sqrt();
    let end = 16.0 * PI - (strip(5.0) - strip(3.0));
    let rims = 16.0 * PI - 2.0 * (5.0 * (h / 5.0).asin() + 3.0 * (h / 3.0).asin());
    let area = 2.0 * end + 2.0 * rims + 4.0 * (side(5.0) - side(3.0));
    let volume = 2.0 * end;
    let centroid = DVec3::new(-16.0 * h / end, 0.0, 1.0);
    assert_props(&cut, area, volume, centroid, 1e-9);
    // The same solid elsewhere, and stretched along the ends' normal and across it.
    let (at, axis) = (DVec3::new(100.0, -50.0, 20.0), DVec3::new(1.0, 2.0, 3.0));
    let moved = cut.translate(at).unwrap().rotate_axis(at, axis, 40.0).unwrap();
    let turned = glam::DQuat::from_axis_angle(axis.normalize(), 40f64.to_radians()) * centroid;
    assert_props(&moved, area, volume, at + turned, 1e-8);
    let by = DVec3::new(1.5, 0.7, 2.0);
    let stretched = measure(&cut.scale_about(DVec3::ZERO, by).unwrap(), None).unwrap();
    close(stretched.volume, volume * by.element_product(), 3e-7);
    assert!((stretched.centroid - centroid * by).length() < 1e-6, "{}", stretched.centroid);
}

/// Cuts that miss the hole start and end on the same rim: straight in the end's parameters,
/// they run along that rim.
#[test]
fn measure_pieces_of_a_ring_and_a_disc_cut_by_a_plane() {
    // Of a circle of radius r: the part beyond y = d and that part's first moment in y.
    let beyond = |r: f64, d: f64| r * r * (d / r).acos() - d * (r * r - d * d).sqrt();
    let moment = |r: f64, d: f64| 2.0 / 3.0 * (r * r - d * d).powf(1.5);
    let ring = revolved(&[(3.0, 0.0), (5.0, 0.0), (5.0, 2.0), (3.0, 2.0)]);
    let disc = revolved(&[(0.0, 0.0), (5.0, 0.0), (5.0, 2.0), (0.0, 2.0)]);
    for (solid, whole, d) in [(&ring, 16.0 * PI, 3.5), (&ring, 16.0 * PI, 4.5), (&disc, 25.0 * PI, 1.0)] {
        let half = block([-6.0, d, -1.0], [6.0, 7.0, 3.0]);
        let chord = 2.0 * (25.0 - d * d).sqrt();
        let arc = 10.0 * (d / 5.0).acos();
        let (end, m) = (beyond(5.0, d), moment(5.0, d));
        let piece = solid.intersection(&half, 0.01).unwrap();
        assert_props(&piece, 2.0 * (end + arc + chord), 2.0 * end, DVec3::new(0.0, m / end, 1.0), 1e-8);
        let rest = whole - end;
        let hole = if whole < 60.0 { 6.0 * PI } else { 0.0 };
        let area = 2.0 * (rest + 10.0 * PI - arc + hole + chord);
        let other = solid.difference(&half, 0.01).unwrap();
        assert_props(&other, area, 2.0 * rest, DVec3::new(0.0, -m / rest, 1.0), 1e-8);
    }
}

/// The mesh spans a cone's tip with triangles a third of a turn wide.
#[test]
fn measure_cut_cone() {
    let cone = revolved(&[(0.0, 0.0), (5.0, 0.0), (0.0, 6.0)]);
    let slant = 61f64.sqrt();
    assert_props(&cone, PI * 5.0 * (5.0 + slant), 50.0 * PI, DVec3::new(0.0, 0.0, 1.5), 1e-6);
    let half = block([-6.0, 1.0, -1.0], [6.0, 7.0, 7.0]);
    let below = cone.difference(&half, 0.01).unwrap();
    // The discs of the cone short of y = 1, integrated over the height.
    let m = measure(&below, None).unwrap();
    close(m.volume, 107.286_657_653, 1e-8);
    assert!((m.centroid - DVec3::new(0.0, -1.033_816_975, 1.609_485_343)).length() < 1e-6, "{}", m.centroid);
    let above = measure(&cone.intersection(&half, 0.01).unwrap(), None).unwrap();
    close(above.volume + m.volume, 50.0 * PI, 1e-8);
}

/// Tilted cuts leave edges that are only fitted curves, met within the search's own accuracy.
#[test]
fn measure_the_two_pieces_of_a_tilted_cut() {
    let cone = revolved(&[(0.0, 0.0), (5.0, 0.0), (0.0, 4.0)]);
    let at = DVec3::new(3.5, 4.5, 2.5);
    let tool = Brep::box_centered(at, DVec3::new(6.5, 4.0, 7.5))
        .unwrap()
        .rotate_axis(at, DVec3::new(0.3, -0.4, 1.0), 35.0)
        .unwrap();
    let whole = measure(&cone, None).unwrap();
    let rest = measure(&cone.difference(&tool, 0.01).unwrap(), None).unwrap();
    let piece = measure(&cone.intersection(&tool, 0.01).unwrap(), None).unwrap();
    close(whole.volume - rest.volume, piece.volume, 1e-6);
    let moment = whole.centroid * whole.volume - rest.centroid * rest.volume;
    assert!((moment / piece.volume - piece.centroid).length() < 3e-5, "{}", piece.centroid);
}

/// Where a cut leaves a face that narrows to a point, the chords of its two sides cross, and the
/// kernel's mesh of it leaves out a corner.
/// `profile` turned around Z, then turned about `axis` and moved.
fn placed(profile: &[(f64, f64)], axis: [f64; 3], angle: f64, by: [f64; 3]) -> Brep {
    let turned = revolved(profile).rotate_axis(DVec3::ZERO, axis.into(), angle).unwrap();
    turned.translate(by.into()).unwrap()
}

/// Cuts that just touch a seam leave a face whose outline crosses itself by a few thousandths.
/// Volumes from OpenCascade.
#[test]
fn measure_cuts_that_graze_a_seam() {
    let ring = [(2.975, -1.1795), (4.094, -1.1795), (3.7583, 1.1795), (2.975, 1.1795)];
    let ring = placed(&ring, [-0.2673, 0.6425, -0.8372], 263.6849, [0.8183, 0.2977, 2.0142]);
    let rod = Brep::cylinder(DVec3::new(0.0, 0.0, -3.926), 2.411, 7.852).unwrap();
    let rod = rod.rotate_axis(DVec3::ZERO, DVec3::new(-1.0193, 0.9502, 0.4656), 333.4656).unwrap();
    let rod = rod.translate(DVec3::new(0.5046, 1.7587, -0.2885)).unwrap();
    for tolerance in [0.01, 0.003] {
        close(vol(&ring.difference(&rod, tolerance).unwrap()), 41.097905216, 1e-6);
    }

    let cone = [(0.0, -3.7545), (2.069, -3.7545), (1.844, 3.7545), (0.0, 3.7545)];
    let cone = placed(&cone, [-0.6763, 0.9627, 0.4147], 68.9445, [0.9217, 1.3025, 0.522]);
    let ring = [(2.453, -1.8125), (4.07, -1.8125), (3.5849, 1.8125), (2.453, 1.8125)];
    let ring = placed(&ring, [1.8617, 0.8848, -1.6489], 131.3984, [2.0491, 2.1341, -1.453]);
    let cut = cone.difference(&ring, 0.01).unwrap();
    close(vol(&cut), 69.989684711, 1e-6);
    let mut file = Vec::new();
    crate::write_step(&[&cut], &mut file).unwrap();
    let read = crate::step_import::read_step(std::str::from_utf8(&file).unwrap(), 1.0).unwrap();
    close(vol(&read.breps[0]), 69.989684711, 1e-6);
}

#[test]
fn measure_faces_that_narrow_to_a_point() {
    let ring = revolved(&[(3.4, -1.3), (5.4, -1.3), (4.8, 1.3), (3.4, 1.3)])
        .rotate_axis(DVec3::ZERO, DVec3::new(-0.9, 1.5, 0.1), 220.0)
        .unwrap()
        .translate(DVec3::new(0.9, 1.2, -0.9))
        .unwrap();
    let outline = poly(&[(-3.85, -2.6), (3.85, -2.6), (3.85, -0.5), (-1.75, -0.5), (-1.75, 2.6), (-3.85, 2.6)]);
    let angle = Brep::extrude_curve(&outline, DVec3::new(0.0, 0.0, 5.6))
        .unwrap()
        .translate(DVec3::new(0.0, 0.0, -2.8))
        .unwrap()
        .rotate_axis(DVec3::ZERO, DVec3::new(-1.8, 0.7, 0.5), 170.0)
        .unwrap()
        .translate(DVec3::new(1.3, 0.0, 0.8))
        .unwrap();
    // By hand: a cone's frustum less the round hole, and the L's area times its length.
    let ring_volume = PI * 2.6 * ((5.4 * 5.4 + 5.4 * 4.8 + 4.8 * 4.8) / 3.0 - 3.4 * 3.4);
    let angle_volume = (7.7 * 2.1 + 2.1 * 3.1) * 5.6;
    let both = vol(&ring.intersection(&angle, 0.01).unwrap());
    close(vol(&ring.difference(&angle, 0.01).unwrap()) + both, ring_volume, 1e-7);
    close(vol(&ring.union(&angle, 0.01).unwrap()) + both, ring_volume + angle_volume, 1e-7);
}

#[test]
fn box_blends_match_opencascade() {
    let b = bx();
    // (selector, fillet volume, chamfer volume, faces) from OpenCascade.
    let cases = [
        ("all", 907.704_995, 802.666_666_666_666_7, 26),
        ("at:+z", 968.731_556_9, 930.666_666_666_666_6, 10),
        ("at:+z & at:-y", 991.415_926_535_9, 980.0, 7),
        ("at:+z, parallel:z", 936.684_349_4, 861.333_333_333_333_3, 18),
    ];
    for (s, vf, vc, faces) in cases {
        let edges = sel(&b, s);
        let f = fillet(&b, &edges, 2.0).unwrap();
        close(vol(&f), vf, 3e-7);
        assert_eq!(f.stats().face_count, faces, "{s}");
        let c = chamfer(&b, &edges, 2.0).unwrap();
        close(vol(&c), vc, 1e-13);
        assert_eq!(c.stats().face_count, faces, "{s}");
    }
}

#[test]
fn prism_blends_match_opencascade() {
    let l = l_prism();
    close(vol(&fillet(&l, &sel(&l, "parallel:z"), 1.0).unwrap()), 200.566_371, 3e-7);
    close(vol(&fillet(&l, &sel(&l, "at:+z"), 1.0).unwrap()), 195.799_408, 3e-7);
    // A concave edge gains material.
    close(vol(&fillet(&l, &sel(&l, "concave"), 1.5).unwrap()), 205.931_417, 3e-7);
    close(vol(&chamfer(&l, &sel(&l, "concave"), 1.5).unwrap()), 208.5, 1e-13);
    let h = hex_prism(0.0);
    let all = fillet(&h, &sel(&h, "all"), 1.0).unwrap();
    close(vol(&all), 375.779_483, 3e-7);
    assert_eq!(all.stats().face_count, 38);
    close(vol(&chamfer(&h, &sel(&h, "at:+z"), 1.0).unwrap()), 375.866_132, 1e-9);
    // Ball corners at a leaning prism's corners.
    let t = hex_prism(1.5);
    close(vol(&fillet(&t, &sel(&t, "all"), 0.8).unwrap()), 380.083_753, 3e-7);
}

#[test]
fn blends_refuse_what_they_cannot_build() {
    let t = hex_prism(1.5);
    let e = err_of(fillet(&t, &sel(&t, "at:+z"), 0.8));
    assert!(e.contains("not mirror-symmetric"), "{e}");
    let holed = Brep::extrude_curve_with_holes(
        &poly(&[(0., 0.), (12., 0.), (12., 8.), (0., 8.)]),
        &[poly(&[(4., 2.), (4., 6.), (8., 6.), (8., 2.)])],
        DVec3::new(0., 0., 3.),
    )
    .unwrap();
    let e = err_of(fillet(&holed, &sel(&holed, "all"), 0.5));
    assert!(e.contains("mix convex and concave"), "{e}");
    let b = bx();
    let e = err_of(fillet(&b, &sel(&b, "all"), 6.0));
    assert!(e.contains("too big"), "{e}");
    let c = Brep::cylinder(DVec3::ZERO, 2.0, 3.0).unwrap();
    let e = err_of(fillet(&c, &[0], 0.5));
    assert!(e.contains("curved face") || e.contains("not straight"), "{e}");
    assert!(blendable_edges(&c).unwrap().is_empty());
    assert!(fillet(&b, &[99], 1.0).is_err());
    assert!(fillet(&b, &[0], 0.0).is_err());
    assert!(fillet(&b, &[], 1.0).is_err());
}

#[test]
fn blends_far_from_origin_and_deterministic() {
    let far = Brep::box_centered(DVec3::new(1e7, -3e6, 5e5), DVec3::new(8.0, 6.0, 4.0)).unwrap();
    let f = fillet(&far, &sel(&far, "all"), 1.0).unwrap();
    close(vol(&f), 177.887_902, 3e-7);
    let step = |b: &Brep| {
        let mut out = Vec::new();
        crate::brep::write_step(&[b], &mut out).unwrap();
        String::from_utf8(out).unwrap().lines().skip(4).collect::<Vec<_>>().join("\n")
    };
    let g = fillet(&far, &sel(&far, "all"), 1.0).unwrap();
    assert_eq!(step(&f), step(&g));
}

#[test]
fn offsets_match_exact_and_opencascade() {
    let b = bx();
    close(vol(&offset(&b, 1.0).unwrap()), 1728.0, 1e-13);
    close(vol(&offset(&b, -1.0).unwrap()), 512.0, 1e-13);
    let l = l_prism();
    close(vol(&offset(&l, 0.5).unwrap()), 360.0, 1e-13);
    close(vol(&offset(&l, -0.5).unwrap()), 96.0, 1e-13);
    let c = Brep::cylinder(DVec3::ZERO, 3.0, 5.0).unwrap();
    close(vol(&offset(&c, 0.5).unwrap()), PI * 3.5 * 3.5 * 6.0, 4e-7);
    // A filleted box shrunk by 1 is the 8 mm box filleted at radius 1.
    let edges = sel(&b, "all");
    let shrunk = offset(&fillet(&b, &edges, 2.0).unwrap(), -1.0).unwrap();
    let small = Brep::box_centered(DVec3::splat(5.0), DVec3::splat(8.0)).unwrap();
    let direct = fillet(&small, &sel(&small, "all"), 1.0).unwrap();
    close(vol(&shrunk), vol(&direct), 1e-7);
    close(vol(&shrunk), 492.737_444, 3e-7);
    // A box with a round hole through it (OpenCascade cannot offset this one).
    let holed = Brep::box_centered(DVec3::new(0., 0., 2.), DVec3::new(10., 8., 4.))
        .unwrap()
        .difference(&Brep::cylinder(DVec3::new(1., 0., -1.), 2.0, 6.0).unwrap(), 1e-6)
        .unwrap();
    let grown = offset(&holed, 0.3).unwrap();
    close(vol(&grown), 10.6 * 8.6 * 4.6 - PI * 1.7 * 1.7 * 4.6, 2e-7);
}

#[test]
fn offsets_refuse_what_they_cannot_build() {
    let plate = Brep::box_centered(DVec3::ZERO, DVec3::new(10., 10., 1.)).unwrap();
    let e = err_of(offset(&plate, -0.6));
    assert!(e.contains("inside out"), "{e}");
    let ball = Brep::sphere(DVec3::ZERO, 3.0).unwrap();
    let e = err_of(offset(&ball, 0.5));
    assert!(e.contains("hemisphere"), "{e}");
    let b = bx();
    let fb = fillet(&b, &sel(&b, "all"), 2.0).unwrap();
    let e = err_of(offset(&fb, -2.5));
    assert!(e.contains("shrink away"), "{e}");
    assert!(offset(&b, 0.0).is_err());
}

#[test]
fn shells_match_exact_and_opencascade() {
    let b = bx();
    let fl = face_list(&b).unwrap();
    let top = select_faces(&fl, "normal:+z", &[]).unwrap();
    assert_eq!(top.len(), 1);
    let closed = shell(&b, 1.0, &[]).unwrap();
    close(vol(&closed), 488.0, 1e-13);
    assert_eq!(closed.stats().shell_count, 2);
    close(vol(&shell(&b, 1.0, &top).unwrap()), 424.0, 1e-13);
    let l = l_prism();
    let top = select_faces(&face_list(&l).unwrap(), "normal:+z", &[]).unwrap();
    close(vol(&shell(&l, 0.5, &top).unwrap()), 92.0, 1e-13);
    // Rounded corners stay rounded inside: a tray.
    let rounded = fillet(&b, &sel(&b, "parallel:z"), 2.0).unwrap();
    let top = select_faces(&face_list(&rounded).unwrap(), "normal:+z", &[]).unwrap();
    let tray = shell(&rounded, 0.5, &top).unwrap();
    let outer = (100.0 - (4.0 - PI) * 4.0) * 10.0;
    let inner = (81.0 - (4.0 - PI) * 2.25) * 9.5;
    close(vol(&tray), outer - inner, 2e-7);
    // A top face that a fillet runs into tangentially cannot be opened.
    let fb = fillet(&b, &sel(&b, "all"), 2.0).unwrap();
    let top = select_faces(&face_list(&fb).unwrap(), "normal:+z", &[]).unwrap();
    let e = err_of(shell(&fb, 0.5, &top));
    assert!(e.contains("tangentially"), "{e}");
    let plate = Brep::box_centered(DVec3::ZERO, DVec3::new(10., 10., 1.)).unwrap();
    assert!(shell(&plate, 0.6, &[]).is_err());
    assert!(shell(&b, 1.0, &[0, 1, 2, 3, 4, 5]).is_err());
}

#[test]
fn selectors_pick_edges_and_faces() {
    let b = bx();
    let edges = edge_list(&b).unwrap();
    assert_eq!(edges.len(), 12);
    assert_eq!(sel(&b, "all").len(), 12);
    assert_eq!(sel(&b, "at:+z").len(), 4);
    assert_eq!(sel(&b, "parallel:z").len(), 4);
    assert_eq!(sel(&b, "parallel:x & at:+z").len(), 2);
    assert_eq!(sel(&b, "parallel:x & at:+z, parallel:z").len(), 6);
    assert_eq!(sel(&b, "convex").len(), 12);
    assert!(sel(&b, "concave").is_empty());
    assert_eq!(sel(&b, "0 3").len(), 2);
    assert!(select_edges(&edges, "12", &[]).is_err());
    assert!(select_edges(&edges, "sideways", &[]).is_err());
    let near = select_edges(&edges, "", &[DVec3::new(5.0, 0.0, 10.2)]).unwrap();
    assert_eq!(near.len(), 1);
    let m = edges[near[0]].midpoint;
    assert!((m - DVec3::new(5.0, 0.0, 10.0)).length() < 1e-9, "{m}");
    let faces = face_list(&b).unwrap();
    assert_eq!(faces.len(), 6);
    assert_eq!(select_faces(&faces, "normal:z", &[]).unwrap().len(), 2);
    assert_eq!(select_faces(&faces, "at:-x", &[]).unwrap().len(), 1);
    assert_eq!(select_faces(&faces, "", &[DVec3::new(5.0, 5.0, -1.0)]).unwrap().len(), 1);
    let f = select_faces(&faces, "at:-z", &[]).unwrap()[0];
    close(faces[f].area, 100.0, 1e-12);
    assert!((faces[f].center - DVec3::new(5.0, 5.0, 0.0)).length() < 1e-9);
}

#[test]
fn imported_bracket_offsets_and_shells_by_hand() {
    // The STEP bracket: an L of 6 mm plate, legs 40 long, 60 wide, an inside fillet of radius 5
    // and four bolt holes of radius 4. Its side faces come split in pieces, which must act as one.
    let text = include_str!("../../../../examples/files/angle_bracket.step");
    let b = &crate::step_import::read_step(text, 1.0).unwrap().breps[0];
    let k = 1.0 - PI / 4.0;
    let solid = |t: f64, leg: f64, width: f64, r: f64, hole: f64, open_top: bool| {
        let inner = leg - 2.0 * t;
        let thick = 6.0 - 2.0 * t;
        let vertical = if open_top { leg - 6.0 + t } else { inner - thick };
        let area = inner * thick + thick * vertical + r * r * k;
        area * width - 4.0 * PI * hole * hole * thick
    };
    close(vol(b), solid(0.0, 40.0, 60.0, 5.0, 4.0, false), 2e-7);
    close(vol(&offset(b, -0.5).unwrap()), solid(0.5, 40.0, 59.0, 5.5, 4.5, false), 2e-7);
    // OpenCascade gets 19917.9 here and fails to grow it at all.
    let top = select_faces(&face_list(b).unwrap(), "at:+z", &[]).unwrap();
    let tray = shell(b, 1.0, &top).unwrap();
    close(vol(&tray), vol(b) - solid(1.0, 40.0, 58.0, 6.0, 5.0, true), 4e-7);
    // Fillets and chamfers on every straight edge match OpenCascade.
    let (all, _, _) = blend_all_edges(b).unwrap();
    close(vol(&fillet(b, &all, 0.5).unwrap()), 25_729.737_8, 2e-7);
    close(vol(&chamfer(b, &all, 0.5).unwrap()), 25_695.697_8, 2e-7);
}

#[test]
fn rounded_solids_offset_the_same_however_they_are_turned() {
    // At a ball corner every face shares one normal, so nothing but rounding holds the vertex
    // sideways; it must not drift there.
    let b = bx();
    let edges = sel(&b, "all");
    for k in [3, 5, 8, 13] {
        let axis = DVec3::new(1.0, 0.2 * k as f64, 0.3);
        let turned = b.rotate_axis(DVec3::ZERO, axis, 13.0 * k as f64 + 5.0).unwrap();
        let f = fillet(&turned, &edges, 2.0).unwrap();
        close(vol(&offset(&f, -1.0).unwrap()), 492.737_444, 3e-7);
        let grown = offset(&f, 0.5).unwrap();
        // The 11 box rounded at 2.5: the box less its edges' and corners' slack.
        let (s, r) = (11.0f64, 2.5f64);
        let c = s - 2.0 * r;
        let exact = c.powi(3) + 6.0 * c * c * r + 3.0 * PI * r * r * c + 4.0 / 3.0 * PI * r.powi(3);
        close(vol(&grown), exact, 3e-7);
    }
}

#[test]
fn a_web_thinner_than_the_offset_is_refused() {
    // Pockets from above and below with a web of 1 between them. With equal outlines the pocket
    // walls slide over each other in one plane without crossing.
    let block = Brep::box_centered(DVec3::new(0., 0., 10.5), DVec3::new(100., 100., 21.)).unwrap();
    let square = |z: f64, w: f64| Brep::box_centered(DVec3::new(0., 0., z), DVec3::new(w, w, 20.)).unwrap();
    for below in [40., 20.] {
        let part = block.difference(&square(21., 40.), 1e-3).unwrap();
        let part = part.difference(&square(0., below), 1e-3).unwrap();
        assert!(offset(&part, -0.4).is_ok());
        assert!(shell(&part, 0.4, &[]).is_ok());
        // Exactly half the web leaves it with no thickness: not a closed solid either.
        assert!(offset(&part, -0.5).is_err());
        for r in [offset(&part, -0.6), shell(&part, 0.6, &[])] {
            let e = err_of(r);
            assert!(e.contains("pass through itself"), "{e}");
        }
    }
}

#[test]
fn self_crossing_check_sees_large_and_coplanar_triangles() {
    use crate::geometry::Mesh;
    let check = |tris: &[[DVec3; 3]]| {
        let v: Vec<DVec3> = tris.iter().flatten().copied().collect();
        let f = (0..tris.len() as u32).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect();
        intersect::first_crossing(&Mesh::new(v, f).unwrap()).is_some()
    };
    let p = DVec3::new;
    // One triangle across the whole model among many tiny ones, and a small one through it.
    let mut tris = vec![[p(0., 0., 0.), p(100., 0., 0.), p(0., 100., 0.)]];
    for i in 0..500 {
        let x = 0.2 * i as f64;
        tris.push([p(x, 0., 5.), p(x + 0.1, 0., 5.), p(x, 0.1, 5.)]);
    }
    assert!(!check(&tris));
    tris.push([p(20., 20., -0.1), p(20.1, 20., 0.1), p(20., 20.1, 0.1)]);
    assert!(check(&tris));
    // In one plane: overlapping, one inside the other, touching along a side, and apart.
    let t = [p(0., 0., 0.), p(4., 0., 0.), p(0., 4., 0.)];
    assert!(check(&[t, t.map(|q| q + p(1., 0.5, 0.))]));
    assert!(check(&[t, t.map(|q| q * 0.1 + p(1., 1., 0.))]));
    assert!(!check(&[t, [p(4., 0., 0.), p(4., 4., 0.), p(0., 4., 0.)]]));
    assert!(!check(&[t, t.map(|q| q + p(5., 0., 0.))]));
}
