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
