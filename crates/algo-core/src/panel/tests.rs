//! Checks against shapes whose grids and panels are known by hand.

use std::f64::consts::{PI, TAU};

use glam::DVec3;

use super::*;
use crate::brep::Brep;
use crate::finish::{face_list, select_faces};
use crate::geometry::{Mesh, Polyline};
use crate::value::Value;

fn v(x: f64, y: f64, z: f64) -> DVec3 {
    DVec3::new(x, y, z)
}

fn volume(m: &Mesh) -> f64 {
    let o = m.vertices()[0];
    m.faces().iter().map(|f| f.map(|i| m.vertices()[i as usize] - o)).map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum()
}

fn spec(pattern: PanelPattern) -> PanelSpec {
    PanelSpec { pattern, turn: false, gap: 0.0, thickness: 0.0, flat: false }
}

const PATTERNS: [PanelPattern; 5] =
    [PanelPattern::Quad, PanelPattern::Triangle, PanelPattern::Diamond, PanelPattern::Hexagon, PanelPattern::Brick];

fn flat_grid(nu: usize, nv: usize, w: f64, h: f64) -> PointGrid {
    let at = |k: usize, n: usize, len: f64| len * (k as f64 / n as f64 - 0.5);
    PointGrid::new((0..=nv).map(|j| (0..=nu).map(|i| v(at(i, nu, w), at(j, nv, h), 0.0)).collect()).collect()).unwrap()
}

/// A tube of `n` x `m` quads around z, warped by `f(angle, height)`.
fn tube(n: usize, m: usize, f: impl Fn(f64, f64) -> DVec3) -> Mesh {
    let rows: Vec<Polyline> = (0..=m)
        .map(|j| {
            Polyline::new((0..n).map(|i| f(TAU * i as f64 / n as f64, j as f64 / m as f64)).collect(), true).unwrap()
        })
        .collect();
    Mesh::loft(&rows, false).unwrap()
}

fn faces(b: &Brep, selector: &str) -> Vec<usize> {
    select_faces(&face_list(b).unwrap(), selector, &[]).unwrap()
}

fn right_handed(g: &SurfaceGrid) {
    for j in 0..g.grid.nv {
        for i in 0..g.grid.nu {
            assert!(g.grid.cell_normal(i, j).dot(g.normals[j][i]) > 0.3, "cell {i}, {j}");
        }
    }
}

#[test]
fn a_flat_rectangle_is_divided_evenly_whatever_its_triangles() {
    // An irregular mesh of the same rectangle: a lopsided inner point.
    let odd = Mesh::new(
        vec![v(-3.0, -2.0, 0.0), v(3.0, -2.0, 0.0), v(3.0, 2.0, 0.0), v(-3.0, 2.0, 0.0), v(1.7, -1.1, 0.0)],
        vec![[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]],
    )
    .unwrap();
    let two = Mesh::new(odd.vertices()[..4].to_vec(), vec![[0, 1, 2], [0, 2, 3]]).unwrap();
    for mesh in [odd, two, Mesh::plane(DVec3::ZERO, 6.0, 4.0, 7, 5).unwrap()] {
        let g = &grid_from_mesh(&mesh, &GridSpec::new(6, 4)).unwrap()[0];
        assert!(!g.grid.closed);
        for j in 0..=4 {
            for i in 0..=6 {
                let p = g.grid.point(i, j);
                assert!(p.distance(v(i as f64 - 3.0, j as f64 - 2.0, 0.0)) < 1e-9, "{i} {j}: {p}");
                assert!(g.normals[j][i].distance(DVec3::Z) < 1e-12);
            }
        }
    }
}

#[test]
fn an_uncapped_tube_is_divided_all_the_way_round() {
    let mesh = tube(48, 7, |a, h| v(2.0 * a.cos(), 2.0 * a.sin(), 5.0 * h));
    let g = &grid_from_mesh(&mesh, &GridSpec::new(12, 4)).unwrap()[0];
    assert!(g.grid.closed);
    right_handed(g);
    for j in 0..=4 {
        for i in 0..=12 {
            let a = TAU * i as f64 / 12.0;
            let p = g.grid.point(i, j);
            assert!(p.distance(v(2.0 * a.cos(), 2.0 * a.sin(), 1.25 * j as f64)) < 1e-8, "{i} {j}: {p}");
            assert!(g.normals[j][i].distance(v(a.cos(), a.sin(), 0.0)) < 1e-6);
        }
    }
    // Starting elsewhere, and turned over.
    let mut s = GridSpec::new(12, 4);
    s.corners = vec![v(0.0, 9.0, 0.0)];
    let g = &grid_from_mesh(&mesh, &s).unwrap()[0];
    assert!(g.grid.point(0, 2).distance(v(0.0, 2.0, 2.5)) < 1e-8, "{}", g.grid.point(0, 2));
    s.flip = true;
    let g = &grid_from_mesh(&mesh, &s).unwrap()[0];
    right_handed(g);
    assert!(g.normals[0][0].y < -0.9);
}

#[test]
fn a_dome_gets_cells_of_similar_size_that_all_face_out() {
    // A hemisphere cap from a flat disc mesh.
    let (rings, n) = (12, 40);
    let mut pts = vec![v(0.0, 0.0, 3.0)];
    let mut tris = Vec::new();
    for r in 1..=rings {
        let t = 0.5 * PI * r as f64 / rings as f64;
        for i in 0..n {
            let a = TAU * i as f64 / n as f64;
            pts.push(v(3.0 * t.sin() * a.cos(), 3.0 * t.sin() * a.sin(), 3.0 * t.cos()));
        }
    }
    let id = |r: usize, i: usize| if r == 0 { 0 } else { (1 + (r - 1) * n + i % n) as u32 };
    for i in 0..n {
        tris.push([0, id(1, i), id(1, i + 1)]);
        for r in 1..rings {
            tris.push([id(r, i), id(r + 1, i), id(r + 1, i + 1)]);
            tris.push([id(r, i), id(r + 1, i + 1), id(r, i + 1)]);
        }
    }
    let g = &grid_from_mesh(&Mesh::new(pts, tris).unwrap(), &GridSpec::new(10, 10)).unwrap()[0];
    let mut areas = Vec::new();
    for j in 0..10 {
        for i in 0..10 {
            assert!(g.grid.cell_normal(i, j).dot(g.normals[j][i]) > 0.0, "{i} {j}");
            let [a, b, c, d] = g.grid.cell(i, j);
            areas.push(0.5 * (c - a).cross(d - b).length());
        }
    }
    for row in g.grid.rows.iter().flatten() {
        assert!((row.length() - 3.0).abs() < 0.03, "{row}");
    }
    let mean = areas.iter().sum::<f64>() / 100.0;
    let most = areas.iter().fold(0.0f64, |m, a| m.max(*a));
    assert!(most < 1.8 * mean, "largest cell {most}, mean {mean}");
}

#[test]
fn grids_on_exact_solids_lie_on_their_surfaces() {
    // The whole round wall of a far-off cylinder: three faces, one band.
    let at = v(1000.0, -500.0, 20.0);
    let cyl = Brep::cylinder(at, 5.0, 12.0).unwrap();
    let grids = grid_from_brep(&cyl, &faces(&cyl, "curved"), false, &GridSpec::new(16, 6)).unwrap();
    assert_eq!(grids.len(), 1);
    let g = &grids[0];
    assert!(g.grid.closed);
    for (row, ns) in g.grid.rows.iter().zip(&g.normals) {
        for (p, n) in row.iter().zip(ns) {
            let out = v(p.x - at.x, p.y - at.y, 0.0);
            assert!((out.length() - 5.0).abs() < 1e-8, "{p}");
            assert!(n.distance(out / 5.0) < 1e-7, "{n}");
        }
    }
    let w = g.grid.point(0, 0).distance(g.grid.point(1, 0));
    assert!((w - 10.0 * (PI / 16.0).sin()).abs() < 1.5e-3, "{w}");
    // Face by face there are three sheets.
    let parts = grid_from_brep(&cyl, &faces(&cyl, "curved"), true, &GridSpec::new(4, 4)).unwrap();
    assert!(parts.len() == 3 && parts.iter().all(|g| !g.grid.closed));

    // A ball without a face picked out is closed; one of its faces is not.
    let ball = Brep::sphere(DVec3::ZERO, 2.0).unwrap();
    let err = grid_from_brep(&ball, &faces(&ball, "all"), false, &GridSpec::new(4, 4)).unwrap_err().to_string();
    assert!(err.contains("close up all round"), "{err}");
    let g = &grid_from_brep(&ball, &[0], false, &GridSpec::new(6, 6)).unwrap()[0];
    for (p, n) in g.grid.rows.iter().flatten().zip(g.normals.iter().flatten()) {
        assert!((p.length() - 2.0).abs() < 1e-6 && n.distance(*p / 2.0) < 1e-5, "{p} {n}");
    }
}

#[test]
fn the_walls_of_a_box_are_one_band_whose_grid_meets_the_corners() {
    let b = Brep::box_centered(v(0.0, 0.0, 1.5), v(6.0, 6.0, 3.0)).unwrap();
    let g = &grid_from_brep(&b, &faces(&b, "normal:x, normal:y"), false, &GridSpec::new(12, 3)).unwrap()[0];
    assert!(g.grid.closed);
    for j in 0..=3 {
        assert!(g.grid.point(0, j).distance(v(-3.0, -3.0, j as f64)) < 1e-9, "{}", g.grid.point(0, j));
        assert!(g.grid.point(3, j).distance(v(3.0, -3.0, j as f64)) < 1e-9);
        assert!(g.grid.point(4, j).distance(v(3.0, -1.0, j as f64)) < 1e-9);
        // On the corner the normal is midway between the walls'.
        assert!(g.normals[j][3].distance(v(1.0, -1.0, 0.0).normalize()) < 1e-6, "{}", g.normals[j][3]);
        assert!(g.normals[j][4].distance(DVec3::X) < 1e-9);
    }
}

#[test]
fn standing_surfaces_run_upward_and_corners_can_be_named() {
    let wall = Brep::box_centered(v(0.0, 0.0, 2.0), v(8.0, 1.0, 4.0)).unwrap();
    for (face, from, u) in [
        ("normal:-y", v(-4.0, -0.5, 0.0), DVec3::X),
        ("normal:+y", v(4.0, 0.5, 0.0), -DVec3::X),
        ("normal:+x", v(4.0, -0.5, 0.0), DVec3::Y),
        ("normal:+z", v(-4.0, -0.5, 4.0), DVec3::X),
    ] {
        let g = &grid_from_brep(&wall, &faces(&wall, face), false, &GridSpec::new(4, 2)).unwrap()[0];
        assert!(g.grid.point(0, 0).distance(from) < 1e-9, "{face}: {}", g.grid.point(0, 0));
        assert!((g.grid.point(1, 0) - g.grid.point(0, 0)).normalize().distance(u) < 1e-9, "{face}");
        right_handed(g);
    }
    // Widths and heights in place of counts.
    let mut s = GridSpec::new(1, 1);
    (s.max_width, s.max_height) = (1.5, 2.0);
    let g = &grid_from_brep(&wall, &faces(&wall, "normal:-y"), false, &s).unwrap()[0];
    assert_eq!((g.grid.nu, g.grid.nv), (6, 2));

    let disc = Mesh::new(
        (0..=24).map(|k| if k == 24 { DVec3::ZERO } else { v((TAU * k as f64 / 24.0).cos(), (TAU * k as f64 / 24.0).sin(), 0.0) }).collect(),
        (0..24).map(|k| [24, k, (k + 1) % 24]).collect(),
    )
    .unwrap();
    let mut s = GridSpec::new(4, 4);
    s.corners = vec![v(1.0, 0.0, 0.0), v(0.0, 1.0, 0.0), v(-1.0, 0.0, 0.0), v(0.0, -1.0, 0.0)];
    let g = &grid_from_mesh(&disc, &s).unwrap()[0];
    assert!(g.grid.point(0, 0).distance(DVec3::X) < 1e-9 && g.grid.point(4, 0).distance(DVec3::Y) < 1e-9);
    assert!(g.grid.point(2, 2).length() < 1e-9);
}

#[test]
fn surfaces_through_curves() {
    let arch = |x: f64, r: f64| {
        Polyline::new((0..=40).map(|k| PI * k as f64 / 40.0).map(|a| v(x, r * a.cos(), r * a.sin())).collect(), false).unwrap()
    };
    let (a, b) = (arch(0.0, 4.0), arch(10.0, 4.0));
    let g = grid_from_curves(&[&a, &b], false, &GridSpec::new(8, 5)).unwrap();
    assert!(g.grid.point(4, 5).distance(v(10.0, 0.0, 4.0)) < 1e-9);
    assert!(g.grid.point(0, 1).distance(v(2.0, 4.0, 0.0)) < 1e-9);
    assert!(g.normals[2][4].distance(DVec3::Z) < 1e-6, "{}", g.normals[2][4]);

    // Smooth through three rings follows the parabola they lie on.
    let ring = |z: f64| Polyline::polygon(v(0.0, 0.0, z), 3.0 - 0.01 * (z - 10.0) * (z - 10.0), 60).unwrap();
    let rings = [ring(0.0), ring(10.0), ring(20.0)];
    let refs: Vec<&Polyline> = rings.iter().collect();
    let g = grid_from_curves(&refs, true, &GridSpec::new(6, 4)).unwrap();
    let r = g.grid.point(0, 1).truncate().length();
    assert!((r - 2.75).abs() < 1e-6, "{r}");
    right_handed(&g);
    // Clockwise rings still face outward.
    let back: Vec<Polyline> =
        rings.iter().map(|c| Polyline::new(c.points().iter().rev().copied().collect(), true).unwrap()).collect();
    let g = grid_from_curves(&back.iter().collect::<Vec<_>>(), false, &GridSpec::new(6, 4)).unwrap();
    assert!(g.grid.cell_normal(0, 0).dot(g.grid.point(0, 0)) > 0.0);
    assert!(g.grid.point(0, 0).distance(back[0].points()[0]) < 1e-9);
}

#[test]
fn surfaces_that_cannot_be_divided_say_why() {
    let s = GridSpec::new(4, 4);
    let e = |m: &Mesh| grid_from_mesh(m, &s).unwrap_err().to_string();
    assert!(e(&Mesh::box_centered(DVec3::ZERO, DVec3::ONE).unwrap()).contains("closed"));
    // A sheet with two holes.
    let p = Mesh::plane(DVec3::ZERO, 5.0, 3.0, 5, 3).unwrap();
    let holes: Vec<[u32; 3]> = p.faces().iter().enumerate().filter(|(k, _)| ![12, 13, 16, 17].contains(k)).map(|(_, f)| *f).collect();
    let err = e(&Mesh::new(p.vertices().to_vec(), holes).unwrap());
    assert!(err.contains("3 separate edges"), "{err}");
    // Closed for the purpose, they leave their cells marked.
    let g = &grid_from_mesh(&Mesh::new(p.vertices().to_vec(), p.faces().iter().enumerate().filter(|(k, _)| ![12, 13, 16, 17].contains(k)).map(|(_, f)| *f).collect()).unwrap(), &GridSpec { fill_holes: true, ..GridSpec::new(5, 3) }).unwrap()[0];
    assert!(g.grid.point(2, 1).distance(v(-0.5, -0.5, 0.0)) < 1e-9);
    let open: Vec<usize> = (0..15).filter(|&k| !g.on_surface[k]).collect();
    assert_eq!(open, vec![6, 8]);
    // A sheet with some triangles wound backward is straightened out.
    let mixed = p.faces().iter().enumerate().map(|(k, f)| if k % 7 == 3 { [f[0], f[2], f[1]] } else { *f }).collect();
    let g = &grid_from_mesh(&Mesh::new(p.vertices().to_vec(), mixed).unwrap(), &s).unwrap()[0];
    assert!(g.normals.iter().flatten().all(|n| n.distance(DVec3::Z) < 1e-9));
    // A Moebius strip.
    let n = 20;
    let pts = (0..n)
        .flat_map(|k| {
            let a = TAU * k as f64 / n as f64;
            [-1.0, 1.0].map(|s| v(a.cos(), a.sin(), 0.0) * (3.0 + s * (a / 2.0).cos()) + DVec3::Z * s * (a / 2.0).sin())
        })
        .collect();
    let id = |k: u32, s: u32| if k < n { 2 * k + s } else { 1 - s };
    let tris = (0..n).flat_map(|k| [[id(k, 0), id(k + 1, 0), id(k + 1, 1)], [id(k, 0), id(k + 1, 1), id(k, 1)]]).collect();
    assert!(e(&Mesh::new(pts, tris).unwrap()).contains("one side"));
}

#[test]
fn every_pattern_covers_the_surface_once() {
    let round = &grid_from_mesh(&tube(72, 3, |a, h| v(a.cos(), a.sin(), h)), &GridSpec::new(36, 4)).unwrap()[0].grid;
    for pattern in PATTERNS {
        for turn in [false, true] {
            for (nu, nv) in [(12, 8), (7, 5), (1, 1), (2, 3), (3, 2)] {
                let g = flat_grid(nu, nv, nu as f64, nv as f64);
                let panels = make_panels(&g, &PanelSpec { turn, ..spec(pattern) }, &[0.0]).unwrap();
                let area: f64 = panels.iter().map(|p| p.area).sum();
                assert!((area - (nu * nv) as f64).abs() < 1e-8, "{pattern:?} {turn} {nu}x{nv}: {area}");
                assert!(panels.iter().all(|p| p.normal.distance(DVec3::Z) < 1e-9 && p.warp < 1e-9));
                // Any point is in exactly one panel.
                for k in 1..60 {
                    let at = |f: f64, n: usize| ((k as f64 * f).fract() - 0.5) * n as f64;
                    let q = v(at(0.754_877_666, nu), at(0.569_840_291, nv), 0.0);
                    let holds = |p: &&Panel| {
                        let c = p.outline.points();
                        (0..c.len()).all(|i| (c[(i + 1) % c.len()] - c[i]).cross(q - c[i]).z > 0.0)
                    };
                    assert_eq!(panels.iter().filter(holds).count(), 1, "{pattern:?} {turn} {nu}x{nv} {q}");
                }
            }
            // Around a tube the panels are chords, a little short of the round wall.
            let around = make_panels(round, &PanelSpec { turn, ..spec(pattern) }, &[0.0]).unwrap();
            let area: f64 = around.iter().map(|p| p.area).sum();
            assert!((area / (72.0 * (PI / 36.0).sin()) - 1.0).abs() < 0.02, "{pattern:?} {turn}: {area}");
            if pattern == PanelPattern::Quad {
                assert!((area - 72.0 * (PI / 36.0).sin()).abs() < 1e-8, "{area}");
            }
        }
    }
    let count = |p, turn| make_panels(&flat_grid(12, 8, 12.0, 8.0), &PanelSpec { turn, ..spec(p) }, &[0.0]).unwrap().len();
    assert_eq!(count(PanelPattern::Quad, false), 96);
    assert_eq!(count(PanelPattern::Triangle, false), 192);
    assert_eq!(count(PanelPattern::Brick, false), 4 * 6 + 4 * 7);
    let g = &grid_from_mesh(&tube(60, 3, |a, h| v(a.cos(), a.sin(), h)), &GridSpec::new(9, 4)).unwrap()[0].grid;
    let err = make_panels(g, &spec(PanelPattern::Diamond), &[0.0]).unwrap_err().to_string();
    assert!(err.contains("multiple of 2"), "{err}");
}

#[test]
fn joints_openings_and_thickness_come_out_to_size() {
    let g = flat_grid(4, 2, 8.0, 6.0);
    let s = PanelSpec { gap: 0.1, thickness: 0.05, ..spec(PanelPattern::Quad) };
    let panels = make_panels(&g, &s, &[0.25]).unwrap();
    for p in &panels {
        assert!((p.area - 0.75 * 1.9 * 2.9).abs() < 1e-9, "{}", p.area);
        let stats = p.mesh.stats();
        assert!(stats.is_watertight, "{stats:?}");
        assert!((volume(&p.mesh) - 0.05 * p.area).abs() < 1e-9, "{}", volume(&p.mesh));
        assert!(p.opening.is_some());
    }
    assert!(panels[0].center.distance(v(-3.0, -1.5, 0.0)) < 1e-9);
    // Behind the surface, and one opening per panel.
    let s = PanelSpec { thickness: -0.05, ..s };
    let opens: Vec<f64> = (0..8).map(|k| k as f64 * 0.1).collect();
    let panels = make_panels(&g, &s, &opens).unwrap();
    for (p, o) in panels.iter().zip(&opens) {
        let stats = p.mesh.stats();
        assert!(stats.is_watertight && (volume(&p.mesh) - 0.05 * 1.9 * 2.9 * (1.0 - o)).abs() < 1e-9);
        assert!(p.mesh.bbox().unwrap().min[2] < -0.049);
    }
    assert!(panels[0].opening.is_none());
    // A regular hexagon keeps its shape when it is cut back: sides move in by half the gap.
    let g = flat_grid(12, 8, 12.0, 8.0 * 3f64.sqrt());
    let s = PanelSpec { gap: 0.2, thickness: 0.1, ..spec(PanelPattern::Hexagon) };
    let hex = make_panels(&g, &s, &[0.0]).unwrap();
    let whole = hex.iter().find(|p| p.center.length() < 1e-6 || p.outline.points().len() == 8).unwrap();
    // Side 2, so the distance from the middle to a side is sqrt(3); area = 2 sqrt(3) r^2.
    let r = 3f64.sqrt() - 0.1;
    let best = hex.iter().map(|p| p.area).fold(0.0, f64::max);
    assert!((best - 2.0 * 3f64.sqrt() * r * r).abs() < 1e-9, "{best} {}", whole.area);
    assert!(hex.iter().all(|p| p.mesh.stats().is_watertight));

    // On a round wall, cut-back panels with points along their sides stay close to the wall.
    let wall = &grid_from_mesh(&tube(72, 3, |a, h| v(5.0 * a.cos(), 5.0 * a.sin(), 9.0 * h)), &GridSpec::new(36, 9)).unwrap()[0].grid;
    for pattern in PATTERNS {
        for p in make_panels(wall, &PanelSpec { gap: 0.08, ..spec(pattern) }, &[0.0]).unwrap() {
            for q in p.outline.points() {
                assert!((q.truncate().length() - 5.0).abs() < 0.03, "{pattern:?}: {q}");
            }
        }
    }

    let err = make_panels(&flat_grid(4, 2, 8.0, 6.0), &PanelSpec { gap: 2.5, ..spec(PanelPattern::Quad) }, &[0.0]).unwrap_err();
    assert!(err.to_string().contains("panel 0"), "{err}");
    assert!(make_panels(&g, &s, &[0.1, 0.2]).is_err());
}

#[test]
fn warp_is_measured_and_taken_out() {
    // A saddle z = x y / 10: a 1 x 1 cell's corners are 1/40 from their best plane.
    let rows = (0..=4).map(|j| (0..=4).map(|i| (i as f64 - 2.0, j as f64 - 2.0)).map(|(x, y)| v(x, y, 0.1 * x * y)).collect()).collect();
    let g = PointGrid::new(rows).unwrap();
    let bent = make_panels(&g, &spec(PanelPattern::Quad), &[0.0]).unwrap();
    for p in &bent {
        assert!((p.warp - 0.025 * p.normal.z).abs() < 1e-9, "{}", p.warp);
    }
    let flat = make_panels(&g, &PanelSpec { flat: true, gap: 0.05, ..spec(PanelPattern::Quad) }, &[0.0]).unwrap();
    for (p, q) in flat.iter().zip(&bent) {
        let c = p.outline.points();
        assert!((c[3] - c[0]).dot((c[1] - c[0]).cross(c[2] - c[0])).abs() < 1e-12);
        assert_eq!(p.warp, q.warp);
    }
    let three = make_panels(&g, &spec(PanelPattern::Triangle), &[0.0]).unwrap();
    assert!(three.iter().all(|p| p.warp < 1e-12));
}

#[test]
fn a_bent_part_fills_its_cell_and_meets_its_neighbours() {
    let g = &grid_from_mesh(&tube(48, 4, |a, h| v(4.0 * a.cos(), 4.0 * a.sin(), 6.0 * h)), &GridSpec::new(8, 3)).unwrap()[0];
    let cells = Cells::new(&g.grid, Some(g.normals.clone())).unwrap();
    assert_eq!(cells.count(), 24);
    let part = Value::Mesh(Mesh::box_centered(v(5.0, 5.0, 0.25), v(2.0, 2.0, 0.5)).unwrap());
    let cell = CellBox::around(std::slice::from_ref(&part)).unwrap();
    let blocks: Vec<Mesh> = (0..24)
        .map(|k| match cells.place(&part, k, Placement::Morph, Some(&cell), 2.0).unwrap() {
            Value::Mesh(m) => m,
            _ => unreachable!(),
        })
        .collect();
    for m in &blocks {
        assert!(m.stats().is_watertight && volume(m) > 0.0);
        for p in m.vertices() {
            let r = p.truncate().length();
            assert!((r - 4.0).abs() < 1e-6 || (r - 5.0).abs() < 1e-6, "{r}");
        }
    }
    // Cell 7 (the last round the band) shares four corners with cell 0.
    let shared = blocks[7].vertices().iter().filter(|p| blocks[0].vertices().iter().any(|q| p.distance(*q) < 1e-6)).count();
    assert_eq!(shared, 4);
}

#[test]
fn rigid_parts_keep_their_shape() {
    let b = Brep::box_centered(v(0.0, 0.0, 2.0), v(9.0, 6.0, 4.0)).unwrap();
    let g = &grid_from_brep(&b, &faces(&b, "normal:+y"), false, &GridSpec::new(3, 2)).unwrap()[0];
    let cells = Cells::new(&g.grid, None).unwrap();
    // A 1 x 1 x 0.5 block standing on the surface: cells are 3 x 2, so it fits at twice its size.
    let block = Value::Brep(Brep::box_centered(v(7.0, 7.0, 0.25), v(1.0, 1.0, 0.5)).unwrap());
    let cell = CellBox::around(std::slice::from_ref(&block)).unwrap();
    let put = cells.place(&block, 0, Placement::Fit, Some(&cell), 1.0).unwrap();
    let bb = put.as_brep().unwrap().to_mesh_auto().unwrap().bbox().unwrap();
    // +y wall: u runs along -x from x = 4.5, v up.
    for (got, want) in bb.min.iter().chain(&bb.max).zip([2.0, 3.0, 0.0, 4.0, 4.0, 2.0]) {
        assert!((got - want).abs() < 1e-7, "{bb:?}");
    }
    let arrow = Value::Curve(Polyline::new(vec![DVec3::ZERO, v(1.0, 0.0, 0.0), v(1.0, 0.0, 3.0)], false).unwrap());
    let put = cells.place(&arrow, 5, Placement::Rigid, None, 1.0).unwrap();
    let p = put.as_curve().unwrap().points().to_vec();
    assert!(p[0].distance(v(-3.0, 3.0, 3.0)) < 1e-9 && p[1].distance(v(-4.0, 3.0, 3.0)) < 1e-9);
    assert!(p[2].distance(v(-4.0, 6.0, 3.0)) < 1e-9);
    assert!(cells.place(&block, 0, Placement::Morph, Some(&cell), 1.0).is_err());
}

#[test]
fn a_bumpy_mesh_keeps_its_height_and_sides() {
    let mesh = Mesh::plane(DVec3::ZERO, 40.0, 30.0, 100, 75).unwrap();
    let pts = mesh.vertices().iter().map(|p| v(p.x, p.y, 4.0 * (p.x * 0.15).sin() * (p.y * 0.12).cos())).collect();
    let g = &grid_from_mesh(&mesh.with_vertices(pts).unwrap(), &GridSpec::new(40, 30)).unwrap()[0];
    right_handed(g);
    for p in g.grid.rows.iter().flatten() {
        assert!((p.z - 4.0 * (p.x * 0.15).sin() * (p.y * 0.12).cos()).abs() < 0.03, "{p}");
    }
}
