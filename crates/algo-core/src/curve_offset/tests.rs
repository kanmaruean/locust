use super::*;

fn flat(points: &[(f64, f64)], closed: bool) -> Polyline {
    Polyline::new(points.iter().map(|&(x, y)| DVec3::new(x, y, 0.0)).collect(), closed).unwrap()
}

fn offset(c: &Polyline, d: f64, corners: Corners) -> Vec<Polyline> {
    offset_curve(c, d, None, corners).unwrap()
}

fn assert_points(c: &Polyline, want: &[(f64, f64)]) {
    let got: Vec<(f64, f64)> = c.points().iter().map(|p| (p.x, p.y)).collect();
    assert_eq!(got.len(), want.len(), "{got:?}");
    for (g, w) in got.iter().zip(want) {
        assert!((g.0 - w.0).abs() < 1e-9 && (g.1 - w.1).abs() < 1e-9, "{got:?} is not {want:?}");
    }
}

fn plan_area(c: &Polyline) -> f64 {
    area(&c.points().iter().map(|p| DVec2::new(p.x, p.y)).collect::<Vec<_>>())
}

const L_SHAPE: [(f64, f64); 6] = [(0.0, 0.0), (10.0, 0.0), (10.0, 4.0), (4.0, 4.0), (4.0, 10.0), (0.0, 10.0)];

#[test]
fn a_rectangle_grows_and_shrinks_corner_for_corner() {
    let r = flat(&[(0.0, 0.0), (10.0, 0.0), (10.0, 6.0), (0.0, 6.0)], true);
    let out = offset(&r, 1.0, Corners::Sharp);
    assert_eq!(out.len(), 1);
    assert_points(&out[0], &[(-1.0, -1.0), (11.0, -1.0), (11.0, 7.0), (-1.0, 7.0)]);
    assert_points(&offset(&r, -1.0, Corners::Sharp)[0], &[(1.0, 1.0), (9.0, 1.0), (9.0, 5.0), (1.0, 5.0)]);
    // Drawn clockwise it still grows with a positive distance, and stays clockwise.
    let back = flat(&[(0.0, 0.0), (0.0, 6.0), (10.0, 6.0), (10.0, 0.0)], true);
    assert_points(&offset(&back, 1.0, Corners::Sharp)[0], &[(-1.0, -1.0), (-1.0, 7.0), (11.0, 7.0), (11.0, -1.0)]);
    // Half the width or more leaves nothing.
    for d in [-3.0, -3.5, -100.0] {
        let err = offset_curve(&r, d, None, Corners::Sharp).unwrap_err().to_string();
        assert!(err.contains("leaves nothing"), "{err}");
    }
}

#[test]
fn an_l_shape_keeps_its_inside_corner() {
    let l = flat(&L_SHAPE, true);
    assert_points(
        &offset(&l, 1.0, Corners::Sharp)[0],
        &[(-1.0, -1.0), (11.0, -1.0), (11.0, 5.0), (5.0, 5.0), (5.0, 11.0), (-1.0, 11.0)],
    );
    assert_points(
        &offset(&l, -1.0, Corners::Sharp)[0],
        &[(1.0, 1.0), (9.0, 1.0), (9.0, 3.0), (3.0, 3.0), (3.0, 9.0), (1.0, 9.0)],
    );
}

#[test]
fn rounded_corners_add_the_area_of_a_disc() {
    // Area grows by perimeter x d + the disc's area, here a 36-gon around the circle.
    let r = flat(&[(0.0, 0.0), (10.0, 0.0), (10.0, 6.0), (0.0, 6.0)], true);
    let round = offset(&r, 2.0, Corners::Round);
    let disc = 36.0 * 4.0 * (PI / 36.0).tan();
    assert!((plan_area(&round[0]) - (60.0 + 32.0 * 2.0 + disc)).abs() < 1e-9);
    // Inward there is no outside corner to round.
    assert_points(&offset(&r, -1.0, Corners::Round)[0], &[(1.0, 1.0), (9.0, 1.0), (9.0, 5.0), (1.0, 5.0)]);
}

#[test]
fn a_dumbbell_shrinks_into_two_pieces() {
    let d = flat(
        &[
            (0.0, 0.0), (6.0, 0.0), (6.0, 2.0), (12.0, 2.0), (12.0, 0.0), (20.0, 0.0),
            (20.0, 6.0), (12.0, 6.0), (12.0, 4.0), (6.0, 4.0), (6.0, 6.0), (0.0, 6.0),
        ],
        true,
    );
    let one = offset(&d, -0.5, Corners::Sharp);
    assert_eq!((one.len(), one[0].points().len()), (1, 12));
    // The 2 wide bridge closes at 1; the larger end comes first.
    for bridge in [-1.0, -1.5] {
        let two = offset(&d, bridge, Corners::Sharp);
        assert_eq!(two.len(), 2);
        let w = 2.0 * bridge;
        assert!((plan_area(&two[0]) - (8.0 + w) * (6.0 + w)).abs() < 1e-9);
        assert!((plan_area(&two[1]) - (6.0 + w) * (6.0 + w)).abs() < 1e-9);
    }
}

#[test]
fn closing_a_gap_outward_leaves_a_hole() {
    // A ring with a slit 1 wide: growing by 0.6 closes the slit and leaves the middle open.
    let c = flat(
        &[
            (0.0, 0.0), (10.0, 0.0), (10.0, 4.5), (8.0, 4.5), (8.0, 2.0), (2.0, 2.0),
            (2.0, 8.0), (8.0, 8.0), (8.0, 5.5), (10.0, 5.5), (10.0, 10.0), (0.0, 10.0),
        ],
        true,
    );
    let out = offset(&c, 0.6, Corners::Sharp);
    assert_eq!(out.len(), 2);
    assert!((plan_area(&out[0]) - 11.2 * 11.2).abs() < 1e-9);
    assert!((plan_area(&out[1]).abs() - 4.8 * 4.8).abs() < 1e-9);
}

#[test]
fn comb_teeth_that_meet_on_one_line_merge() {
    let comb = flat(&[(0.0, 0.0), (5.0, 0.0), (5.0, 3.0), (3.0, 3.0), (3.0, 1.0), (2.0, 1.0), (2.0, 3.0), (0.0, 3.0)], true);
    let out = offset(&comb, 1.0, Corners::Sharp);
    assert_eq!(out.len(), 1);
    assert!((plan_area(&out[0]) - 7.0 * 5.0).abs() < 1e-9);
}

#[test]
fn a_circle_keeps_its_points() {
    let circle = Polyline::polygon(DVec3::new(3.0, 4.0, 5.0), 10.0, 72).unwrap();
    for d in [2.0, -2.0, -9.0] {
        for corners in [Corners::Sharp, Corners::Round] {
            let out = offset(&circle, d, corners);
            assert_eq!((out.len(), out[0].points().len()), (1, 72));
            // The flats move by d, so the corners move by d / cos(half the turn).
            let r = 10.0 + d / (PI / 72.0).cos();
            for (p, q) in out[0].points().iter().zip(circle.points()) {
                let c = DVec3::new(3.0, 4.0, 5.0);
                assert!(((*p - c).length() - r).abs() < 1e-9 && (*p - c).cross(*q - c).length() < 1e-6);
            }
        }
    }
}

#[test]
fn an_open_curve_moves_to_its_right() {
    let l = flat(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)], false);
    assert_points(&offset(&l, 1.0, Corners::Sharp)[0], &[(0.0, -1.0), (11.0, -1.0), (11.0, 10.0)]);
    assert_points(&offset(&l, -1.0, Corners::Sharp)[0], &[(0.0, 1.0), (9.0, 1.0), (9.0, 10.0)]);
    let line = flat(&[(0.0, 0.0), (10.0, 0.0)], false);
    assert_points(&offset(&line, 2.0, Corners::Sharp)[0], &[(0.0, -2.0), (10.0, -2.0)]);
    // From below, right and left change places.
    let below = Plane::new(DVec3::ZERO, DVec3::NEG_Z, None).unwrap();
    assert_points(&offset_curve(&line, 2.0, Some(&below), Corners::Sharp).unwrap()[0], &[(0.0, 2.0), (10.0, 2.0)]);
}

#[test]
fn an_open_hairpin_offset_too_far_leaves_nothing_inside() {
    let u = flat(&[(0.0, 0.0), (0.0, 10.0), (4.0, 10.0), (4.0, 0.0)], false);
    // Right of a path that goes up, across and down is the inside of the U.
    assert_points(&offset(&u, 1.0, Corners::Sharp)[0], &[(1.0, 0.0), (1.0, 9.0), (3.0, 9.0), (3.0, 0.0)]);
    assert!(offset_curve(&u, 2.5, None, Corners::Sharp).is_err());
    assert_eq!(offset(&u, -2.5, Corners::Sharp)[0].points().len(), 4);
}

#[test]
fn the_tip_of_a_sharp_corner_alone_is_not_an_offset() {
    // The hook's inside leg is nearer than 1 to the outside one, yet its pointed corner would
    // stand clear beyond both.
    let hook = flat(
        &[(4.053, 6.023), (4.053, 8.0), (6.428, 8.0), (6.428, 7.726), (4.197, 7.726), (4.197, 5.408), (6.428, 5.408)],
        false,
    );
    let out = offset(&hook, 1.0, Corners::Sharp);
    assert_eq!(out.len(), 1);
    assert!(out[0].points().iter().all(|p| p.y < 6.0));
}

#[test]
fn upright_and_sloping_curves_stay_in_their_plane() {
    let wall = Polyline::new(vec![DVec3::ZERO, DVec3::X * 8.0, DVec3::new(8.0, 0.0, 5.0), DVec3::Z * 5.0], true).unwrap();
    let out = offset(&wall, 1.0, Corners::Sharp);
    let b = out[0].bbox().unwrap();
    assert_eq!((b.min[1], b.max[1]), (0.0, 0.0));
    assert!((b.min[2] + 1.0).abs() < 1e-12 && (b.max[0] - 9.0).abs() < 1e-12);
    let bent = Polyline::new(vec![DVec3::ZERO, DVec3::X, DVec3::ONE, DVec3::new(0.0, 1.0, 0.5)], true).unwrap();
    assert!(offset_curve(&bent, 0.1, None, Corners::Sharp).unwrap_err().to_string().contains("must be flat"));
    assert!(offset_curve(&wall, 0.1, Some(&Plane::XY), Corners::Sharp).unwrap_err().to_string().contains("parallel"));
    let post = Polyline::new(vec![DVec3::ZERO, DVec3::Z], false).unwrap();
    assert!(offset_curve(&post, 0.1, None, Corners::Sharp).unwrap_err().to_string().contains("vertical"));
}

#[test]
fn crossing_and_empty_curves_are_refused() {
    let eight = flat(&[(0.0, 0.0), (4.0, 4.0), (4.0, 0.0), (0.0, 4.0)], true);
    assert!(offset_curve(&eight, 0.1, None, Corners::Sharp).unwrap_err().to_string().contains("crosses itself"));
    let dot = flat(&[(1.0, 1.0), (1.0, 1.0)], false);
    assert!(offset_curve(&dot, 0.1, None, Corners::Sharp).is_err());
    assert!(offset_curve(&eight, f64::NAN, None, Corners::Sharp).is_err());
    let same = flat(&L_SHAPE, true);
    assert_eq!(offset(&same, 0.0, Corners::Sharp), vec![same]);
}

#[test]
fn needle_corners_are_rounded_rather_than_shot_away() {
    let needle = flat(&[(0.0, 0.0), (100.0, 0.0), (0.0, 2.0)], true);
    let out = offset(&needle, 1.0, Corners::Sharp);
    let b = out[0].bbox().unwrap();
    assert!((b.max[0] - 101.0).abs() < 0.01, "{b:?}");
}

#[test]
fn far_from_the_origin_nothing_changes() {
    let far = DVec3::new(6.0e5, 1.5e6, 0.0);
    let l = flat(&L_SHAPE, true);
    let near = offset(&l, 1.0, Corners::Round);
    let away = offset(&l.translate(far).unwrap(), 1.0, Corners::Round);
    assert_eq!(near[0].points().len(), away[0].points().len());
    for (p, q) in near[0].points().iter().zip(away[0].points()) {
        assert!((*p + far).distance(*q) < 1e-8);
    }
}

/// Wavy closed shapes at many distances: the result must keep its distance everywhere, close up
/// and stay clear of itself.
#[test]
fn wavy_shapes_keep_their_distance() {
    let mut rng = crate::random::Rng::seeded(7, "offset test");
    for case in 0..16 {
        let n = 12 + (case % 5) * 20;
        let wave = 2.0 + (case % 4) as f64;
        let pts: Vec<(f64, f64)> = (0..n)
            .map(|i| {
                let a = 2.0 * PI * i as f64 / n as f64;
                let r = 10.0 + wave * (3.0 * a).sin() + 3.0 * (rng.next_f64() - 0.5);
                (r * a.cos(), r * a.sin())
            })
            .collect();
        for closed in [true, false] {
            let c = flat(&pts, closed);
            for d in [0.3, 1.0, 3.0, -0.3, -1.0, -3.0] {
                let out = match offset_curve(&c, d, None, Corners::Round) {
                    Ok(out) => out,
                    Err(e) => {
                        assert!(d < -1.0 && e.to_string().contains("leaves nothing"), "case {case}, d {d}, closed {closed}: {e}");
                        continue;
                    }
                };
                for o in &out {
                    let d = d.abs();
                    for (a, b) in o.segments() {
                        for t in [0.0, 0.25, 0.5, 0.75] {
                            let (_, _, dist) = c.closest_point(a.lerp(b, t)).unwrap();
                            // Steps of 10 degrees stick out by at most 0.4%.
                            assert!(dist > d - 1e-7 && dist < d * 1.005 + 1e-9, "case {case}, d {d}: {dist}");
                        }
                    }
                    if closed {
                        let flat: Vec<DVec2> = o.points().iter().map(|p| DVec2::new(p.x, p.y)).collect();
                        check_simple(&flat, 1e-9).unwrap();
                    }
                }
            }
        }
    }
}
