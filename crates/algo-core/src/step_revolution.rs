//! Surfaces of revolution as a STEP file can hold them.
//!
//! STEP's `SURFACE_OF_REVOLUTION` is a profile turned about an axis and nothing more, while the
//! kernel's may be stretched or mirrored after turning. Turned and stretched along its own axis
//! (or evenly) it is still a surface of revolution, of the stretched profile; stretched any other
//! way its circles become ellipses, which only a rational B-spline surface holds exactly.

use std::f64::consts::{FRAC_PI_2, TAU};

use truck_modeling::{
    BSplineCurve, BSplineSurface, BoundedCurve, Curve, EuclideanSpace, InnerSpace, Invertible, KnotVec, Matrix4,
    NurbsCurve, NurbsSurface, ParametricCurve, Point3, Processor, Rad, RevolutedCurve, Surface,
    Transform, Transformed, Vector3, Vector4,
};
use truck_topology::compress::CompressedShell;

use crate::error::{CoreError, Result};

/// Points sampled along each edge to find how far round its axis a face reaches.
const EDGE_SAMPLES: usize = 24;

/// The same shell with every face on a stretched or mirrored surface of revolution put on a
/// surface that STEP can hold. Point for point the surfaces are the same and face the same way;
/// evenly scaled ones, which the writer handles itself, are left alone.
pub(crate) fn unstretched(mut shell: CompressedShell<Point3, Curve, Surface>) -> Result<CompressedShell<Point3, Curve, Surface>> {
    for f in 0..shell.faces.len() {
        let Surface::RevolutedCurve(turned) = &shell.faces[f].surface else {
            continue;
        };
        let (rev, transform) = (turned.entity(), *turned.transform());
        let (origin, axis) = (rev.origin(), rev.axis().normalize());
        let surface = match shape_after(&transform, axis) {
            Stretch::Even => continue,
            Stretch::AlongAxis(new_axis) => {
                let profile = rev.entity_curve().transformed(transform);
                let revolved = RevolutedCurve::by_revolution(profile, transform.transform_point(origin), new_axis);
                let mut out = Processor::new(revolved);
                if !turned.orientation() {
                    out.invert();
                }
                Surface::RevolutedCurve(out)
            }
            Stretch::Across => {
                let points = shell.faces[f].boundaries.iter().flatten().flat_map(|e| {
                    let curve = &shell.edges[e.index].curve;
                    let (t0, t1) = curve.range_tuple();
                    (0..=EDGE_SAMPLES).map(move |k| curve.subs(t0 + (t1 - t0) * k as f64 / EDGE_SAMPLES as f64))
                });
                let mut out = Surface::NurbsSurface(patch(rev.entity_curve(), origin, axis, &transform, points)?);
                if !turned.orientation() {
                    out.invert();
                }
                out
            }
        };
        shell.faces[f].surface = surface;
    }
    Ok(shell)
}

/// What a transform makes of the circles around an axis.
enum Stretch {
    /// Scaled the same in every direction.
    Even,
    /// Still circles, around this unit axis (turned so that they run the same way round it).
    AlongAxis(Vector3),
    /// Ellipses, or circles no longer square to one axis.
    Across,
}

fn shape_after(transform: &Matrix4, axis: Vector3) -> Stretch {
    let map = |v: Vector3| transform.transform_vector(v);
    let x = square_to(axis);
    let (a, x, y) = (map(axis), map(x), map(axis.cross(x)));
    // Relative to the lengths compared, so neither the solid's size nor its scale matters.
    let same = |p: f64, q: f64| (p - q).abs() <= 1e-12 * p.max(q);
    let square = |p: Vector3, q: Vector3| p.dot(q).abs() <= 1e-12 * p.magnitude() * q.magnitude();
    if !(same(x.magnitude(), y.magnitude()) && square(x, y) && square(a, x) && square(a, y)) {
        return Stretch::Across;
    }
    let mirrored = x.cross(y).dot(a) < 0.0;
    if same(a.magnitude(), x.magnitude()) && !mirrored {
        return Stretch::Even;
    }
    Stretch::AlongAxis(x.cross(y).normalize())
}

/// A unit vector square to the unit vector `axis`.
fn square_to(axis: Vector3) -> Vector3 {
    let other = if axis.x.abs() < 0.9 { Vector3::unit_x() } else { Vector3::unit_y() };
    (other - axis * other.dot(axis)).normalize()
}

/// `profile` turned about (`origin`, `axis`) and then mapped by `transform`, as an exact rational
/// B-spline surface over the angles that `points` (on the turned and mapped surface) take up and
/// a little to each side.
fn patch(
    profile: &Curve,
    origin: Point3,
    axis: Vector3,
    transform: &Matrix4,
    points: impl Iterator<Item = Point3>,
) -> Result<NurbsSurface<Vector4>> {
    let fail = |why: &str| CoreError::InvalidParameter(format!("cannot export STEP: a stretched surface of revolution {why}"));
    let inverse = transform.inverse_transform().ok_or_else(|| fail("is squashed flat"))?;
    let profile = as_nurbs(profile).ok_or_else(|| fail("has an intersection curve as its profile"))?;

    // Angles from the profile's middle, which is off the axis where an end may be on it.
    let radial = |p: Point3| {
        let d = p - origin;
        d - axis * d.dot(axis)
    };
    let (t0, t1) = profile.range_tuple();
    let from = radial(profile.subs(0.5 * (t0 + t1)));
    let size = from.magnitude();
    if size.is_nan() || size <= 0.0 {
        return Err(fail("has a profile on its own axis"));
    }
    let (x, y) = (from / size, axis.cross(from / size));
    let mut angles: Vec<f64> = points
        .map(|p| radial(inverse.transform_point(p)))
        .filter(|r| r.magnitude() > 1e-6 * size)
        .map(|r| r.dot(y).atan2(r.dot(x)).rem_euclid(TAU))
        .collect();
    let (gap, gap_start) = widest_gap(&mut angles).ok_or_else(|| fail("has no edges off its axis"))?;
    // The margin covers an edge that bulges between its samples.
    let margin = (0.05 * (TAU - gap)).min(0.25 * gap);
    let start = gap_start + gap - margin;
    let turn = TAU - gap + 2.0 * margin;

    // Each arc of at most 90° is a rational quadratic: its ends on the circle, and between them
    // the corner of the tangents, at 1 / cos(half) times the radius with weight cos(half). As a
    // map of homogeneous points: turn, and scale the part along the axis and the weight.
    let arcs = (turn / FRAC_PI_2 - 1e-9).ceil().max(1.0) as usize;
    let half = turn / arcs as f64 / 2.0;
    let to_origin = Matrix4::from_translation(-origin.to_vec());
    let and_back = *transform * Matrix4::from_translation(origin.to_vec());
    let columns: Vec<Matrix4> = (0..=2 * arcs)
        .map(|k| {
            let weight = if k % 2 == 1 { half.cos() } else { 1.0 };
            let mut turned = Matrix4::from_axis_angle(axis, Rad(start + half * k as f64));
            for (column, along) in [(&mut turned.x, axis.x), (&mut turned.y, axis.y), (&mut turned.z, axis.z)] {
                *column += (axis * (along * (weight - 1.0))).extend(0.0);
            }
            turned.w.w = weight;
            and_back * turned * to_origin
        })
        .collect();
    let mut knots = vec![start; 3];
    for k in 1..arcs {
        knots.extend([start + 2.0 * half * k as f64; 2]);
    }
    knots.extend([start + turn; 3]);

    let profile = profile.non_rationalized();
    let control = profile.control_points().iter().map(|p| columns.iter().map(|m| m * p).collect()).collect();
    Ok(NurbsSurface::new(BSplineSurface::new((profile.knot_vec().clone(), KnotVec::from(knots)), control)))
}

/// The widest gap between neighbouring angles in [0, 2π), the one across 2π included, and the
/// angle it starts at. Sorts `angles`; `None` when there are none.
pub(crate) fn widest_gap(angles: &mut [f64]) -> Option<(f64, f64)> {
    angles.sort_by(f64::total_cmp);
    let last = *angles.last()?;
    let mut widest = (TAU - last + angles[0], last);
    for pair in angles.windows(2) {
        if pair[1] - pair[0] > widest.0 {
            widest = (pair[1] - pair[0], pair[0]);
        }
    }
    Some(widest)
}

/// A curve as a rational B-spline, exactly; `None` for an intersection curve, which has no such form.
pub(crate) fn as_nurbs(curve: &Curve) -> Option<NurbsCurve<Vector4>> {
    match curve {
        Curve::Line(l) => Some(NurbsCurve::new(BSplineCurve::new(
            KnotVec::bezier_knot(1),
            vec![l.0.to_vec().extend(1.0), l.1.to_vec().extend(1.0)],
        ))),
        Curve::BSplineCurve(b) => Some(NurbsCurve::from(b.clone())),
        Curve::NurbsCurve(n) => Some(n.clone()),
        Curve::IntersectionCurve(_) => None,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use glam::DVec3;
    use truck_modeling::{ParametricSurface, ParametricSurface3D};

    use super::*;
    use crate::finish::measure;
    use crate::step_import::read_step;
    use crate::{Brep, Plane, Polyline, RigidMove, write_step};


    /// Solids with every way a revolved face can lie: a ball, a cone that ends on its axis, a
    /// ring turned part of the way, and a block with a ball-shaped dent.
    fn solids() -> Vec<(&'static str, Brep)> {
        let turned = |points: &[(f64, f64)], angle| {
            let profile = points.iter().map(|&(x, z)| DVec3::new(x, 0.0, z)).collect();
            Brep::revolve_curve(&Polyline::new(profile, true).unwrap(), DVec3::ZERO, DVec3::Z, angle).unwrap()
        };
        let ball = Brep::sphere(DVec3::new(0.5, 1.0, 2.0), 2.0).unwrap();
        let block = Brep::box_centered(DVec3::ZERO, DVec3::new(8.0, 6.0, 4.0)).unwrap();
        vec![
            ("dent", block.difference(&ball, 0.01).unwrap()),
            ("ball", ball),
            ("cone", turned(&[(0.0, 0.0), (3.0, 0.0), (0.0, 5.0)], 360.0)),
            ("ring", turned(&[(3.0, 0.0), (5.0, 0.0), (4.0, 2.0)], 270.0)),
        ]
    }

    fn step_text(solid: &Brep) -> String {
        let mut file = Vec::new();
        write_step(&[solid], &mut file).unwrap();
        String::from_utf8(file).unwrap()
    }

    #[test]
    fn stretched_surfaces_are_the_same_points_and_face_the_same_way() {
        let slope = Plane::new(DVec3::new(-3.0, 1.0, 2.0), DVec3::new(1.0, 2.0, -0.5), None).unwrap();
        for (name, solid) in solids() {
            let leaning = solid.rotate_axis(DVec3::ZERO, DVec3::new(1.0, 1.0, 0.0), 40.0).unwrap();
            let across = solid.scale_about(DVec3::X, DVec3::new(2.0, 1.0, 1.5)).unwrap();
            for (how, stretched) in [
                ("along", solid.scale_about(DVec3::X, DVec3::new(1.0, 1.0, 2.5)).unwrap()),
                ("across", across.clone()),
                ("leaning", leaning.scale_about(DVec3::X, DVec3::new(2.0, 1.0, 1.5)).unwrap()),
                ("mirrored", across.moved(&RigidMove::mirror(&slope)).unwrap()),
                ("flat", solid.scale_about(DVec3::X, DVec3::new(20.0, 1.0, 0.1)).unwrap()),
            ] {
                let before = stretched.solid().compress().boundaries.remove(0);
                let after = unstretched(before.clone()).unwrap();
                let mut changed = 0;
                for (old, new) in before.faces.iter().zip(&after.faces) {
                    let Surface::RevolutedCurve(turned) = &old.surface else {
                        continue;
                    };
                    changed += 1;
                    let what = format!("{name} {how}");
                    if how == "along" {
                        assert!(matches!(new.surface, Surface::RevolutedCurve(_)), "{what}");
                    } else {
                        assert!(matches!(new.surface, Surface::NurbsSurface(_)), "{what}");
                    }
                    // Taken back to before the stretch, a point of the new surface is as far along
                    // and as far from the axis as the profile's point of the same parameter.
                    let (rev, back) = (turned.entity(), turned.transform().inverse_transform().unwrap());
                    let place = |p: Point3| {
                        let d = p - rev.origin();
                        let along = d.dot(rev.axis());
                        (along, (d - rev.axis() * along).magnitude())
                    };
                    let (us, vs) = new.surface.try_range_tuple();
                    let ((Some((u0, u1)), Some((v0, v1))), swapped) = ((us, vs), !turned.orientation()) else {
                        panic!("{what}: unbounded");
                    };
                    for (i, j) in (0..=8).flat_map(|i| (0..=8).map(move |j| (i, j))) {
                        let (u, v) = (u0 + (u1 - u0) * i as f64 / 8.0, v0 + (v1 - v0) * j as f64 / 8.0);
                        let along_profile = if swapped { v } else { u };
                        let point = back.transform_point(new.surface.subs(u, v));
                        let (p, q) = (place(point), place(rev.entity_curve().subs(along_profile)));
                        assert!((p.0 - q.0).abs() < 1e-9 && (p.1 - q.1).abs() < 1e-9, "{what}: {p:?} {q:?}");
                        if p.1 < 1e-6 {
                            continue; // no normal at a cone's tip
                        }
                        let radial = point - rev.origin() - rev.axis() * p.0;
                        let x = rev.entity_curve().subs(along_profile) - rev.origin() - rev.axis() * q.0;
                        let angle = rev.axis().cross(x).dot(radial).atan2(x.dot(radial)).rem_euclid(TAU);
                        let same = if swapped { turned.normal(angle, along_profile) } else { turned.normal(along_profile, angle) };
                        assert!(new.surface.normal(u, v).dot(same) > 1.0 - 1e-6, "{what}");
                    }
                }
                assert!(changed > 0, "{name} {how}");
            }
        }
    }

    #[test]
    fn unevenly_stretched_ball_writes_and_reads_back_at_its_size() {
        // The ball's poles are cut flat 2% of its radius out.
        let half: f64 = (1.0f64 - 0.02 * 0.02).sqrt();
        let volume = 2.0 * PI * (half - half.powi(3) / 3.0) * 27.0 * 3.0;
        let egg = Brep::sphere(DVec3::new(1.0, 0.0, 0.0), 3.0).unwrap().scale_about(DVec3::ZERO, DVec3::new(2.0, 1.0, 1.5)).unwrap();
        let text = step_text(&egg);
        assert_eq!(text.matches("RATIONAL_B_SPLINE_SURFACE").count(), 3);
        assert!(!text.contains("SURFACE_OF_REVOLUTION"));
        let read = read_step(&text, 1.0).unwrap();
        assert_eq!((read.breps.len(), read.meshes.len()), (1, 0), "{:?}", read.notes);
        let back = measure(&read.breps[0], None).unwrap();
        assert!((back.volume - volume).abs() < 1e-6 * volume, "{} vs {volume}", back.volume);
        assert!(back.centroid.distance(DVec3::new(2.0, 0.0, 0.0)) < 1e-6, "{}", back.centroid);
    }

    #[test]
    fn only_uneven_stretches_change_what_is_written() {
        let ball = Brep::sphere(DVec3::ZERO, 3.0).unwrap();
        for factor in [DVec3::ONE, DVec3::splat(1e-3), DVec3::splat(200.0), DVec3::new(1.0, 1.0, 2.0)] {
            let text = step_text(&ball.scale_about(DVec3::ZERO, factor).unwrap());
            assert_eq!(text.matches("SURFACE_OF_REVOLUTION").count(), 3, "{factor}");
        }
        // A plain solid's surfaces are not touched, whichever way it is turned.
        let leaning = ball.rotate_axis(DVec3::ONE, DVec3::new(1.0, 2.0, 3.0), 33.0).unwrap();
        let shell = leaning.solid().compress().boundaries.remove(0);
        for (old, new) in shell.faces.iter().zip(&unstretched(shell.clone()).unwrap().faces) {
            if let (Surface::RevolutedCurve(a), Surface::RevolutedCurve(b)) = (&old.surface, &new.surface) {
                assert_eq!(a.transform(), b.transform());
            }
        }
    }

    #[test]
    fn widest_gap_counts_the_wrap() {
        assert_eq!(widest_gap(&mut []), None);
        assert_eq!(widest_gap(&mut [1.0]), Some((TAU, 1.0)));
        assert_eq!(widest_gap(&mut [6.0, 0.5, 3.0]), Some((3.0, 3.0)));
        assert_eq!(widest_gap(&mut [2.0, 1.0, 3.0]), Some((TAU - 2.0, 3.0)));
    }

    #[test]
    fn transforms_are_told_apart_whatever_their_scale() {
        for size in [1e-4, 1.0, 1e5] {
            let kind = |x: f64, y: f64, z: f64| shape_after(&Matrix4::from_nonuniform_scale(x * size, y * size, z * size), Vector3::unit_z());
            assert!(matches!(kind(1.0, 1.0, 1.0), Stretch::Even));
            assert!(matches!(kind(1.0, 1.0, 2.0), Stretch::AlongAxis(a) if (a - Vector3::unit_z()).magnitude() < 1e-12));
            assert!(matches!(kind(1.0, 2.0, 1.0), Stretch::Across));
            // A mirror turns the circles over, so they run the right way round the opposite axis.
            assert!(matches!(kind(-1.0, 1.0, 1.0), Stretch::AlongAxis(a) if (a + Vector3::unit_z()).magnitude() < 1e-12));
        }
    }
}
