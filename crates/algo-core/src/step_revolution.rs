//! Surfaces of revolution as a STEP file can hold them.
//!
//! STEP's `SURFACE_OF_REVOLUTION` is a profile turned about an axis and nothing more, while the
//! kernel's may be stretched or mirrored after turning. Turned and stretched along its own axis
//! (or evenly) it is still a surface of revolution, of the stretched profile; stretched any other
//! way its circles become ellipses, which only a rational B-spline surface holds exactly.
//!
//! A turned arc that makes part of a ball is written as the `SPHERICAL_SURFACE` it is.

use std::f64::consts::{FRAC_PI_2, TAU};
use std::fmt;

use truck_geometry::prelude::Sphere;
use truck_modeling::{
    BSplineCurve, BSplineSurface, BoundedCurve, Curve, EuclideanSpace, InnerSpace, Invertible, KnotVec, Matrix4,
    NurbsCurve, NurbsSurface, ParametricCurve, ParametricSurface3D, Point3, Processor, Rad, RevolutedCurve, Surface,
    Transform, Transformed, Vector3, Vector4,
};
use truck_stepio::out::{DisplayByStep, StepLength, StepSurface};
use truck_topology::compress::{CompressedFace, CompressedShell};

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
                let points = shell.faces[f].boundaries.iter().flatten().flat_map(|e| edge_points(&shell.edges[e.index].curve));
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

/// A face's surface as it is written to a STEP file: the kernel's own, or a true sphere, which the
/// kernel has only as a turned arc.
#[derive(Clone, Debug)]
pub(crate) enum WrittenSurface {
    Kernel(Surface),
    Ball(Processor<Sphere, Matrix4>),
}

impl DisplayByStep for WrittenSurface {
    fn fmt(&self, idx: usize, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Kernel(surface) => DisplayByStep::fmt(surface, idx, f),
            Self::Ball(sphere) => DisplayByStep::fmt(sphere, idx, f),
        }
    }
}

impl StepLength for WrittenSurface {
    fn step_length(&self) -> usize {
        match self {
            Self::Kernel(surface) => surface.step_length(),
            Self::Ball(sphere) => sphere.step_length(),
        }
    }
}

impl StepSurface for WrittenSurface {}

/// The same shell with every turned arc that makes part of a ball put on a `SPHERICAL_SURFACE`.
///
/// Readers know a sphere from its centre and radius. From a turned arc they have to work it out,
/// and SolidCraft, whose SMLib kernel does, then found the arc's B-spline parameters at odds with
/// the sphere's and refused to model with any ball until it was repaired.
///
/// Takes a shell whose faces already have the sense STEP reads a `SURFACE_OF_REVOLUTION` with,
/// and turns over those where the sphere's own normal, away from its centre, is the other way.
pub(crate) fn balls_as_spheres(
    shell: CompressedShell<Point3, Curve, Surface>,
) -> CompressedShell<Point3, Curve, WrittenSurface> {
    let CompressedShell { vertices, edges, faces } = shell;
    let faces = faces
        .into_iter()
        .map(|mut face| {
            let points = face.boundaries.iter().flatten().flat_map(|e| edge_points(&edges[e.index].curve));
            let surface = match ball(&face.surface, points) {
                Some((sphere, turned_over)) => {
                    if turned_over {
                        turn_over(&mut face);
                    }
                    WrittenSurface::Ball(sphere)
                }
                None => WrittenSurface::Kernel(face.surface),
            };
            CompressedFace { boundaries: face.boundaries, orientation: face.orientation, surface }
        })
        .collect();
    CompressedShell { vertices, edges, faces }
}

/// Turns a face over and walks its loops the other way: the same face, on a surface that faces
/// the other way.
pub(crate) fn turn_over<S>(face: &mut CompressedFace<S>) {
    face.orientation = !face.orientation;
    for boundary in &mut face.boundaries {
        boundary.reverse();
        for edge in boundary.iter_mut() {
            edge.orientation = !edge.orientation;
        }
    }
}

/// Points along an edge, close enough together to tell how far round its axis a face reaches.
fn edge_points(curve: &Curve) -> impl Iterator<Item = Point3> + '_ {
    let (t0, t1) = curve.range_tuple();
    (0..=EDGE_SAMPLES).map(move |k| curve.subs(t0 + (t1 - t0) * k as f64 / EDGE_SAMPLES as f64))
}

/// The sphere that a turned arc is part of, about the same axis and with its seam (the meridian
/// where its angles start over) in the middle of the widest gap that `points` on the face leave
/// round the axis; and whether the sphere faces the other way from the `SURFACE_OF_REVOLUTION`
/// the surface would be written as. `None` for any other surface.
fn ball(surface: &Surface, points: impl Iterator<Item = Point3>) -> Option<(Processor<Sphere, Matrix4>, bool)> {
    let Surface::RevolutedCurve(turned) = surface else {
        return None;
    };
    let (rev, transform) = (turned.entity(), *turned.transform());
    let axis = rev.axis().normalize();
    // Any other stretch is gone from the shell, see [`unstretched`].
    if !matches!(shape_after(&transform, axis), Stretch::Even) {
        return None;
    }
    let profile = as_nurbs(rev.entity_curve())?.transformed(transform);
    let origin = transform.transform_point(rev.origin());
    let axis = transform.transform_vector(axis).normalize();
    let place = |p: Point3| {
        let along = (p - origin).dot(axis);
        (along, (p - origin - axis * along).magnitude())
    };

    // The point of the axis as far from the profile's lowest point as from its highest is the
    // centre, if every other point is that far from it too. A rational quadratic that meets a
    // circle more than four times within one span is the circle.
    let knots = profile.knot_vec();
    let parameters: Vec<f64> = (1..knots.len())
        .filter(|&i| knots[i] > knots[i - 1])
        .flat_map(|i| (0..=8).map(move |k| (i, k)))
        .map(|(i, k)| knots[i - 1] + (knots[i] - knots[i - 1]) * k as f64 / 8.0)
        .collect();
    let places: Vec<(f64, f64)> = parameters.iter().map(|&t| place(profile.subs(t))).collect();
    let low = places.iter().copied().min_by(|a, b| a.0.total_cmp(&b.0))?;
    let high = places.iter().copied().max_by(|a, b| a.0.total_cmp(&b.0))?;
    let rise = high.0 - low.0;
    let middle = 0.5 * (low.0 + high.0) + 0.5 * (high.1 - low.1) * (high.1 + low.1) / rise;
    let radius = (low.0 - middle).hypot(low.1);
    let on_ball = |&(along, out): &(f64, f64)| ((along - middle).hypot(out) - radius).abs() <= 1e-9 * rise;
    if !(radius.is_finite() && radius > 0.0 && places.iter().all(on_ball)) {
        return None;
    }
    let centre = origin + axis * middle;

    // STEP turns the other way round from truck, so its normal is the opposite of truck's here.
    let widest = (0..places.len()).max_by(|&a, &b| places[a].1.total_cmp(&places[b].1))?;
    let from_centre = profile.subs(parameters[widest]) - centre;
    let revolved = RevolutedCurve::by_revolution(Curve::NurbsCurve(profile), origin, axis);
    let turned_over = revolved.normal(parameters[widest], 0.0).dot(from_centre) > 0.0;

    let x = square_to(axis);
    let y = axis.cross(x);
    let mut angles: Vec<f64> = points
        .map(|p| ((p - centre).dot(x), (p - centre).dot(y)))
        .filter(|(x, y)| x.hypot(*y) > 1e-6 * radius)
        .map(|(x, y)| y.atan2(x).rem_euclid(TAU))
        .collect();
    let seam = widest_gap(&mut angles).map_or(0.0, |(gap, start)| start + 0.5 * gap);
    let x = x * seam.cos() + y * seam.sin();
    let place = Matrix4::from_cols(x.extend(0.0), axis.cross(x).extend(0.0), axis.extend(0.0), centre.to_homogeneous());
    Some((Processor::new(Sphere::new(Point3::origin(), radius)).transformed(place), turned_over))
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
    Ok(swept(&profile, origin, axis, transform, start, turn))
}

/// A surface of revolution all the way round as an exact rational B-spline surface, with the same
/// parameters the same way round; `None` when its profile is an intersection curve.
pub(crate) fn whole_turn(surface: &Processor<RevolutedCurve<Curve>, Matrix4>) -> Option<NurbsSurface<Vector4>> {
    let turned = surface.entity();
    let profile = as_nurbs(turned.entity_curve())?;
    let axis = turned.axis().normalize();
    let mut whole = swept(&profile, turned.origin(), axis, surface.transform(), 0.0, TAU);
    if !surface.orientation() {
        whole.swap_axes();
    }
    Some(whole)
}

/// `profile` turned about (`origin`, `axis`), from the angle `start` on by `turn`, and then mapped
/// by `transform`.
fn swept(
    profile: &NurbsCurve<Vector4>,
    origin: Point3,
    axis: Vector3,
    transform: &Matrix4,
    start: f64,
    turn: f64,
) -> NurbsSurface<Vector4> {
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
    NurbsSurface::new(BSplineSurface::new((profile.knot_vec().clone(), KnotVec::from(knots)), control))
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
        for (factor, written) in [
            (DVec3::ONE, "SPHERICAL_SURFACE"),
            (DVec3::splat(1e-3), "SPHERICAL_SURFACE"),
            (DVec3::splat(200.0), "SPHERICAL_SURFACE"),
            (DVec3::new(1.0, 1.0, 2.0), "SURFACE_OF_REVOLUTION"),
        ] {
            let text = step_text(&ball.scale_about(DVec3::ZERO, factor).unwrap());
            assert_eq!(text.matches(written).count(), 3, "{factor}");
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

    /// The `same_sense` of every face on a sphere in a STEP file, sorted.
    fn sphere_senses(text: &str) -> Vec<&str> {
        let ids: Vec<&str> = text.lines().filter_map(|l| l.split_once(" = SPHERICAL_SURFACE(")).map(|(id, _)| id).collect();
        let mut senses: Vec<&str> = text
            .lines()
            .filter(|l| l.contains(" = FACE_SURFACE("))
            .filter_map(|l| l.trim_end_matches(");").rsplit_once(", "))
            .filter(|(face, _)| ids.contains(&face.rsplit(", ").next().unwrap()))
            .map(|(_, sense)| sense)
            .collect();
        senses.sort_unstable();
        senses
    }

    #[test]
    fn balls_are_written_as_spheres_and_read_back() {
        let ball = Brep::sphere(DVec3::new(0.5, 0.5, 2.0), 2.0).unwrap();
        let block = Brep::box_centered(DVec3::ZERO, DVec3::new(8.0, 6.0, 4.0)).unwrap();
        let slope = Plane::new(DVec3::new(-3.0, 1.0, 2.0), DVec3::new(1.0, 2.0, -0.5), None).unwrap();
        // A sphere's own normal points away from its centre: out of a ball, and into the block
        // where the block has a dent.
        for (name, solid, sense) in [
            ("ball", ball.clone(), ".T."),
            ("dent", block.difference(&ball, 0.01).unwrap(), ".F."),
            ("knob", block.union(&ball, 0.01).unwrap(), ".T."),
            ("cap", ball.difference(&block, 0.01).unwrap(), ".T."),
        ] {
            let leaning = solid.rotate_axis(DVec3::ONE, DVec3::new(1.0, 2.0, 3.0), 33.0).unwrap();
            let mirrored = solid.scale_about(DVec3::X, DVec3::splat(7.5)).unwrap().moved(&RigidMove::mirror(&slope)).unwrap();
            for (how, solid) in [("as built", solid), ("leaning", leaning), ("larger, mirrored", mirrored)] {
                let text = step_text(&solid);
                let senses = sphere_senses(&text);
                assert!(!senses.is_empty() && senses.iter().all(|s| *s == sense), "{name} {how}: {senses:?}");
                assert!(!text.contains("SURFACE_OF_REVOLUTION"), "{name} {how}");
                let read = read_step(&text, 1.0).unwrap();
                assert_eq!((read.breps.len(), read.meshes.len()), (1, 0), "{name} {how}: {:?}", read.notes);
                let (was, now) = (measure(&solid, None).unwrap(), measure(&read.breps[0], None).unwrap());
                // The reader turns a sphere's poles away from the face, so its measure follows the
                // face's edges at other places than the original's.
                assert!((was.volume - now.volume).abs() < 1e-5 * was.volume, "{name} {how}: {} vs {}", was.volume, now.volume);
                let size = was.volume.cbrt();
                assert!(was.centroid.distance(now.centroid) < 1e-5 * size, "{name} {how}: {} vs {}", was.centroid, now.centroid);
            }
        }
    }

    #[test]
    fn a_sphere_has_its_seam_off_the_face() {
        let leaning = Brep::sphere(DVec3::new(0.5, 1.0, 2.0), 2.0).unwrap().rotate_axis(DVec3::ONE, DVec3::X, 25.0).unwrap();
        let shell = leaning.solid().compress().boundaries.remove(0);
        let mut balls = 0;
        for face in &shell.faces {
            let points = || face.boundaries.iter().flatten().flat_map(|e| edge_points(&shell.edges[e.index].curve));
            let Some((sphere, _)) = ball(&face.surface, points()) else {
                continue;
            };
            balls += 1;
            let place = sphere.transform();
            assert!((sphere.entity().radius() - 2.0).abs() < 1e-12);
            // Each face takes a third of the turn, so its edges are 60 degrees from the seam.
            let back = place.inverse_transform().unwrap();
            for p in points().map(|p| back.transform_point(p)) {
                assert!((p.to_vec().magnitude() - 2.0).abs() < 1e-9);
                assert!(p.x.hypot(p.y) < 0.05 || p.y.atan2(p.x).abs() > PI / 3.0 - 1e-6, "{p:?}");
            }
        }
        assert_eq!(balls, 3);
    }

    #[test]
    fn only_arcs_about_a_point_on_the_axis_make_balls() {
        let turned = |points: Vec<Vector4>, knots: Vec<f64>| {
            let profile = NurbsCurve::new(BSplineCurve::new(KnotVec::from(knots), points));
            Surface::RevolutedCurve(Processor::new(RevolutedCurve::by_revolution(Curve::NurbsCurve(profile), Point3::origin(), Vector3::unit_z())))
        };
        // A quarter circle in the xz plane about (off, 0, 0), with the middle point's weight.
        let quarter = |off: f64, w: f64| {
            let points = vec![Vector4::new(off + 1.0, 0.0, 0.0, 1.0), Vector4::new((off + 1.0) * w, 0.0, w, w), Vector4::new(off, 0.0, 1.0, 1.0)];
            turned(points, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0])
        };
        let is_ball = |surface: &Surface| ball(surface, std::iter::empty()).is_some();
        let arc = 0.5f64.sqrt();
        assert!(is_ball(&quarter(0.0, arc)));
        assert!(!is_ball(&quarter(3.0, arc)), "part of a ring");
        assert!(!is_ball(&quarter(0.0, arc + 1e-6)), "nearly a circle");
        assert!(!is_ball(&turned(vec![Vector4::new(2.0, 0.0, 0.0, 1.0), Vector4::new(1.0, 0.0, 3.0, 1.0)], vec![0.0, 0.0, 1.0, 1.0])), "a cone");
        assert!(!is_ball(&turned(vec![Vector4::new(2.0, 0.0, 1.0, 1.0), Vector4::new(1.0, 0.0, 1.0, 1.0)], vec![0.0, 0.0, 1.0, 1.0])), "a disc");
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
