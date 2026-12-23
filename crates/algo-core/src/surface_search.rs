//! Finding the parameters of a point on a surface.
//!
//! These stand in for truck's searches, which are poor on revolved surfaces. Its nearest-point
//! search there steps through both parameters at once, and from a hint that isn't close it can
//! find nothing, or a place on the far side; without a hint it tries 10,000 points first. Its
//! exact search divides by the radius of the profile's nearest point among 50, so where the
//! profile ends on the axis (the middle of a disc, the tip of a cone, the poles of a ball) it
//! finds nothing near that end: within 4 mm of the axis on a disc 400 mm in radius.
//!
//! The angle of a point around the axis needs no search. Turned back by it, the point lies in the
//! plane of the profile, and only its place along the profile is left to find.
//!
//! On spline surfaces truck's searches do, except where a whole side of the surface is drawn
//! together into one point, as at the top of a loft that ends in one. Near there they stop early
//! or find nothing, so those surfaces are searched by [`settle`].

use std::f64::consts::TAU;

use truck_meshalgo::prelude::{MeshableShape, PolylineableCurve};
use truck_modeling::{
    BoundedCurve, Curve, D2, Homogeneous, InnerSpace, KnotVec, Matrix4, MetricSpace,
    ParameterDivision2D, ParameterRange, ParametricCurve, ParametricSurface, ParametricSurface3D,
    Point3, RevolutedCurve, SPHint2D, SearchNearestParameter, SearchParameter, SquareMatrix,
    Surface, TOLERANCE, Tolerance, Transform, Vector3,
};
use truck_topology::Shell;

use crate::brep::MeshedShell;

/// How far past the rim of a spline surface a point may be, as a part of the surface. Its formula
/// goes on there, and booleans close in on a point at the rim from either side.
const PAST_RIM: f64 = 0.05;

/// The parameters of `point` on `surface`, or `None` when it isn't on it.
pub(crate) fn search_parameter(
    surface: &Surface,
    point: Point3,
    hint: Option<(f64, f64)>,
    trials: usize,
) -> Option<(f64, f64)> {
    let Surface::RevolutedCurve(turned) = surface else {
        return match Spline::of(surface).filter(Spline::comes_to_a_point) {
            Some(spline) => spline
                .nearest(surface, point, hint, PAST_RIM)
                .filter(|&(u, v)| surface.subs(u, v).near(&point)),
            None => surface.search_parameter(point, hint, trials),
        };
    };
    // Truck takes the first of the hint for the place along the profile whichever way round the
    // parameters are.
    let ordered = |(a, b): (f64, f64)| if turned.orientation() { (a, b) } else { (b, a) };
    surface
        .search_parameter(point, hint.map(ordered), trials)
        .filter(|&found| !past_axis(turned.entity(), ordered(found).0))
        .or_else(|| {
            search_nearest_parameter(surface, point, hint, trials)
                .filter(|&(u, v)| surface.subs(u, v).near(&point))
        })
}

/// Whether a place along a profile is on the far side of the axis from the profile. From the end
/// of a line on the axis, truck's exact search can run on past it, to where the line meets the
/// same circle again half a turn round.
fn past_axis(revolved: &RevolutedCurve<Curve>, along: f64) -> bool {
    let from_axis = |p: Point3| {
        let arm = p - revolved.origin();
        arm - revolved.axis() * revolved.axis().dot(arm)
    };
    let profile = revolved.entity_curve();
    let (t0, t1) = profile.range_tuple();
    let middle = from_axis(profile.subs(0.5 * (t0 + t1)));
    !(t0..=t1).contains(&along)
        && from_axis(profile.subs(along)).dot(middle) < -1e-6 * middle.magnitude2()
}

/// The parameters of the point of `surface` nearest to `point`. The angle around a revolved
/// surface is the one nearest the hint's, and on the axis, where any angle does, it is the hint's.
pub(crate) fn search_nearest_parameter(
    surface: &Surface,
    point: Point3,
    hint: Option<(f64, f64)>,
    trials: usize,
) -> Option<(f64, f64)> {
    let by_truck = |hint| surface.search_nearest_parameter(point, hint, trials);
    let Surface::RevolutedCurve(turned) = surface else {
        return match Spline::of(surface) {
            Some(spline) if spline.comes_to_a_point() => {
                spline.nearest(surface, point, hint, PAST_RIM)
            }
            _ => by_truck(hint),
        };
    };
    let ordered = |(a, b): (f64, f64)| if turned.orientation() { (a, b) } else { (b, a) };
    let transform = turned.transform();
    let found = transform
        .invert()
        .and_then(|back| {
            nearest_on_revolved(
                turned.entity(),
                back.transform_point(point),
                hint.map(ordered),
                trials,
            )
        })
        .map(ordered);
    let Some(found) = found else {
        return by_truck(hint);
    };
    if keeps_shape(transform) {
        return Some(found);
    }
    // Stretched, the nearest point is another one, but close enough to start from.
    let off = |(u, v): (f64, f64)| surface.subs(u, v).distance2(point);
    by_truck(Some(found))
        .filter(|&better| off(better) < off(found))
        .or(Some(found))
}

/// The parameters of the point of a spline surface nearest to `point`, within its rim; `None` for
/// any other surface. Slower than [`search_nearest_parameter`], which goes on past the rim and
/// can end up far from it.
pub(crate) fn nearest_within_rim(
    surface: &Surface,
    point: Point3,
    hint: Option<(f64, f64)>,
) -> Option<(f64, f64)> {
    let spline = Spline::of(surface)?;
    // Edges mostly run along the rim, and near a tip only the rim tells where they are.
    let at_rim = spline.nearest_on_rim(surface, point);
    if at_rim.1 <= TOLERANCE {
        return Some((at_rim.0[0], at_rim.0[1]));
    }
    let (u, v) = spline.nearest(surface, point, hint, 0.0)?;
    let nearer = at_rim.1 < surface.subs(u, v).distance(point);
    Some(if nearer {
        (at_rim.0[0], at_rim.0[1])
    } else {
        (u, v)
    })
}

/// The place along the profile and the angle of the point of `revolved` nearest to `point`;
/// `None` unless the profile lies in one plane with the axis, on one side of it.
fn nearest_on_revolved(
    revolved: &RevolutedCurve<Curve>,
    point: Point3,
    hint: Option<(f64, f64)>,
    trials: usize,
) -> Option<(f64, f64)> {
    let (profile, origin, axis) = (revolved.entity_curve(), revolved.origin(), revolved.axis());
    let from_axis = |p: Point3| (p - origin) - axis * axis.dot(p - origin);
    let (t0, t1) = profile.range_tuple();
    let samples = [0.0, 0.25, 0.5, 0.75, 1.0].map(|s| from_axis(profile.subs(t0 + (t1 - t0) * s)));
    let widest = samples
        .into_iter()
        .max_by(|a, b| a.magnitude2().total_cmp(&b.magnitude2()))?;
    // An end on the axis lies a hair to either side of it, and a file's numbers are rounded.
    let hair = 1e-6 * widest.magnitude2();
    if widest.magnitude() <= TOLERANCE
        || samples
            .iter()
            .any(|s| s.cross(widest).magnitude() > hair || s.dot(widest) < -hair)
    {
        return None;
    }
    let out = widest.normalize();
    let arm = from_axis(point);
    let angle = if arm.magnitude() <= 1e-12 * (1.0 + widest.magnitude()) {
        hint.map_or(0.0, |(_, angle)| angle)
    } else {
        let angle = out.cross(arm).dot(axis).atan2(out.dot(arm)).rem_euclid(TAU);
        hint.map_or(angle, |(_, near)| {
            angle + ((near - angle) / TAU).round() * TAU
        })
    };
    let turned_back = origin + axis * axis.dot(point - origin) + out * arm.magnitude();
    let along = hint
        .and_then(|(t, _)| profile.search_nearest_parameter(turned_back, t, trials))
        .or_else(|| profile.search_nearest_parameter(turned_back, None, trials))?;
    (along.is_finite() && angle.is_finite()).then_some((along, angle))
}

/// What it takes to search a spline surface.
struct Spline<'a> {
    /// Its knots, along u and v.
    knots: [&'a KnotVec; 2],
    /// The sides drawn together into one point: which parameter ends there, where, and the point.
    tips: Vec<(usize, f64, Point3)>,
}

impl<'a> Spline<'a> {
    /// `None` for any other surface.
    fn of(surface: &'a Surface) -> Option<Self> {
        match surface {
            Surface::BSplineSurface(b) => {
                Self::new([b.uknot_vec(), b.vknot_vec()], b.control_points(), |&p| p)
            }
            Surface::NurbsSurface(n) => {
                let knots = [n.uknot_vec(), n.vknot_vec()];
                Self::new(knots, n.control_points(), |p| p.to_point())
            }
            _ => None,
        }
    }

    fn new<P>(
        knots: [&'a KnotVec; 2],
        points: &[Vec<P>],
        place: impl Fn(&P) -> Point3,
    ) -> Option<Self> {
        let (rows, columns) = (points.len(), points.first()?.len());
        let at = |i: usize, j: usize| place(&points[i][j]);
        let mut tips = Vec::new();
        for (along, last, others) in [(0, rows - 1, columns), (1, columns - 1, rows)] {
            let ends = [
                (0, knots[along][0]),
                (last, knots[along][knots[along].len() - 1]),
            ];
            for (k, end) in ends {
                let on_side = |i: usize| if along == 0 { at(k, i) } else { at(i, k) };
                let tip = on_side(0);
                if (1..others).all(|i| on_side(i).distance2(tip) <= 1e-2 * TOLERANCE * TOLERANCE) {
                    tips.push((along, end, tip));
                }
            }
        }
        Some(Self { knots, tips })
    }

    fn comes_to_a_point(&self) -> bool {
        !self.tips.is_empty()
    }

    /// The place on the rim nearest to `point`, and how far off that is: from the nearest of some
    /// places on each side, along that side.
    fn nearest_on_rim(&self, surface: &Surface, point: Point3) -> ([f64; 2], f64) {
        let rim = self.knots.map(|k| (k[0], k[k.len() - 1]));
        let mut best = ([rim[0].0, rim[1].0], f64::INFINITY);
        for along in 0..2 {
            let places = places_along(self.knots[1 - along]);
            for end in [rim[along].0, rim[along].1] {
                let place = |&at: &f64| if along == 0 { [end, at] } else { [at, end] };
                let off = |at: &[f64; 2]| surface.subs(at[0], at[1]).distance2(point);
                let start = places
                    .iter()
                    .map(place)
                    .min_by(|a, b| off(a).total_cmp(&off(b)));
                let mut side = rim;
                side[along] = (end, end);
                let found = start.map(|at| settle(surface, point, at, side, [false; 2]));
                best = found.filter(|found| found.1 < best.1).unwrap_or(best);
            }
        }
        best
    }

    /// The parameters of the point of the surface nearest to `point`, looked for from the hint
    /// first, and up to `past` (as a part of the surface) beyond its rim. At a tip, where one of
    /// the parameters means nothing, that one is the hint's.
    fn nearest(
        &self,
        surface: &Surface,
        point: Point3,
        hint: Option<(f64, f64)>,
        past: f64,
    ) -> Option<(f64, f64)> {
        let rim = self.knots.map(|k| (k[0], k[k.len() - 1]));
        let hint = hint.map(|(u, v)| [u.clamp(rim[0].0, rim[0].1), v.clamp(rim[1].0, rim[1].1)]);
        let at_tip = self.tips.iter().find(|tip| tip.2.near(&point));
        if let Some(&(along, end, _)) = at_tip {
            let mut at = hint.unwrap_or(rim.map(|(from, to)| 0.5 * (from + to)));
            at[along] = end;
            return Some((at[0], at[1]));
        }
        let is_tip = |along: usize, at: f64| self.tips.iter().any(|t| (t.0, t.1) == (along, at));
        let ranges = [0, 1].map(|along| {
            let (from, to) = rim[along];
            let more = |end: f64| {
                if is_tip(along, end) {
                    0.0
                } else {
                    past * (to - from)
                }
            };
            (from - more(from), to + more(to))
        });
        let inside = |at: &[f64; 2]| (0..2).all(|i| ranges[i].0 < at[i] && at[i] < ranges[i].1);
        // From a tip there is no telling which way to go.
        let on_tip = |at: &[f64; 2]| (0..2).any(|along| is_tip(along, at[along]));
        let open = [false; 2];
        let near = hint
            .filter(|at| !on_tip(at))
            .map(|at| settle(surface, point, at, ranges, open));
        // Where a surface almost folds over, a point at the rim has another nearest place inside.
        if let Some((at, off)) = near
            && (off <= TOLERANCE || (past > 0.0 && inside(&at)))
        {
            return Some((at[0], at[1]));
        }
        let places = self.knots.map(places_along);
        let grid: Vec<([f64; 2], Point3)> = places[0]
            .iter()
            .flat_map(|&u| places[1].iter().map(move |&v| [u, v]))
            .filter(|at| !on_tip(at))
            .map(|at| (at, surface.subs(at[0], at[1])))
            .collect();
        let far = settle_from_nearest(surface, point, &grid, ranges, open, TOLERANCE);
        [near, Some(far)]
            .into_iter()
            .flatten()
            .filter(|found| found.1.is_finite())
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|([u, v], _)| (u, v))
    }
}

/// Places along a spline to look at: its knots, and a few between each and the next.
pub(crate) fn places_along(knots: &KnotVec) -> Vec<f64> {
    let mut ends: Vec<f64> = knots.iter().copied().collect();
    let range = ends[ends.len() - 1] - ends[0];
    ends.dedup_by(|a, b| *a - *b < 1e-9 * range);
    let between = (32 / (ends.len() - 1).max(1)).max(3);
    let mut places: Vec<f64> = ends
        .windows(2)
        .flat_map(|w| (0..between).map(move |k| w[0] + (w[1] - w[0]) * k as f64 / between as f64))
        .collect();
    places.push(knots[knots.len() - 1]);
    places
}

/// Goes from the nearest of some places on a surface to the point nearest to `point`, and from
/// farther ones too while that is more than `enough` off: a surface can come close to itself.
/// Gives the parameters, and how far off the point is.
pub(crate) fn settle_from_nearest<S>(
    surface: &S,
    point: Point3,
    grid: &[([f64; 2], Point3)],
    ranges: [(f64, f64); 2],
    closed: [bool; 2],
    enough: f64,
) -> ([f64; 2], f64)
where
    S: ParametricSurface<Point = Point3, Vector = Vector3>,
{
    let mut starts: Vec<(f64, [f64; 2])> = grid
        .iter()
        .map(|&(at, on)| (on.distance2(point), at))
        .collect();
    let mut best = ([ranges[0].0, ranges[1].0], f64::INFINITY);
    for _ in 0..8 {
        let Some(&(_, start)) = starts.iter().min_by(|a, b| a.0.total_cmp(&b.0)) else {
            break;
        };
        let found = settle(surface, point, start, ranges, closed);
        if found.1 < best.1 {
            best = found;
        }
        if best.1 <= enough {
            break;
        }
        starts.retain(|(_, at)| {
            (0..2).any(|i| {
                let apart = (at[i] - start[i]).abs() / (ranges[i].1 - ranges[i].0);
                (if closed[i] {
                    apart.min(1.0 - apart)
                } else {
                    apart
                }) > 0.08
            })
        });
    }
    best
}

/// Goes from a place on a surface to the point nearest to `point` by Newton's steps, each cut
/// short until it leads nearer. The parameters stay in their ranges, or go on round where the
/// surface is closed. Gives them, and how far off the point is.
pub(crate) fn settle<S>(
    surface: &S,
    point: Point3,
    mut at: [f64; 2],
    ranges: [(f64, f64); 2],
    closed: [bool; 2],
) -> ([f64; 2], f64)
where
    S: ParametricSurface<Point = Point3, Vector = Vector3>,
{
    let kept = |i: usize, x: f64| {
        let (from, to) = ranges[i];
        if closed[i] {
            from + (x - from).rem_euclid(to - from)
        } else {
            x.clamp(from, to)
        }
    };
    let mut off = surface.subs(at[0], at[1]).distance(point);
    for _ in 0..50 {
        let [u, v] = at;
        let away = point - surface.subs(u, v);
        let ders = [surface.uder(u, v), surface.vder(u, v)];
        let mut step = combination(ders[0], ders[1], away);
        for i in 0..2 {
            let (from, to) = ranges[i];
            if !closed[i] && ((at[i] <= from && step[i] < 0.0) || (at[i] >= to && step[i] > 0.0)) {
                // Along the end of the surface only.
                let other = ders[1 - i];
                step[i] = 0.0;
                step[1 - i] = away.dot(other) / other.magnitude2().max(f64::MIN_POSITIVE);
            }
        }
        let longest = (0..2)
            .filter(|&i| step[i] != 0.0)
            .map(|i| step[i].abs() / (0.1 * (ranges[i].1 - ranges[i].0)))
            .fold(1.0, f64::max);
        let next = (0..12).map(|k| 0.5f64.powi(k) / longest).find_map(|part| {
            let next = [0, 1].map(|i| kept(i, at[i] + step[i] * part));
            let off_there = surface.subs(next[0], next[1]).distance(point);
            (off_there < off).then_some((next, off_there))
        });
        let Some((next, off_there)) = next else {
            break;
        };
        let gained = off - off_there;
        (at, off) = (next, off_there);
        if gained <= 1e-3 * off && gained <= 1e-12 {
            break;
        }
    }
    (at, off)
}

/// The `a` and `b` that bring `a * x + b * y` nearest to `d`.
pub(crate) fn combination(x: Vector3, y: Vector3, d: Vector3) -> [f64; 2] {
    let (xx, xy, yy) = (x.magnitude2(), x.dot(y), y.magnitude2());
    let (dx, dy) = (d.dot(x), d.dot(y));
    let det = xx * yy - xy * xy;
    if det > 1e-14 * xx * yy {
        [(dx * yy - dy * xy) / det, (dy * xx - dx * xy) / det]
    } else if xx > yy {
        [dx / xx, 0.0]
    } else if yy > 0.0 {
        [0.0, dy / yy]
    } else {
        [0.0; 2]
    }
}

/// Whether a transform only moves, turns, mirrors and scales evenly, so that the nearest point
/// stays the nearest.
fn keeps_shape(transform: &Matrix4) -> bool {
    let [x, y, z] = [Vector3::unit_x(), Vector3::unit_y(), Vector3::unit_z()]
        .map(|axis| transform.transform_vector(axis));
    let size = x.magnitude2();
    [
        y.magnitude2() - size,
        z.magnitude2() - size,
        x.dot(y),
        y.dot(z),
        z.dot(x),
    ]
    .iter()
    .all(|off| off.abs() <= 1e-9 * size)
}

/// truck's mesh of a shell. Where a spline surface comes to a point, truck's own search gives
/// parameters far off the surface, and its mesher then divides all that lies between, so shells
/// with such a face are meshed by the searches here.
pub(crate) fn mesh_by_truck<C>(shell: &Shell<Point3, C, Surface>, tol: f64) -> MeshedShell
where
    C: PolylineableCurve,
{
    if shell
        .face_iter()
        .any(|f| Spline::of(&f.surface()).is_some_and(|spline| spline.comes_to_a_point()))
    {
        shell
            .mapped(|p| *p, C::clone, |s| Searched(s.clone()))
            .triangulation(tol)
    } else {
        shell.triangulation(tol)
    }
}

/// A surface that truck's mesher searches by [`search_parameter`] and
/// [`search_nearest_parameter`] here.
#[derive(Clone)]
pub(crate) struct Searched(pub(crate) Surface);

impl ParametricSurface for Searched {
    type Point = Point3;
    type Vector = Vector3;

    fn subs(&self, u: f64, v: f64) -> Point3 {
        self.0.subs(u, v)
    }

    fn uder(&self, u: f64, v: f64) -> Vector3 {
        self.0.uder(u, v)
    }

    fn vder(&self, u: f64, v: f64) -> Vector3 {
        self.0.vder(u, v)
    }

    fn uuder(&self, u: f64, v: f64) -> Vector3 {
        self.0.uuder(u, v)
    }

    fn uvder(&self, u: f64, v: f64) -> Vector3 {
        self.0.uvder(u, v)
    }

    fn vvder(&self, u: f64, v: f64) -> Vector3 {
        self.0.vvder(u, v)
    }

    fn parameter_range(&self) -> (ParameterRange, ParameterRange) {
        self.0.parameter_range()
    }

    fn u_period(&self) -> Option<f64> {
        self.0.u_period()
    }

    fn v_period(&self) -> Option<f64> {
        self.0.v_period()
    }
}

impl ParametricSurface3D for Searched {
    fn normal(&self, u: f64, v: f64) -> Vector3 {
        self.0.normal(u, v)
    }
}

impl ParameterDivision2D for Searched {
    fn parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> (Vec<f64>, Vec<f64>) {
        self.0.parameter_division(range, tol)
    }
}

/// A hint as a pair; a range of parameters is no closer a start than none.
fn as_pair(hint: SPHint2D) -> Option<(f64, f64)> {
    match hint {
        SPHint2D::Parameter(u, v) => Some((u, v)),
        SPHint2D::Range(..) | SPHint2D::None => None,
    }
}

impl SearchParameter<D2> for Searched {
    type Point = Point3;

    fn search_parameter<H: Into<SPHint2D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        search_parameter(&self.0, point, as_pair(hint.into()), trials)
    }
}

impl SearchNearestParameter<D2> for Searched {
    type Point = Point3;

    fn search_nearest_parameter<H: Into<SPHint2D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        search_nearest_parameter(&self.0, point, as_pair(hint.into()), trials)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep::Brep;
    use crate::geometry::Polyline;
    use glam::DVec3;
    use truck_modeling::Invertible;

    /// Faces touching the axis: discs, cones and balls, about a leaning axis too, stretched, and
    /// with (u, v) the other way round.
    fn faces_with_a_tip(size: f64) -> Vec<Surface> {
        let turn = |profile: &[(f64, f64)], axis: DVec3| {
            let across = axis.any_orthonormal_vector();
            let points = profile
                .iter()
                .map(|&(r, z)| (across * r + axis * z) * size)
                .collect();
            Brep::revolve_curve(
                &Polyline::new(points, true).unwrap(),
                DVec3::ZERO,
                axis,
                360.0,
            )
            .unwrap()
        };
        let leaning = DVec3::new(1.0, 2.0, 3.0).normalize();
        let cylinder = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        let cone = [(0.0, 0.0), (1.0, 0.5), (0.0, 1.5)];
        let solids = [
            turn(&cylinder, DVec3::Z),
            turn(&cone, DVec3::Z),
            turn(&cone, leaning),
            turn(&cone, DVec3::Z)
                .scale_about(DVec3::ZERO, DVec3::new(1.0, 1.0, 2.0))
                .unwrap(),
            Brep::sphere(DVec3::new(0.3, 0.2, 0.1) * size, size).unwrap(),
        ];
        let mut surfaces: Vec<Surface> = solids
            .iter()
            .flat_map(|solid| solid.solid().face_iter().map(|face| face.surface()))
            .filter(|surface| match surface {
                Surface::RevolutedCurve(turned) => {
                    turned.entity().is_front_fixed() || turned.entity().is_back_fixed()
                }
                _ => false,
            })
            .collect();
        assert!(surfaces.len() >= 12);
        let flipped: Vec<Surface> = surfaces
            .iter()
            .cloned()
            .map(|mut s| {
                s.invert();
                s
            })
            .collect();
        surfaces.extend(flipped);
        surfaces
    }

    /// Points of the surface at `at` steps of 1/50 along the profile from each end on the axis.
    fn points_near_the_axis(surface: &Surface, at: f64) -> Vec<Point3> {
        let Surface::RevolutedCurve(turned) = surface else {
            unreachable!()
        };
        let (t0, t1) = turned.entity().entity_curve().range_tuple();
        let ends = [
            (turned.entity().is_front_fixed(), t0 + (t1 - t0) * at / 50.0),
            (turned.entity().is_back_fixed(), t1 - (t1 - t0) * at / 50.0),
        ];
        let point = |t: f64, angle: f64| {
            if turned.orientation() {
                surface.subs(t, angle)
            } else {
                surface.subs(angle, t)
            }
        };
        ends.iter()
            .filter(|end| end.0)
            .flat_map(|&(_, t)| (0..12).map(move |k| (t, 0.1 + k as f64 * 0.5)))
            .map(|(t, angle)| point(t, angle))
            .collect()
    }

    #[test]
    fn points_near_the_axis_are_found() {
        for size in [1.0, 5.0, 400.0] {
            for surface in faces_with_a_tip(size) {
                for at in [0.002, 0.02, 0.2, 0.45, 0.6, 0.95, 1.05, 5.0] {
                    for point in points_near_the_axis(&surface, at) {
                        // From nowhere, from the axis, and from far off along and around.
                        for hint in [None, Some((0.0, 0.0)), Some((0.5, 0.5)), Some((0.9, 0.2))] {
                            let (u, v) =
                                search_nearest_parameter(&surface, point, hint, 30).unwrap();
                            let off = surface.subs(u, v).distance(point);
                            assert!(
                                off <= 1e-6 * size.max(1.0),
                                "size {size}, {at} steps: {off}"
                            );
                            assert!(search_parameter(&surface, point, hint, 30).is_some());
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_axis_itself_keeps_the_angle_of_the_hint() {
        for surface in faces_with_a_tip(1.0) {
            let Surface::RevolutedCurve(turned) = &surface else {
                unreachable!()
            };
            let hint = Some((0.7, 0.7));
            for point in points_near_the_axis(&surface, 0.0) {
                let (u, v) = search_parameter(&surface, point, hint, 30).unwrap();
                let angle = if turned.orientation() { v } else { u };
                assert_eq!(angle, 0.7);
                assert!(surface.subs(u, v).distance(point) <= 1e-9);
            }
        }
    }

    #[test]
    fn a_search_from_the_axis_does_not_go_on_past_it() {
        // Rounding leaves the end of a profile, and the place found for it, to either side.
        let hairs = [0.0, 2e-16, -2e-16, 1e-15, -1e-15, 1e-13, -1e-13];
        for off_axis in hairs {
            let rim = Point3::new(2.0, 0.0, 1.0);
            let middle = Point3::new(off_axis, 0.0, 1.0);
            for (from, to, tip) in [(rim, middle, 1.0), (middle, rim, 0.0)] {
                let line = Curve::Line(truck_modeling::Line(from, to));
                let origin = Point3::new(0.0, 0.0, 0.0);
                let disc = RevolutedCurve::by_revolution(line, origin, Vector3::unit_z());
                let disc = Surface::RevolutedCurve(truck_modeling::Processor::new(disc));
                let point = disc.subs(1.0 - tip, 2.0);
                for hair in hairs {
                    let hint = Some((tip + hair, 0.0));
                    let (along, angle) = search_parameter(&disc, point, hint, 100).unwrap();
                    assert!(
                        (along - (1.0 - tip)).abs() < 1e-6 && (angle - 2.0).abs() < 1e-6,
                        "end {off_axis:e} off the axis, hint {hair:e} off: {along}, {angle}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_nearest_point_is_found_from_off_the_surface() {
        for surface in faces_with_a_tip(5.0) {
            let Surface::RevolutedCurve(turned) = &surface else {
                unreachable!()
            };
            let stretched = !keeps_shape(turned.transform());
            for at in [0.2, 0.6, 5.0, 20.0] {
                for on in points_near_the_axis(&surface, at) {
                    let (u, v) = search_nearest_parameter(&surface, on, None, 30).unwrap();
                    let lift = 0.003;
                    let point = on + surface.normal(u, v) * lift;
                    for hint in [None, Some((0.4, 0.4))] {
                        let (u, v) = search_nearest_parameter(&surface, point, hint, 30).unwrap();
                        let off = surface.subs(u, v).distance(point);
                        // Near the tip of a stretched cone there is no better start to go on from.
                        let slack = if stretched { 0.05 * lift } else { 1e-6 };
                        assert!((off - lift).abs() <= slack, "{at} steps: {off}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_angle_goes_on_past_a_full_turn() {
        let line = Curve::Line(truck_modeling::Line(
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 1.0),
        ));
        let cone =
            RevolutedCurve::by_revolution(line, Point3::new(0.0, 0.0, 0.0), Vector3::unit_z());
        let cone = Surface::RevolutedCurve(truck_modeling::Processor::new(cone));
        let point = cone.subs(0.5, 0.1);
        let (_, angle) =
            search_nearest_parameter(&cone, point, Some((0.5, TAU - 0.1)), 30).unwrap();
        assert!((angle - (TAU + 0.1)).abs() < 1e-9, "{angle}");
    }

    /// A bent sheet, one side of which is drawn together into one point.
    fn sheet_with_a_tip() -> Surface {
        let rows = [(0.0, 0.0), (6.0, 1.0), (9.0, 5.0), (7.0, 9.0)].map(|(r, z)| {
            [0.0f64, 0.7, 1.4, 2.1]
                .map(|a| Point3::new(r * a.cos() + 0.3 * z, r * a.sin(), z + 0.2 * r * a))
                .to_vec()
        });
        let knots = || KnotVec::bezier_knot(3);
        let sheet = truck_modeling::BSplineSurface::new((knots(), knots()), rows.to_vec());
        Surface::BSplineSurface(sheet)
    }

    /// Near the tip truck's own search goes far off the surface, or finds nothing.
    #[test]
    fn points_near_the_tip_of_a_spline_surface_are_found_on_it() {
        let sheet = sheet_with_a_tip();
        assert!(Spline::of(&sheet).unwrap().comes_to_a_point());
        for u in [1e-7, 1e-4, 0.01, 0.3, 1.0] {
            for v in [0.0, 0.2, 0.55, 1.0] {
                let point = sheet.subs(u, v);
                for hint in [None, Some((0.0, 0.9)), Some((0.5, 0.5)), Some((1.0, 0.0))] {
                    let (a, b) = search_parameter(&sheet, point, hint, 20).unwrap();
                    assert!(sheet.subs(a, b).near(&point), "({u}, {v}) from {hint:?}");
                    assert!(a >= 0.0 && (-0.05..=1.05).contains(&b), "({a}, {b})");
                }
            }
        }
        let tip = sheet.subs(0.0, 0.0);
        assert_eq!(
            search_parameter(&sheet, tip, Some((0.4, 0.8)), 20),
            Some((0.0, 0.8))
        );
    }

    /// Booleans close in on the rim from outside too, but a face ends there.
    #[test]
    fn points_past_the_rim_are_found_past_it_or_at_it() {
        let sheet = sheet_with_a_tip();
        let point = sheet.subs(1.01, 0.4);
        let (u, v) = search_nearest_parameter(&sheet, point, Some((0.9, 0.5)), 20).unwrap();
        assert!(
            (u - 1.01).abs() < 1e-6 && (v - 0.4).abs() < 1e-6,
            "({u}, {v})"
        );
        let (u, v) = nearest_within_rim(&sheet, point, Some((0.9, 0.5))).unwrap();
        assert!(u == 1.0 && (v - 0.4).abs() < 0.05, "({u}, {v})");
        let off = |v: f64| sheet.subs(1.0, v).distance(point);
        assert!(off(v) <= off(v - 1e-3) && off(v) <= off(v + 1e-3));
    }
}
