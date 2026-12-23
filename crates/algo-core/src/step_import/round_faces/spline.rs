//! Cutting faces of closed spline surfaces, such as the side of a lofted vase, into patches.
//!
//! A spline surface that closes on itself has no axis to measure angles about, so its own
//! parameters are taken for the turn and the rise, whichever closes for the turn. A face is always
//! cut where the surface meets itself, however the file gives it: with a seam there, or without.
//! What is left is cut again where it goes far round. Each piece then gets the part of the
//! surface between its cuts, which no longer closes, so that a point on it has one place only.

use std::cell::Cell;

use truck_modeling::Homogeneous;

use super::*;
use crate::surface_search::{combination, places_along, settle, settle_from_nearest};

/// Widest turn of a face that goes only part of the way round before it is cut. Such faces mesh
/// well as they are, and a half of a solid cut down its middle stays in one piece.
const MAX_PART_TURN: f64 = 200.0 * std::f64::consts::PI / 180.0;
/// How near to a knot a cut is moved onto it, as an angle.
const NEAR_KNOT: f64 = 1e-2;
/// Angles nearer than this to the line where a surface meets itself are on it.
const ON_CLOSURE: f64 = 1e-6;

/// The pieces of face `f`, or `None` to leave it alone: where its surface isn't a closed spline.
pub(super) fn split_face(
    ks: &mut KernelShell,
    f: usize,
    passes: &BTreeMap<usize, Vec<bool>>,
    seams: &[usize],
    tol: f64,
) -> Outcome<Option<Vec<Piece>>> {
    let edgeless = passes.is_empty();
    // Edges that a face meets itself along tell that its surface closes, if only roughly.
    let gap = if seams.is_empty() { 10.0 } else { 100.0 } * tol;
    let Some(chart) = SplineChart::new(&ks.faces[f].surface, tol, gap) else {
        return match (seams, edgeless) {
            ([], false) => Ok(None),
            ([], true) => Err("a face has no edges, on a surface that isn't closed".into()),
            _ => Err("a face meets itself on a surface that isn't closed".into()),
        };
    };
    check_seams(passes)?;
    let boundary = without_seams(&ks.faces[f], passes);
    let (turns, rises) = {
        let outline = Outline::new(ks, &chart, &boundary);
        let seams = middles(ks, seams);
        let turns = outline.closing_cuts(&Line::Meridian, &seams)?;
        let rises = match chart.ends {
            None => outline.closing_cuts(&Line::Parallel, &seams)?,
            Some(_) => Cuts::default(),
        };
        (turns, rises)
    };
    let pieces = if turns.lines.is_empty() && rises.lines.is_empty() && seams.is_empty() {
        let loops = ks.faces[f].boundaries.clone();
        group_loops(ks, &chart, loops)?
    } else {
        let lines = [turns.lines, rises.lines].concat();
        cut_along(ks, f, &chart, boundary, lines)?
    };
    pieces
        .into_iter()
        .map(|(outline, loops)| {
            let turn = between(&turns.bounds, outline.iter().map(|p| p.0))?;
            let rise = match chart.ends {
                None => Some(between(&rises.bounds, outline.iter().map(|p| p.1))?),
                Some(_) => None,
            };
            Ok((chart.patch(turn, rise), loops))
        })
        .collect::<Outcome<_>>()
        .map(Some)
}

/// The two neighbours in `bounds` that all of `angles` lie between, one angle after the other
/// without a jump.
fn between(bounds: &[f64], angles: impl Iterator<Item = f64>) -> Outcome<(f64, f64)> {
    let (lo, hi) = angles.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), a| {
        (lo.min(a), hi.max(a))
    });
    let middle = (0.5 * (lo + hi)).rem_euclid(TAU);
    bounds
        .windows(2)
        .map(|w| (w[0], w[1]))
        .find(|&(a, b)| (a..=b).contains(&middle) && hi - lo <= b - a + 0.02)
        .ok_or_else(|| "a piece of a face reaches past the cuts around it".into())
}

/// The cuts one way across a face, and the angles that its pieces lie between, in order.
#[derive(Default)]
struct Cuts {
    lines: Vec<Path>,
    bounds: Vec<f64>,
}

impl Outline<'_> {
    /// The lines of one kind that cut the face where its surface meets itself, and into pieces no
    /// wider than [`MAX_FACE_TURN`], or [`MAX_PART_TURN`] when it goes only part of the way round.
    fn closing_cuts(&self, kind: &dyn Fn(f64) -> Line, seams: &[Point3]) -> Outcome<Cuts> {
        let mut angles = self.angles(kind);
        let (gap, gap_start) = widest_gap(&mut angles).unwrap_or((TAU, 0.0));
        let whole = self.goes_on_through(kind, gap, gap_start, seams)?;
        let closure = self.follow(kind(0.0)).ok_or(
            "an edge runs too close to the line where a closed spline surface meets itself",
        )?;
        let mut lines = Vec::new();
        let mut bounds = vec![0.0, TAU];
        if closure.is_in_the_face() {
            lines.push(closure);
        }
        let start = (gap_start + gap).rem_euclid(TAU);
        let end = start + TAU - gap;
        let spans = if whole {
            vec![(0.0, TAU)]
        } else {
            bounds.push((gap_start + 0.5 * gap).rem_euclid(TAU));
            // The parts either side of the line where the surface meets itself.
            vec![(start, end.min(TAU)), (0.0, end - TAU)]
        };
        // Across a point the surface comes to, half a turn one way looks like half the other way.
        let to_a_point = self
            .chart
            .ends()
            .is_some_and(|ends| ends.on_axis != [false; 2]);
        let limit = if whole || to_a_point {
            MAX_FACE_TURN
        } else {
            MAX_PART_TURN
        };
        for (from, to) in spans {
            for (at, line) in self.divided(kind, from, to - from, limit)? {
                bounds.push(at.rem_euclid(TAU));
                lines.push(line);
            }
        }
        bounds.sort_by(f64::total_cmp);
        Ok(Cuts { lines, bounds })
    }
}

/// The knots stretched over 0..1, ending at just those: truck's own stretching can leave the ends
/// a rounding error off, and cutting at the end then leaves nothing.
fn over_one(knots: &KnotVec) -> KnotVec {
    let (first, last) = (knots[0], knots[knots.len() - 1]);
    let onto = |&knot: &f64| {
        let t = (knot - first) / (last - first);
        if t < 1e-12 {
            0.0
        } else if t > 1.0 - 1e-12 {
            1.0
        } else {
            t
        }
    };
    KnotVec::from(knots.iter().map(onto).collect::<Vec<_>>())
}

/// A closed spline surface, its parameters turned into angles where it closes.
struct SplineChart {
    /// Over 0..1 both ways, closed along the first.
    surface: NurbsSurface<Vector4>,
    /// Whether the file's surface has its parameters the other way round.
    swapped: bool,
    /// Whether the file's surface has weights.
    rational: bool,
    /// None when it closes along the second parameter too.
    ends: Option<Ends>,
    /// Points on the surface to start a search from, with their parameters.
    grid: Vec<([f64; 2], Point3)>,
    /// The place found last. Most points asked for are next to the one before.
    last: Cell<[f64; 2]>,
    tol: f64,
}

impl SplineChart {
    /// `None` unless the ends of a spline surface meet, to within `gap`.
    fn new(surface: &Surface, tol: f64, gap: f64) -> Option<Self> {
        let (mut surface, rational) = match surface {
            Surface::BSplineSurface(b) => {
                (NurbsSurface::new(BSplineSurface::lift_up(b.clone())), false)
            }
            Surface::NurbsSurface(n) => (n.clone(), true),
            _ => return None,
        };
        if [surface.uknot_vec(), surface.vknot_vec()]
            .iter()
            .any(|knots| knots.range_length() <= 1e-6)
        {
            return None;
        }
        let knots = (over_one(surface.uknot_vec()), over_one(surface.vknot_vec()));
        let points = surface.control_points().clone();
        surface = NurbsSurface::new(BSplineSurface::new(knots, points));
        let places = [surface.uknot_vec(), surface.vknot_vec()].map(places_along);
        let meets = |along: usize| {
            places[1 - along].iter().all(|&at| {
                let [a, b] = [0.0, 1.0].map(|end| match along {
                    0 => surface.subs(end, at),
                    _ => surface.subs(at, end),
                });
                a.distance(b) <= gap
            })
        };
        let (u_closes, v_closes) = (meets(0), meets(1));
        let at_a_point = |along: usize, end: f64| {
            let on_line = |at: f64| match along {
                0 => surface.subs(end, at),
                _ => surface.subs(at, end),
            };
            let first = on_line(0.0);
            places[1 - along]
                .iter()
                .all(|&at| on_line(at).distance(first) <= tol)
        };
        // The ends of a surface that comes to a point at both meet nowhere but there.
        let shrinks = |along: usize| at_a_point(along, 0.0) && at_a_point(along, 1.0);
        let swapped = match (u_closes && !shrinks(0), v_closes && !shrinks(1)) {
            (true, _) => false,
            (false, true) => true,
            (false, false) => return None,
        };
        let ring = u_closes && v_closes && !shrinks(0) && !shrinks(1);
        let across = usize::from(!swapped);
        let on_axis = [0.0, 1.0].map(|end| at_a_point(across, end));
        let [turns, rises] = if swapped {
            surface.swap_axes();
            let [u, v] = places;
            [v, u]
        } else {
            places
        };
        let ends = (!ring).then(|| Ends {
            places: [0.0, 1.0],
            points: [0.0, 1.0].map(|end| surface.subs(0.0, end)),
            on_axis,
        });
        let grid: Vec<([f64; 2], Point3)> = turns
            .iter()
            .flat_map(|&u| rises.iter().map(move |&v| [u, v]))
            // Every turn is the same at a point the surface comes to, which leads nowhere.
            .filter(|&[_, v]| ring || !(on_axis[0] && v == 0.0 || on_axis[1] && v == 1.0))
            .map(|at| (at, surface.subs(at[0], at[1])))
            .collect();
        Some(Self {
            surface,
            swapped,
            rational,
            ends,
            last: Cell::new(grid.first()?.0),
            grid,
            tol,
        })
    }

    /// The parameters of the point of the surface nearest `p`, and how far off that is.
    fn place(&self, p: Point3) -> ([f64; 2], f64) {
        let (ranges, closed) = ([(0.0, 1.0); 2], [true, self.ends.is_none()]);
        let near = settle(&self.surface, p, self.last.get(), ranges, closed);
        let found = if near.1 <= self.tol {
            near
        } else {
            settle_from_nearest(&self.surface, p, &self.grid, ranges, closed, self.tol)
        };
        // No step leads away from a point that the surface comes to.
        let at_a_point = self.ends.as_ref().is_some_and(|ends| {
            (0..2).any(|end| ends.on_axis[end] && found.0[1] == ends.places[end])
        });
        if !at_a_point {
            self.last.set(found.0);
        }
        found
    }

    /// An angle as a parameter: on a knot where it is very near one, which truck would otherwise
    /// put a second knot beside.
    fn parameter(knots: &KnotVec, angle: f64) -> f64 {
        let t = (angle / TAU).clamp(0.0, 1.0);
        let near = knots.iter().find(|&&knot| (knot - t).abs() < 1e-5);
        near.copied().unwrap_or(t)
    }

    /// The part of the surface between two turns and, if it closes both ways, two rises, with its
    /// parameters the way round the file has them.
    fn patch(&self, turn: (f64, f64), rise: Option<(f64, f64)>) -> Surface {
        let mut patch = self.surface.clone();
        let mut keep = |(from, to): (f64, f64)| {
            let [from, to] = [from, to].map(|a| Self::parameter(patch.uknot_vec(), a));
            if to < 1.0 {
                let _ = patch.ucut(to);
            }
            if from > 0.0 {
                patch = patch.ucut(from);
            }
            patch.swap_axes();
        };
        keep(turn);
        if let Some(rise) = rise {
            keep(rise);
        }
        // Each cut leaves the parameters the other way round.
        if rise.is_some() == self.swapped {
            patch.swap_axes();
        }
        patch.knot_normalize();
        if self.rational {
            return Surface::NurbsSurface(patch);
        }
        let points = patch.control_points().iter();
        let points = points
            .map(|row| row.iter().map(|p| p.to_point()).collect())
            .collect();
        let knots = (patch.uknot_vec().clone(), patch.vknot_vec().clone());
        Surface::BSplineSurface(BSplineSurface::new(knots, points))
    }
}

impl Chart for SplineChart {
    fn turn(&self, p: Point3) -> Option<f64> {
        let at_a_point = self.ends.as_ref().is_some_and(|ends| {
            (0..2).any(|end| ends.on_axis[end] && ends.points[end].distance(p) < self.tol)
        });
        (!at_a_point).then(|| self.place(p).0[0] * TAU)
    }

    fn rise(&self, p: Point3) -> (f64, f64) {
        let ([_, v], off) = self.place(p);
        (if self.ends.is_none() { v * TAU } else { v }, off)
    }

    fn point(&self, turn: f64, rise: f64) -> Point3 {
        let v = if self.ends.is_none() {
            rise / TAU
        } else {
            rise
        };
        self.surface.subs(turn / TAU, v)
    }

    fn ends(&self) -> Option<&Ends> {
        self.ends.as_ref()
    }

    fn arms(&self, p: Point3) -> (f64, f64) {
        let ([u, v], _) = self.place(p);
        let (du, dv) = (self.surface.uder(u, v), self.surface.vder(u, v));
        let radian = if self.ends.is_none() { TAU } else { 1.0 };
        (du.magnitude() / TAU, dv.magnitude() / radian)
    }

    fn unrolled(&self, p: Point3, d: Vector3) -> (f64, f64) {
        let ([u, v], _) = self.place(p);
        let (du, dv) = (self.surface.uder(u, v), self.surface.vder(u, v));
        // The parameters needn't be square to each other on the surface, but which of two
        // directions comes first is the same as if they were.
        let [across, along] = combination(du, dv, d);
        (
            self.side() * across * du.magnitude(),
            along * dv.magnitude(),
        )
    }

    fn step(&self, v: Point3, to: Point3) -> (f64, f64) {
        let across = match (self.turn(v), self.turn(to)) {
            (Some(from), Some(to)) => angle_diff(to, from),
            _ => 0.0,
        };
        let (from, to) = (self.rise(v).0, self.rise(to).0);
        let along = if self.ends.is_none() {
            angle_diff(to, from)
        } else {
            to - from
        };
        let arms = self.arms(v);
        (self.side() * across * arms.0, along * arms.1)
    }

    fn curve(&self, line: Line, from: f64, to: f64) -> Curve {
        let mut surface = self.surface.clone();
        let (at, closes) = match line {
            Line::Meridian(turn) => (turn, self.ends.is_none()),
            Line::Parallel(rise) => {
                surface.swap_axes();
                (rise, true)
            }
        };
        let at = Self::parameter(surface.uknot_vec(), at);
        if at > 0.0 && at < 1.0 {
            surface = surface.ucut(at);
        }
        let curve = surface.column_curve(0);
        let (from, to) = if closes {
            // The face is cut where the surface meets itself, so no part of a line goes past there.
            let from = if from > TAU - ON_CLOSURE { 0.0 } else { from };
            let to = if to < ON_CLOSURE { TAU } else { to };
            (from / TAU, to / TAU)
        } else {
            (from, to)
        };
        let mut part = sub_curve(curve, from, to);
        part.knot_normalize();
        if self.rational {
            return Curve::NurbsCurve(part);
        }
        let points = part.control_points().iter().map(|p| p.to_point()).collect();
        Curve::BSplineCurve(BSplineCurve::new(part.knot_vec().clone(), points))
    }

    fn side(&self) -> f64 {
        if self.swapped { -1.0 } else { 1.0 }
    }

    fn tol(&self) -> f64 {
        self.tol
    }

    fn is_closure(&self, line: Line) -> bool {
        match line {
            Line::Meridian(at) | Line::Parallel(at) => at == 0.0,
        }
    }

    /// Onto a knot, if one is near: a surface may have a crease there.
    fn tidied(&self, line: Line) -> Line {
        let onto = |knots: &KnotVec, at: f64| {
            let knots = knots.iter().map(|knot| knot * TAU);
            let near = knots.filter(|knot| (knot - at).abs() < NEAR_KNOT);
            near.min_by(|a, b| (a - at).abs().total_cmp(&(b - at).abs()))
                .unwrap_or(at)
        };
        match line {
            Line::Meridian(at) => Line::Meridian(onto(self.surface.uknot_vec(), at)),
            Line::Parallel(at) => Line::Parallel(onto(self.surface.vknot_vec(), at)),
        }
    }
}
