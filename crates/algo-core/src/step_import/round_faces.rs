//! Cutting faces that go round an axis into narrower ones.
//!
//! CAD files write a full turn of a cylinder, cone, sphere, torus or surface of revolution as one
//! face. Most close it along a seam, an edge the face's loop passes twice; others give the loops
//! on either side and no seam at all. truck's faces need simple loops, its own revolutions are
//! made of three faces of 120°, and its mesher loses its way on a face that goes most of the way
//! round. So seams are taken out here, and a face that goes far round is cut along lines on its
//! surface: copies of the profile at chosen angles (meridians) and, where a torus also goes round
//! its tube, circles about the axis (parallels). A line is followed across the whole face and
//! cuts wherever it is inside, however often the face's boundary crosses it.
//!
//! Directions are taken on the surface unrolled: the angle about the axis across, the way along
//! the profile up, mirrored if need be so that the face lies to the left of its boundary.
//!
//! Faces of closed spline surfaces are cut the same way. They have no axis, so their own
//! parameters take the place of the angle and the profile (`spline.rs`): both are a [`Chart`].

use std::f64::consts::TAU;

use super::*;

mod spline;

/// Widest turn a face may make before it is cut.
const MAX_FACE_TURN: f64 = 150.0 * std::f64::consts::PI / 180.0;
const STUCK: &str = "a face that goes all the way round could not be cut into narrower ones";
/// Pieces each edge is followed in, at least.
const STEPS: usize = 96;
/// Most that the turn changes from one place on an edge to the next. Between angles no farther
/// apart than this, an edge may still run.
const EDGE_TURN: f64 = 0.3;

type Loop = Vec<CompressedEdgeIndex>;
/// A loop's points on the surface unrolled, as (turn, rise).
type Unrolled = Vec<(f64, f64)>;
type Outcome<T> = std::result::Result<T, String>;
/// A piece of a face: its surface and its loops, the outer one first.
type Piece = (Surface, Vec<Loop>);

/// The shell with every face simple and no wider than [`MAX_FACE_TURN`].
pub(super) fn split_round_faces(mut ks: KernelShell) -> Outcome<KernelShell> {
    let tol = (size_of(&ks.vertices) * 1e-6).max(1e-6);
    for f in 0..ks.faces.len() {
        let Some(pieces) = split_face(&mut ks, f, tol)? else {
            continue;
        };
        let orientation = ks.faces[f].orientation;
        let mut pieces = pieces
            .into_iter()
            .map(|(surface, boundaries)| CompressedFace {
                surface,
                boundaries,
                orientation,
            });
        let first = pieces.next().ok_or("a face was cut into nothing")?;
        let rest: Vec<_> = pieces.collect();
        ks.faces[f] = first;
        ks.faces.extend(rest);
    }
    Ok(ks)
}

/// The surface and the loops of each piece of face `f`, the outer loop first, or `None` to leave
/// the face alone.
fn split_face(ks: &mut KernelShell, f: usize, tol: f64) -> Outcome<Option<Vec<Piece>>> {
    let mut passes: BTreeMap<usize, Vec<bool>> = BTreeMap::new();
    for e in ks.faces[f].boundaries.iter().flatten() {
        passes.entry(e.index).or_default().push(e.orientation);
    }
    let seams: Vec<usize> = passes
        .iter()
        .filter(|(_, ways)| ways.len() > 1)
        .map(|(&e, _)| e)
        .collect();
    if let Surface::RevolutedCurve(turned) = &ks.faces[f].surface
        && has_closed_profile(turned, tol)
        && let Some(whole) = crate::step_revolution::whole_turn(turned)
    {
        ks.faces[f].surface = Surface::NurbsSurface(whole);
    }
    let surface = ks.faces[f].surface.clone();
    let proc = match &surface {
        Surface::RevolutedCurve(proc) => proc,
        _ => return spline::split_face(ks, f, &passes, &seams, tol),
    };
    check_seams(&passes)?;
    let round = Round::new(&surface, proc, tol)?;
    let boundary = without_seams(&ks.faces[f], &passes);
    let lines = {
        let outline = Outline::new(ks, &round, &boundary);
        let seam_middles = middles(ks, &seams);
        let across = outline.cuts(&Line::Meridian, &seam_middles)?;
        let along = match round.ends() {
            None => outline.cuts(&Line::Parallel, &seam_middles)?,
            Some(_) => Vec::new(),
        };
        [across, along].concat()
    };
    if lines.is_empty() && seams.is_empty() {
        return Ok(None);
    }
    let pieces = cut_along(ks, f, &round, boundary, lines)?;
    let on_surface = |(_, loops)| (surface.clone(), loops);
    Ok(Some(pieces.into_iter().map(on_surface).collect()))
}

/// Whether a surface of revolution has a closed profile that is no circle, such as an ellipse, so
/// that no angle tells the places along it apart. Its splines do that.
fn has_closed_profile(turned: &Processor<RevolutedCurve<Curve>, Matrix4>, tol: f64) -> bool {
    let profile = turned.entity().entity_curve();
    profile.front().distance(profile.back()) < tol && whole_circle(profile, tol).is_none()
}

/// Fails unless every edge that a face passes more than once is passed once each way.
fn check_seams(passes: &BTreeMap<usize, Vec<bool>>) -> Outcome<()> {
    let sound = |ways: &Vec<bool>| matches!(ways[..], [_]) || matches!(ways[..], [a, b] if a != b);
    match passes.values().all(sound) {
        true => Ok(()),
        false => Err("a seam is not passed once each way".into()),
    }
}

/// The edges that a face passes once.
fn without_seams(face: &CompressedFace<Surface>, passes: &BTreeMap<usize, Vec<bool>>) -> Loop {
    let edges = face.boundaries.iter().flatten();
    edges
        .filter(|e| passes[&e.index].len() == 1)
        .copied()
        .collect()
}

/// The middle of each of some edges.
fn middles(ks: &KernelShell, edges: &[usize]) -> Vec<Point3> {
    edges
        .iter()
        .map(|&e| {
            let (a, b) = ks.edges[e].curve.range_tuple();
            ks.edges[e].curve.subs(0.5 * (a + b))
        })
        .collect()
}

/// Cut face `f`, bounded by `boundary`, along `lines`: the loops of each piece, the outer one
/// first, and where that lies on the surface unrolled.
fn cut_along(
    ks: &mut KernelShell,
    f: usize,
    chart: &dyn Chart,
    boundary: Loop,
    lines: Vec<Path>,
) -> Outcome<Vec<(Unrolled, Vec<Loop>)>> {
    ks.faces[f].boundaries = vec![boundary];
    let cuts = add_cuts(ks, chart, lines)?;
    let mut sides = std::mem::take(&mut ks.faces[f].boundaries[0]);
    for index in cuts {
        for orientation in [true, false] {
            sides.push(CompressedEdgeIndex { index, orientation });
        }
    }
    let loops = trace_loops(ks, chart, &sides)?;
    group_loops(ks, chart, loops)
}

fn ends(ks: &KernelShell, e: CompressedEdgeIndex) -> (usize, usize) {
    let (a, b) = ks.edges[e.index].vertices;
    if e.orientation { (a, b) } else { (b, a) }
}

/// `a - b` wrapped into (-π, π].
fn angle_diff(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(TAU);
    if d > std::f64::consts::PI { d - TAU } else { d }
}

fn angle_in(v: Vector3, x: Vector3, y: Vector3) -> f64 {
    v.dot(y).atan2(v.dot(x)).rem_euclid(TAU)
}

/// A face's surface unrolled: places on it are an angle all the way round it (`turn`) and a place
/// across that (`rise`), which is an angle as well where the surface closes that way too.
trait Chart {
    /// The turn, in [0, 2π); none at an end of the rise where the surface comes to a point.
    fn turn(&self, p: Point3) -> Option<f64>;
    /// The rise, and how far the point is off the surface there.
    fn rise(&self, p: Point3) -> (f64, f64);
    /// The point at a turn and a rise.
    fn point(&self, turn: f64, rise: f64) -> Point3;
    /// The ends of the rise; none where it closes.
    fn ends(&self) -> Option<&Ends>;
    /// The length of a radian of each, at `p`.
    fn arms(&self, p: Point3) -> (f64, f64);
    /// A direction at `p` as seen with the surface unrolled.
    fn unrolled(&self, p: Point3, d: Vector3) -> (f64, f64);
    /// `to - v`, for a point `to` close to `v`, as seen with the surface unrolled.
    fn step(&self, v: Point3, to: Point3) -> (f64, f64);
    /// The curve along a line from one place to another, on through its start where it closes.
    fn curve(&self, line: Line, from: f64, to: f64) -> Curve;
    /// 1 when the surface's normal is (growing turn) x (growing rise), otherwise -1.
    fn side(&self) -> f64;
    /// Points closer than this are one, and closer to a point the surface comes to have no turn.
    fn tol(&self) -> f64;

    /// Whether the surface meets itself along a line, so that a face must be cut just there.
    fn is_closure(&self, _: Line) -> bool {
        false
    }

    /// The line, moved a little if there is a better place to cut nearby.
    fn tidied(&self, line: Line) -> Line {
        line
    }

    /// Which end of the rise a point that has no turn is at.
    fn end_near(&self, p: Point3) -> usize {
        self.ends().map_or(0, |ends| {
            usize::from(ends.points[0].distance(p) > ends.points[1].distance(p))
        })
    }

    /// The heading, unrolled, of the line at `turn` leaving a point that has no turn: there the
    /// turn itself tells directions apart. They run the other way round at the rise's start.
    fn heading_from_axis(&self, end: usize, turn: f64) -> f64 {
        if end == 0 {
            -self.side() * turn
        } else {
            self.side() * turn
        }
    }

    /// The heading from `v` to a point close to it.
    fn heading(&self, v: Point3, to: Point3) -> f64 {
        if self.turn(v).is_none() {
            return self.heading_from_axis(self.end_near(v), self.turn(to).unwrap_or(0.0));
        }
        let (across, along) = self.step(v, to);
        along.atan2(across)
    }
}

/// Where the rise of a surface starts and ends.
struct Ends {
    places: [f64; 2],
    points: [Point3; 2],
    /// Whether the surface comes to a point there: on the axis, if it has one.
    on_axis: [bool; 2],
}

/// A face's surface of revolution: places on it are an angle about the axis (`turn`) and a place
/// along the profile (`rise`: the curve's parameter, or the angle round a torus's tube).
struct Round {
    o: Point3,
    axis: Vector3,
    /// The half-plane the profile lies in, where the turn is 0.
    x: Vector3,
    y: Vector3,
    profile: Profile,
    /// 1 when the surface's normal is (growing turn) x (growing rise), otherwise -1.
    side: f64,
    /// Points closer than this are one, and closer to the axis have no turn.
    tol: f64,
}

enum Profile {
    Open {
        curve: Curve,
        ends: Ends,
    },
    /// A whole circle clear of the axis.
    Ring {
        center: Point3,
        radius: f64,
    },
}

impl Round {
    fn new(
        surface: &Surface,
        proc: &Processor<RevolutedCurve<Curve>, Matrix4>,
        tol: f64,
    ) -> Outcome<Self> {
        let rev = proc.entity();
        let tr = *proc.transform();
        let o = tr.transform_point(rev.origin());
        let axis = tr.transform_vector(rev.axis()).normalize();
        let curve = rev.entity_curve().transformed(tr);
        let radial = |p: Point3| (p - o) - axis * (p - o).dot(axis);
        let (t0, t1) = curve.range_tuple();
        let on_profile: Vec<(f64, Point3)> = (0..=16)
            .map(|k| t0 + (t1 - t0) * k as f64 / 16.0)
            .map(|t| (t, curve.subs(t)))
            .collect();
        let (mid, far) = on_profile
            .iter()
            .copied()
            .max_by(|a, b| {
                let away = |p: Point3| radial(p).magnitude();
                away(a.1).total_cmp(&away(b.1))
            })
            .expect("seventeen points");
        if radial(far).magnitude() < tol {
            return Err("a surface of revolution's profile lies on its axis".into());
        }
        let x = radial(far).normalize();
        let y = axis.cross(x);
        let points = [t0, t1].map(|t| curve.subs(t));
        let ends = Ends {
            places: [t0, t1],
            points,
            on_axis: points.map(|p| radial(p).magnitude() < tol),
        };
        let ring = whole_circle(&curve, tol)
            .filter(|&(center, radius)| radial(center).magnitude() > radius + tol);
        let along = match ring {
            // The rise grows from straight out (`x`) towards the axis's direction.
            Some((center, _)) => axis * (far - center).dot(x) - x * (far - center).dot(axis),
            None => curve.der(mid),
        };
        let (u, v) = surface
            .search_nearest_parameter(far, None, 100)
            .ok_or("a face's profile is not on its surface")?;
        let side = surface.normal(u, v).dot(y.cross(along)).signum();
        let profile = match ring {
            Some((center, radius)) => Profile::Ring { center, radius },
            None => Profile::Open { curve, ends },
        };
        Ok(Self {
            o,
            axis,
            x,
            y,
            profile,
            side,
            tol,
        })
    }

    fn radial(&self, p: Point3) -> Vector3 {
        let d = p - self.o;
        d - self.axis * d.dot(self.axis)
    }

    /// `p` turned about the axis into the profile's half-plane.
    fn on_profile(&self, p: Point3) -> Point3 {
        let height = self.axis * (p - self.o).dot(self.axis);
        self.o + height + self.x * self.radial(p).magnitude()
    }

    /// The directions at `p` in which the turn and the rise grow.
    fn grid(&self, p: Point3) -> (Vector3, Vector3) {
        let out = self.radial(p).normalize();
        let along = match &self.profile {
            Profile::Open { curve, .. } => curve.der(self.rise(p).0),
            Profile::Ring { center, .. } => {
                let d = self.on_profile(p) - *center;
                self.axis * d.dot(self.x) - self.x * d.dot(self.axis)
            }
        };
        let along = out * along.dot(self.x) + self.axis * along.dot(self.axis);
        (self.axis.cross(out), along.normalize())
    }

    /// The turn about the axis by an angle.
    fn turned(&self, turn: f64) -> Matrix4 {
        Matrix4::from_translation(self.o.to_vec())
            * Matrix4::from_axis_angle(self.axis, truck_modeling::Rad(turn))
            * Matrix4::from_translation(-self.o.to_vec())
    }
}

impl Chart for Round {
    fn turn(&self, p: Point3) -> Option<f64> {
        let r = self.radial(p);
        (r.magnitude() >= self.tol).then(|| angle_in(r, self.x, self.y))
    }

    fn rise(&self, p: Point3) -> (f64, f64) {
        let p = self.on_profile(p);
        match &self.profile {
            Profile::Open { curve, .. } => nearest_in_range(curve, p),
            Profile::Ring { center, radius } => {
                let d = p - *center;
                (
                    angle_in(d, self.x, self.axis),
                    (d.magnitude() - radius).abs(),
                )
            }
        }
    }

    fn point(&self, turn: f64, rise: f64) -> Point3 {
        let p = match &self.profile {
            Profile::Open { curve, .. } => curve.subs(rise),
            Profile::Ring { center, radius } => {
                center + (self.x * rise.cos() + self.axis * rise.sin()) * *radius
            }
        };
        self.turned(turn).transform_point(p)
    }

    fn ends(&self) -> Option<&Ends> {
        match &self.profile {
            Profile::Open { ends, .. } => Some(ends),
            Profile::Ring { .. } => None,
        }
    }

    fn arms(&self, p: Point3) -> (f64, f64) {
        let around = self.radial(p).magnitude();
        match self.profile {
            Profile::Ring { radius, .. } => (around, radius),
            Profile::Open { .. } => (around, around),
        }
    }

    fn unrolled(&self, p: Point3, d: Vector3) -> (f64, f64) {
        let (across, along) = self.grid(p);
        (self.side * d.dot(across), d.dot(along))
    }

    fn step(&self, v: Point3, to: Point3) -> (f64, f64) {
        self.unrolled(v, to - v)
    }

    fn curve(&self, line: Line, from: f64, to: f64) -> Curve {
        let to_or_round = if to > from { to } else { to + TAU };
        match (line, &self.profile) {
            (Line::Meridian(turn), Profile::Open { curve, .. }) => {
                sub_curve(curve.transformed(self.turned(turn)), from, to)
            }
            (Line::Meridian(turn), Profile::Ring { center, radius }) => {
                let (x, y) = (self.x * *radius, self.axis * *radius);
                let arc = circle_arc(*center, x, y, from, to_or_round);
                Curve::NurbsCurve(arc.transformed(self.turned(turn)))
            }
            (Line::Parallel(rise), _) => {
                let p = self.point(0.0, rise);
                let r = self.radial(p).magnitude();
                let (x, y) = (self.x * r, self.y * r);
                Curve::NurbsCurve(circle_arc(p - x, x, y, from, to_or_round))
            }
        }
    }

    fn side(&self) -> f64 {
        self.side
    }

    fn tol(&self) -> f64 {
        self.tol
    }
}

/// The center and the radius of a curve that is a whole circle.
fn whole_circle(curve: &Curve, tol: f64) -> Option<(Point3, f64)> {
    let (t0, t1) = curve.range_tuple();
    let at = |part: f64| curve.subs(t0 + (t1 - t0) * part);
    // Its ends meet, and its half-way point is straight across from them.
    let center = at(0.0).midpoint(at(0.5));
    let radius = at(0.0).distance(center);
    let round = (1..=16).all(|k| (at(f64::from(k) / 16.0).distance(center) - radius).abs() < tol);
    (radius > tol && at(0.0).distance(at(1.0)) < tol && round).then_some((center, radius))
}

/// The turn about its own center that starts a torus's profile, a circle, in the widest gap
/// between `points` on the torus. `None` for any other profile.
pub(super) fn start_ring_clear_of(
    profile: &Curve,
    o: Point3,
    axis: Vector3,
    points: &[Point3],
) -> Option<Matrix4> {
    let radial = |p: Point3| (p - o) - axis * (p - o).dot(axis);
    let (center, _) = whole_circle(profile, 1e-6)?;
    let out = radial(center);
    if out.magnitude() < 1e-6 {
        return None;
    }
    let x = out.normalize();
    let angle = |p: Point3| {
        let (away, up) = (
            radial(p).magnitude() - out.magnitude(),
            (p - center).dot(axis),
        );
        up.atan2(away).rem_euclid(TAU)
    };
    let mut angles: Vec<f64> = points.iter().map(|&p| angle(p)).collect();
    let (gap, start) = widest_gap(&mut angles)?;
    let by = start + 0.5 * gap - angle_in(profile.front() - center, x, axis);
    Some(
        Matrix4::from_translation(center.to_vec())
            * Matrix4::from_axis_angle(x.cross(axis), truck_modeling::Rad(by))
            * Matrix4::from_translation(-center.to_vec()),
    )
}

/// A line to cut along: a copy of the profile at a turn, or a circle about the axis at a rise.
#[derive(Clone, Copy)]
enum Line {
    Meridian(f64),
    Parallel(f64),
}

impl Line {
    /// The angle it is at.
    fn at(&self) -> f64 {
        match *self {
            Line::Meridian(at) | Line::Parallel(at) => at,
        }
    }

    /// How far off the line a point is, as an angle.
    fn off(&self, chart: &dyn Chart, p: Point3) -> Option<f64> {
        match *self {
            Line::Meridian(turn) => Some(angle_diff(chart.turn(p)?, turn)),
            Line::Parallel(rise) => Some(angle_diff(chart.rise(p).0, rise)),
        }
    }

    /// The radius that angle is measured at.
    fn arm(&self, chart: &dyn Chart, p: Point3) -> f64 {
        match self {
            Line::Meridian(_) => chart.arms(p).0,
            Line::Parallel(_) => chart.arms(p).1,
        }
    }

    /// Where along the line a point on it is.
    fn place(&self, chart: &dyn Chart, p: Point3) -> f64 {
        match self {
            Line::Meridian(_) => chart.rise(p).0,
            Line::Parallel(_) => chart.turn(p).unwrap_or(0.0),
        }
    }

    /// The line's own direction, unrolled.
    fn forward(&self, chart: &dyn Chart) -> (f64, f64) {
        match self {
            Line::Meridian(_) => (0.0, 1.0),
            Line::Parallel(_) => (chart.side(), 0.0),
        }
    }
}

/// A place where a line meets the face's boundary, the axis, or another line.
#[derive(Clone, Copy)]
struct Stop {
    at: At,
    place: f64,
    point: Point3,
    /// Whether the line is inside the face just before and just after.
    before: bool,
    after: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum At {
    Vertex(usize),
    Edge(usize),
    /// The rise's start (0) or end (1), where the surface comes to a point inside the face.
    Pole(usize),
    /// The crossing of a meridian and a parallel, by their numbers.
    Lines(usize, usize),
}

/// A line followed across the face.
#[derive(Clone)]
struct Path {
    line: Line,
    /// Where it meets the boundary, in order.
    stops: Vec<Stop>,
    /// It closes on itself inside the face without meeting the boundary.
    inside: bool,
    /// 1 when it crosses the boundary cleanly, down to 0 for hardly at all.
    clearance: f64,
}

/// An edge of the face's boundary, followed in steps.
struct Side {
    edge: CompressedEdgeIndex,
    points: Vec<(f64, Point3)>,
    turns: Vec<Option<f64>>,
}

/// Points along an edge, close enough together that the turn changes little from one to the
/// next, however near the edge passes to the axis.
fn follow_edge(curve: &Curve, chart: &dyn Chart) -> Vec<(f64, Point3)> {
    let (t0, t1) = curve.range_tuple();
    let mut points = vec![(t0, curve.subs(t0))];
    for k in 1..=STEPS {
        let to = t0 + (t1 - t0) * k as f64 / STEPS as f64;
        // Ends still to be reached, the nearest last.
        let mut ahead = vec![(to, curve.subs(to))];
        while let Some(&(t, p)) = ahead.last() {
            let (last, q) = points[points.len() - 1];
            let far = match (chart.turn(q), chart.turn(p)) {
                (Some(a), Some(b)) => angle_diff(a, b).abs() > EDGE_TURN,
                _ => false,
            };
            if far && ahead.len() < 40 {
                let middle = 0.5 * (last + t);
                ahead.push((middle, curve.subs(middle)));
            } else {
                points.push((t, p));
                ahead.pop();
            }
        }
    }
    points
}

/// The face's boundary without its seams.
struct Outline<'a> {
    ks: &'a KernelShell,
    chart: &'a dyn Chart,
    sides: Vec<Side>,
    /// The headings of the edges at each corner, and whether the boundary leaves along them.
    corners: BTreeMap<usize, Vec<(f64, bool)>>,
    /// Places closer than this make needlessly narrow pieces.
    near: f64,
}

impl<'a> Outline<'a> {
    fn new(ks: &'a KernelShell, chart: &'a dyn Chart, boundary: &[CompressedEdgeIndex]) -> Self {
        let sides: Vec<Side> = boundary
            .iter()
            .map(|&edge| {
                let points = follow_edge(&ks.edges[edge.index].curve, chart);
                let turns = points.iter().map(|&(_, p)| chart.turn(p)).collect();
                Side {
                    edge,
                    points,
                    turns,
                }
            })
            .collect();
        let points: Vec<Point3> = sides
            .iter()
            .flat_map(|s| s.points.iter().map(|&(_, p)| p))
            .collect();
        let near = (size_of(&points) * 1e-3).max(10.0 * chart.tol());
        let corners = headings_at_corners(ks, chart, boundary);
        Self {
            ks,
            chart,
            sides,
            corners,
            near,
        }
    }

    /// Whether a heading at a corner points into the face, and how far it is from the boundary's
    /// own headings there. The face is to the left of an edge that leaves the corner, so a
    /// heading is inside when the first edge clockwise of it is one of those.
    fn looks_inside(star: &[(f64, bool)], heading: f64) -> (bool, f64) {
        let clockwise = |h: f64| (heading - h).rem_euclid(TAU);
        let first = star
            .iter()
            .min_by(|a, b| clockwise(a.0).total_cmp(&clockwise(b.0)));
        let gap = star
            .iter()
            .map(|&(h, _)| angle_diff(heading, h).abs())
            .fold(f64::INFINITY, f64::min);
        (first.is_some_and(|&(_, leaves)| leaves), gap)
    }

    /// Follow a line across the face. `None` when what it meets makes no sense: it runs along the
    /// boundary, say, or touches it too finely to tell.
    fn follow(&self, line: Line) -> Option<Path> {
        let chart = self.chart;
        let ahead = line.forward(chart);
        // Any other line that an edge runs along can be moved off it.
        let along = if chart.is_closure(line) {
            self.edges_along(line)
        } else {
            BTreeSet::new()
        };
        let runs_on = |v: usize, gap: f64| {
            let ends_at = |&e: &usize| {
                let (a, b) = self.ks.edges[e].vertices;
                a == v || b == v
            };
            gap < 0.05 && along.iter().any(ends_at)
        };
        let reach = if chart.is_closure(line) { 10.0 } else { 1.0 } * chart.tol();
        let mut stops: Vec<Stop> = Vec::new();
        let mut clearance = 1.0f64;
        for (&v, star) in &self.corners {
            let point = self.ks.vertices[v];
            let stop = |place: f64, before: bool, after: bool| Stop {
                at: At::Vertex(v),
                place,
                point,
                before,
                after,
            };
            if let (Line::Meridian(turn), None) = (line, chart.turn(point)) {
                let end = chart.end_near(point);
                let (inside, gap) = Self::looks_inside(star, chart.heading_from_axis(end, turn));
                clearance = clearance.min(gap / 0.1);
                stops.push(stop(
                    line.place(chart, point),
                    inside && end == 1,
                    inside && end == 0,
                ));
                continue;
            }
            let off = line.off(chart, point)?;
            if off.abs() < 0.5 && off.abs() * line.arm(chart, point) < reach {
                let heading = ahead.1.atan2(ahead.0);
                let mut look = |heading: f64| {
                    let (inside, gap) = Self::looks_inside(star, heading);
                    // Along an edge the face is to one side of the line, not on both.
                    if runs_on(v, gap) {
                        return false;
                    }
                    clearance = clearance.min(gap / 0.1);
                    inside
                };
                let (after, before) = (look(heading), look(heading + std::f64::consts::PI));
                stops.push(stop(line.place(chart, point), before, after));
            }
        }
        for side in &self.sides {
            if along.contains(&side.edge.index) {
                continue;
            }
            let curve = &self.ks.edges[side.edge.index].curve;
            let offs: Vec<Option<f64>> = match line {
                Line::Meridian(turn) => {
                    let off = |t: &Option<f64>| t.map(|t| angle_diff(t, turn));
                    side.turns.iter().map(off).collect()
                }
                Line::Parallel(_) => side.points.iter().map(|p| line.off(chart, p.1)).collect(),
            };
            for k in 0..offs.len() - 1 {
                let (Some(a), Some(b)) = (offs[k], offs[k + 1]) else {
                    continue;
                };
                if (a < 0.0) == (b < 0.0) || a.abs() > 1.5 || b.abs() > 1.5 {
                    continue;
                }
                let (mut lo, mut hi) = (side.points[k].0, side.points[k + 1].0);
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if (line.off(chart, curve.subs(mid))? < 0.0) == (a < 0.0) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let t = 0.5 * (lo + hi);
                let point = curve.subs(t);
                let (from, to) = self.ks.edges[side.edge.index].vertices;
                let to_corner = [from, to]
                    .map(|v| self.ks.vertices[v].distance(point))
                    .into_iter()
                    .fold(f64::INFINITY, f64::min);
                if to_corner < 10.0 * chart.tol() {
                    // The corner itself is on the line, and speaks for the edges that end there.
                    let counted = stops.iter().any(|s| {
                        matches!(s.at, At::Vertex(_))
                            && s.point.distance(point) < 10.0 * chart.tol()
                    });
                    if counted {
                        continue;
                    }
                    return None;
                }
                if chart.rise(point).1 > 10.0 * chart.tol() {
                    return None;
                }
                let (dx, dy) = chart.unrolled(point, curve.der(t));
                let way = if side.edge.orientation { 1.0 } else { -1.0 };
                // The face is to the left of its boundary.
                let into = way * (ahead.1 * dx - ahead.0 * dy) / dx.hypot(dy);
                clearance = clearance.min(into.abs() / 0.2).min(to_corner / self.near);
                stops.push(Stop {
                    at: At::Edge(side.edge.index),
                    place: line.place(chart, point),
                    point,
                    before: into < 0.0,
                    after: into > 0.0,
                });
            }
        }
        stops.retain(|s| s.before || s.after);
        stops.sort_by(|a, b| a.place.total_cmp(&b.place));
        let everywhere = along.is_empty() && stops.is_empty() && self.inside_all_along(line)?;
        let open = match line {
            Line::Meridian(_) => chart.ends(),
            Line::Parallel(_) => None,
        };
        if let Some(ends) = open {
            let pole = |end: usize| Stop {
                at: At::Pole(end),
                place: ends.places[end],
                point: ends.points[end],
                before: end == 1,
                after: end == 0,
            };
            if stops.first().map_or(everywhere, |s| s.before) {
                ends.on_axis[0].then(|| stops.insert(0, pole(0)))?;
            }
            if stops.last().is_some_and(|s| s.after) {
                ends.on_axis[1].then(|| stops.push(pole(1)))?;
            }
        } else if let [first, .., last] | [first @ last] = stops.as_slice()
            && last.after != first.before
        {
            return None;
        }
        let agree = stops.windows(2).all(|w| w[0].after == w[1].before);
        (agree && clearance > 1e-3).then_some(Path {
            line,
            stops,
            inside: everywhere && open.is_none(),
            clearance: clearance.min(1.0),
        })
    }

    /// The edges of the boundary that lie on a line from end to end.
    fn edges_along(&self, line: Line) -> BTreeSet<usize> {
        let on_line = |&(_, p): &(f64, Point3)| {
            line.off(self.chart, p)
                .is_none_or(|off| off.abs() * line.arm(self.chart, p) < 10.0 * self.chart.tol())
        };
        self.sides
            .iter()
            .filter(|side| side.points.iter().all(on_line))
            .map(|side| side.edge.index)
            .collect()
    }

    /// Whether a line that never meets the boundary is inside the face: whether the boundary
    /// first met on the way sideways from it is met from inside.
    fn inside_all_along(&self, line: Line) -> Option<bool> {
        if self.sides.is_empty() {
            return Some(true);
        }
        let chart = self.chart;
        let ring = chart.ends().is_none();
        // Each side's points as (sideways from the line, along it), the second unwrapped.
        let along_wraps = ring || matches!(line, Line::Parallel(_));
        let follow = |side: &Side| -> Vec<(f64, f64)> {
            let mut out: Vec<(f64, f64)> = Vec::new();
            for &(_, p) in &side.points {
                let Some(off) = line.off(chart, p) else {
                    continue;
                };
                let mut place = line.place(chart, p);
                if let (true, Some(&(_, last))) = (along_wraps, out.last()) {
                    place = last + angle_diff(place, last);
                }
                out.push((off, place));
            }
            out
        };
        let sides: Vec<Vec<(f64, f64)>> = self.sides.iter().map(follow).collect();
        let range = |s: &[(f64, f64)]| {
            s.iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &(_, at)| {
                    (lo.min(at), hi.max(at))
                })
        };
        let (lo, hi) = sides
            .iter()
            .map(|s| range(s))
            .max_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0)))?;
        let height = 0.5 * (lo + hi);
        let mut nearest: Option<(f64, bool)> = None;
        for (side, points) in self.sides.iter().zip(&sides) {
            let way = if side.edge.orientation { 1.0 } else { -1.0 };
            for w in points.windows(2) {
                let above = |at: f64| {
                    if along_wraps {
                        angle_diff(at, height)
                    } else {
                        at - height
                    }
                };
                let (a, b) = (above(w[0].1), above(w[1].1));
                if (a < 0.0) == (b < 0.0) || (along_wraps && (a - b).abs() > 1.5) {
                    continue;
                }
                let sideways = angle_diff(w[1].0, w[0].0);
                let met = (w[0].0 + sideways * a / (a - b)).rem_euclid(TAU);
                if nearest.is_none_or(|(d, _)| met < d) {
                    // Going sideways the way the turn (or the rise) grows, the face is behind
                    // when the boundary passes with it on the left.
                    let passes = way * (b - a) * chart.side();
                    let behind = match line {
                        Line::Meridian(_) => passes > 0.0,
                        Line::Parallel(_) => passes < 0.0,
                    };
                    nearest = Some((met, behind));
                }
            }
        }
        nearest.map(|(_, behind)| behind)
    }

    /// The first line of one kind, out of those at some angles, that crosses the boundary cleanly,
    /// or the one that comes nearest to it.
    fn clearest(
        &self,
        kind: &dyn Fn(f64) -> Line,
        tries: &mut dyn Iterator<Item = f64>,
    ) -> Option<(f64, Path)> {
        let mut best: Option<(f64, Path)> = None;
        for a in tries {
            let line = self.chart.tidied(kind(a.rem_euclid(TAU)));
            let Some(path) = self.follow(line) else {
                continue;
            };
            if best
                .as_ref()
                .is_none_or(|(_, b)| path.clearance > b.clearance)
            {
                let done = path.clearance >= 1.0;
                best = Some((a + angle_diff(line.at(), a), path));
                if done {
                    break;
                }
            }
        }
        best
    }

    /// The angles, across lines of one kind, of points along the boundary.
    fn angles(&self, kind: &dyn Fn(f64) -> Line) -> Vec<f64> {
        if let Line::Meridian(_) = kind(0.0) {
            let turns = self.sides.iter().flat_map(|s| s.turns.iter());
            return turns.flatten().copied().collect();
        }
        let points = self.sides.iter().flat_map(|s| s.points.iter());
        points.map(|&(_, p)| self.chart.rise(p).0).collect()
    }

    /// Whether the face goes on through the widest gap between the angles of its edges. Where the
    /// rise has an end that is no point, only a gap between two steps along an edge can hide that.
    fn goes_on_through(
        &self,
        kind: &dyn Fn(f64) -> Line,
        gap: f64,
        gap_start: f64,
        seams: &[Point3],
    ) -> Outcome<bool> {
        let may_go_on = gap <= EDGE_TURN
            || !seams.is_empty()
            || self.sides.is_empty()
            || self
                .chart
                .ends()
                .is_none_or(|ends| ends.on_axis == [true, true]);
        Ok(may_go_on
            && [0.5, 0.3, 0.7, 0.4, 0.6]
                .into_iter()
                .find_map(|part| self.follow(kind(gap_start + gap * part)))
                .ok_or("a face's boundary makes no sense where the face should close")?
                .is_in_the_face())
    }

    /// The lines of one kind that cut the face into pieces no wider than [`MAX_FACE_TURN`], none
    /// when it is narrow enough.
    fn cuts(&self, kind: &dyn Fn(f64) -> Line, seams: &[Point3]) -> Outcome<Vec<Path>> {
        let around = matches!(kind(0.0), Line::Meridian(_));
        let angle = |p: Point3| {
            if around {
                self.chart.turn(p)
            } else {
                Some(self.chart.rise(p).0)
            }
        };
        let (gap, gap_start) = widest_gap(&mut self.angles(kind)).unwrap_or((TAU, 0.0));
        let whole = self.goes_on_through(kind, gap, gap_start, seams)?;
        if !whole && (TAU - gap <= MAX_FACE_TURN || !around) {
            return Ok(Vec::new());
        }
        let mut paths = Vec::new();
        let (mut at, mut left) = (gap_start + gap, TAU - gap);
        if whole {
            // Along the file's own seam if it has one that way, where corners already are.
            let own = seams.iter().filter_map(|&p| angle(p));
            let base = own.clone().next().unwrap_or(gap_start + 0.5 * gap);
            let mut tries = own.chain((1..36).map(|k| base + f64::from(k) * TAU / 36.0));
            let (a, path) = self.clearest(kind, &mut tries).ok_or(STUCK)?;
            paths.push(path);
            (at, left) = (a, TAU);
        }
        let more = self.divided(kind, at, left, MAX_FACE_TURN)?;
        paths.extend(more.into_iter().map(|(_, path)| path));
        Ok(paths)
    }

    /// The lines of one kind that divide the angles from `at` on, over `left`, into parts no wider
    /// than `limit`, each with its angle.
    fn divided(
        &self,
        kind: &dyn Fn(f64) -> Line,
        mut at: f64,
        mut left: f64,
        limit: f64,
    ) -> Outcome<Vec<(f64, Path)>> {
        let mut paths = Vec::new();
        while left > limit {
            let ideal = left / (left / limit - 1e-9).ceil();
            let mut tries = (0..15)
                .map(|k| f64::from((k + 1) / 2) * if k % 2 == 0 { -1.0 } else { 1.0 })
                .map(|k| ideal + k * TAU / 90.0)
                .filter(|step| *step <= limit)
                .map(|step| at + step);
            let (a, path) = self.clearest(kind, &mut tries).ok_or(STUCK)?;
            paths.push((a, path));
            left -= a - at;
            at = a;
        }
        Ok(paths)
    }
}

impl Path {
    fn is_in_the_face(&self) -> bool {
        self.inside || self.stops.iter().any(|s| s.after)
    }
}

/// Where a meridian and a parallel cross.
fn crossing_point(chart: &dyn Chart, meridian: Line, parallel: Line) -> Option<Point3> {
    match (meridian, parallel) {
        (Line::Meridian(turn), Line::Parallel(rise)) => Some(chart.point(turn, rise)),
        _ => None,
    }
}

/// Make edges of the parts of each line inside the face, splitting the boundary's edges where
/// they end. Returns the new edges.
fn add_cuts(ks: &mut KernelShell, chart: &dyn Chart, paths: Vec<Path>) -> Outcome<Vec<usize>> {
    let mut paths = paths;
    let lines: Vec<Line> = paths.iter().map(|p| p.line).collect();
    for (i, path) in paths.iter_mut().enumerate() {
        for (j, &other) in lines.iter().enumerate() {
            let (at, point) = match path.line {
                Line::Meridian(_) => (At::Lines(i, j), crossing_point(chart, path.line, other)),
                Line::Parallel(_) => (At::Lines(j, i), crossing_point(chart, other, path.line)),
            };
            let Some(point) = point else { continue };
            let is_here = |s: &Stop| s.point.distance(point) < 10.0 * chart.tol();
            if path.stops.iter().any(is_here) {
                // The line ends just where the other one passes.
                continue;
            }
            let place = path.line.place(chart, point);
            let next = path.stops.partition_point(|s| s.place < place);
            let inside = match path.stops.len() {
                0 => path.inside,
                n => path.stops[(next + n - 1) % n].after,
            };
            if inside {
                let (before, after) = (true, true);
                path.stops.insert(
                    next,
                    Stop {
                        at,
                        place,
                        point,
                        before,
                        after,
                    },
                );
            }
        }
    }
    let mut made: BTreeMap<At, usize> = BTreeMap::new();
    // The edges each of the boundary's has been split into so far.
    let mut parts: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut vertex = |ks: &mut KernelShell, stop: &Stop| -> usize {
        let new = |ks: &mut KernelShell| {
            ks.vertices.push(stop.point);
            ks.vertices.len() - 1
        };
        match stop.at {
            At::Vertex(v) => v,
            At::Pole(_) | At::Lines(..) => *made.entry(stop.at).or_insert_with(|| new(ks)),
            At::Edge(e) => {
                let parts = parts.entry(e).or_insert_with(|| vec![e]);
                let (_, part, t) = parts
                    .iter()
                    .map(|&part| {
                        let (t, d) = nearest_in_range(&ks.edges[part].curve, stop.point);
                        (d, part, t)
                    })
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .expect("an edge has a part");
                // Another line may have split the edge just here.
                let edge = &ks.edges[part];
                let (front, back) = (edge.curve.front(), edge.curve.back());
                for (end, v) in [(front, edge.vertices.0), (back, edge.vertices.1)] {
                    if end.distance(stop.point) < chart.tol() {
                        return v;
                    }
                }
                let v = split_edge(ks, part, t);
                parts.push(ks.edges.len() - 1);
                v
            }
        }
    };
    let mut cuts = Vec::new();
    for path in &paths {
        let ids: Vec<usize> = path.stops.iter().map(|s| vertex(ks, s)).collect();
        let n = path.stops.len();
        for k in (0..n).filter(|&k| path.stops[k].after) {
            let next = (k + 1) % n;
            if ids[k] == ids[next] {
                return Err("a cut across a face starts and ends at one point".into());
            }
            let (from, to) = (path.stops[k].place, path.stops[next].place);
            ks.edges.push(CompressedEdge {
                vertices: (ids[k], ids[next]),
                curve: chart.curve(path.line, from, to),
            });
            cuts.push(ks.edges.len() - 1);
        }
    }
    Ok(cuts)
}

/// Split edge `e` at parameter `t` into two edges, in every loop that uses it. Returns the new vertex.
fn split_edge(ks: &mut KernelShell, e: usize, t: f64) -> usize {
    let second = ks.edges[e].curve.cut(t);
    let m = ks.vertices.len();
    ks.vertices.push(second.front());
    let (a, b) = ks.edges[e].vertices;
    ks.edges[e].vertices = (a, m);
    ks.edges.push(CompressedEdge {
        vertices: (m, b),
        curve: second,
    });
    let index = ks.edges.len() - 1;
    for boundary in ks.faces.iter_mut().flat_map(|f| &mut f.boundaries) {
        let Some(k) = boundary.iter().position(|x| x.index == e) else {
            continue;
        };
        if boundary.iter().filter(|x| x.index == e).count() == 1 {
            let orientation = boundary[k].orientation;
            boundary.insert(
                k + usize::from(orientation),
                CompressedEdgeIndex { index, orientation },
            );
            continue;
        }
        // A seam of a face still to be cut: passed twice.
        *boundary = std::mem::take(boundary)
            .into_iter()
            .flat_map(|x| {
                let orientation = x.orientation;
                let other = CompressedEdgeIndex { index, orientation };
                match (x.index == e, orientation) {
                    (false, _) => vec![x],
                    (true, true) => vec![x, other],
                    (true, false) => vec![other, x],
                }
            })
            .collect();
    }
    m
}

/// The headings of the edges at each corner of `sides`, and whether each leaves the corner. They
/// are taken a little way along the edges, where edges that touch at the corner have parted.
fn headings_at_corners(
    ks: &KernelShell,
    chart: &dyn Chart,
    sides: &[CompressedEdgeIndex],
) -> BTreeMap<usize, Vec<(f64, bool)>> {
    let mut at: BTreeMap<usize, Vec<(CompressedEdgeIndex, bool)>> = BTreeMap::new();
    for &e in sides {
        let (from, to) = ends(ks, e);
        at.entry(from).or_default().push((e, true));
        at.entry(to).or_default().push((e, false));
    }
    at.into_iter()
        .map(|(v, star)| {
            let corner = ks.vertices[v];
            // The edge's points from the corner on.
            let point = |(e, leaves): (CompressedEdgeIndex, bool), part: f64| {
                let c = &ks.edges[e.index].curve;
                let (t0, t1) = c.range_tuple();
                let part = if e.orientation == leaves {
                    part
                } else {
                    1.0 - part
                };
                c.subs(t0 + (t1 - t0) * part)
            };
            let reach = |s: (CompressedEdgeIndex, bool)| {
                (1..=16)
                    .map(|k| point(s, f64::from(k) / 16.0).distance(corner))
                    .fold(0.0, f64::max)
            };
            let step = 0.05 * star.iter().map(|&s| reach(s)).fold(f64::INFINITY, f64::min);
            let headings = star.iter().map(|&s| {
                let far = (1..=STEPS)
                    .map(|k| k as f64 / STEPS as f64)
                    .find(|&part| point(s, part).distance(corner) >= step)
                    .unwrap_or(1.0);
                let (mut lo, mut hi) = (0.0, far);
                for _ in 0..40 {
                    let mid = 0.5 * (lo + hi);
                    if point(s, mid).distance(corner) < step {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                (chart.heading(corner, point(s, hi)), s.1)
            });
            (v, headings.collect())
        })
        .collect()
}

/// The loops that keep the face on their left, out of the boundary's edges and both sides of
/// every cut: at a corner, on along the first edge clockwise from the way back.
fn trace_loops(
    ks: &KernelShell,
    chart: &dyn Chart,
    sides: &[CompressedEdgeIndex],
) -> Outcome<Vec<Loop>> {
    let headings = headings_at_corners(ks, chart, sides);
    // In the same order as the headings at each corner.
    let mut at: BTreeMap<usize, Vec<(usize, bool)>> = BTreeMap::new();
    for (k, &e) in sides.iter().enumerate() {
        let (from, to) = ends(ks, e);
        at.entry(from).or_default().push((k, true));
        at.entry(to).or_default().push((k, false));
    }
    let next = |k: usize| -> Option<usize> {
        let v = ends(ks, sides[k]).1;
        let star = || at[&v].iter().zip(&headings[&v]);
        let back = star().find(|(s, _)| **s == (k, false))?.1.0;
        star()
            .filter(|((other, leaves), _)| *leaves && sides[*other].index != sides[k].index)
            .min_by(|a, b| {
                let clockwise = |h: f64| (back - h).rem_euclid(TAU);
                clockwise(a.1.0).total_cmp(&clockwise(b.1.0))
            })
            .map(|((other, _), _)| *other)
    };
    let mut used = vec![false; sides.len()];
    let mut loops = Vec::new();
    for start in 0..sides.len() {
        if used[start] {
            continue;
        }
        let mut lp = Loop::new();
        let mut k = start;
        while !std::mem::replace(&mut used[k], true) {
            lp.push(sides[k]);
            k = next(k).ok_or("a face's boundary stops at a corner")?;
        }
        if k != start {
            return Err("a face's boundary runs into itself".into());
        }
        loops.push(lp);
    }
    Ok(loops)
}

/// The loops sorted into faces, by where they lie on the surface unrolled: each loop that runs
/// round its inside starts a face, and the others are holes in the face they lie in. Each face
/// comes with the outline of its first loop.
fn group_loops(
    ks: &KernelShell,
    chart: &dyn Chart,
    loops: Vec<Loop>,
) -> Outcome<Vec<(Unrolled, Vec<Loop>)>> {
    let ring = chart.ends().is_none();
    let unroll = |lp: &Loop| -> Outcome<Unrolled> {
        let mut points: Vec<(Option<f64>, f64)> = Vec::new();
        for e in lp {
            let c = &ks.edges[e.index].curve;
            let (t0, t1) = c.range_tuple();
            for k in 0..12 {
                let part = f64::from(k) / 12.0;
                let part = if e.orientation { part } else { 1.0 - part };
                let p = c.subs(t0 + (t1 - t0) * part);
                points.push((chart.turn(p), chart.rise(p).0));
            }
        }
        let first = points.iter().position(|p| p.0.is_some());
        points.rotate_left(first.ok_or("a face lies on its axis")?);
        points.push(points[0]);
        let (mut turn, mut rise) = (points[0].0.unwrap_or(0.0), points[0].1);
        let mut out = vec![(turn, rise)];
        for (i, &(t, r)) in points.iter().enumerate().skip(1) {
            rise = if ring { rise + angle_diff(r, rise) } else { r };
            if t.is_none() {
                // The axis is as wide as the turn between the points either side of it.
                out.push((turn, rise));
            }
            let t = t.or_else(|| points[i..].iter().find_map(|p| p.0));
            turn += angle_diff(t.unwrap_or(turn), turn);
            out.push((turn, rise));
        }
        let (a, b) = (out[0], out[out.len() - 1]);
        if (a.0 - b.0).abs() > 1.0 || (ring && (a.1 - b.1).abs() > 1.0) {
            return Err("a piece of a face still goes all the way round".into());
        }
        Ok(out)
    };
    let mut faces: Vec<(Unrolled, Vec<Loop>)> = Vec::new();
    let mut holes = Vec::new();
    for lp in loops {
        let outline = unroll(&lp)?;
        let area: f64 = outline
            .windows(2)
            .map(|w| {
                (w[0].0 - outline[0].0) * (w[1].1 - outline[0].1)
                    - (w[1].0 - outline[0].0) * (w[0].1 - outline[0].1)
            })
            .sum();
        if area * chart.side() > 0.0 {
            faces.push((outline, vec![lp]));
        } else {
            holes.push((outline[0], lp));
        }
    }
    for ((x, y), hole) in holes {
        let wraps = |on: bool| if on { -2..=2 } else { 0..=0 };
        let inside = |outline: &[(f64, f64)]| {
            wraps(true).any(|i| {
                wraps(ring).any(|j| {
                    let (x, y) = (x + f64::from(i) * TAU, y + f64::from(j) * TAU);
                    let crossed = |w: &&[(f64, f64)]| {
                        (w[0].1 > y) != (w[1].1 > y)
                            && x < w[0].0 + (w[1].0 - w[0].0) * (y - w[0].1) / (w[1].1 - w[0].1)
                    };
                    outline.windows(2).filter(crossed).count() % 2 == 1
                })
            })
        };
        let only = faces.len() == 1;
        let (_, face) = faces
            .iter_mut()
            .find(|(outline, _)| only || inside(outline))
            .ok_or("a hole lies in none of a face's pieces")?;
        face.push(hole);
    }
    Ok(faces)
}
