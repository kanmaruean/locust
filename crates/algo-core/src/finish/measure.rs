//! Surface area, volume and centre of mass of an exact solid.
//!
//! Volume and centre of mass are integrals over the solid's faces (the divergence theorem): of
//! p·n/3 for the volume and of p²n/2 for the first moments. The integral over a face is in turn
//! one along its outline, in the surface's own parameters (Green's theorem): at each point of the
//! outline, the integral across the surface from a fixed line of parameters to that point. So no
//! mesh is needed, and only the signs of the outline's turns count: one that crosses itself by the
//! tolerance of a boolean, where a cut just touches a seam, is off by the square of that.
//!
//! Every integral is a Gauss rule over pieces that are halved until halving changes nothing. Flat
//! faces bounded by straight edges come out exact. Where an edge lies off its surface, as in files
//! from programs with loose tolerances, the strip between the two is integrated as well, so that
//! the faces still close.

use glam::{DVec2, DVec3};
use truck_modeling::{
    BoundedCurve, Curve, Face, KnotVec, Leader, ParametricCurve, ParametricSurface, Point3, Surface,
};

use crate::brep::{Brep, vertex_bounds};
use crate::error::{CoreError, Result};
use crate::surface_search::{nearest_within_rim, search_nearest_parameter};

use super::model::{dv, dvec};

/// What [`measure`] finds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProps {
    /// Total area of the boundary (inner void walls included).
    pub area: f64,
    /// Enclosed volume.
    pub volume: f64,
    /// Centre of mass of the volume at uniform density, in world coordinates.
    pub centroid: DVec3,
}

// The 5-point Gauss-Legendre rule on 0..1: points and weights.
const GAUSS5: [(f64, f64); 5] = [
    (0.046_910_077_030_668, 0.118_463_442_528_094_5),
    (0.230_765_344_947_158_5, 0.239_314_335_249_683_2),
    (0.5, 0.284_444_444_444_444_4),
    (0.769_234_655_052_841_5, 0.239_314_335_249_683_2),
    (0.953_089_922_969_332, 0.118_463_442_528_094_5),
];

/// Tolerance taken when none is given, as a part of the solid's size.
const DEFAULT_TOLERANCE: f64 = 2e-4;

/// How many times over a piece may be halved. A jump inside a piece takes many, and only the half
/// with the jump goes on.
const MAX_HALVINGS: usize = 30;

/// The most halvings of one piece in all, for edges too rough ever to settle.
const MAX_WORK: usize = 500;

/// About how many pieces an outline's edge starts with, at least and at most.
const EDGE_PIECES: (usize, usize) = (4, 16);

/// Places across a face where the pieces of the integrals along its surface are tried.
const TRIES: usize = 5;

/// An outline that turns the wrong way round leaves the rest of the surface as the face, unless it
/// is a face too narrow to have a turn: narrower than this everywhere.
const HAIR_WIDTH: f64 = 1e-6;

/// Area, volume and first moments, measured from the middle of the solid.
#[derive(Default, Clone, Copy)]
struct Sums {
    area: f64,
    volume: f64,
    moment: DVec3,
}

impl Sums {
    fn add(&mut self, other: Self, times: f64) {
        self.area += other.area * times;
        self.volume += other.volume * times;
        self.moment += other.moment * times;
    }

    fn times(self, by: f64) -> Self {
        let mut out = Self::default();
        out.add(self, by);
        out
    }

    /// How far these are from `other`, as a part of a solid `size` big.
    fn off(&self, other: &Self, size: f64) -> f64 {
        let area = (self.area - other.area).abs() / size.powi(2);
        let volume = (self.volume - other.volume).abs() / size.powi(3);
        let moment = (self.moment - other.moment).abs().max_element() / size.powi(4);
        area.max(volume).max(moment)
    }

    fn is_finite(&self) -> bool {
        self.area.is_finite() && self.volume.is_finite() && self.moment.is_finite()
    }
}

/// Area, volume and centre of mass of `brep`.
///
/// `tolerance` is a length like [`Brep::to_mesh`]'s: the integrals are as close as a mesh with
/// that chord tolerance is near the surface, squared. `None` picks 2e-4 of the solid's size, which
/// puts curved solids within about 1e-8 of their exact values.
pub fn measure(brep: &Brep, tolerance: Option<f64>) -> Result<MassProps> {
    let solid = brep.solid();
    let (lo, hi) = vertex_bounds(solid);
    let size = (hi - lo).length();
    let size = if size.is_finite() && size > 0.0 { size } else { 1.0 };
    let part = match tolerance {
        Some(t) if !t.is_finite() || t <= 0.0 => {
            return Err(CoreError::InvalidParameter(format!(
                "measure tolerance must be a finite number > 0, got {t}"
            )));
        }
        Some(t) => t / size,
        None => DEFAULT_TOLERANCE,
    };
    let scale = Scale {
        middle: (lo + hi) * 0.5,
        size,
        close: (1e-3 * part * part).clamp(1e-14, 1e-7),
    };
    let mut total = Sums::default();
    for (fi, face) in solid.boundaries().iter().flat_map(|shell| shell.face_iter()).enumerate() {
        let sums = face_sums(face, &scale)
            .filter(Sums::is_finite)
            .ok_or_else(|| CoreError::InvalidParameter(format!("could not measure face {fi} of the solid")))?;

        total.add(sums, 1.0);
    }
    if !total.volume.is_finite() || total.volume.abs() <= 1e-300 {
        return Err(CoreError::InvalidParameter(
            "the solid encloses no volume".into(),
        ));
    }
    Ok(MassProps {
        area: total.area,
        volume: total.volume,
        centroid: total.moment / total.volume + scale.middle + brep.origin(),
    })
}

/// What the integrals are measured from and how close they have to come.
struct Scale {
    middle: DVec3,
    size: f64,
    /// A piece is small enough when halving it changes less than this part of the solid.
    close: f64,
}

/// The sums over a face, seen from outside.
fn face_sums(face: &Face, scale: &Scale) -> Option<Sums> {
    let surface = face.surface();
    let mut sheet = Sheet::new(&surface, scale);
    let mut outline: Vec<Path> = Vec::new();
    // How far the loops go around the axis, and how long they are.
    let (mut around, mut length) = (0.0, 0.0);
    for wire in face.absolute_boundaries() {
        let mut ends: Option<(DVec2, DVec2)> = None;
        for edge in wire.edge_iter() {
            let path = EdgePath::new(&sheet, edge.curve(), edge.orientation(), ends.map(|e| e.1))?;
            if let Some((_, last)) = ends {
                outline.push(Path::Straight(last, path.from));
            }
            ends = Some((ends.map_or(path.from, |e| e.0), path.to));
            length += path.length;
            outline.push(Path::Edge(path));
        }
        if let Some((first, last)) = ends {
            // A loop around the axis comes back to its start a full turn further on.
            let back = sheet.nearest_turn(first, last);
            outline.push(Path::Straight(last, back));
            around += back.y - first.y;
        }
    }
    let (low, high) = outline.iter().flat_map(Path::reach).fold(
        (DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)),
        |(low, high), at| (low.min(at), high.max(at)),
    );
    let sum = |sheet: &Sheet| {
        let mut out = Sums::default();
        for path in &outline {
            out.add(path.sums(sheet), 1.0);
        }
        out
    };
    let mut out = if outline.is_empty() {
        sheet.whole()?
    } else if around.abs() > 1.0 {
        // A loop around the axis with none to answer it: the face goes on to the tip on its left.
        sheet.tips.into_iter().flatten().find_map(|tip| {
            sheet.start_at(tip, (low.min(DVec2::new(tip, low.y)), high.max(DVec2::new(tip, high.y))));
            Some(sum(&sheet)).filter(|sums| sums.area > 0.0)
        })?
    } else {
        sheet.start_at(low.x, (low, high));
        sum(&sheet)
    };
    if out.area < -0.5 * length * HAIR_WIDTH {
        // Only holes: the face is the rest of the surface.
        out.add(sheet.whole()?, 1.0);
    }
    // The area counts up whichever way the face is turned.
    if !face.orientation() {
        out.volume = -out.volume;
        out.moment = -out.moment;
    }
    Some(out)
}

/// A face's surface over (x, y): its parameters, in the order that is easiest to integrate.
///
/// The integrals across the surface run along x. On a surface turned around an axis that is along
/// the profile, so that a loop around the axis doesn't need to close.
struct Sheet<'a> {
    surface: &'a Surface,
    scale: &'a Scale,
    /// Whether x is the surface's second parameter.
    swapped: bool,
    /// The full turn in y of a surface that goes around.
    turn: Option<f64>,
    /// The ends of the profile on the axis.
    tips: [Option<f64>; 2],
    /// The lowest and highest places the surface has. Its formula goes on past them, and that of
    /// a fillet runs around the whole circle and through the same points again.
    bounds: (DVec2, DVec2),
    /// Where the integrals along x start.
    start: f64,
    /// Places in x, in order, between which the Gauss rule is close enough.
    stops: Vec<f64>,
}

impl<'a> Sheet<'a> {
    fn new(surface: &'a Surface, scale: &'a Scale) -> Self {
        let (mut turn, mut tips) = (None, [None; 2]);
        let endless = (f64::NEG_INFINITY, f64::INFINITY);
        let (mut x, mut y) = (endless, endless);
        let (swapped, stops) = match surface {
            Surface::Plane(_) => (false, Vec::new()),
            Surface::BSplineSurface(s) => fewer_pieces(s.uknot_vec(), s.vknot_vec(), s.degrees()),
            Surface::NurbsSurface(s) => fewer_pieces(s.uknot_vec(), s.vknot_vec(), s.degrees()),
            Surface::RevolutedCurve(turned) => {
                let profile = turned.entity().entity_curve();
                let (t0, t1) = profile.range_tuple();
                turn = Some(std::f64::consts::TAU);
                tips = [
                    turned.entity().is_front_fixed().then_some(t0),
                    turned.entity().is_back_fixed().then_some(t1),
                ];
                if !matches!(profile, Curve::Line(_)) {
                    x = (t0, t1);
                }
                (!turned.orientation(), knots_of(profile).into_iter().map(|knot| knot.0).collect())
            }
        };
        // truck gives planes, which go on without end, a range too.
        let spline = matches!(surface, Surface::BSplineSurface(_) | Surface::NurbsSurface(_));
        if let (true, (Some(u), Some(v))) = (spline, surface.try_range_tuple()) {
            (x, y) = if swapped { (v, u) } else { (u, v) };
        }
        // An edge that lies a little off the surface can have its place just outside.
        let widened = |(low, high): (f64, f64)| {
            let more = if low.is_finite() && high.is_finite() { 1e-3 * (high - low) } else { 0.0 };
            (low - more, high + more)
        };
        let (x, y) = (widened(x), widened(y));
        let bounds = (DVec2::new(x.0, y.0), DVec2::new(x.1, y.1));
        Self { surface, scale, swapped, turn, tips, bounds, start: 0.0, stops }
    }

    fn uv(&self, at: DVec2) -> (f64, f64) {
        if self.swapped { (at.y, at.x) } else { (at.x, at.y) }
    }

    fn point(&self, at: DVec2) -> DVec3 {
        let (u, v) = self.uv(at);
        dv(self.surface.subs(u, v))
    }

    /// The derivatives in x and y.
    fn slopes(&self, at: DVec2) -> (DVec3, DVec3) {
        let (u, v) = self.uv(at);
        let (du, dv) = (dvec(self.surface.uder(u, v)), dvec(self.surface.vder(u, v)));
        if self.swapped { (dv, du) } else { (du, dv) }
    }

    /// The second derivatives in x, in x and y, and in y.
    fn bends(&self, at: DVec2) -> [DVec3; 3] {
        let (u, v) = self.uv(at);
        let (uu, vv) = (dvec(self.surface.uuder(u, v)), dvec(self.surface.vvder(u, v)));
        let uv = dvec(self.surface.uvder(u, v));
        if self.swapped { [vv, uv, uu] } else { [uu, uv, vv] }
    }

    /// 1, or -1 where a loop counter-clockwise in the surface's parameters is clockwise in (x, y).
    fn sense(&self) -> f64 {
        if self.swapped { -1.0 } else { 1.0 }
    }

    /// `at` moved by whole turns to the one nearest to `near`.
    fn nearest_turn(&self, at: DVec2, near: DVec2) -> DVec2 {
        let turns = self.turn.map_or(0.0, |turn| ((near.y - at.y) / turn).round() * turn);
        DVec2::new(at.x, at.y + turns)
    }

    /// The place whose point is nearest to `p`, going on from `at`.
    fn find_from(&self, p: DVec3, mut at: DVec2) -> Option<DVec2> {
        for _ in 0..12 {
            let next = at + self.step_towards(p - self.point(at), at)?;
            let next = next.clamp(self.bounds.0, self.bounds.1);
            let step = next - at;
            at = next;
            let (sx, sy) = self.slopes(at);
            if (sx * step.x).length() + (sy * step.y).length() <= 1e-12 * self.scale.size {
                return Some(at);
            }
        }
        None
    }

    /// The place whose point is nearest to `p`, and how far `p` is from it. It is looked for near
    /// `near` first, and elsewhere only if `p` is more than `far` from the surface there.
    fn find(&self, p: DVec3, near: Option<DVec2>, far: f64) -> Option<(DVec2, f64)> {
        let measured = |at: DVec2| (at, self.point(at).distance(p));
        let search = |hint: Option<DVec2>| {
            let hint = hint.map(|at| self.uv(at));
            let (u, v) = search_nearest_parameter(self.surface, Point3::new(p.x, p.y, p.z), hint, 100)?;
            let found = if self.swapped { DVec2::new(v, u) } else { DVec2::new(u, v) };
            let found = measured(found.clamp(self.bounds.0, self.bounds.1));
            // The search stops within 1e-6 of the place.
            let closer = self.find_from(p, found.0).map(measured).filter(|closer| closer.1 <= found.1);
            Some(closer.unwrap_or(found))
        };
        // Newton's steps can leave a spline surface at its rim and not come back.
        let within = || {
            let hint = near.map(|near| self.uv(near));
            let (u, v) = nearest_within_rim(self.surface, Point3::new(p.x, p.y, p.z), hint)?;
            Some(measured(if self.swapped { DVec2::new(v, u) } else { DVec2::new(u, v) }))
        };
        let near_enough = |found: &(DVec2, f64)| found.1 <= far;
        let (at, off) = near
            // The angle around an axis is known without going on from anywhere.
            .filter(|_| self.turn.is_none())
            .and_then(|near| self.find_from(p, near))
            .map(measured)
            .filter(near_enough)
            .or_else(|| within().filter(near_enough))
            .or_else(|| search(near).filter(near_enough))
            .or_else(|| {
                let found = [near.and_then(|near| search(Some(near))), search(None), within()];
                found.into_iter().flatten().min_by(|a, b| a.1.total_cmp(&b.1))
            })?;
        Some((near.map_or(at, |near| self.nearest_turn(at, near)), off))
    }

    /// The step in (x, y) that moves the surface's point by `by`, as near as it can.
    fn step_towards(&self, by: DVec3, at: DVec2) -> Option<DVec2> {
        let (sx, sy) = self.slopes(at);
        solve([sx.length_squared(), sx.dot(sy), sy.length_squared()], DVec2::new(sx.dot(by), sy.dot(by)))
    }

    /// The sums per area of (x, y).
    fn density(&self, at: DVec2) -> Sums {
        let (sx, sy) = self.slopes(at);
        let normal = if self.swapped { sy.cross(sx) } else { sx.cross(sy) };
        let p = self.point(at) - self.scale.middle;
        Sums { area: normal.length(), volume: p.dot(normal) / 3.0, moment: p * p * normal * 0.5 }
    }

    /// The sums from `a` to `b` in x, along the line at `y`.
    fn piece(&self, (a, b): (f64, f64), y: f64) -> Sums {
        let mut out = Sums::default();
        for (part, weight) in GAUSS5 {
            out.add(self.density(DVec2::new(a + (b - a) * part, y)), weight * (b - a));
        }
        out
    }

    /// The sums from the start to `at`, along x.
    fn across(&self, at: DVec2) -> Sums {
        let (from, to) = (self.start.min(at.x), self.start.max(at.x));
        let mut out = Sums::default();
        let mut last = from;
        let first = self.stops.partition_point(|&stop| stop <= from);
        for &stop in self.stops[first..].iter().take_while(|&&stop| stop < to).chain([&to]) {
            out.add(self.piece((last, stop), at.y), 1.0);
            last = stop;
        }
        if at.x < self.start { out.times(-1.0) } else { out }
    }

    /// Starts the integrals along x at `start`, in pieces short enough for a face within `reach`.
    fn start_at(&mut self, start: f64, (low, high): (DVec2, DVec2)) {
        self.start = start;
        let mut waiting: Vec<(f64, f64, usize)> = Vec::new();
        let mut last = low.x;
        for stop in self.stops.iter().copied().filter(|&x| x > low.x && x < high.x).chain([high.x]) {
            waiting.push((last, stop, MAX_HALVINGS));
            last = stop;
        }
        let width = high.y - low.y;
        let close = self.scale.close / width.max(1e-12);
        let mut stops = Vec::new();
        while let Some((a, b, halvings)) = waiting.pop() {
            let middle = 0.5 * (a + b);
            let settled = halvings == 0
                || (0..TRIES).all(|i| {
                    let y = low.y + width * (i as f64 + 0.5) / TRIES as f64;
                    let mut halves = self.piece((a, middle), y);
                    halves.add(self.piece((middle, b), y), 1.0);
                    halves.off(&self.piece((a, b), y), self.scale.size) <= close
                });
            if settled {
                stops.push(b);
            } else {
                waiting.extend([(a, middle, halvings - 1), (middle, b, halvings - 1)]);
            }
        }
        stops.sort_by(f64::total_cmp);
        self.stops = stops;
    }

    /// The sums over the whole surface.
    fn whole(&mut self) -> Option<Sums> {
        let (Some(u), Some(v)) = self.surface.try_range_tuple() else {
            return None;
        };
        let (x, y) = if self.swapped { (v, u) } else { (u, v) };
        let corners = [(x.0, y.0), (x.1, y.0), (x.1, y.1), (x.0, y.1)].map(DVec2::from);
        self.start_at(x.0, (corners[0], corners[2]));
        let mut out = Sums::default();
        for i in 0..4 {
            out.add(Path::Straight(corners[i], corners[(i + 1) % 4]).sums(self), 1.0);
        }
        Some(out.times(self.sense()))
    }
}

/// A part of a face's outline in (x, y).
enum Path {
    Edge(EdgePath),
    /// Between the ends of two edges: along the tip of a surface, or over a gap in a file.
    Straight(DVec2, DVec2),
}

impl Path {
    /// Places along it that tell how far it reaches.
    fn reach(&self) -> Vec<DVec2> {
        match self {
            Self::Edge(path) => path.pieces.iter().map(|piece| piece.near).chain([path.to]).collect(),
            Self::Straight(from, to) => vec![*from, *to],
        }
    }

    /// Its part of the integral around the face.
    fn sums(&self, sheet: &Sheet) -> Sums {
        match self {
            Self::Edge(path) => {
                let mut out = Sums::default();
                for piece in &path.pieces {
                    let at = |s: f64| path.sums_at(sheet, s, piece).unwrap_or(NOT_FOUND);
                    out.add(integral(&at, piece.span, sheet.scale), 1.0);
                }
                out
            }
            &Self::Straight(from, to) => {
                let step = to - from;
                if step.y == 0.0 {
                    return Sums::default();
                }
                let at = |s: f64| sheet.across(from + step * s).times(step.y * sheet.sense());
                integral(&at, (0.0, 1.0), sheet.scale)
            }
        }
    }
}

/// Sums that make the face count as one that can't be measured.
const NOT_FOUND: Sums = Sums { area: f64::NAN, volume: f64::NAN, moment: DVec3::NAN };

/// An edge of a face's outline, followed from 0 to 1 the way the outline runs.
struct EdgePath {
    curve: Curve,
    forward: bool,
    from: DVec2,
    to: DVec2,
    pieces: Vec<Piece>,
    length: f64,
}

/// A part of an edge.
struct Piece {
    span: (f64, f64),
    /// The place on the surface where it starts.
    near: DVec2,
    /// How far from the surface the edge can be expected to be along it.
    far: f64,
}

impl EdgePath {
    /// `last` is the place where the edge before it ended.
    fn new(sheet: &Sheet, curve: Curve, forward: bool, last: Option<DVec2>) -> Option<Self> {
        let (t0, t1) = curve.range_tuple();
        let mut stops: Vec<f64> = first_stops(&curve).iter().map(|t| (t - t0) / (t1 - t0)).collect();
        if !forward {
            stops = stops.into_iter().rev().map(|s| 1.0 - s).collect();
        }
        let mut path = Self { curve, forward, from: DVec2::ZERO, to: DVec2::ZERO, pieces: Vec::new(), length: 0.0 };
        let on_it = 1e-6 * sheet.scale.size;
        let ends: Vec<f64> = [0.0].into_iter().chain(stops).chain([1.0]).collect();
        // The middle of the edge is clear of the surface's tips, where any angle will do.
        let middle = ends.len() / 2;
        let mut found = vec![(DVec2::ZERO, 0.0); ends.len()];
        found[middle] = sheet.find(path.point(ends[middle]), last, on_it)?;
        for i in (0..middle).rev() {
            found[i] = sheet.find(path.point(ends[i]), Some(found[i + 1].0), on_it)?;
        }
        for i in middle + 1..ends.len() {
            found[i] = sheet.find(path.point(ends[i]), Some(found[i - 1].0), on_it)?;
        }
        for i in 1..ends.len() {
            path.length += path.point(ends[i - 1]).distance(path.point(ends[i]));
            path.pieces.push(Piece {
                span: (ends[i - 1], ends[i]),
                near: found[i - 1].0,
                far: on_it.max(4.0 * found[i - 1].1.max(found[i].1)),
            });
        }
        path.from = path.end(sheet, 0.0, &path.pieces[0], found[0].0)?;
        path.to = path.end(sheet, 1.0, path.pieces.last()?, found[ends.len() - 1].0)?;
        Some(path)
    }

    fn point(&self, s: f64) -> DVec3 {
        dv(self.curve.subs(self.parameter(s)))
    }

    fn parameter(&self, s: f64) -> f64 {
        let (t0, t1) = self.curve.range_tuple();
        t0 + (t1 - t0) * if self.forward { s } else { 1.0 - s }
    }

    /// The place of an end of the edge. At a tip of the surface the angle is the one that the
    /// edge comes in at.
    fn end(&self, sheet: &Sheet, s: f64, piece: &Piece, at: DVec2) -> Option<DVec2> {
        if sheet.slopes(at).1.length() > 1e-6 * sheet.scale.size {
            return Some(at);
        }
        let into = if s == 0.0 { 1e-3 } else { -1e-3 };
        let mut angles = [0.0; 3];
        for (i, angle) in angles.iter_mut().enumerate() {
            let p = self.point(s + into * (i + 1) as f64);
            *angle = sheet.find(p, Some(piece.near), piece.far)?.0.y;
        }
        Some(DVec2::new(at.x, 3.0 * angles[0] - 3.0 * angles[1] + angles[2]))
    }

    /// What the integral around the face gains per `s`, on `piece` of the edge.
    fn sums_at(&self, sheet: &Sheet, s: f64, piece: &Piece) -> Option<Sums> {
        let (t0, t1) = self.curve.range_tuple();
        let t = self.parameter(s);
        let p = dv(self.curve.subs(t));
        let along = dvec(self.curve.der(t)) * if self.forward { t1 - t0 } else { t0 - t1 };
        let (at, off) = sheet.find(p, Some(piece.near), piece.far)?;
        let (sx, sy) = sheet.slopes(at);
        let gap = p - sheet.point(at);
        // How the nearest point moves along, on a surface that bends under the gap.
        let mut slopes = [sx.length_squared(), sx.dot(sy), sy.length_squared()];
        if off > 1e-9 * sheet.scale.size {
            for (slope, bend) in slopes.iter_mut().zip(sheet.bends(at)) {
                *slope -= bend.dot(gap);
            }
        }
        let step = solve(slopes, DVec2::new(sx.dot(along), sy.dot(along)))?;
        let mut out = sheet.across(at).times(step.y * sheet.sense());
        if off > 1e-9 * sheet.scale.size {
            let normal = if sheet.swapped { sy.cross(sx) } else { sx.cross(sy) }.normalize_or_zero();
            let under = sx * step.x + sy * step.y;
            // The strip from the surface to the edge is linear across: two points are exact.
            for w in [0.5 - 0.5 / 3f64.sqrt(), 0.5 + 0.5 / 3f64.sqrt()] {
                let n = gap.cross(under.lerp(along, w));
                let q = p - gap * (1.0 - w) - sheet.scale.middle;
                out.add(Sums { area: n.dot(normal), volume: q.dot(n) / 3.0, moment: q * q * n * 0.5 }, 0.5);
            }
        }
        Some(out)
    }
}

/// The integral of `at` over `span`, by the Gauss rule on pieces halved until that changes little.
fn integral(at: &dyn Fn(f64) -> Sums, span: (f64, f64), scale: &Scale) -> Sums {
    fn rule(at: &dyn Fn(f64) -> Sums, (a, b): (f64, f64)) -> Sums {
        let mut out = Sums::default();
        for (part, weight) in GAUSS5 {
            out.add(at(a + (b - a) * part), weight * (b - a));
        }
        out
    }
    let mut out = Sums::default();
    let mut waiting = vec![(span, rule(at, span), MAX_HALVINGS)];
    let mut work = 0;
    while let Some(((a, b), whole, halvings)) = waiting.pop() {
        work += 1;
        let middle = 0.5 * (a + b);
        let halves = [(a, middle), (middle, b)].map(|half| (half, rule(at, half)));
        let mut both = halves[0].1;
        both.add(halves[1].1, 1.0);
        if halvings == 0 || work > MAX_WORK || !both.is_finite() || both.off(&whole, scale.size) <= scale.close {
            out.add(both, 1.0);
        } else {
            waiting.extend(halves.map(|(half, sums)| (half, sums, halvings - 1)));
        }
    }
    out
}

/// The solution of the symmetric system `[a, b; b, c]`; `None` where it has none.
fn solve([a, b, c]: [f64; 3], by: DVec2) -> Option<DVec2> {
    let det = a * c - b * b;
    let step = DVec2::new(c * by.x - b * by.y, a * by.y - b * by.x) / det;
    step.is_finite().then_some(step)
}

/// The places inside `knots` where a spline goes over from one polynomial to the next, and whether
/// it can turn or change its speed at once there.
fn inner_knots(knots: &KnotVec, degree: usize) -> Vec<(f64, bool)> {
    let (Some(&first), Some(&last)) = (knots.first(), knots.last()) else {
        return Vec::new();
    };
    let near = 1e-9 * (last - first);
    let inner: Vec<f64> = knots.iter().copied().filter(|t| t - first > near && last - t > near).collect();
    let same = inner.chunk_by(|a, b| b - a <= near);
    same.map(|knot| (knot[0], knot.len() >= degree)).collect()
}

/// [`inner_knots`] of a curve.
fn knots_of(curve: &Curve) -> Vec<(f64, bool)> {
    match curve {
        Curve::Line(_) => Vec::new(),
        Curve::BSplineCurve(c) => inner_knots(c.knot_vec(), c.degree()),
        Curve::NurbsCurve(c) => inner_knots(c.knot_vec(), c.degree()),
        Curve::IntersectionCurve(c) => match c.leader() {
            Leader::Polyline(line) => (1..line.len().saturating_sub(1)).map(|i| (i as f64, true)).collect(),
            Leader::BSpline(c) => inner_knots(c.knot_vec(), c.degree()),
        },
    }
}

/// The places that part an edge into its first pieces: every one where it can turn or change its
/// speed at once, and as many others as make about [`EDGE_PIECES`].
fn first_stops(curve: &Curve) -> Vec<f64> {
    let (t0, t1) = curve.range_tuple();
    let knots = knots_of(curve);
    let every = knots.len().div_ceil(EDGE_PIECES.1).max(1);
    let kept = knots.iter().enumerate().filter(|(i, knot)| knot.1 || i % every == every - 1);
    let mut stops: Vec<f64> = kept.map(|(_, knot)| knot.0).collect();
    let parts = EDGE_PIECES.0.div_ceil(stops.len() + 1);
    let ends: Vec<f64> = [t0].into_iter().chain(stops.iter().copied()).chain([t1]).collect();
    for span in ends.windows(2) {
        stops.extend((1..parts).map(|i| span[0] + (span[1] - span[0]) * i as f64 / parts as f64));
    }
    stops.sort_by(f64::total_cmp);
    stops
}

/// Whether to integrate along v of a spline surface first, and the knots along that parameter:
/// the one that takes fewer points.
fn fewer_pieces(u: &KnotVec, v: &KnotVec, (u_degree, v_degree): (usize, usize)) -> (bool, Vec<f64>) {
    let inner = |knots, degree| inner_knots(knots, degree).into_iter().map(|knot| knot.0).collect();
    let (u, v): (Vec<f64>, Vec<f64>) = (inner(u, u_degree), inner(v, v_degree));
    let swapped = (v.len() + 1) * (v_degree + 1) < (u.len() + 1) * (u_degree + 1);
    (swapped, if swapped { v } else { u })
}

#[cfg(test)]
mod tests {
    use super::*;
    use truck_modeling::BSplineSurface;

    /// The formula of a surface goes on past its edges, and can come back to them: the profile
    /// (u² - 1, u³ - u) of this one is at the same point for u = 1, its edge, and u = -1.
    #[test]
    fn places_stay_on_the_patch() {
        let (low, high) = (-0.4, 1.0);
        // The control points of the cubic from `low` to `high`.
        let row = |[a, b, c]: [f64; 3]| {
            let (x, y) = ((a * b + b * c + c * a) / 3.0 - 1.0, a * b * c - (a + b + c) / 3.0);
            vec![Point3::new(x, y, 0.0), Point3::new(x, y, 3.0)]
        };
        let points = [[low; 3], [low, low, high], [low, high, high], [high; 3]].map(row).to_vec();
        let knots = KnotVec::from([[low; 4], [high; 4]].concat());
        let knots = (knots, KnotVec::bezier_knot(1));
        let surface = Surface::BSplineSurface(BSplineSurface::new(knots, points));
        let scale = Scale { middle: DVec3::ZERO, size: 3.0, close: 1e-10 };
        let sheet = Sheet::new(&surface, &scale);
        let p = DVec3::new(0.0, 0.0, 1.2);
        for i in 0..=20 {
            let (u, v) = (low + (high - low) * i as f64 / 20.0, 0.4);
            let near = if sheet.swapped { DVec2::new(v, u) } else { DVec2::new(u, v) };
            let (at, off) = sheet.find(p, Some(near), 1e-6).unwrap();
            let (found, _) = sheet.uv(at);
            assert!(off < 1e-9 && (found - 1.0).abs() < 1e-6, "from {u}: {found}, {off} off");
        }
    }
}
