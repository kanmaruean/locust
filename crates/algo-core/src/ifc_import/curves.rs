//! Points, placements and curves of an IFC file, in millimetres. Curves come out as points close
//! enough together for the import's tolerance, each with the curve parameter it stands at, by
//! which other entities trim them.

use std::f64::consts::{PI, TAU};

use glam::{DMat4, DVec2, DVec3, DVec4};

use super::file::{Arg, Entity};
use super::{MAX_DEPTH, Reader, Res};

/// Points closer than this, in mm, are one point.
pub(super) const SAME: f64 = 1e-4;
/// Parts of a curve that end closer to each other than this are meant to meet.
const MEETS: f64 = 1e-2;
/// Fewest and most pieces a full turn is cut into.
const TURN: std::ops::RangeInclusive<f64> = 16.0..=240.0;
/// Most times a piece between two knots of a spline is halved.
const MAX_HALVINGS: usize = 7;

/// A curve as points and the parameters they stand at.
#[derive(Debug, Clone, Default)]
pub(super) struct Path {
    pub points: Vec<DVec3>,
    pub params: Vec<f64>,
}

impl Path {
    /// A polyline, which goes one parameter up at each corner.
    fn polyline(points: Vec<DVec3>) -> Self {
        let params = (0..points.len()).map(|i| i as f64).collect();
        Self { points, params }
    }

    fn reversed(mut self) -> Self {
        self.points.reverse();
        let (first, last) = self.span();
        self.params = self.params.iter().rev().map(|t| first + last - t).collect();
        self
    }

    pub fn span(&self) -> (f64, f64) {
        (
            self.params.first().copied().unwrap_or(0.0),
            self.params.last().copied().unwrap_or(0.0),
        )
    }

    /// Go on along `next`, which starts where this path ends.
    fn join(&mut self, next: Path) {
        let shift = self.span().1 - next.span().0;
        let repeats = self
            .points
            .last()
            .zip(next.points.first())
            .is_some_and(|(a, b)| a.distance(*b) < MEETS);
        let skip = usize::from(repeats);
        self.points.extend(next.points.into_iter().skip(skip));
        self.params
            .extend(next.params.into_iter().skip(skip).map(|t| t + shift));
    }

    /// The part between two parameters; an end not given, or past the path's own, stays.
    pub fn between(mut self, from: Option<f64>, to: Option<f64>) -> Res<Self> {
        let (first, last) = self.span();
        let small = 1e-9 * (last - first).abs().max(1.0);
        let (from, to) = (
            from.unwrap_or(first).max(first),
            to.unwrap_or(last).min(last),
        );
        if from - first <= small && last - to <= small {
            return Ok(self);
        }
        if to - from <= small {
            return Err("a curve is trimmed to nothing".into());
        }
        let at = |t: f64| {
            let i = self
                .params
                .partition_point(|&p| p < t)
                .clamp(1, self.params.len() - 1);
            let (a, b) = (self.params[i - 1], self.params[i]);
            self.points[i - 1].lerp(self.points[i], if b > a { (t - a) / (b - a) } else { 0.0 })
        };
        let ends = (at(from), at(to));
        let inside = self
            .params
            .iter()
            .zip(&self.points)
            .filter(|&(&t, _)| t > from + small && t < to - small);
        let (params, points): (Vec<f64>, Vec<DVec3>) = inside.map(|(&t, &p)| (t, p)).unzip();
        self.params = [vec![from], params, vec![to]].concat();
        self.points = [vec![ends.0], points, vec![ends.1]].concat();
        Ok(self)
    }

    /// The part that a swept solid's start and end parameters name. Programs count them in more
    /// ways than one: nought to one and a span as long as the path's own mean the whole path, and
    /// so does an end past the path's own.
    pub fn swept(self, from: Option<f64>, to: Option<f64>) -> Res<Self> {
        let (first, last) = self.span();
        let given = from.zip(to);
        let whole = given.is_some_and(|(from, to)| {
            (from, to) == (0.0, 1.0) || (to - from - (last - first)).abs() <= 1e-6 * (last - first)
        });
        if whole {
            Ok(self)
        } else {
            self.between(from, to)
        }
    }

    /// The part a trimmed curve keeps of this one; an end past the path's own is a length along
    /// it, in the file's unit of `mm`.
    fn trimmed(mut self, from: f64, to: f64, mm: f64) -> Res<Self> {
        let mut lengths = vec![0.0];
        for w in self.points.windows(2) {
            lengths.push(lengths[lengths.len() - 1] + w[0].distance(w[1]) / mm);
        }
        if to > self.span().1 * 1.001 && to <= lengths[lengths.len() - 1] * 1.001 {
            self.params = lengths;
        }
        self.between(Some(from), Some(to))
    }

    /// The parameter of the place on the path nearest to `p`.
    pub fn nearest(&self, p: DVec3) -> f64 {
        let mut best = (f64::INFINITY, 0.0);
        for (ends, params) in self.points.windows(2).zip(self.params.windows(2)) {
            let along = ends[1] - ends[0];
            let t = ((p - ends[0]).dot(along) / along.length_squared().max(1e-30)).clamp(0.0, 1.0);
            let far = p.distance(ends[0] + along * t);
            if far < best.0 {
                best = (far, params[0] + (params[1] - params[0]) * t);
            }
        }
        best.1
    }

    /// True when the path ends where it starts.
    pub fn is_closed(&self) -> bool {
        self.points.len() > 2
            && self.points[0].distance(self.points[self.points.len() - 1])
                < SAME.max(1e-9 * self.reach())
    }

    fn reach(&self) -> f64 {
        self.points
            .iter()
            .fold(0.0, |far, p| far.max(p.abs().max_element()))
    }
}

/// `m` moved to the frame with axes `x`, `y`, `z` at `origin`.
fn frame(x: DVec3, y: DVec3, z: DVec3, origin: DVec3) -> DMat4 {
    DMat4::from_cols(
        x.extend(0.0),
        y.extend(0.0),
        z.extend(0.0),
        origin.extend(1.0),
    )
}

/// The unit direction nearest to `v` that is square to the unit direction `z`.
fn square_to(z: DVec3, v: DVec3) -> Option<DVec3> {
    let flat = v - z * v.dot(z);
    (flat.length() > 1e-9 * v.length()).then(|| flat.normalize())
}

fn first_axis(z: DVec3, given: Option<DVec3>) -> DVec3 {
    given
        .and_then(|x| square_to(z, x))
        .or_else(|| square_to(z, DVec3::X))
        .or_else(|| square_to(z, DVec3::Y))
        .expect("one of two axes is off any direction")
}

impl Reader<'_> {
    /// Coordinates in the file's own unit, with nought for those a flat point leaves out.
    fn triple(values: &[f64]) -> Option<DVec3> {
        let p = DVec3::new(
            *values.first()?,
            *values.get(1).unwrap_or(&0.0),
            *values.get(2).unwrap_or(&0.0),
        );
        p.is_finite().then_some(p)
    }

    pub fn point(&self, id: u64) -> Res<DVec3> {
        let e = self.file.get(id)?;
        match e.kind {
            "IFCCARTESIANPOINT" => {
                let p = Self::triple(&e.arg(0).numbers())
                    .ok_or_else(|| format!("point #{id} could not be read"))?;
                Ok(p * self.mm)
            }
            other => Err(self.unread(other)),
        }
    }

    /// The points of an `IfcCartesianPointList2D` or `3D`.
    pub fn point_list(&self, id: u64) -> Res<Vec<DVec3>> {
        let e = self.file.get(id)?;
        let read = |p: &Arg| Self::triple(&p.numbers()).map(|p| p * self.mm);
        e.arg(0)
            .as_list()
            .iter()
            .map(read)
            .collect::<Option<_>>()
            .ok_or_else(|| format!("point list #{id} could not be read"))
    }

    pub fn direction(&self, id: u64) -> Option<DVec3> {
        let e = self
            .file
            .get(id)
            .ok()
            .filter(|e| e.kind == "IFCDIRECTION")?;
        Self::triple(&e.arg(0).numbers())?.try_normalize()
    }

    /// An `IfcAxis2Placement3D` or `2D`: from its own coordinates to those it stands in.
    pub fn axes(&self, id: u64) -> Res<DMat4> {
        let e = self.file.get(id)?;
        let axis = |i: usize| e.link(i).and_then(|d| self.direction(d));
        match e.kind {
            "IFCAXIS2PLACEMENT3D" => {
                let z = axis(1).unwrap_or(DVec3::Z);
                let x = first_axis(z, axis(2));
                Ok(frame(x, z.cross(x), z, self.point(e.need(0)?)?))
            }
            "IFCAXIS2PLACEMENT2D" => {
                let x = first_axis(DVec3::Z, axis(1));
                Ok(frame(
                    x,
                    DVec3::Z.cross(x),
                    DVec3::Z,
                    self.point(e.need(0)?)?,
                ))
            }
            other => Err(self.unread(other)),
        }
    }

    /// The placement an argument points to, or none at all.
    pub fn axes_or_none(&self, e: &Entity, i: usize) -> Res<DMat4> {
        e.link(i).map_or(Ok(DMat4::IDENTITY), |id| self.axes(id))
    }

    /// An `IfcCartesianTransformationOperator` of any kind: turned, scaled and maybe mirrored.
    pub fn transformation(&self, id: u64) -> Res<DMat4> {
        let e = self.file.get(id)?;
        let axis = |i: usize| e.link(i).and_then(|d| self.direction(d));
        let scale = |i: usize, default: f64| {
            e.number(i)
                .filter(|s| s.is_finite() && *s != 0.0)
                .unwrap_or(default)
        };
        let origin = self.point(e.need(2)?)?;
        let s = scale(3, 1.0);
        let (x, y, z, scales) = match e.kind {
            "IFCCARTESIANTRANSFORMATIONOPERATOR3D"
            | "IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM" => {
                let z = axis(4).unwrap_or(DVec3::Z);
                let x = first_axis(z, axis(0));
                let y = z.cross(x);
                // A second axis that points the other way makes the copy a mirror image.
                let y = if axis(1).is_some_and(|given| given.dot(y) < 0.0) {
                    -y
                } else {
                    y
                };
                (x, y, z, DVec3::new(s, scale(5, s), scale(6, s)))
            }
            "IFCCARTESIANTRANSFORMATIONOPERATOR2D"
            | "IFCCARTESIANTRANSFORMATIONOPERATOR2DNONUNIFORM" => {
                let x = match (axis(0), axis(1)) {
                    (Some(x), _) => first_axis(DVec3::Z, Some(x)),
                    (None, Some(y)) => first_axis(DVec3::Z, Some(y.cross(DVec3::Z))),
                    (None, None) => DVec3::X,
                };
                let y = DVec3::Z.cross(x);
                let y = if axis(1).is_some_and(|given| given.dot(y) < 0.0) {
                    -y
                } else {
                    y
                };
                (x, y, DVec3::Z, DVec3::new(s, scale(4, s), 1.0))
            }
            other => return Err(self.unread(other)),
        };
        Ok(frame(x * scales.x, y * scales.y, z * scales.z, origin))
    }

    /// How many pieces to cut `sweep` radians of a circle into so that they stay within the
    /// tolerance. Whole turns get a multiple of four, which keeps the circle's full width.
    pub fn arc_pieces(&self, radius: f64, sweep: f64) -> usize {
        let step = 2.0 * (1.0 - self.tolerance / radius).clamp(-1.0, 1.0).acos();
        let turn = (TAU / step.max(1e-9)).clamp(*TURN.start(), *TURN.end());
        let share = (sweep.abs() / TAU).min(1.0);
        if share > 1.0 - 1e-9 {
            (turn / 4.0).ceil() as usize * 4
        } else {
            ((turn * share - 1e-9).ceil() as usize).max(2)
        }
    }

    pub fn curve(&self, id: u64) -> Res<Path> {
        let _deeper = self.deeper()?;
        let e = self.file.get(id)?;
        match e.kind {
            "IFCPOLYLINE" => {
                let points = e
                    .refs(0)
                    .into_iter()
                    .map(|p| self.point(p))
                    .collect::<Res<Vec<_>>>()?;
                Ok(Path::polyline(points))
            }
            "IFCINDEXEDPOLYCURVE" => self.indexed_curve(&e),
            "IFCCOMPOSITECURVE"
            | "IFC2DCOMPOSITECURVE"
            | "IFCCOMPOSITECURVEONSURFACE"
            | "IFCBOUNDARYCURVE"
            | "IFCOUTERBOUNDARYCURVE" => {
                let mut path = Path::default();
                for id in e.refs(0) {
                    let segment = self.file.get(id)?;
                    if !matches!(
                        segment.kind,
                        "IFCCOMPOSITECURVESEGMENT" | "IFCREPARAMETRISEDCOMPOSITECURVESEGMENT"
                    ) {
                        return Err(self.unread(segment.kind));
                    }
                    let part = self.curve(segment.need(2)?)?;
                    path.join(if segment.flag(1, true) {
                        part
                    } else {
                        part.reversed()
                    });
                }
                Ok(path)
            }
            "IFCTRIMMEDCURVE" => self.trimmed_curve(&e),
            "IFCCIRCLE" | "IFCELLIPSE" => Ok(self.conic(&e, 0.0, TAU)?),
            "IFCSURFACECURVE" | "IFCSEAMCURVE" | "IFCINTERSECTIONCURVE" => self.curve(e.need(0)?),
            "IFCBSPLINECURVEWITHKNOTS" | "IFCRATIONALBSPLINECURVEWITHKNOTS" => {
                let spline = self.spline(&e)?;
                let (from, to) = spline.range();
                Ok(spline.path(from, to, self.tolerance))
            }
            other => Err(self.unread(other)),
        }
    }

    /// An `IfcCircle` or `IfcEllipse` from one angle (in radians) to another, with the angles in
    /// the file's unit as parameters.
    fn conic(&self, e: &Entity, from: f64, to: f64) -> Res<Path> {
        let place = self.axes(e.need(0)?)?;
        let a = e.need_number(1)? * self.mm;
        let b = if e.kind == "IFCELLIPSE" {
            e.need_number(2)? * self.mm
        } else {
            a
        };
        if a <= 0.0 || b <= 0.0 {
            return Err(format!("{} #{} has no size", e.kind, e.id));
        }
        let n = self.arc_pieces(a.max(b), to - from);
        let angle = |i: usize| from + (to - from) * i as f64 / n as f64;
        let mut points: Vec<DVec3> = (0..=n)
            .map(|i| angle(i).sin_cos())
            .map(|(s, c)| place.transform_point3(DVec3::new(a * c, b * s, 0.0)))
            .collect();
        if (to - from).abs() > TAU - 1e-9 {
            points[n] = points[0];
        }
        let first = from.min(to);
        Ok(Path {
            points,
            params: (0..=n)
                .map(|i| (first + (angle(i) - from).abs()) / self.radians)
                .collect(),
        })
    }

    /// An `IfcTrimmedCurve`, whose own parameters start at nought.
    fn trimmed_curve(&self, e: &Entity) -> Res<Path> {
        let mut path = self.trimmed(e)?;
        let first = path.span().0;
        path.params.iter_mut().for_each(|t| *t -= first);
        Ok(path)
    }

    fn trimmed(&self, e: &Entity) -> Res<Path> {
        let basis = self.file.get(e.need(0)?)?;
        let (mut points, mut params) = ([None; 2], [None; 2]);
        for (k, i) in [1, 2].into_iter().enumerate() {
            for trim in e.arg(i).as_list() {
                match trim {
                    Arg::Ref(p) => points[k] = Some(self.point(*p)?),
                    other => params[k] = other.as_number(),
                }
            }
        }
        let forward = e.flag(3, true);
        let ends = points[0]
            .zip(points[1])
            .filter(|(a, b)| a.distance(*b) > SAME);
        let angles = params[0].zip(params[1]);
        let missing = || format!("a trimmed curve (#{}) has no ends", e.id);
        match basis.kind {
            "IFCLINE" => {
                let (a, b) = match (ends, angles) {
                    (Some(ends), _) => ends,
                    (None, Some((from, to))) => {
                        let start = self.point(basis.need(0)?)?;
                        let along = self.vector(basis.need(1)?)?;
                        (start + along * from, start + along * to)
                    }
                    _ => return Err(missing()),
                };
                let length = angles.map_or(a.distance(b), |(from, to)| (to - from).abs());
                Ok(Path {
                    points: vec![a, b],
                    params: vec![0.0, length],
                })
            }
            "IFCCIRCLE" | "IFCELLIPSE" => {
                // The points say where an arc ends even where a file mixes degrees and radians.
                let (from, to) = match (ends, angles) {
                    (Some((a, b)), _) => (self.angle_on(&basis, a)?, self.angle_on(&basis, b)?),
                    (None, Some((from, to))) => (from * self.radians, to * self.radians),
                    _ => return Err(missing()),
                };
                let mut sweep = if forward { to - from } else { from - to }.rem_euclid(TAU);
                if !(1e-9..=TAU - 1e-9).contains(&sweep) {
                    sweep = TAU;
                }
                self.conic(
                    &basis,
                    from,
                    if forward { from + sweep } else { from - sweep },
                )
            }
            "IFCBSPLINECURVEWITHKNOTS" | "IFCRATIONALBSPLINECURVEWITHKNOTS" if angles.is_some() => {
                let spline = self.spline(&basis)?;
                let (from, to) = angles.expect("just checked");
                let path = spline.path(from.min(to), from.max(to), self.tolerance);
                Ok(if from <= to { path } else { path.reversed() })
            }
            _ => {
                let path = self.curve(basis.id)?;
                let (from, to) = match (points[0].zip(points[1]), angles) {
                    (_, Some(params)) => params,
                    (Some((a, b)), None) => (path.nearest(a), path.nearest(b)),
                    _ => return Err(missing()),
                };
                let part = path.trimmed(from.min(to), from.max(to), self.mm)?;
                Ok(if from <= to { part } else { part.reversed() })
            }
        }
    }

    /// The points of an edge of a face, from its first vertex to its second.
    pub fn edge_points(&self, id: u64) -> Res<Vec<DVec3>> {
        let e = self.file.get(id)?;
        let vertex = |i: usize| -> Res<DVec3> { self.point(self.file.get(e.need(i)?)?.need(0)?) };
        let (a, b) = (vertex(0)?, vertex(1)?);
        if e.kind != "IFCEDGECURVE" {
            return Ok(vec![a, b]);
        }
        let mut same = e.flag(3, true);
        let mut curve = self.file.get(e.need(2)?)?;
        // An edge ends at its vertices, so what trims its curve says nothing new.
        let mut steps = 0;
        while matches!(
            curve.kind,
            "IFCTRIMMEDCURVE" | "IFCSURFACECURVE" | "IFCSEAMCURVE" | "IFCINTERSECTIONCURVE"
        ) {
            steps += 1;
            if steps > MAX_DEPTH {
                return Err("curves are nested in a circle".into());
            }
            same ^= curve.kind == "IFCTRIMMEDCURVE" && !curve.flag(3, true);
            curve = self.file.get(curve.need(0)?)?;
        }
        let around = a.distance(b) < SAME;
        let mut points = match curve.kind {
            "IFCLINE" => return Ok(vec![a, b]),
            "IFCCIRCLE" | "IFCELLIPSE" => {
                let (from, to) = (self.angle_on(&curve, a)?, self.angle_on(&curve, b)?);
                let sweep = if around {
                    TAU
                } else {
                    if same { to - from } else { from - to }.rem_euclid(TAU)
                };
                let path =
                    self.conic(&curve, from, if same { from + sweep } else { from - sweep })?;
                path.points
            }
            _ => {
                let mut path = self.curve(curve.id)?;
                if !same {
                    path = path.reversed();
                }
                let (from, to) = (path.nearest(a), path.nearest(b));
                let (first, last) = path.span();
                let small = 1e-6 * (last - first);
                if path.is_closed() && (around || to <= from + small) {
                    // Past the place where the curve closes.
                    let mut out = Path::default();
                    for (from, to) in [(from, last), (first, to)] {
                        if to - from > small {
                            out.join(path.clone().between(Some(from), Some(to))?);
                        }
                    }
                    out.points
                } else if to - from > small {
                    path.between(Some(from), Some(to))?.points
                } else {
                    vec![a, b]
                }
            }
        };
        let last = points.len() - 1;
        (points[0], points[last]) = (a, b);
        Ok(points)
    }

    /// The angle at which a point stands on a circle or ellipse.
    fn angle_on(&self, conic: &Entity, p: DVec3) -> Res<f64> {
        let p = self.axes(conic.need(0)?)?.inverse().transform_point3(p);
        let rx = conic.need_number(1)?;
        let ry = conic
            .number(2)
            .filter(|_| conic.kind == "IFCELLIPSE")
            .unwrap_or(rx);
        Ok((p.y / ry).atan2(p.x / rx))
    }

    pub fn vector(&self, id: u64) -> Res<DVec3> {
        let e = self.file.get(id)?;
        let along = self
            .direction(e.need(0)?)
            .ok_or_else(|| format!("vector #{id} has no direction"))?;
        Ok(along * e.need_number(1)? * self.mm)
    }

    fn indexed_curve(&self, e: &Entity) -> Res<Path> {
        let points = self.point_list(e.need(0)?)?;
        let segments = e.arg(1).as_list();
        if segments.is_empty() {
            return Ok(Path::polyline(points));
        }
        let mut path = Path::default();
        for segment in segments {
            let Arg::Typed(kind, args) = segment else {
                continue;
            };
            let corners: Vec<DVec3> = args
                .first()
                .map(Arg::numbers)
                .unwrap_or_default()
                .into_iter()
                .map(|i| {
                    (i >= 1.0)
                        .then(|| points.get(i as usize - 1).copied())
                        .flatten()
                })
                .collect::<Option<_>>()
                .ok_or_else(|| format!("curve #{} points past its list of points", e.id))?;
            path.join(match (*kind, corners.as_slice()) {
                ("IFCARCINDEX", &[a, b, c]) => {
                    // An arc goes up by its angle, in the file's unit.
                    let (points, angle) = self.arc_through(a, b, c);
                    let step = angle / self.radians / (points.len() - 1) as f64;
                    Path {
                        params: (0..points.len()).map(|i| i as f64 * step).collect(),
                        points,
                    }
                }
                _ => Path::polyline(corners),
            });
        }
        Ok(path)
    }

    /// Points of the arc from `a` through `b` to `c`, and its angle; straight lines where the three
    /// are in line.
    fn arc_through(&self, a: DVec3, b: DVec3, c: DVec3) -> (Vec<DVec3>, f64) {
        let (u, v) = (b - a, c - a);
        let normal = u.cross(v);
        let Some(axis) = normal
            .try_normalize()
            .filter(|_| normal.length() > 1e-9 * u.length() * v.length())
        else {
            return (vec![a, b, c], self.radians);
        };
        let center = a
            + (normal.cross(u) * v.length_squared() + v.cross(normal) * u.length_squared())
                / (2.0 * normal.length_squared());
        let (x, radius) = ((a - center).normalize(), a.distance(center));
        let y = axis.cross(x);
        // The arc turns about `axis` from `a`, past `b`, on to `c`.
        let end = (c - center)
            .dot(y)
            .atan2((c - center).dot(x))
            .rem_euclid(TAU);
        let n = self.arc_pieces(radius, end);
        let mut points: Vec<DVec3> = (0..=n)
            .map(|i| (end * i as f64 / n as f64).sin_cos())
            .map(|(sin, cos)| center + (x * cos + y * sin) * radius)
            .collect();
        (points[0], points[n]) = (a, c);
        (points, end)
    }

    pub fn spline(&self, e: &Entity) -> Res<Spline> {
        let bad = || format!("spline #{} could not be read", e.id);
        let degree = e
            .number(0)
            .filter(|d| (1.0..=25.0).contains(d))
            .ok_or_else(bad)? as usize;
        let poles = e
            .refs(1)
            .into_iter()
            .map(|p| self.point(p))
            .collect::<Res<Vec<_>>>()?;
        let knots = knot_list(&e.arg(6).numbers(), &e.arg(5).numbers());
        let weights = if e.kind == "IFCRATIONALBSPLINECURVEWITHKNOTS" {
            e.arg(8).numbers()
        } else {
            vec![1.0; poles.len()]
        };
        let rising = knots.windows(2).all(|k| k[0] <= k[1]);
        if poles.len() <= degree
            || knots.len() != poles.len() + degree + 1
            || weights.len() != poles.len()
            || !rising
        {
            return Err(bad());
        }
        let poles = poles
            .iter()
            .zip(&weights)
            .map(|(p, w)| (*p * *w).extend(*w))
            .collect();
        Ok(Spline {
            degree,
            knots,
            poles,
        })
    }
}

/// A B-spline curve; poles hold their coordinates times their weight, and the weight.
pub(super) struct Spline {
    degree: usize,
    knots: Vec<f64>,
    poles: Vec<DVec4>,
}

/// The place at `t` of a spline with these knots, whose pole `i` is `pole(i)` of `count`.
pub(super) fn de_boor(
    degree: usize,
    knots: &[f64],
    count: usize,
    pole: impl Fn(usize) -> DVec4,
    t: f64,
) -> DVec4 {
    let k = knots
        .partition_point(|&knot| knot <= t)
        .clamp(degree + 1, count)
        - 1;
    let mut d: Vec<DVec4> = (k - degree..=k).map(pole).collect();
    for r in 1..=degree {
        for j in (r..=degree).rev() {
            let (a, b) = (knots[j + k - degree], knots[j + 1 + k - r]);
            let s = if b > a { (t - a) / (b - a) } else { 0.0 };
            d[j] = d[j - 1].lerp(d[j], s);
        }
    }
    d[degree]
}

/// Knots written out as often as they count.
pub(super) fn knot_list(knots: &[f64], times: &[f64]) -> Vec<f64> {
    knots
        .iter()
        .zip(times)
        .flat_map(|(&knot, times)| std::iter::repeat_n(knot, times.clamp(0.0, 100.0) as usize))
        .collect()
}

impl Spline {
    fn range(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.poles.len()])
    }

    fn at(&self, t: f64) -> DVec3 {
        let p = de_boor(
            self.degree,
            &self.knots,
            self.poles.len(),
            |i| self.poles[i],
            t,
        );
        p.truncate() / p.w
    }

    fn path(&self, from: f64, to: f64, tolerance: f64) -> Path {
        let (first, last) = self.range();
        let (from, to) = (from.clamp(first, last), to.clamp(first, last));
        let mut stops: Vec<f64> = self
            .knots
            .iter()
            .copied()
            .filter(|k| *k > from && *k < to)
            .collect();
        stops.dedup();
        stops.push(to);
        let mut path = Path {
            points: vec![self.at(from)],
            params: vec![from],
        };
        let mut start = from;
        for stop in stops {
            // Halves first; a stack keeps the order along the curve.
            let mut parts = vec![(start, stop, 0)];
            while let Some((a, b, depth)) = parts.pop() {
                let mid = (a + b) / 2.0;
                let (pa, pb) = (self.at(a), self.at(b));
                let off = |t: f64| self.at(t).distance(pa.lerp(pb, (t - a) / (b - a)));
                let straight =
                    self.degree == 1 || (off(mid) < tolerance && off((a + mid) / 2.0) < tolerance);
                if depth < MAX_HALVINGS && !straight {
                    parts.push((mid, b, depth + 1));
                    parts.push((a, mid, depth + 1));
                } else {
                    path.points.push(pb);
                    path.params.push(b);
                }
            }
            start = stop;
        }
        path
    }
}

/// A closed outline's corners in the plane: no repeated points, and none for closing it.
pub(super) fn outline(path: &Path) -> Vec<DVec2> {
    let mut corners: Vec<DVec2> = Vec::with_capacity(path.points.len());
    for p in &path.points {
        if corners
            .last()
            .is_none_or(|last| last.distance(p.truncate()) > SAME)
        {
            corners.push(p.truncate());
        }
    }
    while corners.len() > 3 && corners[0].distance(corners[corners.len() - 1]) <= MEETS {
        corners.pop();
    }
    corners
}

/// The corner between the directions to its two neighbours, rounded by an arc of `radius`.
pub(super) fn rounded_corner(
    reader: &Reader,
    corner: DVec2,
    before: DVec2,
    after: DVec2,
    radius: f64,
) -> Vec<DVec2> {
    let (Some(u), Some(v)) = (
        (before - corner).try_normalize(),
        (after - corner).try_normalize(),
    ) else {
        return vec![corner];
    };
    let half = u.angle_to(v).abs() / 2.0;
    let reach = radius / half.tan();
    let room = corner.distance(before).min(corner.distance(after));
    if radius <= SAME || !reach.is_finite() || reach > room * (1.0 + 1e-9) || half > PI / 2.0 - 1e-6
    {
        return vec![corner];
    }
    let center = corner + (u + v).normalize() * (radius / half.sin());
    let start = corner + u * reach - center;
    let sweep = start.angle_to(corner + v * reach - center);
    let n = reader.arc_pieces(radius, sweep);
    (0..=n)
        .map(|i| center + DVec2::from_angle(sweep * i as f64 / n as f64).rotate(start))
        .collect()
}
