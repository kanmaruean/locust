use truck_geometry::prelude::IntersectionCurve;
use truck_meshalgo::prelude::PolygonMesh;
use truck_modeling::{
    BSplineCurve, BoundedCurve, Curve, D1, D2, EuclideanSpace, InnerSpace, Invertible, KnotVec,
    Leader, Line, Matrix, Matrix3, MetricSpace, ParameterDivision1D, ParametricCurve,
    ParametricCurve3D, ParametricSurface3D, Point2, Point3, PolylineCurve, SearchNearestParameter,
    SearchParameter, Solid, SquareMatrix, Surface, TOLERANCE, Tolerance, Vector3,
};

use crate::error::{CoreError, Result};

use super::analytic::{build_analytic_curve_for_polyline, project_polyline_to_analytic};
use super::polyline::construct_polylines;
use super::sphere_cylinder::{
    SphereCylinderCurve, is_grazing_sphere_cylinder, sphere_cylinder_curve,
};

#[derive(Debug, Clone)]
pub(crate) struct IntersectionCurveWithParameters {
    ic: IntersectionCurve<PolylineCurve<Point3>, Surface>,
    params0: PolylineCurve<Point2>,
    params1: PolylineCurve<Point2>,
}

impl From<IntersectionCurveWithParameters> for IntersectionCurve<PolylineCurve<Point3>, Surface> {
    fn from(a: IntersectionCurveWithParameters) -> Self {
        a.ic
    }
}

fn clean_polyline(poly: &PolylineCurve<Point3>) -> Option<PolylineCurve<Point3>> {
    if poly.len() < 2 {
        return None;
    }
    let is_closed = poly[0].near(&poly[poly.len() - 1]);
    let mut pts = Vec::with_capacity(poly.len());
    for &p in poly.iter() {
        if let Some(&prev) = pts.last()
            && p.distance2(prev) <= 1e-24
        {
            continue;
        }
        pts.push(p);
    }
    if is_closed {
        if pts.len() >= 2 && pts[0].near(&pts[pts.len() - 1]) {
            let last = pts.len() - 1;
            pts[last] = pts[0];
        } else if pts.len() >= 2 {
            pts.push(pts[0]);
        }
        if pts.len() < 4 {
            return None;
        }
    }
    (pts.len() >= 2).then_some(PolylineCurve(pts))
}

impl IntersectionCurveWithParameters {
    pub(crate) fn try_new(
        surface0: Surface,
        surface1: Surface,
        poly: PolylineCurve<Point3>,
        tol: f64,
    ) -> Option<Self> {
        let poly = clean_polyline(&poly)?;
        if let Some((polyline, params0, params1)) =
            project_polyline_to_analytic(&surface0, &surface1, &poly, tol)
        {
            return Some(Self {
                ic: IntersectionCurve::new_unchecked(
                    Box::new(surface0),
                    Box::new(surface1),
                    polyline,
                    tol,
                ),
                params0,
                params1,
            });
        }
        let is_closed = poly[0].near(&poly[poly.len() - 1]);
        let max_drift = (4.0 * tol).max(1e-4);

        let mut polyline = PolylineCurve(Vec::with_capacity(poly.len()));
        let mut params0 = PolylineCurve(Vec::with_capacity(poly.len()));
        let mut params1 = PolylineCurve(Vec::with_capacity(poly.len()));

        let mut hint0: Option<(f64, f64)> = None;
        let mut hint1: Option<(f64, f64)> = None;

        for p in poly.windows(2) {
            let dir = p[1] - p[0];
            let len = dir.magnitude();
            if len <= 1e-12 {
                continue;
            }
            let n = dir / len;
            let (q, p0, p1) = double_projection_with_fallback(
                SurfaceSeed::new(&surface0, hint0),
                SurfaceSeed::new(&surface1, hint1),
                p[0],
                n,
                100,
                max_drift,
            )?;
            hint0 = Some((p0.x, p0.y));
            hint1 = Some((p1.x, p1.y));
            polyline.push(q);
            params0.push(p0);
            params1.push(p1);
        }

        if polyline.is_empty() {
            return None;
        }

        let (q, p0, p1) = if is_closed {
            (polyline[0], params0[0], params1[0])
        } else {
            let last = poly.len() - 1;
            let dir = poly[last] - poly[last - 1];
            let len = dir.magnitude();
            if len <= 1e-12 {
                return None;
            }
            let n = dir / len;
            double_projection_with_fallback(
                SurfaceSeed::new(&surface0, hint0),
                SurfaceSeed::new(&surface1, hint1),
                poly[last],
                n,
                100,
                max_drift,
            )?
        };
        polyline.push(q);
        params0.push(p0);
        params1.push(p1);

        if polyline.len() < 2 || (is_closed && polyline.len() < 4) {
            return None;
        }

        Some(Self {
            ic: IntersectionCurve::new_unchecked(
                Box::new(surface0),
                Box::new(surface1),
                polyline,
                tol,
            ),
            params0,
            params1,
        })
    }

    pub(crate) fn leader_status(&self) -> Option<bool> {
        let (t0, t1) = self.ic.range_tuple();
        let span = t1 - t0;
        if !span.is_finite() || span <= 1e-12 {
            return None;
        }
        let tol = (self.ic.tolerance() * 4.0).max(1e-4);
        let p = self.ic.leader();
        let chord_fallback = if p.len() >= 2 {
            p[p.len() - 1] - p[0]
        } else {
            Vector3::new(0.0, 0.0, 0.0)
        };
        let dt = (span * 0.1).max(1e-3).min(span * 0.45);
        let mut or_votes = 0isize;
        let mut samples = 0usize;
        for frac in [0.5, 0.25, 0.75] {
            let t = t0 + span * frac;
            let mut der =
                self.ic.leader().subs((t + dt).min(t1)) - self.ic.leader().subs((t - dt).max(t0));
            if !is_finite_vec(der) || der.magnitude2() <= 1e-24 {
                der = self.ic.leader().der(t);
            }
            if (!is_finite_vec(der) || der.magnitude2() <= 1e-24)
                && chord_fallback.magnitude2() > 1e-24
            {
                der = chord_fallback;
            }
            let Some(unit) = safe_unit(der) else {
                continue;
            };
            let uv0 = self.params0.subs(t);
            let uv1 = self.params1.subs(t);
            let Some((_, p0, p1)) = double_projection_with_fallback(
                SurfaceSeed::new(self.ic.surface0(), Some((uv0.x, uv0.y))),
                SurfaceSeed::new(self.ic.surface1(), Some((uv1.x, uv1.y))),
                self.ic.leader().subs(t),
                unit,
                100,
                tol,
            )
            .or_else(|| self.ic.search_triple(t)) else {
                continue;
            };
            let normal0 = self.ic.surface0().normal(p0.x, p0.y);
            let normal1 = self.ic.surface1().normal(p1.x, p1.y);
            let sign = normal0.cross(der).dot(normal1);
            if sign.is_finite() && sign.abs() > 1e-18 {
                samples += 1;
                or_votes += if sign > 0.0 { 1 } else { -1 };
            }
        }
        (samples > 0).then_some(or_votes > 0)
    }

    pub(crate) fn leader(&self) -> &PolylineCurve<Point3> {
        self.ic.leader()
    }

    pub(crate) fn into_ic(self) -> IntersectionCurve<PolylineCurve<Point3>, Surface> {
        self.ic
    }
}

pub(crate) struct SurfaceSeed<'a, S> {
    pub(crate) surface: &'a S,
    pub(crate) hint: Option<(f64, f64)>,
}

impl<'a, S> SurfaceSeed<'a, S> {
    pub(crate) fn new(surface: &'a S, hint: Option<(f64, f64)>) -> Self {
        Self { surface, hint }
    }
}

pub(crate) fn double_projection_with_fallback<S>(
    s0: SurfaceSeed<'_, S>,
    s1: SurfaceSeed<'_, S>,
    point: Point3,
    normal: Vector3,
    trials: usize,
    max_drift: f64,
) -> Option<(Point3, Point2, Point2)>
where
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    if (s0.hint.is_some() || s1.hint.is_some())
        && let Some((q, p0, p1)) = double_projection_inner(
            s0.surface, s0.hint, s1.surface, s1.hint, point, normal, trials,
        )
    {
        if q.distance(point) <= max_drift {
            return Some((q, p0, p1));
        }
        if let Some((qu, p0u, p1u)) =
            double_projection_inner(s0.surface, None, s1.surface, None, point, normal, trials)
        {
            return if qu.distance(point) < q.distance(point) {
                Some((qu, p0u, p1u))
            } else {
                Some((q, p0, p1))
            };
        }
        return Some((q, p0, p1));
    }
    double_projection_inner(s0.surface, None, s1.surface, None, point, normal, trials)
}

fn double_projection_inner<S>(
    surface0: &S,
    hint0: Option<(f64, f64)>,
    surface1: &S,
    hint1: Option<(f64, f64)>,
    mut point: Point3,
    normal: Vector3,
    trials: usize,
) -> Option<(Point3, Point2, Point2)>
where
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    if !is_finite_pt(point) || !is_finite_vec(normal) || normal.magnitude2() <= 1e-24 {
        return None;
    }
    let mut uv0 = surface0.search_nearest_parameter(point, hint0, 10)?;
    let mut uv1 = surface1.search_nearest_parameter(point, hint1, 10)?;
    for iter in 0..trials {
        uv0 = surface0
            .search_nearest_parameter(point, Some(uv0), 10)
            .or_else(|| surface0.search_nearest_parameter(point, None, 20))?;
        let pt0 = surface0.subs(uv0.0, uv0.1);
        uv1 = surface1
            .search_nearest_parameter(point, Some(uv1), 10)
            .or_else(|| surface1.search_nearest_parameter(point, None, 20))?;
        let pt1 = surface1.subs(uv1.0, uv1.1);
        if !is_finite_pt(pt0) || !is_finite_pt(pt1) {
            return None;
        }
        const TIGHT_SQ: f64 = 1e-15;
        let converged = if iter < 8 {
            point.distance2(pt0) <= TIGHT_SQ
                && point.distance2(pt1) <= TIGHT_SQ
                && pt0.distance2(pt1) <= TIGHT_SQ
        } else {
            point.near(&pt0) && point.near(&pt1) && pt0.near(&pt1)
        };
        if converged {
            return Some((point, Point2::from(uv0), Point2::from(uv1)));
        }
        let n0 = surface0.normal(uv0.0, uv0.1);
        let n1 = surface1.normal(uv1.0, uv1.1);
        if !is_finite_vec(n0)
            || !is_finite_vec(n1)
            || n0.magnitude2() <= 1e-24
            || n1.magnitude2() <= 1e-24
        {
            return None;
        }
        let mat = Matrix3::from_cols(n0, n1, normal).transpose();
        let det = mat.determinant();
        if !det.is_finite() || det.abs() < 1e-12 {
            return None;
        }
        let inv = mat.invert()?;
        let pt = inv * Vector3::new(pt0.dot(n0), pt1.dot(n1), point.dot(normal));
        let next = Point3::from_vec(pt);
        if !is_finite_pt(next) {
            return None;
        }
        point = next;
    }
    None
}

pub(crate) fn curve_surface_projection<C, S>(
    curve: &C,
    mut curve_hint: Option<f64>,
    surface: &S,
    mut surface_hint: Option<(f64, f64)>,
    mut point: Point3,
    trials: usize,
) -> Option<(Point3, f64, Point2)>
where
    C: ParametricCurve3D + SearchNearestParameter<D1, Point = Point3>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    if !is_finite_pt(point) {
        return None;
    }
    for iter in 0..trials {
        let t = curve
            .search_nearest_parameter(point, curve_hint, 10)
            .or_else(|| curve.search_nearest_parameter(point, None, 30))?;
        let pt0 = curve.subs(t);
        let (u, v) = surface
            .search_nearest_parameter(point, surface_hint, 10)
            .or_else(|| surface.search_nearest_parameter(point, None, 30))?;
        let pt1 = surface.subs(u, v);
        if !is_finite_pt(pt0) || !is_finite_pt(pt1) {
            return None;
        }
        const TIGHT_SQ: f64 = 1e-15;
        let converged = if iter < 8 {
            point.distance2(pt0) <= TIGHT_SQ
                && point.distance2(pt1) <= TIGHT_SQ
                && pt0.distance2(pt1) <= TIGHT_SQ
        } else {
            point.near(&pt0) && point.near(&pt1) && pt0.near(&pt1)
        };
        if converged {
            return Some((point, t, Point2::new(u, v)));
        }
        let l = curve.der(t);
        let n = surface.normal(u, v);
        if !is_finite_vec(l)
            || !is_finite_vec(n)
            || l.magnitude2() <= 1e-24
            || n.magnitude2() <= 1e-24
        {
            return None;
        }
        let denom = l.dot(n);
        if !denom.is_finite() || denom.abs() < 1e-12 {
            return None;
        }
        let step = (pt1 - pt0).dot(n) / denom;
        let next = pt0 + step * l;
        if !is_finite_pt(next) {
            return None;
        }
        point = next;
        curve_hint = Some(t);
        surface_hint = Some((u, v));
    }
    None
}

pub(crate) fn intersection_curves(
    surface0: Surface,
    polygon0: &PolygonMesh,
    surface1: Surface,
    polygon1: &PolygonMesh,
    tol: f64,
    nudge: Vector3,
) -> Vec<(
    PolylineCurve<Point3>,
    Option<IntersectionCurveWithParameters>,
)> {
    // A nudged second mesh breaks exact alignments between the two tessellations; the
    // polylines are projected back onto both exact surfaces below.
    let interferences = if nudge == Vector3::new(0.0, 0.0, 0.0) {
        super::collision::mesh_interference(polygon0, polygon1)
    } else {
        let mut moved = polygon1.clone();
        for p in moved.positions_mut() {
            *p += nudge;
        }
        super::collision::mesh_interference(polygon0, &moved)
    };
    let snap_tol = TOLERANCE;
    let polylines = construct_polylines(&interferences, snap_tol);
    // A sphere grazing a cylinder: the projection onto both surfaces drifts or fails, so the
    // curve comes from its closed form, and loops the meshes alone make are dropped.
    let grazing = is_grazing_sphere_cylinder(&surface0, &surface1);
    polylines
        .into_iter()
        .filter_map(|polyline| {
            let exact = || match sphere_cylinder_curve(&surface0, &surface1, &polyline, tol) {
                Some(SphereCylinderCurve::MeshOnly) => Err(()),
                Some(SphereCylinderCurve::Curve(points, params0, params1)) => {
                    Ok(Some(IntersectionCurveWithParameters {
                        ic: IntersectionCurve::new_unchecked(
                            Box::new(surface0.clone()),
                            Box::new(surface1.clone()),
                            points,
                            tol,
                        ),
                        params0,
                        params1,
                    }))
                }
                None => Ok(None),
            };
            let projected = || {
                IntersectionCurveWithParameters::try_new(
                    surface0.clone(),
                    surface1.clone(),
                    polyline.clone(),
                    tol,
                )
            };
            let curve = if grazing {
                match exact() {
                    Err(()) => return None,
                    Ok(Some(curve)) => Some(curve),
                    Ok(None) => projected(),
                }
            } else {
                match projected() {
                    Some(curve) => Some(curve),
                    None => exact().ok()?,
                }
            };
            Some((polyline, curve))
        })
        .collect()
}

pub(crate) fn promote_intersection_curve(
    ic: &IntersectionCurve<PolylineCurve<Point3>, Surface>,
    tol: f64,
    start_clearance: f64,
    end_clearance: f64,
) -> Result<Curve> {
    let poly = ic.leader();
    if let Some(curve) = build_analytic_curve_for_polyline(ic.surface0(), ic.surface1(), poly, tol)
    {
        return Ok(curve);
    }
    if let Some((a, b)) = straight_ends_if_linear(
        ic.surface0(),
        ic.surface1(),
        poly,
        start_clearance.max(end_clearance),
    ) {
        return Ok(Curve::Line(Line(a, b)));
    }
    if let Some(bsp) = fit_smooth_bspline_from_surfaces(
        ic.surface0(),
        ic.surface1(),
        poly,
        tol,
        start_clearance,
        end_clearance,
    ) {
        return Ok(Curve::BSplineCurve(bsp));
    }
    polyline_as_bspline(poly)
        .map(Curve::BSplineCurve)
        .ok_or_else(|| {
            CoreError::InvalidParameter(
                "brep boolean failed constructing B-spline from intersection polyline".into(),
            )
        })
}

pub(crate) fn promote_solid_curves(solid: &Solid, tol: f64) -> Result<Solid> {
    solid
        .try_mapped(|p| Some(*p), |c| promote_curve(c, tol), |s| Some(s.clone()))
        .ok_or_else(|| {
            CoreError::InvalidParameter(
                "brep boolean failed promoting intersection curve to B-spline".into(),
            )
        })
}

fn promote_curve(curve: &Curve, tol: f64) -> Option<Curve> {
    let Curve::IntersectionCurve(ic) = curve else {
        return Some(curve.clone());
    };
    match ic.leader() {
        Leader::BSpline(bsp) => Some(Curve::BSplineCurve(bsp.clone())),
        Leader::Polyline(poly) => {
            if let Some(curve) =
                build_analytic_curve_for_polyline(ic.surface0(), ic.surface1(), poly, tol)
            {
                return Some(curve);
            }
            if let Some((a, b)) = straight_ends_if_linear(ic.surface0(), ic.surface1(), poly, 0.0) {
                return Some(Curve::Line(Line(a, b)));
            }
            if let Some(bsp) =
                fit_smooth_bspline_from_surfaces(ic.surface0(), ic.surface1(), poly, tol, 0.0, 0.0)
            {
                return Some(Curve::BSplineCurve(bsp));
            }
            polyline_as_bspline(poly).map(Curve::BSplineCurve)
        }
    }
}

fn straight_ends_if_linear(
    s0: &Surface,
    s1: &Surface,
    poly: &PolylineCurve<Point3>,
    extra_clearance: f64,
) -> Option<(Point3, Point3)> {
    let (a, b) = (*poly.first()?, *poly.last()?);
    let chord = b - a;
    let len = chord.magnitude();
    let is_two_planes = matches!(s0, Surface::Plane(_)) && matches!(s1, Surface::Plane(_));
    let tol = (if is_two_planes { 1e-5 } else { 1e-7 } * (1.0 + len)).max(extra_clearance * 1e-3);
    if len <= tol {
        return None;
    }
    let dir = chord / len;
    let mut along = 0.0;
    for p in poly.iter() {
        let d = *p - a;
        let t = d.dot(dir);
        if t < along - tol.max(extra_clearance) || (d - dir * t).magnitude() > tol {
            return None;
        }
        along = t;
    }
    if is_two_planes {
        return Some((a, b));
    }
    if let Some((mid_pt, _, _)) =
        double_projection_inner(s0, None, s1, None, a + chord * 0.5, dir, 40)
        && (mid_pt - (a + chord * 0.5)).magnitude() <= 1e-7 * (1.0 + len)
    {
        return Some((a, b));
    }
    None
}

#[derive(Clone, Copy)]
struct HermiteSample {
    pt: Point3,
    dir: Vector3,
    uv0: (f64, f64),
    uv1: (f64, f64),
}

fn intersection_tangent(
    s0: &Surface,
    uv0: (f64, f64),
    s1: &Surface,
    uv1: (f64, f64),
    fallback: Vector3,
) -> Vector3 {
    let n0 = s0.normal(uv0.0, uv0.1);
    let n1 = s1.normal(uv1.0, uv1.1);
    let cross = n0.cross(n1);
    let mag = cross.magnitude();
    if !mag.is_finite() || mag <= 1e-12 {
        return fallback;
    }
    let dir = cross / mag;
    if dir.dot(fallback) < 0.0 { -dir } else { dir }
}

fn safe_unit(v: Vector3) -> Option<Vector3> {
    let m = v.magnitude();
    (m.is_finite() && m > 1e-12).then(|| v / m)
}

fn filter_polyline_points(
    poly: &PolylineCurve<Point3>,
    start_clearance: f64,
    end_clearance: f64,
) -> Vec<Point3> {
    if poly.len() < 2 {
        return poly.iter().copied().collect();
    }
    let first = poly[0];
    let last = poly[poly.len() - 1];
    let mut raw = Vec::with_capacity(poly.len());
    raw.push(first);
    let min_step = 1e-5;
    let start_step = (start_clearance * 2.5).max(min_step);
    let end_step = (end_clearance * 2.5).max(min_step);
    for &p in &poly[1..poly.len() - 1] {
        let prev_req = if raw.len() == 1 { start_step } else { min_step };
        if raw.last().is_some_and(|prev| p.distance(*prev) > prev_req)
            && p.distance(last) > end_step
        {
            raw.push(p);
        }
    }
    raw.push(last);
    drop_backtracking_points(&mut raw);
    raw
}

/// Drops points that step back along the curve.
///
/// The traced points come from crossing the two meshes and are then pulled onto the exact
/// surfaces. Where the curve runs nearly along one surface's mesh rows, two points a few
/// thousandths apart can come back in swapped order, and a curve fitted through them doubles
/// back on itself: the faces on either side then mesh with overlapping triangles and a gap. A
/// smooth crossing curve never turns by more than 90 degrees between neighbouring points, so a
/// point where it does is out of order. Removing it leaves the points in order, and the
/// refinement that follows fills the span from the exact surfaces.
fn drop_backtracking_points(points: &mut Vec<Point3>) {
    let mut i = 1;
    while i + 1 < points.len() {
        let back = points[i] - points[i - 1];
        let ahead = points[i + 1] - points[i];
        if back.dot(ahead) < 0.0 {
            points.remove(i);
            i = i.saturating_sub(1).max(1);
        } else {
            i += 1;
        }
    }
}

fn sample_and_refine_hermite(
    s0: &Surface,
    s1: &Surface,
    raw: &[Point3],
    fit_tol: f64,
) -> Vec<HermiteSample> {
    let mut samples = Vec::with_capacity(raw.len());
    let mut hint0: Option<(f64, f64)> = None;
    let mut hint1: Option<(f64, f64)> = None;
    for (idx, &pt) in raw.iter().enumerate() {
        let chord_dir = if idx + 1 < raw.len() {
            safe_unit(raw[idx + 1] - pt)
        } else {
            None
        }
        .or_else(|| {
            if idx > 0 {
                safe_unit(pt - raw[idx - 1])
            } else {
                None
            }
        })
        .unwrap_or_else(Vector3::unit_z);
        let uv0_opt = s0
            .search_nearest_parameter(pt, hint0, 20)
            .or_else(|| s0.search_nearest_parameter(pt, None, 30));
        let uv1_opt = s1
            .search_nearest_parameter(pt, hint1, 20)
            .or_else(|| s1.search_nearest_parameter(pt, None, 30));
        if let Some(uv) = uv0_opt {
            hint0 = Some(uv);
        }
        if let Some(uv) = uv1_opt {
            hint1 = Some(uv);
        }
        let (uv0, uv1, dir) = match (uv0_opt, uv1_opt) {
            (Some(u0), Some(u1)) => (u0, u1, intersection_tangent(s0, u0, s1, u1, chord_dir)),
            (Some(u0), None) => (u0, hint1.unwrap_or((0.0, 0.0)), chord_dir),
            (None, Some(u1)) => (hint0.unwrap_or((0.0, 0.0)), u1, chord_dir),
            (None, None) => (
                hint0.unwrap_or((0.0, 0.0)),
                hint1.unwrap_or((0.0, 0.0)),
                chord_dir,
            ),
        };
        samples.push(HermiteSample { pt, dir, uv0, uv1 });
    }

    let mut refined = Vec::with_capacity(samples.len() * 2);
    refined.push(samples[0]);
    for w in samples.windows(2) {
        refine_hermite_span(s0, s1, w[0], w[1], fit_tol, 0, &mut refined);
    }
    refined
}

fn build_cubic_hermite_bspline(refined: &[HermiteSample]) -> Option<BSplineCurve<Point3>> {
    if refined.len() < 2 {
        return None;
    }
    let mut chords = Vec::with_capacity(refined.len() - 1);
    let mut min_chord = f64::INFINITY;
    for w in refined.windows(2) {
        let c = (w[1].pt - w[0].pt).magnitude();
        if c > 1e-12 {
            min_chord = min_chord.min(c);
        }
        chords.push(c);
    }
    if !min_chord.is_finite() {
        return None;
    }
    let scale = if min_chord < 1e-4 {
        (1e-4 / min_chord).min(100.0)
    } else {
        1.0
    };

    let m = refined.len() - 1;
    let mut knots = Vec::with_capacity(3 * m + 5);
    let mut ctrl_pts = Vec::with_capacity(3 * m + 1);
    knots.extend([0.0; 4]);
    ctrl_pts.push(refined[0].pt);

    let mut s_acc = 0.0;
    for (idx, w) in refined.windows(2).enumerate() {
        let a = w[0];
        let b = w[1];
        let chord = b.pt - a.pt;
        let len = chords[idx].max(1e-12);
        let dir_a = orient_tangent(a.dir, chord);
        let dir_b = orient_tangent(b.dir, chord);
        ctrl_pts.push(a.pt + dir_a * (len / 3.0));
        ctrl_pts.push(b.pt - dir_b * (len / 3.0));
        ctrl_pts.push(b.pt);

        s_acc += len * scale;
        if idx + 1 < m {
            knots.extend([s_acc, s_acc, s_acc]);
        } else {
            knots.extend([s_acc, s_acc, s_acc, s_acc]);
        }
    }

    BSplineCurve::try_new(KnotVec::from(knots), ctrl_pts).ok()
}

fn fit_smooth_bspline_from_surfaces(
    s0: &Surface,
    s1: &Surface,
    poly: &PolylineCurve<Point3>,
    tol: f64,
    start_clearance: f64,
    end_clearance: f64,
) -> Option<BSplineCurve<Point3>> {
    if poly.len() < 2 {
        return None;
    }
    let fit_tol = (tol * 1e-4).clamp(5e-8, 2e-7);
    let raw = filter_polyline_points(poly, start_clearance, end_clearance);
    if raw.len() < 2 {
        return None;
    }
    let refined = sample_and_refine_hermite(s0, s1, &raw, fit_tol);
    build_cubic_hermite_bspline(&refined)
}

fn orient_tangent(dir: Vector3, chord: Vector3) -> Vector3 {
    let mag = chord.magnitude();
    if mag <= 1e-12 {
        return dir;
    }
    let unit_chord = chord / mag;
    if dir.dot(unit_chord) < 0.0 {
        let flipped = -dir;
        if flipped.dot(unit_chord) > 0.1 {
            flipped
        } else {
            unit_chord
        }
    } else if dir.dot(unit_chord) > 0.1 {
        dir
    } else {
        unit_chord
    }
}

fn refine_hermite_span(
    s0: &Surface,
    s1: &Surface,
    a: HermiteSample,
    b: HermiteSample,
    fit_tol: f64,
    depth: usize,
    out: &mut Vec<HermiteSample>,
) {
    let chord = b.pt - a.pt;
    let len = chord.magnitude();
    if len <= fit_tol || depth >= 6 {
        if len > 1e-9 {
            out.push(b);
        }
        return;
    }
    let unit = chord / len;
    let da = orient_tangent(a.dir, chord);
    let db = orient_tangent(b.dir, chord);
    let c_mid = a.pt + chord * 0.5 + (da - db) * (len / 8.0);

    let uv0_hint = ((a.uv0.0 + b.uv0.0) * 0.5, (a.uv0.1 + b.uv0.1) * 0.5);
    let uv1_hint = ((a.uv1.0 + b.uv1.0) * 0.5, (a.uv1.1 + b.uv1.1) * 0.5);

    if let Some((mid_pt, p0, p1)) =
        double_projection_inner(s0, Some(uv0_hint), s1, Some(uv1_hint), c_mid, unit, 30)
        && ((c_mid - mid_pt).magnitude() > fit_tol || len > 0.25)
        && mid_pt.distance(a.pt) > 1e-5
        && mid_pt.distance(b.pt) > 1e-5
        && is_between(mid_pt, a.pt, b.pt)
    {
        let uv0 = (p0.x, p0.y);
        let uv1 = (p1.x, p1.y);
        let dir = intersection_tangent(s0, uv0, s1, uv1, unit);
        let mid = HermiteSample {
            pt: mid_pt,
            dir,
            uv0,
            uv1,
        };
        refine_hermite_span(s0, s1, a, mid, fit_tol, depth + 1, out);
        refine_hermite_span(s0, s1, mid, b, fit_tol, depth + 1, out);
        return;
    }
    out.push(b);
}

/// Whether `p` lies between `a` and `b` along the chord from `a` to `b`. A point projected
/// onto the exact curve past either end would make the fitted curve double back.
fn is_between(p: Point3, a: Point3, b: Point3) -> bool {
    (p - a).dot(b - a) > 0.0 && (p - b).dot(a - b) > 0.0
}

fn polyline_as_bspline(poly: &PolylineCurve<Point3>) -> Option<BSplineCurve<Point3>> {
    let mut pts: Vec<Point3> = Vec::with_capacity(poly.len());
    for &p in poly.iter() {
        if pts.last().is_none_or(|prev| p.distance2(*prev) > 1e-24) {
            pts.push(p);
        }
    }
    if pts.len() < 2 {
        let p0 = poly.first().copied().unwrap_or_else(Point3::origin);
        let p1 = poly.last().copied().unwrap_or(p0);
        pts = vec![p0, p1];
    }
    let mut knots = vec![0.0];
    knots.extend((0..pts.len()).map(|i| i as f64));
    knots.push(pts.len() as f64 - 1.0);
    BSplineCurve::try_new(KnotVec::from(knots), pts).ok()
}

fn is_finite_pt(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

fn is_finite_vec(v: Vector3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

impl ParametricCurve for IntersectionCurveWithParameters {
    type Point = Point3;
    type Vector = Vector3;

    #[inline(always)]
    fn subs(&self, t: f64) -> Point3 {
        self.ic.subs(t)
    }

    #[inline(always)]
    fn der(&self, t: f64) -> Vector3 {
        self.ic.der(t)
    }

    #[inline(always)]
    fn der2(&self, t: f64) -> Vector3 {
        self.ic.der2(t)
    }

    #[inline(always)]
    fn parameter_range(&self) -> truck_modeling::ParameterRange {
        self.ic.parameter_range()
    }
}

impl BoundedCurve for IntersectionCurveWithParameters {}

impl ParameterDivision1D for IntersectionCurveWithParameters {
    type Point = Point3;

    #[inline(always)]
    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<Point3>) {
        self.ic.parameter_division(range, tol)
    }
}

impl Invertible for IntersectionCurveWithParameters {
    fn invert(&mut self) {
        self.ic.invert();
        self.params0.invert();
        self.params1.invert();
    }
}

impl SearchParameter<D1> for IntersectionCurveWithParameters {
    type Point = Point3;

    fn search_parameter<H: Into<truck_modeling::SPHint1D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<f64> {
        self.ic.search_parameter(point, hint, trials)
    }
}

impl SearchNearestParameter<D1> for IntersectionCurveWithParameters {
    type Point = Point3;

    fn search_nearest_parameter<H: Into<truck_modeling::SPHint1D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<f64> {
        self.ic.search_nearest_parameter(point, hint, trials)
    }
}
