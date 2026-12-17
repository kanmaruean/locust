use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;

use glam::{DVec2, DVec3};
use truck_modeling::{
    BoundedCurve, Curve, InnerSpace, MetricSpace, ParameterDivision1D, ParametricCurve, Point3,
    PolylineCurve, SearchNearestParameter, SearchParameter, Surface, TOLERANCE,
};
use truck_topology::{Edge, EdgeID, Face, Shell, Vertex, VertexID, Wire};

use crate::error::{CoreError, Result};

use super::BBox3;
use super::analytic::{AnalyticSurface, recognize_surface};
use super::loops::{
    BoundaryWire, Loops, ShapesOpStatus, StoreBundle, change_vertex_both, swap_edge_both,
};

#[inline]
fn to_dvec3(p: Point3) -> DVec3 {
    DVec3::new(p.x, p.y, p.z)
}

#[derive(Clone, Debug)]
pub(crate) struct PlaneFrame2D {
    pub(crate) origin: DVec3,
    pub(crate) u_axis: DVec3,
    pub(crate) v_axis: DVec3,
    pub(crate) outward_normal: DVec3,
}

impl PlaneFrame2D {
    pub(crate) fn from_face(face: &Face<Point3, Curve, Surface>) -> Option<Self> {
        let AnalyticSurface::Plane {
            origin: surf_origin,
            normal: raw_normal,
        } = recognize_surface(&face.surface())?
        else {
            return None;
        };
        let mut sum = DVec3::ZERO;
        let mut count = 0usize;
        for v in face.vertex_iter() {
            let p = to_dvec3(v.point());
            if p.is_finite() {
                sum += p;
                count += 1;
            }
        }
        let anchor = if count > 0 {
            let avg = sum / count as f64;
            avg - raw_normal * (avg - surf_origin).dot(raw_normal)
        } else {
            surf_origin
        };
        if !anchor.is_finite() {
            return None;
        }
        let u_axis = raw_normal.any_orthonormal_vector();
        let v_axis = raw_normal.cross(u_axis).try_normalize()?;
        let outward_normal = if face.orientation() {
            raw_normal
        } else {
            -raw_normal
        };
        Some(Self {
            origin: anchor,
            u_axis,
            v_axis,
            outward_normal,
        })
    }

    #[inline]
    pub(crate) fn project_dvec(&self, p: DVec3) -> DVec2 {
        let d = p - self.origin;
        DVec2::new(d.dot(self.u_axis), d.dot(self.v_axis))
    }

    #[inline]
    pub(crate) fn project(&self, p: Point3) -> DVec2 {
        self.project_dvec(to_dvec3(p))
    }
}

#[derive(Clone, Debug)]
pub(crate) struct PlanarFace2D {
    pub(crate) frame: PlaneFrame2D,
    pub(crate) loops_2d: Vec<Vec<DVec2>>,
    pub(crate) bbox_2d: (DVec2, DVec2),
    pub(crate) boundary_curves: Vec<Curve>,
    pub(crate) chord_margin: f64,
}

impl PlanarFace2D {
    fn from_face(face: &Face<Point3, Curve, Surface>, tol: f64) -> Option<Self> {
        let frame = PlaneFrame2D::from_face(face)?;
        let div_tol = (tol * 0.005).clamp(2e-5, 2e-4);
        let mut loops_2d = Vec::with_capacity(face.absolute_boundaries().len());
        let mut boundary_curves = Vec::new();
        let mut lo = DVec2::splat(f64::INFINITY);
        let mut hi = DVec2::splat(f64::NEG_INFINITY);
        let mut has_curved = false;

        for wire in face.absolute_boundaries() {
            let mut pts_2d = Vec::new();
            for edge in wire.edge_iter() {
                let curve = edge.curve();
                let seg_pts: Vec<Point3> = if matches!(curve, Curve::Line(_)) {
                    vec![edge.front().point(), edge.back().point()]
                } else {
                    has_curved = true;
                    boundary_curves.push(curve.clone());
                    let (_, mut div) = curve.parameter_division(curve.range_tuple(), div_tol);
                    if !edge.orientation() {
                        div.reverse();
                    }
                    div
                };
                for (k, &p) in seg_pts.iter().enumerate() {
                    if k == 0 && !pts_2d.is_empty() {
                        continue;
                    }
                    let q = frame.project(p);
                    if pts_2d
                        .last()
                        .is_none_or(|prev: &DVec2| prev.distance_squared(q) > 1e-24)
                    {
                        lo = lo.min(q);
                        hi = hi.max(q);
                        pts_2d.push(q);
                    }
                }
            }
            if pts_2d.len() >= 2 && pts_2d[0].distance_squared(pts_2d[pts_2d.len() - 1]) <= 1e-24 {
                pts_2d.pop();
            }
            if pts_2d.len() >= 3 {
                loops_2d.push(pts_2d);
            }
        }
        if loops_2d.is_empty() || !lo.is_finite() || !hi.is_finite() {
            return None;
        }
        let chord_margin = if has_curved { div_tol * 2.0 } else { 0.0 };
        Some(Self {
            frame,
            loops_2d,
            bbox_2d: (lo, hi),
            boundary_curves,
            chord_margin,
        })
    }

    pub(crate) fn contains_strict(&self, p_3d: Point3, boundary_tol: f64) -> bool {
        let p = self.frame.project(p_3d);
        if p.x < self.bbox_2d.0.x - boundary_tol
            || p.x > self.bbox_2d.1.x + boundary_tol
            || p.y < self.bbox_2d.0.y - boundary_tol
            || p.y > self.bbox_2d.1.y + boundary_tol
        {
            return false;
        }
        let mut min_dist2 = f64::INFINITY;
        for poly in &self.loops_2d {
            let n = poly.len();
            for idx in 0..n {
                let d2 = point_segment_dist2_2d(p, poly[idx], poly[(idx + 1) % n]);
                if d2 < min_dist2 {
                    min_dist2 = d2;
                }
            }
        }
        let min_dist = min_dist2.sqrt();
        if min_dist <= boundary_tol {
            return false;
        }
        if min_dist <= boundary_tol * 4.0 + self.chord_margin {
            for curve in &self.boundary_curves {
                if curve_point_distance(curve, p_3d) <= boundary_tol {
                    return false;
                }
            }
        }
        let mut inside = false;
        for poly in &self.loops_2d {
            let n = poly.len();
            for idx in 0..n {
                let a = poly[idx];
                let b = poly[(idx + 1) % n];
                if (a.y > p.y) != (b.y > p.y) {
                    let x_int = a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x);
                    if p.x < x_int {
                        inside = !inside;
                    }
                }
            }
        }
        inside
    }
}

#[derive(Clone, Debug)]
pub(crate) struct CoplanarInfo {
    pub(crate) partners0: Vec<Vec<(usize, bool)>>,
    pub(crate) partners1: Vec<Vec<(usize, bool)>>,
    pub(crate) faces0: Vec<Option<PlanarFace2D>>,
    pub(crate) faces1: Vec<Option<PlanarFace2D>>,
    touched0: Vec<bool>,
    touched1: Vec<bool>,
}

impl CoplanarInfo {
    fn empty(len0: usize, len1: usize) -> Self {
        Self {
            partners0: vec![Vec::new(); len0],
            partners1: vec![Vec::new(); len1],
            faces0: vec![None; len0],
            faces1: vec![None; len1],
            touched0: vec![false; len0],
            touched1: vec![false; len1],
        }
    }

    pub(crate) fn has_any_coplanar(&self) -> bool {
        self.partners0.iter().any(|ps| !ps.is_empty())
    }

    pub(crate) fn pair_touches_coplanar(&self, face0: usize, face1: usize) -> bool {
        self.touched0.get(face0).copied().unwrap_or(false)
            || self.touched1.get(face1).copied().unwrap_or(false)
    }

    pub(crate) fn are_coplanar(&self, face0: usize, face1: usize) -> bool {
        self.partners0
            .get(face0)
            .is_some_and(|ps| ps.iter().any(|&(j, _)| j == face1))
    }

    pub(crate) fn coplanar_flags0(&self) -> Vec<bool> {
        self.partners0.iter().map(|ps| !ps.is_empty()).collect()
    }

    pub(crate) fn coplanar_flags1(&self) -> Vec<bool> {
        self.partners1.iter().map(|ps| !ps.is_empty()).collect()
    }

    pub(crate) fn outward_normal(&self, side: usize, orig_face_idx: usize) -> Option<DVec3> {
        let faces = if side == 0 {
            &self.faces0
        } else {
            &self.faces1
        };
        faces
            .get(orig_face_idx)
            .and_then(|f| f.as_ref().map(|p| p.frame.outward_normal))
    }

    pub(crate) fn classify_subface(
        &self,
        side: usize,
        orig_face_idx: usize,
        probe_pt: Point3,
        boundary_tol: f64,
    ) -> Option<bool> {
        let (partners, other_faces) = if side == 0 {
            (&self.partners0, &self.faces1)
        } else {
            (&self.partners1, &self.faces0)
        };
        let list = partners.get(orig_face_idx)?;
        for &(partner_idx, same_dir) in list {
            if let Some(Some(partner_face)) = other_faces.get(partner_idx)
                && partner_face.contains_strict(probe_pt, boundary_tol)
            {
                return Some(same_dir);
            }
        }
        None
    }
}

#[inline]
fn point_segment_dist2_2d(p: DVec2, a: DVec2, b: DVec2) -> f64 {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 <= 1e-24 {
        return p.distance_squared(a);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    p.distance_squared(a + ab * t)
}

#[inline]
fn point_segment_dist2_3d(p: Point3, a: Point3, b: Point3) -> f64 {
    let ab = b - a;
    let len2 = ab.magnitude2();
    if len2 <= 1e-24 {
        return p.distance2(a);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    p.distance2(a + ab * t)
}

fn poly_point_distance(poly: &PolylineCurve<Point3>, pt: Point3) -> f64 {
    let mut best2 = f64::INFINITY;
    for w in poly.windows(2) {
        let d2 = point_segment_dist2_3d(pt, w[0], w[1]);
        if d2 < best2 {
            best2 = d2;
        }
    }
    best2.sqrt()
}

fn curve_point_distance(curve: &Curve, pt: Point3) -> f64 {
    match curve {
        Curve::Line(l) => point_segment_dist2_3d(pt, l.0, l.1).sqrt(),
        other => {
            if let Some(t) = other
                .search_parameter(pt, None, 10)
                .or_else(|| other.search_nearest_parameter(pt, None, 24))
            {
                let (t0, t1) = other.range_tuple();
                let tc = t.clamp(t0, t1);
                other.subs(tc).distance(pt)
            } else {
                other.front().distance(pt).min(other.back().distance(pt))
            }
        }
    }
}

fn curve_closest_interior_param(curve: &Curve, pt: Point3, snap_tol: f64) -> Option<(f64, Point3)> {
    let (t0, t1) = curve.range_tuple();
    let t = match curve {
        Curve::Line(l) => {
            let d = l.1 - l.0;
            let len2 = d.magnitude2();
            if len2 <= 1e-24 {
                return None;
            }
            ((pt - l.0).dot(d) / len2).clamp(0.0, 1.0)
        }
        other => other
            .search_parameter(pt, None, 10)
            .or_else(|| other.search_nearest_parameter(pt, None, 24))?
            .clamp(t0, t1),
    };
    if t <= t0 + TOLERANCE || t >= t1 - TOLERANCE {
        return None;
    }
    let on_curve = curve.subs(t);
    if on_curve.distance(pt) > snap_tol {
        return None;
    }
    if on_curve.distance(curve.front()) <= snap_tol || on_curve.distance(curve.back()) <= snap_tol {
        return None;
    }
    Some((t, on_curve))
}

fn bbox_overlap_2d(a: (DVec2, DVec2), b: (DVec2, DVec2), tol: f64) -> bool {
    a.0.x <= b.1.x + tol && b.0.x <= a.1.x + tol && a.0.y <= b.1.y + tol && b.0.y <= a.1.y + tol
}

fn projected_face_bbox_2d(face: &PlanarFace2D, frame: &PlaneFrame2D) -> (DVec2, DVec2) {
    let mut lo = DVec2::splat(f64::INFINITY);
    let mut hi = DVec2::splat(f64::NEG_INFINITY);
    for poly in &face.loops_2d {
        for &p2 in poly {
            let p3 = face.frame.origin + face.frame.u_axis * p2.x + face.frame.v_axis * p2.y;
            let q = frame.project_dvec(p3);
            lo = lo.min(q);
            hi = hi.max(q);
        }
    }
    (lo, hi)
}

#[derive(Clone, Debug)]
struct EdgeSample2D {
    edge: Edge<Point3, Curve>,
    params: Vec<f64>,
    pts_2d: Vec<DVec2>,
    bbox: (DVec2, DVec2),
}

fn sample_edge_2d(edge: &Edge<Point3, Curve>, frame: &PlaneFrame2D, div_tol: f64) -> EdgeSample2D {
    let abs_edge = edge.absolute_clone();
    let curve = abs_edge.curve();
    let (params, pts_3d) = if matches!(curve, Curve::Line(_)) {
        let (t0, t1) = curve.range_tuple();
        (vec![t0, t1], vec![curve.front(), curve.back()])
    } else {
        curve.parameter_division(curve.range_tuple(), div_tol)
    };
    let mut pts_2d = Vec::with_capacity(pts_3d.len());
    let mut lo = DVec2::splat(f64::INFINITY);
    let mut hi = DVec2::splat(f64::NEG_INFINITY);
    for p in pts_3d {
        let q = frame.project(p);
        lo = lo.min(q);
        hi = hi.max(q);
        pts_2d.push(q);
    }
    EdgeSample2D {
        edge: abs_edge,
        params,
        pts_2d,
        bbox: (lo, hi),
    }
}

#[derive(Clone, Copy, Debug)]
struct SplitCandidate {
    t: f64,
    pt: Point3,
}

type VertexPair = (Vertex<Point3>, Vertex<Point3>);
type EdgePair = (Edge<Point3, Curve>, Edge<Point3, PolylineCurve<Point3>>);
type WirePair = (Wire<Point3, Curve>, Wire<Point3, PolylineCurve<Point3>>);

struct EdgeSplitEntry {
    geom_edge: Edge<Point3, Curve>,
    poly_edge: Edge<Point3, PolylineCurve<Point3>>,
    candidates: Vec<SplitCandidate>,
}

struct EdgeSplitQueue {
    index_by_id: HashMap<EdgeID<Curve>, usize>,
    entries: Vec<EdgeSplitEntry>,
}

impl EdgeSplitQueue {
    fn new() -> Self {
        Self {
            index_by_id: HashMap::new(),
            entries: Vec::new(),
        }
    }

    fn push_split(
        &mut self,
        geom_edge: &Edge<Point3, Curve>,
        poly_edge: &Edge<Point3, PolylineCurve<Point3>>,
        t: f64,
        pt: Point3,
    ) {
        let id = geom_edge.id();
        let slot = if let Some(&idx) = self.index_by_id.get(&id) {
            idx
        } else {
            let idx = self.entries.len();
            self.index_by_id.insert(id, idx);
            self.entries.push(EdgeSplitEntry {
                geom_edge: geom_edge.absolute_clone(),
                poly_edge: poly_edge.absolute_clone(),
                candidates: Vec::new(),
            });
            idx
        };
        self.entries[slot].candidates.push(SplitCandidate { t, pt });
    }
}

fn newton_intersect_2d(
    c0: &Curve,
    c1: &Curve,
    frame: &PlaneFrame2D,
    mut t0: f64,
    mut t1: f64,
    snap_tol: f64,
) -> Option<(f64, f64, Point3)> {
    let (r0_lo, r0_hi) = c0.range_tuple();
    let (r1_lo, r1_hi) = c1.range_tuple();
    let span0 = (r0_hi - r0_lo).max(1e-12);
    let span1 = (r1_hi - r1_lo).max(1e-12);
    let pad0 = span0 * 1e-4;
    let pad1 = span1 * 1e-4;

    for _ in 0..16 {
        let p0 = frame.project(c0.subs(t0));
        let p1 = frame.project(c1.subs(t1));
        let f = p0 - p1;
        if f.length() <= 1e-12 {
            let tc0 = t0.clamp(r0_lo, r0_hi);
            let tc1 = t1.clamp(r1_lo, r1_hi);
            let q0 = c0.subs(tc0);
            let q1 = c1.subs(tc1);
            if q0.distance(q1) <= snap_tol {
                return Some((tc0, tc1, q0));
            }
            return None;
        }
        let dv0 = c0.der(t0);
        let dv1 = c1.der(t1);
        let d0_3 = DVec3::new(dv0.x, dv0.y, dv0.z);
        let d1_3 = DVec3::new(dv1.x, dv1.y, dv1.z);
        let j0 = DVec2::new(d0_3.dot(frame.u_axis), d0_3.dot(frame.v_axis));
        let j1 = DVec2::new(-d1_3.dot(frame.u_axis), -d1_3.dot(frame.v_axis));
        let det = j0.x * j1.y - j0.y * j1.x;
        let norm = (j0.length() * j1.length()).max(1e-18);
        if !det.is_finite() || det.abs() <= 1e-9 * norm {
            return None;
        }
        let dt0 = (f.x * j1.y - f.y * j1.x) / det;
        let dt1 = (j0.x * f.y - j0.y * f.x) / det;
        t0 = (t0 - dt0).clamp(r0_lo - pad0, r0_hi + pad0);
        t1 = (t1 - dt1).clamp(r1_lo - pad1, r1_hi + pad1);
    }
    let tc0 = t0.clamp(r0_lo, r0_hi);
    let tc1 = t1.clamp(r1_lo, r1_hi);
    let q0 = c0.subs(tc0);
    let q1 = c1.subs(tc1);
    (q0.distance(q1) <= snap_tol).then_some((tc0, tc1, q0))
}

fn find_edge_pair_splits(
    s0: &EdgeSample2D,
    pe0: &Edge<Point3, PolylineCurve<Point3>>,
    s1: &EdgeSample2D,
    pe1: &Edge<Point3, PolylineCurve<Point3>>,
    frame: &PlaneFrame2D,
    snap_tol: f64,
    queue: &mut EdgeSplitQueue,
) {
    if !bbox_overlap_2d(s0.bbox, s1.bbox, snap_tol) {
        return;
    }
    let c0 = s0.edge.curve();
    let c1 = s1.edge.curve();

    for p in [s1.edge.front().point(), s1.edge.back().point()] {
        if let Some((t0, on_c0)) = curve_closest_interior_param(&c0, p, snap_tol) {
            queue.push_split(&s0.edge, pe0, t0, on_c0);
        }
    }
    for p in [s0.edge.front().point(), s0.edge.back().point()] {
        if let Some((t1, on_c1)) = curve_closest_interior_param(&c1, p, snap_tol) {
            queue.push_split(&s1.edge, pe1, t1, on_c1);
        }
    }

    let is_line0 = matches!(c0, Curve::Line(_));
    let is_line1 = matches!(c1, Curve::Line(_));

    // Two edges along the same curve (the equal circles where same-radius cylinders stack)
    // share every sample point, so the crossing search below would split them at each one.
    // Their only real split points are each other's ends, found above.
    if !is_line0 && !is_line1 && runs_along(s0, &c0, &c1, snap_tol) {
        return;
    }

    for i0 in 0..(s0.pts_2d.len().saturating_sub(1)) {
        let a0 = s0.pts_2d[i0];
        let a1 = s0.pts_2d[i0 + 1];
        let abox = (a0.min(a1), a0.max(a1));
        let da = a1 - a0;
        let len_a = da.length();
        if len_a <= 1e-12 {
            continue;
        }
        for i1 in 0..(s1.pts_2d.len().saturating_sub(1)) {
            let b0 = s1.pts_2d[i1];
            let b1 = s1.pts_2d[i1 + 1];
            let bbox = (b0.min(b1), b0.max(b1));
            if !bbox_overlap_2d(abox, bbox, snap_tol) {
                continue;
            }
            let db = b1 - b0;
            let len_b = db.length();
            if len_b <= 1e-12 {
                continue;
            }
            let cross = da.perp_dot(db);
            if cross.abs() <= 1e-9 * len_a * len_b {
                continue;
            }
            let diff = b0 - a0;
            let u = diff.perp_dot(db) / cross;
            let v = diff.perp_dot(da) / cross;
            let u_tol = (snap_tol / len_a).min(0.25);
            let v_tol = (snap_tol / len_b).min(0.25);
            if u < -u_tol || u > 1.0 + u_tol || v < -v_tol || v > 1.0 + v_tol {
                continue;
            }
            let uc = u.clamp(0.0, 1.0);
            let vc = v.clamp(0.0, 1.0);
            if (a0 + da * uc).distance(b0 + db * vc) > snap_tol * 2.0 {
                continue;
            }
            let t0_guess = s0.params[i0] + uc * (s0.params[i0 + 1] - s0.params[i0]);
            let t1_guess = s1.params[i1] + vc * (s1.params[i1 + 1] - s1.params[i1]);

            let (t0, t1, pt) = if is_line0 && is_line1 {
                let p0 = c0.subs(t0_guess);
                let p1 = c1.subs(t1_guess);
                if p0.distance(p1) > snap_tol * 2.0 {
                    continue;
                }
                (t0_guess, t1_guess, p0)
            } else {
                let Some(hit) = newton_intersect_2d(&c0, &c1, frame, t0_guess, t1_guess, snap_tol)
                else {
                    continue;
                };
                hit
            };

            let (r0_lo, r0_hi) = c0.range_tuple();
            if t0 > r0_lo + TOLERANCE
                && t0 < r0_hi - TOLERANCE
                && pt.distance(s0.edge.front().point()) > snap_tol
                && pt.distance(s0.edge.back().point()) > snap_tol
            {
                queue.push_split(&s0.edge, pe0, t0, pt);
            }
            let (r1_lo, r1_hi) = c1.range_tuple();
            let pt1 = c1.subs(t1);
            if t1 > r1_lo + TOLERANCE
                && t1 < r1_hi - TOLERANCE
                && pt1.distance(s1.edge.front().point()) > snap_tol
                && pt1.distance(s1.edge.back().point()) > snap_tol
            {
                queue.push_split(&s1.edge, pe1, t1, pt1);
            }
        }
    }
}

/// Whether at least two of `s0`'s segment midpoints lie on `c1`: the two edges run along the
/// same curve rather than crossing it.
fn runs_along(s0: &EdgeSample2D, c0: &Curve, c1: &Curve, snap_tol: f64) -> bool {
    s0.params
        .windows(2)
        .filter(|w| curve_point_distance(c1, c0.subs(0.5 * (w[0] + w[1]))) <= snap_tol)
        .nth(1)
        .is_some()
}

fn find_param_on_tail(curve: &Curve, pt: Point3) -> Option<f64> {
    let (t0, t1) = curve.range_tuple();
    let t = match curve {
        Curve::Line(l) => {
            let d = l.1 - l.0;
            let len2 = d.magnitude2();
            if len2 <= 1e-24 {
                return None;
            }
            ((pt - l.0).dot(d) / len2).clamp(0.0, 1.0)
        }
        other => other
            .search_parameter(pt, None, 20)
            .or_else(|| other.search_nearest_parameter(pt, None, 40))?
            .clamp(t0, t1),
    };
    (t > t0 + TOLERANCE && t < t1 - TOLERANCE).then_some(t)
}

fn apply_edge_splits(
    stores: &mut StoreBundle<'_>,
    queue: EdgeSplitQueue,
    snap_tol: f64,
) -> Result<()> {
    for EdgeSplitEntry {
        geom_edge: orig_geom,
        poly_edge: orig_poly,
        mut candidates,
    } in queue.entries
    {
        if candidates.is_empty() {
            continue;
        }
        candidates.sort_by(|a, b| a.t.total_cmp(&b.t));
        let mut filtered: Vec<Point3> = Vec::with_capacity(candidates.len());
        for cand in candidates {
            if filtered
                .last()
                .is_none_or(|prev| prev.distance(cand.pt) > snap_tol)
            {
                filtered.push(cand.pt);
            }
        }
        let mut curr_geom = orig_geom;
        let mut curr_poly = orig_poly;
        for pt in filtered {
            if pt.distance(curr_geom.front().point()) <= snap_tol
                || pt.distance(curr_geom.back().point()) <= snap_tol
            {
                continue;
            }
            let g_curve = curr_geom.curve();
            let Some(t_g) = find_param_on_tail(&g_curve, pt) else {
                continue;
            };
            let geom_pt = g_curve.subs(t_g);
            if geom_pt.distance(curr_geom.front().point()) <= snap_tol
                || geom_pt.distance(curr_geom.back().point()) <= snap_tol
            {
                continue;
            }
            let p_curve = curr_poly.curve();
            let (pt0, pt1) = p_curve.range_tuple();
            let Some(t_p) = p_curve.search_nearest_parameter(geom_pt, None, 10) else {
                continue;
            };
            if t_p <= pt0 + TOLERANCE || t_p >= pt1 - TOLERANCE {
                continue;
            }
            let poly_pt = p_curve.subs(t_p);
            let gv = Vertex::new(geom_pt);
            let pv = Vertex::new(poly_pt);
            let Some((ge0, ge1)) = curr_geom.cut_with_parameter(&gv, t_g) else {
                return Err(CoreError::InvalidParameter(
                    "brep boolean failed in coplanar split: geometry cut failed".into(),
                ));
            };
            let Some((pe0, pe1)) = curr_poly.cut_with_parameter(&pv, t_p) else {
                return Err(CoreError::InvalidParameter(
                    "brep boolean failed in coplanar split: polygon cut failed".into(),
                ));
            };
            swap_edge_both(
                stores.geom0,
                stores.geom1,
                curr_geom.id(),
                &Wire::from(vec![ge0, ge1.clone()]),
            );
            swap_edge_both(
                stores.poly0,
                stores.poly1,
                curr_poly.id(),
                &Wire::from(vec![pe0, pe1.clone()]),
            );
            curr_geom = ge1;
            curr_poly = pe1;
        }
    }
    Ok(())
}

fn collect_face_vertices(
    geom_store: &super::loops::LoopsStore<Point3, Curve>,
    poly_store: &super::loops::LoopsStore<Point3, PolylineCurve<Point3>>,
    partners: &[Vec<(usize, bool)>],
) -> Vec<VertexPair> {
    let mut seen = HashSet::new();
    let mut out = Vec::new();
    for (face_idx, ps) in partners.iter().enumerate() {
        if ps.is_empty() {
            continue;
        }
        for (gw, pw) in geom_store[face_idx].iter().zip(poly_store[face_idx].iter()) {
            for (ge, pe) in gw.iter().zip(pw.iter()) {
                for (gv, pv) in [
                    (ge.absolute_front(), pe.absolute_front()),
                    (ge.absolute_back(), pe.absolute_back()),
                ] {
                    if seen.insert(gv.id()) {
                        out.push((gv.clone(), pv.clone()));
                    }
                }
            }
        }
    }
    out
}

fn edge_would_collapse(
    geom_store: &super::loops::LoopsStore<Point3, Curve>,
    old_v: &Vertex<Point3>,
    new_v: &Vertex<Point3>,
) -> bool {
    for loops in geom_store {
        for wire in loops.iter() {
            for edge in wire.iter() {
                let f = edge.absolute_front();
                let b = edge.absolute_back();
                if (f == old_v && b == new_v) || (b == old_v && f == new_v) {
                    return true;
                }
            }
        }
    }
    false
}

fn merge_coplanar_vertices(
    stores: &mut StoreBundle<'_>,
    info: &CoplanarInfo,
    snap_tol: f64,
) -> Result<()> {
    let verts0 = collect_face_vertices(stores.geom0, stores.poly0, &info.partners0);
    let verts1 = collect_face_vertices(stores.geom1, stores.poly1, &info.partners1);
    for (gv1, pv1) in verts1 {
        let p1 = gv1.point();
        let mut best: Option<(f64, &VertexPair)> = None;
        for cand in &verts0 {
            let d = p1.distance(cand.0.point());
            if d <= snap_tol && best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, cand));
            }
        }
        if let Some((_, (gv0, pv0))) = best {
            if edge_would_collapse(stores.geom1, &gv1, gv0)
                || edge_would_collapse(stores.geom0, &gv1, gv0)
            {
                continue;
            }
            change_vertex_both(stores.poly0, stores.poly1, &pv1, pv0)?;
            change_vertex_both(stores.geom0, stores.geom1, &gv1, gv0)?;
        }
    }
    Ok(())
}

fn edges_geometrically_coincident(
    e0: &Edge<Point3, Curve>,
    e1: &Edge<Point3, Curve>,
    snap_tol: f64,
) -> bool {
    let f0 = e0.absolute_front();
    let b0 = e0.absolute_back();
    let f1 = e1.absolute_front();
    let b1 = e1.absolute_back();
    let same_ends = (f0 == f1 && b0 == b1) || (f0 == b1 && b0 == f1);
    if !same_ends {
        return false;
    }
    let c0 = e0.curve();
    let c1 = e1.curve();
    if matches!(c0, Curve::Line(_)) && matches!(c1, Curve::Line(_)) {
        return true;
    }
    let (a0, a1) = c0.range_tuple();
    for frac in [0.25, 0.5, 0.75] {
        let p = c0.subs(a0 + (a1 - a0) * frac);
        if curve_point_distance(&c1, p) > snap_tol {
            return false;
        }
    }
    let (b0r, b1r) = c1.range_tuple();
    let mid1 = c1.subs((b0r + b1r) * 0.5);
    curve_point_distance(&c0, mid1) <= snap_tol
}

fn unify_coincident_edges(stores: &mut StoreBundle<'_>, info: &CoplanarInfo, snap_tol: f64) {
    for (face0, partners) in info.partners0.iter().enumerate() {
        for &(face1, _) in partners {
            let pairs0: Vec<EdgePair> = stores.geom0[face0]
                .iter()
                .zip(stores.poly0[face0].iter())
                .flat_map(|(gw, pw)| gw.iter().cloned().zip(pw.iter().cloned()))
                .collect();
            let pairs1: Vec<EdgePair> = stores.geom1[face1]
                .iter()
                .zip(stores.poly1[face1].iter())
                .flat_map(|(gw, pw)| gw.iter().cloned().zip(pw.iter().cloned()))
                .collect();

            for (ge1, pe1) in pairs1 {
                if let Some((ge0, pe0)) = pairs0.iter().find(|(ge0, _)| {
                    ge0.id() != ge1.id() && edges_geometrically_coincident(ge0, &ge1, snap_tol)
                }) {
                    let g_rep = if ge0.front() == ge1.absolute_front()
                        && ge0.back() == ge1.absolute_back()
                    {
                        ge0.clone()
                    } else if ge0.front() == ge1.absolute_back()
                        && ge0.back() == ge1.absolute_front()
                    {
                        ge0.inverse()
                    } else {
                        continue;
                    };
                    let p_rep = if pe0.front() == pe1.absolute_front()
                        && pe0.back() == pe1.absolute_back()
                    {
                        pe0.clone()
                    } else if pe0.front() == pe1.absolute_back()
                        && pe0.back() == pe1.absolute_front()
                    {
                        pe0.inverse()
                    } else {
                        continue;
                    };
                    swap_edge_both(
                        stores.geom0,
                        stores.geom1,
                        ge1.id(),
                        &Wire::from(vec![g_rep]),
                    );
                    swap_edge_both(
                        stores.poly0,
                        stores.poly1,
                        pe1.id(),
                        &Wire::from(vec![p_rep]),
                    );
                }
            }
        }
    }
}

#[derive(Clone)]
struct HalfEdge2D {
    geom_edge: Edge<Point3, Curve>,
    poly_edge: Edge<Point3, PolylineCurve<Point3>>,
    front_id: VertexID<Point3>,
    back_id: VertexID<Point3>,
    start_angle: f64,
    start_probe_angle: f64,
    back_angle: f64,
    back_probe_angle: f64,
}

fn dir_angle_2d(v: DVec2) -> f64 {
    v.y.atan2(v.x).rem_euclid(TAU)
}

fn build_half_edge_2d(
    geom_edge: Edge<Point3, Curve>,
    poly_edge: Edge<Point3, PolylineCurve<Point3>>,
    frame: &PlaneFrame2D,
) -> HalfEdge2D {
    let curve = geom_edge.curve();
    let (t0, t1) = curve.range_tuple();
    let span = (t1 - t0).max(1e-12);
    let delta = span * 0.02;
    let ori = geom_edge.orientation();
    let (t_start, dir_s, t_end, dir_e) = if ori {
        (t0, 1.0, t1, 1.0)
    } else {
        (t1, -1.0, t0, -1.0)
    };
    let p_start = frame.project(geom_edge.front().point());
    let p_end = frame.project(geom_edge.back().point());
    let p_start_probe = frame.project(curve.subs(t_start + delta * dir_s));
    let p_end_probe = frame.project(curve.subs(t_end - delta * dir_e));

    let dv_s = curve.der(t_start) * dir_s;
    let d_start_raw = DVec3::new(dv_s.x, dv_s.y, dv_s.z);
    let d_start_2d = DVec2::new(d_start_raw.dot(frame.u_axis), d_start_raw.dot(frame.v_axis));
    let d_start_probe = p_start_probe - p_start;
    let start_angle = if d_start_2d.length_squared() > 1e-24 {
        dir_angle_2d(d_start_2d)
    } else {
        dir_angle_2d(d_start_probe)
    };
    let start_probe_angle = if d_start_probe.length_squared() > 1e-24 {
        dir_angle_2d(d_start_probe)
    } else {
        start_angle
    };

    let dv_e = curve.der(t_end) * dir_e;
    let d_back_raw = DVec3::new(-dv_e.x, -dv_e.y, -dv_e.z);
    let d_back_2d = DVec2::new(d_back_raw.dot(frame.u_axis), d_back_raw.dot(frame.v_axis));
    let d_back_probe = p_end_probe - p_end;
    let back_angle = if d_back_2d.length_squared() > 1e-24 {
        dir_angle_2d(d_back_2d)
    } else {
        dir_angle_2d(d_back_probe)
    };
    let back_probe_angle = if d_back_probe.length_squared() > 1e-24 {
        dir_angle_2d(d_back_probe)
    } else {
        back_angle
    };

    HalfEdge2D {
        front_id: geom_edge.front().id(),
        back_id: geom_edge.back().id(),
        geom_edge,
        poly_edge,
        start_angle,
        start_probe_angle,
        back_angle,
        back_probe_angle,
    }
}

fn turn_key_cw(curr: &HalfEdge2D, cand: &HalfEdge2D) -> (u8, f64) {
    let is_twin = if cand.geom_edge.id() == curr.geom_edge.id()
        && cand.geom_edge.orientation() != curr.geom_edge.orientation()
    {
        1u8
    } else {
        0u8
    };
    let d0 = (curr.back_angle - cand.start_angle).rem_euclid(TAU);
    let angle_key = if d0 <= 1e-7 || d0 >= TAU - 1e-7 {
        let dp = (curr.back_probe_angle - cand.start_probe_angle).rem_euclid(TAU);
        if dp <= 1e-12 { TAU } else { dp }
    } else {
        d0
    };
    (is_twin, angle_key)
}

fn extract_planar_overlay_wires(half_edges: &[HalfEdge2D]) -> Result<Vec<WirePair>> {
    let mut outgoing: HashMap<VertexID<Point3>, Vec<usize>> = HashMap::new();
    for (idx, he) in half_edges.iter().enumerate() {
        outgoing.entry(he.front_id).or_default().push(idx);
    }

    let mut used = vec![false; half_edges.len()];
    let mut cycles = Vec::new();

    for start in 0..half_edges.len() {
        if used[start] {
            continue;
        }
        let mut curr = start;
        let mut cycle = Vec::new();
        loop {
            if used[curr] {
                if curr == start {
                    break;
                }
                return Err(CoreError::InvalidParameter(
                    "brep boolean failed in coplanar overlay: non-manifold half-edge cycle".into(),
                ));
            }
            used[curr] = true;
            cycle.push(curr);
            let v_next = half_edges[curr].back_id;
            let Some(outs) = outgoing.get(&v_next) else {
                return Err(CoreError::InvalidParameter(
                    "brep boolean failed in coplanar overlay: dangling half-edge endpoint".into(),
                ));
            };
            let next_he = outs
                .iter()
                .copied()
                .filter(|&idx| !used[idx] || idx == start)
                .min_by(|&a, &b| {
                    let ka = turn_key_cw(&half_edges[curr], &half_edges[a]);
                    let kb = turn_key_cw(&half_edges[curr], &half_edges[b]);
                    ka.0.cmp(&kb.0)
                        .then_with(|| ka.1.total_cmp(&kb.1))
                        .then_with(|| a.cmp(&b))
                })
                .ok_or_else(|| {
                    CoreError::InvalidParameter(
                        "brep boolean failed in coplanar overlay: no outgoing edge at vertex"
                            .into(),
                    )
                })?;
            curr = next_he;
            if curr == start {
                break;
            }
        }
        if cycle.is_empty()
            || (cycle.len() == 2
                && half_edges[cycle[0]].geom_edge.id() == half_edges[cycle[1]].geom_edge.id())
        {
            return Err(CoreError::InvalidParameter(
                "brep boolean failed in coplanar overlay: degenerate boundary loop".into(),
            ));
        }
        let g_edges: Vec<_> = cycle
            .iter()
            .map(|&idx| half_edges[idx].geom_edge.clone())
            .collect();
        let p_edges: Vec<_> = cycle
            .iter()
            .map(|&idx| half_edges[idx].poly_edge.clone())
            .collect();
        let gw: Wire<Point3, Curve> = g_edges.into();
        let pw: Wire<Point3, PolylineCurve<Point3>> = p_edges.into();
        if !gw.is_closed() || !gw.is_simple() {
            return Err(CoreError::InvalidParameter(
                "brep boolean failed in coplanar overlay: extracted non-simple boundary loop"
                    .into(),
            ));
        }
        cycles.push((gw, pw));
    }

    Ok(cycles)
}

struct WireSnapshot {
    geom: Vec<Vec<Wire<Point3, Curve>>>,
    poly: Vec<Vec<Wire<Point3, PolylineCurve<Point3>>>>,
}

fn snapshot_wires(
    geom_store: &super::loops::LoopsStore<Point3, Curve>,
    poly_store: &super::loops::LoopsStore<Point3, PolylineCurve<Point3>>,
) -> WireSnapshot {
    WireSnapshot {
        geom: geom_store
            .iter()
            .map(|loops| loops.iter().map(|bw| (**bw).clone()).collect())
            .collect(),
        poly: poly_store
            .iter()
            .map(|loops| loops.iter().map(|bw| (**bw).clone()).collect())
            .collect(),
    }
}

fn imprint_interior_side(
    orig_faces: &[Option<PlanarFace2D>],
    partners: &[Vec<(usize, bool)>],
    own_snap: &WireSnapshot,
    other_snap: &WireSnapshot,
    geom_store: &mut super::loops::LoopsStore<Point3, Curve>,
    poly_store: &mut super::loops::LoopsStore<Point3, PolylineCurve<Point3>>,
    boundary_tol: f64,
) -> Result<()> {
    for (face_idx, partner_list) in partners.iter().enumerate() {
        if partner_list.is_empty() {
            continue;
        }
        let Some(orig_face) = orig_faces.get(face_idx).and_then(|f| f.as_ref()) else {
            continue;
        };
        let mut half_edges = Vec::new();
        let mut seen_ids = HashSet::new();
        for (gw, pw) in own_snap.geom[face_idx]
            .iter()
            .zip(own_snap.poly[face_idx].iter())
        {
            for (ge, pe) in gw.iter().zip(pw.iter()) {
                seen_ids.insert(ge.id());
                half_edges.push(build_half_edge_2d(ge.clone(), pe.clone(), &orig_face.frame));
            }
        }

        let mut added_interior = false;
        for &(partner_idx, _) in partner_list {
            for (gw, pw) in other_snap.geom[partner_idx]
                .iter()
                .zip(other_snap.poly[partner_idx].iter())
            {
                for (ge, pe) in gw.iter().zip(pw.iter()) {
                    if !seen_ids.insert(ge.id()) {
                        continue;
                    }
                    let c = ge.curve();
                    let (t0, t1) = c.range_tuple();
                    let mid = c.subs((t0 + t1) * 0.5);
                    if orig_face.contains_strict(mid, boundary_tol) {
                        added_interior = true;
                        let ge_fwd = ge.absolute_clone();
                        let pe_fwd = if ge.orientation() == pe.orientation() {
                            pe.absolute_clone()
                        } else {
                            pe.absolute_clone().inverse()
                        };
                        let ge_rev = ge_fwd.inverse();
                        let pe_rev = pe_fwd.inverse();
                        half_edges.push(build_half_edge_2d(ge_fwd, pe_fwd, &orig_face.frame));
                        half_edges.push(build_half_edge_2d(ge_rev, pe_rev, &orig_face.frame));
                    }
                }
            }
        }

        if !added_interior {
            continue;
        }

        let new_wires = extract_planar_overlay_wires(&half_edges)?;
        let mut new_g_loops = Vec::with_capacity(new_wires.len());
        let mut new_p_loops = Vec::with_capacity(new_wires.len());
        for (gw, pw) in new_wires {
            new_g_loops.push(BoundaryWire::new(gw, ShapesOpStatus::Unknown));
            new_p_loops.push(BoundaryWire::new(pw, ShapesOpStatus::Unknown));
        }
        *geom_store[face_idx] = new_g_loops;
        *poly_store[face_idx] = new_p_loops;
    }
    Ok(())
}

pub(crate) struct CoplanarImprintInput<'a> {
    pub(crate) shell0: &'a Shell<Point3, Curve, Surface>,
    pub(crate) shell1: &'a Shell<Point3, Curve, Surface>,
    pub(crate) bboxes0: &'a [BBox3],
    pub(crate) bboxes1: &'a [BBox3],
    pub(crate) cull_tol: f64,
    pub(crate) snap_tol: f64,
    pub(crate) tol: f64,
}

pub(crate) fn imprint_coplanar_faces(
    input: &CoplanarImprintInput<'_>,
    stores: &mut StoreBundle<'_>,
) -> Result<CoplanarInfo> {
    let CoplanarImprintInput {
        shell0,
        shell1,
        bboxes0,
        bboxes1,
        cull_tol,
        snap_tol,
        tol,
    } = *input;
    let mut info = CoplanarInfo::empty(shell0.len(), shell1.len());
    let tol_plane = TOLERANCE;
    let snap_tol = snap_tol.min(tol_plane);

    let planar0: Vec<Option<PlanarFace2D>> = shell0
        .iter()
        .map(|f| PlanarFace2D::from_face(f, tol))
        .collect();
    let planar1: Vec<Option<PlanarFace2D>> = shell1
        .iter()
        .map(|f| PlanarFace2D::from_face(f, tol))
        .collect();

    let mut pairs = Vec::new();
    for (i, pf0_opt) in planar0.iter().enumerate() {
        let Some(pf0) = pf0_opt else {
            continue;
        };
        for (j, pf1_opt) in planar1.iter().enumerate() {
            let Some(pf1) = pf1_opt else {
                continue;
            };
            if !bboxes0[i].overlaps(&bboxes1[j], cull_tol) {
                continue;
            }
            let n0 = pf0.frame.outward_normal;
            let n1 = pf1.frame.outward_normal;
            if n0.cross(n1).length() > 1e-6 {
                continue;
            }
            let delta = pf1.frame.origin - pf0.frame.origin;
            if delta.dot(n0).abs() > tol_plane || delta.dot(n1).abs() > tol_plane {
                continue;
            }
            let pf1_in_0 = projected_face_bbox_2d(pf1, &pf0.frame);
            if !bbox_overlap_2d(pf0.bbox_2d, pf1_in_0, snap_tol) {
                continue;
            }
            let same_dir = n0.dot(n1) > 0.0;
            info.partners0[i].push((j, same_dir));
            info.partners1[j].push((i, same_dir));
            pairs.push((i, j));
        }
    }

    if pairs.is_empty() {
        return Ok(info);
    }

    for (i, pf0) in planar0.into_iter().enumerate() {
        if !info.partners0[i].is_empty() {
            info.faces0[i] = pf0;
        }
    }
    for (j, pf1) in planar1.into_iter().enumerate() {
        if !info.partners1[j].is_empty() {
            info.faces1[j] = pf1;
        }
    }

    let div_tol = (tol * 0.05).clamp(1e-4, 2e-3);
    let mut split_queue = EdgeSplitQueue::new();

    for &(i, j) in &pairs {
        let Some(pf0) = info.faces0[i].as_ref() else {
            continue;
        };
        let frame = &pf0.frame;

        let edges0: Vec<(EdgeSample2D, Edge<Point3, PolylineCurve<Point3>>)> = stores.geom0[i]
            .iter()
            .zip(stores.poly0[i].iter())
            .flat_map(|(gw, pw)| {
                gw.iter()
                    .zip(pw.iter())
                    .map(|(ge, pe)| (sample_edge_2d(ge, frame, div_tol), pe.clone()))
            })
            .collect();
        let edges1: Vec<(EdgeSample2D, Edge<Point3, PolylineCurve<Point3>>)> = stores.geom1[j]
            .iter()
            .zip(stores.poly1[j].iter())
            .flat_map(|(gw, pw)| {
                gw.iter()
                    .zip(pw.iter())
                    .map(|(ge, pe)| (sample_edge_2d(ge, frame, div_tol), pe.clone()))
            })
            .collect();

        for (s0, pe0) in &edges0 {
            for (s1, pe1) in &edges1 {
                if s0.edge.id() == s1.edge.id() {
                    continue;
                }
                find_edge_pair_splits(s0, pe0, s1, pe1, frame, snap_tol, &mut split_queue);
            }
        }
    }

    apply_edge_splits(stores, split_queue, snap_tol)?;
    merge_coplanar_vertices(stores, &info, snap_tol)?;
    unify_coincident_edges(stores, &info, snap_tol);

    let snap0 = snapshot_wires(stores.geom0, stores.poly0);
    let snap1 = snapshot_wires(stores.geom1, stores.poly1);
    let boundary_tol = (snap_tol * 2.0).max(TOLERANCE * 2.0);

    imprint_interior_side(
        &info.faces0,
        &info.partners0,
        &snap0,
        &snap1,
        stores.geom0,
        stores.poly0,
        boundary_tol,
    )?;
    imprint_interior_side(
        &info.faces1,
        &info.partners1,
        &snap1,
        &snap0,
        stores.geom1,
        stores.poly1,
        boundary_tol,
    )?;

    let mut coplanar_verts = HashSet::new();
    for (idx, partners) in info.partners0.iter().enumerate() {
        if !partners.is_empty() {
            for wire in stores.geom0[idx].iter() {
                for edge in wire.iter() {
                    coplanar_verts.insert(edge.front().id());
                    coplanar_verts.insert(edge.back().id());
                }
            }
        }
    }
    for (idx, partners) in info.partners1.iter().enumerate() {
        if !partners.is_empty() {
            for wire in stores.geom1[idx].iter() {
                for edge in wire.iter() {
                    coplanar_verts.insert(edge.front().id());
                    coplanar_verts.insert(edge.back().id());
                }
            }
        }
    }
    for idx in 0..info.touched0.len() {
        info.touched0[idx] = !info.partners0[idx].is_empty()
            || stores.geom0[idx].iter().any(|w| {
                w.iter().any(|e| {
                    coplanar_verts.contains(&e.front().id())
                        || coplanar_verts.contains(&e.back().id())
                })
            });
    }
    for idx in 0..info.touched1.len() {
        info.touched1[idx] = !info.partners1[idx].is_empty()
            || stores.geom1[idx].iter().any(|w| {
                w.iter().any(|e| {
                    coplanar_verts.contains(&e.front().id())
                        || coplanar_verts.contains(&e.back().id())
                })
            });
    }

    Ok(info)
}

fn point_on_loops_boundary(
    geom_loops: &Loops<Point3, Curve>,
    poly_loops: &Loops<Point3, PolylineCurve<Point3>>,
    pt: Point3,
    line_tol: f64,
    curved_tol: f64,
) -> bool {
    for (gw, pw) in geom_loops.iter().zip(poly_loops.iter()) {
        for (ge, pe) in gw.iter().zip(pw.iter()) {
            let g_curve = ge.curve();
            let tol = if matches!(g_curve, Curve::Line(_)) {
                line_tol
            } else {
                curved_tol
            };
            if curve_point_distance(&g_curve, pt) <= tol {
                return true;
            }
            let p_curve = pe.curve();
            if poly_point_distance(&p_curve, pt) <= tol {
                return true;
            }
        }
    }
    false
}

fn poly_matches_loops_boundary(
    geom_loops: &Loops<Point3, Curve>,
    poly_loops: &Loops<Point3, PolylineCurve<Point3>>,
    poly: &PolylineCurve<Point3>,
    vertex_tol: f64,
    curved_end_tol: f64,
    curved_mid_tol: f64,
) -> bool {
    let n = poly.len();
    for (idx, &p) in poly.iter().enumerate() {
        let is_end = idx == 0 || idx + 1 == n;
        let c_tol = if is_end { curved_end_tol } else { vertex_tol };
        if !point_on_loops_boundary(geom_loops, poly_loops, p, vertex_tol, c_tol) {
            return false;
        }
        if idx + 1 < n {
            let q = poly[idx + 1];
            for frac in [0.25, 0.5, 0.75] {
                let sample = p + (q - p) * frac;
                if !point_on_loops_boundary(
                    geom_loops,
                    poly_loops,
                    sample,
                    vertex_tol,
                    curved_mid_tol,
                ) {
                    return false;
                }
            }
        }
    }
    true
}

pub(crate) struct FaceLoopRef<'a> {
    pub(crate) geom: &'a Loops<Point3, Curve>,
    pub(crate) poly: &'a Loops<Point3, PolylineCurve<Point3>>,
}

#[derive(Clone, Copy)]
pub(crate) struct GrazingTols {
    vertex_tol: f64,
    curved_end_tol: f64,
    curved_mid_tol: f64,
}

impl GrazingTols {
    pub(crate) fn for_leader(tol: f64) -> Self {
        let vertex_tol = TOLERANCE * 2.0;
        Self {
            vertex_tol,
            curved_end_tol: (tol * 0.5).max(5e-4),
            curved_mid_tol: (tol * 2.0).max(vertex_tol),
        }
    }

    pub(crate) fn for_mesh_polyline(tol: f64) -> Self {
        let leader = Self::for_leader(tol);
        Self {
            vertex_tol: (tol * 0.1).clamp(5e-5, 1e-3),
            ..leader
        }
    }
}

fn classify_boundary_fit(
    face: FaceLoopRef<'_>,
    poly: &PolylineCurve<Point3>,
    tols: GrazingTols,
) -> (bool, bool) {
    if !poly_matches_loops_boundary(
        face.geom,
        face.poly,
        poly,
        tols.vertex_tol,
        tols.curved_end_tol,
        tols.curved_mid_tol,
    ) {
        return (false, false);
    }
    let tight = poly_matches_loops_boundary(
        face.geom,
        face.poly,
        poly,
        tols.vertex_tol,
        tols.vertex_tol,
        tols.curved_mid_tol,
    );
    (tight, true)
}

pub(crate) fn is_boundary_grazing_polyline(
    face0: FaceLoopRef<'_>,
    face1: FaceLoopRef<'_>,
    poly: &PolylineCurve<Point3>,
    tols: GrazingTols,
) -> bool {
    if poly.len() < 2 {
        return true;
    }
    let (tight0, loose0) = classify_boundary_fit(face0, poly, tols);
    if !loose0 {
        return false;
    }
    let (tight1, loose1) = classify_boundary_fit(face1, poly, tols);
    (tight0 && loose1) || (loose0 && tight1)
}
