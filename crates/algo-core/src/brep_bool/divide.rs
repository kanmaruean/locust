use std::collections::{HashMap, HashSet, VecDeque};
use std::ops::Deref;

use truck_modeling::{
    BoundedCurve, Curve, InnerSpace, MetricSpace, Origin, ParameterDivision1D, ParametricCurve,
    ParametricSurface, Point2, Point3, PolylineCurve, Surface, TOLERANCE, Tolerance,
};
use truck_topology::{Edge, EdgeID, Face, FaceID, Shell, Wire};

use crate::error::{CoreError, Result};
use crate::surface_search::{search_nearest_parameter, search_parameter};

use super::intersection::{SurfaceSeed, double_projection_with_fallback};
use super::loops::{BoundaryWire, Loops, LoopsStore, ShapesOpStatus};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FaceClassification {
    Unknown,
    And,
    Or,
    CoplanarSame,
    CoplanarOpposite,
}

impl From<ShapesOpStatus> for FaceClassification {
    fn from(status: ShapesOpStatus) -> Self {
        match status {
            ShapesOpStatus::Unknown => Self::Unknown,
            ShapesOpStatus::And => Self::And,
            ShapesOpStatus::Or => Self::Or,
        }
    }
}

pub(crate) struct ClassifiedShells<P, C, S> {
    pub(crate) and: Shell<P, C, S>,
    pub(crate) or: Shell<P, C, S>,
    pub(crate) unknown: Shell<P, C, S>,
    pub(crate) coplanar_same: Shell<P, C, S>,
    pub(crate) coplanar_opposite: Shell<P, C, S>,
}

#[derive(Clone, Debug)]
pub(crate) struct FacesClassification<P, C, S> {
    shell: Shell<P, C, S>,
    status: HashMap<FaceID<S>, FaceClassification>,
    source_face: HashMap<FaceID<S>, usize>,
}

impl<P, C, S> Default for FacesClassification<P, C, S> {
    fn default() -> Self {
        Self {
            shell: Default::default(),
            status: HashMap::default(),
            source_face: HashMap::default(),
        }
    }
}

pub(crate) fn shell_connected_components<P, C, S>(shell: &Shell<P, C, S>) -> Vec<Shell<P, C, S>> {
    shell_components_split_at(shell, &HashSet::new())
}

/// The connected components of `shell`, with faces joined only across edges not in `blocked`.
pub(crate) fn shell_components_split_at<P, C, S>(
    shell: &Shell<P, C, S>,
    blocked: &HashSet<EdgeID<C>>,
) -> Vec<Shell<P, C, S>> {
    let n = shell.len();
    if n == 0 {
        return Vec::new();
    }
    let mut edge_faces: HashMap<EdgeID<C>, Vec<usize>> = HashMap::new();
    for (fi, face) in shell.iter().enumerate() {
        for edge in face.edge_iter() {
            if blocked.contains(&edge.id()) {
                continue;
            }
            edge_faces.entry(edge.id()).or_default().push(fi);
        }
    }
    let mut visited = vec![false; n];
    let mut components = Vec::new();
    let mut queue = VecDeque::new();
    for start in 0..n {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        queue.push_back(start);
        let mut comp_indices = Vec::new();
        while let Some(curr) = queue.pop_front() {
            comp_indices.push(curr);
            for edge in shell[curr].edge_iter() {
                if let Some(nbrs) = edge_faces.get(&edge.id()) {
                    for &nbr in nbrs {
                        if !visited[nbr] {
                            visited[nbr] = true;
                            queue.push_back(nbr);
                        }
                    }
                }
            }
        }
        comp_indices.sort_unstable();
        components.push(comp_indices.into_iter().map(|i| shell[i].clone()).collect());
    }
    components
}

impl<P, C, S> FacesClassification<P, C, S> {
    pub(crate) fn push(&mut self, face: Face<P, C, S>, status: FaceClassification, source: usize) {
        let id = face.id();
        self.status.insert(id, status);
        self.source_face.insert(id, source);
        self.shell.push(face);
    }

    pub(crate) fn faces(&self) -> &Shell<P, C, S> {
        &self.shell
    }

    pub(crate) fn source_of(&self, id: &FaceID<S>) -> Option<usize> {
        self.source_face.get(id).copied()
    }

    pub(crate) fn set_status(&mut self, id: FaceID<S>, status: FaceClassification) {
        self.status.insert(id, status);
    }

    pub(crate) fn partition_shells(&self) -> ClassifiedShells<P, C, S> {
        let mut and = Shell::new();
        let mut or = Shell::new();
        let mut unknown = Shell::new();
        let mut coplanar_same = Shell::new();
        let mut coplanar_opposite = Shell::new();
        for face in &self.shell {
            match self
                .status
                .get(&face.id())
                .copied()
                .unwrap_or(FaceClassification::Unknown)
            {
                FaceClassification::And => and.push(face.clone()),
                FaceClassification::Or => or.push(face.clone()),
                FaceClassification::Unknown => unknown.push(face.clone()),
                FaceClassification::CoplanarSame => coplanar_same.push(face.clone()),
                FaceClassification::CoplanarOpposite => coplanar_opposite.push(face.clone()),
            }
        }
        ClassifiedShells {
            and,
            or,
            unknown,
            coplanar_same,
            coplanar_opposite,
        }
    }

    /// Gives each unknown component the status of the classified faces it borders, where it
    /// borders only one kind. Faces are not joined, nor take a status, across `blocked` edges.
    pub(crate) fn integrate_by_component(&mut self, blocked: &HashSet<EdgeID<C>>) {
        let ClassifiedShells {
            and, or, unknown, ..
        } = self.partition_shells();
        if unknown.is_empty() {
            return;
        }
        let and_edges: HashSet<EdgeID<C>> = and
            .extract_boundaries()
            .into_iter()
            .flatten()
            .map(|e| e.id())
            .collect();
        let or_edges: HashSet<EdgeID<C>> = or
            .extract_boundaries()
            .into_iter()
            .flatten()
            .map(|e| e.id())
            .collect();

        for comp in shell_components_split_at(&unknown, blocked) {
            let boundary = comp.extract_boundaries();
            if boundary.is_empty() {
                continue;
            }
            let open = |edge: &&Edge<P, C>| !blocked.contains(&edge.id());
            let touches_and = boundary
                .iter()
                .flatten()
                .filter(open)
                .any(|edge| and_edges.contains(&edge.id()));
            let touches_or = boundary
                .iter()
                .flatten()
                .filter(open)
                .any(|edge| or_edges.contains(&edge.id()));

            let target = match (touches_and, touches_or) {
                (true, false) => Some(FaceClassification::And),
                (false, true) => Some(FaceClassification::Or),
                _ => None,
            };
            if let Some(status) = target {
                for face in &comp {
                    if let Some(slot) = self.status.get_mut(&face.id()) {
                        *slot = status;
                    }
                }
            }
        }
    }
}

pub(crate) fn unwrap_period(val: f64, prev: f64, period: Option<f64>) -> f64 {
    let Some(period) = period else {
        return val;
    };
    (-2..=2)
        .map(|k| val + k as f64 * period)
        .min_by(|a, b| (a - prev).abs().total_cmp(&(b - prev).abs()))
        .unwrap_or(val)
}

fn safe_curve_division(curve: &Curve, tol: f64) -> PolylineCurve<Point3> {
    match curve {
        Curve::IntersectionCurve(ic) => {
            let mut pts = Vec::new();
            let leader = ic.leader();
            let (t0, t1) = curve.range_tuple();
            let (ts, _) = leader.parameter_division((t0, t1), tol);
            let mut hint0 = None;
            let mut hint1 = None;
            let max_drift = (tol * 4.0).max(1e-4);
            for (idx, &t) in ts.iter().enumerate() {
                let seed = leader.subs(t);
                let mut der = leader.der(t);
                if der.magnitude2() <= 1e-24 && idx + 1 < ts.len() {
                    der = leader.subs(ts[idx + 1]) - seed;
                }
                let proj = if der.magnitude2() > 1e-24 {
                    double_projection_with_fallback(
                        SurfaceSeed::new(ic.surface0(), hint0),
                        SurfaceSeed::new(ic.surface1(), hint1),
                        seed,
                        der.normalize(),
                        60,
                        max_drift,
                    )
                } else {
                    None
                };
                if let Some((q, p0, p1)) = proj {
                    hint0 = Some((p0.x, p0.y));
                    hint1 = Some((p1.x, p1.y));
                    pts.push(q);
                } else {
                    pts.push(seed);
                }
            }
            if pts.len() < 2 {
                pts = vec![curve.front(), curve.back()];
            }
            PolylineCurve(pts)
        }
        other => {
            let div = other.parameter_division(other.range_tuple(), tol).1;
            PolylineCurve(div)
        }
    }
}

fn search_surface_uv(
    surface: &Surface,
    pt: Point3,
    hint: Option<(f64, f64)>,
    near_tol: f64,
) -> Option<(f64, f64)> {
    search_parameter(surface, pt, hint, 100)
        .or_else(|| search_parameter(surface, pt, None, 100))
        .or_else(|| {
            let uv = search_nearest_parameter(surface, pt, hint, 50)
                .or_else(|| search_nearest_parameter(surface, pt, None, 50))?;
            (surface.subs(uv.0, uv.1).distance(pt) <= near_tol).then_some(uv)
        })
}

fn create_parameter_boundary(
    face: &Face<Point3, Curve, Surface>,
    wire: &Wire<Point3, Curve>,
    polys: &mut HashMap<EdgeID<Curve>, PolylineCurve<Point3>>,
    tol: f64,
) -> Result<PolylineCurve<Point2>> {
    let surface = face.surface();
    let (up, vp) = (surface.u_period(), surface.v_period());
    let (urange, vrange) = surface.try_range_tuple();
    let div_tol = if up.is_some() || vp.is_some() {
        tol.min(0.05)
    } else {
        tol
    };
    let near_tol = (tol * 0.1).max(TOLERANCE * 100.0);

    let front_vert = wire.front_vertex().ok_or_else(|| {
        CoreError::InvalidParameter("brep boolean failed in divide_faces: empty face wire".into())
    })?;
    let start_pt = front_vert.point();
    let first_uv = search_surface_uv(&surface, start_pt, None, near_tol).ok_or_else(|| {
        CoreError::InvalidParameter(format!(
            "brep boolean failed in divide_faces: parameter search failed at wire start {start_pt:?}"
        ))
    })?;

    let mut vec = vec![Point2::new(first_uv.0, first_uv.1)];
    for edge in wire.edge_iter() {
        let mut poly = polys
            .entry(edge.id())
            .or_insert_with(|| safe_curve_division(&edge.curve(), div_tol))
            .clone();
        if (up.is_some() || vp.is_some()) && poly.len() == 2 {
            let curve = edge.curve();
            let (t0, t1) = curve.range_tuple();
            poly = PolylineCurve(vec![poly[0], curve.subs((t0 + t1) * 0.5), poly[1]]);
        }

        let mut prev = *vec.last().ok_or_else(|| {
            CoreError::InvalidParameter("brep boolean failed in divide_faces: empty UV loop".into())
        })?;
        let mut step_uv = |q: &Point3| -> Result<Vec<Point2>> {
            let (mut u, mut v) = search_surface_uv(&surface, *q, Some((prev.x, prev.y)), near_tol)
                .ok_or_else(|| {
                    CoreError::InvalidParameter(format!(
                        "brep boolean failed in divide_faces: parameter search failed near {q:?}"
                    ))
                })?;
            u = unwrap_period(u, prev.x, up);
            v = unwrap_period(v, prev.y, vp);

            let out = if !prev.x.near(&u) && surface.uder(prev.x, prev.y).so_small() {
                vec![Point2::new(u, prev.y), Point2::new(u, v)]
            } else if !prev.y.near(&v) && surface.vder(prev.x, prev.y).so_small() {
                vec![Point2::new(prev.x, v), Point2::new(u, v)]
            } else {
                vec![Point2::new(u, v)]
            };
            prev = Point2::new(u, v);
            Ok(out)
        };

        if edge.orientation() {
            for q in poly.iter().skip(1) {
                vec.extend(step_uv(q)?);
            }
        } else {
            for q in poly.iter().rev().skip(1) {
                vec.extend(step_uv(q)?);
            }
        }
    }

    if !vec.is_empty() {
        let grav = vec.iter().fold(Point2::new(0.0, 0.0), |acc, p| {
            Point2::new(acc.x + p.x, acc.y + p.y)
        }) / vec.len() as f64;
        if let (Some(up), Some((u0, _))) = (up, urange) {
            let shift = ((grav.x - u0) / up).floor() * up;
            for p in &mut vec {
                p.x -= shift;
            }
        }
        if let (Some(vp), Some((v0, _))) = (vp, vrange) {
            let shift = ((grav.y - v0) / vp).floor() * vp;
            for p in &mut vec {
                p.y -= shift;
            }
        }
        if let Some(&last) = vec.last()
            && !vec[0].near(&last)
            && (surface.uder(last.x, last.y).so_small() || surface.vder(last.x, last.y).so_small())
        {
            vec.push(vec[0]);
        }
    }

    Ok(PolylineCurve(vec))
}

/// The parameter domain of a face: tells whether a point of its surface lies inside it.
pub(crate) struct FaceDomain {
    surface: Surface,
    wires: Vec<PolylineCurve<Point2>>,
    near_tol: f64,
}

impl FaceDomain {
    pub(crate) fn new(face: &Face<Point3, Curve, Surface>, tol: f64) -> Option<Self> {
        let mut polys = HashMap::new();
        let wires = face
            .boundaries()
            .iter()
            .map(|wire| create_parameter_boundary(face, wire, &mut polys, tol).ok())
            .collect::<Option<Vec<_>>>()?;
        Some(Self {
            surface: face.surface(),
            wires,
            near_tol: (tol * 0.1).max(TOLERANCE * 100.0),
        })
    }

    /// Whether `point`, which lies on the face's surface, is inside the face.
    pub(crate) fn contains(&self, point: Point3) -> bool {
        let Some((u, v)) = search_surface_uv(&self.surface, point, None, self.near_tol) else {
            return false;
        };
        let (up, vp) = (self.surface.u_period(), self.surface.v_period());
        let ku_range = if up.is_some() { -1..=1 } else { 0..=0 };
        let kv_range = if vp.is_some() { -1..=1 } else { 0..=0 };
        let (up, vp) = (up.unwrap_or(0.0), vp.unwrap_or(0.0));
        let crossings = self
            .wires
            .iter()
            .filter(|wire| {
                ku_range.clone().any(|ku| {
                    kv_range
                        .clone()
                        .any(|kv| wire.include(Point2::new(u + ku as f64 * up, v + kv as f64 * vp)))
                })
            })
            .count();
        crossings % 2 == 1
    }
}

#[derive(Clone, Debug)]
struct WireChunk<'a, C> {
    poly: PolylineCurve<Point2>,
    wire: &'a BoundaryWire<Point3, C>,
}

fn poly_include_periodic(
    outer: &PolylineCurve<Point2>,
    hole: &PolylineCurve<Point2>,
    u_period: Option<f64>,
    v_period: Option<f64>,
) -> bool {
    let ku_range = if u_period.is_some() { -1..=1 } else { 0..=0 };
    let kv_range = if v_period.is_some() { -1..=1 } else { 0..=0 };
    let up = u_period.unwrap_or(0.0);
    let vp = v_period.unwrap_or(0.0);

    let mut probe_pts: Vec<Point2> = Vec::with_capacity(6);
    if hole.len() >= 2 {
        probe_pts.push(Point2::new(
            (hole[0].x + hole[1].x) * 0.5,
            (hole[0].y + hole[1].y) * 0.5,
        ));
    }
    for &p in hole.iter().take(4) {
        probe_pts.push(p);
    }

    for pt in probe_pts {
        for ku in ku_range.clone() {
            for kv in kv_range.clone() {
                let shifted = Point2::new(pt.x + ku as f64 * up, pt.y + kv as f64 * vp);
                if outer.include(shifted) {
                    return true;
                }
            }
        }
    }
    false
}

type FaceWithShapesOpStatus = (Face<Point3, Curve, Surface>, ShapesOpStatus);

fn divide_one_face(
    face_idx: usize,
    face: &Face<Point3, Curve, Surface>,
    loops: &Loops<Point3, Curve>,
    tol: f64,
) -> Result<Vec<FaceWithShapesOpStatus>> {
    for (w_idx, wire) in loops.iter().enumerate() {
        let edges: Vec<_> = wire.edge_iter().collect();
        let n = edges.len();
        if n >= 2 {
            for i in 0..n {
                let a = &edges[i];
                let b = &edges[(i + 1) % n];
                if a.id() == b.id() && a.orientation() != b.orientation() {
                    return Err(CoreError::InvalidParameter(format!(
                        "brep boolean failed in divide_faces: unclosed slit on wire {w_idx} (incomplete intersection curve)"
                    )));
                }
            }
        }
    }

    let (mut pre_faces, mut negative_wires) = (Vec::new(), Vec::new());
    let mut map = HashMap::default();
    let mut saw_zero_area = false;
    for wire in loops.iter() {
        let poly = create_parameter_boundary(face, wire, &mut map, tol)?;
        let area = poly.area();
        if !area.is_finite() {
            return Err(CoreError::InvalidParameter(
                "brep boolean failed in divide_faces: wire bounds non-finite parametric area"
                    .into(),
            ));
        }
        if area.abs() <= 1e-12 {
            saw_zero_area = true;
            continue;
        }
        if area > 0.0 {
            pre_faces.push(vec![WireChunk { poly, wire }]);
        } else {
            negative_wires.push(WireChunk { poly, wire });
        }
    }
    if pre_faces.is_empty() && saw_zero_area {
        return Err(CoreError::InvalidParameter(
            "brep boolean failed in divide_faces: wire bounds zero parametric area".into(),
        ));
    }

    let surface = face.surface();
    let (up, vp) = (surface.u_period(), surface.v_period());
    for chunk in negative_wires {
        let hole_area = chunk.poly.area();
        let hole_verts: HashSet<_> = chunk.wire.vertex_iter().map(|v| v.id()).collect();
        let host = pre_faces
            .iter_mut()
            .filter(|cand| {
                cand[0].poly.area() + hole_area > 1e-12
                    && !cand[0].wire.vertex_iter().any(|v| hole_verts.contains(&v.id()))
                    && poly_include_periodic(&cand[0].poly, &chunk.poly, up, vp)
            })
            .min_by(|a, b| a[0].poly.area().total_cmp(&b[0].poly.area()))
            .ok_or_else(|| {
                CoreError::InvalidParameter(
                    "brep boolean failed in divide_faces: inner hole wire fell outside all outer loops"
                        .into(),
                )
            })?;
        host.push(chunk);
    }

    let mut out = Vec::with_capacity(pre_faces.len());
    for pre_face in pre_faces {
        let status = pre_face
            .iter()
            .find(|chunk| chunk.wire.status() != ShapesOpStatus::Unknown)
            .map_or(ShapesOpStatus::Unknown, |chunk| chunk.wire.status());
        let wires: Vec<Wire<Point3, Curve>> = pre_face
            .into_iter()
            .map(|chunk| chunk.wire.deref().clone())
            .collect();
        let mut new_face = Face::try_new(wires.clone(), surface.clone()).map_err(|e| {
            let wire_info: Vec<String> = wires
                .iter()
                .enumerate()
                .map(|(wi, w)| {
                    let verts: Vec<_> = w.vertex_iter().map(|v| format!("{:?}@({:.3},{:.3},{:.3})", v.id(), v.point().x, v.point().y, v.point().z)).collect();
                    format!("w{wi}[closed={},simple={},verts={verts:?}]", w.is_closed(), w.is_simple())
                })
                .collect();
            CoreError::InvalidParameter(format!(
                "brep boolean failed in divide_faces(face={face_idx}): invalid trimmed face: {e}; {wire_info:?}"
            ))
        })?;
        if !face.orientation() {
            new_face.invert();
        }
        out.push((new_face, status));
    }
    Ok(out)
}

fn wire_edges_match_face(
    face: &Face<Point3, Curve, Surface>,
    loops: &Loops<Point3, Curve>,
) -> bool {
    let orig = face.absolute_boundaries();
    if orig.len() != loops.len() {
        return false;
    }
    orig.iter().zip(loops.iter()).all(|(ow, bw)| {
        ow.len() == bw.len()
            && ow
                .edge_iter()
                .zip(bw.iter())
                .all(|(oe, le)| oe.id() == le.id() && oe.orientation() == le.orientation())
    })
}

pub(crate) fn divide_faces(
    shell: &Shell<Point3, Curve, Surface>,
    loops_store: &LoopsStore<Point3, Curve>,
    coplanar_involved: &[bool],
    tol: f64,
) -> Result<FacesClassification<Point3, Curve, Surface>> {
    let mut res = FacesClassification::<Point3, Curve, Surface>::default();
    for (face_idx, (face, loops)) in shell.iter().zip(loops_store).enumerate() {
        let is_coplanar = coplanar_involved.get(face_idx).copied().unwrap_or(false);
        if !is_coplanar
            && loops
                .iter()
                .all(|wire| wire.status() == ShapesOpStatus::Unknown)
            && wire_edges_match_face(face, loops)
        {
            res.push(face.clone(), FaceClassification::Unknown, face_idx);
        } else {
            for (new_face, status) in divide_one_face(face_idx, face, loops, tol)? {
                res.push(new_face, FaceClassification::from(status), face_idx);
            }
        }
    }
    Ok(res)
}
