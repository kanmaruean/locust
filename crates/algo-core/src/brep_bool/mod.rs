pub(crate) mod analytic;
mod collision;
mod coplanar;
mod divide;
mod intersection;
mod loops;
mod multi;
mod pipe;
mod polyline;
mod sphere_cylinder;

use std::collections::{HashMap, HashSet};
use truck_meshalgo::prelude::{
    IncludingPointInDomain, MeshedShape, PolygonMesh, RobustMeshableShape,
};
use truck_modeling::{
    BoundedCurve, Curve, InnerSpace, Matrix4, ParameterDivision1D, ParametricCurve,
    ParametricSurface, ParametricSurface3D, Point3, PolylineCurve, Solid, Surface, TOLERANCE,
    Vector3, builder,
};

use truck_topology::{EdgeID, Face, Shell};

use crate::brep::{MeshedShell, mesh_faces, mesh_shell, weld_meshed_shells};
use crate::error::{CoreError, Result};
use crate::surface_search::{mesh_by_truck, search_nearest_parameter};

use coplanar::CoplanarInfo;
use divide::{
    ClassifiedShells, FaceClassification, FaceDomain, FacesClassification, divide_faces,
    shell_components_split_at, shell_connected_components,
};
use intersection::promote_solid_curves;
use loops::{LoopsStoreQuadruple, create_loops_stores};

pub(crate) use multi::union_all;
pub(crate) use pipe::pipe_network_merged;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BoolOp {
    Union,
    Intersection,
    Difference,
}

impl BoolOp {
    fn op_name(self) -> &'static str {
        match self {
            Self::Union => "brep_union",
            Self::Intersection => "brep_intersection",
            Self::Difference => "brep_difference",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct BBox3 {
    pub(crate) min: Point3,
    pub(crate) max: Point3,
}

impl BBox3 {
    pub(crate) fn empty() -> Self {
        Self {
            min: Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            max: Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
        }
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y || self.min.z > self.max.z
    }

    pub(crate) fn expand_point(&mut self, p: Point3) {
        self.min.x = self.min.x.min(p.x);
        self.min.y = self.min.y.min(p.y);
        self.min.z = self.min.z.min(p.z);
        self.max.x = self.max.x.max(p.x);
        self.max.y = self.max.y.max(p.y);
        self.max.z = self.max.z.max(p.z);
    }

    pub(crate) fn expand_pad(&mut self, pad: f64) {
        if !self.is_empty() && pad > 0.0 && pad.is_finite() {
            self.min.x -= pad;
            self.min.y -= pad;
            self.min.z -= pad;
            self.max.x += pad;
            self.max.y += pad;
            self.max.z += pad;
        }
    }

    pub(crate) fn contains_box(&self, other: &Self) -> bool {
        self.min.x <= other.min.x
            && self.min.y <= other.min.y
            && self.min.z <= other.min.z
            && other.max.x <= self.max.x
            && other.max.y <= self.max.y
            && other.max.z <= self.max.z
    }

    pub(crate) fn overlaps(&self, other: &Self, tol: f64) -> bool {
        if self.is_empty() || other.is_empty() {
            return false;
        }
        let pad = tol.max(0.0);
        self.min.x <= other.max.x + pad
            && other.min.x <= self.max.x + pad
            && self.min.y <= other.max.y + pad
            && other.min.y <= self.max.y + pad
            && self.min.z <= other.max.z + pad
            && other.min.z <= self.max.z + pad
    }

    pub(crate) fn merge(&self, other: &Self) -> Self {
        if self.is_empty() {
            return *other;
        }
        if other.is_empty() {
            return *self;
        }
        Self {
            min: Point3::new(
                self.min.x.min(other.min.x),
                self.min.y.min(other.min.y),
                self.min.z.min(other.min.z),
            ),
            max: Point3::new(
                self.max.x.max(other.max.x),
                self.max.y.max(other.max.y),
                self.max.z.max(other.max.z),
            ),
        }
    }

    pub(crate) fn translated(&self, delta: Vector3) -> Self {
        if self.is_empty() {
            return *self;
        }
        Self {
            min: self.min + delta,
            max: self.max + delta,
        }
    }

    pub(crate) fn from_polygon_mesh(mesh: &PolygonMesh) -> Self {
        let mut bbox = Self::empty();
        for &p in mesh.positions() {
            if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                bbox.expand_point(p);
            }
        }
        bbox
    }

    pub(crate) fn from_solid(solid: &Solid) -> Result<Self> {
        let mut bbox = Self::empty();
        for v in solid.vertex_iter() {
            let p = v.point();
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                return Err(CoreError::NonFiniteCoordinate {
                    context: "brep solid vertex",
                });
            }
            bbox.expand_point(p);
        }
        if bbox.is_empty() {
            return Err(CoreError::InvalidParameter(
                "brep solid contains no vertices".into(),
            ));
        }

        let raw_diag = (bbox.max - bbox.min).magnitude();
        let diag = if raw_diag.is_finite() && raw_diag > 0.0 {
            raw_diag
        } else {
            1.0
        };
        let edge_tol = (diag * 0.02).clamp(1e-5, 0.5);
        let has_curved_edge = solid
            .edge_iter()
            .any(|e| !matches!(e.curve(), Curve::Line(_)));
        for edge in solid.edge_iter() {
            let curve = edge.curve();
            if let Curve::Line(_) = curve {
                continue;
            }
            if matches!(curve, Curve::IntersectionCurve(_)) {
                let (t0, t1) = curve.range_tuple();
                for step in 0..=8 {
                    let t = t0 + (t1 - t0) * (step as f64 / 8.0);
                    let p = curve.subs(t);
                    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                        bbox.expand_point(p);
                    }
                }
            } else {
                let (_, pts) = curve.parameter_division(curve.range_tuple(), edge_tol);
                for p in pts {
                    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                        bbox.expand_point(p);
                    }
                }
            }
        }

        let has_curved_surface = solid
            .face_iter()
            .any(|f| !matches!(f.surface(), Surface::Plane(_)));
        if has_curved_surface {
            let mesh_tol = (diag * 0.05).clamp(1e-5, 1.0);
            for shell in solid.boundaries() {
                let poly = mesh_by_truck(shell, mesh_tol).to_polygon();
                for &p in poly.positions() {
                    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                        bbox.expand_point(p);
                    }
                }
            }
            bbox.expand_pad(mesh_tol);
        } else if has_curved_edge {
            bbox.expand_pad(edge_tol);
        }

        Ok(bbox)
    }
}

const PROBE_DIRS: [(f64, f64, f64); 3] = [
    (0.5773502691896257, 0.4319105319784523, 0.6921401987451234),
    (-0.6180339887498949, 0.7236067977499789, 0.3077861045123456),
    (0.3819660112501051, -0.5257311121191336, 0.7611164839451234),
];

fn best_interior_probe_point(comp: &Shell<Point3, Curve, Surface>, tol: f64) -> Option<Point3> {
    let probe_tol = tol.max(1e-3);
    let find_best_tri =
        |meshed: &Shell<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>| -> Option<(f64, Point3)> {
        let mut best: Option<(f64, Point3)> = None;
        for f in meshed.face_iter() {
            let Some(poly) = f.surface() else {
                continue;
            };
            let pos = poly.positions();
            for face in poly.face_iter() {
                for i in 2..face.len() {
                    let (Some(&a), Some(&b), Some(&c)) = (
                        pos.get(face[0].pos),
                        pos.get(face[i - 1].pos),
                        pos.get(face[i].pos),
                    ) else {
                        continue;
                    };
                    let area2 = (b - a).cross(c - a).magnitude2();
                    if area2.is_finite() && best.is_none_or(|(b_area, _)| area2 > b_area) {
                        let centroid = Point3::new(
                            (a.x + b.x + c.x) / 3.0,
                            (a.y + b.y + c.y) / 3.0,
                            (a.z + b.z + c.z) / 3.0,
                        );
                        best = Some((area2, centroid));
                    }
                }
            }
        }
        best
    };

    // A face narrower than the probe tolerance could mesh as the rest of its surface, and the
    // sample point then lie nowhere near it.
    let meshed = mesh_by_truck(comp, probe_tol);
    crate::thin_face::mesh_thin_faces(comp, &meshed, probe_tol);
    if let Some((_, pt)) = find_best_tri(&meshed) {
        return Some(pt);
    }
    if let Some((_, pt)) = find_best_tri(&comp.robust_triangulation(probe_tol)) {
        return Some(pt);
    }

    for face in comp.face_iter() {
        let mut sum = Vector3::new(0.0, 0.0, 0.0);
        let mut n = 0usize;
        for v in face.vertex_iter() {
            sum += Vector3::new(v.point().x, v.point().y, v.point().z);
            n += 1;
        }
        if n > 0 {
            return Some(Point3::new(
                sum.x / n as f64,
                sum.y / n as f64,
                sum.z / n as f64,
            ));
        }
    }
    None
}

fn is_point_inside_mesh(pt: Point3, other_meshes: &[(PolygonMesh, bool)]) -> bool {
    let mut inside_votes = 0usize;
    for &(dx, dy, dz) in &PROBE_DIRS {
        let dir = Vector3::new(dx, dy, dz).normalize();
        let crossings: isize = other_meshes
            .iter()
            .map(|(mesh, oriented)| {
                let sign = if *oriented { 1 } else { -1 };
                sign * mesh.signed_crossing_faces(pt, dir)
            })
            .sum();
        if crossings >= 1 {
            inside_votes += 1;
        }
    }
    inside_votes >= 2
}

fn is_component_inside_mesh(
    comp: &Shell<Point3, Curve, Surface>,
    other_meshes: &[(PolygonMesh, bool)],
    tol: f64,
) -> Result<bool> {
    let pt = best_interior_probe_point(comp, tol).ok_or_else(|| {
        CoreError::InvalidParameter(
            "brep boolean failed in classification: unknown component has no sample point".into(),
        )
    })?;
    Ok(is_point_inside_mesh(pt, other_meshes))
}

fn classify_coplanar_subfaces(
    cls: &mut FacesClassification<Point3, Curve, Surface>,
    side: usize,
    coplanar: &CoplanarInfo,
    other_meshes: &[(PolygonMesh, bool)],
    tess_tol: f64,
) -> Result<()> {
    let boundary_tol = (TOLERANCE * 10.0).max(1e-5);
    let nudge = (tess_tol * 1e-3).clamp(1e-6, 1e-5);
    let candidates: Vec<_> = cls
        .faces()
        .iter()
        .filter_map(|face| {
            let orig_idx = cls.source_of(&face.id())?;
            let outward = coplanar.outward_normal(side, orig_idx)?;
            Some((face.clone(), orig_idx, outward))
        })
        .collect();

    for (face, orig_idx, outward) in candidates {
        let single: Shell<Point3, Curve, Surface> = Shell::from(vec![face.clone()]);
        let pt = best_interior_probe_point(&single, tess_tol).ok_or_else(|| {
            CoreError::InvalidParameter(
                "brep boolean failed in coplanar classification: sub-face has no sample point"
                    .into(),
            )
        })?;
        let status =
            if let Some(same_dir) = coplanar.classify_subface(side, orig_idx, pt, boundary_tol) {
                if same_dir {
                    FaceClassification::CoplanarSame
                } else {
                    FaceClassification::CoplanarOpposite
                }
            } else {
                let probe_pt = Point3::new(
                    pt.x - outward.x * nudge,
                    pt.y - outward.y * nudge,
                    pt.z - outward.z * nudge,
                );
                if is_point_inside_mesh(probe_pt, other_meshes) {
                    FaceClassification::And
                } else {
                    FaceClassification::Or
                }
            };
        cls.set_status(face.id(), status);
    }
    Ok(())
}

/// Marks the pieces of faces that lie on the same curved surface as a face of the other solid,
/// and inside that face, as shared with it: same way out or opposite.
fn classify_cosurface_subfaces(
    cls: &mut FacesClassification<Point3, Curve, Surface>,
    side: usize,
    cosurface: &[(usize, usize)],
    other_shell: &Shell<Point3, Curve, Surface>,
    tess_tol: f64,
) -> Result<()> {
    if cosurface.is_empty() {
        return Ok(());
    }
    let mut domains: HashMap<usize, Option<FaceDomain>> = HashMap::new();
    let faces: Vec<_> = cls.faces().iter().cloned().collect();
    for face in faces {
        let Some(orig_idx) = cls.source_of(&face.id()) else {
            continue;
        };
        let partners: Vec<usize> = cosurface
            .iter()
            .filter_map(|&(i0, i1)| match side {
                0 if i0 == orig_idx => Some(i1),
                1 if i1 == orig_idx => Some(i0),
                _ => None,
            })
            .collect();
        if partners.is_empty() {
            continue;
        }
        let single: Shell<Point3, Curve, Surface> = Shell::from(vec![face.clone()]);
        let Some(probe) = best_interior_probe_point(&single, tess_tol) else {
            continue;
        };
        let Some((pt, normal)) = outward_normal_at(&face, probe) else {
            continue;
        };
        for partner in partners {
            let other = &other_shell[partner];
            let inside = domains
                .entry(partner)
                .or_insert_with(|| FaceDomain::new(other, tess_tol))
                .as_ref()
                .is_some_and(|domain| domain.contains(pt));
            if !inside {
                continue;
            }
            let Some((_, other_normal)) = outward_normal_at(other, pt) else {
                continue;
            };
            let status = if normal.dot(other_normal) > 0.0 {
                FaceClassification::CoplanarSame
            } else {
                FaceClassification::CoplanarOpposite
            };
            cls.set_status(face.id(), status);
            break;
        }
    }
    Ok(())
}

/// The point of the face's surface nearest `pt`, and the face's outward normal there.
fn outward_normal_at(face: &Face<Point3, Curve, Surface>, pt: Point3) -> Option<(Point3, Vector3)> {
    let surface = face.surface();
    let (u, v) = search_nearest_parameter(&surface, pt, None, 100)?;
    let normal = surface.normal(u, v);
    let normal = if face.orientation() { normal } else { -normal };
    Some((surface.subs(u, v), normal))
}

fn classify_unknown_into(
    unknown: Shell<Point3, Curve, Surface>,
    other_meshes: &[(PolygonMesh, bool)],
    and_shell: &mut Shell<Point3, Curve, Surface>,
    or_shell: &mut Shell<Point3, Curve, Surface>,
    blocked: &HashSet<EdgeID<Curve>>,
    tol: f64,
) -> Result<()> {
    for comp in shell_components_split_at(&unknown, blocked) {
        if is_component_inside_mesh(&comp, other_meshes, tol)? {
            for face in comp.face_into_iter() {
                and_shell.push(face);
            }
        } else {
            for face in comp.face_into_iter() {
                or_shell.push(face);
            }
        }
    }
    Ok(())
}

/// A boolean of two solids as the user asks for one: the result of the first meshing is checked
/// for gaps and stray faces too, and solved another way when it has them.
pub(crate) fn boolean_checked(a: &Solid, b: &Solid, op: BoolOp, tol: f64) -> Result<Solid> {
    boolean_with(a, b, op, tol, true)
}

/// A boolean of two solids inside a larger operation, such as merging a pipe network or
/// [`union_all`]. The result of the first meshing is trusted as it is: checking it means meshing
/// the whole result, which on a growing union costs more than the booleans themselves.
pub(crate) fn boolean(a: &Solid, b: &Solid, op: BoolOp, tol: f64) -> Result<Solid> {
    boolean_with(a, b, op, tol, false)
}

fn boolean_with(a: &Solid, b: &Solid, op: BoolOp, tol: f64, check_first: bool) -> Result<Solid> {
    if !tol.is_finite() || tol <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "{} failed: tolerance must be finite and > 0, got {tol}",
            op.op_name()
        )));
    }
    if a.boundaries().is_empty() || b.boundaries().is_empty() {
        return Err(CoreError::InvalidParameter(format!(
            "{} failed: input solid has no boundary shells",
            op.op_name()
        )));
    }

    let bbox_a = BBox3::from_solid(a)?;
    let bbox_b = BBox3::from_solid(b)?;
    if !bbox_a.overlaps(&bbox_b, tol) {
        return match op {
            BoolOp::Union => {
                let mut boundaries =
                    Vec::with_capacity(a.boundaries().len() + b.boundaries().len());
                boundaries.extend(a.boundaries().iter().cloned());
                boundaries.extend(b.boundaries().iter().cloned());
                let solid = Solid::try_new(boundaries).map_err(|e| {
                    CoreError::InvalidParameter(format!(
                        "brep_union failed combining disjoint shells: {e}"
                    ))
                })?;
                maybe_promote(solid, tol)
            }
            BoolOp::Difference => Ok(a.clone()),
            BoolOp::Intersection => Err(CoreError::InvalidParameter(
                "brep_intersection failed: solids are disjoint (empty intersection)".into(),
            )),
        };
    }

    let min_diag = (bbox_a.max - bbox_a.min)
        .magnitude()
        .min((bbox_b.max - bbox_b.min).magnitude());
    if min_diag.is_finite() && min_diag > 1e-9 && min_diag < 0.25 {
        let exp = (2.0 / min_diag).log2().ceil().clamp(1.0, 17.0) as i32;
        let scale = 2.0_f64.powi(exp);
        let inv_scale = 2.0_f64.powi(-exp);
        let merged = bbox_a.merge(&bbox_b);
        let pivot = Vector3::new(
            (merged.min.x + merged.max.x) * 0.5,
            (merged.min.y + merged.max.y) * 0.5,
            (merged.min.z + merged.max.z) * 0.5,
        );
        let up = Matrix4::from_scale(scale) * Matrix4::from_translation(-pivot);
        let down = Matrix4::from_translation(pivot) * Matrix4::from_scale(inv_scale);
        let sa = builder::transformed(a, up);
        let sb = builder::transformed(b, up);
        let scaled_tol = (tol * scale).min(0.05);
        let res = boolean_at_scale(&sa, &sb, op, scaled_tol, check_first)?;
        return Ok(builder::transformed(&res, down));
    }

    boolean_at_scale(a, b, op, tol, check_first)
}

/// How the two solids are meshed to find where their faces cross.
///
/// The crossings come from intersecting tessellations, and when the two meshes line up exactly
/// (a mesh row lying in the other solid's flat face, a vertex sitting on a seam) the mesh
/// intersection comes back broken. The exact result does not depend on the meshes, so a failed
/// attempt is repeated with finer meshes or with the second mesh nudged by a tiny fraction of
/// the tolerance, which breaks those exact alignments.
#[derive(Clone, Copy)]
struct MeshAttempt {
    /// Multiplier on the tessellation tolerance.
    refine: f64,
    /// Offset of the second mesh, as a fraction of the tolerance.
    nudge: f64,
}

const MESH_ATTEMPTS: [MeshAttempt; 5] = [
    MeshAttempt {
        refine: 1.0,
        nudge: 0.0,
    },
    MeshAttempt {
        refine: 0.5,
        nudge: 0.0,
    },
    MeshAttempt {
        refine: 1.0,
        nudge: 1e-4,
    },
    MeshAttempt {
        refine: 0.25,
        nudge: 0.0,
    },
    MeshAttempt {
        refine: 0.5,
        nudge: 1e-4,
    },
];

/// Why one meshing attempt gave no solid.
enum AttemptError {
    /// The result is genuinely empty: another meshing would say the same.
    Empty(CoreError),
    /// The pipeline broke down, possibly because of how the meshes lined up.
    Failed(CoreError),
}

fn boolean_at_scale(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    check_first: bool,
) -> Result<Solid> {
    let mut rough = None;
    let crossing = CrossingCheck::new(a, b, tol);
    let first_error = match boolean_with_meshes(
        a,
        b,
        op,
        tol,
        &MESH_ATTEMPTS,
        check_first,
        &mut rough,
        &crossing,
        false,
    ) {
        Ok(solid) => return Ok(solid),
        Err(AttemptError::Empty(e)) => return Err(e),
        Err(AttemptError::Failed(e)) => e,
    };
    if let Some(solid) = boolean_at_finer_tolerance(a, b, op, tol, &crossing) {
        return Ok(solid);
    }
    if let Some(result) = boolean_with_shift(a, b, op, tol, &crossing) {
        return result;
    }
    // Nothing better: keep the first meshing's result, gaps and all, as before these checks.
    rough.ok_or(first_error)
}

/// Runs the meshing attempts in order and returns the first sound result. The first attempt's
/// result is checked only with `check_first`; when it fails the check, it is kept in `rough`.
///
/// Once a meshing has failed (here, or in an earlier pass when `after_failure` is set), an
/// attempt that finds no crossing at all, an uncut result or an empty one, is taken only when
/// the surfaces do not clearly cross: at fine tolerances a finer meshing can miss the crossing
/// that a coarser one saw but could not close.
#[allow(clippy::too_many_arguments)]
fn boolean_with_meshes(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    attempts: &[MeshAttempt],
    check_first: bool,
    rough: &mut Option<Solid>,
    crossing: &CrossingCheck,
    after_failure: bool,
) -> std::result::Result<Solid, AttemptError> {
    let mut first_error = None;
    for (index, &attempt) in attempts.iter().enumerate() {
        let suspect = after_failure || first_error.is_some();
        match boolean_attempt(a, b, op, tol, attempt) {
            // Mesh alignments can also leave a solid that passes the topology checks but has
            // gaps, or a sliver face that meshes as the rest of its surface.
            Ok(solid) if (index > 0 || check_first) && !result_is_sound(&solid, tol) => {
                if index == 0 {
                    *rough = Some(solid);
                }
            }
            Ok(solid) if suspect && cuts_nothing(a, b, &solid) && crossing.surfaces_cross() => {}
            Ok(solid) => return Ok(solid),
            Err(AttemptError::Empty(_)) if suspect && crossing.surfaces_cross() => {}
            Err(AttemptError::Empty(e)) => return Err(AttemptError::Empty(e)),
            Err(AttemptError::Failed(e)) => {
                first_error.get_or_insert(e);
            }
        }
    }
    Err(AttemptError::Failed(first_error.unwrap_or_else(|| {
        CoreError::InvalidParameter(format!(
            "{} failed: the result does not close up",
            op.op_name()
        ))
    })))
}

/// Whether every edge of `result` is an edge of `a` or `b`: no face of either solid was cut.
fn cuts_nothing(a: &Solid, b: &Solid, result: &Solid) -> bool {
    let input: HashSet<_> = a.edge_iter().chain(b.edge_iter()).map(|e| e.id()).collect();
    result.edge_iter().all(|e| input.contains(&e.id()))
}

/// Whether the surfaces of two solids clearly cross, worked out once and only when asked.
struct CrossingCheck<'a> {
    a: &'a Solid,
    b: &'a Solid,
    tol: f64,
    result: std::cell::OnceCell<bool>,
}

impl<'a> CrossingCheck<'a> {
    fn new(a: &'a Solid, b: &'a Solid, tol: f64) -> Self {
        Self {
            a,
            b,
            tol,
            result: std::cell::OnceCell::new(),
        }
    }

    /// Whether an earlier call already found the surfaces crossing; works nothing out itself.
    fn known_to_cross(&self) -> bool {
        self.result.get() == Some(&true)
    }

    fn surfaces_cross(&self) -> bool {
        *self
            .result
            .get_or_init(|| surfaces_cross(self.a, self.b, self.tol))
    }
}

/// Whether some point of one solid's surface lies well inside the other solid and another well
/// outside it, from meshes of both: the surfaces then cross, so the exact result cuts faces.
///
/// "Well" is farther than the meshes' own error plus the tolerance, so solids that only touch
/// (a box face tangent to a cylinder) or one inside the other do not count. When either solid
/// cannot be meshed closed this says no, which keeps the result the meshing gave.
fn surfaces_cross(a: &Solid, b: &Solid, tol: f64) -> bool {
    let meshed = |solid: &Solid| {
        let (lo, hi) = crate::brep::vertex_bounds(solid);
        let chord = ((hi - lo).length() * 1e-3).max(crate::brep::Brep::MIN_TESSELLATION_TOL);
        let (vertices, faces) = crate::brep::tessellate_solid(solid, chord).ok()?;
        let mesh = crate::geometry::Mesh::new(vertices.clone(), faces).ok()?;
        let inside = crate::lattice::Solid::from_mesh(&mesh).ok()?;
        Some((vertices, inside, chord))
    };
    let (Some((points_a, shape_a, chord_a)), Some((points_b, shape_b, chord_b))) =
        (meshed(a), meshed(b))
    else {
        return false;
    };
    let both_sides = |points: &[glam::DVec3], shape: &crate::lattice::Solid, chord: f64| {
        let margin = 2.0 * (chord + tol);
        let (mut inside, mut outside) = (false, false);
        for &p in points {
            if inside && outside {
                break;
            }
            if shape.is_on_surface(p, margin) {
                continue;
            }
            if shape.contains(p) {
                inside = true;
            } else {
                outside = true;
            }
        }
        inside && outside
    };
    both_sides(&points_b, &shape_a, chord_a) || both_sides(&points_a, &shape_b, chord_b)
}

/// How far the second solid is moved when no meshing works, as fractions of the tolerance, and
/// how the two solids are meshed for it. The last step meshes finely enough that a contact moved
/// apart by the offset also shows apart in the meshes; it is slow, so it comes last.
const SHIFT_STEPS: [(f64, &[MeshAttempt]); 3] = [
    (0.02, &MESH_ATTEMPTS_COARSE),
    (0.1, &MESH_ATTEMPTS_COARSE),
    (
        0.1,
        &[MeshAttempt {
            refine: 0.05,
            nudge: 0.0,
        }],
    ),
];

const MESH_ATTEMPTS_COARSE: [MeshAttempt; 1] = [MESH_ATTEMPTS[0]];

/// Directions of those offsets: three along no axis or face, then the axes, which keep faces
/// that lie in axis planes in their planes.
const SHIFT_DIRECTIONS: [[f64; 3]; 6] = [
    [0.31, 0.58, 0.74],
    [-0.62, 0.27, 0.71],
    [0.55, -0.73, 0.38],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
];

/// Solves the boolean with the second solid moved by a small fraction of the tolerance.
///
/// When faces of the two solids touch without crossing (a box face tangent to a cylinder, two
/// cylinders touching along a line), the exact contact is too fine for the mesh-based crossing
/// search and every meshing fails. Moving one solid by much less than the tolerance turns the
/// contact into a clear crossing or a clear gap, and the result is still within the tolerance of
/// the exact one. Each offset is tried both ways and the side with fewer faces wins: that is the
/// side where the contact disappears instead of leaving a sliver. A union first keeps the side
/// with fewer pieces, so solids that overlap by less than the offset are not pulled apart.
fn boolean_with_shift(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    crossing: &CrossingCheck,
) -> Option<Result<Solid>> {
    for (index, (step, attempts)) in SHIFT_STEPS.into_iter().enumerate() {
        // The last, slow step pulls a touching contact apart. Surfaces already seen to cross
        // well past the tolerance do not just touch, so it cannot help them.
        if index == SHIFT_STEPS.len() - 1 && crossing.known_to_cross() {
            break;
        }
        for [x, y, z] in SHIFT_DIRECTIONS {
            let offset = Vector3::new(x, y, z).normalize() * (step * tol);
            let mut best: Option<((usize, usize), Result<Solid>)> = None;
            for offset in [offset, -offset] {
                let moved = builder::transformed(b, Matrix4::from_translation(offset));
                let candidate = match boolean_with_meshes(
                    a, &moved, op, tol, attempts, true, &mut None, crossing, true,
                ) {
                    Ok(solid) => {
                        let pieces = match op {
                            BoolOp::Union => solid.boundaries().len(),
                            _ => 0,
                        };
                        ((pieces, solid.face_iter().count()), Ok(solid))
                    }
                    // The solids only touch there: the exact result is empty.
                    Err(AttemptError::Empty(e)) => ((0, 0), Err(e)),
                    Err(AttemptError::Failed(_)) => continue,
                };
                if best.as_ref().is_none_or(|(rank, _)| candidate.0 < *rank) {
                    best = Some(candidate);
                }
            }
            if let Some((_, result)) = best {
                return Some(result);
            }
        }
    }
    None
}

/// Fractions of the tolerance tried when no meshing works, before moving the second solid.
const FINER_TOLERANCES: [f64; 2] = [0.25, 0.1];

/// Solves the boolean again with every tolerance of the pipeline made finer.
///
/// When faces of the two solids come within the tolerance of each other without touching (a
/// box face 0.008 from a cylinder's side at a tolerance of 0.01), the meshes cannot tell whether
/// they cross, and moving one solid by a fraction of the tolerance does not change that. At a
/// finer tolerance the gap or the overlap shows clearly and the exact result comes out, with a
/// narrow face where the solids nearly touch. It runs before the shift: a few finer attempts
/// cost much less than a dozen shifted ones, above all on large solids such as pipe networks.
fn boolean_at_finer_tolerance(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    crossing: &CrossingCheck,
) -> Option<Solid> {
    FINER_TOLERANCES.iter().find_map(|&fraction| {
        let fine = tol * fraction;
        if fine < TOLERANCE * 10.0 {
            return None;
        }
        boolean_with_meshes(
            a,
            b,
            op,
            fine,
            &MESH_ATTEMPTS[..3],
            true,
            &mut None,
            crossing,
            true,
        )
        .ok()
    })
}

/// Whether the solid meshes the way export and preview will see it: closed, with every face's
/// mesh near the face's own boundary.
fn result_is_sound(solid: &Solid, tol: f64) -> bool {
    let (lo, hi) = crate::brep::vertex_bounds(solid);
    // The finer of the boolean's tolerance and the automatic preview tessellation, and a much
    // finer one: gaps along a short or grazing edge often show at one tolerance only.
    let tolerance = tol.min((hi - lo).length() * 2e-3).max(TOLERANCE * 10.0);
    let fine = (tolerance * 0.2).max(TOLERANCE * 10.0);
    let meshed = mesh_faces(solid, tolerance);
    meshed
        .iter()
        .all(|shell| faces_mesh_within_bounds(shell, tolerance))
        && is_watertight(weld_meshed_shells(solid, &meshed))
        // At fine tolerances both meshings stop at the same floor, and the second would only
        // repeat the first: on a solid a unit across at 1e-5 that costs some ten seconds.
        && (fine > tolerance * (1.0 - 1e-9)
            || is_watertight(crate::brep::tessellate_solid(solid, fine)))
}

fn is_watertight(mesh: Result<(Vec<glam::DVec3>, Vec<[u32; 3]>)>) -> bool {
    mesh.and_then(|(vertices, faces)| crate::geometry::Mesh::new(vertices, faces))
        .is_ok_and(|mesh| mesh.stats().is_watertight)
}

/// Whether every face's mesh stays near the face's own boundary.
///
/// A sliver face (two edges a hair apart along a seam) can be meshed as the rest of its surface
/// instead of the sliver, which closes up but adds a whole surface's worth of volume.
fn faces_mesh_within_bounds(shell: &MeshedShell, tolerance: f64) -> bool {
    shell.face_iter().all(|face| {
        let Some(mesh) = face.surface() else {
            return true;
        };
        let mut bounds = BBox3::empty();
        for edge in face.edge_iter() {
            for &p in edge.curve().iter() {
                bounds.expand_point(p);
            }
        }
        if bounds.is_empty() {
            return true;
        }
        // A face can bulge past its boundary, as a spherical cap does past its rim, but not by
        // more than the boundary's own size.
        let mut allowed = bounds;
        allowed.expand_pad((bounds.max - bounds.min).magnitude() + tolerance * 4.0);
        let mut mesh_bounds = BBox3::empty();
        for &p in mesh.positions() {
            mesh_bounds.expand_point(p);
        }
        mesh_bounds.is_empty() || allowed.contains_box(&mesh_bounds)
    })
}

fn boolean_attempt(
    a: &Solid,
    b: &Solid,
    op: BoolOp,
    tol: f64,
    attempt: MeshAttempt,
) -> std::result::Result<Solid, AttemptError> {
    let tess_tol = tol.max(TOLERANCE * 10.0);
    let shell0: Shell<Point3, Curve, Surface> = a.face_iter().cloned().collect();
    let shell1: Shell<Point3, Curve, Surface> = b.face_iter().cloned().collect();

    let poly_shell0 = mesh_shell(&shell0, tess_tol * attempt.refine);
    let poly_shell1 = mesh_shell(&shell1, tess_tol * attempt.refine);
    // A direction along no axis or face, so the nudge cannot create new alignments.
    let nudge = Vector3::new(std::f64::consts::FRAC_1_PI, 0.58, 0.74) * (tess_tol * attempt.nudge);

    let failed = AttemptError::Failed;
    let LoopsStoreQuadruple {
        geom_loops_store0: loops_store0,
        geom_loops_store1: loops_store1,
        coplanar,
        cosurface,
        contact_edges,
    } = create_loops_stores(
        &shell0,
        &poly_shell0,
        &shell1,
        &poly_shell1,
        tess_tol,
        nudge,
    )
    .map_err(failed)?;

    let meshes1: Vec<(PolygonMesh, bool)> = poly_shell1
        .face_iter()
        .filter_map(|f| f.surface().map(|mesh| (mesh, f.orientation())))
        .collect();
    let meshes0: Vec<(PolygonMesh, bool)> = poly_shell0
        .face_iter()
        .filter_map(|f| f.surface().map(|mesh| (mesh, f.orientation())))
        .collect();

    let flags0 = coplanar.coplanar_flags0();
    let flags1 = coplanar.coplanar_flags1();

    let mut cls0 = divide_faces(&shell0, &loops_store0, &flags0, tess_tol).map_err(failed)?;
    classify_coplanar_subfaces(&mut cls0, 0, &coplanar, &meshes1, tess_tol).map_err(failed)?;
    classify_cosurface_subfaces(&mut cls0, 0, &cosurface, &shell1, tess_tol).map_err(failed)?;
    cls0.integrate_by_component(&contact_edges);

    let mut cls1 = divide_faces(&shell1, &loops_store1, &flags1, tess_tol).map_err(failed)?;
    classify_coplanar_subfaces(&mut cls1, 1, &coplanar, &meshes0, tess_tol).map_err(failed)?;
    classify_cosurface_subfaces(&mut cls1, 1, &cosurface, &shell0, tess_tol).map_err(failed)?;
    cls1.integrate_by_component(&contact_edges);

    let mut s0: ClassifiedShells<Point3, Curve, Surface> = cls0.partition_shells();
    let mut s1: ClassifiedShells<Point3, Curve, Surface> = cls1.partition_shells();

    if !s0.unknown.is_empty() {
        classify_unknown_into(
            s0.unknown,
            &meshes1,
            &mut s0.and,
            &mut s0.or,
            &contact_edges,
            tess_tol,
        )
        .map_err(failed)?;
    }
    if !s1.unknown.is_empty() {
        classify_unknown_into(
            s1.unknown,
            &meshes0,
            &mut s1.and,
            &mut s1.or,
            &contact_edges,
            tess_tol,
        )
        .map_err(failed)?;
    }

    let mut combined = Shell::new();
    match op {
        BoolOp::Union => {
            combined.append(&mut s0.or);
            combined.append(&mut s1.or);
            combined.append(&mut s0.coplanar_same);
        }
        BoolOp::Intersection => {
            combined.append(&mut s0.and);
            combined.append(&mut s1.and);
            combined.append(&mut s0.coplanar_same);
        }
        BoolOp::Difference => {
            combined.append(&mut s0.or);
            combined.append(&mut s0.coplanar_opposite);
            for face in s1.and.face_into_iter() {
                combined.push(face.inverse());
            }
        }
    }

    if combined.is_empty() {
        return Err(AttemptError::Empty(CoreError::InvalidParameter(match op {
            BoolOp::Intersection => {
                "brep_intersection failed: solids have empty intersection".into()
            }
            BoolOp::Difference => {
                "brep_difference failed: base solid is completely contained inside cutter (empty result)".into()
            }
            BoolOp::Union => "brep_union failed: resulting shell is empty".into(),
        })));
    }

    let components = shell_connected_components(&combined);
    let solid = Solid::try_new(components)
        .map_err(|e| {
            CoreError::InvalidParameter(format!(
                "{} failed constructing manifold solid: {e}",
                op.op_name()
            ))
        })
        .map_err(failed)?;

    maybe_promote(solid, tess_tol).map_err(failed)
}

fn maybe_promote(solid: Solid, tol: f64) -> Result<Solid> {
    if solid
        .edge_iter()
        .any(|e| matches!(e.curve(), Curve::IntersectionCurve(_)))
    {
        promote_solid_curves(&solid, tol)
    } else {
        Ok(solid)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep::Brep;
    use glam::DVec3;

    /// Volumes of `a` − `b`, `a` ∩ `b` and `a` ∪ `b`, whose meshes must close and add up.
    fn volumes(a: &Brep, b: &Brep, tol: f64, case: &str) -> [f64; 3] {
        let volume = |solid: &Brep| {
            let mesh = solid.to_mesh(tol).unwrap();
            assert!(mesh.stats().is_watertight, "{case}");
            let corner = |i: u32| mesh.vertices()[i as usize];
            mesh.faces()
                .iter()
                .map(|f| corner(f[0]).dot(corner(f[1]).cross(corner(f[2]))) / 6.0)
                .sum::<f64>()
        };
        let results = [
            a.difference(b, tol),
            a.intersection(b, tol),
            a.union(b, tol),
        ]
        .map(|r| volume(&r.unwrap_or_else(|e| panic!("{case}: {e}"))));
        let [cut, shared, both] = results;
        let (whole, tool) = (volume(a), volume(b));
        assert!(
            (cut + shared - whole).abs() < 0.01 * whole,
            "{case}: {results:?} of {whole}"
        );
        assert!(
            (both + shared - whole - tool).abs() < 0.01 * whole,
            "{case}: {results:?}"
        );
        results
    }

    fn turned(profile: &[(f64, f64)], size: f64) -> Brep {
        let points = profile
            .iter()
            .map(|&(r, z)| DVec3::new(r, 0.0, z) * size)
            .collect();
        let outline = crate::geometry::Polyline::new(points, true).unwrap();
        Brep::revolve_curve(&outline, DVec3::ZERO, DVec3::Z, 360.0).unwrap()
    }

    #[test]
    fn cuts_passing_near_the_axis_of_a_cylinder_give_its_exact_volume() {
        for (size, tol) in [(1.0, 0.01), (100.0, 0.5)] {
            let rod = turned(&[(0.0, 0.0), (4.0, 0.0), (4.0, 5.0), (0.0, 5.0)], size);
            for off in [0.001, 0.02] {
                // A flat side of the box passes the axis at `off`, turned to line up with nothing.
                let tool = Brep::box_centered(
                    DVec3::new(5.0 + off, 0.3, 2.5) * size,
                    DVec3::new(10.0, 11.0, 8.0) * size,
                )
                .unwrap()
                .rotate_axis(DVec3::ZERO, DVec3::Z, 17.0)
                .unwrap();
                let case = format!("size {size}, {off} from the axis");
                let [_, shared, _] = volumes(&rod, &tool, tol, &case);
                let (r, h) = (4.0f64, 5.0);
                let exact = h * (r * r * (off / r).acos() - off * (r * r - off * off).sqrt());
                assert!(
                    (shared / size.powi(3) - exact).abs() < 0.01 * exact,
                    "{case}: {shared}"
                );
            }
        }
    }

    #[test]
    fn cuts_near_the_axis_of_a_leaning_cylinder_give_its_exact_volume() {
        // Away from the coordinate axes the ends of the profile are only nearly on the axis.
        let profile = [(0.0, 0.0), (4.0, 0.0), (4.0, 5.0), (0.0, 5.0)];
        for (n, lean) in [(1.0, -0.4, 0.3), (0.2, 1.0, -0.5), (-1.0, 0.1, 0.8)]
            .into_iter()
            .enumerate()
        {
            let lean = DVec3::new(lean.0, lean.1, lean.2).normalize();
            let (turn, at) = (
                glam::DQuat::from_axis_angle(lean, 0.7),
                DVec3::new(3.0, -7.0, 2.0),
            );
            let points = profile
                .map(|(r, z)| at + turn * DVec3::new(r, 0.0, z))
                .to_vec();
            let outline = crate::geometry::Polyline::new(points, true).unwrap();
            let rod = Brep::revolve_curve(&outline, at, turn * DVec3::Z, 360.0).unwrap();
            for off in [0.017, 0.3] {
                let tool = Brep::box_centered(
                    DVec3::new(5.0 + off, 0.3, 2.5),
                    DVec3::new(10.0, 11.0, 8.0),
                )
                .unwrap()
                .rotate_axis(DVec3::ZERO, DVec3::Z, 17.0)
                .unwrap()
                .rotate_axis(DVec3::ZERO, lean, 0.7f64.to_degrees())
                .unwrap()
                .translate(at)
                .unwrap();
                let case = format!("lean {n}, {off} from the axis");
                let [_, shared, _] = volumes(&rod, &tool, 0.01, &case);
                let (r, h) = (4.0f64, 5.0);
                let exact = h * (r * r * (off / r).acos() - off * (r * r - off * off).sqrt());
                assert!((shared - exact).abs() < 0.01 * exact, "{case}: {shared}");
            }
        }
    }

    #[test]
    fn tilted_cuts_passing_near_the_tip_of_a_cone_work() {
        for (size, tol) in [(1.0, 0.01), (100.0, 0.5)] {
            let cone = turned(&[(0.0, 0.0), (4.0, 2.5), (0.0, 5.0)], size);
            for tip in [DVec3::ZERO, DVec3::new(0.0, 0.0, 5.0)] {
                // One side of the box, leaning, passes the tip at 0.01.
                let tool = Brep::box_centered(
                    (tip + DVec3::new(5.01, 0.2, 0.4)) * size,
                    DVec3::new(10.0, 9.0, 14.0) * size,
                )
                .unwrap()
                .rotate_axis(tip * size, DVec3::new(0.3, 1.0, 0.2), 20.0)
                .unwrap();
                volumes(&cone, &tool, tol, &format!("size {size}, tip at {tip}"));
            }
        }
    }

    #[test]
    fn booleans_of_twisted_lofts_work() {
        let section = |r: f64, z: f64, turn: f64| {
            let corner = |i: usize| {
                let (sin, cos) = (i as f64 * std::f64::consts::FRAC_PI_2 + turn).sin_cos();
                DVec3::new(r * cos, r * sin, z)
            };
            crate::geometry::Polyline::new((0..4).map(corner).collect(), true).unwrap()
        };
        for (radius, height, turn) in [(4.0, 5.0, 0.8), (3.0, 6.0, 1.2)] {
            let loft = Brep::loft_curves(&[section(4.0, 0.0, 0.0), section(radius, height, turn)])
                .unwrap();
            for (center, angle) in [((3.0, 1.0, 2.0), 25.0), ((-1.0, 2.5, 3.0), 50.0)] {
                let center = DVec3::from(center);
                let tool = Brep::box_centered(center, DVec3::new(5.0, 4.0, 6.0))
                    .unwrap()
                    .rotate_axis(center, DVec3::new(0.4, -0.3, 1.0), angle)
                    .unwrap();
                volumes(
                    &loft,
                    &tool,
                    0.01,
                    &format!("turned {turn}, box at {center}"),
                );
            }
        }
    }

    fn rod() -> Brep {
        Brep::cylinder(DVec3::ZERO, 1.0, 4.0).unwrap()
    }

    fn ball(x: f64) -> Brep {
        Brep::sphere(DVec3::new(x, 0.0, 2.0), 0.2).unwrap()
    }

    #[test]
    fn surfaces_cross_only_when_one_surface_runs_through_the_other_solid() {
        let rod = rod();
        let tol = 1e-5;
        // Sunk 0.05 into the rod: part of the ball inside, part outside.
        assert!(surfaces_cross(rod.solid(), ball(1.15).solid(), tol));
        // Touching the rod's side from outside, wholly inside it, or apart: no crossing.
        assert!(!surfaces_cross(rod.solid(), ball(1.2).solid(), tol));
        assert!(!surfaces_cross(rod.solid(), ball(0.0).solid(), tol));
        assert!(!surfaces_cross(rod.solid(), ball(3.0).solid(), tol));
    }

    #[test]
    fn sphere_booleans_at_a_tolerance_of_1e_5_cut_along_the_crossing() {
        // At 1e-5 most of the ball's mesh triangles have an area below 1e-6, which truck's mesh
        // crossing search skipped as degenerate: the crossing curve came back in broken pieces,
        // every meshing failed, and the booleans ended in an error after minutes. The union and
        // difference take the same crossing curve; the intersection is the quickest to check.
        let (rod_radius, height, ball_radius) = (0.3, 0.3, 0.08);
        let rod = Brep::cylinder(DVec3::ZERO, rod_radius, height).unwrap();
        // Sunk 0.03 into the rod's side.
        let d = rod_radius + ball_radius - 0.03;
        let ball = Brep::sphere(DVec3::new(d, 0.0, 0.5 * height), ball_radius).unwrap();

        // Area shared by disks of radii r0 and r1 whose centers are d apart.
        let shared = |r0: f64, r1: f64, d: f64| {
            if d >= r0 + r1 {
                return 0.0;
            }
            let a0 = ((d * d + r0 * r0 - r1 * r1) / (2.0 * d * r0)).acos();
            let a1 = ((d * d + r1 * r1 - r0 * r0) / (2.0 * d * r1)).acos();
            r0 * r0 * (a0 - a0.sin() * a0.cos()) + r1 * r1 * (a1 - a1.sin() * a1.cos())
        };
        let n = 20_000;
        let lens: f64 = (0..n)
            .map(|i| {
                let z = ball_radius * (-1.0 + (i as f64 + 0.5) * 2.0 / n as f64);
                let r = (ball_radius * ball_radius - z * z).sqrt();
                shared(rod_radius, r, d) * 2.0 * ball_radius / n as f64
            })
            .sum();
        let tol = 1e-5;
        let mesh = rod.intersection(&ball, tol).unwrap().to_mesh(2e-5).unwrap();
        assert!(
            mesh.stats().is_watertight,
            "the intersection is not watertight"
        );
        let v = mesh.vertices();
        let got: f64 = mesh
            .faces()
            .iter()
            .map(|f| {
                let [a, b, c] = f.map(|i| v[i as usize]);
                a.dot(b.cross(c)) / 6.0
            })
            .sum();
        assert!(
            (got - lens).abs() < 0.005 * lens,
            "intersection {got}, want {lens}"
        );
    }

    #[test]
    fn a_ball_crossing_a_rod_s_seam_near_its_end_cuts_at_a_tolerance_of_1e_5() {
        // The crossing passes the rod's side seam 0.003 from its bottom edge. There the meshes
        // at 1e-5 cross in runs of pieces shorter than the snapping distance, which used to be
        // dropped: the crossing came back in fragments, every attempt left an unclosed slit, and
        // the boolean ended in an error after minutes.
        let (base, rod_radius, height) = (DVec3::new(-0.0385, 0.1249, -0.9596), 0.5121, 1.4996);
        let (center, ball_radius) = (DVec3::new(-0.4738, -0.7816, -0.8987), 0.4998);
        let rod = Brep::cylinder(base, rod_radius, height).unwrap();
        let ball = Brep::sphere(center, ball_radius).unwrap();

        // The shared volume, slice by slice above the rod's bottom.
        let d = (center - base).truncate().length();
        let shared = |r1: f64| {
            let r0 = rod_radius;
            let a0 = ((d * d + r0 * r0 - r1 * r1) / (2.0 * d * r0)).acos();
            let a1 = ((d * d + r1 * r1 - r0 * r0) / (2.0 * d * r1)).acos();
            r0 * r0 * (a0 - a0.sin() * a0.cos()) + r1 * r1 * (a1 - a1.sin() * a1.cos())
        };
        let (z0, z1, n) = (base.z, center.z + ball_radius, 20_000);
        let want: f64 = (0..n)
            .map(|i| {
                let z = z0 + (i as f64 + 0.5) * (z1 - z0) / n as f64;
                let r2 = ball_radius * ball_radius - (z - center.z).powi(2);
                if r2 > 0.0 && r2.sqrt() > d - rod_radius {
                    shared(r2.sqrt()) * (z1 - z0) / n as f64
                } else {
                    0.0
                }
            })
            .sum();

        let lens = rod.intersection(&ball, 1e-5).unwrap();
        let got = crate::finish::measure(&lens, None).unwrap().volume;
        assert!(
            (got - want).abs() < 0.02 * want,
            "intersection {got}, want {want}"
        );
        assert!(lens.to_mesh(1e-4).unwrap().stats().is_watertight);
    }

    #[test]
    fn cuts_nothing_tells_an_uncut_result_from_a_cut_one() {
        let (rod, ball) = (rod(), ball(1.15));
        assert!(cuts_nothing(rod.solid(), ball.solid(), rod.solid()));
        let union = rod.union(&ball, 0.01).unwrap();
        assert!(!cuts_nothing(rod.solid(), ball.solid(), union.solid()));
    }
}
