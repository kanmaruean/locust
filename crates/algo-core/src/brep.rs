use std::cmp::Ordering;
use std::collections::HashMap;
use std::fmt::Write as _;
use std::io::Write;

use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};
use truck_meshalgo::prelude::{MeshedShape, PolygonMesh, PolylineableCurve, RobustMeshableShape};
use truck_modeling::{
    BSplineCurve, BSplineSurface, BoundedCurve, Curve, EuclideanSpace, Face, InnerSpace, Invertible, KnotVec,
    Leader, Line, Matrix4, MetricSpace, ParametricCurve, ParametricSurface, ParametricSurface3D, Plane, Point3, PolylineCurve,
    Processor, Rad, RevolutedCurve, Shell, Solid, SquareMatrix, Surface, Transformed, Vector3, Wire, builder,
};
use truck_stepio::out::{StepHeaderDescriptor, StepModels};
use truck_topology::compress::{CompressedEdge, CompressedEdgeIndex, CompressedFace, CompressedShell, CompressedSolid};

use crate::error::{CoreError, Result};
use crate::export::STEP_SCHEMA;
use crate::geometry::{Mesh, Polyline};
use crate::plane::RigidMove;
use crate::step_revolution::{balls_as_spheres, turn_over, unstretched};
use crate::surface_search::{Searched, mesh_by_truck};

pub(crate) fn to_pt3(v: DVec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

pub(crate) fn to_vec3(v: DVec3) -> Vector3 {
    Vector3::new(v.x, v.y, v.z)
}

fn check_finite(v: DVec3, context: &'static str) -> Result<()> {
    if !v.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context });
    }
    Ok(())
}

pub(crate) fn check_finite_f64(x: f64, context: &'static str) -> Result<()> {
    if !x.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context });
    }
    Ok(())
}

/// Largest distance from its own center that any point of a B-Rep solid, and any length given
/// to a B-Rep operation, may have. truck works to a fixed absolute tolerance of 1e-6, so a bigger
/// solid loses precision and its build can stall: a ring revolved around an axis 1e7 away
/// tessellates into no triangles at all, and one revolved around an axis 1e12 away never finished
/// building. Where the solid sits does not count: see `LOCAL_FRAME_DISTANCE`.
pub const MAX_BREP_SIZE: f64 = 1e6;

/// Largest distance from the origin any point of a B-Rep solid may have: past about 9e15 a double
/// can no longer hold whole units, so a solid's details would be rounded away.
pub const MAX_BREP_COORD: f64 = 1e15;

/// A solid whose center lies farther than this from the origin is built and kept in a local frame
/// around its own center (rounded to whole units, so moving points in and out of it is exact
/// wherever doubles hold those points to a unit or finer), and moved back only for meshing and
/// export. truck then works on coordinates of the solid's own size, as it does near the origin.
pub(crate) const LOCAL_FRAME_DISTANCE: f64 = 1e4;

pub(crate) fn too_big(context: &str, value: f64) -> CoreError {
    CoreError::InvalidParameter(format!(
        "{context} is {value:.3e}, more than the {MAX_BREP_SIZE:e} from a solid's own center that B-Rep solids support (the CAD kernel works to a fixed 1e-6 tolerance, so a bigger solid loses precision and can stall; how far the solid is from the origin does not matter)"
    ))
}

pub(crate) fn too_far(context: &str, value: f64) -> CoreError {
    CoreError::InvalidParameter(format!(
        "{context} is {value:.3e}, more than the {MAX_BREP_COORD:e} from the origin that B-Rep solids support (a double can't hold a solid's details any farther out)"
    ))
}

/// A point given to a B-Rep operation: finite and within ±`MAX_BREP_COORD` of the origin.
fn check_coord(v: DVec3, context: &'static str) -> Result<()> {
    check_finite(v, context)?;
    let largest = v.abs().max_element();
    if largest > MAX_BREP_COORD {
        return Err(too_far(context, largest));
    }
    Ok(())
}

/// A vector, or a point in a solid's local frame: finite and within ±`MAX_BREP_SIZE`.
fn check_local(v: DVec3, context: &'static str) -> Result<()> {
    check_finite(v, context)?;
    let largest = v.abs().max_element();
    if largest > MAX_BREP_SIZE {
        return Err(too_big(context, largest));
    }
    Ok(())
}

/// A length given to a B-Rep operation (radius, height): finite and at most `MAX_BREP_SIZE`.
pub(crate) fn check_length(x: f64, context: &'static str) -> Result<()> {
    check_finite_f64(x, context)?;
    if x.abs() > MAX_BREP_SIZE {
        return Err(too_big(context, x));
    }
    Ok(())
}

/// Every point of a curve given to a B-Rep operation, as `check_coord`.
pub(crate) fn check_curve(curve: &Polyline, context: &'static str) -> Result<()> {
    curve
        .points()
        .iter()
        .try_for_each(|&p| check_coord(p, context))
}

/// The origin of the local frame for a solid around `points`: the origin itself when their center
/// is within `LOCAL_FRAME_DISTANCE` of it, otherwise that center rounded to whole units.
pub(crate) fn local_frame(points: &[DVec3]) -> DVec3 {
    let (lo, hi) = points.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(lo, hi), &p| (lo.min(p), hi.max(p)),
    );
    let center = (lo + hi) * 0.5;
    if !center.is_finite() || center.abs().max_element() <= LOCAL_FRAME_DISTANCE {
        DVec3::ZERO
    } else {
        center.round()
    }
}

/// `curve` moved into the local frame at `frame`, each point checked to lie within it.
fn into_frame(curve: &Polyline, frame: DVec3, context: &'static str) -> Result<Polyline> {
    if frame == DVec3::ZERO {
        check_curve(curve, context)?;
        curve
            .points()
            .iter()
            .try_for_each(|&p| check_local(p, context))?;
        return Ok(curve.clone());
    }
    let pts: Vec<DVec3> = curve.points().iter().map(|&p| p - frame).collect();
    pts.iter().try_for_each(|&p| check_local(p, context))?;
    Polyline::new(pts, curve.is_closed())
}

/// Smallest box around every vertex of `solid` (a NaN coordinate counts as infinite).
pub(crate) fn vertex_bounds(solid: &Solid) -> (DVec3, DVec3) {
    solid
        .boundaries()
        .iter()
        .flat_map(|shell| shell.vertex_iter())
        .map(|v| {
            let p = v.point();
            let p = DVec3::new(p.x, p.y, p.z);
            if p.is_nan() {
                DVec3::splat(f64::INFINITY)
            } else {
                p
            }
        })
        .fold(
            (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
            |(lo, hi), p| (lo.min(p), hi.max(p)),
        )
}

/// Summary metrics for an exact NURBS B-Rep solid.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BrepStats {
    pub shell_count: usize,
    pub face_count: usize,
    pub edge_count: usize,
    pub vertex_count: usize,
}

/// Exact double-precision NURBS Boundary Representation (B-Rep) solid backed by `truck`.
///
/// The solid is kept in a local frame: its points are `origin` plus the points of `solid`. Near
/// the origin `origin` is zero; far from it, it is the solid's rounded center (see
/// `LOCAL_FRAME_DISTANCE`).
#[derive(Debug, Clone)]
pub struct Brep {
    solid: Solid,
    origin: DVec3,
}

impl PartialEq for Brep {
    fn eq(&self, other: &Self) -> bool {
        if self.stats() != other.stats() {
            return false;
        }
        let pts = |s: &Solid| -> Vec<[f64; 3]> {
            s.boundaries()
                .iter()
                .flat_map(|sh| sh.vertex_iter())
                .map(|v| {
                    let p = v.point();
                    [p.x, p.y, p.z]
                })
                .collect()
        };
        let world = |b: &Brep| -> Vec<[f64; 3]> {
            pts(&b.solid)
                .into_iter()
                .map(|[x, y, z]| (DVec3::new(x, y, z) + b.origin).to_array())
                .collect()
        };
        if self.origin == other.origin {
            pts(&self.solid) == pts(&other.solid)
        } else {
            world(self) == world(other)
        }
    }
}

impl Brep {
    /// A solid given in world coordinates (moved into a local frame if it lies far from the origin).
    pub fn from_solid(solid: Solid) -> Self {
        let (lo, hi) = vertex_bounds(&solid);
        let origin = local_frame(&[lo, hi]);
        if origin == DVec3::ZERO {
            return Self { solid, origin };
        }
        let solid = builder::transformed(&solid, Matrix4::from_translation(-to_vec3(origin)));
        Self { solid, origin }
    }

    /// The solid in its local frame: add `origin()` to its points for world coordinates.
    pub fn solid(&self) -> &Solid {
        &self.solid
    }

    /// Where the local frame of `solid()` sits in world coordinates.
    pub fn origin(&self) -> DVec3 {
        self.origin
    }

    /// The solid with points `origin + solid`, if every vertex lies within `MAX_BREP_SIZE` of
    /// `origin` and within `MAX_BREP_COORD` of the world origin, so a solid that an operation
    /// moved, scaled or grew past either is refused before anything tessellates it.
    pub(crate) fn placed(solid: Solid, origin: DVec3, context: &str) -> Result<Self> {
        let (lo, hi) = vertex_bounds(&solid);
        let local = lo.abs().max(hi.abs()).max_element();
        if local.is_nan() || local > MAX_BREP_SIZE {
            return Err(too_big(
                &format!("the {context} result's farthest point from its center"),
                local,
            ));
        }
        let world = (lo + origin).abs().max((hi + origin).abs()).max_element();
        if world.is_nan() || world > MAX_BREP_COORD {
            return Err(too_far(
                &format!("the {context} result's farthest point from the origin"),
                world,
            ));
        }
        Ok(Self { solid, origin })
    }

    /// This solid mapped by `p -> linear(p - pivot) + pivot + delta`, where `matrix` is `linear`
    /// as a matrix and `world_matrix` the whole map, used as is for a solid at the origin that
    /// stays there (so those results don't change by a bit).
    fn mapped(
        &self,
        linear: impl Fn(DVec3) -> DVec3,
        matrix: Matrix4,
        pivot: DVec3,
        delta: DVec3,
        world_matrix: Matrix4,
        context: &str,
    ) -> Result<Self> {
        let (lo, hi) = vertex_bounds(&self.solid);
        let center = linear(self.origin + (lo + hi) * 0.5 - pivot) + pivot + delta;
        let origin = local_frame(&[center]);
        if self.origin == DVec3::ZERO && origin == DVec3::ZERO {
            return Self::placed(
                builder::transformed(&self.solid, world_matrix),
                origin,
                context,
            );
        }
        let shift = linear(self.origin - pivot) + pivot + delta - origin;
        let local = Matrix4::from_translation(to_vec3(shift)) * matrix;
        Self::placed(builder::transformed(&self.solid, local), origin, context)
    }

    /// `other`'s solid in this solid's local frame, for a boolean between the two.
    fn in_my_frame(&self, other: &Self) -> Result<Solid> {
        if other.origin == self.origin {
            return Ok(other.solid.clone());
        }
        let shift = other.origin - self.origin;
        let apart = shift.abs().max_element();
        if apart.is_nan() || apart > 2.0 * MAX_BREP_SIZE {
            return Err(too_big(
                "the distance between the two solids of a B-Rep boolean",
                apart,
            ));
        }
        Ok(builder::transformed(
            &other.solid,
            Matrix4::from_translation(to_vec3(shift)),
        ))
    }

    /// Topological summary (shells, NURBS faces, edges, vertices).
    pub fn stats(&self) -> BrepStats {
        let boundaries = self.solid.boundaries();
        let shell_count = boundaries.len();
        let face_count: usize = boundaries.iter().map(|s| s.len()).sum();
        let edge_count: usize = boundaries.iter().map(|s| s.edge_iter().count()).sum();
        let vertex_count: usize = boundaries.iter().map(|s| s.vertex_iter().count()).sum();
        BrepStats {
            shell_count,
            face_count,
            edge_count,
            vertex_count,
        }
    }

    /// Exact 6-plane B-Rep box centered at `center` with dimensions `size`.
    pub fn box_centered(center: DVec3, size: DVec3) -> Result<Self> {
        check_coord(center, "brep box center")?;
        check_local(size * 0.5, "brep box half size")?;
        let frame = local_frame(&[center]);
        let center = center - frame;
        if size.x <= 0.0 || size.y <= 0.0 || size.z <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "brep box dimensions must be > 0, got ({}, {}, {})",
                size.x, size.y, size.z
            )));
        }
        let origin = center - size * 0.5;
        let v = builder::vertex(to_pt3(origin));
        let edge = builder::tsweep(&v, Vector3::new(size.x, 0.0, 0.0));
        let face = builder::tsweep(&edge, Vector3::new(0.0, size.y, 0.0));
        let solid = builder::tsweep(&face, Vector3::new(0.0, 0.0, size.z));
        Self::placed(solid, frame, "brep box")
    }

    /// Exact NURBS cylinder along +Z with circular base centered at `base_center`.
    pub fn cylinder(base_center: DVec3, radius: f64, height: f64) -> Result<Self> {
        check_coord(base_center, "brep cylinder base")?;
        let frame = local_frame(&[base_center]);
        let base_center = base_center - frame;
        check_length(radius, "brep cylinder radius")?;
        check_length(height, "brep cylinder height")?;
        if radius <= 0.0 || height <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "brep cylinder radius and height must be > 0, got radius={radius}, height={height}"
            )));
        }
        let v0 = builder::vertex(to_pt3(base_center + DVec3::new(radius, 0.0, 0.0)));
        // In truck-modeling, Rad(7.0) (> 2*PI) explicitly requests a closed full-revolution sweep.
        let circle: Wire = builder::rsweep(&v0, to_pt3(base_center), Vector3::unit_z(), Rad(7.0));
        let disk = builder::try_attach_plane(&[circle]).map_err(|e| {
            CoreError::InvalidParameter(format!("failed to cap cylinder base: {e}"))
        })?;
        let solid = builder::tsweep(&disk, Vector3::new(0.0, 0.0, height));
        Self::placed(solid, frame, "brep cylinder")
    }

    /// Exact rational NURBS sphere centered at `center`.
    pub fn sphere(center: DVec3, radius: f64) -> Result<Self> {
        check_coord(center, "brep sphere center")?;
        let frame = local_frame(&[center]);
        let center = center - frame;
        check_length(radius, "brep sphere radius")?;
        if radius <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "brep sphere radius must be > 0, got {radius}"
            )));
        }
        // Revolve a circular meridian around Z and close both poles with tiny planar caps
        // (radius >= 2% of r so plane-normal cross products stay well above truck's 1e-6 tolerance).
        let eps = (radius * 0.02).max(1e-3).min(radius * 0.25);
        let z_pole = (radius * radius - eps * eps).sqrt();
        let v_south = builder::vertex(to_pt3(center + DVec3::new(eps, 0.0, -z_pole)));
        let v_north = builder::vertex(to_pt3(center + DVec3::new(eps, 0.0, z_pole)));
        let arc = builder::circle_arc(
            &v_north,
            &v_south,
            to_pt3(center + DVec3::new(radius, 0.0, 0.0)),
        );
        let side_shell: Shell =
            builder::rsweep(&arc, to_pt3(center), Vector3::unit_z(), Rad(7.0));

        let mut faces: Vec<_> = side_shell.face_iter().cloned().collect();
        for bwire in side_shell.extract_boundaries() {
            let cap = builder::try_attach_plane(&[bwire.inverse()]).map_err(|e| {
                CoreError::InvalidParameter(format!("failed to cap sphere pole: {e}"))
            })?;
            faces.push(cap);
        }

        let solid = Solid::try_new(vec![Shell::from(faces)]).map_err(|e| {
            CoreError::InvalidParameter(format!("failed to construct sphere solid: {e}"))
        })?;
        Self::placed(solid, frame, "brep sphere")
    }

    /// Build exact NURBS cylindrical struts along all segments of `curves`, optionally placing
    /// one deduplicated NURBS sphere of `node_radius` at every unique curve vertex.
    pub fn pipe_network(
        curves: &[Polyline],
        radius: f64,
        node_radius: f64,
    ) -> Result<Vec<Self>> {
        check_length(radius, "brep_pipe radius")?;
        check_length(node_radius, "brep_pipe node_radius")?;
        for curve in curves {
            check_curve(curve, "brep_pipe curve point")?;
        }
        if radius <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "brep_pipe radius must be > 0, got {radius}"
            )));
        }
        if node_radius < 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "brep_pipe node_radius must be >= 0, got {node_radius}"
            )));
        }

        let mut breps = Vec::new();
        // Keyed by the bits of each rounded coordinate: an `i64` cast saturates past about 9e13,
        // which would merge distinct nodes far from the origin.
        let mut unique_nodes: HashMap<[u64; 3], (DVec3, DVec3)> = HashMap::new();
        const NODE_SCALE: f64 = 1e5;

        let mut record_node = |p: DVec3| {
            let rounded = (p * NODE_SCALE).round() + DVec3::ZERO;
            let key = rounded.to_array().map(f64::to_bits);
            unique_nodes.entry(key).or_insert((rounded, p));
        };

        let mut add_segment = |a: DVec3, b: DVec3| -> Result<()> {
            let delta = b - a;
            let len = delta.length();
            if len <= 1e-9 {
                return Ok(());
            }
            let dir = delta / len;
            let cyl = Self::cylinder(DVec3::ZERO, radius, len)?;
            let aligned = if dir.dot(DVec3::Z) > 1.0 - 1e-12 {
                cyl
            } else if dir.dot(DVec3::Z) < -1.0 + 1e-12 {
                cyl.rotate_axis(DVec3::ZERO, DVec3::X, 180.0)?
            } else {
                let axis = DVec3::Z.cross(dir).normalize();
                let angle_deg = DVec3::Z.dot(dir).clamp(-1.0, 1.0).acos().to_degrees();
                cyl.rotate_axis(DVec3::ZERO, axis, angle_deg)?
            };
            breps.push(aligned.translate(a)?);
            if node_radius > 0.0 {
                record_node(a);
                record_node(b);
            }
            Ok(())
        };

        for curve in curves {
            let pts = curve.points();
            if pts.len() < 2 {
                continue;
            }
            for i in 0..(pts.len() - 1) {
                add_segment(pts[i], pts[i + 1])?;
            }
            if curve.is_closed() {
                add_segment(pts[pts.len() - 1], pts[0])?;
            }
        }

        if breps.is_empty() {
            return Err(CoreError::InvalidParameter(
                "brep_pipe requires at least one non-degenerate curve segment".into(),
            ));
        }

        if node_radius > 0.0 {
            // Deterministic iteration order by sorted quantized key.
            let mut entries: Vec<(DVec3, DVec3)> = unique_nodes.into_values().collect();
            entries.sort_by(|(a, _), (b, _)| {
                a.x.total_cmp(&b.x)
                    .then(a.y.total_cmp(&b.y))
                    .then(a.z.total_cmp(&b.z))
            });
            for (_, center) in entries {
                breps.push(Self::sphere(center, node_radius)?);
            }
        }

        Ok(breps)
    }

    /// Build one merged, closed, watertight exact NURBS B-Rep solid per connected component
    /// of `curves` using local-cluster booleans and circular-rim tube stitching.
    pub fn pipe_network_merged(
        curves: &[Polyline],
        radius: f64,
        node_radius: f64,
        tolerance: f64,
    ) -> Result<Vec<Self>> {
        crate::brep_bool::pipe_network_merged(curves, radius, node_radius, tolerance)
    }

    /// Extrude a closed planar polyline curve along `vector` into an exact B-Rep solid.
    pub fn extrude_curve(curve: &Polyline, vector: DVec3) -> Result<Self> {
        check_local(vector, "brep extrude vector")?;
        check_curve(curve, "brep extrude curve point")?;
        let frame = local_frame(curve.points());
        let curve = &into_frame(curve, frame, "brep extrude curve point")?;
        if !curve.is_closed() {
            return Err(CoreError::InvalidParameter(
                "brep_extrude requires a closed planar curve".into(),
            ));
        }
        if vector.length_squared() <= 1e-24 {
            return Err(CoreError::InvalidParameter(
                "brep_extrude vector cannot be zero".into(),
            ));
        }
        let wire = polyline_to_wire(curve)?;
        let face = builder::try_attach_plane(&[wire]).map_err(|e| {
            CoreError::InvalidParameter(format!("brep_extrude curve must be planar: {e}"))
        })?;
        let solid = ensure_outward_solid(builder::tsweep(&face, to_vec3(vector)));
        Self::placed(solid, frame, "brep extrude")
    }

    /// Extrude a closed planar `outline` with closed `holes` along `vector` into one exact B-Rep
    /// solid: a plate with windows or through-holes. The outline and holes become one planar face
    /// with inner loops, swept once, so no boolean runs and every edge stays a straight line.
    ///
    /// Each hole must lie in the outline's plane, strictly inside it, and must not cross or touch
    /// the outline, another hole, or itself, nor sit inside another hole. Windings do not matter,
    /// and a corner that repeats the one before it (such as a first point drawn again at the end)
    /// is dropped.
    pub fn extrude_curve_with_holes(outline: &Polyline, holes: &[Polyline], vector: DVec3) -> Result<Self> {
        let fail = |msg: String| CoreError::InvalidParameter(format!("brep_extrude_holes: {msg}"));
        check_local(vector, "brep extrude vector")?;
        check_curve(outline, "brep_extrude_holes outline point")?;
        for hole in holes {
            check_curve(hole, "brep_extrude_holes hole point")?;
        }
        let frame = local_frame(outline.points());
        let outline = &into_frame(outline, frame, "brep_extrude_holes outline point")?;
        let holes = &holes
            .iter()
            .map(|h| into_frame(h, frame, "brep_extrude_holes hole point"))
            .collect::<Result<Vec<_>>>()?;
        if vector.length_squared() <= 1e-24 {
            return Err(fail("vector cannot be zero".into()));
        }
        if !outline.is_closed() {
            return Err(fail("outline must be a closed curve".into()));
        }
        if let Some(i) = holes.iter().position(|h| !h.is_closed()) {
            return Err(fail(format!("hole {i} must be a closed curve")));
        }
        let size = extent(outline.points());
        let tol = 1e-9 * (1.0 + size);
        // A repeated corner would leave a zero-length edge, which the checks below would report
        // as the loop touching itself, so drop those corners first.
        let outline = &without_repeated_corners(outline, tol).ok_or_else(|| fail("outline encloses no area".into()))?;
        let holes = &holes
            .iter()
            .enumerate()
            .map(|(i, h)| without_repeated_corners(h, tol).ok_or_else(|| fail(format!("hole {i} encloses no area"))))
            .collect::<Result<Vec<_>>>()?;
        let pts = outline.points();
        let normal = newell_normal(pts).ok_or_else(|| fail("outline encloses no area".into()))?;
        if vector.normalize().dot(normal).abs() < 1e-9 {
            return Err(fail("vector lies in the outline's plane".into()));
        }

        // 2D coordinates in the outline's plane; (u, v, normal) is right-handed, so the outline
        // winds counter-clockwise in them.
        let (origin, u) = (pts[0], normal.any_orthonormal_vector());
        let v = normal.cross(u);
        let to_2d = |c: &Polyline| -> Vec<DVec2> {
            c.points().iter().map(|&p| DVec2::new((p - origin).dot(u), (p - origin).dot(v))).collect()
        };
        let outer = to_2d(outline);
        let inner: Vec<Vec<DVec2>> = holes.iter().map(to_2d).collect();

        let name = |i: usize| if i == 0 { "the outline".to_string() } else { format!("hole {}", i - 1) };
        let loops: Vec<&[DVec2]> = std::iter::once(outer.as_slice()).chain(inner.iter().map(Vec::as_slice)).collect();
        for (i, hole) in holes.iter().enumerate() {
            if hole.points().iter().any(|&p| (p - origin).dot(normal).abs() > 1e-6 * (1.0 + size)) {
                return Err(fail(format!("hole {i} is not in the outline's plane")));
            }
            if signed_area_2d(&inner[i]).abs() <= tol * tol {
                return Err(fail(format!("hole {i} encloses no area")));
            }
            if !point_in_polygon_2d(inner[i][0], &outer) {
                return Err(fail(format!("hole {i} is not inside the outline")));
            }
        }
        for (a, la) in loops.iter().enumerate() {
            if loop_crosses_itself(la, tol) {
                return Err(fail(format!("{} crosses itself", name(a))));
            }
            for (b, lb) in loops.iter().enumerate().skip(a + 1) {
                if loops_touch(la, lb, tol) {
                    return Err(fail(format!("{} crosses or touches {}", name(b), name(a))));
                }
                if a > 0 && (point_in_polygon_2d(lb[0], la) || point_in_polygon_2d(la[0], lb)) {
                    return Err(fail(format!("{} and {} lie one inside the other", name(a), name(b))));
                }
            }
        }

        // The outline winds counter-clockwise about `normal`; every hole must wind the other way.
        let mut wires = vec![polyline_to_wire(outline)?];
        for (hole, hole_2d) in holes.iter().zip(&inner) {
            if signed_area_2d(hole_2d) > 0.0 {
                let reversed: Vec<DVec3> = hole.points().iter().rev().copied().collect();
                wires.push(polyline_to_wire(&Polyline::new(reversed, true)?)?);
            } else {
                wires.push(polyline_to_wire(hole)?);
            }
        }
        let face = builder::try_attach_plane(&wires).map_err(|e| fail(format!("curves must be planar: {e}")))?;
        let solid = ensure_outward_solid(builder::tsweep(&face, to_vec3(vector)));
        Self::placed(solid, frame, "brep extrude")
    }

    /// Revolve a closed planar profile curve around `(origin, axis)` by `angle_deg` degrees
    /// into an exact NURBS B-Rep solid (e.g., 360° flange, ring, or partial elbow).
    pub fn revolve_curve(
        curve: &Polyline,
        origin: DVec3,
        axis: DVec3,
        angle_deg: f64,
    ) -> Result<Self> {
        check_finite(origin, "brep revolve origin")?;
        check_curve(curve, "brep revolve curve point")?;
        check_finite(axis, "brep revolve axis")?;
        check_finite_f64(angle_deg, "brep revolve angle")?;
        let norm_axis = axis.try_normalize().ok_or_else(|| {
            CoreError::InvalidParameter("brep_revolve axis cannot be zero".into())
        })?;
        // Checked before truck sees them: an axis 1e12 or more from the profile sweeps a ring that
        // size, and the sweep's orientation check never finished. Only the axis's distance from
        // the profile counts, and the solid is built around the point of the axis nearest the
        // profile (the center of a full revolution), so an axis point given far along the axis
        // moves there too.
        let (lo, hi) = curve.points().iter().fold(
            (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
            |(lo, hi), &p| (lo.min(p), hi.max(p)),
        );
        let to_profile = (lo + hi) * 0.5 - origin;
        let off_axis = to_profile - norm_axis * to_profile.dot(norm_axis);
        check_local(
            off_axis,
            "the distance from the profile to the brep revolve axis",
        )?;
        let pivot = (lo + hi) * 0.5 - off_axis;
        let frame = local_frame(&[pivot]);
        let curve = &into_frame(curve, frame, "brep revolve curve point (from the axis)")?;
        let origin = if frame == DVec3::ZERO && origin.abs().max_element() <= MAX_BREP_SIZE {
            origin
        } else {
            pivot - frame
        };
        if angle_deg.abs() <= 1e-6 || angle_deg.abs() > 360.0 + 1e-6 {
            return Err(CoreError::InvalidParameter(format!(
                "brep_revolve angle_deg must be in (-360, 0) or (0, 360], got {angle_deg}"
            )));
        }

        // In truck-modeling, |rad| >= 2*PI triggers a closed full revolution; Rad(7.0) avoids
        // floating-point boundary misses around exact TAU.
        let is_full = (angle_deg.abs() - 360.0).abs() <= 1e-4;
        let rad = if is_full {
            Rad(7.0 * angle_deg.signum())
        } else {
            Rad(angle_deg.to_radians())
        };
        // A closed profile drawn with one side along the axis (the usual way to draw a solid of
        // revolution) would sweep that side into a face of zero area, leave zero-length edges at
        // the poles, and give a shell that OpenCascade rejects and that every boolean fails on.
        // Such a profile is revolved as the open profile that remains without that side.
        let axis_profile = if curve.is_closed() {
            profile_off_the_axis(curve, origin, norm_axis)?
        } else {
            if !is_full {
                return Err(CoreError::InvalidParameter(
                    "open profile brep_revolve requires a full 360-degree revolution".into(),
                ));
            }
            Some(curve.points().to_vec())
        };
        let Some(mut pts) = axis_profile else {
            let wire = polyline_to_wire(curve)?;
            let face = builder::try_attach_plane(&[wire]).map_err(|e| {
                CoreError::InvalidParameter(format!("brep_revolve profile must be planar: {e}"))
            })?;
            let solid = ensure_outward_solid(with_flat_ends(builder::rsweep(
                &face,
                to_pt3(origin),
                to_vec3(norm_axis),
                rad,
            )));
            return Self::placed(solid, frame, "brep revolve");
        };
        // Each end must lie on the axis, where it sweeps into a pole. `rsweep` would leave a
        // zero-length circle there, so the shell stays open; `builder::cone` drops it. Snap
        // the ends onto the axis so that truck's own on-axis test sees them there.
        let tol = 1e-6 * (1.0 + extent(&pts));
        let last = pts.len() - 1;
        for (i, end) in [(0, "start"), (last, "end")] {
            let on_axis = origin + norm_axis * (pts[i] - origin).dot(norm_axis);
            let off = pts[i].distance(on_axis);
            if off > tol {
                return Err(CoreError::InvalidParameter(format!(
                    "open profile brep_revolve needs both ends on the axis; its {end} point is {off} away"
                )));
            }
            pts[i] = on_axis;
        }
        let poles = [to_pt3(pts[0]), to_pt3(pts[last])];
        let wire = polyline_to_wire(&Polyline::new(pts, false)?)?;
        let mut shell: Shell = builder::cone(&wire, to_vec3(norm_axis), rad);
        if !is_full {
            close_partial_revolution(&mut shell, poles)?;
        }
        let solid = Solid::try_new(vec![shell]).map_err(|e| {
            CoreError::InvalidParameter(format!(
                "open profile did not form a closed solid (only its ends may touch the axis): {e}"
            ))
        })?;
        Self::placed(ensure_outward_solid(with_flat_ends(solid)), frame, "brep revolve")
    }

    /// Loft an ordered sequence of closed planar curves (matching point counts) into a ruled B-Rep solid.
    pub fn loft_curves(curves: &[Polyline]) -> Result<Self> {
        for curve in curves {
            check_curve(curve, "brep_loft curve point")?;
        }
        let all: Vec<DVec3> = curves
            .iter()
            .flat_map(|c| c.points().iter().copied())
            .collect();
        let frame = local_frame(&all);
        let curves = &curves
            .iter()
            .map(|c| into_frame(c, frame, "brep_loft curve point"))
            .collect::<Result<Vec<_>>>()?;
        if curves.len() < 2 {
            return Err(CoreError::InvalidParameter(format!(
                "brep_loft requires at least 2 curves, got {}",
                curves.len()
            )));
        }
        let n_pts = curves[0].points().len();
        for (i, c) in curves.iter().enumerate() {
            if !c.is_closed() {
                return Err(CoreError::InvalidParameter(format!(
                    "brep_loft curve {i} must be closed"
                )));
            }
            if c.points().len() != n_pts {
                return Err(CoreError::InvalidParameter(format!(
                    "brep_loft requires matching vertex counts: curve 0 has {n_pts}, curve {i} has {}",
                    c.points().len()
                )));
            }
        }

        // A point that repeats the one before it in every curve, such as each curve's first
        // point drawn again at the end, would loft into a zero-area side face: leave it out. A
        // point repeated in only some curves stays, so the curves still pair up point by point
        // (its faces are triangles, as when a triangle is lofted into a square).
        let tols: Vec<f64> = curves.iter().map(|c| 1e-9 * (1.0 + extent(c.points()))).collect();
        let repeats = |a: usize, b: usize| {
            curves.iter().zip(&tols).all(|(c, &tol)| c.points()[a].distance(c.points()[b]) <= tol)
        };
        let mut columns: Vec<usize> = Vec::with_capacity(n_pts);
        for j in 0..n_pts {
            if columns.last().is_none_or(|&k| !repeats(k, j)) {
                columns.push(j);
            }
        }
        while columns.len() > 1 && repeats(columns[columns.len() - 1], columns[0]) {
            columns.pop();
        }
        if columns.len() < 3 {
            return Err(CoreError::InvalidParameter(
                "brep_loft curves need at least 3 distinct points".into(),
            ));
        }
        let n_pts = columns.len();

        // Build shared vertices, horizontal section edges, and vertical seam edges so every
        // adjacent face in the shell shares exact topological Edge handles.
        let mut grid_verts: Vec<Vec<_>> = Vec::with_capacity(curves.len());
        let mut h_edges: Vec<Vec<_>> = Vec::with_capacity(curves.len());
        for c in curves {
            let row_v: Vec<_> = columns.iter().map(|&j| builder::vertex(to_pt3(c.points()[j]))).collect();
            let mut row_e = Vec::with_capacity(n_pts);
            for i in 0..n_pts {
                row_e.push(builder::line(&row_v[i], &row_v[(i + 1) % n_pts]));
            }
            grid_verts.push(row_v);
            h_edges.push(row_e);
        }

        let mut v_edges: Vec<Vec<_>> = Vec::with_capacity(curves.len() - 1);
        for row in 0..(curves.len() - 1) {
            let seam: Vec<_> = grid_verts[row]
                .iter()
                .zip(&grid_verts[row + 1])
                .take(n_pts)
                .map(|(lo, hi)| builder::line(lo, hi))
                .collect();
            v_edges.push(seam);
        }

        let mut faces = Vec::with_capacity(2 + (curves.len() - 1) * n_pts);
        // Bottom cap (oriented opposite bottom wire so edge directions oppose the side quads).
        let bottom_wire = Wire::from(h_edges[0].clone());
        let bottom_face = builder::try_attach_plane(&[bottom_wire.inverse()]).map_err(|e| {
            CoreError::InvalidParameter(format!("brep_loft start curve must be planar: {e}"))
        })?;
        faces.push(bottom_face);

        // Side ruled bilinear NURBS patches sharing exact vertical & horizontal edges.
        for row in 0..(curves.len() - 1) {
            for i in 0..n_pts {
                let next_i = (i + 1) % n_pts;
                let p00 = grid_verts[row][i].point();
                let p10 = grid_verts[row][next_i].point();
                let p01 = grid_verts[row + 1][i].point();
                let p11 = grid_verts[row + 1][next_i].point();
                let surf = Surface::BSplineSurface(BSplineSurface::new(
                    (KnotVec::bezier_knot(1), KnotVec::bezier_knot(1)),
                    vec![vec![p00, p01], vec![p10, p11]],
                ));
                let loop_wire = Wire::from(vec![
                    h_edges[row][i].clone(),
                    v_edges[row][next_i].clone(),
                    h_edges[row + 1][i].inverse(),
                    v_edges[row][i].inverse(),
                ]);
                faces.push(Face::new(vec![loop_wire], surf));
            }
        }

        // Top cap.
        let top_wire = Wire::from(h_edges[curves.len() - 1].clone());
        let top_face = builder::try_attach_plane(&[top_wire]).map_err(|e| {
            CoreError::InvalidParameter(format!("brep_loft end curve must be planar: {e}"))
        })?;
        faces.push(top_face);

        let shell = Shell::from(faces);
        let solid = Solid::try_new(vec![shell]).map_err(|e| {
            CoreError::InvalidParameter(format!("brep_loft failed to close solid shell: {e}"))
        })?;
        Self::placed(ensure_outward_solid(solid), frame, "brep loft")
    }

    pub fn translate(&self, delta: DVec3) -> Result<Self> {
        check_finite(delta, "brep translate vector")?;
        let mat = Matrix4::from_translation(to_vec3(delta));
        let identity = Matrix4::from_scale(1.0);
        self.mapped(|v| v, identity, DVec3::ZERO, delta, mat, "brep translate")
    }

    pub fn rotate_axis(&self, origin: DVec3, axis: DVec3, angle_deg: f64) -> Result<Self> {
        check_coord(origin, "brep rotate origin")?;
        check_finite(axis, "brep rotate axis")?;
        check_finite_f64(angle_deg, "brep rotate angle")?;
        let norm_axis = axis.try_normalize().ok_or_else(|| {
            CoreError::InvalidParameter("brep rotate axis cannot be zero".into())
        })?;
        let to_origin = Matrix4::from_translation(-to_vec3(origin));
        let rot = Matrix4::from_axis_angle(to_vec3(norm_axis).normalize(), Rad(angle_deg.to_radians()));
        let back = Matrix4::from_translation(to_vec3(origin));
        let turn = glam::DQuat::from_axis_angle(norm_axis, angle_deg.to_radians());
        self.mapped(
            |v| turn * v,
            rot,
            origin,
            DVec3::ZERO,
            back * rot * to_origin,
            "brep rotate",
        )
    }

    /// This solid turned, shifted or mirrored. A mirrored solid's faces are turned over, so it
    /// still encloses its inside.
    pub fn moved(&self, by: &RigidMove) -> Result<Self> {
        check_coord(by.from, "brep move origin")?;
        check_coord(by.to, "brep move target")?;
        let [x, y, z] = by.linear.to_cols_array_2d().map(DVec3::from_array);
        let linear = Matrix4::from_cols(
            to_vec3(x).extend(0.0),
            to_vec3(y).extend(0.0),
            to_vec3(z).extend(0.0),
            Vector3::new(0.0, 0.0, 0.0).extend(1.0),
        );
        let world = Matrix4::from_translation(to_vec3(by.to)) * linear * Matrix4::from_translation(-to_vec3(by.from));
        let moved = self.mapped(|v| by.direction(v), linear, by.from, by.to - by.from, world, "brep move")?;
        if !by.is_reflection() {
            return Ok(moved);
        }
        let solid = moved.solid.mapped(|p| *p, Curve::clone, unreflected);
        Ok(Self { solid, origin: moved.origin }.inverted())
    }

    pub fn scale_about(&self, origin: DVec3, factor: DVec3) -> Result<Self> {
        check_coord(origin, "brep scale origin")?;
        check_finite(factor, "brep scale factor")?;
        if factor.x <= 0.0 || factor.y <= 0.0 || factor.z <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "brep scale factors must be > 0, got ({}, {}, {})",
                factor.x, factor.y, factor.z
            )));
        }
        let to_origin = Matrix4::from_translation(-to_vec3(origin));
        let scale = Matrix4::from_nonuniform_scale(factor.x, factor.y, factor.z);
        let back = Matrix4::from_translation(to_vec3(origin));
        self.mapped(
            |v| v * factor,
            scale,
            origin,
            DVec3::ZERO,
            back * scale * to_origin,
            "brep scale",
        )
    }

    /// Exact B-Rep solid boolean union (`a ∪ b`).
    pub fn union(&self, other: &Self, tolerance: f64) -> Result<Self> {
        check_finite_f64(tolerance, "brep boolean tolerance")?;
        if tolerance <= 0.0 {
            return Err(CoreError::InvalidParameter("tolerance must be > 0".into()));
        }
        let other = self.in_my_frame(other)?;
        let solid = crate::brep_bool::boolean_checked(
            &self.solid,
            &other,
            crate::brep_bool::BoolOp::Union,
            tolerance,
        )?;
        Self::placed(solid, self.origin, "brep union")
    }

    /// Exact B-Rep solid boolean intersection (`a ∩ b`).
    pub fn intersection(&self, other: &Self, tolerance: f64) -> Result<Self> {
        check_finite_f64(tolerance, "brep boolean tolerance")?;
        if tolerance <= 0.0 {
            return Err(CoreError::InvalidParameter("tolerance must be > 0".into()));
        }
        let other = self.in_my_frame(other)?;
        let solid = crate::brep_bool::boolean_checked(
            &self.solid,
            &other,
            crate::brep_bool::BoolOp::Intersection,
            tolerance,
        )?;
        Self::placed(solid, self.origin, "brep intersection")
    }

    /// Exact B-Rep solid boolean difference (`a \ b`).
    pub fn difference(&self, other: &Self, tolerance: f64) -> Result<Self> {
        check_finite_f64(tolerance, "brep boolean tolerance")?;
        if tolerance <= 0.0 {
            return Err(CoreError::InvalidParameter("tolerance must be > 0".into()));
        }
        let other = self.in_my_frame(other)?;
        let solid = crate::brep_bool::boolean_checked(
            &self.solid,
            &other,
            crate::brep_bool::BoolOp::Difference,
            tolerance,
        )?;
        Self::placed(solid, self.origin, "brep difference")
    }

    /// Union a slice of B-Rep solids by clustering overlapping bounding boxes deterministically
    /// and merging each overlapping cluster hub-first when compact revolved hubs are present,
    /// otherwise in a balanced binary tree.
    pub fn union_all(breps: &[&Brep], tolerance: f64) -> Result<Vec<Brep>> {
        crate::brep_bool::union_all(breps, tolerance)
    }

    /// Length of the diagonal of the box around the solid's vertices; 0 when it has none.
    pub fn vertex_diagonal(&self) -> f64 {
        let (lo, hi) = vertex_bounds(&self.solid);
        let diag = (hi - lo).length();
        if diag.is_finite() { diag } else { 0.0 }
    }

    /// For a solid read from a file: `Ok(true)` when its faces point inward (so it must be turned
    /// over), `Ok(false)` when outward, and the reason when it doesn't mesh into a closed shape.
    pub(crate) fn check_imported(&self) -> std::result::Result<bool, String> {
        let mesh = self.to_mesh_auto().map_err(|e| format!("it could not be meshed: {e}"))?;
        if mesh.faces().is_empty() {
            return Err("it meshed into no triangles".into());
        }
        let stats = mesh.stats();
        if !stats.is_watertight {
            return Err(format!(
                "its mesh is not closed ({} open and {} non-manifold edges)",
                stats.open_boundary_edges, stats.non_manifold_edges
            ));
        }
        // Measured around the mesh's own center, so a solid far from the origin keeps its sign.
        let verts = mesh.vertices();
        let center = verts.iter().fold(DVec3::ZERO, |a, &v| a + v) / verts.len() as f64;
        let vol6: f64 = mesh
            .faces()
            .iter()
            .map(|&[a, b, c]| {
                let (a, b, c) = (verts[a as usize] - center, verts[b as usize] - center, verts[c as usize] - center);
                a.dot(b.cross(c))
            })
            .sum();
        if !vol6.is_finite() || vol6 == 0.0 {
            return Err("it encloses no volume".into());
        }
        Ok(vol6 < 0.0)
    }

    /// The same solid with every face turned over.
    pub(crate) fn inverted(&self) -> Self {
        let mut solid = self.solid.clone();
        solid.not();
        Self { solid, origin: self.origin }
    }

    /// [`Brep::to_mesh`] with a chord tolerance of 0.2% of the diagonal of the solid's vertex
    /// bounding box, for using the solid as a shape (inside tests, lattice trimming).
    pub fn to_mesh_auto(&self) -> Result<Mesh> {
        let (lo, hi) = vertex_bounds(&self.solid);
        let diag = (hi - lo).length();
        let tolerance = if diag.is_finite() && diag > 0.0 { diag * 2e-3 } else { 1e-3 };
        self.to_mesh(tolerance.max(Self::MIN_TESSELLATION_TOL))
    }

    /// Finest chord tolerance the tessellator accepts (truck's `TOLERANCE`): below it truck's
    /// mesher panics instead of returning an error.
    pub const MIN_TESSELLATION_TOL: f64 = 1e-6;

    /// Tessellate this exact NURBS B-Rep into a triangle `Mesh` for preview rendering or OBJ/STL/GLB export.
    pub fn to_mesh(&self, tolerance: f64) -> Result<Mesh> {
        check_finite_f64(tolerance, "brep tessellation tolerance")?;
        if tolerance < Self::MIN_TESSELLATION_TOL {
            return Err(CoreError::InvalidParameter(format!(
                "tessellation tolerance must be at least {}, got {tolerance}",
                Self::MIN_TESSELLATION_TOL
            )));
        }

        let (mut vertices, faces) = tessellate_solid_closed(&self.solid, tolerance)?;
        if self.origin != DVec3::ZERO {
            for v in &mut vertices {
                *v += self.origin;
            }
        }
        Mesh::new(vertices, faces)
    }
}

/// A shell with each face meshed on its own, as [`triangulate_shell_robust`] gives it.
pub(crate) type MeshedShell = truck_topology::Shell<
    Point3,
    PolylineCurve<Point3>,
    Option<truck_meshalgo::prelude::PolygonMesh>,
>;

/// Tessellate a solid into welded vertices and triangles, in the solid's own coordinates.
pub(crate) fn tessellate_solid(
    solid: &Solid,
    tolerance: f64,
) -> Result<(Vec<DVec3>, Vec<[u32; 3]>)> {
    weld_meshed_shells(solid, &mesh_faces(solid, tolerance))
}

/// Each face of a solid meshed on its own by [`mesh_shell`], ready for [`weld_meshed_shells`].
pub(crate) fn mesh_faces(solid: &Solid, tolerance: f64) -> Vec<MeshedShell> {
    solid.boundaries().iter().map(|shell| mesh_shell(shell, tolerance)).collect()
}

/// Each face of a shell meshed on its own by [`triangulate_shell_robust`], with cut cylinders,
/// cones and twisted patches brought within the tolerance.
pub(crate) fn mesh_shell(shell: &Shell, tolerance: f64) -> MeshedShell {
    let meshed = triangulate_shell_robust(shell, tolerance);
    crate::ruled_face::mesh_ruled_faces(shell, &meshed, tolerance);
    meshed
}

/// [`mesh_faces`] for a mesh that leaves the kernel: curved faces such as a ball's, and those of
/// extruded curves such as a cylinder's side, are brought within the tolerance too. That takes
/// longer and leaves the faces' boundaries as they are, so booleans, which mesh their solids to
/// find crossings and see that results close, do without. Where two surfaces barely touch, the
/// crossing they find depends on those triangles.
pub(crate) fn mesh_faces_closely(solid: &Solid, tolerance: f64) -> Vec<MeshedShell> {
    let meshed = mesh_faces(solid, tolerance);
    for (shell, mesh) in solid.boundaries().iter().zip(&meshed) {
        crate::ruled_face::mesh_curved_faces(shell, mesh, tolerance);
    }
    crate::ruled_face::part_shared_sides(solid.boundaries(), &meshed);
    meshed
}

/// [`mesh_faces_closely`] with a point in the middle of the edges that would mesh as one line;
/// `None` when the solid has none.
fn mesh_faces_apart(solid: &Solid, tolerance: f64) -> Option<Vec<MeshedShell>> {
    let shells = solid.boundaries();
    let parted: Vec<_> = shells.iter().map(|shell| crate::close_edges::parted(shell, tolerance)).collect();
    if parted.iter().all(Option::is_none) {
        return None;
    }
    let mesh = |(shell, parted): (&Shell, &Option<_>)| {
        let meshed = match parted {
            Some(parted) => triangulate_faces(parted, tolerance),
            None => triangulate_faces(shell, tolerance),
        };
        crate::thin_face::mesh_thin_faces(shell, &meshed, tolerance);
        crate::ruled_face::mesh_ruled_faces(shell, &meshed, tolerance);
        crate::ruled_face::mesh_curved_faces(shell, &meshed, tolerance);
        meshed
    };
    let meshed: Vec<_> = shells.iter().zip(&parted).map(mesh).collect();
    crate::ruled_face::part_shared_sides(shells, &meshed);
    Some(meshed)
}

/// A solid's faces meshed one by one and welded into one mesh.
struct WeldedFaces {
    meshed: Vec<MeshedShell>,
    vertices: Vec<DVec3>,
    faces: Vec<[u32; 3]>,
    /// No gaps, and two triangles to every edge.
    closed: bool,
    /// No gaps, but more than two triangles to an edge.
    folded: bool,
}

impl WeldedFaces {
    /// The mesh of `solid` at a tolerance, with edges that came out as one line parted where
    /// that closes it.
    fn at(solid: &Solid, tolerance: f64) -> Result<Self> {
        let first = Self::weld(solid, mesh_faces_closely(solid, tolerance))?;
        let apart = if first.folded { mesh_faces_apart(solid, tolerance) } else { None };
        let apart = apart.and_then(|meshed| Self::weld(solid, meshed).ok());
        Ok(apart.filter(|mesh| mesh.closed).unwrap_or(first))
    }

    fn weld(solid: &Solid, meshed: Vec<MeshedShell>) -> Result<Self> {
        let (vertices, faces) = weld_meshed_shells(solid, &meshed)?;
        let stats = Mesh::new(vertices.clone(), faces.clone()).map(|mesh| mesh.stats());
        let closed = stats.as_ref().is_ok_and(|s| s.is_watertight);
        let folded = stats.is_ok_and(|s| s.open_boundary_edges == 0 && s.non_manifold_edges > 0);
        Ok(Self { meshed, vertices, faces, closed, folded })
    }
}

/// A solid's mesh with, for each triangle, the face it came from (numbered through the shells in
/// order; `None` for a triangle added to close a gap), and each edge as the mesh divides it. In
/// the solid's own coordinates.
pub(crate) struct FacedMesh {
    pub vertices: Vec<DVec3>,
    pub faces: Vec<[u32; 3]>,
    pub face_of: Vec<Option<u32>>,
    /// By edge, numbered as they are first met walking the shells' faces.
    pub edge_points: Vec<Vec<DVec3>>,
}

/// [`tessellate_solid_closed`], keeping track of faces and edges.
pub(crate) fn tessellate_solid_faces(solid: &Solid, tolerance: f64) -> Result<FacedMesh> {
    let mut best = WeldedFaces::at(solid, tolerance)?;
    if !best.closed {
        for fraction in CLOSING_TOLERANCES {
            let finer = tolerance * fraction;
            if finer < Brep::MIN_TESSELLATION_TOL {
                break;
            }
            if let Ok(m) = WeldedFaces::at(solid, finer)
                && m.closed
            {
                best = m;
                break;
            }
        }
    }
    let WeldedFaces { meshed, vertices, faces, .. } = best;

    // The welded vertex at each face mesh's position: the nearest one, found by cells wider than
    // the weld distance.
    const CELL: f64 = 1e-5;
    let cell = |p: DVec3| (p / CELL).floor().to_array().map(|x| x as i64);
    let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::with_capacity(vertices.len());
    for (i, &v) in vertices.iter().enumerate() {
        grid.entry(cell(v)).or_default().push(i as u32);
    }
    let welded = |p: &Point3| -> Vec<u32> {
        let p = DVec3::new(p.x, p.y, p.z);
        let c = cell(p);
        let mut near = Vec::new();
        for code in 0..27 {
            let k = [c[0] + code % 3 - 1, c[1] + code / 3 % 3 - 1, c[2] + code / 9 - 1];
            for &v in grid.get(&k).into_iter().flatten() {
                if vertices[v as usize].distance_squared(p) <= 4e-6 * 4e-6 {
                    near.push(v);
                }
            }
        }
        near
    };
    let mut on_vertex: Vec<Vec<u32>> = vec![Vec::new(); vertices.len()];
    let mut face_index = 0u32;
    let mut edge_ids = HashMap::new();
    let mut edge_points = Vec::new();
    for (shell, orig) in meshed.iter().zip(solid.boundaries()) {
        for (face, orig_face) in shell.face_iter().zip(orig.face_iter()) {
            for p in face.surface().iter().flat_map(|poly| poly.positions()) {
                for v in welded(p) {
                    if on_vertex[v as usize].last() != Some(&face_index) {
                        on_vertex[v as usize].push(face_index);
                    }
                }
            }
            face_index += 1;
            for (wire, orig_wire) in face.boundaries().iter().zip(orig_face.boundaries()) {
                for (edge, orig_edge) in wire.edge_iter().zip(orig_wire.edge_iter()) {
                    edge_ids.entry(orig_edge.id()).or_insert_with(|| {
                        edge_points.push(edge.curve().iter().map(|p| DVec3::new(p.x, p.y, p.z)).collect());
                    });
                }
            }
        }
    }
    // A triangle belongs to the face all its corners lie on. A flat sliver between two faces'
    // shared corners can fit several: its normal decides.
    let normals: Vec<Option<DVec3>> = solid
        .boundaries()
        .iter()
        .flat_map(|s| s.face_iter())
        .map(|f| crate::finish::model::flat_of(&f.oriented_surface()).map(|p| p.normal))
        .collect();
    let face_of = faces
        .iter()
        .map(|tri| {
            let [a, b, c] = tri.map(|i| &on_vertex[i as usize]);
            let mut fits = a.iter().copied().filter(|f| b.contains(f) && c.contains(f));
            let first = fits.next()?;
            let Some(second) = fits.next() else { return Some(first) };
            let [p, q, r] = tri.map(|i| vertices[i as usize]);
            let n = (q - p).cross(r - p).normalize_or_zero();
            let score = |f: &u32| normals[*f as usize].map_or(0.5, |m| m.dot(n));
            [first, second].into_iter().chain(fits).max_by(|x, y| score(x).total_cmp(&score(y)))
        })
        .collect();
    Ok(FacedMesh { vertices, faces, face_of, edge_points })
}

/// Finer tolerances tried, as fractions of the asked one, when a solid's mesh has gaps.
const CLOSING_TOLERANCES: [f64; 3] = [0.7, 0.5, 0.35];
/// Finer ones still, tried when the mesh has no gaps but more than two triangles on an edge: a
/// sliver of a face between two edges so close that both became the same straight line.
const PARTING_TOLERANCES: [f64; 3] = [0.2, 0.1, 0.05];

/// [`tessellate_solid`], meshed again at finer tolerances when the mesh does not close.
///
/// Truck sometimes meshes a curved face with overlapping triangles at one tolerance and not at
/// another, most often next to a vertex where a crossing curve turns, such as on a sphere's
/// equator. The solid itself is closed, so a finer mesh, still within the asked tolerance, is
/// taken when it closes. When none closes, the first mesh is kept as before.
pub(crate) fn tessellate_solid_closed(
    solid: &Solid,
    tolerance: f64,
) -> Result<(Vec<DVec3>, Vec<[u32; 3]>)> {
    let first = WeldedFaces::at(solid, tolerance)?;
    if first.closed {
        return Ok((first.vertices, first.faces));
    }
    let finer_still: &[f64] = if first.folded { &PARTING_TOLERANCES } else { &[] };
    for fraction in CLOSING_TOLERANCES.iter().chain(finer_still) {
        let finer_tolerance = tolerance * fraction;
        if finer_tolerance < Brep::MIN_TESSELLATION_TOL {
            break;
        }
        if let Ok(finer) = WeldedFaces::at(solid, finer_tolerance)
            && finer.closed
        {
            return Ok((finer.vertices, finer.faces));
        }
    }
    Ok((first.vertices, first.faces))
}

/// Welds the face meshes of `solid`'s shells, meshed by [`mesh_faces`], into one
/// mesh of vertices and triangles.
pub(crate) fn weld_meshed_shells(
    solid: &Solid,
    meshed: &[MeshedShell],
) -> Result<(Vec<DVec3>, Vec<[u32; 3]>)> {
    let mut poly = truck_meshalgo::prelude::PolygonMesh::default();
    // Merge the faces' meshes one by one, noting which face each position came from.
    let mut position_face: Vec<usize> = Vec::new();
    let mut face_count = 0;
    for shell in meshed {
        for face in shell.face_iter() {
            if let Some(mut face_poly) = face.surface() {
                if !face.orientation() {
                    face_poly.invert();
                }
                poly.merge(face_poly);
                position_face.resize(poly.positions().len(), face_count);
                face_count += 1;
            }
        }
    }
    let interior = interior_positions(&poly);
    let (lo, hi) = vertex_bounds(solid);
    let diag = (hi - lo).length();
    let weld_tol = if diag.is_finite() && diag > 0.0 {
        3.0e-6_f64.min((diag * 1e-4).max(1e-9))
    } else {
        3.0e-6
    };
    let (mut vertices, mut faces) = weld_positions(&poly, &interior, &position_face, weld_tol)?;
    let open = open_sides(&faces);
    if open > 0 && move_onto_edges(&mut poly, meshed, &interior, &position_face, weld_tol, diag * LOOSEST_EDGE) {
        let (moved, joined) = weld_positions(&poly, &interior, &position_face, weld_tol)?;
        if open_sides(&joined) < open {
            (vertices, faces) = (moved, joined);
        }
    }

    reconcile_manifold_winding(&mut faces);
    resolve_overloaded_edges(&vertices, &mut faces);
    close_tessellation_pinholes(solid, &vertices, &mut faces);
    Ok((vertices, faces))
}

/// The furthest a file's edges can lie off its surfaces for the faces beside them to be joined
/// there, as a part of the solid's size.
const LOOSEST_EDGE: f64 = 1e-3;

/// How many sides of the triangles have no other triangle on them.
fn open_sides(faces: &[[u32; 3]]) -> usize {
    let sides = |&[a, b, c]: &[u32; 3]| [(a, b), (b, c), (c, a)];
    let all: std::collections::HashSet<(u32, u32)> = faces.iter().flat_map(sides).collect();
    all.iter().filter(|&&(a, b)| !all.contains(&(b, a))).count()
}

/// Moves the points on the boundaries of the faces' meshes, all in `poly`, onto the points of the
/// edges they stand for, where those are further off than the weld reaches, up to `loosest`. A
/// file's edges can lie off the surfaces they bound; each face's mesh runs along its own surface
/// beside such an edge, and the two miss each other. Says whether it moved any.
fn move_onto_edges(
    poly: &mut PolygonMesh,
    meshed: &[MeshedShell],
    interior: &[bool],
    position_face: &[usize],
    weld_tol: f64,
    loosest: f64,
) -> bool {
    let positions = poly.positions_mut();
    let nearest = |from: Point3, to: &mut dyn Iterator<Item = (usize, Point3)>| {
        to.map(|(i, p)| (p.distance2(from), i)).min_by(|a, b| a.0.total_cmp(&b.0))
    };
    let mut moved = false;
    let mut start = 0;
    let meshed_faces = meshed.iter().flat_map(|shell| shell.face_iter()).filter(|face| face.surface().is_some());
    for (index, face) in meshed_faces.enumerate() {
        let end = start + position_face[start..].partition_point(|&f| f == index);
        let boundary: Vec<(usize, Point3)> =
            (start..end).filter(|&i| !interior[i]).map(|i| (i, positions[i])).collect();
        start = end;
        let on_edges: Vec<Point3> = face
            .absolute_boundaries()
            .iter()
            .flat_map(|wire| wire.edge_iter())
            .flat_map(|edge| edge.curve().iter().copied().collect::<Vec<_>>())
            .collect();
        for &(i, p) in &boundary {
            let Some((off2, k)) = nearest(p, &mut on_edges.iter().copied().enumerate()) else { break };
            if off2 <= weld_tol * weld_tol || off2 > loosest * loosest {
                continue;
            }
            // Not a point that stands for another place, such as a corner of the whole surface.
            let back = nearest(on_edges[k], &mut boundary.iter().copied());
            if back.is_some_and(|(least, _)| least == off2) {
                positions[i] = on_edges[k];
                moved = true;
            }
        }
    }
    moved
}

/// The vertices and triangles of `poly` with positions closer than `weld_tol` made one.
fn weld_positions(
    poly: &PolygonMesh,
    interior: &[bool],
    position_face: &[usize],
    weld_tol: f64,
) -> Result<(Vec<DVec3>, Vec<[u32; 3]>)> {
    let positions = poly.positions();

    // Weld vertices shared along B-Rep face seams (including curved seam evaluations within
    // truck's 1e-6 tolerance) using 27-neighbor spatial hashing so boundary cells never split seams.
    let weld_tol2 = weld_tol * weld_tol;
    let quant = |x: f64| -> i64 {
        let scaled = (x / weld_tol).floor();
        if scaled.is_finite() {
            scaled.clamp(i64::MIN as f64 + 2.0, i64::MAX as f64 - 2.0) as i64
        } else {
            0
        }
    };
    let mut vertices: Vec<DVec3> = Vec::with_capacity(positions.len());
    let mut weld_map: HashMap<(i64, i64, i64), Vec<u32>> =
        HashMap::with_capacity(positions.len());
    let mut remap = Vec::with_capacity(positions.len());
    // For each welded vertex: the face it came from if all its positions so far lie inside
    // that face's mesh. Two such vertices from different faces are never welded: a face's grid
    // point that happens to land exactly on a seam would otherwise fold the faces together.
    let mut inside_face: Vec<Option<usize>> = Vec::with_capacity(positions.len());
    for (pi, p) in positions.iter().enumerate() {
        let v = DVec3::new(p.x, p.y, p.z);
        let own_inside = interior[pi].then_some(position_face[pi]);
        let key = (quant(v.x), quant(v.y), quant(v.z));
        let mut found: Option<(f64, u32)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = weld_map.get(&(key.0 + dx, key.1 + dy, key.2 + dz)) {
                        for &cand in bucket {
                            if let (Some(a), Some(b)) = (own_inside, inside_face[cand as usize])
                                && a != b
                            {
                                continue;
                            }
                            let d2 = v.distance_squared(vertices[cand as usize]);
                            if d2 <= weld_tol2 && found.is_none_or(|(best_d2, _)| d2 < best_d2) {
                                found = Some((d2, cand));
                            }
                        }
                    }
                }
            }
        }
        let idx = if let Some((_, existing)) = found {
            if inside_face[existing as usize] != own_inside {
                inside_face[existing as usize] = None;
            }
            existing
        } else {
            let next = u32::try_from(vertices.len()).map_err(|_| CoreError::VertexOverflow)?;
            vertices.push(v);
            inside_face.push(own_inside);
            weld_map.entry(key).or_default().push(next);
            next
        };
        remap.push(idx);
    }

    let mut faces: Vec<[u32; 3]> = Vec::new();
    let mut push_tri = |a: u32, b: u32, c: u32| {
        if a != b && b != c && c != a {
            faces.push([a, b, c]);
        }
    };

    for tri in poly.tri_faces() {
        push_tri(remap[tri[0].pos], remap[tri[1].pos], remap[tri[2].pos]);
    }
    for quad in poly.quad_faces() {
        let (a, b, c, d) = (
            remap[quad[0].pos],
            remap[quad[1].pos],
            remap[quad[2].pos],
            remap[quad[3].pos],
        );
        push_tri(a, b, c);
        push_tri(a, c, d);
    }
    for other in poly.other_faces() {
        if other.len() >= 3 {
            let i0 = remap[other[0].pos];
            for k in 1..(other.len() - 1) {
                push_tri(i0, remap[other[k].pos], remap[other[k + 1].pos]);
            }
        }
    }

    Ok((vertices, faces))
}

/// Whether each position of `poly` lies inside the mesh: every edge around it is shared by two
/// of its faces, one each way.
fn interior_positions(poly: &truck_meshalgo::prelude::PolygonMesh) -> Vec<bool> {
    let mut half_edges: std::collections::HashSet<(usize, usize)> =
        std::collections::HashSet::new();
    for face in poly.faces().face_iter() {
        let len = face.len();
        for i in 0..len {
            half_edges.insert((face[i].pos, face[(i + 1) % len].pos));
        }
    }
    let mut interior = vec![true; poly.positions().len()];
    let mut used = vec![false; poly.positions().len()];
    for &(u, v) in &half_edges {
        used[u] = true;
        used[v] = true;
        if !half_edges.contains(&(v, u)) {
            interior[u] = false;
            interior[v] = false;
        }
    }
    for (inside, used) in interior.iter_mut().zip(used) {
        *inside &= used;
    }
    interior
}

fn snap_robust_face_boundaries<C: PolylineableCurve>(
    orig: &truck_topology::Face<Point3, C, Surface>,
    poly: &mut truck_meshalgo::prelude::PolygonMesh,
    tol: f64,
) {
    let mut boundary_pts: Vec<Point3> = Vec::new();
    for wire in orig.absolute_boundaries() {
        for edge in wire.edge_iter() {
            let curve = edge.curve();
            let poly_curve = PolylineCurve::from_curve(&curve, curve.range_tuple(), tol);
            boundary_pts.extend(poly_curve.iter().copied());
        }
    }
    if boundary_pts.is_empty() {
        return;
    }

    let mut half_edges: std::collections::HashSet<(usize, usize)> =
        std::collections::HashSet::new();
    let mut record_face = |ring: &[usize]| {
        let len = ring.len();
        for i in 0..len {
            half_edges.insert((ring[i], ring[(i + 1) % len]));
        }
    };
    for tri in poly.tri_faces() {
        record_face(&[tri[0].pos, tri[1].pos, tri[2].pos]);
    }
    for quad in poly.quad_faces() {
        record_face(&[quad[0].pos, quad[1].pos, quad[2].pos, quad[3].pos]);
    }
    for other in poly.other_faces() {
        if other.len() >= 3 {
            let ring: Vec<usize> = other.iter().map(|v| v.pos).collect();
            record_face(&ring);
        }
    }

    let mut boundary_verts = vec![false; poly.positions().len()];
    for &(u, v) in &half_edges {
        if !half_edges.contains(&(v, u)) {
            if let Some(slot) = boundary_verts.get_mut(u) {
                *slot = true;
            }
            if let Some(slot) = boundary_verts.get_mut(v) {
                *slot = true;
            }
        }
    }

    let snap_tol2 = (tol * 0.5).min(1e-2).powi(2);
    let positions = poly.positions_mut();
    for (vi, &is_bdry) in boundary_verts.iter().enumerate() {
        if !is_bdry {
            continue;
        }
        let p = positions[vi];
        let mut best_d2 = snap_tol2;
        let mut best_q = None;
        for &q in &boundary_pts {
            let dx = p.x - q.x;
            let dy = p.y - q.y;
            let dz = p.z - q.z;
            let d2 = dx * dx + dy * dy + dz * dz;
            if d2 <= best_d2 {
                best_d2 = d2;
                best_q = Some(q);
            }
        }
        if let Some(q) = best_q {
            positions[vi] = q;
        }
    }
}

/// Whether a surface comes to a tip on the axis it turns around: a disc, a cone or a ball.
fn has_tip(surface: &Surface) -> bool {
    matches!(surface, Surface::RevolutedCurve(turned)
        if turned.entity().is_front_fixed() || turned.entity().is_back_fixed())
}

pub(crate) fn triangulate_shell_robust(shell: &Shell, tol: f64) -> MeshedShell {
    // Internal callers mesh at fractions of a fine tolerance (boolean retries, closing retries);
    // truck panics below its floor, so they get the floor instead.
    let tol = tol.max(Brep::MIN_TESSELLATION_TOL);
    let meshed = triangulate_faces(shell, tol);
    crate::thin_face::mesh_thin_faces(shell, &meshed, tol);
    meshed
}

/// Each face of `shell` meshed by truck, a second way where the first fails.
fn triangulate_faces<C: PolylineableCurve>(
    shell: &truck_topology::Shell<Point3, C, Surface>,
    tol: f64,
) -> MeshedShell {
    let meshed = mesh_by_truck(shell, tol);
    for (dst, orig) in meshed.face_iter().zip(shell.face_iter()) {
        // Near a tip truck finds no parameters for a point, or those of a point on the far side of
        // the axis, and then meshes far more than the face.
        if dst.surface().is_none() || has_tip(&orig.surface()) {
            let single = truck_topology::Shell::from(vec![orig.clone()])
                .mapped(|p| *p, C::clone, |s| Searched(s.clone()))
                .robust_triangulation(tol);
            if let Some(mut poly) = single.face_iter().next().and_then(|f| f.surface()) {
                snap_robust_face_boundaries(orig, &mut poly, tol);
                dst.set_surface(Some(poly));
            }
        }
    }
    meshed
}

fn push_pinhole_tri(
    tri: [u32; 3],
    faces: &mut Vec<[u32; 3]>,
    directed: &mut HashMap<(u32, u32), usize>,
) {
    faces.push(tri);
    for (u, v) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
        *directed.entry((u, v)).or_insert(0) += 1;
    }
}

fn split_longest_edge_triangle(
    faces: &mut Vec<[u32; 3]>,
    directed: &mut HashMap<(u32, u32), usize>,
    vertices: &[DVec3],
    cycle: [u32; 3],
) -> bool {
    let pairs = [(0, 1, 2), (1, 2, 0), (2, 0, 1)];
    let (pi, qi, mi) = pairs
        .into_iter()
        .max_by(|&(a0, b0, _), &(a1, b1, _)| {
            let d0 = vertices[cycle[a0] as usize].distance_squared(vertices[cycle[b0] as usize]);
            let d1 = vertices[cycle[a1] as usize].distance_squared(vertices[cycle[b1] as usize]);
            d0.total_cmp(&d1)
        })
        .unwrap_or((0, 1, 2));
    let (p, q, m) = (cycle[pi], cycle[qi], cycle[mi]);
    for tri in faces.iter_mut() {
        for edge_pos in 0..3 {
            let a = tri[edge_pos];
            let b = tri[(edge_pos + 1) % 3];
            let opp = tri[(edge_pos + 2) % 3];
            if a == q
                && b == p
                && opp != m
                && directed.get(&(m, opp)).copied().unwrap_or(0) == 0
                && directed.get(&(opp, m)).copied().unwrap_or(0) == 0
            {
                for (u, v) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                    if let Some(cnt) = directed.get_mut(&(u, v)) {
                        *cnt = cnt.saturating_sub(1);
                    }
                }
                let t0 = [q, m, opp];
                let t1 = [m, p, opp];
                *tri = t0;
                for (u, v) in [(t0[0], t0[1]), (t0[1], t0[2]), (t0[2], t0[0])] {
                    *directed.entry((u, v)).or_insert(0) += 1;
                }
                push_pinhole_tri(t1, faces, directed);
                return true;
            }
        }
    }
    false
}

fn pick_ccw_pinhole_turn(
    prev: u32,
    curr: u32,
    unused: &[u32],
    vertices: &[DVec3],
    vertex_normals: &HashMap<u32, DVec3>,
) -> Option<u32> {
    let n = vertex_normals
        .get(&curr)
        .copied()
        .unwrap_or(DVec3::ZERO)
        .normalize_or_zero();
    if n.length_squared() < 1e-12 {
        return None;
    }
    let ref_axis = if n.z.abs() < 0.9 { DVec3::Z } else { DVec3::Y };
    let ex = ref_axis.cross(n).normalize_or_zero();
    let ey = n.cross(ex).normalize_or_zero();
    let pc = vertices[curr as usize];
    let d_prev = vertices[prev as usize] - pc;
    let a_prev = d_prev.dot(ey).atan2(d_prev.dot(ex));

    let mut best: Option<(f64, u32)> = None;
    for &w in unused {
        let dw = vertices[w as usize] - pc;
        let aw = dw.dot(ey).atan2(dw.dot(ex));
        let mut delta = (aw - a_prev).rem_euclid(std::f64::consts::TAU);
        if delta < 1e-12 {
            delta = std::f64::consts::TAU;
        }
        if best.is_none_or(|(bd, _)| delta < bd) {
            best = Some((delta, w));
        }
    }
    best.map(|(_, w)| w)
}

fn fill_pinhole_polygon(
    poly: Vec<u32>,
    vertices: &[DVec3],
    faces: &mut Vec<[u32; 3]>,
    directed: &mut HashMap<(u32, u32), usize>,
) {
    if poly.len() == 3 {
        let tri = [poly[0], poly[1], poly[2]];
        let area = 0.5
            * (vertices[tri[1] as usize] - vertices[tri[0] as usize])
                .cross(vertices[tri[2] as usize] - vertices[tri[0] as usize])
                .length();
        if area > 1e-12 || !split_longest_edge_triangle(faces, directed, vertices, tri) {
            push_pinhole_tri(tri, faces, directed);
        }
        return;
    }

    let pts: Vec<DVec3> = poly.iter().map(|&v| vertices[v as usize]).collect();
    let Some(normal) = newell_normal(&pts) else {
        return;
    };
    let has_edge = |u: u32, v: u32, dir: &HashMap<(u32, u32), usize>| -> bool {
        dir.get(&(u, v)).copied().unwrap_or(0) > 0
            || dir.get(&(v, u)).copied().unwrap_or(0) > 0
    };

    if poly.len() == 4 {
        let [a, b, c, d] = [poly[0], poly[1], poly[2], poly[3]];
        let eval_diag = |d0: u32, d1: u32, t0: [u32; 3], t1: [u32; 3]| -> (bool, bool, f64) {
            let free = !has_edge(d0, d1, directed);
            let c0 = (vertices[t0[1] as usize] - vertices[t0[0] as usize])
                .cross(vertices[t0[2] as usize] - vertices[t0[0] as usize]);
            let c1 = (vertices[t1[1] as usize] - vertices[t1[0] as usize])
                .cross(vertices[t1[2] as usize] - vertices[t1[0] as usize]);
            let valid = c0.dot(normal) > 0.0 && c1.dot(normal) > 0.0;
            let min_area = 0.5 * c0.length().min(c1.length());
            (free, valid, min_area)
        };
        let p_ac = ([a, b, c], [a, c, d]);
        let p_bd = ([b, c, d], [b, d, a]);
        let s_ac = eval_diag(a, c, p_ac.0, p_ac.1);
        let s_bd = eval_diag(b, d, p_bd.0, p_bd.1);
        if !s_ac.0 && !s_bd.0 {
            return;
        }
        let use_ac = match (s_ac.0, s_bd.0) {
            (true, false) => true,
            (false, true) => false,
            _ => match (s_ac.1, s_bd.1) {
                (true, false) => true,
                (false, true) => false,
                _ => s_ac.2 >= s_bd.2,
            },
        };
        let chosen = if use_ac { p_ac } else { p_bd };
        push_pinhole_tri(chosen.0, faces, directed);
        push_pinhole_tri(chosen.1, faces, directed);
        return;
    }

    let mut rem = poly;
    let mut pending_tris: Vec<[u32; 3]> = Vec::with_capacity(rem.len().saturating_sub(2));
    let mut added_edges: std::collections::BTreeSet<(u32, u32)> = std::collections::BTreeSet::new();
    let ref_axis = if normal.z.abs() < 0.9 { DVec3::Z } else { DVec3::Y };
    let ex = ref_axis.cross(normal).normalize_or_zero();
    let ey = normal.cross(ex).normalize_or_zero();
    while rem.len() > 3 {
        let m = rem.len();
        let mut best_ear: Option<(usize, f64)> = None;
        for i in 0..m {
            let ip = (i + m - 1) % m;
            let inx = (i + 1) % m;
            let pa = vertices[rem[ip] as usize];
            let pb = vertices[rem[i] as usize];
            let pc = vertices[rem[inx] as usize];
            let cross = (pb - pa).cross(pc - pa);
            let area = 0.5 * cross.length();
            if area <= 1e-12
                || cross.dot(normal) <= 0.0
                || has_edge(rem[ip], rem[inx], directed)
                || added_edges.contains(&(rem[ip], rem[inx]))
                || added_edges.contains(&(rem[inx], rem[ip]))
            {
                continue;
            }
            let a2 = DVec2::new(pa.dot(ex), pa.dot(ey));
            let b2 = DVec2::new(pb.dot(ex), pb.dot(ey));
            let c2 = DVec2::new(pc.dot(ex), pc.dot(ey));
            let has_inside = (0..m).any(|k| {
                k != ip && k != i && k != inx && {
                    let pk = vertices[rem[k] as usize];
                    point_in_2d_tri(DVec2::new(pk.dot(ex), pk.dot(ey)), a2, b2, c2)
                }
            });
            if !has_inside && best_ear.is_none_or(|(_, ba)| area > ba) {
                best_ear = Some((i, area));
            }
        }
        let Some((ear_idx, _)) = best_ear else {
            return;
        };
        let ip = (ear_idx + m - 1) % m;
        let inx = (ear_idx + 1) % m;
        pending_tris.push([rem[ip], rem[ear_idx], rem[inx]]);
        added_edges.insert((rem[ip], rem[inx]));
        rem.remove(ear_idx);
    }
    if rem.len() == 3 {
        pending_tris.push([rem[0], rem[1], rem[2]]);
        for tri in pending_tris {
            push_pinhole_tri(tri, faces, directed);
        }
    }
}

fn point_in_2d_tri(p: DVec2, a: DVec2, b: DVec2, c: DVec2) -> bool {
    let c0 = (b - a).perp_dot(p - a);
    let c1 = (c - b).perp_dot(p - b);
    let c2 = (a - c).perp_dot(p - c);
    c0 >= -1e-12 && c1 >= -1e-12 && c2 >= -1e-12
}

struct EdgeTriRef {
    fi: usize,
    opp: u32,
    fwd: bool,
}

struct QuadFlip {
    f0: usize,
    f1: usize,
    t0: [u32; 3],
    t1: [u32; 3],
    score: f64,
}

fn resolve_overloaded_edges(vertices: &[DVec3], faces: &mut [[u32; 3]]) {
    let mut edge_tris: HashMap<(u32, u32), Vec<EdgeTriRef>> =
        HashMap::with_capacity(faces.len() * 3 / 2);
    let mut all_edges: HashMap<(u32, u32), usize> = HashMap::with_capacity(faces.len() * 3 / 2);

    for (fi, &[a, b, c]) in faces.iter().enumerate() {
        for (u, v, opp) in [(a, b, c), (b, c, a), (c, a, b)] {
            let (key, fwd) = if u < v { ((u, v), true) } else { ((v, u), false) };
            *all_edges.entry(key).or_insert(0) += 1;
            edge_tris
                .entry(key)
                .or_default()
                .push(EdgeTriRef { fi, opp, fwd });
        }
    }

    let mut overloaded: Vec<(u32, u32)> = all_edges
        .iter()
        .filter_map(|(&k, &cnt)| (cnt > 2).then_some(k))
        .collect();
    overloaded.sort_unstable();

    let mut used_faces = vec![false; faces.len()];
    let tri_normal = |t: [u32; 3]| -> DVec3 {
        let va = vertices[t[0] as usize];
        let vb = vertices[t[1] as usize];
        let vc = vertices[t[2] as usize];
        (vb - va).cross(vc - va)
    };

    for (u, v) in overloaded {
        let Some(entries) = edge_tris.get(&(u, v)) else {
            continue;
        };
        if entries.len() < 4 {
            continue;
        }
        let mut best_flip: Option<QuadFlip> = None;
        for (i, e0) in entries.iter().enumerate() {
            if used_faces[e0.fi] {
                continue;
            }
            for e1 in &entries[(i + 1)..] {
                if used_faces[e1.fi] || e0.fi == e1.fi || e0.opp == e1.opp || e0.fwd == e1.fwd {
                    continue;
                }
                let diag_key = if e0.opp < e1.opp {
                    (e0.opp, e1.opp)
                } else {
                    (e1.opp, e0.opp)
                };
                if all_edges.contains_key(&diag_key) {
                    continue;
                }
                let (t0, t1, nt0, nt1) = if e0.fwd {
                    (
                        [e0.opp, u, v],
                        [e1.opp, v, u],
                        [e0.opp, u, e1.opp],
                        [e0.opp, e1.opp, v],
                    )
                } else {
                    (
                        [e0.opp, v, u],
                        [e1.opp, u, v],
                        [e0.opp, v, e1.opp],
                        [e0.opp, e1.opp, u],
                    )
                };
                let u0 = tri_normal(t0).normalize_or_zero();
                let u1 = tri_normal(t1).normalize_or_zero();
                if u0.dot(u1) < 0.7 {
                    continue;
                }
                let n0_new = tri_normal(nt0);
                let n1_new = tri_normal(nt1);
                let a0 = 0.5 * n0_new.length();
                let a1 = 0.5 * n1_new.length();
                if a0 <= 1e-12 || a1 <= 1e-12 {
                    continue;
                }
                if n0_new.normalize_or_zero().dot(u0) < 0.7
                    || n1_new.normalize_or_zero().dot(u1) < 0.7
                {
                    continue;
                }
                let score = a0.min(a1);
                if best_flip.as_ref().is_none_or(|b| score > b.score) {
                    best_flip = Some(QuadFlip {
                        f0: e0.fi,
                        f1: e1.fi,
                        t0: nt0,
                        t1: nt1,
                        score,
                    });
                }
            }
        }
        if let Some(flip) = best_flip {
            faces[flip.f0] = flip.t0;
            faces[flip.f1] = flip.t1;
            used_faces[flip.f0] = true;
            used_faces[flip.f1] = true;
            let diag_key = if flip.t0[0] < flip.t1[1] {
                (flip.t0[0], flip.t1[1])
            } else {
                (flip.t1[1], flip.t0[0])
            };
            all_edges.insert(diag_key, 2);
        }
    }
}

fn close_tessellation_pinholes(solid: &Solid, vertices: &[DVec3], faces: &mut Vec<[u32; 3]>) {
    if !solid
        .boundaries()
        .iter()
        .all(|s| s.shell_condition() == truck_topology::shell::ShellCondition::Closed)
    {
        return;
    }

    let mut directed: HashMap<(u32, u32), usize> = HashMap::with_capacity(faces.len() * 3);
    let mut vertex_normals: HashMap<u32, DVec3> = HashMap::new();
    for &[a, b, c] in faces.iter() {
        *directed.entry((a, b)).or_insert(0) += 1;
        *directed.entry((b, c)).or_insert(0) += 1;
        *directed.entry((c, a)).or_insert(0) += 1;
        let cross = (vertices[b as usize] - vertices[a as usize])
            .cross(vertices[c as usize] - vertices[a as usize]);
        for v in [a, b, c] {
            *vertex_normals.entry(v).or_insert(DVec3::ZERO) += cross;
        }
    }

    let mut open_edges: Vec<(u32, u32)> = directed
        .iter()
        .filter_map(|(&(u, v), &cnt)| {
            (cnt == 1 && !directed.contains_key(&(v, u))).then_some((u, v))
        })
        .collect();
    if open_edges.is_empty() {
        return;
    }
    open_edges.sort_unstable();

    let mut next_map: HashMap<u32, Vec<u32>> = HashMap::new();
    for &(u, v) in &open_edges {
        next_map.entry(u).or_default().push(v);
    }

    let mut used_edges: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
    for &(start_u, start_v) in &open_edges {
        if used_edges.contains(&(start_u, start_v)) {
            continue;
        }
        let mut forward = vec![start_u];
        let mut path_edges = vec![(start_u, start_v)];
        let mut prev = start_u;
        let mut curr = start_v;
        let mut ok = true;
        while curr != start_u {
            if forward.len() >= 12 || forward.contains(&curr) {
                ok = false;
                break;
            }
            let Some(cands) = next_map.get(&curr) else {
                ok = false;
                break;
            };
            let unused: Vec<u32> = cands
                .iter()
                .copied()
                .filter(|&w| !used_edges.contains(&(curr, w)))
                .collect();
            let next_v = if unused.len() == 1 {
                unused[0]
            } else if unused.len() > 1 {
                let Some(w) = pick_ccw_pinhole_turn(prev, curr, &unused, vertices, &vertex_normals)
                else {
                    ok = false;
                    break;
                };
                w
            } else {
                ok = false;
                break;
            };
            forward.push(curr);
            path_edges.push((curr, next_v));
            prev = curr;
            curr = next_v;
        }
        if !ok || forward.len() < 3 {
            continue;
        }
        for e in path_edges {
            used_edges.insert(e);
        }
        forward.reverse();
        fill_pinhole_polygon(forward, vertices, faces, &mut directed);
    }
}

/// Reconcile isolated single-triangle winding flips (e.g. from curved-boundary chord grazing in
/// `truck-meshalgo`'s `make_face_compatible_to_normal`) per connected 2-manifold component, keeping
/// each component's majority orientation intact (so outward shells stay outward and voids stay inward).
fn reconcile_manifold_winding(faces: &mut [[u32; 3]]) {
    let n = faces.len();
    if n < 2 {
        return;
    }

    let mut half_edges: Vec<((u32, u32), usize, bool)> = Vec::with_capacity(n * 3);
    for (ti, &[a, b, c]) in faces.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let (key, forward) = if u < v { ((u, v), true) } else { ((v, u), false) };
            half_edges.push((key, ti, forward));
        }
    }
    half_edges.sort_unstable_by_key(|&(key, ti, _)| (key, ti));

    let mut adj: Vec<Vec<(usize, bool)>> = vec![Vec::new(); n];
    let mut i = 0;
    while i < half_edges.len() {
        let key = half_edges[i].0;
        let mut j = i + 1;
        while j < half_edges.len() && half_edges[j].0 == key {
            j += 1;
        }
        if j - i == 2 {
            let (_, t0, f0) = half_edges[i];
            let (_, t1, f1) = half_edges[i + 1];
            if t0 != t1 {
                let needs_same_flip = f0 != f1;
                adj[t0].push((t1, needs_same_flip));
                adj[t1].push((t0, needs_same_flip));
            }
        }
        i = j;
    }

    let mut visited = vec![false; n];
    let mut flip = vec![false; n];
    let mut queue = std::collections::VecDeque::new();
    for start in 0..n {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        flip[start] = false;
        queue.push_back(start);

        let mut comp = Vec::new();
        while let Some(curr) = queue.pop_front() {
            comp.push(curr);
            for &(nbr, same_flip) in &adj[curr] {
                let desired = if same_flip { flip[curr] } else { !flip[curr] };
                if !visited[nbr] {
                    visited[nbr] = true;
                    flip[nbr] = desired;
                    queue.push_back(nbr);
                }
            }
        }

        let flip_count = comp.iter().filter(|&&idx| flip[idx]).count();
        let invert_majority = flip_count * 2 > comp.len();
        for idx in comp {
            if flip[idx] ^ invert_majority {
                faces[idx].swap(1, 2);
            }
        }
    }
}

/// `surface`, or the plane it lies in when it is a straight line turned square to its axis: the
/// flat end of a turned solid. The plane faces the same way.
///
/// As a turned surface a flat end has a pole in its middle, and a cut that passes near it bends
/// sharply in the surface's parameters. OpenCascade misreads such faces, and here they came out of
/// booleans and measuring wrong too.
pub(crate) fn flat_turn_as_plane(surface: &Surface) -> Surface {
    let Surface::RevolutedCurve(turned) = surface else {
        return surface.clone();
    };
    let (line, axis) = (turned.entity().entity_curve(), turned.entity().axis().normalize());
    let (t0, t1) = line.range_tuple();
    let start = line.subs(t0);
    let chord = line.subs(t1) - start;
    let tol = 1e-9 * (1.0 + chord.magnitude());
    let flat = [0.25, 0.5, 0.75, 1.0].iter().all(|&s| {
        let off = line.subs(t0 + (t1 - t0) * s) - start;
        off.dot(axis).abs() <= tol && (off - chord * s).magnitude() <= tol
    });
    if !flat || chord.magnitude() <= tol {
        return surface.clone();
    }
    // An inverted surface has its parameters the other way round.
    let on_line = |t: f64| if turned.orientation() { (t, 0.0) } else { (0.0, t) };
    let point = |t: f64| surface.subs(on_line(t).0, on_line(t).1);
    let middle = on_line((t0 + t1) * 0.5);
    let normal = surface.normal(middle.0, middle.1);
    // A line through the axis has no normal there.
    let sound = normal.magnitude2() > 0.5;
    if !sound {
        return surface.clone();
    }
    let (at, along) = (point(t0), (point(t1) - point(t0)).normalize());
    Surface::Plane(Plane::new(at, at + along, at + normal.cross(along)))
}

/// `solid` with its flat turned faces on planes: see [`flat_turn_as_plane`].
fn with_flat_ends(solid: Solid) -> Solid {
    solid.mapped(|p| *p, Curve::clone, flat_turn_as_plane)
}

/// Invert a closed B-Rep solid if its coarse tessellation has negative signed volume,
/// ensuring outward-facing surface normals regardless of profile winding or sweep sign.
fn ensure_outward_solid(mut solid: Solid) -> Solid {
    let tolerance = coarse_tolerance(&solid);
    if solid.boundaries().iter().map(|shell| shell_volume6(shell, tolerance)).sum::<f64>() < 0.0 {
        solid.not();
    }
    solid
}

/// [`volume6`] of a shell's mesh.
fn shell_volume6(shell: &Shell, tolerance: f64) -> f64 {
    volume6(&triangulate_shell_robust(shell, tolerance).to_polygon())
}

/// Tolerance for a tessellation that only needs the sign of a volume: 0.1, and coarser for a big
/// solid so it still tessellates into a few thousand triangles at most.
fn coarse_tolerance(solid: &Solid) -> f64 {
    let (lo, hi) = vertex_bounds(solid);
    (0.1f64).max((hi - lo).max_element() * 1e-3)
}

/// Six times the volume a closed polygon mesh encloses: positive when its faces point outward.
fn volume6(poly: &PolygonMesh) -> f64 {
    let pos = poly.positions();
    let mut vol6 = 0.0f64;
    let mut accum = |a: usize, b: usize, c: usize| {
        let va = DVec3::new(pos[a].x, pos[a].y, pos[a].z);
        let vb = DVec3::new(pos[b].x, pos[b].y, pos[b].z);
        let vc = DVec3::new(pos[c].x, pos[c].y, pos[c].z);
        vol6 += va.dot(vb.cross(vc));
    };
    for tri in poly.tri_faces() {
        accum(tri[0].pos, tri[1].pos, tri[2].pos);
    }
    for quad in poly.quad_faces() {
        accum(quad[0].pos, quad[1].pos, quad[2].pos);
        accum(quad[0].pos, quad[2].pos, quad[3].pos);
    }
    for other in poly.other_faces() {
        if other.len() >= 3 {
            for k in 1..(other.len() - 1) {
                accum(other[0].pos, other[k].pos, other[k + 1].pos);
            }
        }
    }
    vol6
}

/// Unit normal of a closed polygon by Newell's method (the polygon winds counter-clockwise about
/// it), or `None` if the polygon encloses no area.
pub(crate) fn newell_normal(pts: &[DVec3]) -> Option<DVec3> {
    let n: DVec3 = (0..pts.len())
        .map(|i| {
            let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
            DVec3::new((a.y - b.y) * (a.z + b.z), (a.z - b.z) * (a.x + b.x), (a.x - b.x) * (a.y + b.y))
        })
        .sum();
    let len = n.length();
    (len.is_finite() && len > 1e-12).then(|| n / len)
}

/// `curve` minus each point within `tol` of the one before it (on a closed curve the last point
/// comes before the first), or `None` if too few points remain to make a curve.
fn without_repeated_corners(curve: &Polyline, tol: f64) -> Option<Polyline> {
    let (pts, closed) = (curve.points(), curve.is_closed());
    let n = pts.len();
    let kept: Vec<DVec3> = (0..n)
        .filter(|&i| (i == 0 && !closed) || pts[i].distance(pts[(i + n - 1) % n]) > tol)
        .map(|i| pts[i])
        .collect();
    Polyline::new(kept, closed).ok()
}

/// The open profile left when the sides of a closed revolve profile that lie along the axis are
/// taken away, running from one end of that stretch of axis around to the other; `None` if no
/// side lies along the axis.
///
/// Corners that only touch the axis are left alone. A profile with sides along the axis in two
/// places, or with every side on it, would give a pinched or empty solid, and is refused.
fn profile_off_the_axis(
    curve: &Polyline,
    origin: DVec3,
    axis: DVec3,
) -> Result<Option<Vec<DVec3>>> {
    let tol = 1e-6 * (1.0 + extent(curve.points()));
    let Some(curve) = without_repeated_corners(curve, 1e-9 * (1.0 + extent(curve.points()))) else {
        return Ok(None);
    };
    let pts = curve.points();
    let n = pts.len();
    let on_axis: Vec<bool> = pts
        .iter()
        .map(|&p| {
            let d = p - origin;
            (d - axis * d.dot(axis)).length() <= tol
        })
        .collect();
    let along = |i: usize| on_axis[i] && on_axis[(i + 1) % n];
    if (0..n).all(along) {
        return Err(CoreError::InvalidParameter(
            "brep_revolve profile lies entirely on the axis".into(),
        ));
    }
    // Side `i` runs from point `i` to point `i + 1`; a stretch along the axis starts at a side
    // along it whose previous side is not.
    let starts: Vec<usize> = (0..n)
        .filter(|&i| along(i) && !along((i + n - 1) % n))
        .collect();
    match starts.as_slice() {
        [] => Ok(None),
        [first] => {
            let mut last = *first;
            while along((last + 1) % n) {
                last = (last + 1) % n;
            }
            // From the end of the stretch (point last + 1) forward to its start (point first).
            let count = (first + n - (last + 1)) % n + 1;
            Ok(Some((0..count).map(|k| pts[(last + 1 + k) % n]).collect()))
        }
        _ => Err(CoreError::InvalidParameter(
            "brep_revolve profile has sides along the axis in more than one place; the solid would be pinched there".into(),
        )),
    }
}

/// Closes the open shell that `builder::cone` sweeps from an axis-to-axis profile through less
/// than a full turn: the profile at the start and at the end of the sweep each become a planar
/// face, closed by one straight edge along the axis that both of them share. `poles` are the
/// profile's two ends, on the axis.
fn close_partial_revolution(shell: &mut Shell, poles: [Point3; 2]) -> Result<()> {
    use truck_modeling::Tolerance;
    let fail = || {
        CoreError::InvalidParameter(
            "brep_revolve could not close the ends of the partial revolution".into(),
        )
    };
    let boundaries = shell.extract_boundaries();
    let [boundary] = boundaries.as_slice() else {
        return Err(fail());
    };
    // The boundary runs along one copy of the profile from pole to pole and back along the other.
    let mut edges: Vec<_> = boundary.edge_iter().cloned().collect();
    let at = |e: &truck_modeling::Edge, pole: Point3| e.front().point().near(&pole);
    let start = edges
        .iter()
        .position(|e| at(e, poles[0]))
        .ok_or_else(fail)?;
    edges.rotate_left(start);
    let split = edges
        .iter()
        .position(|e| at(e, poles[1]))
        .ok_or_else(fail)?;
    if split == 0 || split == edges.len() {
        return Err(fail());
    }
    let second = edges.split_off(split);
    let pole_a = edges[0].front().clone();
    let pole_b = second[0].front().clone();
    // A cap runs along its profile against the shell's boundary, then along the axis.
    let axis_edge = builder::line(&pole_a, &pole_b);
    let mut wire0 = Wire::from(edges).inverse();
    wire0.push_back(axis_edge.clone());
    let mut wire1 = Wire::from(second).inverse();
    wire1.push_back(axis_edge.inverse());
    for wire in [wire0, wire1] {
        shell.push(builder::try_attach_plane(&[wire]).map_err(|_| fail())?);
    }
    Ok(())
}

/// The largest distance from the first point to any other: the scale tolerances are set by.
fn extent(pts: &[DVec3]) -> f64 {
    pts.iter()
        .map(|&p| (p - pts[0]).length())
        .fold(0.0, f64::max)
}

/// Signed area of a closed 2D polygon: positive when it winds counter-clockwise.
fn signed_area_2d(pts: &[DVec2]) -> f64 {
    0.5 * (0..pts.len()).map(|i| pts[i].perp_dot(pts[(i + 1) % pts.len()])).sum::<f64>()
}

/// Even-odd test: is `p` inside the closed polygon `poly`? (Points on the edge may go either way;
/// callers rule those out with `loops_touch`.)
fn point_in_polygon_2d(p: DVec2, poly: &[DVec2]) -> bool {
    let mut inside = false;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            inside = !inside;
        }
    }
    inside
}

fn point_segment_distance_2d(p: DVec2, a: DVec2, b: DVec2) -> f64 {
    let ab = b - a;
    let t = if ab.length_squared() > 0.0 { ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
    (p - (a + ab * t)).length()
}

/// Do segments `ab` and `cd` cross, or come within `tol` of each other?
fn segments_touch_2d(a: DVec2, b: DVec2, c: DVec2, d: DVec2, tol: f64) -> bool {
    let side = |p: DVec2, q: DVec2, r: DVec2| (q - p).perp_dot(r - p);
    let (d1, d2, d3, d4) = (side(c, d, a), side(c, d, b), side(a, b, c), side(a, b, d));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    point_segment_distance_2d(a, c, d) <= tol
        || point_segment_distance_2d(b, c, d) <= tol
        || point_segment_distance_2d(c, a, b) <= tol
        || point_segment_distance_2d(d, a, b) <= tol
}

fn bbox_2d(pts: &[DVec2]) -> (DVec2, DVec2) {
    pts.iter().fold((DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)), |(lo, hi), &p| (lo.min(p), hi.max(p)))
}

fn boxes_overlap_2d((alo, ahi): (DVec2, DVec2), (blo, bhi): (DVec2, DVec2), tol: f64) -> bool {
    alo.x <= bhi.x + tol && blo.x <= ahi.x + tol && alo.y <= bhi.y + tol && blo.y <= ahi.y + tol
}

/// Does any edge of closed loop `a` cross or come within `tol` of an edge of closed loop `b`?
fn loops_touch(a: &[DVec2], b: &[DVec2], tol: f64) -> bool {
    if !boxes_overlap_2d(bbox_2d(a), bbox_2d(b), tol) {
        return false;
    }
    let edges = |l: &[DVec2]| -> Vec<(DVec2, DVec2)> { (0..l.len()).map(|i| (l[i], l[(i + 1) % l.len()])).collect() };
    let eb = edges(b);
    edges(a).iter().any(|&(p, q)| {
        let bp = bbox_2d(&[p, q]);
        eb.iter().any(|&(r, s)| boxes_overlap_2d(bp, bbox_2d(&[r, s]), tol) && segments_touch_2d(p, q, r, s, tol))
    })
}

/// Do two edges of the closed loop that do not share a corner cross or come within `tol`?
fn loop_crosses_itself(l: &[DVec2], tol: f64) -> bool {
    let n = l.len();
    (0..n).any(|i| {
        ((i + 2)..n)
            .filter(|&j| !(i == 0 && j == n - 1))
            .any(|j| segments_touch_2d(l[i], l[(i + 1) % n], l[j], l[(j + 1) % n], tol))
    })
}

/// The wire of straight edges through `curve`'s points. A point that repeats the one before it,
/// such as a closed curve's first point drawn again at the end, is skipped: its zero-length edge
/// would sweep into a zero-area face.
fn polyline_to_wire(curve: &Polyline) -> Result<Wire> {
    let need = if curve.is_closed() { 3 } else { 2 };
    let curve = without_repeated_corners(curve, 1e-9 * (1.0 + extent(curve.points()))).ok_or_else(|| {
        CoreError::InvalidParameter(format!("curve needs at least {need} distinct points"))
    })?;
    let pts = curve.points();
    let verts: Vec<_> = pts.iter().map(|&p| builder::vertex(to_pt3(p))).collect();
    let mut edges = Vec::with_capacity(pts.len());
    for i in 0..(verts.len() - 1) {
        edges.push(builder::line(&verts[i], &verts[i + 1]));
    }
    if curve.is_closed() {
        edges.push(builder::line(&verts[verts.len() - 1], &verts[0]));
    }
    Ok(Wire::from(edges))
}

/// Replace every intersection curve (left on edges by the booleans) with its own leader curve.
///
/// truck-stepio 0.3.0 writes an `INTERSECTION_CURVE`'s second surface at the entity ids of its
/// first surface, so the file gets duplicate ids and a reference to an id it never defines.
/// Readers then drop or misplace those edges (OpenCascade reports "Unresolved Reference").
/// truck fixed this upstream (ricosjp/truck e704a992ae) but has not released it.
///
/// A STEP reader takes an intersection curve's geometry from its 3D curve, which is the leader,
/// so writing the leader itself gives the same edge. A straight leader (the seam of two planes)
/// is written as a `LINE`; any other polyline as the degree-1 B-spline through its points.
fn intersection_leaders_as_curves(solid: &Solid) -> Solid {
    solid.mapped(
        |p| *p,
        |c| match c {
            Curve::IntersectionCurve(ic) => match ic.leader() {
                Leader::BSpline(bsp) => Curve::BSplineCurve(bsp.clone()),
                Leader::Polyline(poly) => match straight_ends(poly) {
                    Some((a, b)) => Curve::Line(Line(a, b)),
                    None => Curve::BSplineCurve(polyline_as_bspline(poly)),
                },
            },
            other => other.clone(),
        },
        |s| s.clone(),
    )
}

/// The two ends of `poly` if all of its points run in order along the straight segment between them.
fn straight_ends(poly: &PolylineCurve<Point3>) -> Option<(Point3, Point3)> {
    let (a, b) = (*poly.first()?, *poly.last()?);
    let chord = b - a;
    let len = chord.magnitude();
    let tol = 1e-8 * (1.0 + len);
    if len <= tol {
        return None;
    }
    let dir = chord / len;
    let mut along = 0.0;
    for p in poly.iter() {
        let d = *p - a;
        let t = d.dot(dir);
        if t < along - tol || (d - dir * t).magnitude() > tol {
            return None;
        }
        along = t;
    }
    Some((a, b))
}

/// The degree-1 B-spline that traces `poly` on the same parameters (`0..n-1`).
fn polyline_as_bspline(poly: &PolylineCurve<Point3>) -> BSplineCurve<Point3> {
    let pts: Vec<Point3> = poly.iter().copied().collect();
    let mut knots = vec![0.0];
    knots.extend((0..pts.len()).map(|i| i as f64));
    knots.push(pts.len() as f64 - 1.0);
    BSplineCurve::new(KnotVec::from(knots), pts)
}

type StepShell = CompressedShell<Point3, Curve, Surface>;

/// The same surface, point for point and parameter for parameter, with no reflection in its
/// transform. A mirrored surface of revolution is the revolution of a mirrored profile, turned the
/// other way; STEP's entity has no place for a reflection, so left in the transform it would come
/// out facing the wrong way.
fn unreflected(surface: &Surface) -> Surface {
    let Surface::RevolutedCurve(turned) = surface else {
        return surface.clone();
    };
    if turned.transform().determinant() >= 0.0 {
        return surface.clone();
    }
    // Reflecting twice across the plane through the revolution's origin square to its axis: once
    // in the transform, once in the profile, which leaves origin and axis as they are.
    let rev = turned.entity();
    let (o, a) = (rev.origin().to_vec(), rev.axis());
    let flip = Matrix4::from_translation(o)
        * Matrix4::from_cols(
            (Vector3::unit_x() - a * (2.0 * a.x)).extend(0.0),
            (Vector3::unit_y() - a * (2.0 * a.y)).extend(0.0),
            (Vector3::unit_z() - a * (2.0 * a.z)).extend(0.0),
            Vector3::new(0.0, 0.0, 0.0).extend(1.0),
        )
        * Matrix4::from_translation(-o);
    let profile = rev.entity_curve().transformed(flip);
    let mut out = Processor::new(RevolutedCurve::by_revolution(profile, rev.origin(), a)).transformed(*turned.transform() * flip);
    if !turned.orientation() {
        out.invert();
    }
    Surface::RevolutedCurve(out)
}

/// The same shell with every face on a surface of revolution written the way it faces.
///
/// A STEP `SURFACE_OF_REVOLUTION` turns the other way round from truck's revolved surface, so its
/// normal points the other way: truck-stepio gets this right for the surface type itself but
/// writes truck's general `Surface` as if every kind faced like its STEP entity. Every face on a
/// revolved surface that truck has not inverted was written facing inward while its neighbours
/// faced outward, and OpenCascade turned the inconsistent shell whichever way it guessed: a 270°
/// revolution, for one, came out inside out. Turning such a face over and walking its loops the
/// other way gives the same face, with the `same_sense` it is written with now matching the side
/// it faces; the loops still run the same way round it.
fn revolutions_in_step_sense(mut shell: StepShell) -> StepShell {
    for face in &mut shell.faces {
        if matches!(&face.surface, Surface::RevolutedCurve(surface) if surface.orientation()) {
            turn_over(face);
        }
    }
    shell
}

/// Orders points by x, then y, then z.
fn cmp_points(a: &Point3, b: &Point3) -> Ordering {
    a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z))
}

/// The point a third of the way along a curve: tells apart edges that share both ends.
fn curve_probe(curve: &Curve) -> Point3 {
    let (t0, t1) = curve.range_tuple();
    curve.subs(t0 + (t1 - t0) / 3.0)
}

/// The same shell in an order that depends on its geometry alone.
///
/// truck's booleans keep vertices and edges in hash maps keyed by pointer, so one result
/// compresses in a different order from run to run, and STEP entity ids follow that order.
/// Here vertices are sorted by position; each edge runs from its lower vertex (a closed edge in
/// the direction whose probe point is lower) and edges are sorted by their ends; each loop starts
/// at its lowest edge, a face's holes are sorted by their edges after its outer loop, which stays
/// first, and faces are sorted by their loops.
fn canonical_shell(shell: StepShell) -> StepShell {
    let CompressedShell { vertices, edges, faces } = shell;

    let mut by_position: Vec<usize> = (0..vertices.len()).collect();
    by_position.sort_by(|&a, &b| cmp_points(&vertices[a], &vertices[b]));
    let mut new_vertex = vec![0; vertices.len()];
    for (new, &old) in by_position.iter().enumerate() {
        new_vertex[old] = new;
    }
    let vertices: Vec<Point3> = by_position.iter().map(|&i| vertices[i]).collect();

    let mut flipped = vec![false; edges.len()];
    let edges: Vec<CompressedEdge<Curve>> = edges
        .into_iter()
        .enumerate()
        .map(|(i, e)| {
            let (a, b) = (new_vertex[e.vertices.0], new_vertex[e.vertices.1]);
            flipped[i] = match a.cmp(&b) {
                Ordering::Greater => true,
                Ordering::Less => false,
                Ordering::Equal => cmp_points(&curve_probe(&e.curve.inverse()), &curve_probe(&e.curve)) == Ordering::Less,
            };
            if flipped[i] {
                CompressedEdge { vertices: (b, a), curve: e.curve.inverse() }
            } else {
                CompressedEdge { vertices: (a, b), curve: e.curve }
            }
        })
        .collect();

    let mut by_ends: Vec<usize> = (0..edges.len()).collect();
    by_ends.sort_by(|&a, &b| {
        let (ea, eb) = (&edges[a], &edges[b]);
        ea.vertices.cmp(&eb.vertices).then_with(|| cmp_points(&curve_probe(&ea.curve), &curve_probe(&eb.curve)))
    });
    let mut new_edge = vec![0; edges.len()];
    for (new, &old) in by_ends.iter().enumerate() {
        new_edge[old] = new;
    }
    let mut slots: Vec<Option<CompressedEdge<Curve>>> = edges.into_iter().map(Some).collect();
    let edges: Vec<CompressedEdge<Curve>> = by_ends.iter().map(|&i| slots[i].take().expect("each edge is moved once")).collect();

    let loop_key = |lp: &[CompressedEdgeIndex]| -> Vec<(usize, bool)> { lp.iter().map(|e| (e.index, e.orientation)).collect() };
    let mut faces: Vec<CompressedFace<Surface>> = faces
        .into_iter()
        .map(|f| {
            let mut boundaries: Vec<Vec<CompressedEdgeIndex>> = f
                .boundaries
                .into_iter()
                .map(|lp| {
                    let mut lp: Vec<CompressedEdgeIndex> = lp
                        .into_iter()
                        .map(|e| CompressedEdgeIndex { index: new_edge[e.index], orientation: e.orientation != flipped[e.index] })
                        .collect();
                    if let Some(start) = (0..lp.len()).min_by_key(|&k| (lp[k].index, lp[k].orientation)) {
                        lp.rotate_left(start);
                    }
                    lp
                })
                .collect();
            // truck puts a face's outer loop first, and truck-stepio writes every loop as a plain
            // FACE_BOUND in order, so readers may take the first loop as the outer one.
            if let Some((_outer, holes)) = boundaries.split_first_mut() {
                holes.sort_by_cached_key(|lp| loop_key(lp));
            }
            CompressedFace { boundaries, orientation: f.orientation, surface: f.surface }
        })
        .collect();
    faces.sort_by_cached_key(|f| {
        let loops: Vec<Vec<(usize, bool)>> = f.boundaries.iter().map(|lp| loop_key(lp)).collect();
        (loops, f.orientation)
    });
    CompressedShell { vertices, edges, faces }
}

/// Orders point lists point by point, then by length.
fn cmp_point_lists(a: &[Point3], b: &[Point3]) -> Ordering {
    a.iter().zip(b).map(|(p, q)| cmp_points(p, q)).find(|o| o.is_ne()).unwrap_or_else(|| a.len().cmp(&b.len()))
}

/// The solid of a local frame at `origin`, moved out to world coordinates and compressed in an
/// order that depends on its geometry alone (see [`canonical_shell`]).
///
/// truck-stepio writes the first shell as the outer one and the rest as voids, but truck's
/// booleans list the shells of a result in hash order. So the shells that enclose a positive
/// volume come first and the voids, whose faces point into the cavity, after them; within each
/// group shells are sorted by their vertices.
fn canonical_solid(solid: &Solid, origin: DVec3) -> Result<CompressedSolid<Point3, Curve, Surface>> {
    let shells = solid.boundaries();
    // Measured in the local frame: far from the origin the signed volume of a small shell is lost
    // in the rounding of its huge coordinates.
    let is_void: Vec<bool> = match shells.len() {
        1 => vec![false],
        _ => {
            let tolerance = coarse_tolerance(solid);
            shells.iter().map(|shell| shell_volume6(shell, tolerance) < 0.0).collect()
        }
    };
    let compressed = if origin == DVec3::ZERO {
        solid.compress()
    } else {
        builder::transformed(solid, Matrix4::from_translation(to_vec3(origin))).compress()
    };
    let mut boundaries: Vec<(bool, StepShell)> = is_void
        .into_iter()
        .zip(compressed.boundaries)
        .map(|(void, shell)| Ok((void, canonical_shell(revolutions_in_step_sense(unstretched(shell)?)))))
        .collect::<Result<_>>()?;
    boundaries.sort_by(|(void_a, a), (void_b, b)| {
        void_a.cmp(void_b).then_with(|| cmp_point_lists(&a.vertices, &b.vertices))
    });
    Ok(CompressedSolid { boundaries: boundaries.into_iter().map(|(_, shell)| shell).collect() })
}

/// Export one or more exact NURBS `Brep` solids to an ISO 10303-21 STEP file (`.step` / `.stp`).
pub fn write_step<W: Write>(breps: &[&Brep], writer: &mut W) -> Result<()> {
    if breps.is_empty() {
        return Err(CoreError::InvalidParameter(
            "cannot export STEP: no B-Rep solids provided".into(),
        ));
    }

    let compressed: Vec<_> = breps
        .iter()
        .map(|b| {
            let solid = canonical_solid(&intersection_leaders_as_curves(&b.solid), b.origin)?;
            Ok(CompressedSolid { boundaries: solid.boundaries.into_iter().map(balls_as_spheres).collect() })
        })
        .collect::<Result<_>>()?;
    let models: StepModels<_, _, _> = compressed.iter().collect();
    // Not `to_string`, which panics on geometry that truck-stepio refuses to write.
    let mut data = String::new();
    write!(data, "{models}").map_err(|_| {
        CoreError::InvalidParameter("cannot export STEP: a solid has a surface or curve with no exact STEP form".into())
    })?;
    // A measure in a SELECT must name its type; truck-stepio writes the bare number.
    let data = data.replacen("_WITH_UNIT(1.0E-6,", "_WITH_UNIT(LENGTH_MEASURE(1.0E-6),", 1);
    let text = format!("{}DATA;\n{data}ENDSEC;\nEND-ISO-10303-21;\n", step_header());
    writer.write_all(share_repeated_points(&text).as_bytes())?;
    Ok(())
}

/// The opening lines and header section of a STEP file written now.
///
/// truck-stepio's own header is not valid ISO 10303-21: it writes the authors and organizations as
/// a list in a list, `((''))`, the time without the `T` of ISO 8601, and as the schema the
/// geometry resource part 42, which is not an application protocol. OpenCascade reports the first
/// as an error on every file, and other readers warn about the last.
fn step_header() -> String {
    // "2026-12-20 00:21:07.432039", from truck's clock.
    let now = StepHeaderDescriptor::default().time_stamp;
    let time = now.split('.').next().unwrap_or(&now).replace(' ', "T");
    format!(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('Shape Data from Truck'), '2;1');\n\
         FILE_NAME('locust_model.step', '{time}', (''), (''), 'truck', 'locust', '');\n\
         FILE_SCHEMA(('{STEP_SCHEMA}'));\nENDSEC;\n"
    )
}

/// The STEP text with each repeated `CARTESIAN_POINT` or `DIRECTION` written once.
///
/// truck-stepio writes every curve's and surface's control points, and every vertex, as points of
/// their own, so a corner shared by a vertex, its edges and the surfaces around it is written
/// again and again: about two in five of the points of a pipe lattice. Records whose text
/// matches, coordinates written digit for digit the same, are the same value: the first one is
/// kept, the later ones dropped, and every reference to them points to the first. Only these
/// two pure geometric values are shared, never topology, and entity ids may skip numbers, which
/// ISO 10303-21 allows.
fn share_repeated_points(text: &str) -> String {
    let Some(data_start) = text.find("\nDATA;\n").map(|i| i + "\nDATA;\n".len()) else {
        return text.to_string();
    };
    let (head, data) = text.split_at(data_start);

    let mut first_with_value: HashMap<&str, &str> = HashMap::new();
    let mut replacement: HashMap<&str, &str> = HashMap::new();
    for line in data.lines() {
        let Some((id, value)) = shareable_value(line) else {
            continue;
        };
        let first = *first_with_value.entry(value).or_insert(id);
        if first != id {
            replacement.insert(id, first);
        }
    }
    if replacement.is_empty() {
        return text.to_string();
    }

    let mut out = String::with_capacity(text.len());
    out.push_str(head);
    for line in data.split_inclusive('\n') {
        if let Some((id, _)) = shareable_value(line.trim_end())
            && replacement.contains_key(id)
        {
            continue;
        }
        push_with_ids_replaced(&mut out, line, &replacement);
    }
    out
}

/// The id (with its `#`) and the value text of a one-line `CARTESIAN_POINT` or `DIRECTION` record.
fn shareable_value(line: &str) -> Option<(&str, &str)> {
    let (id, rest) = line.split_once(" = ")?;
    let digits = id.strip_prefix('#')?;
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let value = ["CARTESIAN_POINT('', (", "DIRECTION('', ("]
        .iter()
        .any(|kind| rest.starts_with(kind))
        .then_some(rest)?;
    (value.ends_with("));") && !value[..value.len() - 1].contains(';')).then_some((id, value))
}

/// Appends `line` with every `#id` outside quoted strings that `replacement` names swapped for its
/// replacement.
fn push_with_ids_replaced(out: &mut String, line: &str, replacement: &HashMap<&str, &str>) {
    let bytes = line.as_bytes();
    let mut in_string = false;
    let mut copied = 0;
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'\'' => in_string = !in_string,
            b'#' if !in_string => {
                let end = i
                    + 1
                    + bytes[i + 1..]
                        .iter()
                        .take_while(|b| b.is_ascii_digit())
                        .count();
                if let Some(first) = replacement.get(&line[i..end]) {
                    out.push_str(&line[copied..i]);
                    out.push_str(first);
                    copied = end;
                }
                i = end;
                continue;
            }
            _ => {}
        }
        i += 1;
    }
    out.push_str(&line[copied..]);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn brep_primitives_tessellate_and_export_step() {
        let box_b = Brep::box_centered(DVec3::ZERO, DVec3::new(4.0, 3.0, 2.0)).unwrap();
        assert_eq!(box_b.stats().face_count, 6);

        let cyl_b = Brep::cylinder(DVec3::ZERO, 1.5, 4.0).unwrap();
        let cyl_mesh = cyl_b.to_mesh(0.05).unwrap();
        assert!(cyl_mesh.faces().len() > 20);

        let mut step = Vec::new();
        write_step(&[&box_b, &cyl_b], &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        assert!(text.starts_with("ISO-10303-21;"));
        assert!(text.contains("ADVANCED_BREP_SHAPE_REPRESENTATION"));
        assert!(text.contains("END-ISO-10303-21;"));
    }

    #[test]
    fn to_mesh_rejects_tolerances_below_the_tessellator_floor_instead_of_panicking() {
        let ball = Brep::sphere(DVec3::ZERO, 1.0).unwrap();
        let err = ball.to_mesh(9e-7).unwrap_err().to_string();
        assert!(err.contains("at least 0.000001"), "{err}");
        assert!(ball.to_mesh(0.0).is_err());

        // A solid smaller than 0.0005 across asks for less than the floor; it meshes at the floor.
        let tiny = Brep::box_centered(DVec3::ZERO, DVec3::splat(2e-4)).unwrap();
        assert!(!tiny.to_mesh_auto().unwrap().faces().is_empty());
    }

    #[test]
    fn brep_pipe_network_builds_cylinders_and_deduplicated_node_spheres() {
        let c1 = Polyline::new(vec![DVec3::ZERO, DVec3::new(2.0, 0.0, 0.0)], false).unwrap();
        let c2 = Polyline::new(vec![DVec3::ZERO, DVec3::new(0.0, 2.0, 1.0)], false).unwrap();
        let c3 = Polyline::new(vec![DVec3::ZERO, DVec3::new(0.0, 0.0, -2.0)], false).unwrap();

        let breps = Brep::pipe_network(&[c1, c2, c3], 0.12, 0.16).unwrap();
        // 3 cylindrical struts + 4 unique vertices (origin shared by all 3).
        assert_eq!(breps.len(), 7);

        // Verify sphere nodes have outward-facing normals (positive signed volume).
        let sphere_mesh = breps[3].to_mesh(0.02).unwrap();
        let signed_vol: f64 = sphere_mesh
            .faces()
            .iter()
            .map(|&[a, b, c]| {
                let v = sphere_mesh.vertices();
                v[a as usize].dot(v[b as usize].cross(v[c as usize])) / 6.0
            })
            .sum();
        assert!(signed_vol > 0.0, "sphere normals are inverted: signed_vol={signed_vol}");

        let refs: Vec<&Brep> = breps.iter().collect();
        let mut step = Vec::new();
        write_step(&refs, &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        assert!(text.contains("ADVANCED_BREP_SHAPE_REPRESENTATION"));
    }

    fn signed_volume(mesh: &Mesh) -> f64 {
        let v = mesh.vertices();
        mesh.faces()
            .iter()
            .map(|&[a, b, c]| v[a as usize].dot(v[b as usize].cross(v[c as usize])) / 6.0)
            .sum()
    }

    #[test]
    fn brep_extrude_revolve_loft_and_equality_hold_outward_normals() {
        // Distinct boxes must not compare equal.
        let b1 = Brep::box_centered(DVec3::ZERO, DVec3::splat(2.0)).unwrap();
        let b2 = Brep::box_centered(DVec3::new(5.0, 0.0, 0.0), DVec3::splat(2.0)).unwrap();
        assert_ne!(b1, b2);
        assert_eq!(b1, b1.clone());

        // Negative-Z extrusion must remain outward-oriented.
        let hex = Polyline::polygon(DVec3::ZERO, 2.0, 6).unwrap();
        let ext_neg = Brep::extrude_curve(&hex, DVec3::new(0.0, 0.0, -3.0)).unwrap();
        assert!(signed_volume(&ext_neg.to_mesh(0.05).unwrap()) > 0.0);

        // 360° closed-profile revolution (annular ring) + 180° partial revolution.
        let ring_section = Polyline::new(
            vec![
                DVec3::new(2.0, 0.0, 0.0),
                DVec3::new(3.0, 0.0, 0.0),
                DVec3::new(3.0, 0.0, 1.0),
                DVec3::new(2.0, 0.0, 1.0),
            ],
            true,
        )
        .unwrap();
        let ring = Brep::revolve_curve(&ring_section, DVec3::ZERO, DVec3::Z, 360.0).unwrap();
        assert!(signed_volume(&ring.to_mesh(0.05).unwrap()) > 0.0);
        let half = Brep::revolve_curve(&ring_section, DVec3::ZERO, DVec3::Z, 180.0).unwrap();
        assert!(signed_volume(&half.to_mesh(0.05).unwrap()) > 0.0);

        // Loft downward (-Z) must stay outward-oriented.
        let top = Polyline::polygon(DVec3::new(0.0, 0.0, 4.0), 2.0, 6).unwrap();
        let bot = Polyline::polygon(DVec3::ZERO, 1.0, 6).unwrap();
        let loft_down = Brep::loft_curves(&[top, bot]).unwrap();
        assert!(signed_volume(&loft_down.to_mesh(0.05).unwrap()) > 0.0);
    }

    fn square(cx: f64, cy: f64, half: f64, z: f64) -> Polyline {
        let p = |x: f64, y: f64| DVec3::new(cx + x * half, cy + y * half, z);
        Polyline::new(vec![p(-1.0, -1.0), p(1.0, -1.0), p(1.0, 1.0), p(-1.0, 1.0)], true).unwrap()
    }

    fn reversed(c: &Polyline) -> Polyline {
        Polyline::new(c.points().iter().rev().copied().collect(), true).unwrap()
    }

    #[test]
    fn extrude_with_holes_makes_one_solid_with_through_holes() {
        // 10 x 10 plate with two 2 x 2 windows: (100 - 8) x 3 = 276.
        let outline = square(0.0, 0.0, 5.0, 0.0);
        let holes = [square(-2.5, 0.0, 1.0, 0.0), square(2.5, 0.0, 1.0, 0.0)];
        let flipped = [reversed(&holes[0]), holes[1].clone()];
        // A first point drawn again at the end, or a doubled point, adds no edge.
        let repeating = |c: &Polyline, at: usize| {
            let mut pts = c.points().to_vec();
            pts.insert(at, pts[at % pts.len()]);
            Polyline::new(pts, true).unwrap()
        };
        let doubled = [repeating(&holes[0], 4), repeating(&holes[1], 2)];
        // Any winding of the outline and the holes, and either direction, gives the same plate.
        for (outline, holes, dz) in [
            (outline.clone(), &holes, 3.0),
            (reversed(&outline), &flipped, 3.0),
            (outline.clone(), &holes, -3.0),
            (repeating(&outline, 4), &doubled, 3.0),
        ] {
            let plate = Brep::extrude_curve_with_holes(&outline, holes, DVec3::new(0.0, 0.0, dz)).unwrap();
            let stats = plate.stats();
            assert_eq!((stats.shell_count, stats.face_count), (1, 2 + 4 + 4 + 4));
            let mesh = plate.to_mesh(0.05).unwrap();
            assert!(mesh.stats().is_watertight);
            assert!((signed_volume(&mesh) - 276.0).abs() < 1e-9, "volume {}", signed_volume(&mesh));

            let mut step = Vec::new();
            write_step(&[&plate], &mut step).unwrap();
            let text = String::from_utf8(step).unwrap();
            assert_eq!(text.matches("MANIFOLD_SOLID_BREP").count(), 1);
            assert!(!text.contains("B_SPLINE_CURVE"));
        }
    }

    #[test]
    fn extrude_with_holes_works_in_a_tilted_plane() {
        // The same 10 x 10 plate with one 2 x 2 window, drawn in the y = 0 plane and extruded along +y.
        let xz = |c: Polyline| Polyline::new(c.points().iter().map(|p| DVec3::new(p.x, 0.0, p.y)).collect(), true).unwrap();
        let plate = Brep::extrude_curve_with_holes(
            &xz(square(0.0, 0.0, 5.0, 0.0)),
            &[xz(square(1.0, 2.0, 1.0, 0.0))],
            DVec3::new(0.0, 4.0, 0.0),
        )
        .unwrap();
        let mesh = plate.to_mesh(0.05).unwrap();
        assert!(mesh.stats().is_watertight);
        assert!((signed_volume(&mesh) - 96.0 * 4.0).abs() < 1e-9);
    }

    /// The curve through `pts`, given as `[x, z]`, in the y = 0 plane.
    fn in_xz(pts: &[[f64; 2]], closed: bool) -> Polyline {
        Polyline::new(pts.iter().map(|&[x, z]| DVec3::new(x, 0.0, z)).collect(), closed).unwrap()
    }

    #[test]
    fn open_profile_with_ends_on_the_axis_revolves_into_a_closed_solid() {
        // Three sides of a 2 x 2 square, both ends on the z axis: a cylinder of radius 2, height 2.
        let turn = |pts: &[[f64; 2]]| Brep::revolve_curve(&in_xz(pts, false), DVec3::ZERO, DVec3::Z, 360.0);
        let can = turn(&[[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]).unwrap();
        assert_eq!(can.stats().shell_count, 1);
        let mesh = can.to_mesh(0.01).unwrap();
        assert!(mesh.stats().is_watertight);
        let exact = std::f64::consts::PI * 4.0 * 2.0;
        assert!((signed_volume(&mesh) - exact).abs() < 0.01 * exact, "volume {}", signed_volume(&mesh));

        // A cone with its tip on the axis, and ends a hair off the axis, close the same way.
        assert!(turn(&[[0.0, 0.0], [3.0, 0.0], [0.0, 4.0]]).is_ok());
        assert!(turn(&[[1e-9, 0.0], [2.0, 0.0], [2.0, 2.0], [-1e-9, 2.0]]).is_ok());

        let err = turn(&[[0.5, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]).unwrap_err().to_string();
        assert!(err.contains("its start point is 0.5 away"), "{err}");
        let err = turn(&[[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [1.0, 2.0]]).unwrap_err().to_string();
        assert!(err.contains("its end point is 1 away"), "{err}");
    }

    #[test]
    fn solids_turned_about_a_leaning_axis_mesh_closed_and_face_outward() {
        // Rounding puts the profile's ends a hair to either side of the axis.
        let profiles: [&[[f64; 2]]; 2] = [
            &[[0.0, 0.0], [4.9, 0.0], [2.9, 3.6], [2.7, 7.2], [0.0, 7.2]],
            &[[0.0, 0.0], [5.0, 0.0], [0.0, 6.0]],
        ];
        for profile in profiles {
            let frustum = |[r, a]: [f64; 2], [s, b]: [f64; 2]| {
                std::f64::consts::PI / 3.0 * (b - a) * (r * r + r * s + s * s)
            };
            let whole: f64 = profile.windows(2).map(|w| frustum(w[0], w[1])).sum();
            for k in 0..12 {
                let k = k as f64;
                let axis = DVec3::new((1.7 * k).cos(), (2.3 * k).sin(), 0.3 + 0.1 * k).normalize();
                let across = axis.any_orthonormal_vector();
                let at = DVec3::new(40.0, -40.0, 20.0) * k;
                let points = profile.iter().map(|&[r, z]| at + across * r + axis * z);
                let outline = Polyline::new(points.collect(), true).unwrap();
                for degrees in [360.0, 180.0, -75.0] {
                    let solid = Brep::revolve_curve(&outline, at, axis, degrees).unwrap();
                    let exact = whole * f64::abs(degrees) / 360.0;
                    for tolerance in [0.05, 0.01, 0.002] {
                        let mesh = solid.to_mesh(tolerance).unwrap();
                        let case = format!("axis {k} by {degrees} at {tolerance}");
                        assert!(mesh.stats().is_watertight, "{case}");
                        let volume = signed_volume(&mesh);
                        assert!((volume / exact - 1.0).abs() < tolerance, "{case}: {volume}");
                    }
                }
            }
        }
    }

    #[test]
    fn closed_profile_with_a_side_on_the_axis_revolves_like_the_open_one() {
        // A frustum drawn as a closed outline, with its side along the z axis, in any starting
        // corner: the side on the axis adds no faces, edges or zero-length seams.
        let frustum = [[0.0, 0.0], [1.0, 0.0], [0.4, 2.0], [0.0, 2.0]];
        let turn = |pts: &[[f64; 2]], deg: f64| {
            Brep::revolve_curve(&in_xz(pts, true), DVec3::ZERO, DVec3::Z, deg).unwrap()
        };
        let open =
            Brep::revolve_curve(&in_xz(&frustum, false), DVec3::ZERO, DVec3::Z, 360.0).unwrap();
        let exact = std::f64::consts::PI * 2.0 / 3.0 * (1.0 + 0.4 + 0.16);
        for start in 0..4 {
            let mut pts = frustum.to_vec();
            pts.rotate_left(start);
            let solid = turn(&pts, 360.0);
            assert_eq!(solid.stats(), open.stats(), "start corner {start}");
            let mut seen = std::collections::HashSet::new();
            for edge in solid.solid.edge_iter().filter(|e| seen.insert(e.id())) {
                let (p, q) = (edge.front().point(), edge.back().point());
                let mid = edge
                    .curve()
                    .subs(0.5 * (edge.curve().range_tuple().0 + edge.curve().range_tuple().1));
                assert!(
                    (p - q).magnitude() > 1e-6 || (p - mid).magnitude() > 1e-6,
                    "zero-length edge, start corner {start}"
                );
            }
            let vol = signed_volume(&solid.to_mesh(0.01).unwrap());
            assert!((vol - exact).abs() < 0.01 * exact, "volume {vol}");
        }

        // It cuts and joins like any other solid now.
        let lid = Brep::box_centered(DVec3::new(0.0, 0.0, 2.2), DVec3::new(4.0, 4.0, 2.0)).unwrap();
        let cut = turn(&frustum, 360.0).difference(&lid, 0.01).unwrap();
        let below = std::f64::consts::PI * 1.2 / 3.0 * (1.0 + 0.64 * 0.64 + 0.64);
        let vol = signed_volume(&cut.to_mesh(0.01).unwrap());
        assert!((vol - below).abs() < 0.01 * below, "cut volume {vol}");
        let post = Brep::cylinder(DVec3::new(0.0, 0.0, -1.0), 0.3, 4.0).unwrap();
        assert!(turn(&frustum, 360.0).union(&post, 0.01).is_ok());

        // A partial turn gets flat ends that meet along the axis, and an outward volume.
        for deg in [90.0, 180.0, -120.0, 270.0] {
            let part = turn(&frustum, deg);
            assert_eq!(part.stats().shell_count, 1);
            let mesh = part.to_mesh(0.01).unwrap();
            assert!(mesh.stats().is_watertight, "{deg} degrees");
            let want = exact * f64::abs(deg) / 360.0;
            let vol = signed_volume(&mesh);
            assert!(
                (vol - want).abs() < 0.02 * want,
                "{deg} degrees: volume {vol}, want {want}"
            );
        }
        assert!(turn(&frustum, 180.0).difference(&lid, 0.01).is_ok());

        // Sides along the axis in two places would pinch the solid to a line.
        let err = Brep::revolve_curve(
            &in_xz(
                &[
                    [0.0, 0.0],
                    [1.0, 0.0],
                    [1.0, 1.0],
                    [0.0, 1.0],
                    [0.0, 1.2],
                    [1.0, 1.2],
                    [1.0, 2.0],
                    [0.0, 2.0],
                ],
                true,
            ),
            DVec3::ZERO,
            DVec3::Z,
            360.0,
        )
        .unwrap_err()
        .to_string();
        assert!(err.contains("more than one place"), "{err}");
    }

    #[test]
    fn cuts_along_a_cylinder_or_sphere_seam_close() {
        // A cylinder and a sphere are made of three faces that meet along seams at 0, 120 and 240
        // degrees. A box face through the axis at 30, 90 or 270 degrees lies on one of them.
        let pi = std::f64::consts::PI;
        let volume = |b: &Brep| {
            let mesh = b.to_mesh(0.002).unwrap();
            assert!(mesh.stats().is_watertight);
            signed_volume(&mesh)
        };
        let near = |got: f64, want: f64| (got - want).abs() < 0.01 * want;
        let cylinder = Brep::cylinder(DVec3::ZERO, 1.0, 2.0).unwrap();
        let sphere = Brep::sphere(DVec3::ZERO, 1.0).unwrap();
        for deg in [30.0, 90.0, 270.0] {
            // The 3 x 3 x 3 box covers the half of each solid on one side of the box face.
            let half_space = Brep::box_centered(DVec3::new(1.5, 0.0, 1.0), DVec3::splat(3.0))
                .unwrap()
                .rotate_axis(DVec3::ZERO, DVec3::Z, deg)
                .unwrap();
            let cyl = |r: Result<Brep>| volume(&r.unwrap_or_else(|e| panic!("{deg}: {e}")));
            assert!(
                near(cyl(cylinder.difference(&half_space, 0.01)), pi),
                "{deg}"
            );
            assert!(
                near(cyl(cylinder.intersection(&half_space, 0.01)), pi),
                "{deg}"
            );
            assert!(
                near(cyl(cylinder.union(&half_space, 0.01)), 27.0 + pi),
                "{deg}"
            );
            assert!(
                near(cyl(half_space.difference(&cylinder, 0.01)), 27.0 - pi),
                "{deg}"
            );
            // The box's bottom face at z = -0.5 also cuts the sphere's seam partway down.
            // Half of the 0.5 high cap under z = -0.5 stays with the half sphere.
            let lower_half = 2.0 * pi / 3.0 + 0.5 * pi * 0.25 * (3.0 - 0.5) / 3.0;
            let s = cyl(sphere.difference(&half_space, 0.01));
            assert!(
                near(s, lower_half),
                "{deg}: sphere difference {s}, want {lower_half}"
            );
            let s = cyl(sphere.union(&half_space, 0.01));
            assert!(near(s, 27.0 + lower_half), "{deg}: sphere union {s}");
        }

        // A box that only touches the cylinder along its seam leaves it whole, or joins it there.
        let touching =
            Brep::box_centered(DVec3::new(2.0, 1.0, 1.0), DVec3::new(2.0, 2.0, 3.0)).unwrap();
        assert!(near(
            volume(&cylinder.difference(&touching, 0.01).unwrap()),
            2.0 * pi
        ));
        let lid = Brep::box_centered(DVec3::new(2.0, 0.0, 1.0), DVec3::new(2.0, 3.0, 1.0)).unwrap();
        assert!(near(
            volume(&cylinder.union(&lid, 0.01).unwrap()),
            2.0 * pi + 6.0
        ));
    }

    #[test]
    fn box_face_through_a_cylinder_axis_cuts_a_band() {
        // The box's y = 0 face runs through the cylinder's axis along the seam at 0 degrees, and
        // the box covers only the middle band of the cylinder, so the cut along the seam runs from
        // one edge of that face to the other and has no loose end. Union and difference stopped
        // with "This shell is not oriented and closed".
        let pi = std::f64::consts::PI;
        let volume = |b: Result<Brep>| {
            let mesh = b.unwrap().to_mesh(0.002).unwrap();
            assert!(mesh.stats().is_watertight);
            signed_volume(&mesh)
        };
        let near = |got: f64, want: f64| (got - want).abs() < 0.01 * want;
        let cylinder = Brep::cylinder(DVec3::ZERO, 1.0, 2.0).unwrap();
        let band =
            Brep::box_centered(DVec3::new(0.0, 1.0, 1.0), DVec3::new(4.0, 2.0, 1.0)).unwrap();
        // The box holds half a disc of the cylinder, 1 high.
        let shared = 0.5 * pi;
        let v = volume(cylinder.union(&band, 0.01));
        assert!(near(v, 2.0 * pi + 8.0 - shared), "union {v}");
        let v = volume(cylinder.difference(&band, 0.01));
        assert!(near(v, 2.0 * pi - shared), "difference {v}");
        let v = volume(cylinder.intersection(&band, 0.01));
        assert!(near(v, shared), "intersection {v}");
        let v = volume(band.difference(&cylinder, 0.01));
        assert!(near(v, 8.0 - shared), "box minus cylinder {v}");
    }

    #[test]
    fn booleans_retry_when_the_two_meshes_line_up() {
        // The second cylinder's top cap sits exactly halfway up the first one's side, in line
        // with a row of its mesh, and the mesh crossing came back in two pieces with a gap:
        // union failed with "unclosed slit". A finer mesh gives the whole curve.
        let pi = std::f64::consts::PI;
        let volume = |b: Result<Brep>| {
            let mesh = b.unwrap().to_mesh(0.002).unwrap();
            assert!(mesh.stats().is_watertight);
            signed_volume(&mesh)
        };
        let near = |got: f64, want: f64| (got - want).abs() < 0.01 * want;
        let a = Brep::cylinder(DVec3::new(1.0, 0.5, 1.5), 1.0, 2.0).unwrap();
        let b = Brep::cylinder(DVec3::new(0.5, 1.5, 0.5), 1.0, 2.0).unwrap();
        // The discs overlap in a lens, over the 1 unit of height the cylinders share.
        let d: f64 = (0.25_f64 + 1.0).sqrt();
        let shared = 2.0 * (d / 2.0).acos() - d / 2.0 * (4.0 - d * d).sqrt();
        let v = volume(a.union(&b, 0.01));
        assert!(near(v, 4.0 * pi - shared), "union {v}");
        let v = volume(a.difference(&b, 0.01));
        assert!(near(v, 2.0 * pi - shared), "difference {v}");
        let v = volume(a.intersection(&b, 0.01));
        assert!(near(v, shared), "intersection {v}");
    }

    #[test]
    fn box_faces_through_a_sphere_center_cut_along_its_seam() {
        // The box's y = 1 and z = 1 faces both run through the sphere's center, and y = 1 holds
        // the sphere's seam at 0 degrees, so the cut along the seam crosses that face from one
        // edge to the other. All three booleans stopped with "not oriented and closed".
        let pi = std::f64::consts::PI;
        let volume = |b: Result<Brep>| {
            let mesh = b.unwrap().to_mesh(0.002).unwrap();
            assert!(mesh.stats().is_watertight);
            signed_volume(&mesh)
        };
        let near = |got: f64, want: f64| (got - want).abs() < 0.01 * want;
        let sphere = Brep::sphere(DVec3::new(0.0, 1.0, 1.0), 1.5).unwrap();
        let bar =
            Brep::box_centered(DVec3::new(1.0, 0.5, 0.5), DVec3::new(3.0, 1.0, 1.0)).unwrap();
        // The part of the sphere inside the box, by numerical integration.
        let shared = 1.7455;
        let ball = 4.0 / 3.0 * pi * 1.5_f64.powi(3);
        let v = volume(sphere.union(&bar, 0.01));
        assert!(near(v, ball + 3.0 - shared), "union {v}");
        let v = volume(sphere.difference(&bar, 0.01));
        assert!(near(v, ball - shared), "difference {v}");
        let v = volume(sphere.intersection(&bar, 0.01));
        assert!(near(v, shared), "intersection {v}");
    }

    #[test]
    fn booleans_where_faces_only_touch_shift_off_the_contact() {
        // Each pair touches without crossing there: two box faces run along a cylinder's side, a
        // box face touches a sphere, and a sphere's seam pokes a hair outside a cylinder, leaving
        // a sliver face that meshed as most of the sphere. Each stopped with an error or gave the
        // wrong volume. Expected volumes come from numerical integration.
        let pi = std::f64::consts::PI;
        let volume = |what: &str, b: Result<Brep>| {
            let mesh = b.unwrap_or_else(|e| panic!("{what}: {e}")).to_mesh(0.002).unwrap();
            assert!(mesh.stats().is_watertight, "{what} is not watertight");
            signed_volume(&mesh)
        };
        let check = |what: &str, a: &Brep, b: &Brep, union: f64, difference: f64, shared: f64| {
            let near = |got: f64, want: f64| (got - want).abs() < 0.01 * want;
            let v = volume(what, a.union(b, 0.01));
            assert!(near(v, union), "{what} union {v}, want {union}");
            let v = volume(what, a.difference(b, 0.01));
            assert!(near(v, difference), "{what} difference {v}, want {difference}");
            let v = volume(what, a.intersection(b, 0.01));
            assert!(near(v, shared), "{what} intersection {v}, want {shared}");
        };

        let bar = Brep::box_centered(DVec3::new(0.5, 1.0, 1.5), DVec3::new(1.0, 3.0, 1.0)).unwrap();
        let rod = Brep::cylinder(DVec3::new(0.5, 1.5, 0.5), 0.5, 3.0).unwrap();
        let (r, shared) = (pi * 0.25 * 3.0, pi * 0.25);
        check("box along cylinder", &bar, &rod, 3.0 + r - shared, 3.0 - shared, shared);

        // The box's x = 3 face touches the sphere's side and its top runs through the center.
        let ball = Brep::sphere(DVec3::new(1.5, 2.0, 1.5), 1.5).unwrap();
        let block =
            Brep::box_centered(DVec3::new(2.0, 1.5, 0.5), DVec3::new(2.0, 3.0, 2.0)).unwrap();
        let b = 4.0 / 3.0 * pi * 1.5_f64.powi(3);
        let shared = 4.7978;
        check("sphere against box face", &block, &ball, 12.0 + b - shared, 12.0 - shared, shared);

        let r = 0.5689251878069492;
        let ball = Brep::sphere(
            DVec3::new(0.9288464672425054, 0.023916785595640144, 1.202298658526564),
            r,
        )
        .unwrap();
        let rod = Brep::cylinder(
            DVec3::new(1.7061844415167609, 0.6343888225817413, 1.092234573457116),
            1.0682676603049621,
            0.6396977667195748,
        )
        .unwrap();
        // The difference came out at 1.27 where it should be 0.50, from the sliver's mesh.
        let want = 4.0 / 3.0 * pi * r.powi(3) - 0.27005;
        let v = volume("sphere seam sliver", ball.difference(&rod, 0.01));
        assert!((v - want).abs() < 0.01 * want, "sphere seam sliver difference {v}, want {want}");
    }

    /// Checks all four booleans of two balls against the exact volumes, through the meshes that
    /// preview and export use.
    fn assert_ball_booleans(a: (DVec3, f64), b: (DVec3, f64), tolerance: f64) {
        let pi = std::f64::consts::PI;
        let ((ca, ra), (cb, rb)) = (a, b);
        let d = ca.distance(cb);
        let ball = |r: f64| 4.0 / 3.0 * pi * r.powi(3);
        let lens = pi * (ra + rb - d).powi(2) * (d * d + 2.0 * d * (ra + rb) - 3.0 * (ra - rb).powi(2)) / (12.0 * d);
        let (sa, sb) = (Brep::sphere(ca, ra).unwrap(), Brep::sphere(cb, rb).unwrap());
        for (what, result, want) in [
            ("union", sa.union(&sb, tolerance), ball(ra) + ball(rb) - lens),
            ("difference", sa.difference(&sb, tolerance), ball(ra) - lens),
            ("reversed difference", sb.difference(&sa, tolerance), ball(rb) - lens),
            ("intersection", sa.intersection(&sb, tolerance), lens),
        ] {
            let result = result.unwrap_or_else(|e| panic!("{what} at {tolerance}: {e}"));
            // Coarse and fine: the wrong meshes came out at some tolerances and not at others.
            for chord in [0.005, 0.001] {
                let mesh = result.to_mesh(chord).unwrap();
                assert!(mesh.stats().is_watertight, "{what} at {tolerance} is not watertight at {chord}");
                let v = signed_volume(&mesh);
                let slack = chord * 4.0 * pi * (ra * ra + rb * rb);
                assert!((v - want).abs() < slack, "{what} at {tolerance}, meshed at {chord}: volume {v}, want {want}");
            }
            let v = crate::finish::measure(&result, None).unwrap().volume;
            assert!((v - want).abs() < 1e-4, "{what} at {tolerance}: exact volume {v}, want {want}");
        }
    }

    #[test]
    fn balls_whose_crossing_just_passes_a_seam_do_not_come_out_inside_out() {
        // The crossing circle passes the second ball's seam by 0.0004, which leaves a face that
        // narrow. Its mesh was the rest of the ball's side instead: the difference had a volume
        // of -0.77 instead of 0.80 and the intersection 1.60 instead of 0.03.
        assert_ball_booleans(
            (DVec3::ZERO, 0.5842),
            (DVec3::new(0.7927, 0.3482, -0.7183), 0.7222),
            0.003,
        );
    }

    #[test]
    fn balls_whose_crossing_leaves_a_face_where_it_entered_are_still_cut() {
        // The crossing circle passes a seam twice 0.0004 apart. Its two ends on the seam fell
        // together and the whole crossing was dropped: the union lost the second ball and the
        // difference kept it as a hollow.
        assert_ball_booleans(
            (DVec3::ZERO, 0.9365072257),
            (DVec3::new(0.4589117948, 1.57300641, 0.1635908945), 0.7623567954),
            0.01,
        );
    }

    #[test]
    fn crossing_curves_that_turn_on_a_sphere_equator_mesh_closed() {
        // Each crossing curve turns where it meets the sphere's equator. Two traced points a
        // few thousandths apart came back in swapped order there, the fitted curve doubled back,
        // and the faces on either side meshed with overlapping triangles and gaps at 0.002. The
        // plain tessellation is checked, so the closed mesh comes from the curve, not from a
        // finer retry.
        let closed = |what: &str, b: Result<Brep>, want: f64| {
            let b = b.unwrap_or_else(|e| panic!("{what}: {e}"));
            let (vertices, faces) = tessellate_solid(b.solid(), 0.002).unwrap();
            let mesh = Mesh::new(vertices, faces).unwrap();
            assert!(mesh.stats().is_watertight, "{what} is not watertight");
            let v = signed_volume(&mesh);
            assert!((v - want).abs() < 0.01 * want, "{what} volume {v}, want {want}");
        };
        let ball = Brep::sphere(DVec3::new(1.0, 0.5, 1.5), 1.5).unwrap();
        let rod = Brep::cylinder(DVec3::new(1.5, 0.0, 0.5), 1.0, 1.5).unwrap();
        closed("sphere and cylinder", ball.intersection(&rod, 0.01), 4.0468);
        let rod = Brep::cylinder(DVec3::new(0.5, 2.0, 1.0), 0.5, 1.0).unwrap();
        let ball = Brep::sphere(DVec3::new(0.5, 1.5, 2.0), 1.0).unwrap();
        closed("cylinder and sphere", rod.intersection(&ball, 0.01), 0.6028);
    }

    #[test]
    fn meshes_with_gaps_at_one_tolerance_are_meshed_finer() {
        // The cylinder's bottom lies in the sphere's equator, and truck meshed the sphere face
        // next to the corner on the equator with overlapping triangles at 0.002 to 0.004.
        let rod = Brep::cylinder(DVec3::new(1.5, 1.5, 1.0), 0.5, 1.5).unwrap();
        let ball = Brep::sphere(DVec3::new(0.5, 1.0, 1.0), 1.0).unwrap();
        let joined = rod.union(&ball, 0.01).unwrap();
        for tolerance in [0.004, 0.003, 0.002] {
            let mesh = joined.to_mesh(tolerance).unwrap();
            assert!(mesh.stats().is_watertight, "not watertight at {tolerance}");
            let v = signed_volume(&mesh);
            assert!((v - 5.2484).abs() < 0.01 * 5.2484, "volume {v} at {tolerance}");
        }
    }

    #[test]
    fn booleans_where_faces_nearly_touch_retry_at_a_finer_tolerance() {
        // A cylinder's side comes within 0.005 of a box face, less than the tolerance, without
        // touching it: the meshes could not tell whether the two cross, moving the cylinder by
        // a fraction of the tolerance changed nothing, and both stopped with an error.
        let segment = |r: f64, h: f64| r * r * ((r - h) / r).acos() - (r - h) * (2.0 * r * h - h * h).sqrt();
        let volume = |what: &str, b: Result<Brep>| {
            let mesh = b.unwrap_or_else(|e| panic!("{what}: {e}")).to_mesh(0.002).unwrap();
            assert!(mesh.stats().is_watertight, "{what} is not watertight");
            signed_volume(&mesh)
        };
        let near = |got: f64, want: f64| (got - want).abs() < 0.005 * want;

        // The cylinder pokes 0.0033 into the box's y = 1.0105 face.
        let (c, s) = (
            DVec3::new(0.9961979150089119, 0.5070666966660018, 2.0048408661447317),
            DVec3::new(1.996249843402346, 1.0068879230869316, 2.003543521689664),
        );
        let (base, r, h) = (
            DVec3::new(0.49993220990195464, 1.5042508611029648, 0.9983408141390168),
            0.4971038172270329,
            1.002098569890508,
        );
        let block = Brep::box_centered(c, s).unwrap();
        let rod = Brep::cylinder(base, r, h).unwrap();
        let depth = (c.y + s.y / 2.0) - (base.y - r);
        let height = (base.z + h) - (c.z - s.z / 2.0);
        let want = s.x * s.y * s.z - segment(r, depth) * height;
        let v = volume("box minus cylinder", block.difference(&rod, 0.01));
        assert!(near(v, want), "box minus cylinder {v}, want {want}");

        // The cylinder pokes 0.0052 out of the box's x = 0.4972 face.
        let (base, r, h) = (
            DVec3::new(0.9945928604421725, 0.003074445239590606, 1.4999948473339721),
            0.5026181677700798,
            0.5000082232841689,
        );
        let (c, s) = (
            DVec3::new(0.9992228026067833, 0.49982728958992, 1.002063298528598),
            DVec3::new(1.0039938198968967, 2.9956655605140075, 2.996171674985055),
        );
        let rod = Brep::cylinder(base, r, h).unwrap();
        let block = Brep::box_centered(c, s).unwrap();
        let depth = (c.x - s.x / 2.0) - (base.x - r);
        let want = s.x * s.y * s.z + segment(r, depth) * h;
        let v = volume("cylinder and box", rod.union(&block, 0.01));
        assert!(near(v, want), "cylinder and box union {v}, want {want}");
    }

    #[test]
    fn sphere_grazing_a_cylinder_wall_cuts_along_the_exact_curve() {
        // A sphere almost exactly inside a cylinder of nearly its radius, a few thousandths off
        // the axis, pokes 0.003 through the wall along a long thin loop where the two surfaces
        // meet at a grazing angle. The meshes could not trace that loop, also crossed in small
        // loops where the surfaces stay apart, and every boolean of the pair stopped with
        // "failed in intersection_curves" (the last failure of the boolean sweep).
        let pi = std::f64::consts::PI;
        let volume = |what: &str, b: Result<Brep>, mesh_tol: f64| {
            let mesh = b
                .unwrap_or_else(|e| panic!("{what}: {e}"))
                .to_mesh(mesh_tol)
                .unwrap();
            assert!(mesh.stats().is_watertight, "{what} is not watertight");
            signed_volume(&mesh)
        };
        // Area of a disk of radius r0 outside a disk of radius r1 whose center is d away.
        let outside = |r0: f64, r1: f64, d: f64| {
            if d >= r0 + r1 {
                return pi * r0 * r0;
            }
            if d <= r1 - r0 {
                return 0.0;
            }
            let a = r0 * r0 * ((d * d + r0 * r0 - r1 * r1) / (2.0 * d * r0)).acos();
            let b = r1 * r1 * ((d * d + r1 * r1 - r0 * r0) / (2.0 * d * r1)).acos();
            let c = 0.5 * ((-d + r0 + r1) * (d + r0 - r1) * (d - r0 + r1) * (d + r0 + r1)).sqrt();
            pi * r0 * r0 - (a + b - c)
        };
        // Volume of the sphere outside the (long enough) cylinder, slice by slice.
        let sticking_out = |r: f64, rc: f64, d: f64| {
            let n = 20_000;
            (0..n)
                .map(|i| {
                    let z = r * (-1.0 + (i as f64 + 0.5) * 2.0 / n as f64);
                    outside((r * r - z * z).sqrt(), rc, d) * 2.0 * r / n as f64
                })
                .sum::<f64>()
        };

        let (center, r) = (DVec3::new(0.0065, 0.5005, 1.9979), 1.4994);
        let ball = Brep::sphere(center, r).unwrap();
        for (base, rc) in [
            (DVec3::new(0.0, 0.5, 0.5), 1.503),
            (DVec3::new(0.0035, 0.5, 0.5), 1.5),
        ] {
            let rod = Brep::cylinder(base, rc, 3.0).unwrap();
            let d = (center - base).truncate().length();
            let out = sticking_out(r, rc, d);
            assert!(out > 5e-4, "the sphere should poke out, got {out}");
            let near = |got: f64, want: f64, rel: f64| (got - want).abs() < rel * want;

            let want = pi * rc * rc * 3.0 + out;
            let v = volume("union", ball.union(&rod, 0.01), 0.002);
            assert!(near(v, want, 0.005), "radius {rc}: union {v}, want {want}");

            let want = 4.0 / 3.0 * pi * r * r * r - out;
            let v = volume("intersection", ball.intersection(&rod, 0.01), 0.002);
            assert!(
                near(v, want, 0.005),
                "radius {rc}: intersection {v}, want {want}"
            );

            let v = volume("difference", ball.difference(&rod, 0.01), 0.0005);
            assert!(
                near(v, out, 0.15),
                "radius {rc}: sphere minus cylinder {v}, want {out}"
            );
        }
    }

    #[test]
    fn a_ball_sunk_slightly_into_a_rod_stays_joined_to_it() {
        // The ball sinks a few times the tolerance into the rod's side. At that shallow angle
        // the mesh crossing lies well inside the exact loop, but it is that loop: dropping it
        // left a union of two overlapping solids and an empty intersection.
        let dir = DVec3::new(33f64.to_radians().cos(), 33f64.to_radians().sin(), 0.0);
        for (r, rc, depth) in [(10.0, 15.0, 0.03), (10.0, 5.0, 0.02), (30.0, 15.0, 0.1)] {
            let what = format!("ball {r}, rod {rc}, depth {depth}");
            let rod = Brep::cylinder(DVec3::ZERO, rc, 3.0 * r).unwrap();
            let center = dir * (r + rc - depth) + DVec3::Z * (1.5 * r);
            let ball = Brep::sphere(center, r).unwrap();
            let union = ball.union(&rod, 0.01).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(union.solid.boundaries().len(), 1, "{what}: union is in pieces");
            let shared = ball.intersection(&rod, 0.01).unwrap_or_else(|e| panic!("{what}: {e}"));
            let mesh = shared.to_mesh(depth * 0.02).unwrap();
            // A shallow lens between a sphere and a cylinder: pi d^2 / sqrt(1/r (1/r + 1/rc)).
            let want = std::f64::consts::PI * depth * depth / (1.0 / r * (1.0 / r + 1.0 / rc)).sqrt();
            let v = signed_volume(&mesh);
            assert!((v - want).abs() < 0.1 * want, "{what}: shared {v}, want {want}");
        }
    }

    #[test]
    fn booleans_of_touching_and_coinciding_curved_faces_close() {
        // Faces that touch without crossing (a sphere inside another, a cap on a cylinder's end)
        // or lie on the same cylinder or sphere left no intersection curve to cut along, and these
        // all stopped with an internal error. Seams at 0, 120 and 240 degrees are lined up in the
        // first cases, and turned 50 degrees apart in the last ones.
        let pi = std::f64::consts::PI;
        let ball = |r: f64| 4.0 / 3.0 * pi * r * r * r;
        let rod = |r: f64, h: f64| pi * r * r * h;
        let cylinder = |z: f64, r: f64, h: f64| Brep::cylinder(DVec3::new(0.0, 0.0, z), r, h).unwrap();
        let sphere = |c: DVec3, r: f64| Brep::sphere(c, r).unwrap();
        let turned = |b: Brep| b.rotate_axis(DVec3::ZERO, DVec3::Z, 50.0).unwrap();

        let big = sphere(DVec3::ZERO, 2.0);
        let inside = sphere(DVec3::new(1.0, 0.0, 0.0), 1.0);
        let rod_a = cylinder(0.0, 1.0, 3.0);
        let rod_b = cylinder(2.0, 1.0, 3.0);
        let body = cylinder(0.0, 1.0, 2.0);
        let (end0, end1) = (sphere(DVec3::ZERO, 1.0), sphere(DVec3::new(0.0, 0.0, 2.0), 1.0));
        let unit = sphere(DVec3::ZERO, 1.0);

        let cases: Vec<(&str, Result<Brep>, f64)> = vec![
            ("sphere inside, union", big.union(&inside, 0.01), ball(2.0)),
            ("sphere inside, intersection", big.intersection(&inside, 0.01), ball(1.0)),
            ("sphere inside, difference", big.difference(&inside, 0.01), ball(2.0) - ball(1.0)),
            (
                "capsule",
                body.union(&end0, 0.01).and_then(|b| b.union(&end1, 0.01)),
                rod(1.0, 2.0) + ball(1.0),
            ),
            ("cylinder minus end sphere", body.difference(&end1, 0.01), rod(1.0, 2.0) - ball(1.0) / 2.0),
            ("coaxial, union", rod_a.union(&rod_b, 0.01), rod(1.0, 5.0)),
            ("coaxial, intersection", rod_a.intersection(&rod_b, 0.01), rod(1.0, 1.0)),
            ("coaxial, difference", rod_a.difference(&rod_b, 0.01), rod(1.0, 2.0)),
            ("same cylinder, union", rod_a.union(&rod_a.clone(), 0.01), rod(1.0, 3.0)),
            ("same sphere, intersection", unit.intersection(&unit.clone(), 0.01), ball(1.0)),
            (
                "turned capsule",
                turned(body.clone()).union(&end0, 0.01).and_then(|b| b.union(&end1, 0.01)),
                rod(1.0, 2.0) + ball(1.0),
            ),
            ("turned coaxial, union", turned(rod_a.clone()).union(&rod_b, 0.01), rod(1.0, 5.0)),
            ("turned coaxial, difference", turned(rod_a.clone()).difference(&rod_b, 0.01), rod(1.0, 2.0)),
            (
                "1-deg turned coaxial, union",
                rod_a.rotate_axis(DVec3::ZERO, DVec3::Z, 1.0).unwrap().union(&rod_b, 0.01),
                rod(1.0, 5.0),
            ),
        ];
        for (name, result, want) in cases {
            let brep = result.unwrap_or_else(|e| panic!("{name}: {e}"));
            let mesh = brep.to_mesh(0.002).unwrap();
            assert!(mesh.stats().is_watertight, "{name}: not watertight");
            let got = signed_volume(&mesh);
            assert!((got - want).abs() < 0.01 * want, "{name}: volume {got}, want {want}");
            let mut step = Vec::new();
            write_step(&[&brep], &mut step).unwrap();
            assert_step_ids_consistent(&String::from_utf8(step).unwrap());
        }

        // Taking a solid away from one that holds nothing else leaves nothing: said plainly.
        let err = rod_a.difference(&rod_a.clone(), 0.01).unwrap_err().to_string();
        assert!(err.contains("completely contained"), "{err}");
    }

    #[test]
    fn step_faces_on_surfaces_of_revolution_face_outward() {
        // A STEP SURFACE_OF_REVOLUTION has the normal (axis x (P - C)) x curve direction at a point
        // P of its curve, flipped where its face's same_sense is false. truck-stepio wrote every
        // face on a revolved surface flipped, so readers saw a shell whose revolved faces pointed
        // in and whose planes pointed out; OpenCascade turned a 270-degree frustum inside out.
        let frustum = Polyline::new(
            vec![
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(2.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 2.0),
                DVec3::new(0.0, 0.0, 2.0),
            ],
            true,
        )
        .unwrap();
        let centre = DVec3::new(0.0, 0.0, 1.0);
        for angle in [90.0, 180.0, 270.0, 360.0] {
            let brep = Brep::revolve_curve(&frustum, DVec3::ZERO, DVec3::Z, angle).unwrap();
            let mut step = Vec::new();
            write_step(&[&brep], &mut step).unwrap();
            let text = String::from_utf8(step).unwrap();
            let records: HashMap<&str, &str> = text
                .split("DATA;")
                .nth(1)
                .unwrap()
                .split(";\n")
                .filter_map(|r| r.trim().split_once(" = "))
                .collect();
            let args = |id: &str| -> Vec<String> {
                let body = records[id];
                let inner = &body[body.find('(').unwrap() + 1..body.rfind(')').unwrap()];
                inner.split(", ").map(str::to_string).collect()
            };
            let numbers = |id: &str| -> DVec3 {
                let body = records[id];
                let inner = &body[body.rfind('(').unwrap() + 1..body.find(')').unwrap()];
                let v: Vec<f64> = inner.split(", ").map(|x| x.parse().unwrap()).collect();
                DVec3::new(v[0], v[1], v[2])
            };
            let mut outward = 0;
            for body in records.values().filter(|b| b.starts_with("FACE_SURFACE(")) {
                let face_args: Vec<&str> = body.rsplit(", ").collect();
                let (same_sense, surface) = (face_args[0].trim_end_matches(')'), face_args[1]);
                let surface_args = args(surface);
                if records[surface].starts_with("PLANE(") {
                    let placement = args(&surface_args[1]);
                    let normal = numbers(&placement[2]) * if same_sense == ".F." { -1.0 } else { 1.0 };
                    let out = normal.dot(numbers(&placement[1]) - centre);
                    // The ends of a part turn run through the axis, and so through the centre.
                    if out.abs() > 1e-9 {
                        assert!(out > 0.0, "{angle}: face {body} faces inward");
                        outward += 1;
                    }
                    continue;
                }
                assert!(records[surface].starts_with("SURFACE_OF_REVOLUTION("), "{}", records[surface]);
                let (line, axis) = (args(&surface_args[1]), args(&surface_args[2]));
                let vector = args(&line[2]);
                let start = numbers(&line[1]);
                let direction = numbers(&vector[1]);
                let middle = start + direction * vector[2].parse::<f64>().unwrap() * 0.5;
                let (axis_point, axis_dir) = (numbers(&axis[1]), numbers(&axis[2]));
                let mut normal = axis_dir.cross(middle - axis_point).cross(direction);
                if same_sense == ".F." {
                    normal = -normal;
                }
                assert!(normal.dot(middle - centre) > 0.0, "{angle}: face {body} faces inward");
                outward += 1;
            }
            assert!(outward >= 3, "{angle}: {outward} faces");
        }
    }

    #[test]
    fn collinear_cut_off_boundary_edge_is_not_dropped() {
        // An L-bracket's top/bottom faces have a notch edge along y = 1 for x in [1, 5].
        // A boss whose face lies on y = 1 for x in [0.2, 0.8] cuts strictly inside those faces
        // on the infinite extension of that edge; runs_along_a_seam must clamp to the edge's
        // parameter range and keep the cut.
        let l_outline = Polyline::new(
            vec![
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(5.0, 0.0, 0.0),
                DVec3::new(5.0, 1.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(1.0, 5.0, 0.0),
                DVec3::new(0.0, 5.0, 0.0),
            ],
            true,
        )
        .unwrap();
        let bracket = Brep::extrude_curve(&l_outline, DVec3::new(0.0, 0.0, 1.0)).unwrap();
        let boss =
            Brep::box_centered(DVec3::new(0.5, 1.5, 0.5), DVec3::new(0.6, 1.0, 2.0)).unwrap();
        for (label, result, want) in [
            ("union", bracket.union(&boss, 0.01), 9.6),
            ("difference", bracket.difference(&boss, 0.01), 8.4),
        ] {
            let solid = result.unwrap_or_else(|e| panic!("{label}: {e}"));
            let mesh = solid.to_mesh(0.01).unwrap();
            assert!(mesh.stats().is_watertight, "{label}");
            let got = signed_volume(&mesh);
            assert!(
                (got - want).abs() < 1e-6,
                "{label}: volume {got}, want {want}"
            );
        }
    }

    #[test]
    fn shallow_angle_box_corner_cut_is_not_dropped() {
        // A ~4-degree planar cut across a box corner has a 2-point straight intersection whose
        // midpoint sits within 5% of its length from a boundary edge; runs_along_an_edge must not
        // mistake that transverse cut for a boundary run around the corner.
        let base = Brep::box_centered(DVec3::splat(1.0), DVec3::splat(2.0)).unwrap();
        let want = 8.0 - 1.69 / 7.0;
        for (label, pts) in [
            (
                "near (0, 0) corner",
                vec![
                    DVec3::new(-1.0, 0.20, -1.0),
                    DVec3::new(3.0, -0.08, -1.0),
                    DVec3::new(3.0, -2.08, -1.0),
                    DVec3::new(-1.0, -1.80, -1.0),
                ],
            ),
            (
                "near (2, 0) corner",
                vec![
                    DVec3::new(-1.0, -0.08, -1.0),
                    DVec3::new(3.0, 0.20, -1.0),
                    DVec3::new(3.0, -1.80, -1.0),
                    DVec3::new(-1.0, -2.08, -1.0),
                ],
            ),
        ] {
            let cutter =
                Brep::extrude_curve(&Polyline::new(pts, true).unwrap(), DVec3::new(0.0, 0.0, 4.0))
                    .unwrap();
            let solid = base
                .difference(&cutter, 0.01)
                .unwrap_or_else(|e| panic!("{label}: {e}"));
            let mesh = solid.to_mesh(0.01).unwrap();
            assert!(mesh.stats().is_watertight, "{label}");
            let got = signed_volume(&mesh);
            assert!(
                (got - want).abs() < 1e-6,
                "{label}: volume {got}, want {want}"
            );
        }
    }

    #[test]
    fn loft_leaves_out_points_that_every_curve_repeats() {
        let loft = |curves: &[Polyline]| Brep::loft_curves(curves).unwrap();
        let volume = |b: &Brep| signed_volume(&b.to_mesh(0.05).unwrap());
        let closed_again = |c: &Polyline| {
            let mut pts = c.points().to_vec();
            pts.push(pts[0]);
            Polyline::new(pts, true).unwrap()
        };
        // A 2 x 2 square up to a 4 x 4 square 3 above: a frustum of volume 3 (4 + 16 + 8) / 3 = 28.
        let (low, high) = (square(0.0, 0.0, 1.0, 0.0), square(0.0, 0.0, 2.0, 3.0));
        let plain = loft(&[low.clone(), high.clone()]);
        let repeated = loft(&[closed_again(&low), closed_again(&high)]);
        assert_eq!((plain.stats().face_count, repeated.stats().face_count), (2 + 4, 2 + 4));
        assert!((volume(&repeated) - 28.0).abs() < 1e-9 && (volume(&plain) - 28.0).abs() < 1e-9);

        // A point doubled in one curve only pairs a triangle's corners with a square's: it stays,
        // and its side face is a triangle.
        let triangle = Polyline::new(
            vec![DVec3::new(-1.0, -1.0, 0.0), DVec3::new(1.0, -1.0, 0.0), DVec3::new(1.0, 1.0, 0.0), DVec3::new(1.0, 1.0, 0.0)],
            true,
        )
        .unwrap();
        assert_eq!(loft(&[triangle, high.clone()]).stats().face_count, 2 + 4);

        // One curve's start repeated at its end no longer matches the other's count.
        let err = Brep::loft_curves(&[closed_again(&low), high]).unwrap_err().to_string();
        assert!(err.contains("matching vertex counts"), "{err}");
    }

    #[test]
    fn repeated_points_add_no_degenerate_faces() {
        // The same curve with a doubled corner and, when closed, its first point drawn again at
        // the end. Each repeat used to become a zero-length edge and so a zero-area face.
        let with_repeats = |c: &Polyline| {
            let mut pts = c.points().to_vec();
            pts.insert(1, pts[1]);
            if c.is_closed() {
                pts.push(pts[0]);
            }
            Polyline::new(pts, c.is_closed()).unwrap()
        };
        let same = |plain: Brep, repeated: Brep| {
            assert_eq!(repeated.stats().face_count, plain.stats().face_count);
            let volume = |b: &Brep| signed_volume(&b.to_mesh(0.05).unwrap());
            assert!((volume(&repeated) - volume(&plain)).abs() < 1e-6);
        };
        let block = |c: &Polyline| Brep::extrude_curve(c, DVec3::new(0.0, 0.0, 3.0)).unwrap();
        let turn = |c: &Polyline| Brep::revolve_curve(c, DVec3::ZERO, DVec3::Z, 360.0).unwrap();

        let base = square(0.0, 0.0, 1.0, 0.0);
        assert_eq!(block(&with_repeats(&base)).stats().face_count, 2 + 4);
        same(block(&base), block(&with_repeats(&base)));
        let ring = in_xz(&[[2.0, -1.0], [4.0, -1.0], [4.0, 1.0], [2.0, 1.0]], true);
        same(turn(&ring), turn(&with_repeats(&ring)));
        let can = in_xz(&[[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]], false);
        same(turn(&can), turn(&with_repeats(&can)));

        // An open curve has no edge from its last point back to its first, so ends that meet
        // both stay; only the doubled point goes.
        let hook = in_xz(&[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 0.0]], false);
        let kept = without_repeated_corners(&with_repeats(&hook), 1e-9).unwrap();
        assert_eq!((kept.points(), kept.is_closed()), (hook.points(), false));
        assert!(without_repeated_corners(&in_xz(&[[1.0, 1.0]; 3], true), 1e-9).is_none());
    }

    #[test]
    fn extrude_with_holes_rejects_holes_that_would_break_the_face() {
        let outline = square(0.0, 0.0, 5.0, 0.0);
        let err = |holes: &[Polyline], v: DVec3| {
            Brep::extrude_curve_with_holes(&outline, holes, v).unwrap_err().to_string()
        };
        let up = DVec3::Z;
        let cases = [
            (err(&[square(9.0, 0.0, 1.0, 0.0)], up), "hole 0 is not inside the outline"),
            (err(&[square(4.5, 0.0, 1.0, 0.0)], up), "hole 0 crosses or touches the outline"),
            (err(&[square(4.0, 0.0, 1.0, 0.0)], up), "hole 0 crosses or touches the outline"),
            (err(&[square(-1.0, 0.0, 1.5, 0.0), square(1.0, 0.0, 1.5, 0.0)], up), "hole 1 crosses or touches hole 0"),
            (err(&[square(0.0, 0.0, 3.0, 0.0), square(0.0, 0.0, 1.0, 0.0)], up), "hole 0 and hole 1 lie one inside the other"),
            (err(&[square(0.0, 0.0, 1.0, 0.5)], up), "hole 0 is not in the outline's plane"),
            (err(&[square(0.0, 0.0, 1.0, 0.0)], DVec3::X), "vector lies in the outline's plane"),
            (err(&[Polyline::new(square(0.0, 0.0, 1.0, 0.0).points().to_vec(), false).unwrap()], up), "hole 0 must be a closed curve"),
            (err(&[Polyline::new(vec![DVec3::new(1.0, 1.0, 0.0); 3], true).unwrap()], up), "hole 0 encloses no area"),
        ];
        for (got, want) in cases {
            assert!(got.contains(want), "expected '{want}', got '{got}'");
        }
        let bowtie = Polyline::new(
            vec![DVec3::new(-1.0, -1.0, 0.0), DVec3::new(2.0, -1.0, 0.0), DVec3::new(-1.0, 0.0, 0.0), DVec3::new(0.0, 0.0, 0.0)],
            true,
        )
        .unwrap();
        assert!(err(&[bowtie], up).contains("hole 0 crosses itself"));
    }

    #[test]
    fn brep_boolean_difference_exports_valid_step() {
        let block = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(6.0, 4.0, 2.0)).unwrap();
        let bore = Brep::cylinder(DVec3::new(0.0, 0.0, -0.5), 1.0, 3.0).unwrap();
        let drilled = block.difference(&bore, 0.01).unwrap();

        let mesh = drilled.to_mesh(0.05).unwrap();
        assert!(mesh.faces().len() > 30);

        let mut step = Vec::new();
        write_step(&[&drilled], &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        assert!(text.contains("MANIFOLD_SOLID_BREP"));
        assert_step_ids_consistent(&text);
    }

    /// Every `#n = ...` is defined once and every `#n` a record uses is defined.
    fn assert_step_ids_consistent(text: &str) {
        let data = text.split("DATA;").nth(1).unwrap();
        let mut defined = std::collections::BTreeSet::new();
        let mut used = std::collections::BTreeSet::new();
        for record in data.split(';') {
            let record = record.trim();
            let Some((head, body)) = record.split_once('=') else {
                continue;
            };
            if let Some(id) = head.trim().strip_prefix('#') {
                assert!(defined.insert(id.trim().parse::<usize>().unwrap()), "duplicate STEP id #{id}");
            }
            for part in body.split('#').skip(1) {
                let digits: String = part.chars().take_while(char::is_ascii_digit).collect();
                if let Ok(id) = digits.parse::<usize>() {
                    used.insert(id);
                }
            }
        }
        let dangling: Vec<_> = used.difference(&defined).collect();
        assert!(dangling.is_empty(), "STEP references undefined ids {dangling:?}");
    }

    #[test]
    fn boolean_seams_export_with_unique_step_ids() {
        let block = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(6.0, 4.0, 2.0)).unwrap();
        let slot = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(2.0, 1.0, 4.0)).unwrap();
        let slotted = block.difference(&slot, 0.01).unwrap();
        assert!(
            slotted
                .solid()
                .edge_iter()
                .all(|e| matches!(e.curve(), Curve::Line(_))),
            "plane-plane boolean seams should promote cleanly to LINE curves"
        );

        let mut step = Vec::new();
        write_step(&[&slotted], &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        assert!(!text.contains("INTERSECTION_CURVE"));
        // Every seam of two planes is straight, so it is written as a LINE, not a B-spline.
        assert!(!text.contains("B_SPLINE_CURVE"));
        assert_step_ids_consistent(&text);

        let raw_box = Brep::box_centered(DVec3::ZERO, DVec3::splat(2.0)).unwrap();
        let ic_solid = raw_box.solid().mapped(
            |p| *p,
            |c| match c {
                Curve::Line(Line(a, b)) => {
                    let s = Surface::Plane(truck_modeling::Plane::new(*a, *b, Point3::new(a.x, a.y + 1.0, a.z + 1.0)));
                    Curve::IntersectionCurve(truck_geometry::prelude::IntersectionCurve::new_unchecked(
                        Box::new(s.clone()),
                        Box::new(s),
                        Leader::Polyline(PolylineCurve(vec![*a, *b])),
                        0.01,
                    ))
                }
                other => other.clone(),
            },
            |s| s.clone(),
        );
        let mut raw_step = Vec::new();
        write_step(&[&Brep::from_solid(ic_solid)], &mut raw_step).unwrap();
        let raw_text = String::from_utf8(raw_step).unwrap();
        assert!(!raw_text.contains("INTERSECTION_CURVE"));
        assert_step_ids_consistent(&raw_text);
    }

    /// Written as lines turned about the axis, flat ends have a pole in the middle, and OpenCascade
    /// misreads them once they are cut.
    #[test]
    fn step_puts_the_flat_ends_of_turned_solids_on_planes() {
        let profile = |pts: &[(f64, f64)]| {
            Polyline::new(pts.iter().map(|&(r, z)| DVec3::new(r, 0.0, z)).collect(), true).unwrap()
        };
        let washer = profile(&[(2.0, 0.0), (5.0, 0.0), (4.0, 3.0), (2.0, 3.0)]);
        let cone = profile(&[(0.0, 0.0), (5.0, 0.0), (2.0, 3.0), (0.0, 3.0)]);
        // (profile, degrees, its flat sides, its other sides, the ends of a part turn)
        for (curve, angle, flat, round, caps) in
            [(&washer, 360.0, 2, 2, 0), (&washer, -120.0, 2, 2, 2), (&cone, 360.0, 2, 1, 0), (&cone, 90.0, 2, 1, 2)]
        {
            for axis in [DVec3::Z, -DVec3::Z] {
                let solid = Brep::revolve_curve(curve, DVec3::ZERO, axis, angle).unwrap();
                let mut step = Vec::new();
                write_step(&[&solid], &mut step).unwrap();
                let step = String::from_utf8(step).unwrap();
                let count = |entity: &str| step.matches(&format!("= {entity}(")).count();
                // Each side of the profile sweeps the same number of faces.
                let pieces = count("SURFACE_OF_REVOLUTION") / round;
                assert!(pieces > 0, "{angle} about {axis}");
                assert_eq!(count("SURFACE_OF_REVOLUTION"), pieces * round, "{angle} about {axis}");
                assert_eq!(count("PLANE"), pieces * flat + caps, "{angle} about {axis}");
                assert!(solid.to_mesh(0.01).unwrap().stats().is_watertight, "{angle} about {axis}");
            }
        }
    }

    /// Cut across its flat end, near the pole, a turned solid came out with gaps and no error.
    #[test]
    fn booleans_across_the_flat_ends_of_turned_solids_close() {
        let turned = |pts: &[(f64, f64)], axis: [f64; 3], angle: f64, to: [f64; 3]| {
            let pts = pts.iter().map(|&(r, z)| DVec3::new(r, 0.0, z)).collect();
            Brep::revolve_curve(&Polyline::new(pts, true).unwrap(), DVec3::ZERO, DVec3::Z, 360.0)
                .unwrap()
                .rotate_axis(DVec3::ZERO, axis.into(), angle)
                .unwrap()
                .translate(to.into())
                .unwrap()
        };
        let cone = turned(&[(0.0, -3.3), (3.7, -3.3), (0.6, 3.3), (0.0, 3.3)], [0.1, 0.9, -0.9], 73.2, [-0.9, 0.5, 1.5]);
        let ring = turned(&[(2.6, -0.6), (3.9, -0.6), (3.5, 0.6), (2.6, 0.6)], [-1.4, 0.8, -1.5], 144.0, [-0.3, 1.4, 1.1]);
        // By hand: frustums, the ring's less its hole.
        let frustum = |a: f64, b: f64, h: f64| std::f64::consts::PI * h * (a * a + a * b + b * b) / 3.0;
        let cone_volume = frustum(3.7, 0.6, 6.6);
        let ring_volume = frustum(3.9, 3.5, 1.2) - std::f64::consts::PI * 2.6 * 2.6 * 1.2;
        let volume = |b: &Brep| {
            let mesh = b.to_mesh(0.002).unwrap();
            assert!(mesh.stats().is_watertight, "{:?}", mesh.stats());
            crate::finish::measure(b, None).unwrap().volume
        };
        let both = volume(&cone.intersection(&ring, 0.01).unwrap());
        let cut = volume(&cone.difference(&ring, 0.01).unwrap());
        let joined = volume(&cone.union(&ring, 0.01).unwrap());
        assert!((cut + both - cone_volume).abs() < 1e-5 * cone_volume, "{cut} + {both} vs {cone_volume}");
        assert!((joined + both - cone_volume - ring_volume).abs() < 1e-5 * cone_volume, "{joined} + {both}");
    }

    #[test]
    fn step_writes_each_point_once() {
        let block =
            Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(6.0, 4.0, 2.0)).unwrap();
        let rod = Brep::cylinder(DVec3::new(0.0, 0.0, -1.0), 0.8, 4.0).unwrap();
        let drilled = block.difference(&rod, 0.01).unwrap();
        let mut step = Vec::new();
        write_step(&[&drilled, &block], &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        assert_step_ids_consistent(&text);

        let mut seen = std::collections::BTreeSet::new();
        for line in text.lines() {
            if let Some((_, value)) = line.split_once(" = ")
                && (value.starts_with("CARTESIAN_POINT(") || value.starts_with("DIRECTION("))
            {
                assert!(seen.insert(value), "{value} is written more than once");
            }
        }
        // The box's corners are vertices of both solids and ends of their edges: one record each.
        assert!(seen.contains("CARTESIAN_POINT('', (-3.0, -2.0, 0.0));"));
    }

    #[test]
    fn step_point_sharing_leaves_quoted_text_and_other_records_alone() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_NAME('#3 here');\nENDSEC;\nDATA;\n\
            #1 = CARTESIAN_POINT('', (1.0, 2.0, 3.0));\n\
            #2 = VERTEX_POINT('', #1);\n\
            #3 = CARTESIAN_POINT('', (1.0, 2.0, 3.0));\n\
            #4 = VERTEX_POINT('#3', #3);\n\
            #5 = VERTEX_POINT('', #1);\n\
            #6 = LINE('', #3, #7);\n\
            #7 = VECTOR('', #8, 1.0);\n\
            #8 = DIRECTION('', (0.0, 0.0, 1.0));\n\
            #9 = DIRECTION('', (0.0, 0.0, 1.0));\n\
            #10 = AXIS1_PLACEMENT('', #3, #9);\n\
            ENDSEC;\nEND-ISO-10303-21;\n";
        let shared = share_repeated_points(text);
        assert_eq!(
            shared,
            "ISO-10303-21;\nHEADER;\nFILE_NAME('#3 here');\nENDSEC;\nDATA;\n\
            #1 = CARTESIAN_POINT('', (1.0, 2.0, 3.0));\n\
            #2 = VERTEX_POINT('', #1);\n\
            #4 = VERTEX_POINT('#3', #1);\n\
            #5 = VERTEX_POINT('', #1);\n\
            #6 = LINE('', #1, #7);\n\
            #7 = VECTOR('', #8, 1.0);\n\
            #8 = DIRECTION('', (0.0, 0.0, 1.0));\n\
            #10 = AXIS1_PLACEMENT('', #1, #8);\n\
            ENDSEC;\nEND-ISO-10303-21;\n"
        );
    }

    #[test]
    fn step_header_is_valid_part_21() {
        // truck-stepio wrote the authors as a list in a list, `((''))`, which OpenCascade reports as
        // an error on every file, named the geometry resource part 42 as the schema, and left out
        // the type of the uncertainty value.
        let cube = Brep::box_centered(DVec3::ZERO, DVec3::ONE).unwrap();
        let mut step = Vec::new();
        write_step(&[&cube], &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        let (header, data) = text.split_once("\nDATA;\n").unwrap();
        let lines: Vec<&str> = header.lines().collect();
        assert_eq!(lines[..2], ["ISO-10303-21;", "HEADER;"]);
        assert_eq!(lines[4..], ["FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));", "ENDSEC;"]);

        // FILE_NAME('name', 'YYYY-MM-DDThh:mm:ss', (''), (''), ...): no space in the ISO 8601 time.
        let name = lines[3].strip_prefix("FILE_NAME('locust_model.step', '").unwrap();
        let (time, rest) = name.split_once('\'').unwrap();
        let shape: String = time.chars().map(|c| if c.is_ascii_digit() { '0' } else { c }).collect();
        assert_eq!(shape, "0000-00-00T00:00:00");
        assert_eq!(rest, ", (''), (''), 'truck', 'locust', '');");

        assert!(data.contains("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.0E-6), #12,"));
        assert!(data.ends_with("ENDSEC;\nEND-ISO-10303-21;\n"));
    }

    /// The STEP text without its FILE_NAME line, which carries the export time.
    fn step_without_timestamp(brep: &Brep) -> String {
        let mut step = Vec::new();
        write_step(&[brep], &mut step).unwrap();
        String::from_utf8(step).unwrap().lines().filter(|l| !l.starts_with("FILE_NAME(")).collect::<Vec<_>>().join("\n")
    }

    #[test]
    fn boolean_results_export_the_same_step_every_time() {
        // truck's booleans keep vertices and edges in hash maps keyed by pointer, so the faces of
        // the same result come out in a different order from run to run. The export must not
        // follow that order, or every rebuild of an unchanged part rewrites the whole file.
        let build = || {
            let block = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(6.0, 4.0, 2.0)).unwrap();
            let bore = Brep::cylinder(DVec3::new(1.5, 0.0, -1.0), 0.6, 4.0).unwrap();
            let slot = Brep::box_centered(DVec3::new(-1.5, 0.0, 1.0), DVec3::new(1.0, 2.0, 4.0)).unwrap();
            block.difference(&bore, 0.01).unwrap().difference(&slot, 0.01).unwrap()
        };
        let first = step_without_timestamp(&build());
        assert_step_ids_consistent(&first);
        for _ in 0..8 {
            assert_eq!(step_without_timestamp(&build()), first);
        }
    }

    #[test]
    fn step_keeps_the_outer_loop_of_a_face_first() {
        // A disc with a hole through it. The outer circle's vertices sit at 0, 120 and 240
        // degrees (lowest x = -2.5) and the hole reaches x = -4, so its edges sort first and
        // sorting every loop by its edges would put the hole first.
        let disc = Brep::cylinder(DVec3::ZERO, 5.0, 2.0).unwrap();
        let hole = Brep::box_centered(DVec3::new(-2.5, 0.0, 1.0), DVec3::new(3.0, 1.0, 4.0)).unwrap();
        let ring = disc.difference(&hole, 0.01).unwrap();
        let solid = canonical_solid(&intersection_leaders_as_curves(&ring.solid), ring.origin).unwrap();
        let shell = &solid.boundaries[0];
        let radius = |e: &CompressedEdgeIndex| {
            let p = shell.vertices[shell.edges[e.index].vertices.0];
            p.x.hypot(p.y)
        };
        let holed: Vec<_> = shell.faces.iter().filter(|f| f.boundaries.len() > 1).collect();
        assert_eq!(holed.len(), 2, "the top and bottom caps each have a hole");
        for face in holed {
            assert!(face.boundaries[0].iter().all(|e| (radius(e) - 5.0).abs() < 1e-9));
            assert!(face.boundaries[1..].iter().flatten().all(|e| radius(e) < 4.5));
        }
    }

    #[test]
    fn step_writes_the_outer_shell_of_a_hollow_solid_first() {
        // truck-stepio writes the first shell as the outer one and the rest as voids. The cavity
        // is listed first here and holds the lowest vertex (x = -4; the cylinder's lowest is at
        // x = -2.5), so neither truck's order nor a sort by vertices puts the outer shell first.
        let outer = Brep::cylinder(DVec3::ZERO, 5.0, 4.0).unwrap().solid.boundaries()[0].clone();
        let mut cavity =
            Brep::box_centered(DVec3::new(-2.5, 0.0, 2.0), DVec3::new(3.0, 1.0, 2.0)).unwrap().solid;
        cavity.not();
        let hollow = Solid::new(vec![cavity.boundaries()[0].clone(), outer]);

        let solid = canonical_solid(&hollow, DVec3::ZERO).unwrap();
        let on_cylinder = |s: &StepShell| s.vertices.iter().all(|p| (p.x.hypot(p.y) - 5.0).abs() < 1e-9);
        assert!(on_cylinder(&solid.boundaries[0]), "the outer shell comes first");
        assert!(!on_cylinder(&solid.boundaries[1]), "the cavity is the void");

        let mut step = Vec::new();
        write_step(&[&Brep::from_solid(hollow)], &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        assert!(text.contains("BREP_WITH_VOIDS"));
        assert_step_ids_consistent(&text);
    }

    #[test]
    fn step_finds_the_void_of_a_hollow_solid_far_from_the_origin() {
        // Each shell's signed volume says whether it is a void. Measured in world coordinates
        // 4e9 out, a shell this small has its volume lost in the rounding of its coordinates.
        let offset = DVec3::new(-4.0e9, 7.0e8, 0.0);
        let outer = Brep::cylinder(DVec3::ZERO, 5.0, 4.0).unwrap().solid.boundaries()[0].clone();
        let mut cavity =
            Brep::box_centered(DVec3::new(-2.5, 0.0, 2.0), DVec3::new(3.0, 1.0, 2.0)).unwrap().solid;
        cavity.not();
        let hollow = Brep::from_solid(Solid::new(vec![cavity.boundaries()[0].clone(), outer]));
        let far = hollow.translate(offset).unwrap();
        assert_ne!(far.origin(), DVec3::ZERO);

        let solid = canonical_solid(&far.solid, far.origin).unwrap();
        let on_cylinder = |s: &StepShell| {
            s.vertices.iter().all(|p| ((p.x - offset.x).hypot(p.y - offset.y) - 5.0).abs() < 1e-5)
        };
        assert!(on_cylinder(&solid.boundaries[0]), "the outer shell comes first");
        assert!(!on_cylinder(&solid.boundaries[1]), "the cavity is the void");
    }

    #[test]
    fn only_straight_polylines_count_as_lines() {
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        let straight = PolylineCurve(vec![p(0.0, 0.0, 0.0), p(0.5, 1.0, 0.0), p(1.0, 2.0, 0.0), p(2.0, 4.0, 0.0)]);
        assert_eq!(straight_ends(&straight), Some((p(0.0, 0.0, 0.0), p(2.0, 4.0, 0.0))));
        let bent = PolylineCurve(vec![p(0.0, 0.0, 0.0), p(1.0, 0.1, 0.0), p(2.0, 0.0, 0.0)]);
        assert_eq!(straight_ends(&bent), None);
        let doubling_back = PolylineCurve(vec![p(0.0, 0.0, 0.0), p(3.0, 0.0, 0.0), p(2.0, 0.0, 0.0)]);
        assert_eq!(straight_ends(&doubling_back), None);
        let closed = PolylineCurve(vec![p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0), p(0.0, 0.0, 0.0)]);
        assert_eq!(straight_ends(&closed), None);
    }

    #[test]
    fn polyline_leader_becomes_the_same_degree_one_bspline() {
        use truck_modeling::{BoundedCurve, ParametricCurve};
        let poly = PolylineCurve(vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 2.0, 0.0),
            Point3::new(3.0, 2.0, 1.0),
        ]);
        let bsp = polyline_as_bspline(&poly);
        assert_eq!(bsp.range_tuple(), poly.range_tuple());
        for k in 0..=30 {
            let t = 3.0 * k as f64 / 30.0;
            assert!((bsp.subs(t) - poly.subs(t)).magnitude() < 1e-12, "t = {t}");
        }
    }

    #[test]
    fn oversized_or_absurdly_distant_b_rep_inputs_are_refused_instead_of_hanging() {
        // Run on another thread so a hang fails the test instead of stalling the whole run:
        // revolving around an origin 1e12 or 1e300 away never finished.
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let ring = Polyline::polygon(DVec3::new(3.0, 0.0, 0.0), 1.0, 6).unwrap();
            let unit = Brep::box_centered(DVec3::ZERO, DVec3::ONE).unwrap();
            let errors = [
                Brep::revolve_curve(&ring, DVec3::new(1e300, 0.0, 0.0), DVec3::Y, 360.0)
                    .map(|_| ()),
                Brep::revolve_curve(&ring, DVec3::new(1e12, 0.0, 0.0), DVec3::Y, 360.0).map(|_| ()),
                Brep::revolve_curve(
                    &ring.translate(DVec3::new(2e6, 0.0, 0.0)).unwrap(),
                    DVec3::ZERO,
                    DVec3::Y,
                    90.0,
                )
                .map(|_| ()),
                Brep::box_centered(DVec3::new(1e16, 0.0, 0.0), DVec3::ONE).map(|_| ()),
                Brep::box_centered(DVec3::ZERO, DVec3::splat(3e6)).map(|_| ()),
                Brep::sphere(DVec3::ZERO, 1e9).map(|_| ()),
                Brep::cylinder(DVec3::ZERO, 1.0, 1e300).map(|_| ()),
                Brep::extrude_curve(&ring, DVec3::new(0.0, 0.0, 1e7)).map(|_| ()),
                unit.translate(DVec3::new(1e300, 0.0, 0.0)).map(|_| ()),
                unit.scale_about(DVec3::ZERO, DVec3::splat(1e300))
                    .map(|_| ()),
                unit.rotate_axis(DVec3::new(1e16, 0.0, 0.0), DVec3::Z, 180.0)
                    .map(|_| ()),
                unit.union(&unit.translate(DVec3::new(1e7, 0.0, 0.0)).unwrap(), 0.01)
                    .map(|_| ()),
            ];
            let _ = tx.send(errors.map(|r| r.map_err(|e| e.to_string())));
        });
        let results = rx
            .recv_timeout(std::time::Duration::from_secs(120))
            .expect("an oversized or far-off B-Rep operation hung");
        for (i, result) in results.into_iter().enumerate() {
            let msg = result.expect_err(&format!("case {i} was accepted"));
            assert!(msg.contains("that B-Rep solids support"), "case {i}: {msg}");
        }
    }

    /// `far`, moved back by `offset`, has the same B-Rep topology and tessellates into the same
    /// mesh as `near`.
    fn assert_same_shape(name: &str, near: &Brep, far: &Brep, offset: DVec3) {
        assert_eq!(near.stats(), far.stats(), "{name}: topology");
        let (a, b) = (near.to_mesh(0.01).unwrap(), far.to_mesh(0.01).unwrap());
        let (sa, sb) = (a.stats(), b.stats());
        assert_eq!(sa.vertex_count, sb.vertex_count, "{name}: vertex count");
        assert_eq!(sa.face_count, sb.face_count, "{name}: face count");
        assert_eq!(sa.is_watertight, sb.is_watertight, "{name}: watertight");
        let rel = (sa.surface_area - sb.surface_area).abs() / sa.surface_area;
        assert!(
            rel < 1e-6,
            "{name}: area {} vs {}",
            sa.surface_area,
            sb.surface_area
        );
        let (ba, bb) = (sa.bbox.unwrap(), sb.bbox.unwrap());
        for (p, q) in [(ba.min, bb.min), (ba.max, bb.max)] {
            let (p, q) = (DVec3::from_array(p), DVec3::from_array(q));
            let gap = (q - offset - p).abs().max_element();
            assert!(gap < 1e-6, "{name}: bounds differ by {gap}");
        }
        let (va, vb) = (
            signed_volume(&a),
            signed_volume(&b.translate(-offset).unwrap()),
        );
        assert!(
            (va - vb).abs() / va.abs() < 1e-6,
            "{name}: volume {va} vs {vb}"
        );
        // The same B-Rep corners. (Tessellations can start their samples around a curved face at
        // another angle, so their vertices need not match one for one.)
        let corners = |b: &Brep| -> Vec<DVec3> {
            b.solid()
                .boundaries()
                .iter()
                .flat_map(|sh| sh.vertex_iter())
                .map(|v| {
                    let p = v.point();
                    DVec3::new(p.x, p.y, p.z) + b.origin()
                })
                .collect()
        };
        let (ca, cb) = (corners(near), corners(far));
        let gap = cb
            .iter()
            .map(|&q| {
                ca.iter()
                    .map(|&p| (q - offset - p).abs().max_element())
                    .fold(f64::INFINITY, f64::min)
            })
            .fold(0.0, f64::max);
        assert!(gap < 1e-6, "{name}: corners differ by {gap}");
    }

    #[test]
    fn b_rep_solids_at_survey_coordinates_match_the_same_solids_at_the_origin() {
        // Each solid is centered on the origin, so far out it is built around the offset itself
        // and truck sees the same local coordinates. (truck's tessellation shifts with small
        // moves even at the origin: a sphere moved by 0.5 meshes with another vertex count.)
        let ring = Polyline::polygon(DVec3::ZERO, 1.0, 6).unwrap();
        let axis = DVec3::new(-3.0, 0.0, 0.0);
        let square = |c: DVec3, half: f64| {
            Polyline::new(
                vec![
                    c + DVec3::new(-half, -half, 0.0),
                    c + DVec3::new(half, -half, 0.0),
                    c + DVec3::new(half, half, 0.0),
                    c + DVec3::new(-half, half, 0.0),
                ],
                true,
            )
            .unwrap()
        };
        // Site and survey coordinates in metres or millimetres, and one a long way further out.
        for offset in [
            DVec3::new(5.0e6, 3.0e6, 0.0),
            DVec3::new(1.0e7, -2.0e7, 120.0),
            DVec3::new(-4.0e9, 7.0e8, 0.0),
        ] {
            let at = |p: DVec3| p + offset;
            let mv = |c: &Polyline| c.translate(offset).unwrap();
            let cases: Vec<(&str, Brep, Brep)> = vec![
                (
                    "revolve",
                    Brep::revolve_curve(&ring, axis, DVec3::Y, 360.0).unwrap(),
                    Brep::revolve_curve(&mv(&ring), at(axis), DVec3::Y, 360.0).unwrap(),
                ),
                (
                    "partial revolve, axis point given far along the axis",
                    Brep::revolve_curve(&ring, axis, DVec3::Y, 90.0).unwrap(),
                    Brep::revolve_curve(
                        &mv(&ring),
                        at(axis) + DVec3::new(0.0, 1e300, 0.0),
                        DVec3::Y,
                        90.0,
                    )
                    .unwrap(),
                ),
                (
                    "box",
                    Brep::box_centered(DVec3::ZERO, DVec3::new(2.0, 3.0, 4.0)).unwrap(),
                    Brep::box_centered(at(DVec3::ZERO), DVec3::new(2.0, 3.0, 4.0)).unwrap(),
                ),
                (
                    "cylinder",
                    Brep::cylinder(DVec3::ZERO, 2.0, 5.0).unwrap(),
                    Brep::cylinder(at(DVec3::ZERO), 2.0, 5.0).unwrap(),
                ),
                (
                    "sphere",
                    Brep::sphere(DVec3::ZERO, 1.5).unwrap(),
                    Brep::sphere(at(DVec3::ZERO), 1.5).unwrap(),
                ),
                (
                    "extrude",
                    Brep::extrude_curve(&ring, DVec3::new(0.0, 0.0, 2.0)).unwrap(),
                    Brep::extrude_curve(&mv(&ring), DVec3::new(0.0, 0.0, 2.0)).unwrap(),
                ),
                (
                    "extrude with holes",
                    Brep::extrude_curve_with_holes(
                        &square(DVec3::ZERO, 4.0),
                        &[square(DVec3::ZERO, 1.0)],
                        DVec3::Z,
                    )
                    .unwrap(),
                    Brep::extrude_curve_with_holes(
                        &mv(&square(DVec3::ZERO, 4.0)),
                        &[mv(&square(DVec3::ZERO, 1.0))],
                        DVec3::Z,
                    )
                    .unwrap(),
                ),
                (
                    "loft",
                    Brep::loft_curves(&[
                        square(DVec3::new(0.0, 0.0, -1.5), 2.0),
                        square(DVec3::new(0.0, 0.0, 1.5), 1.0),
                    ])
                    .unwrap(),
                    Brep::loft_curves(&[
                        mv(&square(DVec3::new(0.0, 0.0, -1.5), 2.0)),
                        mv(&square(DVec3::new(0.0, 0.0, 1.5), 1.0)),
                    ])
                    .unwrap(),
                ),
            ];
            for (name, near, far) in &cases {
                assert_same_shape(name, near, far, offset);
            }

            // Moves, and booleans between solids built far out.
            let block = Brep::box_centered(DVec3::ZERO, DVec3::new(6.0, 4.0, 2.0)).unwrap();
            let far_block = Brep::box_centered(at(DVec3::ZERO), DVec3::new(6.0, 4.0, 2.0)).unwrap();
            let pin = Brep::cylinder(DVec3::new(0.0, 0.0, -1.5), 1.0, 3.0).unwrap();
            let far_pin = Brep::cylinder(at(DVec3::new(0.0, 0.0, -1.5)), 1.0, 3.0).unwrap();
            let pivot = DVec3::new(2.0, 2.0, 0.0);
            let mut moved = vec![
                (
                    "translate",
                    block.translate(DVec3::new(10.0, 0.0, 0.0)).unwrap(),
                    far_block.translate(DVec3::new(10.0, 0.0, 0.0)).unwrap(),
                ),
                (
                    "rotate",
                    block.rotate_axis(pivot, DVec3::Z, 30.0).unwrap(),
                    far_block.rotate_axis(at(pivot), DVec3::Z, 30.0).unwrap(),
                ),
                (
                    "scale",
                    block.scale_about(pivot, DVec3::new(2.0, 1.0, 0.5)).unwrap(),
                    far_block
                        .scale_about(at(pivot), DVec3::new(2.0, 1.0, 0.5))
                        .unwrap(),
                ),
            ];
            // Booleans are slow in a debug build, so they run at the first offset only.
            if offset.x == 5.0e6 {
                moved.extend([
                    (
                        "difference",
                        block.difference(&pin, 0.01).unwrap(),
                        far_block.difference(&far_pin, 0.01).unwrap(),
                    ),
                    (
                        "union with a solid moved out from the origin",
                        block.union(&pin, 0.01).unwrap(),
                        far_block
                            .union(&pin.translate(offset).unwrap(), 0.01)
                            .unwrap(),
                    ),
                ]);
            }
            for (name, near, far) in &moved {
                assert_same_shape(name, near, far, offset);
            }

            // Moving a far solid back to the origin gives the solid built there.
            let back = far_block.translate(-offset).unwrap();
            assert_eq!(back.origin(), DVec3::ZERO);
            assert_same_shape("moved back", &block, &back, DVec3::ZERO);

            // STEP export writes the far solid where it is.
            let mut step = Vec::new();
            write_step(&[&far_block], &mut step).unwrap();
            let text = String::from_utf8(step).unwrap();
            let corner = format!("{}", offset.x - 3.0);
            assert!(text.contains(&corner), "{corner} not in the STEP file");
            assert!(
                !text.contains("(-3.,") && !text.contains("(-3.0,"),
                "the STEP file has local points"
            );
        }

        // The largest solids still build, wherever they are.
        let big_ring = Polyline::polygon(DVec3::new(9e5, 0.0, 0.0), 1e3, 6).unwrap();
        let big = Brep::revolve_curve(&big_ring, DVec3::ZERO, DVec3::Y, 360.0).unwrap();
        assert_eq!(big.stats().face_count, 18);
        Brep::box_centered(DVec3::new(-4e7, 3e6, 0.0), DVec3::splat(2e6)).unwrap();
        Brep::box_centered(DVec3::new(9e14, 0.0, 0.0), DVec3::ONE).unwrap();
    }

    fn assert_valid_brep_result(label: &str, brep: &Brep, min_vol: f64, max_vol: f64) {
        let stats = brep.stats();
        assert!(stats.shell_count >= 1, "{label}: expected >= 1 shell, got {:?}", stats);
        assert!(stats.face_count >= 4, "{label}: too few faces {:?}", stats);

        let auto_mesh = brep.to_mesh_auto().unwrap();
        let astats = auto_mesh.stats();
        assert!(astats.is_watertight, "{label}: auto tessellation is not watertight: {astats:?}");
        let vol = signed_volume(&auto_mesh);
        assert!(
            vol > min_vol && vol < max_vol,
            "{label}: unexpected volume {vol} (expected in ({min_vol}, {max_vol}))"
        );

        let mut step = Vec::new();
        write_step(&[brep], &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        if stats.shell_count == 1 {
            assert!(text.contains("MANIFOLD_SOLID_BREP"), "{label}: missing MANIFOLD_SOLID_BREP");
        } else {
            assert!(
                text.contains("MANIFOLD_SOLID_BREP") || text.contains("BREP_WITH_VOIDS"),
                "{label}: missing solid STEP entity"
            );
        }
        assert!(!text.contains("INTERSECTION_CURVE"), "{label}: unpromoted INTERSECTION_CURVE left in STEP");
        assert_step_ids_consistent(&text);
    }

    #[test]
    fn brep_sphere_union_box_produces_watertight_step_solid() {
        let sphere = Brep::sphere(DVec3::ZERO, 2.0).unwrap();
        let centered_box = Brep::box_centered(DVec3::ZERO, DVec3::new(3.0, 3.0, 3.0)).unwrap();
        let offset_box = Brep::box_centered(DVec3::new(1.5, 0.5, 0.25), DVec3::new(2.5, 2.5, 2.5)).unwrap();

        let v_sph = 4.0 / 3.0 * std::f64::consts::PI * 8.0;
        let u_centered = sphere.union(&centered_box, 0.01).unwrap();
        assert_valid_brep_result("sphere U centered_box", &u_centered, v_sph, v_sph + 27.0);

        let u_offset = sphere.union(&offset_box, 0.01).unwrap();
        assert_valid_brep_result("sphere U offset_box", &u_offset, v_sph, v_sph + 15.625);
    }

    #[test]
    fn brep_sphere_union_cylinder_centered_and_offset_both_work() {
        let sphere = Brep::sphere(DVec3::ZERO, 2.0).unwrap();
        let cyl_centered = Brep::cylinder(DVec3::new(0.0, 0.0, -3.0), 0.9, 6.0).unwrap();
        let cyl_offset = Brep::cylinder(DVec3::new(0.8, 0.3, -3.0), 0.7, 6.0).unwrap();
        let cyl_side = Brep::cylinder(DVec3::ZERO, 0.8, 6.0)
            .unwrap()
            .translate(DVec3::new(0.0, 0.0, -3.0))
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::Y, 90.0)
            .unwrap();

        let v_sph = 4.0 / 3.0 * std::f64::consts::PI * 8.0;

        let u_cen = sphere.union(&cyl_centered, 0.01).unwrap();
        let v_cyl_c = std::f64::consts::PI * 0.81 * 6.0;
        assert_valid_brep_result("sphere U cyl_centered", &u_cen, v_sph, v_sph + v_cyl_c);

        let u_off = sphere.union(&cyl_offset, 0.01).unwrap();
        let v_cyl_o = std::f64::consts::PI * 0.49 * 6.0;
        assert_valid_brep_result("sphere U cyl_offset", &u_off, v_sph, v_sph + v_cyl_o);

        let u_side = sphere.union(&cyl_side, 0.01).unwrap();
        let v_cyl_s = std::f64::consts::PI * 0.64 * 6.0;
        assert_valid_brep_result("sphere U cyl_side", &u_side, v_sph, v_sph + v_cyl_s);
    }

    #[test]
    fn brep_sphere_difference_and_intersection_work() {
        let sphere = Brep::sphere(DVec3::ZERO, 2.0).unwrap();
        let cyl = Brep::cylinder(DVec3::new(0.25, 0.15, -3.0), 0.75, 6.0).unwrap();
        let cutter_box = Brep::box_centered(DVec3::new(0.6, 0.0, 0.0), DVec3::new(2.4, 2.4, 2.4)).unwrap();

        let v_sph = 4.0 / 3.0 * std::f64::consts::PI * 8.0;
        let drilled = sphere.difference(&cyl, 0.01).unwrap();
        assert_valid_brep_result("sphere \\ cyl", &drilled, v_sph * 0.5, v_sph);

        let clipped = sphere.intersection(&cutter_box, 0.01).unwrap();
        assert_valid_brep_result("sphere ∩ box", &clipped, 1.0, 2.4_f64.powi(3));
    }

    #[test]
    fn brep_chained_curved_unions_and_three_strut_joint_succeed() {
        let c0 = Brep::cylinder(DVec3::new(0.0, 0.0, -3.0), 1.2, 6.0).unwrap();
        let c1 = Brep::cylinder(DVec3::new(0.0, 0.0, -3.0), 1.0, 6.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::Y, 90.0)
            .unwrap()
            .translate(DVec3::new(0.0, 0.15, 0.3))
            .unwrap();
        let c2 = Brep::cylinder(DVec3::new(0.0, 0.0, -3.0), 0.85, 6.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::X, 90.0)
            .unwrap()
            .translate(DVec3::new(0.2, 0.0, -0.4))
            .unwrap();

        let c01 = c0.union(&c1, 0.01).unwrap();
        let c012 = c01.union(&c2, 0.01).unwrap();
        assert_valid_brep_result("((c0 U c1) U c2)", &c012, 20.0, 65.0);

        let strut_x = Brep::cylinder(DVec3::new(0.0, 0.0, 0.0), 1.2, 4.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::Y, 90.0)
            .unwrap();
        let strut_y = Brep::cylinder(DVec3::new(0.0, 0.0, 0.0), 1.2, 4.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::X, -90.0)
            .unwrap();
        let strut_z = Brep::cylinder(DVec3::new(0.0, 0.0, 0.0), 1.2, 4.0).unwrap();
        let hub = Brep::sphere(DVec3::ZERO, 1.6).unwrap();

        let hub_x = hub.union(&strut_x, 0.01).unwrap();
        assert_valid_brep_result("hub U strut_x", &hub_x, 15.0, 50.0);
        let joint = hub_x
            .union(&strut_y, 0.01)
            .unwrap()
            .union(&strut_z, 0.01)
            .unwrap();
        assert_valid_brep_result("hub U strut_x U strut_y U strut_z", &joint, 40.0, 90.0);

        let p0 = Polyline::new(vec![DVec3::ZERO, DVec3::new(4.0, 0.0, 0.0)], false).unwrap();
        let p1 = Polyline::new(vec![DVec3::ZERO, DVec3::new(0.0, 4.0, 0.0)], false).unwrap();
        let p2 = Polyline::new(vec![DVec3::ZERO, DVec3::new(0.0, 0.0, 4.0)], false).unwrap();
        let net = Brep::pipe_network(&[p0, p1, p2], 1.2, 1.8).unwrap();
        let refs: Vec<&Brep> = net.iter().collect();
        let merged = Brep::union_all(&refs, 0.01).unwrap();
        assert_eq!(merged.len(), 1);
        assert_valid_brep_result("pipe_network union_all", &merged[0], 60.0, 130.0);

        let t0 = Brep::cylinder(DVec3::ZERO, 1.2, 4.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::Y, 90.0)
            .unwrap();
        let t1 = Brep::cylinder(DVec3::ZERO, 1.2, 4.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::X, -65.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::Z, 120.0)
            .unwrap();
        let t2 = Brep::cylinder(DVec3::ZERO, 1.2, 4.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::X, -65.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::Z, 240.0)
            .unwrap();
        let tripod = hub
            .union(&t0, 0.01)
            .unwrap()
            .union(&t1, 0.01)
            .unwrap()
            .union(&t2, 0.01)
            .unwrap();
        assert_valid_brep_result("3-strut tripod (node_r=1.6, strut_r=1.2)", &tripod, 40.0, 90.0);
    }

    #[test]
    fn brep_disjoint_booleans_are_panic_free_and_valid() {
        let s = Brep::sphere(DVec3::ZERO, 1.0).unwrap();
        let far_box = Brep::box_centered(DVec3::new(5.0, 0.0, 0.0), DVec3::splat(2.0)).unwrap();

        let u = s.union(&far_box, 0.01).unwrap();
        assert_eq!(u.stats().shell_count, 2);
        let v_expected = 4.0 / 3.0 * std::f64::consts::PI + 8.0;
        assert_valid_brep_result("disjoint union", &u, v_expected - 0.5, v_expected + 0.5);

        let d = s.difference(&far_box, 0.01).unwrap();
        assert_eq!(d.stats(), s.stats());

        let i_err = s.intersection(&far_box, 0.01).unwrap_err().to_string();
        assert!(i_err.contains("disjoint") || i_err.contains("empty"), "got {i_err}");

        let s2 = Brep::sphere(DVec3::new(1.5, 1.5, 0.0), 1.0).unwrap();
        let u2 = s.union(&s2, 0.01).unwrap();
        assert_eq!(u2.stats().shell_count, 2);
        let d2 = s.difference(&s2, 0.01).unwrap();
        assert_eq!(d2.stats(), s.stats());
        assert!(s.intersection(&s2, 0.01).is_err());

        let inner = Brep::box_centered(DVec3::ZERO, DVec3::splat(1.0)).unwrap();
        let big = Brep::sphere(DVec3::ZERO, 2.0).unwrap();
        let v_big_auto = signed_volume(&big.to_mesh_auto().unwrap());
        let v_big_01 = signed_volume(&big.to_mesh(0.01).unwrap());
        let hollow = big.difference(&inner, 0.01).unwrap();
        assert_eq!(hollow.stats().shell_count, 2);
        assert_valid_brep_result("nested sphere \\ box hollow", &hollow, v_big_auto - 1.05, v_big_auto - 0.95);
        let v_hollow_01 = signed_volume(&hollow.to_mesh(0.01).unwrap());
        let v_analytic = 4.0 / 3.0 * std::f64::consts::PI * 8.0 - 1.0;
        assert!(
            (v_hollow_01 - (v_big_01 - 1.0)).abs() < 1e-6,
            "hollow at 0.01 should subtract exact unit cube: hollow={v_hollow_01}, big-1={}",
            v_big_01 - 1.0
        );
        assert!(
            (v_hollow_01 - v_analytic).abs() < 0.01 * v_analytic,
            "hollow volume {v_hollow_01} differs too much from analytic {v_analytic}"
        );
        let kept_big = big.union(&inner, 0.01).unwrap();
        assert_eq!(kept_big.stats().shell_count, 1);
        assert_valid_brep_result("nested sphere U box", &kept_big, v_big_auto - 0.05, v_big_auto + 0.05);
        let kept_inner = big.intersection(&inner, 0.01).unwrap();
        assert_valid_brep_result("nested sphere ∩ box", &kept_inner, 0.99, 1.01);
        assert!(inner.difference(&big, 0.01).is_err());
    }

    #[test]
    fn brep_union_all_clusters_disjoint_and_overlapping_deterministically() {
        assert!(Brep::union_all(&[], 0.01).is_err());

        let b0 = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(2.0, 2.0, 2.0)).unwrap();
        let b1 = Brep::box_centered(DVec3::new(1.2, 0.1, 1.05), DVec3::new(2.0, 1.6, 1.7)).unwrap();
        let b2 = Brep::box_centered(DVec3::new(2.4, -0.1, 0.95), DVec3::new(2.0, 1.8, 2.1)).unwrap();
        let b3 = Brep::box_centered(DVec3::new(3.6, 0.15, 1.02), DVec3::new(2.0, 1.4, 1.6)).unwrap();
        let d0 = Brep::box_centered(DVec3::new(0.0, 10.0, 1.0), DVec3::splat(2.0)).unwrap();
        let d1 = Brep::box_centered(DVec3::new(0.0, 20.0, 1.0), DVec3::splat(2.0)).unwrap();

        let mixed = Brep::union_all(&[&b0, &d0, &b1, &b2, &d1, &b3], 0.01).unwrap();
        assert_eq!(mixed.len(), 3);
        let v_single = |b: &Brep| signed_volume(&b.to_mesh(0.05).unwrap());
        let expected_cluster1 = signed_volume(
            &b0.union(&b1, 0.01)
                .unwrap()
                .union(&b2, 0.01)
                .unwrap()
                .union(&b3, 0.01)
                .unwrap()
                .to_mesh(0.05)
                .unwrap(),
        );
        let total_vol: f64 = mixed.iter().map(v_single).sum();
        assert!(
            (total_vol - (expected_cluster1 + 16.0)).abs() < 1e-6,
            "got {total_vol}, expected {}",
            expected_cluster1 + 16.0
        );
        for (i, b) in mixed.iter().enumerate() {
            assert!(b.to_mesh(0.05).unwrap().stats().is_watertight, "cluster {i}");
        }

        let d0b = Brep::box_centered(DVec3::new(1.1, 10.1, 1.05), DVec3::new(2.0, 1.6, 1.7)).unwrap();
        let expected_cluster2 = signed_volume(&d0.union(&d0b, 0.01).unwrap().to_mesh(0.05).unwrap());
        let two_clusters = Brep::union_all(&[&b0, &d0, &b1, &d0b, &b2, &b3], 0.01).unwrap();
        assert_eq!(two_clusters.len(), 2);
        let two_vol: f64 = two_clusters.iter().map(v_single).sum();
        assert!(
            (two_vol - (expected_cluster1 + expected_cluster2)).abs() < 1e-6,
            "got {two_vol}, expected {}",
            expected_cluster1 + expected_cluster2
        );

        let s = Brep::sphere(DVec3::ZERO, 1.8).unwrap();
        let c = Brep::cylinder(DVec3::new(0.0, 0.0, -2.5), 1.0, 5.0).unwrap();
        let bx = Brep::box_centered(DVec3::new(0.8, 0.0, 0.0), DVec3::new(2.0, 2.0, 2.0)).unwrap();
        let curved1 = Brep::union_all(&[&s, &c, &bx], 0.01).unwrap();
        let curved2 = Brep::union_all(&[&s, &c, &bx], 0.01).unwrap();
        assert_eq!(curved1.len(), 1);
        assert_valid_brep_result("union_all curved cluster", &curved1[0], 20.0, 60.0);
        assert_eq!(step_without_timestamp(&curved1[0]), step_without_timestamp(&curved2[0]));
    }

    #[test]
    fn space_truss_dish_pipe_union_all_never_panics() {
        let frame = crate::space_truss_dish(crate::SpaceTrussSpec {
            bays_x: 2,
            bays_y: 2,
            top_size_x: 4.0,
            top_size_y: 4.0,
            bottom_size_x: 2.0,
            bottom_size_y: 2.0,
            height: 3.4,
            floor_z: 0.75,
        })
        .unwrap();
        let mut all_curves = frame.chords;
        all_curves.extend(frame.webs);
        let pipes = Brep::pipe_network(&all_curves, 0.11, 0.16).unwrap();
        let refs: Vec<&Brep> = pipes.iter().collect();
        match Brep::union_all(&refs, 0.01) {
            Ok(merged) => {
                assert_eq!(merged.len(), 1);
                assert_valid_brep_result("space_truss_dish pipe union_all", &merged[0], 0.1, 20.0);
            }
            Err(CoreError::InvalidParameter(msg)) => {
                assert!(!msg.is_empty());
            }
            Err(other) => panic!("unexpected error variant: {other:?}"),
        }
    }

    #[test]
    fn containment_respects_inverted_face_orientations_for_ext_neg_and_hollow_voids() {
        let rect = square(0.0, 0.0, 5.0, 0.0);
        let ext_neg = Brep::extrude_curve(&rect, DVec3::new(0.0, 0.0, -10.0)).unwrap();
        let inner_box = Brep::box_centered(DVec3::new(0.0, 0.0, -5.0), DVec3::splat(2.0)).unwrap();

        let ext_union = ext_neg.union(&inner_box, 0.01).unwrap();
        assert_eq!(ext_union.stats().shell_count, 1);
        assert_valid_brep_result("ext_neg U inner_box", &ext_union, 999.0, 1001.0);

        let ext_diff = ext_neg.difference(&inner_box, 0.01).unwrap();
        assert_eq!(ext_diff.stats().shell_count, 2);
        assert_valid_brep_result("ext_neg \\ inner_box", &ext_diff, 991.0, 993.0);

        let ext_inter = ext_neg.intersection(&inner_box, 0.01).unwrap();
        assert_eq!(ext_inter.stats().shell_count, 1);
        assert_valid_brep_result("ext_neg ∩ inner_box", &ext_inter, 7.9, 8.1);

        let sphere = Brep::sphere(DVec3::ZERO, 2.0).unwrap();
        let cavity_cutter = Brep::box_centered(DVec3::ZERO, DVec3::splat(1.0)).unwrap();
        let hollow = sphere.difference(&cavity_cutter, 0.01).unwrap();
        assert_eq!(hollow.stats().shell_count, 2);
        let hollow_vol = signed_volume(&hollow.to_mesh(0.05).unwrap());

        let inside_void = Brep::box_centered(DVec3::ZERO, DVec3::splat(0.5)).unwrap();

        let void_union = hollow.union(&inside_void, 0.01).unwrap();
        assert_eq!(void_union.stats().shell_count, 3);
        let void_union_vol = signed_volume(&void_union.to_mesh(0.05).unwrap());
        assert!(
            (void_union_vol - (hollow_vol + 0.125)).abs() < 1e-4,
            "got {void_union_vol}, expected {}",
            hollow_vol + 0.125
        );

        assert!(hollow.intersection(&inside_void, 0.01).is_err());

        let void_diff = hollow.difference(&inside_void, 0.01).unwrap();
        assert_eq!(void_diff.stats().shell_count, 2);
        let void_diff_vol = signed_volume(&void_diff.to_mesh(0.05).unwrap());
        assert!(
            (void_diff_vol - hollow_vol).abs() < 1e-4,
            "got {void_diff_vol}, expected {hollow_vol}"
        );
    }

    #[test]
    fn brep_pipe_union_all_merges_six_strut() {
        let dirs = [
            DVec3::X,
            -DVec3::X,
            DVec3::Y,
            -DVec3::Y,
            DVec3::Z,
            -DVec3::Z,
        ];
        let six_curves: Vec<Polyline> = dirs
            .into_iter()
            .map(|d| Polyline::new(vec![DVec3::ZERO, d * 3.0], false).unwrap())
            .collect();
        let six_pipes = Brep::pipe_network(&six_curves, 0.6, 0.9).unwrap();
        let six_refs: Vec<&Brep> = six_pipes.iter().collect();
        let six_merged = Brep::union_all(&six_refs, 0.01).unwrap();
        assert_eq!(six_merged.len(), 1);
        assert_eq!(six_merged[0].stats().shell_count, 1);
        assert_valid_brep_result("6-strut joint", &six_merged[0], 10.0, 40.0);
    }

    #[test]
    fn brep_pipe_union_all_merges_pyramid() {
        let apex = DVec3::new(0.0, 0.0, 2.5);
        let pyramid_curves = vec![
            Polyline::new(vec![apex, DVec3::new(-2.0, -2.0, 0.0)], false).unwrap(),
            Polyline::new(vec![apex, DVec3::new(2.0, -2.0, 0.0)], false).unwrap(),
            Polyline::new(vec![apex, DVec3::new(2.0, 2.0, 0.0)], false).unwrap(),
            Polyline::new(vec![apex, DVec3::new(-2.0, 2.0, 0.0)], false).unwrap(),
        ];
        let pyr_pipes = Brep::pipe_network(&pyramid_curves, 0.4, 0.7).unwrap();
        let pyr_refs: Vec<&Brep> = pyr_pipes.iter().collect();
        let pyr_merged = Brep::union_all(&pyr_refs, 0.01).unwrap();
        assert_eq!(pyr_merged.len(), 1);
        assert_eq!(pyr_merged[0].stats().shell_count, 1);
        assert_valid_brep_result("4-strut pyramid joint", &pyr_merged[0], 2.0, 15.0);
    }

    #[test]
    fn brep_pipe_union_all_merges_bent_polyline() {
        let bent = Polyline::new(
            vec![
                DVec3::ZERO,
                DVec3::new(3.0, 0.0, 0.0),
                DVec3::new(5.0, 2.0, 1.0),
            ],
            false,
        )
        .unwrap();
        let bent_pipes = Brep::pipe_network(&[bent], 0.3, 0.45).unwrap();
        let bent_refs: Vec<&Brep> = bent_pipes.iter().collect();
        let bent_merged = Brep::union_all(&bent_refs, 0.01).unwrap();
        assert_eq!(bent_merged.len(), 1);
        assert_eq!(bent_merged[0].stats().shell_count, 1);
        assert_valid_brep_result("bent polyline pipe", &bent_merged[0], 0.5, 5.0);
    }

    #[test]
    fn brep_union_all_keeps_disjoint_boxes_separate_at_survey_1e14() {
        let b0 = Brep::box_centered(DVec3::new(1e14, 0.0, 0.0), DVec3::splat(0.99)).unwrap();
        let b1 = Brep::box_centered(DVec3::new(1e14 + 1.0, 0.1, 0.1), DVec3::splat(0.99)).unwrap();
        let merged = Brep::union_all(&[&b0, &b1], 0.002).unwrap();
        assert_eq!(merged.len(), 2);
    }

    #[test]
    fn small_scale_sphere_union_box_succeeds() {
        let s = Brep::sphere(DVec3::ZERO, 0.01).unwrap();
        let b = Brep::box_centered(DVec3::new(0.008, 0.0, 0.0), DVec3::splat(0.015)).unwrap();
        let u = s.union(&b, 0.001).unwrap();
        assert_eq!(u.stats().shell_count, 1);
        let mesh = u.to_mesh(0.0005).unwrap();
        assert!(mesh.stats().is_watertight);
        let vol = signed_volume(&mesh);
        let v_sph = 4.0 / 3.0 * std::f64::consts::PI * 0.01_f64.powi(3);
        let v_box = 0.015_f64.powi(3);
        assert!(vol > v_sph && vol < v_sph + v_box, "unexpected vol {vol}");
    }

    fn count_curve_kinds(brep: &Brep) -> (usize, usize, usize, usize) {
        let mut seen = std::collections::HashSet::new();
        let (mut lines, mut bsp, mut nurbs, mut ic) = (0, 0, 0, 0);
        for e in brep.solid().edge_iter() {
            if !seen.insert(e.id()) {
                continue;
            }
            match e.curve() {
                Curve::Line(_) => lines += 1,
                Curve::BSplineCurve(_) => bsp += 1,
                Curve::NurbsCurve(_) => nurbs += 1,
                Curve::IntersectionCurve(_) => ic += 1,
            }
        }
        (lines, bsp, nurbs, ic)
    }

    #[test]
    fn cone_sections_are_exact_conics() {
        // A frustum (radius 1 at z = 0 to 0.4 at z = 2) cut square and at a slant, and joined to
        // a cylinder and a sphere on its axis: every new edge is a circle or an ellipse, written
        // as an exact rational conic rather than a fitted curve.
        let pi = std::f64::consts::PI;
        let frustum = Brep::revolve_curve(
            &in_xz(&[[0.0, 0.0], [1.0, 0.0], [0.4, 2.0], [0.0, 2.0]], true),
            DVec3::ZERO,
            DVec3::Z,
            360.0,
        )
        .unwrap();
        let lid = Brep::box_centered(DVec3::new(0.0, 0.0, 2.2), DVec3::new(4.0, 4.0, 2.0)).unwrap();
        let slanted_lid = lid
            .rotate_axis(DVec3::new(0.0, 0.0, 1.2), DVec3::X, 20.0)
            .unwrap();
        let post = Brep::cylinder(DVec3::new(0.0, 0.0, 1.0), 0.6, 2.0).unwrap();
        let ball = Brep::sphere(DVec3::new(0.0, 0.0, 2.0), 0.7).unwrap();
        let plate =
            Brep::box_centered(DVec3::new(0.0, 0.0, 0.5), DVec3::new(4.0, 4.0, 1.0)).unwrap();
        let countersink = Brep::revolve_curve(
            &in_xz(
                &[
                    [0.0, -1.0],
                    [0.3, -1.0],
                    [0.3, 0.7],
                    [0.8, 1.2],
                    [0.8, 2.0],
                    [0.0, 2.0],
                ],
                true,
            ),
            DVec3::ZERO,
            DVec3::Z,
            360.0,
        )
        .unwrap();
        // Volumes of the solids of revolution, from the radius at each height.
        let cut_frustum = pi * 1.2 / 3.0 * (1.0 + 0.64 * 0.64 + 0.64);
        let post_in_frustum = pi * 0.36 / 3.0 + pi * (0.6_f64.powi(3) - 0.4_f64.powi(3)) / 0.9;
        let frustum_and_post = pi * 2.0 / 3.0 * 1.56 + pi * 0.36 * 2.0 - post_in_frustum;
        // The hole is a 0.3 radius bore up to z = 0.7, then widens to 0.6 at the plate's top.
        let plate_with_hole = 16.0 - pi * (0.09 * 0.7 + 0.1 * (0.09 + 0.18 + 0.36));
        for (label, result, want) in [
            (
                "square cut",
                frustum.difference(&lid, 0.01),
                Some(cut_frustum),
            ),
            ("slanted cut", frustum.difference(&slanted_lid, 0.01), None),
            (
                "with a post",
                frustum.union(&post, 0.01),
                Some(frustum_and_post),
            ),
            ("with a ball", frustum.union(&ball, 0.01), None),
            (
                "countersunk plate",
                plate.difference(&countersink, 0.01),
                Some(plate_with_hole),
            ),
        ] {
            let result = result.unwrap_or_else(|e| panic!("{label}: {e}"));
            let (_, bsp, nurbs, ic) = count_curve_kinds(&result);
            assert_eq!((bsp, ic), (0, 0), "{label}: expected no fitted curves");
            assert!(nurbs > 0, "{label}: expected conic edges");
            let mesh = result.to_mesh(0.002).unwrap();
            assert!(mesh.stats().is_watertight, "{label}");
            if let Some(want) = want {
                let got = signed_volume(&mesh);
                assert!(
                    (got - want).abs() < 0.01 * want,
                    "{label}: volume {got}, want {want}"
                );
            }
        }
    }

    #[test]
    fn crossing_equal_pipes_meet_in_exact_ellipses() {
        // Two radius-1 pipes whose axes cross at right angles meet in two ellipses that cross at
        // the points where the pipes touch, so every edge turns a corner there. Each edge is an
        // exact arc of one ellipse joined to an arc of the other, never a curve fitted through
        // the corner (which OpenCascade rejects).
        let pi = std::f64::consts::PI;
        let upright = Brep::cylinder(DVec3::new(0.0, 0.0, -2.0), 1.0, 4.0).unwrap();
        let level = upright.rotate_axis(DVec3::ZERO, DVec3::Y, 90.0).unwrap();
        let turned = level.rotate_axis(DVec3::ZERO, DVec3::Z, 10.0).unwrap();
        // Volume shared by the pipes (a Steinmetz solid) is 16/3.
        let shared = 16.0 / 3.0;
        for (label, result, want) in [
            ("union", upright.union(&level, 0.01), 8.0 * pi - shared),
            (
                "turned union",
                upright.union(&turned, 0.01),
                8.0 * pi - shared,
            ),
            (
                "difference",
                upright.difference(&level, 0.01),
                4.0 * pi - shared,
            ),
            ("intersection", upright.intersection(&level, 0.01), shared),
        ] {
            let result = result.unwrap_or_else(|e| panic!("{label}: {e}"));
            let (_, bsp, nurbs, ic) = count_curve_kinds(&result);
            assert_eq!((bsp, ic), (0, 0), "{label}: expected no fitted curves");
            assert!(nurbs > 0, "{label}: expected conic edges");
            for tolerance in [0.005, 0.002] {
                let mesh = result.to_mesh(tolerance).unwrap();
                assert!(mesh.stats().is_watertight, "{label} at {tolerance}");
                let got = signed_volume(&mesh);
                assert!(
                    (got - want).abs() < 0.01 * want,
                    "{label}: volume {got}, want {want}"
                );
            }
        }
    }

    #[test]
    fn analytic_plane_sphere_produces_exact_nurbs_circle_arcs() {
        let sphere = Brep::sphere(DVec3::ZERO, 2.0).unwrap();
        let cutter = Brep::box_centered(DVec3::new(1.5, 0.0, 0.0), DVec3::new(2.5, 2.5, 2.5)).unwrap();

        for (label, res, min_v, max_v) in [
            ("sphere U box", sphere.union(&cutter, 0.01).unwrap(), 30.0, 50.0),
            ("sphere \\ box", sphere.difference(&cutter, 0.01).unwrap(), 10.0, 35.0),
        ] {
            assert_valid_brep_result(label, &res, min_v, max_v);
            let (_, bsp, nurbs, ic) = count_curve_kinds(&res);
            assert_eq!(ic, 0, "{label}: expected 0 intersection curves");
            assert_eq!(bsp, 0, "{label}: expected 0 BSplineCurve fallbacks");
            assert!(nurbs > 0, "{label}: expected NurbsCurve circular arcs");
            for e in res.solid().edge_iter() {
                if let Curve::NurbsCurve(nc) = e.curve() {
                    assert_eq!(nc.degree(), 2, "{label}: expected degree-2 rational conic");
                    let (t0, t1) = nc.range_tuple();
                    let p = nc.subs((t0 + t1) * 0.5);
                    let r = DVec3::new(p.x, p.y, p.z).length();
                    assert!((r - 2.0).abs() < 1e-6, "{label}: curve drifted off sphere: r={r}");
                }
            }
        }
    }

    #[test]
    fn analytic_oblique_plane_cylinder_produces_exact_nurbs_ellipses() {
        let cyl = Brep::cylinder(DVec3::new(0.0, 0.0, -3.0), 1.1, 6.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::Y, 35.0)
            .unwrap();
        let slab = Brep::box_centered(DVec3::ZERO, DVec3::new(6.0, 6.0, 2.0)).unwrap();

        let clipped = cyl.intersection(&slab, 0.01).unwrap();
        assert_valid_brep_result("oblique cyl ∩ slab", &clipped, 5.0, 15.0);
        let (_, bsp, nurbs, ic) = count_curve_kinds(&clipped);
        assert_eq!(ic, 0);
        assert_eq!(bsp, 0, "oblique plane-cylinder ellipse should not fall back to BSplineCurve");
        assert!(nurbs >= 6, "expected elliptical NurbsCurve arcs, got {nurbs}");

        let axis = DVec3::new(35.0_f64.to_radians().sin(), 0.0, 35.0_f64.to_radians().cos());
        let mut saw_elliptical_z1 = false;
        for e in clipped.solid().edge_iter() {
            if let Curve::NurbsCurve(nc) = e.curve() {
                assert_eq!(nc.degree(), 2);
                let (t0, t1) = nc.range_tuple();
                let p = nc.subs((t0 + t1) * 0.5);
                let dv = DVec3::new(p.x, p.y, p.z);
                let radial = (dv - axis * dv.dot(axis)).length();
                assert!((radial - 1.1).abs() < 1e-6, "off oblique cylinder: radial={radial}");
                if (dv.z - 1.0).abs() < 1e-6 || (dv.z + 1.0).abs() < 1e-6 {
                    saw_elliptical_z1 = true;
                }
            }
        }
        assert!(saw_elliptical_z1);

        let notched = slab.difference(&cyl, 0.01).unwrap();
        assert_valid_brep_result("slab \\ oblique cyl", &notched, 55.0, 72.0);
        let (_, bsp2, nurbs2, ic2) = count_curve_kinds(&notched);
        assert_eq!((bsp2, ic2), (0, 0));
        assert!(nurbs2 >= 6);

        let vert_cyl = Brep::cylinder(DVec3::ZERO, 1.5, 4.0).unwrap();
        let par_box = Brep::box_centered(DVec3::new(1.5, 0.0, 2.0), DVec3::new(2.0, 1.6, 2.0)).unwrap();
        let par_inter = vert_cyl.intersection(&par_box, 0.01).unwrap();
        assert_valid_brep_result("vert cyl ∩ parallel box", &par_inter, 1.0, 8.0);
        let (lines_p, bsp_p, nurbs_p, ic_p) = count_curve_kinds(&par_inter);
        assert_eq!((bsp_p, ic_p), (0, 0));
        assert!(lines_p >= 4, "parallel plane-cylinder cuts should promote to Line");
        assert!(nurbs_p >= 2, "perpendicular cap cuts should promote to NurbsCurve");
    }

    #[test]
    fn analytic_sphere_sphere_produces_exact_nurbs_circles() {
        let s0 = Brep::sphere(DVec3::ZERO, 2.0).unwrap();
        let c1 = DVec3::new(1.8, 0.4, 0.3);
        let s1 = Brep::sphere(c1, 1.6).unwrap();

        let cases = [
            ("sphere U sphere", s0.union(&s1, 0.01).unwrap(), 33.0, 52.0),
            ("sphere \\ sphere", s0.difference(&s1, 0.01).unwrap(), 18.0, 34.0),
            ("sphere ∩ sphere", s0.intersection(&s1, 0.01).unwrap(), 2.0, 17.0),
        ];
        for (label, res, min_v, max_v) in cases {
            assert_valid_brep_result(label, &res, min_v, max_v);
            let (_, bsp, nurbs, ic) = count_curve_kinds(&res);
            assert_eq!(ic, 0, "{label}");
            assert_eq!(bsp, 0, "{label}: expected zero BSplineCurve fallbacks");
            assert!(nurbs > 0, "{label}: expected NurbsCurve circular seams");
            for e in res.solid().edge_iter() {
                if let Curve::NurbsCurve(nc) = e.curve() {
                    assert_eq!(nc.degree(), 2);
                }
            }
        }
    }

    #[test]
    fn analytic_pipe_six_and_eight_strut_joints_produce_exact_nurbs_seams() {
        let six_dirs = [DVec3::X, -DVec3::X, DVec3::Y, -DVec3::Y, DVec3::Z, -DVec3::Z];
        let six_curves: Vec<Polyline> = six_dirs
            .into_iter()
            .map(|d| Polyline::new(vec![DVec3::ZERO, d * 3.0], false).unwrap())
            .collect();
        let six_pipes = Brep::pipe_network(&six_curves, 0.6, 0.9).unwrap();
        let six_refs: Vec<&Brep> = six_pipes.iter().collect();
        let six_merged = Brep::union_all(&six_refs, 0.01).unwrap();
        assert_eq!(six_merged.len(), 1);
        let (_, bsp6, nurbs6, ic6) = count_curve_kinds(&six_merged[0]);
        assert_eq!((bsp6, ic6), (0, 0), "6-strut joint should use exact analytic NurbsCurve seams");
        assert!(nurbs6 >= 18);

        let mut eight_curves = Vec::with_capacity(8);
        for sx in [-1.0_f64, 1.0] {
            for sy in [-1.0_f64, 1.0] {
                for sz in [-1.0_f64, 1.0] {
                    let dir = DVec3::new(sx, sy, sz).normalize();
                    eight_curves.push(Polyline::new(vec![DVec3::ZERO, dir * 2.5], false).unwrap());
                }
            }
        }
        let eight_pipes = Brep::pipe_network(&eight_curves, 0.32, 0.72).unwrap();
        let eight_refs: Vec<&Brep> = eight_pipes.iter().collect();
        let eight_merged = Brep::union_all(&eight_refs, 0.01).unwrap();
        assert_eq!(eight_merged.len(), 1);
        assert_eq!(eight_merged[0].stats().shell_count, 1);
        assert_valid_brep_result("8-strut hub joint", &eight_merged[0], 3.0, 22.0);
        let (_, bsp8, nurbs8, ic8) = count_curve_kinds(&eight_merged[0]);
        assert_eq!((bsp8, ic8), (0, 0), "8-strut joint should use exact analytic NurbsCurve seams");
        assert!(nurbs8 >= 24);
    }

    #[test]
    fn non_analytic_freeform_loft_still_works_via_marching_fallback() {
        let mut sections = Vec::with_capacity(9);
        for i in 0..=8 {
            let t = i as f64 / 8.0;
            let z = 3.0 * t;
            let twist = (24.0 * t).to_radians();
            let half = 1.5 - 0.35 * t + 0.15 * (std::f64::consts::PI * t).sin();
            let (s, c) = twist.sin_cos();
            let pts = square(0.0, 0.0, half, z)
                .points()
                .iter()
                .map(|&p| DVec3::new(p.x * c - p.y * s, p.x * s + p.y * c, p.z))
                .collect();
            sections.push(Polyline::new(pts, true).unwrap());
        }
        let twisted_loft = Brep::loft_curves(&sections).unwrap();
        let bx = Brep::box_centered(DVec3::new(1.0, 0.0, 1.5), DVec3::new(2.0, 2.0, 2.0)).unwrap();

        let merged = twisted_loft.union(&bx, 0.01).unwrap();
        assert_valid_brep_result("twisted loft U box", &merged, 12.0, 35.0);
        let (_, bsp, _, ic) = count_curve_kinds(&merged);
        assert_eq!(ic, 0);
        assert!(bsp > 0, "non-analytic twisted loft faces should fall back to BSplineCurve");
    }

    fn assert_exact_coplanar_result(label: &str, brep: &Brep, expected_shells: usize, expected_vol: f64, tol: f64) {
        assert_eq!(
            brep.stats().shell_count,
            expected_shells,
            "{label}: unexpected shell count {:?}",
            brep.stats()
        );
        let auto_tol = (expected_vol * 0.02).max(tol).max(0.1);
        assert_valid_brep_result(label, brep, expected_vol - auto_tol, expected_vol + auto_tol);
        let mesh = brep.to_mesh(0.001).unwrap();
        assert!(mesh.stats().is_watertight, "{label}: fine mesh not watertight");
        let vol = signed_volume(&mesh);
        assert!(
            (vol - expected_vol).abs() <= tol,
            "{label}: expected volume {expected_vol} +- {tol}, got {vol}"
        );
    }

    #[test]
    fn coplanar_flush_side_boxes_succeed_for_all_boolean_ops() {
        let a = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(2.0, 2.0, 2.0)).unwrap();
        let b = Brep::box_centered(DVec3::new(1.0, 0.0, 1.0), DVec3::new(2.0, 2.0, 2.0)).unwrap();

        let u = a.union(&b, 0.01).unwrap();
        assert_exact_coplanar_result("flush-side union", &u, 1, 12.0, 1e-6);

        let d = a.difference(&b, 0.01).unwrap();
        assert_exact_coplanar_result("flush-side difference", &d, 1, 4.0, 1e-6);

        let i = a.intersection(&b, 0.01).unwrap();
        assert_exact_coplanar_result("flush-side intersection", &i, 1, 4.0, 1e-6);
    }

    #[test]
    fn coplanar_stacked_flush_boxes_handle_opposite_normals() {
        let bottom = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(2.0, 2.0, 2.0)).unwrap();
        let top = Brep::box_centered(DVec3::new(0.0, 0.0, 3.0), DVec3::new(1.0, 1.0, 2.0)).unwrap();

        let u = bottom.union(&top, 0.01).unwrap();
        assert_exact_coplanar_result("stacked flush union", &u, 1, 10.0, 1e-6);

        let d = bottom.difference(&top, 0.01).unwrap();
        assert_exact_coplanar_result("stacked flush difference", &d, 1, 8.0, 1e-6);

        let i_err = bottom.intersection(&top, 0.01).unwrap_err().to_string();
        assert!(i_err.contains("empty"), "expected empty intersection error, got {i_err}");
    }

    #[test]
    fn coplanar_flush_through_hole_box_cutter_works() {
        let outer = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(4.0, 4.0, 2.0)).unwrap();
        let cutter = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(2.0, 2.0, 2.0)).unwrap();

        let d = outer.difference(&cutter, 0.01).unwrap();
        assert_exact_coplanar_result("flush box through-hole diff", &d, 1, 24.0, 1e-6);

        let u = outer.union(&cutter, 0.01).unwrap();
        assert_exact_coplanar_result("flush box through-hole union", &u, 1, 32.0, 1e-6);

        let i = outer.intersection(&cutter, 0.01).unwrap();
        assert_exact_coplanar_result("flush box through-hole inter", &i, 1, 8.0, 1e-6);
    }

    #[test]
    fn coplanar_flush_cylinder_through_hole_in_box_preserves_nurbs_circles() {
        let outer = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(4.0, 4.0, 2.0)).unwrap();
        let cyl = Brep::cylinder(DVec3::ZERO, 1.0, 2.0).unwrap();

        let d = outer.difference(&cyl, 0.01).unwrap();
        let expected_vol = 32.0 - 2.0 * std::f64::consts::PI;
        assert_exact_coplanar_result("flush cylinder through-hole diff", &d, 1, expected_vol, 0.05);
        let (_, bsp, nurbs, ic) = count_curve_kinds(&d);
        assert_eq!((bsp, ic), (0, 0));
        assert!(nurbs >= 4, "expected exact NURBS circle arcs on hole rims, got {nurbs}");

        let mut step = Vec::new();
        write_step(&[&d], &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        assert!(text.contains("RATIONAL_B_SPLINE_CURVE"));
    }

    #[test]
    fn coplanar_stacked_stepped_flush_cylinders_union_cleanly() {
        let lower = Brep::cylinder(DVec3::ZERO, 2.0, 2.0).unwrap();
        let upper = Brep::cylinder(DVec3::new(0.0, 0.0, 2.0), 1.0, 2.0).unwrap();

        let u = lower.union(&upper, 0.01).unwrap();
        let expected_vol = 10.0 * std::f64::consts::PI;
        assert_exact_coplanar_result("stacked stepped cylinders union", &u, 1, expected_vol, 0.1);
        let (_, bsp, nurbs, ic) = count_curve_kinds(&u);
        assert_eq!((bsp, ic), (0, 0));
        assert!(nurbs >= 8);

        let same_r = Brep::cylinder(DVec3::new(0.0, 0.0, 2.0), 2.0, 2.0)
            .unwrap()
            .rotate_axis(DVec3::ZERO, DVec3::Z, 45.0)
            .unwrap();
        let u_same = lower.union(&same_r, 0.01).unwrap();
        assert_exact_coplanar_result(
            "stacked equal rotated cylinders union",
            &u_same,
            1,
            16.0 * std::f64::consts::PI,
            0.15,
        );
    }

    #[test]
    fn coplanar_stacked_equal_cylinders_keep_their_shared_circle_whole() {
        // Same radius, same seam: the bottom cap of the upper cylinder lies on the lower
        // cylinder's top circle sample for sample. The shared circle must not be split
        // at every sample point.
        let lower = Brep::cylinder(DVec3::ZERO, 1.0, 2.0).unwrap();
        for angle_deg in [0.0, 17.0, 45.0] {
            let upper = Brep::cylinder(DVec3::new(0.0, 0.0, 2.0), 1.0, 2.0)
                .unwrap()
                .rotate_axis(DVec3::ZERO, DVec3::Z, angle_deg)
                .unwrap();

            let u = lower.union(&upper, 0.01).unwrap();
            let expected_vol = 4.0 * std::f64::consts::PI;
            assert_exact_coplanar_result(
                &format!("stacked equal cylinders union ({angle_deg} deg)"),
                &u,
                1,
                expected_vol,
                0.1,
            );
            let (lines, bsp, nurbs, ic) = count_curve_kinds(&u);
            assert_eq!((bsp, ic), (0, 0));
            let edges = lines + nurbs;
            assert!(
                edges <= 24,
                "shared circle was split into tiny edges at {angle_deg} deg: {edges} edges, {:?}",
                u.stats()
            );
        }
    }

    #[test]
    fn coplanar_offset_cylinders_crossing_at_sample_midpoints_still_union() {
        use truck_modeling::ParameterDivision1D;
        let lower = Brep::cylinder(DVec3::ZERO, 1.0, 2.0).unwrap();
        let div_tol = (0.01_f64 * 0.05).clamp(1e-4, 2e-3);
        let top_edge = lower
            .solid()
            .edge_iter()
            .find(|e| {
                !matches!(e.curve(), Curve::Line(_))
                    && (e.front().point().z - 2.0).abs() < 1e-6
                    && (e.back().point().z - 2.0).abs() < 1e-6
            })
            .expect("top rim curved edge");
        let curve = top_edge.curve();
        let (params, _) = curve.parameter_division(curve.range_tuple(), div_tol);
        // Pick two distinct segment midpoints on the same curved edge; a second radius-1 circle
        // passing through both midpoints crosses `top_edge` transversely at those two midpoints.
        let mid_idx = params.len() / 2;
        let offset = (params.len() / 6).max(2);
        let m0 = curve.subs(0.5 * (params[mid_idx - offset] + params[mid_idx - offset + 1]));
        let m1 = curve.subs(0.5 * (params[mid_idx + offset - 1] + params[mid_idx + offset]));
        let p0 = DVec2::new(m0.x, m0.y);
        let p1 = DVec2::new(m1.x, m1.y);
        let center2 = p0 + p1;
        assert!(center2.length() > 0.1 && center2.length() < 1.99);

        let upper = Brep::cylinder(DVec3::new(center2.x, center2.y, 2.0), 1.0, 2.0)
            .unwrap()
            .rotate_axis(DVec3::new(center2.x, center2.y, 2.0), DVec3::Z, 180.0)
            .unwrap();
        let u = lower.union(&upper, 0.01).unwrap();
        let expected_vol = 4.0 * std::f64::consts::PI;
        assert_exact_coplanar_result("midpoint-crossing offset cylinders union", &u, 1, expected_vol, 0.1);
    }

    #[test]
    fn coplanar_identical_boxes_behave_cleanly() {
        let a = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(2.0, 2.0, 2.0)).unwrap();
        let b = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(2.0, 2.0, 2.0)).unwrap();

        let u = a.union(&b, 0.01).unwrap();
        assert_exact_coplanar_result("identical union", &u, 1, 8.0, 1e-6);

        let i = a.intersection(&b, 0.01).unwrap();
        assert_exact_coplanar_result("identical intersection", &i, 1, 8.0, 1e-6);

        let d_err = a.difference(&b, 0.01).unwrap_err().to_string();
        assert!(d_err.contains("empty"), "expected empty difference error, got {d_err}");
    }

    #[test]
    fn coplanar_l_shaped_flush_multi_box_union_all_merges_into_one_solid() {
        let b0 = Brep::box_centered(DVec3::new(1.0, 0.5, 0.5), DVec3::new(2.0, 1.0, 1.0)).unwrap();
        let b1 = Brep::box_centered(DVec3::new(2.5, 0.5, 0.5), DVec3::new(1.0, 1.0, 1.0)).unwrap();
        let b2 = Brep::box_centered(DVec3::new(0.5, 2.0, 0.5), DVec3::new(1.0, 2.0, 1.0)).unwrap();

        let merged = Brep::union_all(&[&b0, &b1, &b2], 0.01).unwrap();
        assert_eq!(merged.len(), 1);
        assert_exact_coplanar_result("L-bracket union_all", &merged[0], 1, 5.0, 1e-6);
    }

    #[test]
    fn non_coplanar_close_parallel_boxes_are_not_falsely_merged() {
        let a = Brep::box_centered(DVec3::new(0.0, 0.0, 0.5), DVec3::new(2.0, 2.0, 1.0)).unwrap();
        let b = Brep::box_centered(DVec3::new(0.0, 0.0, 1.505), DVec3::new(2.0, 2.0, 1.0)).unwrap();

        let u = a.union(&b, 0.01).unwrap();
        assert_exact_coplanar_result("close parallel boxes union", &u, 2, 8.0, 1e-6);

        let d = a.difference(&b, 0.01).unwrap();
        assert_exact_coplanar_result("close parallel boxes diff", &d, 1, 4.0, 1e-6);

        assert!(a.intersection(&b, 0.01).is_err());
    }

    #[test]
    fn coplanar_curved_intersections_and_oblique_stepped_assemblies_work() {
        let box_a = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(4.0, 4.0, 2.0)).unwrap();
        let half_cyl = Brep::cylinder(DVec3::new(2.0, 0.0, 0.0), 1.5, 2.0).unwrap();
        let u_half = box_a.union(&half_cyl, 0.01).unwrap();
        let expected_u = 32.0 + std::f64::consts::PI * 2.25;
        assert_exact_coplanar_result("box U flush side cylinder", &u_half, 1, expected_u, 0.08);
        let d_half = box_a.difference(&half_cyl, 0.01).unwrap();
        let expected_d = 32.0 - std::f64::consts::PI * 2.25;
        assert_exact_coplanar_result("box \\ flush side cylinder", &d_half, 1, expected_d, 0.08);

        let c_bot = Brep::cylinder(DVec3::ZERO, 2.0, 2.0).unwrap();
        let c_top = Brep::cylinder(DVec3::new(1.5, 0.0, 2.0), 1.5, 2.0).unwrap();
        let u_off = c_bot.union(&c_top, 0.01).unwrap();
        let expected_c = 8.0 * std::f64::consts::PI + 4.5 * std::f64::consts::PI;
        assert_exact_coplanar_result("offset stacked cylinders union", &u_off, 1, expected_c, 0.15);

        let tower = Brep::box_centered(DVec3::new(1.0, 0.0, 2.0), DVec3::new(2.0, 2.0, 4.0)).unwrap();
        let u_step = box_a.union(&tower, 0.01).unwrap();
        assert_exact_coplanar_result("mixed coplanar+transversal union", &u_step, 1, 40.0, 1e-6);
        let d_step = box_a.difference(&tower, 0.01).unwrap();
        assert_exact_coplanar_result("mixed coplanar+transversal diff", &d_step, 1, 24.0, 1e-6);
        let i_step = box_a.intersection(&tower, 0.01).unwrap();
        assert_exact_coplanar_result("mixed coplanar+transversal inter", &i_step, 1, 8.0, 1e-6);

        let rot_a = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(2.0, 2.0, 2.0))
            .unwrap()
            .rotate_axis(DVec3::new(1.0, 2.0, 3.0), DVec3::new(1.0, 1.0, 1.0), 37.0)
            .unwrap();
        let rot_b = Brep::box_centered(DVec3::new(1.0, 0.0, 1.0), DVec3::new(2.0, 2.0, 2.0))
            .unwrap()
            .rotate_axis(DVec3::new(1.0, 2.0, 3.0), DVec3::new(1.0, 1.0, 1.0), 37.0)
            .unwrap();
        let rot_u = rot_a.union(&rot_b, 0.01).unwrap();
        assert_exact_coplanar_result("oblique rotated flush union", &rot_u, 1, 12.0, 1e-6);
    }

    #[test]
    fn eight_strut_cube_diagonal_pipe_hub_merges_without_dropping_short_arcs() {
        let mut curves = Vec::new();
        for &sx in &[-2.0, 2.0] {
            for &sy in &[-2.0, 2.0] {
                for &sz in &[-2.0, 2.0] {
                    curves.push(Polyline::new(vec![DVec3::ZERO, DVec3::new(sx, sy, sz)], false).unwrap());
                }
            }
        }
        let pipes = Brep::pipe_network(&curves, 0.25, 0.55).unwrap();
        let refs: Vec<&Brep> = pipes.iter().collect();
        let merged = Brep::union_all(&refs, 0.01).unwrap();
        assert_eq!(merged.len(), 1);
        assert_eq!(merged[0].stats().shell_count, 1);
        assert!(merged[0].to_mesh(0.02).unwrap().stats().is_watertight);
        assert!(
            merged[0]
                .solid()
                .edge_iter()
                .all(|e| matches!(e.curve(), Curve::Line(_) | Curve::NurbsCurve(_)))
        );
        let mut step = Vec::new();
        write_step(&[&merged[0]], &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        assert_step_ids_consistent(&text);
    }

    #[test]
    fn near_coplanar_stacked_boxes_at_sub_1e5_gap_and_overlap_stay_watertight() {
        let bot = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::splat(2.0)).unwrap();
        for gap in [5e-6, 8e-6] {
            let top = Brep::box_centered(DVec3::new(0.0, 0.0, 3.0 + gap), DVec3::splat(2.0)).unwrap();
            let u = bot.union(&top, 0.01).unwrap();
            assert_eq!(u.stats().shell_count, 2, "gap {gap} should stay 2 shells");
            assert!(
                u.to_mesh(0.02).unwrap().stats().is_watertight,
                "gap {gap} union should tessellate watertight"
            );
        }

        let top_ov = Brep::box_centered(DVec3::new(0.0, 0.0, 3.0 - 5e-6), DVec3::splat(2.0)).unwrap();
        if let Ok(u_ov) = bot.union(&top_ov, 0.01) {
            assert_eq!(u_ov.stats().shell_count, 1);
            assert!(u_ov.to_mesh(0.02).unwrap().stats().is_watertight);
        }

        let top_ov2 = Brep::box_centered(DVec3::new(0.0, 0.0, 3.0 - 2e-5), DVec3::splat(2.0)).unwrap();
        let u_ov2 = bot.union(&top_ov2, 0.01).unwrap();
        assert_eq!(u_ov2.stats().shell_count, 1);
        assert!(u_ov2.to_mesh(0.02).unwrap().stats().is_watertight);
    }

    #[test]
    fn pipe_network_merged_single_strut_has_exact_volume() {
        let len = 6.0;
        let r = 0.5;
        let nr = 0.8;
        let strut = Polyline::new(vec![DVec3::ZERO, DVec3::new(len, 0.0, 0.0)], false).unwrap();
        let merged = Brep::pipe_network_merged(&[strut], r, nr, 0.01).unwrap();
        assert_eq!(merged.len(), 1);
        assert_eq!(merged[0].stats().shell_count, 1);

        let h = (nr * nr - r * r).sqrt();
        let v_cyl = std::f64::consts::PI * r * r * (len - 2.0 * h);
        let v_cap = std::f64::consts::PI * (nr + h).powi(2) * (2.0 * nr - h) / 3.0;
        let expected_vol = v_cyl + 2.0 * v_cap;

        assert!(merged[0].solid().is_geometric_consistent());
        assert_valid_brep_result(
            "single strut merged",
            &merged[0],
            expected_vol * 0.9,
            expected_vol * 1.1,
        );
        let fine = merged[0].to_mesh(0.001).unwrap();
        assert!(fine.stats().is_watertight);
        let fine_vol = signed_volume(&fine);
        assert!(
            (fine_vol - expected_vol).abs() < 0.05,
            "expected {expected_vol:.4}, got {fine_vol:.4}"
        );
    }

    #[test]
    fn pipe_network_merged_joints_and_grid_produce_single_watertight_solids() {
        let tripod = vec![
            Polyline::new(vec![DVec3::ZERO, DVec3::new(4.0, 0.0, 0.0)], false).unwrap(),
            Polyline::new(vec![DVec3::ZERO, DVec3::new(0.0, 4.0, 0.0)], false).unwrap(),
            Polyline::new(vec![DVec3::ZERO, DVec3::new(0.0, 0.0, 4.0)], false).unwrap(),
        ];
        let tripod_merged = Brep::pipe_network_merged(&tripod, 0.6, 0.85, 0.01).unwrap();
        assert_eq!(tripod_merged.len(), 1);
        assert_eq!(tripod_merged[0].stats().shell_count, 1);
        assert_valid_brep_result("tripod merged", &tripod_merged[0], 10.0, 30.0);

        let cross: Vec<Polyline> = [
            DVec3::X,
            -DVec3::X,
            DVec3::Y,
            -DVec3::Y,
            DVec3::Z,
            -DVec3::Z,
        ]
        .into_iter()
        .map(|d| Polyline::new(vec![DVec3::ZERO, d * 3.5], false).unwrap())
        .collect();
        let cross_merged = Brep::pipe_network_merged(&cross, 0.5, 0.75, 0.01).unwrap();
        assert_eq!(cross_merged.len(), 1);
        assert_eq!(cross_merged[0].stats().shell_count, 1);
        assert_valid_brep_result("6-strut cross merged", &cross_merged[0], 10.0, 30.0);

        let mut eight = Vec::with_capacity(8);
        for &sx in &[-2.5, 2.5] {
            for &sy in &[-2.5, 2.5] {
                for &sz in &[-2.5, 2.5] {
                    eight.push(Polyline::new(vec![DVec3::ZERO, DVec3::new(sx, sy, sz)], false).unwrap());
                }
            }
        }
        let eight_merged = Brep::pipe_network_merged(&eight, 0.28, 0.55, 0.01).unwrap();
        assert_eq!(eight_merged.len(), 1);
        assert_eq!(eight_merged[0].stats().shell_count, 1);
        assert_valid_brep_result("8-strut cube-diagonal merged", &eight_merged[0], 3.0, 20.0);

        let mut grid = Vec::new();
        let step = 3.0;
        for ix in 0..=1 {
            for iy in 0..=1 {
                for iz in 0..=1 {
                    let p = DVec3::new(ix as f64 * step, iy as f64 * step, iz as f64 * step);
                    if ix == 0 {
                        grid.push(Polyline::new(vec![p, p + DVec3::X * step], false).unwrap());
                    }
                    if iy == 0 {
                        grid.push(Polyline::new(vec![p, p + DVec3::Y * step], false).unwrap());
                    }
                    if iz == 0 {
                        grid.push(Polyline::new(vec![p, p + DVec3::Z * step], false).unwrap());
                    }
                }
            }
        }
        let grid_merged = Brep::pipe_network_merged(&grid, 0.3, 0.45, 0.01).unwrap();
        assert_eq!(grid_merged.len(), 1);
        assert_eq!(grid_merged[0].stats().shell_count, 1);
        assert_valid_brep_result("2x2 cubic grid merged", &grid_merged[0], 5.0, 25.0);
    }

    #[test]
    fn pipe_network_merged_writes_pipe_to_pipe_seams_as_exact_ellipses() {
        // Two struts 40 degrees apart: their tubes cut into each other outside the node sphere,
        // where two cylinders of one radius meet in ellipses. Those seams must be written as
        // exact conics, not as fitted curves with dozens of control points.
        let (s, c) = 20_f64.to_radians().sin_cos();
        let struts = vec![
            Polyline::new(vec![DVec3::ZERO, DVec3::new(4.0 * c, 4.0 * s, 0.0)], false).unwrap(),
            Polyline::new(vec![DVec3::ZERO, DVec3::new(4.0 * c, -4.0 * s, 0.0)], false).unwrap(),
        ];
        let merged = Brep::pipe_network_merged(&struts, 0.6, 0.85, 0.01).unwrap();
        assert_eq!(merged.len(), 1);
        assert_valid_brep_result("40 degree pair merged", &merged[0], 3.0, 20.0);

        let fitted = merged[0]
            .solid()
            .edge_iter()
            .filter(|e| matches!(e.curve(), Curve::BSplineCurve(_)))
            .count();
        assert_eq!(fitted, 0, "every seam should be a line or an exact conic");

        // The seam between the two tubes lies in the plane between the struts (y = 0), on both.
        let axes = [DVec3::new(c, s, 0.0), DVec3::new(c, -s, 0.0)];
        let mut seam_points = 0;
        for edge in merged[0].solid().edge_iter() {
            let curve = edge.curve();
            let (t0, t1) = curve.range_tuple();
            let pts: Vec<DVec3> = (0..=8)
                .map(|i| {
                    let p = curve.subs(t0 + (t1 - t0) * i as f64 / 8.0);
                    DVec3::new(p.x, p.y, p.z) + merged[0].origin
                })
                .collect();
            let on_tube = |p: DVec3, a: DVec3| (p - a * p.dot(a)).length() - 0.6;
            if pts
                .iter()
                .all(|&p| on_tube(p, axes[0]).abs() < 1e-6 && on_tube(p, axes[1]).abs() < 1e-6)
            {
                for p in pts {
                    assert!(p.y.abs() < 1e-9, "seam point {p} off the mid plane");
                    seam_points += 1;
                }
            }
        }
        assert!(seam_points > 0, "expected a seam between the two tubes");
    }

    #[test]
    fn pipe_network_merged_keeps_disconnected_components_separate() {
        let tri_a = Polyline::new(
            vec![
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(3.0, 0.0, 0.0),
                DVec3::new(1.5, 2.5, 0.0),
            ],
            true,
        )
        .unwrap();
        let tri_b = Polyline::new(
            vec![
                DVec3::new(10.0, 0.0, 0.0),
                DVec3::new(13.0, 0.0, 0.0),
                DVec3::new(11.5, 2.5, 0.0),
            ],
            true,
        )
        .unwrap();
        let merged = Brep::pipe_network_merged(&[tri_a, tri_b], 0.25, 0.35, 0.01).unwrap();
        assert_eq!(merged.len(), 2);
        for (i, b) in merged.iter().enumerate() {
            assert_eq!(b.stats().shell_count, 1);
            assert_valid_brep_result(&format!("disconnected triangle {i}"), b, 0.5, 5.0);
        }
    }

    #[test]
    fn pipe_network_merged_validates_node_radius_gt_radius_without_panic() {
        let seg = Polyline::new(vec![DVec3::ZERO, DVec3::new(3.0, 0.0, 0.0)], false).unwrap();
        let err_eq = Brep::pipe_network_merged(std::slice::from_ref(&seg), 0.5, 0.5, 0.01)
            .unwrap_err()
            .to_string();
        assert!(err_eq.contains("node_radius > radius"), "got {err_eq}");

        let err_lt = Brep::pipe_network_merged(&[seg], 0.5, 0.3, 0.01)
            .unwrap_err()
            .to_string();
        assert!(err_lt.contains("node_radius > radius"), "got {err_lt}");
    }

    #[test]
    fn pipe_network_merged_handles_survey_coordinates_at_1e12() {
        let base_pts = [
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(4.0, 0.0, 0.0),
            DVec3::new(0.0, 4.0, 0.0),
        ];
        let origin_curves = vec![
            Polyline::new(vec![base_pts[0], base_pts[1]], false).unwrap(),
            Polyline::new(vec![base_pts[0], base_pts[2]], false).unwrap(),
        ];
        let offset = DVec3::splat(1e12);
        let far_curves = vec![
            Polyline::new(vec![base_pts[0] + offset, base_pts[1] + offset], false).unwrap(),
            Polyline::new(vec![base_pts[0] + offset, base_pts[2] + offset], false).unwrap(),
        ];
        let origin_res = Brep::pipe_network_merged(&origin_curves, 0.3, 0.45, 0.01).unwrap();
        let far_res = Brep::pipe_network_merged(&far_curves, 0.3, 0.45, 0.01).unwrap();
        assert_eq!(origin_res.len(), 1);
        assert_eq!(far_res.len(), 1);
        assert_eq!(origin_res[0].stats(), far_res[0].stats());
        assert_eq!(
            far_res[0].origin(),
            DVec3::new(1e12 + 2.0, 1e12 + 2.0, 1e12)
        );
        let origin_mesh = origin_res[0].to_mesh(0.02).unwrap();
        let v_orig = signed_volume(&origin_mesh);
        let far_mesh = far_res[0].to_mesh(0.02).unwrap();
        assert!(far_mesh.stats().is_watertight);
        let far_local_vol = signed_volume(
            &Brep::from_solid(far_res[0].solid().clone())
                .to_mesh(0.02)
                .unwrap(),
        );
        assert!((far_local_vol - v_orig).abs() < 1e-3);
        let mut step = Vec::new();
        write_step(&[&far_res[0]], &mut step).unwrap();
        assert_step_ids_consistent(&String::from_utf8(step).unwrap());
        assert!(v_orig > 1.0);
    }

    #[test]
    fn pipe_network_merged_internal_vs_bridge_crossing_is_orientation_invariant() {
        let build = |swap_xy: bool| -> (usize, f64, f64) {
            let pt = |x: f64, y: f64, z: f64| {
                if swap_xy {
                    DVec3::new(y, x, z)
                } else {
                    DVec3::new(x, y, z)
                }
            };
            let curves = vec![
                Polyline::new(vec![pt(0.0, 0.0, 0.0), pt(4.0, 0.0, 0.0)], false).unwrap(),
                Polyline::new(vec![pt(0.0, 0.0, 0.0), pt(4.0, 0.4, 0.0)], false).unwrap(),
                Polyline::new(vec![pt(2.0, -4.0, 0.15), pt(2.0, 4.0, 0.15)], false).unwrap(),
                Polyline::new(vec![pt(2.0, -4.0, 0.15), pt(4.0, 0.0, 0.0)], false).unwrap(),
            ];
            let merged = Brep::pipe_network_merged(&curves, 0.3, 0.45, 0.01).unwrap();
            assert_eq!(merged.len(), 1);
            assert_eq!(merged[0].stats().shell_count, 1);
            let mesh = merged[0].to_mesh(0.005).unwrap();
            assert!(mesh.stats().is_watertight);
            let area = mesh.stats().surface_area;
            let vol = signed_volume(&mesh);
            (merged[0].stats().face_count, area, vol)
        };

        let (faces_a, area_a, vol_a) = build(false);
        let (faces_b, area_b, vol_b) = build(true);
        assert!(
            (area_a - area_b).abs() < 0.01,
            "mirror surface areas diverged: {area_a} ({faces_a} faces) vs {area_b} ({faces_b} faces)"
        );
        assert!(
            (vol_a - vol_b).abs() < 0.01,
            "mirror volumes diverged: {vol_a} ({faces_a} faces) vs {vol_b} ({faces_b} faces)"
        );
        assert!(
            area_a < 35.5 && area_b < 35.5,
            "crossing bridge was not booleaned into internal struts: area_a={area_a}, area_b={area_b}"
        );
    }

    #[test]
    fn pipe_network_merged_small_truss_and_voronoi_succeed_in_debug() {
        let frame = crate::space_truss_dish(crate::SpaceTrussSpec {
            bays_x: 2,
            bays_y: 2,
            top_size_x: 4.0,
            top_size_y: 4.0,
            bottom_size_x: 2.0,
            bottom_size_y: 2.0,
            height: 2.0,
            floor_z: 0.5,
        })
        .unwrap();
        let mut curves = frame.chords;
        curves.extend(frame.webs);
        let merged = Brep::pipe_network_merged(&curves, 0.11, 0.16, 0.01).unwrap();
        assert_eq!(merged.len(), 1);
        assert_eq!(merged[0].stats().shell_count, 1);
        assert!(merged[0].to_mesh(0.005).unwrap().stats().is_watertight);

        let ball = crate::Mesh::sphere(DVec3::new(0.0, 0.0, 20.0), 20.0, 24, 12).unwrap();
        let solid = crate::Solid::from_mesh(&ball).unwrap();
        let seeds = crate::populate_solid(&solid, 6, 3, true).unwrap();
        let lat = crate::voronoi_lattice(&solid, &seeds, crate::TrimMode::Clip, 0.0).unwrap();
        let v_curves = lat.curves().unwrap();
        let v_merged = Brep::pipe_network_merged(&v_curves, 1.0, 1.35, 0.01).unwrap();
        assert_eq!(v_merged.len(), 1);
        assert_eq!(v_merged[0].stats().shell_count, 1);
        assert!(v_merged[0].to_mesh(0.02).unwrap().stats().is_watertight);
    }

    #[test]
    #[ignore = "heavy 200-strut stress test; run with cargo test --release -p algo-core -- --ignored"]
    fn pipe_network_merged_space_frame_basket_cad_stress_test() {
        let frame = crate::space_truss_dish(crate::SpaceTrussSpec {
            bays_x: 5,
            bays_y: 5,
            top_size_x: 12.0,
            top_size_y: 12.0,
            bottom_size_x: 8.0,
            bottom_size_y: 8.0,
            height: 3.3,
            floor_z: 0.65,
        })
        .unwrap();
        let mut all_curves = frame.chords;
        all_curves.extend(frame.webs);

        for node_r in [0.15, 0.16] {
            let t0 = std::time::Instant::now();
            let merged = Brep::pipe_network_merged(&all_curves, 0.11, node_r, 0.01).unwrap();
            let elapsed = t0.elapsed();
            assert_eq!(merged.len(), 1, "space_frame nr={node_r}");
            let stats = merged[0].stats();
            assert_eq!(stats.shell_count, 1, "space_frame nr={node_r}: {stats:?}");
            let mesh = merged[0].to_mesh(0.005).unwrap();
            let fine_stats = mesh.stats();
            assert!(fine_stats.is_watertight, "space_frame nr={node_r}: {fine_stats:?}");
            let mut step = Vec::new();
            write_step(&[&merged[0]], &mut step).unwrap();
            let step_text = String::from_utf8(step).unwrap();
            assert_step_ids_consistent(&step_text);
            assert!(!step_text.contains("INTERSECTION_CURVE"));
            eprintln!(
                "space_frame_basket_cad (nr={node_r}): time={elapsed:.3?}, shells={}, faces={}, step_bytes={}",
                stats.shell_count,
                stats.face_count,
                step_text.len()
            );
        }
    }

    #[test]
    #[ignore = "heavy 400-strut stress test; run with cargo test --release -p algo-core -- --ignored"]
    fn pipe_network_merged_voronoi_lattice_ball_stress_test() {
        let ball = crate::Mesh::sphere(DVec3::new(0.0, 0.0, 30.0), 30.0, 48, 24).unwrap();
        let solid = crate::Solid::from_mesh(&ball).unwrap();
        let seeds = crate::populate_solid(&solid, 60, 3, true).unwrap();
        let lat = crate::voronoi_lattice(&solid, &seeds, crate::TrimMode::Clip, 0.0).unwrap();
        let curves = lat.curves().unwrap();

        for node_r in [1.5, 1.6] {
            let t0 = std::time::Instant::now();
            let merged = Brep::pipe_network_merged(&curves, 1.2, node_r, 0.01).unwrap();
            let elapsed = t0.elapsed();
            assert_eq!(merged.len(), 1, "voronoi nr={node_r}");
            let stats = merged[0].stats();
            assert_eq!(stats.shell_count, 1, "voronoi nr={node_r}: {stats:?}");
            let mesh = merged[0].to_mesh(0.02).unwrap();
            let fine_stats = mesh.stats();
            assert!(fine_stats.is_watertight, "voronoi nr={node_r}: {fine_stats:?}");
            let mut step = Vec::new();
            write_step(&[&merged[0]], &mut step).unwrap();
            let step_text = String::from_utf8(step).unwrap();
            assert_step_ids_consistent(&step_text);
            assert!(!step_text.contains("INTERSECTION_CURVE"));
            eprintln!(
                "voronoi_lattice_ball (nr={node_r}): time={elapsed:.3?}, shells={}, faces={}, step_bytes={}",
                stats.shell_count,
                stats.face_count,
                step_text.len()
            );
        }
    }
}
