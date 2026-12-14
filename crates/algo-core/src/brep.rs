use std::cmp::Ordering;
use std::collections::HashMap;
use std::io::Write;

use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};
use truck_meshalgo::prelude::{MeshableShape, MeshedShape, PolygonMesh};
use truck_modeling::{
    BSplineCurve, BSplineSurface, BoundedCurve, Curve, Face, InnerSpace, Invertible, KnotVec,
    Leader, Line, Matrix4, ParametricCurve, Point3, PolylineCurve, Rad, Shell, Solid, Surface,
    Vector3, Wire, builder,
};
use truck_stepio::out::{CompleteStepDisplay, StepHeaderDescriptor, StepModels};
use truck_topology::compress::{CompressedEdge, CompressedEdgeIndex, CompressedFace, CompressedShell, CompressedSolid};

use crate::error::{CoreError, Result};
use crate::geometry::{Mesh, Polyline};

fn to_pt3(v: DVec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

fn to_vec3(v: DVec3) -> Vector3 {
    Vector3::new(v.x, v.y, v.z)
}

fn check_finite(v: DVec3, context: &'static str) -> Result<()> {
    if !v.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context });
    }
    Ok(())
}

fn check_finite_f64(x: f64, context: &'static str) -> Result<()> {
    if !x.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context });
    }
    Ok(())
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
#[derive(Debug, Clone)]
pub struct Brep {
    solid: Solid,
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
        pts(&self.solid) == pts(&other.solid)
    }
}

impl Brep {
    pub fn from_solid(solid: Solid) -> Self {
        Self { solid }
    }

    pub fn solid(&self) -> &Solid {
        &self.solid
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
        check_finite(center, "brep box center")?;
        check_finite(size, "brep box size")?;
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
        Ok(Self { solid })
    }

    /// Exact NURBS cylinder along +Z with circular base centered at `base_center`.
    pub fn cylinder(base_center: DVec3, radius: f64, height: f64) -> Result<Self> {
        check_finite(base_center, "brep cylinder base")?;
        check_finite_f64(radius, "brep cylinder radius")?;
        check_finite_f64(height, "brep cylinder height")?;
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
        Ok(Self { solid })
    }

    /// Exact rational NURBS sphere centered at `center`.
    pub fn sphere(center: DVec3, radius: f64) -> Result<Self> {
        check_finite(center, "brep sphere center")?;
        check_finite_f64(radius, "brep sphere radius")?;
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
        Ok(Self { solid })
    }

    /// Build exact NURBS cylindrical struts along all segments of `curves`, optionally placing
    /// one deduplicated NURBS sphere of `node_radius` at every unique curve vertex.
    pub fn pipe_network(
        curves: &[Polyline],
        radius: f64,
        node_radius: f64,
    ) -> Result<Vec<Self>> {
        check_finite_f64(radius, "brep_pipe radius")?;
        check_finite_f64(node_radius, "brep_pipe node_radius")?;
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
        let mut unique_nodes: HashMap<(i64, i64, i64), DVec3> = HashMap::new();
        const NODE_SCALE: f64 = 1e5;

        let mut record_node = |p: DVec3| {
            let key = (
                (p.x * NODE_SCALE).round() as i64,
                (p.y * NODE_SCALE).round() as i64,
                (p.z * NODE_SCALE).round() as i64,
            );
            unique_nodes.entry(key).or_insert(p);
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
            let mut entries: Vec<((i64, i64, i64), DVec3)> = unique_nodes.into_iter().collect();
            entries.sort_by_key(|(k, _)| *k);
            for (_, center) in entries {
                breps.push(Self::sphere(center, node_radius)?);
            }
        }

        Ok(breps)
    }

    /// Extrude a closed planar polyline curve along `vector` into an exact B-Rep solid.
    pub fn extrude_curve(curve: &Polyline, vector: DVec3) -> Result<Self> {
        check_finite(vector, "brep extrude vector")?;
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
        Ok(Self { solid })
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
        check_finite(vector, "brep extrude vector")?;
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
        Ok(Self { solid })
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
        check_finite(axis, "brep revolve axis")?;
        check_finite_f64(angle_deg, "brep revolve angle")?;
        let norm_axis = axis.try_normalize().ok_or_else(|| {
            CoreError::InvalidParameter("brep_revolve axis cannot be zero".into())
        })?;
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
        if curve.is_closed() {
            let wire = polyline_to_wire(curve)?;
            let face = builder::try_attach_plane(&[wire]).map_err(|e| {
                CoreError::InvalidParameter(format!("brep_revolve profile must be planar: {e}"))
            })?;
            let solid =
                ensure_outward_solid(builder::rsweep(&face, to_pt3(origin), to_vec3(norm_axis), rad));
            Ok(Self { solid })
        } else {
            if !is_full {
                return Err(CoreError::InvalidParameter(
                    "open profile brep_revolve requires a full 360-degree revolution".into(),
                ));
            }
            // Each end must lie on the axis, where it sweeps into a pole. `rsweep` would leave a
            // zero-length circle there, so the shell stays open; `builder::cone` drops it. Snap
            // the ends onto the axis so that truck's own on-axis test sees them there.
            let mut pts = curve.points().to_vec();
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
            let wire = polyline_to_wire(&Polyline::new(pts, false)?)?;
            let shell: Shell = builder::cone(&wire, to_vec3(norm_axis), rad);
            let solid = Solid::try_new(vec![shell]).map_err(|e| {
                CoreError::InvalidParameter(format!(
                    "open profile did not form a closed solid (only its ends may touch the axis): {e}"
                ))
            })?;
            Ok(Self {
                solid: ensure_outward_solid(solid),
            })
        }
    }

    /// Loft an ordered sequence of closed planar curves (matching point counts) into a ruled B-Rep solid.
    pub fn loft_curves(curves: &[Polyline]) -> Result<Self> {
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
        Ok(Self {
            solid: ensure_outward_solid(solid),
        })
    }

    pub fn translate(&self, delta: DVec3) -> Result<Self> {
        check_finite(delta, "brep translate vector")?;
        let mat = Matrix4::from_translation(to_vec3(delta));
        Ok(Self {
            solid: builder::transformed(&self.solid, mat),
        })
    }

    pub fn rotate_axis(&self, origin: DVec3, axis: DVec3, angle_deg: f64) -> Result<Self> {
        check_finite(origin, "brep rotate origin")?;
        check_finite(axis, "brep rotate axis")?;
        check_finite_f64(angle_deg, "brep rotate angle")?;
        let norm_axis = axis.try_normalize().ok_or_else(|| {
            CoreError::InvalidParameter("brep rotate axis cannot be zero".into())
        })?;
        let to_origin = Matrix4::from_translation(-to_vec3(origin));
        let rot = Matrix4::from_axis_angle(to_vec3(norm_axis).normalize(), Rad(angle_deg.to_radians()));
        let back = Matrix4::from_translation(to_vec3(origin));
        Ok(Self {
            solid: builder::transformed(&self.solid, back * rot * to_origin),
        })
    }

    pub fn scale_about(&self, origin: DVec3, factor: DVec3) -> Result<Self> {
        check_finite(origin, "brep scale origin")?;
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
        Ok(Self {
            solid: builder::transformed(&self.solid, back * scale * to_origin),
        })
    }

    /// Exact B-Rep solid boolean union (`a ∪ b`).
    pub fn union(&self, other: &Self, tolerance: f64) -> Result<Self> {
        check_finite_f64(tolerance, "brep boolean tolerance")?;
        if tolerance <= 0.0 {
            return Err(CoreError::InvalidParameter("tolerance must be > 0".into()));
        }
        let solid = truck_shapeops::or(&self.solid, &other.solid, tolerance).ok_or_else(|| {
            CoreError::InvalidParameter(
                "brep_union failed (ensure solids intersect cleanly without tangent/coplanar degeneracy)".into(),
            )
        })?;
        Ok(Self { solid })
    }

    /// Exact B-Rep solid boolean intersection (`a ∩ b`).
    pub fn intersection(&self, other: &Self, tolerance: f64) -> Result<Self> {
        check_finite_f64(tolerance, "brep boolean tolerance")?;
        if tolerance <= 0.0 {
            return Err(CoreError::InvalidParameter("tolerance must be > 0".into()));
        }
        let solid = truck_shapeops::and(&self.solid, &other.solid, tolerance).ok_or_else(|| {
            CoreError::InvalidParameter(
                "brep_intersection failed (ensure solids intersect cleanly without tangent/coplanar degeneracy)".into(),
            )
        })?;
        Ok(Self { solid })
    }

    /// Exact B-Rep solid boolean difference (`a \ b`).
    pub fn difference(&self, other: &Self, tolerance: f64) -> Result<Self> {
        check_finite_f64(tolerance, "brep boolean tolerance")?;
        if tolerance <= 0.0 {
            return Err(CoreError::InvalidParameter("tolerance must be > 0".into()));
        }
        let mut neg_b = other.solid.clone();
        neg_b.not();
        let solid = truck_shapeops::and(&self.solid, &neg_b, tolerance).ok_or_else(|| {
            CoreError::InvalidParameter(
                "brep_difference failed (ensure cutter intersects base cleanly without coplanar faces)".into(),
            )
        })?;
        Ok(Self { solid })
    }

    /// Tessellate this exact NURBS B-Rep into a triangle `Mesh` for preview rendering or OBJ/STL/GLB export.
    pub fn to_mesh(&self, tolerance: f64) -> Result<Mesh> {
        check_finite_f64(tolerance, "brep tessellation tolerance")?;
        if tolerance <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "tessellation tolerance must be > 0, got {tolerance}"
            )));
        }

        let poly = self.solid.triangulation(tolerance).to_polygon();
        let positions = poly.positions();

        // Weld identical vertices shared along B-Rep face seams for watertight mesh export.
        const WELD_SCALE: f64 = 1e6;
        let mut vertices: Vec<DVec3> = Vec::with_capacity(positions.len());
        let mut weld_map: HashMap<(i64, i64, i64), u32> = HashMap::with_capacity(positions.len());
        let mut remap = Vec::with_capacity(positions.len());
        for p in positions {
            let v = DVec3::new(p.x, p.y, p.z);
            let key = (
                (v.x * WELD_SCALE).round() as i64,
                (v.y * WELD_SCALE).round() as i64,
                (v.z * WELD_SCALE).round() as i64,
            );
            let idx = if let Some(&existing) = weld_map.get(&key) {
                existing
            } else {
                let next = u32::try_from(vertices.len()).map_err(|_| CoreError::VertexOverflow)?;
                vertices.push(v);
                weld_map.insert(key, next);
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

        Mesh::new(vertices, faces)
    }
}

/// Invert a closed B-Rep solid if its coarse tessellation has negative signed volume,
/// ensuring outward-facing surface normals regardless of profile winding or sweep sign.
fn ensure_outward_solid(mut solid: Solid) -> Solid {
    if volume6(&solid.triangulation(0.1).to_polygon()) < 0.0 {
        solid.not();
    }
    solid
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
fn newell_normal(pts: &[DVec3]) -> Option<DVec3> {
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

/// The largest distance from the first point to any other: the scale tolerances are set by.
fn extent(pts: &[DVec3]) -> f64 {
    pts.iter().map(|&p| (p - pts[0]).length()).fold(0.0, f64::max)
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

/// The solid compressed in an order that depends on its geometry alone (see [`canonical_shell`]).
///
/// truck-stepio writes the first shell as the outer one and the rest as voids, but truck's
/// booleans list the shells of a result in hash order. So the shells that enclose a positive
/// volume come first and the voids, whose faces point into the cavity, after them; within each
/// group shells are sorted by their vertices.
fn canonical_solid(solid: &Solid) -> CompressedSolid<Point3, Curve, Surface> {
    let shells = solid.boundaries();
    let is_void: Vec<bool> = match shells.len() {
        1 => vec![false],
        _ => shells.iter().map(|s| volume6(&s.triangulation(0.1).to_polygon()) < 0.0).collect(),
    };
    let mut boundaries: Vec<(bool, StepShell)> =
        is_void.into_iter().zip(solid.compress().boundaries.into_iter().map(canonical_shell)).collect();
    boundaries.sort_by(|(void_a, a), (void_b, b)| {
        void_a.cmp(void_b).then_with(|| cmp_point_lists(&a.vertices, &b.vertices))
    });
    CompressedSolid { boundaries: boundaries.into_iter().map(|(_, shell)| shell).collect() }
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
        .map(|b| canonical_solid(&intersection_leaders_as_curves(&b.solid)))
        .collect();
    let header = StepHeaderDescriptor {
        file_name: "locust_model.step".to_string(),
        organization_system: "locust".to_string(),
        ..Default::default()
    };

    let models: StepModels<_, _, _> = compressed.iter().collect();
    let display = CompleteStepDisplay::new(models, header);
    write!(writer, "{display}")?;
    Ok(())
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
        // Plane-plane seams: a slot cut through a block leaves intersection-curve edges.
        let block = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(6.0, 4.0, 2.0)).unwrap();
        let slot = Brep::box_centered(DVec3::new(0.0, 0.0, 1.0), DVec3::new(2.0, 1.0, 4.0)).unwrap();
        let slotted = block.difference(&slot, 0.01).unwrap();
        let has_seams = slotted
            .solid()
            .edge_iter()
            .any(|e| matches!(e.curve(), Curve::IntersectionCurve(_)));
        assert!(has_seams, "the boolean should leave intersection curves for this test to mean anything");

        let mut step = Vec::new();
        write_step(&[&slotted], &mut step).unwrap();
        let text = String::from_utf8(step).unwrap();
        assert!(!text.contains("INTERSECTION_CURVE"));
        // Every seam of two planes is straight, so it is written as a LINE, not a B-spline.
        assert!(!text.contains("B_SPLINE_CURVE"));
        assert_step_ids_consistent(&text);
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
        let solid = canonical_solid(&intersection_leaders_as_curves(&ring.solid));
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

        let solid = canonical_solid(&hollow);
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
}
