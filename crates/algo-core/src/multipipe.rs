use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::{Mesh, Polyline};

const MAX_GRID_CELLS: usize = 12_000_000;

/// Distance from point `p` to finite 3D line segment `(a, b)`.
pub(crate) fn point_segment_dist_sq(p: DVec3, a: DVec3, b: DVec3) -> f64 {
    let ba = b - a;
    let len_sq = ba.length_squared();
    if len_sq <= 1e-24 {
        return p.distance_squared(a);
    }
    let t = ((p - a).dot(ba) / len_sq).clamp(0.0, 1.0);
    p.distance_squared(a + ba * t)
}

pub(crate) fn extract_segments(curves: &[Polyline]) -> Vec<(DVec3, DVec3)> {
    let mut segs = Vec::new();
    for curve in curves {
        let pts = curve.points();
        if pts.len() < 2 {
            continue;
        }
        for i in 0..(pts.len() - 1) {
            if pts[i].distance_squared(pts[i + 1]) > 1e-18 {
                segs.push((pts[i], pts[i + 1]));
            }
        }
        if curve.is_closed() && pts[pts.len() - 1].distance_squared(pts[0]) > 1e-18 {
            segs.push((pts[pts.len() - 1], pts[0]));
        }
    }
    segs
}

/// Thicken an arbitrary 3D network of curves into a single watertight, organically blended
/// triangle mesh (similar to Grasshopper's MultiPipe / Dendro) using a sparse narrow-band
/// smooth-minimum capsule SDF, Naive Surface Nets, and Taubin smoothing.
pub fn multipipe(
    curves: &[Polyline],
    radius: f64,
    blend: f64,
    voxel_size: f64,
    smooth_iters: usize,
) -> Result<Mesh> {
    if !radius.is_finite() || radius <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "multipipe radius must be > 0, got {radius}"
        )));
    }
    multipipe_radii(curves, &vec![radius; curves.len()], blend, voxel_size, smooth_iters)
}

/// [`multipipe`] with one radius per curve: `radii[i]` thickens `curves[i]`, so legs can be
/// thicker than braces in one blended mesh. `radii` must have one entry per curve.
pub fn multipipe_radii(
    curves: &[Polyline],
    radii: &[f64],
    blend: f64,
    voxel_size: f64,
    smooth_iters: usize,
) -> Result<Mesh> {
    if radii.len() != curves.len() {
        return Err(CoreError::InvalidParameter(format!(
            "multipipe got {} radii for {} curves; give one radius per curve",
            radii.len(),
            curves.len()
        )));
    }
    for (i, &r) in radii.iter().enumerate() {
        if !r.is_finite() || r <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "multipipe radius of curve {i} must be > 0, got {r}"
            )));
        }
    }
    if !blend.is_finite() || blend < 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "multipipe blend must be >= 0, got {blend}"
        )));
    }
    if !voxel_size.is_finite() || voxel_size <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "multipipe voxel_size must be > 0, got {voxel_size}"
        )));
    }

    // Each segment carries the radius of the curve it came from.
    let mut segs: Vec<(DVec3, DVec3, f64)> = Vec::new();
    for (curve, &r) in curves.iter().zip(radii) {
        let curve_segs = extract_segments(std::slice::from_ref(curve));
        segs.extend(curve_segs.into_iter().map(|(a, b)| (a, b, r)));
    }
    if segs.is_empty() {
        return Err(CoreError::InvalidParameter(
            "multipipe requires at least one non-degenerate curve segment".into(),
        ));
    }

    // Compute world AABB across all segments with generous padding so the isosurface stays strictly interior.
    let mut min_pt = segs[0].0;
    let mut max_pt = segs[0].0;
    let mut max_radius = 0.0f64;
    for &(a, b, r) in &segs {
        min_pt = min_pt.min(a).min(b);
        max_pt = max_pt.max(a).max(b);
        max_radius = max_radius.max(r);
    }

    // Each segment writes the SDF within its own radius plus this margin.
    let margin = blend + voxel_size * 2.5;
    let influence = max_radius + margin;
    let grid = SdfGrid::new(
        min_pt - DVec3::splat(influence + voxel_size),
        max_pt + DVec3::splat(influence + voxel_size),
        voxel_size,
        "multipipe",
    )?;
    let sdf = capsule_sdf(&grid, &segs, blend, margin, 1.0);

    let raw_mesh = grid.extract(&sdf)?;
    if smooth_iters > 0 && !raw_mesh.faces().is_empty() {
        raw_mesh.smooth_taubin(smooth_iters, 0.45)
    } else {
        Ok(raw_mesh)
    }
}

/// A regular grid of SDF sample nodes: node `(ix, iy, iz)` sits at `min + (ix, iy, iz) * h`,
/// stored x fastest.
#[derive(Debug, Clone, Copy)]
pub(crate) struct SdfGrid {
    pub min: DVec3,
    pub h: f64,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
}

impl SdfGrid {
    /// Grid covering `[min, max]` at spacing `h`, refused past [`MAX_GRID_CELLS`] nodes.
    pub fn new(min: DVec3, max: DVec3, h: f64, label: &str) -> Result<Self> {
        let extent = max - min;
        // Count the nodes in floating point first: a float-to-int cast saturates, so a huge or
        // overflowing extent would otherwise wrap round to an empty grid and index out of bounds.
        let counts = (extent / h).ceil().max(DVec3::ONE) + DVec3::ONE;
        let total = counts.x * counts.y * counts.z;
        if !total.is_finite() || total > MAX_GRID_CELLS as f64 {
            return Err(CoreError::InvalidParameter(format!(
                "{label} grid ({} x {} x {} nodes) exceeds the limit of {MAX_GRID_CELLS} nodes; increase voxel_size or check the curves and radii for extreme values",
                counts.x, counts.y, counts.z
            )));
        }
        Ok(Self { min, h, nx: counts.x as usize, ny: counts.y as usize, nz: counts.z as usize })
    }

    pub fn len(&self) -> usize {
        self.nx * self.ny * self.nz
    }

    pub fn index(&self, ix: usize, iy: usize, iz: usize) -> usize {
        (iz * self.ny + iy) * self.nx + ix
    }

    pub fn pos(&self, ix: usize, iy: usize, iz: usize) -> DVec3 {
        self.min + DVec3::new(ix as f64, iy as f64, iz as f64) * self.h
    }

    /// Inclusive node index range along each axis covering the box `[lo, hi]`, clamped to the grid.
    pub fn node_range(&self, lo: DVec3, hi: DVec3) -> Option<([usize; 3], [usize; 3])> {
        let inv = 1.0 / self.h;
        let n = [self.nx, self.ny, self.nz];
        let mut a = [0usize; 3];
        let mut b = [0usize; 3];
        for k in 0..3 {
            let l = ((lo[k] - self.min[k]) * inv).floor();
            let u = ((hi[k] - self.min[k]) * inv).ceil();
            if !(l.is_finite() && u.is_finite()) || u < 0.0 || l > (n[k] - 1) as f64 {
                return None;
            }
            a[k] = l.max(0.0) as usize;
            b[k] = (u as usize).min(n[k] - 1);
        }
        Some((a, b))
    }

    pub fn extract(&self, sdf: &[f32]) -> Result<Mesh> {
        extract_surface_nets(sdf, self.nx, self.ny, self.nz, self.min, self.h)
    }
}

/// Sample the smooth union of capsules `(a, b, radius)` on `grid`. Nodes farther than a
/// capsule's radius plus `margin` from every capsule get `outside`.
pub(crate) fn capsule_sdf(
    grid: &SdfGrid,
    segs: &[(DVec3, DVec3, f64)],
    blend: f64,
    margin: f64,
    outside: f32,
) -> Vec<f32> {
    let total_nodes = grid.len();
    // Track the two closest capsule SDF distances per voxel node for symmetric polynomial smin.
    // This produces sleek concave MultiPipe node fillets without inflating high-valence hubs into bulbs.
    let mut d1 = vec![f32::INFINITY; total_nodes];
    let mut d2 = vec![f32::INFINITY; total_nodes];
    let k = blend as f32;
    let use_smooth = blend > 1e-6;

    for &(a, b, r_f64) in segs {
        let band_f64 = r_f64 + margin;
        let band_sq = band_f64 * band_f64;
        let Some((lo, hi)) =
            grid.node_range(a.min(b) - DVec3::splat(band_f64), a.max(b) + DVec3::splat(band_f64))
        else {
            continue;
        };
        for iz in lo[2]..=hi[2] {
            for iy in lo[1]..=hi[1] {
                for ix in lo[0]..=hi[0] {
                    let d_sq = point_segment_dist_sq(grid.pos(ix, iy, iz), a, b);
                    if d_sq > band_sq {
                        continue;
                    }
                    let d = (d_sq.sqrt() - r_f64) as f32;
                    let idx = grid.index(ix, iy, iz);
                    if d < d1[idx] {
                        d2[idx] = d1[idx];
                        d1[idx] = d;
                    } else if d < d2[idx] {
                        d2[idx] = d;
                    }
                }
            }
        }
    }

    // Finalize scalar SDF grid via symmetric quadratic polynomial smooth-min on (d1, d2).
    let mut sdf = vec![outside; total_nodes];
    for idx in 0..total_nodes {
        let a = d1[idx];
        if !a.is_finite() {
            continue;
        }
        let b = d2[idx];
        sdf[idx] = if use_smooth && b.is_finite() {
            let h = ((k - (b - a)).max(0.0)) / k;
            a - 0.25 * k * h * h
        } else {
            a
        };
    }
    sdf
}

/// Extract a watertight manifold triangle mesh from a scalar 3D SDF grid via Naive Surface Nets.
fn extract_surface_nets(
    sdf: &[f32],
    nx: usize,
    ny: usize,
    nz: usize,
    grid_min: DVec3,
    h: f64,
) -> Result<Mesh> {
    let cx_n = nx - 1;
    let cy_n = ny - 1;
    let cz_n = nz - 1;

    let node_idx = |x: usize, y: usize, z: usize| -> usize { (z * ny + y) * nx + x };
    let cell_idx = |x: usize, y: usize, z: usize| -> usize { (z * cy_n + y) * cx_n + x };

    let mut cell_to_vert = vec![u32::MAX; cx_n * cy_n * cz_n];
    let mut vertices: Vec<DVec3> = Vec::new();

    const CORNER_OFFSETS: [(usize, usize, usize); 8] = [
        (0, 0, 0),
        (1, 0, 0),
        (0, 1, 0),
        (1, 1, 0),
        (0, 0, 1),
        (1, 0, 1),
        (0, 1, 1),
        (1, 1, 1),
    ];
    const CELL_EDGES: [(usize, usize); 12] = [
        (0, 1),
        (2, 3),
        (4, 5),
        (6, 7),
        (0, 2),
        (1, 3),
        (4, 6),
        (5, 7),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];

    // 1. Create one vertex per sign-changing grid cell at the average of its edge crossings.
    for cz in 0..cz_n {
        for cy in 0..cy_n {
            for cx in 0..cx_n {
                let mut vals = [0.0f32; 8];
                let mut inside_mask = 0u8;
                for (c, &(dx, dy, dz)) in CORNER_OFFSETS.iter().enumerate() {
                    let v = sdf[node_idx(cx + dx, cy + dy, cz + dz)];
                    vals[c] = v;
                    if v < 0.0 {
                        inside_mask |= 1 << c;
                    }
                }
                if inside_mask == 0 || inside_mask == 0xFF {
                    continue;
                }

                let mut sum = DVec3::ZERO;
                let mut count = 0usize;
                for &(a, b) in &CELL_EDGES {
                    let va = vals[a];
                    let vb = vals[b];
                    if (va < 0.0) != (vb < 0.0) {
                        let t = (va / (va - vb)).clamp(0.0, 1.0) as f64;
                        let (ax, ay, az) = CORNER_OFFSETS[a];
                        let (bx, by, bz) = CORNER_OFFSETS[b];
                        let pa = DVec3::new(ax as f64, ay as f64, az as f64);
                        let pb = DVec3::new(bx as f64, by as f64, bz as f64);
                        sum += pa.lerp(pb, t);
                        count += 1;
                    }
                }

                let local = sum / (count.max(1) as f64);
                let world = grid_min
                    + DVec3::new(
                        (cx as f64 + local.x) * h,
                        (cy as f64 + local.y) * h,
                        (cz as f64 + local.z) * h,
                    );
                let v_idx =
                    u32::try_from(vertices.len()).map_err(|_| CoreError::VertexOverflow)?;
                vertices.push(world);
                cell_to_vert[cell_idx(cx, cy, cz)] = v_idx;
            }
        }
    }

    let mut faces: Vec<[u32; 3]> = Vec::with_capacity(vertices.len() * 2);
    let mut emit_quad = |c0: u32, c1: u32, c2: u32, c3: u32, flip: bool| {
        if c0 == u32::MAX || c1 == u32::MAX || c2 == u32::MAX || c3 == u32::MAX {
            return;
        }
        // Choose shorter diagonal for cleaner triangles.
        let d02 = vertices[c0 as usize].distance_squared(vertices[c2 as usize]);
        let d13 = vertices[c1 as usize].distance_squared(vertices[c3 as usize]);
        if !flip {
            if d02 <= d13 {
                faces.push([c0, c1, c2]);
                faces.push([c0, c2, c3]);
            } else {
                faces.push([c0, c1, c3]);
                faces.push([c1, c2, c3]);
            }
        } else if d02 <= d13 {
            faces.push([c0, c2, c1]);
            faces.push([c0, c3, c2]);
        } else {
            faces.push([c0, c3, c1]);
            faces.push([c1, c3, c2]);
        }
    };

    // 2. Emit one quad (2 triangles) per interior sign-changing grid edge.
    for z in 1..cz_n {
        for y in 1..cy_n {
            for x in 0..cx_n {
                let v0 = sdf[node_idx(x, y, z)];
                let v1 = sdf[node_idx(x + 1, y, z)];
                if (v0 < 0.0) != (v1 < 0.0) {
                    let c0 = cell_to_vert[cell_idx(x, y - 1, z - 1)];
                    let c1 = cell_to_vert[cell_idx(x, y, z - 1)];
                    let c2 = cell_to_vert[cell_idx(x, y, z)];
                    let c3 = cell_to_vert[cell_idx(x, y - 1, z)];
                    emit_quad(c0, c1, c2, c3, v0 >= 0.0);
                }
            }
        }
    }

    for z in 1..cz_n {
        for y in 0..cy_n {
            for x in 1..cx_n {
                let v0 = sdf[node_idx(x, y, z)];
                let v1 = sdf[node_idx(x, y + 1, z)];
                if (v0 < 0.0) != (v1 < 0.0) {
                    let c0 = cell_to_vert[cell_idx(x - 1, y, z - 1)];
                    let c1 = cell_to_vert[cell_idx(x - 1, y, z)];
                    let c2 = cell_to_vert[cell_idx(x, y, z)];
                    let c3 = cell_to_vert[cell_idx(x, y, z - 1)];
                    emit_quad(c0, c1, c2, c3, v0 >= 0.0);
                }
            }
        }
    }

    for z in 0..cz_n {
        for y in 1..cy_n {
            for x in 1..cx_n {
                let v0 = sdf[node_idx(x, y, z)];
                let v1 = sdf[node_idx(x, y, z + 1)];
                if (v0 < 0.0) != (v1 < 0.0) {
                    let c0 = cell_to_vert[cell_idx(x - 1, y - 1, z)];
                    let c1 = cell_to_vert[cell_idx(x, y - 1, z)];
                    let c2 = cell_to_vert[cell_idx(x, y, z)];
                    let c3 = cell_to_vert[cell_idx(x - 1, y, z)];
                    emit_quad(c0, c1, c2, c3, v0 >= 0.0);
                }
            }
        }
    }

    Mesh::new(vertices, faces)
}

/// Assign per-face colors to a mesh based on whether each face centroid is closer to
/// `curves_a` or `curves_b` (useful for coloring multi-layer space frames cleanly).
pub fn color_mesh_by_curves(
    mesh: &Mesh,
    curves_a: &[Polyline],
    curves_b: &[Polyline],
    color_a: [u8; 3],
    color_b: [u8; 3],
) -> Result<Mesh> {
    let segs_a = extract_segments(curves_a);
    let segs_b = extract_segments(curves_b);
    if segs_a.is_empty() && segs_b.is_empty() {
        return Ok(mesh.clone());
    }

    let verts = mesh.vertices();
    let mut colors = Vec::with_capacity(mesh.faces().len());
    for &[ia, ib, ic] in mesh.faces() {
        let centroid = (verts[ia as usize] + verts[ib as usize] + verts[ic as usize]) / 3.0;
        let dist_a = segs_a
            .iter()
            .map(|&(a, b)| point_segment_dist_sq(centroid, a, b))
            .fold(f64::INFINITY, f64::min);
        let dist_b = segs_b
            .iter()
            .map(|&(a, b)| point_segment_dist_sq(centroid, a, b))
            .fold(f64::INFINITY, f64::min);
        // Slight bias toward primary chords so node hubs read cleanly as primary color.
        if dist_a <= dist_b * 1.15 {
            colors.push(color_a);
        } else {
            colors.push(color_b);
        }
    }

    mesh.clone().with_face_colors(colors)
}

/// Generated strut curves for a double-layer offset space-truss dish/basket.
pub struct SpaceTrussFrame {
    pub chords: Vec<Polyline>,
    pub webs: Vec<Polyline>,
}

/// Configuration parameters for a double-layer offset space-truss dish/basket.
#[derive(Debug, Clone, Copy)]
pub struct SpaceTrussSpec {
    pub bays_x: usize,
    pub bays_y: usize,
    pub top_size_x: f64,
    pub top_size_y: f64,
    pub bottom_size_x: f64,
    pub bottom_size_y: f64,
    pub height: f64,
    pub floor_z: f64,
}

/// Generate a double-layer offset square space-truss dish / basket:
/// - Upper (inner) grid has `(bays_x + 1) x (bays_y + 1)` nodes forming a flared rim & dished floor.
/// - Lower (outer) grid has `bays_x x bays_y` nodes sitting flat on `z = 0` at the offset half-bays.
/// - `chords`: orthogonal grid struts of both upper and lower layers.
/// - `webs`: diagonal struts connecting every lower node to its 4 surrounding upper nodes.
pub fn space_truss_dish(spec: SpaceTrussSpec) -> Result<SpaceTrussFrame> {
    let SpaceTrussSpec {
        bays_x,
        bays_y,
        top_size_x,
        top_size_y,
        bottom_size_x,
        bottom_size_y,
        height,
        floor_z,
    } = spec;

    if bays_x < 2 || bays_y < 2 {
        return Err(CoreError::InvalidParameter(format!(
            "space_truss_dish requires bays_x >= 2 and bays_y >= 2, got ({bays_x}, {bays_y})"
        )));
    }
    for (val, name) in [
        (top_size_x, "top_size_x"),
        (top_size_y, "top_size_y"),
        (bottom_size_x, "bottom_size_x"),
        (bottom_size_y, "bottom_size_y"),
        (height, "height"),
    ] {
        if !val.is_finite() || val <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "space_truss_dish {name} must be > 0, got {val}"
            )));
        }
    }
    if !floor_z.is_finite() || floor_z < 0.0 || floor_z >= height {
        return Err(CoreError::InvalidParameter(format!(
            "space_truss_dish floor_z must be in [0, height), got {floor_z}"
        )));
    }

    // Lower flat grid L[ix][iy] on z = 0: bays_x x bays_y nodes.
    let mut lower = vec![vec![DVec3::ZERO; bays_y]; bays_x];
    for (ix, col) in lower.iter_mut().enumerate() {
        let ux = (ix as f64) / ((bays_x - 1) as f64) - 0.5;
        for (iy, cell) in col.iter_mut().enumerate() {
            let uy = (iy as f64) / ((bays_y - 1) as f64) - 0.5;
            *cell = DVec3::new(ux * bottom_size_x, uy * bottom_size_y, 0.0);
        }
    }

    // Upper flared dish grid U[ix][iy]: (bays_x + 1) x (bays_y + 1) nodes.
    let ux_n = bays_x + 1;
    let uy_n = bays_y + 1;
    let mut upper = vec![vec![DVec3::ZERO; uy_n]; ux_n];
    let inner_step_x = bottom_size_x / ((bays_x - 1) as f64);
    let inner_step_y = bottom_size_y / ((bays_y - 1) as f64);

    for (ix, col) in upper.iter_mut().enumerate() {
        for (iy, cell) in col.iter_mut().enumerate() {
            let is_rim = ix == 0 || ix == bays_x || iy == 0 || iy == bays_y;
            if is_rim {
                let fx = (ix as f64) / (bays_x as f64) - 0.5;
                let fy = (iy as f64) / (bays_y as f64) - 0.5;
                *cell = DVec3::new(fx * top_size_x, fy * top_size_y, height);
            } else {
                // Interior nodes sit halfway between lower grid nodes with a gentle concave dish.
                let px = (ix as f64 - 0.5 * (bays_x as f64)) * inner_step_x;
                let py = (iy as f64 - 0.5 * (bays_y as f64)) * inner_step_y;
                let rx = (px / (0.5 * bottom_size_x)).abs();
                let ry = (py / (0.5 * bottom_size_y)).abs();
                let r_sq = (rx * rx + ry * ry).min(1.0);
                let z = floor_z * (0.68 + 0.32 * r_sq);
                *cell = DVec3::new(px, py, z);
            }
        }
    }

    let mut chords = Vec::new();
    // Upper grid chords.
    for ix in 0..ux_n {
        for iy in 0..uy_n {
            if ix + 1 < ux_n {
                chords.push(Polyline::new(vec![upper[ix][iy], upper[ix + 1][iy]], false)?);
            }
            if iy + 1 < uy_n {
                chords.push(Polyline::new(vec![upper[ix][iy], upper[ix][iy + 1]], false)?);
            }
        }
    }
    // Lower grid chords.
    for ix in 0..bays_x {
        for iy in 0..bays_y {
            if ix + 1 < bays_x {
                chords.push(Polyline::new(vec![lower[ix][iy], lower[ix + 1][iy]], false)?);
            }
            if iy + 1 < bays_y {
                chords.push(Polyline::new(vec![lower[ix][iy], lower[ix][iy + 1]], false)?);
            }
        }
    }

    // Diagonal web struts connecting each lower node to its 4 surrounding upper nodes.
    let mut webs = Vec::with_capacity(bays_x * bays_y * 4);
    for ix in 0..bays_x {
        for iy in 0..bays_y {
            let p_low = lower[ix][iy];
            for (du, dv) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                webs.push(Polyline::new(vec![p_low, upper[ix + du][iy + dv]], false)?);
            }
        }
    }

    Ok(SpaceTrussFrame { chords, webs })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn multipipe_y_junction_is_watertight() {
        let curves = vec![
            Polyline::new(vec![DVec3::ZERO, DVec3::new(2.0, 0.0, 0.0)], false).unwrap(),
            Polyline::new(vec![DVec3::ZERO, DVec3::new(-1.0, 1.7, 0.0)], false).unwrap(),
            Polyline::new(vec![DVec3::ZERO, DVec3::new(-1.0, -1.7, 0.0)], false).unwrap(),
            Polyline::new(vec![DVec3::ZERO, DVec3::new(0.0, 0.0, 2.0)], false).unwrap(),
        ];

        let mesh = multipipe(&curves, 0.25, 0.12, 0.08, 2).unwrap();
        let stats = mesh.stats();
        assert!(stats.face_count > 100);
        assert!(stats.is_watertight);
    }

    #[test]
    fn multipipe_refuses_grids_too_large_to_count_instead_of_crashing() {
        let strut = |end: DVec3| vec![Polyline::new(vec![DVec3::ZERO, end], false).unwrap()];
        // Each of these made a grid whose node count saturated and wrapped round to an empty
        // grid, then indexed it out of bounds (or looped for ever).
        let cases = [
            multipipe(&strut(DVec3::new(1e300, 0.0, 0.0)), 0.25, 0.1, 0.08, 2),
            multipipe(&strut(DVec3::new(2.0, 0.0, 0.0)), 1e300, 0.1, 0.08, 2),
            multipipe(&strut(DVec3::new(2.0, 0.0, 0.0)), 0.25, 1e300, 0.08, 2),
            multipipe(&strut(DVec3::new(2.0, 0.0, 0.0)), 0.25, 0.1, 1e-300, 2),
            multipipe(&strut(DVec3::new(f64::MAX, 0.0, 0.0)), 0.25, 0.1, 0.08, 2),
        ];
        for result in cases {
            let msg = result.unwrap_err().to_string();
            assert!(msg.contains("exceeds the limit"), "{msg}");
        }
        // Smoothing passes are capped too.
        let msg = multipipe(&strut(DVec3::new(2.0, 0.0, 0.0)), 0.25, 0.1, 0.08, usize::MAX)
            .unwrap_err()
            .to_string();
        assert!(msg.contains("at most 1000"), "{msg}");
    }

    #[test]
    fn multipipe_radii_thickens_each_curve_by_its_own_radius() {
        // Two vertical struts 10 apart: radius 1 at x = 0, radius 2 at x = 10.
        let curves = vec![
            Polyline::new(vec![DVec3::ZERO, DVec3::new(0.0, 0.0, 4.0)], false).unwrap(),
            Polyline::new(vec![DVec3::new(10.0, 0.0, 0.0), DVec3::new(10.0, 0.0, 4.0)], false)
                .unwrap(),
        ];
        let mesh = multipipe_radii(&curves, &[1.0, 2.0], 0.0, 0.05, 0).unwrap();
        assert!(mesh.stats().is_watertight);
        let bbox = mesh.bbox().unwrap();
        // Surface Nets places vertices within a voxel of the true surface.
        let near = |got: f64, want: f64| (got - want).abs() < 0.06;
        assert!(near(bbox.min[0], -1.0), "thin strut reaches x = {}", bbox.min[0]);
        assert!(near(bbox.max[0], 12.0), "thick strut reaches x = {}", bbox.max[0]);
        assert!(near(bbox.max[1], 2.0), "thick strut is {} wide in y", bbox.max[1]);

        // One radius per curve: a short or long list is an error, not a silent broadcast.
        assert!(multipipe_radii(&curves, &[1.0], 0.0, 0.05, 0).is_err());
        assert!(multipipe_radii(&curves, &[1.0, 0.0], 0.0, 0.05, 0).is_err());

        // A uniform list gives exactly the single-radius mesh.
        let uniform = multipipe_radii(&curves, &[1.5, 1.5], 0.3, 0.1, 2).unwrap();
        let single = multipipe(&curves, 1.5, 0.3, 0.1, 2).unwrap();
        assert_eq!(uniform.vertices(), single.vertices());
        assert_eq!(uniform.faces(), single.faces());
    }

    #[test]
    fn space_truss_dish_has_expected_strut_counts() {
        let frame = space_truss_dish(SpaceTrussSpec {
            bays_x: 5,
            bays_y: 5,
            top_size_x: 12.0,
            top_size_y: 12.0,
            bottom_size_x: 8.2,
            bottom_size_y: 8.2,
            height: 3.4,
            floor_z: 0.75,
        })
        .unwrap();
        // Upper 6x6 grid has 60 edges, lower 5x5 grid has 40 edges => 100 chord struts.
        assert_eq!(frame.chords.len(), 100);
        // 5x5 = 25 lower nodes x 4 diagonals => 100 web struts.
        assert_eq!(frame.webs.len(), 100);
    }
}
