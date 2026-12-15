//! Lattice design: fill a closed shape with struts (unit cells or Voronoi cells) or with a
//! triply periodic minimal surface, trim it to the shape, and thicken it into one watertight,
//! printable mesh with an optional skin.
//!
//! The shape is any closed triangle mesh (a B-Rep is tessellated first). [`Solid`] answers
//! inside tests by casting a ray along +x and summing signed crossings (a winding number), so
//! it works for meshes of either orientation and for nested parts.

use std::collections::{HashMap, HashSet};
use std::str::FromStr;

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::{Mesh, Polyline};
use crate::multipipe::{SdfGrid, capsule_sdf, extract_segments, multipipe_radii, point_segment_dist_sq};

/// Most struts one lattice node may make, before or after trimming.
pub const MAX_LATTICE_STRUTS: usize = 1_000_000;
/// Most unit cells one `unit_cell_lattice` may visit.
pub const MAX_LATTICE_CELLS: usize = 1_000_000;
/// Most points `populate_solid` may place and most Voronoi seeds.
pub const MAX_LATTICE_POINTS: usize = 100_000;

// ============================================================================
// Closed shape: inside tests, segment clipping and distances
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct BvhNode {
    min: DVec3,
    max: DVec3,
    /// Leaf: first triangle in `order`; inner: index of the left child (right is `left + 1`).
    start: u32,
    /// Leaf: number of triangles; inner: 0.
    count: u32,
}

/// A closed triangle mesh used as a solid region: point-inside tests, segment crossings and
/// distances to its surface, accelerated by a bounding-volume hierarchy.
#[derive(Debug, Clone)]
pub struct Solid {
    tris: Vec<[DVec3; 3]>,
    order: Vec<u32>,
    nodes: Vec<BvhNode>,
    min: DVec3,
    max: DVec3,
    /// Tiny fixed offset added to every ray origin so rays don't run exactly through mesh
    /// edges or vertices that sit on round coordinates.
    jitter: (f64, f64),
}

impl Solid {
    /// Build a solid from a closed mesh. A mesh with holes has no well-defined inside, so it is
    /// refused. Open edges that only run along other open edges (T-junctions where two faces
    /// were tessellated differently, as B-Rep tessellations can have) close the surface all the
    /// same and are accepted.
    pub fn from_mesh(mesh: &Mesh) -> Result<Self> {
        let stats = mesh.stats();
        if mesh.faces().is_empty() {
            return Err(CoreError::InvalidParameter(
                "lattice shape mesh has no faces; give a closed mesh or a B-Rep solid".into(),
            ));
        }
        if stats.open_boundary_edges > 0 && !open_edges_are_seams(mesh) {
            return Err(CoreError::InvalidParameter(format!(
                "lattice shape must be closed (watertight), but the mesh has {} open edges; close it (for example cap it) or use a B-Rep solid",
                stats.open_boundary_edges
            )));
        }
        let verts = mesh.vertices();
        let tris: Vec<[DVec3; 3]> = mesh
            .faces()
            .iter()
            .map(|f| [verts[f[0] as usize], verts[f[1] as usize], verts[f[2] as usize]])
            .collect();
        for t in &tris {
            if !t.iter().all(|p| p.is_finite()) {
                return Err(CoreError::NonFiniteCoordinate { context: "lattice shape" });
            }
        }
        let mut min = tris[0][0];
        let mut max = tris[0][0];
        for t in &tris {
            for &p in t {
                min = min.min(p);
                max = max.max(p);
            }
        }
        let diag = (max - min).length().max(1e-12);
        let mut solid = Self {
            order: (0..tris.len() as u32).collect(),
            tris,
            nodes: Vec::new(),
            min,
            max,
            // Irrational-looking fractions of the size: no lattice or mesh lands on these.
            jitter: (diag * 3.718_281_828e-9, diag * -2.414_213_562e-9),
        };
        solid.build_bvh();
        Ok(solid)
    }

    /// Lower corner of the shape's bounding box.
    pub fn bbox_min(&self) -> DVec3 {
        self.min
    }

    /// Upper corner of the shape's bounding box.
    pub fn bbox_max(&self) -> DVec3 {
        self.max
    }

    /// Length of the bounding box diagonal.
    pub fn diagonal(&self) -> f64 {
        (self.max - self.min).length()
    }

    /// Volume enclosed by the surface (absolute value, so orientation doesn't matter).
    pub fn volume(&self) -> f64 {
        self.tris
            .iter()
            .map(|t| t[0].dot(t[1].cross(t[2])))
            .sum::<f64>()
            .abs()
            / 6.0
    }

    fn tri_bounds(&self, i: u32) -> (DVec3, DVec3) {
        let t = &self.tris[i as usize];
        (t[0].min(t[1]).min(t[2]), t[0].max(t[1]).max(t[2]))
    }

    fn build_bvh(&mut self) {
        const LEAF: usize = 4;
        let centroids: Vec<DVec3> = self.tris.iter().map(|t| (t[0] + t[1] + t[2]) / 3.0).collect();
        self.nodes.push(BvhNode { min: DVec3::ZERO, max: DVec3::ZERO, start: 0, count: 0 });
        // (node index, start, end) still to fill in.
        let mut stack = vec![(0usize, 0usize, self.order.len())];
        while let Some((node, start, end)) = stack.pop() {
            let mut lo = DVec3::splat(f64::INFINITY);
            let mut hi = DVec3::splat(f64::NEG_INFINITY);
            for &i in &self.order[start..end] {
                let (a, b) = self.tri_bounds(i);
                lo = lo.min(a);
                hi = hi.max(b);
            }
            if end - start <= LEAF {
                self.nodes[node] = BvhNode { min: lo, max: hi, start: start as u32, count: (end - start) as u32 };
                continue;
            }
            let mut clo = DVec3::splat(f64::INFINITY);
            let mut chi = DVec3::splat(f64::NEG_INFINITY);
            for &i in &self.order[start..end] {
                clo = clo.min(centroids[i as usize]);
                chi = chi.max(centroids[i as usize]);
            }
            let ext = chi - clo;
            let axis = if ext.x >= ext.y && ext.x >= ext.z { 0 } else if ext.y >= ext.z { 1 } else { 2 };
            let mid = (start + end) / 2;
            self.order[start..end].select_nth_unstable_by(mid - start, |&a, &b| {
                centroids[a as usize][axis].total_cmp(&centroids[b as usize][axis]).then(a.cmp(&b))
            });
            let left = self.nodes.len();
            self.nodes.push(BvhNode { min: DVec3::ZERO, max: DVec3::ZERO, start: 0, count: 0 });
            self.nodes.push(BvhNode { min: DVec3::ZERO, max: DVec3::ZERO, start: 0, count: 0 });
            self.nodes[node] = BvhNode { min: lo, max: hi, start: left as u32, count: 0 };
            stack.push((left, start, mid));
            stack.push((left + 1, mid, end));
        }
    }

    /// Visit every triangle whose BVH leaf box passes `test`.
    fn visit(&self, test: impl Fn(DVec3, DVec3) -> bool, mut f: impl FnMut(&[DVec3; 3])) {
        let mut stack = vec![0usize];
        while let Some(n) = stack.pop() {
            let node = self.nodes[n];
            if !test(node.min, node.max) {
                continue;
            }
            if node.count > 0 {
                let s = node.start as usize;
                for &i in &self.order[s..s + node.count as usize] {
                    f(&self.tris[i as usize]);
                }
            } else {
                stack.push(node.start as usize);
                stack.push(node.start as usize + 1);
            }
        }
    }

    /// Where the ray along +x through `(y, z)` (jittered) crosses the surface: `(x, sign)` pairs,
    /// sign +1 where the surface faces +x. Unsorted.
    fn row_crossings(&self, y: f64, z: f64) -> Vec<(f64, i32)> {
        let qy = y + self.jitter.0;
        let qz = z + self.jitter.1;
        let mut out = Vec::new();
        self.visit(
            |lo, hi| qy >= lo.y && qy <= hi.y && qz >= lo.z && qz <= hi.z,
            |t| {
                let (a, b, c) = (t[0], t[1], t[2]);
                let orient = |p: DVec3, q: DVec3, ry: f64, rz: f64| (q.y - p.y) * (rz - p.z) - (q.z - p.z) * (ry - p.y);
                let d = (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y);
                if d == 0.0 {
                    return;
                }
                let l0 = orient(b, c, qy, qz) / d;
                let l1 = orient(c, a, qy, qz) / d;
                let l2 = orient(a, b, qy, qz) / d;
                if l0 < 0.0 || l1 < 0.0 || l2 < 0.0 {
                    return;
                }
                let x = l0 * a.x + l1 * b.x + l2 * c.x;
                out.push((x, if d > 0.0 { 1 } else { -1 }));
            },
        );
        out
    }

    /// Is `p` inside the shape? Points exactly on the surface may go either way.
    pub fn contains(&self, p: DVec3) -> bool {
        if p.x < self.min.x || p.y < self.min.y || p.z < self.min.z || p.x > self.max.x || p.y > self.max.y || p.z > self.max.z {
            return false;
        }
        let winding: i32 = self.row_crossings(p.y, p.z).into_iter().filter(|&(x, _)| x > p.x).map(|(_, s)| s).sum();
        winding != 0
    }

    /// Parameters `t` in (0, 1) where segment `a -> b` crosses the surface, sorted.
    pub fn segment_crossings(&self, a: DVec3, b: DVec3) -> Vec<f64> {
        let dir = b - a;
        let inv = DVec3::new(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
        let mut ts = Vec::new();
        self.visit(
            |lo, hi| {
                // Slab test of the segment against the box.
                let mut t0 = 0.0f64;
                let mut t1 = 1.0f64;
                for k in 0..3 {
                    if dir[k] == 0.0 {
                        if a[k] < lo[k] || a[k] > hi[k] {
                            return false;
                        }
                        continue;
                    }
                    let (mut ta, mut tb) = ((lo[k] - a[k]) * inv[k], (hi[k] - a[k]) * inv[k]);
                    if ta > tb {
                        std::mem::swap(&mut ta, &mut tb);
                    }
                    t0 = t0.max(ta);
                    t1 = t1.min(tb);
                    if t0 > t1 {
                        return false;
                    }
                }
                true
            },
            |t| {
                // Moller-Trumbore.
                let e1 = t[1] - t[0];
                let e2 = t[2] - t[0];
                let pv = dir.cross(e2);
                let det = e1.dot(pv);
                if det.abs() < 1e-300 {
                    return;
                }
                let inv_det = 1.0 / det;
                let tv = a - t[0];
                let u = tv.dot(pv) * inv_det;
                if !(0.0..=1.0).contains(&u) {
                    return;
                }
                let qv = tv.cross(e1);
                let v = dir.dot(qv) * inv_det;
                if v < 0.0 || u + v > 1.0 {
                    return;
                }
                let s = e2.dot(qv) * inv_det;
                if s > 0.0 && s < 1.0 {
                    ts.push(s);
                }
            },
        );
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|x, y| (*x - *y).abs() < 1e-12);
        ts
    }

    /// Is `p` within `tol` of the surface?
    pub fn is_on_surface(&self, p: DVec3, tol: f64) -> bool {
        let mut hit = false;
        self.visit(
            |lo, hi| {
                let d = (lo - p).max(p - hi).max(DVec3::ZERO);
                d.length() <= tol
            },
            |t| {
                if !hit && closest_point_on_triangle(p, t[0], t[1], t[2]).distance(p) <= tol {
                    hit = true;
                }
            },
        );
        hit
    }

    /// Signed distances to the surface on `grid` (negative inside), exact within `band` of the
    /// surface and clamped to `+-band` farther away.
    pub(crate) fn signed_distance_grid(&self, grid: &SdfGrid, band: f64) -> Vec<f32> {
        let mut dist = vec![band as f32; grid.len()];
        for t in &self.tris {
            let lo = t[0].min(t[1]).min(t[2]) - DVec3::splat(band);
            let hi = t[0].max(t[1]).max(t[2]) + DVec3::splat(band);
            let Some((a, b)) = grid.node_range(lo, hi) else { continue };
            for iz in a[2]..=b[2] {
                for iy in a[1]..=b[1] {
                    for ix in a[0]..=b[0] {
                        let p = grid.pos(ix, iy, iz);
                        let d = (closest_point_on_triangle(p, t[0], t[1], t[2]) - p).length() as f32;
                        let idx = grid.index(ix, iy, iz);
                        if d < dist[idx] {
                            dist[idx] = d;
                        }
                    }
                }
            }
        }
        // Signs from one ray per grid row along +x.
        for iz in 0..grid.nz {
            for iy in 0..grid.ny {
                let p0 = grid.pos(0, iy, iz);
                let mut xs = self.row_crossings(p0.y, p0.z);
                if xs.is_empty() {
                    continue;
                }
                xs.sort_by(|a, b| a.0.total_cmp(&b.0));
                // Winding of the part of the ray beyond each node, swept from the right.
                let mut winding: i32 = 0;
                let mut k = xs.len();
                for ix in (0..grid.nx).rev() {
                    let x = grid.min.x + ix as f64 * grid.h;
                    while k > 0 && xs[k - 1].0 > x {
                        winding += xs[k - 1].1;
                        k -= 1;
                    }
                    if winding != 0 {
                        let idx = grid.index(ix, iy, iz);
                        dist[idx] = -dist[idx];
                    }
                }
            }
        }
        dist
    }
}

/// Closest point to `p` on triangle `abc` (Ericson, Real-Time Collision Detection 5.1.5).
/// Most open edges checked one by one for [`open_edges_are_seams`]; more counts as holes.
const MAX_SEAM_EDGES: usize = 4000;

/// True when every open edge of `mesh` lies along other open edges, i.e. the cracks are
/// T-junction seams with no gap rather than holes.
fn open_edges_are_seams(mesh: &Mesh) -> bool {
    let verts = mesh.vertices();
    let mut uses: HashMap<(u32, u32), i32> = HashMap::new();
    for f in mesh.faces() {
        for k in 0..3 {
            let (a, b) = (f[k], f[(k + 1) % 3]);
            *uses.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    let open: Vec<[DVec3; 2]> =
        uses.iter().filter(|&(_, &n)| n == 1).map(|(&(a, b), _)| [verts[a as usize], verts[b as usize]]).collect();
    if open.is_empty() || open.len() > MAX_SEAM_EDGES {
        return open.is_empty();
    }
    let (mut lo, mut hi) = (verts[0], verts[0]);
    for &v in verts {
        lo = lo.min(v);
        hi = hi.max(v);
    }
    let tol_sq = ((hi - lo).length() * 1e-6).powi(2);
    open.iter().enumerate().all(|(i, e)| {
        [0.25, 0.5, 0.75].iter().all(|&t| {
            let p = e[0].lerp(e[1], t);
            open.iter().enumerate().any(|(j, o)| j != i && point_segment_dist_sq(p, o[0], o[1]) <= tol_sq)
        })
    })
}

fn closest_point_on_triangle(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> DVec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3));
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let denom = 1.0 / (va + vb + vc);
    a + ab * (vb * denom) + ac * (vc * denom)
}

// ============================================================================
// Point welding and a small deterministic RNG
// ============================================================================

/// Merges points closer than `tol` into one index (the first one seen keeps its position).
struct Welder {
    tol: f64,
    points: Vec<DVec3>,
    cells: HashMap<[i64; 3], Vec<u32>>,
}

impl Welder {
    fn new(tol: f64) -> Self {
        Self { tol: tol.max(1e-300), points: Vec::new(), cells: HashMap::new() }
    }

    fn key(&self, p: DVec3) -> [i64; 3] {
        let q = p / self.tol;
        [q.x.floor() as i64, q.y.floor() as i64, q.z.floor() as i64]
    }

    fn insert(&mut self, p: DVec3) -> u32 {
        let k = self.key(p);
        let tol_sq = self.tol * self.tol;
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    if let Some(list) = self.cells.get(&[k[0] + dx, k[1] + dy, k[2] + dz]) {
                        for &i in list {
                            if self.points[i as usize].distance_squared(p) <= tol_sq {
                                return i;
                            }
                        }
                    }
                }
            }
        }
        let i = self.points.len() as u32;
        self.points.push(p);
        self.cells.entry(k).or_default().push(i);
        i
    }
}

/// SplitMix64: small, fast and the same on every platform.
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed ^ 0x9E37_79B9_7F4A_7C15)
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in [0, 1).
    fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }

    fn in_box(&mut self, lo: DVec3, hi: DVec3) -> DVec3 {
        let r = DVec3::new(self.next_f64(), self.next_f64(), self.next_f64());
        lo + (hi - lo) * r
    }
}

// ============================================================================
// Strut lattices: unit cells and Voronoi cells
// ============================================================================

/// A unit cell that tiles space into a strut lattice.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CellType {
    /// The 12 edges of the cube.
    Cubic,
    /// Body-centred cubic: 8 struts from the cell centre to the corners.
    Bcc,
    /// `Bcc` plus the 4 vertical cube edges (stiffer along z).
    BccZ,
    /// Face-centred cubic: an X on every face (4 struts from each face centre to its corners).
    Fcc,
    /// Octet truss: `Fcc` plus an octahedron joining the face centres; every node has 12 struts.
    Octet,
    /// Diamond: every node has 4 struts at tetrahedral angles (bending-dominated, very open).
    Diamond,
    /// Kelvin foam: the edges of truncated octahedra packed body-centred, 3 struts per node.
    Kelvin,
}

impl CellType {
    pub const NAMES: &'static str = "cubic, bcc, bccz, fcc, octet, diamond, kelvin";

    /// Struts of one cell as pairs of corners in quarter-cell units (0..=4 on each axis).
    fn template(self) -> Vec<([i64; 3], [i64; 3])> {
        let corners: Vec<[i64; 3]> = (0..8).map(|i| [4 * (i & 1), 4 * ((i >> 1) & 1), 4 * ((i >> 2) & 1)]).collect();
        let cube_edges = || {
            let mut e = Vec::new();
            for &a in &corners {
                for &b in &corners {
                    let diff = (0..3).filter(|&k| a[k] != b[k]).count();
                    if diff == 1 && a < b {
                        e.push((a, b));
                    }
                }
            }
            e
        };
        // Face centres and the 4 corners of each face.
        let face_xs = || {
            let mut e = Vec::new();
            for axis in 0..3 {
                for side in [0, 4] {
                    let mut c = [2, 2, 2];
                    c[axis] = side;
                    for &k in &corners {
                        if k[axis] == side {
                            e.push((c, k));
                        }
                    }
                }
            }
            e
        };
        match self {
            CellType::Cubic => cube_edges(),
            CellType::Bcc => corners.iter().map(|&k| ([2, 2, 2], k)).collect(),
            CellType::BccZ => {
                let mut e: Vec<_> = corners.iter().map(|&k| ([2, 2, 2], k)).collect();
                e.extend(cube_edges().into_iter().filter(|(a, b)| a[0] == b[0] && a[1] == b[1]));
                e
            }
            CellType::Fcc => face_xs(),
            CellType::Octet => {
                let mut e = face_xs();
                let mut centres: Vec<[i64; 3]> = Vec::new();
                for axis in 0..3 {
                    for side in [0, 4] {
                        let mut c = [2, 2, 2];
                        c[axis] = side;
                        centres.push(c);
                    }
                }
                for (i, a) in centres.iter().enumerate() {
                    for b in &centres[i + 1..] {
                        // Adjacent faces (not opposite ones): the octahedron edges.
                        let d: i64 = (0..3).map(|k| (a[k] - b[k]).pow(2)).sum();
                        if d == 8 {
                            e.push((*a, *b));
                        }
                    }
                }
                e
            }
            CellType::Diamond => {
                let bonds: [([i64; 3], [[i64; 3]; 4]); 4] = [
                    ([1, 1, 1], [[0, 0, 0], [2, 2, 0], [2, 0, 2], [0, 2, 2]]),
                    ([3, 3, 1], [[4, 4, 0], [2, 2, 0], [4, 2, 2], [2, 4, 2]]),
                    ([3, 1, 3], [[4, 0, 4], [2, 0, 2], [4, 2, 2], [2, 2, 4]]),
                    ([1, 3, 3], [[0, 4, 4], [0, 2, 2], [2, 2, 4], [2, 4, 2]]),
                ];
                bonds.iter().flat_map(|(a, bs)| bs.iter().map(move |b| (*a, *b))).collect()
            }
            CellType::Kelvin => {
                // Truncated octahedron around the cell centre: all permutations of (0, +-1, +-2).
                let mut verts: Vec<[i64; 3]> = Vec::new();
                for perm in [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]] {
                    for s1 in [-1, 1] {
                        for s2 in [-1, 1] {
                            let vals = [0, s1, 2 * s2];
                            let mut v = [0; 3];
                            for k in 0..3 {
                                v[perm[k]] = vals[k] + 2;
                            }
                            if !verts.contains(&v) {
                                verts.push(v);
                            }
                        }
                    }
                }
                let mut e = Vec::new();
                for (i, a) in verts.iter().enumerate() {
                    for b in &verts[i + 1..] {
                        let d: i64 = (0..3).map(|k| (a[k] - b[k]).pow(2)).sum();
                        if d == 2 {
                            e.push((*a, *b));
                        }
                    }
                }
                e
            }
        }
    }
}

impl FromStr for CellType {
    type Err = CoreError;
    fn from_str(s: &str) -> Result<Self> {
        Ok(match s.trim().to_ascii_lowercase().as_str() {
            "cubic" | "cube" | "simple_cubic" => CellType::Cubic,
            "bcc" => CellType::Bcc,
            "bccz" | "bcc_z" => CellType::BccZ,
            "fcc" => CellType::Fcc,
            "octet" | "octet_truss" => CellType::Octet,
            "diamond" => CellType::Diamond,
            "kelvin" | "truncated_octahedron" => CellType::Kelvin,
            other => {
                return Err(CoreError::InvalidParameter(format!(
                    "unknown lattice cell '{other}'; use one of {}",
                    CellType::NAMES
                )));
            }
        })
    }
}

/// How struts are trimmed to the shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrimMode {
    /// Cut struts where they cross the surface and keep the parts inside.
    Clip,
    /// Keep only whole struts that lie inside.
    Inside,
    /// No trimming: whole cells covering the shape's bounding box.
    None,
}

impl FromStr for TrimMode {
    type Err = CoreError;
    fn from_str(s: &str) -> Result<Self> {
        Ok(match s.trim().to_ascii_lowercase().as_str() {
            "clip" => TrimMode::Clip,
            "inside" => TrimMode::Inside,
            "none" => TrimMode::None,
            other => {
                return Err(CoreError::InvalidParameter(format!(
                    "unknown lattice trim '{other}'; use clip, inside or none"
                )));
            }
        })
    }
}

/// A strut lattice ready for `multipipe`, `lattice_mesh`, `brep_pipe` or `truss_analysis`.
#[derive(Debug, Clone, Default)]
pub struct StrutLattice {
    /// Struts as straight segments.
    pub struts: Vec<[DVec3; 2]>,
    /// Every strut end, once each.
    pub nodes: Vec<DVec3>,
    /// Strut ends made by cutting at the shape's surface (useful as supports), once each.
    pub surface_nodes: Vec<DVec3>,
}

impl StrutLattice {
    /// The struts as 2-point polylines.
    pub fn curves(&self) -> Result<Vec<Polyline>> {
        self.struts.iter().map(|s| Polyline::new(vec![s[0], s[1]], false)).collect()
    }
}

fn check_count(n: usize, limit: usize, what: &str) -> Result<()> {
    if n > limit {
        return Err(CoreError::InvalidParameter(format!(
            "{what} ({n}) exceeds the limit of {limit}; use bigger cells, fewer points or a smaller shape"
        )));
    }
    Ok(())
}

/// Struts of `cell` tiling every cell (sizes `size`, a lattice node at `origin`) that touches
/// the box `[lo, hi]`. Struts shared by neighbouring cells appear once.
pub fn unit_cell_struts(cell: CellType, origin: DVec3, size: DVec3, lo: DVec3, hi: DVec3) -> Result<Vec<[DVec3; 2]>> {
    for k in 0..3 {
        if !size[k].is_finite() || size[k] <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "lattice cell size must be > 0 on every axis, got [{}, {}, {}]",
                size.x, size.y, size.z
            )));
        }
    }
    if !origin.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context: "lattice origin" });
    }
    let i0 = ((lo - origin) / size).floor();
    let i1 = ((hi - origin) / size).ceil();
    let counts = (i1 - i0).max(DVec3::ONE);
    let total = counts.x * counts.y * counts.z;
    if !total.is_finite() || total > MAX_LATTICE_CELLS as f64 {
        return Err(CoreError::InvalidParameter(format!(
            "lattice needs {} x {} x {} cells, over the limit of {MAX_LATTICE_CELLS}; use bigger cells",
            counts.x, counts.y, counts.z
        )));
    }
    if i0.abs().max_element() > 1e12 {
        return Err(CoreError::InvalidParameter("lattice origin is too far from the shape for its cell size".into()));
    }
    let template = cell.template();
    let start = [i0.x as i64, i0.y as i64, i0.z as i64];
    let n = [counts.x as i64, counts.y as i64, counts.z as i64];
    check_count((total as usize).saturating_mul(template.len()), MAX_LATTICE_STRUTS * 4, "lattice strut count before trimming")?;
    let quarter = size / 4.0;
    let to_point = |q: [i64; 3]| origin + DVec3::new(q[0] as f64, q[1] as f64, q[2] as f64) * quarter;
    let mut seen: HashSet<([i64; 3], [i64; 3])> = HashSet::new();
    let mut struts = Vec::new();
    for cz in start[2]..start[2] + n[2] {
        for cy in start[1]..start[1] + n[1] {
            for cx in start[0]..start[0] + n[0] {
                let base = [4 * cx, 4 * cy, 4 * cz];
                for &(a, b) in &template {
                    let pa = [base[0] + a[0], base[1] + a[1], base[2] + a[2]];
                    let pb = [base[0] + b[0], base[1] + b[1], base[2] + b[2]];
                    let key = if pa <= pb { (pa, pb) } else { (pb, pa) };
                    if seen.insert(key) {
                        struts.push([to_point(key.0), to_point(key.1)]);
                    }
                }
            }
        }
    }
    check_count(struts.len(), MAX_LATTICE_STRUTS, "lattice strut count")?;
    Ok(struts)
}

/// A convex polyhedron as a list of planar polygon faces.
type Polyhedron = Vec<Vec<DVec3>>;

fn box_polyhedron(lo: DVec3, hi: DVec3) -> Polyhedron {
    let p = |x: bool, y: bool, z: bool| DVec3::new(if x { hi.x } else { lo.x }, if y { hi.y } else { lo.y }, if z { hi.z } else { lo.z });
    vec![
        vec![p(false, false, false), p(false, true, false), p(true, true, false), p(true, false, false)],
        vec![p(false, false, true), p(true, false, true), p(true, true, true), p(false, true, true)],
        vec![p(false, false, false), p(true, false, false), p(true, false, true), p(false, false, true)],
        vec![p(false, true, false), p(false, true, true), p(true, true, true), p(true, true, false)],
        vec![p(false, false, false), p(false, false, true), p(false, true, true), p(false, true, false)],
        vec![p(true, false, false), p(true, true, false), p(true, true, true), p(true, false, true)],
    ]
}

/// Keep the part of `poly` where `n . x <= d`.
fn clip_polyhedron(poly: &Polyhedron, n: DVec3, d: f64, eps: f64) -> Polyhedron {
    let side = |p: DVec3| n.dot(p) - d;
    if poly.iter().all(|f| f.iter().all(|&p| side(p) <= eps)) {
        return poly.clone();
    }
    let mut out: Polyhedron = Vec::with_capacity(poly.len() + 1);
    let mut cap: Vec<DVec3> = Vec::new();
    for face in poly {
        let mut kept = Vec::with_capacity(face.len() + 2);
        for i in 0..face.len() {
            let a = face[i];
            let b = face[(i + 1) % face.len()];
            let (sa, sb) = (side(a), side(b));
            if sa <= eps {
                kept.push(a);
                if sa.abs() <= eps {
                    cap.push(a);
                }
            }
            if (sa < -eps && sb > eps) || (sa > eps && sb < -eps) {
                let x = a + (b - a) * (sa / (sa - sb));
                kept.push(x);
                cap.push(x);
            }
        }
        if kept.len() >= 3 {
            out.push(kept);
        }
    }
    // Order the cap's points around their centre in the cutting plane.
    let mut uniq: Vec<DVec3> = Vec::new();
    for p in cap {
        if !uniq.iter().any(|q| q.distance_squared(p) <= eps * eps) {
            uniq.push(p);
        }
    }
    if uniq.len() >= 3 {
        let c = uniq.iter().copied().sum::<DVec3>() / uniq.len() as f64;
        let u = n.any_orthonormal_vector();
        let v = n.cross(u);
        uniq.sort_by(|a, b| {
            let (pa, pb) = (*a - c, *b - c);
            pa.dot(v).atan2(pa.dot(u)).total_cmp(&pb.dot(v).atan2(pb.dot(u)))
        });
        out.push(uniq);
    }
    out
}

/// Edges of the 3D Voronoi diagram of `seeds` inside the box `[lo, hi]` (cells are cut by the
/// box). Vertices closer than `merge` are merged, which removes very short edges.
pub fn voronoi_struts(seeds: &[DVec3], lo: DVec3, hi: DVec3, merge: f64) -> Result<Vec<[DVec3; 2]>> {
    check_count(seeds.len(), MAX_LATTICE_POINTS, "Voronoi seed count")?;
    let diag = (hi - lo).length();
    if !(diag.is_finite() && diag > 0.0) {
        return Err(CoreError::InvalidParameter("Voronoi box must have a finite, non-zero size".into()));
    }
    let eps = diag * 1e-10;
    // Distinct seeds inside the box.
    let mut seed_weld = Welder::new(diag * 1e-9);
    let mut pts: Vec<DVec3> = Vec::new();
    for &s in seeds {
        if !s.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "Voronoi seed" });
        }
        if s.cmplt(lo).any() || s.cmpgt(hi).any() {
            continue;
        }
        let before = seed_weld.points.len();
        seed_weld.insert(s);
        if seed_weld.points.len() > before {
            pts.push(s);
        }
    }
    if pts.is_empty() {
        return Err(CoreError::InvalidParameter(
            "voronoi_lattice needs at least one seed point inside the shape's bounding box".into(),
        ));
    }
    // Uniform grid of seeds for nearest-first neighbour search.
    let ext = hi - lo;
    let cs = ((ext.x * ext.y * ext.z).max(diag * diag * diag * 1e-9) / pts.len() as f64).cbrt().max(diag * 1e-6);
    let dims = [
        ((ext.x / cs).ceil() as i64).max(1),
        ((ext.y / cs).ceil() as i64).max(1),
        ((ext.z / cs).ceil() as i64).max(1),
    ];
    let cell_of = |p: DVec3| -> [i64; 3] {
        let q = (p - lo) / cs;
        [
            (q.x.floor() as i64).clamp(0, dims[0] - 1),
            (q.y.floor() as i64).clamp(0, dims[1] - 1),
            (q.z.floor() as i64).clamp(0, dims[2] - 1),
        ]
    };
    let mut buckets: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    for (i, &p) in pts.iter().enumerate() {
        buckets.entry(cell_of(p)).or_default().push(i as u32);
    }
    let max_ring = dims[0].max(dims[1]).max(dims[2]);

    let mut weld = Welder::new(merge.max(diag * 1e-9));
    let mut edges: Vec<(u32, u32)> = Vec::new();
    let mut seen: HashSet<(u32, u32)> = HashSet::new();
    for (i, &s) in pts.iter().enumerate() {
        let mut poly = box_polyhedron(lo, hi);
        let home = cell_of(s);
        let mut ring = 0i64;
        loop {
            for dz in -ring..=ring {
                for dy in -ring..=ring {
                    for dx in -ring..=ring {
                        if dx.abs().max(dy.abs()).max(dz.abs()) != ring {
                            continue;
                        }
                        let key = [home[0] + dx, home[1] + dy, home[2] + dz];
                        let Some(list) = buckets.get(&key) else { continue };
                        for &j in list {
                            if j as usize == i {
                                continue;
                            }
                            let o = pts[j as usize];
                            let n = (o - s).normalize();
                            let d = n.dot((o + s) * 0.5);
                            poly = clip_polyhedron(&poly, n, d, eps);
                        }
                    }
                }
            }
            // Farthest vertex of the cell so far: no seed farther than twice that can cut it.
            let reach = poly.iter().flatten().map(|p| p.distance(s)).fold(0.0f64, f64::max);
            if ring as f64 * cs >= 2.0 * reach || ring > max_ring {
                break;
            }
            ring += 1;
        }
        for face in &poly {
            for k in 0..face.len() {
                let a = weld.insert(face[k]);
                let b = weld.insert(face[(k + 1) % face.len()]);
                if a == b {
                    continue;
                }
                let key = (a.min(b), a.max(b));
                if seen.insert(key) {
                    edges.push(key);
                }
            }
        }
        check_count(edges.len(), MAX_LATTICE_STRUTS * 4, "Voronoi edge count")?;
    }
    Ok(edges.into_iter().map(|(a, b)| [weld.points[a as usize], weld.points[b as usize]]).collect())
}

/// Trim struts to `solid`. Pieces cut at the surface shorter than `min_length` are dropped.
pub fn trim_struts(raw: &[[DVec3; 2]], solid: &Solid, mode: TrimMode, min_length: f64) -> Result<StrutLattice> {
    let mut struts = Vec::new();
    let mut cut_points = Vec::new();
    let on_tol = solid.diagonal() * 1e-7;
    // A strut lying in the surface itself (e.g. a cell edge on a box face) is part of the fill.
    let keep = |mid: DVec3| solid.contains(mid) || solid.is_on_surface(mid, on_tol);
    for &[a, b] in raw {
        match mode {
            TrimMode::None => struts.push([a, b]),
            TrimMode::Inside => {
                if solid.segment_crossings(a, b).is_empty() && keep((a + b) * 0.5) {
                    struts.push([a, b]);
                }
            }
            TrimMode::Clip => {
                let ts = solid.segment_crossings(a, b);
                if ts.is_empty() {
                    if keep((a + b) * 0.5) {
                        struts.push([a, b]);
                    }
                    continue;
                }
                let mut bounds = Vec::with_capacity(ts.len() + 2);
                bounds.push(0.0);
                bounds.extend(ts.iter().copied());
                bounds.push(1.0);
                for w in bounds.windows(2) {
                    let (t0, t1) = (w[0], w[1]);
                    let p0 = a.lerp(b, t0);
                    let p1 = a.lerp(b, t1);
                    if p0.distance(p1) < min_length.max(1e-300) {
                        continue;
                    }
                    if !keep(a.lerp(b, 0.5 * (t0 + t1))) {
                        continue;
                    }
                    struts.push([p0, p1]);
                    if t0 > 0.0 {
                        cut_points.push(p0);
                    }
                    if t1 < 1.0 {
                        cut_points.push(p1);
                    }
                }
            }
        }
    }
    check_count(struts.len(), MAX_LATTICE_STRUTS, "lattice strut count")?;
    let tol = solid.diagonal() * 1e-9;
    let mut node_weld = Welder::new(tol);
    for s in &struts {
        node_weld.insert(s[0]);
        node_weld.insert(s[1]);
    }
    let mut surface_weld = Welder::new(tol);
    for p in cut_points {
        surface_weld.insert(p);
    }
    if mode != TrimMode::None {
        // Lattice nodes that fall exactly on the surface (e.g. a cell face lying on a box face)
        // touch it as much as cut points do.
        for &p in &node_weld.points {
            if solid.is_on_surface(p, on_tol) {
                surface_weld.insert(p);
            }
        }
    }
    Ok(StrutLattice { struts, nodes: node_weld.points, surface_nodes: surface_weld.points })
}

/// Fill `solid` with a unit-cell strut lattice. `min_length <= 0` means 10% of the smallest
/// cell size.
pub fn unit_cell_lattice(solid: &Solid, cell: CellType, size: DVec3, origin: DVec3, trim: TrimMode, min_length: f64) -> Result<StrutLattice> {
    let raw = unit_cell_struts(cell, origin, size, solid.bbox_min(), solid.bbox_max())?;
    let min_length = if min_length > 0.0 { min_length } else { 0.1 * size.min_element() };
    trim_struts(&raw, solid, trim, min_length)
}

/// Fill `solid` with the edges of the Voronoi cells of `seeds`. `min_length <= 0` means 5% of
/// the mean seed spacing. Voronoi vertices closer than `min_length` are merged first.
pub fn voronoi_lattice(solid: &Solid, seeds: &[DVec3], trim: TrimMode, min_length: f64) -> Result<StrutLattice> {
    let (lo, hi) = (solid.bbox_min(), solid.bbox_max());
    let spacing = (solid.volume().max(1e-300) / seeds.len().max(1) as f64).cbrt();
    let min_length = if min_length > 0.0 { min_length } else { 0.05 * spacing };
    // Pad the box so cells cut by it lie outside the shape and the trim removes their faces.
    let pad = if trim == TrimMode::None { DVec3::ZERO } else { DVec3::splat(0.02 * solid.diagonal()) };
    let raw = voronoi_struts(seeds, lo - pad, hi + pad, min_length)?;
    trim_struts(&raw, solid, trim, min_length)
}

/// `count` seeded random points inside `solid`. With `even`, each point is the best of several
/// candidates (the one farthest from the points so far), which spreads them out evenly.
pub fn populate_solid(solid: &Solid, count: usize, seed: u64, even: bool) -> Result<Vec<DVec3>> {
    check_count(count, MAX_LATTICE_POINTS, "populate_solid count")?;
    let (lo, hi) = (solid.bbox_min(), solid.bbox_max());
    let mut rng = Rng::new(seed);
    let max_tries = count.saturating_mul(2000).max(100_000);
    let mut tries = 0usize;
    let mut sample = |rng: &mut Rng| -> Result<DVec3> {
        loop {
            tries += 1;
            if tries > max_tries {
                return Err(CoreError::InvalidParameter(
                    "populate_solid could not find points inside the shape; is it a thin or empty solid?".into(),
                ));
            }
            let p = rng.in_box(lo, hi);
            if solid.contains(p) {
                return Ok(p);
            }
        }
    };
    if !even {
        return (0..count).map(|_| sample(&mut rng)).collect();
    }
    const CANDIDATES: usize = 10;
    let spacing = (solid.volume().max(1e-300) / count.max(1) as f64).cbrt();
    let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    let key = |p: DVec3| {
        let q = (p - lo) / spacing;
        [q.x.floor() as i64, q.y.floor() as i64, q.z.floor() as i64]
    };
    let mut pts: Vec<DVec3> = Vec::with_capacity(count);
    for _ in 0..count {
        let mut best = DVec3::ZERO;
        let mut best_d = -1.0f64;
        for _ in 0..CANDIDATES {
            let c = sample(&mut rng)?;
            let k = key(c);
            let mut d = f64::INFINITY;
            for dz in -2..=2 {
                for dy in -2..=2 {
                    for dx in -2..=2 {
                        if let Some(list) = grid.get(&[k[0] + dx, k[1] + dy, k[2] + dz]) {
                            for &i in list {
                                d = d.min(pts[i as usize].distance_squared(c));
                            }
                        }
                    }
                }
            }
            if d > best_d {
                best_d = d;
                best = c;
            }
        }
        grid.entry(key(best)).or_default().push(pts.len() as u32);
        pts.push(best);
    }
    Ok(pts)
}

// ============================================================================
// Thickening and surface lattices
// ============================================================================

fn check_mesh_params(blend: f64, voxel_size: f64, skin: f64) -> Result<()> {
    if !blend.is_finite() || blend < 0.0 {
        return Err(CoreError::InvalidParameter(format!("lattice blend must be >= 0, got {blend}")));
    }
    if !voxel_size.is_finite() || voxel_size <= 0.0 {
        return Err(CoreError::InvalidParameter(format!("lattice voxel_size must be > 0, got {voxel_size}")));
    }
    if !skin.is_finite() || skin < 0.0 {
        return Err(CoreError::InvalidParameter(format!("lattice skin must be >= 0, got {skin}")));
    }
    Ok(())
}

/// Polynomial smooth minimum with blend radius `k`.
fn smin(a: f32, b: f32, k: f32) -> f32 {
    if k <= 1e-9 {
        return a.min(b);
    }
    let h = ((k - (a - b).abs()).max(0.0)) / k;
    a.min(b) - 0.25 * k * h * h
}

/// Clip `field` to the shape, add a skin of thickness `skin` inside its surface (blended with
/// radius `blend`) and extract the mesh.
fn finish_in_shape(grid: &SdfGrid, mut field: Vec<f32>, shape: &[f32], skin: f64, blend: f64, smooth_iters: usize) -> Result<Mesh> {
    let (k, t) = (blend as f32, skin as f32);
    for (f, &s) in field.iter_mut().zip(shape) {
        let mut v = f.max(s);
        if skin > 0.0 {
            v = smin(v, s.max(-s - t), k);
        }
        // Clip again so a blend can't bulge out of the shape.
        *f = v.max(s);
    }
    let mesh = marching_tetrahedra(grid, &field)?;
    if mesh.faces().is_empty() {
        return Err(CoreError::InvalidParameter(
            "the lattice left nothing inside the shape; check the cell size, radius and shape".into(),
        ));
    }
    if smooth_iters > 0 { mesh.smooth_taubin(smooth_iters, 0.45) } else { Ok(mesh) }
}

/// Extract the surface `field = 0` (negative inside) by marching tetrahedra over the Kuhn
/// split of every grid cube into 6 tetrahedra. Unlike surface nets, this is a closed 2-manifold
/// for any field, including the saddles of minimal surfaces and thin clipped slivers.
fn marching_tetrahedra(grid: &SdfGrid, field: &[f32]) -> Result<Mesh> {
    // Corner `c` of a cube is offset `(c & 1, c >> 1 & 1, c >> 2 & 1)`; each tetrahedron walks
    // from corner 0 to corner 7 along the axes in one order, so neighbouring cubes agree on
    // every shared face diagonal.
    const TETS: [[usize; 4]; 6] = [[0, 1, 3, 7], [0, 1, 5, 7], [0, 2, 3, 7], [0, 2, 6, 7], [0, 4, 5, 7], [0, 4, 6, 7]];
    let mut vertices: Vec<DVec3> = Vec::new();
    let mut faces: Vec<[u32; 3]> = Vec::new();
    let mut edge_vertex: HashMap<(usize, usize), u32> = HashMap::new();
    let inside = |v: f32| v < 0.0;
    for iz in 0..grid.nz - 1 {
        for iy in 0..grid.ny - 1 {
            for ix in 0..grid.nx - 1 {
                let mut idx = [0usize; 8];
                let mut mask = 0u8;
                for (c, slot) in idx.iter_mut().enumerate() {
                    *slot = grid.index(ix + (c & 1), iy + ((c >> 1) & 1), iz + ((c >> 2) & 1));
                    if inside(field[*slot]) {
                        mask |= 1 << c;
                    }
                }
                if mask == 0 || mask == 0xFF {
                    continue;
                }
                let corner = |c: usize| grid.pos(ix + (c & 1), iy + ((c >> 1) & 1), iz + ((c >> 2) & 1));
                for tet in TETS {
                    let ins: Vec<usize> = tet.iter().copied().filter(|&c| mask & (1 << c) != 0).collect();
                    let outs: Vec<usize> = tet.iter().copied().filter(|&c| mask & (1 << c) == 0).collect();
                    if ins.is_empty() || outs.is_empty() {
                        continue;
                    }
                    let mut vert = |a: usize, b: usize| -> Result<u32> {
                        let (ga, gb) = (idx[a], idx[b]);
                        let key = (ga.min(gb), ga.max(gb));
                        if let Some(&v) = edge_vertex.get(&key) {
                            return Ok(v);
                        }
                        let (va, vb) = (field[ga] as f64, field[gb] as f64);
                        // Keep crossings off the corners so no two vertices coincide.
                        let t = (va / (va - vb)).clamp(1e-3, 1.0 - 1e-3);
                        let p = corner(a).lerp(corner(b), t);
                        let v = u32::try_from(vertices.len()).map_err(|_| CoreError::VertexOverflow)?;
                        vertices.push(p);
                        edge_vertex.insert(key, v);
                        Ok(v)
                    };
                    let loop_ids: Vec<u32> = match (ins.len(), outs.len()) {
                        (1, 3) => vec![vert(ins[0], outs[0])?, vert(ins[0], outs[1])?, vert(ins[0], outs[2])?],
                        (3, 1) => vec![vert(ins[0], outs[0])?, vert(ins[1], outs[0])?, vert(ins[2], outs[0])?],
                        _ => vec![vert(ins[0], outs[0])?, vert(ins[0], outs[1])?, vert(ins[1], outs[1])?, vert(ins[1], outs[0])?],
                    };
                    let centroid = |cs: &[usize]| cs.iter().map(|&c| corner(c)).sum::<DVec3>() / cs.len() as f64;
                    let outward = centroid(&outs) - centroid(&ins);
                    let mut emit = |a: u32, b: u32, c: u32| {
                        let (pa, pb, pc) = (vertices[a as usize], vertices[b as usize], vertices[c as usize]);
                        if (pb - pa).cross(pc - pa).dot(outward) >= 0.0 {
                            faces.push([a, b, c]);
                        } else {
                            faces.push([a, c, b]);
                        }
                    };
                    emit(loop_ids[0], loop_ids[1], loop_ids[2]);
                    if loop_ids.len() == 4 {
                        emit(loop_ids[0], loop_ids[2], loop_ids[3]);
                    }
                }
            }
        }
    }
    Mesh::new(vertices, faces)
}

/// Thicken `curves` (one radius per curve) into one watertight mesh. With a `shape`, the lattice
/// is cut exactly at the shape's surface and, with `skin > 0`, joined to a closed skin of that
/// thickness inside the surface, so the result is a printable part. Without a shape it is
/// `multipipe`.
pub fn lattice_mesh(curves: &[Polyline], radii: &[f64], shape: Option<&Solid>, skin: f64, blend: f64, voxel_size: f64, smooth_iters: usize) -> Result<Mesh> {
    check_mesh_params(blend, voxel_size, skin)?;
    let Some(solid) = shape else {
        if skin > 0.0 {
            return Err(CoreError::InvalidParameter("lattice_mesh skin needs a shape to follow; wire `shape` or set skin to 0".into()));
        }
        return multipipe_radii(curves, radii, blend, voxel_size, smooth_iters);
    };
    if radii.len() != curves.len() {
        return Err(CoreError::InvalidParameter(format!(
            "lattice_mesh got {} radii for {} curves; give one radius per curve",
            radii.len(),
            curves.len()
        )));
    }
    let mut segs: Vec<(DVec3, DVec3, f64)> = Vec::new();
    for (curve, &r) in curves.iter().zip(radii) {
        if !r.is_finite() || r <= 0.0 {
            return Err(CoreError::InvalidParameter(format!("lattice_mesh radius must be > 0, got {r}")));
        }
        segs.extend(extract_segments(std::slice::from_ref(curve)).into_iter().map(|(a, b)| (a, b, r)));
    }
    if segs.is_empty() && skin == 0.0 {
        return Err(CoreError::InvalidParameter("lattice_mesh needs at least one strut, or a skin".into()));
    }
    let margin = blend + voxel_size * 2.5;
    let pad = DVec3::splat(margin + voxel_size * 2.0);
    let (mut lo, mut hi) = (solid.bbox_min() - pad, solid.bbox_max() + pad);
    if skin == 0.0 {
        // Only the part of the box where struts are matters.
        let max_r = segs.iter().map(|s| s.2).fold(0.0, f64::max);
        let mut slo = DVec3::splat(f64::INFINITY);
        let mut shi = DVec3::splat(f64::NEG_INFINITY);
        for &(a, b, _) in &segs {
            slo = slo.min(a).min(b);
            shi = shi.max(a).max(b);
        }
        lo = lo.max(slo - pad - DVec3::splat(max_r));
        hi = hi.min(shi + pad + DVec3::splat(max_r));
        if lo.cmpgt(hi).any() {
            return Err(CoreError::InvalidParameter("lattice_mesh struts lie outside the shape".into()));
        }
    }
    let grid = SdfGrid::new(lo, hi, voxel_size, "lattice_mesh")?;
    let band = (skin + margin) as f32;
    let field = if segs.is_empty() { vec![band; grid.len()] } else { capsule_sdf(&grid, &segs, blend, margin, band) };
    let shape_sdf = solid.signed_distance_grid(&grid, skin + margin);
    finish_in_shape(&grid, field, &shape_sdf, skin, blend, smooth_iters)
}

/// A triply periodic minimal surface family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TpmsType {
    Gyroid,
    SchwarzP,
    /// Schwarz D.
    Diamond,
    Neovius,
}

impl TpmsType {
    pub const NAMES: &'static str = "gyroid, schwarz_p, diamond, neovius";

    /// Value and gradient at phase `(x, y, z)` (radians).
    fn eval(self, p: DVec3) -> (f64, DVec3) {
        let (sx, cx) = p.x.sin_cos();
        let (sy, cy) = p.y.sin_cos();
        let (sz, cz) = p.z.sin_cos();
        match self {
            TpmsType::Gyroid => (
                sx * cy + sy * cz + sz * cx,
                DVec3::new(cx * cy - sz * sx, -sx * sy + cy * cz, -sy * sz + cz * cx),
            ),
            TpmsType::SchwarzP => (cx + cy + cz, DVec3::new(-sx, -sy, -sz)),
            TpmsType::Diamond => (
                sx * sy * sz + sx * cy * cz + cx * sy * cz + cx * cy * sz,
                DVec3::new(
                    cx * sy * sz + cx * cy * cz - sx * sy * cz - sx * cy * sz,
                    sx * cy * sz - sx * sy * cz + cx * cy * cz - cx * sy * sz,
                    sx * sy * cz - sx * cy * sz - cx * sy * sz + cx * cy * cz,
                ),
            ),
            TpmsType::Neovius => (
                3.0 * (cx + cy + cz) + 4.0 * cx * cy * cz,
                DVec3::new(-3.0 * sx - 4.0 * sx * cy * cz, -3.0 * sy - 4.0 * cx * sy * cz, -3.0 * sz - 4.0 * cx * cy * sz),
            ),
        }
    }
}

impl FromStr for TpmsType {
    type Err = CoreError;
    fn from_str(s: &str) -> Result<Self> {
        Ok(match s.trim().to_ascii_lowercase().as_str() {
            "gyroid" => TpmsType::Gyroid,
            "schwarz_p" | "schwarzp" | "primitive" => TpmsType::SchwarzP,
            "diamond" | "schwarz_d" => TpmsType::Diamond,
            "neovius" => TpmsType::Neovius,
            other => {
                return Err(CoreError::InvalidParameter(format!(
                    "unknown surface '{other}'; use one of {}",
                    TpmsType::NAMES
                )));
            }
        })
    }
}

/// Settings for [`tpms_lattice`].
#[derive(Debug, Clone, Copy)]
pub struct TpmsSpec {
    pub surface: TpmsType,
    /// Size of one period along each axis.
    pub cell: DVec3,
    /// Where the pattern starts.
    pub origin: DVec3,
    /// `true`: a wall of `thickness` around the surface; `false`: the solid on one side of it,
    /// moved out by `offset` (0 splits space in two halves for the symmetric surfaces).
    pub sheet: bool,
    pub thickness: f64,
    pub offset: f64,
    pub skin: f64,
    pub blend: f64,
    pub voxel_size: f64,
    pub smooth_iters: usize,
}

/// Fill `solid` with a triply periodic minimal surface lattice (sheet or network), cut at the
/// surface, with an optional skin. Distances are `f / |grad f|`, so `thickness`, `offset` and
/// `skin` are in model units.
pub fn tpms_lattice(solid: &Solid, spec: TpmsSpec) -> Result<Mesh> {
    let TpmsSpec { surface, cell, origin, sheet, thickness, offset, skin, blend, voxel_size, smooth_iters } = spec;
    check_mesh_params(blend, voxel_size, skin)?;
    for k in 0..3 {
        if !cell[k].is_finite() || cell[k] <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "tpms_lattice cell size must be > 0 on every axis, got [{}, {}, {}]",
                cell.x, cell.y, cell.z
            )));
        }
    }
    if !origin.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context: "tpms_lattice origin" });
    }
    if sheet && (!thickness.is_finite() || thickness <= 0.0) {
        return Err(CoreError::InvalidParameter(format!("tpms_lattice sheet thickness must be > 0, got {thickness}")));
    }
    if !offset.is_finite() {
        return Err(CoreError::InvalidParameter("tpms_lattice offset must be finite".into()));
    }
    if sheet && thickness < 1.5 * voxel_size {
        return Err(CoreError::InvalidParameter(format!(
            "tpms_lattice sheet thickness {thickness} is thinner than 1.5 voxels ({}); lower voxel_size",
            1.5 * voxel_size
        )));
    }
    let margin = blend + voxel_size * 2.5;
    let pad = DVec3::splat(margin + voxel_size * 2.0);
    let grid = SdfGrid::new(solid.bbox_min() - pad, solid.bbox_max() + pad, voxel_size, "tpms_lattice")?;
    let w = DVec3::splat(std::f64::consts::TAU) / cell;
    let band = (cell.max_element()).max(thickness.abs() + offset.abs() + margin);
    let mut field = Vec::with_capacity(grid.len());
    for iz in 0..grid.nz {
        for iy in 0..grid.ny {
            for ix in 0..grid.nx {
                let p = grid.pos(ix, iy, iz);
                let (f, g) = surface.eval((p - origin) * w);
                let gl = (g * w).length();
                let d = if gl > 1e-12 { (f / gl).clamp(-band, band) } else { band.copysign(f) };
                let v = if sheet { d.abs() - 0.5 * thickness } else { d - offset };
                field.push(v as f32);
            }
        }
    }
    let shape_sdf = solid.signed_distance_grid(&grid, skin + margin);
    finish_in_shape(&grid, field, &shape_sdf, skin, blend, smooth_iters)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(size: f64) -> Solid {
        Solid::from_mesh(&Mesh::box_centered(DVec3::ZERO, DVec3::splat(size)).unwrap()).unwrap()
    }

    #[test]
    fn solid_inside_test_and_crossings() {
        let s = cube(2.0);
        assert!(s.contains(DVec3::ZERO));
        assert!(s.contains(DVec3::new(0.99, -0.99, 0.5)));
        assert!(!s.contains(DVec3::new(1.01, 0.0, 0.0)));
        assert!(!s.contains(DVec3::new(0.0, 0.0, -3.0)));
        let ts = s.segment_crossings(DVec3::new(-2.0, 0.1, 0.2), DVec3::new(2.0, 0.1, 0.2));
        assert_eq!(ts.len(), 2);
        assert!((ts[0] - 0.25).abs() < 1e-12 && (ts[1] - 0.75).abs() < 1e-12);
        assert!((s.volume() - 8.0).abs() < 1e-9);
        // Inside tests agree for a sphere of either orientation.
        let sphere = Mesh::sphere(DVec3::new(5.0, 0.0, 0.0), 1.0, 24, 16).unwrap();
        let flipped = Mesh::new(sphere.vertices().to_vec(), sphere.faces().iter().map(|f| [f[0], f[2], f[1]]).collect()).unwrap();
        for m in [sphere, flipped] {
            let s = Solid::from_mesh(&m).unwrap();
            assert!(s.contains(DVec3::new(5.0, 0.0, 0.0)));
            assert!(s.contains(DVec3::new(5.5, 0.3, -0.2)));
            assert!(!s.contains(DVec3::new(6.2, 0.0, 0.0)));
        }
    }

    #[test]
    fn open_meshes_are_refused() {
        let plane = Mesh::plane(DVec3::ZERO, 1.0, 1.0, 2, 2).unwrap();
        let msg = Solid::from_mesh(&plane).unwrap_err().to_string();
        assert!(msg.contains("closed"), "{msg}");
    }

    #[test]
    fn unit_cells_have_expected_strut_counts() {
        // One cell exactly: the box [0, 1]^3 with cells of 1 anchored at the origin.
        let one = |cell| unit_cell_struts(cell, DVec3::ZERO, DVec3::ONE, DVec3::splat(0.01), DVec3::splat(0.99)).unwrap().len();
        assert_eq!(one(CellType::Cubic), 12);
        assert_eq!(one(CellType::Bcc), 8);
        assert_eq!(one(CellType::BccZ), 12);
        assert_eq!(one(CellType::Fcc), 24);
        assert_eq!(one(CellType::Octet), 36);
        assert_eq!(one(CellType::Diamond), 16);
        assert_eq!(one(CellType::Kelvin), 36);
        // Shared struts between neighbouring cells appear once: a 2x2x2 cubic grid has
        // 3 * 3 * 3 nodes and 3 * 2 * 3 * 3 = 54 edges.
        let grid = unit_cell_struts(CellType::Cubic, DVec3::ZERO, DVec3::ONE, DVec3::splat(0.01), DVec3::splat(1.99)).unwrap();
        assert_eq!(grid.len(), 54);
        // Octet struts all have the same length (a / sqrt 2): it's a 12-connected lattice.
        for [a, b] in unit_cell_struts(CellType::Octet, DVec3::ZERO, DVec3::splat(2.0), DVec3::splat(0.01), DVec3::splat(1.99)).unwrap() {
            assert!((a.distance(b) - 2.0f64.sqrt()).abs() < 1e-12);
        }
        assert!("weird".parse::<CellType>().is_err());
        assert!(unit_cell_struts(CellType::Bcc, DVec3::ZERO, DVec3::new(1.0, 0.0, 1.0), DVec3::ZERO, DVec3::ONE).is_err());
        assert!(unit_cell_struts(CellType::Bcc, DVec3::ZERO, DVec3::splat(1e-6), DVec3::ZERO, DVec3::ONE).is_err());
    }

    #[test]
    fn clip_cuts_struts_at_the_surface() {
        // A 2-wide cube with cells of 1 anchored at 0.25: cell centres at -0.25 and 0.75, so
        // struts from the centres at 0.75 to the corners at 1.25 cross the faces.
        let s = cube(2.0);
        let lat = unit_cell_lattice(&s, CellType::Bcc, DVec3::ONE, DVec3::splat(0.25), TrimMode::Clip, 0.0).unwrap();
        assert!(!lat.struts.is_empty());
        assert!(!lat.surface_nodes.is_empty());
        for [a, b] in &lat.struts {
            for p in [a, b] {
                assert!(p.abs().max_element() <= 1.0 + 1e-9, "strut end {p} outside the cube");
            }
        }
        for p in &lat.surface_nodes {
            assert!((p.abs().max_element() - 1.0).abs() < 1e-9, "{p} is not on the surface");
        }
        let inside = unit_cell_lattice(&s, CellType::Bcc, DVec3::ONE, DVec3::splat(0.25), TrimMode::Inside, 0.0).unwrap();
        assert!(inside.surface_nodes.is_empty());
        assert!(inside.struts.len() < lat.struts.len());
        let none = unit_cell_lattice(&s, CellType::Bcc, DVec3::ONE, DVec3::splat(0.25), TrimMode::None, 0.0).unwrap();
        // 3 x 3 x 3 cells cover [-1.75, 1.25]^3 when anchored at 0.25.
        assert_eq!(none.struts.len(), 27 * 8);
    }

    #[test]
    fn nodes_lying_on_the_surface_count_as_surface_nodes() {
        // Cell faces land exactly on the cube's faces: nothing is cut, yet the boundary nodes
        // still touch the surface (and can carry supports).
        let lat = unit_cell_lattice(&cube(2.0), CellType::Cubic, DVec3::ONE, DVec3::ZERO, TrimMode::Clip, 0.0).unwrap();
        assert_eq!(lat.nodes.len(), 27);
        assert_eq!(lat.surface_nodes.len(), 26);
    }

    #[test]
    fn voronoi_of_two_seeds_is_one_wall() {
        // Two seeds split a box into two halves; the only interior edges are on the wall x = 0.
        let lo = DVec3::splat(-1.0);
        let hi = DVec3::splat(1.0);
        let edges = voronoi_struts(&[DVec3::new(-0.5, 0.0, 0.0), DVec3::new(0.5, 0.0, 0.0)], lo, hi, 1e-6).unwrap();
        // Box edges (12) plus the 4 edges of the wall; the wall splits 4 box edges into 8.
        assert_eq!(edges.len(), 12 + 4 + 4);
        let wall = edges.iter().filter(|[a, b]| a.x.abs() < 1e-12 && b.x.abs() < 1e-12).count();
        assert_eq!(wall, 4);
    }

    #[test]
    fn voronoi_lattice_is_trimmed_and_connected() {
        let s = cube(4.0);
        let seeds = populate_solid(&s, 40, 7, true).unwrap();
        assert_eq!(seeds.len(), 40);
        assert!(seeds.iter().all(|&p| s.contains(p)));
        // Deterministic per seed.
        assert_eq!(seeds, populate_solid(&s, 40, 7, true).unwrap());
        assert_ne!(seeds, populate_solid(&s, 40, 8, true).unwrap());
        let lat = voronoi_lattice(&s, &seeds, TrimMode::Clip, 0.0).unwrap();
        assert!(lat.struts.len() > 100, "{} struts", lat.struts.len());
        assert!(!lat.surface_nodes.is_empty());
        for [a, b] in &lat.struts {
            assert!(a.abs().max_element() <= 2.0 + 1e-9 && b.abs().max_element() <= 2.0 + 1e-9);
        }
        // Interior Voronoi vertices join (at least) 3 struts... mostly 4.
        let mut degree: HashMap<[u64; 3], usize> = HashMap::new();
        for [a, b] in &lat.struts {
            for p in [a, b] {
                *degree.entry(p.to_array().map(f64::to_bits)).or_default() += 1;
            }
        }
        let interior: Vec<usize> = degree
            .iter()
            .filter(|(k, _)| DVec3::from_array(k.map(f64::from_bits)).abs().max_element() < 1.999)
            .map(|(_, &d)| d)
            .collect();
        assert!(!interior.is_empty());
        // Struts near the surface can lose a short clipped neighbour; deep inside every vertex
        // keeps 3 or more.
        let deep: Vec<usize> = degree
            .iter()
            .filter(|(k, _)| DVec3::from_array(k.map(f64::from_bits)).abs().max_element() < 1.2)
            .map(|(_, &d)| d)
            .collect();
        assert!(!deep.is_empty());
        assert!(deep.iter().all(|&d| d >= 3), "degrees {deep:?}");
        assert!(interior.iter().filter(|&&d| d >= 3).count() * 10 >= interior.len() * 9);
    }

    #[test]
    fn lattice_mesh_with_skin_is_a_closed_part_inside_the_shape() {
        let s = cube(2.0);
        let lat = unit_cell_lattice(&s, CellType::Bcc, DVec3::splat(0.5), DVec3::ZERO, TrimMode::Clip, 0.0).unwrap();
        let curves = lat.curves().unwrap();
        let radii = vec![0.05; curves.len()];
        let mesh = lattice_mesh(&curves, &radii, Some(&s), 0.1, 0.03, 0.04, 0).unwrap();
        let stats = mesh.stats();
        assert!(stats.is_watertight, "{stats:?}");
        let bbox = mesh.bbox().unwrap();
        for k in 0..3 {
            assert!(bbox.min[k] > -1.0 - 0.04 && bbox.max[k] < 1.0 + 0.04, "{bbox:?}");
            assert!(bbox.min[k] < -0.95 && bbox.max[k] > 0.95, "skin reaches the faces: {bbox:?}");
        }
        // Without a skin the clipped lattice still stays in the shape.
        let bare = lattice_mesh(&curves, &radii, Some(&s), 0.0, 0.03, 0.04, 0).unwrap();
        assert!(bare.stats().is_watertight);
        assert!(bare.faces().len() > 1000);
        // A skin needs a shape.
        assert!(lattice_mesh(&curves, &radii, None, 0.1, 0.03, 0.04, 0).is_err());
    }

    #[test]
    fn gyroid_sheet_fills_a_sphere() {
        let sphere = Solid::from_mesh(&Mesh::sphere(DVec3::ZERO, 1.0, 32, 24).unwrap()).unwrap();
        let spec = TpmsSpec {
            surface: TpmsType::Gyroid,
            cell: DVec3::splat(0.8),
            origin: DVec3::ZERO,
            sheet: true,
            thickness: 0.08,
            offset: 0.0,
            skin: 0.0,
            blend: 0.0,
            voxel_size: 0.03,
            smooth_iters: 0,
        };
        let mesh = tpms_lattice(&sphere, spec).unwrap();
        assert!(mesh.stats().is_watertight, "{:?}", mesh.stats());
        let bbox = mesh.bbox().unwrap();
        assert!(bbox.max[0] < 1.04 && bbox.min[2] > -1.04, "{bbox:?}");
        for surface in [TpmsType::SchwarzP, TpmsType::Diamond, TpmsType::Neovius] {
            let m = tpms_lattice(&sphere, TpmsSpec { surface, sheet: false, skin: 0.06, ..spec }).unwrap();
            assert!(m.stats().is_watertight, "{surface:?}");
        }
        assert!(tpms_lattice(&sphere, TpmsSpec { thickness: 0.01, ..spec }).is_err());
        assert!("lidinoid".parse::<TpmsType>().is_err());
    }

    #[test]
    fn tpms_gradients_match_finite_differences() {
        let p = DVec3::new(0.3, -1.1, 2.2);
        for t in [TpmsType::Gyroid, TpmsType::SchwarzP, TpmsType::Diamond, TpmsType::Neovius] {
            let (_, g) = t.eval(p);
            for k in 0..3 {
                let mut e = DVec3::ZERO;
                e[k] = 1e-6;
                let fd = (t.eval(p + e).0 - t.eval(p - e).0) / 2e-6;
                assert!((fd - g[k]).abs() < 1e-6, "{t:?} axis {k}: {fd} vs {}", g[k]);
            }
        }
    }
}
