use std::collections::{BTreeMap, BTreeSet, HashMap};

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::Mesh;

/// Distance within which a point counts as on a plane (near the origin; see `ROUNDING`).
const EPSILON: f64 = 1e-7;
/// Added to `EPSILON` per unit of the numbers compared, about 4.5 times the spacing of doubles,
/// so the rounding of large coordinates does not decide a point's side. Below 1e4 this adds
/// less than 1e-11.
const ROUNDING: f64 = 1e-15;
const WELD_SCALE: f64 = 1e6;
/// Meshes centred farther from the origin than this, and farther than four times their size, are
/// cut in coordinates centred on themselves, so the cuts keep the digits the distance takes up.
const RECENTER_DISTANCE: f64 = 1e4;
/// Most polygon pieces one boolean may cut its meshes into before it gives up with an error.
const MAX_SPLIT_PIECES: usize = 1_000_000;

/// Count of the pieces one boolean has cut so far, and how many it may cut.
struct Ctx {
    pieces: usize,
    max_pieces: usize,
}

impl Ctx {
    fn count_split(&mut self) -> Result<()> {
        self.pieces += 2;
        if self.pieces > self.max_pieces {
            return Err(CoreError::InvalidParameter(format!(
                "mesh boolean cut the meshes into more than {} pieces; the meshes are too detailed, or too finely detailed for their size, to combine",
                self.max_pieces
            )));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy)]
struct Plane {
    normal: DVec3,
    w: f64,
}

enum SplitResult {
    CoplanarFront(BspPolygon),
    CoplanarBack(BspPolygon),
    Front(BspPolygon),
    Back(BspPolygon),
    Spanning {
        front: Option<BspPolygon>,
        back: Option<BspPolygon>,
    },
}

impl Plane {
    fn from_points(a: DVec3, b: DVec3, c: DVec3) -> Option<Self> {
        let normal = (b - a).cross(c - a).try_normalize()?;
        Some(Self {
            normal,
            w: normal.dot(a),
        })
    }

    fn flip(&mut self) {
        self.normal = -self.normal;
        self.w = -self.w;
    }

    fn classify_point(&self, p: DVec3) -> u8 {
        let d = self.normal.dot(p);
        let t = d - self.w;
        let eps = EPSILON + ROUNDING * (d.abs() + self.w.abs());
        if t < -eps {
            BACK
        } else if t > eps {
            FRONT
        } else {
            COPLANAR
        }
    }

    fn split_polygon(&self, polygon: BspPolygon, ctx: &mut Ctx) -> Result<SplitResult> {
        let mut poly_type = 0u8;
        let mut types = Vec::with_capacity(polygon.vertices.len());
        for &v in &polygon.vertices {
            let t = self.classify_point(v);
            poly_type |= t;
            types.push(t);
        }

        Ok(match poly_type {
            COPLANAR => {
                if self.normal.dot(polygon.plane.normal) > 0.0 {
                    SplitResult::CoplanarFront(polygon)
                } else {
                    SplitResult::CoplanarBack(polygon)
                }
            }
            FRONT => SplitResult::Front(polygon),
            BACK => SplitResult::Back(polygon),
            _ => {
                ctx.count_split()?;
                let mut f = Vec::new();
                let mut b = Vec::new();
                let n = polygon.vertices.len();
                for i in 0..n {
                    let j = (i + 1) % n;
                    let ti = types[i];
                    let tj = types[j];
                    let vi = polygon.vertices[i];
                    let vj = polygon.vertices[j];
                    if ti != BACK {
                        f.push(vi);
                    }
                    if ti != FRONT {
                        b.push(vi);
                    }
                    if (ti | tj) == SPANNING {
                        let denom = self.normal.dot(vj - vi);
                        if denom.abs() > 1e-15 {
                            let t = ((self.w - self.normal.dot(vi)) / denom).clamp(0.0, 1.0);
                            let v = vi.lerp(vj, t);
                            f.push(v);
                            b.push(v);
                        }
                    }
                }
                SplitResult::Spanning {
                    front: (f.len() >= 3).then_some(BspPolygon {
                        vertices: f,
                        plane: polygon.plane,
                    }),
                    back: (b.len() >= 3).then_some(BspPolygon {
                        vertices: b,
                        plane: polygon.plane,
                    }),
                }
            }
        })
    }
}

const COPLANAR: u8 = 0;
const FRONT: u8 = 1;
const BACK: u8 = 2;
const SPANNING: u8 = 3;

#[derive(Debug, Clone)]
struct BspPolygon {
    vertices: Vec<DVec3>,
    plane: Plane,
}

impl BspPolygon {
    fn flip(&mut self) {
        self.vertices.reverse();
        self.plane.flip();
    }
}

#[derive(Debug, Clone, Default)]
struct BspNode {
    plane: Option<Plane>,
    front: Option<usize>,
    back: Option<usize>,
    polygons: Vec<BspPolygon>,
}

/// BSP tree whose nodes live in one `Vec` and link by index, with every walk done by a loop over
/// an explicit stack. A convex mesh builds a tree as deep as it has faces, and a far-off or badly
/// scaled one can build a deeper one still; recursing (or dropping nested boxes) once per level
/// overflowed the thread's stack, which aborts the whole process.
#[derive(Debug, Clone)]
struct Bsp {
    /// `nodes[0]` is the root.
    nodes: Vec<BspNode>,
}

impl Bsp {
    fn from_polygons(polygons: Vec<BspPolygon>, ctx: &mut Ctx) -> Result<Self> {
        let mut bsp = Self {
            nodes: vec![BspNode::default()],
        };
        bsp.build(polygons, ctx)?;
        Ok(bsp)
    }

    fn invert(&mut self) {
        for node in &mut self.nodes {
            for p in &mut node.polygons {
                p.flip();
            }
            if let Some(plane) = &mut node.plane {
                plane.flip();
            }
            std::mem::swap(&mut node.front, &mut node.back);
        }
    }

    /// Remove the parts of `polygons` inside this tree's solid. The output keeps the order the
    /// recursive form gave: everything that ends up in front of a node before everything behind.
    fn clip_polygons(&self, polygons: Vec<BspPolygon>, ctx: &mut Ctx) -> Result<Vec<BspPolygon>> {
        enum Task {
            Clip(usize, Vec<BspPolygon>),
            Keep(Vec<BspPolygon>),
        }
        let mut out = Vec::new();
        let mut stack = vec![Task::Clip(0, polygons)];
        while let Some(task) = stack.pop() {
            let (index, polygons) = match task {
                Task::Keep(polygons) => {
                    out.extend(polygons);
                    continue;
                }
                Task::Clip(index, polygons) => (index, polygons),
            };
            let node = &self.nodes[index];
            let Some(plane) = node.plane else {
                out.extend(polygons);
                continue;
            };
            let mut front = Vec::new();
            let mut back = Vec::new();
            for poly in polygons {
                match plane.split_polygon(poly, ctx)? {
                    SplitResult::CoplanarFront(p) | SplitResult::Front(p) => front.push(p),
                    SplitResult::CoplanarBack(p) | SplitResult::Back(p) => back.push(p),
                    SplitResult::Spanning { front: f, back: b } => {
                        front.extend(f);
                        back.extend(b);
                    }
                }
            }
            // Pushed back first so the front side is finished (and output) first. With no back
            // child the back pieces are inside the solid and dropped.
            if let Some(b) = node.back {
                stack.push(Task::Clip(b, back));
            }
            stack.push(match node.front {
                Some(f) => Task::Clip(f, front),
                None => Task::Keep(front),
            });
        }
        Ok(out)
    }

    fn clip_to(&mut self, bsp: &Bsp, ctx: &mut Ctx) -> Result<()> {
        for node in &mut self.nodes {
            let taken = std::mem::take(&mut node.polygons);
            node.polygons = bsp.clip_polygons(taken, ctx)?;
        }
        Ok(())
    }

    /// Every polygon, in pre-order: a node's own, then its front subtree's, then its back's.
    fn all_polygons(&self) -> Vec<BspPolygon> {
        let mut out = Vec::new();
        let mut stack = vec![0usize];
        while let Some(index) = stack.pop() {
            let node = &self.nodes[index];
            out.extend(node.polygons.iter().cloned());
            if let Some(b) = node.back {
                stack.push(b);
            }
            if let Some(f) = node.front {
                stack.push(f);
            }
        }
        out
    }

    fn build(&mut self, polygons: Vec<BspPolygon>, ctx: &mut Ctx) -> Result<()> {
        let mut stack = vec![(0usize, polygons)];
        while let Some((index, polygons)) = stack.pop() {
            if polygons.is_empty() {
                continue;
            }
            let plane = match self.nodes[index].plane {
                Some(p) => p,
                None => {
                    let chosen = choose_best_splitter(&polygons);
                    self.nodes[index].plane = Some(chosen);
                    chosen
                }
            };

            let mut front = Vec::new();
            let mut back = Vec::new();
            for poly in polygons {
                match plane.split_polygon(poly, ctx)? {
                    SplitResult::CoplanarFront(p) | SplitResult::CoplanarBack(p) => {
                        self.nodes[index].polygons.push(p)
                    }
                    SplitResult::Front(p) => front.push(p),
                    SplitResult::Back(p) => back.push(p),
                    SplitResult::Spanning { front: f, back: b } => {
                        front.extend(f);
                        back.extend(b);
                    }
                }
            }

            if !front.is_empty() {
                let child = self.child(index, true);
                stack.push((child, front));
            }
            if !back.is_empty() {
                let child = self.child(index, false);
                stack.push((child, back));
            }
        }
        Ok(())
    }

    /// Index of the front (or back) child of `index`, made empty if there is none yet.
    fn child(&mut self, index: usize, front: bool) -> usize {
        let existing = if front {
            self.nodes[index].front
        } else {
            self.nodes[index].back
        };
        if let Some(child) = existing {
            return child;
        }
        let child = self.nodes.len();
        self.nodes.push(BspNode::default());
        let slot = if front {
            &mut self.nodes[index].front
        } else {
            &mut self.nodes[index].back
        };
        *slot = Some(child);
        child
    }
}

/// Choose a balanced splitter plane from a small sample to prevent deep degenerate trees.
fn choose_best_splitter(polygons: &[BspPolygon]) -> Plane {
    if polygons.len() <= 4 {
        return polygons[0].plane;
    }

    let sample_count = polygons.len().min(12);
    let step = (polygons.len() / sample_count).max(1);
    let mut best_plane = polygons[0].plane;
    let mut best_score = usize::MAX;

    for i in (0..polygons.len()).step_by(step).take(sample_count) {
        let cand = polygons[i].plane;
        let mut f = 0usize;
        let mut b = 0usize;
        let mut splits = 0usize;
        for p in polygons {
            let mut mask = 0u8;
            for &v in &p.vertices {
                mask |= cand.classify_point(v);
            }
            match mask {
                FRONT => f += 1,
                BACK => b += 1,
                SPANNING => splits += 1,
                _ => {}
            }
        }
        let score = splits * 3 + f.abs_diff(b);
        if score < best_score {
            best_score = score;
            best_plane = cand;
        }
    }

    best_plane
}

/// The mesh's triangles as BSP polygons, moved by `-shift`.
fn mesh_to_polygons(mesh: &Mesh, shift: DVec3) -> Vec<BspPolygon> {
    let verts = mesh.vertices();
    let mut polys = Vec::with_capacity(mesh.faces().len());
    for &[a, b, c] in mesh.faces() {
        let va = verts[a as usize] - shift;
        let vb = verts[b as usize] - shift;
        let vc = verts[c as usize] - shift;
        if let Some(plane) = Plane::from_points(va, vb, vc) {
            polys.push(BspPolygon {
                vertices: vec![va, vb, vc],
                plane,
            });
        }
    }
    polys
}

/// Weld key: each coordinate rounded to a multiple of 1 / `WELD_SCALE`. The rounded value is kept
/// as a double (`+ 0.0` makes -0.0 into 0.0); an integer cast saturated beyond about 9e12, which
/// welded every far vertex onto one.
fn weld_key(p: DVec3) -> [u64; 3] {
    [p.x, p.y, p.z].map(|c| ((c * WELD_SCALE).round() + 0.0).to_bits())
}

fn intern_vertex(
    vertices: &mut Vec<DVec3>,
    weld_map: &mut HashMap<[u64; 3], u32>,
    p: DVec3,
) -> Result<u32> {
    let key = weld_key(p);
    if let Some(&idx) = weld_map.get(&key) {
        return Ok(idx);
    }
    let idx = u32::try_from(vertices.len()).map_err(|_| CoreError::VertexOverflow)?;
    vertices.push(p);
    weld_map.insert(key, idx);
    Ok(idx)
}

/// Weld the polygons into a triangle mesh and move it back by `shift`.
fn polygons_to_mesh(polygons: &[BspPolygon], shift: DVec3) -> Result<Mesh> {
    let mut vertices: Vec<DVec3> = Vec::new();
    let mut faces: Vec<[u32; 3]> = Vec::new();
    let mut weld_map: HashMap<[u64; 3], u32> = HashMap::new();

    for poly in polygons {
        if poly.vertices.len() < 3 {
            continue;
        }
        let i0 = intern_vertex(&mut vertices, &mut weld_map, poly.vertices[0])?;
        for k in 1..(poly.vertices.len() - 1) {
            let i1 = intern_vertex(&mut vertices, &mut weld_map, poly.vertices[k])?;
            let i2 = intern_vertex(&mut vertices, &mut weld_map, poly.vertices[k + 1])?;
            if i0 == i1 || i1 == i2 || i2 == i0 {
                continue;
            }
            let va = vertices[i0 as usize];
            let vb = vertices[i1 as usize];
            let vc = vertices[i2 as usize];
            if (vb - va).cross(vc - va).length() > 1e-11 {
                faces.push([i0, i1, i2]);
            }
        }
    }

    // Stitch T-junctions left by BSP splits so adjacent boundary edges align cleanly.
    let faces = stitch_t_junctions(&vertices, faces, 1e-5);
    if shift == DVec3::ZERO {
        return Mesh::new(vertices, faces);
    }

    // Moving back far from the origin rounds each coordinate to the spacing of doubles there, so
    // vertices that were apart by less than that become one point. Merge them and drop the
    // faces that collapse.
    let mut merged: Vec<DVec3> = Vec::with_capacity(vertices.len());
    let mut by_bits: HashMap<[u64; 3], u32> = HashMap::with_capacity(vertices.len());
    let mut remap = Vec::with_capacity(vertices.len());
    for v in vertices {
        // `+ 0.0` turns -0.0 into 0.0, so the two zeros share one key.
        let p = v + shift + DVec3::ZERO;
        let bits = [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        let next = u32::try_from(merged.len()).map_err(|_| CoreError::VertexOverflow)?;
        let idx = *by_bits.entry(bits).or_insert(next);
        if idx == next {
            merged.push(p);
        }
        remap.push(idx);
    }
    let faces = faces
        .into_iter()
        .map(|[a, b, c]| [remap[a as usize], remap[b as usize], remap[c as usize]])
        .filter(|&[a, b, c]| a != b && b != c && c != a)
        .collect();
    Mesh::new(merged, faces)
}

/// Split triangles whose edges pass strictly through another vertex in the mesh (BSP T-junctions).
/// Uses `BTreeMap`/`BTreeSet` and midpoint-first tie breaking for 100% deterministic output.
/// `tol` is how far off an edge a vertex may lie and still split it.
pub(crate) fn stitch_t_junctions(
    vertices: &[DVec3],
    mut faces: Vec<[u32; 3]>,
    tol: f64,
) -> Vec<[u32; 3]> {
    let tol_sq = tol * tol;

    for _pass in 0..16 {
        let mut edge_counts: BTreeMap<(u32, u32), usize> = BTreeMap::new();
        for &[a, b, c] in &faces {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let key = if u < v { (u, v) } else { (v, u) };
                *edge_counts.entry(key).or_insert(0) += 1;
            }
        }

        let mut boundary_set: BTreeSet<u32> = BTreeSet::new();
        for (&(u, v), &cnt) in &edge_counts {
            if cnt == 1 {
                boundary_set.insert(u);
                boundary_set.insert(v);
            }
        }
        if boundary_set.is_empty() {
            break;
        }
        let boundary_verts: Vec<u32> = boundary_set.into_iter().collect();

        let mut next_faces = Vec::with_capacity(faces.len());
        let mut changed = false;

        for tri in faces {
            let mut split_done = false;
            for edge_idx in 0..3 {
                let u = tri[edge_idx];
                let v = tri[(edge_idx + 1) % 3];
                let w = tri[(edge_idx + 2) % 3];
                let key = if u < v { (u, v) } else { (v, u) };
                if edge_counts.get(&key).copied().unwrap_or(0) != 1 {
                    continue;
                }

                let pu = vertices[u as usize];
                let pv = vertices[v as usize];
                let dir = pv - pu;
                let len_sq = dir.length_squared();
                if len_sq <= tol_sq {
                    continue;
                }

                // Deterministically pick the collinear boundary vertex closest to the edge midpoint.
                let mut best_vert = None;
                let mut best_mid_dist = f64::INFINITY;
                for &cand in &boundary_verts {
                    if cand == u || cand == v || cand == w {
                        continue;
                    }
                    let pc = vertices[cand as usize];
                    let t = (pc - pu).dot(dir) / len_sq;
                    if t <= 1e-5 || t >= 1.0 - 1e-5 {
                        continue;
                    }
                    let proj = pu + dir * t;
                    let dist_sq = pc.distance_squared(proj);
                    if dist_sq < tol_sq {
                        let mid_dist = (t - 0.5).abs();
                        if mid_dist < best_mid_dist {
                            best_mid_dist = mid_dist;
                            best_vert = Some(cand);
                        }
                    }
                }

                if let Some(m) = best_vert {
                    next_faces.push([u, m, w]);
                    next_faces.push([m, v, w]);
                    changed = true;
                    split_done = true;
                    break;
                }
            }

            if !split_done {
                next_faces.push(tri);
            }
        }

        faces = next_faces;
        if !changed {
            break;
        }
    }

    faces
}

/// Supported CSG boolean operations between two solid triangle meshes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CsgOp {
    Union,
    Difference,
    Intersection,
}

/// Execute a double-precision BSP-tree boolean operation between two meshes.
///
/// The on-plane tolerance grows with the size of the coordinates compared, meshes far from the
/// origin are cut in coordinates centred on themselves, and meshes whose bounding boxes are apart
/// are combined without cutting. A boolean that would cut its meshes into more than
/// `MAX_SPLIT_PIECES` pieces stops with an error.
pub fn boolean(a: &Mesh, b: &Mesh, op: CsgOp) -> Result<Mesh> {
    boolean_with_limit(a, b, op, MAX_SPLIT_PIECES)
}

fn boolean_with_limit(a: &Mesh, b: &Mesh, op: CsgOp, max_pieces: usize) -> Result<Mesh> {
    let (Some((a_min, a_max)), Some((b_min, b_max))) = (face_bounds(a), face_bounds(b)) else {
        return Ok(if a.faces().is_empty() && b.faces().is_empty() {
            Mesh::empty()
        } else if a.faces().is_empty() {
            match op {
                CsgOp::Union => b.clone(),
                CsgOp::Difference | CsgOp::Intersection => Mesh::empty(),
            }
        } else {
            match op {
                CsgOp::Union | CsgOp::Difference => a.clone(),
                CsgOp::Intersection => Mesh::empty(),
            }
        });
    };

    let min = a_min.min(b_min);
    let max = a_max.max(b_max);
    let extent = (max - min).max_element();
    if !extent.is_finite() {
        return Err(CoreError::InvalidParameter(
            "mesh boolean: the two meshes together span more than a double can hold".into(),
        ));
    }
    let mut ctx = Ctx {
        pieces: 0,
        max_pieces,
    };

    // Meshes whose boxes are apart do not touch: the union is both, the difference the first.
    let gap = EPSILON + ROUNDING * 2.0 * min.abs().max(max.abs()).max_element();
    let apart = (a_max + gap).cmplt(b_min).any() || (b_max + gap).cmplt(a_min).any();
    if apart {
        return match op {
            CsgOp::Union => concat(a, b),
            CsgOp::Difference => Ok(a.clone()),
            CsgOp::Intersection => Ok(Mesh::empty()),
        };
    }

    let center = min * 0.5 + max * 0.5;
    let distance = center.abs().max_element();
    let shift = if distance > RECENTER_DISTANCE && distance > 4.0 * extent {
        center
    } else {
        DVec3::ZERO
    };

    let mut bsp_a = Bsp::from_polygons(mesh_to_polygons(a, shift), &mut ctx)?;
    let mut bsp_b = Bsp::from_polygons(mesh_to_polygons(b, shift), &mut ctx)?;

    match op {
        CsgOp::Union => {
            bsp_a.clip_to(&bsp_b, &mut ctx)?;
            bsp_b.clip_to(&bsp_a, &mut ctx)?;
            bsp_b.invert();
            bsp_b.clip_to(&bsp_a, &mut ctx)?;
            bsp_b.invert();
            bsp_a.build(bsp_b.all_polygons(), &mut ctx)?;
        }
        CsgOp::Difference => {
            bsp_a.invert();
            bsp_a.clip_to(&bsp_b, &mut ctx)?;
            bsp_b.clip_to(&bsp_a, &mut ctx)?;
            bsp_b.invert();
            bsp_b.clip_to(&bsp_a, &mut ctx)?;
            bsp_b.invert();
            bsp_a.build(bsp_b.all_polygons(), &mut ctx)?;
            bsp_a.invert();
        }
        CsgOp::Intersection => {
            bsp_a.invert();
            bsp_b.clip_to(&bsp_a, &mut ctx)?;
            bsp_b.invert();
            bsp_a.clip_to(&bsp_b, &mut ctx)?;
            bsp_b.clip_to(&bsp_a, &mut ctx)?;
            bsp_a.build(bsp_b.all_polygons(), &mut ctx)?;
            bsp_a.invert();
        }
    }

    polygons_to_mesh(&bsp_a.all_polygons(), shift)
}

/// Bounding box of the vertices that the mesh's faces use, or `None` with no faces.
fn face_bounds(mesh: &Mesh) -> Option<(DVec3, DVec3)> {
    let verts = mesh.vertices();
    let mut corners = mesh.faces().iter().flatten().map(|&i| verts[i as usize]);
    let first = corners.next()?;
    Some(corners.fold((first, first), |(lo, hi), p| (lo.min(p), hi.max(p))))
}

/// Both meshes as one, `b`'s vertices after `a`'s.
fn concat(a: &Mesh, b: &Mesh) -> Result<Mesh> {
    let offset = u32::try_from(a.vertices().len()).map_err(|_| CoreError::VertexOverflow)?;
    let mut vertices = a.vertices().to_vec();
    vertices.extend_from_slice(b.vertices());
    let mut faces = a.faces().to_vec();
    for &[x, y, z] in b.faces() {
        let shifted = [x, y, z].map(|i| i.checked_add(offset));
        let [Some(x), Some(y), Some(z)] = shifted else {
            return Err(CoreError::VertexOverflow);
        };
        faces.push([x, y, z]);
    }
    Mesh::new(vertices, faces)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csg_union_difference_intersection_on_overlapping_boxes() {
        let a = Mesh::box_centered(DVec3::ZERO, DVec3::splat(2.0)).unwrap();
        let b = Mesh::box_centered(DVec3::new(1.0, 0.0, 0.0), DVec3::splat(2.0)).unwrap();

        let u = boolean(&a, &b, CsgOp::Union).unwrap();
        let u_stats = u.stats();
        let u_bbox = u_stats.bbox.unwrap();
        assert!((u_bbox.min[0] - (-1.0)).abs() < 1e-5);
        assert!((u_bbox.max[0] - 2.0).abs() < 1e-5);
        assert!(u_stats.is_watertight);

        let d = boolean(&a, &b, CsgOp::Difference).unwrap();
        let d_stats = d.stats();
        let d_bbox = d_stats.bbox.unwrap();
        assert!((d_bbox.min[0] - (-1.0)).abs() < 1e-5);
        assert!((d_bbox.max[0] - 0.0).abs() < 1e-5);
        assert!(d_stats.is_watertight);

        let inter = boolean(&a, &b, CsgOp::Intersection).unwrap();
        let i_stats = inter.stats();
        let i_bbox = i_stats.bbox.unwrap();
        assert!((i_bbox.min[0] - 0.0).abs() < 1e-5);
        assert!((i_bbox.max[0] - 1.0).abs() < 1e-5);
        assert!(i_stats.is_watertight);
    }

    #[test]
    fn csg_box_minus_cylinder_is_valid_and_deterministic() {
        let block = Mesh::box_centered(DVec3::ZERO, DVec3::new(4.0, 4.0, 2.0)).unwrap();
        let hole = Mesh::cylinder(DVec3::new(0.0, 0.0, -2.0), 1.0, 4.0, 12).unwrap();

        let r1 = boolean(&block, &hole, CsgOp::Difference).unwrap();
        let r2 = boolean(&block, &hole, CsgOp::Difference).unwrap();
        assert_eq!(r1, r2);
        let stats = r1.stats();
        assert!(stats.face_count > 20);
        assert_eq!(stats.degenerate_faces, 0);
        assert!(stats.is_watertight);
    }

    /// The `boolean_bracket` example: a block and a boss, unioned, with a bore taken out.
    fn bracket(block_center: DVec3, offset: DVec3) -> Result<Mesh> {
        let block = Mesh::box_centered(block_center + offset, DVec3::new(6.0, 4.0, 2.0))?;
        let boss = Mesh::cylinder(offset, 2.4, 3.2, 16)?;
        let bore = Mesh::cylinder(offset + DVec3::new(0.0, 0.0, -0.5), 1.2, 4.5, 16)?;
        boolean(
            &boolean(&block, &boss, CsgOp::Union)?,
            &bore,
            CsgOp::Difference,
        )
    }

    #[test]
    fn booleans_far_from_the_origin_finish_instead_of_overflowing_the_stack() {
        // Each of these overflowed the stack, which aborts the whole process.
        // The block alone moved 1e15 away: the parts no longer touch, so the result is the
        // block and the bored boss, the same as with the block 100 away.
        let far = bracket(DVec3::new(1e15, 0.0, 1.0), DVec3::ZERO)
            .unwrap()
            .stats();
        let near = bracket(DVec3::new(100.0, 0.0, 1.0), DVec3::ZERO)
            .unwrap()
            .stats();
        assert!(far.is_watertight);
        assert_eq!(far.face_count, near.face_count);
        assert!((far.surface_area - near.surface_area).abs() < 1e-9);
        assert_eq!(far.bbox.unwrap().max[0], 1e15 + 3.0);

        // The whole bracket moved 1e15 away is cut as if at the origin. Doubles there are 0.125
        // apart, so compare with the same rounded inputs moved back and cut at the origin.
        let shift = DVec3::new(1e15, 0.0, 0.0);
        let block =
            Mesh::box_centered(DVec3::new(1e15, 0.0, 1.0), DVec3::new(6.0, 4.0, 2.0)).unwrap();
        let boss = Mesh::cylinder(shift, 2.4, 3.2, 16).unwrap();
        let bore = Mesh::cylinder(shift + DVec3::new(0.0, 0.0, -0.5), 1.2, 4.5, 16).unwrap();
        let cut = |block: &Mesh, boss: &Mesh, bore: &Mesh| {
            boolean(
                &boolean(block, boss, CsgOp::Union).unwrap(),
                bore,
                CsgOp::Difference,
            )
            .unwrap()
        };
        let far = cut(&block, &boss, &bore).translate(-shift).unwrap().stats();
        let back = |m: &Mesh| m.translate(-shift).unwrap();
        let at_origin = cut(&back(&block), &back(&boss), &back(&bore)).stats();
        let (fb, ob) = (far.bbox.unwrap(), at_origin.bbox.unwrap());
        for k in 0..3 {
            assert!(
                (fb.min[k] - ob.min[k]).abs() <= 0.125 && (fb.max[k] - ob.max[k]).abs() <= 0.125
            );
        }
        assert!(
            (far.surface_area - at_origin.surface_area).abs() < 0.01 * at_origin.surface_area,
            "far {} vs origin {}",
            far.surface_area,
            at_origin.surface_area
        );
        // Rounding the cut points to that spacing leaves some faces flat, but no edge open.
        assert_eq!(far.open_boundary_edges, 0);
        assert_eq!(far.non_manifold_edges, 0);
    }

    #[test]
    fn a_deep_bsp_tree_does_not_overflow_a_small_stack() {
        // A convex mesh builds a tree as deep as it has faces. Recursing once per level (and
        // dropping nested boxes) overflowed a thread's stack; a 20,000-sided cylinder aborted
        // even the 8 MiB main thread.
        let result = std::thread::Builder::new()
            .stack_size(256 * 1024)
            .spawn(|| {
                let drum = Mesh::cylinder(DVec3::ZERO, 2.0, 2.0, 1000).unwrap();
                let block = Mesh::box_centered(DVec3::new(2.0, 0.0, 1.0), DVec3::ONE).unwrap();
                boolean(&drum, &block, CsgOp::Union).unwrap().stats()
            })
            .unwrap()
            .join()
            .unwrap();
        assert!(result.is_watertight);
        assert!((result.bbox.unwrap().max[0] - 2.5).abs() < 1e-9);
    }

    #[test]
    fn a_boolean_that_cuts_too_many_pieces_is_an_error() {
        let a = Mesh::box_centered(DVec3::ZERO, DVec3::splat(2.0)).unwrap();
        let b = Mesh::cylinder(DVec3::new(0.0, 0.0, -2.0), 0.5, 4.0, 32).unwrap();
        let msg = boolean_with_limit(&a, &b, CsgOp::Difference, 10)
            .unwrap_err()
            .to_string();
        assert!(msg.contains("more than 10 pieces"), "{msg}");
        assert!(boolean_with_limit(&a, &b, CsgOp::Difference, MAX_SPLIT_PIECES).is_ok());
    }
}
