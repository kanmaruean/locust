use std::collections::{BTreeMap, BTreeSet, HashMap};

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::Mesh;

const EPSILON: f64 = 1e-7;
const WELD_SCALE: f64 = 1e6;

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
        let t = self.normal.dot(p) - self.w;
        if t < -EPSILON {
            BACK
        } else if t > EPSILON {
            FRONT
        } else {
            COPLANAR
        }
    }

    fn split_polygon(&self, polygon: BspPolygon) -> SplitResult {
        let mut poly_type = 0u8;
        let mut types = Vec::with_capacity(polygon.vertices.len());
        for &v in &polygon.vertices {
            let t = self.classify_point(v);
            poly_type |= t;
            types.push(t);
        }

        match poly_type {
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
        }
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
    front: Option<Box<BspNode>>,
    back: Option<Box<BspNode>>,
    polygons: Vec<BspPolygon>,
}

impl BspNode {
    fn from_polygons(polygons: Vec<BspPolygon>) -> Self {
        let mut node = Self::default();
        if !polygons.is_empty() {
            node.build(polygons);
        }
        node
    }

    fn invert(&mut self) {
        for p in &mut self.polygons {
            p.flip();
        }
        if let Some(plane) = &mut self.plane {
            plane.flip();
        }
        if let Some(front) = &mut self.front {
            front.invert();
        }
        if let Some(back) = &mut self.back {
            back.invert();
        }
        std::mem::swap(&mut self.front, &mut self.back);
    }

    fn clip_polygons(&self, polygons: Vec<BspPolygon>) -> Vec<BspPolygon> {
        let Some(plane) = self.plane else {
            return polygons;
        };
        let mut front = Vec::new();
        let mut back = Vec::new();
        for poly in polygons {
            match plane.split_polygon(poly) {
                SplitResult::CoplanarFront(p) | SplitResult::Front(p) => front.push(p),
                SplitResult::CoplanarBack(p) | SplitResult::Back(p) => back.push(p),
                SplitResult::Spanning { front: f, back: b } => {
                    if let Some(p) = f {
                        front.push(p);
                    }
                    if let Some(p) = b {
                        back.push(p);
                    }
                }
            }
        }
        if let Some(f_node) = &self.front {
            front = f_node.clip_polygons(front);
        }
        if let Some(b_node) = &self.back {
            back = b_node.clip_polygons(back);
        } else {
            back.clear();
        }
        front.extend(back);
        front
    }

    fn clip_to(&mut self, bsp: &BspNode) {
        let taken = std::mem::take(&mut self.polygons);
        self.polygons = bsp.clip_polygons(taken);
        if let Some(front) = &mut self.front {
            front.clip_to(bsp);
        }
        if let Some(back) = &mut self.back {
            back.clip_to(bsp);
        }
    }

    fn all_polygons(&self) -> Vec<BspPolygon> {
        let mut out = self.polygons.clone();
        if let Some(front) = &self.front {
            out.extend(front.all_polygons());
        }
        if let Some(back) = &self.back {
            out.extend(back.all_polygons());
        }
        out
    }

    fn build(&mut self, polygons: Vec<BspPolygon>) {
        if polygons.is_empty() {
            return;
        }
        let plane = match self.plane {
            Some(p) => p,
            None => {
                let chosen = choose_best_splitter(&polygons);
                self.plane = Some(chosen);
                chosen
            }
        };

        let mut front = Vec::new();
        let mut back = Vec::new();
        for poly in polygons {
            match plane.split_polygon(poly) {
                SplitResult::CoplanarFront(p) | SplitResult::CoplanarBack(p) => {
                    self.polygons.push(p)
                }
                SplitResult::Front(p) => front.push(p),
                SplitResult::Back(p) => back.push(p),
                SplitResult::Spanning { front: f, back: b } => {
                    if let Some(p) = f {
                        front.push(p);
                    }
                    if let Some(p) = b {
                        back.push(p);
                    }
                }
            }
        }

        if !front.is_empty() {
            self.front
                .get_or_insert_with(|| Box::new(BspNode::default()))
                .build(front);
        }
        if !back.is_empty() {
            self.back
                .get_or_insert_with(|| Box::new(BspNode::default()))
                .build(back);
        }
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

fn mesh_to_polygons(mesh: &Mesh) -> Vec<BspPolygon> {
    let verts = mesh.vertices();
    let mut polys = Vec::with_capacity(mesh.faces().len());
    for &[a, b, c] in mesh.faces() {
        let va = verts[a as usize];
        let vb = verts[b as usize];
        let vc = verts[c as usize];
        if let Some(plane) = Plane::from_points(va, vb, vc) {
            polys.push(BspPolygon {
                vertices: vec![va, vb, vc],
                plane,
            });
        }
    }
    polys
}

fn intern_vertex(
    vertices: &mut Vec<DVec3>,
    weld_map: &mut HashMap<(i64, i64, i64), u32>,
    p: DVec3,
) -> Result<u32> {
    let key = (
        (p.x * WELD_SCALE).round() as i64,
        (p.y * WELD_SCALE).round() as i64,
        (p.z * WELD_SCALE).round() as i64,
    );
    if let Some(&idx) = weld_map.get(&key) {
        return Ok(idx);
    }
    let idx = u32::try_from(vertices.len()).map_err(|_| CoreError::VertexOverflow)?;
    vertices.push(p);
    weld_map.insert(key, idx);
    Ok(idx)
}

fn polygons_to_mesh(polygons: &[BspPolygon]) -> Result<Mesh> {
    let mut vertices: Vec<DVec3> = Vec::new();
    let mut faces: Vec<[u32; 3]> = Vec::new();
    let mut weld_map: HashMap<(i64, i64, i64), u32> = HashMap::new();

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
    let faces = stitch_t_junctions(&vertices, faces);
    Mesh::new(vertices, faces)
}

/// Split triangles whose edges pass strictly through another vertex in the mesh (BSP T-junctions).
/// Uses `BTreeMap`/`BTreeSet` and midpoint-first tie breaking for 100% deterministic output.
fn stitch_t_junctions(vertices: &[DVec3], mut faces: Vec<[u32; 3]>) -> Vec<[u32; 3]> {
    const TOL: f64 = 1e-5;
    const TOL_SQ: f64 = TOL * TOL;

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
                if len_sq <= TOL_SQ {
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
                    if dist_sq < TOL_SQ {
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
pub fn boolean(a: &Mesh, b: &Mesh, op: CsgOp) -> Result<Mesh> {
    if a.faces().is_empty() && b.faces().is_empty() {
        return Ok(Mesh::empty());
    }
    if a.faces().is_empty() {
        return Ok(match op {
            CsgOp::Union => b.clone(),
            CsgOp::Difference | CsgOp::Intersection => Mesh::empty(),
        });
    }
    if b.faces().is_empty() {
        return Ok(match op {
            CsgOp::Union | CsgOp::Difference => a.clone(),
            CsgOp::Intersection => Mesh::empty(),
        });
    }

    let mut bsp_a = BspNode::from_polygons(mesh_to_polygons(a));
    let mut bsp_b = BspNode::from_polygons(mesh_to_polygons(b));

    match op {
        CsgOp::Union => {
            bsp_a.clip_to(&bsp_b);
            bsp_b.clip_to(&bsp_a);
            bsp_b.invert();
            bsp_b.clip_to(&bsp_a);
            bsp_b.invert();
            bsp_a.build(bsp_b.all_polygons());
        }
        CsgOp::Difference => {
            bsp_a.invert();
            bsp_a.clip_to(&bsp_b);
            bsp_b.clip_to(&bsp_a);
            bsp_b.invert();
            bsp_b.clip_to(&bsp_a);
            bsp_b.invert();
            bsp_a.build(bsp_b.all_polygons());
            bsp_a.invert();
        }
        CsgOp::Intersection => {
            bsp_a.invert();
            bsp_b.clip_to(&bsp_a);
            bsp_b.invert();
            bsp_a.clip_to(&bsp_b);
            bsp_b.clip_to(&bsp_a);
            bsp_a.build(bsp_b.all_polygons());
            bsp_a.invert();
        }
    }

    polygons_to_mesh(&bsp_a.all_polygons())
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
}
