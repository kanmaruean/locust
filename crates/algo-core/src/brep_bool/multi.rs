use glam::DVec3;
use truck_modeling::{Matrix4, Solid, Vector3, builder};

use crate::brep::{
    Brep, MAX_BREP_COORD, MAX_BREP_SIZE, check_finite_f64, local_frame, to_vec3, too_big, too_far,
};
use crate::error::{CoreError, Result};

use super::{BBox3, BoolOp, boolean};

struct ClusterUnionFind {
    parent: Vec<usize>,
}

impl ClusterUnionFind {
    fn new(len: usize) -> Self {
        Self {
            parent: (0..len).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            let p = self.parent[x];
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return;
        }
        if ra < rb {
            self.parent[rb] = ra;
        } else {
            self.parent[ra] = rb;
        }
    }
}

pub(crate) fn union_all(breps: &[&Brep], tol: f64) -> Result<Vec<Brep>> {
    if breps.is_empty() {
        return Err(CoreError::InvalidParameter(
            "brep_union_all requires at least one B-Rep solid".into(),
        ));
    }
    check_finite_f64(tol, "brep union_all tolerance")?;
    if tol <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "brep_union_all tolerance must be > 0, got {tol}"
        )));
    }
    if breps.len() == 1 {
        return Ok(vec![breps[0].clone()]);
    }

    let mut world_boxes = Vec::with_capacity(breps.len());
    for brep in breps {
        let local_bbox = BBox3::from_solid(brep.solid())?;
        let world_bbox = local_bbox.translated(to_vec3(brep.origin()));
        world_boxes.push(world_bbox);
    }

    let mut uf = ClusterUnionFind::new(breps.len());
    for i in 0..breps.len() {
        for j in (i + 1)..breps.len() {
            if world_boxes[i].overlaps(&world_boxes[j], tol) {
                uf.union(i, j);
            }
        }
    }

    let mut clusters: Vec<(usize, Vec<usize>)> = Vec::new();
    let mut root_pos: Vec<Option<usize>> = vec![None; breps.len()];
    for i in 0..breps.len() {
        let r = uf.find(i);
        if let Some(pos) = root_pos[r] {
            clusters[pos].1.push(i);
        } else {
            let pos = clusters.len();
            root_pos[r] = Some(pos);
            clusters.push((r, vec![i]));
        }
    }

    let mut out = Vec::with_capacity(clusters.len());
    for (_, members) in clusters {
        if members.len() == 1 {
            out.push(breps[members[0]].clone());
            continue;
        }

        let mut cluster_bbox = BBox3::empty();
        for &idx in &members {
            cluster_bbox = cluster_bbox.merge(&world_boxes[idx]);
        }
        let lo = DVec3::new(cluster_bbox.min.x, cluster_bbox.min.y, cluster_bbox.min.z);
        let hi = DVec3::new(cluster_bbox.max.x, cluster_bbox.max.y, cluster_bbox.max.z);
        let frame = local_frame(&[lo, hi]);

        for &idx in &members {
            let wb = &world_boxes[idx];
            let local_lo = DVec3::new(wb.min.x, wb.min.y, wb.min.z) - frame;
            let local_hi = DVec3::new(wb.max.x, wb.max.y, wb.max.z) - frame;
            let local_max = local_lo.abs().max(local_hi.abs()).max_element();
            if local_max.is_nan() || local_max > MAX_BREP_SIZE {
                return Err(too_big(
                    "the distance between solids in a brep_union_all cluster",
                    local_max,
                ));
            }
            let world_max = DVec3::new(wb.min.x, wb.min.y, wb.min.z)
                .abs()
                .max(DVec3::new(wb.max.x, wb.max.y, wb.max.z).abs())
                .max_element();
            if world_max.is_nan() || world_max > MAX_BREP_COORD {
                return Err(too_far("brep_union_all cluster coordinate", world_max));
            }
        }

        let mut layer: Vec<Solid> = Vec::with_capacity(members.len());
        for &idx in &members {
            let b = breps[idx];
            if b.origin() == frame {
                layer.push(b.solid().clone());
            } else {
                let shift = b.origin() - frame;
                layer.push(builder::transformed(
                    b.solid(),
                    Matrix4::from_translation(Vector3::new(shift.x, shift.y, shift.z)),
                ));
            }
        }

        while layer.len() > 1 {
            let mut next = Vec::with_capacity(layer.len().div_ceil(2));
            let mut iter = layer.into_iter();
            while let Some(a) = iter.next() {
                if let Some(b) = iter.next() {
                    next.push(boolean(&a, &b, BoolOp::Union, tol)?);
                } else {
                    next.push(a);
                }
            }
            layer = next;
        }

        let solid = layer.into_iter().next().ok_or_else(|| {
            CoreError::InvalidParameter("brep_union_all produced empty cluster".into())
        })?;
        out.push(Brep::placed(solid, frame, "brep union_all")?);
    }

    Ok(out)
}
