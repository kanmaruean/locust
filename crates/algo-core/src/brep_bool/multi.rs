use std::cmp::Reverse;

use glam::DVec3;
use truck_modeling::{Matrix4, Solid, Surface, builder};

use crate::brep::{
    Brep, LOCAL_FRAME_DISTANCE, MAX_BREP_COORD, MAX_BREP_SIZE, check_finite_f64, local_frame,
    to_vec3, too_big, too_far,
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

fn breps_overlap(origin_a: DVec3, box_a: &BBox3, origin_b: DVec3, box_b: &BBox3, tol: f64) -> bool {
    let delta = origin_b - origin_a;
    let max_delta = delta.abs().max_element();
    if !max_delta.is_finite() || max_delta > 2.0 * MAX_BREP_SIZE + tol {
        return false;
    }
    box_a.overlaps(&box_b.translated(to_vec3(delta)), tol)
}

fn cluster_frame(anchor: DVec3, rel_lo: DVec3, rel_hi: DVec3) -> DVec3 {
    if anchor == DVec3::ZERO {
        return local_frame(&[rel_lo, rel_hi]);
    }
    let rel_center = (rel_lo + rel_hi) * 0.5;
    let world_center = anchor + rel_center;
    if !world_center.is_finite() {
        return DVec3::ZERO;
    }
    if world_center.abs().max_element() <= LOCAL_FRAME_DISTANCE {
        DVec3::ZERO
    } else {
        anchor + rel_center.round()
    }
}

fn is_compact_hub(solid: &Solid, bbox: &BBox3) -> bool {
    let has_revolved = solid
        .face_iter()
        .any(|f| matches!(f.surface(), Surface::RevolutedCurve(_)));
    if !has_revolved {
        return false;
    }
    let ext = bbox.max - bbox.min;
    let max_e = ext.x.max(ext.y).max(ext.z);
    let min_e = ext.x.min(ext.y).min(ext.z);
    min_e > 0.0 && max_e / min_e <= 2.0
}

fn union_balanced_tree(mut layer: Vec<Solid>, tol: f64) -> Result<Solid> {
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
    layer
        .into_iter()
        .next()
        .ok_or_else(|| CoreError::InvalidParameter("brep_union_all produced empty cluster".into()))
}

fn union_hub_first(
    breps: &[&Brep],
    local_boxes: &[BBox3],
    members: &[usize],
    solids: Vec<Solid>,
    tol: f64,
) -> Result<Solid> {
    let m = members.len();
    let is_hub: Vec<bool> = members
        .iter()
        .map(|&idx| is_compact_hub(breps[idx].solid(), &local_boxes[idx]))
        .collect();
    if !is_hub.iter().any(|&h| h) {
        return union_balanced_tree(solids, tol);
    }

    let mut adj = vec![Vec::new(); m];
    for u in 0..m {
        let iu = members[u];
        for v in (u + 1)..m {
            let iv = members[v];
            if breps_overlap(
                breps[iu].origin(),
                &local_boxes[iu],
                breps[iv].origin(),
                &local_boxes[iv],
                tol,
            ) {
                adj[u].push(v);
                adj[v].push(u);
            }
        }
    }

    let seed = (0..m)
        .max_by_key(|&u| (is_hub[u], adj[u].len(), Reverse(u)))
        .ok_or_else(|| {
            CoreError::InvalidParameter("brep_union_all produced empty cluster".into())
        })?;

    let mut slots: Vec<Option<Solid>> = solids.into_iter().map(Some).collect();
    let mut merged = vec![false; m];
    merged[seed] = true;
    let mut acc = slots[seed].take().ok_or_else(|| {
        CoreError::InvalidParameter("brep_union_all missing cluster seed solid".into())
    })?;
    let mut merged_count = 1usize;

    while merged_count < m {
        let next_idx = (0..m)
            .filter(|&v| !merged[v] && adj[v].iter().any(|&w| merged[w]))
            .max_by_key(|&v| {
                let merged_hub_nbrs = adj[v].iter().filter(|&&w| merged[w] && is_hub[w]).count();
                (is_hub[v], merged_hub_nbrs, adj[v].len(), Reverse(v))
            })
            .ok_or_else(|| {
                CoreError::InvalidParameter(
                    "brep_union_all cluster became disconnected during merge".into(),
                )
            })?;

        let rhs = slots[next_idx].take().ok_or_else(|| {
            CoreError::InvalidParameter("brep_union_all missing cluster member solid".into())
        })?;
        acc = boolean(&acc, &rhs, BoolOp::Union, tol)?;
        merged[next_idx] = true;
        merged_count += 1;
    }

    Ok(acc)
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

    let mut local_boxes = Vec::with_capacity(breps.len());
    for brep in breps {
        local_boxes.push(BBox3::from_solid(brep.solid())?);
    }

    let mut uf = ClusterUnionFind::new(breps.len());
    for i in 0..breps.len() {
        for j in (i + 1)..breps.len() {
            if breps_overlap(
                breps[i].origin(),
                &local_boxes[i],
                breps[j].origin(),
                &local_boxes[j],
                tol,
            ) {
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

        let anchor = breps[members[0]].origin();
        let mut rel_cluster_bbox = BBox3::empty();
        for &idx in &members {
            let rel_shift = breps[idx].origin() - anchor;
            let rel_bbox = local_boxes[idx].translated(to_vec3(rel_shift));
            rel_cluster_bbox = rel_cluster_bbox.merge(&rel_bbox);
        }
        let rel_lo = DVec3::new(
            rel_cluster_bbox.min.x,
            rel_cluster_bbox.min.y,
            rel_cluster_bbox.min.z,
        );
        let rel_hi = DVec3::new(
            rel_cluster_bbox.max.x,
            rel_cluster_bbox.max.y,
            rel_cluster_bbox.max.z,
        );
        let frame = cluster_frame(anchor, rel_lo, rel_hi);

        let mut solids: Vec<Solid> = Vec::with_capacity(members.len());
        for &idx in &members {
            let b = breps[idx];
            let shift = if frame == DVec3::ZERO {
                b.origin()
            } else {
                (b.origin() - anchor) - (frame - anchor)
            };
            let lb = &local_boxes[idx];
            let local_lo = DVec3::new(lb.min.x, lb.min.y, lb.min.z) + shift;
            let local_hi = DVec3::new(lb.max.x, lb.max.y, lb.max.z) + shift;
            let local_max = local_lo.abs().max(local_hi.abs()).max_element();
            if local_max.is_nan() || local_max > MAX_BREP_SIZE {
                return Err(too_big(
                    "the distance between solids in a brep_union_all cluster",
                    local_max,
                ));
            }
            let world_max = (local_lo + frame)
                .abs()
                .max((local_hi + frame).abs())
                .max_element();
            if world_max.is_nan() || world_max > MAX_BREP_COORD {
                return Err(too_far("brep_union_all cluster coordinate", world_max));
            }

            if shift == DVec3::ZERO {
                solids.push(b.solid().clone());
            } else {
                solids.push(builder::transformed(
                    b.solid(),
                    Matrix4::from_translation(to_vec3(shift)),
                ));
            }
        }

        let solid = union_hub_first(breps, &local_boxes, &members, solids, tol)?;
        out.push(Brep::placed(solid, frame, "brep union_all")?);
    }

    Ok(out)
}
