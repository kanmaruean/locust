//! Finishing operations on exact B-Rep solids: fillets and chamfers on edges, offsets and
//! shells, and area, volume and centre-of-mass measurements.

mod blend;
mod intersect;
mod measure;
pub(crate) mod model;
pub(crate) mod offset;
mod select;

use std::collections::{BTreeMap, BTreeSet};

pub use measure::{MassProps, measure};
pub use select::{EdgeInfo, FaceInfo, edge_list, face_list, select_edges, select_faces};

use crate::brep::Brep;
use crate::error::Result;

/// Round `edges` (numbers from [`edge_list`]) with constant `radius`.
pub fn fillet(brep: &Brep, edges: &[usize], radius: f64) -> Result<Brep> {
    blend::blend(brep, edges, blend::Blend::Fillet(radius))
}

/// Bevel `edges` (numbers from [`edge_list`]), cutting back `distance` along both faces.
pub fn chamfer(brep: &Brep, edges: &[usize], distance: f64) -> Result<Brep> {
    blend::blend(brep, edges, blend::Blend::Chamfer(distance))
}

/// What `all` takes for a fillet or chamfer: every edge [`blendable_edges`] allows, less the
/// concave edges that share a corner with a convex one (one blend cannot round both there; the
/// convex edges are kept). Also says how many edges were left out for each reason.
pub fn blend_all_edges(brep: &Brep) -> Result<(Vec<usize>, usize, usize)> {
    let orig = model::Model::from_solid(brep.solid())?;
    let (m, merge) = orig.merged()?;
    let uses = m.uses();
    let mut chosen: BTreeSet<usize> = blendable_in(&m);
    let convex: BTreeMap<usize, bool> = chosen
        .iter()
        .map(|&e| (e, select::convexity(&m, &uses, e) == Some(true)))
        .collect();
    let all_ok = chosen.clone();
    loop {
        let mut at: BTreeMap<usize, (bool, bool)> = BTreeMap::new();
        for &e in &chosen {
            for v in [m.edges[e].a, m.edges[e].b] {
                let s = at.entry(v).or_default();
                if convex[&e] {
                    s.0 = true;
                } else {
                    s.1 = true;
                }
            }
        }
        let drop: Vec<usize> = chosen
            .iter()
            .copied()
            .filter(|&e| !convex[&e] && [m.edges[e].a, m.edges[e].b].iter().any(|v| at[v].0 && at[v].1))
            .collect();
        if drop.is_empty() {
            break;
        }
        for e in drop {
            chosen.remove(&e);
        }
    }
    let back = |set: &BTreeSet<usize>| -> Vec<usize> {
        (0..orig.edges.len())
            .filter(|&e| merge.edge[e].is_some_and(|n| set.contains(&n)))
            .collect()
    };
    let ok = back(&all_ok);
    let picked = back(&chosen);
    Ok((picked.clone(), orig.edges.len() - ok.len(), ok.len() - picked.len()))
}

/// Edges of a (merged) model that a fillet or chamfer can take.
fn blendable_in(m: &model::Model) -> BTreeSet<usize> {
    let uses = m.uses();
    let mut vedges: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut vfaces: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for (e, ed) in m.edges.iter().enumerate() {
        for v in [ed.a, ed.b] {
            vedges.entry(v).or_default().push(e);
            for u in &uses[e] {
                vfaces.entry(v).or_default().insert(u.face);
            }
        }
    }
    (0..m.edges.len())
        .filter(|&e| {
            blend::blendable(m, &uses, e).is_none()
                && [m.edges[e].a, m.edges[e].b]
                    .iter()
                    .all(|v| blend::corner_ok(m, &vfaces[v], &vedges[v], *v).is_none())
        })
        .collect()
}

/// The edges a fillet or chamfer can take: straight edges between two flat faces whose ends are
/// corners of exactly three flat faces.
pub fn blendable_edges(brep: &Brep) -> Result<Vec<usize>> {
    let orig = model::Model::from_solid(brep.solid())?;
    let (m, merge) = orig.merged()?;
    let ok = blendable_in(&m);
    Ok((0..orig.edges.len())
        .filter(|&e| merge.edge[e].is_some_and(|n| ok.contains(&n)))
        .collect())
}
/// Grow (positive `distance`) or shrink (negative) every face of `brep` by `distance`, keeping
/// sharp corners sharp and tangent edges tangent.
pub fn offset(brep: &Brep, distance: f64) -> Result<Brep> {
    offset::offset(brep, distance)
}

/// Hollow `brep` into walls `thickness` thick, measured inward from its faces, with the faces
/// `open` (numbers from [`face_list`]) removed; with none open the hollow is a closed void.
pub fn shell(brep: &Brep, thickness: f64, open: &[usize]) -> Result<Brep> {
    offset::shell(brep, thickness, open)
}

#[cfg(test)]
mod tests;
