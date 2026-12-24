//! Flat areas that cuts left in splinters, laid out again with as few triangles as they need.

use std::collections::{BTreeMap, HashMap};

use glam::DVec3;

use super::cut::NEAR;
use super::faces::fill_face;
use crate::geometry::Mesh;

/// Faces that lean less than this off each other, as the sine of the angle, may be one flat area.
const LEVEL: f64 = 1e-6;

/// The same closed shape with each flat area triangulated anew from its outline, and corners in
/// the middle of straight edges gone; `None` when that saves nothing.
pub(super) fn tidied(mesh: &Mesh) -> Option<Mesh> {
    let (points, faces) = (mesh.vertices(), mesh.faces());
    if mesh.face_colors().is_some() {
        return None;
    }
    let at = |i: u32| points[i as usize];
    let mut across: HashMap<(u32, u32), Vec<u32>> = HashMap::with_capacity(faces.len() * 3 / 2);
    for (i, f) in faces.iter().enumerate() {
        for k in 0..3 {
            let (u, v) = (f[k], f[(k + 1) % 3]);
            across
                .entry((u.min(v), u.max(v)))
                .or_default()
                .push(i as u32);
        }
    }
    if across.values().any(|on| on.len() % 2 == 1) {
        return None;
    }
    let turn = |f: [u32; 3]| (at(f[1]) - at(f[0])).cross(at(f[2]) - at(f[0]));

    // Flat areas, each grown from its biggest face, whose plane is the surest.
    let mut order: Vec<usize> = (0..faces.len()).collect();
    let size: Vec<f64> = faces.iter().map(|&f| turn(f).length()).collect();
    order.sort_by(|&a, &b| size[b].total_cmp(&size[a]).then(a.cmp(&b)));
    let mut area_of: Vec<u32> = vec![u32::MAX; faces.len()];
    let mut areas: Vec<Vec<usize>> = Vec::new();
    for first in order {
        if area_of[first] != u32::MAX {
            continue;
        }
        let id = areas.len() as u32;
        area_of[first] = id;
        let mut area = vec![first];
        let normal = turn(faces[first]).normalize_or_zero();
        let from = at(faces[first][0]);
        let mut next = 0;
        while next < area.len() && normal != DVec3::ZERO {
            let f = faces[area[next]];
            next += 1;
            for k in 0..3 {
                let (u, v) = (f[k], f[(k + 1) % 3]);
                let [a, b] = across[&(u.min(v), u.max(v))][..] else {
                    continue;
                };
                let j = (if a as usize == area[next - 1] { b } else { a }) as usize;
                if area_of[j] != u32::MAX {
                    continue;
                }
                let level = faces[j]
                    .iter()
                    .all(|&i| (at(i) - from).dot(normal).abs() < NEAR / 2.0);
                let n = turn(faces[j]);
                // The sides of slivers may face anywhere.
                let sliver = size[j]
                    < NEAR
                        * 10.0
                        * faces[j]
                            .map(at)
                            .iter()
                            .fold(0.0f64, |far, p| far.max(p.distance(at(faces[j][0]))));
                if level
                    && (sliver
                        || (n.dot(normal) > 0.0
                            && n.cross(normal).length()
                                < LEVEL.max(NEAR / size[j].sqrt()) * size[j]))
                {
                    area_of[j] = id;
                    area.push(j);
                }
            }
        }
        areas.push(area);
    }
    if areas.len() == faces.len() {
        return None;
    }

    // The outlines of the areas, as the next corner after each.
    let mut outlines: Vec<BTreeMap<u32, u32>> = Vec::with_capacity(areas.len());
    let mut on: Vec<Vec<u32>> = vec![Vec::new(); points.len()];
    let mut plain = vec![true; areas.len()];
    for (id, area) in areas.iter().enumerate() {
        let mut onward = BTreeMap::new();
        for &i in area {
            let f = faces[i];
            for k in 0..3 {
                let (u, v) = (f[k], f[(k + 1) % 3]);
                let sides = &across[&(u.min(v), u.max(v))];
                let inside =
                    sides.len() == 2 && sides.iter().all(|&j| area_of[j as usize] == id as u32);
                if !inside {
                    // Two outlines through one corner can't be told apart this way.
                    plain[id] &= onward.insert(u, v).is_none();
                    on[u as usize].push(id as u32);
                }
            }
        }
        outlines.push(onward);
    }
    // A corner between only two areas, on a straight line between its neighbours, can go.
    let before: Vec<HashMap<u32, u32>> = outlines
        .iter()
        .map(|o| o.iter().map(|(&u, &v)| (v, u)).collect())
        .collect();
    let out = loop {
        let mut gone = vec![false; points.len()];
        for (i, ids) in on.iter().enumerate() {
            let i = i as u32;
            let [a, b] = ids[..] else { continue };
            if a == b || !plain[a as usize] || !plain[b as usize] {
                continue;
            }
            let ways = [a, b].map(|id| {
                Some((
                    *before[id as usize].get(&i)?,
                    *outlines[id as usize].get(&i)?,
                ))
            });
            let [Some((u, v)), Some((w, x))] = ways else {
                continue;
            };
            if (u, v) != (x, w) {
                continue;
            }
            // The corners that stay on both sides, and those between that are gone already: all
            // must be on the line, so that a curve of short pieces isn't straightened bit by bit.
            let mut between = vec![i];
            let (mut u, mut v) = (u, v);
            while gone[u as usize] && u != v {
                between.push(u);
                u = before[a as usize][&u];
            }
            while gone[v as usize] && u != v {
                between.push(v);
                v = outlines[a as usize][&v];
            }
            let along = at(v) - at(u);
            gone[i as usize] = between.into_iter().all(|p| {
                let t = (at(p) - at(u)).dot(along) / along.length_squared();
                t > 0.0 && t < 1.0 && at(p).distance(at(u) + along * t) < NEAR / 10.0
            });
        }

        let mut again = false;
        let mut out: Vec<[u32; 3]> = Vec::with_capacity(faces.len());
        for (id, area) in areas.iter().enumerate() {
            let onward = &outlines[id];
            let whole: f64 = area.iter().map(|&i| size[i]).sum();
            let laid = || -> Option<Vec<[u32; 3]>> {
                let mut left = onward.clone();
                let mut rings: Vec<Vec<u32>> = Vec::new();
                while let Some((&start, _)) = left.iter().next() {
                    let mut ring = Vec::new();
                    let mut here = start;
                    while let Some(next) = left.remove(&here) {
                        if !gone[here as usize] {
                            ring.push(here);
                        }
                        here = next;
                    }
                    if here != start {
                        return None;
                    }
                    if ring.len() >= 3 {
                        rings.push(ring);
                    }
                }
                // The outline is the ring that goes round the way the area faces.
                let normal = turn(faces[area[0]]).normalize_or_zero();
                let round = |r: &Vec<u32>| -> f64 {
                    (1..r.len() - 1)
                        .map(|k| turn([r[0], r[k], r[k + 1]]).dot(normal))
                        .sum()
                };
                let outer: Vec<usize> = (0..rings.len())
                    .filter(|&i| round(&rings[i]) > 0.0)
                    .collect();
                let [outer] = outer[..] else { return None };
                rings.swap(0, outer);
                let ids = rings.concat();
                let places: Vec<Vec<DVec3>> = rings
                    .iter()
                    .map(|r| r.iter().map(|&i| at(i)).collect())
                    .collect();
                let laid: Vec<[u32; 3]> = fill_face(&places)
                    .into_iter()
                    .map(|t| t.map(|k| ids[k as usize]))
                    .collect();
                let covered: f64 = laid.iter().map(|&f| turn(f).length()).sum();
                // Each side of the rings once, and all others twice.
                let mut sides: HashMap<(u32, u32), i32> = HashMap::new();
                for f in &laid {
                    for k in 0..3 {
                        let (u, v) = (f[k], f[(k + 1) % 3]);
                        *sides.entry((u.min(v), u.max(v))).or_default() +=
                            if u < v { 1 } else { -1 };
                    }
                }
                for r in &rings {
                    for (k, &u) in r.iter().enumerate() {
                        let v = r[(k + 1) % r.len()];
                        *sides.entry((u.min(v), u.max(v))).or_default() -=
                            if u < v { 1 } else { -1 };
                    }
                }
                let fits = (covered - whole).abs() <= 1e-6 * whole + NEAR * whole.sqrt();
                (fits && sides.values().all(|n| *n == 0)).then_some(laid)
            };
            let corner_gone = onward.keys().any(|&i| gone[i as usize]);
            if area.len() < 2 && !corner_gone {
                out.extend(area.iter().map(|&i| faces[i]));
                continue;
            }
            match if plain[id] { laid() } else { None } {
                Some(laid) => out.extend(laid),
                // Its corners must all stay, and with them those of its neighbours.
                None if corner_gone => {
                    plain[id] = false;
                    again = true;
                }
                None => out.extend(area.iter().map(|&i| faces[i])),
            }
        }
        if !again {
            break out;
        }
    };
    let mut sides: HashMap<(u32, u32), i32> = HashMap::with_capacity(out.len() * 3 / 2);
    for f in &out {
        for k in 0..3 {
            let (u, v) = (f[k], f[(k + 1) % 3]);
            *sides.entry((u.min(v), u.max(v))).or_default() += if u < v { 1 } else { -1 };
        }
    }
    if out.len() >= faces.len() || sides.values().any(|n| *n != 0) {
        return None;
    }
    let mut place: Vec<u32> = vec![u32::MAX; points.len()];
    let mut kept = Vec::new();
    let mut out = out;
    for i in out.iter_mut().flatten() {
        let to = &mut place[*i as usize];
        if *to == u32::MAX {
            *to = kept.len() as u32;
            kept.push(points[*i as usize]);
        }
        *i = *to;
    }
    Mesh::new(kept, out).ok()
}
