//! Whether a closed triangle mesh passes through itself, for checking finished solids.

use std::collections::HashMap;

use glam::DVec3;

use crate::geometry::Mesh;

/// A point on each of two triangles that cross each other or lie over each other in one plane
/// (triangles that share a corner are not compared), or `None` if no two do.
pub(crate) fn first_crossing(mesh: &Mesh) -> Option<(DVec3, DVec3)> {
    let v = mesh.vertices();
    let f = mesh.faces();
    if f.is_empty() {
        return None;
    }
    let (lo, hi) = v
        .iter()
        .fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(l, h), &p| (l.min(p), h.max(p)));
    let size = (hi - lo).length().max(1e-300);
    let eps = 1e-9 * size;
    // Bucket triangles into a grid about as fine as the triangles.
    let mean_edge = f
        .iter()
        .map(|t| (v[t[1] as usize] - v[t[0] as usize]).length())
        .sum::<f64>()
        / f.len() as f64;
    let cell = (mean_edge * 2.0).max(size / 200.0).max(1e-300);
    let key = |p: DVec3| -> [i64; 3] {
        let q = ((p - lo) / cell).floor();
        [q.x as i64, q.y as i64, q.z as i64]
    };
    let hit = |i: usize, j: usize| -> Option<(DVec3, DVec3)> {
        let (ti, tj) = (f[i], f[j]);
        if ti.iter().any(|a| tj.contains(a)) {
            return None;
        }
        let a = ti.map(|k| v[k as usize]);
        let b = tj.map(|k| v[k as usize]);
        let (alo, ahi) = (a[0].min(a[1]).min(a[2]), a[0].max(a[1]).max(a[2]));
        let (blo, bhi) = (b[0].min(b[1]).min(b[2]), b[0].max(b[1]).max(b[2]));
        if (alo - bhi).max_element() > eps || (blo - ahi).max_element() > eps {
            return None;
        }
        (tris_cross(&a, &b, eps) || tris_overlap(&a, &b, eps))
            .then(|| ((a[0] + a[1] + a[2]) / 3.0, (b[0] + b[1] + b[2]) / 3.0))
    };
    // Triangles that would fill too many cells are compared with every other one instead.
    let mut large: Vec<usize> = Vec::new();
    let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (i, t) in f.iter().enumerate() {
        let (a, b, c) = (v[t[0] as usize], v[t[1] as usize], v[t[2] as usize]);
        let (l, h) = (key(a.min(b).min(c) - DVec3::splat(eps)), key(a.max(b).max(c) + DVec3::splat(eps)));
        if (h[0] - l[0] + 1) * (h[1] - l[1] + 1) * (h[2] - l[2] + 1) > 4096 {
            large.push(i);
            continue;
        }
        for x in l[0]..=h[0] {
            for y in l[1]..=h[1] {
                for z in l[2]..=h[2] {
                    grid.entry([x, y, z]).or_default().push(i);
                }
            }
        }
    }
    let mut keys: Vec<&[i64; 3]> = grid.keys().collect();
    keys.sort();
    for k in keys {
        let list = &grid[k];
        for (ii, &i) in list.iter().enumerate() {
            for &j in &list[ii + 1..] {
                if let Some(found) = hit(i, j) {
                    return Some(found);
                }
            }
        }
    }
    large
        .iter()
        .flat_map(|&i| (0..f.len()).map(move |j| (i, j)))
        .find_map(|(i, j)| hit(i, j))
}

/// Whether two triangles lie in one plane and share some area there (touching along a side or at
/// a corner does not count). Walls that have slid over each other do this without crossing.
fn tris_overlap(a: &[DVec3; 3], b: &[DVec3; 3], eps: f64) -> bool {
    let (na, nb) = (
        (a[1] - a[0]).cross(a[2] - a[0]).normalize_or_zero(),
        (b[1] - b[0]).cross(b[2] - b[0]).normalize_or_zero(),
    );
    if na == DVec3::ZERO
        || nb == DVec3::ZERO
        || b.iter().any(|&p| na.dot(p - a[0]).abs() > eps)
        || a.iter().any(|&p| nb.dot(p - b[0]).abs() > eps)
    {
        return false;
    }
    // Apart if some side of either triangle has the other wholly beyond it.
    let apart = |t: &[DVec3; 3], n: DVec3, o: &[DVec3; 3]| {
        (0..3).any(|i| {
            let inward = n.cross(t[(i + 1) % 3] - t[i]).normalize_or_zero();
            o.iter().all(|&p| inward.dot(p - t[i]) < 10.0 * eps)
        })
    };
    !apart(a, na, b) && !apart(b, nb, a)
}

/// Whether two triangles cross (properly: touching at a point or along a line does not count).
fn tris_cross(a: &[DVec3; 3], b: &[DVec3; 3], eps: f64) -> bool {
    let crosses = |p: &[DVec3; 3], q: &[DVec3; 3]| -> Option<(f64, f64)> {
        // Signed distances of p's corners from q's plane, and the interval p cuts on the line.
        let n = (q[1] - q[0]).cross(q[2] - q[0]);
        let ln = n.length();
        if ln <= 0.0 {
            return None;
        }
        let n = n / ln;
        let d: Vec<f64> = p.iter().map(|x| n.dot(*x - q[0])).collect();
        if d.iter().all(|&x| x > -eps) || d.iter().all(|&x| x < eps) {
            return None;
        }
        Some((0.0, 0.0))
    };
    if crosses(a, b).is_none() || crosses(b, a).is_none() {
        return false;
    }
    // Both triangles straddle the other's plane: compare their spans along the planes' line.
    let na = (a[1] - a[0]).cross(a[2] - a[0]);
    let nb = (b[1] - b[0]).cross(b[2] - b[0]);
    let dir = na.cross(nb);
    if dir.length() <= 1e-12 * na.length() * nb.length() {
        return false;
    }
    let span = |t: &[DVec3; 3], plane_n: DVec3, plane_p: DVec3| -> Option<(f64, f64)> {
        let n = plane_n.normalize();
        let d: Vec<f64> = t.iter().map(|x| n.dot(*x - plane_p)).collect();
        let mut pts = Vec::new();
        for i in 0..3 {
            let j = (i + 1) % 3;
            if (d[i] > 0.0) != (d[j] > 0.0) {
                let s = d[i] / (d[i] - d[j]);
                pts.push(t[i] + (t[j] - t[i]) * s);
            } else if d[i] == 0.0 {
                pts.push(t[i]);
            }
        }
        if pts.is_empty() {
            return None;
        }
        let proj: Vec<f64> = pts.iter().map(|p| p.dot(dir)).collect();
        Some((proj.iter().copied().fold(f64::INFINITY, f64::min), proj.iter().copied().fold(f64::NEG_INFINITY, f64::max)))
    };
    let (Some(sa), Some(sb)) = (span(a, nb, b[0]), span(b, na, a[0])) else {
        return false;
    };
    let tol = eps * dir.length();
    sa.0 < sb.1 - tol && sb.0 < sa.1 - tol
}
