use std::collections::{BTreeMap, BTreeSet, VecDeque};

use truck_modeling::{MetricSpace, Point3, PolylineCurve};

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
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

fn quantize_cell(p: Point3, cell_size: f64) -> [i64; 3] {
    let q = |x: f64| {
        let scaled = (x / cell_size).floor();
        if scaled.is_finite() {
            scaled.clamp(i64::MIN as f64 + 2.0, i64::MAX as f64 - 2.0) as i64
        } else {
            0
        }
    };
    [q(p.x), q(p.y), q(p.z)]
}

pub(crate) fn construct_polylines(
    lines: &[(Point3, Point3)],
    snap_tol: f64,
) -> Vec<PolylineCurve<Point3>> {
    let tol = snap_tol.max(1e-9);
    let tol2 = tol * tol;

    let mut raw_pts = Vec::with_capacity(lines.len() * 2);
    let mut raw_edges = Vec::with_capacity(lines.len());
    for &(a, b) in lines {
        if !a.x.is_finite()
            || !a.y.is_finite()
            || !a.z.is_finite()
            || !b.x.is_finite()
            || !b.y.is_finite()
            || !b.z.is_finite()
        {
            continue;
        }
        if a.distance2(b) <= tol2 {
            continue;
        }
        let ia = raw_pts.len();
        raw_pts.push(a);
        let ib = raw_pts.len();
        raw_pts.push(b);
        raw_edges.push((ia, ib));
    }

    if raw_edges.is_empty() {
        return Vec::new();
    }

    let mut uf = UnionFind::new(raw_pts.len());
    let mut grid: BTreeMap<[i64; 3], Vec<usize>> = BTreeMap::new();

    for (idx, &pt) in raw_pts.iter().enumerate() {
        let cell = quantize_cell(pt, tol);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let neighbor = [cell[0] + dx, cell[1] + dy, cell[2] + dz];
                    if let Some(bucket) = grid.get(&neighbor) {
                        for &other in bucket {
                            if pt.distance2(raw_pts[other]) <= tol2 {
                                uf.union(idx, other);
                            }
                        }
                    }
                }
            }
        }
        grid.entry(cell).or_default().push(idx);
    }

    let mut root_to_node: BTreeMap<usize, usize> = BTreeMap::new();
    let mut coords: Vec<Point3> = Vec::new();
    let mut point_node = vec![0usize; raw_pts.len()];
    for (idx, _) in raw_pts.iter().enumerate() {
        let root = uf.find(idx);
        let node = if let Some(&existing) = root_to_node.get(&root) {
            existing
        } else {
            let next = coords.len();
            coords.push(raw_pts[root]);
            root_to_node.insert(root, next);
            next
        };
        point_node[idx] = node;
    }

    let mut adj: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); coords.len()];
    for (ia, ib) in raw_edges {
        let u = point_node[ia];
        let v = point_node[ib];
        if u != v {
            adj[u].insert(v);
            adj[v].insert(u);
        }
    }

    let mut res = Vec::new();
    loop {
        let start = adj
            .iter()
            .position(|nbrs| nbrs.len() == 1)
            .or_else(|| adj.iter().position(|nbrs| !nbrs.is_empty()));
        let Some(start) = start else {
            break;
        };

        let mut wire: VecDeque<(usize, Point3)> = VecDeque::new();
        wire.push_back((start, coords[start]));

        let mut curr = start;
        while let Some(next) = adj[curr].pop_first() {
            adj[next].remove(&curr);
            wire.push_back((next, coords[next]));
            curr = next;
            if curr == start {
                break;
            }
        }

        while let Some(&(front_idx, _)) = wire.front() {
            if let Some(&(back_idx, _)) = wire.back()
                && wire.len() > 2
                && front_idx == back_idx
            {
                break;
            }
            let Some(prev) = adj[front_idx].pop_first() else {
                break;
            };
            adj[prev].remove(&front_idx);
            wire.push_front((prev, coords[prev]));
        }

        let pts: Vec<Point3> = wire.into_iter().map(|(_, p)| p).collect();
        if pts.len() >= 2 {
            res.push(PolylineCurve(pts));
        }
    }

    res
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stitches_closed_loop_straddling_grid_boundaries() {
        let eps = 3.0e-7;
        let segs = vec![
            (
                Point3::new(-1.0e-6 - eps, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
            ),
            (Point3::new(1.0 + eps, 0.0, 0.0), Point3::new(1.0, 1.0, 0.0)),
            (
                Point3::new(1.0, 1.0 + eps, 0.0),
                Point3::new(-1.0e-6 + eps, 1.0, 0.0),
            ),
            (
                Point3::new(-1.0e-6 - eps, 1.0 - eps, 0.0),
                Point3::new(-1.0e-6 + eps, 0.0 + eps, 0.0),
            ),
        ];
        let polys = construct_polylines(&segs, 1e-6);
        assert_eq!(polys.len(), 1);
        assert_eq!(polys[0].len(), 5);
        assert!((polys[0][0] - polys[0][4]).x.abs() < 1e-12);
        assert!((polys[0][0] - polys[0][4]).y.abs() < 1e-12);
    }
}
