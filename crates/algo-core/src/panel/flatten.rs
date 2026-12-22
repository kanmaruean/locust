//! Flattening an open triangle mesh onto a rectangle, to divide it into a grid.
//!
//! A sheet (one boundary) goes onto a rectangle with its four corners at the rectangle's; a band
//! (two boundaries, like an uncapped tube) goes onto a strip that wraps around. Boundary points
//! are spaced by length, and every inner vertex is a weighted average of its neighbours, with the
//! cotangent weights of the mesh's Laplacian (a harmonic map). Big and thin triangles are split
//! first and edges flipped until the mesh is Delaunay wherever it is smooth, which makes those
//! weights positive; the few left are held just above zero, so no triangle turns over. A flat or
//! rolled-up rectangle comes out undistorted. Where the surface curves both ways, a few rounds of
//! Yoshizawa, Belyaev and Seidel's reweighting ("A fast and simple stretch-minimizing mesh
//! parameterization", 2004) even out the cell sizes.

use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};
use std::f64::consts::{FRAC_PI_2, PI};

use glam::{DVec2, DVec3};

use super::bad;
use crate::error::Result;

/// A place in the mesh: a triangle and the weights of its corners.
pub(super) type Hit = (usize, [f64; 3]);

/// What lies under a triangle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Under {
    /// Nothing but the triangle itself.
    Mesh,
    /// An exact surface (by number), with its parameters at the triangle's corners.
    Exact(usize, [DVec2; 3]),
    /// A hole that was closed.
    Hole,
}

/// A flattened surface.
pub(super) struct Flat {
    /// Mean lengths along u and v.
    pub width: f64,
    pub height: f64,
    /// Whether u closes on itself.
    pub closed: bool,
    pub under: Vec<Under>,
    points: Vec<DVec3>,
    normals: Vec<DVec3>,
    tris: Vec<[usize; 3]>,
    /// Each triangle's corners in the unit square (u past 1 where a band wraps).
    uv: Vec<[DVec2; 3]>,
    sides: [Vec<SideEdge>; 4],
    bins: Vec<Vec<(usize, f64)>>,
    bin_count: usize,
}

/// A boundary edge, from `s0` to `s1` along its side, with its triangle and the triangle's
/// corners at its two ends.
#[derive(Clone, Copy)]
struct SideEdge {
    s0: f64,
    s1: f64,
    tri: usize,
    ends: [usize; 2],
}

/// How far outside a triangle (in corner weights) still counts as on its edge.
const ON_EDGE: f64 = 1e-9;

struct Mesh2 {
    points: Vec<DVec3>,
    tris: Vec<[usize; 3]>,
    under: Vec<Under>,
}

type Directed = BTreeMap<(usize, usize), usize>;

fn directed(tris: &[[usize; 3]]) -> Directed {
    tris.iter()
        .enumerate()
        .flat_map(|(t, f)| (0..3).map(move |k| ((f[k], f[(k + 1) % 3]), t)))
        .collect()
}

/// Boundary loops as vertices in the direction the triangles walk them.
fn loops(points: &[DVec3], edges: &Directed) -> Result<Vec<Vec<usize>>> {
    let mut next: BTreeMap<usize, usize> = BTreeMap::new();
    for &(a, b) in edges.keys() {
        if !edges.contains_key(&(b, a)) && next.insert(a, b).is_some() {
            let p = points[a];
            return Err(bad(format!(
                "the surface touches itself at a single point near ({:.4}, {:.4}, {:.4}), so it can't be divided",
                p.x, p.y, p.z
            )));
        }
    }
    let mut out = Vec::new();
    while let Some((&start, _)) = next.iter().next() {
        let mut ring = Vec::new();
        let mut at = start;
        while let Some(to) = next.remove(&at) {
            ring.push(at);
            at = to;
        }
        out.push(ring);
    }
    Ok(out)
}

impl Mesh2 {
    /// Split every inner edge that joins two points of one boundary loop at its middle:
    /// otherwise the part it cuts off would be flattened onto a line where both lie on one side.
    fn split_chords(&mut self, edges: &Directed, loop_of: &BTreeMap<usize, usize>) {
        let chords = edges
            .keys()
            .copied()
            .filter(|&(a, b)| {
                a < b
                    && edges.contains_key(&(b, a))
                    && loop_of.get(&a).is_some_and(|l| loop_of.get(&b) == Some(l))
            })
            .collect();
        self.split(chords);
    }

    /// Split long edges until none is longer than a small share of the surface, flipping edges
    /// in between for well-shaped triangles. A few big or thin triangles (a flat face often has
    /// nothing else) would make the grid lines kink.
    fn refine(&mut self, area: f64) {
        const PIECES: f64 = 600.0;
        const MOST: usize = 100_000;
        let longest = (area / PIECES).sqrt();
        for _ in 0..24 {
            let stuck = self.flip_edges();
            let mut long: BTreeSet<(usize, usize)> = self
                .tris
                .iter()
                .flat_map(|t| (0..3).map(|k| (t[k].min(t[(k + 1) % 3]), t[k].max(t[(k + 1) % 3]))))
                .filter(|&(a, b)| self.points[a].distance(self.points[b]) > longest)
                .collect();
            long.extend(stuck);
            if long.is_empty() || self.tris.len() + 2 * long.len() > MOST {
                break;
            }
            self.split(long);
        }
    }

    /// Flip edges until the mesh is Delaunay, where that keeps the surface: between triangles in
    /// one plane, or on one exact surface with no fold between them. Returns the edges it had to
    /// leave (splitting them makes their triangles fit).
    fn flip_edges(&mut self) -> BTreeSet<(usize, usize)> {
        let mut stuck = BTreeSet::new();
        let mut edges: HashMap<(usize, usize), usize> = HashMap::with_capacity(3 * self.tris.len());
        for (t, f) in self.tris.iter().enumerate() {
            for k in 0..3 {
                edges.insert((f[k], f[(k + 1) % 3]), t);
            }
        }
        let mut queue: VecDeque<(usize, usize)> =
            self.tris.iter().flat_map(|f| (0..3).map(|k| (f[k], f[(k + 1) % 3]))).filter(|(a, b)| a < b).collect();
        let mut left = 30 * self.tris.len();
        while let Some((a, b)) = queue.pop_front() {
            let (Some(&s), Some(&t)) = (edges.get(&(a, b)), edges.get(&(b, a))) else { continue };
            let (Some(i), Some(j)) = (self.tris[s].iter().position(|&v| v == a), self.tris[t].iter().position(|&v| v == b))
            else {
                continue;
            };
            // Triangles (a, b, c) and (b, a, d) become (c, a, d) and (d, b, c).
            let (c, d) = (self.tris[s][(i + 2) % 3], self.tris[t][(j + 2) % 3]);
            let [pa, pb, pc, pd] = [a, b, c, d].map(|v| self.points[v]);
            let opposite = angle(pa - pc, pb - pc) + angle(pa - pd, pb - pd);
            if opposite <= PI + 1e-6 || edges.contains_key(&(c, d)) || edges.contains_key(&(d, c)) {
                continue;
            }
            let Some((us, ut)) = self.flipped(s, t, i, j) else {
                stuck.insert((a.min(b), a.max(b)));
                continue;
            };
            for e in [(a, b), (b, a)] {
                edges.remove(&e);
            }
            self.tris[s] = [c, a, d];
            self.tris[t] = [d, b, c];
            (self.under[s], self.under[t]) = (us, ut);
            for (e, f) in [((c, a), s), ((a, d), s), ((d, c), s), ((d, b), t), ((b, c), t), ((c, d), t)] {
                edges.insert(e, f);
            }
            for (x, y) in [(a, c), (a, d), (b, c), (b, d)] {
                stuck.remove(&(x.min(y), x.max(y)));
                queue.push_back((x, y));
            }
            left -= 1;
            if left == 0 {
                break;
            }
        }
        stuck
    }

    /// What would lie under the two triangles after a flip, or `None` when it would change the
    /// surface. `i` and `j` are the corners of `s` and `t` where the edge starts for each.
    fn flipped(&self, s: usize, t: usize, i: usize, j: usize) -> Option<(Under, Under)> {
        let p = |t: usize, k: usize| self.points[self.tris[t][k % 3]];
        let (a, b, c, d) = (p(s, i), p(s, i + 1), p(s, i + 2), p(t, j + 2));
        let (m, n) = ((b - a).cross(c - a).normalize_or_zero(), (a - b).cross(d - b).normalize_or_zero());
        let faces_out = |x: DVec3, y: DVec3, z: DVec3| (y - x).cross(z - x).dot(m + n) > 0.0;
        if !faces_out(c, a, d) || !faces_out(d, b, c) {
            return None;
        }
        match (self.under[s], self.under[t]) {
            (Under::Exact(e, q), Under::Exact(f, r)) if e == f => {
                let (qa, qb, qc) = (q[i], q[(i + 1) % 3], q[(i + 2) % 3]);
                let (rb, ra, rd) = (r[j], r[(j + 1) % 3], r[(j + 2) % 3]);
                // The same parameters along the edge, and triangles that keep their turn there.
                let size = qa.distance(qb).max(qa.distance(qc)).max(qa.distance(rd));
                let old = (qb - qa).perp_dot(qc - qa);
                let same = qa.distance(ra) <= 1e-9 * size && qb.distance(rb) <= 1e-9 * size;
                let keeps = (qa - qc).perp_dot(rd - qc) * old > 0.0 && (qb - rd).perp_dot(qc - rd) * old > 0.0;
                (same && keeps && m.dot(n) > 1.0 - 1e-6).then_some((Under::Exact(e, [qc, qa, rd]), Under::Exact(e, [rd, qb, qc])))
            }
            (x, y) if x == y && m.dot(n) > 1.0 - 1e-12 => Some((x, y)),
            _ => None,
        }
    }

    /// Split the given edges (lower vertex first) at their middles.
    fn split(&mut self, edges: BTreeSet<(usize, usize)>) {
        if edges.is_empty() {
            return;
        }
        let mut middle: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for (a, b) in edges {
            middle.insert((a, b), self.points.len());
            self.points.push(0.5 * (self.points[a] + self.points[b]));
        }
        let (tris, under) = (std::mem::take(&mut self.tris), std::mem::take(&mut self.under));
        for (tri, below) in tris.into_iter().zip(under) {
            let mid: Vec<Option<usize>> = (0..3)
                .map(|k| {
                    let (a, b) = (tri[k], tri[(k + 1) % 3]);
                    middle.get(&(a.min(b), a.max(b))).copied()
                })
                .collect();
            let q = if let Under::Exact(_, q) = below { q } else { [DVec2::ZERO; 3] };
            let mut add = |c: [(usize, DVec2); 3]| {
                self.tris.push(c.map(|x| x.0));
                self.under.push(if let Under::Exact(e, _) = below { Under::Exact(e, c.map(|x| x.1)) } else { below });
            };
            let v = |k: usize| (tri[k % 3], q[k % 3]);
            let m = |k: usize| (mid[k % 3].unwrap_or(0), 0.5 * (q[k % 3] + q[(k + 1) % 3]));
            match mid.iter().flatten().count() {
                0 => add([v(0), v(1), v(2)]),
                1 => {
                    let k = mid.iter().position(Option::is_some).unwrap_or(0);
                    add([v(k), m(k), v(k + 2)]);
                    add([m(k), v(k + 1), v(k + 2)]);
                }
                2 => {
                    // The corner between the two split edges, then the rest.
                    let k = mid.iter().position(Option::is_none).unwrap_or(0) + 2;
                    add([v(k), m(k), m(k + 2)]);
                    add([m(k), v(k + 1), m(k + 2)]);
                    add([v(k + 1), v(k + 2), m(k + 2)]);
                }
                _ => {
                    add([v(0), m(0), m(2)]);
                    add([v(1), m(1), m(0)]);
                    add([v(2), m(2), m(1)]);
                    add([m(0), m(1), m(2)]);
                }
            }
        }
    }
}

fn angle(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b))
}

/// Close every boundary loop but the longest with a fan of triangles around its middle.
fn fill_holes(mesh: &mut Mesh2) -> Result<()> {
    let Mesh2 { points, tris, under } = mesh;
    let rings = loops(points, &directed(tris))?;
    let long = (0..rings.len()).fold(0, |b, k| {
        if run_lengths(points, &rings[k]).1 > run_lengths(points, &rings[b]).1 { k } else { b }
    });
    for (_, ring) in rings.iter().enumerate().filter(|(k, _)| *k != long) {
        let mid = points.len();
        points.push(ring.iter().map(|&v| points[v]).sum::<DVec3>() / ring.len() as f64);
        // Against the direction the triangles around the hole walk its edge.
        tris.extend((0..ring.len()).map(|k| [ring[(k + 1) % ring.len()], ring[k], mid]));
        under.resize(tris.len(), Under::Hole);
    }
    Ok(())
}

/// Flatten a connected, evenly wound piece of mesh. `corners` as in `GridSpec`. With `fill`,
/// holes are closed first.
pub(super) fn flatten(
    points: Vec<DVec3>,
    tris: Vec<[usize; 3]>,
    under: Vec<Under>,
    corners: &[DVec3],
    fill: bool,
    closed_msg: &str,
) -> Result<Flat> {
    let mut mesh = Mesh2 { points, tris, under };
    if fill {
        fill_holes(&mut mesh)?;
    }
    let whole: f64 = mesh.tris.iter().map(|t| tri_area(&mesh.points, t)).sum();
    mesh.refine(whole);
    let edges = directed(&mesh.tris);
    let rings = loops(&mesh.points, &edges)?;
    if rings.is_empty() {
        return Err(bad(closed_msg));
    }
    let undirected = edges.keys().filter(|&&(a, b)| a < b || !edges.contains_key(&(b, a))).count();
    let euler = mesh.points.len() as i64 - undirected as i64 + mesh.tris.len() as i64;
    if euler != 2 - rings.len() as i64 {
        return Err(bad("the surface has a handle (like a mug), so it can't be divided"));
    }
    if rings.len() > 2 {
        return Err(bad(format!(
            "the surface has {} separate edges: it can be a sheet (one edge all round) or a band like an open tube (two), but not have more holes. Set fill_holes to divide it as if its holes were closed, or pick faces without them",
            rings.len()
        )));
    }
    let loop_of: BTreeMap<usize, usize> =
        rings.iter().enumerate().flat_map(|(k, r)| r.iter().map(move |&v| (v, k))).collect();
    mesh.split_chords(&edges, &loop_of);
    let area: f64 = mesh.tris.iter().map(|t| tri_area(&mesh.points, t)).sum();
    if let [ring] = &rings[..] {
        sheet(mesh, ring, corners, area)
    } else {
        band(mesh, rings, corners, area)
    }
}

fn tri_area(points: &[DVec3], t: &[usize; 3]) -> f64 {
    0.5 * (points[t[1]] - points[t[0]]).cross(points[t[2]] - points[t[0]]).length()
}

/// Length along a ring up to each vertex, and all the way round.
fn run_lengths(points: &[DVec3], ring: &[usize]) -> (Vec<f64>, f64) {
    let mut run = Vec::with_capacity(ring.len());
    let mut s = 0.0;
    for (k, &v) in ring.iter().enumerate() {
        run.push(s);
        s += points[v].distance(points[ring[(k + 1) % ring.len()]]);
    }
    (run, s)
}

/// The four corners of a sheet's boundary, as positions in `ring`, in its order.
fn find_corners(mesh: &Mesh2, ring: &[usize], given: &[DVec3]) -> Result<[usize; 4]> {
    let n = ring.len();
    let nearest = |p: DVec3, among: &[usize]| {
        among.iter().copied().min_by(|&a, &b| {
            mesh.points[ring[a]].distance_squared(p).total_cmp(&mesh.points[ring[b]].distance_squared(p))
        })
    };
    let all: Vec<usize> = (0..n).collect();
    if given.len() == 4 {
        let first = nearest(given[0], &all).unwrap_or(0);
        let set: BTreeSet<usize> = given.iter().filter_map(|&p| nearest(p, &all)).map(|k| (k + n - first) % n).collect();
        let picked: Vec<usize> = set.iter().map(|k| (k + first) % n).collect();
        return <[usize; 4]>::try_from(picked)
            .map_err(|_| bad("two of the corner points are nearest to the same boundary point; give one near each corner"));
    }

    // How far the boundary turns at each point, measured on the surface.
    let mut inside = vec![0.0; mesh.points.len()];
    for t in &mesh.tris {
        for k in 0..3 {
            let p = mesh.points[t[k]];
            inside[t[k]] += angle(mesh.points[t[(k + 1) % 3]] - p, mesh.points[t[(k + 2) % 3]] - p);
        }
    }
    let turn: Vec<f64> = ring.iter().map(|&v| PI - inside[v]).collect();
    let (run, total) = run_lengths(&mesh.points, ring);
    let mut found: Vec<usize> = (0..n).filter(|&k| turn[k] > 25f64.to_radians()).collect();
    if found.len() > 4 {
        found.sort_by(|&a, &b| turn[b].total_cmp(&turn[a]).then(a.cmp(&b)));
        found.truncate(14);
        found.sort_unstable();
        // The four that turn most, and between equals the ones farthest apart.
        let mut best = (f64::NEG_INFINITY, [0; 4]);
        for a in 0..found.len() {
            for b in a + 1..found.len() {
                for c in b + 1..found.len() {
                    for d in c + 1..found.len() {
                        let set = [found[a], found[b], found[c], found[d]];
                        let sharp: f64 = set.iter().map(|&k| (turn[k] / FRAC_PI_2).min(1.0)).sum();
                        let short = (0..4)
                            .map(|k| (run[set[(k + 1) % 4]] - run[set[k]]).rem_euclid(total))
                            .fold(f64::INFINITY, f64::min);
                        let score = sharp + 2.0 * short / total;
                        if score > best.0 + 1e-9 {
                            best = (score, set);
                        }
                    }
                }
            }
        }
        found = best.1.to_vec();
    }
    // A boundary with fewer corners (a round one has none) gets the rest at the middles of its
    // longest stretches.
    if found.is_empty() {
        let key = |k: &usize| mesh.points[ring[*k]].dot(DVec3::new(1.0, 1.0, 1.0));
        found.extend((0..n).min_by(|a, b| key(a).total_cmp(&key(b))));
    }
    while found.len() < 4 {
        let gap = |k: usize| {
            let g = (run[found[(k + 1) % found.len()]] - run[found[k]]).rem_euclid(total);
            if g == 0.0 { total } else { g }
        };
        let k = (0..found.len()).fold(0, |b, k| if gap(k) > gap(b) + 1e-9 * total { k } else { b });
        let goal = (run[found[k]] + 0.5 * gap(k)).rem_euclid(total);
        let off = |j: usize| {
            let d = (run[j] - goal).abs();
            d.min(total - d)
        };
        let Some(j) = (0..n).filter(|j| !found.contains(j)).min_by(|&a, &b| off(a).total_cmp(&off(b))) else {
            return Err(bad("the surface's boundary has only three points; it needs at least four to make a grid"));
        };
        found.push(j);
        found.sort_unstable();
    }

    let at = |k: usize| mesh.points[ring[found[k % 4]]];
    let first = if let [p] = given {
        (0..4).fold(0, |b, k| if at(k).distance(*p) < at(b).distance(*p) { k } else { b })
    } else {
        // v upward where the surface stands up, u along +x (then +y).
        let score = |k: usize| {
            let u = (at(k + 1) - at(k) + at(k + 2) - at(k + 3)).normalize_or_zero();
            let v = (at(k + 3) - at(k) + at(k + 2) - at(k + 1)).normalize_or_zero();
            u.dot(DVec3::new(1.0, 0.3, 0.1)) + 2.0 * v.z
        };
        (0..4).fold(0, |b, k| if score(k) > score(b) + 1e-6 { k } else { b })
    };
    Ok([0, 1, 2, 3].map(|k| found[(first + k) % 4]))
}

fn sheet(mesh: Mesh2, ring: &[usize], given: &[DVec3], area: f64) -> Result<Flat> {
    let corner = find_corners(&mesh, ring, given)?;
    let n = ring.len();
    let edges = directed(&mesh.tris);
    let mut lengths = [0.0; 4];
    let mut chains: Vec<Vec<usize>> = Vec::new();
    for k in 0..4 {
        let (a, b) = (corner[k], corner[(k + 1) % 4]);
        let steps = (b + n - a) % n;
        let chain: Vec<usize> = (0..=steps).map(|s| ring[(a + s) % n]).collect();
        lengths[k] = chain.windows(2).map(|w| mesh.points[w[0]].distance(mesh.points[w[1]])).sum();
        chains.push(chain);
    }
    let width = 0.5 * (lengths[0] + lengths[2]);
    let height = 0.5 * (lengths[1] + lengths[3]);
    let mut fixed: BTreeMap<usize, DVec2> = BTreeMap::new();
    let mut sides: [Vec<SideEdge>; 4] = Default::default();
    for (k, chain) in chains.iter().enumerate() {
        let mut s = 0.0;
        for w in chain.windows(2) {
            let place = |s: f64| match k {
                0 => DVec2::new(s, 0.0),
                1 => DVec2::new(1.0, s),
                2 => DVec2::new(1.0 - s, 1.0),
                _ => DVec2::new(0.0, 1.0 - s),
            };
            fixed.entry(w[0]).or_insert(place(s));
            let e = (s + mesh.points[w[0]].distance(mesh.points[w[1]]) / lengths[k]).min(1.0);
            let e = if w[1] == chain[chain.len() - 1] { 1.0 } else { e };
            sides[k].push(side_edge(&mesh, &edges, w[0], w[1], s, e));
            s = e;
        }
    }
    let system = System::new(&mesh, &fixed, None, DVec2::new(width, height));
    let uv = system.solve(&mesh, area)?;
    Ok(Flat::new(mesh, uv, width, height, false, sides))
}

fn side_edge(mesh: &Mesh2, edges: &Directed, a: usize, b: usize, s0: f64, s1: f64) -> SideEdge {
    let tri = edges[&(a, b)];
    let find = |v: usize| mesh.tris[tri].iter().position(|&x| x == v).unwrap_or(0);
    SideEdge { s0, s1, tri, ends: [find(a), find(b)] }
}

fn band(mesh: Mesh2, mut rings: Vec<Vec<usize>>, given: &[DVec3], area: f64) -> Result<Flat> {
    if given.len() == 4 {
        return Err(bad("a surface that closes around has no four corners; give one point, where the grid starts, or none"));
    }
    // v runs up (or along +x), and inward on a flat ring.
    let centre = |r: &[usize]| r.iter().map(|&v| mesh.points[v]).sum::<DVec3>() / r.len() as f64;
    let len = |r: &[usize]| run_lengths(&mesh.points, r).1;
    let climb = (centre(&rings[1]) - centre(&rings[0])).dot(DVec3::new(0.3, 0.1, 1.0));
    let (l0, l1) = (len(&rings[0]), len(&rings[1]));
    let down = if climb.abs() > 1e-6 * (l0 + l1) { climb < 0.0 } else { l1 > l0 };
    if down {
        rings.reverse();
    }
    let edges = directed(&mesh.tris);
    let bottom = rings[0].clone();
    let top: Vec<usize> = rings[1].iter().rev().copied().collect();

    // The shortest path from one edge to the other, where the band is cut open.
    let mut around: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); mesh.points.len()];
    for &(a, b) in edges.keys() {
        around[a].insert(b);
        around[b].insert(a);
    }
    let ends: BTreeSet<usize> = top.iter().copied().collect();
    let mut from: BTreeMap<usize, usize> = bottom.iter().map(|&v| (v, v)).collect();
    let mut queue: VecDeque<usize> = bottom.iter().copied().collect();
    let mut path = Vec::new();
    while let Some(v) = queue.pop_front() {
        if ends.contains(&v) {
            path.push(v);
            while from[&path[path.len() - 1]] != path[path.len() - 1] {
                path.push(from[&path[path.len() - 1]]);
            }
            path.reverse();
            break;
        }
        for &w in &around[v] {
            if let std::collections::btree_map::Entry::Vacant(e) = from.entry(w) {
                e.insert(v);
                queue.push_back(w);
            }
        }
    }
    // Corners on the path's left lie a full turn further along u than their vertex.
    let mut wrap = vec![[0.0; 3]; mesh.tris.len()];
    let corner_of = |t: usize, v: usize| mesh.tris[t].iter().position(|&x| x == v).unwrap_or(0);
    for (k, &v) in path.iter().enumerate() {
        let next = path.get(k + 1);
        let prev = if k > 0 { Some(path[k - 1]) } else { None };
        if let Some(&next) = next {
            // Counterclockwise from the edge ahead, up to the edge behind.
            let mut spoke = next;
            while let Some(&t) = edges.get(&(v, spoke)) {
                let c = corner_of(t, v);
                wrap[t][c] = 1.0;
                spoke = mesh.tris[t][(c + 2) % 3];
                if Some(spoke) == prev {
                    break;
                }
            }
        } else if let Some(prev) = prev {
            // At the far end: clockwise from the edge behind, up to the boundary.
            let mut spoke = prev;
            while let Some(&t) = edges.get(&(spoke, v)) {
                let c = corner_of(t, v);
                wrap[t][c] = 1.0;
                spoke = mesh.tris[t][(c + 1) % 3];
            }
        }
    }

    // Boundary vertices by length, from the cut.
    let spaced = |ring: &[usize], start: usize| -> (Vec<usize>, Vec<f64>) {
        let at = ring.iter().position(|&v| v == start).unwrap_or(0);
        let turned: Vec<usize> = (0..ring.len()).map(|k| ring[(at + k) % ring.len()]).collect();
        let (run, total) = run_lengths(&mesh.points, &turned);
        (turned, run.into_iter().map(|s| s / total).collect())
    };
    let (bottom, s_bottom) = spaced(&bottom, path[0]);
    let (top, s_top) = spaced(&top, path[path.len() - 1]);
    let mut fixed: BTreeMap<usize, DVec2> = BTreeMap::new();
    fixed.extend(bottom.iter().zip(&s_bottom).map(|(&v, &s)| (v, DVec2::new(s, 0.0))));
    fixed.extend(top.iter().zip(&s_top).map(|(&v, &s)| (v, DVec2::new(s, 1.0))));
    let width = 0.5 * (l0 + l1);
    let height = area / width;
    let system = System::new(&mesh, &fixed, Some(&wrap), DVec2::new(width, height));
    let mut uv = system.solve(&mesh, area)?;

    // Where the grid starts: near the given point, else at a corner of the first edge toward
    // -x and -y, else at its farthest point along +x.
    let folds = |ring: &[usize]| -> Vec<usize> {
        let n = ring.len();
        (0..n)
            .filter(|&k| {
                let [a, b, c] = [ring[(k + n - 1) % n], ring[k], ring[(k + 1) % n]].map(|v| mesh.points[v]);
                angle(b - a, c - b) > 25f64.to_radians()
            })
            .collect()
    };
    let bottom_folds = folds(&bottom);
    let mut start = if let [p] = given {
        let n = bottom.len();
        let mut best = (f64::INFINITY, 0.0);
        for k in 0..n {
            let (a, b) = (mesh.points[bottom[k]], mesh.points[bottom[(k + 1) % n]]);
            let f = ((*p - a).dot(b - a) / (b - a).length_squared()).clamp(0.0, 1.0);
            let d = a.lerp(b, f).distance(*p);
            if d < best.0 - 1e-12 {
                let s1 = if k + 1 < n { s_bottom[k + 1] } else { 1.0 };
                best = (d, s_bottom[k] + f * (s1 - s_bottom[k]));
            }
        }
        best.1
    } else {
        let key = |k: usize| {
            let p = mesh.points[bottom[k]];
            if bottom_folds.is_empty() { -p.x - 1e-3 * p.y.abs() } else { p.x + 1.01 * p.y }
        };
        let among: Vec<usize> = if bottom_folds.is_empty() { (0..bottom.len()).collect() } else { bottom_folds.clone() };
        let best = among.iter().copied().fold(among[0], |b, k| if key(k) < key(b) - 1e-9 * width { k } else { b });
        s_bottom[best]
    };
    // Both edges folded nearly in line: put the fold on the line u = 0 at both.
    let top_shift = system_twist(&uv, &mesh, &fixed, &wrap);
    let extra = if bottom_folds.is_empty() {
        0.0
    } else {
        folds(&top)
            .into_iter()
            .map(|k| {
                let off = (s_top[k] + top_shift - start).rem_euclid(1.0);
                if off > 0.5 { 1.0 - off } else { -off }
            })
            .min_by(|a, b| a.abs().total_cmp(&b.abs()))
            .filter(|off| off.abs() < 0.08)
            .unwrap_or(0.0)
    };
    start = start.rem_euclid(1.0);
    for t in &mut uv {
        for p in t.iter_mut() {
            p.x += extra * p.y - start;
        }
    }
    let mut sides: [Vec<SideEdge>; 4] = Default::default();
    let n = bottom.len();
    for k in 0..n {
        let s1 = if k + 1 < n { s_bottom[k + 1] } else { 1.0 };
        sides[0].push(side_edge(&mesh, &edges, bottom[k], bottom[(k + 1) % n], s_bottom[k] - start, s1 - start));
    }
    let shift = top_shift + extra - start;
    let n = top.len();
    for k in 0..n {
        let s1 = if k + 1 < n { s_top[k + 1] } else { 1.0 };
        let mut e = side_edge(&mesh, &edges, top[(k + 1) % n], top[k], s_top[k] + shift, s1 + shift);
        e.ends.swap(0, 1);
        sides[2].push(e);
    }
    Ok(Flat::new(mesh, uv, width, height, true, sides))
}

/// How far a solved band's far edge was slid along u to take out its twist.
fn system_twist(uv: &[[DVec2; 3]], mesh: &Mesh2, fixed: &BTreeMap<usize, DVec2>, wrap: &[[f64; 3]]) -> f64 {
    for ((t, q), w) in mesh.tris.iter().zip(uv).zip(wrap) {
        for k in 0..3 {
            if let Some(f) = fixed.get(&t[k])
                && f.y == 1.0
            {
                return q[k].x - w[k] - f.x;
            }
        }
    }
    0.0
}

/// The averaging system for the inner vertices.
struct System<'a> {
    fixed: &'a BTreeMap<usize, DVec2>,
    wrap: Option<&'a [[f64; 3]]>,
    size: DVec2,
    /// Row of each inner vertex.
    row: Vec<Option<usize>>,
    rows: usize,
    /// Averaging weights: (row, neighbour, weight, how far the neighbour wraps along u).
    weights: Vec<(usize, usize, f64, f64)>,
}

impl<'a> System<'a> {
    fn new(mesh: &Mesh2, fixed: &'a BTreeMap<usize, DVec2>, wrap: Option<&'a [[f64; 3]]>, size: DVec2) -> Self {
        // Rows in the reverse of a walk outward from one vertex (Cuthill-McKee), which keeps
        // neighbours close and the incomplete factoring good.
        let mut around: Vec<Vec<usize>> = vec![Vec::new(); mesh.points.len()];
        for t in &mesh.tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                for (from, to) in [(a, b), (b, a)] {
                    if !fixed.contains_key(&to) && !around[from].contains(&to) {
                        around[from].push(to);
                    }
                }
            }
        }
        let mut order: Vec<usize> = fixed.keys().take(1).copied().collect();
        let mut seen: Vec<bool> = (0..mesh.points.len()).map(|v| fixed.contains_key(&v)).collect();
        let mut next = 0;
        let mut starts = fixed.keys().copied().chain(0..mesh.points.len());
        loop {
            while next < order.len() {
                let mut ring: Vec<usize> = around[order[next]].iter().copied().filter(|&v| !seen[v]).collect();
                ring.sort_by_key(|&v| (around[v].len(), v));
                for v in ring {
                    seen[v] = true;
                    order.push(v);
                }
                next += 1;
            }
            let Some(v) = starts.next() else { break };
            if !seen[v] || (fixed.contains_key(&v) && around[v].iter().any(|&w| !seen[w])) {
                seen[v] = true;
                order.push(v);
            }
        }
        let mut row = vec![None; mesh.points.len()];
        let mut rows = 0;
        for v in order.into_iter().rev().filter(|v| !fixed.contains_key(v)) {
            row[v] = Some(rows);
            rows += 1;
        }
        let mut merged: BTreeMap<(usize, usize), (f64, f64)> = BTreeMap::new();
        for (t, tri) in mesh.tris.iter().enumerate() {
            for k in 0..3 {
                // Half the cotangent of the corner across each side.
                let (i, j) = ((k + 1) % 3, (k + 2) % 3);
                let p = mesh.points[tri[k]];
                let (a, b) = (mesh.points[tri[i]] - p, mesh.points[tri[j]] - p);
                let cot = 0.5 * a.dot(b) / a.cross(b).length().max(1e-12 * a.length() * b.length());
                for (from, to) in [(i, j), (j, i)] {
                    if let Some(r) = row[tri[from]] {
                        let off = wrap.map_or(0.0, |w| w[t][to] - w[t][from]);
                        merged.entry((r, tri[to])).or_insert((0.0, off)).0 += cot;
                    }
                }
            }
        }
        const LEAST: f64 = 1e-9;
        let weights = merged.into_iter().map(|((r, v), (w, off))| (r, v, w.max(LEAST), off)).collect();
        Self { fixed, wrap, size, row, rows, weights }
    }

    /// Each triangle's corners in the unit square.
    fn solve(&self, mesh: &Mesh2, area: f64) -> Result<Vec<[DVec2; 3]>> {
        let mut weights: Vec<f64> = self.weights.iter().map(|w| w.2).collect();
        let mut x = vec![DVec2::splat(0.5); self.rows];
        self.solve_once(&weights, &mut x)?;
        let mut best = self.corners(mesh, &x);
        if self.rows == 0 {
            return Ok(best);
        }
        let (mut stretch, mut sigma) = self.stretch(mesh, &best, area);
        const ROUNDS: usize = 12;
        for _ in 0..ROUNDS {
            if !stretch.is_finite() || stretch < 1.0 + 1e-6 {
                break;
            }
            for (w, &(_, v, ..)) in weights.iter_mut().zip(&self.weights) {
                *w /= sigma[v];
            }
            if weights.iter().any(|w| !w.is_finite() || *w <= 0.0) || self.solve_once(&weights, &mut x).is_err() {
                break;
            }
            let uv = self.corners(mesh, &x);
            let (s, g) = self.stretch(mesh, &uv, area);
            if s.is_nan() || s >= stretch * (1.0 - 1e-3) {
                break;
            }
            (best, stretch, sigma) = (uv, s, g);
        }
        Ok(best)
    }

    fn corners(&self, mesh: &Mesh2, x: &[DVec2]) -> Vec<[DVec2; 3]> {
        let at = |v: usize| self.row[v].map_or_else(|| self.fixed[&v], |r| x[r]);
        let mut uv: Vec<[DVec2; 3]> = mesh.tris.iter().map(|t| t.map(at)).collect();
        if let Some(wrap) = self.wrap {
            // Slide the far edge along u until lines of constant u run straight up on average.
            let (mut cross, mut own) = (0.0, 0.0);
            for ((q, w), t) in uv.iter_mut().zip(wrap).zip(&mesh.tris) {
                for (p, &o) in q.iter_mut().zip(w) {
                    p.x += o;
                }
                for k in 0..3 {
                    let (i, j) = ((k + 1) % 3, (k + 2) % 3);
                    let (a, b) = (mesh.points[t[i]] - mesh.points[t[k]], mesh.points[t[j]] - mesh.points[t[k]]);
                    let cot = a.dot(b) / a.cross(b).length().max(1e-300);
                    let d = q[j] - q[i];
                    cross += cot * d.x * d.y;
                    own += cot * d.y * d.y;
                }
            }
            let slide = if own > 0.0 { -cross / own } else { 0.0 };
            for p in uv.iter_mut().flatten() {
                p.x += slide * p.y;
            }
        }
        uv
    }

    /// How much the flattening stretches, overall (1 is not at all) and around each vertex.
    fn stretch(&self, mesh: &Mesh2, uv: &[[DVec2; 3]], area: f64) -> (f64, Vec<f64>) {
        let mut sums = vec![(0.0, 0.0); mesh.points.len()];
        let mut total = 0.0;
        for (t, q) in mesh.tris.iter().zip(uv) {
            let [a, b, c] = q.map(|p| p * self.size);
            let [p, r, s] = t.map(|v| mesh.points[v]);
            let twice = (b - a).perp_dot(c - a);
            let solid = 0.5 * (r - p).cross(s - p).length();
            if twice <= 0.0 {
                return (f64::INFINITY, Vec::new());
            }
            let du = (p * (b.y - c.y) + r * (c.y - a.y) + s * (a.y - b.y)) / twice;
            let dv = (p * (c.x - b.x) + r * (a.x - c.x) + s * (b.x - a.x)) / twice;
            let e = 0.5 * (du.length_squared() + dv.length_squared()) * solid;
            total += e;
            for &v in t {
                sums[v].0 += e;
                sums[v].1 += solid;
            }
        }
        let sigma = sums.into_iter().map(|(e, a)| if a > 0.0 && e > 0.0 { (e / a).sqrt() } else { 1.0 }).collect();
        ((total / area).sqrt() * (self.size.x * self.size.y / area).sqrt(), sigma)
    }

    /// Solve for the inner vertices with BiCGSTAB, preconditioned by an incomplete LU factoring.
    fn solve_once(&self, weights: &[f64], x: &mut [DVec2]) -> Result<()> {
        if self.rows == 0 {
            return Ok(());
        }
        let mut sums = vec![0.0; self.rows];
        for (&(r, ..), &w) in self.weights.iter().zip(weights) {
            sums[r] += w;
        }
        let mut b = vec![DVec2::ZERO; self.rows];
        let mut lines: Vec<Vec<(usize, f64)>> = (0..self.rows).map(|r| vec![(r, 1.0)]).collect();
        for (&(r, v, _, off), &w) in self.weights.iter().zip(weights) {
            let w = w / sums[r];
            b[r].x += w * off;
            match self.row[v] {
                Some(c) => lines[r].push((c, -w)),
                None => b[r] += w * self.fixed[&v],
            }
        }
        for l in &mut lines {
            l.sort_unstable_by_key(|e| e.0);
        }
        let mut matrix = Sparse { start: vec![0], entries: Vec::new() };
        for l in lines {
            matrix.entries.extend(l);
            matrix.start.push(matrix.entries.len());
        }
        let ilu = Ilu::new(&matrix);
        for axis in 0..2 {
            let rhs: Vec<f64> = b.iter().map(|p| p[axis]).collect();
            let mut y: Vec<f64> = x.iter().map(|p| p[axis]).collect();
            bicgstab(&matrix, &ilu, &rhs, &mut y)?;
            for (p, y) in x.iter_mut().zip(y) {
                p[axis] = y;
            }
        }
        Ok(())
    }
}

/// A sparse matrix, row by row, each row's entries in order of column.
#[derive(Clone)]
struct Sparse {
    start: Vec<usize>,
    entries: Vec<(usize, f64)>,
}

impl Sparse {
    fn row(&self, r: usize) -> &[(usize, f64)] {
        &self.entries[self.start[r]..self.start[r + 1]]
    }
}

/// An incomplete LU factoring with the matrix's own pattern (it exists for these matrices, whose
/// off-diagonals are negative and rows sum to at least 0).
struct Ilu {
    m: Sparse,
    /// Where each row's diagonal is among the entries.
    diag: Vec<usize>,
}

impl Ilu {
    fn new(a: &Sparse) -> Self {
        let mut m = a.clone();
        let rows = m.start.len() - 1;
        let diag: Vec<usize> =
            (0..rows).map(|r| m.start[r] + m.row(r).iter().position(|e| e.0 == r).unwrap_or(0)).collect();
        for r in 0..rows {
            let end = m.start[r + 1];
            for k in m.start[r]..diag[r] {
                let c = m.entries[k].0;
                let f = m.entries[k].1 / m.entries[diag[c]].1;
                m.entries[k].1 = f;
                let mut j = k + 1;
                for above in diag[c] + 1..m.start[c + 1] {
                    let (cc, w) = m.entries[above];
                    while j < end && m.entries[j].0 < cc {
                        j += 1;
                    }
                    if j < end && m.entries[j].0 == cc {
                        m.entries[j].1 -= f * w;
                    }
                }
            }
        }
        Self { m, diag }
    }

    fn apply(&self, x: &mut [f64]) {
        for r in 0..x.len() {
            for &(c, w) in &self.m.entries[self.m.start[r]..self.diag[r]] {
                x[r] -= w * x[c];
            }
        }
        for r in (0..x.len()).rev() {
            for &(c, w) in &self.m.entries[self.diag[r] + 1..self.m.start[r + 1]] {
                x[r] -= w * x[c];
            }
            x[r] /= self.m.entries[self.diag[r]].1;
        }
    }
}

fn bicgstab(a: &Sparse, ilu: &Ilu, b: &[f64], x: &mut [f64]) -> Result<()> {
    let times = |v: &[f64]| -> Vec<f64> { (0..v.len()).map(|r| a.row(r).iter().map(|&(c, w)| w * v[c]).sum()).collect() };
    let dot = |p: &[f64], q: &[f64]| -> f64 { p.iter().zip(q).map(|(a, b)| a * b).sum() };
    let peak = |v: &[f64]| v.iter().fold(0.0f64, |m, x| m.max(x.abs()));
    // Rows are averages, so the residual is how far a vertex is from its neighbours' average,
    // in shares of the whole surface.
    const GOAL: f64 = 1e-12;
    const ENOUGH: f64 = 1e-8;
    let n = b.len();
    let mut last = f64::INFINITY;
    for _ in 0..30 {
        let ax = times(x);
        let mut r: Vec<f64> = b.iter().zip(&ax).map(|(b, a)| b - a).collect();
        let now = peak(&r);
        if now <= GOAL || (now <= ENOUGH && now > 0.5 * last) {
            return Ok(());
        }
        last = now;
        let shadow = r.clone();
        let (mut rho, mut alpha, mut omega) = (1.0, 1.0, 1.0);
        let (mut v, mut p) = (vec![0.0; n], vec![0.0; n]);
        for _ in 0..400 {
            let next = dot(&shadow, &r);
            if next.abs() < 1e-300 || omega == 0.0 {
                break;
            }
            let beta = next / rho * (alpha / omega);
            rho = next;
            for k in 0..n {
                p[k] = r[k] + beta * (p[k] - omega * v[k]);
            }
            let mut ph = p.clone();
            ilu.apply(&mut ph);
            v = times(&ph);
            let d = dot(&shadow, &v);
            if d == 0.0 {
                break;
            }
            alpha = rho / d;
            for k in 0..n {
                x[k] += alpha * ph[k];
                r[k] -= alpha * v[k];
            }
            if peak(&r) <= 0.1 * GOAL {
                break;
            }
            let mut sh = r.clone();
            ilu.apply(&mut sh);
            let t = times(&sh);
            let tt = dot(&t, &t);
            if tt == 0.0 {
                break;
            }
            omega = dot(&t, &r) / tt;
            for k in 0..n {
                x[k] += omega * sh[k];
                r[k] -= omega * t[k];
            }
            if peak(&r) <= 0.1 * GOAL {
                break;
            }
        }
        if x.iter().any(|v| !v.is_finite()) {
            break;
        }
    }
    let ax = times(x);
    let left = b.iter().zip(&ax).fold(0.0f64, |m, (b, a)| m.max((b - a).abs()));
    if left <= ENOUGH { Ok(()) } else { Err(bad("could not flatten the surface to divide it; its triangles may be extremely thin")) }
}

impl Flat {
    fn new(mesh: Mesh2, uv: Vec<[DVec2; 3]>, width: f64, height: f64, closed: bool, sides: [Vec<SideEdge>; 4]) -> Self {
        let Mesh2 { points, tris, under } = mesh;
        let mut normals = vec![DVec3::ZERO; points.len()];
        for t in &tris {
            let n = (points[t[1]] - points[t[0]]).cross(points[t[2]] - points[t[0]]).normalize_or_zero();
            for k in 0..3 {
                let p = points[t[k]];
                normals[t[k]] += n * angle(points[t[(k + 1) % 3]] - p, points[t[(k + 2) % 3]] - p);
            }
        }
        for n in &mut normals {
            *n = n.normalize_or_zero();
        }
        let bin_count = ((tris.len() as f64).sqrt().ceil() as usize).clamp(1, 1024);
        let mut bins = vec![Vec::new(); bin_count * bin_count];
        let bin = |x: f64| ((x * bin_count as f64).floor().max(0.0) as usize).min(bin_count - 1);
        const M: f64 = 1e-9;
        for (t, q) in uv.iter().enumerate() {
            let lo = q[0].min(q[1]).min(q[2]) - M;
            let hi = q[0].max(q[1]).max(q[2]) + M;
            // On a band, every whole turn that brings the triangle between u = 0 and u = 1.
            let turns = if closed { (-hi.x).ceil() as i64..=(1.0 - lo.x).floor() as i64 } else { 0..=0 };
            for turn in turns {
                let s = turn as f64;
                for y in bin(lo.y)..=bin(hi.y) {
                    for x in bin(lo.x + s)..=bin(hi.x + s) {
                        bins[y * bin_count + x].push((t, s));
                    }
                }
            }
        }
        Self { width, height, closed, under, points, normals, tris, uv, sides, bins, bin_count }
    }

    /// The triangles at `(u, v)`: the one to take the point from first, then any others that
    /// meet it there (the point lies on an edge or corner).
    pub fn locate(&self, u: f64, v: f64) -> Vec<Hit> {
        // On the boundary, by length along it.
        let mut hits: Vec<Hit> = Vec::new();
        let mut on_side = |k: usize, s: f64| {
            let reach = |e: &SideEdge, s: f64| s >= e.s0 - ON_EDGE && s <= e.s1 + ON_EDGE;
            for e in &self.sides[k] {
                let turns: &[f64] = if self.closed { &[-2.0, -1.0, 0.0, 1.0, 2.0] } else { &[0.0] };
                for s in turns.iter().map(|t| s + t).filter(|&s| reach(e, s)) {
                    let f = if e.s1 > e.s0 { ((s - e.s0) / (e.s1 - e.s0)).clamp(0.0, 1.0) } else { 0.0 };
                    let mut w = [0.0; 3];
                    w[e.ends[0]] = 1.0 - f;
                    w[e.ends[1]] = f;
                    hits.push((e.tri, w));
                }
            }
        };
        if v == 0.0 {
            on_side(0, u);
        }
        if v == 1.0 {
            on_side(2, if self.closed { u } else { 1.0 - u });
        }
        if !self.closed && u == 1.0 {
            on_side(1, v);
        }
        if !self.closed && u == 0.0 {
            on_side(3, 1.0 - v);
        }
        if !hits.is_empty() {
            return hits;
        }
        let at = DVec2::new(u, v);
        let weigh = |t: usize, s: f64| -> Option<[f64; 3]> {
            let [a, b, c] = self.uv[t].map(|q| q + DVec2::new(s, 0.0));
            let twice = (b - a).perp_dot(c - a);
            let w = [(b - at).perp_dot(c - at) / twice, (c - at).perp_dot(a - at) / twice, (a - at).perp_dot(b - at) / twice];
            w.iter().all(|x| x.is_finite()).then_some(w)
        };
        let least = |w: &[f64; 3]| w[0].min(w[1]).min(w[2]);
        let bin = |x: f64| ((x * self.bin_count as f64).floor().max(0.0) as usize).min(self.bin_count - 1);
        hits.extend(
            self.bins[bin(v) * self.bin_count + bin(u)]
                .iter()
                .filter_map(|&(t, s)| weigh(t, s).map(|w| (t, w)))
                .filter(|(_, w)| least(w) >= -ON_EDGE),
        );
        if hits.is_empty() {
            // Rounding left a crack: take the closest triangle, held to its own extent.
            let mut best = (f64::NEG_INFINITY, (0, [1.0, 0.0, 0.0]));
            for t in 0..self.tris.len() {
                let turns: &[f64] = if self.closed { &[-2.0, -1.0, 0.0, 1.0, 2.0] } else { &[0.0] };
                for w in turns.iter().filter_map(|&s| weigh(t, s)) {
                    if least(&w) > best.0 {
                        best = (least(&w), (t, w));
                    }
                }
            }
            let (t, w) = best.1;
            let w = w.map(|x| x.max(0.0));
            let sum: f64 = w.iter().sum();
            hits.push((t, w.map(|x| x / sum)));
        }
        hits.sort_by(|a, b| least(&b.1).total_cmp(&least(&a.1)).then(a.0.cmp(&b.0)));
        hits
    }

    fn blend(&self, values: &[DVec3], (t, w): Hit) -> DVec3 {
        let [a, b, c] = self.tris[t];
        values[a] * w[0] + values[b] * w[1] + values[c] * w[2]
    }

    pub fn position(&self, hit: Hit) -> DVec3 {
        self.blend(&self.points, hit)
    }

    pub fn normal(&self, hit: Hit) -> DVec3 {
        self.blend(&self.normals, hit).normalize_or_zero()
    }
}
