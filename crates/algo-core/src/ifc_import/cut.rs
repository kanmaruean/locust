//! Booleans of closed meshes that keep what they don't touch. An object in an IFC file can have
//! dozens of openings, one cut after the other, and `csg` divides every face by the planes of all
//! the others: slabs and walls came out in splinters, the later cuts taking minutes. Here only
//! faces that meet the other mesh are divided, along the lines where they meet, and each piece is
//! kept or dropped by the side of the other mesh it is on.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use glam::{DVec2, DVec3};

use super::faces::fill_with;
use crate::csg::CsgOp;
use crate::geometry::Mesh;

/// Points and faces closer than this, in millimetres, are at one place: programs that write IFC
/// round what they write, and a cut must not leave a film where two faces were meant to be one.
pub(super) const NEAR: f64 = 1e-3;
/// Most of a result's surface that may be filled in where its faces did not quite meet.
const MOST_FILLED: f64 = 1e-3;

/// Pieces of a patch that are asked which side of the other mesh it is on.
const ASKED: usize = 4;
/// Times faces of one mesh are held against pieces of the other to check a result.
const MOST_ASKED: usize = 4_000_000;

/// Points of both meshes and of the lines where they meet, no two within the tolerance.
struct Pool {
    points: Vec<DVec3>,
    grid: HashMap<[i64; 3], Vec<u32>>,
    near: f64,
}

impl Pool {
    fn cell(&self, p: DVec3) -> [i64; 3] {
        (p / (4.0 * self.near)).floor().to_array().map(|c| c as i64)
    }

    fn id(&mut self, p: DVec3) -> u32 {
        let (low, high) = (self.cell(p - self.near), self.cell(p + self.near));
        for x in low[0]..=high[0] {
            for y in low[1]..=high[1] {
                for z in low[2]..=high[2] {
                    let near = self.grid.get(&[x, y, z]).into_iter().flatten();
                    if let Some(&i) = near
                        .into_iter()
                        .find(|&&i| self.points[i as usize].distance(p) < self.near)
                    {
                        return i;
                    }
                }
            }
        }
        let id = self.points.len() as u32;
        self.points.push(p);
        self.grid.entry(self.cell(p)).or_default().push(id);
        id
    }
}

struct Face {
    ids: [u32; 3],
    corners: [DVec3; 3],
    normal: DVec3,
    low: DVec3,
    high: DVec3,
}

impl Face {
    fn new(ids: [u32; 3], points: &[DVec3]) -> Option<Self> {
        let corners @ [a, b, c] = ids.map(|i| points[i as usize]);
        let normal = (b - a).cross(c - a).try_normalize()?;
        Some(Self {
            ids,
            corners,
            normal,
            low: a.min(b).min(c),
            high: a.max(b).max(c),
        })
    }

    fn height(&self, p: DVec3) -> f64 {
        (p - self.corners[0]).dot(self.normal)
    }

    /// True when `p`, on the face's plane, is on the face or within `near` of it.
    fn covers(&self, p: DVec3, near: f64) -> bool {
        (0..3).all(|i| {
            let (a, b) = (self.corners[i], self.corners[(i + 1) % 3]);
            let along = b - a;
            self.normal.cross(along).dot(p - a) >= -near * along.length()
        })
    }
}

/// Lines and points to divide a face along, and the other mesh's faces on the same plane.
#[derive(Default)]
struct Marks {
    points: BTreeSet<u32>,
    lines: BTreeSet<(u32, u32)>,
    level: Vec<usize>,
}

impl Marks {
    fn line(&mut self, a: u32, b: u32) {
        self.points.extend([a, b]);
        if a != b {
            self.lines.insert((a.min(b), a.max(b)));
        }
    }
}

/// Where the edges of `face` cross the plane of `plane`, given the heights of its corners over it.
fn crossings(face: &Face, heights: [f64; 3]) -> Vec<DVec3> {
    let mut out: Vec<DVec3> = (0..3)
        .filter(|&i| heights[i] == 0.0)
        .map(|i| face.corners[i])
        .collect();
    for i in 0..3 {
        let j = (i + 1) % 3;
        if heights[i] * heights[j] < 0.0 {
            // From the lower-numbered corner, so that both faces at an edge find the same point.
            let (i, j) = if face.ids[i] < face.ids[j] {
                (i, j)
            } else {
                (j, i)
            };
            out.push(face.corners[i].lerp(face.corners[j], heights[i] / (heights[i] - heights[j])));
        }
    }
    out
}

/// Mark the line where two faces meet on both; true when they are on one plane.
fn meet(a: &Face, b: &Face, pool: &mut Pool, marks: (&mut Marks, &mut Marks)) -> bool {
    let near = pool.near;
    let snapped = |h: f64| if h.abs() < near { 0.0 } else { h };
    let over_b = a.corners.map(|p| snapped(b.height(p)));
    let over_a = b.corners.map(|p| snapped(a.height(p)));
    let apart = |h: [f64; 3]| h.iter().all(|&x| x > 0.0) || h.iter().all(|&x| x < 0.0);
    if apart(over_a) || apart(over_b) {
        return false;
    }
    if over_a == [0.0; 3] || over_b == [0.0; 3] {
        // On one plane: each is divided along the other's sides.
        for (face, other, marks) in [(a, b, marks.0), (b, a, marks.1)] {
            for i in 0..3 {
                if let Some((p, q)) =
                    side_within(face, other.corners[i], other.corners[(i + 1) % 3], near)
                {
                    let (p, q) = (pool.id(p), pool.id(q));
                    marks.line(p, q);
                }
            }
        }
        return true;
    }
    let (on_a, on_b) = (crossings(a, over_b), crossings(b, over_a));
    let along = a.normal.cross(b.normal);
    let Some(along) = along.try_normalize() else {
        return false;
    };
    let ends = |points: &[DVec3]| {
        let low = points
            .iter()
            .copied()
            .min_by(|p, q| p.dot(along).total_cmp(&q.dot(along)))?;
        let high = points
            .iter()
            .copied()
            .max_by(|p, q| p.dot(along).total_cmp(&q.dot(along)))?;
        Some((low, high))
    };
    let (Some((a0, a1)), Some((b0, b1))) = (ends(&on_a), ends(&on_b)) else {
        return false;
    };
    let from = if a0.dot(along) > b0.dot(along) {
        a0
    } else {
        b0
    };
    let to = if a1.dot(along) < b1.dot(along) {
        a1
    } else {
        b1
    };
    if from.dot(along) > to.dot(along) + near {
        return false;
    }
    let (from, to) = (pool.id(from), pool.id(to));
    marks.0.line(from, to);
    marks.1.line(from, to);
    false
}

/// The part of a line in the plane of `face` that is on the face.
fn side_within(face: &Face, p: DVec3, q: DVec3, near: f64) -> Option<(DVec3, DVec3)> {
    let (mut from, mut to) = (0.0f64, 1.0f64);
    for i in 0..3 {
        let (a, b) = (face.corners[i], face.corners[(i + 1) % 3]);
        let inward = face.normal.cross((b - a).normalize());
        let snapped = |h: f64| if h.abs() < near { 0.0 } else { h };
        let (hp, hq) = (snapped(inward.dot(p - a)), snapped(inward.dot(q - a)));
        if hp < 0.0 && hq < 0.0 {
            return None;
        }
        if hp < 0.0 {
            from = from.max(hp / (hp - hq));
        } else if hq < 0.0 {
            to = to.min(hp / (hp - hq));
        }
    }
    (from <= to).then(|| (p.lerp(q, from), p.lerp(q, to)))
}

/// Where a point is to a closed mesh.
#[derive(Clone, Copy, PartialEq)]
enum Side {
    Inside,
    Outside,
    /// On its surface, facing the same way or the other way round.
    On {
        same: bool,
    },
}

/// True when the boolean has the faces of mesh `s` that are at `at` of the other mesh.
fn keep(op: CsgOp, s: usize, at: Side) -> bool {
    match (op, s, at) {
        (CsgOp::Union, _, Side::Outside) | (CsgOp::Intersection, _, Side::Inside) => true,
        (CsgOp::Difference, 0, Side::Outside) | (CsgOp::Difference, 1, Side::Inside) => true,
        // Where both have a face, the first mesh's stands for the two.
        (CsgOp::Union | CsgOp::Intersection, 0, Side::On { same }) => same,
        (CsgOp::Difference, 0, Side::On { same }) => !same,
        _ => false,
    }
}

/// Which side of a closed mesh a point off its surface is on.
fn side(p: DVec3, faces: &[Face]) -> Side {
    let mut turn = 0.0;
    for f in faces {
        // Solid angle of the face as seen from the point (Van Oosterom and Strackee).
        let [a, b, c] = f.corners.map(|q| q - p);
        let (la, lb, lc) = (a.length(), b.length(), c.length());
        let below = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
        turn += a.dot(b.cross(c)).atan2(below);
    }
    if turn.abs() > std::f64::consts::PI {
        Side::Inside
    } else {
        Side::Outside
    }
}

/// A mesh's faces divided along the lines where it meets the other mesh.
struct Pieces<'a> {
    faces: Vec<[u32; 3]>,
    /// The other mesh's faces on the plane of each piece, and the way the piece faces.
    level: Vec<(&'a [usize], DVec3)>,
    centers: Vec<DVec3>,
    areas: Vec<f64>,
    /// The sides of pieces that are on the other mesh's surface.
    walls: HashSet<(u32, u32)>,
}

impl<'a> Pieces<'a> {
    fn new(own: &[Face], marks: &'a BTreeMap<usize, Marks>, pool: &Pool) -> Self {
        let near = pool.near;
        let at = |i: u32| pool.points[i as usize];
        // A point that divides a side divides it for the face on the other side of it too.
        let mut sides: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(own.len() * 3 / 2);
        for (i, f) in own.iter().enumerate() {
            for k in 0..3 {
                sides
                    .entry(key(f.ids[k], f.ids[(k + 1) % 3]))
                    .or_default()
                    .push(i);
            }
        }
        let mut on_sides: HashMap<(u32, u32), BTreeSet<u32>> = HashMap::new();
        for (&i, m) in marks {
            for k in 0..3 {
                let (u, v) = (own[i].ids[k], own[i].ids[(k + 1) % 3]);
                let on = m
                    .points
                    .iter()
                    .filter(|&&p| p != u && p != v && between(at(p), at(u), at(v), near));
                for &p in on {
                    on_sides.entry(key(u, v)).or_default().insert(p);
                }
            }
        }
        let mut divided: BTreeSet<usize> = marks.keys().copied().collect();
        divided.extend(on_sides.keys().flat_map(|k| sides[k].iter().copied()));

        let mut out = Self {
            faces: Vec::new(),
            level: Vec::new(),
            centers: Vec::new(),
            areas: Vec::new(),
            walls: HashSet::new(),
        };
        for (i, face) in own.iter().enumerate() {
            let level = marks.get(&i).map_or(&[][..], |m| &m.level);
            if !divided.contains(&i) {
                out.add(face.ids, level, face.normal, pool);
                continue;
            }
            let u = (face.corners[1] - face.corners[0]).normalize();
            let v = face.normal.cross(u);
            let mut ring = Vec::new();
            for k in 0..3 {
                let (from, to) = (face.ids[k], face.ids[(k + 1) % 3]);
                let far = |i: u32| at(i).distance_squared(at(from));
                let mut on: Vec<u32> = on_sides
                    .get(&key(from, to))
                    .into_iter()
                    .flatten()
                    .copied()
                    .collect();
                on.sort_by(|&p, &q| far(p).total_cmp(&far(q)));
                ring.push(from);
                ring.extend(on);
            }
            let none = Marks::default();
            let m = marks.get(&i).unwrap_or(&none);
            let mut ids = ring.clone();
            ids.extend(m.points.iter().filter(|p| !ring.contains(p)));
            let place: HashMap<u32, usize> =
                ids.iter().enumerate().map(|(k, &id)| (id, k)).collect();
            let flat = |&id: &u32| {
                DVec2::new(
                    (at(id) - face.corners[0]).dot(u),
                    (at(id) - face.corners[0]).dot(v),
                )
            };
            let points: Vec<DVec2> = ids.iter().map(flat).collect();
            let lines: Vec<(usize, usize)> =
                m.lines.iter().map(|(p, q)| (place[p], place[q])).collect();
            for t in fill_with(&points, &[ring.len()], &lines) {
                let t = t.map(|k| ids[k as usize]);
                out.add(t, level, face.normal, pool);
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    let on = |&(p, q): &(u32, u32)| {
                        [a, b]
                            .iter()
                            .all(|&e| e == p || e == q || between(at(e), at(p), at(q), near))
                    };
                    if m.lines.contains(&key(a, b)) || m.lines.iter().any(on) {
                        out.walls.insert(key(a, b));
                    }
                }
            }
        }
        out
    }

    fn add(&mut self, f: [u32; 3], level: &'a [usize], normal: DVec3, pool: &Pool) {
        let [a, b, c] = f.map(|i| pool.points[i as usize]);
        self.faces.push(f);
        self.level.push((level, normal));
        self.centers.push((a + b + c) / 3.0);
        self.areas.push((b - a).cross(c - a).length());
    }

    /// Where each piece is to the other mesh. Pieces with no wall between them are on one side
    /// of it, so the biggest answers for all, unless `each` is asked.
    fn sides(&self, other: &[Face], each: bool, near: f64) -> Vec<Side> {
        let (low, high) = other
            .iter()
            .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), f| {
                (l.min(f.low), h.max(f.high))
            });
        let find = |i: usize| {
            let p = self.centers[i];
            if p.cmplt(low).any() || p.cmpgt(high).any() {
                Side::Outside
            } else {
                side(p, other)
            }
        };
        let mut out: Vec<Option<Side>> = (0..self.faces.len())
            .map(|i| {
                let (level, normal) = self.level[i];
                let on = level
                    .iter()
                    .find(|&&f| other[f].covers(self.centers[i], near))?;
                Some(Side::On {
                    same: other[*on].normal.dot(normal) > 0.0,
                })
            })
            .collect();
        if each {
            return out
                .into_iter()
                .enumerate()
                .map(|(i, at)| at.unwrap_or_else(|| find(i)))
                .collect();
        }
        let mut sides: HashMap<(u32, u32), Vec<usize>> =
            HashMap::with_capacity(self.faces.len() * 3 / 2);
        for (i, f) in self
            .faces
            .iter()
            .enumerate()
            .filter(|(i, _)| out[*i].is_none())
        {
            for k in 0..3 {
                let side = key(f[k], f[(k + 1) % 3]);
                if !self.walls.contains(&side) {
                    sides.entry(side).or_default().push(i);
                }
            }
        }
        let mut seen: Vec<bool> = out.iter().map(Option::is_some).collect();
        for first in 0..self.faces.len() {
            if seen[first] {
                continue;
            }
            seen[first] = true;
            let mut patch = vec![first];
            let mut next = 0;
            while next < patch.len() {
                let f = self.faces[patch[next]];
                next += 1;
                for k in 0..3 {
                    // Four faces at a side are two solids that touch there.
                    let across = sides
                        .get(&key(f[k], f[(k + 1) % 3]))
                        .filter(|on| on.len() == 2);
                    for &j in across.into_iter().flatten() {
                        if !seen[j] {
                            seen[j] = true;
                            patch.push(j);
                        }
                    }
                }
            }
            // The biggest pieces answer for all; when a line between two sides was missed they may
            // not agree, and then each piece has its own say.
            let few = patch.len().min(ASKED);
            patch.select_nth_unstable_by(few - 1, |&i, &j| self.areas[j].total_cmp(&self.areas[i]));
            let at = find(patch[0]);
            let agree = patch[1..few].iter().all(|&i| find(i) == at);
            patch
                .iter()
                .for_each(|&i| out[i] = Some(if agree { at } else { find(i) }));
        }
        out.into_iter()
            .map(|at| at.unwrap_or(Side::Outside))
            .collect()
    }
}

fn key(u: u32, v: u32) -> (u32, u32) {
    (u.min(v), u.max(v))
}

/// True when `p` is on the line from `a` to `b`, between them.
fn between(p: DVec3, a: DVec3, b: DVec3, near: f64) -> bool {
    let along = b - a;
    let t = (p - a).dot(along) / along.length_squared();
    t > 0.0 && t < 1.0 && p.distance(a + along * t) < near
}

/// The boolean of two meshes, or `None` when the result does not close.
/// Meshes that are open already come out as open.
pub(super) fn boolean(a: &Mesh, b: &Mesh, op: CsgOp) -> Option<Mesh> {
    let (box_a, box_b) = (a.bbox()?, b.bbox()?);
    let (low, high) = (
        DVec3::from(box_a.min).min(box_b.min.into()),
        DVec3::from(box_a.max).max(box_b.max.into()),
    );
    let center = (low + high) / 2.0;
    let near = NEAR.max((high - low).max_element() * 1e-10);
    let mut pool = Pool {
        points: Vec::new(),
        grid: HashMap::new(),
        near,
    };
    let mut read = |mesh: &Mesh| -> Vec<Face> {
        let ids: Vec<u32> = mesh
            .vertices()
            .iter()
            .map(|&p| pool.id(p - center))
            .collect();
        mesh.faces()
            .iter()
            .filter_map(|f| Face::new(f.map(|i| ids[i as usize]), &pool.points))
            .collect()
    };
    let solids = [read(a), read(b)];

    // Pairs of faces whose boxes meet, found along x.
    let mut marks: [BTreeMap<usize, Marks>; 2] = [BTreeMap::new(), BTreeMap::new()];
    let mut order: Vec<(f64, usize, usize)> = (0..2)
        .flat_map(|s| {
            solids[s]
                .iter()
                .enumerate()
                .map(move |(i, f)| (f.low.x, s, i))
        })
        .collect();
    order.sort_unstable_by(|p, q| p.partial_cmp(q).expect("coordinates are finite"));
    let mut open: [Vec<usize>; 2] = [Vec::new(), Vec::new()];
    for (x, s, i) in order {
        let face = &solids[s][i];
        open[1 - s].retain(|&j| solids[1 - s][j].high.x + near >= x);
        for &j in &open[1 - s] {
            let other = &solids[1 - s][j];
            if (other.low - near).cmple(face.high).all()
                && (face.low - near).cmple(other.high).all()
            {
                let (fa, fb) = if s == 0 { (i, j) } else { (j, i) };
                let mut found = (Marks::default(), Marks::default());
                let level = meet(
                    &solids[0][fa],
                    &solids[1][fb],
                    &mut pool,
                    (&mut found.0, &mut found.1),
                );
                for (s, f, g, found) in [(0, fa, fb, found.0), (1, fb, fa, found.1)] {
                    if level || !found.points.is_empty() {
                        let all = marks[s].entry(f).or_default();
                        all.points.extend(found.points);
                        all.lines.extend(found.lines);
                        all.level.extend(level.then_some(g));
                    }
                }
            }
        }
        open[s].push(i);
    }

    let open: usize = solids
        .iter()
        .map(|s| balance(&s.iter().map(|f| f.ids).collect::<Vec<_>>()).len())
        .sum();
    let pieces = [0, 1].map(|s| Pieces::new(&solids[s], &marks[s], &pool));
    let kept = |each: bool| -> Option<Vec<[u32; 3]>> {
        let mut faces: Vec<[u32; 3]> = Vec::new();
        for s in 0..2 {
            let turned = op == CsgOp::Difference && s == 1;
            for (i, at) in pieces[s]
                .sides(&solids[1 - s], each, near)
                .into_iter()
                .enumerate()
            {
                if keep(op, s, at) {
                    let [a, b, c] = pieces[s].faces[i];
                    faces.push(if turned { [a, c, b] } else { [a, b, c] });
                }
            }
        }
        (faces.is_empty() || close(&mut faces, &pool, open).is_some()).then_some(faces)
    };
    let volume = |faces: &[[u32; 3]]| -> f64 {
        let six = faces
            .iter()
            .map(|f| f.map(|i| pool.points[i as usize]))
            .map(|[a, b, c]| a.dot(b.cross(c)));
        six.sum::<f64>() / 6.0
    };
    // Whole patches keep surfaces that all but touch in order. But where a line between two was
    // missed they run together, which each piece asked by itself does not.
    let work = pieces[0].faces.len() * solids[1].len() + pieces[1].faces.len() * solids[0].len();
    let faces = match kept(false) {
        Some(faces) if work > MOST_ASKED => faces,
        Some(faces) => {
            let slack = 1e-7 * (high - low).element_product();
            kept(true)
                .filter(|other| (volume(other) - volume(&faces)).abs() > slack)
                .unwrap_or(faces)
        }
        None if work > 10 * MOST_ASKED => return None,
        None => kept(true)?,
    };
    if faces.is_empty() {
        return Some(Mesh::empty());
    }
    let used: BTreeSet<u32> = faces.iter().flatten().copied().collect();
    let place: HashMap<u32, u32> = used
        .iter()
        .enumerate()
        .map(|(new, &old)| (old, new as u32))
        .collect();
    let points = used
        .iter()
        .map(|&i| pool.points[i as usize] + center)
        .collect();
    Mesh::new(points, faces.iter().map(|f| f.map(|i| place[&i])).collect()).ok()
}

/// How many more faces run along a side from its lower corner to its higher than the other way.
fn balance(faces: &[[u32; 3]]) -> BTreeMap<(u32, u32), i32> {
    let mut all: HashMap<(u32, u32), i32> = HashMap::with_capacity(faces.len() * 3 / 2);
    for f in faces {
        for k in 0..3 {
            let (u, v) = (f[k], f[(k + 1) % 3]);
            *all.entry(key(u, v)).or_default() += if u < v { 1 } else { -1 };
        }
    }
    all.into_iter().filter(|(_, n)| *n != 0).collect()
}

/// Make the faces close: divide sides at the points other faces have on them, and fill cracks
/// between surfaces that run so close to each other that rounding decides which is in front.
/// `already` sides were open in the meshes to begin with, and as many may stay so.
fn close(faces: &mut Vec<[u32; 3]>, pool: &Pool, already: usize) -> Option<()> {
    let at = |i: u32| pool.points[i as usize];
    for _ in 0..8 {
        let open = balance(faces);
        if open.is_empty() {
            return Some(());
        }
        let ends: BTreeSet<u32> = open.keys().flat_map(|&(u, v)| [u, v]).collect();
        let middle = |u: u32, v: u32| {
            let on = |p: &u32| *p != u && *p != v && between(at(*p), at(u), at(v), 2.0 * pool.near);
            ends.iter().copied().find(on)
        };
        let mut next = Vec::with_capacity(faces.len() + open.len());
        for &f in faces.iter() {
            let split = (0..3).find_map(|k| {
                let (u, v, w) = (f[k], f[(k + 1) % 3], f[(k + 2) % 3]);
                let m = open
                    .contains_key(&key(u, v))
                    .then(|| middle(u, v))
                    .flatten()?;
                Some([[u, m, w], [m, v, w]])
            });
            match split {
                Some(two) => next.extend(
                    two.into_iter()
                        .filter(|[a, b, c]| a != b && b != c && c != a),
                ),
                None => next.push(f),
            }
        }
        if next.len() == faces.len() {
            break;
        }
        *faces = next;
    }

    if already > 0 {
        return (balance(faces).len() <= 2 * already).then_some(());
    }

    // What is still open must run in rings; the faces that fill them run along them backwards.
    let mut onward: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    for ((u, v), n) in balance(faces) {
        let (from, to) = if n > 0 { (v, u) } else { (u, v) };
        onward
            .entry(from)
            .or_default()
            .extend(std::iter::repeat_n(to, n.unsigned_abs() as usize));
    }
    let area = |f: &[u32; 3]| {
        let [a, b, c] = f.map(at);
        (b - a).cross(c - a).length()
    };
    let whole: f64 = faces.iter().map(area).sum();
    let mut filled = 0.0;
    while let Some(&start) = onward.keys().next() {
        let mut ring = vec![start];
        loop {
            let here = *ring.last()?;
            let ways = onward.get_mut(&here)?;
            let to = ways.pop()?;
            if ways.is_empty() {
                onward.remove(&here);
            }
            // A ring closes at the first point it comes back to.
            if let Some(i) = ring.iter().position(|&p| p == to) {
                let loop_: Vec<u32> = ring.split_off(i);
                for t in crate::import::triangulate_polygon(
                    &loop_.iter().map(|&i| at(i)).collect::<Vec<_>>(),
                ) {
                    let t = t.map(|k| loop_[k]);
                    filled += area(&t);
                    faces.push(t);
                }
                if ring.is_empty() {
                    break;
                }
            }
            ring.push(to);
        }
    }
    (filled <= MOST_FILLED * whole).then_some(())
}
