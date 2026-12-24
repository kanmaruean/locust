//! Shapes an IFC file gives face by face (`IfcFacetedBrep`, face sets and surface models), and the
//! triangles and closed meshes every other shape is made of too.

use std::collections::{BTreeMap, HashMap, VecDeque};

use glam::{DVec2, DVec3};
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation, mitigate_underflow};

use super::curves::SAME;
use super::file::Entity;
use super::profiles::signed_area;
use super::{Reader, Res};
use crate::brep::newell_normal;
use crate::geometry::Mesh;
use crate::import::triangulate_polygon;

/// Faces with more corners than this go straight to the triangulation that suits long outlines.
const FEW_CORNERS: usize = 40;

/// Triangles as they are gathered, before their corners are joined.
#[derive(Debug, Clone, Default)]
pub(super) struct Triangles {
    pub points: Vec<DVec3>,
    pub faces: Vec<[u32; 3]>,
}

impl Triangles {
    /// The triangles with corners at the same place joined, all facing out where they close a
    /// solid.
    pub fn into_mesh(self) -> Res<Mesh> {
        let (points, ids) = welded(&self.points);
        let faces = self.faces.iter().map(|f| f.map(|i| ids[i as usize]));
        let faces: Vec<[u32; 3]> = faces
            .filter(|&[a, b, c]| a != b && b != c && c != a)
            .collect();
        if faces.is_empty() {
            return Err("a shape has no faces".into());
        }
        let faces = facing_out(&points, faces);
        Mesh::new(points, faces).map_err(|e| e.to_string())
    }
}

/// The points with those closer than `SAME` joined, and the place of each old one among them.
fn welded(points: &[DVec3]) -> (Vec<DVec3>, Vec<u32>) {
    let start = points
        .iter()
        .copied()
        .reduce(DVec3::min)
        .unwrap_or(DVec3::ZERO);
    let cell = |p: DVec3| ((p - start) / (4.0 * SAME)).floor();
    let key = |c: DVec3| [c.x as i64, c.y as i64, c.z as i64];
    let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::with_capacity(points.len());
    let mut kept: Vec<DVec3> = Vec::new();
    let mut ids = Vec::with_capacity(points.len());
    for &p in points {
        // A point near its cell's side may match one in the next cell.
        let (low, high) = (key(cell(p - SAME)), key(cell(p + SAME)));
        let mut found = None;
        'search: for x in low[0]..=high[0] {
            for y in low[1]..=high[1] {
                for z in low[2]..=high[2] {
                    let near = grid.get(&[x, y, z]).into_iter().flatten();
                    found = near.copied().find(|&i| kept[i as usize].distance(p) < SAME);
                    if found.is_some() {
                        break 'search;
                    }
                }
            }
        }
        ids.push(found.unwrap_or_else(|| {
            let id = kept.len() as u32;
            kept.push(p);
            grid.entry(key(cell(p))).or_default().push(id);
            id
        }));
    }
    (kept, ids)
}

/// Six times the volume the faces close, seen from `from`.
fn volume6(points: &[DVec3], faces: impl Iterator<Item = [u32; 3]>, from: DVec3) -> f64 {
    faces
        .map(|f| f.map(|i| points[i as usize] - from))
        .map(|[a, b, c]| a.dot(b.cross(c)))
        .sum()
}

/// Volume of a closed mesh.
pub(super) fn volume(mesh: &Mesh) -> f64 {
    let from = mesh.vertices().first().copied().unwrap_or(DVec3::ZERO);
    volume6(mesh.vertices(), mesh.faces().iter().copied(), from) / 6.0
}

/// The faces turned so that neighbours agree and closed shapes face out. Files get both wrong.
fn facing_out(points: &[DVec3], mut faces: Vec<[u32; 3]>) -> Vec<[u32; 3]> {
    // Each edge's faces, and whether they run along it from its lower corner to its higher.
    let mut edges: HashMap<(u32, u32), Vec<(u32, bool)>> =
        HashMap::with_capacity(faces.len() * 3 / 2);
    for (i, &[a, b, c]) in faces.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            edges
                .entry((u.min(v), u.max(v)))
                .or_default()
                .push((i as u32, u < v));
        }
    }
    let turn = |[a, b, c]: [u32; 3]| [a, c, b];
    let agree = edges
        .values()
        .filter(|e| e.len() == 2)
        .all(|e| e[0].1 != e[1].1);
    if agree {
        // Pieces that agree within themselves keep their sides, so that a hollow stays one.
        if edges.values().all(|e| e.len() == 2)
            && volume6(points, faces.iter().copied(), points[0]) < 0.0
        {
            faces.iter_mut().for_each(|f| *f = turn(*f));
        }
        return faces;
    }
    // Walk each connected piece from its first face, turning the neighbours to match.
    let mut turned: Vec<Option<bool>> = vec![None; faces.len()];
    for first in 0..faces.len() {
        if turned[first].is_some() {
            continue;
        }
        turned[first] = Some(false);
        let mut piece = vec![first];
        let mut closed = true;
        let mut queue = VecDeque::from([first]);
        while let Some(i) = queue.pop_front() {
            let [a, b, c] = faces[i];
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let on_edge = &edges[&(u.min(v), u.max(v))];
                let [one, two] = on_edge.as_slice() else {
                    closed = false;
                    continue;
                };
                let other = if one.0 as usize == i { two.0 } else { one.0 } as usize;
                if turned[other].is_none() {
                    turned[other] = Some((one.1 == two.1) != turned[i].unwrap_or(false));
                    piece.push(other);
                    queue.push_back(other);
                }
            }
        }
        let facing = |i: &usize| {
            if turned[*i] == Some(true) {
                turn(faces[*i])
            } else {
                faces[*i]
            }
        };
        if closed
            && volume6(
                points,
                piece.iter().map(facing),
                points[faces[first][0] as usize],
            ) < 0.0
        {
            for &i in &piece {
                turned[i] = turned[i].map(|t| !t);
            }
        }
    }
    for (face, turned) in faces.iter_mut().zip(turned) {
        if turned == Some(true) {
            *face = turn(*face);
        }
    }
    faces
}

/// Counter-clockwise triangles that fill the area the rings enclose (an outline, and the holes
/// in it), by place in all their points taken together.
pub(super) fn fill(rings: &[&[DVec2]]) -> Vec<[u32; 3]> {
    fill_with(
        &rings.concat(),
        &rings.iter().map(|r| r.len()).collect::<Vec<_>>(),
        &[],
    )
}

/// As `fill`, for rings of the given lengths one after the other in `points`; the points after
/// them stand inside, and the triangles have sides along `lines`.
pub(super) fn fill_with(
    points: &[DVec2],
    rings: &[usize],
    lines: &[(usize, usize)],
) -> Vec<[u32; 3]> {
    let Some(center) = points.first().copied() else {
        return Vec::new();
    };
    let mut mesh = Cdt::new();
    // Corners at one place share a vertex; the first one stands for them all.
    let mut handles = Vec::with_capacity(points.len());
    let mut firsts: HashMap<usize, u32> = HashMap::with_capacity(points.len());
    for (i, p) in points.iter().enumerate() {
        let p = *p - center;
        let Ok(handle) = mesh.insert(mitigate_underflow(Point2::new(p.x, p.y))) else {
            return Vec::new();
        };
        firsts.entry(handle.index()).or_insert(i as u32);
        handles.push(handle);
    }
    let mut sides = Vec::with_capacity(points.len());
    let mut start = 0;
    for &n in rings {
        sides.extend((0..n).map(|i| (handles[start + i], handles[start + (i + 1) % n])));
        start += n;
    }
    for (a, b) in sides
        .iter()
        .copied()
        .chain(lines.iter().map(|&(a, b)| (handles[a], handles[b])))
    {
        if a != b && mesh.can_add_constraint(a, b) {
            mesh.add_constraint(a, b);
        }
    }
    // Go in from the outside: each outline crossed changes between out and in. Lines drawn twice,
    // where a hole touches the outline, count as often as they are drawn.
    let mut drawn: HashMap<(usize, usize), usize> = HashMap::with_capacity(sides.len());
    for &(a, b) in &sides {
        for (a, b) in on_the_way(&mesh, a, b).unwrap_or_default() {
            *drawn.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let crossed =
        |a: usize, b: usize| drawn.get(&(a.min(b), a.max(b))).copied().unwrap_or(0) % 2 == 1;
    let mut inside: HashMap<usize, bool> = HashMap::with_capacity(mesh.num_inner_faces());
    let mut queue = VecDeque::new();
    for edge in mesh.convex_hull() {
        // One side of the hull's edges is outside, the other a triangle.
        for side in [edge, edge.rev()] {
            if let Some(face) = side.face().as_inner() {
                inside.entry(face.index()).or_insert_with(|| {
                    queue.push_back(face.fix());
                    crossed(edge.from().index(), edge.to().index())
                });
            }
        }
    }
    let mut out = Vec::with_capacity(mesh.num_inner_faces());
    while let Some(face) = queue.pop_front() {
        let face = mesh.face(face);
        let within = inside[&face.index()];
        if within {
            out.push((
                face.index(),
                face.vertices().map(|v| firsts[&v.fix().index()]),
            ));
        }
        for edge in face.adjacent_edges() {
            let Some(next) = edge.rev().face().as_inner() else {
                continue;
            };
            inside.entry(next.index()).or_insert_with(|| {
                queue.push_back(next.fix());
                within != crossed(edge.from().index(), edge.to().index())
            });
        }
    }
    out.sort_unstable_by_key(|(i, _)| *i);
    out.into_iter().map(|(_, f)| f).collect()
}

type Cdt = ConstrainedDelaunayTriangulation<Point2<f64>>;

/// The mesh's edges from one vertex straight to another, past any vertex in line between them;
/// `None` when some other line is in the way.
fn on_the_way(
    mesh: &Cdt,
    from: spade::handles::FixedVertexHandle,
    to: spade::handles::FixedVertexHandle,
) -> Option<Vec<(usize, usize)>> {
    if from == to {
        return Some(Vec::new());
    }
    if mesh.get_edge_from_neighbors(from, to).is_some() {
        return Some(vec![(from.index(), to.index())]);
    }
    let place = |v| {
        let p: Point2<f64> = mesh.vertex(v).position();
        DVec2::new(p.x, p.y)
    };
    let (end, mut at) = (place(to), from);
    let mut steps = Vec::new();
    while at != to {
        let here = place(at);
        let ahead = (end - here).normalize();
        let next = mesh
            .vertex(at)
            .out_edges()
            .filter(|e| e.is_constraint_edge())
            .map(|e| e.to().fix())
            .find(|&v| {
                let along = place(v) - here;
                along.dot(ahead) > 0.0
                    && along.perp_dot(ahead).abs() <= 1e-9 * along.length()
                    && along.length() <= here.distance(end) + SAME
            })?;
        steps.push((at.index(), next.index()));
        at = next;
    }
    Some(steps)
}

/// Triangles that fill a flat face in space: its outline and holes, as places among their points
/// taken together, facing the way the outline turns.
pub(super) fn fill_face(rings: &[Vec<DVec3>]) -> Vec<[u32; 3]> {
    if let [ring] = rings
        && ring.len() <= FEW_CORNERS
    {
        return triangulate_polygon(ring)
            .into_iter()
            .map(|t| t.map(|i| i as u32))
            .collect();
    }
    let Some(normal) = newell_normal(&rings[0]) else {
        return Vec::new();
    };
    let u = normal.any_orthonormal_vector();
    let v = normal.cross(u);
    let from = rings[0][0];
    let flat: Vec<Vec<DVec2>> = rings
        .iter()
        .map(|r| {
            r.iter()
                .map(|&p| DVec2::new((p - from).dot(u), (p - from).dot(v)))
                .collect()
        })
        .collect();
    fill(&flat.iter().map(Vec::as_slice).collect::<Vec<_>>())
}

impl Reader<'_> {
    /// The corners of a loop, or an error for loops of curved edges, which `exact` reads.
    fn loop_points(&self, id: u64) -> Res<Vec<DVec3>> {
        let e = self.file.get(id)?;
        if e.kind != "IFCPOLYLOOP" {
            return Err(self.unread(e.kind));
        }
        let mut points = Vec::new();
        for p in e.refs(0) {
            let p = self.point(p)?;
            if points.last() != Some(&p) {
                points.push(p);
            }
        }
        while points.len() > 1 && points.first() == points.last() {
            points.pop();
        }
        Ok(points)
    }

    /// True when all the shell's faces are flat, with straight sides given by their corners.
    pub fn is_faceted(&self, shell: u64) -> Res<bool> {
        for face in self.file.get(shell)?.refs(0) {
            let face = self.file.get(face)?;
            if face
                .link(1)
                .is_some_and(|s| self.file.kind(s) != "IFCPLANE")
            {
                return Ok(false);
            }
            for bound in face.refs(0) {
                let bound = self.file.get(bound)?;
                if self.file.kind(bound.need(0)?) != "IFCPOLYLOOP" {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// The flat faces of a shell or connected face set.
    pub fn faceted_shell(&self, shell: u64) -> Res<Mesh> {
        let mut out = Triangles::default();
        let mut lost = 0usize;
        for face in self.file.get(shell)?.refs(0) {
            let face = self.file.get(face)?;
            let mut rings: Vec<(bool, Vec<DVec3>)> = Vec::new();
            for bound in face.refs(0) {
                let bound = self.file.get(bound)?;
                let mut ring = self.loop_points(bound.need(0)?)?;
                if !bound.flag(1, true) {
                    ring.reverse();
                }
                if ring.len() >= 3 {
                    rings.push((bound.kind == "IFCFACEOUTERBOUND", ring));
                }
            }
            if rings.len() > 1 {
                // The outline first: the one marked so, or else the biggest.
                let area = |r: &[DVec3]| {
                    let n = newell_normal(r).unwrap_or(DVec3::Z);
                    let u = n.any_orthonormal_vector();
                    let flat: Vec<DVec2> = r
                        .iter()
                        .map(|&p| DVec2::new((p - r[0]).dot(u), (p - r[0]).dot(n.cross(u))))
                        .collect();
                    signed_area(&flat).abs()
                };
                let marked = rings.iter().position(|r| r.0);
                let biggest = (0..rings.len())
                    .max_by(|&a, &b| area(&rings[a].1).total_cmp(&area(&rings[b].1)));
                rings.swap(0, marked.or(biggest).unwrap_or(0));
            }
            let rings: Vec<Vec<DVec3>> = rings.into_iter().map(|r| r.1).collect();
            if rings.is_empty() {
                lost += 1;
                continue;
            }
            let start = out.points.len() as u32;
            out.faces
                .extend(fill_face(&rings).into_iter().map(|f| f.map(|i| i + start)));
            out.points.extend(rings.into_iter().flatten());
        }
        if lost > 0 {
            self.leave_out("faces with fewer than three corners", lost);
        }
        out.into_mesh()
    }

    /// `IfcTriangulatedFaceSet` and `IfcPolygonalFaceSet`, with a colour for each triangle if the
    /// file has them.
    pub fn face_set(&self, e: &Entity) -> Res<Mesh> {
        let points = self.point_list(e.need(0)?)?;
        let corners = |numbers: Vec<f64>| -> Res<Vec<u32>> {
            let at = |i: f64| (i >= 1.0 && i as usize <= points.len()).then(|| i as u32 - 1);
            numbers
                .into_iter()
                .map(at)
                .collect::<Option<_>>()
                .ok_or_else(|| format!("face set #{} points past its list of points", e.id))
        };
        let mut faces: Vec<[u32; 3]> = Vec::new();
        // Which of the file's faces each triangle comes from, for their colours.
        let mut from: Vec<usize> = Vec::new();
        if e.kind == "IFCPOLYGONALFACESET" {
            let numbers = e.arg(3).numbers();
            // With `PnIndex` given, the faces' numbers point into it instead of the points.
            let mapped = |list: Vec<f64>| -> Vec<f64> {
                let look = |i: f64| numbers.get(i as usize - 1).copied().unwrap_or(0.0);
                if numbers.is_empty() {
                    list
                } else {
                    list.into_iter()
                        .map(|i| if i >= 1.0 { look(i) } else { 0.0 })
                        .collect()
                }
            };
            for (k, id) in e.refs(2).into_iter().enumerate() {
                let face = self.file.get(id)?;
                let mut rings = vec![corners(mapped(face.arg(0).numbers()))?];
                for hole in face.arg(1).as_list() {
                    rings.push(corners(mapped(hole.numbers()))?);
                }
                rings.retain(|r| r.len() >= 3);
                if rings.is_empty() {
                    continue;
                }
                let all = rings.concat();
                let places: Vec<Vec<DVec3>> = rings
                    .iter()
                    .map(|r| r.iter().map(|&i| points[i as usize]).collect())
                    .collect();
                faces.extend(
                    fill_face(&places)
                        .into_iter()
                        .map(|f| f.map(|i| all[i as usize])),
                );
                from.resize(faces.len(), k);
            }
        } else {
            let numbers = e.arg(4).numbers();
            let mapped = |i: f64| {
                if numbers.is_empty() || i < 1.0 {
                    i
                } else {
                    numbers.get(i as usize - 1).copied().unwrap_or(0.0)
                }
            };
            // `PnIndex` is a flat list; in the first IFC4 files the normals' numbers stood here.
            for (k, triangle) in e.arg(3).as_list().iter().enumerate() {
                if let [a, b, c] =
                    corners(triangle.numbers().into_iter().map(mapped).collect())?[..]
                {
                    faces.push([a, b, c]);
                    from.push(k);
                }
            }
        }
        let colors = self.face_colors.get(&e.id).and_then(|map| {
            let map = self.file.get(*map).ok()?;
            let list = self.file.get(map.link(2)?).ok()?;
            let palette: Vec<[u8; 3]> = list
                .arg(0)
                .as_list()
                .iter()
                .filter_map(|c| super::about::rgb(&c.numbers()))
                .collect();
            let picks = map.arg(3).numbers();
            from.iter()
                .map(|&k| {
                    palette
                        .get((*picks.get(k)? as usize).checked_sub(1)?)
                        .copied()
                })
                .collect::<Option<Vec<_>>>()
        });
        let soup = Triangles { points, faces };
        match colors {
            Some(colors) => soup.into_colored_mesh(&colors),
            None => soup.into_mesh(),
        }
    }
}

impl Triangles {
    /// As `into_mesh`, with a colour for each triangle.
    fn into_colored_mesh(self, colors: &[[u8; 3]]) -> Res<Mesh> {
        // Joining and turning keep the triangles' order, but the flat ones go.
        let mut by_corners: BTreeMap<[u32; 3], [u8; 3]> = BTreeMap::new();
        let (_, ids) = welded(&self.points);
        let sorted = |mut f: [u32; 3]| {
            f.sort_unstable();
            f
        };
        for (f, c) in self.faces.iter().zip(colors) {
            by_corners.insert(sorted(f.map(|i| ids[i as usize])), *c);
        }
        let mesh = self.into_mesh()?;
        let colors = mesh
            .faces()
            .iter()
            .map(|&f| by_corners[&sorted(f)])
            .collect();
        mesh.with_face_colors(colors).map_err(|e| e.to_string())
    }
}
