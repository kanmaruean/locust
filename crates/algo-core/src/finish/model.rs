//! An indexed copy of a solid's topology (vertices, edges, faces as loops of edge indices) that
//! the finishing operations edit, and the way back to a kernel solid.

use std::collections::HashMap;

use glam::DVec3;
use truck_modeling::{
    BSplineSurface, BoundedCurve, Curve, ParametricCurve,
    ParametricSurface3D, Point3,
    Shell, Solid, Surface,
};
use truck_topology::{Edge, Face, Vertex, Wire};

use crate::brep::to_pt3;
use crate::error::{CoreError, Result};

pub(crate) fn dv(p: Point3) -> DVec3 {
    DVec3::new(p.x, p.y, p.z)
}

pub(crate) fn dvec(v: truck_modeling::Vector3) -> DVec3 {
    DVec3::new(v.x, v.y, v.z)
}

/// An edge from vertex `a` to vertex `b` along `curve` (which runs from `a` to `b`).
#[derive(Clone, Debug)]
pub(crate) struct MEdge {
    pub a: usize,
    pub b: usize,
    pub curve: Curve,
}

/// A face: its surface turned so its normal points out of the solid, and its boundary loops
/// (the outer one first) as edges walked counterclockwise around that normal.
#[derive(Clone, Debug)]
pub(crate) struct MFace {
    pub surface: Surface,
    pub loops: Vec<Vec<(usize, bool)>>,
    pub shell: usize,
}

/// A flat face's plane: a point on it and its outward unit normal.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Flat {
    pub point: DVec3,
    pub normal: DVec3,
}

impl Flat {
    pub fn dist(&self, p: DVec3) -> f64 {
        self.normal.dot(p - self.point)
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Model {
    pub verts: Vec<DVec3>,
    pub edges: Vec<MEdge>,
    pub faces: Vec<MFace>,
    pub shells: usize,
}

/// One use of an edge by a face: the face, and whether its loop walks the edge from `a` to `b`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Use {
    pub face: usize,
    pub fwd: bool,
}

impl Model {
    pub fn from_solid(solid: &Solid) -> Result<Self> {
        let mut model = Model::default();
        let mut vmap: HashMap<_, usize> = HashMap::new();
        let mut emap: HashMap<_, usize> = HashMap::new();
        let mut vertex = |m: &mut Model, v: &Vertex<Point3>| -> usize {
            *vmap.entry(v.id()).or_insert_with(|| {
                m.verts.push(dv(v.point()));
                m.verts.len() - 1
            })
        };
        for (si, shell) in solid.boundaries().iter().enumerate() {
            model.shells = si + 1;
            for face in shell.face_iter() {
                let mut loops = Vec::new();
                for wire in face.boundaries() {
                    let mut lp = Vec::new();
                    for edge in wire.edge_iter() {
                        let idx = match emap.get(&edge.id()) {
                            Some(&i) => i,
                            None => {
                                let a = vertex(&mut model, edge.absolute_front());
                                let b = vertex(&mut model, edge.absolute_back());
                                model.edges.push(MEdge {
                                    a,
                                    b,
                                    curve: edge.curve(),
                                });
                                emap.insert(edge.id(), model.edges.len() - 1);
                                model.edges.len() - 1
                            }
                        };
                        lp.push((idx, edge.orientation()));
                    }
                    loops.push(lp);
                }
                model.faces.push(MFace {
                    surface: face.oriented_surface(),
                    loops,
                    shell: si,
                });
            }
        }
        Ok(model)
    }

    /// The kernel solid this model describes.
    pub fn build(&self) -> Result<Solid> {
        let verts: Vec<Vertex<Point3>> = self.verts.iter().map(|&p| Vertex::new(to_pt3(p))).collect();
        let edges: Vec<Edge<Point3, Curve>> = self
            .edges
            .iter()
            .map(|e| Edge::new(&verts[e.a], &verts[e.b], e.curve.clone()))
            .collect();
        let mut shells: Vec<Vec<Face<Point3, Curve, Surface>>> = vec![Vec::new(); self.shells];
        for (fi, f) in self.faces.iter().enumerate() {
            let wires: Vec<Wire<Point3, Curve>> = f
                .loops
                .iter()
                .map(|lp| {
                    lp.iter()
                        .map(|&(e, fwd)| if fwd { edges[e].clone() } else { edges[e].inverse() })
                        .collect()
                })
                .collect();
            let face = Face::try_new(wires, f.surface.clone()).map_err(|e| {
                CoreError::InvalidParameter(format!("could not build face {fi} of the result: {e}"))
            })?;
            shells[f.shell].push(face);
        }
        Solid::try_new(shells.into_iter().map(Shell::from).collect()).map_err(|e| {
            CoreError::InvalidParameter(format!("the result is not a closed solid: {e}"))
        })
    }

    /// Every face's use of every edge.
    pub fn uses(&self) -> Vec<Vec<Use>> {
        let mut uses = vec![Vec::new(); self.edges.len()];
        for (fi, f) in self.faces.iter().enumerate() {
            for lp in &f.loops {
                for &(e, fwd) in lp {
                    uses[e].push(Use { face: fi, fwd });
                }
            }
        }
        uses
    }

    /// The start and end vertex of a loop entry.
    pub fn ends(&self, e: usize, fwd: bool) -> (usize, usize) {
        let ed = &self.edges[e];
        if fwd { (ed.a, ed.b) } else { (ed.b, ed.a) }
    }

    /// The face's plane, if the face is flat.
    pub fn flat(&self, f: usize) -> Option<Flat> {
        flat_of(&self.faces[f].surface)
    }

    /// Points along an edge from `a` to `b` (two for a straight edge).
    pub fn edge_points(&self, e: usize, n: usize) -> Vec<DVec3> {
        let ed = &self.edges[e];
        if matches!(ed.curve, Curve::Line(_)) {
            return vec![self.verts[ed.a], self.verts[ed.b]];
        }
        curve_points(&ed.curve, n)
    }

    /// Whether an edge is a straight segment.
    pub fn is_straight(&self, e: usize) -> bool {
        let ed = &self.edges[e];
        if matches!(ed.curve, Curve::Line(_)) {
            return true;
        }
        let (a, b) = (self.verts[ed.a], self.verts[ed.b]);
        let len = (b - a).length();
        if len <= 0.0 {
            return false;
        }
        let d = (b - a) / len;
        curve_points(&ed.curve, 17)
            .iter()
            .all(|&p| (p - a - d * d.dot(p - a)).length() <= 1e-9 * (1.0 + len) + 1e-9 * a.abs().max_element())
    }
}

pub(crate) fn curve_points(c: &Curve, n: usize) -> Vec<DVec3> {
    let (t0, t1) = c.range_tuple();
    (0..n)
        .map(|i| dv(c.subs(t0 + (t1 - t0) * i as f64 / (n - 1) as f64)))
        .collect()
}

/// The plane of a flat surface, with the surface's own normal.
pub(crate) fn flat_of(s: &Surface) -> Option<Flat> {
    match s {
        Surface::Plane(p) => Some(Flat {
            point: dv(p.origin()),
            normal: dvec(p.normal()),
        }),
        Surface::BSplineSurface(b) => {
            let pts: Vec<DVec3> = b.control_points().iter().flatten().map(|&p| dv(p)).collect();
            flat_points(&pts, |u, v| dvec(b.normal(u, v)), b)
        }
        Surface::NurbsSurface(n) => {
            let bs = n.non_rationalized();
            if bs.control_points().iter().flatten().any(|c| c.w <= 0.0) {
                return None;
            }
            let pts: Vec<DVec3> = bs
                .control_points()
                .iter()
                .flatten()
                .map(|c| DVec3::new(c.x / c.w, c.y / c.w, c.z / c.w))
                .collect();
            flat_points(&pts, |u, v| dvec(n.normal(u, v)), bs)
        }
        Surface::RevolutedCurve(_) => None,
    }
}

fn flat_points<P>(pts: &[DVec3], normal: impl Fn(f64, f64) -> DVec3, b: &BSplineSurface<P>) -> Option<Flat> {
    let (ku, kv) = b.knot_vecs();
    let u = 0.5 * (ku[0] + ku[ku.len() - 1]);
    let v = 0.5 * (kv[0] + kv[kv.len() - 1]);
    let n = normal(u, v);
    if !n.is_finite() || n.length() < 0.5 {
        return None;
    }
    let lo = pts.iter().fold(DVec3::splat(f64::INFINITY), |a, &p| a.min(p));
    let hi = pts.iter().fold(DVec3::splat(f64::NEG_INFINITY), |a, &p| a.max(p));
    let size = (hi - lo).length().max(1e-12);
    let p0 = pts[0];
    if pts.iter().all(|&p| n.dot(p - p0).abs() <= 1e-9 * size) {
        Some(Flat {
            point: p0,
            normal: n.normalize(),
        })
    } else {
        None
    }
}


/// Where three planes meet.
pub(crate) fn planes3(a: &Flat, b: &Flat, c: &Flat) -> Option<DVec3> {
    let (n1, n2, n3) = (a.normal, b.normal, c.normal);
    let det = n1.dot(n2.cross(n3));
    if det.abs() < 1e-12 {
        return None;
    }
    let (d1, d2, d3) = (n1.dot(a.point), n2.dot(b.point), n3.dot(c.point));
    Some((n2.cross(n3) * d1 + n3.cross(n1) * d2 + n1.cross(n2) * d3) / det)
}

/// Where the line through `p` along `d` meets a plane.
pub(crate) fn line_plane(p: DVec3, d: DVec3, f: &Flat) -> Option<DVec3> {
    let den = f.normal.dot(d);
    if den.abs() < 1e-12 {
        return None;
    }
    Some(p - d * (f.dist(p) / den))
}




/// What [`Model::merged`] did: each old face's new number, and each old edge's new number
/// (`None` for an edge between two merged faces).
pub(crate) struct Merge {
    pub face: Vec<usize>,
    pub edge: Vec<Option<usize>>,
}

impl Model {
    /// The same solid with neighbouring flat faces that lie in one plane joined into one face, and
    /// straight edges that a leftover vertex splits in two joined into one. STEP files and
    /// booleans often split a flat face; to grow, shrink or round the solid, such a split face
    /// must behave as one.
    pub fn merged(&self) -> Result<(Model, Merge)> {
        let n = self.faces.len();
        let uses = self.uses();
        let scale = self
            .verts
            .iter()
            .fold(0.0f64, |m, p| m.max(p.abs().max_element()))
            .max(1e-9);
        let flats: Vec<Option<Flat>> = (0..n).map(|f| self.flat(f)).collect();
        let mut parent: Vec<usize> = (0..n).collect();
        fn root(p: &mut [usize], mut x: usize) -> usize {
            while p[x] != x {
                p[x] = p[p[x]];
                x = p[x];
            }
            x
        }
        let mut internal = vec![false; self.edges.len()];
        for (e, us) in uses.iter().enumerate() {
            if us.len() != 2 || us[0].face == us[1].face {
                continue;
            }
            let (f, g) = (us[0].face, us[1].face);
            let (Some(a), Some(b)) = (flats[f], flats[g]) else { continue };
            if self.faces[f].shell != self.faces[g].shell
                || a.normal.dot(b.normal) < 1.0 - 1e-12
                || a.dist(b.point).abs() > 1e-9 * scale
            {
                continue;
            }
            internal[e] = true;
            let (rf, rg) = (root(&mut parent, f), root(&mut parent, g));
            if rf != rg {
                parent[rf.max(rg)] = rf.min(rg);
            }
        }
        let mut out = self.clone();
        let mut face_map: Vec<usize> = (0..n).collect();
        let changed_faces = internal.iter().any(|&x| x);
        if changed_faces {
            let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = Default::default();
            for f in 0..n {
                let r = root(&mut parent, f);
                groups.entry(r).or_default().push(f);
            }
            let mut faces = Vec::new();
            let mut new_index = vec![0; n];
            for (r, members) in &groups {
                let flat = flats[*r];
                let face = if members.len() == 1 {
                    self.faces[*r].clone()
                } else {
                    let flat = flat.expect("merged faces are flat");
                    let entries: Vec<(usize, bool)> = members
                        .iter()
                        .flat_map(|&f| self.faces[f].loops.iter().flatten().copied())
                        .filter(|&(e, _)| !internal[e])
                        .collect();
                    let loops = chain_loops(self, &entries).ok_or_else(|| {
                        CoreError::InvalidParameter(format!(
                            "faces {members:?} lie in one plane but their outlines could not be joined"
                        ))
                    })?;
                    order_loops(self, loops, &flat).ok_or_else(|| {
                        CoreError::InvalidParameter(format!(
                            "faces {members:?} lie in one plane but do not join into one face"
                        ))
                    })?
                    .into_face(self.faces[*r].shell, flat)
                };
                for &f in members {
                    new_index[f] = faces.len();
                }
                faces.push(face);
            }
            out.faces = faces;
            face_map = new_index;
        }
        // Join straight edges split by a vertex that only they use, with the same two faces.
        let mut alive: Vec<bool> = internal.iter().map(|&x| !x).collect();
        let mut edge_of: Vec<Option<usize>> = (0..self.edges.len()).map(|e| alive[e].then_some(e)).collect();
        let mut joined = false;
        loop {
            let uses = out.uses();
            let mut at: Vec<Vec<usize>> = vec![Vec::new(); out.verts.len()];
            for (e, ed) in out.edges.iter().enumerate() {
                if e < alive.len() && !alive[e] || uses[e].is_empty() {
                    continue;
                }
                at[ed.a].push(e);
                at[ed.b].push(e);
            }
            let found = (0..out.verts.len()).find(|&v| {
                let es = &at[v];
                if es.len() != 2 || es[0] == es[1] {
                    return false;
                }
                let faces = |e: usize| {
                    let mut f: Vec<usize> = uses[e].iter().map(|u| u.face).collect();
                    f.sort_unstable();
                    f
                };
                if faces(es[0]) != faces(es[1]) || !matches!(out.edges[es[0]].curve, truck_modeling::Curve::Line(_)) && !out.is_straight(es[0]) || !out.is_straight(es[1]) {
                    return false;
                }
                let other = |e: usize| if out.edges[e].a == v { out.edges[e].b } else { out.edges[e].a };
                let (p, q, r) = (out.verts[other(es[0])], out.verts[v], out.verts[other(es[1])]);
                let (d1, d2) = ((q - p).normalize_or_zero(), (r - q).normalize_or_zero());
                d1.dot(d2) > 1.0 - 1e-12
            });
            let Some(v) = found else { break };
            let (e1, e2) = (at[v][0], at[v][1]);
            let other = |e: usize| if out.edges[e].a == v { out.edges[e].b } else { out.edges[e].a };
            let (a, b) = (other(e1), other(e2));
            let ne = out.edges.len();
            out.edges.push(MEdge {
                a,
                b,
                curve: truck_modeling::Curve::Line(truck_modeling::Line(to_pt3(out.verts[a]), to_pt3(out.verts[b]))),
            });
            alive.resize(out.edges.len(), true);
            alive[e1] = false;
            alive[e2] = false;
            for f in &mut out.faces {
                for lp in &mut f.loops {
                    let k = lp.len();
                    let Some(i) = (0..k).find(|&i| {
                        let (x, y) = (lp[i].0, lp[(i + 1) % k].0);
                        (x == e1 && y == e2) || (x == e2 && y == e1)
                    }) else {
                        continue;
                    };
                    let first = lp[i];
                    let start = if first.1 { out.edges[first.0].a } else { out.edges[first.0].b };
                    let fwd = start == a;
                    let j = (i + 1) % k;
                    lp[i] = (ne, fwd);
                    lp.remove(j);
                }
            }
            for x in edge_of.iter_mut() {
                if *x == Some(e1) || *x == Some(e2) {
                    *x = Some(ne);
                }
            }
            joined = true;
        }
        if !changed_faces && !joined {
            return Ok((
                out,
                Merge {
                    face: face_map,
                    edge: edge_of,
                },
            ));
        }
        // Renumber the edges and vertices still in use.
        let mut used_e = vec![false; out.edges.len()];
        for &(e, _) in out.faces.iter().flat_map(|f| f.loops.iter().flatten()) {
            used_e[e] = true;
        }
        let mut new_e = vec![usize::MAX; out.edges.len()];
        let mut edges = Vec::new();
        let mut used_v = vec![usize::MAX; out.verts.len()];
        let mut verts = Vec::new();
        for (e, ed) in out.edges.iter().enumerate() {
            if !used_e[e] {
                continue;
            }
            for v in [ed.a, ed.b] {
                if used_v[v] == usize::MAX {
                    used_v[v] = verts.len();
                    verts.push(out.verts[v]);
                }
            }
            new_e[e] = edges.len();
            edges.push(MEdge {
                a: used_v[ed.a],
                b: used_v[ed.b],
                curve: ed.curve.clone(),
            });
        }
        for f in &mut out.faces {
            for lp in &mut f.loops {
                for entry in lp.iter_mut() {
                    entry.0 = new_e[entry.0];
                }
            }
        }
        out.edges = edges;
        out.verts = verts;
        let edge = edge_of.iter().map(|x| x.and_then(|e| (new_e[e] != usize::MAX).then_some(new_e[e]))).collect();
        Ok((
            out,
            Merge { face: face_map, edge },
        ))
    }
}

/// Loop entries joined end to start into closed loops, or `None` where a vertex leaves the way
/// on unclear (two ways out).
fn chain_loops(m: &Model, entries: &[(usize, bool)]) -> Option<Vec<Vec<(usize, bool)>>> {
    let mut from: HashMap<usize, Vec<usize>> = HashMap::new();
    for (i, &(e, fwd)) in entries.iter().enumerate() {
        from.entry(m.ends(e, fwd).0).or_default().push(i);
    }
    if from.values().any(|v| v.len() > 1) {
        return None;
    }
    let mut used = vec![false; entries.len()];
    let mut loops = Vec::new();
    for s in 0..entries.len() {
        if used[s] {
            continue;
        }
        let mut lp = Vec::new();
        let mut i = s;
        loop {
            if used[i] {
                return None;
            }
            used[i] = true;
            lp.push(entries[i]);
            let end = m.ends(entries[i].0, entries[i].1).1;
            if end == m.ends(entries[s].0, entries[s].1).0 {
                break;
            }
            i = *from.get(&end)?.first()?;
        }
        loops.push(lp);
    }
    Some(loops)
}

struct Loops(Vec<Vec<(usize, bool)>>);

impl Loops {
    fn into_face(self, shell: usize, flat: Flat) -> MFace {
        MFace {
            surface: crate::finish::blend::plane_surface(flat.point, flat.normal),
            loops: self.0,
            shell,
        }
    }
}

/// The loops with the one turning counterclockwise about the normal (the outline) first, or
/// `None` unless there is exactly one.
fn order_loops(m: &Model, loops: Vec<Vec<(usize, bool)>>, flat: &Flat) -> Option<Loops> {
    let u = flat.normal.any_orthonormal_vector();
    let v = flat.normal.cross(u);
    let area = |lp: &Vec<(usize, bool)>| -> f64 {
        let mut pts = Vec::new();
        for &(e, fwd) in lp {
            let mut p = m.edge_points(e, 9);
            if !fwd {
                p.reverse();
            }
            p.pop();
            pts.extend(p.into_iter().map(|q| glam::DVec2::new(q.dot(u), q.dot(v))));
        }
        (0..pts.len()).map(|i| pts[i].perp_dot(pts[(i + 1) % pts.len()])).sum::<f64>()
    };
    let (outer, holes): (Vec<_>, Vec<_>) = loops.into_iter().partition(|lp| area(lp) > 0.0);
    if outer.len() != 1 {
        return None;
    }
    Some(Loops(outer.into_iter().chain(holes).collect()))
}
