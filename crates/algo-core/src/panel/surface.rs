//! Dividing a surface into a grid: a surface through section curves, an open mesh, or faces of
//! an exact solid.
//!
//! Curves give the grid directly. Meshes and B-Rep faces are flattened first (`flatten.rs`): a
//! sheet onto a rectangle whose corners are the sheet's own four corners, a band that closes on
//! itself onto a strip that wraps around. Grid points on a B-Rep are then put on the exact
//! surface through each triangle's surface parameters.

use std::collections::{BTreeMap, HashMap};

use glam::{DVec2, DVec3};
use truck_modeling::{ParametricSurface, Surface};

use super::flatten::{Flat, Under, flatten};
use super::{PointGrid, SurfaceGrid, bad};
use crate::brep::{Brep, triangulate_shell_robust, vertex_bounds};
use crate::error::Result;
use crate::finish::model::{dv, dvec};
use crate::geometry::{Mesh, Polyline};

/// How to divide a surface.
#[derive(Debug, Clone, PartialEq)]
pub struct GridSpec {
    /// Cells along u and v.
    pub u_count: usize,
    pub v_count: usize,
    /// When > 0, enough cells that none is wider (along u) or taller (along v) than this on
    /// average replace the counts.
    pub max_width: f64,
    pub max_height: f64,
    /// Points near the surface's corners: one says where the grid starts, four name every corner.
    pub corners: Vec<DVec3>,
    /// Turn the surface over, so its normals point the other way.
    pub flip: bool,
    /// Divide a sheet as if its holes were closed (every edge but the longest is a hole).
    pub fill_holes: bool,
}

/// Most grid points one surface may have.
const MAX_POINTS: usize = 1_000_000;

impl GridSpec {
    pub fn new(u_count: usize, v_count: usize) -> Self {
        Self { u_count, v_count, max_width: 0.0, max_height: 0.0, corners: Vec::new(), flip: false, fill_holes: false }
    }

    fn check(&self) -> Result<()> {
        for (name, v) in [("max_width", self.max_width), ("max_height", self.max_height)] {
            if !v.is_finite() || v < 0.0 {
                return Err(bad(format!("{name} must be 0 (use the count) or more, got {v}")));
            }
        }
        if self.corners.iter().any(|p| !p.is_finite()) {
            return Err(bad("a corner point is not finite"));
        }
        if !matches!(self.corners.len(), 0 | 1 | 4) {
            return Err(bad(format!(
                "corners takes one point (where the grid starts) or four (every corner), got {}",
                self.corners.len()
            )));
        }
        Ok(())
    }

    /// Cells for a surface `width` along u and `height` along v.
    fn counts(&self, width: f64, height: f64, closed: bool) -> Result<(usize, usize)> {
        let one = |count: usize, max: f64, len: f64, name: &str| -> Result<usize> {
            let n = if max > 0.0 { (len / max - 1e-9).ceil().max(1.0) } else { count as f64 };
            if n < 1.0 {
                return Err(bad(format!("{name} must be at least 1, got {count}")));
            }
            if n > MAX_POINTS as f64 {
                return Err(bad(format!("{name} comes to {n}, over the limit of {MAX_POINTS} grid points")));
            }
            Ok(n as usize)
        };
        let nu = one(self.u_count, self.max_width, width, "u_count")?;
        let nv = one(self.v_count, self.max_height, height, "v_count")?;
        let nu = if self.max_width > 0.0 && closed { nu.max(3) } else { nu };
        if closed && nu < 3 {
            return Err(bad(format!("a surface that closes around u needs u_count of at least 3, got {nu}")));
        }
        if (nu + 1).saturating_mul(nv + 1) > MAX_POINTS {
            return Err(bad(format!("{nu} x {nv} cells is over the limit of {MAX_POINTS} grid points")));
        }
        Ok((nu, nv))
    }
}

/// Divide the surface through section `curves`: u runs along the curves by length, v from the
/// first curve to the last. Straight between curves, or with `smooth` a curve through them.
pub fn grid_from_curves(curves: &[&Polyline], smooth: bool, spec: &GridSpec) -> Result<SurfaceGrid> {
    spec.check()?;
    if !spec.corners.is_empty() {
        return Err(bad("corners only applies to meshes and B-Rep faces; a surface through curves starts where its curves start"));
    }
    if curves.len() < 2 {
        return Err(bad(format!("a surface through curves needs at least 2 curves, got {}", curves.len())));
    }
    let closed = curves[0].is_closed();
    if let Some(k) = curves.iter().position(|c| c.is_closed() != closed) {
        return Err(bad(format!("the curves must be all open or all closed: curve 0 is {}, curve {k} is not", if closed { "closed" } else { "open" })));
    }
    let rails: Vec<Rail> = curves.iter().enumerate().map(|(k, c)| Rail::new(c, k)).collect::<Result<_>>()?;

    // Where each curve sits along v: by the mean distance between neighbours.
    const SAMPLES: usize = 33;
    let at = |k: usize, s: usize| rails[k].at(s as f64 / (SAMPLES - 1) as f64);
    let mut stations = vec![0.0];
    for k in 1..rails.len() {
        let d = (0..SAMPLES).map(|s| at(k, s).distance(at(k - 1, s))).sum::<f64>() / SAMPLES as f64;
        if d <= 0.0 {
            return Err(bad(format!("curves {} and {k} are the same curve", k - 1)));
        }
        stations.push(stations[k - 1] + d);
    }
    let height = stations[stations.len() - 1];
    let width = rails.iter().map(|r| r.length).sum::<f64>() / rails.len() as f64;
    let (nu, nv) = spec.counts(width, height, closed)?;

    // A closed surface's normals point outward whichever way its curves turn.
    let mut reversed = false;
    if closed {
        let mut out = 0.0;
        for (k, r) in rails.iter().enumerate() {
            let ring: Vec<DVec3> = (0..SAMPLES - 1).map(|s| at(k, s)).collect();
            let c = ring.iter().sum::<DVec3>() / ring.len() as f64;
            let (lo, hi) = (k.saturating_sub(1), (k + 1).min(rails.len() - 1));
            for (s, &p) in ring.iter().enumerate() {
                let du = ring[(s + 1) % ring.len()] - ring[(s + ring.len() - 1) % ring.len()];
                out += du.cross(at(hi, s) - at(lo, s)).dot(p - c) / (r.length * r.length);
            }
        }
        reversed = out < 0.0;
    }
    if spec.flip {
        reversed = !reversed;
    }

    let eval = |u: f64, v: f64| -> DVec3 {
        let u = if closed { u - u.floor() } else { u };
        let u = if reversed { 1.0 - u } else { u };
        let t = v * height;
        let k = stations.partition_point(|&s| s <= t).clamp(1, stations.len() - 1) - 1;
        let f = (t - stations[k]) / (stations[k + 1] - stations[k]);
        let (a, b) = (rails[k].at(u), rails[k + 1].at(u));
        if !smooth || rails.len() == 2 {
            return a.lerp(b, f);
        }
        // Cubic Hermite with each curve's tangent from the parabola through it and its
        // neighbours (the end curves use the parabola of the end three).
        let h = stations[k + 1] - stations[k];
        let tangent = |m: usize| -> DVec3 {
            let c = m.clamp(1, rails.len() - 2);
            let (s0, s1, s2) = (stations[c - 1], stations[c], stations[c + 1]);
            let d1 = (rails[c].at(u) - rails[c - 1].at(u)) / (s1 - s0);
            let d2 = (rails[c + 1].at(u) - rails[c].at(u)) / (s2 - s1);
            let bend = (d2 - d1) / (s2 - s0);
            d1 + bend * (2.0 * stations[m] - s0 - s1)
        };
        let (f2, f3) = (f * f, f * f * f);
        a * (2.0 * f3 - 3.0 * f2 + 1.0)
            + tangent(k) * h * (f3 - 2.0 * f2 + f)
            + b * (3.0 * f2 - 2.0 * f3)
            + tangent(k + 1) * h * (f3 - f2)
    };
    let mut rows = Vec::with_capacity(nv + 1);
    let mut normals = Vec::with_capacity(nv + 1);
    const H: f64 = 1e-6;
    for j in 0..=nv {
        let v = j as f64 / nv as f64;
        let mut row = Vec::with_capacity(nu + 1);
        let mut ns = Vec::with_capacity(nu + 1);
        for i in 0..=nu {
            if closed && i == nu {
                row.push(row[0]);
                ns.push(ns[0]);
                continue;
            }
            let u = i as f64 / nu as f64;
            row.push(eval(u, v));
            // The slope on either side, so a point on a fold gets the direction between.
            let side = |lo: DVec3, hi: DVec3| (hi - lo).normalize_or_zero();
            let here = eval(u, v);
            let (mut du, mut dv_) = (DVec3::ZERO, DVec3::ZERO);
            if closed || i < nu {
                du += side(here, eval(u + H, v));
            }
            if closed || i > 0 {
                du += side(eval(u - H, v), here);
            }
            if j < nv {
                dv_ += side(here, eval(u, v + H));
            }
            if j > 0 {
                dv_ += side(eval(u, v - H), here);
            }
            ns.push(du.cross(dv_).normalize_or_zero());
        }
        rows.push(row);
        normals.push(ns);
    }
    finish(rows, normals)
}

/// A polyline with its running length, for fast points by length.
struct Rail<'a> {
    points: &'a [DVec3],
    /// Length up to each point (and back to the first, when closed).
    run: Vec<f64>,
    length: f64,
}

impl<'a> Rail<'a> {
    fn new(curve: &'a Polyline, k: usize) -> Result<Self> {
        let mut run = vec![0.0];
        for (a, b) in curve.segments() {
            run.push(run[run.len() - 1] + a.distance(b));
        }
        let length = run[run.len() - 1];
        if length <= 0.0 {
            return Err(bad(format!("curve {k} has no length")));
        }
        Ok(Self { points: curve.points(), run, length })
    }

    fn at(&self, u: f64) -> DVec3 {
        let s = u.clamp(0.0, 1.0) * self.length;
        let k = self.run.partition_point(|&r| r <= s).clamp(1, self.run.len() - 1) - 1;
        let span = self.run[k + 1] - self.run[k];
        let f = if span > 0.0 { ((s - self.run[k]) / span).min(1.0) } else { 0.0 };
        self.points[k].lerp(self.points[(k + 1) % self.points.len()], f)
    }
}

/// Divide an open mesh: one grid for each connected part.
pub fn grid_from_mesh(mesh: &Mesh, spec: &GridSpec) -> Result<Vec<SurfaceGrid>> {
    spec.check()?;
    let corners = mesh.faces().iter().map(|f| Corner3 { p: f.map(|i| mesh.vertices()[i as usize]), exact: None }).collect();
    let sheet = Sheet::weld(corners, Vec::new(), DVec3::ZERO)?;
    divide(&sheet, spec, "the mesh is closed: only an open surface can be divided (set `cap` to false on `loft` or `extrude`, or use a B-Rep and pick faces)")
}

/// Divide faces of a solid (numbers from `finish::face_list`): faces that share an edge count as
/// one surface, or with `separate` every face is divided on its own.
pub fn grid_from_brep(brep: &Brep, faces: &[usize], separate: bool, spec: &GridSpec) -> Result<Vec<SurfaceGrid>> {
    spec.check()?;
    if faces.is_empty() {
        return Err(bad("the selector picks no faces"));
    }
    let (lo, hi) = vertex_bounds(brep.solid());
    let tol = ((hi - lo).length() * 3e-4).max(Brep::MIN_TESSELLATION_TOL);
    let mut groups: Vec<(Vec<Corner3>, Vec<Exact>)> = Vec::new();
    let mut index = 0;
    for shell in brep.solid().boundaries() {
        let meshed = triangulate_shell_robust(shell, tol);
        for (face, mf) in shell.face_iter().zip(meshed.face_iter()) {
            let k = index;
            index += 1;
            if !faces.contains(&k) {
                continue;
            }
            let poly = mf.surface().ok_or_else(|| bad(format!("could not mesh face {k} of the solid to divide it")))?;
            if separate || groups.is_empty() {
                groups.push((Vec::new(), Vec::new()));
            }
            let Some((corners, surfaces)) = groups.last_mut() else { continue };
            let pos: Vec<DVec3> = poly.positions().iter().map(|&p| dv(p)).collect();
            let uv: Vec<DVec2> = poly.uv_coords().iter().map(|p| DVec2::new(p.x, p.y)).collect();
            let surface = face.surface();
            let mut votes = 0.0;
            let start = corners.len();
            for t in triangles(&poly) {
                let p = t.map(|c| pos[c.0]);
                let q = t.map(|c| c.1.and_then(|i| uv.get(i).copied()));
                let exact = match q {
                    [Some(a), Some(b), Some(c)] => {
                        let m = (a + b + c) / 3.0;
                        let n = dvec(surface.uder(m.x, m.y).cross(surface.vder(m.x, m.y)));
                        votes += n.normalize_or_zero().dot((p[1] - p[0]).cross(p[2] - p[0]));
                        Some((surfaces.len(), [a, b, c]))
                    }
                    _ => None,
                };
                corners.push(Corner3 { p, exact });
            }
            if !mf.orientation() {
                for c in &mut corners[start..] {
                    c.p.swap(1, 2);
                    if let Some((_, q)) = &mut c.exact {
                        q.swap(1, 2);
                    }
                }
            }
            let sign = if (votes < 0.0) == mf.orientation() { -1.0 } else { 1.0 };
            surfaces.push(Exact { surface, sign, tol });
        }
    }
    let mut out = Vec::new();
    for (corners, surfaces) in groups {
        let sheet = Sheet::weld(corners, surfaces, brep.origin())?;
        out.extend(divide(
            &sheet,
            spec,
            "the picked faces close up all round: pick only the faces to divide, such as `normal:+z`, `curved` or a number from `brep_faces`, or set separate_faces",
        )?);
    }
    Ok(out)
}

type MeshCorner = (usize, Option<usize>);

fn triangles(poly: &truck_meshalgo::prelude::PolygonMesh) -> Vec<[MeshCorner; 3]> {
    let c = |v: &truck_meshalgo::prelude::StandardVertex| (v.pos, v.uv);
    let mut out: Vec<[MeshCorner; 3]> = poly.tri_faces().iter().map(|t| [c(&t[0]), c(&t[1]), c(&t[2])]).collect();
    for q in poly.quad_faces() {
        out.push([c(&q[0]), c(&q[1]), c(&q[2])]);
        out.push([c(&q[0]), c(&q[2]), c(&q[3])]);
    }
    for f in poly.other_faces() {
        for i in 1..f.len().saturating_sub(1) {
            out.push([c(&f[0]), c(&f[i]), c(&f[i + 1])]);
        }
    }
    out
}

/// The exact surface under some triangles, and whether its own normal points out of the solid.
struct Exact {
    surface: Surface,
    sign: f64,
    tol: f64,
}

/// A loose triangle and, on a B-Rep, its corners' parameters on an exact surface.
#[derive(Clone)]
struct Corner3 {
    p: [DVec3; 3],
    exact: Option<(usize, [DVec2; 3])>,
}

/// Welded triangles, wound the same way within each connected part.
struct Sheet {
    points: Vec<DVec3>,
    tris: Vec<[usize; 3]>,
    exact: Vec<Option<(usize, [DVec2; 3])>>,
    surfaces: Vec<Exact>,
    /// Triangles of each connected part, in order.
    parts: Vec<Vec<usize>>,
    origin: DVec3,
}

impl Sheet {
    fn weld(corners: Vec<Corner3>, surfaces: Vec<Exact>, origin: DVec3) -> Result<Self> {
        if corners.is_empty() {
            return Err(bad("the surface has no faces"));
        }
        let mut lo = corners[0].p[0];
        let mut hi = lo;
        for p in corners.iter().flat_map(|c| c.p) {
            lo = lo.min(p);
            hi = hi.max(p);
        }
        let size = (hi - lo).length();
        if size <= 0.0 {
            return Err(bad("the surface has no size"));
        }
        // Weld points closer than this (well under any real detail, well over rounding).
        let tol = size * 1e-7 + 1e-12 * lo.abs().max(hi.abs()).max_element();
        let cell = 2.0 * tol;
        let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
        let mut points: Vec<DVec3> = Vec::new();
        let mut weld = |p: DVec3| -> usize {
            let k = ((p - lo) / cell).floor().to_array().map(|x| x as i64);
            for code in 0..27 {
                let q = [k[0] + code % 3 - 1, k[1] + code / 3 % 3 - 1, k[2] + code / 9 - 1];
                for &i in grid.get(&q).into_iter().flatten() {
                    if points[i].distance_squared(p) <= tol * tol {
                        return i;
                    }
                }
            }
            grid.entry(k).or_default().push(points.len());
            points.push(p);
            points.len() - 1
        };
        let mut tris = Vec::with_capacity(corners.len());
        let mut exact = Vec::with_capacity(corners.len());
        for c in corners {
            let t = c.p.map(&mut weld);
            if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] {
                tris.push(t);
                exact.push(c.exact);
            }
        }
        let parts = wind_alike(&points, &mut tris, &mut exact)?;
        Ok(Self { points, tris, exact, surfaces, parts, origin })
    }
}

/// Split triangles into connected parts and wind each part's triangles like most of them are.
fn wind_alike(
    points: &[DVec3],
    tris: &mut [[usize; 3]],
    exact: &mut [Option<(usize, [DVec2; 3])>],
) -> Result<Vec<Vec<usize>>> {
    let mut edges: BTreeMap<(usize, usize), Vec<(usize, bool)>> = BTreeMap::new();
    for (t, tri) in tris.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            edges.entry((a.min(b), a.max(b))).or_default().push((t, a < b));
        }
    }
    if let Some(((a, _), _)) = edges.iter().find(|(_, u)| u.len() > 2) {
        let p = points[*a];
        return Err(bad(format!(
            "more than two faces meet at one edge near ({:.4}, {:.4}, {:.4}); only a plain surface can be divided",
            p.x, p.y, p.z
        )));
    }
    let mut neighbours: Vec<Vec<(usize, bool)>> = vec![Vec::new(); tris.len()];
    for uses in edges.values() {
        if let [(s, x), (t, y)] = uses[..] {
            // Two triangles wound alike walk their shared edge in opposite directions.
            neighbours[s].push((t, x == y));
            neighbours[t].push((s, x == y));
        }
    }
    let mut turned: Vec<Option<bool>> = vec![None; tris.len()];
    let mut parts = Vec::new();
    for start in 0..tris.len() {
        if turned[start].is_some() {
            continue;
        }
        turned[start] = Some(false);
        let mut part = vec![start];
        let mut next = 0;
        while next < part.len() {
            let s = part[next];
            next += 1;
            let mine = turned[s] == Some(true);
            for &(t, differs) in &neighbours[s] {
                match turned[t] {
                    None => {
                        turned[t] = Some(mine != differs);
                        part.push(t);
                    }
                    Some(other) if other != (mine != differs) => {
                        return Err(bad("the surface has only one side (like a Moebius strip), so it can't be divided"));
                    }
                    Some(_) => {}
                }
            }
        }
        let flips = part.iter().filter(|&&t| turned[t] == Some(true)).count();
        let turn_these = flips * 2 <= part.len();
        for &t in &part {
            if (turned[t] == Some(true)) == turn_these {
                tris[t].swap(1, 2);
                if let Some((_, q)) = &mut exact[t] {
                    q.swap(1, 2);
                }
            }
        }
        part.sort_unstable();
        parts.push(part);
    }
    Ok(parts)
}

fn divide(sheet: &Sheet, spec: &GridSpec, closed_msg: &str) -> Result<Vec<SurfaceGrid>> {
    let mut out = Vec::with_capacity(sheet.parts.len());
    for part in &sheet.parts {
        // The part on its own, with its vertices numbered from 0.
        let mut index: BTreeMap<usize, usize> = BTreeMap::new();
        let mut points = Vec::new();
        let mut tris = Vec::with_capacity(part.len());
        let mut under = Vec::with_capacity(part.len());
        for &t in part {
            let mut tri = sheet.tris[t].map(|v| {
                *index.entry(v).or_insert_with(|| {
                    points.push(sheet.points[v]);
                    points.len() - 1
                })
            });
            if spec.flip {
                tri.swap(1, 2);
            }
            tris.push(tri);
            under.push(match sheet.exact[t] {
                Some((s, q)) if spec.flip => Under::Exact(s, [q[0], q[2], q[1]]),
                Some((s, q)) => Under::Exact(s, q),
                None => Under::Mesh,
            });
        }
        let corners: Vec<DVec3> = spec.corners.iter().map(|&c| c - sheet.origin).collect();
        let flat = flatten(points, tris, under, &corners, spec.fill_holes, closed_msg)?;
        let (nu, nv) = spec.counts(flat.width, flat.height, flat.closed)?;
        let mut rows = Vec::with_capacity(nv + 1);
        let mut normals = Vec::with_capacity(nv + 1);
        for j in 0..=nv {
            let (mut row, mut ns) = (Vec::with_capacity(nu + 1), Vec::with_capacity(nu + 1));
            for i in 0..=nu {
                if flat.closed && i == nu {
                    row.push(row[0]);
                    ns.push(ns[0]);
                    continue;
                }
                let (p, n) = sheet.point(&flat, i as f64 / nu as f64, j as f64 / nv as f64, spec.flip);
                row.push(p + sheet.origin);
                ns.push(n);
            }
            rows.push(row);
            normals.push(ns);
        }
        let on_surface = (0..nu * nv)
            .map(|k| {
                let (u, v) = (((k % nu) as f64 + 0.5) / nu as f64, ((k / nu) as f64 + 0.5) / nv as f64);
                flat.locate(u, v).iter().any(|(t, _)| flat.under[*t] != Under::Hole)
            })
            .collect();
        out.push(SurfaceGrid { on_surface, ..finish(rows, normals)? });
    }
    Ok(out)
}

impl Sheet {
    /// The surface's point and normal at `(u, v)`, each from 0 to 1.
    fn point(&self, flat: &Flat, u: f64, v: f64, flip: bool) -> (DVec3, DVec3) {
        let hits = flat.locate(u, v);
        let first = hits[0];
        let mut p = flat.position(first);
        let mut smooth = flat.normal(first);
        let mut normals: Vec<DVec3> = Vec::new();
        for (k, &(t, w)) in hits.iter().enumerate() {
            let Under::Exact(s, q) = flat.under[t] else { continue };
            let ex = &self.surfaces[s];
            let at = q[0] * w[0] + q[1] * w[1] + q[2] * w[2];
            let on = dv(ex.surface.subs(at.x, at.y));
            // A face the kernel could only mesh roughly may carry parameters that don't match.
            if !on.is_finite() || on.distance(p) > 20.0 * ex.tol {
                continue;
            }
            if k == 0 {
                p = on;
            }
            let n = dvec(ex.surface.uder(at.x, at.y).cross(ex.surface.vder(at.x, at.y))).normalize_or_zero()
                * ex.sign
                * if flip { -1.0 } else { 1.0 };
            if n.is_finite() && n != DVec3::ZERO && normals.iter().all(|m| m.dot(n) < 1.0 - 1e-9) {
                normals.push(n);
            }
        }
        // On an edge between faces the normal is midway between theirs.
        if !normals.is_empty() {
            let mid = normals.iter().sum::<DVec3>().normalize_or_zero();
            if mid != DVec3::ZERO {
                smooth = mid;
            }
        }
        (p, smooth)
    }
}

fn finish(rows: Vec<Vec<DVec3>>, normals: Vec<Vec<DVec3>>) -> Result<SurfaceGrid> {
    let grid = PointGrid::new(rows)?;
    let on_surface = vec![true; grid.nu * grid.nv];
    Ok(SurfaceGrid { grid, normals, on_surface })
}
