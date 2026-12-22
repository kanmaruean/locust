//! Offsetting a solid's faces (growing or shrinking it) and hollowing it into a shell.
//!
//! Every face moves along its normal by its own distance and keeps its kind: a plane stays a
//! plane, a cylinder keeps its axis with a new radius, a sphere its centre. Corners where faces
//! meet at an angle stay sharp (the moved faces are extended until they meet again), and edges
//! where faces meet tangentially (as at a fillet) stay tangent. That keeps the solid's topology,
//! which is what the offset cannot do when a face would shrink away or two faces would pass
//! through each other (a wall thinner than the offset): those, and faces of any other shape, are
//! refused with an error instead.

use std::collections::BTreeMap;

use glam::{DVec2, DVec3};
use truck_modeling::{
    BSplineCurve, Curve, Invertible, KnotVec, NurbsCurve, ParametricSurface, ParametricSurface3D,
    Solid, Surface, Vector4,
};

use crate::brep::{Brep, triangulate_shell_robust, vertex_bounds};
use crate::error::{CoreError, Result};

use super::model::{Flat, MEdge, MFace, Model, curve_points, dv, dvec};

fn err(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// The shape of a face's surface.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Geom {
    Plane(Flat),
    /// Axis through `point` along unit `dir`; `sense` is +1 where the outward normal points away
    /// from the axis (a post) and -1 where it points at it (a hole).
    Cylinder { point: DVec3, dir: DVec3, radius: f64, sense: f64 },
    Sphere { center: DVec3, radius: f64, sense: f64 },
}

impl Geom {
    fn offset(self, d: f64) -> Option<Geom> {
        Some(match self {
            Geom::Plane(f) => Geom::Plane(Flat {
                point: f.point + f.normal * d,
                normal: f.normal,
            }),
            Geom::Cylinder { point, dir, radius, sense } => {
                let r = radius + sense * d;
                if r <= 1e-9 * radius {
                    return None;
                }
                Geom::Cylinder { point, dir, radius: r, sense }
            }
            Geom::Sphere { center, radius, sense } => {
                let r = radius + sense * d;
                if r <= 1e-9 * radius {
                    return None;
                }
                Geom::Sphere { center, radius: r, sense }
            }
        })
    }

    /// Signed distance from the surface (positive outside) and its gradient.
    fn eval(&self, x: DVec3) -> (f64, DVec3) {
        match *self {
            Geom::Plane(f) => (f.dist(x), f.normal),
            Geom::Cylinder { point, dir, radius, sense } => {
                let rel = x - point;
                let radial = rel - dir * dir.dot(rel);
                let l = radial.length();
                ((l - radius) * sense, radial / l.max(1e-300) * sense)
            }
            Geom::Sphere { center, radius, sense } => {
                let rel = x - center;
                let l = rel.length();
                ((l - radius) * sense, rel / l.max(1e-300) * sense)
            }
        }
    }

    fn normal(&self, x: DVec3) -> DVec3 {
        self.eval(x).1
    }
}

/// Points of a face (mesh vertices) with the face's exact outward normal there.
fn face_samples(solid: &Solid, tol: f64) -> Vec<Vec<(DVec3, DVec3)>> {
    let mut out = Vec::new();
    for shell in solid.boundaries() {
        let meshed = triangulate_shell_robust(shell, tol);
        for (face, mf) in shell.face_iter().zip(meshed.face_iter()) {
            let s = face.surface();
            let sign = if face.orientation() { 1.0 } else { -1.0 };
            let mut pts = Vec::new();
            if let Some(poly) = mf.surface() {
                for uv in poly.uv_coords() {
                    let p = dv(s.subs(uv.x, uv.y));
                    let n = dvec(s.normal(uv.x, uv.y)) * sign;
                    if p.is_finite() && n.is_finite() {
                        pts.push((p, n));
                    }
                }
            }
            out.push(pts);
        }
    }
    out
}

/// What shape a face is, from its surface and points on it.
pub(crate) fn classify(model: &Model, f: usize, samples: &[(DVec3, DVec3)], size: f64) -> Option<Geom> {
    if let Some(flat) = model.flat(f) {
        return Some(Geom::Plane(flat));
    }
    if samples.len() < 6 {
        return None;
    }
    let tol = 1e-7 * size.max(1e-9);
    // A cylinder: every normal is square to the axis.
    let n0 = samples[0].1;
    let far = samples
        .iter()
        .map(|s| s.1)
        .max_by(|a, b| a.cross(n0).length().total_cmp(&b.cross(n0).length()))?;
    let axis = n0.cross(far);
    if axis.length() > 1e-3 {
        let dir = axis.normalize();
        if samples.iter().all(|s| s.1.dot(dir).abs() < 1e-7) {
            // Circle through the points, in the plane square to the axis.
            let e1 = dir.any_orthonormal_vector();
            let e2 = dir.cross(e1);
            let pts: Vec<DVec2> = samples
                .iter()
                .map(|s| DVec2::new(s.0.dot(e1), s.0.dot(e2)))
                .collect();
            if let Some((c2, r)) = fit_circle(&pts) {
                let point = e1 * c2.x + e2 * c2.y;
                let ok = samples.iter().all(|s| {
                    let rel = s.0 - point;
                    ((rel - dir * dir.dot(rel)).length() - r).abs() < tol
                });
                if ok {
                    let rel = samples[0].0 - point;
                    let radial = (rel - dir * dir.dot(rel)).normalize();
                    let sense = radial.dot(samples[0].1).signum();
                    let consistent = samples.iter().all(|s| {
                        let rel = s.0 - point;
                        let radial = (rel - dir * dir.dot(rel)).normalize();
                        (radial.dot(s.1) - sense).abs() < 1e-6
                    });
                    if consistent {
                        return Some(Geom::Cylinder { point, dir, radius: r, sense });
                    }
                }
            }
        }
    }
    // A sphere: every normal line passes through the centre.
    let mut a = glam::DMat3::ZERO;
    let mut b = DVec3::ZERO;
    for &(p, n) in samples {
        let m = glam::DMat3::IDENTITY - glam::DMat3::from_cols(n * n.x, n * n.y, n * n.z);
        a += m;
        b += m * p;
    }
    if a.determinant().abs() > 1e-9 * (samples.len() as f64).powi(3) {
        let center = a.inverse() * b;
        let r = samples[0].0.distance(center);
        let ok = samples.iter().all(|s| (s.0.distance(center) - r).abs() < tol);
        if ok && r > 0.0 {
            let sense = (samples[0].0 - center).normalize().dot(samples[0].1).signum();
            return Some(Geom::Sphere { center, radius: r, sense });
        }
    }
    None
}

fn fit_circle(p: &[DVec2]) -> Option<(DVec2, f64)> {
    // Kasa fit: x^2 + y^2 + D x + E y + F = 0, about the points' mean for conditioning.
    let m = p.iter().fold(DVec2::ZERO, |a, &q| a + q) / p.len() as f64;
    let (mut s, mut rhs) = (glam::DMat3::ZERO, DVec3::ZERO);
    for &q in p {
        let q = q - m;
        let row = DVec3::new(q.x, q.y, 1.0);
        let z = -(q.x * q.x + q.y * q.y);
        s += glam::DMat3::from_cols(row * row.x, row * row.y, row * row.z);
        rhs += row * z;
    }
    if s.determinant().abs() < 1e-300 {
        return None;
    }
    let sol = s.inverse() * rhs;
    let c = DVec2::new(-sol.x / 2.0, -sol.y / 2.0);
    let r2 = c.length_squared() - sol.z;
    (r2 > 0.0).then(|| (c + m, r2.sqrt()))
}

/// The arc `cc + cos(phi) u + sin(phi) v` for `phi` from `a0` to `a1`, as a rational quadratic
/// NURBS in pieces of at most a quarter turn.
pub(crate) fn conic_multi(cc: DVec3, u: DVec3, v: DVec3, a0: f64, a1: f64) -> Curve {
    let span = a1 - a0;
    let n = ((span.abs() / std::f64::consts::FRAC_PI_2) - 1e-9).ceil().max(1.0) as usize;
    let step = span / n as f64;
    let w = (0.5 * step).cos();
    let at = |a: f64| cc + u * a.cos() + v * a.sin();
    let h = |p: DVec3, w: f64| Vector4::new(p.x * w, p.y * w, p.z * w, w);
    let mut ctrl = vec![h(at(a0), 1.0)];
    let mut knots = vec![0.0, 0.0, 0.0];
    for k in 0..n {
        let s = a0 + step * k as f64;
        let m = s + 0.5 * step;
        ctrl.push(h(cc + (u * m.cos() + v * m.sin()) / w, w));
        ctrl.push(h(at(s + step), 1.0));
        if k + 1 < n {
            let t = (k + 1) as f64 / n as f64;
            knots.extend([t, t]);
        }
    }
    knots.extend([1.0, 1.0, 1.0]);
    Curve::NurbsCurve(NurbsCurve::new(BSplineCurve::new(KnotVec::from(knots), ctrl)))
}

fn line(p: DVec3, q: DVec3) -> Curve {
    Curve::Line(truck_modeling::Line(crate::brep::to_pt3(p), crate::brep::to_pt3(q)))
}

/// Angles of points around a frame, unwrapped along the list.
fn unwrapped_angles(pts: &[DVec3], c: DVec3, e1: DVec3, e2: DVec3) -> Vec<f64> {
    let mut out: Vec<f64> = Vec::with_capacity(pts.len());
    for &p in pts {
        let rel = p - c;
        let mut a = e2.dot(rel).atan2(e1.dot(rel));
        if let Some(&prev) = out.last() {
            while a - prev > std::f64::consts::PI {
                a -= std::f64::consts::TAU;
            }
            while a - prev < -std::f64::consts::PI {
                a += std::f64::consts::TAU;
            }
        }
        out.push(a);
    }
    out
}

/// The shape of every face of `model` (of `solid`), or an error naming one that is neither
/// flat, cylindrical nor spherical.
pub(crate) fn face_geoms(model: &Model, solid: &Solid, what: &str) -> Result<Vec<Geom>> {
    let (lo, hi) = vertex_bounds(solid);
    let size = (hi - lo).length().max(1e-9);
    let samples = face_samples(solid, (size * 5e-3).max(Brep::MIN_TESSELLATION_TOL));
    (0..model.faces.len())
        .map(|f| {
            classify(model, f, &samples[f], size).ok_or_else(|| {
                err(format!(
                    "face {f} is neither flat, cylindrical nor spherical, so it cannot be {what}"
                ))
            })
        })
        .collect()
}

/// The shortest step `s` with `gradient . s = distance` for each of `planes` (distance, unit
/// gradient). Faces that meet tangentially share a gradient up to rounding, and dividing by that
/// rounding would slide the point along them; so a gradient (nearly) in the span of those already
/// used is left out. The caller checks that the point reached lies on every face.
pub(crate) fn shortest_step(planes: &[(f64, DVec3)]) -> DVec3 {
    let mut step = DVec3::ZERO;
    let mut basis: Vec<DVec3> = Vec::with_capacity(3);
    while basis.len() < 3 {
        // The gradient furthest out of the span so far (the first of equals).
        let mut best: Option<(f64, DVec3, f64, DVec3)> = None;
        for &(r, g) in planes {
            let out = basis.iter().fold(g, |o, &q| o - q * q.dot(o));
            let l = out.length();
            if best.is_none_or(|(bl, ..)| l > bl * (1.0 + 1e-9)) {
                best = Some((l, out, r, g));
            }
        }
        let Some((l, out, r, g)) = best.filter(|b| b.0 > 1e-3) else { break };
        let q = out / l;
        step += q * ((r - g.dot(step)) / g.dot(q));
        basis.push(q);
    }
    step
}

/// Every face of `model` (of `solid`) moved out by `dist[face]` (inward where negative).
pub(crate) fn offset_model(model: &Model, geoms: &[Geom], dist: &[f64], what: &str) -> Result<Model> {
    let lo = model.verts.iter().fold(DVec3::splat(f64::INFINITY), |a, &p| a.min(p));
    let hi = model.verts.iter().fold(DVec3::splat(f64::NEG_INFINITY), |a, &p| a.max(p));
    let size = (hi - lo).length().max(1e-9);
    let scale = lo.abs().max(hi.abs()).max_element().max(size);
    let uses = model.uses();
    let moved: Vec<Geom> = geoms
        .iter()
        .enumerate()
        .map(|(f, g)| {
            g.offset(dist[f]).ok_or_else(|| {
                err(format!(
                    "face {f} is curved more tightly than the {what} distance, so it would shrink away; use a smaller distance"
                ))
            })
        })
        .collect::<Result<_>>()?;

    // Vertices: where the moved faces around each one meet again.
    let mut vfaces: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (e, ed) in model.edges.iter().enumerate() {
        for v in [ed.a, ed.b] {
            for u in &uses[e] {
                let list = vfaces.entry(v).or_default();
                if !list.contains(&u.face) {
                    list.push(u.face);
                }
            }
        }
    }
    let tol = 1e-9 * scale;
    let mut verts = model.verts.clone();
    for (&v, faces) in &vfaces {
        let mut x = model.verts[v];
        for _ in 0..100 {
            let planes: Vec<(f64, DVec3)> = faces.iter().map(|&f| moved[f].eval(x)).collect();
            if planes.iter().all(|(r, _)| r.abs() < tol * 1e-4) {
                break;
            }
            x -= shortest_step(&planes);
        }
        let worst = faces.iter().map(|&f| moved[f].eval(x).0.abs()).fold(0.0, f64::max);
        if !x.is_finite() || worst > 1e-7 * scale {
            return Err(err(format!(
                "the faces around vertex {v} no longer meet in one point once {what}; the solid would change shape there"
            )));
        }
        verts[v] = x;
    }

    // Edges.
    let mut edges = Vec::with_capacity(model.edges.len());
    for (e, ed) in model.edges.iter().enumerate() {
        let (pa, pb) = (verts[ed.a], verts[ed.b]);
        let fs: Vec<usize> = uses[e].iter().map(|u| u.face).collect();
        if fs.len() != 2 {
            return Err(err(format!("edge {e} is not shared by exactly two faces")));
        }
        let (f, g) = (fs[0], fs[1]);
        let orig = curve_points(&ed.curve, 17);
        let straight = model.is_straight(e);
        let closed = ed.a == ed.b;
        let curve = if straight && !closed {
            let old = model.verts[ed.b] - model.verts[ed.a];
            if (pb - pa).dot(old) <= 0.0 {
                return Err(err(format!(
                    "edge {e} would turn inside out; the {what} distance is too big for this solid"
                )));
            }
            line(pa, pb)
        } else {
            section_curve(geoms, &moved, f, g, &orig, pa, pb, closed)
                .ok_or_else(|| err(format!("edge {e} cannot be {what} exactly")))?
        };
        // The new edge must lie on both moved faces.
        for p in curve_points(&curve, 9) {
            for &h in &[f, g] {
                if moved[h].eval(p).0.abs() > 1e-7 * (scale + size) {
                    return Err(err(format!("edge {e} cannot be {what} exactly")));
                }
            }
        }
        edges.push(MEdge { a: ed.a, b: ed.b, curve });
    }

    let mut out = Model {
        verts,
        edges,
        faces: Vec::with_capacity(model.faces.len()),
        shells: model.shells,
    };
    // Faces.
    for (f, face) in model.faces.iter().enumerate() {
        let surface = match moved[f] {
            Geom::Plane(fl) => super::blend::plane_surface(fl.point, fl.normal),
            Geom::Cylinder { point, dir, radius, sense } => {
                cylinder_patch(&out, face, f, &uses, point, dir, radius, sense)
                    .ok_or_else(|| err(format!("face {f} could not be rebuilt once {what}")))?
            }
            Geom::Sphere { center, radius, sense } => {
                let mut dirs = Vec::new();
                for &(e, _) in face.loops.iter().flatten() {
                    for p in out.edge_points(e, 9) {
                        dirs.push((p - center).normalize());
                    }
                }
                super::blend::sphere_patch_dirs(center, radius, sense, &dirs).ok_or_else(|| {
                    err(format!(
                        "face {f} covers too much of a sphere to be {what} (only patches up to about a hemisphere can)"
                    ))
                })?
            }
        };
        out.faces.push(MFace {
            surface,
            loops: face.loops.clone(),
            shell: face.shell,
        });
        if let Geom::Plane(fl) = moved[f] {
            let noun = if what == "shelled" { "shell" } else { what };
            super::blend::check_flat_face_named(&out, f, &fl, noun)
                .map_err(|_| err(format!("the {noun} is too big for face {f}: its edges would cross each other; use a smaller distance")))?;
        }
    }
    Ok(out)
}

/// The curve where two moved faces meet, following the original edge `orig` from `pa` to `pb`.
#[allow(clippy::too_many_arguments)]
fn section_curve(
    old: &[Geom],
    moved: &[Geom],
    f: usize,
    g: usize,
    orig: &[DVec3],
    pa: DVec3,
    pb: DVec3,
    closed: bool,
) -> Option<Curve> {
    // The plane the new curve lies in: a moved flat face, or (for two curved faces) the plane
    // of the original edge, which a fillet's ends and mitres keep.
    let plane = match (moved[f], moved[g]) {
        (Geom::Plane(p), _) | (_, Geom::Plane(p)) => p,
        _ => {
            let c = orig.iter().fold(DVec3::ZERO, |a, &p| a + p) / orig.len() as f64;
            let n = (orig[orig.len() / 3] - orig[0]).cross(orig[2 * orig.len() / 3] - orig[0]);
            let n = n.try_normalize()?;
            let size = orig.iter().map(|p| p.distance(c)).fold(0.0, f64::max).max(1e-12);
            if orig.iter().any(|p| n.dot(*p - c).abs() > 1e-8 * size) {
                return None;
            }
            Flat { point: c, normal: n }
        }
    };
    let curved = match (moved[f], moved[g]) {
        (Geom::Plane(_), c) | (c, Geom::Plane(_)) => c,
        (c, _) => c,
    };
    let curved_old = match (old[f], old[g]) {
        (Geom::Plane(_), c) | (c, Geom::Plane(_)) => c,
        (c, _) => c,
    };
    match (curved, curved_old) {
        (Geom::Cylinder { point, dir, radius, .. }, Geom::Cylinder { point: op, .. }) => {
            let tn = plane.normal.dot(dir);
            if tn.abs() < 1e-9 {
                return None;
            }
            let e1 = dir.any_orthonormal_vector();
            let e2 = dir.cross(e1);
            let old_angles = unwrapped_angles(orig, op, e1, e2);
            let span = old_angles[old_angles.len() - 1] - old_angles[0];
            let a0 = unwrapped_angles(&[pa], point, e1, e2)[0];
            let mut a1 = unwrapped_angles(&[pb], point, e1, e2)[0];
            if closed {
                a1 = a0 + span.signum() * std::f64::consts::TAU;
            } else {
                while a1 - a0 - span > std::f64::consts::PI {
                    a1 -= std::f64::consts::TAU;
                }
                while a1 - a0 - span < -std::f64::consts::PI {
                    a1 += std::f64::consts::TAU;
                }
            }
            let n = plane.normal;
            let cc = point - dir * (plane.dist(point) / tn);
            let u = e1 * radius - dir * (radius * n.dot(e1) / tn);
            let v = e2 * radius - dir * (radius * n.dot(e2) / tn);
            Some(conic_multi(cc, u, v, a0, a1))
        }
        (Geom::Sphere { center, radius, .. }, Geom::Sphere { center: oc, .. }) => {
            let h = plane.dist(center);
            let rho2 = radius * radius - h * h;
            if rho2 <= 0.0 {
                return None;
            }
            let rho = rho2.sqrt();
            let cc = center - plane.normal * h;
            let e1 = plane.normal.any_orthonormal_vector();
            let e2 = plane.normal.cross(e1);
            let old_cc = oc - plane.normal * plane.dist(oc);
            let old_angles = unwrapped_angles(orig, old_cc, e1, e2);
            let span = old_angles[old_angles.len() - 1] - old_angles[0];
            let a0 = unwrapped_angles(&[pa], cc, e1, e2)[0];
            let mut a1 = unwrapped_angles(&[pb], cc, e1, e2)[0];
            if closed {
                a1 = a0 + span.signum() * std::f64::consts::TAU;
            } else {
                while a1 - a0 - span > std::f64::consts::PI {
                    a1 -= std::f64::consts::TAU;
                }
                while a1 - a0 - span < -std::f64::consts::PI {
                    a1 += std::f64::consts::TAU;
                }
            }
            Some(conic_multi(cc, e1 * rho, e2 * rho, a0, a1))
        }
        _ => None,
    }
}

/// A NURBS cylinder patch around a face's new boundary.
#[allow(clippy::too_many_arguments)]
fn cylinder_patch(
    out: &Model,
    face: &MFace,
    f: usize,
    uses: &[Vec<super::model::Use>],
    point: DVec3,
    dir: DVec3,
    radius: f64,
    sense: f64,
) -> Option<Surface> {
    let e1 = dir.any_orthonormal_vector();
    let e2 = dir.cross(e1);
    let mut pts = Vec::new();
    for &(e, fwd) in face.loops.iter().flatten() {
        let mut p = out.edge_points(e, 17);
        if !fwd {
            p.reverse();
        }
        pts.extend(p);
    }
    let (mut slo, mut shi) = (f64::INFINITY, f64::NEG_INFINITY);
    for &p in &pts {
        let s = dir.dot(p - point);
        slo = slo.min(s);
        shi = shi.max(s);
    }
    // A seam (an edge this face uses twice) means the face goes all the way round.
    let seam = face
        .loops
        .iter()
        .flatten()
        .find(|&&(e, _)| uses[e].iter().filter(|u| u.face == f).count() == 2);
    let (a0, a1) = if let Some(&(e, _)) = seam {
        let p = out.verts[out.edges[e].a];
        let a = unwrapped_angles(&[p], point, e1, e2)[0];
        (a, a + std::f64::consts::TAU)
    } else {
        let ang = unwrapped_angles(&pts, point, e1, e2);
        let (lo, hi) = ang.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), &a| (l.min(a), h.max(a)));
        let m = 0.02 * (hi - lo) + 0.01;
        if hi - lo + 2.0 * m >= std::f64::consts::TAU {
            return None;
        }
        (lo - m, hi + m)
    };
    let m = 0.05 * (shi - slo) + 1e-3 * radius;
    let (slo, shi) = (slo - m, shi + m);
    let base = conic_multi(point, e1 * radius, e2 * radius, a0, a1);
    let Curve::NurbsCurve(nc) = base else { return None };
    let bs = nc.non_rationalized();
    let rows: Vec<Vec<(DVec3, f64)>> = bs
        .control_points()
        .iter()
        .map(|c| {
            let p = DVec3::new(c.x / c.w, c.y / c.w, c.z / c.w);
            vec![(p + dir * slo, c.w), (p + dir * shi, c.w)]
        })
        .collect();
    let knots_u = bs.knot_vec().clone();
    Some(super::blend::nurbs_patch_knots(rows, (knots_u, KnotVec::bezier_knot(1)), move |p| {
        let rel = p - point;
        (rel - dir * dir.dot(rel)) * sense
    }))
}

/// The solid's model with split flat faces joined (see [`Model::merged`]), each face's shape, and
/// how the faces were renumbered.
fn prepare(brep: &Brep, what: &str) -> Result<(Model, Vec<Geom>, super::model::Merge)> {
    let orig = Model::from_solid(brep.solid())?;
    let old = face_geoms(&orig, brep.solid(), what)?;
    let (model, merge) = orig.merged()?;
    let mut geoms: Vec<Option<Geom>> = vec![None; model.faces.len()];
    for (f, g) in old.into_iter().enumerate() {
        let n = merge.face[f];
        if geoms[n].is_none() {
            geoms[n] = Some(match model.flat(n) {
                Some(flat) => Geom::Plane(flat),
                None => g,
            });
        }
    }
    let geoms = geoms.into_iter().map(|g| g.expect("every merged face comes from a face")).collect();
    Ok((model, geoms, merge))
}

/// Grow (positive `distance`) or shrink every face of `brep` by `distance`.
pub(crate) fn offset(brep: &Brep, distance: f64) -> Result<Brep> {
    if !distance.is_finite() || distance == 0.0 {
        return Err(err(format!("offset distance must be a finite number other than 0, got {distance}")));
    }
    let (model, geoms, _) = prepare(brep, "offset")?;
    let dist = vec![distance; model.faces.len()];
    let out = offset_model(&model, &geoms, &dist, "offset")?;
    finish(out, brep, "offset")
}

/// Hollow `brep` into walls `thickness` thick (measured inward), leaving `open` faces (numbers
/// from [`super::face_list`]) open.
pub(crate) fn shell(brep: &Brep, thickness: f64, open: &[usize]) -> Result<Brep> {
    if !thickness.is_finite() || thickness <= 0.0 {
        return Err(err(format!("shell thickness must be a finite number > 0, got {thickness}")));
    }
    let (model, geoms, merge) = prepare(brep, "shelled")?;
    let nf = model.faces.len();
    let mut open_set = Vec::new();
    for &f in open {
        if f >= merge.face.len() {
            return Err(err(format!(
                "face {f} does not exist: the solid has {} faces (0 to {})",
                merge.face.len(),
                merge.face.len().saturating_sub(1)
            )));
        }
        let g = merge.face[f];
        if model.flat(g).is_none() {
            return Err(err(format!("face {f} is curved: only flat faces can be left open in a shell")));
        }
        if !open_set.contains(&g) {
            open_set.push(g);
        }
    }
    if !open_set.is_empty() && model.shells != 1 {
        return Err(err("a solid with voids inside cannot be shelled open"));
    }
    if open_set.len() == nf {
        return Err(err("every face is open: nothing would be left of the shell"));
    }
    if !open_set.is_empty() {
        // An open face must meet its neighbours at an angle: where a rounded face runs into it
        // tangentially, the inner wall would need a new shape there.
        let uses = model.uses();
        for &f in &open_set {
            let Geom::Plane(flat) = geoms[f] else { continue };
            for &(e, _) in model.faces[f].loops.iter().flatten() {
                for u in &uses[e] {
                    if u.face == f || matches!(geoms[u.face], Geom::Plane(_)) {
                        continue;
                    }
                    let mid = model.edge_points(e, 3)[1];
                    if geoms[u.face].normal(mid).dot(flat.normal) > 1.0 - 1e-6 {
                        return Err(err(format!(
                            "face {f} runs into the rounded face {} tangentially, so it cannot be left open (the inner wall would need a new shape there); open a face that meets its neighbours at an angle, or shell before rounding those edges",
                            u.face
                        )));
                    }
                }
            }
        }
    }
    let dist: Vec<f64> = (0..nf).map(|f| if open_set.contains(&f) { 0.0 } else { -thickness }).collect();
    let inner = offset_model(&model, &geoms, &dist, "shelled")?;
    let nv = model.verts.len();
    let ne = model.edges.len();
    let mut out = Model {
        verts: model.verts.clone(),
        edges: model.edges.clone(),
        faces: Vec::new(),
        shells: model.shells,
    };
    out.verts.extend(inner.verts.iter().copied());
    out.edges.extend(inner.edges.iter().map(|e| MEdge {
        a: e.a + nv,
        b: e.b + nv,
        curve: e.curve.clone(),
    }));
    for (f, face) in model.faces.iter().enumerate() {
        if !open_set.contains(&f) {
            out.faces.push(face.clone());
        }
    }
    let inner_shell = |s: usize| if open_set.is_empty() { s + model.shells } else { s };
    if open_set.is_empty() {
        out.shells *= 2;
    }
    for (f, face) in inner.faces.iter().enumerate() {
        if open_set.contains(&f) {
            continue;
        }
        out.faces.push(MFace {
            surface: face.surface.inverse(),
            loops: face
                .loops
                .iter()
                .map(|lp| lp.iter().rev().map(|&(e, fwd)| (e + ne, !fwd)).collect())
                .collect(),
            shell: inner_shell(face.shell),
        });
    }
    // Rims where the shell is open: the open face less its moved-in copy.
    for &f in &open_set {
        let outer = &model.faces[f];
        let moved = &inner.faces[f];
        let flat = model.flat(f).unwrap();
        let rev = |lp: &Vec<(usize, bool)>| -> Vec<(usize, bool)> {
            lp.iter().rev().map(|&(e, fwd)| (e + ne, !fwd)).collect()
        };
        // The outer outline with the moved-in outline as its hole.
        out.faces.push(MFace {
            surface: super::blend::plane_surface(flat.point, flat.normal),
            loops: vec![outer.loops[0].clone(), rev(&moved.loops[0])],
            shell: outer.shell,
        });
        // Each hole of the face: a ring from its grown copy in to the hole itself.
        for k in 1..outer.loops.len() {
            out.faces.push(MFace {
                surface: super::blend::plane_surface(flat.point, flat.normal),
                loops: vec![rev(&moved.loops[k]), outer.loops[k].clone()],
                shell: outer.shell,
            });
        }
        for fi in out.faces.len() - outer.loops.len()..out.faces.len() {
            super::blend::check_flat_face_named(&out, fi, &flat, "shell")?;
        }
    }
    finish(out, brep, "shell")
}

fn finish(out: Model, brep: &Brep, what: &str) -> Result<Brep> {
    let solid = out.build()?;
    let result = Brep::placed(solid, brep.origin(), what)?;
    let mesh = result.to_mesh_auto()?;
    let st = mesh.stats();
    if !st.is_watertight {
        return Err(err(format!(
            "the {what} did not come out as a closed solid ({} open edges)",
            st.open_boundary_edges
        )));
    }
    if let Some((a, b)) = super::intersect::first_crossing(&mesh) {
        return Err(err(format!(
            "the {what} would make the solid pass through itself (near ({:.6}, {:.6}, {:.6}) and ({:.6}, {:.6}, {:.6})); use a smaller distance",
            a.x, a.y, a.z, b.x, b.y, b.z
        )));
    }
    Ok(result)
}
