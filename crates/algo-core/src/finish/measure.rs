//! Surface area, volume and centre of mass of an exact solid.
//!
//! Each face is meshed in its own parameter space and its exact surface is integrated over every
//! parameter triangle with a 7-point Gauss rule: area is the integral of |dS|, volume the
//! integral of p·n/3 and the first moments the integrals of x²n_x/2 (and so on) over the
//! boundary (the divergence theorem). Only the trimming curves are approximated (by the
//! parameter-space mesh), so flat faces bounded by straight edges come out exact and curved
//! ones converge quickly as the tolerance shrinks.

use glam::{DVec2, DVec3};
use truck_meshalgo::prelude::PolygonMesh;
use std::collections::HashMap;

use truck_modeling::{
    BoundedCurve, Curve, ParametricCurve, ParametricSurface, Point3, SearchParameter, Surface,
};

use crate::brep::{Brep, triangulate_shell_robust, vertex_bounds};
use crate::error::{CoreError, Result};

use super::model::dvec;

/// What [`measure`] finds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProps {
    /// Total area of the boundary (inner void walls included).
    pub area: f64,
    /// Enclosed volume.
    pub volume: f64,
    /// Centre of mass of the volume at uniform density, in world coordinates.
    pub centroid: DVec3,
}

// Dunavant's degree-5 rule on a triangle: barycentric (a, b) and weights summing to 1.
const GAUSS7: [(f64, f64, f64); 7] = [
    (1.0 / 3.0, 1.0 / 3.0, 0.225),
    (0.059_715_871_789_769_8, 0.470_142_064_105_115_1, 0.132_394_152_788_506_2),
    (0.470_142_064_105_115_1, 0.059_715_871_789_769_8, 0.132_394_152_788_506_2),
    (0.470_142_064_105_115_1, 0.470_142_064_105_115_1, 0.132_394_152_788_506_2),
    (0.797_426_985_353_087_3, 0.101_286_507_323_456_3, 0.125_939_180_544_827_1),
    (0.101_286_507_323_456_3, 0.797_426_985_353_087_3, 0.125_939_180_544_827_1),
    (0.101_286_507_323_456_3, 0.101_286_507_323_456_3, 0.125_939_180_544_827_1),
];

#[derive(Default, Clone, Copy)]
struct Sums {
    area: f64,
    volume: f64,
    moment: DVec3,
}

/// Area, volume and centre of mass of `brep`, with its faces' trimming curves followed to within
/// `tolerance` (a chord tolerance like [`Brep::to_mesh`]'s; `None` picks 2e-4 of the solid's
/// size, which puts curved solids within about 1e-7 of their exact values).
pub fn measure(brep: &Brep, tolerance: Option<f64>) -> Result<MassProps> {
    let solid = brep.solid();
    let (lo, hi) = vertex_bounds(solid);
    let diag = (hi - lo).length();
    let tol = match tolerance {
        Some(t) => {
            if !t.is_finite() || t <= 0.0 {
                return Err(CoreError::InvalidParameter(format!(
                    "measure tolerance must be a finite number > 0, got {t}"
                )));
            }
            t
        }
        None => {
            if diag.is_finite() && diag > 0.0 {
                diag * 2e-4
            } else {
                1e-3
            }
        }
    }
    .max(Brep::MIN_TESSELLATION_TOL);
    let mut total = Sums::default();
    for shell in solid.boundaries() {
        let meshed = triangulate_shell_robust(shell, tol);
        for (fi, (face, mf)) in shell.face_iter().zip(meshed.face_iter()).enumerate() {
            let poly = mf.surface().ok_or_else(|| {
                CoreError::InvalidParameter(format!(
                    "could not mesh face {fi} of the solid to measure it"
                ))
            })?;
            // Each edge curve with a box around it, to find the one a boundary side lies on.
            let curves: Vec<(Curve, (DVec3, DVec3))> = face
                .edge_iter()
                .map(|e| {
                    let c = e.curve();
                    let pts = super::model::curve_points(&c, 17);
                    let lo = pts.iter().fold(DVec3::splat(f64::INFINITY), |a, &p| a.min(p));
                    let hi = pts.iter().fold(DVec3::splat(f64::NEG_INFINITY), |a, &p| a.max(p));
                    let m = DVec3::splat((hi - lo).length() * 0.05 + 1e-6 * (1.0 + diag));
                    (c, (lo - m, hi + m))
                })
                .collect();
            let s = face_sums(&face.surface(), &poly, mf.orientation(), &curves, diag);
            total.area += s.area;
            total.volume += s.volume;
            total.moment += s.moment;
        }
    }
    if !total.volume.is_finite() || total.volume.abs() <= 1e-300 {
        return Err(CoreError::InvalidParameter(
            "the solid encloses no volume".into(),
        ));
    }
    let centroid = total.moment / total.volume + brep.origin();
    Ok(MassProps {
        area: total.area,
        volume: total.volume,
        centroid,
    })
}

fn face_sums(
    surface: &Surface,
    poly: &PolygonMesh,
    oriented: bool,
    curves: &[(Curve, (DVec3, DVec3))],
    size: f64,
) -> Sums {
    let pos: Vec<DVec3> = poly.positions().iter().map(|p| DVec3::new(p.x, p.y, p.z)).collect();
    let uv: Vec<DVec2> = poly.uv_coords().iter().map(|p| DVec2::new(p.x, p.y)).collect();
    let mut tris: Vec<[truck_meshalgo::prelude::StandardVertex; 3]> = poly.tri_faces().to_vec();
    for q in poly.quad_faces() {
        tris.push([q[0], q[1], q[2]]);
        tris.push([q[0], q[2], q[3]]);
    }
    for f in poly.other_faces() {
        for i in 1..f.len().saturating_sub(1) {
            tris.push([f[0], f[i], f[i + 1]]);
        }
    }
    // The exact surface's normal (from the parameterization) against the mesh's outward
    // triangles decides the face's sign once, from the whole face.
    let mut sign_votes = 0.0;
    let mut exact: Vec<Option<[DVec2; 3]>> = Vec::with_capacity(tris.len());
    for t in &tris {
        let p = [pos[t[0].pos], pos[t[1].pos], pos[t[2].pos]];
        let tri_n = (p[1] - p[0]).cross(p[2] - p[0]);
        let uvs = match (t[0].uv, t[1].uv, t[2].uv) {
            (Some(a), Some(b), Some(c)) if a < uv.len() && b < uv.len() && c < uv.len() => {
                Some([uv[a], uv[b], uv[c]])
            }
            _ => None,
        };
        if let Some(q) = uvs {
            let m = (q[0] + q[1] + q[2]) / 3.0;
            let n = dvec(surface.uder(m.x, m.y).cross(surface.vder(m.x, m.y)));
            sign_votes += n.normalize_or_zero().dot(tri_n);
        }
        exact.push(uvs);
    }
    // The mesh keeps the surface's own sense; the face's orientation turns it outward.
    let sign = if (sign_votes < 0.0) == oriented { -1.0 } else { 1.0 };
    let mut out = Sums::default();
    let add = |out: &mut Sums, q: [DVec2; 3], weight_sign: f64| {
        let (e1, e2) = (q[1] - q[0], q[2] - q[0]);
        let jac = (e1.x * e2.y - e1.y * e2.x) * 0.5 * weight_sign;
        if jac == 0.0 || !jac.is_finite() {
            return;
        }
        for &(a, b, w) in &GAUSS7 {
            let u = q[0] + e1 * a + e2 * b;
            let p = super::model::dv(surface.subs(u.x, u.y));
            let n = dvec(surface.uder(u.x, u.y).cross(surface.vder(u.x, u.y))) * sign;
            let k = w * jac;
            out.area += n.length() * k;
            out.volume += p.dot(n) / 3.0 * k;
            out.moment += p * p * n * 0.5 * k;
        }
    };
    // Directed boundary segments (as their triangle walks them) and that triangle's turn in
    // parameter space.
    let mut seg_count: HashMap<(usize, usize), usize> = HashMap::new();
    for (t, uvs) in tris.iter().zip(&exact) {
        if uvs.is_none() {
            continue;
        }
        for i in 0..3 {
            let (a, b) = (t[i].uv.unwrap_or(0), t[(i + 1) % 3].uv.unwrap_or(0));
            *seg_count.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    for (t, uvs) in tris.iter().zip(&exact) {
        match uvs {
            Some(q) => {
                let (e1, e2) = (q[1] - q[0], q[2] - q[0]);
                let turn = e1.x * e2.y - e1.y * e2.x;
                add(&mut out, *q, turn.signum());
                // Where a side of this triangle lies on the face's boundary, add the sliver
                // between that side and the exact trimming curve.
                for i in 0..3 {
                    let (ia, ib) = (t[i].uv.unwrap_or(0), t[(i + 1) % 3].uv.unwrap_or(0));
                    if seg_count.get(&(ia.min(ib), ia.max(ib))) != Some(&1) {
                        continue;
                    }
                    let (pa, pb) = (pos[t[i].pos], pos[t[(i + 1) % 3].pos]);
                    if let Some(chain) = exact_trim(surface, curves, (q[i], q[(i + 1) % 3]), (pa, pb), size) {
                        for k in 1..chain.len() - 1 {
                            add(&mut out, [chain[0], chain[k], chain[k + 1]], turn.signum());
                        }
                    }
                }
            }
            None => {
                // No parameters for this triangle: integrate the flat triangle itself.
                let p = [pos[t[0].pos], pos[t[1].pos], pos[t[2].pos]];
                let n2 = (p[1] - p[0]).cross(p[2] - p[0]);
                let n = n2 * 0.5;
                for &(a, b, w) in &GAUSS7 {
                    let x = p[0] + (p[1] - p[0]) * a + (p[2] - p[0]) * b;
                    out.area += n.length() * w;
                    out.volume += x.dot(n) / 3.0 * w;
                    out.moment += x * x * n * 0.5 * w;
                }
            }
        }
    }
    out
}

/// Points in parameter space along the face's exact trimming curve from `uv.0` to `uv.1` (the
/// ends of one boundary side of the mesh, at `p.0` and `p.1` in space), or `None` where the side
/// lies on no edge curve (or on one that runs straight in parameter space anyway).
fn exact_trim(
    surface: &Surface,
    curves: &[(Curve, (DVec3, DVec3))],
    uv: (DVec2, DVec2),
    p: (DVec3, DVec3),
    size: f64,
) -> Option<Vec<DVec2>> {
    const STEPS: usize = 32;
    let near = 1e-7 * (1.0 + size);
    let pt = |v: DVec3| Point3::new(v.x, v.y, v.z);
    for (c, (lo, hi)) in curves {
        if matches!(c, Curve::Line(_)) && matches!(surface, Surface::Plane(_)) {
            continue;
        }
        let inside = |q: DVec3| q.cmpge(*lo).all() && q.cmple(*hi).all();
        if !inside(p.0) || !inside(p.1) {
            continue;
        }
        let Some(ta) = c.search_parameter(pt(p.0), None, 30) else { continue };
        if super::model::dv(c.subs(ta)).distance(p.0) > near {
            continue;
        }
        let Some(tb) = c.search_parameter(pt(p.1), None, 30) else { continue };
        if super::model::dv(c.subs(tb)).distance(p.1) > near {
            continue;
        }
        let (r0, r1) = c.range_tuple();
        if (tb - ta).abs() > 0.5 * (r1 - r0) || ta == tb {
            continue;
        }
        let mut chain = vec![uv.0];
        for k in 1..STEPS {
            let s = k as f64 / STEPS as f64;
            let x = c.subs(ta + (tb - ta) * s);
            let hint = uv.0 + (uv.1 - uv.0) * s;
            let found = surface.search_parameter(x, Some((hint.x, hint.y)), 30)?;
            let q = DVec2::new(found.0, found.1);
            // A closed surface can answer with the same point one period over: such a chain
            // is no sliver of this side.
            let chord = uv.1 - uv.0;
            let off = q - uv.0;
            let along = off.dot(chord) / chord.length_squared().max(1e-300);
            if !(-0.25..=1.25).contains(&along) || (off - chord * along).length() > 0.5 * chord.length() {
                return None;
            }
            if super::model::dv(surface.subs(q.x, q.y)).distance(super::model::dv(x)) > near * 10.0 {
                return None;
            }
            chain.push(q);
        }
        chain.push(uv.1);
        return Some(chain);
    }
    None
}
