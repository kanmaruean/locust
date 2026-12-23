//! Surface area, volume and centre of mass of an exact solid.
//!
//! Each face is meshed in its own parameter space and its exact surface is integrated over every
//! parameter triangle with a 7-point Gauss rule: area is the integral of |dS|, volume the
//! integral of p·n/3 and the first moments the integrals of x²n_x/2 (and so on) over the
//! boundary (the divergence theorem). A boundary side of the parameter mesh is straight in the
//! surface's parameters and not along the trimming curve it stands for, so the strip between the
//! two is integrated as well. Flat faces bounded by straight edges come out exact and curved
//! ones converge quickly as the tolerance shrinks. A mesh that doesn't run along each of its
//! face's edges once is not a mesh of the face, and is made again finer.

use glam::{DVec2, DVec3};
use truck_meshalgo::prelude::PolygonMesh;
use std::collections::HashMap;

use truck_modeling::{
    BoundedCurve, Curve, EdgeID, Face, ParametricCurve, ParametricSurface, Point3, SearchParameter, Shell,
    Surface,
};

use crate::brep::{Brep, triangulate_shell_robust, vertex_bounds};
use crate::error::{CoreError, Result};

use super::model::{dv, dvec};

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

/// How far (in radians, about) a surface's parameter directions may turn from the middle of a
/// triangle to its Gauss points.
const MAX_TURN: f64 = 0.05;

/// How many times over a parameter triangle may be split in four.
const MAX_SPLITS: usize = 6;

// The 5-point Gauss-Legendre rule on 0..1: points and weights.
const GAUSS5: [(f64, f64); 5] = [
    (0.046_910_077_030_668, 0.118_463_442_528_094_5),
    (0.230_765_344_947_158_5, 0.239_314_335_249_683_2),
    (0.5, 0.284_444_444_444_444_4),
    (0.769_234_655_052_841_5, 0.239_314_335_249_683_2),
    (0.953_089_922_969_332, 0.118_463_442_528_094_5),
];

/// Finer tolerances tried, as fractions of the asked one, for a face whose mesh misses some of
/// its edges.
const FACE_TOLERANCES: [f64; 4] = [0.5, 0.2, 0.05, 0.01];

/// An edge of a face.
struct Trim {
    curve: Curve,
    /// A box around it, to find quickly the edges that a boundary side can lie on.
    bounds: (DVec3, DVec3),
    length: f64,
    /// How often the face runs along it: twice for a seam.
    uses: f64,
}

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
            let trims = trims_of(face, diag);
            let surface = face.surface();
            let (mut s, mut missed) = face_sums(&surface, &poly, mf.orientation(), &trims, diag, tol);
            for finer in FACE_TOLERANCES.map(|fraction| tol * fraction) {
                if missed <= 1e-4 * diag || finer < Brep::MIN_TESSELLATION_TOL {
                    break;
                }
                let alone = triangulate_shell_robust(&Shell::from(vec![face.clone()]), finer);
                let Some(poly) = alone[0].surface() else { continue };
                let (again, misses) = face_sums(&surface, &poly, mf.orientation(), &trims, diag, finer);
                if misses < missed {
                    (s, missed) = (again, misses);
                }
            }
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

/// The edges of `face`, each once.
fn trims_of(face: &Face, size: f64) -> Vec<Trim> {
    let mut found: Vec<(EdgeID, Trim)> = Vec::new();
    for e in face.edge_iter() {
        if let Some((_, trim)) = found.iter_mut().find(|(id, _)| *id == e.id()) {
            trim.uses += 1.0;
            continue;
        }
        let curve = e.curve();
        let pts = super::model::curve_points(&curve, 17);
        let lo = pts.iter().fold(DVec3::splat(f64::INFINITY), |a, &p| a.min(p));
        let hi = pts.iter().fold(DVec3::splat(f64::NEG_INFINITY), |a, &p| a.max(p));
        let m = DVec3::splat((hi - lo).length() * 0.05 + 1e-6 * (1.0 + size));
        let length = pts.windows(2).map(|w| w[0].distance(w[1])).sum();
        found.push((e.id(), Trim { curve, bounds: (lo - m, hi + m), length, uses: 1.0 }));
    }
    found.into_iter().map(|(_, trim)| trim).collect()
}

/// The sums over a face, and the length of its edges that the mesh's boundary misses or runs
/// along too often. Where a face is narrower than the tolerance the chords of its two sides
/// cross, and truck leaves out the corners there or fills in beyond them.
fn face_sums(
    surface: &Surface,
    poly: &PolygonMesh,
    oriented: bool,
    trims: &[Trim],
    size: f64,
    tol: f64,
) -> (Sums, f64) {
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
    let mut covered = vec![0.0; trims.len()];
    let mut seg_count: HashMap<(usize, usize), usize> = HashMap::new();
    let mut face_turn = 0.0;
    for (t, uvs) in tris.iter().zip(&exact) {
        let Some(q) = uvs else { continue };
        face_turn += turn(q);
        for i in 0..3 {
            let (a, b) = (t[i].uv.unwrap_or(0), t[(i + 1) % 3].uv.unwrap_or(0));
            *seg_count.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    for (t, uvs) in tris.iter().zip(&exact) {
        match uvs {
            Some(q) => {
                patch(surface, sign, *q, MAX_SPLITS, &mut out);
                // Where a side of this triangle lies on the face's boundary, add the sliver
                // between that side and the exact trimming curve. The side runs counter-clockwise
                // seen from outside when the triangle does; one flat in parameter space turns
                // like the rest of the face.
                let own = if turn(q) == 0.0 { face_turn } else { turn(q) };
                for i in 0..3 {
                    let j = (i + 1) % 3;
                    let (ia, ib) = (t[i].uv.unwrap_or(0), t[j].uv.unwrap_or(0));
                    if seg_count.get(&(ia.min(ib), ia.max(ib))) != Some(&1) {
                        continue;
                    }
                    let (pa, pb) = (pos[t[i].pos], pos[t[j].pos]);
                    if let Some((k, ta, tb)) = trimming_curve(trims, (pa, pb), size, tol) {
                        let curve = &trims[k].curve;
                        let (t0, t1) = curve.range_tuple();
                        covered[k] += (tb - ta).abs() / (t1 - t0);
                        // A straight edge of a plane leaves no sliver.
                        if matches!((curve, surface), (Curve::Line(_), Surface::Plane(_))) {
                            continue;
                        }
                        let s = sliver(surface, sign, (q[i], q[j]), curve, (ta, tb));
                        out.area += s.area * own.signum();
                        out.volume += s.volume * own.signum();
                        out.moment += s.moment * own.signum();
                    }
                }
            }
            None => {
                // No parameters for this triangle: integrate the flat triangle itself.
                let p = [pos[t[0].pos], pos[t[1].pos], pos[t[2].pos]];
                let n2 = (p[1] - p[0]).cross(p[2] - p[0]);
                let n = if oriented { n2 * 0.5 } else { n2 * -0.5 };
                for &(a, b, w) in &GAUSS7 {
                    let x = p[0] + (p[1] - p[0]) * a + (p[2] - p[0]) * b;
                    out.area += n.length() * w;
                    out.volume += x.dot(n) / 3.0 * w;
                    out.moment += x * x * n * 0.5 * w;
                }
            }
        }
    }
    let missed = trims.iter().zip(covered).map(|(trim, n)| (n - trim.uses).abs() * trim.length).sum();
    (out, missed)
}

/// Adds the exact surface over the parameter triangle `q`, split in four (at most `splits` times
/// over) while the surface's directions turn too far across it for the Gauss rule. The mesh has
/// such triangles where they are small in space or flat: around a cone's tip or a pole, and on a
/// flat face with polar parameters.
fn patch(surface: &Surface, sign: f64, q: [DVec2; 3], splits: usize, out: &mut Sums) {
    let jac = turn(&q).abs() * 0.5;
    if jac == 0.0 || !jac.is_finite() {
        return;
    }
    let (e1, e2) = (q[1] - q[0], q[2] - q[0]);
    let mut part = Sums::default();
    let mut first: Option<[DVec3; 2]> = None;
    for &(a, b, w) in &GAUSS7 {
        let u = q[0] + e1 * a + e2 * b;
        let (su, sv) = (dvec(surface.uder(u.x, u.y)), dvec(surface.vder(u.x, u.y)));
        let dirs = [su.normalize_or_zero(), sv.normalize_or_zero()];
        // The first point is the triangle's middle.
        let middle = *first.get_or_insert(dirs);
        if splits > 0 && (0..2).any(|i| dirs[i].distance(middle[i]) > MAX_TURN) {
            let m = [(q[0] + q[1]) * 0.5, (q[1] + q[2]) * 0.5, (q[2] + q[0]) * 0.5];
            for t in [[q[0], m[0], m[2]], [m[0], q[1], m[1]], [m[2], m[1], q[2]], m] {
                patch(surface, sign, t, splits - 1, out);
            }
            return;
        }
        let p = dv(surface.subs(u.x, u.y));
        let n = su.cross(sv) * sign;
        let k = w * jac;
        part.area += n.length() * k;
        part.volume += p.dot(n) / 3.0 * k;
        part.moment += p * p * n * 0.5 * k;
    }
    out.area += part.area;
    out.volume += part.volume;
    out.moment += part.moment;
}

/// Twice the signed area of a triangle in parameter space.
fn turn(q: &[DVec2; 3]) -> f64 {
    (q[1] - q[0]).perp_dot(q[2] - q[0])
}

/// Which edge one boundary side of the mesh follows, with its curve's parameters at the side's
/// ends `p.0` and `p.1`; `None` where the side lies on no edge.
///
/// Both ends can lie on several edges (a chord and its arc meet at both ends): the side follows
/// the curve that stays closest to it, and none that strays further than the mesh would let it.
fn trimming_curve(trims: &[Trim], p: (DVec3, DVec3), size: f64, tol: f64) -> Option<(usize, f64, f64)> {
    // Truck's search answers with a point up to 1e-6 off.
    let near = 2e-6 + 1e-7 * size;
    let side = p.1 - p.0;
    let mut best: Option<(f64, (usize, f64, f64))> = None;
    for (k, Trim { curve: c, bounds: (lo, hi), .. }) in trims.iter().enumerate() {
        let inside = |q: DVec3| q.cmpge(*lo).all() && q.cmple(*hi).all();
        if !inside(p.0) || !inside(p.1) {
            continue;
        }
        let at = |t: f64| dv(c.subs(t));
        let (r0, r1) = c.range_tuple();
        // A curve runs on past its ends: along the next edge, where a circle is split in two.
        let find = |q: DVec3| {
            c.search_parameter(Point3::new(q.x, q.y, q.z), None, 30)
                .map(|t| t.clamp(r0, r1))
                .filter(|&t| at(t).distance(q) <= near)
        };
        let (Some(ta), Some(tb)) = (find(p.0), find(p.1)) else { continue };
        // The seam of a closed curve is found at either end of its range.
        let closed = at(r0).distance(at(r1)) <= near;
        let ends = |t: f64| {
            let seam = closed && (at(t).distance(at(r0)) <= near);
            if seam { vec![r0, r1] } else { vec![t] }
        };
        for &a in &ends(ta) {
            for &b in &ends(tb) {
                if a == b {
                    continue;
                }
                let stray = [0.25, 0.5, 0.75]
                    .map(|s| {
                        let off = at(a + (b - a) * s) - p.0;
                        let along = off.dot(side) / side.length_squared().max(1e-300);
                        (off - side * along.clamp(0.0, 1.0)).length()
                    })
                    .into_iter()
                    .fold(0.0, f64::max);
                if stray <= 4.0 * tol + near && best.is_none_or(|(least, _)| stray < least) {
                    best = Some((stray, (k, a, b)));
                }
            }
        }
    }
    best.map(|(_, found)| found)
}

/// The part of the face between a boundary side of the mesh, straight in parameter space from
/// `uv.0` to `uv.1`, and the trimming curve over `t.0..t.1`; positive where the curve runs to the
/// right of the side seen from outside.
///
/// The side is not straight in space unless the surface's parameters are: a straight cut across
/// a revolved ring's flat end, meshed in one piece, bows in the end's radius and angle. The
/// sliver is integrated as the ruled strip between the two curves, which lies on a flat face
/// however its surface is parameterized and even across a pole, and on a curved one strays from
/// it by the square of the sliver's own small width.
fn sliver(surface: &Surface, sign: f64, uv: (DVec2, DVec2), c: &Curve, t: (f64, f64)) -> Sums {
    const PANELS: usize = 4;
    let mut out = Sums::default();
    let step = uv.1 - uv.0;
    for panel in 0..PANELS {
        for (x, wx) in GAUSS5 {
            let s = (panel as f64 + x) / PANELS as f64;
            let q = uv.0 + step * s;
            let (su, sv) = (dvec(surface.uder(q.x, q.y)), dvec(surface.vder(q.x, q.y)));
            let (a, a_s) = (dv(surface.subs(q.x, q.y)), su * step.x + sv * step.y);
            let x = t.0 + (t.1 - t.0) * s;
            let (b, b_s) = (dv(c.subs(x)), dvec(c.der(x)) * (t.1 - t.0));
            let outward = (su.cross(sv) * sign).normalize_or_zero();
            for w in [0.5 - 0.5 / 3f64.sqrt(), 0.5 + 0.5 / 3f64.sqrt()] {
                let p = a.lerp(b, w);
                let n = (b - a).cross(a_s.lerp(b_s, w)) * sign;
                if !n.is_finite() {
                    continue;
                }
                let k = wx / PANELS as f64 * 0.5;
                out.area += n.dot(outward) * k;
                out.volume += p.dot(n) / 3.0 * k;
                out.moment += p * p * n * 0.5 * k;
            }
        }
    }
    out
}
