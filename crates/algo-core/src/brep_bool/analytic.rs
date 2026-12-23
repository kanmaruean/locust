use std::f64::consts::{PI, TAU};

use glam::DVec3;
use truck_modeling::{
    BSplineCurve, BoundedCurve, Curve, KnotVec, Line, MetricSpace, NurbsCurve, ParametricCurve,
    ParametricSurface, ParametricSurface3D, Point2, Point3, PolylineCurve, Surface, TOLERANCE,
    Tolerance, Vector3, Vector4,
};

#[derive(Clone, Copy, Debug)]
pub(crate) enum AnalyticSurface {
    Plane {
        origin: DVec3,
        normal: DVec3,
    },
    Cylinder {
        origin: DVec3,
        axis: DVec3,
        radius: f64,
        outward: bool,
    },
    Sphere {
        center: DVec3,
        radius: f64,
        outward: bool,
    },
    /// A circular cone: the points whose offset `d` from `apex` has `d·axis = h > 0` and lies
    /// `h * tan(half_angle)` from the axis. Only the nappe that opens along `axis` is meant.
    Cone {
        apex: DVec3,
        axis: DVec3,
        half_angle: f64,
        outward: bool,
    },
}

impl AnalyticSurface {
    /// Unsigned distance from `point` to the full analytic surface (free of patch-domain poles).
    pub(crate) fn distance_to_point(self, point: Point3) -> f64 {
        let p = to_dvec3(point);
        match self {
            Self::Plane { origin, normal } => (p - origin).dot(normal).abs(),
            Self::Sphere { center, radius, .. } => (p.distance(center) - radius).abs(),
            Self::Cylinder {
                origin,
                axis,
                radius,
                ..
            } => {
                let d = p - origin;
                ((d - axis * d.dot(axis)).length() - radius).abs()
            }
            Self::Cone {
                apex,
                axis,
                half_angle,
                ..
            } => {
                let d = p - apex;
                let h = d.dot(axis);
                if h < 0.0 {
                    d.length()
                } else {
                    let dist = (d - axis * h).length();
                    let (sin, cos) = half_angle.sin_cos();
                    (dist * cos - h * sin).abs()
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum AnalyticCurve {
    Line {
        origin: DVec3,
        dir: DVec3,
    },
    Conic {
        center: DVec3,
        u_axis: DVec3,
        v_axis: DVec3,
    },
}

#[inline]
fn to_dvec3(p: Point3) -> DVec3 {
    DVec3::new(p.x, p.y, p.z)
}

#[inline]
fn to_dvec3_vec(v: Vector3) -> DVec3 {
    DVec3::new(v.x, v.y, v.z)
}

#[inline]
fn to_pt3(v: DVec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

impl AnalyticCurve {
    pub(crate) fn point_at(self, t: f64) -> DVec3 {
        match self {
            Self::Line { origin, dir } => origin + dir * t,
            Self::Conic {
                center,
                u_axis,
                v_axis,
            } => center + u_axis * t.cos() + v_axis * t.sin(),
        }
    }

    pub(crate) fn closest_param(self, p: DVec3) -> f64 {
        match self {
            Self::Line { origin, dir } => (p - origin).dot(dir),
            Self::Conic {
                center,
                u_axis,
                v_axis,
            } => {
                let q = p - center;
                let a2 = u_axis.length_squared();
                let b2 = v_axis.length_squared();
                let a = a2.sqrt();
                let b = b2.sqrt();
                if a <= 1e-12 || b <= 1e-12 {
                    return 0.0;
                }
                let u_unit = u_axis / a;
                let v_unit = v_axis / b;
                let x = q.dot(u_unit) / a;
                let y = q.dot(v_unit) / b;
                let mut theta = y.atan2(x);
                if (a - b).abs() <= 1e-12 * a.max(b) && u_unit.dot(v_unit).abs() <= 1e-12 {
                    return theta;
                }
                let scale2 = a2 + b2;
                for _ in 0..4 {
                    let (s, c) = theta.sin_cos();
                    let offset = u_axis * c + v_axis * s;
                    let d = offset - q;
                    let dp = -u_axis * s + v_axis * c;
                    let d2p = -offset;
                    let g = d.dot(dp);
                    let gp = dp.dot(dp) + d.dot(d2p);
                    if gp > 1e-18 * scale2 {
                        let step = (g / gp).clamp(-0.5, 0.5);
                        theta -= step;
                        if step.abs() <= 1e-14 {
                            break;
                        }
                    } else {
                        break;
                    }
                }
                theta
            }
        }
    }

    pub(crate) fn closest_point(self, p: DVec3) -> DVec3 {
        self.point_at(self.closest_param(p))
    }

    pub(crate) fn distance_to_point(self, p: DVec3) -> f64 {
        self.closest_point(p).distance(p)
    }
}

fn sample_surface_grid(
    surface: &Surface,
    urange: (f64, f64),
    vrange: (f64, f64),
    u_bounds: (f64, f64),
    v_bounds: (f64, f64),
    nu: usize,
    nv: usize,
) -> Option<Vec<(DVec3, DVec3)>> {
    if nu < 2 || nv < 2 {
        return None;
    }
    let mut out = Vec::with_capacity(nu * nv);
    let du = urange.1 - urange.0;
    let dv = vrange.1 - vrange.0;
    for iu in 0..nu {
        let su = u_bounds.0 + (u_bounds.1 - u_bounds.0) * (iu as f64 / (nu - 1) as f64);
        let u = urange.0 + du * su;
        for iv in 0..nv {
            let sv = v_bounds.0 + (v_bounds.1 - v_bounds.0) * (iv as f64 / (nv - 1) as f64);
            let v = vrange.0 + dv * sv;
            let p = to_dvec3(surface.subs(u, v));
            let raw_n = to_dvec3_vec(surface.normal(u, v));
            if !p.is_finite() || !raw_n.is_finite() {
                return None;
            }
            let n = raw_n.try_normalize()?;
            out.push((p, n));
        }
    }
    Some(out)
}

fn samples_centroid_and_scale(samples: &[(DVec3, DVec3)]) -> Option<(DVec3, f64)> {
    if samples.is_empty() {
        return None;
    }
    let sum = samples.iter().fold(DVec3::ZERO, |acc, &(p, _)| acc + p);
    let centroid = sum / samples.len() as f64;
    let scale = samples
        .iter()
        .map(|&(p, _)| (p - centroid).length())
        .fold(0.0, f64::max);
    (centroid.is_finite() && scale.is_finite() && scale > 1e-12).then_some((centroid, scale))
}

fn symmetric_eigen_3x3(mut m: [[f64; 3]; 3]) -> [(f64, DVec3); 3] {
    let mut vecs = [DVec3::X, DVec3::Y, DVec3::Z];
    let diag_sum = m[0][0].abs() + m[1][1].abs() + m[2][2].abs();
    let eps = 1e-16 * diag_sum.max(1e-30);
    for _ in 0..32 {
        let mut converged = true;
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            let g = m[p][q];
            if g.abs() <= eps {
                continue;
            }
            converged = false;
            let diff = m[q][q] - m[p][p];
            let tau = diff / (2.0 * g);
            let t = if tau >= 0.0 {
                1.0 / (tau + (1.0 + tau * tau).sqrt())
            } else {
                -1.0 / (-tau + (1.0 + tau * tau).sqrt())
            };
            let c = 1.0 / (1.0 + t * t).sqrt();
            let s = t * c;
            let mpp = c * c * m[p][p] - 2.0 * c * s * g + s * s * m[q][q];
            let mqq = s * s * m[p][p] + 2.0 * c * s * g + c * c * m[q][q];
            m[p][p] = mpp;
            m[q][q] = mqq;
            m[p][q] = 0.0;
            m[q][p] = 0.0;
            for r in 0..3 {
                if r != p && r != q {
                    let mrp = c * m[r][p] - s * m[r][q];
                    let mrq = s * m[r][p] + c * m[r][q];
                    m[r][p] = mrp;
                    m[p][r] = mrp;
                    m[r][q] = mrq;
                    m[q][r] = mrq;
                }
            }
            let vp = vecs[p] * c - vecs[q] * s;
            let vq = vecs[p] * s + vecs[q] * c;
            vecs[p] = vp;
            vecs[q] = vq;
        }
        if converged {
            break;
        }
    }
    let mut pairs = [(m[0][0], vecs[0]), (m[1][1], vecs[1]), (m[2][2], vecs[2])];
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    pairs
}

fn fit_plane(samples: &[(DVec3, DVec3)], centroid: DVec3) -> Option<AnalyticSurface> {
    let n0 = samples.first()?.1;
    let mut sum_n = DVec3::ZERO;
    for &(_, n) in samples {
        if n.dot(n0) < 1.0 - 1e-4 {
            return None;
        }
        sum_n += n;
    }
    let normal = sum_n.try_normalize()?;
    Some(AnalyticSurface::Plane {
        origin: centroid,
        normal,
    })
}

fn fit_sphere(samples: &[(DVec3, DVec3)], centroid: DVec3, scale: f64) -> Option<AnalyticSurface> {
    let mut a = [[0.0_f64; 3]; 3];
    let mut b = DVec3::ZERO;
    for &(p, n) in samples {
        let q = p - centroid;
        let q_perp = q - n * q.dot(n);
        b += q_perp;
        let narr = [n.x, n.y, n.z];
        for i in 0..3 {
            for j in 0..3 {
                let id = if i == j { 1.0 } else { 0.0 };
                a[i][j] += id - narr[i] * narr[j];
            }
        }
    }
    let eig = symmetric_eigen_3x3(a);
    let max_ev = eig[2].0;
    if !max_ev.is_finite() || max_ev <= 1e-12 || eig[0].0 <= 1e-6 * max_ev {
        return None;
    }
    let mut delta_c = DVec3::ZERO;
    for &(ev, vec) in &eig {
        let v = vec.try_normalize()?;
        delta_c += v * (v.dot(b) / ev);
    }
    let center = centroid + delta_c;
    if !center.is_finite() {
        return None;
    }
    let mut r_sum = 0.0;
    let mut sign_sum = 0.0;
    for &(p, n) in samples {
        let d = p - center;
        let r = d.length();
        r_sum += r;
        sign_sum += d.dot(n);
    }
    let radius = r_sum / samples.len() as f64;
    if !radius.is_finite() || radius <= 1e-9 * scale {
        return None;
    }
    Some(AnalyticSurface::Sphere {
        center,
        radius,
        outward: sign_sum >= 0.0,
    })
}

fn fit_cylinder(
    samples: &[(DVec3, DVec3)],
    centroid: DVec3,
    scale: f64,
) -> Option<AnalyticSurface> {
    let mut m = [[0.0_f64; 3]; 3];
    for &(_, n) in samples {
        let narr = [n.x, n.y, n.z];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += narr[i] * narr[j];
            }
        }
    }
    let eig = symmetric_eigen_3x3(m);
    let max_ev = eig[2].0;
    if !max_ev.is_finite()
        || max_ev <= 1e-12
        || eig[0].0 > 1e-6 * max_ev
        || eig[1].0 <= 1e-5 * max_ev
    {
        return None;
    }
    let axis = eig[0].1.try_normalize()?;
    let e1 = eig[1].1.try_normalize()?;
    let e2 = axis.cross(e1).try_normalize()?;

    let mut h00 = 0.0;
    let mut h01 = 0.0;
    let mut h11 = 0.0;
    let mut bx = 0.0;
    let mut by = 0.0;
    for &(p, n) in samples {
        let n_perp = n - axis * n.dot(axis);
        let n2 = n_perp.try_normalize()?;
        let nx = n2.dot(e1);
        let ny = n2.dot(e2);
        let q = p - centroid;
        let x = q.dot(e1);
        let y = q.dot(e2);
        let tx = ny;
        let ty = -nx;
        let proj = x * tx + y * ty;
        h00 += tx * tx;
        h01 += tx * ty;
        h11 += ty * ty;
        bx += tx * proj;
        by += ty * proj;
    }
    let det = h00 * h11 - h01 * h01;
    let trace = h00 + h11;
    if !det.is_finite() || det <= 1e-10 * trace * trace {
        return None;
    }
    let cx = (h11 * bx - h01 * by) / det;
    let cy = (h00 * by - h01 * bx) / det;
    let origin = centroid + e1 * cx + e2 * cy;
    if !origin.is_finite() {
        return None;
    }

    let mut r_sum = 0.0;
    let mut sign_sum = 0.0;
    for &(p, n) in samples {
        let d = p - origin;
        let radial = d - axis * d.dot(axis);
        r_sum += radial.length();
        sign_sum += radial.dot(n);
    }
    let radius = r_sum / samples.len() as f64;
    if !radius.is_finite() || radius <= 1e-9 * scale {
        return None;
    }
    Some(AnalyticSurface::Cylinder {
        origin,
        axis,
        radius,
        outward: sign_sum >= 0.0,
    })
}

/// Fits a circular cone. Every normal of a cone makes the same angle with its axis, so the
/// normals lie on a circle of the unit sphere whose centre direction is the axis; and every
/// tangent plane passes through the apex, which pins the apex down by least squares.
fn fit_cone(samples: &[(DVec3, DVec3)], scale: f64) -> Option<AnalyticSurface> {
    let count = samples.len() as f64;
    let mean_n = samples.iter().fold(DVec3::ZERO, |acc, &(_, n)| acc + n) / count;
    let mut cov = [[0.0_f64; 3]; 3];
    let mut nn = [[0.0_f64; 3]; 3];
    let mut rhs = DVec3::ZERO;
    for &(p, n) in samples {
        let c = n - mean_n;
        let carr = [c.x, c.y, c.z];
        let narr = [n.x, n.y, n.z];
        for i in 0..3 {
            for j in 0..3 {
                cov[i][j] += carr[i] * carr[j];
                nn[i][j] += narr[i] * narr[j];
            }
        }
        rhs += n * n.dot(p);
    }
    let eig = symmetric_eigen_3x3(cov);
    let max_ev = eig[2].0;
    if !max_ev.is_finite() || max_ev <= 1e-12 || eig[0].0 > 1e-8 * max_ev {
        return None;
    }
    let mut axis = eig[0].1.try_normalize()?;
    // The normals' common component along the axis is minus the sine of the half-angle; none
    // means a cylinder and all of it a plane, which the other fits handle.
    let along = mean_n.dot(axis);
    if !along.is_finite() || along.abs() <= 1e-6 || along.abs() >= 1.0 - 1e-6 {
        return None;
    }
    let nn_eig = symmetric_eigen_3x3(nn);
    if !nn_eig[2].0.is_finite() || nn_eig[0].0 <= 1e-10 * nn_eig[2].0 {
        return None;
    }
    let mut apex = DVec3::ZERO;
    for &(ev, vec) in &nn_eig {
        let v = vec.try_normalize()?;
        apex += v * (v.dot(rhs) / ev);
    }
    if !apex.is_finite() {
        return None;
    }
    let mean_h = samples
        .iter()
        .map(|&(p, _)| (p - apex).dot(axis))
        .sum::<f64>()
        / count;
    if !mean_h.is_finite() || mean_h.abs() <= 1e-9 * scale {
        return None;
    }
    if mean_h < 0.0 {
        axis = -axis;
    }
    let mut angle_sum = 0.0;
    let mut sign_sum = 0.0;
    for &(p, n) in samples {
        let d = p - apex;
        let h = d.dot(axis);
        let radial = d - axis * h;
        angle_sum += radial.length().atan2(h);
        sign_sum += radial.dot(n);
    }
    let half_angle = angle_sum / count;
    if !half_angle.is_finite() || half_angle <= 1e-6 || half_angle >= 0.5 * PI - 1e-6 {
        return None;
    }
    Some(AnalyticSurface::Cone {
        apex,
        axis,
        half_angle,
        outward: sign_sum >= 0.0,
    })
}

fn verify_analytic_surface(cand: AnalyticSurface, samples: &[(DVec3, DVec3)], scale: f64) -> bool {
    let pos_tol = 1e-6 * scale;
    for &(p, n) in samples {
        let (pos_err, expected_n) = match cand {
            AnalyticSurface::Plane { origin, normal } => ((p - origin).dot(normal).abs(), normal),
            AnalyticSurface::Sphere {
                center,
                radius,
                outward,
            } => {
                let d = p - center;
                let dist = d.length();
                if dist <= 1e-12 * scale {
                    return false;
                }
                let dir = d / dist;
                ((dist - radius).abs(), if outward { dir } else { -dir })
            }
            AnalyticSurface::Cylinder {
                origin,
                axis,
                radius,
                outward,
            } => {
                let d = p - origin;
                let radial = d - axis * d.dot(axis);
                let dist = radial.length();
                if dist <= 1e-12 * scale {
                    return false;
                }
                let dir = radial / dist;
                ((dist - radius).abs(), if outward { dir } else { -dir })
            }
            AnalyticSurface::Cone {
                apex,
                axis,
                half_angle,
                outward,
            } => {
                let d = p - apex;
                let h = d.dot(axis);
                let radial = d - axis * h;
                let dist = radial.length();
                if h <= 1e-12 * scale || dist <= 1e-12 * scale {
                    return false;
                }
                let (sin, cos) = half_angle.sin_cos();
                let dir = radial / dist * cos - axis * sin;
                (
                    (dist * cos - h * sin).abs(),
                    if outward { dir } else { -dir },
                )
            }
        };
        if !pos_err.is_finite()
            || !expected_n.is_finite()
            || pos_err > pos_tol
            || n.dot(expected_n) < 1.0 - 1e-6
        {
            return false;
        }
    }
    true
}

#[cfg(test)]
thread_local! {
    /// How many surfaces this thread has recognized: what a search costs, whatever the machine.
    pub(crate) static RECOGNIZED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

pub(crate) fn recognize_surface(surface: &Surface) -> Option<AnalyticSurface> {
    #[cfg(test)]
    RECOGNIZED.with(|n| n.set(n.get() + 1));
    if let Surface::Plane(plane) = surface {
        let origin = to_dvec3(plane.origin());
        let normal = to_dvec3_vec(plane.normal()).try_normalize()?;
        return origin
            .is_finite()
            .then_some(AnalyticSurface::Plane { origin, normal });
    }
    let (Some(urange), Some(vrange)) = surface.try_range_tuple() else {
        return None;
    };
    if !urange.0.is_finite()
        || !urange.1.is_finite()
        || !vrange.0.is_finite()
        || !vrange.1.is_finite()
        || urange.1 <= urange.0
        || vrange.1 <= vrange.0
    {
        return None;
    }

    let is_revolved = matches!(surface, Surface::RevolutedCurve(_));
    let (fit_u, fit_v, ver_u, ver_v) = if is_revolved {
        ((0.10, 0.90), (0.05, 0.95), (0.06, 0.92), (0.03, 0.96))
    } else {
        ((0.10, 0.90), (0.10, 0.90), (0.06, 0.92), (0.06, 0.92))
    };

    let fit_samples = sample_surface_grid(surface, urange, vrange, fit_u, fit_v, 5, 5)?;
    let (centroid, fit_scale) = samples_centroid_and_scale(&fit_samples)?;
    let verify_samples = sample_surface_grid(surface, urange, vrange, ver_u, ver_v, 7, 7)?;
    let (_, verify_scale) = samples_centroid_and_scale(&verify_samples)?;
    let scale = fit_scale.max(verify_scale);

    [
        fit_plane(&fit_samples, centroid),
        fit_sphere(&fit_samples, centroid, fit_scale),
        fit_cylinder(&fit_samples, centroid, fit_scale),
        fit_cone(&fit_samples, fit_scale),
    ]
    .into_iter()
    .flatten()
    .find(|&cand| verify_analytic_surface(cand, &verify_samples, scale))
}

fn ssi_plane_plane(o0: DVec3, n0: DVec3, o1: DVec3, n1: DVec3) -> Vec<AnalyticCurve> {
    let cross = n0.cross(n1);
    let mag2 = cross.length_squared();
    if !mag2.is_finite() || mag2 <= 1e-16 {
        return Vec::new();
    }
    let dir = cross / mag2.sqrt();
    let mid = (o0 + o1) * 0.5;
    let rhs0 = (o0 - mid).dot(n0);
    let rhs1 = (o1 - mid).dot(n1);
    let c = n0.dot(n1);
    let alpha = (rhs0 - c * rhs1) / mag2;
    let beta = (rhs1 - c * rhs0) / mag2;
    let origin = mid + n0 * alpha + n1 * beta;
    if origin.is_finite() {
        vec![AnalyticCurve::Line { origin, dir }]
    } else {
        Vec::new()
    }
}

fn ssi_plane_sphere(po: DVec3, pn: DVec3, sc: DVec3, sr: f64) -> Vec<AnalyticCurve> {
    let signed_dist = (po - sc).dot(pn);
    let abs_dist = signed_dist.abs();
    if abs_dist >= sr - 1e-9 {
        return Vec::new();
    }
    let circ_r2 = sr * sr - signed_dist * signed_dist;
    if circ_r2 <= 1e-18 {
        return Vec::new();
    }
    let circ_r = circ_r2.sqrt();
    let center = sc + pn * signed_dist;
    let e1 = pn.any_orthonormal_vector();
    let e2 = pn.cross(e1);
    vec![AnalyticCurve::Conic {
        center,
        u_axis: e1 * circ_r,
        v_axis: e2 * circ_r,
    }]
}

fn ssi_sphere_sphere(c0: DVec3, r0: f64, c1: DVec3, r1: f64) -> Vec<AnalyticCurve> {
    let diff = c1 - c0;
    let d = diff.length();
    if !d.is_finite() || d <= 1e-12 {
        return Vec::new();
    }
    if d <= (r0 - r1).abs() + 1e-9 || d >= r0 + r1 - 1e-9 {
        return Vec::new();
    }
    let x = (d * d + r0 * r0 - r1 * r1) / (2.0 * d);
    let h2 = r0 * r0 - x * x;
    if h2 <= 1e-18 {
        return Vec::new();
    }
    let circ_r = h2.sqrt();
    let n = diff / d;
    let center = c0 + n * x;
    let e1 = n.any_orthonormal_vector();
    let e2 = n.cross(e1);
    vec![AnalyticCurve::Conic {
        center,
        u_axis: e1 * circ_r,
        v_axis: e2 * circ_r,
    }]
}

fn ssi_plane_cylinder(po: DVec3, pn: DVec3, co: DVec3, axis: DVec3, r: f64) -> Vec<AnalyticCurve> {
    let cos_alpha = axis.dot(pn);
    if cos_alpha.abs() <= 1e-8 {
        let s = (po - co).dot(pn);
        if s.abs() >= r - 1e-9 {
            return Vec::new();
        }
        let h2 = r * r - s * s;
        if h2 <= 1e-18 {
            return Vec::new();
        }
        let Some(side) = axis.cross(pn).try_normalize() else {
            return Vec::new();
        };
        let h = h2.sqrt();
        let base = co + pn * s;
        return vec![
            AnalyticCurve::Line {
                origin: base + side * h,
                dir: axis,
            },
            AnalyticCurve::Line {
                origin: base - side * h,
                dir: axis,
            },
        ];
    }

    let t_hit = (po - co).dot(pn) / cos_alpha;
    let c_hit = co + axis * t_hit;
    if !c_hit.is_finite() {
        return Vec::new();
    }
    let cross = axis.cross(pn);
    if cross.length_squared() <= 1e-24 {
        let e1 = axis.any_orthonormal_vector();
        let e2 = axis.cross(e1);
        return vec![AnalyticCurve::Conic {
            center: c_hit,
            u_axis: e1 * r,
            v_axis: e2 * r,
        }];
    }
    let e1 = cross.normalize();
    let e2_in_plane = pn.cross(e1) / cos_alpha;
    if !e2_in_plane.is_finite() {
        return Vec::new();
    }
    vec![AnalyticCurve::Conic {
        center: c_hit,
        u_axis: e1 * r,
        v_axis: e2_in_plane * r,
    }]
}

fn ssi_cylinder_sphere(
    co: DVec3,
    axis: DVec3,
    r_cyl: f64,
    sc: DVec3,
    r_sph: f64,
) -> Vec<AnalyticCurve> {
    let delta = sc - co;
    let axial = delta.dot(axis);
    let perp = delta - axis * axial;
    if perp.length() > 1e-7 * r_sph || r_cyl >= r_sph - 1e-9 {
        return Vec::new();
    }
    let h2 = r_sph * r_sph - r_cyl * r_cyl;
    if h2 <= 1e-18 {
        return Vec::new();
    }
    let h = h2.sqrt();
    let c_axis = co + axis * axial;
    let e1 = axis.any_orthonormal_vector();
    let e2 = axis.cross(e1);
    vec![
        AnalyticCurve::Conic {
            center: c_axis + axis * h,
            u_axis: e1 * r_cyl,
            v_axis: e2 * r_cyl,
        },
        AnalyticCurve::Conic {
            center: c_axis - axis * h,
            u_axis: e1 * r_cyl,
            v_axis: e2 * r_cyl,
        },
    ]
}

/// The two ellipses where two cylinders of the same radius meet when their axes cross.
///
/// A point on both cylinders is as far from one axis as from the other, so its offset `d` from
/// the crossing point has `(d·a0)² = (d·a1)²`: it lies in the plane through the crossing with
/// normal `a0 - a1` or the one with normal `a0 + a1`. Each plane cuts the first cylinder in an
/// ellipse, and that ellipse lies on the second cylinder too. Pipes of one radius that meet at
/// a node give exactly this pair, and writing it as two conics keeps the edge exact and small
/// in a STEP file, where a fitted curve needs dozens of control points or more.
///
/// Cylinders of different radii, or whose axes are parallel or pass each other by, meet in a
/// quartic curve that is no conic, so they give no candidates here.
fn ssi_cylinder_cylinder(
    o0: DVec3,
    a0: DVec3,
    r0: f64,
    o1: DVec3,
    a1: DVec3,
    r1: f64,
) -> Vec<AnalyticCurve> {
    if !r0.is_finite() || !r1.is_finite() {
        return Vec::new();
    }
    let r = 0.5 * (r0 + r1);
    if !r.is_finite() || r <= 0.0 || (r0 - r1).abs() > 1e-7 * r {
        return Vec::new();
    }
    let (Some(a0), Some(a1)) = (a0.try_normalize(), a1.try_normalize()) else {
        return Vec::new();
    };
    let cross = a0.cross(a1);
    let sin2 = cross.length_squared();
    if !sin2.is_finite() || sin2 <= 1e-12 {
        return Vec::new();
    }
    // The axes must cross: their closest points have to coincide.
    let w = o0 - o1;
    let b = a0.dot(a1);
    let (d0, d1) = (a0.dot(w), a1.dot(w));
    let t0 = (b * d1 - d0) / sin2;
    let t1 = (d1 - b * d0) / sin2;
    let p0 = o0 + a0 * t0;
    let p1 = o1 + a1 * t1;
    if !p0.is_finite() || !p1.is_finite() || p0.distance(p1) > 1e-7 * r {
        return Vec::new();
    }
    let crossing = (p0 + p1) * 0.5;
    [a0 - a1, a0 + a1]
        .into_iter()
        .filter_map(|n| n.try_normalize())
        .flat_map(|n| ssi_plane_cylinder(crossing, n, crossing, a0, r))
        .filter(|c| matches!(c, AnalyticCurve::Conic { .. }))
        .collect()
}

/// Where a plane meets a cone: an ellipse (a circle when the plane is square to the axis) when
/// the plane cuts every generator, or the two generators in the plane when it passes through
/// the apex. Parabolas and hyperbolas are no closed conic here and give no candidates.
fn ssi_plane_cone(
    po: DVec3,
    pn: DVec3,
    apex: DVec3,
    axis: DVec3,
    half_angle: f64,
) -> Vec<AnalyticCurve> {
    let (Some(n), Some(a)) = (pn.try_normalize(), axis.try_normalize()) else {
        return Vec::new();
    };
    let k = half_angle.cos().powi(2);
    let e1 = a
        .cross(n)
        .try_normalize()
        .unwrap_or_else(|| a.any_orthonormal_vector());
    let e2 = n.cross(e1);
    let s = e2.dot(a);
    let offset = (po - apex).dot(n);
    let a_n = a.dot(n);
    let scale = (po - apex).length().max(1.0);
    if offset.abs() <= 1e-9 * scale {
        // The plane holds the apex: the generators in it, if any.
        if s * s <= k + 1e-12 {
            return Vec::new();
        }
        let sin_phi = k.sqrt() / s;
        let cos_phi = (1.0 - sin_phi * sin_phi).max(0.0).sqrt();
        return [cos_phi, -cos_phi]
            .into_iter()
            .filter_map(|c| (e1 * c + e2 * sin_phi).try_normalize())
            .map(|dir| AnalyticCurve::Line { origin: apex, dir })
            .collect();
    }
    if a_n * a_n <= (1.0 - k) + 1e-9 {
        return Vec::new();
    }
    // Where the plane crosses the axis, as a distance along it from the apex.
    let t = offset / a_n;
    let big_a = k - s * s;
    let y0 = -t * s * (k - 1.0) / big_a;
    let r = (t * s * (k - 1.0)).powi(2) / big_a + (1.0 - k) * t * t;
    if !r.is_finite() || r <= 1e-18 * scale * scale {
        return Vec::new();
    }
    let center = apex + a * t + e2 * y0;
    if (center - apex).dot(a) <= 0.0 || !center.is_finite() {
        return Vec::new();
    }
    vec![AnalyticCurve::Conic {
        center,
        u_axis: e1 * (r / k).sqrt(),
        v_axis: e2 * (r / big_a).sqrt(),
    }]
}

/// The circle a cone has at height `h` along its axis from the apex.
fn cone_circle(apex: DVec3, axis: DVec3, half_angle: f64, h: f64) -> Option<AnalyticCurve> {
    if !h.is_finite() || h <= 0.0 {
        return None;
    }
    let radius = h * half_angle.tan();
    let e1 = axis.any_orthonormal_vector();
    let e2 = axis.cross(e1);
    Some(AnalyticCurve::Conic {
        center: apex + axis * h,
        u_axis: e1 * radius,
        v_axis: e2 * radius,
    })
}

/// How far `point` lies from the line through `origin` along unit `axis`.
fn off_axis(point: DVec3, origin: DVec3, axis: DVec3) -> f64 {
    let d = point - origin;
    (d - axis * d.dot(axis)).length()
}

/// The circle where a cone meets a cylinder around the same axis.
fn ssi_cylinder_cone(
    co: DVec3,
    c_axis: DVec3,
    r: f64,
    apex: DVec3,
    axis: DVec3,
    half_angle: f64,
) -> Vec<AnalyticCurve> {
    if c_axis.cross(axis).length() > 1e-9 || off_axis(apex, co, axis) > 1e-7 * r.max(1.0) {
        return Vec::new();
    }
    cone_circle(apex, axis, half_angle, r / half_angle.tan())
        .into_iter()
        .collect()
}

/// The circles where a cone meets a sphere centred on its axis.
fn ssi_sphere_cone(
    sc: DVec3,
    sr: f64,
    apex: DVec3,
    axis: DVec3,
    half_angle: f64,
) -> Vec<AnalyticCurve> {
    if off_axis(sc, apex, axis) > 1e-7 * sr.max(1.0) {
        return Vec::new();
    }
    // A point at height h on the cone is h·tan from the axis, so it is on the sphere where
    // (h - hc)² + h²·tan² = r².
    let hc = (sc - apex).dot(axis);
    let q = 1.0 + half_angle.tan().powi(2);
    let disc = hc * hc - q * (hc * hc - sr * sr);
    if !disc.is_finite() || disc <= 1e-18 * sr * sr {
        return Vec::new();
    }
    let root = disc.sqrt();
    [(hc - root) / q, (hc + root) / q]
        .into_iter()
        .filter_map(|h| cone_circle(apex, axis, half_angle, h))
        .collect()
}

/// The circle where two cones around the same axis meet.
fn ssi_cone_cone(
    apex0: DVec3,
    axis0: DVec3,
    half0: f64,
    apex1: DVec3,
    axis1: DVec3,
    half1: f64,
) -> Vec<AnalyticCurve> {
    let sigma = axis0.dot(axis1);
    let scale = (apex1 - apex0).length().max(1.0);
    if (sigma.abs() - 1.0).abs() > 1e-9 || off_axis(apex1, apex0, axis0) > 1e-7 * scale {
        return Vec::new();
    }
    let sigma = sigma.signum();
    let (t0, t1) = (half0.tan(), half1.tan());
    let delta = (apex1 - apex0).dot(axis0);
    // At height z on the first cone, the second is at height σ(z - δ): the radii agree where
    // z·t0 = σ(z - δ)·t1.
    let denom = t0 - sigma * t1;
    if denom.abs() <= 1e-12 {
        return Vec::new();
    }
    let z = -sigma * delta * t1 / denom;
    if sigma * (z - delta) <= 0.0 {
        return Vec::new();
    }
    cone_circle(apex0, axis0, half0, z).into_iter().collect()
}

/// How two analytic surfaces meet when they neither miss nor cross.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SurfaceContact {
    /// The same surface: same sphere, same cylinder, same cone.
    Coincident,
    /// They touch without crossing, along a curve (a cylinder and a sphere of its radius
    /// centered on its axis, parallel cylinders side by side, a plane on a cylinder) or at a
    /// point (nested or touching spheres, a plane on a sphere).
    Tangent,
}

/// Whether two analytic surfaces are the same surface or only touch.
///
/// Neither divides the other where they meet: coincident surfaces share a whole region, and
/// tangent ones stay on one side of each other. The mesh of one then grazes the mesh of the
/// other, so an intersection traced from the meshes there is noise. Planes are left out: two
/// planes are coplanar or cross, and coplanar faces have their own overlay.
pub(crate) fn surface_contact(a: AnalyticSurface, b: AnalyticSurface) -> Option<SurfaceContact> {
    use AnalyticSurface::*;
    const PARALLEL: f64 = 1e-9;
    let near = |x: f64, y: f64, scale: f64| (x - y).abs() <= 1e-7 * scale.max(1e-9);
    let off_axis = |p: DVec3, o: DVec3, axis: DVec3| {
        let d = p - o;
        (d - axis * d.dot(axis)).length()
    };
    match (a, b) {
        (Plane { .. }, Plane { .. }) => None,
        (Plane { origin, normal }, Sphere { center, radius, .. })
        | (Sphere { center, radius, .. }, Plane { origin, normal }) => {
            near((center - origin).dot(normal).abs(), radius, radius)
                .then_some(SurfaceContact::Tangent)
        }
        (
            Plane { origin, normal },
            Cylinder {
                origin: co,
                axis,
                radius,
                ..
            },
        )
        | (
            Cylinder {
                origin: co,
                axis,
                radius,
                ..
            },
            Plane { origin, normal },
        ) => (axis.dot(normal).abs() <= PARALLEL
            && near((co - origin).dot(normal).abs(), radius, radius))
        .then_some(SurfaceContact::Tangent),
        (
            Sphere {
                center: c0,
                radius: r0,
                ..
            },
            Sphere {
                center: c1,
                radius: r1,
                ..
            },
        ) => {
            let scale = r0 + r1;
            let d = c0.distance(c1);
            if near(d, 0.0, scale) {
                near(r0, r1, scale).then_some(SurfaceContact::Coincident)
            } else {
                (near(d, r0 + r1, scale) || near(d, (r0 - r1).abs(), scale))
                    .then_some(SurfaceContact::Tangent)
            }
        }
        (
            Cylinder {
                origin,
                axis,
                radius: rc,
                ..
            },
            Sphere {
                center, radius: rs, ..
            },
        )
        | (
            Sphere {
                center, radius: rs, ..
            },
            Cylinder {
                origin,
                axis,
                radius: rc,
                ..
            },
        ) => {
            // Off the axis by `rc + rs`, or by `rc - rs` with the sphere the smaller, the sphere
            // touches the cylinder at one point; on the axis with one radius, all round a circle.
            // Off by `rs - rc` it is no tangency: the sphere crosses the cylinder in a curve.
            let scale = rc + rs;
            let delta = off_axis(center, origin, axis);
            let touches = (near(delta, 0.0, scale) && near(rc, rs, scale))
                || near(delta, rc + rs, scale)
                || (rc > rs && near(delta, rc - rs, scale));
            touches.then_some(SurfaceContact::Tangent)
        }
        (
            Cylinder {
                origin: o0,
                axis: a0,
                radius: r0,
                ..
            },
            Cylinder {
                origin: o1,
                axis: a1,
                radius: r1,
                ..
            },
        ) => {
            if a0.cross(a1).length() > PARALLEL {
                return None;
            }
            let scale = r0 + r1;
            let d = off_axis(o1, o0, a0);
            if near(d, 0.0, scale) {
                near(r0, r1, scale).then_some(SurfaceContact::Coincident)
            } else {
                (near(d, r0 + r1, scale) || near(d, (r0 - r1).abs(), scale))
                    .then_some(SurfaceContact::Tangent)
            }
        }
        (
            Cone {
                apex: p0,
                axis: a0,
                half_angle: h0,
                ..
            },
            Cone {
                apex: p1,
                axis: a1,
                half_angle: h1,
                ..
            },
        ) => {
            let scale = 1.0 + p0.length().max(p1.length());
            (a0.dot(a1) > 0.0
                && a0.cross(a1).length() <= PARALLEL
                && near(p0.distance(p1), 0.0, scale)
                && (h0 - h1).abs() <= 1e-9)
                .then_some(SurfaceContact::Coincident)
        }
        _ => None,
    }
}

pub(crate) fn analytic_ssi_candidates(
    a: AnalyticSurface,
    b: AnalyticSurface,
) -> Vec<AnalyticCurve> {
    match (a, b) {
        (
            AnalyticSurface::Plane {
                origin: o0,
                normal: n0,
            },
            AnalyticSurface::Plane {
                origin: o1,
                normal: n1,
            },
        ) => ssi_plane_plane(o0, n0, o1, n1),
        (
            AnalyticSurface::Plane {
                origin: po,
                normal: pn,
            },
            AnalyticSurface::Sphere {
                center: sc,
                radius: sr,
                ..
            },
        )
        | (
            AnalyticSurface::Sphere {
                center: sc,
                radius: sr,
                ..
            },
            AnalyticSurface::Plane {
                origin: po,
                normal: pn,
            },
        ) => ssi_plane_sphere(po, pn, sc, sr),
        (
            AnalyticSurface::Sphere {
                center: c0,
                radius: r0,
                ..
            },
            AnalyticSurface::Sphere {
                center: c1,
                radius: r1,
                ..
            },
        ) => ssi_sphere_sphere(c0, r0, c1, r1),
        (
            AnalyticSurface::Plane {
                origin: po,
                normal: pn,
            },
            AnalyticSurface::Cylinder {
                origin: co,
                axis,
                radius: r,
                ..
            },
        )
        | (
            AnalyticSurface::Cylinder {
                origin: co,
                axis,
                radius: r,
                ..
            },
            AnalyticSurface::Plane {
                origin: po,
                normal: pn,
            },
        ) => ssi_plane_cylinder(po, pn, co, axis, r),
        (
            AnalyticSurface::Cylinder {
                origin: co,
                axis,
                radius: r_cyl,
                ..
            },
            AnalyticSurface::Sphere {
                center: sc,
                radius: r_sph,
                ..
            },
        )
        | (
            AnalyticSurface::Sphere {
                center: sc,
                radius: r_sph,
                ..
            },
            AnalyticSurface::Cylinder {
                origin: co,
                axis,
                radius: r_cyl,
                ..
            },
        ) => ssi_cylinder_sphere(co, axis, r_cyl, sc, r_sph),
        (
            AnalyticSurface::Cylinder {
                origin: o0,
                axis: a0,
                radius: r0,
                ..
            },
            AnalyticSurface::Cylinder {
                origin: o1,
                axis: a1,
                radius: r1,
                ..
            },
        ) => ssi_cylinder_cylinder(o0, a0, r0, o1, a1, r1),
        (
            AnalyticSurface::Plane {
                origin: po,
                normal: pn,
            },
            AnalyticSurface::Cone {
                apex,
                axis,
                half_angle,
                ..
            },
        )
        | (
            AnalyticSurface::Cone {
                apex,
                axis,
                half_angle,
                ..
            },
            AnalyticSurface::Plane {
                origin: po,
                normal: pn,
            },
        ) => ssi_plane_cone(po, pn, apex, axis, half_angle),
        (
            AnalyticSurface::Cylinder {
                origin: co,
                axis: c_axis,
                radius: r,
                ..
            },
            AnalyticSurface::Cone {
                apex,
                axis,
                half_angle,
                ..
            },
        )
        | (
            AnalyticSurface::Cone {
                apex,
                axis,
                half_angle,
                ..
            },
            AnalyticSurface::Cylinder {
                origin: co,
                axis: c_axis,
                radius: r,
                ..
            },
        ) => ssi_cylinder_cone(co, c_axis, r, apex, axis, half_angle),
        (
            AnalyticSurface::Sphere {
                center: sc,
                radius: sr,
                ..
            },
            AnalyticSurface::Cone {
                apex,
                axis,
                half_angle,
                ..
            },
        )
        | (
            AnalyticSurface::Cone {
                apex,
                axis,
                half_angle,
                ..
            },
            AnalyticSurface::Sphere {
                center: sc,
                radius: sr,
                ..
            },
        ) => ssi_sphere_cone(sc, sr, apex, axis, half_angle),
        (
            AnalyticSurface::Cone {
                apex: apex0,
                axis: axis0,
                half_angle: half0,
                ..
            },
            AnalyticSurface::Cone {
                apex: apex1,
                axis: axis1,
                half_angle: half1,
                ..
            },
        ) => ssi_cone_cone(apex0, axis0, half0, apex1, axis1, half1),
    }
}

use super::divide::unwrap_period;
use crate::surface_search::{search_nearest_parameter, search_parameter};

pub(crate) fn search_surface_uv_analytic(
    surface: &Surface,
    pt: Point3,
    hint: Option<(f64, f64)>,
    surf_tol: f64,
) -> Option<Point2> {
    let raw = search_parameter(surface, pt, hint, 20)
        .or_else(|| search_nearest_parameter(surface, pt, hint, 20))
        .or_else(|| search_nearest_parameter(surface, pt, None, 40))?;
    if !raw.0.is_finite() || !raw.1.is_finite() {
        return None;
    }
    let (u, v) = match hint {
        Some((hu, hv)) => (
            unwrap_period(raw.0, hu, surface.u_period()),
            unwrap_period(raw.1, hv, surface.v_period()),
        ),
        None => raw,
    };
    (surface.subs(u, v).distance(pt) <= surf_tol).then_some(Point2::new(u, v))
}

fn ranked_analytic_candidates(
    s0: &Surface,
    s1: &Surface,
    poly: &PolylineCurve<Point3>,
    match_tol: f64,
    end_tol: Option<f64>,
) -> Option<Vec<(f64, f64, f64, AnalyticCurve)>> {
    if poly.len() < 2 {
        return None;
    }
    let a = recognize_surface(s0)?;
    let b = recognize_surface(s1)?;
    let candidates = analytic_ssi_candidates(a, b);
    if candidates.is_empty() {
        return None;
    }
    let mut ranked: Vec<(f64, f64, f64, AnalyticCurve)> = candidates
        .into_iter()
        .filter_map(|cand| {
            let d_front = cand.distance_to_point(to_dvec3(poly.front()));
            let d_back = cand.distance_to_point(to_dvec3(poly.back()));
            if !d_front.is_finite() || !d_back.is_finite() {
                return None;
            }
            if let Some(et) = end_tol
                && (d_front > et || d_back > et)
            {
                return None;
            }
            let max_d = poly
                .iter()
                .map(|&p| cand.distance_to_point(to_dvec3(p)))
                .fold(0.0, f64::max);
            (max_d.is_finite() && max_d <= match_tol).then_some((max_d, d_front, d_back, cand))
        })
        .collect();
    ranked.sort_by(|x, y| x.0.total_cmp(&y.0));
    (!ranked.is_empty()).then_some(ranked)
}

pub(crate) fn project_polyline_to_analytic(
    s0: &Surface,
    s1: &Surface,
    poly: &PolylineCurve<Point3>,
    tol: f64,
) -> Option<(
    PolylineCurve<Point3>,
    PolylineCurve<Point2>,
    PolylineCurve<Point2>,
)> {
    let match_tol = (4.0 * tol).max(1e-3);
    let surf_tol = (tol * 0.5).max(1e-4);
    let is_closed = poly.len() >= 2 && poly[0].near(&poly[poly.len() - 1]);
    let ranked = ranked_analytic_candidates(s0, s1, poly, match_tol, None)?;

    for (_, _, _, cand) in ranked {
        let mut pts = Vec::with_capacity(poly.len());
        let mut p0s = Vec::with_capacity(poly.len());
        let mut p1s = Vec::with_capacity(poly.len());
        let mut hint0: Option<(f64, f64)> = None;
        let mut hint1: Option<(f64, f64)> = None;
        let mut failed = false;

        let end_idx = if is_closed {
            poly.len() - 1
        } else {
            poly.len()
        };
        for (idx, &raw_p) in poly[..end_idx].iter().enumerate() {
            let q = to_pt3(cand.closest_point(to_dvec3(raw_p)));
            if let Some(&prev) = pts.last()
                && q.distance2(prev) <= 1e-24
            {
                if !is_closed && idx + 1 == end_idx && pts.len() >= 2 {
                    pts.pop();
                    p0s.pop();
                    p1s.pop();
                } else {
                    continue;
                }
            }
            let Some(uv0) = search_surface_uv_analytic(s0, q, hint0, surf_tol) else {
                failed = true;
                break;
            };
            let Some(uv1) = search_surface_uv_analytic(s1, q, hint1, surf_tol) else {
                failed = true;
                break;
            };
            hint0 = Some((uv0.x, uv0.y));
            hint1 = Some((uv1.x, uv1.y));
            pts.push(q);
            p0s.push(uv0);
            p1s.push(uv1);
        }
        if failed {
            continue;
        }
        if is_closed {
            if pts.len() < 3 {
                continue;
            }
            pts.push(pts[0]);
            p0s.push(p0s[0]);
            p1s.push(p1s[0]);
        } else if pts.len() < 2 || pts[0].distance(pts[pts.len() - 1]) <= 1e-12 {
            continue;
        }
        return Some((PolylineCurve(pts), PolylineCurve(p0s), PolylineCurve(p1s)));
    }
    None
}

fn build_line_for_polyline(
    cand: AnalyticCurve,
    poly: &PolylineCurve<Point3>,
    end_tol: f64,
) -> Option<Curve> {
    let AnalyticCurve::Line { origin, dir } = cand else {
        return None;
    };
    let p_start = to_dvec3(poly.front());
    let p_end = to_dvec3(poly.back());
    if p_start.distance(p_end) <= 1e-9 {
        return None;
    }
    let line_dir = if (p_end - p_start).dot(dir) >= 0.0 {
        dir
    } else {
        -dir
    };
    let mut prev_t = (p_start - origin).dot(line_dir);
    for &pt in poly.iter() {
        let t = (to_dvec3(pt) - origin).dot(line_dir);
        if !t.is_finite() || t < prev_t - end_tol.max(1e-5) {
            return None;
        }
        prev_t = prev_t.max(t);
    }
    Some(Curve::Line(Line(poly.front(), poly.back())))
}

fn build_conic_nurbs_for_polyline(
    cand: AnalyticCurve,
    poly: &PolylineCurve<Point3>,
    d_front: f64,
    d_back: f64,
) -> Option<Curve> {
    let AnalyticCurve::Conic {
        center,
        u_axis,
        v_axis,
    } = cand
    else {
        return None;
    };
    let is_closed = poly.front().near(&poly.back());
    let mut thetas = Vec::with_capacity(poly.len());
    thetas.push(cand.closest_param(to_dvec3(poly[0])));
    for &pt in &poly[1..] {
        let raw = cand.closest_param(to_dvec3(pt));
        let prev = *thetas.last()?;
        let diff = (raw - prev + PI).rem_euclid(TAU) - PI;
        thetas.push(prev + diff);
    }

    let theta_start = thetas[0];
    let theta_end_raw = *thetas.last()?;
    let raw_span = theta_end_raw - theta_start;
    if !raw_span.is_finite() {
        return None;
    }

    let theta_end = if is_closed {
        if poly.len() < 4 || (raw_span.abs() - TAU).abs() > 1e-2 {
            return None;
        }
        theta_start + TAU * raw_span.signum()
    } else {
        if raw_span.abs() <= 1e-9 || raw_span.abs() > TAU + 1e-3 {
            return None;
        }
        if poly.len() == 2 && raw_span.abs() >= PI - 1e-3 {
            return None;
        }
        theta_end_raw
    };

    let delta = theta_end - theta_start;
    let k = ((delta.abs() / (PI * 0.5)).ceil() as usize).clamp(1, 4);
    let span_step = delta / (k as f64);

    let mut knots = Vec::with_capacity(2 * k + 4);
    knots.extend([0.0, 0.0, 0.0]);
    for i in 1..k {
        let kv = i as f64;
        knots.push(kv);
        knots.push(kv);
    }
    let k_end = k as f64;
    knots.extend([k_end, k_end, k_end]);
    let knot_vec = KnotVec::try_from(knots).ok()?;

    let start_pt = poly.front();
    let end_pt = if is_closed { poly.front() } else { poly.back() };

    let mut ctrl_pts = Vec::with_capacity(2 * k + 1);
    ctrl_pts.push(Vector4::new(start_pt.x, start_pt.y, start_pt.z, 1.0));
    for i in 0..k {
        let a = theta_start + span_step * (i as f64);
        let b = if i + 1 == k {
            theta_end
        } else {
            theta_start + span_step * ((i + 1) as f64)
        };
        let mid_angle = 0.5 * (a + b);
        let half_span = 0.5 * (b - a);
        let w_mid = half_span.cos();
        if !w_mid.is_finite() || w_mid <= 0.1 {
            return None;
        }
        let q_mid = center * w_mid + u_axis * mid_angle.cos() + v_axis * mid_angle.sin();
        ctrl_pts.push(Vector4::new(q_mid.x, q_mid.y, q_mid.z, w_mid));
        if i + 1 == k {
            ctrl_pts.push(Vector4::new(end_pt.x, end_pt.y, end_pt.z, 1.0));
        } else {
            let p_end = cand.point_at(b);
            ctrl_pts.push(Vector4::new(p_end.x, p_end.y, p_end.z, 1.0));
        }
    }

    let bsp = BSplineCurve::try_new(knot_vec, ctrl_pts).ok()?;
    let nurbs = NurbsCurve::new(bsp);

    if !nurbs.front().near(&poly.front()) || !nurbs.back().near(&poly.back()) {
        return None;
    }
    let (t0, t1) = nurbs.range_tuple();
    let inner_tol = (1e-7_f64).max(d_front.max(d_back) * 1.1);
    for frac in [0.25, 0.5, 0.75] {
        let p = nurbs.subs(t0 + (t1 - t0) * frac);
        if cand.distance_to_point(to_dvec3(p)) > inner_tol {
            return None;
        }
    }
    Some(Curve::NurbsCurve(nurbs))
}

/// Joins two NURBS curves of one degree where the first ends and the second starts, sharing
/// that control point, with the knot there repeated `degree` times: a corner, but one that
/// STEP readers accept, unlike a knot repeated once more as `Concat` leaves it.
fn join_at_corner(a: &NurbsCurve<Vector4>, b: &NurbsCurve<Vector4>) -> Option<NurbsCurve<Vector4>> {
    let degree = a.degree();
    if b.degree() != degree || !a.back().near(&b.front()) {
        return None;
    }
    let (ka, kb) = (a.knot_vec(), b.knot_vec());
    if (ka[ka.len() - 1] - kb[0]).abs() > 1e-12 {
        return None;
    }
    let (pa, pb) = (a.control_points(), b.control_points());
    let scale = pa.last()?.w / pb.first()?.w;
    let mut knots: Vec<f64> = ka[..ka.len() - 1].to_vec();
    knots.extend_from_slice(&kb[degree + 1..]);
    let mut points = pa.clone();
    points.extend(pb[1..].iter().map(|p| *p * scale));
    let bsp = BSplineCurve::try_new(KnotVec::try_from(knots).ok()?, points).ok()?;
    Some(NurbsCurve::new(bsp))
}

fn curve_adheres_to_surfaces(s0: &Surface, s1: &Surface, curve: &Curve, surf_tol: f64) -> bool {
    let (t0, t1) = curve.range_tuple();
    for frac in [0.25, 0.5, 0.75] {
        let p = curve.subs(t0 + (t1 - t0) * frac);
        if search_surface_uv_analytic(s0, p, None, surf_tol).is_none()
            || search_surface_uv_analytic(s1, p, None, surf_tol).is_none()
        {
            return false;
        }
    }
    true
}

pub(crate) fn build_analytic_curve_for_polyline(
    s0: &Surface,
    s1: &Surface,
    poly: &PolylineCurve<Point3>,
    tol: f64,
) -> Option<Curve> {
    let match_tol = (tol * 2.0).max(1e-3);
    let end_tol = 1e-5;
    let ranked = ranked_analytic_candidates(s0, s1, poly, match_tol, Some(end_tol));

    let surf_tol = (TOLERANCE * 10.0).max(1e-5);
    for (_, d_front, d_back, cand) in ranked.into_iter().flatten() {
        let curve = match cand {
            AnalyticCurve::Line { .. } => build_line_for_polyline(cand, poly, end_tol),
            AnalyticCurve::Conic { .. } => {
                build_conic_nurbs_for_polyline(cand, poly, d_front, d_back)
            }
        };
        if let Some(c) = curve
            && curve_adheres_to_surfaces(s0, s1, &c, surf_tol)
        {
            return Some(c);
        }
    }
    build_cornered_conics_for_polyline(s0, s1, poly, match_tol, end_tol)
        .filter(|c| curve_adheres_to_surfaces(s0, s1, c, surf_tol))
}

/// Where two surfaces meet in two conics that cross, as two cylinders of one radius do where
/// they touch, an edge of a boolean result can run along one conic up to the crossing and turn
/// onto the other there. No single conic fits it, and a fitted curve rounds the corner off the
/// surfaces, so build it as the two arcs joined at the exact crossing point.
fn build_cornered_conics_for_polyline(
    s0: &Surface,
    s1: &Surface,
    poly: &PolylineCurve<Point3>,
    match_tol: f64,
    end_tol: f64,
) -> Option<Curve> {
    if poly.len() < 3 || poly.front().near(&poly.back()) {
        return None;
    }
    let conics: Vec<AnalyticCurve> =
        analytic_ssi_candidates(recognize_surface(s0)?, recognize_surface(s1)?)
            .into_iter()
            .filter(|c| matches!(c, AnalyticCurve::Conic { .. }))
            .collect();
    let pts: Vec<DVec3> = poly.iter().map(|&p| to_dvec3(p)).collect();
    for (i, &first) in conics.iter().enumerate() {
        for (j, &second) in conics.iter().enumerate() {
            if i == j {
                continue;
            }
            let d0: Vec<f64> = pts.iter().map(|&p| first.distance_to_point(p)).collect();
            let d1: Vec<f64> = pts.iter().map(|&p| second.distance_to_point(p)).collect();
            if d0[0] > end_tol || d1[pts.len() - 1] > end_tol {
                continue;
            }
            // Walk from the vertex closest to both conics onto the point they both pass through.
            let m =
                (1..pts.len() - 1).min_by(|&a, &b| (d0[a] + d1[a]).total_cmp(&(d0[b] + d1[b])))?;
            let mut corner = pts[m];
            for _ in 0..200 {
                let next = first.closest_point(second.closest_point(corner));
                let moved = next.distance(corner);
                corner = next;
                if moved <= 1e-15 {
                    break;
                }
            }
            let (to_front, to_back) =
                (pts[0].distance(corner), pts[pts.len() - 1].distance(corner));
            if !corner.is_finite()
                || second.distance_to_point(corner) > 1e-9 * to_front.max(to_back).max(1.0)
            {
                continue;
            }
            // The surfaces touch at the corner, so the traced points stray near it: they cut
            // across it, or run on along the first conic and come back. Away from it they have
            // to follow the first conic, then the second.
            let reach = to_front.min(to_back);
            let follows = |own: &[f64], other: &[f64], range: std::ops::Range<usize>| {
                range.into_iter().all(|k| {
                    let from_corner = pts[k].distance(corner);
                    own[k] <= match_tol
                        || from_corner <= 0.25 * reach
                        || (from_corner <= 0.5 * reach && other[k] <= match_tol)
                })
            };
            if reach <= end_tol
                || pts[m].distance(corner) > 0.25 * reach
                || !follows(&d0, &d1, 0..m)
                || !follows(&d1, &d0, m + 1..pts.len())
            {
                continue;
            }
            let corner_pt = to_pt3(corner);
            let mut head: Vec<Point3> = poly[..m].to_vec();
            head.push(corner_pt);
            let mut tail = vec![corner_pt];
            tail.extend_from_slice(&poly[m + 1..]);
            let head = PolylineCurve(head);
            let tail = PolylineCurve(tail);
            let Some(Curve::NurbsCurve(arc0)) =
                build_conic_nurbs_for_polyline(first, &head, d0[0], 0.0)
            else {
                continue;
            };
            let Some(Curve::NurbsCurve(mut arc1)) =
                build_conic_nurbs_for_polyline(second, &tail, 0.0, d1[pts.len() - 1])
            else {
                continue;
            };
            arc1.knot_translate(arc0.range_tuple().1 - arc1.range_tuple().0);
            if let Some(joined) = join_at_corner(&arc0, &arc1) {
                return Some(Curve::NurbsCurve(joined));
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep::Brep;
    use truck_modeling::{
        BSplineSurface, Cut, Invertible, ParameterDivision1D, Plane, Rad, SearchNearestParameter,
        SearchParameter, builder,
    };

    fn check_surface_recognized(surface: &Surface) -> std::result::Result<AnalyticSurface, String> {
        recognize_surface(surface).ok_or_else(|| "expected surface to be recognized".into())
    }

    #[test]
    fn recognizes_plane_cylinder_sphere_and_rejects_non_analytic() -> std::result::Result<(), String>
    {
        let cyl =
            Brep::cylinder(DVec3::new(1.0, -2.0, 0.5), 1.5, 4.0).map_err(|e| e.to_string())?;
        let mut saw_cyl = false;
        let mut saw_plane = false;
        for f in cyl.solid().face_iter() {
            let s = f.surface();
            match recognize_surface(&s) {
                Some(AnalyticSurface::Cylinder {
                    origin,
                    axis,
                    radius,
                    outward,
                }) => {
                    saw_cyl = true;
                    assert!((radius - 1.5).abs() < 1e-9);
                    assert!(axis.dot(DVec3::Z).abs() > 1.0 - 1e-9);
                    assert!((origin.x - 1.0).abs() < 1e-9 && (origin.y + 2.0).abs() < 1e-9);
                    assert!(outward);
                }
                Some(AnalyticSurface::Plane { normal, .. }) => {
                    saw_plane = true;
                    assert!(normal.dot(DVec3::Z).abs() > 1.0 - 1e-9);
                }
                other => {
                    return Err(format!(
                        "unexpected cylinder face classification: {other:?}"
                    ));
                }
            }
        }
        assert!(saw_cyl && saw_plane);

        let sph = Brep::sphere(DVec3::new(-1.0, 2.0, 3.0), 2.25).map_err(|e| e.to_string())?;
        let mut saw_sph = false;
        for f in sph.solid().face_iter() {
            let s = f.surface();
            match recognize_surface(&s) {
                Some(AnalyticSurface::Sphere {
                    center,
                    radius,
                    outward,
                }) => {
                    saw_sph = true;
                    assert!((center - DVec3::new(-1.0, 2.0, 3.0)).length() < 1e-9);
                    assert!((radius - 2.25).abs() < 1e-9);
                    assert!(outward);
                }
                Some(AnalyticSurface::Plane { .. }) => {}
                other => return Err(format!("unexpected sphere face classification: {other:?}")),
            }
        }
        assert!(saw_sph);

        let ell_cyl = cyl
            .scale_about(DVec3::ZERO, DVec3::new(2.0, 1.0, 1.0))
            .map_err(|e| e.to_string())?;
        for f in ell_cyl.solid().face_iter() {
            let s = f.surface();
            if !matches!(s, Surface::Plane(_)) {
                assert!(recognize_surface(&s).is_none());
            }
        }

        let ell_sph = sph
            .scale_about(DVec3::ZERO, DVec3::new(1.0, 1.5, 0.8))
            .map_err(|e| e.to_string())?;
        for f in ell_sph.solid().face_iter() {
            let s = f.surface();
            if !matches!(s, Surface::Plane(_)) {
                assert!(recognize_surface(&s).is_none());
            }
        }

        let cone_profile = crate::geometry::Polyline::new(
            vec![
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(2.0, 0.0, 0.0),
                DVec3::new(0.0, 0.0, 3.0),
            ],
            false,
        )
        .map_err(|e| e.to_string())?;
        let cone = Brep::revolve_curve(&cone_profile, DVec3::ZERO, DVec3::Z, 360.0)
            .map_err(|e| e.to_string())?;
        // A cone's side faces are cones now, with the apex at the profile's tip.
        let mut saw_cone_face = false;
        for f in cone.solid().face_iter() {
            match recognize_surface(&f.surface()) {
                Some(AnalyticSurface::Cone { apex, .. }) => {
                    saw_cone_face = true;
                    assert!((apex - DVec3::new(0.0, 0.0, 3.0)).length() < 1e-9, "{apex}");
                }
                Some(AnalyticSurface::Plane { .. }) => {}
                other => return Err(format!("unexpected cone face classification: {other:?}")),
            }
        }
        assert!(saw_cone_face);

        let twisted = Surface::BSplineSurface(BSplineSurface::new(
            (KnotVec::bezier_knot(1), KnotVec::bezier_knot(1)),
            vec![
                vec![Point3::new(0.0, 0.0, 0.0), Point3::new(0.0, 1.0, 1.0)],
                vec![Point3::new(1.0, 0.0, 0.5), Point3::new(1.0, 1.0, -0.5)],
            ],
        ));
        assert!(recognize_surface(&twisted).is_none());

        let tv0 = builder::vertex(Point3::new(3.0, 0.0, 0.0));
        let tv1 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
        let torus_meridian = builder::circle_arc(&tv0, &tv1, Point3::new(2.0, 0.0, 1.0));
        let torus_shell = builder::rsweep(
            &torus_meridian,
            Point3::new(0.0, 0.0, 0.0),
            Vector3::unit_z(),
            Rad(7.0),
        );
        assert!(!torus_shell.is_empty());
        for f in torus_shell.face_iter() {
            assert!(recognize_surface(&f.surface()).is_none());
        }
        Ok(())
    }

    fn on_cone(p: DVec3, cone: AnalyticSurface) -> bool {
        let AnalyticSurface::Cone {
            apex,
            axis,
            half_angle,
            ..
        } = cone
        else {
            return false;
        };
        let d = p - apex;
        let h = d.dot(axis);
        h > 0.0 && ((d - axis * h).length() - h * half_angle.tan()).abs() < 1e-9
    }

    #[test]
    fn recognizes_cones_and_rejects_elliptic_ones() -> std::result::Result<(), String> {
        // A frustum from radius 1 at z = 0 to 0.4 at z = 2: its apex is at z = 10/3 and it
        // opens downward, 0.3 out for every unit down.
        let profile = crate::Polyline::new(
            vec![
                DVec3::ZERO,
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(0.4, 0.0, 2.0),
                DVec3::new(0.0, 0.0, 2.0),
            ],
            true,
        )
        .map_err(|e| e.to_string())?;
        let frustum = Brep::revolve_curve(&profile, DVec3::ZERO, DVec3::Z, 360.0)
            .map_err(|e| e.to_string())?;
        let moved = frustum
            .rotate_axis(DVec3::new(1.0, 2.0, 0.0), DVec3::new(1.0, 1.0, 0.5), 35.0)
            .map_err(|e| e.to_string())?;
        let mut cones = 0;
        for (brep, apex, axis) in [
            (&frustum, DVec3::new(0.0, 0.0, 10.0 / 3.0), -DVec3::Z),
            (&moved, DVec3::NAN, DVec3::NAN),
        ] {
            for f in brep.solid().face_iter() {
                match recognize_surface(&f.surface()) {
                    Some(AnalyticSurface::Cone {
                        apex: got_apex,
                        axis: got_axis,
                        half_angle,
                        ..
                    }) => {
                        cones += 1;
                        assert!((half_angle - 0.3_f64.atan()).abs() < 1e-9, "{half_angle}");
                        if apex.is_finite() {
                            assert!((got_apex - apex).length() < 1e-9, "{got_apex}");
                            assert!(got_axis.dot(axis) > 1.0 - 1e-12, "{got_axis}");
                        }
                    }
                    Some(AnalyticSurface::Plane { .. }) => {}
                    other => return Err(format!("unexpected frustum face: {other:?}")),
                }
            }
        }
        // Three side faces each, as a full revolution is swept in thirds.
        assert_eq!(cones, 6);

        let squashed = frustum
            .scale_about(DVec3::ZERO, DVec3::new(1.5, 1.0, 1.0))
            .map_err(|e| e.to_string())?;
        for f in squashed.solid().face_iter() {
            let got = recognize_surface(&f.surface());
            assert!(
                matches!(got, None | Some(AnalyticSurface::Plane { .. })),
                "{got:?}"
            );
        }
        Ok(())
    }

    #[test]
    fn cone_sections_ssi_math_is_exact() {
        let cone = AnalyticSurface::Cone {
            apex: DVec3::new(0.3, -0.2, 1.0),
            axis: DVec3::new(0.2, 0.1, 1.0).normalize(),
            half_angle: 0.4,
            outward: true,
        };
        let along = |c: AnalyticCurve| (0..12).map(move |i| c.point_at(i as f64 * TAU / 12.0));
        // Planes square to the axis and slanted less steeply than the generators: one ellipse
        // that lies in the plane and on the cone. The same planes the other way up miss.
        for (normal, through) in [
            (DVec3::new(0.2, 0.1, 1.0), 2.0),
            (DVec3::new(0.0, 0.3, 1.0), 2.5),
            (DVec3::new(-0.3, 0.2, 1.0), 1.7),
        ] {
            let plane = AnalyticSurface::Plane {
                origin: DVec3::new(0.0, 0.0, through),
                normal: normal.normalize(),
            };
            let curves = analytic_ssi_candidates(plane, cone);
            assert_eq!(curves.len(), 1, "{normal}");
            for p in along(curves[0]) {
                assert!(on_cone(p, cone), "{normal}: {p}");
                assert!(
                    ((p.z - through) * normal.z + p.x * normal.x + p.y * normal.y).abs() < 1e-9
                );
            }
            let below = AnalyticSurface::Plane {
                origin: DVec3::new(0.0, 0.0, 0.0),
                normal: normal.normalize(),
            };
            assert!(analytic_ssi_candidates(cone, below).is_empty());
        }
        // A plane steeper than the generators cuts a hyperbola: no conic candidate.
        let steep = AnalyticSurface::Plane {
            origin: DVec3::new(0.8, 0.0, 2.0),
            normal: DVec3::X,
        };
        assert!(analytic_ssi_candidates(steep, cone).is_empty());
        // A plane through the apex and the axis holds two generators.
        let AnalyticSurface::Cone { apex, axis, .. } = cone else {
            unreachable!()
        };
        let through_axis = AnalyticSurface::Plane {
            origin: apex,
            normal: axis.cross(DVec3::X).normalize(),
        };
        let lines = analytic_ssi_candidates(cone, through_axis);
        assert_eq!(lines.len(), 2);
        for line in lines {
            assert!(on_cone(line.point_at(1.5), cone));
        }
        // A cylinder, a sphere and another cone around the same axis meet it in circles.
        let cylinder = AnalyticSurface::Cylinder {
            origin: apex - axis * 3.0,
            axis: -axis,
            radius: 0.8,
            outward: true,
        };
        let sphere = AnalyticSurface::Sphere {
            center: apex + axis * 1.5,
            radius: 1.0,
            outward: true,
        };
        let other_cone = AnalyticSurface::Cone {
            apex: apex + axis * 4.0,
            axis: -axis,
            half_angle: 0.3,
            outward: false,
        };
        for (other, count) in [(cylinder, 1), (sphere, 2), (other_cone, 1)] {
            let curves = analytic_ssi_candidates(other, cone);
            assert_eq!(curves.len(), count, "{other:?}");
            for c in curves {
                for p in along(c) {
                    assert!(on_cone(p, cone), "{other:?}: {p}");
                    let on_other = match other {
                        AnalyticSurface::Cylinder {
                            origin,
                            axis,
                            radius,
                            ..
                        } => {
                            let d = p - origin;
                            ((d - axis * d.dot(axis)).length() - radius).abs() < 1e-9
                        }
                        AnalyticSurface::Sphere { center, radius, .. } => {
                            ((p - center).length() - radius).abs() < 1e-9
                        }
                        _ => on_cone(p, other),
                    };
                    assert!(on_other, "{other:?}: {p}");
                }
            }
        }
        // Off the axis, a cylinder meets a cone in no conic.
        let off_axis = AnalyticSurface::Cylinder {
            origin: apex + DVec3::X * 0.1,
            axis,
            radius: 0.8,
            outward: true,
        };
        assert!(analytic_ssi_candidates(cone, off_axis).is_empty());
    }

    #[test]
    fn oblique_plane_cylinder_and_coaxial_cylinder_sphere_ssi_math_is_exact() {
        let cyl = AnalyticSurface::Cylinder {
            origin: DVec3::new(0.2, -0.3, 0.0),
            axis: DVec3::new(0.3, -0.4, 0.8660254037844386).normalize(),
            radius: 1.25,
            outward: true,
        };
        let plane = AnalyticSurface::Plane {
            origin: DVec3::new(0.5, 0.1, 1.0),
            normal: DVec3::new(-0.2, 0.6, 0.7745966692414834).normalize(),
        };
        let cands = analytic_ssi_candidates(plane, cyl);
        assert_eq!(cands.len(), 1);
        let conic = cands[0];
        let (
            AnalyticSurface::Plane {
                origin: po,
                normal: pn,
            },
            AnalyticSurface::Cylinder {
                origin: co,
                axis: ca,
                radius: cr,
                ..
            },
        ) = (plane, cyl)
        else {
            return;
        };
        for i in 0..32 {
            let theta = TAU * (i as f64 / 32.0);
            let p = conic.point_at(theta);
            let plane_err = (p - po).dot(pn).abs();
            let d = p - co;
            let cyl_err = ((d - ca * d.dot(ca)).length() - cr).abs();
            assert!(plane_err < 1e-12, "plane_err={plane_err}");
            assert!(cyl_err < 1e-12, "cyl_err={cyl_err}");
        }

        let sph = AnalyticSurface::Sphere {
            center: DVec3::new(0.2, -0.3, 0.0)
                + DVec3::new(0.3, -0.4, 0.8660254037844386).normalize() * 1.0,
            radius: 2.0,
            outward: true,
        };
        let co_cands = analytic_ssi_candidates(cyl, sph);
        assert_eq!(co_cands.len(), 2);
        let sph_center = DVec3::new(0.2, -0.3, 0.0)
            + DVec3::new(0.3, -0.4, 0.8660254037844386).normalize() * 1.0;
        for c in co_cands {
            for i in 0..24 {
                let p = c.point_at(TAU * (i as f64 / 24.0));
                let sph_err = ((p - sph_center).length() - 2.0).abs();
                let d = p - co;
                let cyl_err = ((d - ca * d.dot(ca)).length() - cr).abs();
                assert!(sph_err < 1e-12, "sph_err={sph_err}");
                assert!(cyl_err < 1e-12, "cyl_err={cyl_err}");
            }
        }

        let offset_sph = AnalyticSurface::Sphere {
            center: sph_center + DVec3::new(0.25, 0.0, 0.0),
            radius: 2.0,
            outward: true,
        };
        assert!(analytic_ssi_candidates(cyl, offset_sph).is_empty());
        assert!(analytic_ssi_candidates(cyl, cyl).is_empty());

        let par_plane = AnalyticSurface::Plane {
            origin: co + DVec3::new(0.0, 0.0, 0.3),
            normal: DVec3::new(0.4, 0.3, 0.0).normalize(),
        };
        let par_cyl = AnalyticSurface::Cylinder {
            origin: DVec3::ZERO,
            axis: DVec3::Z,
            radius: 1.0,
            outward: true,
        };
        let par_lines = analytic_ssi_candidates(par_plane, par_cyl);
        assert_eq!(par_lines.len(), 2);
        for line in par_lines {
            let p = line.point_at(2.5);
            assert!(
                (p - co - DVec3::new(0.0, 0.0, 0.3))
                    .dot(DVec3::new(0.4, 0.3, 0.0).normalize())
                    .abs()
                    < 1e-12
            );
            assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-12);
        }
    }

    #[test]
    fn crossing_cylinders_of_one_radius_meet_in_two_exact_ellipses() {
        let crossing = DVec3::new(1.5, -0.7, 2.0);
        let a0 = DVec3::new(0.3, 0.9, 0.2).normalize();
        let a1 = DVec3::new(-0.6, 0.5, 0.7).normalize();
        let r = 0.8;
        let cyl = |axis: DVec3, along: f64, radius: f64| AnalyticSurface::Cylinder {
            origin: crossing + axis * along,
            axis,
            radius,
            outward: true,
        };
        let on_cylinder = |p: DVec3, axis: DVec3| {
            let d = p - crossing;
            ((d - axis * d.dot(axis)).length() - r).abs()
        };

        let cands = analytic_ssi_candidates(cyl(a0, 2.0, r), cyl(a1, -1.3, r));
        assert_eq!(cands.len(), 2);
        for conic in cands {
            assert!(matches!(conic, AnalyticCurve::Conic { .. }));
            for i in 0..32 {
                let p = conic.point_at(TAU * (i as f64 / 32.0));
                assert!(on_cylinder(p, a0) < 1e-12, "off the first cylinder at {p}");
                assert!(on_cylinder(p, a1) < 1e-12, "off the second cylinder at {p}");
            }
        }

        // Other radii, parallel axes and axes that pass each other by meet in no conic.
        assert!(analytic_ssi_candidates(cyl(a0, 0.0, r), cyl(a1, 0.0, r * 1.1)).is_empty());
        assert!(analytic_ssi_candidates(cyl(a0, 0.0, r), cyl(a0, 3.0, r)).is_empty());
        let skew = AnalyticSurface::Cylinder {
            origin: crossing + a0.cross(a1).normalize() * 0.2,
            axis: a1,
            radius: r,
            outward: true,
        };
        assert!(analytic_ssi_candidates(cyl(a0, 0.0, r), skew).is_empty());
    }

    #[test]
    fn rational_nurbs_conic_supports_cut_search_and_step_for_closed_and_open_arcs()
    -> std::result::Result<(), String> {
        let plane = Surface::Plane(Plane::new(
            Point3::new(0.0, 0.0, 1.2),
            Point3::new(1.0, 0.0, 1.2),
            Point3::new(0.0, 1.0, 1.2),
        ));
        let v0 = builder::vertex(Point3::new(1.5, 0.0, 0.0));
        let circle = builder::rsweep(&v0, Point3::new(0.0, 0.0, 0.0), Vector3::unit_z(), Rad(7.0));
        let disk = builder::try_attach_plane(&[circle]).map_err(|e| e.to_string())?;
        let cyl_solid = builder::tsweep(&disk, Vector3::new(0.0, 0.0, 3.0));
        let cyl_surf = cyl_solid
            .face_iter()
            .map(|f| f.surface())
            .find(|s| matches!(s, Surface::NurbsSurface(_)))
            .ok_or_else(|| "missing cylinder surface".to_string())?;
        let _ = check_surface_recognized(&plane)?;
        let _ = check_surface_recognized(&cyl_surf)?;

        let arc_pts: Vec<Point3> = (0..=16)
            .map(|i| {
                let th = (PI * 2.0 / 3.0) * (i as f64 / 16.0);
                Point3::new(1.5 * th.cos(), 1.5 * th.sin(), 1.2)
            })
            .collect();
        let arc_poly = PolylineCurve(arc_pts);
        let Curve::NurbsCurve(mut nurbs) =
            build_analytic_curve_for_polyline(&plane, &cyl_surf, &arc_poly, 0.01)
                .ok_or_else(|| "expected Curve::NurbsCurve".to_string())?
        else {
            return Err("expected Curve::NurbsCurve".into());
        };
        assert_eq!(nurbs.degree(), 2);
        assert!(nurbs.front().near(&arc_poly.front()));
        assert!(nurbs.back().near(&arc_poly.back()));

        let (t0, t1) = nurbs.range_tuple();
        let mid_pt = nurbs.subs((t0 + t1) * 0.5);
        assert!(nurbs.search_parameter(mid_pt, None, 20).is_some());
        assert!(nurbs.search_nearest_parameter(mid_pt, None, 20).is_some());
        let (div_t, div_pts) = nurbs.parameter_division((t0, t1), 0.01);
        assert!(div_t.len() >= 3 && div_pts.len() == div_t.len());

        let right = nurbs.cut((t0 + t1) * 0.5);
        assert!(nurbs.back().near(&right.front()));
        let inv = right.inverse();
        assert!(inv.front().near(&right.back()));

        let sph = Brep::sphere(DVec3::ZERO, 2.0).map_err(|e| e.to_string())?;
        let sph_surf = sph
            .solid()
            .face_iter()
            .map(|f| f.surface())
            .find(|s| matches!(s, Surface::RevolutedCurve(_)))
            .ok_or_else(|| "missing sphere surface".to_string())?;
        let r_eq = (4.0 - 1.44_f64).sqrt();
        let closed_pts: Vec<Point3> = (0..=24)
            .map(|i| {
                let th = TAU * (i as f64 / 24.0);
                Point3::new(r_eq * th.cos(), r_eq * th.sin(), 1.2)
            })
            .collect();
        let closed_poly = PolylineCurve(closed_pts);
        let Curve::NurbsCurve(mut closed_nurbs) =
            build_analytic_curve_for_polyline(&plane, &sph_surf, &closed_poly, 0.01)
                .ok_or_else(|| "expected closed Curve::NurbsCurve".to_string())?
        else {
            return Err("expected closed Curve::NurbsCurve".into());
        };
        assert_eq!(closed_nurbs.degree(), 2);
        assert_eq!(closed_nurbs.control_points().len(), 9);
        let (ct0, ct1) = closed_nurbs.range_tuple();
        let half2 = closed_nurbs.cut((ct0 + ct1) * 0.5);
        assert!(closed_nurbs.front().near(&half2.back()));
        assert!(closed_nurbs.back().near(&half2.front()));
        for frac in [0.25, 0.5, 0.75] {
            let (ha, hb) = closed_nurbs.range_tuple();
            let p = closed_nurbs.subs(ha + (hb - ha) * frac);
            assert!((p.x.hypot(p.y) - r_eq).abs() < 1e-10);
            assert!((p.z - 1.2).abs() < 1e-10);
        }

        let lv0 = truck_modeling::Vertex::new(closed_nurbs.front());
        let lv1 = truck_modeling::Vertex::new(half2.front());
        let le0 = truck_modeling::Edge::try_new(&lv0, &lv1, Curve::NurbsCurve(closed_nurbs))
            .map_err(|e| e.to_string())?;
        let le1 = truck_modeling::Edge::try_new(&lv1, &lv0, Curve::NurbsCurve(half2))
            .map_err(|e| e.to_string())?;
        let wire: truck_modeling::Wire = vec![le0, le1].into();
        let disk = builder::try_attach_plane(&[wire]).map_err(|e| e.to_string())?;
        let extruded = Brep::from_solid(builder::tsweep(&disk, Vector3::new(0.0, 0.0, 1.0)));
        let mut step = Vec::new();
        crate::brep::write_step(&[&extruded], &mut step).map_err(|e| e.to_string())?;
        let text = String::from_utf8_lossy(&step);
        assert!(text.contains("RATIONAL_B_SPLINE_CURVE"));
        Ok(())
    }
}
