//! Exact crossing curves of a sphere and a cylinder whose axis misses the sphere's center.
//!
//! In the cylinder's own frame, with the sphere's center at `(cx, cy, cz)`, a point at angle
//! `φ` on the cylinder lies on the sphere where
//! `(z - cz)² = h(φ) = r² - (R cos φ - cx)² - (R sin φ - cy)²`, and `h(φ) = 2 R d (cos(φ - φ0) -
//! cos α)` with `d` and `φ0` the center's distance and angle from the axis. So the crossing has a
//! closed form: where `cos α > -1` it is one loop, a "lens" over the angles `φ0 ± α`, and
//! otherwise two rings, one above and one below the center.
//!
//! The meshes find these curves well when the surfaces cross at a clear angle. When a sphere
//! sits almost exactly inside a cylinder of nearly its radius, the surfaces meet at a grazing
//! angle along a long thin lens: a mesh error of a thousandth moves the mesh curve by a hundredth
//! or more, the projection onto both surfaces does not converge, and the meshes also cross in
//! small loops where the exact surfaces stay a little apart. This module replaces such a mesh
//! curve with points on the exact curve between the same ends, and tells mesh-only loops apart.

use std::f64::consts::{PI, TAU};

use glam::DVec3;
use truck_modeling::{Point2, Point3, PolylineCurve, Surface, Tolerance};

use super::analytic::{AnalyticSurface, recognize_surface, search_surface_uv_analytic};

/// What the exact sphere-cylinder crossing says about one mesh polyline.
pub(crate) enum SphereCylinderCurve {
    /// The exact curve between the polyline's ends, with each point's parameters on the first
    /// and the second surface.
    Curve(
        PolylineCurve<Point3>,
        PolylineCurve<Point2>,
        PolylineCurve<Point2>,
    ),
    /// A closed polyline away from every exact crossing: the meshes cross where the surfaces
    /// do not, and the polyline is no curve of the result.
    MeshOnly,
}

/// The crossing of the sphere `(center, radius)` and the cylinder `(origin, axis, radius)` in
/// the cylinder's frame.
struct Crossing {
    origin: DVec3,
    e1: DVec3,
    e2: DVec3,
    axis: DVec3,
    radius: f64,
    /// Height of the sphere's center along the axis.
    cz: f64,
    /// `2 R d`, the amplitude of `h(φ)`.
    amp: f64,
    /// Angle of the sphere's center around the axis.
    phi0: f64,
    shape: Shape,
}

#[derive(Clone, Copy)]
enum Shape {
    /// One loop over `φ0 ± alpha`, parametrized by `θ`: `φ = φ0 + alpha sin θ`, above the
    /// center for `cos θ > 0`. The parameter runs smoothly through both tips.
    Lens { alpha: f64, cos_alpha: f64 },
    /// Two rings, parametrized by `φ`; `side` is +1 for the ring above the center.
    Rings { cos_alpha: f64, side: f64 },
}

impl Crossing {
    fn new(sphere: SphereParts, cylinder: CylinderParts) -> Option<Self> {
        let (center, r) = sphere;
        let (origin, axis, radius) = cylinder;
        let axis = axis.try_normalize()?;
        let e1 = axis.any_orthonormal_vector();
        let e2 = axis.cross(e1);
        let rel = center - origin;
        let (cx, cy, cz) = (rel.dot(e1), rel.dot(e2), rel.dot(axis));
        let d = cx.hypot(cy);
        // On the axis the crossing is two circles, which the analytic conics already give.
        let usable = d > 1e-9 * radius && radius > 0.0 && r > 0.0;
        if !usable {
            return None;
        }
        let amp = 2.0 * radius * d;
        let cos_alpha = -(r * r - radius * radius - d * d) / amp;
        if !cos_alpha.is_finite() || cos_alpha >= 1.0 {
            return None;
        }
        let shape = if cos_alpha > -1.0 {
            Shape::Lens {
                alpha: cos_alpha.acos(),
                cos_alpha,
            }
        } else {
            Shape::Rings {
                cos_alpha,
                side: 1.0,
            }
        };
        Some(Self {
            origin,
            e1,
            e2,
            axis,
            radius,
            cz,
            amp,
            phi0: cy.atan2(cx),
            shape,
        })
    }

    /// Angle around the axis and height along it of `p`.
    fn local(&self, p: DVec3) -> (f64, f64) {
        let rel = p - self.origin;
        (rel.dot(self.e2).atan2(rel.dot(self.e1)), rel.dot(self.axis))
    }

    /// The point at parameter `t`.
    fn point(&self, t: f64) -> DVec3 {
        let (phi, dz) = match self.shape {
            Shape::Lens { alpha, cos_alpha } => {
                let phi = self.phi0 + alpha * t.sin();
                let h = (self.amp * ((alpha * t.sin()).cos() - cos_alpha)).max(0.0);
                (phi, h.sqrt().copysign(t.cos()))
            }
            Shape::Rings { cos_alpha, side } => {
                let h = (self.amp * ((t - self.phi0).cos() - cos_alpha)).max(0.0);
                (t, side * h.sqrt())
            }
        };
        let (s, c) = phi.sin_cos();
        self.origin
            + self.e1 * (self.radius * c)
            + self.e2 * (self.radius * s)
            + self.axis * (self.cz + dz)
    }

    /// A first guess of the parameter of the curve point nearest `p`.
    fn guess(&self, p: DVec3) -> f64 {
        let (phi, z) = self.local(p);
        match self.shape {
            Shape::Lens { alpha, .. } => {
                let u = (wrap(phi - self.phi0) / alpha).clamp(-1.0, 1.0);
                if z >= self.cz {
                    u.asin()
                } else {
                    PI - u.asin()
                }
            }
            Shape::Rings { .. } => phi,
        }
    }

    /// The parameter of the curve point nearest `p`, searched within `±window` of `t`.
    fn nearest(&self, p: DVec3, t: f64, window: f64) -> f64 {
        let dist = |s: f64| self.point(s).distance_squared(p);
        // A coarse scan first: the distance along a grazing curve can have more than one dip.
        let steps = 64;
        let mut best = t;
        for i in 0..=steps {
            let s = t - window + 2.0 * window * i as f64 / steps as f64;
            if dist(s) < dist(best) {
                best = s;
            }
        }
        let (mut lo, mut hi) = (
            best - 2.0 * window / steps as f64,
            best + 2.0 * window / steps as f64,
        );
        let g = 0.5 * (5f64.sqrt() - 1.0);
        for _ in 0..80 {
            let a = hi - g * (hi - lo);
            let b = lo + g * (hi - lo);
            if dist(a) < dist(b) {
                hi = b;
            } else {
                lo = a;
            }
        }
        0.5 * (lo + hi)
    }

    /// Smallest sine of the angle between the two surfaces along the curve.
    fn smallest_crossing_sine(&self, sphere_center: DVec3) -> f64 {
        let n = 256;
        (0..n)
            .map(|i| {
                let p = self.point(TAU * i as f64 / n as f64);
                let rel = p - self.origin;
                let radial = (rel - self.axis * rel.dot(self.axis)).normalize_or_zero();
                let to_sphere = (p - sphere_center).normalize_or_zero();
                radial.cross(to_sphere).length()
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// Distance from `p` to the curve, sampled finely.
    fn distance(&self, p: DVec3) -> f64 {
        let n = 2048;
        (0..n)
            .map(|i| self.point(TAU * i as f64 / n as f64).distance(p))
            .fold(f64::INFINITY, f64::min)
    }
}

/// Angle wrapped into `(-π, π]`.
fn wrap(a: f64) -> f64 {
    let w = a.rem_euclid(TAU);
    if w > PI { w - TAU } else { w }
}

fn to_dvec3(p: Point3) -> DVec3 {
    DVec3::new(p.x, p.y, p.z)
}

/// A sphere as `(center, radius)`.
type SphereParts = (DVec3, f64);
/// A cylinder as `(origin, axis, radius)`.
type CylinderParts = (DVec3, DVec3, f64);

/// The sphere and the cylinder among the two surfaces, in either order.
fn sphere_and_cylinder(s0: &Surface, s1: &Surface) -> Option<(SphereParts, CylinderParts)> {
    let pick = |a: AnalyticSurface, b: AnalyticSurface| match (a, b) {
        (
            AnalyticSurface::Sphere { center, radius, .. },
            AnalyticSurface::Cylinder {
                origin,
                axis,
                radius: rc,
                ..
            },
        ) => Some(((center, radius), (origin, axis, rc))),
        _ => None,
    };
    let a = recognize_surface(s0)?;
    let b = recognize_surface(s1)?;
    pick(a, b).or_else(|| pick(b, a))
}

/// Below this sine of the angle between the surfaces, the curve is taken from the closed form
/// before the meshes are tried: the projection onto two nearly tangent surfaces drifts.
const GRAZING_SINE: f64 = 0.1;

/// Whether the two surfaces are a sphere and a cylinder off its axis that meet at a grazing
/// angle somewhere along their crossing.
pub(crate) fn is_grazing_sphere_cylinder(s0: &Surface, s1: &Surface) -> bool {
    sphere_and_cylinder(s0, s1).is_some_and(|(sphere, cylinder)| {
        Crossing::new(sphere, cylinder)
            .is_some_and(|crossing| crossing.smallest_crossing_sine(sphere.0) < GRAZING_SINE)
    })
}

/// Points per full turn of the curve's parameter.
const SAMPLES_PER_TURN: f64 = 512.0;

/// Replaces a mesh polyline between a sphere and a cylinder with the exact crossing curve.
///
/// Gives `None` when the surfaces are no such pair, the axis passes through the center, or the
/// polyline does not follow the exact curve; the caller then keeps its own failure. An open
/// polyline keeps its two ends, moved to the nearest exact points; a closed one becomes the
/// whole loop it winds around. A closed polyline that stays away from the exact curve, or that
/// does not wind around it, is [`SphereCylinderCurve::MeshOnly`].
pub(crate) fn sphere_cylinder_curve(
    s0: &Surface,
    s1: &Surface,
    poly: &PolylineCurve<Point3>,
    tol: f64,
) -> Option<SphereCylinderCurve> {
    if poly.len() < 2 {
        return None;
    }
    let (sphere, cylinder) = sphere_and_cylinder(s0, s1)?;
    let mut crossing = Crossing::new(sphere, cylinder)?;
    let pts: Vec<DVec3> = poly.iter().map(|&p| to_dvec3(p)).collect();
    let is_closed = poly[0].near(&poly[poly.len() - 1]);
    let max_drift = (4.0 * tol).max(1e-4);
    let end_drift = 4.0 * max_drift;

    if let Shape::Rings { cos_alpha, .. } = crossing.shape {
        // The ring on the side where most of the polyline lies.
        let above = pts
            .iter()
            .filter(|&&p| crossing.local(p).1 >= crossing.cz)
            .count();
        let side = if 2 * above >= pts.len() { 1.0 } else { -1.0 };
        crossing.shape = Shape::Rings { cos_alpha, side };
    }

    let near_curve = pts
        .iter()
        .filter(|&&p| crossing.distance(p) <= max_drift)
        .count();
    if is_closed && near_curve == 0 {
        return Some(SphereCylinderCurve::MeshOnly);
    }

    // Follow the polyline's parameter, unwrapped across the turn.
    let mut turned = 0.0;
    let mut prev = crossing.guess(pts[0]);
    for &p in &pts[1..] {
        let t = crossing.guess(p);
        turned += wrap(t - prev);
        prev = t;
    }

    let (t_start, t_end) = if is_closed {
        // A loop that does not go once around the curve is a mesh artefact beside it.
        if (turned.abs() - TAU).abs() > 1.0 {
            return Some(SphereCylinderCurve::MeshOnly);
        }
        let t0 = crossing.nearest(pts[0], crossing.guess(pts[0]), 0.5);
        (t0, t0 + TAU.copysign(turned))
    } else {
        let first = crossing.guess(pts[0]);
        let t0 = crossing.nearest(pts[0], first, 0.5);
        let t1 = crossing.nearest(pts[pts.len() - 1], first + turned, 0.5);
        if crossing.point(t0).distance(pts[0]) > end_drift
            || crossing.point(t1).distance(pts[pts.len() - 1]) > end_drift
        {
            return None;
        }
        (t0, t1)
    };
    let span = t_end - t_start;
    if !span.is_finite() || span.abs() <= 1e-9 {
        return None;
    }

    let count = ((span.abs() / TAU * SAMPLES_PER_TURN).ceil() as usize).max(8);
    let surf_tol = (tol * 0.5).max(1e-4);
    let mut points = Vec::with_capacity(count + 1);
    let mut params0 = Vec::with_capacity(count + 1);
    let mut params1 = Vec::with_capacity(count + 1);
    let (mut hint0, mut hint1) = (None, None);
    let last = if is_closed { count } else { count + 1 };
    for i in 0..last {
        let t = t_start + span * i as f64 / count as f64;
        let q = crossing.point(t);
        let q = Point3::new(q.x, q.y, q.z);
        let uv0 = search_surface_uv_analytic(s0, q, hint0, surf_tol)?;
        let uv1 = search_surface_uv_analytic(s1, q, hint1, surf_tol)?;
        hint0 = Some((uv0.x, uv0.y));
        hint1 = Some((uv1.x, uv1.y));
        points.push(q);
        params0.push(uv0);
        params1.push(uv1);
    }
    if is_closed {
        points.push(points[0]);
        params0.push(params0[0]);
        params1.push(params1[0]);
    }
    Some(SphereCylinderCurve::Curve(
        PolylineCurve(points),
        PolylineCurve(params0),
        PolylineCurve(params1),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closed_form_points_lie_on_both_surfaces_and_map_back() {
        let axis = DVec3::new(0.3, -0.2, 1.0).normalize();
        let origin = DVec3::new(0.4, 0.1, -0.5);
        let side = axis.any_orthonormal_vector();
        // A thin lens (sphere a little off the axis, grazing the wall), a wide lens (sphere
        // through the side) and two rings (sphere around the cylinder, axis off its center).
        for (offset, r_sph, r_cyl, lens) in [
            (0.0065, 1.4994, 1.503, true),
            (1.2, 1.0, 0.5, true),
            (0.1, 2.0, 0.5, false),
        ] {
            let center = origin + axis * 1.7 + side * offset;
            let crossing = Crossing::new((center, r_sph), (origin, axis, r_cyl)).unwrap();
            assert_eq!(matches!(crossing.shape, Shape::Lens { .. }), lens);
            for i in 0..200 {
                let t = TAU * i as f64 / 200.0;
                let p = crossing.point(t);
                let rel = p - origin;
                let off_axis = (rel - axis * rel.dot(axis)).length();
                assert!(
                    (off_axis - r_cyl).abs() < 1e-12,
                    "{offset}: off the cylinder"
                );
                assert!(
                    (p.distance(center) - r_sph).abs() < 1e-9,
                    "{offset}: off the sphere"
                );
                let back = crossing.nearest(p, crossing.guess(p), 0.5);
                assert!(
                    crossing.point(back).distance(p) < 1e-7,
                    "{offset}: maps back"
                );
            }
        }
        // On the axis the analytic circles apply; apart, nothing crosses.
        assert!(Crossing::new((origin + axis, 1.0), (origin, axis, 0.5)).is_none());
        assert!(Crossing::new((origin + side * 3.0, 1.0), (origin, axis, 0.5)).is_none());
    }
}
