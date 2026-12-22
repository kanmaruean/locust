//! Circular arcs, by plane and angles, through three points, or from a start direction. They
//! come out as polylines with every point on the true circle.

use std::f64::consts::TAU;

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::Polyline;
use crate::plane::{Plane, unit};

fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Below this angle (in radians, against the chord) an arc can't be told from a straight line.
const STRAIGHT: f64 = 1e-9;

/// Part of a circle: it starts at `center + radius * start` and turns toward `side`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Arc {
    pub center: DVec3,
    pub radius: f64,
    /// Unit direction from the center to the start point.
    start: DVec3,
    /// Unit direction of travel at the start.
    side: DVec3,
    /// Angle turned, in radians, more than 0 and at most a full turn.
    sweep: f64,
    /// Where an arc given by its end point must end.
    end: Option<DVec3>,
}

impl Arc {
    /// Around the origin of `plane`, from `start_deg` (measured from its x axis toward its y axis)
    /// on through `sweep_deg`. A sweep of 360 or -360 is a full circle.
    pub fn on_plane(plane: &Plane, radius: f64, start_deg: f64, sweep_deg: f64) -> Result<Self> {
        if !radius.is_finite() || radius <= 0.0 {
            return Err(bad(format!("arc radius must be > 0, got {radius}")));
        }
        if !start_deg.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "arc start angle" });
        }
        if !sweep_deg.is_finite() || sweep_deg == 0.0 || sweep_deg.abs() > 360.0 {
            return Err(bad(format!("arc sweep must be from -360 to 360 degrees and not 0, got {sweep_deg}")));
        }
        let (sin, cos) = start_deg.rem_euclid(360.0).to_radians().sin_cos();
        let (x, y) = (plane.x_axis(), plane.y_axis());
        Ok(Self {
            center: plane.origin(),
            radius,
            start: x * cos + y * sin,
            side: (y * cos - x * sin) * sweep_deg.signum(),
            sweep: sweep_deg.abs().to_radians(),
            end: None,
        })
    }

    /// From `start` through `through` to `end`.
    pub fn through(start: DVec3, through: DVec3, end: DVec3) -> Result<Self> {
        let (a, b) = (through - start, end - start);
        let (ua, ub) = (unit(a, "the step from `start` to `through`")?, unit(b, "the step from `start` to `end`")?);
        unit(end - through, "the step from `through` to `end`")?;
        if ua.cross(ub).length() < STRAIGHT {
            return Err(bad("the three points of the arc lie on one straight line; use `line` or `polyline`"));
        }
        let n = a.cross(b);
        let to_center = (b * a.length_squared() - a * b.length_squared()).cross(n) / (2.0 * n.length_squared());
        Self::ending(start, to_center, n.normalize().cross(-to_center), end)
    }

    /// From `start`, leaving along `direction`, to `end`.
    pub fn tangent(start: DVec3, direction: DVec3, end: DVec3) -> Result<Self> {
        let d = unit(direction, "arc direction")?;
        let chord = end - start;
        let c = unit(chord, "the step from `start` to `end`")?;
        let aside = c - d * c.dot(d);
        if aside.length() < STRAIGHT {
            return Err(bad(if c.dot(d) > 0.0 {
                "`end` lies straight ahead of `start` along `direction`, so the arc is a straight line; use `line`"
            } else {
                "`end` lies straight behind `start`, so no arc leaves along `direction` and gets there"
            }));
        }
        let n = aside.normalize();
        let to_center = n * (chord.length_squared() / (2.0 * chord.dot(n)));
        Self::ending(start, to_center, d, end)
    }

    fn ending(start: DVec3, to_center: DVec3, side: DVec3, end: DVec3) -> Result<Self> {
        let center = start + to_center;
        let radius = to_center.length();
        if !center.is_finite() || !radius.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "arc center" });
        }
        let u = -to_center.normalize();
        let v = side.normalize();
        let e = end - center;
        let sweep = e.dot(v).atan2(e.dot(u)).rem_euclid(TAU);
        Ok(Self { center, radius, start: u, side: v, sweep, end: Some(end) })
    }

    pub fn sweep_deg(&self) -> f64 {
        self.sweep.to_degrees()
    }

    /// The arc as `segments` equal chords; a full circle comes out closed.
    pub fn polyline(&self, segments: usize) -> Result<Polyline> {
        let full = self.end.is_none() && self.sweep >= TAU * (1.0 - 1e-12);
        let least = if full { 3 } else { 1 };
        if segments < least {
            return Err(bad(format!("an arc needs at least {least} segments here, got {segments}")));
        }
        let count = if full { segments } else { segments + 1 };
        let mut points: Vec<DVec3> = (0..count)
            .map(|i| {
                let (sin, cos) = (self.sweep * i as f64 / segments as f64).sin_cos();
                self.center + (self.start * cos + self.side * sin) * self.radius
            })
            .collect();
        if let (Some(end), Some(last)) = (self.end, points.last_mut()) {
            *last = end;
        }
        Polyline::new(points, full)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: DVec3, b: DVec3) {
        assert!(a.distance(b) < 1e-12, "{a} is not {b}");
    }

    #[test]
    fn arcs_by_angle_start_and_end_where_they_should() {
        let quarter = Arc::on_plane(&Plane::XY, 2.0, 0.0, 90.0).unwrap().polyline(8).unwrap();
        assert_eq!(quarter.points().len(), 9);
        assert!(!quarter.is_closed());
        close(quarter.points()[0], DVec3::X * 2.0);
        close(quarter.points()[8], DVec3::Y * 2.0);
        close(quarter.points()[4], DVec3::new(2f64.sqrt(), 2f64.sqrt(), 0.0));
        let back = Arc::on_plane(&Plane::XZ, 1.0, 90.0, -180.0).unwrap().polyline(2).unwrap();
        close(back.points()[0], DVec3::Z);
        close(back.points()[1], DVec3::X);
        close(back.points()[2], DVec3::NEG_Z);
        let circle = Arc::on_plane(&Plane::XY, 1.0, 0.0, 360.0).unwrap().polyline(64).unwrap();
        assert!(circle.is_closed());
        assert_eq!(circle.points().len(), 64);
        assert!((circle.length().unwrap() - 128.0 * (TAU / 128.0).sin()).abs() < 1e-12);
        assert!(Arc::on_plane(&Plane::XY, 0.0, 0.0, 90.0).is_err());
        assert!(Arc::on_plane(&Plane::XY, 1.0, 0.0, 0.0).is_err());
        assert!(Arc::on_plane(&Plane::XY, 1.0, 0.0, 361.0).is_err());
    }

    #[test]
    fn three_point_arcs_go_the_long_way_round_when_asked() {
        let arc = Arc::through(DVec3::X, DVec3::Y, DVec3::NEG_X).unwrap();
        close(arc.center, DVec3::ZERO);
        assert!((arc.radius - 1.0).abs() < 1e-12 && (arc.sweep_deg() - 180.0).abs() < 1e-9);
        // The same ends through the bottom, and three quarters of a circle.
        close(Arc::through(DVec3::X, DVec3::NEG_Y, DVec3::NEG_X).unwrap().polyline(2).unwrap().points()[1], DVec3::NEG_Y);
        let long = Arc::through(DVec3::X, DVec3::NEG_X, DVec3::NEG_Y).unwrap();
        assert!((long.sweep_deg() - 270.0).abs() < 1e-9);
        // 3-4-5: a chord of 8 with a rise of 2 has radius (4² + 2²) / (2 * 2) = 5.
        let flat = Arc::through(DVec3::ZERO, DVec3::new(4.0, 0.0, 2.0), DVec3::new(8.0, 0.0, 0.0)).unwrap();
        assert!((flat.radius - 5.0).abs() < 1e-12);
        close(flat.center, DVec3::new(4.0, 0.0, -3.0));
        assert!(Arc::through(DVec3::ZERO, DVec3::X, DVec3::X * 2.0).is_err());
        assert!(Arc::through(DVec3::ZERO, DVec3::X, DVec3::ZERO).is_err());
    }

    #[test]
    fn tangent_arcs_leave_along_the_direction() {
        let arc = Arc::tangent(DVec3::ZERO, DVec3::Y * 3.0, DVec3::new(4.0, 0.0, 0.0)).unwrap();
        close(arc.center, DVec3::X * 2.0);
        assert!((arc.sweep_deg() - 180.0).abs() < 1e-9);
        let quarter = Arc::tangent(DVec3::ZERO, DVec3::X, DVec3::new(3.0, 0.0, 3.0)).unwrap();
        assert!((quarter.radius - 3.0).abs() < 1e-12 && (quarter.sweep_deg() - 90.0).abs() < 1e-9);
        // Behind the start: more than half a turn.
        let long = Arc::tangent(DVec3::ZERO, DVec3::X, DVec3::new(-1.0, 1.0, 0.0)).unwrap();
        assert!((long.sweep_deg() - 270.0).abs() < 1e-9);
        assert!(Arc::tangent(DVec3::ZERO, DVec3::X, DVec3::X).is_err());
        assert!(Arc::tangent(DVec3::ZERO, DVec3::X, DVec3::NEG_X).is_err());
    }
}
