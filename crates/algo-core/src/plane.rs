//! Planes (a point with three square axes) and the rigid moves built from them: mirroring,
//! turning about an axis, and carrying a part from one plane to another.

use glam::{DMat3, DQuat, DVec3};

use crate::error::{CoreError, Result};
use crate::geometry::{Mesh, Polyline};
use crate::value::Value;

fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

fn finite(v: DVec3, context: &'static str) -> Result<DVec3> {
    if v.is_finite() { Ok(v) } else { Err(CoreError::NonFiniteCoordinate { context }) }
}

/// The unit vector along `v`, for any length a double can hold.
pub fn unit(v: DVec3, what: &str) -> Result<DVec3> {
    if !v.is_finite() {
        return Err(bad(format!("{what} must be finite")));
    }
    let largest = v.abs().max_element();
    if largest == 0.0 {
        return Err(bad(format!("{what} has zero length, so it has no direction")));
    }
    // Squaring a very long or very short vector would overflow or vanish, so scale those first.
    let v = if (1e-100..1e100).contains(&largest) { v } else { v / largest };
    Ok(v / v.length())
}

/// Below this share of its length sideways, a direction counts as parallel to the one it is
/// compared with.
const PARALLEL: f64 = 1e-6;

/// A plane in space: an origin and a right-handed set of unit axes, `normal = x_axis × y_axis`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    origin: DVec3,
    x_axis: DVec3,
    normal: DVec3,
}

impl Plane {
    /// The ground plane: x along world X, y along world Y, normal up.
    pub const XY: Self = Self { origin: DVec3::ZERO, x_axis: DVec3::X, normal: DVec3::Z };
    /// Upright, seen from the front: x along world X, y up, normal toward -Y.
    pub const XZ: Self = Self { origin: DVec3::ZERO, x_axis: DVec3::X, normal: DVec3::NEG_Y };
    /// Upright, seen from the right: x along world Y, y up, normal along X.
    pub const YZ: Self = Self { origin: DVec3::ZERO, x_axis: DVec3::Y, normal: DVec3::X };

    /// One of the world planes by name.
    pub fn named(name: &str) -> Result<Self> {
        match name.trim().to_ascii_uppercase().as_str() {
            "XY" => Ok(Self::XY),
            "XZ" => Ok(Self::XZ),
            "YZ" => Ok(Self::YZ),
            _ => Err(bad(format!("unknown plane {name:?}; use \"XY\", \"XZ\" or \"YZ\""))),
        }
    }

    /// The plane through `origin` square to `normal`. The x axis is `x_axis` with its part along
    /// the normal removed; without one it is level, so that the y axis points as far up as it can
    /// (on a level plane, x is world X).
    pub fn new(origin: DVec3, normal: DVec3, x_axis: Option<DVec3>) -> Result<Self> {
        finite(origin, "plane origin")?;
        let normal = unit(normal, "plane normal")?;
        let x = match x_axis {
            Some(x) => {
                let x = unit(x, "plane x_axis")?;
                let flat = x - normal * x.dot(normal);
                if flat.length() < PARALLEL {
                    return Err(bad("plane x_axis is parallel to the normal, so it gives no direction in the plane"));
                }
                flat
            }
            None => {
                let level = DVec3::Z.cross(normal);
                if level.length() < PARALLEL { DVec3::X - normal * normal.x } else { level }
            }
        };
        // Twice, so the axis stays square to the normal even when it started close to it.
        let x = x.normalize();
        let x = (x - normal * x.dot(normal)).normalize();
        Ok(Self { origin, x_axis: x, normal })
    }

    /// The plane through three points: `origin`, a point its x axis runs through, and a point on
    /// the side its y axis points to.
    pub fn from_points(origin: DVec3, x_point: DVec3, y_point: DVec3) -> Result<Self> {
        finite(origin, "plane origin")?;
        let x = unit(x_point - origin, "the direction from `origin` to `x_point`")?;
        let toward = unit(y_point - origin, "the direction from `origin` to `y_point`")?;
        let normal = x.cross(toward);
        if normal.length() < PARALLEL {
            return Err(bad("the three points of a plane lie on one line"));
        }
        Self::new(origin, normal, Some(x))
    }

    pub fn origin(&self) -> DVec3 {
        self.origin
    }

    pub fn x_axis(&self) -> DVec3 {
        self.x_axis
    }

    pub fn y_axis(&self) -> DVec3 {
        self.normal.cross(self.x_axis)
    }

    pub fn normal(&self) -> DVec3 {
        self.normal
    }

    /// The axes as columns: takes directions in the plane's own coordinates to world directions.
    fn axes(&self) -> DMat3 {
        DMat3::from_cols(self.x_axis, self.y_axis(), self.normal)
    }

    /// The point at `x`, `y` along the plane's axes.
    pub fn at(&self, x: f64, y: f64) -> DVec3 {
        self.origin + self.x_axis * x + self.y_axis() * y
    }
}

/// A move that keeps every length: a turn or a reflection, and a shift. It is kept as "`from`
/// goes to `to`, everything else turns around it", so nothing is lost to rounding far from the
/// world origin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RigidMove {
    pub(crate) linear: DMat3,
    pub(crate) from: DVec3,
    pub(crate) to: DVec3,
}

impl RigidMove {
    /// Reflection across `plane`.
    pub fn mirror(plane: &Plane) -> Self {
        let n = plane.normal;
        let linear = DMat3::from_cols(DVec3::X - n * (2.0 * n.x), DVec3::Y - n * (2.0 * n.y), DVec3::Z - n * (2.0 * n.z));
        Self { linear, from: plane.origin, to: plane.origin }
    }

    /// The move that carries plane `from` onto plane `to`, axes onto axes.
    pub fn between(from: &Plane, to: &Plane) -> Self {
        Self { linear: to.axes() * from.axes().transpose(), from: from.origin, to: to.origin }
    }

    /// A turn of `angle_deg` about the line through `center` along `axis`, counter-clockwise when
    /// the axis points at you. Quarter turns about a world axis are exact.
    pub fn rotation(center: DVec3, axis: DVec3, angle_deg: f64) -> Result<Self> {
        finite(center, "rotation center")?;
        let axis = unit(axis, "rotation axis")?;
        if !angle_deg.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "rotation angle" });
        }
        let turn = angle_deg.rem_euclid(360.0);
        let quarter = turn / 90.0;
        let linear = if quarter.fract() == 0.0 {
            let (sin, cos) = [(0.0, 1.0), (1.0, 0.0), (0.0, -1.0), (-1.0, 0.0)][quarter as usize % 4];
            let turned = |v: DVec3| v * cos + axis.cross(v) * sin + axis * (axis.dot(v) * (1.0 - cos));
            DMat3::from_cols(turned(DVec3::X), turned(DVec3::Y), turned(DVec3::Z))
        } else {
            DMat3::from_quat(DQuat::from_axis_angle(axis, turn.to_radians()))
        };
        Ok(Self { linear, from: center, to: center })
    }

    pub fn direction(&self, v: DVec3) -> DVec3 {
        self.linear * v
    }

    pub fn point(&self, p: DVec3) -> DVec3 {
        self.linear * (p - self.from) + self.to
    }

    /// True for a reflection, which turns shapes inside out unless their faces are turned over.
    pub fn is_reflection(&self) -> bool {
        self.linear.determinant() < 0.0
    }

    pub fn curve(&self, c: &Polyline) -> Result<Polyline> {
        Polyline::new(c.points().iter().map(|&p| self.point(p)).collect(), c.is_closed())
    }

    /// The mesh moved, with its colours; a reflection turns the faces over so they still face out.
    pub fn mesh(&self, m: &Mesh) -> Result<Mesh> {
        let flip = self.is_reflection();
        let faces = m.faces().iter().map(|&[a, b, c]| if flip { [a, c, b] } else { [a, b, c] }).collect();
        let out = Mesh::new(m.vertices().iter().map(|&p| self.point(p)).collect(), faces)?;
        match m.face_colors() {
            Some(colors) => out.with_face_colors(colors.to_vec()),
            None => Ok(out),
        }
    }

    /// The plane moved: its origin, normal and x axis go along (after a reflection the y axis is
    /// turned around, since a plane's axes stay right-handed).
    pub fn plane(&self, p: &Plane) -> Result<Plane> {
        Plane::new(self.point(p.origin), self.direction(p.normal), Some(self.direction(p.x_axis)))
    }

    /// Any kind of geometry moved.
    pub fn value(&self, v: &Value) -> Result<Value> {
        Ok(match v {
            Value::Point(p) => Value::Point(finite(self.point(*p), "moved point")?),
            Value::Vector(d) => Value::Vector(finite(self.direction(*d), "moved vector")?),
            Value::Plane(p) => Value::Plane(self.plane(p)?),
            Value::Curve(c) => Value::Curve(self.curve(c)?),
            Value::Mesh(m) => Value::Mesh(self.mesh(m)?),
            Value::Brep(b) => Value::Brep(b.moved(self)?),
            other => {
                return Err(bad(format!(
                    "cannot move a {}; wire in points, vectors, planes, curves, meshes or B-Rep solids (a typed-in list of points is written [[x, y, z]])",
                    other.value_type()
                )));
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: DVec3, b: DVec3) {
        assert!(a.distance(b) < 1e-12, "{a} is not {b}");
    }

    #[test]
    fn default_axes_match_the_named_planes() {
        for (normal, named) in [(DVec3::Z, Plane::XY), (DVec3::NEG_Y, Plane::XZ), (DVec3::X, Plane::YZ)] {
            assert_eq!(Plane::new(DVec3::ZERO, normal * 7.0, None).unwrap(), named);
        }
        close(Plane::XY.y_axis(), DVec3::Y);
        close(Plane::XZ.y_axis(), DVec3::Z);
        close(Plane::YZ.y_axis(), DVec3::Z);
        close(Plane::new(DVec3::ZERO, DVec3::NEG_Z, None).unwrap().x_axis(), DVec3::X);
        // A sloping plane keeps x level and y pointing up the slope.
        let roof = Plane::new(DVec3::ONE, DVec3::new(0.0, -1.0, 1.0), None).unwrap();
        close(roof.x_axis(), DVec3::X);
        close(roof.y_axis(), DVec3::new(0.0, 1.0, 1.0).normalize());
    }

    #[test]
    fn axes_stay_square_and_bad_planes_are_refused() {
        let p = Plane::new(DVec3::ZERO, DVec3::new(1.0, 2.0, 3.0), Some(DVec3::new(1.0, 2.0, 3.0001))).unwrap();
        assert!(p.x_axis().dot(p.normal()).abs() < 1e-15);
        assert!((p.y_axis().length() - 1.0).abs() < 1e-15);
        assert!(Plane::new(DVec3::ZERO, DVec3::ZERO, None).is_err());
        assert!(Plane::new(DVec3::ZERO, DVec3::Z, Some(DVec3::Z * 3.0)).is_err());
        assert!(Plane::from_points(DVec3::ZERO, DVec3::X, DVec3::X * 2.0).is_err());
        assert!(Plane::new(DVec3::ZERO, DVec3::splat(1e200), None).is_ok());
        assert!(Plane::new(DVec3::ZERO, DVec3::splat(1e-200), None).is_ok());
        assert!(Plane::named("ZZ").is_err());
        assert_eq!(Plane::named("xz").unwrap(), Plane::XZ);
        let three = Plane::from_points(DVec3::Z, DVec3::new(2.0, 0.0, 1.0), DVec3::new(5.0, 3.0, 1.0)).unwrap();
        close(three.normal(), DVec3::Z);
        close(three.y_axis(), DVec3::Y);
    }

    #[test]
    fn moves_match_hand_calculation() {
        // Across x + y = 4: (1, 1, 5) goes to (3, 3, 5).
        let m = RigidMove::mirror(&Plane::new(DVec3::new(4.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 0.0), None).unwrap());
        close(m.point(DVec3::new(1.0, 1.0, 5.0)), DVec3::new(3.0, 3.0, 5.0));
        assert!(m.is_reflection());

        let r = RigidMove::rotation(DVec3::new(1.0, 0.0, 0.0), DVec3::Z, 90.0).unwrap();
        assert_eq!(r.point(DVec3::new(3.0, 0.0, 2.0)), DVec3::new(1.0, 2.0, 2.0));
        let r = RigidMove::rotation(DVec3::ZERO, DVec3::Z, -30.0).unwrap();
        close(r.point(DVec3::X), DVec3::new(0.75f64.sqrt(), -0.5, 0.0));

        // From the ground onto a wall: x stays, "up" becomes "out toward the viewer".
        let wall = Plane::new(DVec3::new(10.0, 20.0, 30.0), DVec3::NEG_Y, None).unwrap();
        let o = RigidMove::between(&Plane::XY, &wall);
        assert!(!o.is_reflection());
        close(o.point(DVec3::new(1.0, 2.0, 3.0)), DVec3::new(11.0, 17.0, 32.0));
        let there = o.plane(&Plane::XY).unwrap();
        close(there.normal(), wall.normal());
        close(there.origin(), wall.origin());
    }

    #[test]
    fn a_far_away_part_keeps_its_size() {
        let far = DVec3::new(6.0e8, 1.5e9, 0.0);
        let from = Plane::new(far, DVec3::Z, None).unwrap();
        let o = RigidMove::between(&from, &Plane::XY);
        assert_eq!(o.point(far + DVec3::new(0.25, 0.5, 0.0)), DVec3::new(0.25, 0.5, 0.0));
    }

    mod solids {
        use super::*;
        use crate::brep::{Brep, write_step};
        use crate::finish::{edge_list, face_list, fillet, measure, offset, select_edges, shell};
        use crate::step_import::read_step;
        use truck_modeling::{SquareMatrix, Surface};

        fn flat(p: &[(f64, f64)]) -> Polyline {
            Polyline::new(p.iter().map(|&(x, y)| DVec3::new(x, y, 0.0)).collect(), true).unwrap()
        }

        /// One solid of each kind of surface, none of them symmetric about the test planes.
        fn samples() -> Vec<(&'static str, Brep)> {
            let hole = Polyline::polygon(DVec3::new(2.0, 2.0, 0.0), 1.0, 5).unwrap();
            let l = flat(&[(0., 0.), (10., 0.), (10., 4.), (4., 4.), (4., 9.), (0., 9.)]);
            let block = Brep::box_centered(DVec3::new(5.0, 3.0, 2.0), DVec3::new(10.0, 6.0, 4.0)).unwrap();
            let profile = Polyline::new(
                vec![DVec3::new(2., 0., 0.), DVec3::new(5., 0., 1.), DVec3::new(3., 0., 4.)],
                true,
            )
            .unwrap();
            let ring = |r: f64, z: f64| Polyline::polygon(DVec3::new(z, 0.0, z), r, 6).unwrap();
            let legs: Vec<Polyline> = [DVec3::X, DVec3::new(0.3, 1.0, 0.0), DVec3::new(-0.5, -0.4, 1.0)]
                .iter()
                .map(|d| Polyline::new(vec![DVec3::ZERO, *d * 10.0], false).unwrap())
                .collect();
            vec![
                ("plate", Brep::extrude_curve_with_holes(&l, &[hole], DVec3::new(1.0, 0.0, 3.0)).unwrap()),
                ("cylinder", Brep::cylinder(DVec3::new(3.0, 1.0, 0.0), 2.0, 5.0).unwrap()),
                ("sphere", Brep::sphere(DVec3::new(4.0, 0.0, 1.0), 3.0).unwrap()),
                ("ring", Brep::revolve_curve(&profile, DVec3::ZERO, DVec3::Z, 360.0).unwrap()),
                ("wedge", Brep::revolve_curve(&profile, DVec3::ZERO, DVec3::Z, 100.0).unwrap()),
                ("loft", Brep::loft_curves(&[ring(3.0, 0.0), ring(2.0, 3.0), ring(4.0, 6.0)]).unwrap()),
                ("joint", Brep::pipe_network_merged(&legs, 1.0, 1.6, 0.01).unwrap().remove(0)),
                (
                    "drilled block",
                    block.difference(&Brep::cylinder(DVec3::new(7.0, 3.0, -1.0), 1.5, 9.0).unwrap(), 0.01).unwrap(),
                ),
            ]
        }

        fn signed_volume(m: &Mesh) -> f64 {
            let v = m.vertices();
            m.faces().iter().map(|f| v[f[0] as usize].dot(v[f[1] as usize].cross(v[f[2] as usize]))).sum::<f64>() / 6.0
        }

        #[test]
        fn mirrored_and_placed_solids_stay_exact_and_face_out() {
            let slope = Plane::new(DVec3::new(-3.0, 1.0, 2.0), DVec3::new(1.0, 2.0, -0.5), None).unwrap();
            let moves = [
                RigidMove::mirror(&Plane::YZ),
                RigidMove::mirror(&slope),
                RigidMove::between(&Plane::XY, &slope),
                RigidMove::rotation(DVec3::X, DVec3::new(1.0, 1.0, 1.0), 77.0).unwrap(),
            ];
            // Meshing round faces finely takes seconds each, so side by side.
            std::thread::scope(|threads| {
                for (name, solid) in samples() {
                    threads.spawn(move || check_moves(name, &solid, &moves));
                }
            });
        }

        fn check_moves(name: &str, solid: &Brep, moves: &[RigidMove]) {
            let before = measure(solid, None).unwrap();
            for (k, by) in moves.iter().enumerate() {
                if name == "joint" && k != 1 {
                    continue; // its many faces take long to mesh
                }
                let moved = solid.moved(by).unwrap();
                let what = format!("{name}, move {k}");
                let after = measure(&moved, None).unwrap();
                assert!((after.volume - before.volume).abs() < 1e-6 * before.volume, "{what}: {} vs {}", after.volume, before.volume);
                assert!((after.area - before.area).abs() < 1e-6 * before.area, "{what}: area {} vs {}", after.area, before.area);
                assert!(after.centroid.distance(by.point(before.centroid)) < 1e-5, "{what}: {} vs {}", after.centroid, by.point(before.centroid));
                let mesh = moved.to_mesh(0.05).unwrap();
                assert!(mesh.stats().is_watertight, "{what}");
                assert!((signed_volume(&mesh) - before.volume).abs() < 0.05 * before.volume, "{what}");

                // STEP has no reflected surfaces, so none may be left in the solid. (Files of all
                // these solids were checked in OpenCascade; reading one back here is slow.)
                for face in moved.solid().boundaries().iter().flat_map(|shell| shell.face_iter()) {
                    if let Surface::RevolutedCurve(turned) = face.surface() {
                        assert!(turned.transform().determinant() > 0.0, "{what}");
                    }
                }
                if (name, k) == ("wedge", 1) {
                    let mut step = Vec::new();
                    write_step(&[&moved], &mut step).unwrap();
                    let read = read_step(std::str::from_utf8(&step).unwrap(), 1.0).unwrap();
                    assert_eq!((read.breps.len(), read.meshes.len()), (1, 0), "{what}: {:?}", read.notes);
                    let back = measure(&read.breps[0], None).unwrap();
                    assert!((back.volume - before.volume).abs() < 1e-6 * before.volume, "{what} from STEP");
                }
            }
        }

        #[test]
        fn mirrored_solids_take_booleans_and_finishing() {
            let across = RigidMove::mirror(&Plane::new(DVec3::new(-1.0, 0.0, 0.0), DVec3::X, None).unwrap());
            let block = Brep::box_centered(DVec3::new(4.0, 0.0, 0.0), DVec3::new(10.0, 6.0, 4.0)).unwrap();
            let bore = Brep::cylinder(DVec3::new(5.0, 0.0, -5.0), 1.5, 10.0).unwrap();
            let half = block.difference(&bore, 0.01).unwrap();
            let mirrored = half.moved(&across).unwrap();
            let volume = |b: &Brep| measure(b, None).unwrap().volume;
            let one = 240.0 - std::f64::consts::PI * 2.25 * 4.0;
            assert!((volume(&mirrored) - one).abs() < 1e-4, "{} {} {one}", volume(&half), volume(&mirrored));
            // The halves share the face at x = -1 and join into one part.
            let whole = half.union(&mirrored, 0.01).unwrap();
            assert!((volume(&whole) - 2.0 * one).abs() < 1e-4, "{}", volume(&whole));
            let other_bore = bore.moved(&across).unwrap();
            let drilled = block.moved(&across).unwrap().difference(&other_bore, 0.01).unwrap();
            assert!((volume(&drilled) - one).abs() < 1e-4);
            let both = half.intersection(&mirrored.translate(DVec3::X * 4.0).unwrap(), 0.01).unwrap();
            assert!((volume(&both) - 4.0 * 24.0).abs() < 1e-4, "{}", volume(&both));

            let l = flat(&[(0., 0.), (10., 0.), (10., 3.), (3., 3.), (3., 10.), (0., 10.)]);
            let prism = Brep::extrude_curve(&l, DVec3::Z * 4.0).unwrap();
            let turned = prism.moved(&across).unwrap();
            let all = |b: &Brep| select_edges(&edge_list(b).unwrap(), "parallel:z", &[]).unwrap();
            let round = |b: &Brep| volume(&fillet(b, &all(b), 0.8).unwrap());
            assert!((round(&prism) - round(&turned)).abs() < 1e-9);
            assert!((volume(&offset(&prism, 0.5).unwrap()) - volume(&offset(&turned, 0.5).unwrap())).abs() < 1e-9);
            let top = |b: &Brep| {
                let up = |f: &&crate::finish::FaceInfo| f.normal.is_some_and(|n| n.z > 0.9);
                vec![face_list(b).unwrap().iter().find(up).unwrap().index]
            };
            let tray = |b: &Brep| volume(&shell(b, 0.5, &top(b)).unwrap());
            assert!((tray(&prism) - tray(&turned)).abs() < 1e-9);
        }

        #[test]
        fn a_mirrored_mesh_faces_out_and_keeps_its_colours() {
            let b = Mesh::box_centered(DVec3::new(3.0, 0.0, 0.0), DVec3::new(2.0, 3.0, 4.0)).unwrap();
            let colors: Vec<[u8; 3]> = (0..12).map(|i| [i, 0, 0]).collect();
            let m = RigidMove::mirror(&Plane::YZ).mesh(&b.clone().with_face_colors(colors.clone()).unwrap()).unwrap();
            assert!((signed_volume(&m) - 24.0).abs() < 1e-12);
            assert_eq!(m.face_colors(), Some(&colors[..]));
            assert_eq!(m.bbox().unwrap().min[0], -4.0);
        }
    }
}
