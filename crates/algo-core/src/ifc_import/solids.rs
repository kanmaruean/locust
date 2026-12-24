//! Solids that an IFC file gives by how they are made: profiles swept along a line, round an axis
//! or along a curve, pipes, and the plain CSG blocks, cylinders, cones, pyramids and balls.

use std::f64::consts::TAU;

use glam::{DMat4, DVec2, DVec3};

use super::curves::SAME;
use super::faces::{Triangles, fill};
use super::file::Entity;
use super::profiles::Region;
use super::{Reader, Res};
use crate::geometry::Mesh;

/// A profile's rings carried through `stations` places, each placing the profile's points, and
/// closed with a cap at both ends, or joined end to end when `round`.
fn sweep(
    region: &Region,
    stations: usize,
    round: bool,
    place: impl Fn(usize, DVec2) -> DVec3,
) -> Triangles {
    let mut out = Triangles::default();
    let count = region.rings().map(<[_]>::len).sum::<usize>() as u32;
    for s in 0..stations {
        for ring in region.rings() {
            out.points.extend(ring.iter().map(|&p| place(s, p)));
        }
    }
    let spans = if round { stations } else { stations - 1 };
    for s in 0..spans {
        let (low, high) = (s as u32 * count, ((s + 1) % stations) as u32 * count);
        let mut start = 0;
        for ring in region.rings() {
            let n = ring.len() as u32;
            for i in 0..n {
                let (a, b) = (start + i, start + (i + 1) % n);
                out.faces.push([low + a, low + b, high + b]);
                out.faces.push([low + a, high + b, high + a]);
            }
            start += n;
        }
    }
    if !round {
        let caps = fill(&region.rings().collect::<Vec<_>>());
        let top = (stations as u32 - 1) * count;
        out.faces.extend(caps.iter().map(|&[a, b, c]| [a, c, b]));
        out.faces.extend(caps.iter().map(|f| f.map(|i| i + top)));
    }
    out
}

/// The meshes of a profile's areas as one.
fn joined(parts: Vec<Triangles>) -> Res<Mesh> {
    let meshes = parts
        .into_iter()
        .map(Triangles::into_mesh)
        .collect::<Res<Vec<_>>>()?;
    match meshes.as_slice() {
        [] => Err("a profile has no area".into()),
        [_] => Ok(meshes.into_iter().next().expect("there is one")),
        _ => Mesh::merge(&meshes.iter().collect::<Vec<_>>()).map_err(|e| e.to_string()),
    }
}

/// A line's points with no two at one place, and the unit direction of each piece between them.
fn pieces(points: &[DVec3]) -> Res<(Vec<DVec3>, Vec<DVec3>)> {
    let mut kept: Vec<DVec3> = Vec::with_capacity(points.len());
    for &p in points {
        if kept.last().is_none_or(|q| q.distance(p) > SAME) {
            kept.push(p);
        }
    }
    if kept.len() < 2 {
        return Err("a solid is swept along a line with no length".into());
    }
    let along = kept.windows(2).map(|w| (w[1] - w[0]).normalize()).collect();
    Ok((kept, along))
}

/// Points of `along`'s cross section moved along it onto the plane through `corner` that halves
/// the angle to the next piece.
fn onto_mitre(p: DVec3, corner: DVec3, along: DVec3, next: DVec3) -> DVec3 {
    let normal = along + next;
    let steep = normal.dot(along);
    // A line that turns right back has no mitre.
    if steep < 1e-3 {
        p
    } else {
        p - along * ((p - corner).dot(normal) / steep)
    }
}

impl Reader<'_> {
    /// `IfcExtrudedAreaSolid`, also `Tapered`, which goes over to a second profile.
    pub fn extrusion(&self, e: &Entity) -> Res<Mesh> {
        let place = self.axes_or_none(e, 1)?;
        let along = self
            .direction(e.need(2)?)
            .ok_or("an extrusion has no direction")?;
        let up = along * e.need_number(3)? * self.mm;
        if up.z.abs() < SAME * 1e-2 {
            return Err("an extrusion has no height".into());
        }
        let regions = self.profile(e.need(0)?)?;
        let ends = if e.kind == "IFCEXTRUDEDAREASOLIDTAPERED" {
            self.profile(e.need(4)?)?
        } else {
            regions.clone()
        };
        let same = |a: &Region, b: &Region| a.rings().map(<[_]>::len).eq(b.rings().map(<[_]>::len));
        if regions.len() != ends.len() || !regions.iter().zip(&ends).all(|(a, b)| same(a, b)) {
            return Err(self.unread("IfcExtrudedAreaSolidTapered between unlike profiles"));
        }
        let parts = regions.iter().zip(&ends).map(|(from, to)| {
            let mut out = sweep(from, 2, false, |s, p| {
                if s == 0 {
                    p.extend(0.0)
                } else {
                    p.extend(0.0) + up
                }
            });
            let half = out.points.len() / 2;
            for (p, q) in out.points[half..].iter_mut().zip(to.rings().flatten()) {
                *p = q.extend(0.0) + up;
            }
            out.points
                .iter_mut()
                .for_each(|p| *p = place.transform_point3(*p));
            out
        });
        joined(parts.collect())
    }

    /// `IfcRevolvedAreaSolid`: a profile turned about an axis in its plane.
    pub fn revolution(&self, e: &Entity) -> Res<Mesh> {
        let place = self.axes_or_none(e, 1)?;
        let axis = self.file.get(e.need(2)?)?;
        let center = self.point(axis.need(0)?)?;
        let along = axis
            .link(1)
            .and_then(|d| self.direction(d))
            .unwrap_or(DVec3::Z);
        let angle = e.need_number(3)? * self.radians;
        if angle.abs() < 1e-9 {
            return Err("a revolved solid has no angle".into());
        }
        let round = angle.abs() > TAU - 1e-6;
        let regions = self.profile(e.need(0)?)?;
        let far = regions
            .iter()
            .flat_map(|r| &r.outer)
            .map(|p| (p.extend(0.0) - center).cross(along).length());
        let n = self.arc_pieces(far.fold(SAME, f64::max), angle);
        let stations = if round { n } else { n + 1 };
        let parts = regions.iter().map(|r| {
            sweep(r, stations, round, |s, p| {
                let turn = DMat4::from_axis_angle(along, angle * s as f64 / n as f64);
                place.transform_point3(center + turn.transform_vector3(p.extend(0.0) - center))
            })
        });
        joined(parts.collect())
    }

    /// `IfcSweptDiskSolid`: a round bar or pipe along a line, its bends mitred.
    pub fn pipe(&self, e: &Entity) -> Res<Mesh> {
        let path = self.curve(e.need(0)?)?.swept(e.number(3), e.number(4))?;
        let round = path.is_closed();
        let (points, along) = pieces(&path.points)?;
        let radius = e.need_number(1)? * self.mm;
        let inner = e.number(2).unwrap_or(0.0) * self.mm;
        if radius <= 0.0 {
            return Err("a pipe has no radius".into());
        }
        let n = self.arc_pieces(radius, TAU);
        let ring = |r: f64| {
            (0..n)
                .map(|i| DVec2::from_angle(TAU * i as f64 / n as f64) * r)
                .collect::<Vec<_>>()
        };
        let holes = if inner > SAME && inner < radius {
            vec![ring(inner).into_iter().rev().collect()]
        } else {
            Vec::new()
        };
        let region = Region {
            outer: ring(radius),
            holes,
        };
        let last = along.len() - 1;
        // Axes across the first piece, turned with the line from one piece to the next.
        let start = along[0].any_orthonormal_vector();
        let mut across = vec![(start, along[0].cross(start))];
        for i in 1..along.len() {
            let (x, _) = across[i - 1];
            let turned = glam::DQuat::from_rotation_arc(along[i - 1], along[i]) * x;
            across.push((turned, along[i].cross(turned)));
        }
        let stations = if round {
            points.len() - 1
        } else {
            points.len()
        };
        // On a closed line the axes come back turned; the ring is joined with that turn spread
        // over the line, so its points meet.
        let twist = if round {
            let back = glam::DQuat::from_rotation_arc(along[last], along[0]) * across[last].0;
            back.dot(across[0].1).atan2(back.dot(across[0].0))
        } else {
            0.0
        };
        let out = sweep(&region, stations, round, |s, p| {
            let piece = s.min(last);
            let p = DVec2::from_angle(-twist * s as f64 / stations as f64).rotate(p);
            let at = points[s] + across[piece].0 * p.x + across[piece].1 * p.y;
            let before = if s == 0 && round { last } else { s.max(1) - 1 };
            if s == 0 && !round || s > last {
                at
            } else {
                onto_mitre(at, points[s], along[piece], along[before])
            }
        });
        out.into_mesh()
    }

    /// `IfcFixedReferenceSweptAreaSolid` and `IfcSurfaceCurveSweptAreaSolid`: a profile along a
    /// curve, its x axis kept as near as it can be to a direction, or square to a surface.
    pub fn curve_sweep(&self, e: &Entity) -> Res<Mesh> {
        let place = self.axes_or_none(e, 1)?;
        let path = self.curve(e.need(2)?)?.swept(e.number(3), e.number(4))?;
        let round = path.is_closed();
        let (points, along) = pieces(&path.points)?;
        let last = along.len() - 1;
        let side: Box<dyn Fn(DVec3) -> DVec3> = if e.kind == "IFCSURFACECURVESWEPTAREASOLID" {
            let surface = self.file.get(e.need(5)?)?;
            match surface.kind {
                "IFCPLANE" => {
                    let normal = self.axes(surface.need(0)?)?.transform_vector3(DVec3::Z);
                    Box::new(move |_| normal)
                }
                "IFCSURFACEOFLINEAREXTRUSION" => {
                    let frame = self.axes_or_none(&surface, 1)?;
                    let up = frame.transform_vector3(
                        self.direction(surface.need(2)?)
                            .ok_or("a surface has no direction")?,
                    );
                    Box::new(move |t| t.cross(up))
                }
                other => {
                    return Err(self.unread(&format!(
                        "IfcSurfaceCurveSweptAreaSolid on an {}",
                        super::proper_name(other)
                    )));
                }
            }
        } else {
            let fixed = self
                .direction(e.need(5)?)
                .ok_or("a swept solid has no direction to keep to")?;
            Box::new(move |_| fixed)
        };
        let across = |t: DVec3| -> Res<(DVec3, DVec3)> {
            let x = side(t);
            let x = (x - t * x.dot(t)).try_normalize().filter(|x| x.is_finite());
            let x = x.ok_or("a solid is swept along the direction its profile should keep to")?;
            Ok((x, t.cross(x)))
        };
        let across = along.iter().map(|&t| across(t)).collect::<Res<Vec<_>>>()?;
        let stations = if round {
            points.len() - 1
        } else {
            points.len()
        };
        let parts = self.profile(e.need(0)?)?.into_iter().map(|region| {
            sweep(&region, stations, round, |s, p| {
                let piece = s.min(last);
                let at = points[s] + across[piece].0 * p.x + across[piece].1 * p.y;
                let before = if s == 0 && round { last } else { s.max(1) - 1 };
                let at = if s == 0 && !round || s > last {
                    at
                } else {
                    onto_mitre(at, points[s], along[piece], along[before])
                };
                place.transform_point3(at)
            })
        });
        joined(parts.collect())
    }

    /// The solids of `IfcCsgPrimitive3D`.
    pub fn primitive(&self, e: &Entity) -> Res<Mesh> {
        let place = self.axes(e.need(0)?)?;
        let size = |i: usize| {
            let x = e.need_number(i)? * self.mm;
            if x > 0.0 {
                Ok(x)
            } else {
                Err(format!("{} #{} has no size", e.kind, e.id))
            }
        };
        let ring = |r: f64| {
            let n = self.arc_pieces(r, TAU);
            Region {
                outer: (0..n)
                    .map(|i| DVec2::from_angle(TAU * i as f64 / n as f64) * r)
                    .collect(),
                holes: Vec::new(),
            }
        };
        let block = |x: f64, y: f64| Region {
            outer: vec![
                DVec2::ZERO,
                DVec2::new(x, 0.0),
                DVec2::new(x, y),
                DVec2::new(0.0, y),
            ],
            holes: Vec::new(),
        };
        // Cones and pyramids are swept to a top drawn together in one point.
        let raised = |region: Region, height: f64, tip: Option<DVec2>| {
            sweep(&region, 2, false, |s, p| {
                if s == 0 {
                    p.extend(0.0)
                } else {
                    tip.unwrap_or(p).extend(height)
                }
            })
        };
        let mut out = match e.kind {
            "IFCBLOCK" => raised(block(size(1)?, size(2)?), size(3)?, None),
            "IFCRECTANGULARPYRAMID" => {
                let (x, y) = (size(1)?, size(2)?);
                raised(block(x, y), size(3)?, Some(DVec2::new(x, y) / 2.0))
            }
            "IFCRIGHTCIRCULARCYLINDER" => raised(ring(size(2)?), size(1)?, None),
            "IFCRIGHTCIRCULARCONE" => raised(ring(size(2)?), size(1)?, Some(DVec2::ZERO)),
            "IFCSPHERE" => {
                let r = size(1)?;
                let around = ring(r);
                let up = around.outer.len() / 2;
                let level =
                    |s: usize| (std::f64::consts::PI * (s as f64 / up as f64 - 0.5)).sin_cos();
                sweep(&around, up + 1, false, |s, p| {
                    let (sin, cos) = if s == 0 {
                        (-1.0, 0.0)
                    } else if s == up {
                        (1.0, 0.0)
                    } else {
                        level(s)
                    };
                    (p * cos).extend(r * sin)
                })
            }
            other => return Err(self.unread(other)),
        };
        out.points
            .iter_mut()
            .for_each(|p| *p = place.transform_point3(*p));
        out.into_mesh()
    }
}
