//! Placing a part in every cell of a grid: bent to fill the cell, or kept rigid.

use std::str::FromStr;

use glam::{DMat3, DQuat, DVec3};

use super::{PointGrid, bad};
use crate::brep::Brep;
use crate::error::{CoreError, Result};
use crate::geometry::Polyline;
use crate::value::Value;

/// How a part sits in a cell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Placement {
    /// Bend the part so its box fills the cell and its height follows the surface's normals.
    Morph,
    /// Keep the part's shape; scale it evenly so its box fits in the cell.
    Fit,
    /// Keep the part's shape and size; its origin goes to the middle of the cell.
    Rigid,
}

impl FromStr for Placement {
    type Err = CoreError;
    fn from_str(s: &str) -> Result<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "morph" => Ok(Self::Morph),
            "fit" => Ok(Self::Fit),
            "rigid" => Ok(Self::Rigid),
            other => Err(bad(format!("unknown mode '{other}'; use morph, fit or rigid"))),
        }
    }
}

/// The rectangle in the parts' own x and y that stands for one cell.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CellBox {
    pub min: [f64; 2],
    pub max: [f64; 2],
}

impl CellBox {
    /// Between two opposite corners.
    pub fn between(a: DVec3, b: DVec3) -> Result<Self> {
        let (lo, hi) = (a.min(b), a.max(b));
        Self { min: [lo.x, lo.y], max: [hi.x, hi.y] }.check()
    }

    /// Around all the parts together, so parts made to one size keep their places in the cell.
    pub fn around(parts: &[Value]) -> Result<Self> {
        let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
        for part in parts {
            let (a, b) = match part {
                Value::Mesh(m) => bounds(m.vertices()),
                Value::Curve(c) => bounds(c.points()),
                // A mesh of it: a solid's vertices alone miss how far round faces reach.
                Value::Brep(b) => bounds(b.to_mesh_auto()?.vertices()),
                other => return Err(not_a_part(other)),
            };
            lo = lo.min(a);
            hi = hi.max(b);
        }
        Self { min: [lo.x, lo.y], max: [hi.x, hi.y] }.check()
    }

    fn check(self) -> Result<Self> {
        let size = [self.max[0] - self.min[0], self.max[1] - self.min[1]];
        if !size.iter().all(|s| s.is_finite() && *s > 0.0) {
            return Err(bad(
                "the parts have no width or no depth in x and y, so they can't be fitted to a cell; draw them lying in the xy plane with z pointing out of the surface, or set cell_box",
            ));
        }
        Ok(self)
    }

    fn size(&self) -> [f64; 2] {
        [self.max[0] - self.min[0], self.max[1] - self.min[1]]
    }
}

fn bounds(points: &[DVec3]) -> (DVec3, DVec3) {
    points.iter().fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(lo, hi), &p| (lo.min(p), hi.max(p)))
}

fn not_a_part(v: &Value) -> CoreError {
    CoreError::TypeMismatch { expected: "mesh, brep or curve (the part to place)".into(), actual: v.value_type().to_string() }
}

/// A grid's cells, ready to take parts.
pub struct Cells<'a> {
    grid: &'a PointGrid,
    normals: Vec<Vec<DVec3>>,
}

impl<'a> Cells<'a> {
    /// `normals` at the grid's points, or `None` to work them out from the points.
    pub fn new(grid: &'a PointGrid, normals: Option<Vec<Vec<DVec3>>>) -> Result<Self> {
        let normals = match normals {
            None => grid.point_normals(),
            Some(n) => {
                if n.len() != grid.nv + 1 || n.iter().any(|r| r.len() != grid.nu + 1) {
                    return Err(bad("normals needs one normal for each grid point, in the same rows"));
                }
                n.into_iter()
                    .map(|r| {
                        r.into_iter()
                            .map(|v| v.try_normalize().ok_or_else(|| bad("a normal has no length")))
                            .collect::<Result<Vec<_>>>()
                    })
                    .collect::<Result<Vec<_>>>()?
            }
        };
        Ok(Self { grid, normals })
    }

    pub fn count(&self) -> usize {
        self.grid.nu * self.grid.nv
    }

    /// `part` placed in cell `k` (row by row). `scale` stretches a bent part's height, and a
    /// rigid part's whole size.
    pub fn place(&self, part: &Value, k: usize, mode: Placement, cell: Option<&CellBox>, scale: f64) -> Result<Value> {
        if !scale.is_finite() || scale <= 0.0 {
            return Err(bad(format!("scale must be more than 0, got {scale}")));
        }
        let (i, j) = (k % self.grid.nu, k / self.grid.nu);
        let need_box = || cell.ok_or_else(|| bad("no cell box to fit the parts to"));
        if mode == Placement::Morph {
            let bend = self.bend(i, j, need_box()?, scale);
            return Ok(match part {
                Value::Mesh(m) => Value::Mesh(m.with_vertices(m.vertices().iter().map(|&p| bend(p)).collect())?),
                Value::Curve(c) => Value::Curve(Polyline::new(c.points().iter().map(|&p| bend(p)).collect(), c.is_closed())?),
                Value::Brep(_) => {
                    return Err(bad("an exact solid can't be bent to a cell; use mode fit or rigid, or turn it into a mesh with brep_to_mesh"));
                }
                other => return Err(not_a_part(other)),
            });
        }
        let [a, b, c, d] = self.grid.cell(i, j);
        let n = self.grid.cell_normal(i, j);
        let along = (b - a) + (c - d);
        let x = (along - n * along.dot(n)).try_normalize();
        let (Some(x), true) = (x, n != DVec3::ZERO) else {
            return Err(bad(format!("cell {k} has no area to place a part in")));
        };
        let y = n.cross(x);
        let mut size = scale;
        let mut from = DVec3::ZERO;
        if mode == Placement::Fit {
            // The rectangle that fits between the cell's edge middles.
            let cell = need_box()?;
            let [w, h] = cell.size();
            let across = (d - a) + (c - b);
            size *= (0.5 * along.dot(x) / w).min(0.5 * across.dot(y).abs() / h);
            from = DVec3::new(0.5 * (cell.min[0] + cell.max[0]), 0.5 * (cell.min[1] + cell.max[1]), 0.0);
        }
        let to = 0.25 * (a + b + c + d);
        let frame = DMat3::from_cols(x, y, n);
        let put = |p: DVec3| to + frame * ((p - from) * size);
        Ok(match part {
            Value::Mesh(m) => Value::Mesh(m.with_vertices(m.vertices().iter().map(|&p| put(p)).collect())?),
            Value::Curve(c) => Value::Curve(Polyline::new(c.points().iter().map(|&p| put(p)).collect(), c.is_closed())?),
            Value::Brep(b) => Value::Brep(put_brep(b, from, size, frame, to)?),
            other => return Err(not_a_part(other)),
        })
    }

    /// Takes the part's box to the cell: x and y by the cell's corners, z along the normals.
    fn bend(&self, i: usize, j: usize, cell: &CellBox, scale: f64) -> impl Fn(DVec3) -> DVec3 + use<> {
        let [a, b, c, d] = self.grid.cell(i, j);
        let [na, nb, nc, nd] = [self.normals[j][i], self.normals[j][i + 1], self.normals[j + 1][i + 1], self.normals[j + 1][i]];
        let (lo, size) = (cell.min, cell.size());
        move |p: DVec3| {
            let (s, t) = ((p.x - lo[0]) / size[0], (p.y - lo[1]) / size[1]);
            let mix = |a: DVec3, b: DVec3, c: DVec3, d: DVec3| (a * (1.0 - s) + b * s) * (1.0 - t) + (d * (1.0 - s) + c * s) * t;
            mix(a, b, c, d) + mix(na, nb, nc, nd).normalize_or_zero() * (p.z * scale)
        }
    }
}

fn put_brep(b: &Brep, from: DVec3, size: f64, frame: DMat3, to: DVec3) -> Result<Brep> {
    let mut out = b.translate(-from)?;
    if size != 1.0 {
        out = out.scale_about(DVec3::ZERO, DVec3::splat(size))?;
    }
    let (axis, angle) = DQuat::from_mat3(&frame).normalize().to_axis_angle();
    if angle != 0.0 {
        out = out.rotate_axis(DVec3::ZERO, axis, angle.to_degrees())?;
    }
    out.translate(to)
}

