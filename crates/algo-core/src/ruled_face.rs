//! Meshing faces within the chord tolerance: those swept by a straight line (cut cylinders, cones
//! and flat rings, and the twisted patches of a loft), and those swept by a curve turned around an
//! axis, such as a ball's.
//!
//! Truck puts points inside a face where its surface bends, and misses the first two.
//!
//! A line turned around an axis is straight along one parameter, so such a face gets no points
//! inside: its triangles only join boundary points, chosen by distance in (u, v). A face with its
//! boundary straight across comes out right, but on a cut one many triangles reach over several
//! steps of the turn, and their chords cut through the solid by the same amount at any tolerance.
//! Flipping the sides inside the mesh to the diagonal nearer the surface is enough: the boundary
//! is divided to the tolerance all around the turn, so every point has another near its own ruling
//! to join. This is done on the face [`Unrolled`] flat, where a chord runs straight. In (u, v) it
//! bends on a cone, and a triangle that looks sound there can lie folded over in space.
//!
//! A patch between four corners is straight along both parameters. Truck divides a patch until it
//! is near the blend of its corners, which this one is from the start, so a twisted patch becomes
//! two triangles at any tolerance. Its edges are straight, so the points it lacks are all inside:
//! sides that stray are split, and flipped, until none does.
//!
//! A curve turned around an axis gets a grid of points, close enough together along each parameter
//! but not across the grid's squares, and beside a cut triangles reach from the boundary over
//! several squares. Those points are replaced by evenly spaced ones (`even_points.rs`), which
//! takes fewer. The few sides that still stray are flipped and split.
//!
//! The sides along the boundary stay as they are, so a face still meets its neighbours.

use std::collections::HashMap;

use truck_meshalgo::prelude::{Faces, PolygonMesh, StandardAttributes, StandardVertex};
use truck_modeling::{
    BoundedCurve, InnerSpace, ParametricCurve, ParametricSurface, ParametricSurface3D, Point3,
    Shell, Surface, Vector2, Vector3,
};

use crate::brep::MeshedShell;

/// A flip has to bring the mesh nearer the surface by this part of the tolerance, so that
/// rounding can't flip a side back and forth.
const LEAST_GAIN: f64 = 1e-3;

/// Boundary points this near a cone's axis are its tip (truck's own tolerance).
const TIP_RADIUS: f64 = 1e-6;

/// How deep a triangle's middle lies under a ball, at the least, as a part of its deepest point
/// (the centre of the circle through its corners), when that isn't on a side.
const MIDDLE_DEPTH: f64 = 8.0 / 9.0;

/// Times the sides of a twisted or round face that still stray are split. The halves of a side
/// stray a quarter as far as it did, so a face takes far fewer; the limit is for rounding.
const SPLIT_ROUNDS: usize = 20;

/// Meshes again the faces of `shell` swept by a straight line whose mesh in `meshed` strays from
/// the surface by more than `tol` between its points, or folds over itself.
pub(crate) fn mesh_ruled_faces(shell: &Shell, meshed: &MeshedShell, tol: f64) {
    bring_near(shell, meshed, tol, false);
}

/// The same for the faces swept by a curve turned around an axis, such as a ball's.
pub(crate) fn mesh_curved_faces(shell: &Shell, meshed: &MeshedShell, tol: f64) {
    bring_near(shell, meshed, tol, true);
}

fn bring_near(shell: &Shell, meshed: &MeshedShell, tol: f64, curved: bool) {
    for (face, meshed_face) in shell.face_iter().zip(meshed.face_iter()) {
        let surface = face.surface();
        let mesh = meshed_face
            .surface()
            .and_then(|poly| FaceMesh::new(&surface, &poly))
            .filter(|mesh| matches!(mesh.layout, Layout::Curved) == curved)
            .and_then(|mesh| if curved { mesh.laid_evenly(tol) } else { mesh.brought_near(tol) });
        if let Some(mesh) = mesh {
            meshed_face.set_surface(Some(mesh.into_polygon()));
        }
    }
}

/// A cylinder, cone or flat ring cut open and laid flat, lengths kept (before the surface's own
/// transform). The tip of a cone lands on the origin.
struct Unrolled {
    u0: f64,
    /// The turn that lies along the x axis.
    middle: f64,
    /// Length along the line per `u`, and the radius at `u0`.
    pace: f64,
    radius: f64,
    /// Radius gained per length along the line: 0 on a cylinder, 1 or -1 on a flat ring.
    widening: f64,
}

impl Unrolled {
    /// `None` unless `surface` is a straight line, in one plane with the axis, turned around it.
    fn new(surface: &Surface, middle: f64) -> Option<Self> {
        let Surface::RevolutedCurve(turned) = surface else {
            return None;
        };
        let (line, origin) = (turned.entity().entity_curve(), turned.entity().origin());
        let axis = turned.entity().axis().normalize();
        let (u0, u1) = line.range_tuple();
        let (start, end) = (line.subs(u0), line.subs(u1));
        let length = (end - start).magnitude();
        let straight = [0.25, 0.5, 0.75].iter().all(|&s| {
            let off = line.subs(u0 + (u1 - u0) * s) - (start + (end - start) * s);
            off.magnitude() <= 1e-9 * length
        });
        let across = |p: Point3| (p - origin) - axis * axis.dot(p - origin);
        let (from, to) = (across(start), across(end));
        let widest = from.magnitude().max(to.magnitude());
        // A tip lies a hair to either side of the axis, and a file's numbers are rounded.
        let hair = 1e-6 * widest * widest;
        let askew = from.cross(to).magnitude() > hair || from.dot(to) < -hair;
        if !straight || askew || length <= 0.0 || widest <= TIP_RADIUS {
            return None;
        }
        let widening = (to.magnitude() - from.magnitude()) / length;
        Some(Self {
            u0,
            middle,
            pace: length / (u1 - u0),
            radius: from.magnitude(),
            // Closer to a cylinder than this, a cone's tip is too far off to measure from.
            widening: if widening.abs() < 1e-7 { 0.0 } else { widening },
        })
    }

    fn radius_at(&self, uv: Vector2) -> f64 {
        self.radius + self.widening * self.pace * (uv.x - self.u0)
    }

    fn is_tip(&self, uv: Vector2) -> bool {
        self.widening != 0.0 && self.radius_at(uv).abs() <= TIP_RADIUS
    }

    fn flat(&self, uv: Vector2) -> Vector2 {
        let turn = uv.y - self.middle;
        if self.widening == 0.0 {
            return Vector2::new(self.pace * (uv.x - self.u0), self.radius * turn);
        }
        // Negative where the line runs towards the tip, which keeps the sense of (u, v).
        let from_tip = self.radius_at(uv) / self.widening;
        let (sin, cos) = (self.widening * turn).sin_cos();
        Vector2::new(from_tip * cos, from_tip * sin)
    }

    fn uv(&self, flat: Vector2) -> Vector2 {
        if self.widening == 0.0 {
            return Vector2::new(self.u0 + flat.x / self.pace, self.middle + flat.y / self.radius);
        }
        let sense = self.widening.signum();
        let from_tip = sense * flat.magnitude();
        let turn = (sense * flat.y).atan2(sense * flat.x) / self.widening;
        let along = from_tip - self.radius / self.widening;
        Vector2::new(self.u0 + along / self.pace, self.middle + turn)
    }
}

/// Where a face's points lie on a plane, for telling which triangles are sound.
enum Layout {
    Unrolled(Unrolled),
    /// A patch between four corners: its parameters.
    Patch,
    /// A curve turned around an axis: its parameters.
    Curved,
}

impl Layout {
    /// `None` for any other surface.
    fn new(surface: &Surface, middle: f64) -> Option<Self> {
        match surface {
            Surface::BSplineSurface(patch) => {
                let corners = patch.control_points();
                (corners.len() == 2 && corners[0].len() == 2).then_some(Self::Patch)
            }
            Surface::RevolutedCurve(_) => {
                Some(Unrolled::new(surface, middle).map_or(Self::Curved, Self::Unrolled))
            }
            _ => None,
        }
    }

    fn flat(&self, uv: Vector2) -> Vector2 {
        match self {
            Self::Unrolled(unrolled) => unrolled.flat(uv),
            Self::Patch | Self::Curved => uv,
        }
    }

    fn uv(&self, flat: Vector2) -> Vector2 {
        match self {
            Self::Unrolled(unrolled) => unrolled.uv(flat),
            Self::Patch | Self::Curved => flat,
        }
    }

    fn is_tip(&self, uv: Vector2) -> bool {
        match self {
            Self::Unrolled(unrolled) => unrolled.is_tip(uv),
            Self::Patch | Self::Curved => false,
        }
    }
}

/// One face's triangles, counter-clockwise in (u, v), with the triangle on each directed side.
struct FaceMesh<'a> {
    surface: &'a Surface,
    layout: Layout,
    positions: Vec<Point3>,
    uvs: Vec<Vector2>,
    normals: Vec<Vector3>,
    flat: Vec<Vector2>,
    triangles: Vec<[usize; 3]>,
    sides: HashMap<(usize, usize), usize>,
    tip: Option<usize>,
    /// Whether the triangles came clockwise, and go back that way.
    clockwise: bool,
    /// Areas on the flat face below this are rounding.
    least_area: f64,
}

impl<'a> FaceMesh<'a> {
    /// `None` for a surface no straight line sweeps, and for a mesh that isn't plain triangles,
    /// each side used once each way, with a parameter and a normal for every position.
    fn new(surface: &'a Surface, poly: &PolygonMesh) -> Option<Self> {
        let count = poly.positions().len();
        if !matches!(surface, Surface::RevolutedCurve(_) | Surface::BSplineSurface(_))
            || poly.tri_faces().len() != poly.faces().len()
            || poly.uv_coords().len() != count
            || poly.normals().len() != count
        {
            return None;
        }
        let uvs = poly.uv_coords().clone();
        let (low, high) = uvs
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), uv| (low.min(uv.y), high.max(uv.y)));
        let layout = Layout::new(surface, (low + high) * 0.5)?;
        if let Layout::Unrolled(unrolled) = &layout
            && (high - low) * unrolled.widening.abs() > 6.0
        {
            // Laid flat it would close up on itself.
            return None;
        }
        // A cone's tip is one point in space but a whole side in (u, v), with a point at each end.
        let at_tip: Vec<bool> = uvs.iter().map(|&uv| layout.is_tip(uv)).collect();
        let tip = at_tip.iter().position(|&at_tip| at_tip);
        let flat: Vec<Vector2> = uvs
            .iter()
            .zip(&at_tip)
            .map(|(&uv, &at_tip)| if at_tip { Vector2::new(0.0, 0.0) } else { layout.flat(uv) })
            .collect();
        let size = flat.iter().map(|p| (p - flat[0]).magnitude2()).fold(0.0, f64::max);
        let mut mesh = Self {
            surface,
            layout,
            positions: poly.positions().clone(),
            normals: poly.normals().clone(),
            flat,
            triangles: Vec::with_capacity(poly.tri_faces().len()),
            sides: HashMap::with_capacity(poly.tri_faces().len() * 3),
            tip,
            clockwise: false,
            least_area: 1e-12 * size,
            uvs,
        };
        let mut turn = 0.0;
        for triangle in poly.tri_faces() {
            if triangle.iter().any(|v| v.uv != Some(v.pos) || v.nor != Some(v.pos)) {
                return None;
            }
            // Truck winds each triangle by its normal in space, which a folded one has wrong and
            // one with two corners at the tip doesn't have. In (u, v) all are sound.
            let mut corners = triangle.map(|v| v.pos);
            let [a, b, c] = corners.map(|i| mesh.uvs[i]);
            let [p, q, r] = corners.map(|i| mesh.positions[i]);
            let area = (q - p).cross(r - p).magnitude();
            if (b - a).perp_dot(c - a) < 0.0 {
                corners.swap(1, 2);
                turn -= area;
            } else {
                turn += area;
            }
            let corners = corners.map(|i| if at_tip[i] { tip.unwrap_or(i) } else { i });
            let sides = sides_of(corners);
            if sides.iter().any(|(a, b)| a == b) {
                continue;
            }
            if sides.iter().any(|side| mesh.sides.contains_key(side)) {
                return None;
            }
            mesh.add_triangle(corners);
        }
        mesh.clockwise = turn < 0.0;
        Some(mesh)
    }

    fn into_polygon(mut self) -> PolygonMesh {
        // Each triangle at the tip gets a parameter there straight up from its other corners.
        let mut triangles: Vec<[StandardVertex; 3]> = Vec::with_capacity(self.triangles.len());
        for corners in std::mem::take(&mut self.triangles) {
            let mut triangle = corners.map(|i| StandardVertex::from((i, Some(i), Some(i))));
            if let Some(k) = corners.iter().position(|&i| Some(i) == self.tip) {
                let [p, q] = [1, 2].map(|step| self.uvs[corners[(k + step) % 3]]);
                let uv = Vector2::new(self.uvs[corners[k]].x, (p.y + q.y) * 0.5);
                triangle[k].uv = Some(self.uvs.len());
                triangle[k].nor = Some(self.normals.len());
                self.uvs.push(uv);
                self.normals.push(self.surface.normal(uv.x, uv.y));
            }
            if self.clockwise {
                triangle.swap(1, 2);
            }
            triangles.push(triangle);
        }
        PolygonMesh::new(
            StandardAttributes {
                positions: self.positions,
                uv_coords: self.uvs,
                normals: self.normals,
            },
            Faces::from_iter(triangles),
        )
    }

    fn add_triangle(&mut self, corners: [usize; 3]) {
        self.triangles.push(corners);
        self.set(self.triangles.len() - 1, corners);
    }

    /// Makes `corners` the triangle at `index`, and the one on each of its sides.
    fn set(&mut self, index: usize, corners: [usize; 3]) {
        self.triangles[index] = corners;
        for side in sides_of(corners) {
            self.sides.insert(side, index);
        }
    }

    /// The triangles left and right of the side from `a` to `b`, each with its third corner;
    /// `None` on the boundary.
    fn across(&self, (a, b): (usize, usize)) -> Option<[(usize, usize); 2]> {
        let third = |side: (usize, usize)| {
            let index = *self.sides.get(&side)?;
            let corner = self.triangles[index].into_iter().find(|&c| c != side.0 && c != side.1)?;
            Some((index, corner))
        };
        Some([third((a, b))?, third((b, a))?])
    }

    /// Twice a triangle's area on the flat face, negative when it is folded over.
    fn area(&self, corners: [usize; 3]) -> f64 {
        let [a, b, c] = corners.map(|i| self.flat[i]);
        (b - a).perp_dot(c - a)
    }

    fn is_folded(&self) -> bool {
        self.triangles.iter().any(|&corners| self.area(corners) < -self.least_area)
    }

    /// How far the side from `a` to `b` lies above or below the surface, a part `at` of the way.
    fn gap(&self, (a, b): (usize, usize), at: f64) -> f64 {
        let point = self.positions[a] + (self.positions[b] - self.positions[a]) * at;
        self.off(point, self.flat[a] + (self.flat[b] - self.flat[a]) * at)
    }

    /// How far `point` lies above or below the surface at `flat`.
    fn off(&self, point: Point3, flat: Vector2) -> f64 {
        let uv = self.layout.uv(flat);
        (point - self.surface.subs(uv.x, uv.y)).dot(self.surface.normal(uv.x, uv.y)).abs()
    }

    /// The sides inside the mesh whose middle is more than `tol` off the surface.
    fn straying(&self, tol: f64) -> impl Iterator<Item = (usize, usize)> {
        self.triangles
            .iter()
            .flat_map(|&corners| sides_of(corners))
            .filter(move |&(a, b)| {
                a < b && self.sides.contains_key(&(b, a)) && self.gap((a, b), 0.5) > tol
            })
    }

    /// The longest side inside the mesh of each triangle that is more than `tol` off the surface
    /// between its sides: on a ball a triangle can be deeper there than along them.
    fn sides_of_deep_triangles(&self, tol: f64) -> impl Iterator<Item = (usize, usize)> {
        let deep = move |&[a, b, c]: &[usize; 3]| {
            let [p, q, r] = [a, b, c].map(|i| self.positions[i]);
            let middle = p + ((q - p) + (r - p)) / 3.0;
            self.off(middle, (self.flat[a] + self.flat[b] + self.flat[c]) / 3.0) > tol * MIDDLE_DEPTH
        };
        let length = |(a, b): (usize, usize)| (self.positions[b] - self.positions[a]).magnitude2();
        self.triangles.iter().copied().filter(move |t| deep(t)).filter_map(move |corners| {
            sides_of(corners)
                .into_iter()
                .filter(|&(a, b)| self.sides.contains_key(&(b, a)))
                .max_by(|&s, &t| length(s).total_cmp(&length(t)))
        })
    }

    /// The sides to split to bring the mesh within `tol` of the surface.
    fn sides_to_split(&self, tol: f64) -> Vec<(usize, usize)> {
        let mut sides: Vec<_> = self.straying(tol).collect();
        if matches!(self.layout, Layout::Curved) && sides.is_empty() {
            sides.extend(self.sides_of_deep_triangles(tol));
        }
        sides
    }

    fn is_near(&self, tol: f64) -> bool {
        !self.is_folded() && self.sides_to_split(tol).is_empty()
    }

    /// The mesh with evenly spaced points inside, or brought nearer the surface where they can't
    /// be laid; `None` when it is near enough and has no more triangles than that.
    fn laid_evenly(self, tol: f64) -> Option<Self> {
        let even = self.with_even_points(tol).map(|mut even| {
            even.mend(tol);
            even
        });
        match even {
            Some(even)
                if !even.is_folded()
                    && (even.triangles.len() < self.triangles.len() || !self.is_near(tol)) =>
            {
                Some(even)
            }
            _ => self.brought_near(tol),
        }
    }

    /// The mesh with the points inside it replaced by those of [`crate::even_points`].
    fn with_even_points(&self, tol: f64) -> Option<Self> {
        let mut number = vec![None; self.positions.len()];
        let mut kept = Vec::new();
        let mut sides = Vec::new();
        for (a, b) in self.triangles.iter().flat_map(|&corners| sides_of(corners)) {
            if !self.sides.contains_key(&(b, a)) {
                sides.push([a, b].map(|i| {
                    *number[i].get_or_insert_with(|| {
                        kept.push(i);
                        kept.len() - 1
                    })
                }));
            }
        }
        let mut uvs: Vec<Vector2> = kept.iter().map(|&i| self.uvs[i]).collect();
        let (inside, triangles) = crate::even_points::fill(self.surface, &uvs, &sides, tol)?;
        let mut positions: Vec<Point3> = kept.iter().map(|&i| self.positions[i]).collect();
        let mut normals: Vec<Vector3> = kept.iter().map(|&i| self.normals[i]).collect();
        positions.extend(inside.iter().map(|uv| self.surface.subs(uv.x, uv.y)));
        normals.extend(inside.iter().map(|uv| self.surface.normal(uv.x, uv.y)));
        uvs.extend(inside);
        let mut mesh = Self {
            surface: self.surface,
            layout: Layout::Curved,
            positions,
            normals,
            flat: uvs.clone(),
            uvs,
            sides: HashMap::with_capacity(triangles.len() * 3),
            triangles: Vec::with_capacity(triangles.len()),
            tip: None,
            clockwise: self.clockwise,
            least_area: self.least_area,
        };
        for corners in triangles {
            mesh.add_triangle(corners);
        }
        Some(mesh)
    }

    /// The mesh with its sides brought nearer the surface and no folds; `None` when nothing needs
    /// to change, or the folds can't be undone.
    fn brought_near(mut self, tol: f64) -> Option<Self> {
        let changed = !self.is_near(tol) && self.mend(tol);
        (changed && !self.is_folded()).then_some(self)
    }

    /// Flips and splits sides until none strays more than `tol`. Says whether it changed any.
    fn mend(&mut self, tol: f64) -> bool {
        let mut changed = self.flip_sides(tol);
        if !matches!(self.layout, Layout::Unrolled(_)) {
            for _ in 0..SPLIT_ROUNDS {
                let straying = self.sides_to_split(tol);
                if straying.is_empty() {
                    break;
                }
                changed = true;
                for side in straying {
                    self.split(side);
                }
                self.flip_sides(tol);
            }
        }
        changed
    }

    /// Splits a side inside the mesh, and the two triangles beside it, at the point of the surface
    /// over its middle.
    fn split(&mut self, (a, b): (usize, usize)) {
        let Some([(left, c), (right, d)]) = self.across((a, b)) else {
            return;
        };
        let middle = self.flat.len();
        let flat = (self.flat[a] + self.flat[b]) * 0.5;
        let uv = self.layout.uv(flat);
        self.flat.push(flat);
        self.uvs.push(uv);
        self.positions.push(self.surface.subs(uv.x, uv.y));
        self.normals.push(self.surface.normal(uv.x, uv.y));
        self.sides.remove(&(a, b));
        self.sides.remove(&(b, a));
        self.set(left, [a, middle, c]);
        self.set(right, [b, middle, d]);
        self.add_triangle([middle, b, c]);
        self.add_triangle([middle, a, d]);
    }

    /// Flips sides to the other diagonal of the two triangles beside them, first to unfold the
    /// mesh and then wherever that diagonal lies nearer the surface, until none does. Says
    /// whether it flipped any.
    fn flip_sides(&mut self, tol: f64) -> bool {
        // A ball's sides are many and nearly all sound, so only those that stray are tried.
        let mut waiting: Vec<(usize, usize)> = if matches!(self.layout, Layout::Curved) && !self.is_folded() {
            self.straying(tol).collect()
        } else {
            self.triangles.iter().flat_map(|&corners| sides_of(corners)).collect()
        };
        // Every flip unfolds the mesh or brings it nearer the surface, so this ends by itself;
        // the limit is for rounding.
        let most_flips = 50 * self.triangles.len();
        let mut flips = 0;
        while let Some((a, b)) = waiting.pop() {
            let Some([(left, c), (right, d)]) = self.across((a, b)) else {
                continue;
            };
            let now = self.area([a, b, c]).min(self.area([b, a, d]));
            let flipped = self.area([a, d, c]).min(self.area([d, b, c]));
            // While the mesh is folded the other diagonal can be a side elsewhere already.
            if self.sides.contains_key(&(c, d)) || self.sides.contains_key(&(d, c)) {
                continue;
            }
            let better = if now > self.least_area && flipped > self.least_area {
                let (on_ab, on_cd) = crossing([a, b, c, d].map(|i| self.flat[i]));
                self.gap((a, b), on_ab) - self.gap((c, d), on_cd) > LEAST_GAIN * tol
            } else {
                flipped > now + self.least_area
            };
            if !better {
                continue;
            }
            if flips == most_flips {
                break;
            }
            flips += 1;
            self.sides.remove(&(a, b));
            self.sides.remove(&(b, a));
            self.set(left, [a, d, c]);
            self.set(right, [d, b, c]);
            waiting.extend([(a, d), (d, b), (b, c), (c, a)]);
        }
        flips > 0
    }
}

fn sides_of([a, b, c]: [usize; 3]) -> [(usize, usize); 3] {
    [(a, b), (b, c), (c, a)]
}

/// Where the lines from `a` to `b` and from `c` to `d` cross, as parts of the way along each.
fn crossing([a, b, c, d]: [Vector2; 4]) -> (f64, f64) {
    let (ab, cd, ac) = (b - a, d - c, c - a);
    let turn = ab.perp_dot(cd);
    (ac.perp_dot(cd) / turn, ac.perp_dot(ab) / turn)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep::{Brep, mesh_faces, triangulate_shell_robust};
    use crate::geometry::{Mesh, Polyline};
    use glam::{DQuat, DVec2, DVec3};

    const CYLINDER: &[(f64, f64)] = &[(0.0, 0.0), (4.0, 0.0), (4.0, 5.0), (0.0, 5.0)];
    const CONE: &[(f64, f64)] = &[(0.0, 0.0), (5.0, 0.0), (0.0, 6.0)];
    const RING: &[(f64, f64)] = &[(2.0, 0.0), (4.0, 0.0), (4.0, 5.0), (2.0, 5.0)];
    const DOUBLE_CONE: &[(f64, f64)] = &[(0.0, 0.0), (4.0, 2.5), (0.0, 5.0)];
    const DIMPLED: &[(f64, f64)] = &[(0.0, 1.5), (4.0, 0.0), (4.0, 5.0), (0.0, 3.5)];

    /// A profile of (radius, height) points turned around Z.
    fn turned(profile: &[(f64, f64)]) -> Brep {
        let points = profile.iter().map(|&(r, z)| DVec3::new(r, 0.0, z)).collect();
        let curve = Polyline::new(points, true).unwrap();
        Brep::revolve_curve(&curve, DVec3::ZERO, DVec3::Z, 360.0).unwrap()
    }

    /// The exact signed distance to the turned profile, negative inside.
    fn off_turned(profile: &[(f64, f64)], p: DVec3) -> f64 {
        let q = DVec2::new(p.truncate().length(), p.z);
        let (mut nearest, mut inside) = (f64::INFINITY, false);
        for (i, &a) in profile.iter().enumerate() {
            let (a, b) = (DVec2::from(a), DVec2::from(profile[(i + 1) % profile.len()]));
            if a.x > 0.0 || b.x > 0.0 {
                let at = (q - a).dot(b - a) / (b - a).length_squared();
                nearest = nearest.min(q.distance(a.lerp(b, at.clamp(0.0, 1.0))));
            }
            let level = (q.y - a.y) / (b.y - a.y);
            inside ^= (a.y > q.y) != (b.y > q.y) && q.x < a.x + (b.x - a.x) * level;
        }
        if inside { -nearest } else { nearest }
    }

    /// A box, turned by `angle` degrees about `axis` through its centre.
    struct Tool {
        at: DVec3,
        size: DVec3,
        axis: DVec3,
        angle: f64,
    }

    impl Tool {
        fn brep(&self) -> Brep {
            let block = Brep::box_centered(self.at, self.size).unwrap();
            block.rotate_axis(self.at, self.axis, self.angle).unwrap()
        }

        fn off(&self, p: DVec3) -> f64 {
            let turn = DQuat::from_axis_angle(self.axis.normalize(), self.angle.to_radians());
            let q = (turn.inverse() * (p - self.at)).abs() - self.size * 0.5;
            q.max(DVec3::ZERO).length() + q.max_element().min(0.0)
        }
    }

    /// A cut across the side, leaning by `angle` degrees.
    fn side_cut(angle: f64) -> Tool {
        let (at, size) = (DVec3::new(6.0, 0.0, 2.5), DVec3::new(8.0, 20.0, 20.0));
        Tool { at, size, axis: DVec3::Y, angle }
    }

    /// How far the mesh gets from the surface `off` measures to.
    fn stray(mesh: &Mesh, off: impl Fn(DVec3) -> f64) -> f64 {
        const N: usize = 8;
        let mut worst: f64 = 0.0;
        for face in mesh.faces() {
            let [a, b, c] = face.map(|i| mesh.vertices()[i as usize]);
            for i in 0..=N {
                for j in 0..=N - i {
                    let (s, t) = (i as f64 / N as f64, j as f64 / N as f64);
                    worst = worst.max(off(a + (b - a) * s + (c - a) * t).abs());
                }
            }
        }
        worst
    }

    #[test]
    fn cut_cylinders_cones_and_rings_mesh_within_the_tolerance() {
        for (name, profile) in [("cylinder", CYLINDER), ("cone", CONE), ("ring", RING)] {
            for angle in [0.0, 20.0] {
                let tool = side_cut(angle);
                let cut = turned(profile).difference(&tool.brep(), 0.01).unwrap();
                for tol in [0.05, 0.01, 0.002] {
                    let mesh = cut.to_mesh(tol).unwrap();
                    let off = stray(&mesh, |p| off_turned(profile, p).max(-tool.off(p)));
                    let case = format!("{name} cut at {angle}, tolerance {tol}: {off}");
                    assert!(off <= 1.05 * tol, "{case}");
                    assert!(mesh.stats().is_watertight, "{case}");
                }
            }
        }
    }

    #[test]
    fn cones_about_any_axis_mesh_within_the_tolerance() {
        // Rounding puts the tip a hair to either side of an axis that leans.
        for axis in [DVec3::new(1.0, 2.0, 3.0), DVec3::new(-0.3, 0.8, 0.1), DVec3::new(0.7, -0.2, -1.0)] {
            let turn = DQuat::from_rotation_arc(DVec3::Z, axis.normalize());
            let points = CONE.iter().map(|&(r, z)| turn * DVec3::new(r, 0.0, z)).collect();
            let curve = Polyline::new(points, true).unwrap();
            let cone = Brep::revolve_curve(&curve, DVec3::ZERO, turn * DVec3::Z, 360.0).unwrap();
            let tool = side_cut(20.0);
            let to_world = |v: DVec3| turn * v;
            let lean = DQuat::from_axis_angle(DVec3::Y, 20f64.to_radians());
            let (spin, by) = (turn * lean).to_axis_angle();
            let block = Brep::box_centered(to_world(tool.at), tool.size).unwrap();
            let block = block.rotate_axis(to_world(tool.at), spin, by.to_degrees()).unwrap();
            let mesh = cone.difference(&block, 0.01).unwrap().to_mesh(0.01).unwrap();
            let back = |p: DVec3| turn.inverse() * p;
            let off = stray(&mesh, |p| off_turned(CONE, back(p)).max(-tool.off(back(p))));
            assert!(off <= 0.0105 && mesh.stats().is_watertight, "axis {axis}: {off}");
        }
    }

    #[test]
    fn balls_mesh_within_the_tolerance() {
        let ball = Brep::sphere(DVec3::ZERO, 5.0).unwrap();
        let block = |at: [f64; 3], size: [f64; 3], axis: [f64; 3], angle: f64| {
            Some(Tool { at: at.into(), size: size.into(), axis: axis.into(), angle })
        };
        // Whole, a corner bitten out, sliced beside a pole, and a slot across at a slant.
        for tool in [
            None,
            block([4.0, 3.0, 4.0], [6.0, 6.0, 6.0], [0.0, 0.0, 1.0], 0.0),
            block([0.0, 0.0, 9.0], [20.0, 20.0, 9.0], [1.0, 0.3, 0.0], 8.0),
            block([0.0, 1.0, 5.0], [20.0, 2.0, 7.0], [1.0, 2.0, 0.5], 35.0),
        ] {
            let solid = tool.as_ref().map_or(ball.clone(), |t| ball.difference(&t.brep(), 0.01).unwrap());
            for tol in [0.05, 0.01, 0.002] {
                let mesh = solid.to_mesh(tol).unwrap();
                let off = stray(&mesh, |p| {
                    let cut = tool.as_ref().map_or(f64::NEG_INFINITY, |t| -t.off(p));
                    (p.length() - 5.0).max(cut)
                });
                let case = format!("cut at {:?}, tolerance {tol}: {off}", tool.as_ref().map(|t| t.at));
                // Truck can put a point on the ball this far past a cut's edge.
                assert!(off <= 1.2 * tol, "{case}");
                assert!(mesh.stats().is_watertight, "{case}");
            }
        }
    }

    #[test]
    fn balls_mesh_with_few_triangles() {
        let (radius, tol) = (5.0, 0.002);
        let ball = Brep::sphere(DVec3::ZERO, radius).unwrap();
        let count = ball.to_mesh(tol).unwrap().stats().face_count as f64;
        // The largest triangle within the tolerance is an equal-sided one with its middle that
        // deep, and its corners sqrt(2 radius tol) from there.
        let largest = 0.75 * 3f64.sqrt() * 2.0 * radius * tol;
        let fewest = 4.0 * std::f64::consts::PI * radius * radius / largest;
        assert!(count < 1.45 * fewest, "{count} triangles, at best {fewest}");
    }

    #[test]
    fn a_cone_mesh_does_not_fold_over_a_cut() {
        // Cuts through these sides leave notches below the tip. Joining boundary points there by
        // their place in (u, v), or to a tip taken for on every ruling, covers the notch.
        let double = Tool {
            at: DVec3::new(3.077, 3.932, 1.517),
            size: DVec3::new(3.143, 7.275, 3.573),
            axis: DVec3::new(0.2346, -0.4335, 1.0),
            angle: 7.745,
        };
        let dimpled = Tool {
            at: DVec3::new(-0.2424, 2.8816, 1.065),
            size: DVec3::new(8.5663, 5.8955, 8.6351),
            axis: DVec3::new(-0.3164, -0.3674, 1.0),
            angle: 50.1666,
        };
        for (name, profile, tool) in [("double", DOUBLE_CONE, double), ("dimpled", DIMPLED, dimpled)] {
            let (solid, block) = (turned(profile), tool.brep());
            let left = solid.difference(&block, 0.01).unwrap().to_mesh(0.01).unwrap();
            let taken = solid.intersection(&block, 0.01).unwrap().to_mesh(0.01).unwrap();
            let off_left = stray(&left, |p| off_turned(profile, p).max(-tool.off(p)));
            let off_taken = stray(&taken, |p| off_turned(profile, p).max(tool.off(p)));
            assert!(off_left <= 0.0105 && off_taken <= 0.0105, "{name}: {off_left}, {off_taken}");
            assert!(left.stats().is_watertight && taken.stats().is_watertight, "{name}");
        }
    }

    /// How many triangles a face's mesh has with an area, and the ends in space, to a millionth,
    /// of each side with nothing across it.
    fn parts(mesh: &PolygonMesh) -> (usize, Vec<[[i64; 3]; 2]>) {
        let at = |i: usize| {
            let p = mesh.positions()[i];
            [p.x, p.y, p.z].map(|x| (x * 1e6).round() as i64)
        };
        let mut open: Vec<[[i64; 3]; 2]> = Vec::new();
        let mut count = 0;
        for triangle in mesh.tri_faces() {
            let corners = triangle.map(|v| at(v.pos));
            if corners[0] == corners[1] || corners[1] == corners[2] || corners[2] == corners[0] {
                continue;
            }
            count += 1;
            for i in 0..3 {
                let mut side = [corners[i], corners[(i + 1) % 3]];
                side.sort_unstable();
                match open.iter().position(|other| *other == side) {
                    Some(found) => drop(open.swap_remove(found)),
                    None => open.push(side),
                }
            }
        }
        open.sort_unstable();
        (count, open)
    }

    #[test]
    fn only_the_sides_inside_a_face_change() {
        let mut mended = 0;
        for profile in [CYLINDER, CONE, RING] {
            let cut = turned(profile).difference(&side_cut(20.0).brep(), 0.01).unwrap();
            let shells = mesh_faces(cut.solid(), 0.01);
            for (shell, now) in cut.solid().boundaries().iter().zip(&shells) {
                let before = triangulate_shell_robust(shell, 0.01);
                for ((face, was), is) in shell.face_iter().zip(before.face_iter()).zip(now.face_iter()) {
                    let (was, is) = (was.surface().unwrap(), is.surface().unwrap());
                    assert_eq!(parts(&was), parts(&is));
                    mended += usize::from(was.tri_faces() != is.tri_faces());
                    // Each corner's parameters still give its point, and the triangles still face
                    // the way the surface does.
                    for triangle in is.tri_faces() {
                        let points = triangle.map(|v| is.positions()[v.pos]);
                        for v in triangle {
                            let uv = is.uv_coords()[v.uv.unwrap()];
                            let p = face.surface().subs(uv.x, uv.y);
                            assert!((p - is.positions()[v.pos]).magnitude() < 1e-6);
                        }
                        let across = (points[1] - points[0]).cross(points[2] - points[0]);
                        let normal = is.normals()[triangle[0].nor.unwrap()];
                        assert!(across.magnitude() < 1e-9 || across.dot(normal) > 0.0);
                    }
                }
            }
        }
        assert!(mended >= 6, "{mended} faces mended");
    }

    #[test]
    fn faces_already_within_the_tolerance_stay_as_they_are() {
        for profile in [CYLINDER, CONE, RING, DOUBLE_CONE] {
            let solid = turned(profile);
            let shells = mesh_faces(solid.solid(), 0.01);
            for (shell, now) in solid.solid().boundaries().iter().zip(&shells) {
                let before = triangulate_shell_robust(shell, 0.01);
                for (was, is) in before.face_iter().zip(now.face_iter()) {
                    assert_eq!(was.surface().unwrap().tri_faces(), is.surface().unwrap().tri_faces());
                }
            }
        }
    }

    /// Closed outlines of `sides` corners at each (radius, height, turn).
    fn sections(sides: usize, at: &[(f64, f64, f64)]) -> Vec<Vec<DVec3>> {
        let corner = |i: usize, (r, z, turn): (f64, f64, f64)| {
            let (sin, cos) = (i as f64 / sides as f64 * std::f64::consts::TAU + turn).sin_cos();
            DVec3::new(r * cos, r * sin, z)
        };
        at.iter().map(|&row| (0..sides).map(|i| corner(i, row)).collect()).collect()
    }

    fn lofted(rows: &[Vec<DVec3>]) -> Brep {
        let curves: Vec<Polyline> =
            rows.iter().map(|row| Polyline::new(row.clone(), true).unwrap()).collect();
        Brep::loft_curves(&curves).unwrap()
    }

    /// The distance from `p` to the nearest side patch of the loft, or to its flat ends.
    fn off_lofted(rows: &[Vec<DVec3>], p: DVec3) -> f64 {
        let ends = [rows[0][0].z, rows[rows.len() - 1][0].z];
        let mut nearest = ends.iter().map(|z| (p.z - z).abs()).fold(f64::INFINITY, f64::min);
        for pair in rows.windows(2) {
            for i in 0..pair[0].len() {
                let j = (i + 1) % pair[0].len();
                let (a, b, c, d) = (pair[0][i], pair[0][j], pair[1][i], pair[1][j]);
                // The sections are level, so the height gives v, and p is nearest a point of the
                // patch at most as far off as the line across at that height.
                let v = ((p.z - a.z) / (c.z - a.z)).clamp(0.0, 1.0);
                let (from, to) = (a.lerp(c, v), b.lerp(d, v));
                let u = (p - from).dot(to - from) / (to - from).length_squared();
                nearest = nearest.min(p.distance(from.lerp(to, u.clamp(0.0, 1.0))));
            }
        }
        nearest
    }

    fn volume(mesh: &Mesh) -> f64 {
        let corner = |i: u32| mesh.vertices()[i as usize];
        mesh.faces().iter().map(|f| corner(f[0]).dot(corner(f[1]).cross(corner(f[2]))) / 6.0).sum()
    }

    #[test]
    fn twisted_lofts_mesh_within_the_tolerance() {
        for (sides, at) in [
            (4, &[(4.0, 0.0, 0.0), (4.0, 5.0, 0.5)][..]),
            (4, &[(4.0, 0.0, 0.0), (3.0, 6.0, 1.2)]),
            (24, &[(4.0, 0.0, 0.0), (3.0, 2.5, 0.2), (4.0, 5.0, 0.1)]),
        ] {
            let rows = sections(sides, at);
            let solid = lofted(&rows);
            let exact = crate::finish::measure(&solid, None).unwrap().volume;
            for tol in [0.05, 0.01, 0.002] {
                let mesh = solid.to_mesh(tol).unwrap();
                // The line across at a point's height can be a little farther than the patch.
                let off = stray(&mesh, |p| off_lofted(&rows, p));
                let case = format!("{sides} sides, tolerance {tol}: {off}");
                assert!(off <= 1.3 * tol, "{case}");
                assert!(mesh.stats().is_watertight, "{case}");
                assert!((volume(&mesh) / exact - 1.0).abs() < 0.1 * tol, "{case}");
            }
        }
    }

    #[test]
    fn a_cut_twisted_loft_meshes_within_the_tolerance() {
        let rows = sections(4, &[(4.0, 0.0, 0.0), (4.0, 5.0, 0.5)]);
        let tool = side_cut(20.0);
        let cut = lofted(&rows).difference(&tool.brep(), 0.01).unwrap();
        let mesh = cut.to_mesh(0.01).unwrap();
        let off = stray(&mesh, |p| off_lofted(&rows, p).min(tool.off(p).abs()));
        assert!(off <= 0.013 && mesh.stats().is_watertight, "{off}");
        let exact = crate::finish::measure(&cut, None).unwrap().volume;
        assert!((volume(&mesh) / exact - 1.0).abs() < 1e-3);
    }

    #[test]
    fn flat_loft_sides_stay_two_triangles() {
        let mesh = lofted(&sections(6, &[(4.0, 0.0, 0.0), (2.0, 5.0, 0.0)])).to_mesh(1e-4).unwrap();
        assert_eq!(mesh.faces().len(), 6 * 2 + 2 * 4);
    }

    #[test]
    fn unrolling_keeps_lengths_and_comes_back() {
        // Side, narrowing side, widening side and flat end.
        for line in [
            [(4.0, 0.0), (4.0, 5.0)],
            [(5.0, 0.0), (1.0, 6.0)],
            [(1.0, 0.0), (5.0, 6.0)],
            [(4.0, 5.0), (2.0, 5.0)],
        ] {
            let [start, end] = line.map(|(r, z)| Point3::new(r, 0.0, z));
            let line = truck_modeling::Curve::Line(truck_modeling::Line(start, end));
            let (origin, axis) = (Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0));
            let turned = truck_modeling::RevolutedCurve::by_revolution(line, origin, axis);
            let surface = Surface::RevolutedCurve(truck_modeling::Processor::new(turned));
            let unrolled = Unrolled::new(&surface, 1.0).unwrap();
            for (u, v) in [(0.0, 0.0), (0.3, 0.7), (0.9, 1.0), (0.5, 2.0)] {
                let uv = Vector2::new(u, v);
                assert!((unrolled.uv(unrolled.flat(uv)) - uv).magnitude() < 1e-12);
                for step in [Vector2::new(1e-6, 0.0), Vector2::new(0.0, 1e-6), Vector2::new(1e-6, 1e-6)] {
                    let to = uv + step;
                    let flat = (unrolled.flat(to) - unrolled.flat(uv)).magnitude();
                    let space = (surface.subs(to.x, to.y) - surface.subs(u, v)).magnitude();
                    assert!((flat / space - 1.0).abs() < 1e-5, "{flat} against {space}");
                }
            }
        }
    }
}
