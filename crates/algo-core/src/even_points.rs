//! Evenly spaced points inside a face swept by a curve turned around an axis, such as a ball's.
//!
//! Truck lays a grid over such a face, as close together near a ball's poles as at its equator,
//! and triangles across the grid's squares still stray from the surface by more than the
//! tolerance. Here only the points on the face's boundary are kept. The ones inside go in rows
//! around the axis, each shifted half a step from the last, as far apart as the bend of the
//! surface there lets them be: the corners of nearly equal triangles, the fewest that will do.

use spade::{ConstrainedDelaunayTriangulation, HasPosition, Point2, Triangulation};
use truck_modeling::{InnerSpace, ParametricSurface, ParametricSurface3D, Surface, Vector2};

/// The square of a step between points, over the tolerance times the radius the surface bends
/// with. It is 6 for equal triangles on a ball as deep as the tolerance. Rows of different
/// lengths don't fit together that well, and mending more triangles costs more than a shorter
/// step.
const REACH: f64 = 4.8;

/// Points nearer to the boundary than this, in steps, are left out.
const CLEARANCE: f64 = 0.35;

/// The longest step around the axis, in radians.
const LONGEST_TURN: f64 = 0.5;

/// Places along the profile where the steps are worked out.
const PLACES: usize = 256;

/// A point's number, and where it lies on the face drawn so that small shapes keep their form.
struct Placed(usize, Point2<f64>);

impl HasPosition for Placed {
    type Scalar = f64;

    fn position(&self) -> Point2<f64> {
        self.1
    }
}

/// How the steps between points change along the profile of a surface.
struct Steps {
    start: f64,
    /// Length in `u` between two places.
    pace: f64,
    /// At each place, the step around the axis in radians.
    turn: Vec<f64>,
    /// The rows passed since the start.
    rows: Vec<f64>,
    /// The length passed, in the radians around the axis that are as long there. Drawn with this
    /// across and the turn up, the face keeps its angles.
    along: Vec<f64>,
}

impl Steps {
    fn new(surface: &Surface, (u0, u1): (f64, f64), v: f64, tol: f64) -> Self {
        let pace = (u1 - u0) / PLACES as f64;
        let step = |bend: f64, longest: f64| (REACH * tol / bend).sqrt().min(longest);
        let (along_u, around): (Vec<f64>, Vec<f64>) = (0..=PLACES)
            .map(|i| {
                let u = u0 + pace * i as f64;
                let normal = surface.normal(u, v);
                let bend = surface.uuder(u, v).dot(normal).abs();
                (step(bend, u1 - u0), surface.vvder(u, v).dot(normal).abs())
            })
            .unzip();
        // Around the top of a torus the surface is flat for a moment, but not at the next row.
        let turn: Vec<f64> = (0..=PLACES)
            .map(|i| {
                let reach = (along_u[i] * 0.5 / pace).ceil() as usize;
                let near = &around[i.saturating_sub(reach)..=(i + reach).min(PLACES)];
                step(near.iter().copied().fold(0.0, f64::max), LONGEST_TURN)
            })
            .collect();
        let summed = |per_u: &dyn Fn(usize) -> f64| {
            let mut sum = 0.0;
            let mut sums = vec![0.0];
            for i in 0..PLACES {
                sum += pace * 0.5 * (per_u(i) + per_u(i + 1));
                sums.push(sum);
            }
            sums
        };
        let rows = summed(&|i| 1.0 / (along_u[i] * 0.75f64.sqrt()));
        let along = summed(&|i| turn[i] / along_u[i]);
        Self {
            start: u0,
            pace,
            turn,
            rows,
            along,
        }
    }

    fn read(&self, table: &[f64], u: f64) -> f64 {
        let place = ((u - self.start) / self.pace).clamp(0.0, PLACES as f64);
        let i = (place as usize).min(PLACES - 1);
        table[i] + (table[i + 1] - table[i]) * (place - i as f64)
    }

    /// The `u` of each row between the ends of the profile.
    fn rows_inside(&self) -> impl Iterator<Item = f64> {
        let last = self.rows[PLACES];
        let count = (last - 1e-9).ceil().max(1.0) as usize;
        (1..count).map(move |row| {
            let passed = last * row as f64 / count as f64;
            let i = self.rows.partition_point(|&r| r < passed).clamp(1, PLACES);
            let part = (passed - self.rows[i - 1]) / (self.rows[i] - self.rows[i - 1]);
            self.start + self.pace * ((i - 1) as f64 + part)
        })
    }
}

/// The points to put inside a face of `surface`, and triangles of them and the boundary's points.
///
/// `boundary` has the parameters of the boundary's points and `sides` its sides. The triangles
/// number the boundary's points first and turn counter-clockwise in (u, v). `None` where the
/// boundary crosses or touches itself, and for other surfaces.
pub(crate) fn fill(
    surface: &Surface,
    boundary: &[Vector2],
    sides: &[[usize; 2]],
    tol: f64,
) -> Option<(Vec<Vector2>, Vec<[usize; 3]>)> {
    if !matches!(surface, Surface::RevolutedCurve(turned) if turned.orientation()) {
        return None;
    }
    let range = |of: fn(&Vector2) -> f64| {
        let ends = (f64::INFINITY, f64::NEG_INFINITY);
        boundary
            .iter()
            .map(of)
            .fold(ends, |(low, high), x| (low.min(x), high.max(x)))
    };
    let ((u0, u1), (v0, v1)) = (range(|p| p.x), range(|p| p.y));
    if !(u1 > u0 && v1 > v0) {
        return None;
    }
    let steps = Steps::new(surface, (u0, u1), 0.5 * (v0 + v1), tol);
    let mut placed: Vec<Placed> = boundary
        .iter()
        .enumerate()
        .map(|(i, p)| Placed(i, Point2::new(steps.read(&steps.along, p.x), p.y)))
        .collect();
    let lines: Vec<[Point2<f64>; 2]> = sides.iter().map(|side| side.map(|i| placed[i].1)).collect();
    let mut inside = Vec::new();
    for (row, u) in steps.rows_inside().enumerate() {
        let (x, turn) = (steps.read(&steps.along, u), steps.read(&steps.turn, u));
        let clear = CLEARANCE * turn;
        let near: Vec<&[Point2<f64>; 2]> = lines
            .iter()
            .filter(|[a, b]| a.x.min(b.x) <= x + clear && a.x.max(b.x) >= x - clear)
            .collect();
        let count = ((v1 - v0) / turn).ceil();
        let shift = if row % 2 == 0 { 0.5 } else { 0.0 };
        for k in 0..=count as usize {
            let v = v0 + (v1 - v0) * (k as f64 + shift) / count;
            if is_inside(&near, Point2::new(x, v), clear) {
                placed.push(Placed(placed.len(), Point2::new(x, v)));
                inside.push(Vector2::new(u, v));
            }
        }
    }
    Some((inside, triangles_between(placed, sides)?))
}

/// The Delaunay triangles that join the points of a boundary drawn flat, with none inside.
/// `None` where the boundary crosses or touches itself.
pub(crate) fn join(boundary: &[Vector2], sides: &[[usize; 2]]) -> Option<Vec<[usize; 3]>> {
    let placed = boundary
        .iter()
        .enumerate()
        .map(|(i, p)| Placed(i, Point2::new(p.x, p.y)))
        .collect();
    triangles_between(placed, sides)
}

/// Whether `p` is inside the boundary and more than `clear` from it, given those of its sides that
/// come as near as that along x.
fn is_inside(near: &[&[Point2<f64>; 2]], p: Point2<f64>, clear: f64) -> bool {
    let mut inside = false;
    for [a, b] in near {
        let (along, off) = (
            Vector2::new(b.x - a.x, b.y - a.y),
            Vector2::new(p.x - a.x, p.y - a.y),
        );
        if (a.x > p.x) != (b.x > p.x) && off.y < along.y * off.x / along.x {
            inside = !inside;
        }
        let nearest = along * (off.dot(along) / along.magnitude2()).clamp(0.0, 1.0);
        if (off - nearest).magnitude2() <= clear * clear {
            return false;
        }
    }
    inside
}

/// The Delaunay triangles of `points` inside the boundary that `sides` make.
fn triangles_between(points: Vec<Placed>, sides: &[[usize; 2]]) -> Option<Vec<[usize; 3]>> {
    let count = points.len();
    let mut crossed = false;
    let mesh = ConstrainedDelaunayTriangulation::<Placed>::try_bulk_load_cdt(
        points,
        sides.to_vec(),
        |_| {
            crossed = true;
        },
    )
    .ok()?;
    // Points in the same place are put together.
    if crossed || mesh.num_vertices() != count {
        return None;
    }
    // From the outside in, every side of the boundary passed leads in or out.
    let mut inside: Vec<Option<bool>> = vec![None; mesh.num_all_faces()];
    inside[mesh.outer_face().fix().index()] = Some(false);
    let mut waiting: Vec<_> = mesh
        .convex_hull()
        .flat_map(|side| [side, side.rev()])
        .collect();
    let mut triangles = Vec::new();
    while let Some(side) = waiting.pop() {
        let (here, next) = (side.face().fix().index(), side.rev().face());
        let (Some(within), None) = (inside[here], inside[next.fix().index()]) else {
            continue;
        };
        let within = within != side.is_constraint_edge();
        inside[next.fix().index()] = Some(within);
        if let Some(triangle) = next.as_inner() {
            waiting.extend(triangle.adjacent_edges());
            if within {
                triangles.push(triangle.vertices().map(|p| p.data().0));
            }
        }
    }
    Some(triangles)
}
