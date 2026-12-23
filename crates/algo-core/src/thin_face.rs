//! Meshing faces too narrow for the chord tolerance.
//!
//! Truck meshes a face from its boundary as a polygon in the surface's parameters. The solid's
//! faces keep their boundary counter-clockwise there, and when no boundary polygon turns that way
//! truck takes them all for holes in the whole surface. On a face narrower than the chord
//! tolerance (a hair-thin lens left where a crossing curve just passes a sphere's seam) the
//! polygon can come out flat or turned over, and the mesh is then everything but the face: a
//! third of the ball instead of the sliver, which turns the solid's mesh inside out or adds a
//! ball's worth of volume.
//!
//! Truck also puts points inside a face, on a grid. In a narrow one some come to lie on its
//! boundary, whose sides they divide where the neighbouring face's are whole.
//!
//! [`mesh_thin_faces`] finds those faces and meshes them as the narrow strip between the two
//! sides of their boundary, on the boundary points their neighbours use, so the solid's mesh
//! still closes.

use std::collections::HashMap;

use truck_meshalgo::prelude::{Faces, MetricSpace, PolygonMesh, StandardAttributes};
use truck_modeling::{
    BoundedCurve, Face, InnerSpace, ParametricCurve, ParametricSurface, ParametricSurface3D,
    Point2, Point3, Shell, Surface, Vector2,
};

use crate::brep::MeshedShell;
use crate::surface_search::{search_nearest_parameter, search_parameter};

/// Points per edge of the boundary whose turn decides whether a face is real or a hole.
const EDGE_SAMPLES: usize = 32;

/// Faces narrower than this everywhere have no turn to speak of: it is lost in how closely the
/// edges follow the surface.
const HAIR_WIDTH: f64 = 1e-6;

/// Meshes again, as narrow strips, the faces of `shell` whose mesh in `meshed` covers the whole
/// surface only because their boundary polygon came out flat or turned over, and those whose mesh
/// ends in other points than their boundary's where a strip is as near the surface as `tol`.
pub(crate) fn mesh_thin_faces(shell: &Shell, meshed: &MeshedShell, tol: f64) {
    for (face, meshed_face) in shell.face_iter().zip(meshed.face_iter()) {
        let surface = face.surface();
        let (Some(urange), Some(vrange)) = surface.try_range_tuple() else {
            continue;
        };
        let wires = meshed_face.absolute_boundaries();
        let [wire] = wires.as_slice() else {
            continue;
        };
        let Some(mesh) = meshed_face.surface() else {
            continue;
        };
        let count: usize = wire.edge_iter().map(|edge| edge.curve().len() - 1).sum();
        let covers_surface = has_all_corners(&mesh, urange, vrange);
        let divided = !ends_in(&mesh, count);
        if !covers_surface && !divided {
            continue;
        }
        let mut points: Vec<Point3> = Vec::new();
        for edge in wire.edge_iter() {
            let polyline = edge.oriented_curve();
            points.extend(polyline.iter().take(polyline.len() - 1));
        }
        let Some(params) = parameters_along(&surface, &points) else {
            continue;
        };
        if covers_surface && turn(&params) <= 0.0 && is_outer_boundary(face, &surface) {
            meshed_face.set_surface(Some(strip(&surface, &points, &params)));
        } else if divided && turn(&params) > 0.0 {
            let strip = strip(&surface, &points, &params);
            if fits(&strip, &surface, tol) {
                meshed_face.set_surface(Some(strip));
            }
        }
    }
}

/// Whether `count` sides of a mesh's triangles have no other triangle on them, as when it ends in
/// just the points of its one outline.
fn ends_in(mesh: &PolygonMesh, count: usize) -> bool {
    // Euler's formula for a sheet without holes, which nearly every face is. It saves going
    // through the sides, whichever way round truck has the triangles.
    if 2 * mesh.positions().len() == mesh.tri_faces().len() + count + 2 {
        return true;
    }
    let mut uses: HashMap<(usize, usize), usize> = HashMap::new();
    for t in mesh.tri_faces() {
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            let (a, b) = (t[i].pos, t[j].pos);
            *uses.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    uses.values().filter(|&&n| n == 1).count() == count
}

/// Whether no triangle of a strip is turned over, and the middles of their sides are within `tol`
/// of the surface, with a little to spare for the boundary's own.
fn fits(strip: &PolygonMesh, surface: &Surface, tol: f64) -> bool {
    let (positions, params) = (strip.positions(), strip.uv_coords());
    strip.tri_faces().iter().all(|t| {
        let corners = t.map(|v| v.pos);
        let [a, b, c] = corners.map(|i| params[i]);
        let turn = (b - a).perp_dot(c - a);
        turn >= -1e-12 * (b - a).magnitude() * (c - a).magnitude()
            && [(0, 1), (1, 2), (2, 0)].iter().all(|&(i, j)| {
                let (i, j) = (corners[i], corners[j]);
                let uv = (params[i] + params[j]) * 0.5;
                let middle = positions[i] + (positions[j] - positions[i]) * 0.5;
                let off = (middle - surface.subs(uv.x, uv.y)).dot(surface.normal(uv.x, uv.y));
                off.abs() <= 1.1 * tol
            })
    })
}

/// Whether the mesh has vertices at all four corners of the surface's parameter rectangle, as it
/// does when truck adds the whole surface around the boundary.
fn has_all_corners(mesh: &PolygonMesh, (u0, u1): (f64, f64), (v0, v1): (f64, f64)) -> bool {
    let near = |a: f64, b: f64, range: f64| (a - b).abs() <= 1e-9 * range;
    let mut found = [false; 4];
    for uv in mesh.uv_coords() {
        let (low_u, high_u) = (near(uv.x, u0, u1 - u0), near(uv.x, u1, u1 - u0));
        let (low_v, high_v) = (near(uv.y, v0, v1 - v0), near(uv.y, v1, v1 - v0));
        found[0] |= low_u && low_v;
        found[1] |= high_u && low_v;
        found[2] |= low_u && high_v;
        found[3] |= high_u && high_v;
    }
    found == [true; 4]
}

/// Whether the face's only boundary runs around the face rather than around a hole in the whole
/// surface, from many points on the exact edges.
fn is_outer_boundary(face: &Face, surface: &Surface) -> bool {
    let mut points = Vec::new();
    for edge in face.absolute_boundaries()[0].edge_iter() {
        let curve = edge.curve();
        let (t0, t1) = curve.range_tuple();
        points.extend((0..EDGE_SAMPLES).map(|i| {
            let s = i as f64 / EDGE_SAMPLES as f64;
            let s = if edge.orientation() { s } else { 1.0 - s };
            curve.subs(t0 + (t1 - t0) * s)
        }));
    }
    let Some(params) = parameters_along(surface, &points) else {
        return false;
    };
    let area = turn(&params);
    if area > 0.0 {
        return true;
    }
    let middle = params[params.len() / 4];
    let scale = surface
        .uder(middle.x, middle.y)
        .cross(surface.vder(middle.x, middle.y))
        .magnitude();
    let length: f64 = (0..points.len())
        .map(|i| points[i].distance(points[(i + 1) % points.len()]))
        .sum();
    -area * scale <= 0.5 * length * HAIR_WIDTH
}

/// The surface parameters of the points of a closed loop, each on the turn of a periodic surface
/// nearest the point before it; `None` where a point is off the surface or the loop runs around
/// the surface instead of closing.
fn parameters_along(surface: &Surface, points: &[Point3]) -> Option<Vec<Point2>> {
    let unwrap = |x: f64, previous: f64, period: Option<f64>| match period {
        Some(period) => x - ((x - previous) / period).round() * period,
        None => x,
    };
    let mut params: Vec<Point2> = Vec::with_capacity(points.len());
    for &point in points {
        let hint = params.last().map(|p| (p.x, p.y));
        let (mut u, mut v) = search_parameter(surface, point, hint, 100)
            .or_else(|| search_parameter(surface, point, None, 100))
            .or_else(|| search_nearest_parameter(surface, point, hint, 100))
            .or_else(|| search_nearest_parameter(surface, point, None, 100))?;
        if let Some((u0, v0)) = hint {
            u = unwrap(u, u0, surface.u_period());
            v = unwrap(v, v0, surface.v_period());
        }
        params.push(Point2::new(u, v));
    }
    let (first, last) = (*params.first()?, *params.last()?);
    let closes =
        |a: f64, b: f64, period: Option<f64>| period.is_none_or(|p| (a - b).abs() < 0.5 * p);
    (closes(first.x, last.x, surface.u_period()) && closes(first.y, last.y, surface.v_period()))
        .then_some(params)
}

/// The signed area of a closed polygon, positive when it runs counter-clockwise.
fn turn(polygon: &[Point2]) -> f64 {
    let Some(&origin) = polygon.first() else {
        return 0.0;
    };
    polygon
        .windows(2)
        .map(|w| {
            let (a, b) = (w[0] - origin, w[1] - origin);
            (a.x * b.y - a.y * b.x) * 0.5
        })
        .sum()
}

/// The strip between the two sides of a narrow closed loop: triangles whose outline is the loop,
/// in its direction. A loop of two points gives no triangles.
fn strip(surface: &Surface, points: &[Point3], params: &[Point2]) -> PolygonMesh {
    let n = points.len();
    let farthest = |from: usize| {
        (0..n)
            .max_by(|&a, &b| {
                points[from]
                    .distance2(points[a])
                    .total_cmp(&points[from].distance2(points[b]))
            })
            .unwrap_or(0)
    };
    // The loop's two ends, and its two sides from one end to the other.
    let start = farthest(0);
    let end = farthest(start);
    let ahead: Vec<usize> = (0..=(end + n - start) % n)
        .map(|i| (start + i) % n)
        .collect();
    let back: Vec<usize> = (0..=(start + n - end) % n)
        .map(|i| (start + n - i) % n)
        .collect();
    let along = |side: &[usize]| {
        let mut length = vec![0.0];
        for w in side.windows(2) {
            length.push(length[length.len() - 1] + points[w[0]].distance(points[w[1]]));
        }
        let total = length[length.len() - 1].max(f64::MIN_POSITIVE);
        length.into_iter().map(|l| l / total).collect::<Vec<f64>>()
    };
    let (ahead_at, back_at) = (along(&ahead), along(&back));
    let mut triangles: Vec<[usize; 3]> = Vec::with_capacity(n);
    let (mut i, mut j) = (0, 0);
    while i + 1 < ahead.len() || j + 1 < back.len() {
        let step_ahead =
            j + 1 >= back.len() || (i + 1 < ahead.len() && ahead_at[i + 1] <= back_at[j + 1]);
        let triangle = if step_ahead {
            i += 1;
            [ahead[i - 1], ahead[i], back[j]]
        } else {
            j += 1;
            [back[j], back[j - 1], ahead[i]]
        };
        if triangle[0] != triangle[1] && triangle[1] != triangle[2] && triangle[2] != triangle[0] {
            triangles.push(triangle);
        }
    }
    PolygonMesh::new(
        StandardAttributes {
            positions: points.to_vec(),
            uv_coords: params.iter().map(|p| Vector2::new(p.x, p.y)).collect(),
            normals: params.iter().map(|p| surface.normal(p.x, p.y)).collect(),
        },
        Faces::from_iter(
            triangles
                .into_iter()
                .map(|t| t.map(|i| (i, Some(i), Some(i)))),
        ),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use truck_modeling::builder;

    /// A 120 degree side face of a ball of radius 1, as [`crate::brep::Brep::sphere`] makes it.
    fn side() -> Surface {
        let ball = crate::brep::Brep::sphere(glam::DVec3::ZERO, 1.0).unwrap();
        ball.solid()
            .face_iter()
            .find(|f| f.edge_iter().count() == 4)
            .unwrap()
            .surface()
    }

    /// A face of the side's surface around a lens `width` wide, between two arcs that share their
    /// ends; turned over with `flip`.
    fn lens(width: f64, flip: bool) -> Face {
        let surface = side();
        let (Some((u0, u1)), Some((v0, v1))) = surface.try_range_tuple() else {
            panic!("the side of a ball has a bounded parameter range");
        };
        let at = |s: f64, t: f64| surface.subs(u0 + (u1 - u0) * s, v0 + (v1 - v0) * t);
        let (a, b) = (builder::vertex(at(0.4, 0.5)), builder::vertex(at(0.6, 0.5)));
        let one = builder::circle_arc(&a, &b, at(0.5, 0.5 - width / 2.0));
        let two = builder::circle_arc(&b, &a, at(0.5, 0.5 + width / 2.0));
        let wire = if flip {
            truck_modeling::Wire::from(vec![two.inverse(), one.inverse()])
        } else {
            truck_modeling::Wire::from(vec![one, two])
        };
        Face::new_unchecked(vec![wire], surface)
    }

    fn area(face: &Face, tol: f64) -> f64 {
        let meshed = crate::brep::triangulate_shell_robust(&Shell::from(vec![face.clone()]), tol);
        let mesh = meshed[0].surface().unwrap();
        let p = mesh.positions();
        mesh.tri_faces()
            .iter()
            .map(|t| {
                (p[t[1].pos] - p[t[0].pos])
                    .cross(p[t[2].pos] - p[t[0].pos])
                    .magnitude()
                    * 0.5
            })
            .sum()
    }

    #[test]
    fn a_hair_thin_face_meshes_as_itself_at_any_tolerance() {
        for width in [1e-2, 1e-3, 1e-4, 1e-5] {
            let face = lens(width, false);
            for tol in [0.1, 0.03, 0.01, 0.003, 0.001, 0.0003, 0.0001] {
                let got = area(&face, tol);
                // The whole side is 4.2.
                assert!(
                    got < 5.0 * (width + tol),
                    "width {width}, tolerance {tol}: area {got}"
                );
            }
        }
    }

    #[test]
    fn a_hole_in_the_whole_surface_stays_a_hole() {
        // Turned over, a fat boundary really does leave everything but the lens.
        let whole = area(&lens(0.2, true), 0.001);
        assert!(whole > 1.0, "area {whole}");
    }

    #[test]
    fn a_strip_covers_its_outline_once_in_its_direction() {
        let surface = Surface::Plane(truck_modeling::Plane::new(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ));
        let params: Vec<Point2> = [(0.0, 0.0), (1.0, -0.1), (2.0, -0.1), (3.0, 0.0), (1.4, 0.1)]
            .map(|(x, y)| Point2::new(x, y))
            .to_vec();
        let points: Vec<Point3> = params.iter().map(|p| Point3::new(p.x, p.y, 0.0)).collect();
        let mesh = strip(&surface, &points, &params);
        assert_eq!(mesh.tri_faces().len(), points.len() - 2);
        let mut outline: Vec<(usize, usize)> = Vec::new();
        for t in mesh.tri_faces() {
            for i in 0..3 {
                let side = (t[i].pos, t[(i + 1) % 3].pos);
                match outline.iter().position(|&(a, b)| (b, a) == side) {
                    Some(at) => drop(outline.swap_remove(at)),
                    None => outline.push(side),
                }
            }
        }
        outline.sort_unstable();
        assert_eq!(outline, [(0, 1), (1, 2), (2, 3), (3, 4), (4, 0)]);
        // Two boundary points only: nothing between them.
        assert!(
            strip(&surface, &points[..2], &params[..2])
                .tri_faces()
                .is_empty()
        );
    }
}
