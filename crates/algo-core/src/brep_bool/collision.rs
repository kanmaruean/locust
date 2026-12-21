//! Segments where two triangle meshes cross, as truck's `Collision::extract_interference` finds
//! them, but without dropping small triangles.
//!
//! Truck skips every triangle whose edge cross product is within its absolute `TOLERANCE` of
//! zero in each component, that is, any triangle with an area below about 1e-6. At fine boolean
//! tolerances (1e-5 on a part a unit across) a quarter or more of a sphere's triangles are that
//! small, so the crossing curve comes back in dozens of pieces with gaps between them and the
//! boolean fails. Here a triangle is skipped only when it is degenerate for its own size, and the
//! slack on the inside test scales with the triangle. For meshes whose triangles all have an area
//! above about 5e-4, the segments are the same as truck's, in the same order.

use truck_geometry::base::hash::take_one_unit;
use truck_meshalgo::prelude::PolygonMesh;
use truck_modeling::{EuclideanSpace, InnerSpace, MetricSpace, Point3, TOLERANCE2, Vector3};

/// Smallest sine of a triangle's sharpest angle for it to count as a triangle at all.
const MIN_RELATIVE_AREA: f64 = 1e-10;

/// How far past a triangle's edge a crossing still counts as inside it, relative to the square
/// of twice the triangle's area.
const SLACK_PER_AREA2: f64 = 1e-6;

/// Segments where the triangles of `poly0` cross those of `poly1`.
pub(crate) fn mesh_interference(poly0: &PolygonMesh, poly1: &PolygonMesh) -> Vec<(Point3, Point3)> {
    let Some(&first) = poly0.positions().first() else {
        return Vec::new();
    };
    let unit = take_one_unit(first);
    let tris0: Vec<[Point3; 3]> = triangles(poly0);
    let tris1: Vec<[Point3; 3]> = triangles(poly1);
    let mut segments = Vec::new();
    // Pairs are tested as the sweep finds them: fine meshes overlap along the sweep direction
    // in billions of pairs, far too many to collect first.
    for_each_overlapping_pair(sorted_endpoints(&tris0, &tris1, unit), |i0, i1| {
        let (tri0, tri1) = (tris0[i0], tris1[i1]);
        if !disjoint_bounds(tri0, tri1)
            && let Some(segment) = collide_triangles(tri0, tri1)
        {
            segments.push(segment);
        }
    });
    segments
}

fn triangles(poly: &PolygonMesh) -> Vec<[Point3; 3]> {
    let positions = poly.positions();
    poly.faces()
        .triangle_iter()
        .map(|face| [0, 1, 2].map(|i| positions[face[i].pos]))
        .collect()
}

/// Whether a triangle has no area to speak of. A triangle that truck keeps is kept; one that
/// truck skips (each component of the edge cross product below `TOLERANCE`) is skipped only
/// when it is also degenerate for the length of its own edges.
fn is_degenerate(tri: [Point3; 3]) -> bool {
    let normal = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
    if !below_truck_tolerance(normal) {
        return false;
    }
    let longest2 = [
        tri[0].distance2(tri[1]),
        tri[1].distance2(tri[2]),
        tri[2].distance2(tri[0]),
    ]
    .into_iter()
    .fold(0.0, f64::max);
    normal.magnitude() <= MIN_RELATIVE_AREA * longest2
}

fn below_truck_tolerance(v: Vector3) -> bool {
    const TOLERANCE: f64 = truck_modeling::TOLERANCE;
    v.x.abs() < TOLERANCE && v.y.abs() < TOLERANCE && v.z.abs() < TOLERANCE
}

#[derive(Clone, Copy, PartialEq, PartialOrd)]
enum EndKind {
    Front,
    Back,
}

#[derive(Clone, Copy, PartialEq, PartialOrd)]
struct EndPoint {
    value: f64,
    kind: EndKind,
    mesh: usize,
    index: usize,
}

fn sorted_endpoints(tris0: &[[Point3; 3]], tris1: &[[Point3; 3]], unit: Vector3) -> Vec<EndPoint> {
    let mut ends = Vec::with_capacity(2 * (tris0.len() + tris1.len()));
    for (mesh, tris) in [tris0, tris1].into_iter().enumerate() {
        for (index, &tri) in tris.iter().enumerate() {
            if is_degenerate(tri) {
                continue;
            }
            let along = tri.map(|p| p.to_vec().dot(unit));
            let lo = along[0].min(along[1]).min(along[2]);
            let hi = along[0].max(along[1]).max(along[2]);
            ends.push(EndPoint {
                value: lo,
                kind: EndKind::Front,
                mesh,
                index,
            });
            ends.push(EndPoint {
                value: hi,
                kind: EndKind::Back,
                mesh,
                index,
            });
        }
    }
    ends.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Greater));
    ends
}

/// Calls `pair` for every two triangles, one from each mesh, whose extents along the sweep
/// direction overlap, in the order truck's sweep finds them.
fn for_each_overlapping_pair(ends: Vec<EndPoint>, mut pair: impl FnMut(usize, usize)) {
    let mut open = [Vec::<usize>::new(), Vec::<usize>::new()];
    for EndPoint {
        kind, mesh, index, ..
    } in ends
    {
        match kind {
            EndKind::Front => {
                open[mesh].push(index);
                for &other in &open[1 - mesh] {
                    if mesh == 0 {
                        pair(index, other);
                    } else {
                        pair(other, index);
                    }
                }
            }
            EndKind::Back => {
                if let Some(at) = open[mesh].iter().position(|&i| i == index) {
                    open[mesh].swap_remove(at);
                }
            }
        }
    }
}

fn disjoint_bounds(tri0: [Point3; 3], tri1: [Point3; 3]) -> bool {
    (0..3).any(|axis| {
        let lo0 = tri0.iter().map(|p| p[axis]).fold(f64::INFINITY, f64::min);
        let hi0 = tri0
            .iter()
            .map(|p| p[axis])
            .fold(f64::NEG_INFINITY, f64::max);
        let lo1 = tri1.iter().map(|p| p[axis]).fold(f64::INFINITY, f64::min);
        let hi1 = tri1
            .iter()
            .map(|p| p[axis])
            .fold(f64::NEG_INFINITY, f64::max);
        hi0 < lo1 || hi1 < lo0
    })
}

/// Where the segment crosses the triangle's plane, when that point is inside the triangle.
fn collide_segment_triangle(seg: [Point3; 2], tri: [Point3; 3]) -> Option<Point3> {
    let ab = tri[1] - tri[0];
    let bc = tri[2] - tri[1];
    let ca = tri[0] - tri[2];
    let normal = ab.cross(ca);
    if is_degenerate(tri) {
        return None;
    }
    let ap = seg[0] - tri[0];
    let aq = seg[1] - tri[0];
    let dot_p = ap.dot(normal);
    let dot_q = aq.dot(normal);
    if dot_p * dot_q > 0.0 {
        return None;
    }
    let h = seg[0] + dot_p / (dot_p - dot_q) * (seg[1] - seg[0]);
    // Each test below is an edge times the normal times a distance, so it scales as the
    // triangle's area squared. Truck lets a point past an edge by a fixed `TOLERANCE2`, which on
    // a triangle of area 1e-6 would let in points a whole triangle away; it is capped here at
    // the same small share of every triangle's own size, which changes nothing for triangles
    // with an area above about 5e-4.
    let slack = TOLERANCE2.min(SLACK_PER_AREA2 * normal.magnitude2());
    let inside = f64::signum(ab.cross(normal).dot(h - tri[0]) + slack)
        + f64::signum(bc.cross(normal).dot(h - tri[1]) + slack)
        + f64::signum(ca.cross(normal).dot(h - tri[2]) + slack);
    (inside >= 2.0).then_some(h)
}

fn collide_triangles(tri0: [Point3; 3], tri1: [Point3; 3]) -> Option<(Point3, Point3)> {
    let hits = [
        collide_segment_triangle([tri0[0], tri0[1]], tri1),
        collide_segment_triangle([tri0[1], tri0[2]], tri1),
        collide_segment_triangle([tri0[2], tri0[0]], tri1),
        collide_segment_triangle([tri1[0], tri1[1]], tri0),
        collide_segment_triangle([tri1[1], tri1[2]], tri0),
        collide_segment_triangle([tri1[2], tri1[0]], tri0),
    ];
    let mut ends: (Option<Point3>, Option<Point3>) = (None, None);
    for hit in hits {
        match ends {
            (None, _) => ends.0 = hit,
            (Some(_), None) => ends.1 = hit,
            (Some(ref mut p), Some(ref mut q)) => {
                if let Some(pt) = hit {
                    let dist0 = pt.distance2(*p);
                    let dist1 = pt.distance2(*q);
                    let dist2 = p.distance2(*q);
                    if dist2 < dist0 {
                        *q = pt;
                    } else if dist2 < dist1 {
                        *p = pt;
                    }
                }
            }
        }
    }
    match ends {
        (Some(a), Some(b)) => Some((a, b)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep::{Brep, triangulate_shell_robust};
    use truck_meshalgo::prelude::{Collision, StandardAttributes, StandardVertex};
    use truck_modeling::Shell;

    fn triangle_mesh(points: [Point3; 3]) -> PolygonMesh {
        let vertex = |pos| StandardVertex {
            pos,
            uv: None,
            nor: None,
        };
        PolygonMesh::new(
            StandardAttributes {
                positions: points.to_vec(),
                ..Default::default()
            },
            truck_meshalgo::prelude::Faces::from_iter([[vertex(0), vertex(1), vertex(2)]]),
        )
    }

    #[test]
    fn small_triangles_still_cross() {
        // Two triangles 0.001 across, each with an area of 5e-7, crossing at right angles.
        let s = 1e-3;
        let flat = triangle_mesh([
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(s, 0.0, 0.0),
            Point3::new(0.0, s, 0.0),
        ]);
        let upright = triangle_mesh([
            Point3::new(0.2 * s, 0.2 * s, -0.5 * s),
            Point3::new(0.2 * s, 0.2 * s, 0.5 * s),
            Point3::new(0.2 * s, -0.8 * s, 0.5 * s),
        ]);
        // Truck takes both for degenerate and finds nothing.
        assert!(flat.extract_interference(&upright).is_empty());

        let segments = mesh_interference(&flat, &upright);
        assert_eq!(segments.len(), 1);
        let (a, b) = segments[0];
        for p in [a, b] {
            assert!(p.z.abs() < 1e-12 && (p.x - 0.2 * s).abs() < 1e-12, "{p:?}");
        }
        // From the flat triangle's edge y = 0 to the upright one's edge, at y = 0.2 * s.
        let (lo, hi) = if a.y < b.y { (a.y, b.y) } else { (b.y, a.y) };
        assert!(
            lo.abs() < 1e-12 && (hi - 0.2 * s).abs() < 1e-12,
            "{a:?} {b:?}"
        );

        // A triangle with no area is still left out.
        let sliver = triangle_mesh([
            Point3::new(0.2 * s, 0.2 * s, -0.5 * s),
            Point3::new(0.2 * s, 0.2 * s, 0.5 * s),
            Point3::new(0.2 * s, 0.2 * s, 0.0),
        ]);
        assert!(mesh_interference(&flat, &sliver).is_empty());
    }

    #[test]
    fn ordinary_meshes_give_truck_s_segments_in_truck_s_order() {
        let rod = Brep::cylinder(glam::DVec3::ZERO, 1.0, 2.0).unwrap();
        let ball = Brep::sphere(glam::DVec3::new(1.1, 0.0, 1.0), 0.3).unwrap();
        let meshes = |brep: &Brep| {
            let shell: Shell = brep.solid().face_iter().cloned().collect();
            let meshed = triangulate_shell_robust(&shell, 0.01);
            meshed
                .face_iter()
                .filter_map(|face| face.surface())
                .collect::<Vec<_>>()
        };
        let mut crossings = 0;
        for mesh0 in meshes(&rod) {
            for mesh1 in meshes(&ball) {
                let ours = mesh_interference(&mesh0, &mesh1);
                crossings += ours.len();
                assert_eq!(ours, mesh0.extract_interference(&mesh1));
            }
        }
        assert!(
            crossings > 50,
            "the rod and the ball should cross, got {crossings}"
        );
    }
}
