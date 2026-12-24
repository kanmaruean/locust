//! Flat shapes with holes cut into triangles between the points of their outlines.

use glam::DVec2;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation, mitigate_underflow};

/// Counter-clockwise triangles between closed outlines, by place in all their points taken
/// together, where `within` says that a point is inside the shape. None when outlines touch or
/// cross, or a point comes twice.
pub(crate) fn fill<R: AsRef<[DVec2]>>(rings: &[R], within: impl Fn(DVec2) -> bool) -> Option<Vec<[u32; 3]>> {
    let mut mesh = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
    let mut handles = Vec::new();
    for p in rings.iter().flat_map(AsRef::as_ref) {
        // Rounding can leave a corner a hair off an axis, closer than the triangulation takes.
        handles.push(mesh.insert(mitigate_underflow(Point2::new(p.x, p.y))).ok()?);
    }
    if mesh.num_vertices() != handles.len() {
        return None;
    }
    let mut start = 0;
    for ring in rings.iter().map(AsRef::as_ref) {
        for i in 0..ring.len() {
            let (a, b) = (handles[start + i], handles[start + (i + 1) % ring.len()]);
            if !mesh.can_add_constraint(a, b) {
                return None;
            }
            mesh.add_constraint(a, b);
        }
        start += ring.len();
    }
    Some(
        mesh.inner_faces()
            .filter(|f| {
                let c = f.center();
                within(DVec2::new(c.x, c.y))
            })
            .map(|f| f.vertices().map(|v| v.fix().index() as u32))
            .collect(),
    )
}
