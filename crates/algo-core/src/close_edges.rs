//! Keeping apart edges that would mesh as one line.
//!
//! Where a hole only just cuts into a cavity, it opens a window between two short edges that join
//! the same two corners. When both bend by less than the chord tolerance, truck divides neither,
//! and each becomes the straight line between the corners. The window is then a slit with no
//! width: the faces on both sides of it meet along one line, four triangles to it, and the mesh
//! of a sound solid doesn't close until the tolerance is finer than the window.
//!
//! [`parted`] gives such edges a point in their middle, which opens the window at any tolerance.

use std::collections::{HashMap, HashSet};

use truck_modeling::{
    BoundedCurve, Curve, ParameterDivision1D, ParameterRange, ParametricCurve, Point3, Shell,
    Surface, Vector3,
};

/// `shell` with a point in the middle of the edges that would mesh as one line at `tol`, or
/// `None` when it has none.
pub(crate) fn parted(
    shell: &Shell,
    tol: f64,
) -> Option<truck_topology::Shell<Point3, Parted, Surface>> {
    let mut seen = HashSet::new();
    let mut between: HashMap<_, Vec<_>> = HashMap::new();
    for edge in shell.edge_iter().filter(|edge| seen.insert(edge.id())) {
        let ends = [edge.absolute_front().id(), edge.absolute_back().id()];
        if ends[0] != ends[1] {
            let turned = between.contains_key(&[ends[1], ends[0]]);
            let ends = if turned { [ends[1], ends[0]] } else { ends };
            between.entry(ends).or_default().push(edge);
        }
    }
    let mut close = HashSet::new();
    for mut edges in between.into_values().filter(|edges| edges.len() > 1) {
        edges.retain(|edge| {
            let curve = edge.curve();
            curve.parameter_division(curve.range_tuple(), tol).0.len() == 2
        });
        if edges.len() > 1 {
            close.extend(edges.iter().map(|edge| edge.id()));
        }
    }
    if close.is_empty() {
        return None;
    }
    let whole = |curve: &Curve| Parted {
        curve: curve.clone(),
        halved: false,
    };
    let parted = shell.mapped(|p| *p, whole, Surface::clone);
    for (edge, copy) in shell.edge_iter().zip(parted.edge_iter()) {
        let curve = edge.curve();
        // A straight edge stays the line that the others now leave.
        if close.contains(&edge.id()) && !matches!(curve, Curve::Line(_)) {
            copy.set_curve(Parted {
                curve,
                halved: true,
            });
        }
    }
    Some(parted)
}

/// A curve that truck divides in its middle, at the least, when it is `halved`.
#[derive(Clone)]
pub(crate) struct Parted {
    curve: Curve,
    halved: bool,
}

impl ParametricCurve for Parted {
    type Point = Point3;
    type Vector = Vector3;

    fn subs(&self, t: f64) -> Point3 {
        self.curve.subs(t)
    }

    fn der(&self, t: f64) -> Vector3 {
        self.curve.der(t)
    }

    fn der2(&self, t: f64) -> Vector3 {
        self.curve.der2(t)
    }

    fn parameter_range(&self) -> ParameterRange {
        self.curve.parameter_range()
    }

    fn period(&self) -> Option<f64> {
        self.curve.period()
    }
}

impl BoundedCurve for Parted {}

impl ParameterDivision1D for Parted {
    type Point = Point3;

    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<Point3>) {
        let (mut params, mut points) = self.curve.parameter_division(range, tol);
        if self.halved && params.len() == 2 {
            let middle = 0.5 * (range.0 + range.1);
            params.insert(1, middle);
            points.insert(1, self.curve.subs(middle));
        }
        (params, points)
    }
}
