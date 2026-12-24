//! Polylines with a width, as frames and arrows in CAD files have it: the file's own corners and
//! widths, and what they fill.

use std::f64::consts::PI;

use glam::{DAffine2, DVec2};

use super::flat::mean_scale;
use super::{Fill, Path, Shape, bulge_arc};

/// A corner of a polyline: where it is, and the bulge and the widths of the piece after it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Corner {
    pub at: DVec2,
    pub bulge: f64,
    /// Where the piece starts and where it ends, sized with the drawing.
    pub widths: [f64; 2],
}

/// A polyline whose pieces have a width.
#[derive(Debug, Clone, PartialEq)]
pub struct WidePath {
    pub corners: Vec<Corner>,
    pub closed: bool,
}

impl WidePath {
    /// The line in its middle, and what its width fills.
    pub(crate) fn parts(&self) -> Vec<Shape> {
        let mut out = vec![Shape::Path(self.middle())];
        if self.corners.len() > 1 && self.corners.iter().any(|c| c.widths[0].max(c.widths[1]) > 0.0) {
            out.extend(bands(&self.corners, self.closed).into_iter().map(|b| Shape::Fill(Fill::solid(b))));
        }
        out
    }

    pub(crate) fn middle(&self) -> Path {
        Path { vertices: self.corners.iter().map(|c| (c.at, c.bulge)).collect(), closed: self.closed }
    }

    /// Moved, turned and made bigger by `m`, which stretches nothing.
    pub(crate) fn transformed(&self, m: &DAffine2) -> Self {
        let k = mean_scale(&m.matrix2);
        let flip = if m.matrix2.determinant() < 0.0 { -1.0 } else { 1.0 };
        let on = |c: &Corner| Corner { at: m.transform_point2(c.at), bulge: c.bulge * flip, widths: c.widths.map(|w| w * k) };
        Self { corners: self.corners.iter().map(on).collect(), closed: self.closed }
    }
}

/// What the widths of a polyline fill: loops that belong together where its pieces meet edge to
/// edge, others on their own.
fn bands(corners: &[Corner], closed: bool) -> Vec<Vec<Path>> {
    let n = corners.len();
    let count = if closed { n } else { n - 1 };
    // The directions a piece sets off and arrives in.
    let ways: Vec<[DVec2; 2]> = (0..count)
        .map(|k| {
            let (a, b, bulge) = (corners[k].at, corners[(k + 1) % n].at, corners[k].bulge);
            let straight = (b - a).normalize_or_zero();
            let half = 2.0 * bulge.atan();
            [DVec2::from_angle(-half).rotate(straight), DVec2::from_angle(half).rotate(straight)]
        })
        .collect();
    // The offset to the left where piece `k` starts or ends, and whether its neighbour there shares
    // it, both being cut along the mitre between them.
    let side = |k: usize, end: usize| -> (DVec2, bool) {
        let (way, half) = (ways[k][end], 0.5 * corners[k].widths[end]);
        let next = if end == 1 { k + 1 } else { k + count - 1 };
        let is_there = closed || if end == 1 { k + 1 < count } else { k > 0 };
        let other = next % count;
        let (other_way, other_half) = (ways[other][1 - end], 0.5 * corners[other].widths[1 - end]);
        let open = 1.0 + way.dot(other_way);
        if !is_there || (half - other_half).abs() > 1e-9 * half.max(other_half) || open < 0.3 {
            return (way.perp() * half, false);
        }
        ((way + other_way).perp() * (half / open), true)
    };
    let mut out: Vec<Vec<Path>> = Vec::new();
    let mut joined = false;
    for k in 0..count {
        let (a, b, bulge) = (corners[k].at, corners[(k + 1) % n].at, corners[k].bulge);
        if a == b || corners[k].widths[0].max(corners[k].widths[1]) <= 0.0 {
            joined = false;
            continue;
        }
        let ((from, _), (to, meets)) = (side(k, 0), side(k, 1));
        let vertices = if bulge == 0.0 {
            vec![(a + from, 0.0), (a - from, 0.0), (b - to, 0.0), (b + to, 0.0)]
        } else if corners[k].widths[0] == corners[k].widths[1] {
            vec![(a - from, bulge), (b - to, 0.0), (b + to, -bulge), (a + from, 0.0)]
        } else {
            // Growing along an arc: no arcs any more.
            let (c, r, start, turn) = bulge_arc(a, b, bulge);
            let steps = (turn.abs() / (PI / 24.0)).ceil() as usize;
            let at = |s: f64, side: f64| {
                let half = 0.5 * (corners[k].widths[0] + (corners[k].widths[1] - corners[k].widths[0]) * s);
                (c + DVec2::from_angle(start + turn * s) * (r + side * half), 0.0)
            };
            let s = |j: usize| j as f64 / steps as f64;
            (0..=steps).map(|j| at(s(j), 1.0)).chain((0..=steps).rev().map(|j| at(s(j), -1.0))).collect()
        };
        let band = Path { vertices, closed: true };
        match out.last_mut() {
            Some(last) if joined => last.push(band),
            _ => out.push(vec![band]),
        }
        joined = meets;
    }
    out
}
