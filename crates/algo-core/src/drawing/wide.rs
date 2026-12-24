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
    /// What its width fills, and lines for the pieces that have none. As in CAD programs, the weight
    /// of the line adds nothing to a width.
    pub(crate) fn parts(&self) -> Vec<Shape> {
        let wide = |c: &Corner| c.widths[0].max(c.widths[1]) > 0.0;
        if self.corners.len() < 2 || !self.corners.iter().any(wide) {
            return vec![Shape::Path(self.middle())];
        }
        let mut out: Vec<Shape> = bands(&self.corners, self.closed).into_iter().map(|b| Shape::Fill(Fill::solid(b))).collect();
        let (n, middle) = (self.corners.len(), self.middle());
        let pieces: Vec<_> = middle.segments().collect();
        for thin in (0..pieces.len()).collect::<Vec<_>>().chunk_by(|a, b| wide(&self.corners[*a % n]) == wide(&self.corners[*b % n])) {
            if !wide(&self.corners[thin[0] % n]) {
                let mut vertices: Vec<(DVec2, f64)> = thin.iter().map(|&k| (pieces[k].0, pieces[k].2)).collect();
                vertices.push((pieces[thin[thin.len() - 1]].1, 0.0));
                out.push(Shape::Path(Path { vertices, closed: false }));
            }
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::{Drawing, Layer, Linetype, render_drawing_png};

    fn corners(points: &[(f64, f64, f64)]) -> Vec<Corner> {
        points.iter().map(|&(x, y, wide)| Corner { at: DVec2::new(x, y), bulge: 0.0, widths: [wide; 2] }).collect()
    }

    #[test]
    fn the_weight_of_a_line_adds_nothing_to_its_width() {
        let frame = WidePath { corners: corners(&[(0.0, 0.0, 0.24), (30.0, 0.0, 0.24), (30.0, 20.0, 0.24), (0.0, 20.0, 0.24)]), closed: true };
        let parts = frame.parts();
        let area: f64 = parts.iter().map(|p| if let Shape::Fill(f) = p { f.loops.iter().map(Path::area).sum::<f64>().abs() } else { panic!("only what is filled: {p:?}") }).sum();
        assert!((area - 100.0 * 0.24).abs() < 1e-9, "{area}");
        // Pieces without a width are lines, one for those that follow each other.
        let arrow = WidePath { corners: corners(&[(0.0, 0.0, 0.0), (5.0, 0.0, 0.0), (5.0, 5.0, 2.0), (5.0, 8.0, 0.0)]), closed: false };
        let lines: Vec<Shape> = arrow.parts().into_iter().filter(|p| matches!(p, Shape::Path(_))).collect();
        let points = vec![(DVec2::ZERO, 0.0), (DVec2::new(5.0, 0.0), 0.0), (DVec2::new(5.0, 5.0), 0.0)];
        assert_eq!(lines, [Shape::Path(Path { vertices: points, closed: false })]);
    }

    /// The ink across a line in a picture, in millimetres.
    #[test]
    fn a_wide_line_is_as_wide_in_a_picture() {
        let mut d = Drawing { plot_scale: 1.0, page: Some((DVec2::ZERO, DVec2::splat(100.0))), ..Drawing::default() };
        let heavy = d.layer(Layer::new("FRAME", 7, Linetype::Continuous, 100));
        d.push(heavy, Shape::Wide(Box::new(WidePath { corners: corners(&[(20.0, 50.013, 0.24), (80.0, 50.013, 0.24)]), closed: false })));
        let mut file = Vec::new();
        render_drawing_png(&d, 1000, 1000, &mut file).unwrap();
        let mut reader = png::Decoder::new(std::io::Cursor::new(file)).read_info().unwrap();
        let mut pixels = vec![0; reader.output_buffer_size()];
        let info = reader.next_frame(&mut pixels).unwrap();
        let step = info.buffer_size() / 1_000_000;
        let ink = |x: usize| (300..700).map(|y| 1.0 - f64::from(pixels[(y * 1000 + x) * step]) / 255.0).sum::<f64>();
        // The page may keep a margin around it: the length of the line gives the size of a pixel.
        let long = (0..1000).filter(|&x| ink(x) > 0.5).count() as f64;
        let wide = ink(500) * 60.0 / long;
        assert!((wide - 0.24).abs() < 0.02, "{wide} mm");
    }
}
