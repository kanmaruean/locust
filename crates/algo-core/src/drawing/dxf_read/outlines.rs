//! Lines, arcs, polylines, meshes and filled corners.

use std::collections::HashSet;
use std::f64::consts::{PI, TAU};

use glam::{DVec2, DVec3};

use super::build::{Build, Look, Place, Target, plane_axes};
use super::pairs::Item;
use crate::drawing::{Fill, Path, Shape, bulge_arc};

/// Most edges one mesh shows.
const MAX_EDGES: usize = 200_000;

/// A corner of a polyline: where it is, and the bulge and the widths of the piece after it.
#[derive(Debug, Clone, Copy, Default)]
struct Corner {
    at: DVec2,
    bulge: f64,
    widths: [f64; 2],
}

/// How far round an arc goes from one angle to another, a whole turn when they are the same.
pub(super) fn sweep(start: f64, end: f64) -> f64 {
    let s = (end - start).rem_euclid(TAU);
    if s < 1e-12 || TAU - s < 1e-12 { TAU } else { s }
}

impl<'a, 'f> Build<'a, 'f> {
    pub fn outline(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        let on = |p: DVec3| place.at.transform_point3(p).truncate();
        match i.kind {
            "LINE" => {
                if let (Some(a), Some(b)) = (i.point(10), i.point(11)) {
                    self.add(target, look, Shape::Line(on(a), on(b)));
                }
            }
            "POINT" => {
                // Dimensions mark what they measure with points on a layer of their own.
                let marks = self.letters.name(i.text(8).unwrap_or(b"")).eq_ignore_ascii_case("DEFPOINTS");
                if let Some(p) = i.point(10).filter(|_| !marks) {
                    self.notes.count("# points came in as dots");
                    self.add(target, look, Shape::Line(on(p), on(p)));
                }
            }
            "CIRCLE" | "ARC" => {
                let (Some(c), Some(r)) = (i.point(10), i.real(40).map(f64::abs).filter(|r| *r > 0.0)) else { return };
                let center = c.truncate();
                let shape = if i.kind == "CIRCLE" {
                    Shape::Circle { center, radius: r }
                } else {
                    let start = i.real(50).unwrap_or(0.0).to_radians();
                    let end = start + sweep(start, i.real(51).unwrap_or(360.0).to_radians());
                    Shape::Arc { center, radius: r, start, end }
                };
                self.add_flat(target, look, i, place, c.z, vec![shape]);
            }
            "ELLIPSE" => {
                let (Some(c), Some(major)) = (i.point(10), i.point(11)) else { return };
                let to_plane = plane_axes(i.point(210).unwrap_or(DVec3::Z)).transpose();
                let (c, major) = (to_plane * c, to_plane * major);
                let start = i.real(41).unwrap_or(0.0);
                let end = start + sweep(start, i.real(42).unwrap_or(TAU));
                let ratio = i.real(40).unwrap_or(1.0);
                let shape = Shape::Ellipse { center: c.truncate(), major: major.truncate(), ratio, start, end };
                self.add_flat(target, look, i, place, c.z, vec![shape]);
            }
            "SOLID" | "TRACE" => {
                let (Some(a), Some(b), Some(c)) = (i.point(10), i.point(11), i.point(12)) else { return };
                let d = i.point(13).unwrap_or(c);
                let z = a.z;
                let [a, b, c, d] = [a, b, c, d].map(DVec3::truncate);
                // The corners go zigzag, not around.
                let shape = if c == d {
                    Shape::Solid([a, b, c])
                } else {
                    let vertices = [a, b, d, c].map(|p| (p, 0.0)).to_vec();
                    Shape::Fill(Fill::solid(vec![Path { vertices, closed: true }]))
                };
                self.add_flat(target, look, i, place, z, vec![shape]);
            }
            "3DFACE" => {
                let mut corners: Vec<DVec3> = [10, 11, 12, 13].into_iter().filter_map(|c| i.point(c)).collect();
                if corners.len() == 4 && corners[2] == corners[3] {
                    corners.pop();
                }
                let corners: Vec<DVec2> = corners.into_iter().map(on).collect();
                let hidden = i.flags(70);
                self.ring(&corners, |k| hidden >> k & 1 == 0, look, target);
            }
            "LWPOLYLINE" => self.light_polyline(i, place, look, target),
            "POLYLINE" => self.polyline(i, place, look, target),
            "MLINE" => self.multiline(i, place, look, target),
            "MESH" => self.mesh(i, place, look, target),
            _ => self.spline(i, place, look, target),
        }
    }

    /// The sides of a face: one closed path, or lines where some of them don't show.
    fn ring(&mut self, corners: &[DVec2], shows: impl Fn(usize) -> bool, look: Look, target: &mut Target) {
        let n = corners.len();
        if n < 2 {
            return;
        }
        if n > 2 && (0..n).all(&shows) {
            let vertices = corners.iter().map(|p| (*p, 0.0)).collect();
            return self.add(target, look, Shape::Path(Path { vertices, closed: true }));
        }
        for k in (0..n).filter(|k| shows(*k)) {
            self.add(target, look, Shape::Line(corners[k], corners[(k + 1) % n]));
        }
    }

    fn light_polyline(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        let mut corners: Vec<Corner> = Vec::new();
        let width = i.real(43).unwrap_or(0.0);
        for p in i.pairs {
            let v = p.real().unwrap_or(0.0);
            match (p.code, corners.last_mut()) {
                (10, _) => corners.push(Corner { at: DVec2::new(v, 0.0), bulge: 0.0, widths: [width; 2] }),
                (20, Some(c)) => c.at.y = v,
                (40, Some(c)) => c.widths[0] = v,
                (41, Some(c)) => c.widths[1] = v,
                (42, Some(c)) => c.bulge = v,
                _ => {}
            }
        }
        let height = i.real(38).unwrap_or(0.0);
        self.corners(&corners, i.flags(70) & 1 == 1, height, i, place, look, target);
    }

    /// A polyline of the plane, as a path, with what its width fills.
    #[allow(clippy::too_many_arguments)]
    fn corners(&mut self, corners: &[Corner], closed: bool, height: f64, i: &Item, place: &Place, look: Look, target: &mut Target) {
        if corners.len() < 2 {
            return;
        }
        let vertices = corners.iter().map(|c| (c.at, c.bulge)).collect();
        let mut shapes = vec![Shape::Path(Path { vertices, closed })];
        if corners.iter().any(|c| c.widths[0].max(c.widths[1]) > 0.0) {
            self.notes.count("# polylines with a width came in as lines with filled shapes on them");
            shapes.extend(bands(corners, closed).into_iter().map(|b| Shape::Fill(Fill::solid(b))));
        }
        self.add_flat(target, look, i, place, height, shapes);
    }

    fn polyline(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        const CLOSED: i64 = 1;
        const IN_SPACE: i64 = 8;
        const GRID: i64 = 16;
        const CLOSED_ACROSS: i64 = 32;
        const FACES: i64 = 64;
        /// Control points kept beside the curve drawn from them.
        const FRAME: i64 = 16;
        let flags = i.flags(70);
        let on = |p: DVec3| place.at.transform_point3(p).truncate();
        let shown: Vec<&Item> = i.parts.iter().filter(|v| v.flags(70) & FRAME == 0).collect();
        let points = || shown.iter().map(|v| v.point(10).unwrap_or(DVec3::ZERO));
        if flags & FACES != 0 {
            // Its corners come first, then faces that count them from 1; a side starting at a
            // negative number doesn't show.
            let (faces, corners): (Vec<&Item>, Vec<&Item>) = shown.iter().partition(|v| v.flags(70) & 192 == 128);
            let corners: Vec<DVec2> = corners.iter().map(|v| on(v.point(10).unwrap_or(DVec3::ZERO))).collect();
            let faces = faces.iter().map(|f| [71, 72, 73, 74].map(|c| f.flags(c)).into_iter().filter(|n| *n != 0).collect::<Vec<_>>());
            let sides = faces.flat_map(|f| {
                let side = |k: usize| (f[k].unsigned_abs() as usize, f[(k + 1) % f.len()].unsigned_abs() as usize, f[k] > 0);
                (0..f.len()).map(side).collect::<Vec<_>>()
            });
            let sides = sides.filter(|s| s.2).map(|(a, b, _)| (a - 1, b - 1)).collect::<Vec<_>>();
            return self.edges(&corners, sides.into_iter(), look, target);
        }
        if flags & GRID != 0 {
            let corners: Vec<DVec2> = points().map(on).collect();
            // A smoothed net has other counts than the one it was made from.
            let count = |smooth: i32, plain: i32| [smooth, plain].into_iter().map(|c| i.flags(c)).find(|n| *n > 0).unwrap_or(0) as usize;
            let (m, n) = if i.flags(75) > 0 { (count(73, 71), count(74, 72)) } else { (count(71, 73), count(72, 74)) };
            if m.checked_mul(n).is_none_or(|all| all > corners.len()) {
                return self.notes.left_out("damaged POLYLINE mesh");
            }
            let (across, along) = (flags & CLOSED != 0, flags & CLOSED_ACROSS != 0);
            let sides = (0..m).flat_map(|r| {
                (0..n).flat_map(move |c| {
                    let down = (r + 1 < m || across).then_some((r * n + c, (r + 1) % m * n + c));
                    let right = (c + 1 < n || along).then_some((r * n + c, r * n + (c + 1) % n));
                    down.into_iter().chain(right)
                })
            });
            return self.edges(&corners, sides, look, target);
        }
        let closed = flags & CLOSED != 0;
        if flags & IN_SPACE != 0 {
            let vertices: Vec<(DVec2, f64)> = points().map(|p| (on(p), 0.0)).collect();
            if vertices.len() > 1 {
                self.add(target, look, Shape::Path(Path { vertices, closed }));
            }
            return;
        }
        let usual = [i.real(40).unwrap_or(0.0), i.real(41).unwrap_or(0.0)];
        let corners: Vec<Corner> = shown
            .iter()
            .map(|v| Corner {
                at: v.point(10).unwrap_or(DVec3::ZERO).truncate(),
                bulge: v.real(42).unwrap_or(0.0),
                widths: [v.real(40).unwrap_or(usual[0]), v.real(41).unwrap_or(usual[1])],
            })
            .collect();
        let height = i.point(10).map_or(0.0, |p| p.z);
        self.corners(&corners, closed, height, i, place, look, target);
    }

    /// The edges of a mesh, each drawn once.
    fn edges(&mut self, corners: &[DVec2], sides: impl Iterator<Item = (usize, usize)>, look: Look, target: &mut Target) {
        let mut seen = HashSet::new();
        for (a, b) in sides {
            let (Some(&p), Some(&q)) = (corners.get(a), corners.get(b)) else { continue };
            if p == q || !seen.insert((a.min(b), a.max(b))) {
                continue;
            }
            if seen.len() > MAX_EDGES {
                return self.notes.count("# meshes are shown in part: they have too many edges");
            }
            self.add(target, look, Shape::Line(p, q));
        }
    }

    fn mesh(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        let on = |p: DVec3| place.at.transform_point3(p).truncate();
        let Some(faces) = i.pairs.iter().position(|p| p.code == 93) else { return };
        let corners: Vec<DVec2> = super::pairs::points(&i.pairs[..faces], 10).into_iter().map(on).collect();
        // Each face is its number of corners and then which ones.
        let mut list = i.pairs[faces + 1..].iter().take_while(|p| p.code == 90).map(|p| p.whole().unwrap_or(0).max(0) as usize);
        let mut sides = Vec::new();
        while let Some(n) = list.next() {
            let face: Vec<usize> = list.by_ref().take(n).collect();
            sides.extend((0..face.len()).map(|k| (face[k], face[(k + 1) % face.len()])));
        }
        self.edges(&corners, sides.into_iter(), look, target);
    }

    /// Parallel lines drawn as one, such as walls: a path for each of its lines.
    fn multiline(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        const CLOSED: i64 = 2;
        let starts: Vec<usize> = i.pairs.iter().enumerate().filter(|(_, p)| p.code == 11).map(|(n, _)| n).collect();
        let mut lines: Vec<Vec<(DVec2, f64)>> = Vec::new();
        let mut cut = false;
        for (n, &from) in starts.iter().enumerate() {
            let own = &i.pairs[from..starts.get(n + 1).copied().unwrap_or(i.pairs.len())];
            let vertex = Item { kind: "", pairs: own, extra: &[], parts: Vec::new() };
            let (Some(at), across) = (vertex.point(11), vertex.point(13).unwrap_or(DVec3::Y)) else { continue };
            // For each line, how far off along the mitre it is, and then where it is cut.
            for (line, (k, _)) in own.iter().enumerate().filter(|(_, p)| p.code == 74).enumerate() {
                let values: Vec<f64> = own[k + 1..].iter().take_while(|p| p.code == 41).filter_map(|p| p.real()).collect();
                if lines.len() <= line {
                    lines.push(Vec::new());
                }
                cut |= values.len() > 2;
                let off = values.first().copied().unwrap_or(0.0);
                lines[line].push((place.at.transform_point3(at + across * off).truncate(), 0.0));
            }
        }
        if cut {
            self.notes.count("# multilines cut open with MLEDIT are shown whole");
        }
        let closed = i.flags(71) & CLOSED != 0;
        for vertices in lines.into_iter().filter(|l| l.len() > 1) {
            self.add(target, look, Shape::Path(Path { vertices, closed }));
        }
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
