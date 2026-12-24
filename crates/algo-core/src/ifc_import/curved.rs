//! Meshes of faces on curved surfaces. Every edge is divided once for the two faces that share
//! it, so the faces of a closed solid close; between their edges, faces are divided until they are
//! within the tolerance.

use std::collections::hash_map::Entry;
use std::collections::{HashMap, HashSet};
use std::f64::consts::{PI, TAU};

use glam::{DMat4, DVec2, DVec3, DVec4};

use super::curves::{Path, SAME, de_boor, knot_list};
use super::faces::{Triangles, fill_face, fill_with};
use super::file::Entity;
use super::profiles::signed_area;
use super::{MAX_DEPTH, Reader, Res};
use crate::geometry::Mesh;

/// Most pieces a face is divided into along each of its two directions, before what is still off
/// is divided further.
const MOST_STEPS: usize = 128;
/// Times what is still off is divided further, and the points of one face after which it is not.
const ROUNDS: usize = 6;
const MOST_POINTS: usize = 20_000;

/// A surface with a place for every (u, v). Lengths are in millimetres and angles in radians.
enum Surface {
    Cylinder {
        place: DMat4,
        radius: f64,
    },
    Sphere {
        place: DMat4,
        radius: f64,
    },
    Torus {
        place: DMat4,
        radius: f64,
        tube: f64,
    },
    /// A curve pushed along a direction: u along the curve, v along the direction.
    Pushed {
        curve: Path,
        along: DVec3,
    },
    /// A curve turned about the z axis of `place`: u is the angle, v along the curve, which is
    /// given by its distance from the axis and its height.
    Turned {
        place: DMat4,
        curve: Path,
    },
    Spline(Spline),
}

struct Spline {
    degree: [usize; 2],
    knots: [Vec<f64>; 2],
    /// Rows along v, one for each step in u; weighted as those of curves are.
    poles: Vec<Vec<DVec4>>,
    closed: [bool; 2],
    /// Places to start looking for a point from.
    known: Vec<(DVec2, DVec3)>,
}

impl Spline {
    fn new(degree: [usize; 2], knots: [Vec<f64>; 2], poles: Vec<Vec<DVec4>>) -> Self {
        let mut out = Self {
            degree,
            knots,
            poles,
            closed: [false; 2],
            known: Vec::new(),
        };
        let (low, high) = out.range();
        let on = |k: usize, n: usize| -> Vec<f64> {
            (0..=n)
                .map(|i| low[k] + (high[k] - low[k]) * i as f64 / n as f64)
                .collect()
        };
        let steps = |count: usize| (count * 2).clamp(8, 48);
        let (us, vs) = (
            on(0, steps(out.poles.len())),
            on(1, steps(out.poles[0].len())),
        );
        out.closed = [
            vs.iter().all(|&v| {
                out.at(DVec2::new(low.x, v))
                    .distance(out.at(DVec2::new(high.x, v)))
                    < SAME
            }),
            us.iter().all(|&u| {
                out.at(DVec2::new(u, low.y))
                    .distance(out.at(DVec2::new(u, high.y)))
                    < SAME
            }),
        ];
        out.known = us
            .iter()
            .flat_map(|&u| vs.iter().map(move |&v| DVec2::new(u, v)))
            .map(|uv| (uv, out.at(uv)))
            .collect();
        out
    }

    fn range(&self) -> (DVec2, DVec2) {
        let ends = |k: usize, count: usize| (self.knots[k][self.degree[k]], self.knots[k][count]);
        let (u, v) = (ends(0, self.poles.len()), ends(1, self.poles[0].len()));
        (DVec2::new(u.0, v.0), DVec2::new(u.1, v.1))
    }

    fn at(&self, uv: DVec2) -> DVec3 {
        let row = |i: usize| {
            de_boor(
                self.degree[1],
                &self.knots[1],
                self.poles[0].len(),
                |j| self.poles[i][j],
                uv.y,
            )
        };
        let p = de_boor(self.degree[0], &self.knots[0], self.poles.len(), row, uv.x);
        p.truncate() / p.w
    }

    /// Step by step from `uv` to the place nearest to `p`.
    fn close_in(&self, p: DVec3, mut uv: DVec2) -> (DVec2, f64) {
        let (low, high) = self.range();
        let h = (high - low) * 1e-6;
        let mut best = (uv, self.at(uv).distance(p));
        for _ in 0..30 {
            let off = p - self.at(uv);
            let slope = |d: DVec2| {
                let (a, b) = ((uv - d).max(low), (uv + d).min(high));
                (self.at(b) - self.at(a)) / (b - a).length()
            };
            let (su, sv) = (slope(DVec2::new(h.x, 0.0)), slope(DVec2::new(0.0, h.y)));
            let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
            let (d, e) = (su.dot(off), sv.dot(off));
            let det = a * c - b * b;
            let step = if det > 1e-12 * a * c {
                DVec2::new(d * c - e * b, a * e - b * d) / det
            } else {
                DVec2::new(
                    if a > 0.0 { d / a } else { 0.0 },
                    if c > 0.0 { e / c } else { 0.0 },
                )
            };
            let next = (uv + step).clamp(low, high);
            let far = self.at(next).distance(p);
            if far < best.1 {
                best = (next, far);
            }
            if (next - uv).abs().cmplt(h * 1e-3).all() {
                break;
            }
            uv = next;
        }
        best
    }

    fn find(&self, p: DVec3, hint: Option<DVec2>) -> DVec2 {
        let near = hint
            .map(|uv| self.close_in(p, self.within(uv)))
            .filter(|(_, far)| *far < 10.0 * SAME);
        let found = near.unwrap_or_else(|| {
            let mut starts: Vec<(f64, DVec2)> = self
                .known
                .iter()
                .map(|(uv, q)| (q.distance_squared(p), *uv))
                .collect();
            let few = starts.len().min(4);
            starts.select_nth_unstable_by(few - 1, |a, b| a.0.total_cmp(&b.0));
            let tries = starts[..few].iter().map(|s| self.close_in(p, s.1));
            tries
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .expect("a surface has places")
        });
        found.0
    }

    /// `uv` brought back into the range of a surface that closes on itself.
    fn within(&self, uv: DVec2) -> DVec2 {
        let (low, high) = self.range();
        let one = |k: usize| {
            let (x, low, high) = (uv[k], low[k], high[k]);
            if self.closed[k] && !(low..=high).contains(&x) {
                low + (x - low).rem_euclid(high - low)
            } else {
                x.clamp(low, high)
            }
        };
        DVec2::new(one(0), one(1))
    }
}

fn on_path(path: &Path, t: f64) -> DVec3 {
    let last = path.params.len() - 1;
    let i = path.params.partition_point(|&p| p < t).clamp(1, last);
    let (a, b) = (path.params[i - 1], path.params[i]);
    path.points[i - 1].lerp(
        path.points[i],
        if b > a {
            ((t - a) / (b - a)).clamp(0.0, 1.0)
        } else {
            0.0
        },
    )
}

impl Surface {
    fn at(&self, uv: DVec2) -> DVec3 {
        let (sin, cos) = uv.x.sin_cos();
        match self {
            Self::Cylinder { place, radius } => {
                place.transform_point3(DVec3::new(radius * cos, radius * sin, uv.y))
            }
            Self::Sphere { place, radius } => {
                let (up, out) = uv.y.sin_cos();
                place.transform_point3(DVec3::new(out * cos, out * sin, up) * *radius)
            }
            Self::Torus {
                place,
                radius,
                tube,
            } => {
                let (up, out) = uv.y.sin_cos();
                let r = radius + tube * out;
                place.transform_point3(DVec3::new(r * cos, r * sin, tube * up))
            }
            Self::Pushed { curve, along } => {
                let span = curve.span();
                let u = if curve.is_closed() {
                    span.0 + (uv.x - span.0).rem_euclid(span.1 - span.0)
                } else {
                    uv.x
                };
                on_path(curve, u) + *along * uv.y
            }
            Self::Turned { place, curve } => {
                let p = on_path(curve, uv.y);
                place.transform_point3(DVec3::new(p.x * cos, p.x * sin, p.y))
            }
            Self::Spline(s) => s.at(s.within(uv)),
        }
    }

    /// How far each direction goes before it is back where it started.
    fn periods(&self) -> [Option<f64>; 2] {
        match self {
            Self::Cylinder { .. } | Self::Sphere { .. } | Self::Turned { .. } => [Some(TAU), None],
            Self::Torus { .. } => [Some(TAU), Some(TAU)],
            Self::Pushed { curve, .. } => [
                curve.is_closed().then(|| curve.span().1 - curve.span().0),
                None,
            ],
            Self::Spline(s) => {
                let size = s.range().1 - s.range().0;
                [s.closed[0].then_some(size.x), s.closed[1].then_some(size.y)]
            }
        }
    }

    /// The place of a point on the surface, and the direction that has no meaning there: at a tip
    /// every angle is the same place.
    fn find(&self, p: DVec3, hint: Option<DVec2>) -> (DVec2, Option<usize>) {
        match self {
            Self::Cylinder { place, .. } => {
                let q = place.inverse().transform_point3(p);
                (DVec2::new(q.y.atan2(q.x), q.z), None)
            }
            Self::Sphere { place, .. } => {
                let q = place.inverse().transform_point3(p);
                let out = q.truncate().length();
                (
                    DVec2::new(q.y.atan2(q.x), q.z.atan2(out)),
                    (out < 10.0 * SAME).then_some(0),
                )
            }
            Self::Torus { place, radius, .. } => {
                let q = place.inverse().transform_point3(p);
                (
                    DVec2::new(q.y.atan2(q.x), q.z.atan2(q.truncate().length() - radius)),
                    None,
                )
            }
            Self::Pushed { curve, along } => {
                // Seen along the direction, the surface is its curve.
                let flat = |q: DVec3| q - *along * q.dot(*along);
                let seen = Path {
                    points: curve.points.iter().map(|&q| flat(q)).collect(),
                    params: curve.params.clone(),
                };
                let u = seen.nearest(flat(p));
                (DVec2::new(u, (p - on_path(curve, u)).dot(*along)), None)
            }
            Self::Turned { place, curve } => {
                let q = place.inverse().transform_point3(p);
                let out = q.truncate().length();
                let v = curve.nearest(DVec3::new(out, q.z, 0.0));
                (
                    DVec2::new(q.y.atan2(q.x), v),
                    (out < 10.0 * SAME).then_some(0),
                )
            }
            Self::Spline(s) => {
                let uv = s.find(p, hint);
                let (low, high) = s.range();
                // A side drawn together in one point.
                let tip = (0..2).find(|&k| {
                    let ends = [low, high].map(|e| {
                        if k == 0 {
                            DVec2::new(e.x, uv.y)
                        } else {
                            DVec2::new(uv.x, e.y)
                        }
                    });
                    let middle = (ends[0] + ends[1]) / 2.0;
                    let at_side = (uv[1 - k] - low[1 - k]).min(high[1 - k] - uv[1 - k])
                        < 1e-4 * (high[1 - k] - low[1 - k]);
                    at_side
                        && [ends[0], ends[1], middle]
                            .iter()
                            .all(|&e| s.at(e).distance(p) < 10.0 * SAME)
                });
                (uv, tip)
            }
        }
    }

    /// The v of a tip past the side of a ring that goes round in u; `up` says which side.
    fn tip(&self, up: bool) -> Option<f64> {
        match self {
            Self::Sphere { .. } => Some(if up { PI / 2.0 } else { -PI / 2.0 }),
            Self::Turned { curve, .. } => {
                let (first, last) = curve.span();
                let end = if up { last } else { first };
                (on_path(curve, end).x < 10.0 * SAME).then_some(end)
            }
            Self::Spline(s) => {
                let (low, high) = s.range();
                let v = if up { high.y } else { low.y };
                let p = s.at(DVec2::new(low.x, v));
                let middle = s.at(DVec2::new((low.x + high.x) / 2.0, v));
                (p.distance(middle) < 10.0 * SAME).then_some(v)
            }
            _ => None,
        }
    }

    /// How many pieces the box from `low` to `high` needs along each direction to stay within the
    /// tolerance there.
    fn steps(&self, low: DVec2, high: DVec2, tolerance: f64) -> [usize; 2] {
        [0, 1].map(|k| {
            let place = |s: f64, t: f64| {
                self.at(low
                    + (high - low)
                        * if k == 0 {
                            DVec2::new(s, t)
                        } else {
                            DVec2::new(t, s)
                        })
            };
            let mut n = 1;
            while n < MOST_STEPS {
                let fine = [0.07, 0.5, 0.93].iter().all(|&t| {
                    (0..n).all(|i| {
                        let [a, b] = [i, i + 1].map(|i| i as f64 / n as f64);
                        let (p, q) = (place(a, t), place(b, t));
                        [0.3, 0.5]
                            .iter()
                            .all(|&s| place(a + (b - a) * s, t).distance(p.lerp(q, s)) <= tolerance)
                    })
                });
                if fine {
                    break;
                }
                n *= 2;
            }
            n
        })
    }
}

/// A ring of a face's points and their places on its surface.
struct Ring {
    points: Vec<DVec3>,
    places: Vec<DVec2>,
    /// Times it goes round the surface in each direction.
    turns: [i32; 2],
}

impl Ring {
    fn on(surface: &Surface, points: &[DVec3]) -> Self {
        let periods = surface.periods();
        let nearer = |uv: DVec2, to: DVec2| -> DVec2 {
            let one =
                |k: usize| periods[k].map_or(uv[k], |p| uv[k] + ((to[k] - uv[k]) / p).round() * p);
            DVec2::new(one(0), one(1))
        };
        // Start at a point that isn't a tip.
        let start = points
            .iter()
            .position(|&p| surface.find(p, None).1.is_none())
            .unwrap_or(0);
        let n = points.len();
        let mut out = Self {
            points: Vec::with_capacity(n),
            places: Vec::with_capacity(n),
            turns: [0; 2],
        };
        let first = surface.find(points[start], None).0;
        let mut last = first;
        // Tips passed whose missing direction is known only at the next point.
        let mut waiting: Vec<(usize, usize)> = Vec::new();
        for i in 0..=n {
            let p = points[(start + i) % n];
            let (uv, missing) = if i == 0 || i == n {
                (first, None)
            } else {
                surface.find(p, Some(last))
            };
            let mut uv = nearer(uv, last);
            if let Some(k) = missing {
                uv[k] = last[k];
                out.points.extend([p, p]);
                out.places.extend([uv, uv]);
                waiting.push((out.places.len() - 1, k));
                last = uv;
                continue;
            }
            for (at, k) in waiting.drain(..) {
                out.places[at][k] = uv[k];
            }
            if i < n {
                out.points.push(p);
                out.places.push(uv);
            } else {
                out.turns = [0, 1]
                    .map(|k| periods[k].map_or(0, |p| ((uv[k] - first[k]) / p).round() as i32));
            }
            last = uv;
        }
        out
    }

    fn shift(&mut self, by: DVec2) {
        self.places.iter_mut().for_each(|uv| *uv += by);
    }

    fn reach(&self) -> (DVec2, DVec2) {
        self.places
            .iter()
            .fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(l, h), p| {
                (l.min(*p), h.max(*p))
            })
    }
}

/// One ring for a face that goes all the way round its surface: along `a`, over to `b` (another
/// ring, or a tip), back along it, and back over the same line.
fn cut_open(
    surface: &Surface,
    a: Ring,
    b: Option<Ring>,
    tolerance: f64,
    same: bool,
) -> Option<Ring> {
    let k = usize::from(a.turns[0] == 0);
    let period = surface.periods()[k]? * f64::from(a.turns[k]);
    let step = if k == 0 {
        DVec2::new(period, 0.0)
    } else {
        DVec2::new(0.0, period)
    };
    let end = a.places[0] + step;
    let far = match b {
        Some(mut b) => {
            if b.turns[k] == a.turns[k] {
                b.points.reverse();
                b.places.reverse();
            }
            // Start next to where the first ring ends.
            let off = |uv: &DVec2| {
                let d = (uv[k] - end[k]) / period.abs();
                (d - d.round()).abs()
            };
            let near = (0..b.places.len())
                .min_by(|&i, &j| off(&b.places[i]).total_cmp(&off(&b.places[j])))?;
            b.points.rotate_left(near);
            // The ring goes on where it was taken apart.
            let back = -step;
            let n = b.places.len();
            let mut places: Vec<DVec2> = b.places[near..].to_vec();
            places.extend(b.places[..near].iter().map(|uv| *uv + back));
            debug_assert_eq!(places.len(), n);
            let mut b = Ring {
                points: b.points,
                places,
                turns: b.turns,
            };
            let first = b.places[0];
            let whole = ((end[k] - first[k]) / period).round() * step;
            b.shift(whole);
            b.points.push(b.points[0]);
            b.places.push(b.places[0] + back);
            b
        }
        None => {
            if k != 0 {
                return None;
            }
            // The face is on the left of its ring, seen from the side it faces.
            let v = surface.tip((period > 0.0) == same)?;
            let places = vec![DVec2::new(end.x, v), DVec2::new(a.places[0].x, v)];
            let p = surface.at(places[0]);
            Ring {
                points: vec![p, p],
                places,
                turns: [0; 2],
            }
        }
    };
    let over = far.places[0];
    let pieces = surface.steps(end.min(over), end.max(over), tolerance)[1 - k].max(1);
    let line: Vec<DVec2> = (1..pieces)
        .map(|i| end.lerp(over, i as f64 / pieces as f64))
        .collect();
    let points: Vec<DVec3> = line.iter().map(|&uv| surface.at(uv)).collect();
    let start = a.points[0];
    let mut out = Ring { turns: [0; 2], ..a };
    out.points.push(start);
    out.places.push(end);
    out.points.extend(&points);
    out.places.extend(&line);
    out.points.extend(far.points);
    out.places.extend(far.places);
    out.points.extend(points.iter().rev());
    out.places.extend(line.iter().rev().map(|uv| *uv - step));
    Some(out)
}

/// True for a point the rings go round, and clear of them by `gap`.
fn inside(p: DVec2, rings: &[Vec<DVec2>], gap: f64) -> bool {
    let mut odd = false;
    for ring in rings {
        for (i, &a) in ring.iter().enumerate() {
            let b = ring[(i + 1) % ring.len()];
            let along = b - a;
            let t = ((p - a).dot(along) / along.length_squared().max(1e-30)).clamp(0.0, 1.0);
            if p.distance_squared(a + along * t) < gap * gap {
                return false;
            }
            if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
                odd = !odd;
            }
        }
    }
    odd
}

/// The triangles of the part of a surface inside `rings`, facing its own way when `same`.
fn mesh_face(
    surface: &Surface,
    rings: &[Vec<DVec3>],
    same: bool,
    tolerance: f64,
) -> Option<Triangles> {
    let mut rings: Vec<Ring> = rings.iter().map(|r| Ring::on(surface, r)).collect();
    let mut round: Vec<Ring> = Vec::new();
    while let Some(i) = rings.iter().position(|r| r.turns != [0; 2]) {
        round.push(rings.remove(i));
    }
    let outline = match (round.pop(), round.pop(), round.pop()) {
        (Some(b), a, None) => {
            let (a, b) = match a {
                Some(a) => (a, Some(b)),
                None => (b, None),
            };
            cut_open(surface, a, b, tolerance, same)?
        }
        (None, None, None) => {
            let area = |r: &Ring| signed_area(&r.places).abs();
            let biggest =
                (0..rings.len()).max_by(|&i, &j| area(&rings[i]).total_cmp(&area(&rings[j])))?;
            rings.swap_remove(biggest)
        }
        _ => return None,
    };
    let (low, high) = outline.reach();
    let periods = surface.periods();
    for ring in &mut rings {
        let (from, to) = ring.reach();
        let off = (low + high) / 2.0 - (from + to) / 2.0;
        let one = |k: usize| periods[k].map_or(0.0, |p| (off[k] / p).round() * p);
        ring.shift(DVec2::new(one(0), one(1)));
    }
    rings.insert(0, outline);

    // Laid flat so that one unit is what may be spanned in one piece.
    let steps = surface.steps(low, high, tolerance);
    let size = (high - low).max(DVec2::splat(1e-12));
    let scale = DVec2::new(steps[0] as f64, steps[1] as f64) / size;
    let flat = |uv: DVec2| (uv - low) * scale;
    let lengths: Vec<usize> = rings.iter().map(|r| r.points.len()).collect();
    let outlines: Vec<Vec<DVec2>> = rings
        .iter()
        .map(|r| r.places.iter().map(|&uv| flat(uv)).collect())
        .collect();
    let mut places: Vec<DVec2> = outlines.concat();
    let mut points: Vec<DVec3> = rings.into_iter().flat_map(|r| r.points).collect();
    let on_rings = places.len();
    for i in 1..steps[0] {
        for j in 1..steps[1] {
            let p = DVec2::new(i as f64, j as f64);
            if inside(p, &outlines, 0.35) {
                places.push(p);
                points.push(surface.at(low + p / scale));
            }
        }
    }
    let mut ends = Vec::with_capacity(on_rings);
    let mut start = 0;
    for n in lengths.iter().copied() {
        ends.extend((0..n).map(|i| (start + i, start + (i + 1) % n)));
        start += n;
    }
    let sides: HashSet<(usize, usize)> = ends.iter().map(|&(a, b)| (a.min(b), a.max(b))).collect();
    let mut faces = fill_with(&places, &lengths, &[]);
    for _ in 0..ROUNDS {
        let mut more: HashSet<(usize, usize)> = HashSet::new();
        for f in &faces {
            for k in 0..3 {
                let (a, b) = (f[k] as usize, f[(k + 1) % 3] as usize);
                let side = (a.min(b), a.max(b));
                if sides.contains(&side) || more.contains(&side) {
                    continue;
                }
                let middle = (places[a] + places[b]) / 2.0;
                if surface
                    .at(low + middle / scale)
                    .distance((points[a] + points[b]) / 2.0)
                    > tolerance
                {
                    more.insert(side);
                }
            }
        }
        if more.is_empty() || places.len() + more.len() > MOST_POINTS {
            break;
        }
        let mut more: Vec<(usize, usize)> = more.into_iter().collect();
        more.sort_unstable();
        for (a, b) in more {
            let middle = (places[a] + places[b]) / 2.0;
            places.push(middle);
            points.push(surface.at(low + middle / scale));
        }
        faces = fill_with(&places, &lengths, &[]);
    }
    if faces.is_empty() {
        return None;
    }
    let faces = if same {
        faces
    } else {
        faces.into_iter().map(|[a, b, c]| [a, c, b]).collect()
    };
    Some(Triangles { points, faces })
}

impl Reader<'_> {
    /// A curved surface; `None` for a plane.
    fn curved_surface(&self, id: u64) -> Res<Option<Surface>> {
        let e = self.file.get(id)?;
        let size = |i: usize| -> Res<f64> {
            let x = e.need_number(i)? * self.mm;
            if x > 0.0 {
                Ok(x)
            } else {
                Err(format!("{} #{} has no size", e.kind, e.id))
            }
        };
        Ok(Some(match e.kind {
            "IFCPLANE" => return Ok(None),
            "IFCCYLINDRICALSURFACE" => Surface::Cylinder {
                place: self.axes(e.need(0)?)?,
                radius: size(1)?,
            },
            "IFCSPHERICALSURFACE" => Surface::Sphere {
                place: self.axes(e.need(0)?)?,
                radius: size(1)?,
            },
            "IFCTOROIDALSURFACE" => Surface::Torus {
                place: self.axes(e.need(0)?)?,
                radius: size(1)?,
                tube: size(2)?,
            },
            "IFCSURFACEOFLINEAREXTRUSION" => {
                let place = self.axes_or_none(&e, 1)?;
                let along = self
                    .direction(e.need(2)?)
                    .ok_or("a surface has no direction")?;
                let mut curve = self.surface_profile(e.need(0)?)?;
                curve
                    .points
                    .iter_mut()
                    .for_each(|p| *p = place.transform_point3(*p));
                Surface::Pushed {
                    curve,
                    along: place.transform_vector3(along).normalize(),
                }
            }
            "IFCSURFACEOFREVOLUTION" => {
                let place = self.axes_or_none(&e, 1)?;
                let axis = self.file.get(e.need(2)?)?;
                let center = place.transform_point3(self.point(axis.need(0)?)?);
                let along = axis
                    .link(1)
                    .and_then(|d| self.direction(d))
                    .unwrap_or(DVec3::Z);
                let z = place.transform_vector3(along).normalize();
                let x = z.any_orthonormal_vector();
                let turned = DMat4::from_cols(
                    x.extend(0.0),
                    z.cross(x).extend(0.0),
                    z.extend(0.0),
                    center.extend(1.0),
                );
                let mut curve = self.surface_profile(e.need(0)?)?;
                let back = turned.inverse() * place;
                for p in &mut curve.points {
                    let q = back.transform_point3(*p);
                    *p = DVec3::new(q.truncate().length(), q.z, 0.0);
                }
                Surface::Turned {
                    place: turned,
                    curve,
                }
            }
            "IFCBSPLINESURFACEWITHKNOTS" | "IFCRATIONALBSPLINESURFACEWITHKNOTS" => {
                Surface::Spline(self.spline_surface(&e)?)
            }
            other => return Err(self.unread(other)),
        }))
    }

    fn surface_profile(&self, id: u64) -> Res<Path> {
        let e = self.file.get(id)?;
        match e.kind {
            "IFCARBITRARYOPENPROFILEDEF" | "IFCARBITRARYCLOSEDPROFILEDEF" => self.curve(e.need(2)?),
            other => Err(self.unread(other)),
        }
    }

    fn spline_surface(&self, e: &Entity) -> Res<Spline> {
        let bad = || format!("spline #{} could not be read", e.id);
        let degree = [0, 1].map(|i| {
            e.number(i)
                .filter(|d| (1.0..=25.0).contains(d))
                .map_or(0, |d| d as usize)
        });
        let knots = [
            knot_list(&e.arg(9).numbers(), &e.arg(7).numbers()),
            knot_list(&e.arg(10).numbers(), &e.arg(8).numbers()),
        ];
        let weights: Vec<Vec<f64>> = e
            .arg(12)
            .as_list()
            .iter()
            .map(|row| row.numbers())
            .collect();
        let mut poles = Vec::new();
        for (i, row) in e.arg(2).as_list().iter().enumerate() {
            let points = row
                .refs()
                .into_iter()
                .map(|p| self.point(p))
                .collect::<Res<Vec<_>>>()?;
            let weight = |j: usize| {
                if weights.is_empty() {
                    Some(1.0)
                } else {
                    weights.get(i)?.get(j).copied()
                }
            };
            let row = points
                .iter()
                .enumerate()
                .map(|(j, p)| weight(j).map(|w| (*p * w).extend(w)))
                .collect::<Option<Vec<_>>>();
            poles.push(row.ok_or_else(bad)?);
        }
        let columns = poles.first().map_or(0, Vec::len);
        let counts = [poles.len(), columns];
        let fits = |k: usize| {
            let rising = knots[k].windows(2).all(|w| w[0] <= w[1]);
            degree[k] > 0
                && counts[k] > degree[k]
                && knots[k].len() == counts[k] + degree[k] + 1
                && rising
        };
        if !fits(0) || !fits(1) || poles.iter().any(|r| r.len() != columns) {
            return Err(bad());
        }
        Ok(Spline::new(degree, knots, poles))
    }

    /// The points of a loop of corners or of edges.
    fn ring(&self, id: u64, edges: &mut HashMap<u64, Vec<DVec3>>) -> Res<Vec<DVec3>> {
        let e = self.file.get(id)?;
        let mut ring: Vec<DVec3> = Vec::new();
        match e.kind {
            "IFCPOLYLOOP" => {
                for p in e.refs(0) {
                    ring.push(self.point(p)?);
                }
            }
            "IFCEDGELOOP" => {
                for id in e.refs(0) {
                    let (mut id, mut along, mut steps) = (id, true, 0);
                    while self.file.kind(id) == "IFCORIENTEDEDGE" {
                        steps += 1;
                        if steps > MAX_DEPTH {
                            return Err("edges are nested in a circle".into());
                        }
                        let oriented = self.file.get(id)?;
                        along ^= !oriented.flag(3, true);
                        id = oriented.need(2)?;
                    }
                    let points = match edges.entry(id) {
                        Entry::Occupied(known) => known.into_mut(),
                        Entry::Vacant(new) => new.insert(self.edge_points(id)?),
                    };
                    if along {
                        ring.extend(&*points)
                    } else {
                        ring.extend(points.iter().rev())
                    }
                }
            }
            "IFCVERTEXLOOP" => {}
            other => return Err(self.unread(other)),
        }
        ring.dedup_by(|a, b| a.distance(*b) < SAME);
        while ring.len() > 1 && ring[0].distance(ring[ring.len() - 1]) < SAME {
            ring.pop();
        }
        Ok(ring)
    }

    /// The faces of shells of any sort as one mesh.
    pub fn meshed_shells(&self, shells: &[u64]) -> Res<Mesh> {
        let mut edges = HashMap::new();
        let mut out = Triangles::default();
        let mut lost = 0usize;
        for &shell in shells {
            for face in self.file.get(shell)?.refs(0) {
                let face = self.file.get(face)?;
                let mut rings: Vec<Vec<DVec3>> = Vec::new();
                for bound in face.refs(0) {
                    let bound = self.file.get(bound)?;
                    let mut ring = self.ring(bound.need(0)?, &mut edges)?;
                    if !bound.flag(1, true) {
                        ring.reverse();
                    }
                    if ring.len() > 1 {
                        rings.push(ring);
                    }
                }
                let surface = match face.link(1).filter(|_| face.kind != "IFCFACE") {
                    Some(id) => self.curved_surface(id)?,
                    None => None,
                };
                let same = face.flag(2, true);
                let part = match &surface {
                    Some(surface) => mesh_face(surface, &rings, same, self.tolerance),
                    None => {
                        rings.retain(|r| r.len() > 2);
                        flat_face(&mut rings)
                    }
                };
                let Some(part) = part else {
                    lost += 1;
                    continue;
                };
                let start = out.points.len() as u32;
                out.faces
                    .extend(part.faces.into_iter().map(|f| f.map(|i| i + start)));
                out.points.extend(part.points);
            }
        }
        if lost > 0 {
            self.leave_out("faces that could not be meshed, which leaves holes", lost);
        }
        out.into_mesh()
    }
}

/// The triangles of a flat face, its outline being the ring that goes farthest.
fn flat_face(rings: &mut [Vec<DVec3>]) -> Option<Triangles> {
    let far = |r: &Vec<DVec3>| {
        let (low, high) = r
            .iter()
            .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(l, h), p| {
                (l.min(*p), h.max(*p))
            });
        low.distance(high)
    };
    let biggest = (0..rings.len()).max_by(|&i, &j| far(&rings[i]).total_cmp(&far(&rings[j])))?;
    rings.swap(0, biggest);
    let faces = fill_face(rings);
    (!faces.is_empty()).then(|| Triangles {
        points: rings.concat(),
        faces,
    })
}
