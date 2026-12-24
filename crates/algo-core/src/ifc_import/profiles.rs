//! The flat shapes (`IfcProfileDef`) that IFC solids are swept from, in millimetres.

use glam::{DMat4, DVec2, DVec3};

use super::curves::{SAME, outline, rounded_corner};
use super::file::Entity;
use super::{Reader, Res};

/// A flat shape: an outline that runs counter-clockwise, and holes that run clockwise.
#[derive(Debug, Clone, Default)]
pub(super) struct Region {
    pub outer: Vec<DVec2>,
    pub holes: Vec<Vec<DVec2>>,
}

pub(super) fn signed_area(ring: &[DVec2]) -> f64 {
    let n = ring.len();
    (0..n)
        .map(|i| ring[i].perp_dot(ring[(i + 1) % n]))
        .sum::<f64>()
        / 2.0
}

impl Region {
    fn new(mut outer: Vec<DVec2>, mut holes: Vec<Vec<DVec2>>) -> Res<Self> {
        if outer.len() < 3 || signed_area(&outer).abs() < SAME * SAME {
            return Err("a profile has no area".into());
        }
        if signed_area(&outer) < 0.0 {
            outer.reverse();
        }
        holes.retain(|h| h.len() >= 3 && signed_area(h).abs() > SAME * SAME);
        for hole in &mut holes {
            if signed_area(hole) > 0.0 {
                hole.reverse();
            }
        }
        Ok(Self { outer, holes })
    }

    pub fn rings(&self) -> impl Iterator<Item = &[DVec2]> {
        std::iter::once(self.outer.as_slice()).chain(self.holes.iter().map(Vec::as_slice))
    }

    fn moved(&self, by: &DMat4) -> Res<Self> {
        let ring = |r: &Vec<DVec2>| {
            r.iter()
                .map(|p| by.transform_point3(p.extend(0.0)).truncate())
                .collect()
        };
        Self::new(ring(&self.outer), self.holes.iter().map(ring).collect())
    }
}

/// A corner of a rolled section and the radius it is rounded by.
type Corner = (f64, f64, f64);

impl Reader<'_> {
    fn rounded(&self, corners: &[Corner]) -> Vec<DVec2> {
        let at = |i: usize| DVec2::new(corners[i % corners.len()].0, corners[i % corners.len()].1);
        let n = corners.len();
        let mut ring: Vec<DVec2> = (0..n)
            .flat_map(|i| rounded_corner(self, at(i), at(i + n - 1), at(i + 1), corners[i].2))
            .collect();
        // Two arcs may use up the whole side between them.
        ring.dedup_by(|a, b| a.distance(*b) < SAME);
        while ring.len() > 1 && ring[0].distance(ring[ring.len() - 1]) < SAME {
            ring.pop();
        }
        ring
    }

    fn box_ring(&self, width: f64, height: f64, radius: f64) -> Vec<DVec2> {
        let (x, y) = (width / 2.0, height / 2.0);
        self.rounded(&[
            (-x, -y, radius),
            (x, -y, radius),
            (x, y, radius),
            (-x, y, radius),
        ])
    }

    fn ellipse_ring(&self, a: f64, b: f64) -> Vec<DVec2> {
        let n = self.arc_pieces(a.max(b), std::f64::consts::TAU);
        (0..n)
            .map(|i| {
                DVec2::from_angle(std::f64::consts::TAU * i as f64 / n as f64) * DVec2::new(a, b)
            })
            .collect()
    }

    /// The areas of a profile; only composite profiles have more than one.
    pub fn profile(&self, id: u64) -> Res<Vec<Region>> {
        let _deeper = self.deeper()?;
        let e = self.file.get(id)?;
        match e.kind {
            "IFCARBITRARYCLOSEDPROFILEDEF" => Ok(vec![Region::new(
                outline(&self.curve(e.need(2)?)?),
                Vec::new(),
            )?]),
            "IFCARBITRARYPROFILEDEFWITHVOIDS" => {
                let holes = e
                    .refs(3)
                    .into_iter()
                    .map(|c| Ok(outline(&self.curve(c)?)))
                    .collect::<Res<_>>()?;
                Ok(vec![Region::new(outline(&self.curve(e.need(2)?)?), holes)?])
            }
            "IFCCOMPOSITEPROFILEDEF" => {
                let parts = e
                    .refs(2)
                    .into_iter()
                    .map(|p| self.profile(p))
                    .collect::<Res<Vec<_>>>()?;
                Ok(parts.concat())
            }
            "IFCDERIVEDPROFILEDEF" => {
                let by = self.transformation(e.need(3)?)?;
                self.profile(e.need(2)?)?
                    .iter()
                    .map(|r| r.moved(&by))
                    .collect()
            }
            "IFCMIRROREDPROFILEDEF" => {
                let by = DMat4::from_scale(DVec3::new(-1.0, 1.0, 1.0));
                self.profile(e.need(2)?)?
                    .iter()
                    .map(|r| r.moved(&by))
                    .collect()
            }
            "IFCCENTERLINEPROFILEDEF" => {
                let path = self.curve(e.need(2)?)?;
                let line: Vec<DVec2> = path.points.iter().map(|p| p.truncate()).collect();
                Ok(vec![Region::new(
                    strip(&line, e.need_number(3)? * self.mm)?,
                    Vec::new(),
                )?])
            }
            _ => {
                let place = self.axes_or_none(&e, 2)?;
                let (outer, holes) = self.section(&e)?;
                Ok(vec![Region::new(outer, holes)?.moved(&place)?])
            }
        }
    }

    /// A profile given by its sizes, around its own origin.
    fn section(&self, e: &Entity) -> Res<(Vec<DVec2>, Vec<Vec<DVec2>>)> {
        // Sizes that must be there, and radii and the like that may be left out.
        let size = |i: usize| {
            let x = e.need_number(i)? * self.mm;
            if x > 0.0 {
                Ok(x)
            } else {
                Err(format!("{} #{} has no size", e.kind, e.id))
            }
        };
        let extra = |i: usize| {
            e.number(i)
                .filter(|x| x.is_finite())
                .unwrap_or(0.0)
                .max(0.0)
                * self.mm
        };
        let slope = |i: usize| {
            if e.number(i).is_some_and(|s| s != 0.0) {
                self.note_once("sloping flanges of rolled sections were drawn level".into());
            }
        };
        let mut holes = Vec::new();
        let outer = match e.kind {
            "IFCRECTANGLEPROFILEDEF" => self.box_ring(size(3)?, size(4)?, 0.0),
            "IFCROUNDEDRECTANGLEPROFILEDEF" => self.box_ring(size(3)?, size(4)?, extra(5)),
            "IFCRECTANGLEHOLLOWPROFILEDEF" => {
                let (w, h, wall) = (size(3)?, size(4)?, size(5)?);
                if 2.0 * wall < w.min(h) {
                    holes.push(self.box_ring(w - 2.0 * wall, h - 2.0 * wall, extra(6)));
                }
                self.box_ring(w, h, extra(7))
            }
            "IFCCIRCLEPROFILEDEF" => self.ellipse_ring(size(3)?, size(3)?),
            "IFCCIRCLEHOLLOWPROFILEDEF" => {
                let (r, wall) = (size(3)?, size(4)?);
                if wall < r {
                    holes.push(self.ellipse_ring(r - wall, r - wall));
                }
                self.ellipse_ring(r, r)
            }
            "IFCELLIPSEPROFILEDEF" => self.ellipse_ring(size(3)?, size(4)?),
            "IFCTRAPEZIUMPROFILEDEF" => {
                let (x, y) = (size(3)? / 2.0, size(5)? / 2.0);
                let start = e.number(6).unwrap_or(0.0) * self.mm - x;
                vec![
                    DVec2::new(-x, -y),
                    DVec2::new(x, -y),
                    DVec2::new(start + size(4)?, y),
                    DVec2::new(start, y),
                ]
            }
            "IFCISHAPEPROFILEDEF" => {
                slope(9);
                let (w, h, web, flange) = (size(3)?, size(4)?, size(5)?, size(6)?);
                self.i_ring(
                    h,
                    web,
                    [w, flange, extra(7), extra(8)],
                    [w, flange, extra(7), extra(8)],
                )
            }
            "IFCASYMMETRICISHAPEPROFILEDEF" => {
                let (w, h, web, flange, top) = (size(3)?, size(4)?, size(5)?, size(6)?, size(8)?);
                // IFC2x3 ends with the centre of gravity where IFC4 has the edges' radii.
                let newer = e.len() > 13;
                if newer {
                    slope(12);
                    slope(14);
                }
                let edge = |i: usize| if newer { extra(i) } else { 0.0 };
                let top_flange = if e.number(9).is_some() {
                    size(9)?
                } else {
                    flange
                };
                self.i_ring(
                    h,
                    web,
                    [w, flange, extra(7), edge(11)],
                    [top, top_flange, extra(10), edge(13)],
                )
            }
            "IFCLSHAPEPROFILEDEF" => {
                slope(8);
                let h = size(3)?;
                let w = if e.number(4).is_some() { size(4)? } else { h };
                let (t, fillet, edge) = (size(5)?, extra(6), extra(7));
                let (x, y) = (w / 2.0, h / 2.0);
                self.rounded(&[
                    (-x, -y, 0.0),
                    (x, -y, 0.0),
                    (x, t - y, edge),
                    (t - x, t - y, fillet),
                    (t - x, y, edge),
                    (-x, y, 0.0),
                ])
            }
            "IFCTSHAPEPROFILEDEF" => {
                slope(10);
                slope(11);
                let (h, w, web, flange) = (size(3)?, size(4)?, size(5)?, size(6)?);
                let (x, y, s, under) = (w / 2.0, h / 2.0, web / 2.0, h / 2.0 - flange);
                let (fillet, edge, foot) = (extra(7), extra(8), extra(9));
                self.rounded(&[
                    (-s, -y, foot),
                    (s, -y, foot),
                    (s, under, fillet),
                    (x, under, edge),
                    (x, y, 0.0),
                    (-x, y, 0.0),
                    (-x, under, edge),
                    (-s, under, fillet),
                ])
            }
            "IFCUSHAPEPROFILEDEF" => {
                slope(9);
                let (h, w, web, flange) = (size(3)?, size(4)?, size(5)?, size(6)?);
                let (x, y, fillet, edge) = (w / 2.0, h / 2.0, extra(7), extra(8));
                self.rounded(&[
                    (-x, -y, 0.0),
                    (x, -y, 0.0),
                    (x, flange - y, edge),
                    (web - x, flange - y, fillet),
                    (web - x, y - flange, fillet),
                    (x, y - flange, edge),
                    (x, y, 0.0),
                    (-x, y, 0.0),
                ])
            }
            "IFCCSHAPEPROFILEDEF" => {
                let (h, w, t, lip) = (size(3)?, size(4)?, size(5)?, size(6)?);
                let (x, y, inner) = (w / 2.0, h / 2.0, extra(7));
                let outer = if inner > 0.0 { inner + t } else { 0.0 };
                self.rounded(&[
                    (-x, -y, outer),
                    (x, -y, outer),
                    (x, lip - y, 0.0),
                    (x - t, lip - y, 0.0),
                    (x - t, t - y, inner),
                    (t - x, t - y, inner),
                    (t - x, y - t, inner),
                    (x - t, y - t, inner),
                    (x - t, y - lip, 0.0),
                    (x, y - lip, 0.0),
                    (x, y, outer),
                    (-x, y, outer),
                ])
            }
            "IFCZSHAPEPROFILEDEF" => {
                let (h, w, web, flange) = (size(3)?, size(4)?, size(5)?, size(6)?);
                let (s, y, x) = (web / 2.0, h / 2.0, w - web / 2.0);
                let (fillet, edge) = (extra(7), extra(8));
                self.rounded(&[
                    (-s, -y, 0.0),
                    (x, -y, 0.0),
                    (x, flange - y, edge),
                    (s, flange - y, fillet),
                    (s, y, 0.0),
                    (-x, y, 0.0),
                    (-x, y - flange, edge),
                    (-s, y - flange, fillet),
                ])
            }
            other => return Err(self.unread(other)),
        };
        Ok((outer, holes))
    }

    /// An I-section; each flange is its width, thickness, fillet and edge radius.
    fn i_ring(&self, height: f64, web: f64, bottom: [f64; 4], top: [f64; 4]) -> Vec<DVec2> {
        let (y, s) = (height / 2.0, web / 2.0);
        let ([wb, tb, fb, eb], [wt, tt, ft, et]) = (bottom, top);
        let (b, t) = (wb / 2.0, wt / 2.0);
        self.rounded(&[
            (-b, -y, 0.0),
            (b, -y, 0.0),
            (b, tb - y, eb),
            (s, tb - y, fb),
            (s, y - tt, ft),
            (t, y - tt, et),
            (t, y, 0.0),
            (-t, y, 0.0),
            (-t, y - tt, et),
            (-s, y - tt, ft),
            (-s, tb - y, fb),
            (-b, tb - y, eb),
        ])
    }
}

/// The outline of a line drawn with a pen `width` wide, its corners mitred.
fn strip(line: &[DVec2], width: f64) -> Res<Vec<DVec2>> {
    let mut points: Vec<DVec2> = Vec::with_capacity(line.len());
    for &p in line {
        if points.last().is_none_or(|q| q.distance(p) > SAME) {
            points.push(p);
        }
    }
    let n = points.len();
    if n < 2 || width <= 0.0 {
        return Err("a centre line profile has no area".into());
    }
    let side = |i: usize| (points[i + 1] - points[i]).normalize().perp();
    let offset = |i: usize| {
        let (a, b) = (side(i.max(1) - 1), side(i.min(n - 2)));
        // Along the bisector, far enough to keep both sides at half the width.
        (a + b) / (1.0 + a.dot(b)).max(0.05) * (width / 2.0)
    };
    let (left, right) = (
        (0..n).map(|i| points[i] + offset(i)),
        (0..n).rev().map(|i| points[i] - offset(i)),
    );
    Ok(left.chain(right).collect())
}
