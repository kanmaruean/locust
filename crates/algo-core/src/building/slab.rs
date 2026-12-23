//! Slabs: floors, flat roofs, base slabs and pitched roof planes, of one thickness, with holes
//! of any outline.

use std::fmt;

use glam::{DVec2, DVec3};
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation, mitigate_underflow};

use super::wall::opening_label;
use super::{Building, Material, invalid, part_error};
use crate::brep::newell_normal;
use crate::error::{CoreError, Result};

/// Points closer than this, in metres, are one point; an outline may be this far from flat.
const SAME_M: f64 = 1e-3;
/// How far above or below a slab's outline its hole may be drawn, in metres.
const NEAR_SLAB_M: f64 = 0.5;
/// Slabs at least this steep are refused: they are walls.
const MAX_SLOPE_DEG: f64 = 80.0;
/// Slabs at least this steep are roofs when nobody says otherwise.
pub const ROOF_MIN_SLOPE_DEG: f64 = 3.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SlabKind {
    Floor,
    Roof,
    Base,
    Landing,
}

impl SlabKind {
    pub const ALL: [Self; 4] = [Self::Floor, Self::Roof, Self::Base, Self::Landing];

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Floor => "floor",
            Self::Roof => "roof",
            Self::Base => "base",
            Self::Landing => "landing",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|k| k.as_str().eq_ignore_ascii_case(name.trim()))
    }

    /// The kind a slab's slope suggests.
    pub fn from_slope(slope_deg: f64) -> Self {
        if slope_deg >= ROOF_MIN_SLOPE_DEG { Self::Roof } else { Self::Floor }
    }
}

impl fmt::Display for SlabKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Which face of the slab its outline is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlabFace {
    Top,
    Middle,
    Bottom,
}

impl SlabFace {
    pub fn from_name(name: &str) -> Option<Self> {
        match name.trim().to_ascii_lowercase().as_str() {
            "top" => Some(Self::Top),
            "middle" => Some(Self::Middle),
            "bottom" => Some(Self::Bottom),
            _ => None,
        }
    }
}

/// A hole through a slab.
#[derive(Debug, Clone, PartialEq)]
pub struct SlabOpening {
    /// Outline in the building's units, seen from above: it goes straight down onto the slab.
    pub outline: Vec<DVec3>,
    pub name: Option<String>,
    pub key: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Slab {
    /// Closed outline in the building's units, without repeating the first point.
    pub outline: Vec<DVec3>,
    pub openings: Vec<SlabOpening>,
    pub thickness_mm: f64,
    pub face: SlabFace,
    pub kind: SlabKind,
    pub material: Material,
    pub load_bearing: bool,
    pub external: bool,
    pub name: Option<String>,
    pub key: String,
}

/// The solid of a slab, in metres: outlines swept from its underside along its third axis.
#[derive(Debug, Clone, PartialEq)]
pub struct SlabBody {
    /// On the underside.
    pub origin: DVec3,
    /// x level, y up the slope, z square to the slab and upward. World axes for a level slab.
    pub axes: [DVec3; 3],
    /// Counter-clockwise, in x and y.
    pub outline: Vec<DVec2>,
    /// Counter-clockwise too, in the slab's order.
    pub holes: Vec<Vec<DVec2>>,
    pub thickness: f64,
}

impl SlabBody {
    /// Area before and after the holes.
    pub fn areas(&self) -> [f64; 2] {
        let gross = area(&self.outline);
        [gross, gross - self.hole_areas().iter().sum::<f64>()]
    }

    pub fn hole_areas(&self) -> Vec<f64> {
        self.holes.iter().map(|h| area(h)).collect()
    }

    pub fn perimeter(&self) -> f64 {
        sides(&self.outline).map(|(a, b)| a.distance(b)).sum()
    }

    pub fn slope_deg(&self) -> f64 {
        slope_deg(self.axes[2])
    }

    fn mesh(&self) -> Result<(Vec<DVec3>, Vec<[u32; 3]>)> {
        let rings: Vec<&[DVec2]> = std::iter::once(&self.outline).chain(&self.holes).map(Vec::as_slice).collect();
        let caps = fill(&rings)?;
        let n = rings.iter().map(|r| r.len()).sum::<usize>() as u32;
        let [x, y, z] = self.axes;
        let mut vertices = Vec::with_capacity(2 * n as usize);
        for height in [0.0, self.thickness] {
            vertices.extend(rings.iter().copied().flatten().map(|p| self.origin + x * p.x + y * p.y + z * height));
        }
        let mut faces = Vec::new();
        for [i, j, k] in caps {
            faces.push([i, k, j]);
            faces.push([n + i, n + j, n + k]);
        }
        let mut start = 0;
        for (r, ring) in rings.iter().enumerate() {
            let k = ring.len() as u32;
            for i in 0..k {
                let (mut p, mut q) = (start + i, start + (i + 1) % k);
                // The slab lies on the left of its outline and on the right of its holes.
                if r > 0 {
                    std::mem::swap(&mut p, &mut q);
                }
                faces.push([p, q, q + n]);
                faces.push([p, q + n, p + n]);
            }
            start += k;
        }
        Ok((vertices, faces))
    }
}

/// Angle between a plane's normal and straight up.
fn slope_deg(normal: DVec3) -> f64 {
    normal.x.hypot(normal.y).atan2(normal.z.abs()).to_degrees()
}

impl Slab {
    /// The outline's flat plane (a point on it and its upward normal), in the building's units.
    fn plane(&self, unit_m: f64) -> Result<(DVec3, DVec3)> {
        let first = *self.outline.first().ok_or_else(|| invalid("the outline needs at least three points"))?;
        if self.outline.iter().any(|p| !p.is_finite()) {
            return Err(CoreError::NonFiniteCoordinate { context: "slab outline" });
        }
        let near: Vec<DVec3> = self.outline.iter().map(|&p| p - first).collect();
        let mut normal = newell_normal(&near).ok_or_else(|| invalid("the outline encloses no area"))?;
        if normal.z < 0.0 {
            normal = -normal;
        }
        if slope_deg(normal) > MAX_SLOPE_DEG {
            return Err(invalid("the outline stands upright; use building_walls for walls"));
        }
        // An outline drawn level is level to the last digit.
        let heights = near.iter().map(|p| p.z);
        let (lo, hi) = heights.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), z| (l.min(z), h.max(z)));
        if (hi - lo) * unit_m <= 1e-6 {
            normal = DVec3::Z;
        }
        let middle = near.iter().map(|p| p.dot(normal)).sum::<f64>() / near.len() as f64;
        let off = near.iter().map(|p| (p.dot(normal) - middle).abs()).fold(0.0, f64::max) * unit_m;
        if off > SAME_M {
            return Err(invalid(format!("the outline is not flat: a point is {:.1} mm off its plane", off * 1e3)));
        }
        Ok((first + normal * middle, normal))
    }

    /// Height of the outline's plane at a place seen from above, in the building's units.
    fn height_at(&self, unit_m: f64, p: DVec2) -> Result<f64> {
        let (on, n) = self.plane(unit_m)?;
        let d = p - on.truncate();
        Ok(on.z - (n.x * d.x + n.y * d.y) / n.z)
    }

    /// The solid, checked to be one: outlines that don't cross themselves, holes inside the
    /// outline and apart from each other.
    pub fn body(&self, unit_m: f64) -> Result<SlabBody> {
        let thickness = self.thickness_mm * 1e-3;
        if !(thickness.is_finite() && thickness >= SAME_M) {
            return Err(invalid(format!("the thickness must be at least 1 mm, got {} mm", self.thickness_mm)));
        }
        let (on, normal) = self.plane(unit_m)?;
        let [x, y] = if normal == DVec3::Z {
            [DVec3::X, DVec3::Y]
        } else {
            let x = DVec3::Z.cross(normal).normalize();
            [x, normal.cross(x)]
        };
        // Straight down onto the plane, then into its axes.
        let flat = |p: DVec3| {
            let d = p - on;
            let down = d - DVec3::Z * (d.dot(normal) / normal.z);
            DVec2::new(down.dot(x), down.dot(y)) * unit_m
        };
        // The outline itself is on the plane but for rounding: square onto it.
        let outline = ring(self.outline.iter().map(|&p| DVec2::new((p - on).dot(x), (p - on).dot(y)) * unit_m).collect())
            .map_err(|e| invalid(format!("the outline {e}")))?;
        let mut holes: Vec<Vec<DVec2>> = Vec::new();
        for (i, o) in self.openings.iter().enumerate() {
            let label = opening_label(i, o.name.as_deref());
            if o.outline.iter().any(|p| !p.is_finite()) {
                return Err(CoreError::NonFiniteCoordinate { context: "slab opening" });
            }
            let hole = ring(o.outline.iter().map(|&p| flat(p)).collect()).map_err(|e| invalid(format!("{label} {e}")))?;
            if apart(&hole, &outline) < SAME_M || !hole.iter().all(|&p| inside(&outline, p)) {
                return Err(invalid(format!("{label} reaches the slab's edge; draw the notch into the slab's outline instead")));
            }
            for (j, other) in holes.iter().enumerate() {
                if apart(&hole, other) < SAME_M || inside(other, hole[0]) || inside(&hole, other[0]) {
                    return Err(invalid(format!("{label} overlaps {}", opening_label(j, self.openings[j].name.as_deref()))));
                }
            }
            holes.push(hole);
        }
        let under = match self.face {
            SlabFace::Top => thickness,
            SlabFace::Middle => thickness / 2.0,
            SlabFace::Bottom => 0.0,
        };
        Ok(SlabBody { origin: on * unit_m - normal * under, axes: [x, y, normal], outline, holes, thickness })
    }

    /// Whether the slab is level, and the height of its top face at its lowest, in the
    /// building's units.
    pub(super) fn top(&self, unit_m: f64) -> (bool, f64) {
        let normal = self.plane(unit_m).map_or(DVec3::Z, |(_, n)| n);
        let up = match self.face {
            SlabFace::Top => 0.0,
            SlabFace::Middle => 0.5,
            SlabFace::Bottom => 1.0,
        };
        let lowest = self.outline.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        (slope_deg(normal) < ROOF_MIN_SLOPE_DEG, lowest + up * self.thickness_mm * 1e-3 / unit_m)
    }
}

impl Building {
    pub fn slab_bodies(&self) -> Result<Vec<SlabBody>> {
        self.slabs
            .iter()
            .enumerate()
            .map(|(i, s)| s.body(self.unit_m).map_err(|e| part_error("slab", i, s.name.as_deref(), e)))
            .collect()
    }

    /// Put a hole in the slab it is drawn on: of the slabs around it seen from above, the nearest
    /// in height.
    pub fn add_slab_opening(&mut self, opening: SlabOpening) -> Result<()> {
        let Some(&first) = opening.outline.first() else {
            return Err(invalid("the outline has no points"));
        };
        let middle = opening.outline.iter().map(|&p| p - first).sum::<DVec3>() / opening.outline.len() as f64 + first;
        let mut best: Option<(f64, usize)> = None;
        for (i, s) in self.slabs.iter().enumerate() {
            let around: Vec<DVec2> = s.outline.iter().map(|p| p.truncate() - first.truncate()).collect();
            if inside(&around, DVec2::ZERO) {
                let named = |e| part_error("slab", i, s.name.as_deref(), e);
                let off = (s.height_at(self.unit_m, middle.truncate()).map_err(named)? - middle.z).abs() * self.unit_m;
                if best.is_none_or(|b| off < b.0) {
                    best = Some((off, i));
                }
            }
        }
        match best {
            None => Err(invalid("lies outside every slab")),
            Some((off, _)) if off > NEAR_SLAB_M => {
                Err(invalid(format!("is {off:.2} m above or below the nearest slab; draw it at the slab's height")))
            }
            Some((_, i)) => {
                self.slabs[i].openings.push(opening);
                Ok(())
            }
        }
    }
}

/// A slab's solid in the building's units.
pub(super) fn placed_mesh(body: &SlabBody, unit_m: f64) -> Result<(Vec<DVec3>, Vec<[u32; 3]>)> {
    let (mut vertices, faces) = body.mesh()?;
    vertices.iter_mut().for_each(|v| *v /= unit_m);
    Ok((vertices, faces))
}

fn sides(ring: &[DVec2]) -> impl Iterator<Item = (DVec2, DVec2)> + '_ {
    (0..ring.len()).map(|i| (ring[i], ring[(i + 1) % ring.len()]))
}

/// Signed area, positive when counter-clockwise.
fn area(ring: &[DVec2]) -> f64 {
    let Some(&o) = ring.first() else { return 0.0 };
    sides(ring).map(|(a, b)| 0.5 * (a - o).perp_dot(b - o)).sum()
}

fn inside(ring: &[DVec2], p: DVec2) -> bool {
    sides(ring).filter(|&(a, b)| (a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y)).count() % 2 == 1
}

/// Smallest distance between two line segments.
fn segments_apart((a, b): (DVec2, DVec2), (c, d): (DVec2, DVec2)) -> f64 {
    let side = |p: DVec2, q: DVec2, r: DVec2| (q - p).perp_dot(r - p);
    if side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0 {
        return 0.0;
    }
    let to = |p: DVec2, q: DVec2, r: DVec2| {
        let t = ((r - p).dot(q - p) / (q - p).length_squared()).clamp(0.0, 1.0);
        r.distance(p + (q - p) * t)
    };
    to(a, b, c).min(to(a, b, d)).min(to(c, d, a)).min(to(c, d, b))
}

/// Smallest distance between two outlines' lines.
fn apart(a: &[DVec2], b: &[DVec2]) -> f64 {
    sides(a).flat_map(|s| sides(b).map(move |t| segments_apart(s, t))).fold(f64::INFINITY, f64::min)
}

/// A clean counter-clockwise outline: points within a millimetre of the one before dropped, and
/// checked not to cross itself. The error reads on from "the outline".
fn ring(points: Vec<DVec2>) -> std::result::Result<Vec<DVec2>, String> {
    let mut ring: Vec<DVec2> = Vec::with_capacity(points.len());
    for p in points {
        if ring.last().is_none_or(|q| q.distance(p) >= SAME_M) {
            ring.push(p);
        }
    }
    while ring.len() > 1 && ring[0].distance(ring[ring.len() - 1]) < SAME_M {
        ring.pop();
    }
    let turned = area(&ring);
    if ring.len() < 3 || turned.abs() < SAME_M * SAME_M {
        return Err("encloses no area; check it and `model_unit_m`".into());
    }
    let all: Vec<_> = sides(&ring).collect();
    let n = all.len();
    for i in 0..n {
        for j in i + 2..n {
            if (i, j) != (0, n - 1) && segments_apart(all[i], all[j]) < 1e-6 {
                return Err(format!("crosses or touches itself (side {i} and side {j})"));
            }
        }
        // A side that doubles back over the one before.
        let (a, b) = (all[i].1 - all[i].0, all[(i + 1) % n].1 - all[(i + 1) % n].0);
        if a.dot(b) < 0.0 && a.perp_dot(b).abs() <= 1e-9 * a.length() * b.length() {
            return Err(format!("doubles back on itself at point {}", (i + 1) % n));
        }
    }
    if turned < 0.0 {
        ring.reverse();
    }
    Ok(ring)
}

/// Counter-clockwise triangles that fill the first outline and leave out the others, by place in
/// all their points taken together. The outlines must not touch.
fn fill(rings: &[&[DVec2]]) -> Result<Vec<[u32; 3]>> {
    let failed = || invalid("a slab could not be meshed");
    let mut mesh = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
    let mut handles = Vec::new();
    for p in rings.iter().copied().flatten() {
        // Rounding can leave a corner a hair off an axis, closer than the triangulation takes.
        handles.push(mesh.insert(mitigate_underflow(Point2::new(p.x, p.y))).map_err(|_| failed())?);
    }
    if mesh.num_vertices() != handles.len() {
        return Err(failed());
    }
    let mut start = 0;
    for ring in rings {
        for i in 0..ring.len() {
            let (a, b) = (handles[start + i], handles[start + (i + 1) % ring.len()]);
            if !mesh.can_add_constraint(a, b) {
                return Err(failed());
            }
            mesh.add_constraint(a, b);
        }
        start += ring.len();
    }
    let within = |p: DVec2| rings.iter().filter(|r| inside(r, p)).count() == 1;
    Ok(mesh
        .inner_faces()
        .filter(|f| {
            let c = f.center();
            within(DVec2::new(c.x, c.y))
        })
        .map(|f| f.vertices().map(|v| v.fix().index() as u32))
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::building::MaterialKind;

    fn slab(outline: &[[f64; 3]]) -> Slab {
        let material =
            Material { name: "C30/37".into(), kind: MaterialKind::Concrete, density_kg_m3: 2400.0, e_modulus_pa: None, yield_pa: None };
        Slab {
            outline: outline.iter().map(|&p| p.into()).collect(),
            openings: Vec::new(),
            thickness_mm: 200.0,
            face: SlabFace::Top,
            kind: SlabKind::Floor,
            material,
            load_bearing: true,
            external: false,
            name: None,
            key: "0".into(),
        }
    }

    fn opening(outline: &[[f64; 3]]) -> SlabOpening {
        SlabOpening { outline: outline.iter().map(|&p| p.into()).collect(), name: None, key: "0".into() }
    }

    fn building(slabs: Vec<Slab>) -> Building {
        Building { unit_m: 1.0, slabs, ..Default::default() }
    }

    /// An L of 6 by 5 with a 3 by 3 corner missing, at height z.
    fn ell(z: f64) -> Vec<[f64; 3]> {
        [[0.0, 0.0], [6.0, 0.0], [6.0, 2.0], [3.0, 2.0], [3.0, 5.0], [0.0, 5.0]].map(|[x, y]| [x, y, z]).to_vec()
    }

    fn square(x: f64, y: f64, z: f64, size: f64) -> Vec<[f64; 3]> {
        [[x, y, z], [x + size, y, z], [x + size, y + size, z], [x, y + size, z]].to_vec()
    }

    fn check_mesh(b: &Building) {
        let mesh = b.to_mesh().unwrap();
        assert!(mesh.stats().is_watertight);
        let v = mesh.vertices();
        let volume: f64 = mesh.faces().iter().map(|&[a, b, c]| v[a as usize].dot(v[b as usize].cross(v[c as usize])) / 6.0).sum();
        let mass = b.mass_kg().unwrap();
        assert!((volume * 2400.0 - mass).abs() < 1e-9 * mass, "{volume} for {mass} kg");
    }

    #[test]
    fn outlines_of_any_shape_become_solids_with_holes() {
        let mut backwards = ell(3.5);
        backwards.reverse();
        for outline in [ell(3.5), backwards] {
            let mut b = building(vec![slab(&ell(0.0)), slab(&outline)]);
            // One hole drawn on the upper slab, one a little under it.
            b.add_slab_opening(opening(&square(0.5, 0.5, 3.5, 1.0))).unwrap();
            b.add_slab_opening(opening(&square(1.0, 3.0, 3.3, 1.0))).unwrap();
            let bodies = b.slab_bodies().unwrap();
            assert_eq!([bodies[0].areas(), bodies[1].areas()], [[21.0, 21.0], [21.0, 19.0]]);
            assert_eq!(bodies[1].perimeter(), 22.0);
            assert_eq!((bodies[1].origin.z, bodies[1].axes), (3.3, [DVec3::X, DVec3::Y, DVec3::Z]));
            check_mesh(&b);
        }
        let mut s = slab(&ell(3.5));
        for (face, z) in [(SlabFace::Middle, 3.4), (SlabFace::Bottom, 3.5)] {
            s.face = face;
            assert!((s.body(1.0).unwrap().origin.z - z).abs() < 1e-12);
        }
    }

    #[test]
    fn a_pitched_roof_keeps_its_thickness_square_to_it() {
        // 6 long, rising 3 over 4: 5 up the slope. The rooflight is drawn level.
        let mut b = building(vec![slab(&[[0.0, 0.0, 3.0], [6.0, 0.0, 3.0], [6.0, 4.0, 6.0], [0.0, 4.0, 6.0]])]);
        b.add_slab_opening(opening(&square(2.0, 1.5, 4.5, 1.0))).unwrap();
        let body = &b.slab_bodies().unwrap()[0];
        assert!((body.slope_deg() - 36.869_897_645_844_02).abs() < 1e-9);
        let [gross, net] = body.areas();
        assert!((gross - 30.0).abs() < 1e-9 && (gross - net - 1.25).abs() < 1e-9);
        assert!(body.axes[0].z.abs() < 1e-12 && body.axes[1].z > 0.0 && body.axes[2].z > 0.0);
        assert_eq!(SlabKind::from_slope(body.slope_deg()), SlabKind::Roof);
        check_mesh(&b);
    }

    #[test]
    fn a_pitched_roof_may_have_its_outline_at_an_angle() {
        // Rounding leaves the first corner next to an axis of the slab rather than on it.
        for turn in (0..360).step_by(7) {
            let (sin, cos) = f64::from(turn).to_radians().sin_cos();
            let corners = [[0.0, 0.0], [6.0, 0.0], [6.0, 4.0], [0.0, 4.0]].map(|[x, y]| [x * cos - y * sin, x * sin + y * cos]);
            check_mesh(&building(vec![slab(&corners.map(|[x, y]| [x, y, 3.0 + 0.5 * x]))]));
        }
    }

    #[test]
    fn outlines_that_make_no_slab_are_refused() {
        let body = |outline: &[[f64; 3]]| slab(outline).body(1.0).unwrap_err().to_string();
        assert!(body(&[[0.0; 3], [2.0, 2.0, 0.0], [2.0, 0.0, 0.0], [0.0, 1.0, 0.0]]).contains("crosses or touches itself"));
        assert!(body(&[[0.0; 3], [2.0, 0.0, 0.0], [2.0, 2.0, 0.5], [0.0, 2.0, 0.0]]).contains("not flat"));
        assert!(body(&[[0.0; 3], [2.0, 0.0, 0.0], [2.0, 0.0, 2.0]]).contains("building_walls"));
        assert!(body(&[[0.0; 3], [2.0, 0.0, 0.0]]).contains("no area"));
        let hole = |outline: Vec<[f64; 3]>| {
            let mut b = building(vec![slab(&ell(0.0))]);
            b.add_slab_opening(opening(&square(1.0, 1.0, 0.0, 0.5))).unwrap();
            b.add_slab_opening(opening(&outline)).and_then(|()| b.slab_bodies().map(|_| ())).unwrap_err().to_string()
        };
        assert!(hole(square(4.0, 4.0, 0.0, 0.5)).contains("outside every slab"));
        assert!(hole(square(2.0, 1.5, 0.0, 1.5)).contains("reaches the slab's edge"));
        assert!(hole(square(0.0, 1.0, 0.0, 0.5)).contains("reaches the slab's edge"));
        assert!(hole(square(1.2, 1.2, 0.0, 0.5)).contains("opening 1 overlaps opening 0"));
        assert!(hole(square(0.8, 0.8, 0.0, 1.0)).contains("overlaps"));
        assert!(hole(square(2.0, 0.5, 1.0, 0.5)).contains("1.00 m above or below"));
    }

    #[test]
    fn level_slabs_make_the_storeys() {
        let mut base = slab(&ell(0.0));
        base.kind = SlabKind::Base;
        let mut landing = slab(&ell(2.2));
        landing.kind = SlabKind::Landing;
        let mut roof = slab(&[[0.0, 0.0, 6.2], [6.0, 0.0, 6.2], [6.0, 4.0, 9.2], [0.0, 4.0, 9.2]]);
        roof.face = SlabFace::Bottom;
        let b = building(vec![roof, slab(&ell(3.5)), landing, slab(&ell(3.2)), base]);
        let levels = b.levels();
        assert_eq!(levels.iter().map(|l| l.elevation).collect::<Vec<_>>(), [0.0, 3.2]);
        assert_eq!(b.on_storey(&levels).slabs, [1, 1, 0, 1, 0]);
    }
}
