//! Buildings as BIM programs see them: beams, columns and braces with their sections and
//! materials, walls and slabs with their openings, doors and windows, on storeys. [`write_ifc`](crate::ifc::write_ifc) saves one as an IFC file.
//!
//! A [`Building`] keeps what the designer gave. What a file needs beyond that (which storey each
//! part stands on, how walls join, names for the unnamed ones) is worked out when it is written,
//! so parts from several nodes can be put together first.

mod filling;
mod slab;
mod wall;

use std::f64::consts::TAU;
use std::fmt;

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::frame::member_axes;
use crate::geometry::Mesh;
use crate::section::SectionShape;

pub use filling::{DoorLeaves, Filling, FillingBody, FillingKind, FillingPart, OpeningKind, OpensTo, WindowPanes};
pub use slab::{ROOF_MIN_SLOPE_DEG, Slab, SlabBody, SlabFace, SlabKind, SlabOpening};
pub use wall::{JoinAt, Wall, WallBody, WallJoin, WallOpening, WallSide};

/// Members at least this steep are columns when nobody says otherwise.
pub const COLUMN_MIN_SLOPE_DEG: f64 = 75.0;
/// Members at most this steep are beams when nobody says otherwise; steeper ones, short of a
/// column, are braces.
pub const BEAM_MAX_SLOPE_DEG: f64 = 20.0;

/// Shortest member, in metres.
const MIN_LENGTH_M: f64 = 1e-3;
/// How far a polyline's inner points may lie off the line between a run's ends, in metres, for the
/// run to be one straight member.
const STRAIGHT_M: f64 = 1e-3;
/// Levels closer than this, in metres, are one level when storeys are found from the beams.
const MIN_STOREY_M: f64 = 2.0;
/// A member up to this far under a level, in metres, still belongs to it: beams hang under the
/// floor they carry.
const UNDER_LEVEL_M: f64 = 0.5;
/// Levels this close, in metres, are the same level.
const SAME_LEVEL_M: f64 = 1e-3;

fn invalid(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// An error in one part of a building, saying which.
fn part_error(what: &str, i: usize, name: Option<&str>, e: CoreError) -> CoreError {
    let reason = match e {
        CoreError::InvalidParameter(reason) => reason,
        other => other.to_string(),
    };
    invalid(match name {
        Some(name) => format!("{what} '{name}': {reason}"),
        None => format!("{what} {i}: {reason}"),
    })
}

/// What a member is called in a BIM program.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum MemberKind {
    Column,
    Beam,
    Brace,
}

impl MemberKind {
    pub const ALL: [Self; 3] = [Self::Column, Self::Beam, Self::Brace];

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Column => "column",
            Self::Beam => "beam",
            Self::Brace => "brace",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|k| k.as_str().eq_ignore_ascii_case(name.trim()))
    }

    /// The kind a member's slope suggests.
    pub fn from_slope(slope_deg: f64) -> Self {
        if slope_deg >= COLUMN_MIN_SLOPE_DEG {
            Self::Column
        } else if slope_deg <= BEAM_MAX_SLOPE_DEG {
            Self::Beam
        } else {
            Self::Brace
        }
    }
}

impl fmt::Display for MemberKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// The family a material belongs to: sets its colour, and its density when none is given.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum MaterialKind {
    Steel,
    Aluminium,
    Wood,
    Concrete,
    Brick,
    Glass,
    Other,
}

impl MaterialKind {
    pub const ALL: [Self; 7] =
        [Self::Steel, Self::Aluminium, Self::Wood, Self::Concrete, Self::Brick, Self::Glass, Self::Other];

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Steel => "steel",
            Self::Aluminium => "aluminium",
            Self::Wood => "wood",
            Self::Concrete => "concrete",
            Self::Brick => "brick",
            Self::Glass => "glass",
            Self::Other => "other",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|k| k.as_str().eq_ignore_ascii_case(name.trim()))
    }

    /// Usual density in kg/m³; none for [`MaterialKind::Other`].
    pub fn usual_density(self) -> Option<f64> {
        match self {
            Self::Steel => Some(7850.0),
            Self::Aluminium => Some(2700.0),
            Self::Wood => Some(420.0),
            Self::Concrete => Some(2400.0),
            Self::Brick => Some(1800.0),
            Self::Glass => Some(2500.0),
            Self::Other => None,
        }
    }

    pub fn color(self) -> [u8; 3] {
        match self {
            Self::Steel => [122, 136, 150],
            Self::Aluminium => [190, 196, 202],
            Self::Wood => [196, 152, 96],
            Self::Concrete => [168, 166, 160],
            Self::Brick => [178, 112, 88],
            Self::Glass => [168, 206, 224],
            Self::Other => [160, 160, 170],
        }
    }

    /// The name of a material nobody named.
    pub fn title(self) -> String {
        let mut name = self.as_str().to_string();
        name[..1].make_ascii_uppercase();
        name
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Material {
    pub name: String,
    pub kind: MaterialKind,
    pub density_kg_m3: f64,
    /// Young's modulus in Pa, when known.
    pub e_modulus_pa: Option<f64>,
    /// Yield stress in Pa, when known (steel).
    pub yield_pa: Option<f64>,
}

/// One straight beam, column or brace.
#[derive(Debug, Clone, PartialEq)]
pub struct BuildingMember {
    /// Start and end of the centre line, in the building's units.
    pub ends: [DVec3; 2],
    /// Direction the section's depth leans toward, as in [`member_axes`].
    pub up: DVec3,
    pub shape: SectionShape,
    pub material: Material,
    pub kind: MemberKind,
    /// The designer's own name for it.
    pub name: Option<String>,
    /// Where the member comes from, the same each time a graph runs: its identity in a file.
    pub key: String,
}

impl BuildingMember {
    pub fn length(&self) -> f64 {
        self.ends[0].distance(self.ends[1])
    }

    pub fn slope_deg(&self) -> f64 {
        slope_deg(self.ends)
    }

    /// Local x (along the member), y (the section's width) and z (its depth).
    pub fn axes(&self) -> [DVec3; 3] {
        member_axes(self.ends[0], self.ends[1], self.up)
    }
}

/// Angle between a line and the ground, 0 to 90 degrees.
pub fn slope_deg([a, b]: [DVec3; 2]) -> f64 {
    let d = b - a;
    d.z.abs().atan2(d.x.hypot(d.y)).to_degrees()
}

/// A floor level.
#[derive(Debug, Clone, PartialEq)]
pub struct Storey {
    pub name: String,
    /// Height above the model's origin, in the building's units.
    pub elevation: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Building {
    /// Empty when not given.
    pub project: String,
    /// Empty when not given.
    pub name: String,
    /// Metres per unit of every length here.
    pub unit_m: f64,
    /// The levels given; empty to find them from the slabs and beams.
    pub storeys: Vec<Storey>,
    pub members: Vec<BuildingMember>,
    pub walls: Vec<Wall>,
    pub slabs: Vec<Slab>,
}

/// The storey each part belongs to, by its place in the levels, in the order of the building's
/// lists.
#[derive(Debug, Clone, PartialEq)]
pub struct OnStorey {
    pub members: Vec<usize>,
    pub walls: Vec<usize>,
    pub slabs: Vec<usize>,
}

impl Building {
    /// Check the numbers a file or a mesh is made from.
    pub fn check(&self) -> Result<()> {
        if !(self.unit_m.is_finite() && self.unit_m > 0.0) {
            return Err(invalid(format!("a building's unit must be > 0 metres, got {}", self.unit_m)));
        }
        if self.part_count() == 0 {
            return Err(invalid("a building needs at least one member, wall or slab"));
        }
        for (i, m) in self.members.iter().enumerate() {
            if !m.ends.iter().all(|p| p.is_finite()) || !m.up.is_finite() {
                return Err(CoreError::NonFiniteCoordinate { context: "building member" });
            }
            if m.length() * self.unit_m < MIN_LENGTH_M {
                return Err(invalid(format!("member {i} is shorter than 1 mm; check the line and `model_unit_m`")));
            }
        }
        let positive = |v: f64| v.is_finite() && v > 0.0;
        for mat in self.materials() {
            if !positive(mat.density_kg_m3) || ![mat.e_modulus_pa, mat.yield_pa].into_iter().flatten().all(positive) {
                return Err(invalid(format!("the density, stiffness and strength of material '{}' must be > 0", mat.name)));
            }
        }
        if let Some(s) = self.storeys.iter().find(|s| !s.elevation.is_finite()) {
            return Err(invalid(format!("the level of storey '{}' must be a number", s.name)));
        }
        Ok(())
    }

    /// Members, walls, slabs and openings taken together.
    pub fn part_count(&self) -> usize {
        self.members.len()
            + self.walls.iter().map(|w| 1 + w.openings.len()).sum::<usize>()
            + self.slabs.iter().map(|s| 1 + s.openings.len()).sum::<usize>()
    }

    fn materials(&self) -> impl Iterator<Item = &Material> {
        let (members, walls) = (self.members.iter().map(|m| &m.material), self.walls.iter().map(|w| &w.material));
        members.chain(walls).chain(self.slabs.iter().map(|s| &s.material))
    }

    /// Put `prefix` before every part's key.
    pub fn prefix_keys(&mut self, prefix: &str) {
        let members = self.members.iter_mut().map(|m| &mut m.key);
        let walls = self.walls.iter_mut().flat_map(|w| std::iter::once(&mut w.key).chain(w.openings.iter_mut().map(|o| &mut o.key)));
        let slabs = self.slabs.iter_mut().flat_map(|s| std::iter::once(&mut s.key).chain(s.openings.iter_mut().map(|o| &mut o.key)));
        for key in members.chain(walls).chain(slabs) {
            key.insert_str(0, prefix);
        }
    }

    /// The same building measured in metres.
    pub fn in_metres(self) -> Self {
        self.in_unit(1.0)
    }

    /// The same building measured in another unit.
    pub fn in_unit(mut self, unit_m: f64) -> Self {
        let k = std::mem::replace(&mut self.unit_m, unit_m) / unit_m;
        if k == 1.0 {
            return self;
        }
        for m in &mut self.members {
            m.ends = m.ends.map(|p| p * k);
        }
        for w in &mut self.walls {
            w.ends = w.ends.map(|p| p * k);
            w.height *= k;
            for o in &mut w.openings {
                o.at *= k;
                o.sill *= k;
            }
        }
        for s in &mut self.slabs {
            for p in s.outline.iter_mut().chain(s.openings.iter_mut().flat_map(|o| &mut o.outline)) {
                *p *= k;
            }
        }
        for s in &mut self.storeys {
            s.elevation *= k;
        }
        self
    }

    /// Several parts as one building, measured in `unit_m`. Names come from the first part that has them;
    /// the parts' levels are put together. Parts that name different projects or buildings are
    /// refused, since one file holds one of each.
    pub fn merge(parts: Vec<Building>, unit_m: f64) -> Result<Building> {
        let mut out = Building { unit_m, ..Default::default() };
        for part in parts {
            let part = part.in_unit(unit_m);
            for (what, have, new) in [("project", &mut out.project, part.project), ("building", &mut out.name, part.name)] {
                if have.is_empty() {
                    *have = new;
                } else if !new.is_empty() && *have != new {
                    return Err(invalid(format!(
                        "one file holds one {what}, but its parts name two: '{have}' and '{new}'; use one name or export them on their own"
                    )));
                }
            }
            for s in part.storeys {
                if !out.storeys.iter().any(|o| (o.elevation - s.elevation).abs() * unit_m < SAME_LEVEL_M) {
                    out.storeys.push(s);
                }
            }
            out.members.extend(part.members);
            out.walls.extend(part.walls);
            out.slabs.extend(part.slabs);
        }
        out.storeys.sort_by(|a, b| a.elevation.total_cmp(&b.elevation));
        Ok(out)
    }

    /// The building's levels from the bottom up: the ones given, or, when there are none, the
    /// tops of level slabs at least 2 m apart, then the lowest point and every height of level
    /// beams, each at least 2 m from the levels already found. With neither slabs nor beams the
    /// feet of the walls count as the beams would.
    pub fn levels(&self) -> Vec<Storey> {
        if !self.storeys.is_empty() {
            let mut levels = self.storeys.clone();
            levels.sort_by(|a, b| a.elevation.total_cmp(&b.elevation));
            return levels;
        }
        let tops: Vec<(bool, f64, SlabKind)> = self
            .slabs
            .iter()
            .map(|s| {
                let (level, top) = s.top(self.unit_m);
                (level, top, s.kind)
            })
            .collect();
        let mut floors: Vec<f64> =
            tops.iter().filter(|t| t.0 && t.2 != SlabKind::Landing).map(|t| t.1).collect();
        floors.sort_by(f64::total_cmp);
        let mut beams: Vec<f64> = self
            .members
            .iter()
            .filter(|m| m.kind == MemberKind::Beam && (m.ends[0].z - m.ends[1].z).abs() <= 0.01 * m.length())
            .map(|m| 0.5 * (m.ends[0].z + m.ends[1].z))
            .collect();
        if floors.is_empty() && beams.is_empty() {
            beams.extend(self.walls.iter().map(|w| w.ends[0].z));
        }
        beams.sort_by(f64::total_cmp);
        let feet = self.members.iter().flat_map(|m| m.ends).chain(self.walls.iter().flat_map(|w| w.ends)).map(|p| p.z);
        let base = feet.chain(tops.iter().map(|t| t.1)).fold(f64::INFINITY, f64::min);
        let mut found: Vec<f64> = Vec::new();
        for z in floors.into_iter().chain([base]).chain(beams) {
            if found.iter().all(|f| (z - f).abs() * self.unit_m >= MIN_STOREY_M - 1e-9) {
                found.push(z);
            }
        }
        found.sort_by(f64::total_cmp);
        found.into_iter().enumerate().map(|(i, elevation)| Storey { name: format!("Level {i}"), elevation }).collect()
    }

    /// Which of `levels` (bottom up) each part belongs to: the highest one that is not above its
    /// foot (for a beam its middle, for a slab the lowest edge of its top), give or take the half
    /// metre a beam hangs under a floor.
    pub fn on_storey(&self, levels: &[Storey]) -> OnStorey {
        let level = |at: f64| {
            let reach = at + UNDER_LEVEL_M / self.unit_m;
            levels.iter().rposition(|l| l.elevation <= reach).unwrap_or(0)
        };
        let member = |m: &BuildingMember| {
            let [a, b] = m.ends.map(|p| p.z);
            level(if m.kind == MemberKind::Beam { 0.5 * (a + b) } else { a.min(b) })
        };
        OnStorey {
            members: self.members.iter().map(member).collect(),
            walls: self.walls.iter().map(|w| level(w.ends[0].z)).collect(),
            slabs: self.slabs.iter().map(|s| level(s.top(self.unit_m).1)).collect(),
        }
    }

    /// Total mass in kg, openings, doors and windows left out: what a door or window weighs
    /// depends on its make.
    pub fn mass_kg(&self) -> Result<f64> {
        let members = self.members.iter().map(|m| m.length() * self.unit_m * m.shape.properties()[0] * 1e-6 * m.material.density_kg_m3);
        let bodies = self.wall_bodies()?.0;
        let walls = bodies.iter().zip(&self.walls).map(|(b, w)| b.side_areas()[1] * b.thickness() * w.material.density_kg_m3);
        let bodies = self.slab_bodies()?;
        let slabs = bodies.iter().zip(&self.slabs).map(|(b, s)| b.areas()[1] * b.thickness * s.material.density_kg_m3);
        Ok(members.chain(walls).chain(slabs).sum())
    }

    /// The members with their real sections, the walls and slabs with their openings cut, and the
    /// doors and windows, coloured by material, each a closed mesh.
    pub fn to_mesh(&self) -> Result<Mesh> {
        self.check()?;
        let (mut vertices, mut faces, mut colors) = (Vec::new(), Vec::new(), Vec::new());
        let mut plates = Vec::new();
        for (body, w) in self.wall_bodies()?.0.iter().zip(&self.walls) {
            let mut parts = vec![(body.mesh(), w.material.kind)];
            for (o, &hole) in w.openings.iter().zip(&body.holes) {
                parts.extend(o.filling.iter().flat_map(|f| f.body(hole, body.faces).meshes(f)));
            }
            for ((points, _), _) in &mut parts {
                wall::place(w, points, self.unit_m);
            }
            plates.extend(parts);
        }
        for (body, slab) in self.slab_bodies()?.iter().zip(&self.slabs) {
            plates.push((slab::placed_mesh(body, self.unit_m)?, slab.material.kind));
        }
        for ((points, triangles), material) in plates {
            let base = vertices.len() as u32;
            vertices.extend(points);
            colors.extend(std::iter::repeat_n(material.color(), triangles.len()));
            faces.extend(triangles.into_iter().map(|t| t.map(|i| base + i)));
        }
        for m in &self.members {
            let [_, y, z] = m.axes();
            let (outline, caps) = cross_section(&m.shape);
            let base = vertices.len() as u32;
            let n = outline.iter().map(Vec::len).sum::<usize>() as u32;
            let mm = 1e-3 / self.unit_m;
            for end in m.ends {
                vertices.extend(outline.iter().flatten().map(|&[u, v]| end + (y * u + z * v) * mm));
            }
            let before = faces.len();
            // Outlines run so that the material lies on their left: sides then face outward.
            let mut start = base;
            for ring in &outline {
                let k = ring.len() as u32;
                for i in 0..k {
                    let (p, q) = (start + i, start + (i + 1) % k);
                    faces.push([p, q, q + n]);
                    faces.push([p, q + n, p + n]);
                }
                start += k;
            }
            for [i, j, k] in caps {
                faces.push([base + i, base + k, base + j]);
                faces.push([base + n + i, base + n + j, base + n + k]);
            }
            colors.extend(std::iter::repeat_n(m.material.kind.color(), faces.len() - before));
        }
        Mesh::new(vertices, faces)?.with_face_colors(colors)
    }
}

/// Split a polyline into straight members: inner points on the line between a run's ends (within
/// 1 mm) don't break it.
pub fn straight_runs(points: &[DVec3], closed: bool, unit_m: f64) -> Vec<[DVec3; 2]> {
    let mut pts = points.to_vec();
    if closed && let Some(&first) = points.first() {
        pts.push(first);
    }
    let off = |a: DVec3, b: DVec3, p: DVec3| {
        let t = ((p - a).dot(b - a) / (b - a).length_squared()).clamp(0.0, 1.0);
        p.distance(a + (b - a) * t) * unit_m
    };
    let mut runs = Vec::new();
    let mut from = 0;
    for i in 1..pts.len() {
        let ends_here = pts.get(i + 1).is_none_or(|&next| {
            let ahead = (pts[i] - pts[from]).dot(next - pts[i]) > 0.0;
            !ahead || pts[from + 1..=i].iter().any(|&p| off(pts[from], next, p) > STRAIGHT_M)
        });
        if ends_here {
            runs.push([pts[from], pts[i]]);
            from = i;
        }
    }
    runs
}

/// Points around a round outline.
const ROUND_SIDES: usize = 24;

/// Closed outlines of a section in mm along local y and z (the hole, if any, second), each with
/// the material on its left, and the triangles that fill it, counter-clockwise.
#[allow(clippy::type_complexity)]
fn cross_section(shape: &SectionShape) -> (Vec<Vec<[f64; 2]>>, Vec<[u32; 3]>) {
    let round = |d: f64| -> Vec<[f64; 2]> {
        (0..ROUND_SIDES)
            .map(|i| {
                let (s, c) = (TAU * i as f64 / ROUND_SIDES as f64).sin_cos();
                [c * d / 2.0, s * d / 2.0]
            })
            .collect()
    };
    let rect = |b: f64, h: f64| -> Vec<[f64; 2]> {
        let (y, z) = (b / 2.0, h / 2.0);
        vec![[-y, -z], [y, -z], [y, z], [-y, z]]
    };
    let fan = |n: usize| (1..n as u32 - 1).map(|i| [0, i, i + 1]).collect();
    // A ring between two outlines of n points each; the hole's points run backwards.
    let ring = |outer: Vec<[f64; 2]>, mut hole: Vec<[f64; 2]>| {
        hole.reverse();
        let n = outer.len() as u32;
        let inner = |i: u32| n + (n - 1 - i % n);
        let caps = (0..n).flat_map(|i| [[i, (i + 1) % n, inner(i + 1)], [i, inner(i + 1), inner(i)]]).collect();
        (vec![outer, hole], caps)
    };
    match *shape {
        SectionShape::Circle { diameter } => (vec![round(diameter)], fan(ROUND_SIDES)),
        SectionShape::Rectangle { width, height } => (vec![rect(width, height)], fan(4)),
        SectionShape::Tube { diameter, wall } => ring(round(diameter), round(diameter - 2.0 * wall)),
        SectionShape::Box { width, height, wall } => {
            ring(rect(width, height), rect(width - 2.0 * wall, height - 2.0 * wall))
        }
        SectionShape::IBeam { width, height, web, flange } => {
            let (b, w, h) = (width / 2.0, web / 2.0, height / 2.0);
            let hi = h - flange;
            let outline = vec![
                [-b, -h], [b, -h], [b, -hi], [w, -hi], [w, hi], [b, hi],
                [b, h], [-b, h], [-b, hi], [-w, hi], [-w, -hi], [-b, -hi],
            ];
            let caps = vec![
                [0, 1, 2], [0, 2, 3], [0, 3, 10], [0, 10, 11], [3, 4, 9],
                [3, 9, 10], [7, 8, 9], [7, 9, 4], [7, 4, 5], [7, 5, 6],
            ];
            (vec![outline], caps)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) fn steel() -> Material {
        Material { name: "S355".into(), kind: MaterialKind::Steel, density_kg_m3: 7850.0, e_modulus_pa: Some(210e9), yield_pa: Some(355e6) }
    }

    fn member(a: [f64; 3], b: [f64; 3], shape: &str) -> BuildingMember {
        let ends = [a.into(), b.into()];
        BuildingMember {
            ends,
            up: DVec3::Z,
            shape: shape.parse().unwrap(),
            material: steel(),
            kind: MemberKind::from_slope(slope_deg(ends)),
            name: None,
            key: format!("{a:?}{b:?}"),
        }
    }

    fn building(members: Vec<BuildingMember>) -> Building {
        Building { unit_m: 1.0, members, ..Default::default() }
    }

    #[test]
    fn meshes_are_closed_and_as_big_as_the_sections() {
        for shape in ["circle 40", "tube 60x5", "rectangle 100x200", "box 100x200x8", "i_beam 120x240x6x10"] {
            for end in [[0.0, 0.0, 3.0], [4.0, 0.0, 0.0], [1.0, -2.0, 1.5]] {
                let b = building(vec![member([0.0; 3], end, shape)]);
                let mesh = b.to_mesh().unwrap();
                let stats = mesh.stats();
                assert!(stats.is_watertight, "{shape}");
                let volume = mesh_volume(&mesh);
                let exact = b.mass_kg().unwrap() / 7850.0;
                // A 24-sided round has 1.1% less area than the circle.
                assert!(volume > 0.988 * exact && volume < exact * (1.0 + 1e-9), "{shape}: {volume} for {exact}");
            }
        }
    }

    fn mesh_volume(m: &Mesh) -> f64 {
        let v = m.vertices();
        m.faces().iter().map(|&[a, b, c]| v[a as usize].dot(v[b as usize].cross(v[c as usize])) / 6.0).sum()
    }

    #[test]
    fn depth_points_up_and_width_sideways() {
        // A 240 deep, 120 wide I-beam along x, in a model drawn in millimetres.
        let mut b = building(vec![member([0.0; 3], [6000.0, 0.0, 0.0], "i_beam 120x240x6x10")]);
        b.unit_m = 0.001;
        let size = b.to_mesh().unwrap().stats().size.unwrap();
        for (got, want) in size.iter().zip([6000.0, 120.0, 240.0]) {
            assert!((got - want).abs() < 1e-9, "{size:?}");
        }
        assert!((b.mass_kg().unwrap() - (2.0 * 1200.0 + 220.0 * 6.0) * 1e-6 * 6.0 * 7850.0).abs() < 1e-9);
    }

    #[test]
    fn slope_decides_the_kind() {
        let kind = |end| member([0.0; 3], end, "circle 20").kind;
        assert_eq!(kind([0.0, 0.0, -3.0]), MemberKind::Column);
        assert_eq!(kind([0.5, 0.0, 3.0]), MemberKind::Column);
        assert_eq!(kind([6.0, 0.0, 1.0]), MemberKind::Beam);
        assert_eq!(kind([6.0, 0.0, 3.5]), MemberKind::Brace);
    }

    #[test]
    fn storeys_come_from_the_beams_unless_given() {
        let mut b = building(vec![
            member([0.0, 0.0, -0.2], [0.0, 0.0, 7.0], "box 150x150x6"),
            member([0.0, 0.0, 3.5], [6.0, 0.0, 3.5], "i_beam 120x240x6x10"),
            // A rail one metre up makes no storey, and a sloping rafter none either.
            member([0.0, 0.0, 0.8], [6.0, 0.0, 0.8], "tube 60x4"),
            member([0.0, 0.0, 7.0], [6.0, 0.0, 7.5], "i_beam 120x240x6x10"),
            member([0.0, 0.0, 7.0], [0.0, 5.0, 7.0], "i_beam 120x240x6x10"),
            member([0.0, 0.0, 3.5], [6.0, 0.0, 7.0], "tube 60x4"),
        ]);
        let levels = b.levels();
        assert_eq!(levels.iter().map(|l| l.elevation).collect::<Vec<_>>(), [-0.2, 3.5, 7.0]);
        assert_eq!(b.on_storey(&levels).members, [0, 1, 0, 2, 2, 1]);
        // Floors given as finished levels: a beam 200 mm below the floor belongs to it.
        b.storeys = [(3.7, "First"), (0.0, "Ground"), (7.3, "Roof")].map(|(elevation, n)| Storey { name: n.into(), elevation }).to_vec();
        let levels = b.levels();
        assert_eq!(levels[0].name, "Ground");
        assert_eq!(b.on_storey(&levels).members, [0, 1, 0, 2, 2, 1]);
    }

    #[test]
    fn parts_join_in_metres_under_one_name() {
        let mut mm = building(vec![member([0.0; 3], [0.0, 0.0, 3000.0], "circle 20")]);
        mm.unit_m = 0.001;
        mm.project = "Hall".into();
        mm.storeys = vec![Storey { name: "Top".into(), elevation: 3000.0 }];
        let mut m = building(vec![member([0.0; 3], [4.0, 0.0, 0.0], "circle 20")]);
        m.storeys = vec![Storey { name: "Same".into(), elevation: 3.0 }, Storey { name: "Base".into(), elevation: 0.0 }];
        let all = Building::merge(vec![mm.clone(), m], 1.0).unwrap();
        assert_eq!((all.project.as_str(), all.unit_m, all.members.len()), ("Hall", 1.0, 2));
        assert_eq!(all.members[0].ends[1], DVec3::new(0.0, 0.0, 3.0));
        assert_eq!(all.storeys.iter().map(|s| s.name.as_str()).collect::<Vec<_>>(), ["Base", "Top"]);
        let mut other = mm.clone();
        other.project = "Tower".into();
        assert!(Building::merge(vec![mm, other], 1.0).unwrap_err().to_string().contains("'Hall' and 'Tower'"));
    }

    #[test]
    fn straight_runs_join_points_on_a_line() {
        let p = |x: f64, z: f64| DVec3::new(x, 0.0, z);
        // A column with points at the floors is one member; the beam at its top another.
        let runs = straight_runs(&[p(0.0, 0.0), p(0.0, 3.5), p(0.0, 7.0), p(6.0, 7.0)], false, 1.0);
        assert_eq!(runs, [[p(0.0, 0.0), p(0.0, 7.0)], [p(0.0, 7.0), p(6.0, 7.0)]]);
        // Closed outlines come back to the start, and a line that turns back on itself is two.
        assert_eq!(straight_runs(&[p(0.0, 0.0), p(1.0, 0.0), p(1.0, 1.0)], true, 1.0).len(), 3);
        assert_eq!(straight_runs(&[p(0.0, 0.0), p(3.0, 0.0), p(1.0, 0.0)], false, 1.0).len(), 2);
        // A shallow arc stays apart: its points are off the chord even where each corner is slight.
        let arc: Vec<DVec3> = (0..=20).map(|i| i as f64 / 20.0).map(|t| p(10.0 * t, 0.2 * t * (1.0 - t))).collect();
        let runs = straight_runs(&arc, false, 1.0);
        assert!(runs.len() > 3, "{}", runs.len());
        assert!(runs.windows(2).all(|w| w[0][1] == w[1][0]) && runs[0][0] == arc[0] && runs[runs.len() - 1][1] == arc[20]);
    }

    #[test]
    fn bad_members_are_refused() {
        let bad = |b: Building| b.to_mesh().unwrap_err().to_string();
        assert!(bad(building(vec![])).contains("at least one member"));
        assert!(bad(building(vec![member([0.0; 3], [0.0, 0.0, 1e-4], "circle 20")])).contains("1 mm"));
        let mut m = member([0.0; 3], [0.0, 0.0, 3.0], "circle 20");
        m.material.density_kg_m3 = 0.0;
        assert!(bad(building(vec![m])).contains("S355"));
    }
}
