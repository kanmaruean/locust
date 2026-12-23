//! Walls: straight, upright, of one thickness, with rectangular openings.
//!
//! A [`Wall`] is kept as drawn, a line along its foot. How walls meet is worked out for the whole
//! building at once ([`Building::wall_bodies`]), so walls from several nodes join too: two ends
//! at one point get a mitred corner, and an end on another wall stops at that wall's face.

use glam::{DVec2, DVec3};

use super::{Building, Filling, Material, invalid, part_error};
use crate::error::{CoreError, Result};

/// Lengths closer than this, in metres, are the same.
const SAME_M: f64 = 1e-3;
/// How far from a wall's faces an opening's point may lie, in metres.
const NEAR_WALL_M: f64 = 0.05;
/// A corner further from where the lines meet than this many wall thicknesses is not mitred: it
/// would be a long spike.
const MAX_MITRE: f64 = 5.0;
/// Walls meeting at a smaller angle than this run alongside each other rather than join.
const MIN_JOIN_ANGLE_SIN: f64 = 0.17;

/// Where a wall stands from its line, looking along the line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WallSide {
    Center,
    Left,
    Right,
}

impl WallSide {
    pub fn from_name(name: &str) -> Option<Self> {
        match name.trim().to_ascii_lowercase().as_str() {
            "center" | "centre" => Some(Self::Center),
            "left" => Some(Self::Left),
            "right" => Some(Self::Right),
            _ => None,
        }
    }
}

/// A rectangular hole through a wall: a passage, or the place of a door or window.
#[derive(Debug, Clone, PartialEq)]
pub struct WallOpening {
    /// Middle of the opening along the wall from its start, in the building's units.
    pub at: f64,
    /// Bottom of the opening above the wall's foot, in the building's units.
    pub sill: f64,
    pub width_mm: f64,
    pub height_mm: f64,
    /// The door or window in it, which goes by its name and key.
    pub filling: Option<Filling>,
    pub name: Option<String>,
    pub key: String,
}

impl WallOpening {
    /// Whether it starts at the wall's foot, as a door does.
    pub fn at_foot(&self, unit_m: f64) -> bool {
        self.sill.abs() * unit_m <= SAME_M
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Wall {
    /// Start and end of the line along the wall's foot, in the building's units.
    pub ends: [DVec3; 2],
    /// In the building's units.
    pub height: f64,
    pub thickness_mm: f64,
    pub side: WallSide,
    pub openings: Vec<WallOpening>,
    pub material: Material,
    pub load_bearing: bool,
    pub external: bool,
    pub name: Option<String>,
    pub key: String,
}

impl Wall {
    /// Along the wall and to its left, level.
    pub fn axes(&self) -> [DVec3; 2] {
        let d = self.ends[1] - self.ends[0];
        let along = DVec3::new(d.x, d.y, 0.0).normalize_or(DVec3::X);
        [along, DVec3::new(-along.y, along.x, 0.0)]
    }

    /// Distance of the right and the left face from the line, in metres, positive to the left.
    pub fn faces_m(&self) -> [f64; 2] {
        let t = self.thickness_mm * 1e-3;
        match self.side {
            WallSide::Center => [-t / 2.0, t / 2.0],
            WallSide::Left => [0.0, t],
            WallSide::Right => [-t, 0.0],
        }
    }

    pub(super) fn check(&self, unit_m: f64) -> Result<()> {
        if !self.ends.iter().all(|p| p.is_finite()) {
            return Err(CoreError::NonFiniteCoordinate { context: "wall" });
        }
        if (self.ends[0].z - self.ends[1].z).abs() * unit_m > SAME_M {
            return Err(invalid("a wall stands on a level line, but this one's ends are at different heights"));
        }
        if self.ends[0].distance(self.ends[1]) * unit_m < SAME_M {
            return Err(invalid("shorter than 1 mm; check the line and `model_unit_m`"));
        }
        for (what, v) in [("height", self.height * unit_m), ("thickness", self.thickness_mm * 1e-3)] {
            if !(v.is_finite() && v >= SAME_M) {
                return Err(invalid(format!("the {what} must be at least 1 mm, got {} mm", v * 1e3)));
            }
        }
        for (i, o) in self.openings.iter().enumerate() {
            if ![o.at, o.sill].into_iter().all(f64::is_finite)
                || ![o.width_mm, o.height_mm].into_iter().all(|v| v.is_finite() && v >= 1.0)
            {
                return Err(invalid(format!("{} must be at least 1 mm wide and high", opening_label(i, o.name.as_deref()))));
            }
        }
        Ok(())
    }
}

pub(super) fn opening_label(i: usize, name: Option<&str>) -> String {
    match name {
        Some(name) => format!("opening '{name}'"),
        None => format!("opening {i}"),
    }
}

/// Which place on a wall another one joins.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JoinAt {
    Start,
    End,
    /// Somewhere between its ends.
    Path,
}

/// Two walls that meet, by their place in the building's list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WallJoin {
    pub walls: [usize; 2],
    pub at: [JoinAt; 2],
}

/// The solid of a wall, in metres in the wall's own axes: x along its line from the start, y to
/// the left, z up from the foot. The first of each pair is on the right face, the second on the
/// left one.
#[derive(Debug, Clone, PartialEq)]
pub struct WallBody {
    /// y of the faces.
    pub faces: [f64; 2],
    /// x where each face starts and ends; they differ at mitred corners.
    pub start: [f64; 2],
    pub end: [f64; 2],
    pub height: f64,
    /// The openings in the wall's order: x from and to, z from and to.
    pub holes: Vec<[[f64; 2]; 2]>,
}

impl WallBody {
    pub fn thickness(&self) -> f64 {
        self.faces[1] - self.faces[0]
    }

    /// Length along the middle of the wall.
    pub fn length(&self) -> f64 {
        0.5 * (self.end[0] + self.end[1] - self.start[0] - self.start[1])
    }

    /// Area of the wall's side at mid-thickness, before and after the openings.
    pub fn side_areas(&self) -> [f64; 2] {
        let gross = self.length() * self.height;
        [gross, gross - self.holes.iter().map(|[x, z]| (x[1] - x[0]) * (z[1] - z[0])).sum::<f64>()]
    }

    /// Cut the wall's openings, checking that each is a hole in what is left of the wall after
    /// its corners.
    fn cut(&mut self, wall: &Wall, unit_m: f64) -> Result<()> {
        let within = [self.start[0].max(self.start[1]), self.end[0].min(self.end[1])];
        for (i, o) in wall.openings.iter().enumerate() {
            let label = || opening_label(i, o.name.as_deref());
            let (at, half) = (o.at * unit_m, o.width_mm * 0.5e-3);
            let sill = o.sill * unit_m;
            // Meet the wall's edges exactly when within a millimetre of them.
            let fit = |v: f64, [lo, hi]: [f64; 2]| {
                if (v - lo).abs() <= SAME_M { lo } else if (v - hi).abs() <= SAME_M { hi } else { v }
            };
            let x = [fit(at - half, within), fit(at + half, within)];
            let z = [fit(sill, [0.0, self.height]), fit(sill + o.height_mm * 1e-3, [0.0, self.height])];
            if x[0] < within[0] || x[1] > within[1] {
                return Err(invalid(format!(
                    "{} runs from {:.0} to {:.0} mm along the wall, past the part between its corners ({:.0} to {:.0} mm)",
                    label(), x[0] * 1e3, x[1] * 1e3, within[0] * 1e3, within[1] * 1e3
                )));
            }
            if z[0] < 0.0 || z[1] > self.height {
                return Err(invalid(format!(
                    "{} runs from {:.0} to {:.0} mm above the wall's foot, but the wall is {:.0} mm high",
                    label(), z[0] * 1e3, z[1] * 1e3, self.height * 1e3
                )));
            }
            let overlaps = |[ox, oz]: &[[f64; 2]; 2]| {
                let clear = |a: [f64; 2], b: [f64; 2]| a[1] <= b[0] + 1e-9 || b[1] <= a[0] + 1e-9;
                !clear(x, *ox) && !clear(z, *oz)
            };
            if let Some(j) = self.holes.iter().position(overlaps) {
                return Err(invalid(format!("{} overlaps {}", label(), opening_label(j, wall.openings[j].name.as_deref()))));
            }
            self.holes.push([x, z]);
        }
        let [gross, net] = self.side_areas();
        if net <= 1e-9 * gross {
            return Err(invalid("the openings leave nothing of the wall"));
        }
        Ok(())
    }

    /// Closed mesh of the wall with its openings cut, in the wall's axes.
    pub(super) fn mesh(&self) -> (Vec<DVec3>, Vec<[u32; 3]>) {
        // The side of the wall as a grid of cells along the openings' edges, each cell wall or
        // hole. Lines x[0] and x[last] are the ends, which lean where a corner is mitred.
        let lines = |mut v: Vec<f64>| {
            v.sort_by(f64::total_cmp);
            v.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
            v
        };
        let zs = lines(self.holes.iter().flat_map(|h| h[1]).chain([0.0, self.height]).collect());
        let mut xs: Vec<[f64; 2]> = lines(self.holes.iter().flat_map(|h| h[0]).collect()).into_iter().map(|x| [x; 2]).collect();
        let same = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9;
        if xs.first().is_none_or(|&x| !same(x, self.start)) {
            xs.insert(0, self.start);
        }
        if xs.last().is_none_or(|&x| !same(x, self.end)) {
            xs.push(self.end);
        }
        let (nx, nz) = (xs.len() - 1, zs.len() - 1);
        // By the middle of the cell on the face where it is wide: beside a mitre the other face
        // may have no width at all.
        let solid = |i: usize, k: usize| {
            if i >= nx || k >= nz {
                return false;
            }
            let x = 0.25 * (xs[i][0] + xs[i][1] + xs[i + 1][0] + xs[i + 1][1]);
            let z = 0.5 * (zs[k] + zs[k + 1]);
            !self.holes.iter().any(|[hx, hz]| hx[0] < x && x < hx[1] && hz[0] < z && z < hz[1])
        };

        let mut index = vec![u32::MAX; 2 * (nx + 1) * (nz + 1)];
        let (mut vertices, mut faces) = (Vec::new(), Vec::new());
        // A vertex on `face` (0 right, 1 left) at line i, height k. Two lines that meet on a face
        // share their vertices there.
        let mut vertex = |face: usize, mut i: usize, k: usize| {
            while i > 0 && (xs[i][face] - xs[i - 1][face]).abs() < 1e-9 {
                i -= 1;
            }
            let slot = &mut index[2 * (i * (nz + 1) + k) + face];
            if *slot == u32::MAX {
                *slot = vertices.len() as u32;
                vertices.push(DVec3::new(xs[i][face], self.faces[face], zs[k]));
            }
            *slot
        };
        let mut quad = |corners: [(usize, usize, usize); 4]| {
            let [a, b, c, d] = corners.map(|(f, i, k)| vertex(f, i, k));
            for t in [[a, b, c], [a, c, d]] {
                if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] {
                    faces.push(t);
                }
            }
        };
        for i in 0..nx {
            for k in 0..nz {
                if !solid(i, k) {
                    continue;
                }
                quad([(0, i, k), (0, i + 1, k), (0, i + 1, k + 1), (0, i, k + 1)]);
                quad([(1, i, k), (1, i, k + 1), (1, i + 1, k + 1), (1, i + 1, k)]);
                if i == 0 || !solid(i - 1, k) {
                    quad([(0, i, k), (0, i, k + 1), (1, i, k + 1), (1, i, k)]);
                }
                if !solid(i + 1, k) {
                    quad([(0, i + 1, k), (1, i + 1, k), (1, i + 1, k + 1), (0, i + 1, k + 1)]);
                }
                if k == 0 || !solid(i, k - 1) {
                    quad([(0, i, k), (1, i, k), (1, i + 1, k), (0, i + 1, k)]);
                }
                if !solid(i, k + 1) {
                    quad([(0, i, k + 1), (0, i + 1, k + 1), (1, i + 1, k + 1), (1, i, k + 1)]);
                }
            }
        }
        (vertices, faces)
    }
}

/// A wall seen from above, in metres.
struct Plan {
    ends: [DVec2; 2],
    along: DVec2,
    left: DVec2,
    length: f64,
    faces: [f64; 2],
    /// Heights of foot and top.
    z: [f64; 2],
}

impl Plan {
    fn new(w: &Wall, unit_m: f64) -> Self {
        let ends = w.ends.map(|p| p.truncate() * unit_m);
        let [along, left] = w.axes().map(|a| a.truncate());
        let foot = 0.5 * (w.ends[0].z + w.ends[1].z) * unit_m;
        Self { ends, along, left, length: ends[0].distance(ends[1]), faces: w.faces_m(), z: [foot, foot + w.height * unit_m] }
    }

    fn thickness(&self) -> f64 {
        self.faces[1] - self.faces[0]
    }

    /// Direction away from end `e`, into the wall.
    fn away(&self, e: usize) -> DVec2 {
        if e == 0 { self.along } else { -self.along }
    }

    fn same_heights(&self, o: &Self) -> bool {
        (0..2).all(|i| (self.z[i] - o.z[i]).abs() <= SAME_M)
    }

    /// Where this wall's `face` meets the line of `other`'s `other_face`, as x along this wall.
    fn meets(&self, face: usize, other: &Self, other_face: usize) -> Option<f64> {
        let (p, q) = (self.ends[0] + self.left * self.faces[face], other.ends[0] + other.left * other.faces[other_face]);
        let across = self.along.perp_dot(other.along);
        (across.abs() > 1e-9).then(|| (q - p).perp_dot(other.along) / across)
    }
}

/// What happens at one wall's end where walls meet: x of the right and left face there.
struct EndCut {
    wall: usize,
    end: usize,
    x: [f64; 2],
}

/// Cuts that only make sense together, and the join they stand for.
struct Joint {
    cuts: Vec<EndCut>,
    join: WallJoin,
}

/// Two wall ends at one point: each face runs on to the face of the other wall it meets.
fn mitre(plans: &[Plan], a: (usize, usize), b: (usize, usize)) -> Option<Vec<EndCut>> {
    let reach = MAX_MITRE * plans[a.0].thickness().max(plans[b.0].thickness());
    let cut = |(w, e): (usize, usize), (o, oe): (usize, usize)| {
        let mut x = [0.0; 2];
        for (face, x) in x.iter_mut().enumerate() {
            // Looking away from the corner, one wall's left side turns toward the other's right.
            // A wall's own left face is on that left only at its start.
            let on_left = (face == 1) == (e == 0);
            let other_face = if oe == 0 { usize::from(!on_left) } else { usize::from(on_left) };
            *x = plans[w].meets(face, &plans[o], other_face)?;
            if (*x - e as f64 * plans[w].length).abs() > reach {
                return None;
            }
        }
        Some(EndCut { wall: w, end: e, x })
    };
    Some(vec![cut(a, b)?, cut(b, a)?])
}

/// A wall end stopped at the near face of the wall `through`.
fn butt(plans: &[Plan], (w, e): (usize, usize), through: usize) -> Option<EndCut> {
    let (s, t) = (&plans[w], &plans[through]);
    let toward = s.away(e).dot(t.left);
    if toward.abs() < MIN_JOIN_ANGLE_SIN {
        return None;
    }
    let near = usize::from(toward > 0.0);
    Some(EndCut { wall: w, end: e, x: [s.meets(0, t, near)?, s.meets(1, t, near)?] })
}

fn end_name(e: usize) -> JoinAt {
    if e == 0 { JoinAt::Start } else { JoinAt::End }
}

fn joints(plans: &[Plan]) -> Vec<Joint> {
    let ends: Vec<(usize, usize)> = (0..plans.len()).flat_map(|w| [(w, 0), (w, 1)]).collect();
    let at = |(w, e): (usize, usize)| plans[w].ends[e];
    let mut done = vec![false; ends.len()];
    let mut out = Vec::new();
    for i in 0..ends.len() {
        if done[i] {
            continue;
        }
        let first = ends[i];
        let p = at(first);
        let mut group = Vec::new();
        for (j, &end) in ends.iter().enumerate().skip(i) {
            if !done[j] && at(end).distance(p) <= SAME_M && plans[end.0].same_heights(&plans[first.0]) {
                done[j] = true;
                group.push(end);
            }
        }
        // A wall that runs on past this point, at least as high and low as the ones ending here.
        let through = plans.iter().enumerate().position(|(v, t)| {
            let d = p - t.ends[0];
            let (x, y) = (d.dot(t.along), d.dot(t.left));
            !group.iter().any(|g| g.0 == v)
                && x > SAME_M
                && x < t.length - SAME_M
                && y >= t.faces[0] - SAME_M
                && y <= t.faces[1] + SAME_M
                && t.z[0] <= plans[first.0].z[0] + SAME_M
                && t.z[1] >= plans[first.0].z[1] - SAME_M
        });
        let mut stop_at = |stem: (usize, usize), wall: usize, at: JoinAt| {
            if let Some(cut) = butt(plans, stem, wall) {
                out.push(Joint { cuts: vec![cut], join: WallJoin { walls: [stem.0, wall], at: [end_name(stem.1), at] } });
            }
        };
        if let Some(v) = through {
            group.iter().for_each(|&stem| stop_at(stem, v, JoinAt::Path));
            continue;
        }
        // Two ends in one line make a wall that runs on.
        let in_line = |a: (usize, usize), b: (usize, usize)| {
            let (da, db) = (plans[a.0].away(a.1), plans[b.0].away(b.1));
            da.dot(db) < 0.0 && da.perp_dot(db).abs() < 1e-3
        };
        let pair = (0..group.len())
            .flat_map(|b| (0..b).map(move |a| (a, b)))
            .find(|&(a, b)| in_line(group[a], group[b]));
        if let Some((a, b)) = pair {
            let (a, b) = (group[a], group[b]);
            let thicker = if plans[b.0].thickness() > plans[a.0].thickness() { b } else { a };
            for &stem in group.iter().filter(|&&g| g != a && g != b) {
                stop_at(stem, thicker.0, end_name(thicker.1));
            }
            out.push(Joint { cuts: Vec::new(), join: WallJoin { walls: [a.0, b.0], at: [end_name(a.1), end_name(b.1)] } });
        } else if let [a, b] = group[..]
            && a.0 != b.0
            && let Some(cuts) = mitre(plans, a, b)
        {
            out.push(Joint { cuts, join: WallJoin { walls: [a.0, b.0], at: [end_name(a.1), end_name(b.1)] } });
        }
    }
    out
}

impl Building {
    /// Every wall's solid with its corners and openings, and which walls join.
    pub fn wall_bodies(&self) -> Result<(Vec<WallBody>, Vec<WallJoin>)> {
        let named = |i: usize, e| part_error("wall", i, self.walls[i].name.as_deref(), e);
        for (i, w) in self.walls.iter().enumerate() {
            w.check(self.unit_m).map_err(|e| named(i, e))?;
        }
        let plans: Vec<Plan> = self.walls.iter().map(|w| Plan::new(w, self.unit_m)).collect();
        let mut joints = joints(&plans);
        let mut bodies = loop {
            let mut bodies: Vec<WallBody> = plans
                .iter()
                .map(|p| WallBody { faces: p.faces, start: [0.0; 2], end: [p.length; 2], height: p.z[1] - p.z[0], holes: Vec::new() })
                .collect();
            for cut in joints.iter().flat_map(|j| &j.cuts) {
                let b = &mut bodies[cut.wall];
                *(if cut.end == 0 { &mut b.start } else { &mut b.end }) = cut.x;
            }
            // A short wall between two thick ones can have nothing left between its corners:
            // leave its ends, and the ones they meet, square.
            let before = joints.len();
            joints.retain(|j| {
                j.cuts.iter().all(|c| (0..2).all(|f| bodies[c.wall].end[f] - bodies[c.wall].start[f] >= SAME_M))
            });
            if joints.len() == before {
                break bodies;
            }
        };
        for (i, (body, wall)) in bodies.iter_mut().zip(&self.walls).enumerate() {
            body.cut(wall, self.unit_m).map_err(|e| named(i, e))?;
        }
        Ok((bodies, joints.into_iter().map(|j| j.join).collect()))
    }

    /// Put an opening in the wall it stands on: `foot` is the middle of its bottom edge. Where
    /// walls meet it goes to one long enough for it. The opening's `at` and `sill` are worked out
    /// here. Gives back the opening in its wall.
    pub fn add_wall_opening(&mut self, foot: DVec3, mut opening: WallOpening) -> Result<&mut WallOpening> {
        let unit = self.unit_m;
        let mut best: Option<((bool, f64), usize, f64, f64)> = None;
        let half = opening.width_mm * 0.5e-3;
        let mut nearest = f64::INFINITY;
        for (i, w) in self.walls.iter().enumerate() {
            let p = Plan::new(w, unit);
            let d = foot.truncate() * unit - p.ends[0];
            let (x, y, z) = (d.dot(p.along), d.dot(p.left), foot.z * unit - p.z[0]);
            let out = |v: f64, lo: f64, hi: f64| (lo - v).max(v - hi).max(0.0);
            let off = out(y, p.faces[0], p.faces[1]);
            let away = DVec3::new(out(x, 0.0, p.length), off, out(z, 0.0, p.z[1] - p.z[0])).length();
            nearest = nearest.min(away);
            let fits = out(x, 0.0, p.length) <= SAME_M && off <= NEAR_WALL_M && z >= -SAME_M && z < p.z[1] - p.z[0];
            // Whether it sticks out past the wall's ends, then how far off the wall's middle it is.
            let sticks_out = x - half < -SAME_M || x + half > p.length + SAME_M;
            let rank = (sticks_out, (y - 0.5 * (p.faces[0] + p.faces[1])).abs());
            if fits && best.is_none_or(|(b, ..)| rank < b) {
                best = Some((rank, i, x / unit, z / unit));
            }
        }
        let Some((_, i, at, sill)) = best else {
            return Err(invalid(format!(
                "({:.3}, {:.3}, {:.3}) is on no wall (the nearest is {:.0} mm away); give the middle of the opening's bottom edge",
                foot.x, foot.y, foot.z, nearest * 1e3
            )));
        };
        (opening.at, opening.sill) = (at, sill);
        let openings = &mut self.walls[i].openings;
        openings.push(opening);
        Ok(openings.last_mut().expect("just added"))
    }
}

/// Bring points in a wall's axes (metres) to the building's units and place.
pub(super) fn place(wall: &Wall, points: &mut [DVec3], unit_m: f64) {
    let [along, left] = wall.axes();
    for v in points {
        *v = wall.ends[0] + (along * v.x + left * v.y + DVec3::Z * v.z) / unit_m;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::building::MaterialKind;

    fn wall(a: [f64; 3], b: [f64; 3], thickness_mm: f64) -> Wall {
        let material =
            Material { name: "Brick".into(), kind: MaterialKind::Brick, density_kg_m3: 1800.0, e_modulus_pa: None, yield_pa: None };
        Wall {
            ends: [a.into(), b.into()],
            height: 3.0,
            thickness_mm,
            side: WallSide::Center,
            openings: Vec::new(),
            material,
            load_bearing: true,
            external: false,
            name: None,
            key: format!("{a:?}{b:?}"),
        }
    }

    fn building(walls: Vec<Wall>) -> Building {
        Building { unit_m: 1.0, walls, ..Default::default() }
    }

    /// Walls around the rectangle 5 by 4, counter-clockwise.
    fn room(thickness_mm: f64, side: WallSide) -> Building {
        let p = [[0.0; 3], [5.0, 0.0, 0.0], [5.0, 4.0, 0.0], [0.0, 4.0, 0.0]];
        let mut b = building((0..4).map(|i| wall(p[i], p[(i + 1) % 4], thickness_mm)).collect());
        b.walls.iter_mut().for_each(|w| w.side = side);
        b
    }

    fn hole(width_mm: f64, height_mm: f64) -> WallOpening {
        WallOpening { at: 0.0, sill: 0.0, width_mm, height_mm, filling: None, name: None, key: "0".into() }
    }

    fn footprint(b: &Building) -> f64 {
        b.wall_bodies().unwrap().0.iter().map(|w| w.length() * w.thickness()).sum()
    }

    /// The mesh is closed and holds what the wall's areas say.
    fn check_mesh(b: &Building) {
        let mesh = b.to_mesh().unwrap();
        assert!(mesh.stats().is_watertight);
        let v = mesh.vertices();
        let volume: f64 = mesh.faces().iter().map(|&[a, b, c]| v[a as usize].dot(v[b as usize].cross(v[c as usize])) / 6.0).sum();
        let mass = b.mass_kg().unwrap();
        assert!((volume * b.unit_m.powi(3) * 1800.0 - mass).abs() < 1e-9 * mass, "{volume} for {mass} kg");
    }

    #[test]
    fn corners_are_mitred_on_either_side_of_the_line() {
        // The ring between two rectangles, with nothing missing or counted twice.
        for (side, inner, outer) in [(WallSide::Center, 0.1, 0.1), (WallSide::Left, 0.2, 0.0), (WallSide::Right, 0.0, 0.2)] {
            let b = room(200.0, side);
            let ring = (5.0 + 2.0 * outer) * (4.0 + 2.0 * outer) - (5.0 - 2.0 * inner) * (4.0 - 2.0 * inner);
            assert!((footprint(&b) - ring).abs() < 1e-12, "{side:?}");
            assert_eq!(b.wall_bodies().unwrap().1.len(), 4);
            check_mesh(&b);
        }
        // Whichever way each wall is drawn, and with unlike thicknesses.
        let mut b = room(200.0, WallSide::Center);
        b.walls[1].ends.reverse();
        b.walls[2].thickness_mm = 300.0;
        let ring = 5.2 * 4.25 - 4.8 * 3.75;
        assert!((footprint(&b) - ring).abs() < 1e-12);
        check_mesh(&b);
    }

    #[test]
    fn a_wall_that_ends_on_another_stops_at_its_face() {
        let through = wall([0.0; 3], [6.0, 0.0, 0.0], 300.0);
        let b = building(vec![through.clone(), wall([2.0, 4.0, 0.0], [2.0, 0.0, 0.0], 100.0)]);
        let (bodies, joins) = b.wall_bodies().unwrap();
        assert_eq!((bodies[0].length(), bodies[1].start, bodies[1].end), (6.0, [0.0; 2], [3.85; 2]));
        assert_eq!(joins, [WallJoin { walls: [1, 0], at: [JoinAt::End, JoinAt::Path] }]);
        // The same where the long wall is drawn as two, in any order.
        let halves = [wall([0.0; 3], [2.0, 0.0, 0.0], 300.0), wall([6.0, 0.0, 0.0], [2.0, 0.0, 0.0], 300.0)];
        let stem = wall([2.0, 4.0, 0.0], [2.0, 0.0, 0.0], 100.0);
        let bodies = building(vec![stem.clone(), halves[0].clone(), halves[1].clone()]).wall_bodies().unwrap().0;
        assert_eq!([bodies[0].length(), bodies[1].length(), bodies[2].length()], [3.85, 2.0, 4.0]);
        // A low wall can't stop a high one, nor a wall on the next storey one below.
        let mut low = through;
        low.height = 1.0;
        assert_eq!(building(vec![low, stem]).wall_bodies().unwrap().0[1].length(), 4.0);
    }

    #[test]
    fn walls_too_short_for_their_corners_keep_square_ends() {
        // A 100 mm jog between walls half a metre thick, turning back the same way.
        let b = building(vec![
            wall([0.0; 3], [3.0, 0.0, 0.0], 500.0),
            wall([3.0, 0.0, 0.0], [3.0, 0.1, 0.0], 500.0),
            wall([3.0, 0.1, 0.0], [0.0, 0.1, 0.0], 500.0),
        ]);
        let bodies = b.wall_bodies().unwrap().0;
        assert_eq!((bodies[1].start, bodies[1].end), ([0.0; 2], [0.1; 2]));
        check_mesh(&b);
    }

    #[test]
    fn openings_are_cut_where_their_points_are() {
        let mut b = room(200.0, WallSide::Center);
        b.unit_m = 0.001;
        for w in &mut b.walls {
            w.ends = w.ends.map(|p| p * 1000.0);
            w.height = 3000.0;
        }
        let gross = b.mass_kg().unwrap();
        // A door on the floor, a window right into the inner corner, and a slot up to the top.
        b.add_wall_opening(DVec3::new(2000.0, 0.0, 0.0), hole(900.0, 2100.0)).unwrap();
        b.add_wall_opening(DVec3::new(5100.0, 600.0, 900.0), hole(1000.0, 1200.0)).unwrap();
        b.add_wall_opening(DVec3::new(2000.0, 4000.0, 2000.0), hole(500.0, 1000.0)).unwrap();
        assert_eq!(b.walls.iter().map(|w| w.openings.len()).collect::<Vec<_>>(), [1, 1, 1, 0]);
        assert_eq!((b.walls[1].openings[0].at, b.walls[1].openings[0].sill), (600.0, 900.0));
        let holes = (0.9 * 2.1 + 1.0 * 1.2 + 0.5 * 1.0) * 0.2 * 1800.0;
        assert!((gross - b.mass_kg().unwrap() - holes).abs() < 1e-9);
        check_mesh(&b);
        // Two windows that share an edge, and one over the whole height.
        b.add_wall_opening(DVec3::new(3500.0, 0.0, 900.0), hole(600.0, 1200.0)).unwrap();
        b.add_wall_opening(DVec3::new(4100.0, 0.0, 900.0), hole(600.0, 1200.0)).unwrap();
        b.add_wall_opening(DVec3::new(0.0, 2000.0, 0.0), hole(1000.0, 3000.0)).unwrap();
        check_mesh(&b);
    }

    #[test]
    fn openings_that_do_not_fit_are_refused() {
        let add = |at: [f64; 3], o: WallOpening| {
            let mut b = room(200.0, WallSide::Center);
            b.add_wall_opening([2.0, 0.0, 0.0].into(), hole(900.0, 2100.0)).unwrap();
            b.add_wall_opening(at.into(), o)?;
            b.wall_bodies().map(|_| ())
        };
        for (at, o, says) in [
            ([2.0, 1.0, 0.0], hole(900.0, 2100.0), "is on no wall (the nearest is 900 mm away)"),
            ([2.8, 0.0, 0.0], hole(900.0, 2100.0), "wall 0: opening 1 overlaps opening 0"),
            ([4.5, 0.0, 0.0], hole(900.0, 2100.0), "past the part between its corners (100 to 4900 mm)"),
            ([4.0, 0.0, 1.0], hole(900.0, 2100.0), "1000 to 3100 mm above the wall's foot, but the wall is 3000 mm high"),
            ([4.0, 0.0, 1.0], hole(0.0, 2100.0), "at least 1 mm"),
        ] {
            let err = add(at, o).unwrap_err().to_string();
            assert!(err.contains(says), "{err}");
        }
        let mut b = building(vec![wall([0.0; 3], [1.0, 0.0, 0.0], 100.0)]);
        b.add_wall_opening([0.5, 0.0, 0.0].into(), hole(1000.0, 3000.0)).unwrap();
        assert!(b.wall_bodies().unwrap_err().to_string().contains("leave nothing"));
        let sloping = building(vec![wall([0.0; 3], [1.0, 0.0, 0.5], 100.0)]);
        assert!(sloping.to_mesh().unwrap_err().to_string().contains("level line"));
    }
}
