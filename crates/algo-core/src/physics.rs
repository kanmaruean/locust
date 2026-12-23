//! Particle physics for form-finding.
//!
//! Geometry becomes particles (end points and vertices merged within a tolerance) joined by
//! goals. Every iteration each goal proposes how its particles should move to satisfy it, with
//! a weight; each particle moves by the weighted average of its proposals, plus a share of its
//! previous move (momentum), in the projection scheme of Kangaroo 2 (Piker). Anchored
//! directions never move. The solver stops once particles have stopped moving for several
//! iterations in a row.
//!
//! Goals:
//! - **Spring**: keeps two particles at a rest length, with a strength. A cable (tension only)
//!   acts only while it is longer than its rest length. Springs that join the same two particles
//!   (a curve along a mesh edge, two meshes sharing a seam) merge into one.
//! - **Straighten**: pulls three consecutive particles of a curve into line, which gives a
//!   curve bending stiffness (bending-active forms, elastic gridshells).
//! - **Angle**: turns the two segments at a curve joint toward a target angle (or the joint's
//!   starting angle), keeping the joint's centre of mass where it is.
//! - **Planar**: pulls the points of a panel (an outline, or a quad of a mesh) onto their
//!   best-fit plane, for flat panels.
//! - **Pressure**: a force on every mesh face along its normal, proportional to its area, that
//!   inflates a closed mesh or bulges an anchored open one.
//! - **Volume**: keeps a closed mesh at a target volume (a factor of its starting volume).
//! - **Collision**: keeps particles at least twice a radius apart (except those a spring joins
//!   directly).
//! - **Obstacle**: keeps particles outside closed meshes, at a clearance from their surface.
//! - **Load**: a constant force on a particle. A load of size `f` balances a spring of strength
//!   `k` stretched by `2 f / k` model units. Stretch is a length in model units, so the shape
//!   depends on the model's scale: drawn 1000 times larger (e.g. in mm instead of m), loads must
//!   be 1000 times larger (or strengths 1000 times smaller) for the same shape. Pressure is a
//!   force per area and scales the same way.
//! - **Anchor**: restrains a particle along chosen global axes.
//! - **Pull**: holds a particle at a place of its own, away from where the model has it. Rest
//!   lengths, angles and volumes still come from the model, so the rest of the shape follows.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::hash::{BuildHasherDefault, Hasher};

use glam::{DQuat, DVec3};

use crate::collision::Obstacle;
use crate::error::{CoreError, Result};
use crate::fea::NodeIndex;
use crate::geometry::Mesh;

/// Largest number of particles accepted.
pub const MAX_PARTICLES: usize = 200_000;
/// Largest number of solver iterations accepted.
pub const MAX_ITERATIONS: usize = 1_000_000;
/// Default work budget, in iterations x (goals + particles): about 2 seconds on one core in a
/// release build (measured at roughly 250 million per second).
pub const DEFAULT_WORK_BUDGET: u64 = 500_000_000;
/// Iterations in a row with no particle moving more than the tolerance before the solver stops.
pub const CALM_ITERATIONS: usize = 10;
/// Coordinates may be at most this many times the merge tolerance.
const MAX_COORDINATE_OVER_TOLERANCE: f64 = 1e12;

fn invalid(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Goal settings for the segments (and bending) of one curve or one mesh.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeGoals {
    /// Rest length as a factor of the starting length: 1 keeps lengths, 0 pulls every segment
    /// towards zero length (a tension net that minimises length).
    pub rest_length_factor: f64,
    /// Spring strength (weight of the length goal), > 0.
    pub strength: f64,
    /// Act only in tension (a cable that goes slack when shorter than its rest length).
    pub tension_only: bool,
    /// Weight of the straighten (bending) goal at each interior point; 0 turns it off.
    /// Ignored for meshes.
    pub bending_strength: f64,
    /// Weight of the angle goal at each interior point; 0 turns it off. Ignored for meshes.
    pub angle_strength: f64,
    /// Target angle at each interior point between its two segments, in radians in `[0, pi]`
    /// (pi is straight); `None` keeps each joint's starting angle. Ignored for meshes.
    pub angle: Option<f64>,
}

impl EdgeGoals {
    /// Springs only: no bending or angle goals.
    pub fn springs(rest_length_factor: f64, strength: f64, tension_only: bool) -> Self {
        Self { rest_length_factor, strength, tension_only, bending_strength: 0.0, angle_strength: 0.0, angle: None }
    }
}

/// Goals on the shape of one mesh, besides its edge springs. All off by default.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MeshGoals {
    /// Force per unit area on every face along its normal: outward for a closed mesh (positive
    /// inflates), along the faces' winding (right-hand rule) for an open one.
    pub pressure: f64,
    /// Target volume as a factor of the starting volume, for a closed mesh; 0 turns it off.
    pub volume_factor: f64,
    /// Weight of the volume goal.
    pub volume_strength: f64,
    /// Weight of the planar goal on each quad (two triangles whose shared edge is the longest
    /// edge of both); 0 turns it off.
    pub planar_quad_strength: f64,
}

/// One input curve, as its points.
#[derive(Debug, Clone)]
pub struct FormCurve {
    pub points: Vec<DVec3>,
    pub closed: bool,
    pub goals: EdgeGoals,
}

/// One input mesh, as vertices and triangles; each unique edge becomes a spring.
#[derive(Debug, Clone)]
pub struct FormMesh {
    pub vertices: Vec<DVec3>,
    pub faces: Vec<[u32; 3]>,
    pub goals: EdgeGoals,
    pub shape: MeshGoals,
}

/// Input to [`form_find`].
#[derive(Debug, Clone)]
pub struct FormFindInput {
    pub curves: Vec<FormCurve>,
    pub meshes: Vec<FormMesh>,
    /// Anchor points with fixed global axes `[x, y, z]`; each must sit on a particle.
    pub anchors: Vec<(DVec3, [bool; 3])>,
    /// Particles held somewhere else: each particle that starts at the first point is held at
    /// the second along all axes, whether or not it is also an anchor.
    pub pulls: Vec<(DVec3, DVec3)>,
    /// Particle positions to begin from in place of the model's, in the order of
    /// [`FormFindResult::start_points`]. Goals are still measured on the model, and anchors
    /// still hold particles where the model has them.
    pub start_from: Option<Vec<DVec3>>,
    /// Constant force applied to every particle that a goal uses.
    pub uniform_load: DVec3,
    /// Extra point loads, each on a particle.
    pub point_loads: Vec<(DVec3, DVec3)>,
    /// Panels to keep flat: each outline's points (each on a particle, 4 or more distinct).
    pub planar_faces: Vec<Vec<DVec3>>,
    /// Weight of the planar goal on `planar_faces`.
    pub planar_strength: f64,
    /// Particles keep at least twice this apart (except those a spring joins directly); 0
    /// turns particle collisions off.
    pub collision_radius: f64,
    /// Weight of the collision and obstacle goals.
    pub collision_strength: f64,
    /// Closed meshes the particles must stay outside of.
    pub obstacles: Vec<Mesh>,
    /// Distance particles keep from obstacle surfaces.
    pub obstacle_clearance: f64,
    /// Distance within which points count as one particle.
    pub merge_tolerance: f64,
    /// Stop when no particle moves more than this distance for several iterations in a row.
    pub converge_tolerance: f64,
    pub max_iterations: usize,
    /// Share of the previous move kept each iteration, in `[0, 1)`.
    pub momentum: f64,
    /// Most work allowed, in iterations x (goals + particles); checked before solving against
    /// `max_iterations`. Use [`DEFAULT_WORK_BUDGET`], less what earlier runs used.
    pub work_budget: u64,
}

/// A spring between two particles, after merging.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Spring {
    pub a: usize,
    pub b: usize,
    pub rest_length: f64,
    pub strength: f64,
    pub tension_only: bool,
}

#[derive(Debug, Clone, Copy)]
struct Straighten {
    a: usize,
    b: usize,
    c: usize,
    strength: f64,
}

#[derive(Debug, Clone, Copy)]
struct Angle {
    a: usize,
    b: usize,
    c: usize,
    target: f64,
    strength: f64,
}

#[derive(Debug, Clone)]
struct Planar {
    points: Vec<usize>,
    strength: f64,
}

/// Pressure and volume goals of one mesh, on particle indices.
#[derive(Debug, Clone)]
struct MeshShape {
    faces: Vec<[usize; 3]>,
    particles: Vec<usize>,
    closed: bool,
    /// +1 or -1: turns face winding outward for a closed mesh; +1 for an open one.
    sign: f64,
    pressure: f64,
    /// Signed target volume and strength.
    volume: Option<(f64, f64)>,
}

/// Result of [`form_find`].
#[derive(Debug, Clone)]
pub struct FormFindResult {
    /// Final particle positions.
    pub particles: Vec<DVec3>,
    /// Where the model has each particle: the points anchors, loads and pulls are found by.
    pub start_points: Vec<DVec3>,
    /// Particle index of each input curve point, per curve.
    pub curve_particles: Vec<Vec<usize>>,
    /// Particle index of each input mesh vertex, per mesh.
    pub mesh_particles: Vec<Vec<usize>>,
    /// Springs the solver used (coincident springs merged).
    pub springs: Vec<Spring>,
    /// Every distinct particle pair joined by a spring, once, in first-seen order (curve
    /// segments, then mesh edges).
    pub edges: Vec<[usize; 2]>,
    /// Largest distance of a panel's points from their best-fit plane, per planar panel
    /// (`planar_faces` first, then mesh quads in mesh and face order).
    pub planarity: Vec<f64>,
    /// Volume enclosed by each mesh, or 0 for an open one.
    pub volumes: Vec<f64>,
    pub iterations: usize,
    pub converged: bool,
    /// Largest particle move in the last iteration.
    pub max_move: f64,
    /// Work done, in iterations x (goals + particles), plus collision checks.
    pub work: u64,
}

impl FormFindResult {
    /// Current length of an edge.
    pub fn edge_length(&self, e: &[usize; 2]) -> f64 {
        self.particles[e[0]].distance(self.particles[e[1]])
    }
}

fn check_goals(g: &EdgeGoals, what: &str) -> Result<()> {
    if !(g.rest_length_factor.is_finite() && g.rest_length_factor >= 0.0) {
        return Err(invalid(format!(
            "{what}: rest_length_factor must be >= 0, got {}",
            g.rest_length_factor
        )));
    }
    if !(g.strength.is_finite() && g.strength > 0.0) {
        return Err(invalid(format!("{what}: strength must be > 0, got {}", g.strength)));
    }
    if !(g.bending_strength.is_finite() && g.bending_strength >= 0.0) {
        return Err(invalid(format!(
            "{what}: bending_strength must be >= 0, got {}",
            g.bending_strength
        )));
    }
    if !(g.angle_strength.is_finite() && g.angle_strength >= 0.0) {
        return Err(invalid(format!("{what}: angle_strength must be >= 0, got {}", g.angle_strength)));
    }
    if let Some(a) = g.angle
        && !(a.is_finite() && (0.0..=std::f64::consts::PI).contains(&a))
    {
        return Err(invalid(format!("{what}: angle must be between 0 and 180 degrees, got {}", a.to_degrees())));
    }
    Ok(())
}

fn check_weight(w: f64, what: &str) -> Result<()> {
    if w.is_finite() && w >= 0.0 {
        Ok(())
    } else {
        Err(invalid(format!("{what} must be >= 0, got {w}")))
    }
}

/// Centroid and unit normal of the least-squares plane through `points` (the eigenvector of
/// the smallest eigenvalue of their covariance, by Jacobi rotations). The normal is zero when
/// the points all coincide.
fn best_fit_plane(points: impl Iterator<Item = DVec3> + Clone) -> (DVec3, DVec3) {
    let (sum, count) = points.clone().fold((DVec3::ZERO, 0usize), |(s, n), p| (s + p, n + 1));
    let c = sum / count.max(1) as f64;
    let mut m = [[0.0f64; 3]; 3];
    for p in points {
        let d = (p - c).to_array();
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += d[i] * d[j];
            }
        }
    }
    if m[0][0] + m[1][1] + m[2][2] <= 0.0 {
        return (c, DVec3::ZERO);
    }
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..32 {
        let off = m[0][1].abs() + m[0][2].abs() + m[1][2].abs();
        let scale = m[0][0].abs() + m[1][1].abs() + m[2][2].abs();
        if off <= 1e-30 * scale {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if m[p][q] == 0.0 {
                continue;
            }
            let theta = (m[q][q] - m[p][p]) / (2.0 * m[p][q]);
            let t = if theta == 0.0 { 1.0 } else { theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt()) };
            let cs = 1.0 / (t * t + 1.0).sqrt();
            let sn = t * cs;
            for row in &mut m {
                let (mp, mq) = (row[p], row[q]);
                row[p] = cs * mp - sn * mq;
                row[q] = sn * mp + cs * mq;
            }
            let (rp, rq) = (m[p], m[q]);
            for k in 0..3 {
                m[p][k] = cs * rp[k] - sn * rq[k];
                m[q][k] = sn * rp[k] + cs * rq[k];
            }
            for row in &mut v {
                let (vp, vq) = (row[p], row[q]);
                row[p] = cs * vp - sn * vq;
                row[q] = sn * vp + cs * vq;
            }
        }
    }
    let k = (0..3).min_by(|&a, &b| m[a][a].total_cmp(&m[b][b])).unwrap();
    (c, DVec3::new(v[0][k], v[1][k], v[2][k]).normalize_or_zero())
}

/// Largest distance of `points` from their best-fit plane.
fn plane_deviation(points: impl Iterator<Item = DVec3> + Clone) -> f64 {
    let (c, n) = best_fit_plane(points.clone());
    points.map(|p| (p - c).dot(n).abs()).fold(0.0, f64::max)
}

/// Mean of the faces' corners (a corner counted once per face), or the origin for no faces.
/// Volumes are measured from here: from the origin, a mesh at survey coordinates (~1e6) makes
/// products of ~1e18 whose small sum cancels away in double precision.
fn corner_centre(faces: &[[usize; 3]], pos: &[DVec3]) -> DVec3 {
    if faces.is_empty() {
        return DVec3::ZERO;
    }
    faces.iter().flatten().map(|&i| pos[i]).sum::<DVec3>() / (3 * faces.len()) as f64
}

/// Signed volume enclosed by triangles over particle positions (measured from the corners'
/// centre, which gives the same volume for a closed mesh without the far-origin rounding).
fn signed_volume(faces: &[[usize; 3]], pos: &[DVec3]) -> f64 {
    let c = corner_centre(faces, pos);
    faces.iter().map(|f| (pos[f[0]] - c).dot((pos[f[1]] - c).cross(pos[f[2]] - c))).sum::<f64>() / 6.0
}

/// True if every directed edge appears once and its reverse once (closed, consistently
/// oriented).
fn closed_and_oriented(faces: &[[usize; 3]]) -> bool {
    let mut directed: HashMap<(usize, usize), usize> = HashMap::new();
    for f in faces {
        for k in 0..3 {
            *directed.entry((f[k], f[(k + 1) % 3])).or_default() += 1;
        }
    }
    !faces.is_empty() && directed.iter().all(|(&(a, b), &n)| n == 1 && directed.get(&(b, a)) == Some(&1))
}

/// Pair triangles into quads: two faces whose shared edge is the longest edge of both (a quad
/// split along its diagonal). Faces are greedily paired in order; each quad lists its corners
/// around the outline.
fn mesh_quads(faces: &[[usize; 3]], pos: &[DVec3]) -> Vec<[usize; 4]> {
    let longest = |f: &[usize; 3]| {
        let mut best = (f64::MIN, (0, 0), 0);
        for k in 0..3 {
            let (a, b) = (f[k], f[(k + 1) % 3]);
            let l = pos[a].distance_squared(pos[b]);
            if l > best.0 {
                best = (l, (a.min(b), a.max(b)), f[(k + 2) % 3]);
            }
        }
        (best.1, best.2)
    };
    let mut by_edge: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (fi, f) in faces.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (f[k], f[(k + 1) % 3]);
            by_edge.entry((a.min(b), a.max(b))).or_default().push(fi);
        }
    }
    let mut paired = vec![false; faces.len()];
    let mut quads = Vec::new();
    for fi in 0..faces.len() {
        if paired[fi] {
            continue;
        }
        let (edge, apex) = longest(&faces[fi]);
        let users = &by_edge[&edge];
        if users.len() != 2 {
            continue;
        }
        let gi = if users[0] == fi { users[1] } else { users[0] };
        if paired[gi] {
            continue;
        }
        let (g_edge, g_apex) = longest(&faces[gi]);
        if g_edge != edge || g_apex == apex {
            continue;
        }
        paired[fi] = true;
        paired[gi] = true;
        quads.push([apex, edge.0, g_apex, edge.1]);
    }
    quads
}

fn finite(p: DVec3, what: &str) -> Result<()> {
    if p.is_finite() {
        Ok(())
    } else {
        Err(invalid(format!("{what} has a non-finite coordinate")))
    }
}

/// Reject a merge tolerance so small next to the coordinates that the spatial hash breaks down.
pub(crate) fn check_tolerance_scale<'a>(points: impl Iterator<Item = &'a DVec3>, tol: f64) -> Result<()> {
    let largest = points.map(|p| p.abs().max_element()).fold(0.0, f64::max);
    if largest / tol > MAX_COORDINATE_OVER_TOLERANCE {
        return Err(invalid(format!(
            "tolerance {tol} is too small for coordinates up to {largest}; use at least {:e}",
            largest / MAX_COORDINATE_OVER_TOLERANCE
        )));
    }
    Ok(())
}

/// Error when two distinct points of one segment or face merged into one particle.
fn check_not_merged(ids: (usize, usize), pts: (DVec3, DVec3), what: impl Fn() -> String, tol: f64) -> Result<()> {
    if ids.0 == ids.1 && pts.0 != pts.1 {
        return Err(invalid(format!(
            "{} are {:e} apart, within the merge tolerance {tol}, so they merged; lower tolerance",
            what(),
            pts.0.distance(pts.1)
        )));
    }
    Ok(())
}

/// Points on the open boundary of a set of meshes, with vertices closer than `tolerance` welded
/// into one point across all the meshes. An edge counts as boundary when exactly one face, of
/// any of the meshes, uses it, so a seam shared by two meshes is not boundary. Each point is
/// listed once, in first-seen order (mesh order, then vertex order).
pub fn mesh_boundary_points(meshes: &[&crate::geometry::Mesh], tolerance: f64) -> Result<Vec<DVec3>> {
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Err(invalid(format!("tolerance must be > 0, got {tolerance}")));
    }
    check_tolerance_scale(meshes.iter().flat_map(|m| m.vertices()), tolerance)?;
    let mut index = NodeIndex::new(tolerance);
    let mut edge_use: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for m in meshes {
        let ids: Vec<usize> = m.vertices().iter().map(|&p| index.insert(p)).collect();
        for f in m.faces() {
            for k in 0..3 {
                let (a, b) = (ids[f[k] as usize], ids[f[(k + 1) % 3] as usize]);
                if a != b {
                    *edge_use.entry((a.min(b), a.max(b))).or_default() += 1;
                }
            }
        }
    }
    let mut on_boundary = vec![false; index.nodes.len()];
    for ((a, b), n) in edge_use {
        if n == 1 {
            on_boundary[a] = true;
            on_boundary[b] = true;
        }
    }
    Ok(index.nodes.iter().zip(on_boundary).filter(|(_, b)| *b).map(|(&p, _)| p).collect())
}

/// Fast hash for integer grid cells (FxHash's multiply-rotate); cells come from particle
/// positions, not from untrusted keys, so a fast hash is fine.
#[derive(Default)]
struct CellHasher(u64);

impl Hasher for CellHasher {
    fn write(&mut self, bytes: &[u8]) {
        for chunk in bytes.chunks(8) {
            let mut word = [0u8; 8];
            word[..chunk.len()].copy_from_slice(chunk);
            self.write_u64(u64::from_le_bytes(word));
        }
    }
    fn write_u64(&mut self, i: u64) {
        self.0 = (self.0.rotate_left(5) ^ i).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
    fn write_i64(&mut self, i: i64) {
        self.write_u64(i as u64);
    }
    fn finish(&self) -> u64 {
        self.0
    }
}

/// Union-find root with path halving.
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

/// Relax a network of springs, bending goals, loads and anchors to equilibrium.
pub fn form_find(input: &FormFindInput) -> Result<FormFindResult> {
    let tol = input.merge_tolerance;
    if !(tol.is_finite() && tol > 0.0) {
        return Err(invalid(format!("tolerance must be > 0, got {tol}")));
    }
    if !(input.converge_tolerance.is_finite() && input.converge_tolerance > 0.0) {
        return Err(invalid(format!(
            "converge_tolerance must be > 0, got {}",
            input.converge_tolerance
        )));
    }
    if !(input.momentum.is_finite() && (0.0..1.0).contains(&input.momentum)) {
        return Err(invalid(format!("momentum must be in [0, 1), got {}", input.momentum)));
    }
    if input.max_iterations == 0 || input.max_iterations > MAX_ITERATIONS {
        return Err(invalid(format!(
            "max_iterations must be between 1 and {MAX_ITERATIONS}, got {}",
            input.max_iterations
        )));
    }
    finite(input.uniform_load, "load")?;
    for (ci, c) in input.curves.iter().enumerate() {
        check_goals(&c.goals, &format!("curve {ci}"))?;
        for &p in &c.points {
            finite(p, &format!("curve {ci}"))?;
        }
    }
    for (mi, m) in input.meshes.iter().enumerate() {
        check_goals(&m.goals, &format!("mesh {mi}"))?;
        for &p in &m.vertices {
            finite(p, &format!("mesh {mi}"))?;
        }
        let g = &m.shape;
        if !g.pressure.is_finite() {
            return Err(invalid(format!("mesh {mi}: pressure must be finite, got {}", g.pressure)));
        }
        check_weight(g.volume_factor, &format!("mesh {mi}: volume_factor"))?;
        check_weight(g.volume_strength, &format!("mesh {mi}: volume_strength"))?;
        check_weight(g.planar_quad_strength, &format!("mesh {mi}: planar strength"))?;
        if g.volume_factor > 0.0 && g.volume_strength == 0.0 {
            return Err(invalid(format!("mesh {mi}: volume_strength must be > 0 to reach a target volume")));
        }
    }
    check_weight(input.planar_strength, "planar_strength")?;
    if !input.planar_faces.is_empty() && input.planar_strength == 0.0 {
        return Err(invalid("planar_strength must be > 0 to keep planar_faces flat"));
    }
    check_weight(input.collision_radius, "collision_radius")?;
    check_weight(input.collision_strength, "collision_strength")?;
    check_weight(input.obstacle_clearance, "obstacle_clearance")?;
    if input.collision_radius > 0.0 && input.collision_radius < tol {
        return Err(invalid(format!(
            "collision_radius {} is below the merge tolerance {tol}; use 0 to turn collisions off or at least {tol}",
            input.collision_radius
        )));
    }
    let colliding = input.collision_radius > 0.0 || !input.obstacles.is_empty();
    if colliding && input.collision_strength == 0.0 {
        return Err(invalid("collision_strength must be > 0 for collisions or obstacles"));
    }
    let particle_count: usize = input.curves.iter().map(|c| c.points.len()).sum::<usize>()
        + input.meshes.iter().map(|m| m.vertices.len()).sum::<usize>();
    if particle_count > MAX_PARTICLES {
        return Err(invalid(format!("{particle_count} points exceed the limit of {MAX_PARTICLES} particles")));
    }
    check_tolerance_scale(
        input
            .curves
            .iter()
            .flat_map(|c| &c.points)
            .chain(input.meshes.iter().flat_map(|m| &m.vertices)),
        tol,
    )?;

    // Particles.
    let mut index = NodeIndex::new(tol);
    let curve_particles: Vec<Vec<usize>> = input
        .curves
        .iter()
        .map(|c| c.points.iter().map(|&p| index.insert(p)).collect())
        .collect();
    let mesh_particles: Vec<Vec<usize>> = input
        .meshes
        .iter()
        .map(|m| m.vertices.iter().map(|&p| index.insert(p)).collect())
        .collect();
    let start = index.nodes.clone();
    let n = start.len();
    if n == 0 {
        return Err(invalid("form_find needs curves or a mesh"));
    }
    if let Some(from) = &input.start_from {
        if from.len() != n {
            return Err(invalid(format!("start_from has {} points, but the model has {n} particles", from.len())));
        }
        for &p in from {
            finite(p, "start_from")?;
        }
    }

    // Springs: one per distinct particle pair, coincident springs of the same kind merged.
    let mut springs: Vec<Spring> = Vec::new();
    let mut edges: Vec<[usize; 2]> = Vec::new();
    let mut by_pair: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    let mut add_spring = |a: usize, b: usize, g: &EdgeGoals| {
        let key = (a.min(b), a.max(b));
        let rest = start[a].distance(start[b]) * g.rest_length_factor;
        let slots = by_pair.entry(key).or_default();
        if slots.is_empty() {
            edges.push([key.0, key.1]);
        }
        if let Some(&si) = slots.iter().find(|&&si| springs[si].tension_only == g.tension_only) {
            let s = &mut springs[si];
            let total = s.strength + g.strength;
            s.rest_length = (s.rest_length * s.strength + rest * g.strength) / total;
            s.strength = total;
        } else {
            slots.push(springs.len());
            springs.push(Spring { a: key.0, b: key.1, rest_length: rest, strength: g.strength, tension_only: g.tension_only });
        }
    };
    let mut straightens = Vec::new();
    let mut angles: Vec<Angle> = Vec::new();
    for (ci, (c, ids)) in input.curves.iter().zip(&curve_particles).enumerate() {
        let m = ids.len();
        let seg_count = if c.closed && m > 2 { m } else { m.saturating_sub(1) };
        for i in 0..seg_count {
            let j = (i + 1) % m;
            check_not_merged((ids[i], ids[j]), (c.points[i], c.points[j]), || format!("curve {ci} points {i} and {j}"), tol)?;
        }
        // The curve's particles with repeats (repeated points, a closing point equal to the
        // first) removed, so springs and bending see each joint once.
        let mut clean: Vec<usize> = Vec::with_capacity(m);
        for &id in ids {
            if clean.last() != Some(&id) {
                clean.push(id);
            }
        }
        let mut closed = c.closed;
        if clean.len() > 1 && clean.first() == clean.last() {
            clean.pop();
            closed = true;
        }
        let k = clean.len();
        if k < 2 {
            continue;
        }
        let closed = closed && k > 2;
        let segs = if closed { k } else { k - 1 };
        for i in 0..segs {
            add_spring(clean[i], clean[(i + 1) % k], &c.goals);
        }
        if c.goals.bending_strength > 0.0 && k >= 3 {
            let (first, last) = if closed { (0, k) } else { (1, k - 1) };
            for i in first..last {
                straightens.push(Straighten {
                    a: clean[(i + k - 1) % k],
                    b: clean[i],
                    c: clean[(i + 1) % k],
                    strength: c.goals.bending_strength,
                });
            }
        }
        if c.goals.angle_strength > 0.0 && k >= 3 {
            let (first, last) = if closed { (0, k) } else { (1, k - 1) };
            for i in first..last {
                let (a, b, cc) = (clean[(i + k - 1) % k], clean[i], clean[(i + 1) % k]);
                let target = c.goals.angle.unwrap_or_else(|| (start[a] - start[b]).angle_between(start[cc] - start[b]));
                angles.push(Angle { a, b, c: cc, target, strength: c.goals.angle_strength });
            }
        }
    }
    for (mi, (mesh, ids)) in input.meshes.iter().zip(&mesh_particles).enumerate() {
        let mut mesh_edges = std::collections::BTreeSet::new();
        for (fi, f) in mesh.faces.iter().enumerate() {
            for e in 0..3 {
                let (i, j) = (f[e] as usize, f[(e + 1) % 3] as usize);
                if i >= ids.len() || j >= ids.len() {
                    return Err(invalid(format!("mesh {mi} has a face index out of range")));
                }
                check_not_merged(
                    (ids[i], ids[j]),
                    (mesh.vertices[i], mesh.vertices[j]),
                    || format!("mesh {mi} face {fi} vertices {i} and {j}"),
                    tol,
                )?;
                let (a, b) = (ids[i], ids[j]);
                if a != b {
                    mesh_edges.insert((a.min(b), a.max(b)));
                }
            }
        }
        for (a, b) in mesh_edges {
            add_spring(a, b, &mesh.goals);
        }
    }
    if springs.is_empty() {
        return Err(invalid("form_find has no segments with length; nothing to relax"));
    }

    // Planar panels: outlines first, then mesh quads.
    let mut planars: Vec<Planar> = Vec::new();
    for (k, outline) in input.planar_faces.iter().enumerate() {
        let mut points: Vec<usize> = Vec::with_capacity(outline.len());
        for (i, &p) in outline.iter().enumerate() {
            finite(p, &format!("planar face {k}"))?;
            let id = index.find(p).ok_or_else(|| {
                invalid(format!(
                    "planar face {k} point {i} at ({:.4}, {:.4}, {:.4}) is not on any curve point or mesh vertex (tolerance {tol})",
                    p.x, p.y, p.z
                ))
            })?;
            if !points.contains(&id) {
                points.push(id);
            }
        }
        if points.len() < 4 {
            return Err(invalid(format!(
                "planar face {k} has {} distinct points; a panel needs at least 4 (3 points are always flat)",
                points.len()
            )));
        }
        planars.push(Planar { points, strength: input.planar_strength });
    }
    // Mesh faces on particles, without faces that merged into a line or a point.
    let particle_faces: Vec<Vec<[usize; 3]>> = input
        .meshes
        .iter()
        .zip(&mesh_particles)
        .map(|(m, ids)| {
            m.faces
                .iter()
                .map(|f| f.map(|i| ids[i as usize]))
                .filter(|f| f[0] != f[1] && f[1] != f[2] && f[2] != f[0])
                .collect()
        })
        .collect();
    let mut shapes: Vec<MeshShape> = Vec::new();
    let mut mesh_closed = Vec::with_capacity(input.meshes.len());
    for (mi, (mesh, faces)) in input.meshes.iter().zip(&particle_faces).enumerate() {
        let closed = closed_and_oriented(faces);
        mesh_closed.push(closed);
        let g = &mesh.shape;
        if g.planar_quad_strength > 0.0 {
            let quads = mesh_quads(faces, &start);
            if quads.is_empty() {
                return Err(invalid(format!(
                    "mesh {mi} has no quads to keep flat (pairs of triangles whose shared edge is the longest edge of both, as a quad split along its diagonal)"
                )));
            }
            planars.extend(quads.iter().map(|q| Planar { points: q.to_vec(), strength: g.planar_quad_strength }));
        }
        if g.pressure == 0.0 && g.volume_factor == 0.0 {
            continue;
        }
        let v0 = signed_volume(faces, &start);
        if g.volume_factor > 0.0 && !(closed && v0 != 0.0) {
            return Err(invalid(format!(
                "mesh {mi}: a target volume needs a closed mesh with consistently oriented faces (every edge shared by exactly two faces, in opposite directions) that encloses a volume"
            )));
        }
        let mut particles: Vec<usize> = faces.iter().flatten().copied().collect();
        particles.sort_unstable();
        particles.dedup();
        shapes.push(MeshShape {
            faces: faces.clone(),
            particles,
            closed,
            sign: if closed && v0 < 0.0 { -1.0 } else { 1.0 },
            pressure: g.pressure,
            volume: (g.volume_factor > 0.0).then_some((v0 * g.volume_factor, g.volume_strength)),
        });
        if closed && g.pressure != 0.0 && v0 == 0.0 {
            return Err(invalid(format!("mesh {mi} is closed but encloses no volume, so pressure has no outward side")));
        }
    }
    let obstacles: Vec<Obstacle> = input
        .obstacles
        .iter()
        .enumerate()
        .map(|(k, m)| {
            check_tolerance_scale(m.vertices().iter(), tol)?;
            Obstacle::new(m.vertices(), m.faces(), tol, &format!("obstacle {k}"))
        })
        .collect::<Result<_>>()?;
    let planar_points: usize = planars.iter().map(|g| g.points.len()).sum();
    let shape_faces: usize = shapes.iter().map(|g| g.faces.len() + g.particles.len()).sum();
    let collision_checks = if input.collision_radius > 0.0 { n } else { 0 } + obstacles.len() * n;
    let per_iteration = (springs.len()
        + straightens.len()
        + angles.len()
        + planar_points
        + shape_faces
        + collision_checks
        + 2 * n) as u64;
    let worst = per_iteration.saturating_mul(input.max_iterations as u64);
    if worst > input.work_budget {
        return Err(invalid(format!(
            "max_iterations x (goals + particles) = {} x {per_iteration} exceeds the remaining work budget ({}, shared by all branches); lower max_iterations or use a coarser model",
            input.max_iterations, input.work_budget
        )));
    }

    // Particles some goal uses; others stay put and take no load.
    let mut used = vec![false; n];
    let mut parent: Vec<usize> = (0..n).collect();
    let join = |parent: &mut Vec<usize>, a: usize, b: usize| {
        let (ra, rb) = (root(parent, a), root(parent, b));
        if ra != rb {
            parent[ra.max(rb)] = ra.min(rb);
        }
    };
    for s in &springs {
        used[s.a] = true;
        used[s.b] = true;
        join(&mut parent, s.a, s.b);
    }
    for g in &straightens {
        join(&mut parent, g.a, g.b);
        join(&mut parent, g.b, g.c);
    }
    for g in &angles {
        join(&mut parent, g.a, g.b);
        join(&mut parent, g.b, g.c);
    }
    for g in &planars {
        for w in g.points.windows(2) {
            join(&mut parent, w[0], w[1]);
        }
    }
    for g in &shapes {
        for w in g.particles.windows(2) {
            join(&mut parent, w[0], w[1]);
        }
    }

    // Anchors and loads.
    let mut fixed = vec![[false; 3]; n];
    for (k, &(p, axes)) in input.anchors.iter().enumerate() {
        finite(p, "anchor")?;
        let i = index.find(p).ok_or_else(|| {
            invalid(format!(
                "anchor {k} at ({:.4}, {:.4}, {:.4}) is not on any curve point or mesh vertex (tolerance {tol})",
                p.x, p.y, p.z
            ))
        })?;
        for a in 0..3 {
            fixed[i][a] |= axes[a];
        }
    }
    let mut pulled: BTreeMap<usize, DVec3> = BTreeMap::new();
    for (k, &(p, target)) in input.pulls.iter().enumerate() {
        finite(p, "pull point")?;
        finite(target, "pull target")?;
        let i = index.find(p).ok_or_else(|| {
            invalid(format!(
                "pull point {k} at ({:.4}, {:.4}, {:.4}) is not on any curve point or mesh vertex (tolerance {tol})",
                p.x, p.y, p.z
            ))
        })?;
        if pulled.insert(i, target).is_some_and(|other| other != target) {
            return Err(invalid(format!(
                "pull point {k} at ({:.4}, {:.4}, {:.4}) is pulled to two different places",
                p.x, p.y, p.z
            )));
        }
        fixed[i] = [true; 3];
    }
    let mut load: Vec<DVec3> =
        used.iter().map(|&u| if u { input.uniform_load } else { DVec3::ZERO }).collect();
    for (k, &(p, f)) in input.point_loads.iter().enumerate() {
        finite(p, "load point")?;
        finite(f, "point load")?;
        let i = index.find(p).ok_or_else(|| {
            invalid(format!(
                "load point {k} at ({:.4}, {:.4}, {:.4}) is not on any curve point or mesh vertex (tolerance {tol})",
                p.x, p.y, p.z
            ))
        })?;
        if !used[i] && f != DVec3::ZERO {
            return Err(invalid(format!("load point {k} is on a point that no segment or edge uses")));
        }
        load[i] += f;
    }
    // Pressure on an open mesh pushes it like a load (on a closed mesh it sums to zero).
    let pressure_force = |g: &MeshShape, pos: &[DVec3], out: &mut [DVec3]| {
        for f in &g.faces {
            let push = (pos[f[1]] - pos[f[0]]).cross(pos[f[2]] - pos[f[0]]) * (g.sign * g.pressure / 6.0);
            for &i in f {
                out[i] += push;
            }
        }
    };
    let mut open_pressure = vec![DVec3::ZERO; n];
    for g in &shapes {
        if !g.closed && g.pressure != 0.0 {
            pressure_force(g, &start, &mut open_pressure);
        }
    }
    // Every connected part must be anchored along each axis its loads act on, or the loads
    // would carry it away. Obstacles can carry loads too, so with obstacles this is not checked.
    let mut loaded_axes: BTreeMap<usize, ([bool; 3], [bool; 3], usize, usize)> = BTreeMap::new();
    for i in 0..n {
        if !used[i] {
            continue;
        }
        let r = root(&mut parent, i);
        let entry = loaded_axes.entry(r).or_insert(([false; 3], [false; 3], 0, i));
        entry.2 += 1;
        for a in 0..3 {
            entry.0[a] |= load[i][a] != 0.0 || open_pressure[i][a].abs() > 1e-12 * open_pressure[i].length();
            entry.1[a] |= fixed[i][a];
        }
    }
    for (loaded, anchored, count, first) in loaded_axes.values().filter(|_| obstacles.is_empty()) {
        for a in 0..3 {
            if loaded[a] && !anchored[a] {
                let p = start[*first];
                return Err(invalid(format!(
                    "a part of the network ({count} points, including ({:.4}, {:.4}, {:.4})) is loaded along {} but nothing anchors it along {}, so the load would carry it away; add an anchor on that part fixed in {}",
                    p.x,
                    p.y,
                    p.z,
                    ["x", "y", "z"][a],
                    ["x", "y", "z"][a],
                    ["x", "y", "z"][a],
                )));
            }
        }
    }
    let any_load = load.iter().any(|f| *f != DVec3::ZERO);
    let mut pressured = vec![false; n];
    for g in shapes.iter().filter(|g| g.pressure != 0.0) {
        for &i in &g.particles {
            pressured[i] = true;
        }
    }
    let any_pressure = pressured.iter().any(|&p| p);
    // Pairs a spring joins directly never collide.
    let joined: HashSet<(usize, usize)> = edges.iter().map(|e| (e[0], e[1])).collect();
    let radius = input.collision_radius;
    let cell_size = 2.0 * radius;
    let cell_of = |p: DVec3| {
        let s = p / cell_size;
        [s.x.floor() as i64, s.y.floor() as i64, s.z.floor() as i64]
    };
    let mut grid: HashMap<[i64; 3], Vec<usize>, BuildHasherDefault<CellHasher>> = HashMap::default();
    let mut gradient = vec![DVec3::ZERO; n];
    let mut force = vec![DVec3::ZERO; n];
    let mut work: u64 = 0;
    let mut contact = vec![false; n];
    let mut obstacle_slack = vec![0.0f64; obstacles.len() * n];
    let mut damped = vec![false; n];
    for g in &angles {
        damped[g.a] = true;
        damped[g.b] = true;
        damped[g.c] = true;
    }
    for &i in planars.iter().flat_map(|g| &g.points).chain(shapes.iter().flat_map(|g| &g.particles)) {
        damped[i] = true;
    }

    // Solve.
    let mut pos = start.clone();
    if let Some(from) = &input.start_from {
        for i in 0..n {
            for a in 0..3 {
                if !fixed[i][a] {
                    pos[i][a] = from[i][a];
                }
            }
        }
    }
    for (&i, &target) in &pulled {
        pos[i] = target;
    }
    let mut vel = vec![DVec3::ZERO; n];
    let mut move_sum = vec![DVec3::ZERO; n];
    let mut weight_sum = vec![0.0f64; n];
    let mut iterations = 0;
    let mut max_move = f64::INFINITY;
    let mut calm = 0;
    let mut converged = false;
    while iterations < input.max_iterations {
        iterations += 1;
        move_sum.iter_mut().for_each(|m| *m = DVec3::ZERO);
        weight_sum.iter_mut().for_each(|w| *w = 0.0);
        for s in &springs {
            let d = pos[s.b] - pos[s.a];
            let len = d.length();
            if s.tension_only && len <= s.rest_length {
                continue;
            }
            let half = if len > 1e-300 { d * (0.5 * (len - s.rest_length) / len) } else { DVec3::ZERO };
            move_sum[s.a] += half * s.strength;
            move_sum[s.b] -= half * s.strength;
            weight_sum[s.a] += s.strength;
            weight_sum[s.b] += s.strength;
        }
        for g in &straightens {
            let d = (pos[g.a] + pos[g.c]) * 0.5 - pos[g.b];
            move_sum[g.b] += d * (2.0 / 3.0 * g.strength);
            move_sum[g.a] -= d * (1.0 / 3.0 * g.strength);
            move_sum[g.c] -= d * (1.0 / 3.0 * g.strength);
            weight_sum[g.a] += g.strength;
            weight_sum[g.b] += g.strength;
            weight_sum[g.c] += g.strength;
        }
        for g in &angles {
            let (a, b, c) = (pos[g.a], pos[g.b], pos[g.c]);
            let (u, v) = (a - b, c - b);
            let (lu, lv) = (u.length(), v.length());
            if lu > 1e-300 && lv > 1e-300 {
                let delta = g.target - u.angle_between(v);
                if delta != 0.0 {
                    let cross = u.cross(v);
                    let axis = if cross.length() > 1e-12 * lu * lv {
                        cross.normalize()
                    } else {
                        // Straight or folded back: bend in any plane through the segments.
                        (u / lu).any_orthonormal_vector()
                    };
                    let na = b + DQuat::from_axis_angle(axis, -0.5 * delta) * u;
                    let nc = b + DQuat::from_axis_angle(axis, 0.5 * delta) * v;
                    // Keep the joint's centre of mass where it is.
                    let shift = (a + c - na - nc) / 3.0;
                    move_sum[g.a] += (na + shift - a) * g.strength;
                    move_sum[g.b] += shift * g.strength;
                    move_sum[g.c] += (nc + shift - c) * g.strength;
                }
            }
            weight_sum[g.a] += g.strength;
            weight_sum[g.b] += g.strength;
            weight_sum[g.c] += g.strength;
        }
        for g in &planars {
            let (c, normal) = best_fit_plane(g.points.iter().map(|&i| pos[i]));
            for &i in &g.points {
                move_sum[i] -= normal * ((pos[i] - c).dot(normal) * g.strength);
                weight_sum[i] += g.strength;
            }
        }
        for g in &shapes {
            if let Some((target, strength)) = g.volume {
                // Relative to the mesh's own centre, so it stays exact far from the origin;
                // the gradient of a closed mesh's volume does not depend on the point used.
                let c = corner_centre(&g.faces, &pos);
                let mut volume = 0.0;
                for f in &g.faces {
                    let (p0, p1, p2) = (pos[f[0]] - c, pos[f[1]] - c, pos[f[2]] - c);
                    volume += p0.dot(p1.cross(p2));
                    gradient[f[0]] += p1.cross(p2);
                    gradient[f[1]] += p2.cross(p0);
                    gradient[f[2]] += p0.cross(p1);
                }
                volume /= 6.0;
                let norm: f64 = g.particles.iter().map(|&i| (gradient[i] / 6.0).length_squared()).sum();
                let lambda = if norm > 0.0 { (target - volume) / norm } else { 0.0 };
                for &i in &g.particles {
                    move_sum[i] += gradient[i] / 6.0 * (lambda * strength);
                    weight_sum[i] += strength;
                    gradient[i] = DVec3::ZERO;
                }
            }
        }
        if any_pressure {
            for g in shapes.iter().filter(|g| g.pressure != 0.0) {
                pressure_force(g, &pos, &mut force);
            }
            for i in 0..n {
                if pressured[i] {
                    move_sum[i] += force[i];
                    weight_sum[i] += 1.0;
                    force[i] = DVec3::ZERO;
                }
            }
        }
        if radius > 0.0 {
            grid.clear();
            for (i, &p) in pos.iter().enumerate() {
                grid.entry(cell_of(p)).or_default().push(i);
            }
            let reach = 2.0 * radius;
            for i in 0..n {
                let c = cell_of(pos[i]);
                for dx in -1..=1i64 {
                    for dy in -1..=1i64 {
                        for dz in -1..=1i64 {
                            let key = [c[0].saturating_add(dx), c[1].saturating_add(dy), c[2].saturating_add(dz)];
                            let Some(list) = grid.get(&key) else { continue };
                            for &j in list {
                                if j <= i {
                                    continue;
                                }
                                work += 1;
                                let d = pos[j] - pos[i];
                                let len = d.length();
                                if len >= reach || len <= 0.0 || joined.contains(&(i, j)) {
                                    continue;
                                }
                                let push = d * (0.5 * (reach - len) / len);
                                contact[i] = true;
                                contact[j] = true;
                                move_sum[i] -= push * input.collision_strength;
                                move_sum[j] += push * input.collision_strength;
                                weight_sum[i] += input.collision_strength;
                                weight_sum[j] += input.collision_strength;
                            }
                        }
                    }
                }
            }
        }
        for (k, o) in obstacles.iter().enumerate() {
            for i in 0..n {
                // A particle known to be farther out than it has moved since needs no check.
                let slack = &mut obstacle_slack[k * n + i];
                if *slack > 0.0 {
                    continue;
                }
                let (target, w, free) = o.push_out(pos[i], input.obstacle_clearance);
                *slack = free;
                work += w.saturating_sub(1);
                if let Some(t) = target {
                    contact[i] = true;
                    move_sum[i] += (t - pos[i]) * input.collision_strength;
                    weight_sum[i] += input.collision_strength;
                }
            }
        }
        if any_load {
            for i in 0..n {
                if load[i] != DVec3::ZERO {
                    move_sum[i] += load[i];
                    weight_sum[i] += 1.0;
                }
            }
        }
        max_move = 0.0;
        let mut max_step = 0.0f64;
        for i in 0..n {
            let mut step = if weight_sum[i] > 0.0 { move_sum[i] / weight_sum[i] } else { DVec3::ZERO };
            for a in 0..3 {
                if fixed[i][a] {
                    step[a] = 0.0;
                }
            }
            // Particles of the stiffer goals (angles, panels, pressure, volume) drop their
            // momentum when the goals turn them back, and particles in contact drop it entirely,
            // so they settle instead of swinging (or passing through each other).
            let mut v = if contact[i] {
                step
            } else if damped[i] && vel[i].dot(step) < 0.0 {
                let s2 = step.length_squared();
                let kept = if s2 > 0.0 { vel[i] - step * (vel[i].dot(step) / s2) } else { vel[i] };
                kept * input.momentum + step
            } else {
                vel[i] * input.momentum + step
            };
            contact[i] = false;
            for a in 0..3 {
                if fixed[i][a] {
                    v[a] = 0.0;
                }
            }
            if !v.is_finite() {
                return Err(invalid(
                    "the solver diverged (a non-finite position); lower momentum or the load/strength ratio",
                ));
            }
            vel[i] = v;
            pos[i] += v;
            if !obstacles.is_empty() {
                let moved = v.length();
                for k in 0..obstacles.len() {
                    obstacle_slack[k * n + i] -= moved;
                }
            }
            max_move = max_move.max(v.length());
            max_step = max_step.max(step.length());
        }
        work = work.saturating_add(per_iteration);
        if work > input.work_budget {
            return Err(invalid(format!(
                "collision checks used up the remaining work budget ({}, shared by all branches) after {iterations} iterations; use a smaller collision_radius, a coarser model or a lower max_iterations",
                input.work_budget
            )));
        }
        if max_move < input.converge_tolerance && max_step < input.converge_tolerance {
            calm += 1;
            if calm >= CALM_ITERATIONS {
                converged = true;
                break;
            }
        } else {
            calm = 0;
        }
    }

    let planarity = planars.iter().map(|g| plane_deviation(g.points.iter().map(|&i| pos[i]))).collect();
    let volumes = particle_faces
        .iter()
        .zip(&mesh_closed)
        .map(|(f, &closed)| if closed { signed_volume(f, &pos).abs() } else { 0.0 })
        .collect();
    Ok(FormFindResult {
        particles: pos,
        start_points: start,
        curve_particles,
        mesh_particles,
        springs,
        edges,
        planarity,
        volumes,
        iterations,
        converged,
        max_move,
        work,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn goals(rest: f64, strength: f64) -> EdgeGoals {
        EdgeGoals::springs(rest, strength, false)
    }

    fn base(curves: Vec<FormCurve>) -> FormFindInput {
        FormFindInput {
            curves,
            meshes: Vec::new(),
            anchors: Vec::new(),
            pulls: Vec::new(),
            start_from: None,
            uniform_load: DVec3::ZERO,
            point_loads: Vec::new(),
            planar_faces: Vec::new(),
            planar_strength: 1000.0,
            collision_radius: 0.0,
            collision_strength: 1000.0,
            obstacles: Vec::new(),
            obstacle_clearance: 0.0,
            merge_tolerance: 1e-6,
            converge_tolerance: 1e-12,
            max_iterations: 200_000,
            momentum: 0.9,
            work_budget: DEFAULT_WORK_BUDGET,
        }
    }

    #[test]
    fn spring_and_load_balance_at_the_documented_stretch() {
        // A vertical spring of rest length 1 and strength 10, anchored at the top, with a unit
        // load pulling the bottom down: equilibrium stretch is 2 / k = 0.2.
        let mut input = base(vec![FormCurve {
            points: vec![DVec3::new(0.0, 0.0, 0.0), DVec3::new(0.0, 0.0, -1.0)],
            closed: false,
            goals: goals(1.0, 10.0),
        }]);
        input.anchors = vec![(DVec3::ZERO, [true; 3])];
        input.point_loads = vec![(DVec3::new(0.0, 0.0, -1.0), DVec3::new(0.0, 0.0, -1.0))];
        let r = form_find(&input).unwrap();
        assert!(r.converged);
        assert!((r.particles[1].z + 1.2).abs() < 1e-8, "{:?}", r.particles[1]);
        assert_eq!(r.particles[0], DVec3::ZERO);
    }

    #[test]
    fn hanging_chain_sags_symmetrically() {
        let pts: Vec<DVec3> = (0..=10).map(|i| DVec3::new(i as f64, 0.0, 0.0)).collect();
        let mut input = base(vec![FormCurve { points: pts, closed: false, goals: goals(1.0, 100.0) }]);
        input.anchors = vec![(DVec3::ZERO, [true; 3]), (DVec3::new(10.0, 0.0, 0.0), [true; 3])];
        input.uniform_load = DVec3::new(0.0, 0.0, -1.0);
        let r = form_find(&input).unwrap();
        assert!(r.converged, "{} iterations, move {}", r.iterations, r.max_move);
        let z: Vec<f64> = r.particles.iter().map(|p| p.z).collect();
        assert!(z[5] < -1.0, "midpoint should sag well below the supports: {z:?}");
        for i in 0..=10 {
            assert!((z[i] - z[10 - i]).abs() < 1e-6);
            assert!(r.particles[i].y.abs() < 1e-12);
        }
        // Lowest at the middle, and every interior point below the chord.
        assert!(z.iter().all(|&v| v >= z[5] - 1e-9));
    }

    /// A line of points on the x axis, joined by springs with a rest length factor.
    fn row(x: &[f64], rest: f64) -> FormFindInput {
        base(vec![FormCurve {
            points: x.iter().map(|&x| DVec3::new(x, 0.0, 0.0)).collect(),
            closed: false,
            goals: goals(rest, 10.0),
        }])
    }

    fn assert_at(got: DVec3, want: [f64; 3]) {
        assert!(got.distance(DVec3::from_array(want)) < 1e-8, "{got:?} is not at {want:?}");
    }

    #[test]
    fn a_pulled_anchor_takes_its_end_of_the_net_along() {
        // Equal springs that pull to zero length share the line between the two ends evenly.
        let mut input = row(&[0.0, 1.0, 2.0, 3.0, 4.0], 0.0);
        input.anchors = vec![(DVec3::ZERO, [true; 3]), (DVec3::new(4.0, 0.0, 0.0), [true; 3])];
        input.pulls = vec![(DVec3::new(4.0, 0.0, 0.0), DVec3::new(4.0, 2.0, 4.0))];
        let r = form_find(&input).unwrap();
        assert!(r.converged);
        for i in 0..5 {
            let t = i as f64;
            assert_at(r.particles[i], [t, t / 2.0, t]);
            assert_eq!(r.start_points[i], DVec3::new(t, 0.0, 0.0), "the model stays as it was");
        }
        assert_eq!(r.particles[4], DVec3::new(4.0, 2.0, 4.0));
    }

    #[test]
    fn a_pulled_free_point_stretches_springs_measured_on_the_model() {
        // Springs of rest length 1 and 2, pulled from 3 to 6 long: equal strengths stretch
        // equally, 1.5 each, so the point between them ends at 1 + 1.5.
        let mut input = row(&[0.0, 1.0, 3.0], 1.0);
        input.anchors = vec![(DVec3::ZERO, [true; 3])];
        input.pulls = vec![(DVec3::new(3.0, 0.0, 0.0), DVec3::new(6.0, 0.0, 0.0))];
        let r = form_find(&input).unwrap();
        assert!(r.converged);
        assert_at(r.particles[1], [2.5, 0.0, 0.0]);
        assert_at(r.particles[2], [6.0, 0.0, 0.0]);
    }

    #[test]
    fn a_pull_carries_loads_as_an_anchor_does() {
        // A spring 1 long of strength 10 under a unit load stretches by 2 / 10 and hangs straight
        // down from where its other end is pulled to.
        let mut input = row(&[0.0, 1.0], 1.0);
        input.point_loads = vec![(DVec3::X, DVec3::NEG_Z)];
        assert!(form_find(&input).unwrap_err().to_string().contains("nothing anchors it along z"));
        input.pulls = vec![(DVec3::ZERO, DVec3::new(2.0, 0.0, 5.0))];
        let r = form_find(&input).unwrap();
        assert!(r.converged);
        assert_at(r.particles[1], [2.0, 0.0, 5.0 - 1.2]);
    }

    #[test]
    fn pulls_that_make_no_sense_are_reported() {
        let error = |pulls: &[(DVec3, DVec3)]| {
            let mut input = row(&[0.0, 1.0], 1.0);
            input.pulls = pulls.to_vec();
            form_find(&input).map(|_| ()).unwrap_err().to_string()
        };
        let off = error(&[(DVec3::ZERO, DVec3::Y), (DVec3::new(0.5, 0.0, 0.0), DVec3::Y)]);
        assert!(off.contains("pull point 1 at (0.5000, 0.0000, 0.0000) is not on any curve point"), "{off}");
        let twice = error(&[(DVec3::X, DVec3::Y), (DVec3::X, DVec3::Z)]);
        assert!(twice.contains("two different places"), "{twice}");
        assert!(error(&[(DVec3::X, DVec3::splat(f64::NAN))]).contains("non-finite"));
        // Saying the same thing twice is no contradiction.
        let mut input = row(&[0.0, 1.0], 1.0);
        input.pulls = vec![(DVec3::X, DVec3::Y); 2];
        assert_eq!(form_find(&input).unwrap().particles[1], DVec3::Y);
    }

    #[test]
    fn starting_from_another_shape_reaches_the_same_equilibrium() {
        // Two springs that pull to zero length hold a loaded point at the middle of their ends,
        // moved by load / strength: the only shape in balance, wherever the run begins.
        let mut input = row(&[0.0, 1.0, 2.0], 0.0);
        input.anchors = vec![(DVec3::ZERO, [true; 3]), (DVec3::new(2.0, 0.0, 0.0), [true; 3])];
        input.point_loads = vec![(DVec3::X, DVec3::NEG_Z)];
        let full = form_find(&input).unwrap();
        // The anchors stay on the model even when the shape begun from has them elsewhere.
        input.start_from = Some(vec![DVec3::splat(9.0), DVec3::new(5.0, -3.0, 7.0), DVec3::splat(-9.0)]);
        let moved = form_find(&input).unwrap();
        for r in [&full, &moved] {
            assert!(r.converged);
            assert_at(r.particles[0], [0.0, 0.0, 0.0]);
            assert_at(r.particles[1], [1.0, 0.0, -0.1]);
            assert_at(r.particles[2], [2.0, 0.0, 0.0]);
            assert_eq!(r.start_points[1], DVec3::X);
        }
        // Begun from the answer, there is nothing left to do.
        input.start_from = Some(full.particles.clone());
        let again = form_find(&input).unwrap();
        assert!(again.converged && again.iterations < full.iterations / 2, "{} of {}", again.iterations, full.iterations);

        input.start_from = Some(vec![DVec3::ZERO; 2]);
        let wrong = form_find(&input).unwrap_err().to_string();
        assert!(wrong.contains("start_from has 2 points, but the model has 3 particles"), "{wrong}");
        input.start_from = Some(vec![DVec3::splat(f64::INFINITY); 3]);
        assert!(form_find(&input).is_err());
    }

    #[test]
    fn cables_go_slack_and_bending_straightens() {
        // A zig-zag with bending only (springs keep length) straightens out between free ends.
        let pts = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.5, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(3.0, 0.5, 0.0),
        ];
        let mut g = goals(1.0, 1.0);
        g.bending_strength = 1.0;
        let input = base(vec![FormCurve { points: pts, closed: false, goals: g }]);
        let r = form_find(&input).unwrap();
        let p = &r.particles;
        let dir = (p[3] - p[0]).normalize();
        for q in p {
            let off = (*q - p[0]) - dir * (*q - p[0]).dot(dir);
            assert!(off.length() < 1e-4, "{p:?}");
        }

        // A cable shorter than its rest length stays put.
        let mut slack = goals(2.0, 1.0);
        slack.tension_only = true;
        let input = base(vec![FormCurve {
            points: vec![DVec3::ZERO, DVec3::X],
            closed: false,
            goals: slack,
        }]);
        let r = form_find(&input).unwrap();
        assert_eq!(r.particles[1], DVec3::X);
        assert_eq!(r.iterations, CALM_ITERATIONS);
    }

    #[test]
    fn misplaced_anchors_and_unanchored_loads_are_reported() {
        let curve = FormCurve { points: vec![DVec3::ZERO, DVec3::X], closed: false, goals: goals(1.0, 1.0) };
        let mut input = base(vec![curve]);
        input.anchors = vec![(DVec3::new(5.0, 0.0, 0.0), [true; 3])];
        assert!(form_find(&input).unwrap_err().to_string().contains("anchor 0"));
        input.anchors.clear();
        input.uniform_load = DVec3::new(0.0, 0.0, -1.0);
        assert!(form_find(&input).unwrap_err().to_string().contains("anchor"));
    }

    #[test]
    fn a_loaded_part_without_its_own_anchor_is_reported() {
        // Two separate chains: the first is anchored, the second is not, so the load would
        // carry the second one away even though an anchor exists elsewhere.
        let a = FormCurve { points: vec![DVec3::ZERO, DVec3::X], closed: false, goals: goals(1.0, 1.0) };
        let b = FormCurve {
            points: vec![DVec3::new(0.0, 5.0, 0.0), DVec3::new(1.0, 5.0, 0.0)],
            closed: false,
            goals: goals(1.0, 1.0),
        };
        let mut input = base(vec![a, b]);
        input.anchors = vec![(DVec3::ZERO, [true; 3])];
        input.uniform_load = DVec3::new(0.0, 0.0, -1.0);
        let err = form_find(&input).unwrap_err().to_string();
        assert!(err.contains("(0.0000, 5.0000, 0.0000)") && err.contains("along z"), "{err}");
        // A part anchored only in z, loaded in x, is reported too.
        input.curves.truncate(1);
        input.anchors = vec![(DVec3::ZERO, [false, false, true])];
        input.uniform_load = DVec3::new(1.0, 0.0, -1.0);
        assert!(form_find(&input).unwrap_err().to_string().contains("along x"));
        // A loose point that no goal uses takes no uniform load, and a point load on it is an error.
        let mut input = base(vec![
            FormCurve { points: vec![DVec3::ZERO, DVec3::X], closed: false, goals: goals(1.0, 1.0) },
            FormCurve { points: vec![DVec3::new(0.0, 3.0, 0.0)], closed: false, goals: goals(1.0, 1.0) },
        ]);
        input.anchors = vec![(DVec3::ZERO, [true; 3]), (DVec3::X, [true; 3])];
        input.uniform_load = DVec3::new(0.0, 0.0, -1.0);
        let r = form_find(&input).unwrap();
        assert_eq!(r.particles[2], DVec3::new(0.0, 3.0, 0.0));
        input.point_loads = vec![(DVec3::new(0.0, 3.0, 0.0), DVec3::Z)];
        assert!(form_find(&input).unwrap_err().to_string().contains("load point 0"));
    }

    #[test]
    fn coincident_springs_merge_and_edges_are_listed_once() {
        // A curve along a mesh edge, and the same curve twice: one edge, one spring per kind.
        let mesh = FormMesh {
            vertices: vec![DVec3::ZERO, DVec3::X, DVec3::Y],
            faces: vec![[0, 1, 2]],
            goals: goals(1.0, 30.0),
            shape: MeshGoals::default(),
        };
        let line = FormCurve { points: vec![DVec3::ZERO, DVec3::X], closed: false, goals: goals(0.5, 10.0) };
        let mut input = base(vec![line.clone(), line]);
        input.meshes = vec![mesh];
        input.anchors = vec![(DVec3::ZERO, [true; 3]), (DVec3::Y, [true; 3])];
        let r = form_find(&input).unwrap();
        assert_eq!(r.edges, vec![[0, 1], [0, 2], [1, 2]]);
        assert_eq!(r.springs.len(), 3);
        let s = r.springs.iter().find(|s| (s.a, s.b) == (0, 1)).unwrap();
        assert!((s.strength - 50.0).abs() < 1e-12);
        // Rest length is the strength-weighted mean: (10 x 0.5 + 10 x 0.5 + 30 x 1) / 50 = 0.8.
        assert!((s.rest_length - 0.8).abs() < 1e-12);
        // A cable and a strut on the same pair stay separate springs but one edge.
        let mut cable = goals(1.0, 10.0);
        cable.tension_only = true;
        let input = base(vec![
            FormCurve { points: vec![DVec3::ZERO, DVec3::X], closed: false, goals: goals(1.0, 10.0) },
            FormCurve { points: vec![DVec3::ZERO, DVec3::X], closed: false, goals: cable },
        ]);
        let r = form_find(&input).unwrap();
        assert_eq!((r.edges.len(), r.springs.len()), (1, 2));
    }

    #[test]
    fn repeated_points_are_cleaned_and_merges_inside_a_segment_are_errors() {
        // A closed square drawn with its first point repeated at the end, and a doubled corner:
        // four springs and four bending goals, not degenerate ones.
        let pts = vec![DVec3::ZERO, DVec3::X, DVec3::X, DVec3::new(1.0, 1.0, 0.0), DVec3::Y, DVec3::ZERO];
        let mut g = goals(1.0, 1.0);
        g.bending_strength = 1.0;
        let r = form_find(&base(vec![FormCurve { points: pts, closed: false, goals: g }])).unwrap();
        assert_eq!(r.springs.len(), 4);
        assert!(r.springs.iter().all(|s| (s.rest_length - 1.0).abs() < 1e-12));
        // Two distinct points of one segment closer than the tolerance merge: that is an error.
        let mut input = base(vec![FormCurve {
            points: vec![DVec3::ZERO, DVec3::new(1e-7, 0.0, 0.0), DVec3::X],
            closed: false,
            goals: goals(1.0, 1.0),
        }]);
        let err = form_find(&input).unwrap_err().to_string();
        assert!(err.contains("curve 0 points 0 and 1") && err.contains("lower tolerance"), "{err}");
        input.merge_tolerance = 1e-9;
        assert!(form_find(&input).is_ok());
        // A tolerance tiny next to the coordinates is refused.
        input.curves[0].points[2] = DVec3::new(1e6, 0.0, 0.0);
        input.merge_tolerance = 1e-9;
        assert!(form_find(&input).unwrap_err().to_string().contains("too small"));
    }

    #[test]
    fn the_work_budget_bounds_a_run_and_reports_its_use() {
        let mut input = base(vec![FormCurve { points: vec![DVec3::ZERO, DVec3::X], closed: false, goals: goals(1.0, 1.0) }]);
        input.max_iterations = 100;
        // One spring and two particles: 1 + 2 x 2 = 5 per iteration.
        input.work_budget = 499;
        assert!(form_find(&input).unwrap_err().to_string().contains("work budget"));
        input.work_budget = 500;
        let r = form_find(&input).unwrap();
        assert_eq!(r.work, 5 * r.iterations as u64);
    }

    #[test]
    fn boundary_points_weld_across_meshes() {
        // Two unit squares sharing an edge, as separate meshes with duplicate seam vertices:
        // the seam is interior, so all 6 corner points are boundary but listed once each, and
        // the welded 2 x 1 strip has no interior point.
        let left = crate::geometry::Mesh::plane(DVec3::new(0.5, 0.5, 0.0), 1.0, 1.0, 1, 1).unwrap();
        let right = crate::geometry::Mesh::plane(DVec3::new(1.5, 0.5, 0.0), 1.0, 1.0, 1, 1).unwrap();
        let pts = mesh_boundary_points(&[&left, &right], 1e-6).unwrap();
        assert_eq!(pts.len(), 6);
        // A 2 x 2 grid split into four 1 x 1 meshes: the centre point is not on the boundary.
        let quads: Vec<_> = [(0.5, 0.5), (1.5, 0.5), (0.5, 1.5), (1.5, 1.5)]
            .iter()
            .map(|&(x, y)| crate::geometry::Mesh::plane(DVec3::new(x, y, 0.0), 1.0, 1.0, 1, 1).unwrap())
            .collect();
        let refs: Vec<_> = quads.iter().collect();
        let pts = mesh_boundary_points(&refs, 1e-6).unwrap();
        assert_eq!(pts.len(), 8);
        assert!(!pts.contains(&DVec3::new(1.0, 1.0, 0.0)));
    }

    fn joint_angle(p: &[DVec3], a: usize, b: usize, c: usize) -> f64 {
        (p[a] - p[b]).angle_between(p[c] - p[b]).to_degrees()
    }

    #[test]
    fn angle_goals_set_a_joint_or_keep_its_starting_angle() {
        // A straight three-point rod, free, turned to a right angle.
        let mut g = goals(1.0, 100.0);
        g.angle_strength = 100.0;
        g.angle = Some(90f64.to_radians());
        let r = form_find(&base(vec![FormCurve {
            points: vec![DVec3::ZERO, DVec3::X, DVec3::new(2.0, 0.0, 0.0)],
            closed: false,
            goals: g,
        }]))
        .unwrap();
        assert!(r.converged);
        assert!((joint_angle(&r.particles, 0, 1, 2) - 90.0).abs() < 1e-4, "{:?}", r.particles);
        assert!(r.edges.iter().all(|e| (r.edge_length(e) - 1.0).abs() < 1e-6));

        // An L-shaped cantilever: its first leg anchored, a load at the tip. With no angle goal
        // the tip swings down to hang; keeping the starting angle holds the corner square.
        let pts = vec![DVec3::new(-1.0, 0.0, 0.0), DVec3::ZERO, DVec3::Z];
        let run = |angle_strength: f64| {
            let mut g = goals(1.0, 1000.0);
            g.angle_strength = angle_strength;
            let mut input = base(vec![FormCurve { points: pts.clone(), closed: false, goals: g }]);
            input.anchors = vec![(pts[0], [true; 3]), (pts[1], [true; 3])];
            input.point_loads = vec![(DVec3::Z, DVec3::new(1.0, 0.0, -1.0))];
            form_find(&input).unwrap()
        };
        let free = run(0.0);
        assert!(free.particles[2].z < -0.5, "{:?}", free.particles);
        let held = run(1000.0);
        assert!(held.converged);
        assert!((joint_angle(&held.particles, 0, 1, 2) - 90.0).abs() < 0.5, "{:?}", held.particles);
    }

    #[test]
    fn best_fit_plane_finds_a_tilted_plane() {
        let n = DVec3::new(1.0, 2.0, 3.0).normalize();
        let u = n.any_orthonormal_vector();
        let v = n.cross(u);
        let pts: Vec<DVec3> =
            (0..7).map(|i| DVec3::new(5.0, -2.0, 1.0) + u * (i as f64).sin() * 3.0 + v * (i as f64 * 0.7).cos()).collect();
        let (_, found) = best_fit_plane(pts.iter().copied());
        assert!((found.dot(n).abs() - 1.0).abs() < 1e-12, "{found:?}");
        assert!(plane_deviation(pts.iter().copied()) < 1e-12);
    }

    #[test]
    fn planar_goals_flatten_outlines_and_mesh_quads() {
        // A warped square frame, its four corners also a planar panel.
        let pts = vec![DVec3::ZERO, DVec3::X, DVec3::new(1.0, 1.0, 0.4), DVec3::Y];
        let mut input = base(vec![FormCurve { points: pts.clone(), closed: true, goals: goals(1.0, 10.0) }]);
        input.planar_faces = vec![pts.clone()];
        let r = form_find(&input).unwrap();
        assert!(r.converged);
        assert_eq!(r.planarity.len(), 1);
        assert!(r.planarity[0] < 1e-6, "{:?}", r.planarity);
        // Fewer than four distinct points, or a point off the network, are errors.
        input.planar_faces = vec![vec![pts[0], pts[1], pts[2], pts[0]]];
        assert!(form_find(&input).unwrap_err().to_string().contains("at least 4"));
        input.planar_faces = vec![vec![pts[0], pts[1], pts[2], DVec3::new(9.0, 9.0, 9.0)]];
        assert!(form_find(&input).unwrap_err().to_string().contains("planar face 0 point 3"));

        // A 3 x 3 grid warped into a saddle (z = xy), anchored at its boundary only in x and y,
        // with every quad kept flat: the 9 quads come out flat.
        let plane = Mesh::plane(DVec3::ZERO, 3.0, 3.0, 3, 3).unwrap();
        let vertices: Vec<DVec3> = plane.vertices().iter().map(|p| DVec3::new(p.x, p.y, 0.3 * p.x * p.y)).collect();
        let start = plane.faces().iter().map(|f| f.map(|i| i as usize)).collect::<Vec<_>>();
        assert_eq!(mesh_quads(&start, &vertices).len(), 9);
        let mut input = base(Vec::new());
        input.meshes = vec![FormMesh {
            vertices,
            faces: plane.faces().to_vec(),
            goals: goals(1.0, 1.0),
            shape: MeshGoals { planar_quad_strength: 1000.0, ..MeshGoals::default() },
        }];
        input.converge_tolerance = 1e-9;
        let r = form_find(&input).unwrap();
        assert!(r.converged);
        assert_eq!(r.planarity.len(), 9);
        assert!(r.planarity.iter().all(|&d| d < 1e-5), "{:?}", r.planarity);
    }

    fn sphere_mesh(goals: EdgeGoals, shape: MeshGoals) -> FormMesh {
        let m = Mesh::sphere(DVec3::ZERO, 1.0, 16, 8).unwrap();
        FormMesh { vertices: m.vertices().to_vec(), faces: m.faces().to_vec(), goals, shape }
    }

    #[test]
    fn pressure_bulges_an_anchored_sheet_and_inflates_a_closed_mesh() {
        let plane = Mesh::plane(DVec3::ZERO, 4.0, 4.0, 8, 8).unwrap();
        let mut input = base(Vec::new());
        input.meshes = vec![FormMesh {
            vertices: plane.vertices().to_vec(),
            faces: plane.faces().to_vec(),
            goals: goals(1.0, 50.0),
            shape: MeshGoals { pressure: 2.0, ..MeshGoals::default() },
        }];
        input.converge_tolerance = 1e-9;
        // Unanchored, the open sheet would be carried away.
        assert!(form_find(&input).unwrap_err().to_string().contains("along z"));
        let boundary = mesh_boundary_points(&[&plane], 1e-6).unwrap();
        input.anchors = boundary.iter().map(|&p| (p, [true; 3])).collect();
        let r = form_find(&input).unwrap();
        assert!(r.converged);
        let top = r.particles.iter().map(|p| p.z).fold(f64::MIN, f64::max);
        assert!(top > 0.3, "top {top}");
        assert_eq!(r.volumes, vec![0.0]);
        // Negative pressure pulls it the other way.
        input.meshes[0].shape.pressure = -2.0;
        let r = form_find(&input).unwrap();
        assert!(r.particles.iter().map(|p| p.z).fold(f64::MAX, f64::min) < -0.3);

        // A closed sphere needs no anchor: pressure on it sums to zero and it grows evenly.
        let mut input = base(Vec::new());
        input.meshes = vec![sphere_mesh(goals(1.0, 100.0), MeshGoals { pressure: 5.0, ..MeshGoals::default() })];
        input.converge_tolerance = 1e-9;
        let v0 = signed_volume(
            &input.meshes[0].faces.iter().map(|f| f.map(|i| i as usize)).collect::<Vec<_>>(),
            &input.meshes[0].vertices,
        );
        let r = form_find(&input).unwrap();
        assert!(r.converged);
        assert!(r.volumes[0] > 1.05 * v0, "{} vs {v0}", r.volumes[0]);
        let centre = r.particles.iter().copied().sum::<DVec3>() / r.particles.len() as f64;
        assert!(centre.length() < 1e-6, "{centre:?}");
    }

    #[test]
    fn volume_goal_reaches_its_target_and_needs_a_closed_mesh() {
        let mut input = base(Vec::new());
        let shape = MeshGoals { volume_factor: 0.5, volume_strength: 1000.0, ..MeshGoals::default() };
        input.meshes = vec![sphere_mesh(goals(1.0, 1.0), shape)];
        input.converge_tolerance = 1e-10;
        let faces: Vec<[usize; 3]> = input.meshes[0].faces.iter().map(|f| f.map(|i| i as usize)).collect();
        let v0 = signed_volume(&faces, &input.meshes[0].vertices);
        let r = form_find(&input).unwrap();
        assert!(r.converged);
        assert!((r.volumes[0] / v0 - 0.5).abs() < 0.01, "{} vs {v0}", r.volumes[0]);
        // A flat sheet has no volume to keep.
        let plane = Mesh::plane(DVec3::ZERO, 1.0, 1.0, 2, 2).unwrap();
        input.meshes = vec![FormMesh {
            vertices: plane.vertices().to_vec(),
            faces: plane.faces().to_vec(),
            goals: goals(1.0, 1.0),
            shape,
        }];
        assert!(form_find(&input).unwrap_err().to_string().contains("closed mesh"));
    }

    #[test]
    fn volume_goal_works_far_from_the_origin() {
        // The inflated pillow example (a refined 2 x 2 x 0.2 box held at 2.5 times its volume),
        // run at the origin and at survey-sized coordinates: the shape must come out the same.
        let pillow = Mesh::box_centered(DVec3::ZERO, DVec3::new(2.0, 2.0, 0.2)).unwrap().subdivide_loop(3).unwrap();
        let run = |offset: DVec3| {
            let mut input = base(Vec::new());
            input.meshes = vec![FormMesh {
                vertices: pillow.vertices().iter().map(|&v| v + offset).collect(),
                faces: pillow.faces().to_vec(),
                goals: goals(1.0, 100.0),
                shape: MeshGoals { volume_factor: 2.5, volume_strength: 1000.0, ..MeshGoals::default() },
            }];
            input.merge_tolerance = 1e-3;
            input.converge_tolerance = 1e-7 * DVec3::new(2.0, 2.0, 0.2).length();
            input.max_iterations = 20_000;
            form_find(&input).unwrap()
        };
        let home = run(DVec3::ZERO);
        assert!(home.converged);
        for offset in [DVec3::new(500_000.0, 1_500_000.0, 0.0), DVec3::new(2_000_000.0, 3_000_000.0, 100.0)] {
            let far = run(offset);
            assert!(far.converged, "not converged at {offset:?} after {} iterations", far.iterations);
            assert!((far.volumes[0] / home.volumes[0] - 1.0).abs() < 1e-6, "{} vs {}", far.volumes[0], home.volumes[0]);
            let worst = home.particles.iter().zip(&far.particles).map(|(&a, &b)| (b - offset).distance(a)).fold(0.0, f64::max);
            assert!(worst < 1e-6, "particles off by {worst} at {offset:?}");
        }
    }

    #[test]
    fn particles_collide_unless_a_spring_joins_them() {
        // Two bars on a line, each anchored at its outer end, whose springs push their free ends
        // past each other. Without collisions the free ends cross; with them they stop apart.
        let run = |radius: f64| {
            let mut input = base(vec![
                FormCurve { points: vec![DVec3::ZERO, DVec3::X], closed: false, goals: goals(1.4, 100.0) },
                FormCurve {
                    points: vec![DVec3::new(2.5, 0.0, 0.0), DVec3::new(1.5, 0.0, 0.0)],
                    closed: false,
                    goals: goals(1.4, 100.0),
                },
            ]);
            input.anchors = vec![(DVec3::ZERO, [true; 3]), (DVec3::new(2.5, 0.0, 0.0), [true; 3])];
            input.collision_radius = radius;
            form_find(&input).unwrap()
        };
        let crossed = run(0.0);
        assert!(crossed.particles[1].x > crossed.particles[3].x, "{:?}", crossed.particles);
        let apart = run(0.1);
        assert!(apart.converged);
        let gap = apart.particles[3].x - apart.particles[1].x;
        assert!(gap > 0.15 && gap < 0.2, "gap {gap}");
        // A spring shorter than the collision diameter is not pushed apart.
        let mut input = base(vec![FormCurve { points: vec![DVec3::ZERO, DVec3::X], closed: false, goals: goals(1.0, 1.0) }]);
        input.collision_radius = 5.0;
        let r = form_find(&input).unwrap();
        assert_eq!(r.particles[1], DVec3::X);
        // A radius below the merge tolerance is refused.
        input.collision_radius = 1e-9;
        assert!(form_find(&input).unwrap_err().to_string().contains("collision_radius"));
    }

    #[test]
    fn a_falling_bar_comes_to_rest_on_an_obstacle() {
        let cube = Mesh::box_centered(DVec3::new(0.0, 0.0, 0.5), DVec3::ONE).unwrap();
        let mut input = base(vec![FormCurve {
            points: vec![DVec3::new(-0.2, 0.0, 2.0), DVec3::new(0.2, 0.0, 2.0)],
            closed: false,
            goals: goals(1.0, 100.0),
        }]);
        input.uniform_load = DVec3::new(0.0, 0.0, -0.01);
        input.obstacle_clearance = 0.05;
        input.obstacles = vec![cube];
        input.converge_tolerance = 1e-9;
        let r = form_find(&input).unwrap();
        assert!(r.converged, "{} {}", r.iterations, r.max_move);
        for p in &r.particles {
            assert!((p.z - 1.05).abs() < 1e-3, "{p:?}");
        }
        // An open mesh is not a valid obstacle.
        input.obstacles = vec![Mesh::plane(DVec3::ZERO, 1.0, 1.0, 1, 1).unwrap()];
        assert!(form_find(&input).unwrap_err().to_string().contains("obstacle 0"));
    }
}
