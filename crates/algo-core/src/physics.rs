//! Kangaroo-style particle physics for form-finding.
//!
//! Geometry becomes particles (end points and vertices merged within a tolerance) joined by
//! goals. Every iteration each goal proposes how its particles should move to satisfy it, with
//! a weight; each particle moves by the weighted average of its proposals, plus a share of its
//! previous move (momentum), in the projection scheme of Kangaroo 2. Anchored directions never
//! move. The solver stops when the largest move of an iteration drops below a tolerance.
//!
//! Goals:
//! - **Spring**: keeps two particles at a rest length, with a strength. A cable (tension only)
//!   acts only while it is longer than its rest length.
//! - **Straighten**: pulls three consecutive particles of a curve into line, which gives a
//!   curve bending stiffness (bending-active forms, elastic gridshells).
//! - **Load**: a constant force on a particle. A unit load and a spring of strength `k` balance
//!   when the spring is stretched by `2 / k`, so strengths and loads are relative, unitless
//!   values; only their ratio shapes the result.
//! - **Anchor**: restrains a particle along chosen global axes.

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::fea::NodeIndex;

/// Largest number of particles accepted.
pub const MAX_PARTICLES: usize = 200_000;
/// Largest number of solver iterations accepted.
pub const MAX_ITERATIONS: usize = 1_000_000;
/// Cap on iterations x goals, so one evaluation stays within a few seconds.
pub const MAX_GOAL_UPDATES: usize = 2_000_000_000;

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
}

/// Input to [`form_find`].
#[derive(Debug, Clone)]
pub struct FormFindInput {
    pub curves: Vec<FormCurve>,
    pub meshes: Vec<FormMesh>,
    /// Anchor points with fixed global axes `[x, y, z]`; each must sit on a particle.
    pub anchors: Vec<(DVec3, [bool; 3])>,
    /// Constant force applied to every particle.
    pub uniform_load: DVec3,
    /// Extra point loads, each on a particle.
    pub point_loads: Vec<(DVec3, DVec3)>,
    /// Distance within which points count as one particle.
    pub merge_tolerance: f64,
    /// Stop when the largest particle move of an iteration is below this distance.
    pub converge_tolerance: f64,
    pub max_iterations: usize,
    /// Share of the previous move kept each iteration, in `[0, 1)`.
    pub momentum: f64,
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

/// Result of [`form_find`].
#[derive(Debug, Clone)]
pub struct FormFindResult {
    /// Final particle positions.
    pub particles: Vec<DVec3>,
    /// Particle index of each input curve point, per curve.
    pub curve_particles: Vec<Vec<usize>>,
    /// Particle index of each input mesh vertex, per mesh.
    pub mesh_particles: Vec<Vec<usize>>,
    /// Every spring (curve segments, then unique mesh edges).
    pub springs: Vec<Spring>,
    pub iterations: usize,
    pub converged: bool,
    /// Largest particle move in the last iteration.
    pub max_move: f64,
}

impl FormFindResult {
    /// Current length of a spring.
    pub fn spring_length(&self, s: &Spring) -> f64 {
        self.particles[s.a].distance(self.particles[s.b])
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
    Ok(())
}

fn finite(p: DVec3, what: &str) -> Result<()> {
    if p.is_finite() {
        Ok(())
    } else {
        Err(invalid(format!("{what} has a non-finite coordinate")))
    }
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

    // Particles.
    let mut index = NodeIndex::new(tol);
    let mut curve_particles = Vec::with_capacity(input.curves.len());
    for (ci, c) in input.curves.iter().enumerate() {
        check_goals(&c.goals, &format!("curve {ci}"))?;
        let mut ids = Vec::with_capacity(c.points.len());
        for &p in &c.points {
            finite(p, &format!("curve {ci}"))?;
            ids.push(index.insert(p));
            if index.nodes.len() > MAX_PARTICLES {
                return Err(invalid(format!("more than {MAX_PARTICLES} particles")));
            }
        }
        curve_particles.push(ids);
    }
    let mut mesh_particles = Vec::with_capacity(input.meshes.len());
    for (mi, m) in input.meshes.iter().enumerate() {
        check_goals(&m.goals, &format!("mesh {mi}"))?;
        let mut ids = Vec::with_capacity(m.vertices.len());
        for &p in &m.vertices {
            finite(p, &format!("mesh {mi}"))?;
            ids.push(index.insert(p));
            if index.nodes.len() > MAX_PARTICLES {
                return Err(invalid(format!("more than {MAX_PARTICLES} particles")));
            }
        }
        mesh_particles.push(ids);
    }
    let start = index.nodes.clone();
    let n = start.len();
    if n == 0 {
        return Err(invalid("form_find needs curves or a mesh"));
    }

    // Goals.
    let mut springs = Vec::new();
    let mut straightens = Vec::new();
    let add_spring = |a: usize, b: usize, g: &EdgeGoals, springs: &mut Vec<Spring>| {
        if a != b {
            springs.push(Spring {
                a,
                b,
                rest_length: start[a].distance(start[b]) * g.rest_length_factor,
                strength: g.strength,
                tension_only: g.tension_only,
            });
        }
    };
    for (c, ids) in input.curves.iter().zip(&curve_particles) {
        let m = ids.len();
        let seg_count = if c.closed && m > 2 { m } else { m.saturating_sub(1) };
        for i in 0..seg_count {
            add_spring(ids[i], ids[(i + 1) % m], &c.goals, &mut springs);
        }
        if c.goals.bending_strength > 0.0 && m >= 3 {
            let (first, last) = if c.closed { (0, m) } else { (1, m - 1) };
            for i in first..last {
                let (a, b, cc) = (ids[(i + m - 1) % m], ids[i], ids[(i + 1) % m]);
                if a != b && b != cc && a != cc {
                    straightens.push(Straighten { a, b, c: cc, strength: c.goals.bending_strength });
                }
            }
        }
    }
    for (mi, (mesh, ids)) in input.meshes.iter().zip(&mesh_particles).enumerate() {
        let mut edges = std::collections::BTreeSet::new();
        for f in &mesh.faces {
            for k in 0..3 {
                let (i, j) = (f[k] as usize, f[(k + 1) % 3] as usize);
                if i >= ids.len() || j >= ids.len() {
                    return Err(invalid(format!("mesh {mi} has a face index out of range")));
                }
                let (a, b) = (ids[i], ids[j]);
                if a != b {
                    edges.insert((a.min(b), a.max(b)));
                }
            }
        }
        for (a, b) in edges {
            add_spring(a, b, &mesh.goals, &mut springs);
        }
    }
    if springs.is_empty() {
        return Err(invalid("form_find has no segments with length; nothing to relax"));
    }
    let goal_count = springs.len() + straightens.len() + 1;
    if input.max_iterations.saturating_mul(goal_count) > MAX_GOAL_UPDATES {
        return Err(invalid(format!(
            "max_iterations x goals ({} x {goal_count}) exceeds the safety limit ({MAX_GOAL_UPDATES})",
            input.max_iterations
        )));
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
    let mut load = vec![input.uniform_load; n];
    for (k, &(p, f)) in input.point_loads.iter().enumerate() {
        finite(p, "load point")?;
        finite(f, "point load")?;
        let i = index.find(p).ok_or_else(|| {
            invalid(format!(
                "load point {k} at ({:.4}, {:.4}, {:.4}) is not on any curve point or mesh vertex (tolerance {tol})",
                p.x, p.y, p.z
            ))
        })?;
        load[i] += f;
    }
    let any_load = load.iter().any(|f| *f != DVec3::ZERO);
    if any_load && !fixed.iter().any(|f| f.iter().any(|&x| x)) {
        return Err(invalid(
            "loads act but nothing is anchored, so the loads would carry everything away; add anchors",
        ));
    }

    // Solve.
    let mut pos = start;
    let mut vel = vec![DVec3::ZERO; n];
    let mut move_sum = vec![DVec3::ZERO; n];
    let mut weight_sum = vec![0.0f64; n];
    let mut iterations = 0;
    let mut max_move = f64::INFINITY;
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
        if any_load {
            for i in 0..n {
                move_sum[i] += load[i];
                weight_sum[i] += 1.0;
            }
        }
        max_move = 0.0;
        for i in 0..n {
            let step = if weight_sum[i] > 0.0 { move_sum[i] / weight_sum[i] } else { DVec3::ZERO };
            let mut v = vel[i] * input.momentum + step;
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
            max_move = max_move.max(v.length());
        }
        if max_move < input.converge_tolerance {
            converged = true;
            break;
        }
    }

    Ok(FormFindResult {
        particles: pos,
        curve_particles,
        mesh_particles,
        springs,
        iterations,
        converged,
        max_move,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn goals(rest: f64, strength: f64) -> EdgeGoals {
        EdgeGoals { rest_length_factor: rest, strength, tension_only: false, bending_strength: 0.0 }
    }

    fn base(curves: Vec<FormCurve>) -> FormFindInput {
        FormFindInput {
            curves,
            meshes: Vec::new(),
            anchors: Vec::new(),
            uniform_load: DVec3::ZERO,
            point_loads: Vec::new(),
            merge_tolerance: 1e-6,
            converge_tolerance: 1e-12,
            max_iterations: 200_000,
            momentum: 0.9,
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
        assert_eq!(r.iterations, 1);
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
}
