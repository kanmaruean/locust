//! Linear-elastic 3D frame analysis (direct stiffness method): beams with rigid joints.
//!
//! Every member is a straight Euler-Bernoulli beam with six degrees of freedom at each end
//! (three translations, three rotations), so it carries axial force, shear in two directions,
//! torsion and bending about both cross-section axes. Joints are rigid unless a member end is
//! released (a hinge for bending). Shear deformation is ignored, which suits slender members.
//!
//! The solver works in SI units (metres, newtons, pascals); callers convert from model units.
//!
//! Pipeline: merge member end points into nodes (within `tolerance`), add support and load points
//! that lie inside a member as nodes, split members at the nodes on them, map supports and loads
//! onto nodes, build each member's 12 x 12 stiffness in its own axes (condensing released end
//! rotations), turn it into global axes, restrain node directions that nothing stiffens and that
//! carry no load (as `analyze_truss` does), solve `K u = F` with a profile (skyline) Cholesky
//! factorisation on a reverse Cuthill-McKee node order, then recover end forces, internal forces
//! and deflections along each member, utilisation and support reactions.
//!
//! Several load sets (load combinations) share one stiffness matrix: [`analyze_frame_sets`]
//! factorises it once and solves for each set, and a [`FrameEnvelope`] picks the worst of the
//! results member by member.
//!
//! **Member axes**: local x runs from the start to the end of the member; local z is the
//! direction of the member's `up` vector made square to x (so for a horizontal beam with the
//! default up `+Z`, z points up and vertical loads bend it about y, the strong axis of a section
//! whose depth is along z); local y = z × x. A member parallel to its up vector uses global +X
//! instead (and +Y if it also lies along X).
//!
//! **Sign convention**: internal forces act on the face whose outward normal is +x. Axial force
//! is positive in tension. The normal stress at a point (y, z) of the section is
//! `N / A + My z / Iy - Mz y / Iz`, so a positive `My` puts the +z side in tension.

// Index loops read best in the dense matrix code below.
#![allow(clippy::needless_range_loop)]

use std::collections::{HashMap, VecDeque};
use std::f64::consts::PI;

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::fea::{GRAVITY_M_S2, NodeIndex};

mod envelope;

pub use envelope::FrameEnvelope;

/// Largest number of stored entries in the factorised stiffness matrix (about 200 MB).
pub const MAX_PROFILE_ENTRIES: usize = 25_000_000;

/// Evenly spaced points along each member at which internal forces and deflections are reported
/// (both ends included); the points where a bending moment peaks under a line load are added.
pub const FRAME_STATIONS: usize = 11;

/// Cross-section and material of one member, in SI units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameSection {
    /// Cross-section area in m².
    pub area_m2: f64,
    /// Second moment of area about local y (bending in the x-z plane) in m⁴.
    pub iy_m4: f64,
    /// Second moment of area about local z (bending in the x-y plane) in m⁴.
    pub iz_m4: f64,
    /// Torsion constant in m⁴.
    pub j_m4: f64,
    /// Elastic section modulus about local y in m³ (`Iy / largest |z|`).
    pub wy_m3: f64,
    /// Elastic section modulus about local z in m³ (`Iz / largest |y|`).
    pub wz_m3: f64,
    /// Young's modulus in Pa.
    pub e_modulus_pa: f64,
    /// Shear modulus in Pa.
    pub g_modulus_pa: f64,
    /// Yield (design) stress in Pa, used for utilisation.
    pub yield_pa: f64,
    /// Material density in kg/m³, used only when self-weight is on.
    pub density_kg_m3: f64,
}

/// One straight member of a [`FrameInput`].
#[derive(Debug, Clone)]
pub struct FrameMember {
    /// Start and end point in metres.
    pub ends: [DVec3; 2],
    pub section: FrameSection,
    /// Direction that local z leans toward (see the module docs).
    pub up: DVec3,
    /// Bending hinge at the start and at the end. A member released at both ends is a pin-ended
    /// bar: its twist is released too, so it carries axial force only.
    pub release: [bool; 2],
    /// Uniform load along the member in global axes, in N per metre of member length.
    pub line_load_n_m: DVec3,
}

/// A support: a point on the frame and which global directions it holds.
#[derive(Debug, Clone, Copy)]
pub struct FrameSupport {
    pub point: DVec3,
    /// `[x, y, z, rx, ry, rz]`: translations, then rotations about the global axes.
    pub fixed: [bool; 6],
}

/// A point load: force in newtons and moment in newton metres, both in global axes.
#[derive(Debug, Clone, Copy)]
pub struct FrameLoad {
    pub point: DVec3,
    pub force_n: DVec3,
    pub moment_nm: DVec3,
}

/// Input to [`analyze_frame`]. All coordinates in metres.
#[derive(Debug, Clone)]
pub struct FrameInput {
    pub members: Vec<FrameMember>,
    pub supports: Vec<FrameSupport>,
    pub loads: Vec<FrameLoad>,
    /// Add each member's own weight as a line load in -Z.
    pub self_weight: bool,
    /// Distance in metres within which points count as the same node.
    pub tolerance_m: f64,
    /// Split members at member end nodes that lie on them (support and load points that lie on a
    /// member always split it).
    pub split_at_nodes: bool,
}

/// Loads that act together with the ones in a [`FrameInput`], e.g. one load combination.
#[derive(Debug, Clone, Default)]
pub struct FrameLoadSet {
    /// Named in errors about these loads.
    pub name: String,
    pub loads: Vec<FrameLoad>,
    /// Uniform load on each member in global axes, in N per metre: empty, or one per member.
    pub line_loads_n_m: Vec<DVec3>,
    /// The members' own weight in -Z times this factor.
    pub self_weight: f64,
}

/// Internal forces at one point along a member, in the member's own axes.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Station {
    /// Distance from the member start in metres.
    pub x_m: f64,
    /// Axial force in N, tension positive.
    pub n: f64,
    /// Shear forces along local y and z in N.
    pub vy: f64,
    pub vz: f64,
    /// Torsion in N·m.
    pub t: f64,
    /// Bending moments about local y and z in N·m.
    pub my: f64,
    pub mz: f64,
}

/// Result of [`analyze_frame`]. All values in SI units.
#[derive(Debug, Clone)]
pub struct FrameResult {
    /// Node positions in metres.
    pub nodes: Vec<DVec3>,
    /// Members as node index pairs (after splitting).
    pub members: Vec<[usize; 2]>,
    /// For each member, the index of the input member it came from.
    pub member_source: Vec<usize>,
    /// Local `[x, y, z]` unit axes of each member.
    pub axes: Vec<[DVec3; 3]>,
    /// Node displacements in metres.
    pub displacements: Vec<DVec3>,
    /// Node rotations in radians (about the global axes).
    pub rotations: Vec<DVec3>,
    /// Internal forces along each member, from start to end.
    pub stations: Vec<Vec<Station>>,
    /// Displacement in metres at each station of each member (global axes), including the bending
    /// of the member between its nodes.
    pub station_displacements: Vec<Vec<DVec3>>,
    /// Per member, the value of largest magnitude along it (with its sign).
    pub axial_n: Vec<f64>,
    pub shear_y_n: Vec<f64>,
    pub shear_z_n: Vec<f64>,
    pub torsion_nm: Vec<f64>,
    pub moment_y_nm: Vec<f64>,
    pub moment_z_nm: Vec<f64>,
    /// Largest normal stress magnitude per member, `|N| / A + |My| / Wy + |Mz| / Wz`, in Pa.
    pub stress_pa: Vec<f64>,
    /// Utilisation per member: `max(stress / yield, compression / Euler load)`. The Euler length
    /// is that of the whole straight run between supports, corners, free ends and nodes where
    /// other members meet it; a point that only carries a load, or an end where one other member
    /// carries on in a straight line, does not shorten it.
    pub utilization: Vec<f64>,
    /// Reaction force and moment at each input support.
    pub reactions_n: Vec<DVec3>,
    pub reaction_moments_nm: Vec<DVec3>,
    /// Node directions that nothing stiffens and that were restrained automatically.
    pub auto_restrained_dofs: usize,
}

impl FrameResult {
    /// Largest displacement anywhere along the members (not only at nodes), in metres.
    pub fn max_displacement_m(&self) -> f64 {
        let along = self.station_displacements.iter().flatten().map(|d| d.length());
        let at_nodes = self.displacements.iter().map(|d| d.length());
        along.chain(at_nodes).fold(0.0, f64::max)
    }

    pub fn max_utilization(&self) -> f64 {
        self.utilization.iter().copied().fold(0.0, f64::max)
    }

    /// Largest resultant bending moment anywhere along the members, in N·m.
    pub fn max_moment_nm(&self) -> f64 {
        self.stations.iter().flatten().map(|st| st.my.hypot(st.mz)).fold(0.0, f64::max)
    }
}

impl FrameLoadSet {
    /// The start of an error message about this set.
    fn label(&self) -> String {
        if self.name.is_empty() { String::new() } else { format!("load combination '{}': ", self.name) }
    }
}

fn invalid(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

fn check_positive(x: f64, label: &str, idx: usize) -> Result<()> {
    if !(x.is_finite() && x > 0.0) {
        return Err(invalid(format!("{label} must be > 0 for member {idx}, got {x}")));
    }
    Ok(())
}

/// Local `[x, y, z]` axes of a member from `a` to `b` whose z leans toward `up`.
pub fn member_axes(a: DVec3, b: DVec3, up: DVec3) -> [DVec3; 3] {
    let x = (b - a).normalize();
    let mut r = up.normalize_or_zero();
    if r == DVec3::ZERO || x.cross(r).length() < 1e-6 {
        r = if x.cross(DVec3::X).length() >= 1e-6 { DVec3::X } else { DVec3::Y };
    }
    let z = (r - x * r.dot(x)).normalize();
    let y = z.cross(x);
    [x, y, z]
}

type Mat12 = [[f64; 12]; 12];

/// Stiffness of an Euler-Bernoulli beam in its own axes. DOF order: `u, v, w, θx, θy, θz` at
/// the start, then the same at the end.
fn local_stiffness(s: &FrameSection, l: f64) -> Mat12 {
    let mut k = [[0.0; 12]; 12];
    let ea = s.e_modulus_pa * s.area_m2 / l;
    let gj = s.g_modulus_pa * s.j_m4 / l;
    for (i, j, v) in [(0, 0, ea), (6, 6, ea), (0, 6, -ea), (6, 0, -ea), (3, 3, gj), (9, 9, gj), (3, 9, -gj), (9, 3, -gj)] {
        k[i][j] = v;
    }
    let l2 = l * l;
    // Bending in the x-y plane (v, θz), with v' = θz.
    let c = s.e_modulus_pa * s.iz_m4 / (l2 * l);
    let m = [
        [12.0, 6.0 * l, -12.0, 6.0 * l],
        [6.0 * l, 4.0 * l2, -6.0 * l, 2.0 * l2],
        [-12.0, -6.0 * l, 12.0, -6.0 * l],
        [6.0 * l, 2.0 * l2, -6.0 * l, 4.0 * l2],
    ];
    let dofs = [1, 5, 7, 11];
    for (a, &i) in dofs.iter().enumerate() {
        for (b, &j) in dofs.iter().enumerate() {
            k[i][j] = c * m[a][b];
        }
    }
    // Bending in the x-z plane (w, θy), with w' = -θy.
    let c = s.e_modulus_pa * s.iy_m4 / (l2 * l);
    let dofs = [2, 4, 8, 10];
    let sign = [1.0, -1.0, 1.0, -1.0];
    for (a, &i) in dofs.iter().enumerate() {
        for (b, &j) in dofs.iter().enumerate() {
            k[i][j] = c * m[a][b] * sign[a] * sign[b];
        }
    }
    k
}

/// Work-equivalent end loads of a uniform load `w` (local axes, N/m) on a member of length `l`.
fn equivalent_loads(w: DVec3, l: f64) -> [f64; 12] {
    let mut p = [0.0; 12];
    let l2 = l * l / 12.0;
    p[0] = w.x * l / 2.0;
    p[6] = w.x * l / 2.0;
    p[1] = w.y * l / 2.0;
    p[7] = w.y * l / 2.0;
    p[5] = w.y * l2;
    p[11] = -w.y * l2;
    p[2] = w.z * l / 2.0;
    p[8] = w.z * l / 2.0;
    p[4] = -w.z * l2;
    p[10] = w.z * l2;
    p
}

/// Solve the small dense system `a x = b` by Gaussian elimination with partial pivoting.
fn solve_dense(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Vec<f64> {
    let n = b.len();
    for col in 0..n {
        let piv = (col..n).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs())).unwrap_or(col);
        a.swap(col, piv);
        b.swap(col, piv);
        let d = a[col][col];
        for r in (col + 1)..n {
            let f = a[r][col] / d;
            if f != 0.0 {
                for c in col..n {
                    a[r][c] -= f * a[col][c];
                }
                b[r] -= f * b[col];
            }
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let mut v = b[r];
        for c in (r + 1)..n {
            v -= a[r][c] * x[c];
        }
        x[r] = v / a[r][r];
    }
    x
}

/// The rows and columns of `k` that belong to the released DOFs.
fn released_block(k: &Mat12, released: &[usize]) -> Vec<Vec<f64>> {
    released.iter().map(|&i| released.iter().map(|&j| k[i][j]).collect()).collect()
}

/// A member's stiffness in its own axes, with released end DOFs condensed out.
struct MemberModel {
    len: f64,
    axes: [DVec3; 3],
    /// Full (uncondensed) stiffness, for recovering end forces.
    k_full: Mat12,
    /// Condensed stiffness (zero on released rows and columns).
    k_cond: Mat12,
    released: Vec<usize>,
}

/// The line load on a member in its own axes, and its work-equivalent end loads: all of them, and
/// with the released end DOFs condensed out (zero there).
struct MemberLoad {
    w_local: DVec3,
    p_full: [f64; 12],
    p_cond: [f64; 12],
}

impl MemberModel {
    fn new(len: f64, axes: [DVec3; 3], section: &FrameSection, release: [bool; 2]) -> Self {
        let k_full = local_stiffness(section, len);
        let mut released = Vec::new();
        if release[0] {
            released.extend([4, 5]);
        }
        if release[1] {
            released.extend([10, 11]);
        }
        if release[0] && release[1] {
            // A pin-ended bar: free its twist at one end, or it could spin about its own axis.
            released.push(9);
            released.sort_unstable();
        }
        let mut k_cond = k_full;
        if !released.is_empty() {
            let kept: Vec<usize> = (0..12).filter(|i| !released.contains(i)).collect();
            let m = released.len();
            let krr = released_block(&k_full, &released);
            // Columns of Krr⁻¹ Krk for each kept DOF.
            let mut krr_inv_krk = vec![vec![0.0; 12]; m];
            for &c in &kept {
                let col = solve_dense(krr.clone(), released.iter().map(|&i| k_full[i][c]).collect());
                for r in 0..m {
                    krr_inv_krk[r][c] = col[r];
                }
            }
            k_cond = [[0.0; 12]; 12];
            for &i in &kept {
                for &j in &kept {
                    let mut v = k_full[i][j];
                    for (r, &ri) in released.iter().enumerate() {
                        v -= k_full[i][ri] * krr_inv_krk[r][j];
                    }
                    k_cond[i][j] = v;
                }
            }
        }
        Self { len, axes, k_full, k_cond, released }
    }

    /// The uniform load `w_global` (N per metre) on this member.
    fn load(&self, w_global: DVec3) -> MemberLoad {
        let w_local = DVec3::from_array(self.axes.map(|axis| axis.dot(w_global)));
        let p_full = equivalent_loads(w_local, self.len);
        let mut p_cond = p_full;
        let rel = &self.released;
        if !rel.is_empty() {
            let krr_inv_p = solve_dense(released_block(&self.k_full, rel), rel.iter().map(|&i| p_full[i]).collect());
            for i in 0..12 {
                if rel.contains(&i) {
                    p_cond[i] = 0.0;
                } else {
                    for (r, &ri) in rel.iter().enumerate() {
                        p_cond[i] -= self.k_full[i][ri] * krr_inv_p[r];
                    }
                }
            }
        }
        MemberLoad { w_local, p_full, p_cond }
    }

    /// Global 12 x 12 condensed stiffness: Tᵀ k T, block by block.
    fn global_stiffness(&self) -> Mat12 {
        let r = self.axes;
        let mut g = [[0.0; 12]; 12];
        for bi in 0..4 {
            for bj in 0..4 {
                // G_ij = Rᵀ K_ij R, with R's rows the local axes.
                for p in 0..3 {
                    for q in 0..3 {
                        let mut v = 0.0;
                        for a in 0..3 {
                            for b in 0..3 {
                                v += r[a][p] * self.k_cond[3 * bi + a][3 * bj + b] * r[b][q];
                            }
                        }
                        g[3 * bi + p][3 * bj + q] = v;
                    }
                }
            }
        }
        g
    }

    /// Global equivalent loads (condensed).
    fn global_loads(&self, load: &MemberLoad) -> [f64; 12] {
        let mut out = [0.0; 12];
        for blk in 0..4 {
            let v = DVec3::from_slice(&load.p_cond[3 * blk..3 * blk + 3]);
            let g = self.axes[0] * v.x + self.axes[1] * v.y + self.axes[2] * v.z;
            out[3 * blk..3 * blk + 3].copy_from_slice(&g.to_array());
        }
        out
    }

    /// Local end displacements (with the released rotations solved) and end forces on the member.
    fn end_forces(&self, load: &MemberLoad, d_global: &[f64; 12]) -> ([f64; 12], [f64; 12]) {
        let mut d = [0.0; 12];
        for blk in 0..4 {
            let g = DVec3::from_slice(&d_global[3 * blk..3 * blk + 3]);
            for a in 0..3 {
                d[3 * blk + a] = self.axes[a].dot(g);
            }
        }
        if !self.released.is_empty() {
            for &i in &self.released {
                d[i] = 0.0;
            }
            let rel = &self.released;
            let krr = released_block(&self.k_full, rel);
            let rhs: Vec<f64> = rel
                .iter()
                .map(|&i| load.p_full[i] - (0..12).map(|j| self.k_full[i][j] * d[j]).sum::<f64>())
                .collect();
            for (&i, v) in rel.iter().zip(solve_dense(krr, rhs)) {
                d[i] = v;
            }
        }
        let mut f = [0.0; 12];
        for i in 0..12 {
            f[i] = (0..12).map(|j| self.k_full[i][j] * d[j]).sum::<f64>() - load.p_full[i];
        }
        for &i in &self.released {
            f[i] = 0.0;
        }
        (d, f)
    }

    fn station(load: &MemberLoad, f: &[f64; 12], x: f64) -> Station {
        let w = load.w_local;
        let (f1, m1) = (DVec3::from_slice(&f[0..3]), DVec3::from_slice(&f[3..6]));
        Station {
            x_m: x,
            n: -(f1.x + w.x * x),
            vy: -(f1.y + w.y * x),
            vz: -(f1.z + w.z * x),
            t: -m1.x,
            my: -(m1.y + x * f1.z + 0.5 * x * x * w.z),
            mz: -m1.z + x * f1.y + 0.5 * x * x * w.y,
        }
    }

    /// Displacement at `x` in local axes from the local end displacements `d`, including the
    /// fixed-end deflection under the line load.
    fn local_displacement(&self, load: &MemberLoad, s: &FrameSection, d: &[f64; 12], x: f64) -> DVec3 {
        let l = self.len;
        let xi = x / l;
        let (h1, h2, h3, h4) = (
            1.0 - 3.0 * xi * xi + 2.0 * xi * xi * xi,
            l * (xi - 2.0 * xi * xi + xi * xi * xi),
            3.0 * xi * xi - 2.0 * xi * xi * xi,
            l * (xi * xi * xi - xi * xi),
        );
        let w = load.w_local;
        let e = s.e_modulus_pa;
        let bubble = x * x * (l - x) * (l - x) / 24.0;
        let u = d[0] * (1.0 - xi) + d[6] * xi + w.x * x * (l - x) / (2.0 * e * s.area_m2);
        let v = h1 * d[1] + h2 * d[5] + h3 * d[7] + h4 * d[11] + w.y * bubble / (e * s.iz_m4);
        let wz = h1 * d[2] - h2 * d[4] + h3 * d[8] - h4 * d[10] + w.z * bubble / (e * s.iy_m4);
        DVec3::new(u, v, wz)
    }
}

/// Cyclic Jacobi eigen-decomposition of a symmetric 6 x 6 matrix: eigenvalues and unit
/// eigenvectors (as rows).
fn symmetric_eigen6(mut a: [[f64; 6]; 6]) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut v = [[0.0; 6]; 6];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    let scale = a.iter().flatten().fold(0.0f64, |m, x| m.max(x.abs()));
    for _ in 0..100 {
        let mut off = 0.0;
        for p in 0..6 {
            for q in (p + 1)..6 {
                off += a[p][q].abs();
            }
        }
        if off <= 1e-15 * scale.max(1e-300) {
            break;
        }
        for p in 0..6 {
            for q in (p + 1)..6 {
                if a[p][q].abs() <= 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = if theta == 0.0 { 1.0 } else { theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt()) };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for row in a.iter_mut() {
                    let (x, y) = (row[p], row[q]);
                    row[p] = c * x - s * y;
                    row[q] = s * x + c * y;
                }
                let (rp, rq) = (a[p], a[q]);
                for i in 0..6 {
                    a[p][i] = c * rp[i] - s * rq[i];
                    a[q][i] = s * rp[i] + c * rq[i];
                }
                for row in v.iter_mut() {
                    let (x, y) = (row[p], row[q]);
                    row[p] = c * x - s * y;
                    row[q] = s * x + c * y;
                }
            }
        }
    }
    let vals = std::array::from_fn(|i| a[i][i]);
    let vecs = std::array::from_fn(|i| std::array::from_fn(|r| v[r][i]));
    (vals, vecs)
}

const DOF_NAMES: [&str; 6] = ["x", "y", "z", "rotation about x", "rotation about y", "rotation about z"];

fn mechanism_at(set: &str, node: DVec3, dir: &[f64; 6]) -> CoreError {
    let t = DVec3::new(dir[0], dir[1], dir[2]);
    let r = DVec3::new(dir[3], dir[4], dir[5]);
    let what = if t.length() >= r.length() {
        let t = t.normalize();
        format!("move along [{:.3}, {:.3}, {:.3}]", t.x, t.y, t.z)
    } else {
        let r = r.normalize();
        format!("turn about [{:.3}, {:.3}, {:.3}]", r.x, r.y, r.z)
    };
    invalid(format!(
        "{set}the frame is a mechanism: node {node} can {what} without bending or stretching any member; add a member or a support there, or remove a release"
    ))
}

/// Reverse Cuthill-McKee order of the nodes, so the stiffness matrix has a narrow profile.
fn rcm_order(n_nodes: usize, members: &[[usize; 2]]) -> Vec<usize> {
    let mut adj = vec![Vec::new(); n_nodes];
    for &[a, b] in members {
        adj[a].push(b);
        adj[b].push(a);
    }
    for list in &mut adj {
        list.sort_unstable();
        list.dedup();
    }
    let mut visited = vec![false; n_nodes];
    let mut order = Vec::with_capacity(n_nodes);
    // Start each connected part at an unvisited node of smallest degree.
    while let Some(start) = (0..n_nodes).filter(|&i| !visited[i]).min_by_key(|&i| (adj[i].len(), i)) {
        let mut queue = VecDeque::from([start]);
        visited[start] = true;
        while let Some(n) = queue.pop_front() {
            order.push(n);
            let mut next: Vec<usize> = adj[n].iter().copied().filter(|&m| !visited[m]).collect();
            next.sort_by_key(|&m| (adj[m].len(), m));
            for m in next {
                visited[m] = true;
                queue.push_back(m);
            }
        }
    }
    order.reverse();
    order
}

/// Largest sine of the angle between two members that still counts as a straight line (about
/// 0.6 degrees, so coordinates rounded to a millimetre still line up).
const STRAIGHT_SIN: f64 = 0.01;

/// Euler length of every piece in `members`: the length of the straight run it belongs to.
///
/// A member end where one other member carries on in a straight line, with no support, is only a
/// joint in the drawing (a polyline vertex, or two lines drawn end to end): nothing there stops
/// the run from bowing sideways, hinged or not, so the spans on both sides buckle as one. Every
/// other member end holds: a support, a corner, or a third member.
///
/// `end_nodes` are the nodes at input member ends, `source_ends` the end nodes of the input
/// member each piece came from, `span_of` the span each piece is in.
fn buckling_lengths(
    end_nodes: &[DVec3],
    members: &[[usize; 2]],
    source_ends: &[[usize; 2]],
    support_nodes: &[usize],
    span_of: &[usize],
    mut span_len: Vec<f64>,
) -> Vec<f64> {
    fn root(run: &mut [usize], mut i: usize) -> usize {
        while run[i] != i {
            run[i] = run[run[i]];
            i = run[i];
        }
        i
    }
    let mut at_node: Vec<Vec<usize>> = vec![Vec::new(); end_nodes.len()];
    for (mi, &[a, b]) in members.iter().enumerate() {
        for n in [a, b] {
            if let Some(list) = at_node.get_mut(n) {
                list.push(mi);
            }
        }
    }
    let mut run: Vec<usize> = (0..span_len.len()).collect();
    for (n, list) in at_node.iter().enumerate() {
        let &[m1, m2] = list.as_slice() else { continue };
        if support_nodes.contains(&n) {
            continue;
        }
        // Directions of the whole input members: a piece can be so short that a load point within
        // the tolerance of the axis turns it.
        let away = |mi: usize| {
            let [a, b] = source_ends[mi];
            (end_nodes[if a == n { b } else { a }] - end_nodes[n]).normalize()
        };
        let (d1, d2) = (away(m1), away(m2));
        if d1.dot(d2) < 0.0 && d1.cross(d2).length() <= STRAIGHT_SIN {
            let (r1, r2) = (root(&mut run, span_of[m1]), root(&mut run, span_of[m2]));
            if r1 != r2 {
                run[r2] = r1;
                span_len[r1] += span_len[r2];
            }
        }
    }
    span_of.iter().map(|&s| span_len[root(&mut run, s)]).collect()
}

/// Run a linear-elastic analysis of a 3D frame with rigid joints.
pub fn analyze_frame(input: &FrameInput) -> Result<FrameResult> {
    Ok(analyze_frame_sets(input, &[FrameLoadSet::default()])?.swap_remove(0))
}

/// Run [`analyze_frame`] once per load set, each time with the loads of `input` and of the set.
///
/// The load points of every set split the members they lie on, so nodes and members are the same
/// in every result.
pub fn analyze_frame_sets(input: &FrameInput, sets: &[FrameLoadSet]) -> Result<Vec<FrameResult>> {
    if input.members.is_empty() {
        return Err(invalid("frame analysis needs at least one member"));
    }
    let tol = input.tolerance_m;
    if !(tol.is_finite() && tol > 0.0) {
        return Err(invalid(format!("frame tolerance must be > 0, got {tol}")));
    }
    for (i, m) in input.members.iter().enumerate() {
        let s = &m.section;
        for (v, label) in [
            (s.area_m2, "area"),
            (s.iy_m4, "second moment of area Iy"),
            (s.iz_m4, "second moment of area Iz"),
            (s.j_m4, "torsion constant"),
            (s.wy_m3, "section modulus Wy"),
            (s.wz_m3, "section modulus Wz"),
            (s.e_modulus_pa, "Young's modulus"),
            (s.g_modulus_pa, "shear modulus"),
            (s.yield_pa, "yield stress"),
        ] {
            check_positive(v, label, i)?;
        }
        if !(s.density_kg_m3.is_finite() && s.density_kg_m3 >= 0.0) {
            return Err(invalid(format!("density must be >= 0 for member {i}")));
        }
        if !m.ends[0].is_finite() || !m.ends[1].is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "frame member end point" });
        }
        if !m.up.is_finite() || m.up == DVec3::ZERO {
            return Err(invalid(format!("up vector of member {i} must be a finite, non-zero vector")));
        }
        if !m.line_load_n_m.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "frame line load" });
        }
    }
    for set in sets {
        let n = set.line_loads_n_m.len();
        if n != 0 && n != input.members.len() {
            return Err(invalid(format!("{}{n} line loads for {} members", set.label(), input.members.len())));
        }
        if !set.self_weight.is_finite() || set.line_loads_n_m.iter().any(|w| !w.is_finite()) {
            return Err(CoreError::NonFiniteCoordinate { context: "frame line load" });
        }
    }

    // 1. Merge end points into nodes.
    let mut index = NodeIndex::new(tol);
    let mut raw: Vec<[usize; 2]> = Vec::with_capacity(input.members.len());
    for (si, m) in input.members.iter().enumerate() {
        let ia = index.insert(m.ends[0]);
        let ib = index.insert(m.ends[1]);
        if ia == ib {
            return Err(invalid(format!(
                "member {si} is shorter than the tolerance ({tol} m); its ends merge into one node"
            )));
        }
        raw.push([ia, ib]);
    }
    let end_nodes = index.nodes.len();

    // 2. Support and load points inside a member become nodes too. Supports go first, so nodes
    // from `holding_nodes` on only carry a load and don't hold the member against buckling.
    let mut holding_nodes = end_nodes;
    let load_points = input.loads.iter().chain(sets.iter().flat_map(|s| &s.loads)).map(|l| l.point);
    let extra = input.supports.iter().map(|s| s.point).chain(load_points);
    for (i, p) in extra.enumerate() {
        if !p.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "frame support or load point" });
        }
        if index.find(p).is_some() {
            continue;
        }
        let on_member = raw.iter().any(|&[a, b]| {
            let (pa, pb) = (index.nodes[a], index.nodes[b]);
            let axis = pb - pa;
            let t = (p - pa).dot(axis) / axis.length_squared();
            t > 0.0 && t < 1.0 && (pa + axis * t).distance(p) <= tol
        });
        if on_member {
            index.insert(p);
            if i < input.supports.len() {
                holding_nodes = index.nodes.len();
            }
        }
    }
    let nodes = index.nodes.clone();

    // 3. Split members at nodes on their interior.
    let mut members: Vec<[usize; 2]> = Vec::new();
    let mut member_source: Vec<usize> = Vec::new();
    let mut member_release: Vec<[bool; 2]> = Vec::new();
    // Pieces between two holding nodes of one input member form a span: the span each piece is in,
    // and the length of each span. Step 5 joins spans that continue in a straight line.
    let mut span_of: Vec<usize> = Vec::new();
    let mut span_len: Vec<f64> = Vec::new();
    for (si, &[ia, ib]) in raw.iter().enumerate() {
        let (pa, pb) = (nodes[ia], nodes[ib]);
        let axis = pb - pa;
        let len2 = axis.length_squared();
        let candidates = if input.split_at_nodes { 0 } else { end_nodes };
        let mut stops: Vec<(f64, usize)> = Vec::new();
        for (k, &p) in nodes.iter().enumerate().skip(candidates) {
            if k == ia || k == ib {
                continue;
            }
            let t = (p - pa).dot(axis) / len2;
            if t > 0.0 && t < 1.0 && (pa + axis * t).distance(p) <= tol {
                stops.push((t, k));
            }
        }
        stops.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut prev = ia;
        let mut held_at = 0.0;
        for (t, k) in stops.into_iter().chain(std::iter::once((1.0, ib))) {
            if k != prev {
                let rel = input.members[si].release;
                member_release.push([rel[0] && prev == ia, rel[1] && k == ib]);
                members.push([prev, k]);
                member_source.push(si);
            }
            prev = k;
            if k < holding_nodes {
                span_of.resize(members.len(), span_len.len());
                span_len.push((t - held_at) * len2.sqrt());
                held_at = t;
            }
        }
    }
    {
        let mut seen = HashMap::new();
        for (mi, &[a, b]) in members.iter().enumerate() {
            if let Some(prev) = seen.insert((a.min(b), a.max(b)), mi) {
                return Err(invalid(format!(
                    "members from input {} and {} overlap between nodes at {} and {}; remove the duplicate",
                    member_source[prev], member_source[mi], nodes[a], nodes[b]
                )));
            }
        }
    }

    let n_nodes = nodes.len();
    let n_dof = 6 * n_nodes;
    // Rotations are solved as rotation x `char_len` (metres), so every unknown has the same
    // units and the 6 x 6 node blocks can be compared by their eigenvalues.
    let char_len = members.iter().map(|&[a, b]| nodes[a].distance(nodes[b])).sum::<f64>() / members.len() as f64;
    let scale = |dof: usize| if dof % 6 < 3 { 1.0 } else { 1.0 / char_len };

    // 4. Supports.
    let mut restrained = vec![false; n_dof];
    let mut support_nodes: Vec<usize> = Vec::with_capacity(input.supports.len());
    for (si, s) in input.supports.iter().enumerate() {
        let node = index.find(s.point).ok_or_else(|| {
            invalid(format!(
                "support {si} at {} is not on any member within the tolerance ({tol} m)",
                s.point
            ))
        })?;
        if support_nodes.contains(&node) {
            return Err(invalid(format!(
                "support {si} at {} repeats a node that already has a support",
                s.point
            )));
        }
        support_nodes.push(node);
        for a in 0..6 {
            if s.fixed[a] {
                restrained[6 * node + a] = true;
            }
        }
    }
    if support_nodes.is_empty() {
        return Err(invalid("frame analysis needs at least one support"));
    }

    // 5. Euler length of each piece: its span plus the spans that continue it in a straight line.
    let end_node_pairs: Vec<[usize; 2]> = member_source.iter().map(|&si| raw[si]).collect();
    let buckling_len = buckling_lengths(&nodes[..end_nodes], &members, &end_node_pairs, &support_nodes, &span_of, span_len);

    // 6. Member models, and the loads of each set on them and on the nodes.
    let models: Vec<MemberModel> = members
        .iter()
        .enumerate()
        .map(|(mi, &[a, b])| {
            let src = &input.members[member_source[mi]];
            let axes = member_axes(nodes[a], nodes[b], src.up);
            MemberModel::new(nodes[a].distance(nodes[b]), axes, &src.section, member_release[mi])
        })
        .collect();
    let applied = sets
        .iter()
        .map(|set| {
            // Point loads, unscaled for the reactions.
            let mut nodal = vec![0.0f64; n_dof];
            for (li, l) in input.loads.iter().chain(&set.loads).enumerate() {
                if !l.force_n.is_finite() || !l.moment_nm.is_finite() {
                    return Err(CoreError::NonFiniteCoordinate { context: "frame load vector" });
                }
                let node = index.find(l.point).ok_or_else(|| {
                    invalid(format!(
                        "{}load {li} at {} is not on any member within the tolerance ({tol} m)",
                        set.label(),
                        l.point
                    ))
                })?;
                for a in 0..3 {
                    nodal[6 * node + a] += l.force_n[a];
                    nodal[6 * node + 3 + a] += l.moment_nm[a];
                }
            }
            let own_weight = if input.self_weight { 1.0 + set.self_weight } else { set.self_weight };
            let mut force = nodal.clone();
            let mut on_members = Vec::with_capacity(members.len());
            for (mi, &[a, b]) in members.iter().enumerate() {
                let src = &input.members[member_source[mi]];
                let mut w = src.line_load_n_m;
                if let Some(extra) = set.line_loads_n_m.get(member_source[mi]) {
                    w += *extra;
                }
                if own_weight != 0.0 {
                    w.z -= src.section.density_kg_m3 * src.section.area_m2 * GRAVITY_M_S2 * own_weight;
                }
                let load = models[mi].load(w);
                let p = models[mi].global_loads(&load);
                for (k, &node) in [a, b].iter().enumerate() {
                    for d in 0..6 {
                        force[6 * node + d] += p[6 * k + d];
                    }
                }
                on_members.push(load);
            }
            let scaled = (0..n_dof).map(|g| force[g] * scale(g)).collect();
            Ok(AppliedLoads { nodal, on_members, scaled })
        })
        .collect::<Result<Vec<_>>>()?;

    // 7. Scaled global member matrices and node blocks.
    let member_kg: Vec<Mat12> = models
        .iter()
        .zip(&members)
        .map(|(m, &[a, b])| {
            let mut g = m.global_stiffness();
            let dofs: Vec<usize> = (0..12).map(|i| 6 * [a, b][i / 6] + i % 6).collect();
            for i in 0..12 {
                for j in 0..12 {
                    g[i][j] *= scale(dofs[i]) * scale(dofs[j]);
                }
            }
            g
        })
        .collect();
    let mut blocks = vec![[[0.0f64; 6]; 6]; n_nodes];
    for (g, &[a, b]) in member_kg.iter().zip(&members) {
        for (k, &node) in [a, b].iter().enumerate() {
            for i in 0..6 {
                for j in 0..6 {
                    blocks[node][i][j] += g[6 * k + i][6 * k + j];
                }
            }
        }
    }
    let max_diag = blocks.iter().flat_map(|b| (0..6).map(move |i| b[i][i])).fold(0.0, f64::max);
    if !(max_diag.is_finite() && max_diag > 0.0) {
        return Err(invalid("frame stiffness is not finite; check the section values"));
    }

    // 8. Restrain node directions that nothing stiffens (unless loaded).
    let mut auto_restrained = 0;
    let mut springs: Vec<(usize, [f64; 6])> = Vec::new();
    for node in 0..n_nodes {
        let mut block = blocks[node];
        for a in 0..6 {
            if restrained[6 * node + a] {
                block[a][a] += max_diag;
            }
        }
        let (vals, vecs) = symmetric_eigen6(block);
        for (val, dir) in vals.into_iter().zip(vecs) {
            if val > 1e-12 * max_diag {
                continue;
            }
            let norm = dir.iter().map(|x| x * x).sum::<f64>().sqrt();
            let dir = dir.map(|x| x / norm);
            for (set, loads) in sets.iter().zip(&applied) {
                let load = &loads.scaled[6 * node..6 * node + 6];
                let load_len = load.iter().map(|x| x * x).sum::<f64>().sqrt();
                let along: f64 = (0..6).map(|i| load[i] * dir[i]).sum();
                if along.abs() > 1e-9 * load_len {
                    return Err(mechanism_at(&set.label(), nodes[node], &dir));
                }
            }
            if let Some(a) = (0..6).find(|&a| dir[a].abs() > 1.0 - 1e-12) {
                restrained[6 * node + a] = true;
            } else {
                springs.push((node, dir));
            }
            auto_restrained += 1;
        }
    }

    // 9. Number free DOFs in RCM node order and build the profile.
    let order = rcm_order(n_nodes, &members);
    let mut slot = vec![usize::MAX; n_dof];
    let mut free: Vec<usize> = Vec::new();
    for &node in &order {
        for d in 0..6 {
            let g = 6 * node + d;
            if !restrained[g] {
                slot[g] = free.len();
                free.push(g);
            }
        }
    }
    let nf = free.len();
    let mut first = (0..nf).collect::<Vec<usize>>();
    let node_slots = |node: usize, slot: &[usize]| (0..6).map(|d| slot[6 * node + d]).filter(|&s| s != usize::MAX).collect::<Vec<_>>();
    for node in 0..n_nodes {
        let own = node_slots(node, &slot);
        if let Some(&lo) = own.iter().min() {
            for &r in &own {
                first[r] = first[r].min(lo);
            }
        }
    }
    for &[a, b] in &members {
        let both: Vec<usize> = node_slots(a, &slot).into_iter().chain(node_slots(b, &slot)).collect();
        if let Some(&lo) = both.iter().min() {
            for &r in &both {
                first[r] = first[r].min(lo);
            }
        }
    }
    let mut ptr = Vec::with_capacity(nf + 1);
    let mut total = 0usize;
    for r in 0..nf {
        ptr.push(total);
        total += r - first[r] + 1;
    }
    ptr.push(total);
    if total > MAX_PROFILE_ENTRIES {
        return Err(invalid(format!(
            "frame is too large for the solver: {nf} free degrees of freedom need {total} matrix entries (at most {MAX_PROFILE_ENTRIES})"
        )));
    }
    let at = |r: usize, c: usize| ptr[r] + (c - first[r]);
    let mut sky = vec![0.0f64; total];
    for (g, &[a, b]) in member_kg.iter().zip(&members) {
        let dofs: Vec<usize> = (0..12).map(|i| slot[6 * [a, b][i / 6] + i % 6]).collect();
        for i in 0..12 {
            for j in 0..12 {
                let (r, c) = (dofs[i], dofs[j]);
                if r != usize::MAX && c != usize::MAX && c <= r {
                    sky[at(r, c)] += g[i][j];
                }
            }
        }
    }
    for (node, dir) in &springs {
        for i in 0..6 {
            for j in 0..6 {
                let (r, c) = (slot[6 * node + i], slot[6 * node + j]);
                if r != usize::MAX && c != usize::MAX && c <= r {
                    sky[at(r, c)] += max_diag * dir[i] * dir[j];
                }
            }
        }
    }

    // 10. Profile Cholesky factorisation.
    for i in 0..nf {
        for j in first[i]..=i {
            let k0 = first[i].max(first[j]);
            let mut s = sky[at(i, j)];
            let (ri, rj) = (at(i, k0), at(j, k0));
            for k in 0..(j - k0) {
                s -= sky[ri + k] * sky[rj + k];
            }
            if j < i {
                sky[at(i, j)] = s / sky[at(j, j)];
            } else {
                if s.is_nan() || s <= 1e-10 * max_diag {
                    let g = free[i];
                    return Err(invalid(format!(
                        "the frame is a mechanism: it can move without bending or stretching any member (first found at node {} in {}); add a member, a brace or a support, or remove a release",
                        nodes[g / 6],
                        DOF_NAMES[g % 6]
                    )));
                }
                sky[at(i, i)] = s.sqrt();
            }
        }
    }

    // 11. Solve for each load set and work out the results.
    let split = SplitFrame {
        input,
        nodes,
        members,
        member_source,
        models,
        buckling_len,
        support_nodes,
        auto_restrained_dofs: auto_restrained,
    };
    let mut results = Vec::with_capacity(sets.len());
    for loads in &applied {
        let mut x: Vec<f64> = free.iter().map(|&g| loads.scaled[g]).collect();
        for i in 0..nf {
            let mut v = x[i];
            for c in first[i]..i {
                v -= sky[at(i, c)] * x[c];
            }
            x[i] = v / sky[at(i, i)];
        }
        for i in (0..nf).rev() {
            x[i] /= sky[at(i, i)];
            let xi = x[i];
            for c in first[i]..i {
                x[c] -= sky[at(i, c)] * xi;
            }
        }
        let mut u = vec![0.0f64; n_dof];
        for (r, &g) in free.iter().enumerate() {
            u[g] = x[r] * scale(g);
        }
        results.push(split.result(loads, &u));
    }
    Ok(results)
}

/// The loads of one set, ready for the solver.
struct AppliedLoads {
    /// Point loads and moments per DOF.
    nodal: Vec<f64>,
    on_members: Vec<MemberLoad>,
    /// Every load per DOF, member loads included, scaled like the unknowns.
    scaled: Vec<f64>,
}

/// A frame split at its nodes, for working out results from displacements.
struct SplitFrame<'a> {
    input: &'a FrameInput,
    nodes: Vec<DVec3>,
    members: Vec<[usize; 2]>,
    member_source: Vec<usize>,
    models: Vec<MemberModel>,
    buckling_len: Vec<f64>,
    support_nodes: Vec<usize>,
    auto_restrained_dofs: usize,
}

impl SplitFrame<'_> {
    /// End forces, internal forces and deflections along each member, utilisation and reactions
    /// for the displacements `u`.
    fn result(&self, loads: &AppliedLoads, u: &[f64]) -> FrameResult {
        let displacements: Vec<DVec3> = (0..self.nodes.len()).map(|n| DVec3::from_slice(&u[6 * n..6 * n + 3])).collect();
        let rotations: Vec<DVec3> = (0..self.nodes.len()).map(|n| DVec3::from_slice(&u[6 * n + 3..6 * n + 6])).collect();
        let mut node_force = vec![0.0f64; u.len()];
        let mut result = FrameResult {
            nodes: self.nodes.clone(),
            members: self.members.clone(),
            member_source: self.member_source.clone(),
            axes: self.models.iter().map(|m| m.axes).collect(),
            displacements,
            rotations,
            stations: Vec::with_capacity(self.members.len()),
            station_displacements: Vec::with_capacity(self.members.len()),
            axial_n: Vec::new(),
            shear_y_n: Vec::new(),
            shear_z_n: Vec::new(),
            torsion_nm: Vec::new(),
            moment_y_nm: Vec::new(),
            moment_z_nm: Vec::new(),
            stress_pa: Vec::new(),
            utilization: Vec::new(),
            reactions_n: Vec::new(),
            reaction_moments_nm: Vec::new(),
            auto_restrained_dofs: self.auto_restrained_dofs,
        };
        for (mi, &[a, b]) in self.members.iter().enumerate() {
            let (model, load) = (&self.models[mi], &loads.on_members[mi]);
            let s = &self.input.members[self.member_source[mi]].section;
            let mut dg = [0.0; 12];
            dg[..6].copy_from_slice(&u[6 * a..6 * a + 6]);
            dg[6..].copy_from_slice(&u[6 * b..6 * b + 6]);
            let (d, f) = model.end_forces(load, &dg);
            // Forces on the nodes from this member, for the reactions.
            for (k, &node) in [a, b].iter().enumerate() {
                for blk in 0..2 {
                    let v = DVec3::from_slice(&f[6 * k + 3 * blk..6 * k + 3 * blk + 3]);
                    let g = model.axes[0] * v.x + model.axes[1] * v.y + model.axes[2] * v.z;
                    for c in 0..3 {
                        node_force[6 * node + 3 * blk + c] += g[c];
                    }
                }
            }
            let l = model.len;
            let mut xs: Vec<f64> = (0..FRAME_STATIONS).map(|i| l * i as f64 / (FRAME_STATIONS - 1) as f64).collect();
            let w = load.w_local;
            // Where shear is zero under a line load, the moment peaks.
            for (fv, wv) in [(f[2], w.z), (f[1], w.y)] {
                if wv != 0.0 {
                    let xp = -fv / wv;
                    if xp > 1e-9 * l && xp < l * (1.0 - 1e-9) {
                        xs.push(xp);
                    }
                }
            }
            xs.sort_by(f64::total_cmp);
            xs.dedup_by(|p, q| (*p - *q).abs() <= 1e-12 * l);
            let stations: Vec<Station> = xs.iter().map(|&x| MemberModel::station(load, &f, x)).collect();
            let disp: Vec<DVec3> = xs
                .iter()
                .map(|&x| {
                    let dl = model.local_displacement(load, s, &d, x);
                    model.axes[0] * dl.x + model.axes[1] * dl.y + model.axes[2] * dl.z
                })
                .collect();
            let largest = |get: fn(&Station) -> f64| {
                stations.iter().map(get).fold(0.0f64, |m, v| if v.abs() > m.abs() { v } else { m })
            };
            let stress = stations
                .iter()
                .map(|st| st.n.abs() / s.area_m2 + st.my.abs() / s.wy_m3 + st.mz.abs() / s.wz_m3)
                .fold(0.0, f64::max);
            let mut util = stress / s.yield_pa;
            let min_n = stations.iter().map(|st| st.n).fold(0.0, f64::min);
            if min_n < 0.0 {
                let n_cr = PI * PI * s.e_modulus_pa * s.iy_m4.min(s.iz_m4) / self.buckling_len[mi].powi(2);
                util = util.max(-min_n / n_cr);
            }
            result.axial_n.push(largest(|st| st.n));
            result.shear_y_n.push(largest(|st| st.vy));
            result.shear_z_n.push(largest(|st| st.vz));
            result.torsion_nm.push(largest(|st| st.t));
            result.moment_y_nm.push(largest(|st| st.my));
            result.moment_z_nm.push(largest(|st| st.mz));
            result.stress_pa.push(stress);
            result.utilization.push(util);
            result.stations.push(stations);
            result.station_displacements.push(disp);
        }

        // Reactions balance the member end forces and the point loads at each support node.
        for (&node, support) in self.support_nodes.iter().zip(&self.input.supports) {
            let mut r = [0.0; 6];
            for (c, rc) in r.iter_mut().enumerate() {
                if support.fixed[c] {
                    let g = 6 * node + c;
                    *rc = node_force[g] - loads.nodal[g];
                }
            }
            result.reactions_n.push(DVec3::new(r[0], r[1], r[2]));
            result.reaction_moments_nm.push(DVec3::new(r[3], r[4], r[5]));
        }
        result
    }
}

#[cfg(test)]
mod tests;
