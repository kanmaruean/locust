//! Linear-elastic 3D truss analysis (direct stiffness method), in the spirit of Karamba.
//!
//! Every member is a pin-ended bar that carries axial force only. The solver works in SI units
//! (metres, newtons, pascals); callers convert from model units before building a [`TrussInput`].
//!
//! Pipeline: merge segment end points into nodes (within `tolerance`), split any member that
//! passes through another node, map supports and point loads onto nodes, restrain directions
//! that no member stiffens, in any orientation (and that carry no load, e.g. the out-of-plane
//! direction of a planar truss), assemble the stiffness matrix of the free degrees of freedom, solve
//! `K u = F` by Cholesky factorisation, then recover axial forces, stresses, utilisation and
//! support reactions.

use std::collections::HashMap;
use std::f64::consts::PI;

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::Mesh;

/// Standard gravity used for self-weight, in m/s².
pub const GRAVITY_M_S2: f64 = 9.81;

/// Largest number of free degrees of freedom the dense solver accepts (a 3000 x 3000 matrix is
/// about 72 MB).
pub const MAX_FREE_DOFS: usize = 3000;

/// Cross-section and material of one member, in SI units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrussSection {
    /// Cross-section area in m².
    pub area_m2: f64,
    /// Young's modulus in Pa.
    pub e_modulus_pa: f64,
    /// Yield (design) stress in Pa, used for utilisation.
    pub yield_pa: f64,
    /// Second moment of area in m⁴ for an Euler buckling check of members in compression.
    /// `0.0` skips the buckling check.
    pub inertia_m4: f64,
    /// Material density in kg/m³, used only when self-weight is on.
    pub density_kg_m3: f64,
}

/// Input to [`analyze_truss`]. All coordinates in metres, forces in newtons.
#[derive(Debug, Clone)]
pub struct TrussInput {
    /// Straight members as `[start, end]`.
    pub segments: Vec<[DVec3; 2]>,
    /// One section per segment.
    pub sections: Vec<TrussSection>,
    /// Support points with fixity per global axis `[x, y, z]` (`true` = restrained).
    pub supports: Vec<(DVec3, [bool; 3])>,
    /// Point loads as `(point, force_n)`.
    pub loads: Vec<(DVec3, DVec3)>,
    /// Add each member's own weight (half to each end node), acting in -Z.
    pub self_weight: bool,
    /// Distance in metres within which points count as the same node.
    pub tolerance_m: f64,
    /// Split members at nodes that lie on them (so a brace ending mid-span is connected).
    pub split_at_nodes: bool,
}

/// Result of [`analyze_truss`]. All values in SI units.
#[derive(Debug, Clone)]
pub struct TrussResult {
    /// Node positions in metres.
    pub nodes: Vec<DVec3>,
    /// Members as node index pairs (after splitting).
    pub members: Vec<[usize; 2]>,
    /// For each member, the index of the input segment it came from.
    pub member_source: Vec<usize>,
    /// Node displacements in metres.
    pub displacements: Vec<DVec3>,
    /// Axial force per member in newtons, tension positive.
    pub axial_forces_n: Vec<f64>,
    /// Axial stress per member in pascals, tension positive.
    pub stresses_pa: Vec<f64>,
    /// Utilisation per member: `max(|stress| / yield, compression / Euler load)`.
    pub utilization: Vec<f64>,
    /// Reaction force at each input support, in newtons.
    pub reactions_n: Vec<DVec3>,
    /// Node directions that no member stiffens and that were restrained automatically.
    pub auto_restrained_dofs: usize,
}

impl TrussResult {
    pub fn max_displacement_m(&self) -> f64 {
        self.displacements.iter().map(|d| d.length()).fold(0.0, f64::max)
    }

    pub fn max_utilization(&self) -> f64 {
        self.utilization.iter().copied().fold(0.0, f64::max)
    }
}

fn invalid(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Spatial hash that merges points closer than `tol` into one node.
pub(crate) struct NodeIndex {
    tol: f64,
    cells: HashMap<[i64; 3], Vec<usize>>,
    pub(crate) nodes: Vec<DVec3>,
}

impl NodeIndex {
    pub(crate) fn new(tol: f64) -> Self {
        Self { tol, cells: HashMap::new(), nodes: Vec::new() }
    }

    fn cell(&self, p: DVec3) -> [i64; 3] {
        let s = p / self.tol;
        [s.x.floor() as i64, s.y.floor() as i64, s.z.floor() as i64]
    }

    pub(crate) fn find(&self, p: DVec3) -> Option<usize> {
        let c = self.cell(p);
        let mut best: Option<(usize, f64)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(list) = self.cells.get(&[
                        c[0].saturating_add(dx),
                        c[1].saturating_add(dy),
                        c[2].saturating_add(dz),
                    ]) {
                        for &i in list {
                            let d = self.nodes[i].distance(p);
                            if d <= self.tol && best.is_none_or(|(_, bd)| d < bd) {
                                best = Some((i, d));
                            }
                        }
                    }
                }
            }
        }
        best.map(|(i, _)| i)
    }

    pub(crate) fn insert(&mut self, p: DVec3) -> usize {
        if let Some(i) = self.find(p) {
            return i;
        }
        let i = self.nodes.len();
        self.nodes.push(p);
        let c = self.cell(p);
        self.cells.entry(c).or_default().push(i);
        i
    }
}

fn check_positive(x: f64, label: &str, idx: usize) -> Result<()> {
    if !(x.is_finite() && x > 0.0) {
        return Err(invalid(format!("{label} must be > 0 for member {idx}, got {x}")));
    }
    Ok(())
}

fn axis_name(a: usize) -> &'static str {
    ["x", "y", "z"][a]
}

/// Run a linear-elastic analysis of a pin-jointed 3D truss.
pub fn analyze_truss(input: &TrussInput) -> Result<TrussResult> {
    if input.segments.is_empty() {
        return Err(invalid("truss analysis needs at least one member"));
    }
    if input.sections.len() != input.segments.len() {
        return Err(invalid(format!(
            "truss analysis has {} sections for {} members",
            input.sections.len(),
            input.segments.len()
        )));
    }
    let tol = input.tolerance_m;
    if !(tol.is_finite() && tol > 0.0) {
        return Err(invalid(format!("truss tolerance must be > 0, got {tol}")));
    }
    for (i, s) in input.sections.iter().enumerate() {
        check_positive(s.area_m2, "area", i)?;
        check_positive(s.e_modulus_pa, "Young's modulus", i)?;
        check_positive(s.yield_pa, "yield stress", i)?;
        if !(s.inertia_m4.is_finite() && s.inertia_m4 >= 0.0) {
            return Err(invalid(format!("second moment of area must be >= 0 for member {i}")));
        }
        if !(s.density_kg_m3.is_finite() && s.density_kg_m3 >= 0.0) {
            return Err(invalid(format!("density must be >= 0 for member {i}")));
        }
    }

    // 1. Merge end points into nodes.
    let mut index = NodeIndex::new(tol);
    let mut raw: Vec<([usize; 2], usize)> = Vec::with_capacity(input.segments.len());
    for (si, [a, b]) in input.segments.iter().enumerate() {
        if !a.is_finite() || !b.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "truss member end point" });
        }
        let ia = index.insert(*a);
        let ib = index.insert(*b);
        if ia == ib {
            return Err(invalid(format!(
                "member {si} is shorter than the tolerance ({tol} m); its ends merge into one node"
            )));
        }
        raw.push(([ia, ib], si));
    }

    // 2. Split members at nodes lying on their interior.
    let nodes = index.nodes.clone();
    let mut members: Vec<[usize; 2]> = Vec::new();
    let mut member_source: Vec<usize> = Vec::new();
    for ([ia, ib], si) in raw {
        let (pa, pb) = (nodes[ia], nodes[ib]);
        let axis = pb - pa;
        let len2 = axis.length_squared();
        let mut stops: Vec<(f64, usize)> = Vec::new();
        if input.split_at_nodes {
            for (k, &p) in nodes.iter().enumerate() {
                if k == ia || k == ib {
                    continue;
                }
                let t = (p - pa).dot(axis) / len2;
                if t <= 0.0 || t >= 1.0 {
                    continue;
                }
                if (pa + axis * t).distance(p) <= tol {
                    stops.push((t, k));
                }
            }
            stops.sort_by(|x, y| x.0.total_cmp(&y.0));
        }
        let mut prev = ia;
        for (_, k) in stops.into_iter().chain(std::iter::once((1.0, ib))) {
            if k != prev {
                members.push([prev, k]);
                member_source.push(si);
            }
            prev = k;
        }
    }

    // Reject duplicate members, which would double the stiffness silently.
    {
        let mut seen = HashMap::new();
        for (mi, &[a, b]) in members.iter().enumerate() {
            let key = (a.min(b), a.max(b));
            if let Some(prev) = seen.insert(key, mi) {
                return Err(invalid(format!(
                    "members from input {} and {} overlap between nodes at {} and {}; remove the duplicate",
                    member_source[prev], member_source[mi], nodes[a], nodes[b]
                )));
            }
        }
    }

    let n_nodes = nodes.len();
    let n_dof = 3 * n_nodes;

    // 3. Supports.
    let mut restrained = vec![false; n_dof];
    let mut support_nodes = Vec::with_capacity(input.supports.len());
    for (si, (p, fix)) in input.supports.iter().enumerate() {
        let node = index.find(*p).ok_or_else(|| {
            invalid(format!(
                "support {si} at {p} is not at any member end within the tolerance ({tol} m)"
            ))
        })?;
        if support_nodes.contains(&node) {
            return Err(invalid(format!("support {si} at {p} repeats a node that already has a support")));
        }
        support_nodes.push(node);
        for a in 0..3 {
            if fix[a] {
                restrained[3 * node + a] = true;
            }
        }
    }
    if support_nodes.is_empty() {
        return Err(invalid("truss analysis needs at least one support"));
    }

    // 4. Loads.
    let mut force = vec![0.0f64; n_dof];
    for (li, (p, f)) in input.loads.iter().enumerate() {
        if !f.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "truss load vector" });
        }
        let node = index.find(*p).ok_or_else(|| {
            invalid(format!(
                "load {li} at {p} is not at any member end within the tolerance ({tol} m)"
            ))
        })?;
        for a in 0..3 {
            force[3 * node + a] += f[a];
        }
    }
    if input.self_weight {
        for (mi, &[a, b]) in members.iter().enumerate() {
            let s = input.sections[member_source[mi]];
            let w = s.density_kg_m3 * s.area_m2 * nodes[a].distance(nodes[b]) * GRAVITY_M_S2;
            force[3 * a + 2] -= 0.5 * w;
            force[3 * b + 2] -= 0.5 * w;
        }
    }

    // 5. Member stiffnesses and each node's 3x3 diagonal block of the global stiffness matrix.
    let mut blocks = vec![[[0.0f64; 3]; 3]; n_nodes];
    let mut member_k = Vec::with_capacity(members.len());
    for (mi, &[a, b]) in members.iter().enumerate() {
        let s = input.sections[member_source[mi]];
        let d = nodes[b] - nodes[a];
        let len = d.length();
        let c = d / len;
        let ea_l = s.e_modulus_pa * s.area_m2 / len;
        member_k.push((c, ea_l, len));
        for node in [a, b] {
            for i in 0..3 {
                for j in 0..3 {
                    blocks[node][i][j] += ea_l * c[i] * c[j];
                }
            }
        }
    }

    // 6. Restrain directions no member stiffens (unless loaded).
    let max_diag = blocks.iter().flat_map(|b| [b[0][0], b[1][1], b[2][2]]).fold(0.0, f64::max);
    let mut auto_restrained = 0;
    let mut springs = Vec::new();
    for node in 0..n_nodes {
        let mut block = blocks[node];
        for a in 0..3 {
            if restrained[3 * node + a] {
                block[a][a] += max_diag;
            }
        }
        let (vals, vecs) = symmetric_eigen3(block);
        let load = DVec3::from_slice(&force[3 * node..3 * node + 3]);
        for (val, vec) in vals.into_iter().zip(vecs) {
            if val > 1e-12 * max_diag {
                continue;
            }
            let dir = DVec3::from_array(vec).normalize();
            // Relative: round-off in an oblique eigenvector would read as a load under an exact test.
            if load.dot(dir).abs() > 1e-9 * load.length() {
                return Err(planar_node_mechanism(nodes[node], dir));
            }
            if let Some(a) = (0..3).find(|&a| dir[a].abs() > 1.0 - 1e-12) {
                restrained[3 * node + a] = true;
            } else {
                for i in 0..3 {
                    for j in 0..3 {
                        blocks[node][i][j] += max_diag * dir[i] * dir[j];
                    }
                }
                springs.push((node, dir));
            }
            auto_restrained += 1;
        }
    }

    // 7. Solve the reduced system by Cholesky factorisation.
    let free: Vec<usize> = (0..n_dof).filter(|&i| !restrained[i]).collect();
    let nf = free.len();
    if nf > MAX_FREE_DOFS {
        return Err(invalid(format!(
            "truss has {nf} free degrees of freedom; the solver handles at most {MAX_FREE_DOFS}"
        )));
    }
    let mut slot = vec![None; n_dof];
    for (r, &g) in free.iter().enumerate() {
        slot[g] = Some(r);
    }
    let mut u = vec![0.0f64; n_dof];
    if nf > 0 {
        let mut l = vec![0.0f64; nf * nf];
        for (mi, &[a, b]) in members.iter().enumerate() {
            let (c, ea_l, _) = member_k[mi];
            let dofs = [3 * a, 3 * a + 1, 3 * a + 2, 3 * b, 3 * b + 1, 3 * b + 2];
            for i in 0..6 {
                for j in 0..6 {
                    if let (Some(r), Some(col)) = (slot[dofs[i]], slot[dofs[j]])
                        && r >= col
                    {
                        let sign = if (i < 3) == (j < 3) { 1.0 } else { -1.0 };
                        l[r * nf + col] += sign * ea_l * c[i % 3] * c[j % 3];
                    }
                }
            }
        }
        for &(node, dir) in &springs {
            for i in 0..3 {
                for j in 0..3 {
                    if let (Some(r), Some(col)) = (slot[3 * node + i], slot[3 * node + j])
                        && r >= col
                    {
                        l[r * nf + col] += max_diag * dir[i] * dir[j];
                    }
                }
            }
        }
        for j in 0..nf {
            let mut diag = l[j * nf + j];
            for p in 0..j {
                diag -= l[j * nf + p] * l[j * nf + p];
            }
            if diag <= 1e-10 * max_diag {
                let g = free[j];
                let node = g / 3;
                let node_restrained = &restrained[3 * node..3 * node + 3];
                return Err(match local_mechanism(blocks[node], node_restrained, max_diag) {
                    Some(dir) => planar_node_mechanism(nodes[node], dir),
                    None => invalid(format!(
                        "the truss is a mechanism: it can move without stretching any member (first found at node {} in {}); add a brace or a support",
                        nodes[node],
                        axis_name(g % 3)
                    )),
                });
            }
            let diag = diag.sqrt();
            l[j * nf + j] = diag;
            for i in (j + 1)..nf {
                let mut v = l[i * nf + j];
                for p in 0..j {
                    v -= l[i * nf + p] * l[j * nf + p];
                }
                l[i * nf + j] = v / diag;
            }
        }
        let mut y = vec![0.0f64; nf];
        for i in 0..nf {
            let mut v = force[free[i]];
            for p in 0..i {
                v -= l[i * nf + p] * y[p];
            }
            y[i] = v / l[i * nf + i];
        }
        for i in (0..nf).rev() {
            let mut v = y[i];
            for p in (i + 1)..nf {
                v -= l[p * nf + i] * u[free[p]];
            }
            u[free[i]] = v / l[i * nf + i];
        }
    }

    let displacements: Vec<DVec3> = (0..n_nodes)
        .map(|n| DVec3::new(u[3 * n], u[3 * n + 1], u[3 * n + 2]))
        .collect();

    // 8. Member forces, stresses and utilisation.
    let mut axial_forces_n = Vec::with_capacity(members.len());
    let mut stresses_pa = Vec::with_capacity(members.len());
    let mut utilization = Vec::with_capacity(members.len());
    for (mi, &[a, b]) in members.iter().enumerate() {
        let s = input.sections[member_source[mi]];
        let (c, ea_l, len) = member_k[mi];
        let n = ea_l * (displacements[b] - displacements[a]).dot(c);
        let sigma = n / s.area_m2;
        let mut util = sigma.abs() / s.yield_pa;
        if n < 0.0 && s.inertia_m4 > 0.0 {
            let n_cr = PI * PI * s.e_modulus_pa * s.inertia_m4 / (len * len);
            util = util.max(-n / n_cr);
        }
        axial_forces_n.push(n);
        stresses_pa.push(sigma);
        utilization.push(util);
    }

    // 9. Reactions balance the member end forces and applied load at each support node.
    let mut internal = vec![DVec3::ZERO; n_nodes];
    for (mi, &[a, b]) in members.iter().enumerate() {
        let (c, _, _) = member_k[mi];
        // A member in tension pulls each end node towards the other end.
        internal[a] += c * axial_forces_n[mi];
        internal[b] -= c * axial_forces_n[mi];
    }
    let reactions_n = support_nodes
        .iter()
        .map(|&node| {
            let applied = DVec3::new(force[3 * node], force[3 * node + 1], force[3 * node + 2]);
            let mut r = -(internal[node] + applied);
            // Clean numerical noise on free directions.
            for a in 0..3 {
                if !restrained[3 * node + a] {
                    r[a] = 0.0;
                }
            }
            r
        })
        .collect();

    Ok(TrussResult {
        nodes,
        members,
        member_source,
        displacements,
        axial_forces_n,
        stresses_pa,
        utilization,
        reactions_n,
        auto_restrained_dofs: auto_restrained,
    })
}

fn planar_node_mechanism(node: DVec3, dir: DVec3) -> CoreError {
    invalid(format!(
        "the truss is a mechanism: node {node} can move along [{:.3}, {:.3}, {:.3}] because all its members lie in one plane or line; add a member out of that plane or a support",
        dir.x, dir.y, dir.z
    ))
}

/// If a node's own members (plus its supports) give it no stiffness in some direction, return
/// that direction. This explains the most common mechanism: a node whose members are coplanar.
fn local_mechanism(mut block: [[f64; 3]; 3], restrained: &[bool], max_diag: f64) -> Option<DVec3> {
    for (r, row) in block.iter_mut().enumerate() {
        if restrained[r] {
            row[r] += max_diag;
        }
    }
    let (vals, vecs) = symmetric_eigen3(block);
    let (i, &min) = vals.iter().enumerate().min_by(|x, y| x.1.total_cmp(y.1))?;
    (min <= 1e-9 * max_diag).then(|| DVec3::from_array(vecs[i]).normalize())
}

/// Eigenvalues and unit eigenvectors of a symmetric 3x3 matrix by cyclic Jacobi rotations.
fn symmetric_eigen3(mut a: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..50 {
        let off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
        if off <= 1e-30 {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() <= 1e-300 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for row in a.iter_mut() {
                let (x, y) = (row[p], row[q]);
                row[p] = c * x - s * y;
                row[q] = s * x + c * y;
            }
            let (rp, rq) = (a[p], a[q]);
            a[p] = [0, 1, 2].map(|i| c * rp[i] - s * rq[i]);
            a[q] = [0, 1, 2].map(|i| s * rp[i] + c * rq[i]);
            for row in v.iter_mut() {
                let (x, y) = (row[p], row[q]);
                row[p] = c * x - s * y;
                row[q] = s * x + c * y;
            }
        }
    }
    let vals = [a[0][0], a[1][1], a[2][2]];
    let vecs = [0, 1, 2].map(|i| [v[0][i], v[1][i], v[2][i]]);
    (vals, vecs)
}

/// Colour ramp for utilisation: blue at 0, green at 0.5, yellow at 0.75, red at 1,
/// and magenta above 1 (the member is overloaded).
pub fn utilization_color(util: f64) -> [u8; 3] {
    if !util.is_finite() || util > 1.0 {
        return [200, 0, 200];
    }
    let stops: [(f64, [f64; 3]); 4] = [
        (0.0, [40.0, 90.0, 220.0]),
        (0.5, [40.0, 180.0, 80.0]),
        (0.75, [240.0, 200.0, 40.0]),
        (1.0, [220.0, 40.0, 40.0]),
    ];
    let u = util.max(0.0);
    for w in stops.windows(2) {
        let ((t0, c0), (t1, c1)) = (w[0], w[1]);
        if u <= t1 {
            let f = (u - t0) / (t1 - t0);
            return [0, 1, 2].map(|i| (c0[i] + (c1[i] - c0[i]) * f).round() as u8);
        }
    }
    [220, 40, 40]
}

/// Build a display mesh with one hexagonal prism of `radius` per member, each coloured by
/// [`utilization_color`] of its value.
pub fn member_mesh(segments: &[[DVec3; 2]], utilization: &[f64], radius: f64) -> Result<Mesh> {
    if segments.len() != utilization.len() {
        return Err(invalid("member_mesh needs one utilisation value per member"));
    }
    if !(radius.is_finite() && radius > 0.0) {
        return Err(invalid(format!("member display radius must be > 0, got {radius}")));
    }
    const SIDES: usize = 6;
    let mut vertices = Vec::with_capacity(segments.len() * 2 * SIDES);
    let mut faces = Vec::with_capacity(segments.len() * 4 * SIDES);
    let mut colors = Vec::with_capacity(segments.len() * 4 * SIDES);
    for (&[a, b], &u) in segments.iter().zip(utilization) {
        let axis = (b - a).normalize_or_zero();
        if axis == DVec3::ZERO {
            continue;
        }
        let helper = if axis.z.abs() < 0.9 { DVec3::Z } else { DVec3::X };
        let e1 = axis.cross(helper).normalize();
        let e2 = axis.cross(e1);
        let base = vertices.len() as u32;
        for end in [a, b] {
            for k in 0..SIDES {
                let ang = std::f64::consts::TAU * k as f64 / SIDES as f64;
                vertices.push(end + (e1 * ang.cos() + e2 * ang.sin()) * radius);
            }
        }
        let color = utilization_color(u);
        let ring = |end: u32, k: usize| base + end * SIDES as u32 + (k % SIDES) as u32;
        for k in 0..SIDES {
            faces.push([ring(0, k), ring(0, k + 1), ring(1, k + 1)]);
            faces.push([ring(0, k), ring(1, k + 1), ring(1, k)]);
        }
        for k in 1..SIDES - 1 {
            faces.push([ring(0, 0), ring(0, k + 1), ring(0, k)]);
            faces.push([ring(1, 0), ring(1, k), ring(1, k + 1)]);
        }
        colors.extend(std::iter::repeat_n(color, 4 * SIDES - 4));
    }
    Mesh::new(vertices, faces)?.with_face_colors(colors)
}

#[cfg(test)]
mod tests {
    use super::*;

    const STEEL: TrussSection = TrussSection {
        area_m2: 1e-4,
        e_modulus_pa: 200e9,
        yield_pa: 235e6,
        inertia_m4: 0.0,
        density_kg_m3: 7850.0,
    };

    fn input(segments: Vec<[DVec3; 2]>) -> TrussInput {
        let n = segments.len();
        TrussInput {
            segments,
            sections: vec![STEEL; n],
            supports: Vec::new(),
            loads: Vec::new(),
            self_weight: false,
            tolerance_m: 1e-6,
            split_at_nodes: true,
        }
    }

    fn close(a: f64, b: f64, rel: f64) -> bool {
        (a - b).abs() <= rel * b.abs().max(1e-12)
    }

    #[test]
    fn single_bar_matches_pl_over_ea() {
        // L = 2 m, A = 1 cm², E = 200 GPa, P = 10 kN: δ = PL/EA = 1 mm, N = +10 kN.
        let mut inp = input(vec![[DVec3::ZERO, DVec3::new(2.0, 0.0, 0.0)]]);
        inp.supports.push((DVec3::ZERO, [true; 3]));
        inp.loads.push((DVec3::new(2.0, 0.0, 0.0), DVec3::new(10_000.0, 0.0, 0.0)));
        let r = analyze_truss(&inp).unwrap();
        assert!(close(r.displacements[1].x, 1e-3, 1e-9));
        assert!(close(r.axial_forces_n[0], 10_000.0, 1e-9));
        assert!(close(r.stresses_pa[0], 100e6, 1e-9));
        assert!(close(r.utilization[0], 100.0 / 235.0, 1e-9));
        assert!(close(r.reactions_n[0].x, -10_000.0, 1e-9));
        // The free end's y and z have no stiffness and no load, so they are restrained.
        assert_eq!(r.auto_restrained_dofs, 2);
    }

    #[test]
    fn two_bar_v_truss_matches_hand_calculation() {
        // Supports at x = ±1, apex at z = 1: θ = 45°, L = √2 m, P = 10 kN down.
        // N = -P / (2 sin θ) = -7.071 kN, δ = P L / (2 E A sin² θ) = 0.7071 mm.
        let apex = DVec3::new(0.0, 0.0, 1.0);
        let (left, right) = (DVec3::new(-1.0, 0.0, 0.0), DVec3::new(1.0, 0.0, 0.0));
        let mut inp = input(vec![[left, apex], [right, apex]]);
        inp.supports.push((left, [true; 3]));
        inp.supports.push((right, [true; 3]));
        inp.loads.push((apex, DVec3::new(0.0, 0.0, -10_000.0)));
        let r = analyze_truss(&inp).unwrap();
        let s45 = std::f64::consts::FRAC_1_SQRT_2;
        let expected_n = -10_000.0 / (2.0 * s45);
        let expected_dz = -10_000.0 * 2f64.sqrt() / (2.0 * 200e9 * 1e-4 * 0.5);
        for n in &r.axial_forces_n {
            assert!(close(*n, expected_n, 1e-9), "N = {n}");
        }
        let apex_idx = r.nodes.iter().position(|p| *p == apex).unwrap();
        assert!(close(r.displacements[apex_idx].z, expected_dz, 1e-9));
        assert!(r.displacements[apex_idx].x.abs() < 1e-12);
        assert!(close(r.reactions_n[0].z, 5_000.0, 1e-9));
        assert!(close(r.reactions_n[0].x, 5_000.0, 1e-9));
        assert!(close(r.reactions_n[1].x, -5_000.0, 1e-9));
    }

    #[test]
    fn rotated_v_truss_matches_the_axis_aligned_one() {
        // The V truss above turned 30° about z, so its out-of-plane direction is oblique.
        let (cos, sin) = (30f64.to_radians().cos(), 30f64.to_radians().sin());
        let apex = DVec3::new(0.0, 0.0, 1.0);
        let (left, right) = (DVec3::new(-cos, -sin, 0.0), DVec3::new(cos, sin, 0.0));
        let mut inp = input(vec![[left, apex], [right, apex]]);
        inp.supports.push((left, [true; 3]));
        inp.supports.push((right, [true; 3]));
        inp.loads.push((apex, DVec3::new(0.0, 0.0, -10_000.0)));
        let r = analyze_truss(&inp).unwrap();
        let expected_n = -10_000.0 / (2.0 * std::f64::consts::FRAC_1_SQRT_2);
        let expected_dz = -10_000.0 * 2f64.sqrt() / (2.0 * 200e9 * 1e-4 * 0.5);
        for n in &r.axial_forces_n {
            assert!(close(*n, expected_n, 1e-9), "N = {n}");
        }
        let apex_idx = r.nodes.iter().position(|p| *p == apex).unwrap();
        let d = r.displacements[apex_idx];
        assert!(close(d.z, expected_dz, 1e-9), "{d}");
        assert!(d.x.abs() < 1e-12 && d.y.abs() < 1e-12, "{d}");
    }

    #[test]
    fn oblique_single_bar_matches_pl_over_ea() {
        let axis = DVec3::ONE.normalize();
        let end = axis * 2.0;
        let mut inp = input(vec![[DVec3::ZERO, end]]);
        inp.supports.push((DVec3::ZERO, [true; 3]));
        inp.loads.push((end, axis * 10_000.0));
        let r = analyze_truss(&inp).unwrap();
        assert!(close(r.axial_forces_n[0], 10_000.0, 1e-9), "N = {}", r.axial_forces_n[0]);
        let d = r.displacements[1];
        assert!(d.distance(axis * 1e-3) < 1e-12, "{d}");
        assert_eq!(r.auto_restrained_dofs, 2);
    }

    #[test]
    fn euler_buckling_raises_utilization_in_compression() {
        let apex = DVec3::new(0.0, 0.0, 1.0);
        let (left, right) = (DVec3::new(-1.0, 0.0, 0.0), DVec3::new(1.0, 0.0, 0.0));
        let mut inp = input(vec![[left, apex], [right, apex]]);
        let inertia = 1e-9; // 0.1 cm⁴
        for s in &mut inp.sections {
            s.inertia_m4 = inertia;
        }
        inp.supports.push((left, [true; 3]));
        inp.supports.push((right, [true; 3]));
        inp.loads.push((apex, DVec3::new(0.0, 0.0, -10_000.0)));
        let r = analyze_truss(&inp).unwrap();
        let n_cr = PI * PI * 200e9 * inertia / 2.0; // L² = 2
        let expected = (10_000.0 / (2.0 * std::f64::consts::FRAC_1_SQRT_2)) / n_cr;
        assert!(close(r.utilization[0], expected, 1e-9));
    }

    #[test]
    fn self_weight_reactions_sum_to_total_weight() {
        let mut inp = input(vec![[DVec3::ZERO, DVec3::new(3.0, 0.0, 0.0)]]);
        inp.self_weight = true;
        inp.supports.push((DVec3::ZERO, [true; 3]));
        inp.supports.push((DVec3::new(3.0, 0.0, 0.0), [false, true, true]));
        let r = analyze_truss(&inp).unwrap();
        let weight = 7850.0 * 1e-4 * 3.0 * GRAVITY_M_S2;
        let total: f64 = r.reactions_n.iter().map(|v| v.z).sum();
        assert!(close(total, weight, 1e-9));
    }

    #[test]
    fn brace_ending_mid_span_splits_the_chord() {
        // Bottom chord 0..2 with a node at x = 1 only from the two diagonals.
        let a = DVec3::ZERO;
        let b = DVec3::new(2.0, 0.0, 0.0);
        let mid = DVec3::new(1.0, 0.0, 0.0);
        let top = DVec3::new(1.0, 0.0, 1.0);
        let mut inp = input(vec![[a, b], [a, top], [b, top], [mid, top]]);
        inp.supports.push((a, [true; 3]));
        inp.supports.push((b, [false, true, true]));
        inp.loads.push((mid, DVec3::new(0.0, 0.0, -1_000.0)));
        let r = analyze_truss(&inp).unwrap();
        assert_eq!(r.members.len(), 5);
        assert_eq!(r.member_source.iter().filter(|&&s| s == 0).count(), 2);
        // The hanger carries the whole mid-span load in tension.
        let hanger = r.member_source.iter().position(|&s| s == 3).unwrap();
        assert!(close(r.axial_forces_n[hanger], 1_000.0, 1e-9));
    }

    #[test]
    fn unbraced_square_is_reported_as_mechanism() {
        let p = [
            DVec3::ZERO,
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 1.0),
            DVec3::new(0.0, 0.0, 1.0),
        ];
        let mut inp = input(vec![[p[0], p[1]], [p[1], p[2]], [p[2], p[3]], [p[3], p[0]]]);
        inp.supports.push((p[0], [true; 3]));
        inp.supports.push((p[1], [true; 3]));
        inp.loads.push((p[2], DVec3::new(100.0, 0.0, 0.0)));
        let err = analyze_truss(&inp).unwrap_err().to_string();
        assert!(err.contains("mechanism"), "{err}");
    }

    #[test]
    fn member_mesh_colours_each_prism() {
        let segs = [[DVec3::ZERO, DVec3::X], [DVec3::ZERO, DVec3::Z]];
        let m = member_mesh(&segs, &[0.0, 2.0], 0.05).unwrap();
        assert_eq!(m.faces().len(), 2 * 20);
        let colors = m.face_colors().unwrap();
        assert_eq!(colors[0], utilization_color(0.0));
        assert_eq!(colors[20], [200, 0, 200]);
        assert_eq!(utilization_color(1.0), [220, 40, 40]);
    }

    #[test]
    fn coplanar_node_reports_its_free_direction() {
        // Three bars meet at the apex, all in the tilted plane y = z, so the apex has no
        // stiffness along that plane's normal [0, 0.707, -0.707].
        let apex = DVec3::new(0.0, 1.0, 1.0);
        let base = [DVec3::new(-1.0, 0.0, 0.0), DVec3::new(1.0, 0.0, 0.0), DVec3::new(0.0, 2.0, 2.0)];
        let mut inp = input(base.iter().map(|&b| [b, apex]).collect());
        for b in base {
            inp.supports.push((b, [true; 3]));
        }
        inp.loads.push((apex, DVec3::new(0.0, 0.0, -100.0)));
        let err = analyze_truss(&inp).unwrap_err().to_string();
        assert!(err.contains("one plane"), "{err}");
        assert!(err.contains("0.707"), "{err}");
    }

    #[test]
    fn jacobi_eigen_finds_null_direction() {
        let n = DVec3::new(0.0, 1.0, -1.0).normalize();
        // Projector onto the plane normal to n has eigenvalue 0 along n.
        let m = [0, 1, 2].map(|r| [0, 1, 2].map(|c| f64::from(u8::from(r == c)) - n[r] * n[c]));
        let (vals, vecs) = symmetric_eigen3(m);
        let i = (0..3).min_by(|&a, &b| vals[a].total_cmp(&vals[b])).unwrap();
        assert!(vals[i].abs() < 1e-12);
        assert!((DVec3::from_array(vecs[i]).dot(n).abs() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn truss_beyond_the_solver_limit_is_rejected() {
        // Sized so that any n_dof² buffer (600 003² f64, about 2.9 TB) cannot be allocated.
        let bars = (0..200_000)
            .map(|i| [DVec3::new(i as f64, 0.0, 0.0), DVec3::new((i + 1) as f64, 0.0, 0.0)])
            .collect();
        let mut inp = input(bars);
        inp.split_at_nodes = false;
        inp.supports.push((DVec3::ZERO, [true; 3]));
        let err = analyze_truss(&inp).unwrap_err().to_string();
        assert!(err.contains("free degrees of freedom"), "{err}");
    }

    #[test]
    fn support_off_the_structure_is_rejected() {
        let mut inp = input(vec![[DVec3::ZERO, DVec3::X]]);
        inp.supports.push((DVec3::new(5.0, 0.0, 0.0), [true; 3]));
        let err = analyze_truss(&inp).unwrap_err().to_string();
        assert!(err.contains("support 0"), "{err}");
    }
}
