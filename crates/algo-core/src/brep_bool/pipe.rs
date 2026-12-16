use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};
use std::f64::consts::{PI, TAU};

use glam::DVec3;
use truck_modeling::{
    BSplineSurface, BoundedCurve, Curve, Edge, Face, Line, Matrix4, NurbsSurface, ParametricCurve,
    ParametricSurface3D, Point3, Rad, Shell, Solid, Surface, Wire, builder,
};

use crate::brep::{
    Brep, MAX_BREP_SIZE, check_curve, check_finite_f64, check_length, local_frame, to_pt3, to_vec3,
    too_big,
};
use crate::error::{CoreError, Result};
use crate::geometry::Polyline;

use super::{BBox3, BoolOp, boolean};

#[derive(Clone, Debug)]
struct PipeNode {
    pos: DVec3,
    incident: Vec<usize>,
}

#[derive(Clone, Copy, Debug)]
struct PipeEdge {
    u: usize,
    v: usize,
    dir: DVec3,
    len: f64,
    frame_x: DVec3,
    frame_y: DVec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum EdgeRole {
    Internal,
    Bridge { cut_u: f64, cut_v: f64 },
}

struct ClusterUnionFind {
    parent: Vec<usize>,
}

impl ClusterUnionFind {
    fn new(len: usize) -> Self {
        Self {
            parent: (0..len).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            let p = self.parent[x];
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return;
        }
        if ra < rb {
            self.parent[rb] = ra;
        } else {
            self.parent[ra] = rb;
        }
    }
}

fn to_dvec3(p: Point3) -> DVec3 {
    DVec3::new(p.x, p.y, p.z)
}

fn orthonormal_frame(dir: DVec3) -> (DVec3, DVec3) {
    let ref_axis = if dir.z.abs() < 0.9 {
        DVec3::Z
    } else {
        DVec3::Y
    };
    let frame_x = ref_axis.cross(dir).normalize();
    let frame_y = dir.cross(frame_x).normalize();
    (frame_x, frame_y)
}

fn build_graph(curves: &[Polyline]) -> Result<(Vec<PipeNode>, Vec<PipeEdge>)> {
    const NODE_SCALE: f64 = 1e5;
    let mut raw_nodes: HashMap<[u64; 3], (DVec3, DVec3)> = HashMap::new();
    let quant_key = |p: DVec3| -> (DVec3, [u64; 3]) {
        let rounded = (p * NODE_SCALE).round() + DVec3::ZERO;
        let key = rounded.to_array().map(f64::to_bits);
        (rounded, key)
    };

    for curve in curves {
        for &p in curve.points() {
            let (rounded, key) = quant_key(p);
            raw_nodes.entry(key).or_insert((rounded, p));
        }
    }

    let mut entries: Vec<([u64; 3], DVec3, DVec3)> =
        raw_nodes.into_iter().map(|(k, (r, p))| (k, r, p)).collect();
    entries.sort_by(|a, b| {
        a.1.x
            .total_cmp(&b.1.x)
            .then(a.1.y.total_cmp(&b.1.y))
            .then(a.1.z.total_cmp(&b.1.z))
    });

    let mut key_to_idx: HashMap<[u64; 3], usize> = HashMap::with_capacity(entries.len());
    let mut nodes: Vec<PipeNode> = Vec::with_capacity(entries.len());
    for (idx, (key, _, pos)) in entries.into_iter().enumerate() {
        key_to_idx.insert(key, idx);
        nodes.push(PipeNode {
            pos,
            incident: Vec::new(),
        });
    }

    let mut edge_set: BTreeSet<(usize, usize)> = BTreeSet::new();
    for curve in curves {
        let pts = curve.points();
        if pts.len() < 2 {
            continue;
        }
        let seg_count = if curve.is_closed() {
            pts.len()
        } else {
            pts.len() - 1
        };
        for i in 0..seg_count {
            let a = pts[i];
            let b = pts[(i + 1) % pts.len()];
            let (_, ka) = quant_key(a);
            let (_, kb) = quant_key(b);
            let Some(&ia) = key_to_idx.get(&ka) else {
                continue;
            };
            let Some(&ib) = key_to_idx.get(&kb) else {
                continue;
            };
            if ia == ib {
                continue;
            }
            let (u, v) = if ia < ib { (ia, ib) } else { (ib, ia) };
            let len = (nodes[v].pos - nodes[u].pos).length();
            if !len.is_finite() || len <= 1e-9 {
                continue;
            }
            edge_set.insert((u, v));
        }
    }

    if edge_set.is_empty() {
        return Err(CoreError::InvalidParameter(
            "brep_pipe requires at least one non-degenerate curve segment".into(),
        ));
    }

    let mut edges: Vec<PipeEdge> = Vec::with_capacity(edge_set.len());
    for (u, v) in edge_set {
        let delta = nodes[v].pos - nodes[u].pos;
        let len = delta.length();
        let dir = delta / len;
        let (frame_x, frame_y) = orthonormal_frame(dir);
        let edge_idx = edges.len();
        edges.push(PipeEdge {
            u,
            v,
            dir,
            len,
            frame_x,
            frame_y,
        });
        nodes[u].incident.push(edge_idx);
        nodes[v].incident.push(edge_idx);
    }

    Ok((nodes, edges))
}

fn connected_components(nodes: &[PipeNode], edges: &[PipeEdge]) -> Vec<(Vec<usize>, Vec<usize>)> {
    let mut visited = vec![false; nodes.len()];
    let mut components = Vec::new();
    let mut queue = VecDeque::new();

    for start in 0..nodes.len() {
        if visited[start] || nodes[start].incident.is_empty() {
            continue;
        }
        visited[start] = true;
        queue.push_back(start);
        let mut comp_nodes = Vec::new();
        let mut edge_ids = BTreeSet::new();
        while let Some(u) = queue.pop_front() {
            comp_nodes.push(u);
            for &ei in &nodes[u].incident {
                edge_ids.insert(ei);
                let e = edges[ei];
                let nbr = if e.u == u { e.v } else { e.u };
                if !visited[nbr] {
                    visited[nbr] = true;
                    queue.push_back(nbr);
                }
            }
        }
        comp_nodes.sort_unstable();
        components.push((comp_nodes, edge_ids.into_iter().collect()));
    }
    components
}

fn point_to_segment_distance(p: DVec3, a: DVec3, b: DVec3) -> (f64, f64) {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 <= 1e-24 {
        return (p.distance(a), 0.0);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    (p.distance(a + ab * t), t)
}

fn segment_closest_params(a0: DVec3, a1: DVec3, b0: DVec3, b1: DVec3) -> (f64, f64, f64) {
    let u = a1 - a0;
    let v = b1 - b0;
    let w = a0 - b0;
    let a = u.dot(u);
    let b = u.dot(v);
    let c = v.dot(v);
    let d = u.dot(w);
    let e = v.dot(w);
    let denom = a * c - b * b;

    let (sc, tc) = if denom <= 1e-24 {
        let sc = 0.0;
        let tc = if c > 1e-24 {
            (e / c).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (sc, tc)
    } else {
        let mut s_num = b * e - c * d;
        let mut s_den = denom;
        let mut t_num = a * e - b * d;
        let mut t_den = denom;

        if s_num < 0.0 {
            s_num = 0.0;
            t_num = e;
            t_den = c;
        } else if s_num > s_den {
            s_num = s_den;
            t_num = e + b;
            t_den = c;
        }

        if t_num < 0.0 {
            t_num = 0.0;
            if -d < 0.0 {
                s_num = 0.0;
            } else if -d > a {
                s_num = s_den;
            } else {
                s_num = -d;
                s_den = a;
            }
        } else if t_num > t_den {
            t_num = t_den;
            if -d + b < 0.0 {
                s_num = 0.0;
            } else if -d + b > a {
                s_num = s_den;
            } else {
                s_num = -d + b;
                s_den = a;
            }
        }

        let sc = if s_num.abs() <= 1e-24 {
            0.0
        } else {
            (s_num / s_den).clamp(0.0, 1.0)
        };
        let tc = if t_num.abs() <= 1e-24 {
            0.0
        } else {
            (t_num / t_den).clamp(0.0, 1.0)
        };
        (sc, tc)
    };

    let dist = ((a0 + u * sc) - (b0 + v * tc)).length();
    (dist, sc, tc)
}

fn segment_to_segment_distance(a0: DVec3, a1: DVec3, b0: DVec3, b1: DVec3) -> f64 {
    segment_closest_params(a0, a1, b0, b1).0
}

fn point_to_disk_distance(p: DVec3, center: DVec3, normal: DVec3, radius: f64) -> f64 {
    let d = p - center;
    let z = d.dot(normal);
    let radial = (d - normal * z).length();
    let dr = (radial - radius).max(0.0);
    z.hypot(dr)
}

fn disk_to_segment_distance(center: DVec3, normal: DVec3, radius: f64, a: DVec3, b: DVec3) -> f64 {
    const INV_PHI: f64 = 0.618_033_988_749_894_9;
    let eval = |s: f64| point_to_disk_distance(a.lerp(b, s), center, normal, radius);
    let mut lo = 0.0;
    let mut hi = 1.0;
    let mut x1 = hi - INV_PHI * (hi - lo);
    let mut x2 = lo + INV_PHI * (hi - lo);
    let mut f1 = eval(x1);
    let mut f2 = eval(x2);
    for _ in 0..28 {
        if f1 < f2 {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - INV_PHI * (hi - lo);
            f1 = eval(x1);
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + INV_PHI * (hi - lo);
            f2 = eval(x2);
        }
    }
    eval(0.0)
        .min(eval(1.0))
        .min(f1)
        .min(f2)
        .min(eval(0.5 * (lo + hi)))
}

fn edge_dir_from(e: &PipeEdge, node_idx: usize) -> DVec3 {
    if e.u == node_idx { e.dir } else { -e.dir }
}

fn edge_other(e: &PipeEdge, node_idx: usize) -> usize {
    if e.u == node_idx { e.v } else { e.u }
}

struct CutRay {
    origin: DVec3,
    dir: DVec3,
    cur_cut: f64,
    max_cut: f64,
    radius: f64,
}

fn min_cut_for_segment_clearance(
    ray: &CutRay,
    seg_a: DVec3,
    seg_b: DVec3,
    req_dist: f64,
) -> Option<f64> {
    let mut cut = ray.cur_cut;
    if disk_to_segment_distance(
        ray.origin + ray.dir * cut,
        ray.dir,
        ray.radius,
        seg_a,
        seg_b,
    ) >= req_dist
    {
        return Some(cut);
    }
    let step = (0.1 * ray.radius).max(1e-3);
    while cut < ray.max_cut {
        cut = (cut + step).min(ray.max_cut);
        if disk_to_segment_distance(
            ray.origin + ray.dir * cut,
            ray.dir,
            ray.radius,
            seg_a,
            seg_b,
        ) >= req_dist
        {
            return Some(cut);
        }
    }
    None
}

fn min_cut_for_sphere_clearance(ray: &CutRay, sphere_center: DVec3, req_dist: f64) -> Option<f64> {
    let mut cut = ray.cur_cut;
    if point_to_disk_distance(
        sphere_center,
        ray.origin + ray.dir * cut,
        ray.dir,
        ray.radius,
    ) >= req_dist
    {
        return Some(cut);
    }
    let step = (0.1 * ray.radius).max(1e-3);
    while cut < ray.max_cut {
        cut = (cut + step).min(ray.max_cut);
        if point_to_disk_distance(
            sphere_center,
            ray.origin + ray.dir * cut,
            ray.dir,
            ray.radius,
        ) >= req_dist
        {
            return Some(cut);
        }
    }
    None
}

struct DecompConfig {
    radius: f64,
    node_radius: f64,
    margin: f64,
    min_tube_len: f64,
    h_sphere_tip: f64,
    h_sphere_general: f64,
    submerge_margin: f64,
}

impl DecompConfig {
    fn new(radius: f64, node_radius: f64, tol: f64) -> Self {
        Self {
            radius,
            node_radius,
            margin: (0.12 * radius).max(tol * 2.5),
            min_tube_len: (0.1 * radius).max(tol * 2.0),
            h_sphere_tip: (node_radius * node_radius - radius * radius).sqrt(),
            h_sphere_general: node_radius + (0.12 * radius).max(tol * 2.5),
            submerge_margin: (0.02 * node_radius).max(tol),
        }
    }

    fn is_submerged(&self, len: f64) -> bool {
        (0.5 * len).hypot(self.radius) <= self.node_radius - self.submerge_margin
    }
}

struct DecompState {
    is_internal: Vec<bool>,
    forced_unions: Vec<(usize, usize)>,
    extra_cut_u: Vec<f64>,
    extra_cut_v: Vec<f64>,
}

fn compute_end_cut(
    ei: usize,
    node_idx: usize,
    extra_cut: f64,
    nodes: &[PipeNode],
    edges: &[PipeEdge],
    cfg: &DecompConfig,
    state: &mut DecompState,
) -> Option<f64> {
    let edge = edges[ei];
    let is_singleton_tip = nodes[node_idx].incident.len() == 1
        && !state
            .forced_unions
            .iter()
            .any(|&(a, b)| a == node_idx || b == node_idx);
    let mut cut = if is_singleton_tip {
        cfg.h_sphere_tip
    } else {
        cfg.h_sphere_general
    };
    cut = cut.max(extra_cut);

    let dir_i = edge_dir_from(&edge, node_idx);
    let origin = nodes[node_idx].pos;
    for &ej in &nodes[node_idx].incident {
        if ej == ei {
            continue;
        }
        let dir_j = edge_dir_from(&edges[ej], node_idx);
        let angle = dir_i.dot(dir_j).clamp(-1.0, 1.0).acos();
        if angle <= 1e-6 {
            state.is_internal[ei] = true;
            state.is_internal[ej] = true;
            return None;
        }
        if state.is_internal[ej] {
            let p_other = nodes[edge_other(&edges[ej], node_idx)].pos;
            if !cfg.is_submerged(edges[ej].len) {
                let ray = CutRay {
                    origin,
                    dir: dir_i,
                    cur_cut: cut,
                    max_cut: edge.len - cfg.min_tube_len,
                    radius: cfg.radius,
                };
                if let Some(c_seg) =
                    min_cut_for_segment_clearance(&ray, origin, p_other, cfg.radius + cfg.margin)
                {
                    cut = cut.max(c_seg);
                } else {
                    state.is_internal[ei] = true;
                    return None;
                }
            }
            let ray = CutRay {
                origin,
                dir: dir_i,
                cur_cut: cut,
                max_cut: edge.len - cfg.min_tube_len,
                radius: cfg.radius,
            };
            if let Some(c_sph) =
                min_cut_for_sphere_clearance(&ray, p_other, cfg.node_radius + cfg.margin)
            {
                cut = cut.max(c_sph);
            } else {
                state.is_internal[ei] = true;
                return None;
            }
        } else if angle < PI * 0.5 {
            let d_sep = cfg.radius / (angle * 0.5).tan() + cfg.margin / angle.sin().max(1e-3);
            cut = cut.max(d_sep);
        }
    }
    Some(cut)
}

fn compute_tentative_cuts(
    nodes: &[PipeNode],
    edges: &[PipeEdge],
    cfg: &DecompConfig,
    state: &mut DecompState,
) -> (Vec<(f64, f64)>, bool) {
    let mut changed = false;
    let mut tentative_cuts = vec![(0.0_f64, 0.0_f64); edges.len()];
    for (ei, edge) in edges.iter().enumerate() {
        if state.is_internal[ei] {
            continue;
        }
        let Some(cut_u) =
            compute_end_cut(ei, edge.u, state.extra_cut_u[ei], nodes, edges, cfg, state)
        else {
            changed = true;
            continue;
        };
        let Some(cut_v) =
            compute_end_cut(ei, edge.v, state.extra_cut_v[ei], nodes, edges, cfg, state)
        else {
            changed = true;
            continue;
        };
        if cut_u + cut_v + cfg.min_tube_len >= edge.len {
            state.is_internal[ei] = true;
            changed = true;
        } else {
            tentative_cuts[ei] = (cut_u, cut_v);
        }
    }
    (tentative_cuts, changed)
}

fn resolve_non_adjacent_node_clearance(
    nodes: &[PipeNode],
    edges: &[PipeEdge],
    tentative_cuts: &[(f64, f64)],
    cfg: &DecompConfig,
    state: &mut DecompState,
    uf: &mut ClusterUnionFind,
) -> bool {
    let mut changed = false;
    let req_node = cfg.radius + cfg.node_radius + cfg.margin;
    for (ei, edge) in edges.iter().enumerate() {
        if state.is_internal[ei] {
            continue;
        }
        let (cut_u, cut_v) = tentative_cuts[ei];
        let m_u = nodes[edge.u].pos + edge.dir * cut_u;
        let m_v = nodes[edge.v].pos - edge.dir * cut_v;

        for (w, node_w) in nodes.iter().enumerate() {
            if w == edge.u || w == edge.v {
                continue;
            }
            let p_w = node_w.pos;
            let (d_mid, _) = point_to_segment_distance(p_w, m_u, m_v);
            if d_mid <= req_node {
                let along_u = (p_w - nodes[edge.u].pos).dot(edge.dir);
                let perp2_u = (p_w - nodes[edge.u].pos).length_squared() - along_u * along_u;
                let new_cut_u =
                    along_u + (req_node * req_node - perp2_u.max(0.0)).max(0.0).sqrt() + 1e-3;

                let along_v = (p_w - nodes[edge.v].pos).dot(-edge.dir);
                let perp2_v = (p_w - nodes[edge.v].pos).length_squared() - along_v * along_v;
                let new_cut_v =
                    along_v + (req_node * req_node - perp2_v.max(0.0)).max(0.0).sqrt() + 1e-3;

                if along_u <= 0.5 * edge.len
                    && new_cut_u > cut_u
                    && new_cut_u + cut_v + cfg.min_tube_len < edge.len
                {
                    state.extra_cut_u[ei] = state.extra_cut_u[ei].max(new_cut_u);
                    state.forced_unions.push((edge.u, w));
                    uf.union(edge.u, w);
                    changed = true;
                    continue;
                }
                if along_v <= 0.5 * edge.len
                    && new_cut_v > cut_v
                    && cut_u + new_cut_v + cfg.min_tube_len < edge.len
                {
                    state.extra_cut_v[ei] = state.extra_cut_v[ei].max(new_cut_v);
                    state.forced_unions.push((edge.v, w));
                    uf.union(edge.v, w);
                    changed = true;
                    continue;
                }
                state.is_internal[ei] = true;
                state.forced_unions.push((edge.u, w));
                uf.union(edge.u, w);
                uf.union(edge.u, edge.v);
                changed = true;
                break;
            }
            let (d_stub_u, _) = point_to_segment_distance(p_w, nodes[edge.u].pos, m_u);
            if d_stub_u <= req_node && uf.find(w) != uf.find(edge.u) {
                state.forced_unions.push((edge.u, w));
                uf.union(edge.u, w);
                changed = true;
            }
            let (d_stub_v, _) = point_to_segment_distance(p_w, nodes[edge.v].pos, m_v);
            if d_stub_v <= req_node && uf.find(w) != uf.find(edge.v) {
                state.forced_unions.push((edge.v, w));
                uf.union(edge.v, w);
                changed = true;
            }
        }
    }
    changed
}

struct DecompView<'a> {
    nodes: &'a [PipeNode],
    edges: &'a [PipeEdge],
    tentative_cuts: &'a [(f64, f64)],
    cfg: &'a DecompConfig,
}

fn try_extend_bridge_pair(
    i: usize,
    j: usize,
    s_pair: (f64, f64),
    view: &DecompView<'_>,
    state: &mut DecompState,
    uf: &mut ClusterUnionFind,
) -> bool {
    let (si, sj) = s_pair;
    let nodes = view.nodes;
    let edges = view.edges;
    let cfg = view.cfg;
    let ei = edges[i];
    let ej = edges[j];
    let (cu_i, cv_i) = view.tentative_cuts[i];
    let (cu_j, cv_j) = view.tentative_cuts[j];
    let mi_u = nodes[ei.u].pos + ei.dir * cu_i;
    let mi_v = nodes[ei.v].pos - ei.dir * cv_i;
    let mj_u = nodes[ej.u].pos + ej.dir * cu_j;
    let mj_v = nodes[ej.v].pos - ej.dir * cv_j;

    let near_i_u = si <= 0.5;
    let near_j_u = sj <= 0.5;
    let end_i = if near_i_u { ei.u } else { ei.v };
    let end_j = if near_j_u { ej.u } else { ej.v };
    if nodes[end_i].pos.distance(nodes[end_j].pos) > 4.0 * cfg.node_radius {
        return false;
    }

    let step = (0.2 * cfg.radius).max(1e-3);
    let max_i = if near_i_u {
        (0.65 * ei.len).min(ei.len - cv_i - cfg.min_tube_len)
    } else {
        (0.65 * ei.len).min(ei.len - cu_i - cfg.min_tube_len)
    };
    let max_j = if near_j_u {
        (0.65 * ej.len).min(ej.len - cv_j - cfg.min_tube_len)
    } else {
        (0.65 * ej.len).min(ej.len - cu_j - cfg.min_tube_len)
    };
    let mut ci = if near_i_u { cu_i } else { cv_i };
    let mut cj = if near_j_u { cu_j } else { cv_j };
    let req_cyl = 2.0 * cfg.radius + cfg.margin;

    for _ in 0..24 {
        let (a0, a1) = if near_i_u {
            (nodes[ei.u].pos + ei.dir * ci, mi_v)
        } else {
            (mi_u, nodes[ei.v].pos - ei.dir * ci)
        };
        let (b0, b1) = if near_j_u {
            (nodes[ej.u].pos + ej.dir * cj, mj_v)
        } else {
            (mj_u, nodes[ej.v].pos - ej.dir * cj)
        };
        if segment_to_segment_distance(a0, a1, b0, b1) > req_cyl {
            if near_i_u {
                state.extra_cut_u[i] = state.extra_cut_u[i].max(ci);
            } else {
                state.extra_cut_v[i] = state.extra_cut_v[i].max(ci);
            }
            if near_j_u {
                state.extra_cut_u[j] = state.extra_cut_u[j].max(cj);
            } else {
                state.extra_cut_v[j] = state.extra_cut_v[j].max(cj);
            }
            state.forced_unions.push((end_i, end_j));
            uf.union(end_i, end_j);
            return true;
        }
        let prev_ci = ci;
        let prev_cj = cj;
        ci = (ci + step).min(max_i);
        cj = (cj + step).min(max_j);
        if (ci - prev_ci).abs() < 1e-12 && (cj - prev_cj).abs() < 1e-12 {
            break;
        }
    }
    false
}

fn try_extend_bridge_vs_internal(
    i: usize,
    si: f64,
    j_node: usize,
    seg_j: (DVec3, DVec3),
    view: &DecompView<'_>,
    state: &mut DecompState,
    uf: &mut ClusterUnionFind,
) -> bool {
    let (aj, bj) = seg_j;
    let nodes = view.nodes;
    let cfg = view.cfg;
    let ei = view.edges[i];
    let (cu_i, cv_i) = view.tentative_cuts[i];
    let mi_u = nodes[ei.u].pos + ei.dir * cu_i;
    let mi_v = nodes[ei.v].pos - ei.dir * cv_i;
    let req_cyl = 2.0 * cfg.radius + cfg.margin;

    if si <= 0.5 {
        let ray = CutRay {
            origin: nodes[ei.u].pos,
            dir: ei.dir,
            cur_cut: cu_i,
            max_cut: ei.len - cv_i - cfg.min_tube_len,
            radius: cfg.radius,
        };
        if let Some(c_new) = min_cut_for_segment_clearance(&ray, aj, bj, cfg.radius + cfg.margin)
            && c_new > cu_i
        {
            let m_new = nodes[ei.u].pos + ei.dir * c_new;
            if segment_to_segment_distance(m_new, mi_v, aj, bj) > req_cyl {
                state.extra_cut_u[i] = state.extra_cut_u[i].max(c_new);
                state.forced_unions.push((ei.u, j_node));
                uf.union(ei.u, j_node);
                return true;
            }
        }
        return false;
    }

    let ray = CutRay {
        origin: nodes[ei.v].pos,
        dir: -ei.dir,
        cur_cut: cv_i,
        max_cut: ei.len - cu_i - cfg.min_tube_len,
        radius: cfg.radius,
    };
    if let Some(c_new) = min_cut_for_segment_clearance(&ray, aj, bj, cfg.radius + cfg.margin)
        && c_new > cv_i
    {
        let m_new = nodes[ei.v].pos - ei.dir * c_new;
        if segment_to_segment_distance(mi_u, m_new, aj, bj) > req_cyl {
            state.extra_cut_v[i] = state.extra_cut_v[i].max(c_new);
            state.forced_unions.push((ei.v, j_node));
            uf.union(ei.v, j_node);
            return true;
        }
    }
    false
}

fn resolve_edge_pair_clearances(
    nodes: &[PipeNode],
    edges: &[PipeEdge],
    tentative_cuts: &[(f64, f64)],
    cfg: &DecompConfig,
    state: &mut DecompState,
    uf: &mut ClusterUnionFind,
) -> bool {
    let mut changed = false;
    let req_cyl = 2.0 * cfg.radius + cfg.margin;
    let view = DecompView {
        nodes,
        edges,
        tentative_cuts,
        cfg,
    };
    for i in 0..edges.len() {
        if state.is_internal[i] {
            continue;
        }
        let ei = edges[i];
        let (cu_i, cv_i) = tentative_cuts[i];
        let mi_u = nodes[ei.u].pos + ei.dir * cu_i;
        let mi_v = nodes[ei.v].pos - ei.dir * cv_i;
        for j in 0..edges.len() {
            if j == i || (j < i && !state.is_internal[j]) {
                continue;
            }
            let ej = edges[j];
            if ei.u == ej.u || ei.u == ej.v || ei.v == ej.u || ei.v == ej.v {
                continue;
            }
            if state.is_internal[j] && cfg.is_submerged(ej.len) {
                continue;
            }
            let (aj, bj) = if state.is_internal[j] {
                (nodes[ej.u].pos, nodes[ej.v].pos)
            } else {
                let (cu_j, cv_j) = tentative_cuts[j];
                (
                    nodes[ej.u].pos + ej.dir * cu_j,
                    nodes[ej.v].pos - ej.dir * cv_j,
                )
            };
            let (dist, si, sj) = segment_closest_params(mi_u, mi_v, aj, bj);
            if dist > req_cyl {
                continue;
            }
            let resolved = if state.is_internal[j] {
                try_extend_bridge_vs_internal(i, si, ej.u, (aj, bj), &view, state, uf)
            } else {
                try_extend_bridge_pair(i, j, (si, sj), &view, state, uf)
            };
            if resolved {
                changed = true;
            } else {
                state.is_internal[i] = true;
                state.is_internal[j] = true;
                state.forced_unions.push((ei.u, ej.u));
                uf.union(ei.u, ei.v);
                uf.union(ej.u, ej.v);
                uf.union(ei.u, ej.u);
                changed = true;
                break;
            }
        }
    }
    changed
}

fn build_clusters(
    node_count: usize,
    edges: &[PipeEdge],
    state: &DecompState,
) -> (ClusterUnionFind, Vec<usize>, Vec<Vec<usize>>) {
    let mut uf = ClusterUnionFind::new(node_count);
    for &(a, b) in &state.forced_unions {
        uf.union(a, b);
    }
    for (ei, edge) in edges.iter().enumerate() {
        if state.is_internal[ei] {
            uf.union(edge.u, edge.v);
        }
    }
    let mut root_map: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for u in 0..node_count {
        root_map.entry(uf.find(u)).or_default().push(u);
    }
    let mut cluster_of = vec![0usize; node_count];
    let mut clusters = Vec::with_capacity(root_map.len());
    for members in root_map.into_values() {
        let cid = clusters.len();
        for &m in &members {
            cluster_of[m] = cid;
        }
        clusters.push(members);
    }
    (uf, cluster_of, clusters)
}

fn verify_endcap_clearances(
    nodes: &[PipeNode],
    edges: &[PipeEdge],
    tentative_cuts: &[(f64, f64)],
    clusters: &[Vec<usize>],
    cluster_of: &[usize],
    cfg: &DecompConfig,
    state: &mut DecompState,
) -> bool {
    let mut cluster_segs: Vec<Vec<(usize, DVec3, DVec3)>> = vec![Vec::new(); clusters.len()];
    for (ei, edge) in edges.iter().enumerate() {
        if state.is_internal[ei] {
            if !cfg.is_submerged(edge.len) {
                cluster_segs[cluster_of[edge.u]].push((ei, nodes[edge.u].pos, nodes[edge.v].pos));
            }
        } else {
            let (cu, cv) = tentative_cuts[ei];
            cluster_segs[cluster_of[edge.u]].push((
                ei,
                nodes[edge.u].pos,
                nodes[edge.u].pos + edge.dir * cu,
            ));
            cluster_segs[cluster_of[edge.v]].push((
                ei,
                nodes[edge.v].pos,
                nodes[edge.v].pos - edge.dir * cv,
            ));
        }
    }

    let mut changed = false;
    for (ei, edge) in edges.iter().enumerate() {
        if state.is_internal[ei] {
            continue;
        }
        let (mut cu, mut cv) = tentative_cuts[ei];
        for &(end_node, dir, is_u) in &[(edge.u, edge.dir, true), (edge.v, -edge.dir, false)] {
            let cid = cluster_of[end_node];
            if clusters[cid].len() == 1 && nodes[end_node].incident.len() == 1 {
                continue;
            }
            let cur = if is_u { cu } else { cv };
            let other_cut = if is_u { cv } else { cu };
            let max_cut = edge.len - other_cut - cfg.min_tube_len;
            let mut raised = cur.max(cfg.h_sphere_general);
            let origin = nodes[end_node].pos;

            let mut failed = raised > max_cut;
            if !failed {
                for &other_node in &clusters[cid] {
                    if other_node == end_node {
                        continue;
                    }
                    let ray = CutRay {
                        origin,
                        dir,
                        cur_cut: raised,
                        max_cut,
                        radius: cfg.radius,
                    };
                    if let Some(next_c) = min_cut_for_sphere_clearance(
                        &ray,
                        nodes[other_node].pos,
                        cfg.node_radius + cfg.margin,
                    ) {
                        raised = raised.max(next_c);
                    } else {
                        failed = true;
                        break;
                    }
                }
            }
            if !failed {
                for &(seg_ei, a, b) in &cluster_segs[cid] {
                    if seg_ei == ei {
                        continue;
                    }
                    let ray = CutRay {
                        origin,
                        dir,
                        cur_cut: raised,
                        max_cut,
                        radius: cfg.radius,
                    };
                    if let Some(next_c) =
                        min_cut_for_segment_clearance(&ray, a, b, cfg.radius + cfg.margin)
                    {
                        raised = raised.max(next_c);
                    } else {
                        failed = true;
                        break;
                    }
                }
            }
            if failed {
                state.is_internal[ei] = true;
                changed = true;
                break;
            }
            if raised > cur + 1e-12 {
                if is_u {
                    state.extra_cut_u[ei] = state.extra_cut_u[ei].max(raised);
                    cu = raised;
                } else {
                    state.extra_cut_v[ei] = state.extra_cut_v[ei].max(raised);
                    cv = raised;
                }
                changed = true;
            }
        }
    }
    changed
}

fn decompose_component(
    nodes: &[PipeNode],
    edges: &[PipeEdge],
    radius: f64,
    node_radius: f64,
    tol: f64,
) -> (Vec<EdgeRole>, Vec<Vec<usize>>) {
    let cfg = DecompConfig::new(radius, node_radius, tol);
    let mut state = DecompState {
        is_internal: vec![false; edges.len()],
        forced_unions: Vec::new(),
        extra_cut_u: vec![0.0_f64; edges.len()],
        extra_cut_v: vec![0.0_f64; edges.len()],
    };

    for u in 0..nodes.len() {
        for v in (u + 1)..nodes.len() {
            if nodes[u].pos.distance(nodes[v].pos) <= 2.0 * cfg.node_radius + cfg.margin {
                state.forced_unions.push((u, v));
            }
        }
    }

    let mut prev_cluster_of = vec![usize::MAX; nodes.len()];
    for _ in 0..(edges.len() + nodes.len() + 4) {
        let (tentative_cuts, mut changed) = compute_tentative_cuts(nodes, edges, &cfg, &mut state);
        let (mut uf, _, _) = build_clusters(nodes.len(), edges, &state);

        changed |= resolve_non_adjacent_node_clearance(
            nodes,
            edges,
            &tentative_cuts,
            &cfg,
            &mut state,
            &mut uf,
        );
        changed |=
            resolve_edge_pair_clearances(nodes, edges, &tentative_cuts, &cfg, &mut state, &mut uf);

        for (ei, edge) in edges.iter().enumerate() {
            if !state.is_internal[ei] && uf.find(edge.u) == uf.find(edge.v) {
                state.is_internal[ei] = true;
                changed = true;
            }
        }

        let (_, cluster_of, clusters) = build_clusters(nodes.len(), edges, &state);
        if cluster_of != prev_cluster_of {
            prev_cluster_of = cluster_of.clone();
            changed = true;
        }

        changed |= verify_endcap_clearances(
            nodes,
            edges,
            &tentative_cuts,
            &clusters,
            &cluster_of,
            &cfg,
            &mut state,
        );

        if !changed {
            let roles = edges
                .iter()
                .enumerate()
                .map(|(ei, _)| {
                    if state.is_internal[ei] {
                        EdgeRole::Internal
                    } else {
                        let (cu, cv) = tentative_cuts[ei];
                        EdgeRole::Bridge {
                            cut_u: cu,
                            cut_v: cv,
                        }
                    }
                })
                .collect();
            return (roles, clusters);
        }
    }

    let clusters = vec![(0..nodes.len()).collect()];
    let roles = vec![EdgeRole::Internal; edges.len()];
    (roles, clusters)
}

const FULL_REVOLUTION: Rad<f64> = Rad(7.0);

fn build_aligned_cylinder(
    origin: DVec3,
    dir: DVec3,
    len: f64,
    radius: f64,
    frame_x: DVec3,
) -> Result<Solid> {
    let v0 = builder::vertex(to_pt3(origin + frame_x * radius));
    let circle: Wire = builder::rsweep(&v0, to_pt3(origin), to_vec3(dir), FULL_REVOLUTION);
    let disk = builder::try_attach_plane(&[circle]).map_err(|e| {
        CoreError::InvalidParameter(format!("failed to cap aligned cylinder base: {e}"))
    })?;
    Ok(builder::tsweep(&disk, to_vec3(dir * len)))
}

fn build_oriented_sphere(center: DVec3, radius: f64, ex: DVec3, ez: DVec3) -> Result<Solid> {
    let eps = (radius * 0.02).max(1e-3).min(radius * 0.25);
    let z_pole = (radius * radius - eps * eps).sqrt();
    let v_south = builder::vertex(to_pt3(center + ex * eps - ez * z_pole));
    let v_north = builder::vertex(to_pt3(center + ex * eps + ez * z_pole));
    let arc = builder::circle_arc(&v_north, &v_south, to_pt3(center + ex * radius));
    let side_shell: Shell = builder::rsweep(&arc, to_pt3(center), to_vec3(ez), FULL_REVOLUTION);
    let mut faces: Vec<_> = side_shell.face_iter().cloned().collect();
    for bwire in side_shell.extract_boundaries() {
        let cap = builder::try_attach_plane(&[bwire.inverse()])
            .map_err(|e| CoreError::InvalidParameter(format!("failed to cap sphere pole: {e}")))?;
        faces.push(cap);
    }
    Solid::try_new(vec![Shell::from(faces)])
        .map_err(|e| CoreError::InvalidParameter(format!("failed to construct sphere solid: {e}")))
}

fn build_tip_dome(
    center: DVec3,
    dir_out: DVec3,
    frame_x: DVec3,
    radius: f64,
    node_radius: f64,
) -> Result<Solid> {
    let h_entry = (node_radius * node_radius - radius * radius).sqrt();
    let eps = (node_radius * 0.02)
        .max(1e-4)
        .min(node_radius * 0.25)
        .min(radius * 0.5);
    let z_back = (node_radius * node_radius - eps * eps).sqrt();

    let v_entry = builder::vertex(to_pt3(center + dir_out * h_entry + frame_x * radius));
    let v_back = builder::vertex(to_pt3(center - dir_out * z_back + frame_x * eps));

    let phi_entry = h_entry.atan2(radius);
    let phi_back = (-z_back).atan2(eps);
    let phi_mid = 0.5 * (phi_entry + phi_back);
    let p_mid =
        center + frame_x * (node_radius * phi_mid.cos()) + dir_out * (node_radius * phi_mid.sin());

    let meridian = builder::circle_arc(&v_entry, &v_back, to_pt3(p_mid));
    let side_shell: Shell =
        builder::rsweep(&meridian, to_pt3(center), to_vec3(dir_out), FULL_REVOLUTION);
    let mut faces: Vec<_> = side_shell.face_iter().cloned().collect();
    for bwire in side_shell.extract_boundaries() {
        let cap = builder::try_attach_plane(&[bwire.inverse()]).map_err(|e| {
            CoreError::InvalidParameter(format!("failed to cap tip dome boundary: {e}"))
        })?;
        faces.push(cap);
    }
    Solid::try_new(vec![Shell::from(faces)]).map_err(|e| {
        CoreError::InvalidParameter(format!("failed to construct tip dome solid: {e}"))
    })
}

fn candidate_sphere_orientations(
    circle_constraints: &[(DVec3, f64)],
    node_radius: f64,
) -> Vec<(DVec3, DVec3)> {
    let mut pole_dirs: Vec<DVec3> = vec![
        DVec3::Z,
        DVec3::X,
        DVec3::Y,
        DVec3::new(1.0, 1.0, 1.0).normalize(),
        DVec3::new(-1.0, 1.0, 1.0).normalize(),
        DVec3::new(1.0, -1.0, 1.0).normalize(),
        DVec3::new(1.0, 1.0, -1.0).normalize(),
    ];
    let golden_angle = PI * (3.0 - 5.0_f64.sqrt());
    let n_fib = 14usize;
    for i in 0..n_fib {
        let y = 1.0 - 2.0 * (i as f64 + 0.5) / (n_fib as f64);
        let r = (1.0 - y * y).max(0.0).sqrt();
        let theta = golden_angle * (i as f64);
        pole_dirs.push(DVec3::new(r * theta.cos(), y, r * theta.sin()).normalize());
    }

    let eps = (node_radius * 0.02).max(1e-3).min(node_radius * 0.25);
    let z_pole = (node_radius * node_radius - eps * eps).sqrt();
    let alpha_pole = (eps / node_radius).clamp(-1.0, 1.0).asin();

    let mut scored: Vec<(f64, usize, DVec3, DVec3)> = Vec::new();
    let mut idx_counter = 0usize;
    for ez in pole_dirs {
        let (bx, by) = orthonormal_frame(ez);
        for twist_i in 0..4 {
            let twist = (twist_i as f64) * (PI / 6.0);
            let (s, c) = twist.sin_cos();
            let ex = bx * c + by * s;
            let ey = ez.cross(ex).normalize();

            let mut min_score = f64::INFINITY;
            for &(d, alpha) in circle_constraints {
                let polar = d.dot(ez).abs().clamp(-1.0, 1.0).acos();
                let pole_clear = (polar - alpha).abs() - alpha_pole;
                min_score = min_score.min(pole_clear);

                for k in 0..3 {
                    let ang = (k as f64) * (TAU / 3.0);
                    let (sk, ck) = ang.sin_cos();
                    let merid_pt = ex * ck + ey * sk;
                    let merid_n = -ex * sk + ey * ck;

                    let tangency_clear =
                        (d.dot(merid_n).abs().clamp(-1.0, 1.0).asin() - alpha).abs();
                    min_score = min_score.min(tangency_clear);

                    for &sign in &[-1.0_f64, 1.0] {
                        let seam_v = (ez * (sign * z_pole) + merid_pt * eps) / node_radius;
                        let v_ang = d.dot(seam_v).clamp(-1.0, 1.0).acos();
                        min_score = min_score.min((v_ang - alpha).abs());
                    }
                }
            }
            scored.push((min_score, idx_counter, ex, ez));
            idx_counter += 1;
        }
    }

    scored.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
    scored.into_iter().map(|(_, _, ex, ez)| (ex, ez)).collect()
}

fn union_cluster_items(items: &[(bool, Solid)], tol: f64) -> Result<Solid> {
    let m = items.len();
    if m == 0 {
        return Err(CoreError::InvalidParameter(
            "brep_pipe cluster has no geometry".into(),
        ));
    }
    if m == 1 {
        return Ok(items[0].1.clone());
    }

    let mut boxes = Vec::with_capacity(m);
    for (_, s) in items {
        boxes.push(BBox3::from_solid(s)?);
    }

    let overlap_pad = tol.max(1e-4);
    let mut adj = vec![Vec::new(); m];
    for u in 0..m {
        for v in (u + 1)..m {
            if boxes[u].overlaps(&boxes[v], overlap_pad) {
                adj[u].push(v);
                adj[v].push(u);
            }
        }
    }

    let seed = (0..m)
        .max_by_key(|&u| (items[u].0, adj[u].len(), Reverse(u)))
        .ok_or_else(|| CoreError::InvalidParameter("brep_pipe cluster has no seed".into()))?;

    let mut merged = vec![false; m];
    merged[seed] = true;
    let mut acc = items[seed].1.clone();
    let mut acc_box = boxes[seed];
    let mut merged_count = 1usize;

    while merged_count < m {
        let next_idx = (0..m)
            .filter(|&v| !merged[v] && adj[v].iter().any(|&w| merged[w]))
            .max_by_key(|&v| {
                let sphere_nbrs = adj[v].iter().filter(|&&w| merged[w] && items[w].0).count();
                (items[v].0, sphere_nbrs, adj[v].len(), Reverse(v))
            })
            .or_else(|| {
                (0..m)
                    .filter(|&v| !merged[v] && acc_box.overlaps(&boxes[v], overlap_pad))
                    .max_by_key(|&v| (items[v].0, Reverse(v)))
            })
            .or_else(|| (0..m).find(|&v| !merged[v]))
            .ok_or_else(|| CoreError::InvalidParameter("brep_pipe cluster merge stalled".into()))?;

        let mut merged_ok = boolean(&acc, &items[next_idx].1, BoolOp::Union, tol);
        if merged_ok.is_err() {
            for mult in [0.5, 2.0, 0.25] {
                let alt_tol = (tol * mult).max(1e-5);
                if let Ok(next_acc) = boolean(&acc, &items[next_idx].1, BoolOp::Union, alt_tol) {
                    merged_ok = Ok(next_acc);
                    break;
                }
            }
        }
        acc = merged_ok?;
        acc_box = acc_box.merge(&boxes[next_idx]);
        merged[next_idx] = true;
        merged_count += 1;
    }

    Ok(acc)
}

struct ComponentContext<'a> {
    nodes: &'a [PipeNode],
    edges: &'a [PipeEdge],
    roles: &'a [EdgeRole],
    radius: f64,
    node_radius: f64,
    tol: f64,
}

fn solve_cluster(
    ctx: &ComponentContext<'_>,
    cluster_nodes: &[usize],
    cluster_node_set: &HashSet<usize>,
) -> Result<Solid> {
    let nodes = ctx.nodes;
    let edges = ctx.edges;
    let roles = ctx.roles;
    let radius = ctx.radius;
    let node_radius = ctx.node_radius;
    let tol = ctx.tol;
    let mut internal_edges = Vec::new();
    let mut stubs = Vec::new();
    let mut seen_internal = BTreeSet::new();

    for &u in cluster_nodes {
        for &ei in &nodes[u].incident {
            let e = edges[ei];
            match roles[ei] {
                EdgeRole::Internal => {
                    if cluster_node_set.contains(&e.u)
                        && cluster_node_set.contains(&e.v)
                        && seen_internal.insert(ei)
                    {
                        internal_edges.push(ei);
                    }
                }
                EdgeRole::Bridge { cut_u, cut_v } => {
                    let cut = if e.u == u { cut_u } else { cut_v };
                    stubs.push((ei, u, cut));
                }
            }
        }
    }

    if cluster_nodes.len() == 1
        && internal_edges.is_empty()
        && stubs.len() == 1
        && nodes[cluster_nodes[0]].incident.len() == 1
    {
        let (ei, u, _) = stubs[0];
        let e = edges[ei];
        let dir_out = edge_dir_from(&e, u);
        return build_tip_dome(nodes[u].pos, dir_out, e.frame_x, radius, node_radius);
    }

    let (lo, hi) = cluster_nodes.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(lo, hi), &u| (lo.min(nodes[u].pos), hi.max(nodes[u].pos)),
    );
    let cluster_center = (lo + hi) * 0.5;

    let scale = if radius < 1.0 { 1.0 / radius } else { 1.0 };
    let r_s = radius * scale;
    let nr_s = node_radius * scale;
    let alpha_cyl = (radius / node_radius).clamp(-1.0, 1.0).asin();
    let mut node_cands: Vec<(usize, Vec<(DVec3, DVec3)>)> = Vec::with_capacity(cluster_nodes.len());
    for &u in cluster_nodes {
        let mut constraints: Vec<(DVec3, f64)> = nodes[u]
            .incident
            .iter()
            .map(|&ei| (edge_dir_from(&edges[ei], u), alpha_cyl))
            .collect();
        for &w in cluster_nodes {
            if w == u {
                continue;
            }
            let delta = nodes[w].pos - nodes[u].pos;
            let dist = delta.length();
            if dist > 1e-9 && dist < 2.0 * node_radius {
                let alpha_sph = (dist / (2.0 * node_radius)).clamp(-1.0, 1.0).acos();
                constraints.push((delta / dist, alpha_sph));
            }
        }
        node_cands.push((u, candidate_sphere_orientations(&constraints, nr_s)));
    }

    let submerge_margin = (0.02 * node_radius).max(tol);
    let eff_tol = (tol * scale).min(0.005 * r_s).max(1e-5);
    let mut base_cyls: Vec<(bool, Solid)> = Vec::new();
    for &ei in &internal_edges {
        let e = edges[ei];
        if (0.5 * e.len).hypot(radius) <= node_radius - submerge_margin {
            continue;
        }
        let p0 = nodes[e.u].pos - cluster_center;
        let cyl = build_aligned_cylinder(p0 * scale, e.dir, e.len * scale, r_s, e.frame_x)?;
        base_cyls.push((false, cyl));
    }
    for &(ei, u, cut) in &stubs {
        let e = edges[ei];
        let dir_out = edge_dir_from(&e, u);
        let p0 = nodes[u].pos - cluster_center;
        let cyl = build_aligned_cylinder(p0 * scale, dir_out, cut * scale, r_s, e.frame_x)?;
        base_cyls.push((false, cyl));
    }

    let mut last_err = None;
    for rot_idx in 0..8 {
        let mut items: Vec<(bool, Solid)> =
            Vec::with_capacity(cluster_nodes.len() + base_cyls.len());
        let mut sphere_ok = true;
        for (idx, &(u, ref cands)) in node_cands.iter().enumerate() {
            let pick = cands[(rot_idx + idx * 3) % cands.len().min(16)];
            match build_oriented_sphere(
                (nodes[u].pos - cluster_center) * scale,
                nr_s,
                pick.0,
                pick.1,
            ) {
                Ok(sph) => items.push((true, sph)),
                Err(e) => {
                    last_err = Some(e);
                    sphere_ok = false;
                    break;
                }
            }
        }
        if !sphere_ok {
            continue;
        }
        items.extend(base_cyls.iter().cloned());

        match union_cluster_items(&items, eff_tol) {
            Ok(solid) => {
                let xform = Matrix4::from_translation(to_vec3(cluster_center))
                    * Matrix4::from_scale(1.0 / scale);
                return Ok(builder::transformed(&solid, xform));
            }
            Err(e) => {
                last_err = Some(e);
            }
        }
    }

    Err(last_err
        .unwrap_or_else(|| CoreError::InvalidParameter("brep_pipe cluster boolean failed".into())))
}

fn find_and_remove_cap(
    faces: &mut Vec<Face>,
    center: DVec3,
    normal: DVec3,
    radius: f64,
) -> Result<Face> {
    let tol = (1e-4 * radius).max(1e-5);
    let found_idx = faces.iter().position(|face| {
        if !matches!(face.surface(), Surface::Plane(_)) {
            return false;
        }
        let boundaries = face.boundaries();
        if boundaries.len() != 1 || boundaries[0].len() != 3 {
            return false;
        }
        let surf = face.oriented_surface();
        let n_raw = surf.normal(0.5, 0.5);
        let n = DVec3::new(n_raw.x, n_raw.y, n_raw.z);
        if n.dot(normal) < 1.0 - 1e-5 {
            return false;
        }
        for edge in boundaries[0].edge_iter() {
            let p = to_dvec3(edge.front().point());
            let d = p - center;
            if d.dot(normal).abs() > tol || (d.length() - radius).abs() > tol {
                return false;
            }
            let c = edge.oriented_curve();
            let (t0, t1) = c.range_tuple();
            let pm = to_dvec3(c.subs(0.5 * (t0 + t1)));
            let dm = pm - center;
            if dm.dot(normal).abs() > tol || (dm.length() - radius).abs() > tol {
                return false;
            }
        }
        true
    });

    if let Some(idx) = found_idx {
        Ok(faces.swap_remove(idx))
    } else {
        Err(CoreError::InvalidParameter(
            "brep_pipe stitching failed: bridge endcap missing or divided by cluster boolean"
                .into(),
        ))
    }
}

fn angle_in_frame(pt: DVec3, center: DVec3, fx: DVec3, fy: DVec3) -> f64 {
    let d = pt - center;
    d.dot(fy).atan2(d.dot(fx)).rem_euclid(TAU)
}

fn circular_tube_strip_surface(
    c_u: &Curve,
    c_v: &Curve,
    dir: DVec3,
    center_u: DVec3,
) -> Result<Surface> {
    let (Curve::NurbsCurve(nu), Curve::NurbsCurve(nv)) = (c_u, c_v) else {
        return Err(CoreError::InvalidParameter(
            "brep_pipe stitching failed: expected NURBS circular rim edge".into(),
        ));
    };
    let mut bsp_u = nu.non_rationalized().clone();
    let mut bsp_v = nv.non_rationalized().clone();
    bsp_u.knot_normalize();
    bsp_v.knot_normalize();

    let surf = NurbsSurface::new(BSplineSurface::homotopy(bsp_u, bsp_v));
    let mid_n = surf.normal(0.5, 0.5);
    let mid_p = surf.subs(0.5, 0.5);
    let radial = to_dvec3(mid_p) - center_u - dir * (to_dvec3(mid_p) - center_u).dot(dir);
    let n_vec = DVec3::new(mid_n.x, mid_n.y, mid_n.z);
    if n_vec.dot(radial) <= 0.0 {
        return Err(CoreError::InvalidParameter(
            "brep_pipe stitching failed: inverted cylindrical strip surface normal".into(),
        ));
    }
    Ok(Surface::NurbsSurface(surf))
}

fn ordered_cap_edges(
    cap: &Face,
    center: DVec3,
    fx: DVec3,
    fy: DVec3,
    sort_by_front: bool,
    ref_angle: Option<f64>,
) -> Result<[Edge; 3]> {
    let wire =
        cap.boundaries().into_iter().next().ok_or_else(|| {
            CoreError::InvalidParameter("brep_pipe cap missing boundary wire".into())
        })?;
    let anchor = ref_angle.map(|a| a - PI / 3.0).unwrap_or(0.0);
    let mut edges: Vec<(f64, Edge)> = wire
        .edge_iter()
        .map(|edge| {
            let pt = if sort_by_front {
                edge.front().point()
            } else {
                edge.back().point()
            };
            let raw_ang = angle_in_frame(to_dvec3(pt), center, fx, fy);
            let ang = if ref_angle.is_some() {
                (raw_ang - anchor).rem_euclid(TAU)
            } else {
                raw_ang
            };
            (ang, edge.clone())
        })
        .collect();
    if edges.len() != 3 {
        return Err(CoreError::InvalidParameter(format!(
            "brep_pipe cap expected 3 rim edges, found {}",
            edges.len()
        )));
    }
    edges.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok([edges[0].1.clone(), edges[1].1.clone(), edges[2].1.clone()])
}

fn stitch_component(
    nodes: &[PipeNode],
    edges: &[PipeEdge],
    roles: &[EdgeRole],
    clusters: &[Vec<usize>],
    cluster_solids: Vec<Solid>,
    radius: f64,
) -> Result<Solid> {
    let mut cluster_of = vec![0usize; nodes.len()];
    for (cid, members) in clusters.iter().enumerate() {
        for &u in members {
            cluster_of[u] = cid;
        }
    }

    let mut cluster_faces: Vec<Vec<Face>> = cluster_solids
        .into_iter()
        .map(|s| s.face_iter().cloned().collect())
        .collect();

    let mut bridge_faces: Vec<Face> = Vec::new();
    for (ei, &role) in roles.iter().enumerate() {
        let EdgeRole::Bridge { cut_u, cut_v } = role else {
            continue;
        };
        let e = edges[ei];
        let c_u = cluster_of[e.u];
        let c_v = cluster_of[e.v];
        let center_u = nodes[e.u].pos + e.dir * cut_u;
        let center_v = nodes[e.v].pos - e.dir * cut_v;

        let cap_u = find_and_remove_cap(&mut cluster_faces[c_u], center_u, e.dir, radius)?;
        let cap_v = find_and_remove_cap(&mut cluster_faces[c_v], center_v, -e.dir, radius)?;

        let eu = ordered_cap_edges(&cap_u, center_u, e.frame_x, e.frame_y, true, None)?;
        let ref_a0 = angle_in_frame(
            to_dvec3(eu[0].front().point()),
            center_u,
            e.frame_x,
            e.frame_y,
        );
        let ev_cw = ordered_cap_edges(&cap_v, center_v, e.frame_x, e.frame_y, false, Some(ref_a0))?;

        let mut seam_edges = Vec::with_capacity(3);
        for k in 0..3 {
            let vu = eu[k].front();
            let vv = ev_cw[k].back();
            let au = angle_in_frame(to_dvec3(vu.point()), center_u, e.frame_x, e.frame_y);
            let av = angle_in_frame(to_dvec3(vv.point()), center_v, e.frame_x, e.frame_y);
            let da = (au - av + PI).rem_euclid(TAU) - PI;
            if da.abs() > 1e-2 {
                return Err(CoreError::InvalidParameter(format!(
                    "brep_pipe stitching failed: misaligned rim angles ({au:.4} vs {av:.4})"
                )));
            }
            let line = Curve::Line(Line(vu.point(), vv.point()));
            let seam = Edge::try_new(vu, vv, line).map_err(|err| {
                CoreError::InvalidParameter(format!(
                    "brep_pipe stitching failed creating seam edge: {err}"
                ))
            })?;
            seam_edges.push(seam);
        }

        for k in 0..3 {
            let next_k = (k + 1) % 3;
            let wire = Wire::from(vec![
                eu[k].clone(),
                seam_edges[next_k].clone(),
                ev_cw[k].clone(),
                seam_edges[k].inverse(),
            ]);
            let surf = circular_tube_strip_surface(
                &eu[k].oriented_curve(),
                &ev_cw[k].inverse().oriented_curve(),
                e.dir,
                center_u,
            )?;
            let strip = Face::try_new(vec![wire], surf).map_err(|err| {
                CoreError::InvalidParameter(format!(
                    "brep_pipe stitching failed creating tube strip face: {err}"
                ))
            })?;
            bridge_faces.push(strip);
        }
    }

    let mut all_faces = Vec::new();
    for faces in cluster_faces {
        all_faces.extend(faces);
    }
    all_faces.extend(bridge_faces);

    let shell = Shell::from(all_faces);
    Solid::try_new(vec![shell]).map_err(|err| {
        CoreError::InvalidParameter(format!(
            "brep_pipe stitching failed closing component shell: {err}"
        ))
    })
}

pub(crate) fn pipe_network_merged(
    curves: &[Polyline],
    radius: f64,
    node_radius: f64,
    tol: f64,
) -> Result<Vec<Brep>> {
    check_length(radius, "brep_pipe radius")?;
    check_length(node_radius, "brep_pipe node_radius")?;
    check_finite_f64(tol, "brep_pipe tolerance")?;
    if radius <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "brep_pipe radius must be > 0, got {radius}"
        )));
    }
    if tol <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "brep_pipe tolerance must be > 0, got {tol}"
        )));
    }
    if node_radius <= radius {
        return Err(CoreError::InvalidParameter(format!(
            "brep_pipe with merge=true requires node_radius > radius (for example 1.25 * radius) to avoid tangent seams, got radius={radius}, node_radius={node_radius}"
        )));
    }
    for curve in curves {
        check_curve(curve, "brep_pipe curve point")?;
    }

    let (nodes, edges) = build_graph(curves)?;
    let components = connected_components(&nodes, &edges);
    let mut out = Vec::with_capacity(components.len());

    for (comp_nodes_global, comp_edges_global) in components {
        let comp_points: Vec<DVec3> = comp_nodes_global
            .iter()
            .map(|&idx| nodes[idx].pos)
            .collect();
        let frame = local_frame(&comp_points);

        let mut node_remap: HashMap<usize, usize> = HashMap::with_capacity(comp_nodes_global.len());
        let mut local_nodes = Vec::with_capacity(comp_nodes_global.len());
        for (li, &gi) in comp_nodes_global.iter().enumerate() {
            let local_pos = nodes[gi].pos - frame;
            let extent = local_pos.abs().max_element() + node_radius;
            if !extent.is_finite() || extent > MAX_BREP_SIZE {
                return Err(too_big("brep_pipe component extent", extent));
            }
            node_remap.insert(gi, li);
            local_nodes.push(PipeNode {
                pos: local_pos,
                incident: Vec::new(),
            });
        }

        let mut local_edges = Vec::with_capacity(comp_edges_global.len());
        for &gei in &comp_edges_global {
            let ge = edges[gei];
            let lu = node_remap[&ge.u];
            let lv = node_remap[&ge.v];
            let delta = local_nodes[lv].pos - local_nodes[lu].pos;
            let len = delta.length();
            let dir = delta / len;
            let (frame_x, frame_y) = orthonormal_frame(dir);
            let lei = local_edges.len();
            local_edges.push(PipeEdge {
                u: lu,
                v: lv,
                dir,
                len,
                frame_x,
                frame_y,
            });
            local_nodes[lu].incident.push(lei);
            local_nodes[lv].incident.push(lei);
        }

        let (roles, clusters) =
            decompose_component(&local_nodes, &local_edges, radius, node_radius, tol);
        let ctx = ComponentContext {
            nodes: &local_nodes,
            edges: &local_edges,
            roles: &roles,
            radius,
            node_radius,
            tol,
        };

        let mut cluster_solids = Vec::with_capacity(clusters.len());
        for cluster_nodes in &clusters {
            let cluster_set: HashSet<usize> = cluster_nodes.iter().copied().collect();
            let solid = solve_cluster(&ctx, cluster_nodes, &cluster_set)?;
            cluster_solids.push(solid);
        }

        let solid = stitch_component(
            &local_nodes,
            &local_edges,
            &roles,
            &clusters,
            cluster_solids,
            radius,
        )?;
        out.push(Brep::placed(solid, frame, "brep_pipe")?);
    }

    Ok(out)
}
