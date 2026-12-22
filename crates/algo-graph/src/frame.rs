//! Frame analysis operators: `frame_analysis` (beams with rigid joints, see `algo_core::frame`)
//! and `frame_section` (properties of common cross-sections to wire into it).

use std::collections::BTreeMap;
use std::f64::consts::PI;

use algo_core::{
    CoreError, DataTree, FrameInput, FrameLoad, FrameMember, FrameSection, FrameSupport, Polyline, Value,
    ValueType, analyze_frame, member_mesh,
};
use glam::DVec3;
use serde_json::json;

use crate::nodes::{numbers, one_or_each, require_finite, require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, eval_item_node_multi, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

fn invalid(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

fn bools(slice: &[Value]) -> Result<Vec<bool>, CoreError> {
    slice.iter().map(Value::as_bool).collect()
}

fn vectors(slice: &[Value]) -> Result<Vec<DVec3>, CoreError> {
    slice.iter().map(Value::as_vector).collect()
}

fn points(slice: &[Value]) -> Result<Vec<DVec3>, CoreError> {
    slice.iter().map(Value::as_point).collect()
}

/// Like `one_or_each`, but an empty list means `fallback` for every item.
fn none_one_or_each<T: Clone>(values: Vec<T>, count: usize, fallback: T, label: &str) -> Result<Vec<T>, CoreError> {
    if values.is_empty() { Ok(vec![fallback; count]) } else { one_or_each(values, count, label) }
}

/// Replace zeros with the matching fallback value (for "0 = derive it" inputs).
fn or_default(values: Vec<f64>, fallback: impl Fn(usize) -> f64) -> Vec<f64> {
    values.into_iter().enumerate().map(|(i, v)| if v == 0.0 { fallback(i) } else { v }).collect()
}

pub struct FrameAnalysisNode;

const PORTS: [&str; 27] = [
    "elements", "supports", "support_fixity", "support_rotation_fixity", "load_points", "loads_kn",
    "moments_knm", "line_loads_kn_m", "area_mm2", "iy_mm4", "iz_mm4", "j_mm4", "wy_mm3", "wz_mm3",
    "e_modulus_mpa", "shear_modulus_mpa", "yield_mpa", "density_kg_m3", "up_vector", "release_start",
    "release_end", "self_weight", "model_unit_m", "tolerance", "split_at_nodes", "deform_scale",
    "display_radius",
];

const OUTS: [&str; 22] = [
    "members", "deformed", "moment_diagram", "axial_force_kn", "shear_y_kn", "shear_z_kn", "torsion_knm",
    "moment_y_knm", "moment_z_knm", "stress_mpa", "utilization", "local_z", "nodes", "displacement_mm",
    "rotation_deg", "reactions_kn", "reaction_moments_knm", "max_displacement_mm", "max_utilization",
    "max_moment_knm", "mass_kg", "mesh",
];

impl NodeOp for FrameAnalysisNode {
    fn meta(&self) -> NodeMeta {
        let per_curve = "; one for all curves or one per curve";
        NodeMeta {
            op: "frame_analysis".into(),
            category: "structure".into(),
            description: "Linear-elastic 3D frame analysis (direct stiffness method): every curve segment is a beam with rigid joints that carries axial force, shear, torsion and bending about both axes (Euler-Bernoulli, shear deformation ignored). End points within `tolerance` merge into nodes; members are split where another node lies on them, and where a support or load point lies inside a member. Supports hold any of the six directions (fixed by default; set `support_rotation_fixity` to [0, 0, 0] for a pin). `release_start` / `release_end` put a bending hinge at a curve's ends; a member hinged at both ends is a pin-ended bar. Loads: point forces and moments at points, uniform line loads per curve (global, per metre of member) and self-weight. Member axes: local x along the member, local z toward `up_vector` (default +Z, so a horizontal beam bends about y under gravity: put the strong-axis values in `iy_mm4` and `wy_mm3`; members parallel to it use +X), local y = z x x. Moments and displacements include the bending between nodes. Directions nothing stiffens are restrained automatically when unloaded; a load along one, or any other unstable structure, fails with the node and direction that can move. Each branch is one analysis. Units: geometry in model units (`model_unit_m` metres each), loads in kN, kN·m and kN/m, section properties in mm, stresses in MPa, displacements in mm.".into(),
            inputs: vec![
                port("elements", ValueType::Curve, ParamAccess::List, None, "Member centre lines; each segment of each curve becomes a beam (e.g. from `line`)"),
                port("supports", ValueType::Point, ParamAccess::List, None, "Support points, each on a member (at an end or inside it)"),
                port("support_fixity", ValueType::Vector, ParamAccess::List, Some(json!([1.0, 1.0, 1.0])), "Restrained global translations per support as [x, y, z], 1 = fixed, 0 = free; one for all supports or one per support"),
                port("support_rotation_fixity", ValueType::Vector, ParamAccess::List, Some(json!([1.0, 1.0, 1.0])), "Restrained rotations about the global axes per support as [x, y, z]: [1, 1, 1] is a fixed (clamped) support, [0, 0, 0] a pin; one for all or one per support"),
                port("load_points", ValueType::Point, ParamAccess::List, Some(json!([])), "Points where point loads and moments act, each on a member (at an end or inside it)"),
                port("loads_kn", ValueType::Vector, ParamAccess::List, Some(json!([])), "Point force vectors in kN; empty for none, one for all load points or one per load point"),
                port("moments_knm", ValueType::Vector, ParamAccess::List, Some(json!([])), "Point moment vectors in kN·m about the global axes (right-hand rule); empty for none, one for all load points or one per load point"),
                port("line_loads_kn_m", ValueType::Vector, ParamAccess::List, Some(json!([])), &format!("Uniform load along each curve in kN per metre of member, global direction (e.g. [0, 0, -5]); empty for none{per_curve}")),
                port("area_mm2", ValueType::Number, ParamAccess::List, None, &format!("Cross-section area in mm²{per_curve} (see `frame_section`)")),
                port("iy_mm4", ValueType::Number, ParamAccess::List, None, &format!("Second moment of area about local y in mm⁴ (bending in the member's x-z plane, the strong axis of a section whose depth is along z){per_curve}")),
                port("iz_mm4", ValueType::Number, ParamAccess::List, Some(json!(0.0)), &format!("Second moment of area about local z in mm⁴; 0 = same as `iy_mm4`{per_curve}")),
                port("j_mm4", ValueType::Number, ParamAccess::List, Some(json!(0.0)), &format!("Torsion constant in mm⁴; 0 = Iy + Iz (exact for round bars and tubes only){per_curve}")),
                port("wy_mm3", ValueType::Number, ParamAccess::List, None, &format!("Elastic section modulus about local y in mm³ (Iy / largest distance along z){per_curve}")),
                port("wz_mm3", ValueType::Number, ParamAccess::List, Some(json!(0.0)), &format!("Elastic section modulus about local z in mm³; 0 = same as `wy_mm3`{per_curve}")),
                port("e_modulus_mpa", ValueType::Number, ParamAccess::List, Some(json!(210000.0)), &format!("Young's modulus in MPa; steel 210000, aluminium 70000, softwood about 11000{per_curve}")),
                port("shear_modulus_mpa", ValueType::Number, ParamAccess::List, Some(json!(0.0)), &format!("Shear modulus in MPa; 0 = E / 2.6 (Poisson's ratio 0.3){per_curve}")),
                port("yield_mpa", ValueType::Number, ParamAccess::List, Some(json!(235.0)), &format!("Yield (design) stress in MPa used for utilization{per_curve}")),
                port("density_kg_m3", ValueType::Number, ParamAccess::List, Some(json!(7850.0)), &format!("Material density in kg/m³ for self-weight and `mass_kg`{per_curve}")),
                port("up_vector", ValueType::Vector, ParamAccess::List, Some(json!([0.0, 0.0, 1.0])), &format!("Direction local z leans toward, to turn sections about their member{per_curve}")),
                port("release_start", ValueType::Bool, ParamAccess::List, Some(json!(false)), &format!("Bending hinge at the start of the curve (its first point){per_curve}")),
                port("release_end", ValueType::Bool, ParamAccess::List, Some(json!(false)), &format!("Bending hinge at the end of the curve (its last point){per_curve}")),
                port("self_weight", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Add member self-weight as a line load in -Z"),
                port("model_unit_m", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Length of one model unit in metres: 1 for metres, 0.001 for millimetres"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.001)), "Node merge distance in model units (> 0)"),
                port("split_at_nodes", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Split members where another member's end lies on them, so members ending mid-span connect"),
                port("deform_scale", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Scale factor for `deformed` and `moment_diagram`; 0 picks scales so the largest displacement and the largest moment each show as 5% of the model size"),
                port("display_radius", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Radius in model units of the members in `mesh`; 0 picks 0.6% of the model size"),
            ],
            outputs: vec![
                out_port("members", ValueType::Curve, "Analysed members as 2-point lines, in result order (after splitting)"),
                out_port("deformed", ValueType::Curve, "Each member's bent shape on the displaced nodes, displacements scaled (a curve through its stations)"),
                out_port("moment_diagram", ValueType::Curve, "Bending moment diagram per member, drawn on the tension side (closed outlines); scale follows `deform_scale`"),
                out_port("axial_force_kn", ValueType::Number, "Axial force per member in kN, tension positive (value of largest magnitude along it)"),
                out_port("shear_y_kn", ValueType::Number, "Shear force along local y per member in kN (largest magnitude, with its sign)"),
                out_port("shear_z_kn", ValueType::Number, "Shear force along local z per member in kN (largest magnitude, with its sign)"),
                out_port("torsion_knm", ValueType::Number, "Torsion per member in kN·m"),
                out_port("moment_y_knm", ValueType::Number, "Bending moment about local y per member in kN·m (largest magnitude, with its sign; positive puts the +z side in tension)"),
                out_port("moment_z_knm", ValueType::Number, "Bending moment about local z per member in kN·m (largest magnitude, with its sign; positive puts the -y side in tension)"),
                out_port("stress_mpa", ValueType::Number, "Largest normal stress per member in MPa: |N|/A + |My|/Wy + |Mz|/Wz"),
                out_port("utilization", ValueType::Number, "Per member: max(stress / yield, compression / Euler load with the smaller I and the length of the straight run the member is part of); above 1 means overloaded. Supports, corners and nodes where other members meet the run end that length; load points, and vertices or line ends where one member just carries on straight, don't. Shear and torsion stresses are not included"),
                out_port("local_z", ValueType::Vector, "Local z axis of each member (check section orientation)"),
                out_port("nodes", ValueType::Point, "Node positions in model units"),
                out_port("displacement_mm", ValueType::Vector, "Displacement per node in mm"),
                out_port("rotation_deg", ValueType::Vector, "Rotation per node about the global axes in degrees"),
                out_port("reactions_kn", ValueType::Vector, "Reaction force per support in kN, in the order of `supports`"),
                out_port("reaction_moments_knm", ValueType::Vector, "Reaction moment per support in kN·m, in the order of `supports`"),
                out_port("max_displacement_mm", ValueType::Number, "Largest displacement in mm, anywhere along the members"),
                out_port("max_utilization", ValueType::Number, "Largest member utilization"),
                out_port("max_moment_knm", ValueType::Number, "Largest resultant bending moment in kN·m"),
                out_port("mass_kg", ValueType::Number, "Total member mass in kg (length x area x density), e.g. as an objective for `locust optimize`"),
                out_port("mesh", ValueType::Mesh, "Members as prisms coloured by utilization: blue 0, green 0.5, yellow 0.75, red 1, magenta above 1"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        let trees: Vec<&DataTree<Value>> =
            PORTS.iter().map(|name| require_input(inputs, name)).collect::<Result<_, _>>()?;
        let mut out_trees: Vec<DataTree<Value>> = OUTS.iter().map(|_| DataTree::new()).collect();
        for (path, s) in DataTree::match_branches(&trees) {
            let branch = analyze_branch(&s)?;
            for (tree, items) in out_trees.iter_mut().zip(branch) {
                tree.insert_branch(path.clone(), items);
            }
        }
        Ok(OUTS.iter().map(|n| n.to_string()).zip(out_trees).collect())
    }
}

fn fixity(v: DVec3) -> [bool; 3] {
    [v.x != 0.0, v.y != 0.0, v.z != 0.0]
}

fn analyze_branch(s: &[&[Value]]) -> Result<Vec<Vec<Value>>, CoreError> {
    let unit = require_finite(single_item(s[22], "model_unit_m")?.as_number()?, "model_unit_m")?;
    if unit <= 0.0 {
        return Err(invalid(format!("model_unit_m must be > 0, got {unit}")));
    }
    let tolerance = single_item(s[23], "tolerance")?.as_number()?;
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Err(invalid(format!("tolerance must be > 0, got {tolerance}")));
    }

    // Members: every segment of every curve, with that curve's section, axes and loads.
    let curves: Vec<&Polyline> = s[0].iter().map(Value::as_curve).collect::<Result<_, _>>()?;
    let n = curves.len();
    let each = |i: usize, label: &str| -> Result<Vec<f64>, CoreError> { one_or_each(numbers(s[i])?, n, label) };
    let area = each(8, "area_mm2")?;
    let iy = each(9, "iy_mm4")?;
    let iz = each(10, "iz_mm4")?;
    let iz = or_default(iz, |i| iy[i]);
    let j = each(11, "j_mm4")?;
    let j = or_default(j, |i| iy[i] + iz[i]);
    let wy = each(12, "wy_mm3")?;
    let wz = each(13, "wz_mm3")?;
    let wz = or_default(wz, |i| wy[i]);
    let e_mod = each(14, "e_modulus_mpa")?;
    let g_mod = each(15, "shear_modulus_mpa")?;
    let g_mod = or_default(g_mod, |i| e_mod[i] / 2.6);
    let fy = each(16, "yield_mpa")?;
    let density = each(17, "density_kg_m3")?;
    let up = one_or_each(vectors(s[18])?, n, "up_vector")?;
    let rel_start = one_or_each(bools(s[19])?, n, "release_start")?;
    let rel_end = one_or_each(bools(s[20])?, n, "release_end")?;
    let line_loads = none_one_or_each(vectors(s[7])?, n, DVec3::ZERO, "line_loads_kn_m")?;

    let mut members = Vec::new();
    let mut mass_kg = 0.0;
    for (ci, curve) in curves.iter().enumerate() {
        let pts = curve.points();
        let mut pairs: Vec<[DVec3; 2]> = pts.windows(2).map(|w| [w[0], w[1]]).collect();
        if curve.is_closed() {
            pairs.push([pts[pts.len() - 1], pts[0]]);
        }
        let section = FrameSection {
            area_m2: area[ci] * 1e-6,
            iy_m4: iy[ci] * 1e-12,
            iz_m4: iz[ci] * 1e-12,
            j_m4: j[ci] * 1e-12,
            wy_m3: wy[ci] * 1e-9,
            wz_m3: wz[ci] * 1e-9,
            e_modulus_pa: e_mod[ci] * 1e6,
            g_modulus_pa: g_mod[ci] * 1e6,
            yield_pa: fy[ci] * 1e6,
            density_kg_m3: density[ci],
        };
        let last = pairs.len().saturating_sub(1);
        // A closed curve has no start or end to release.
        let open = !curve.is_closed();
        for (k, [a, b]) in pairs.into_iter().enumerate() {
            let (a, b) = (a * unit, b * unit);
            mass_kg += a.distance(b) * section.area_m2 * section.density_kg_m3;
            members.push(FrameMember {
                ends: [a, b],
                section,
                up: up[ci],
                release: [open && k == 0 && rel_start[ci], open && k == last && rel_end[ci]],
                line_load_n_m: line_loads[ci] * 1e3,
            });
        }
    }

    let support_pts = points(s[1])?;
    let trans = one_or_each(vectors(s[2])?, support_pts.len(), "support_fixity")?;
    let rot = one_or_each(vectors(s[3])?, support_pts.len(), "support_rotation_fixity")?;
    let supports = support_pts
        .iter()
        .zip(trans.iter().zip(&rot))
        .map(|(p, (t, r))| {
            let (t, r) = (fixity(*t), fixity(*r));
            FrameSupport { point: *p * unit, fixed: [t[0], t[1], t[2], r[0], r[1], r[2]] }
        })
        .collect();

    let load_pts = points(s[4])?;
    let forces = vectors(s[5])?;
    let moments = vectors(s[6])?;
    if load_pts.is_empty() && (!forces.is_empty() || !moments.is_empty()) {
        return Err(invalid("loads_kn or moments_knm is set but load_points is empty; add the points where the loads act"));
    }
    let forces = none_one_or_each(forces, load_pts.len(), DVec3::ZERO, "loads_kn")?;
    let moments = none_one_or_each(moments, load_pts.len(), DVec3::ZERO, "moments_knm")?;
    let loads = load_pts
        .iter()
        .zip(forces.iter().zip(&moments))
        .map(|(p, (f, m))| FrameLoad { point: *p * unit, force_n: *f * 1e3, moment_nm: *m * 1e3 })
        .collect();

    let r = analyze_frame(&FrameInput {
        members,
        supports,
        loads,
        self_weight: single_item(s[21], "self_weight")?.as_bool()?,
        tolerance_m: tolerance * unit,
        split_at_nodes: single_item(s[24], "split_at_nodes")?.as_bool()?,
    })?;

    // Back to model units for geometry.
    let nodes: Vec<DVec3> = r.nodes.iter().map(|p| *p / unit).collect();
    let bbox = algo_core::BBox::from_points(&nodes).ok_or_else(|| invalid("frame has no nodes"))?;
    let size = DVec3::from_array(bbox.size()).length();
    let max_disp_model = r.max_displacement_m() / unit;
    let max_moment = r.stations.iter().flatten().map(|st| st.my.hypot(st.mz)).fold(0.0, f64::max);
    let given = require_finite(single_item(s[25], "deform_scale")?.as_number()?, "deform_scale")?;
    let disp_scale = if given != 0.0 { given } else if max_disp_model > 0.0 { 0.05 * size / max_disp_model } else { 1.0 };
    // Moment diagram: model units per N·m; with a given scale, per kN·m.
    let moment_scale = if given != 0.0 { given * 1e-3 } else if max_moment > 0.0 { 0.05 * size / max_moment } else { 0.0 };
    let mut radius = require_finite(single_item(s[26], "display_radius")?.as_number()?, "display_radius")?;
    if radius == 0.0 {
        radius = 0.006 * size;
    }

    let member_lines: Vec<[DVec3; 2]> = r.members.iter().map(|&[a, b]| [nodes[a], nodes[b]]).collect();
    let mut out: Vec<Vec<Value>> = vec![Vec::new(); OUTS.len()];
    for (mi, &[a, b]) in member_lines.iter().enumerate() {
        out[0].push(Value::Curve(Polyline::new(vec![a, b], false)?));
        let axis = b - a;
        let len_m = r.stations[mi].last().map_or(1.0, |st| st.x_m);
        let shape: Vec<DVec3> = r.stations[mi]
            .iter()
            .zip(&r.station_displacements[mi])
            .map(|(st, d)| a + axis * (st.x_m / len_m) + *d / unit * disp_scale)
            .collect();
        out[1].push(Value::Curve(Polyline::new(shape, false)?));
        let [_, y, z] = r.axes[mi];
        let mut outline: Vec<DVec3> = r.stations[mi]
            .iter()
            .map(|st| a + axis * (st.x_m / len_m) + (z * st.my - y * st.mz) * moment_scale)
            .collect();
        outline.push(b);
        outline.push(a);
        out[2].push(Value::Curve(Polyline::new(outline, true)?));
    }
    let num = |v: &[f64], k: f64| v.iter().map(|x| Value::Number(x * k)).collect::<Vec<_>>();
    out[3] = num(&r.axial_n, 1e-3);
    out[4] = num(&r.shear_y_n, 1e-3);
    out[5] = num(&r.shear_z_n, 1e-3);
    out[6] = num(&r.torsion_nm, 1e-3);
    out[7] = num(&r.moment_y_nm, 1e-3);
    out[8] = num(&r.moment_z_nm, 1e-3);
    out[9] = num(&r.stress_pa, 1e-6);
    out[10] = num(&r.utilization, 1.0);
    out[11] = r.axes.iter().map(|ax| Value::Vector(ax[2])).collect();
    out[12] = nodes.iter().map(|&p| Value::Point(p)).collect();
    out[13] = r.displacements.iter().map(|&d| Value::Vector(d * 1e3)).collect();
    out[14] = r.rotations.iter().map(|&d| Value::Vector(d * (180.0 / PI))).collect();
    out[15] = r.reactions_n.iter().map(|&v| Value::Vector(v * 1e-3)).collect();
    out[16] = r.reaction_moments_nm.iter().map(|&v| Value::Vector(v * 1e-3)).collect();
    out[17] = vec![Value::Number(r.max_displacement_m() * 1e3)];
    out[18] = vec![Value::Number(r.max_utilization())];
    out[19] = vec![Value::Number(max_moment * 1e-3)];
    out[20] = vec![Value::Number(mass_kg)];
    out[21] = vec![Value::Mesh(member_mesh(&member_lines, &r.utilization, radius)?)];
    Ok(out)
}

pub struct FrameSectionNode;

const SECTION_OUTS: [&str; 8] = ["area_mm2", "iy_mm4", "iz_mm4", "j_mm4", "wy_mm3", "wz_mm3", "mass_kg_m", "wall_ratio"];

/// Properties of a section: `[A, Iy, Iz, J, Wy, Wz]` in mm units. `b` is the width along local y,
/// `h` the depth along local z, `t` the wall (or web) thickness, `tf` the flange thickness.
pub fn section_properties(shape: &str, b: f64, h: f64, t: f64, tf: f64) -> Result<[f64; 6], CoreError> {
    let need = |v: f64, label: &str| -> Result<f64, CoreError> {
        if v.is_finite() && v > 0.0 { Ok(v) } else { Err(invalid(format!("frame_section {shape} needs {label} > 0, got {v}"))) }
    };
    Ok(match shape {
        "circle" => {
            let d = need(b, "width_mm (the diameter)")?;
            let i = PI * d.powi(4) / 64.0;
            [PI * d * d / 4.0, i, i, 2.0 * i, i / (d / 2.0), i / (d / 2.0)]
        }
        "tube" => {
            let d = need(b, "width_mm (the outside diameter)")?;
            let t = need(t, "thickness_mm")?;
            if 2.0 * t >= d {
                return Err(invalid(format!("frame_section tube wall {t} mm is too thick for diameter {d} mm")));
            }
            let di = d - 2.0 * t;
            let i = PI * (d.powi(4) - di.powi(4)) / 64.0;
            [PI * (d * d - di * di) / 4.0, i, i, 2.0 * i, i / (d / 2.0), i / (d / 2.0)]
        }
        "rectangle" => {
            let (b, h) = (need(b, "width_mm")?, need(h, "height_mm")?);
            let (long, short) = (b.max(h), b.min(h));
            // Torsion constant of a solid rectangle (Roark).
            let j = long * short.powi(3) * (1.0 / 3.0 - 0.21 * short / long * (1.0 - short.powi(4) / (12.0 * long.powi(4))));
            [b * h, b * h.powi(3) / 12.0, h * b.powi(3) / 12.0, j, b * h * h / 6.0, h * b * b / 6.0]
        }
        "box" => {
            let (b, h, t) = (need(b, "width_mm")?, need(h, "height_mm")?, need(t, "thickness_mm")?);
            if 2.0 * t >= b.min(h) {
                return Err(invalid(format!("frame_section box wall {t} mm is too thick for {b} x {h} mm")));
            }
            let (bi, hi) = (b - 2.0 * t, h - 2.0 * t);
            let iy = (b * h.powi(3) - bi * hi.powi(3)) / 12.0;
            let iz = (h * b.powi(3) - hi * bi.powi(3)) / 12.0;
            // Thin-walled closed section (Bredt): J = 4 Am² t / perimeter of the mid-line.
            let (bm, hm) = (b - t, h - t);
            let j = 2.0 * t * bm * bm * hm * hm / (bm + hm);
            [b * h - bi * hi, iy, iz, j, iy / (h / 2.0), iz / (b / 2.0)]
        }
        "i_beam" => {
            let (b, h, tw) = (need(b, "width_mm (flange width)")?, need(h, "height_mm")?, need(t, "thickness_mm (web)")?);
            let tf = if tf == 0.0 { tw } else { need(tf, "flange_mm")? };
            if 2.0 * tf >= h || tw >= b {
                return Err(invalid(format!("frame_section i_beam plates ({tw} mm web, {tf} mm flange) do not fit {b} x {h} mm")));
            }
            let hw = h - 2.0 * tf;
            let iy = (b * h.powi(3) - (b - tw) * hw.powi(3)) / 12.0;
            let iz = 2.0 * tf * b.powi(3) / 12.0 + hw * tw.powi(3) / 12.0;
            // Open thin-walled section: sum of b t³ / 3 over the plates (mid-line lengths).
            let j = (2.0 * b * tf.powi(3) + (h - tf) * tw.powi(3)) / 3.0;
            [2.0 * b * tf + hw * tw, iy, iz, j, iy / (h / 2.0), iz / (b / 2.0)]
        }
        other => {
            return Err(invalid(format!(
                "frame_section shape must be circle, tube, rectangle, box or i_beam, got '{other}'"
            )));
        }
    })
}

/// Slenderness of a section's walls (see the `wall_ratio` output); sizes already checked.
fn wall_ratio(shape: &str, b: f64, h: f64, t: f64, tf: f64) -> f64 {
    match shape {
        "tube" => b / t,
        "box" => b.max(h) / t,
        "i_beam" => {
            let tf = if tf == 0.0 { t } else { tf };
            ((h - 2.0 * tf) / t).max((b - t) / (2.0 * tf))
        }
        _ => 0.0,
    }
}

impl NodeOp for FrameSectionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "frame_section".into(),
            category: "structure".into(),
            description: "Cross-section properties for `frame_analysis` (and `truss_analysis`) from a shape and its sizes in mm: `circle` (solid bar, diameter = `width_mm`), `tube` (outside diameter `width_mm`, wall `thickness_mm`), `rectangle` (`width_mm` along local y x `height_mm` along local z), `box` (rectangular hollow section with wall `thickness_mm`) or `i_beam` (flange width `width_mm`, depth `height_mm`, web `thickness_mm`, flanges `flange_mm`, sharp corners). Depth runs along local z, so `iy_mm4` / `wy_mm3` are the strong axis of a box or I-beam. Torsion constants: exact for circles and tubes, Roark's formula for rectangles, thin-walled formulas for boxes and I-beams. Item access: lists of sizes give lists of sections, ready to wire per curve, and sizes can be `locust optimize` genes.".into(),
            inputs: vec![
                port("shape", ValueType::Text, ParamAccess::Item, Some(json!("tube")), "circle, tube, rectangle, box or i_beam"),
                port("width_mm", ValueType::Number, ParamAccess::Item, Some(json!(60.3)), "Diameter (circle, tube) or width along local y (rectangle, box, I-beam flange) in mm"),
                port("height_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Depth along local z in mm (rectangle, box, i_beam)"),
                port("thickness_mm", ValueType::Number, ParamAccess::Item, Some(json!(4.0)), "Wall thickness (tube, box) or web thickness (i_beam) in mm"),
                port("flange_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Flange thickness of an i_beam in mm; 0 = same as `thickness_mm`"),
                port("density_kg_m3", ValueType::Number, ParamAccess::Item, Some(json!(7850.0)), "Material density in kg/m³, for `mass_kg_m`"),
            ],
            outputs: vec![
                out_port("area_mm2", ValueType::Number, "Area in mm²"),
                out_port("iy_mm4", ValueType::Number, "Second moment of area about local y (depth along z) in mm⁴"),
                out_port("iz_mm4", ValueType::Number, "Second moment of area about local z in mm⁴"),
                out_port("j_mm4", ValueType::Number, "Torsion constant in mm⁴"),
                out_port("wy_mm3", ValueType::Number, "Elastic section modulus about local y in mm³"),
                out_port("wz_mm3", ValueType::Number, "Elastic section modulus about local z in mm³"),
                out_port("mass_kg_m", ValueType::Number, "Mass per metre in kg/m"),
                out_port("wall_ratio", ValueType::Number, "How slender the walls are, for a local buckling limit: D/t for a tube, largest side / t for a box, the larger of web depth / web thickness and flange outstand / flange thickness for an I-beam, 0 for solid sections. E.g. keep D/t <= 50 and box b/t <= 35 with a `locust optimize` constraint"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        eval_item_node_multi(
            inputs,
            &["shape", "width_mm", "height_mm", "thickness_mm", "flange_mm", "density_kg_m3"],
            &SECTION_OUTS,
            |row| {
                let shape = row[0].as_text()?.trim().to_ascii_lowercase();
                let num = |i: usize| row[i].as_number();
                let p = section_properties(&shape, num(1)?, num(2)?, num(3)?, num(4)?)?;
                let density = num(5)?;
                let mut out: Vec<Value> = p.iter().map(|&v| Value::Number(v)).collect();
                out.push(Value::Number(p[0] * 1e-6 * density));
                out.push(Value::Number(wall_ratio(&shape, num(1)?, num(2)?, num(3)?, num(4)?)));
                Ok(out)
            },
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, rel: f64) -> bool {
        (a - b).abs() <= rel * b.abs()
    }

    #[test]
    fn tube_matches_a_catalogue_chs() {
        // CHS 60.3 x 4.0 (EN 10210-2): A = 7.07 cm², I = 28.2 cm⁴, Wel = 9.34 cm³, It = 56.3 cm⁴.
        let [a, iy, iz, j, wy, _] = section_properties("tube", 60.3, 0.0, 4.0, 0.0).unwrap();
        assert!(close(a, 707.0, 2e-3), "{a}");
        assert!(close(iy, 28.2e4, 2e-3), "{iy}");
        assert_eq!(iy, iz);
        assert!(close(j, 56.3e4, 2e-3), "{j}");
        assert!(close(wy, 9.34e3, 2e-3), "{wy}");
    }

    #[test]
    fn rectangle_and_box_match_hand_formulas() {
        let [a, iy, iz, j, wy, wz] = section_properties("rectangle", 100.0, 200.0, 0.0, 0.0).unwrap();
        assert_eq!(a, 20_000.0);
        assert!(close(iy, 100.0 * 200f64.powi(3) / 12.0, 1e-12));
        assert!(close(iz, 200.0 * 100f64.powi(3) / 12.0, 1e-12));
        assert!(close(wy, 100.0 * 200.0 * 200.0 / 6.0, 1e-12) && close(wz, 200.0 * 100.0 * 100.0 / 6.0, 1e-12));
        // Roark: b/a = 0.5 gives J ≈ 0.229 a b³ (table value 0.229).
        assert!(close(j, 0.229 * 200.0 * 100f64.powi(3), 5e-3), "{j}");
        // SHS 100 x 100 x 5 (sharp corners): A = 1900 mm², I = 2.866e6 mm⁴.
        let [a, iy, _, j, _, _] = section_properties("box", 100.0, 100.0, 5.0, 0.0).unwrap();
        assert!(close(a, 1900.0, 1e-12));
        assert!(close(iy, (100f64.powi(4) - 90f64.powi(4)) / 12.0, 1e-12));
        assert!(close(j, 2.0 * 5.0 * 95f64.powi(4) / 190.0, 1e-12));
    }

    #[test]
    fn i_beam_is_close_to_an_ipe_200() {
        // IPE 200: 100 x 200, web 5.6, flange 8.5. Catalogue A = 28.5 cm², Iy = 1943 cm⁴ and
        // Iz = 142 cm⁴ include the root fillets, so sharp corners give a little less.
        let [a, iy, iz, _, wy, _] = section_properties("i_beam", 100.0, 200.0, 5.6, 8.5).unwrap();
        assert!(close(a, 2_724.8, 1e-12) && a < 2_850.0, "{a}");
        assert!(iy > 1.80e7 && iy < 1.943e7, "{iy}");
        assert!(iz > 1.35e6 && iz < 1.424e6, "{iz}");
        assert!(close(wy, iy / 100.0, 1e-12));
    }

    fn run(json: &str) -> crate::eval::EvalOutput {
        let doc: crate::schema::GraphDoc = serde_json::from_str(json).unwrap();
        crate::eval::evaluate(&doc, &crate::nodes::default_registry()).unwrap()
    }

    fn values(out: &crate::eval::EvalOutput, ep: &str) -> Vec<Value> {
        out.outputs.iter().find(|(e, _)| e == ep).unwrap().1.iter_items().cloned().collect()
    }

    fn number(out: &crate::eval::EvalOutput, ep: &str) -> f64 {
        values(out, ep)[0].as_number().unwrap()
    }

    #[test]
    fn portal_in_mm_with_a_tube_section_matches_hand_calculation() {
        // Pinned bases (in-plane pins: rotation about y free), 4 m columns, 6 m beam, 10 kN
        // sideways at the left knee: each column takes 5 kN, knee moments Hh/2 = 20 kN·m.
        let out = run(r#"{
            "nodes": [
                { "id": "frame", "op": "polyline", "inputs": {
                    "points": [[0, 0, 0], [0, 0, 4000], [6000, 0, 4000], [6000, 0, 0]] } },
                { "id": "sec", "op": "frame_section", "inputs": { "shape": "tube", "width_mm": 168.3, "thickness_mm": 8 } },
                { "id": "fe", "op": "frame_analysis", "inputs": {
                    "supports": [[0, 0, 0], [6000, 0, 0]],
                    "support_rotation_fixity": [1, 0, 1],
                    "load_points": [[0, 0, 4000]],
                    "loads_kn": [10, 0, 0],
                    "model_unit_m": 0.001 } }
            ],
            "wires": [
                { "from": "frame.curve", "to": "fe.elements" },
                { "from": "sec.area_mm2", "to": "fe.area_mm2" },
                { "from": "sec.iy_mm4", "to": "fe.iy_mm4" },
                { "from": "sec.j_mm4", "to": "fe.j_mm4" },
                { "from": "sec.wy_mm3", "to": "fe.wy_mm3" }
            ],
            "outputs": ["fe.moment_y_knm", "fe.reactions_kn", "fe.max_moment_knm", "fe.mass_kg", "fe.mesh",
                        "fe.deformed", "fe.moment_diagram", "fe.utilization", "fe.stress_mpa", "sec.mass_kg_m"]
        }"#);
        // Within 0.1%: the beam's axial stretch makes the split slightly uneven.
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-3 * b.abs();
        assert!(close(number(&out, "fe.max_moment_knm"), 20.0), "{}", number(&out, "fe.max_moment_knm"));
        for m in values(&out, "fe.moment_y_knm") {
            assert!(close(m.as_number().unwrap().abs(), 20.0));
        }
        let reactions = values(&out, "fe.reactions_kn");
        assert!(close(reactions[0].as_vector().unwrap().x, -5.0));
        assert!((reactions[0].as_vector().unwrap() + reactions[1].as_vector().unwrap()).distance(DVec3::new(-10.0, 0.0, 0.0)) < 1e-9);
        // 14 m of tube at the section's mass per metre.
        assert!(close(number(&out, "fe.mass_kg"), 14.0 * number(&out, "sec.mass_kg_m")));
        let deformed = values(&out, "fe.deformed");
        assert_eq!(deformed.len(), 3);
        assert!(deformed[1].as_curve().unwrap().points().len() >= algo_core::frame::FRAME_STATIONS);
        assert!(values(&out, "fe.moment_diagram").iter().all(|c| c.as_curve().unwrap().is_closed()));
        // Utilization: stress / 235 with the tube's section modulus (no compression worth buckling).
        let u = values(&out, "fe.utilization");
        let st = values(&out, "fe.stress_mpa");
        assert!((u[1].as_number().unwrap() - st[1].as_number().unwrap() / 235.0).abs() < 1e-12);
    }

    #[test]
    fn line_loads_and_releases_follow_each_curve() {
        // A 2-segment curve hinged at both its ends is a simply supported beam over 2 spans
        // only if the hinges sit at the curve ends: the middle joint stays rigid.
        let out = run(r#"{
            "nodes": [
                { "id": "beam", "op": "polyline", "inputs": { "points": [[0, 0, 0], [4, 0, 0], [8, 0, 0]] } },
                { "id": "fe", "op": "frame_analysis", "inputs": {
                    "supports": [[0, 0, 0], [8, 0, 0]],
                    "support_fixity": [[1, 1, 1], [0, 1, 1]],
                    "support_rotation_fixity": [[1, 0, 0], [0, 0, 0]],
                    "line_loads_kn_m": [0, 0, -10],
                    "release_start": true, "release_end": true,
                    "area_mm2": 5000, "iy_mm4": 8.0e7, "wy_mm3": 5.0e5 } }
            ],
            "wires": [{ "from": "beam.curve", "to": "fe.elements" }],
            "outputs": ["fe.moment_y_knm", "fe.max_displacement_mm", "fe.reactions_kn", "fe.moment_diagram"]
        }"#);
        // Sagging: the diagram hangs below the beam, on the tension side.
        let diagram = values(&out, "fe.moment_diagram");
        let lowest = diagram[0].as_curve().unwrap().points().iter().map(|p| p.z).fold(0.0, f64::min);
        assert!(lowest < -0.1, "{lowest}");
        // Simply supported 8 m span, 10 kN/m: M = wL²/8 = 80 kN·m, δ = 5wL⁴/384EI.
        let m: Vec<f64> = values(&out, "fe.moment_y_knm").iter().map(|v| v.as_number().unwrap()).collect();
        assert!(m.iter().all(|v| (v + 80.0).abs() < 1e-6), "{m:?}");
        let delta = 5.0 * 10e3 * 8f64.powi(4) / (384.0 * 210e9 * 8.0e-5) * 1e3;
        assert!((number(&out, "fe.max_displacement_mm") - delta).abs() < 1e-6 * delta);
    }

    #[test]
    fn building_example_runs_and_balances_its_loads() {
        let out = run(include_str!("../../../examples/steel_frame_building.json"));
        let u = number(&out, "fe.max_utilization");
        assert!(u > 0.1 && u < 1.0, "{u}");
        // Wind 2 x 10 + 2 x 5 kN in +x comes back through the six column bases.
        let rx: f64 = values(&out, "fe.reactions_kn").iter().map(|v| v.as_vector().unwrap().x).sum();
        assert!((rx + 30.0).abs() < 1e-6, "{rx}");
        // Vertical reactions carry the line loads plus the steel's own weight.
        let rz: f64 = values(&out, "fe.reactions_kn").iter().map(|v| v.as_vector().unwrap().z).sum();
        let line = 2.0 * 12.0 * (8.0 + 4.0) + 3.0 * 5.0 * (12.0 + 6.0);
        let weight = number(&out, "fe.mass_kg") * algo_core::fea::GRAVITY_M_S2 * 1e-3;
        assert!((rz - line - weight).abs() < 1e-6 * rz, "{rz} vs {}", line + weight);
    }

    #[test]
    fn moments_without_load_points_are_rejected() {
        let doc: crate::schema::GraphDoc = serde_json::from_str(r#"{
            "nodes": [
                { "id": "beam", "op": "line", "inputs": { "start": [0, 0, 0], "end": [1, 0, 0] } },
                { "id": "fe", "op": "frame_analysis", "inputs": {
                    "supports": [[0, 0, 0]], "moments_knm": [0, 1, 0],
                    "area_mm2": 100, "iy_mm4": 1e6, "wy_mm3": 1e4 } }
            ],
            "wires": [{ "from": "beam.curve", "to": "fe.elements" }],
            "outputs": ["fe.utilization"]
        }"#).unwrap();
        let err = crate::eval::evaluate(&doc, &crate::nodes::default_registry()).unwrap_err().to_string();
        assert!(err.contains("load_points"), "{err}");
    }

    #[test]
    fn bad_sizes_are_rejected() {
        assert!(section_properties("tube", 50.0, 0.0, 30.0, 0.0).is_err());
        assert!(section_properties("hexagon", 50.0, 0.0, 3.0, 0.0).is_err());
        assert!(section_properties("rectangle", 50.0, 0.0, 3.0, 0.0).is_err());
    }
}
