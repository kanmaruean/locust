use super::*;
use crate::fea::{TrussInput, TrussSection, analyze_truss};

const E: f64 = 210e9;
const G: f64 = 81e9;

fn section(iy: f64, iz: f64, j: f64) -> FrameSection {
    FrameSection {
        area_m2: 5e-3,
        iy_m4: iy,
        iz_m4: iz,
        j_m4: j,
        wy_m3: iy / 0.1,
        wz_m3: iz / 0.05,
        e_modulus_pa: E,
        g_modulus_pa: G,
        yield_pa: 355e6,
        density_kg_m3: 7850.0,
    }
}

const SEC: FrameSection = FrameSection {
    area_m2: 5e-3,
    iy_m4: 2e-5,
    iz_m4: 5e-6,
    j_m4: 1e-6,
    wy_m3: 2e-4,
    wz_m3: 1e-4,
    e_modulus_pa: E,
    g_modulus_pa: G,
    yield_pa: 355e6,
    density_kg_m3: 7850.0,
};

fn member(a: DVec3, b: DVec3) -> FrameMember {
    FrameMember { ends: [a, b], section: SEC, up: DVec3::Z, release: [false; 2], line_load_n_m: DVec3::ZERO }
}

fn frame(members: Vec<FrameMember>) -> FrameInput {
    FrameInput {
        members,
        supports: Vec::new(),
        loads: Vec::new(),
        self_weight: false,
        tolerance_m: 1e-6,
        split_at_nodes: true,
    }
}

fn fixed(p: DVec3) -> FrameSupport {
    FrameSupport { point: p, fixed: [true; 6] }
}

fn load(p: DVec3, f: DVec3) -> FrameLoad {
    FrameLoad { point: p, force_n: f, moment_nm: DVec3::ZERO }
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-12)
}

fn node_at(r: &FrameResult, p: DVec3) -> usize {
    r.nodes.iter().position(|n| n.distance(p) < 1e-9).unwrap()
}

/// Displacement at distance `x` along member `mi` (must be a station).
fn station_disp(r: &FrameResult, mi: usize, x: f64) -> DVec3 {
    let k = r.stations[mi].iter().position(|s| (s.x_m - x).abs() < 1e-9).unwrap();
    r.station_displacements[mi][k]
}

fn station_at(r: &FrameResult, mi: usize, x: f64) -> Station {
    *r.stations[mi].iter().find(|s| (s.x_m - x).abs() < 1e-9).unwrap()
}

#[test]
fn axes_follow_the_up_vector() {
    let [x, y, z] = member_axes(DVec3::ZERO, DVec3::new(2.0, 0.0, 0.0), DVec3::Z);
    assert_eq!((x, y, z), (DVec3::X, DVec3::Y, DVec3::Z));
    // A column parallel to the up vector uses global X for z.
    let [x, y, z] = member_axes(DVec3::ZERO, DVec3::new(0.0, 0.0, 3.0), DVec3::Z);
    assert_eq!((x, z), (DVec3::Z, DVec3::X));
    assert!(y.distance(-DVec3::Y) < 1e-12);
    // Right-handed with a sloping member.
    let [x, y, z] = member_axes(DVec3::ZERO, DVec3::new(1.0, 2.0, 0.5), DVec3::Z);
    assert!(x.cross(y).distance(z) < 1e-12);
    assert!(z.z > 0.0);
}

#[test]
fn cantilever_tip_load_matches_pl3_over_3ei() {
    // L = 3 m, P = 10 kN down: δ = PL³/3EI, θ = PL²/2EI, base moment PL (hogging: +My).
    let (l, p) = (3.0, 10_000.0);
    let tip = DVec3::new(l, 0.0, 0.0);
    let mut inp = frame(vec![member(DVec3::ZERO, tip)]);
    inp.supports.push(fixed(DVec3::ZERO));
    inp.loads.push(load(tip, DVec3::new(0.0, 0.0, -p)));
    let r = analyze_frame(&inp).unwrap();
    let ei = E * SEC.iy_m4;
    assert!(close(r.displacements[1].z, -p * l.powi(3) / (3.0 * ei), 1e-9), "{}", r.displacements[1]);
    assert!(close(r.rotations[1].y, p * l * l / (2.0 * ei), 1e-9));
    assert!(close(r.moment_y_nm[0], p * l, 1e-9));
    assert!(close(station_at(&r, 0, 0.0).my, p * l, 1e-9));
    assert!(station_at(&r, 0, l).my.abs() < 1e-6);
    assert!(close(r.shear_z_n[0], -p, 1e-9));
    assert!(close(r.reactions_n[0].z, p, 1e-9));
    assert!(close(r.reaction_moments_nm[0].y, -p * l, 1e-9));
    assert!(close(r.max_displacement_m(), p * l.powi(3) / (3.0 * ei), 1e-9));
    assert!(close(r.stress_pa[0], p * l / SEC.wy_m3, 1e-9));
    // Mid-span deflection from the member's own shape: P x² (3L - x) / 6EI.
    let x = 1.5;
    assert!(close(station_disp(&r, 0, x).z, -p * x * x * (3.0 * l - x) / (6.0 * ei), 1e-9));
}

#[test]
fn cantilever_split_into_pieces_matches_one_member() {
    let (l, p) = (3.0, 10_000.0);
    let tip = DVec3::new(l, 0.0, 0.0);
    let pieces: Vec<FrameMember> =
        (0..3).map(|i| member(DVec3::new(i as f64, 0.0, 0.0), DVec3::new(i as f64 + 1.0, 0.0, 0.0))).collect();
    let mut inp = frame(pieces);
    inp.supports.push(fixed(DVec3::ZERO));
    inp.loads.push(load(tip, DVec3::new(0.0, -p, 0.0)));
    let r = analyze_frame(&inp).unwrap();
    // Load along -y bends about z with Iz.
    let d = r.displacements[node_at(&r, tip)];
    assert!(close(d.y, -p * l.powi(3) / (3.0 * E * SEC.iz_m4), 1e-9), "{d}");
    assert!(close(r.moment_z_nm[0], -p * l, 1e-9), "{}", r.moment_z_nm[0]);
}

#[test]
fn cantilever_line_load_matches_wl4_over_8ei() {
    let (l, w) = (4.0, 2_000.0);
    let tip = DVec3::new(l, 0.0, 0.0);
    let mut m = member(DVec3::ZERO, tip);
    m.line_load_n_m = DVec3::new(0.0, 0.0, -w);
    let mut inp = frame(vec![m]);
    inp.supports.push(fixed(DVec3::ZERO));
    let r = analyze_frame(&inp).unwrap();
    let ei = E * SEC.iy_m4;
    assert!(close(r.displacements[1].z, -w * l.powi(4) / (8.0 * ei), 1e-9));
    assert!(close(r.moment_y_nm[0], w * l * l / 2.0, 1e-9));
    assert!(close(r.reactions_n[0].z, w * l, 1e-9));
}

#[test]
fn simply_supported_line_load_matches_5wl4_over_384ei() {
    let (l, w) = (6.0, 5_000.0);
    let end = DVec3::new(l, 0.0, 0.0);
    let mut m = member(DVec3::ZERO, end);
    m.line_load_n_m = DVec3::new(0.0, 0.0, -w);
    let mut inp = frame(vec![m]);
    inp.supports.push(FrameSupport { point: DVec3::ZERO, fixed: [true, true, true, true, false, false] });
    inp.supports.push(FrameSupport { point: end, fixed: [false, true, true, false, false, false] });
    let r = analyze_frame(&inp).unwrap();
    let ei = E * SEC.iy_m4;
    let mid = station_disp(&r, 0, l / 2.0);
    assert!(close(mid.z, -5.0 * w * l.powi(4) / (384.0 * ei), 1e-9), "{mid}");
    assert!(close(r.max_displacement_m(), 5.0 * w * l.powi(4) / (384.0 * ei), 1e-9));
    // Sagging: tension at the bottom, so My is negative.
    assert!(close(r.moment_y_nm[0], -w * l * l / 8.0, 1e-9));
    assert!(close(r.rotations[0].y, w * l.powi(3) / (24.0 * ei), 1e-9));
    for reaction in &r.reactions_n {
        assert!(close(reaction.z, w * l / 2.0, 1e-9));
    }
}

#[test]
fn fixed_fixed_line_load_end_moments_are_wl2_over_12() {
    let (l, w) = (5.0, 4_000.0);
    let end = DVec3::new(l, 0.0, 0.0);
    let mut m = member(DVec3::ZERO, end);
    m.line_load_n_m = DVec3::new(0.0, 0.0, -w);
    let mut inp = frame(vec![m]);
    inp.supports.push(fixed(DVec3::ZERO));
    inp.supports.push(fixed(end));
    let r = analyze_frame(&inp).unwrap();
    let ei = E * SEC.iy_m4;
    assert!(close(station_at(&r, 0, 0.0).my, w * l * l / 12.0, 1e-9));
    assert!(close(station_at(&r, 0, l).my, w * l * l / 12.0, 1e-9));
    assert!(close(station_at(&r, 0, l / 2.0).my, -w * l * l / 24.0, 1e-9));
    assert!(close(station_disp(&r, 0, l / 2.0).z, -w * l.powi(4) / (384.0 * ei), 1e-9));
    assert!(close(r.reaction_moments_nm[0].y, -w * l * l / 12.0, 1e-9));
    assert!(close(r.reaction_moments_nm[1].y, w * l * l / 12.0, 1e-9));
}

#[test]
fn point_load_inside_a_member_splits_it() {
    // Simply supported, P at mid-span: M = PL/4, δ = PL³/48EI.
    let (l, p) = (4.0, 8_000.0);
    let end = DVec3::new(l, 0.0, 0.0);
    let mid = DVec3::new(l / 2.0, 0.0, 0.0);
    let mut inp = frame(vec![member(DVec3::ZERO, end)]);
    inp.supports.push(FrameSupport { point: DVec3::ZERO, fixed: [true, true, true, true, false, false] });
    inp.supports.push(FrameSupport { point: end, fixed: [false, true, true, false, false, false] });
    inp.loads.push(load(mid, DVec3::new(0.0, 0.0, -p)));
    let r = analyze_frame(&inp).unwrap();
    assert_eq!(r.members.len(), 2);
    let ei = E * SEC.iy_m4;
    assert!(close(r.displacements[node_at(&r, mid)].z, -p * l.powi(3) / (48.0 * ei), 1e-9));
    assert!(close(r.moment_y_nm[0], -p * l / 4.0, 1e-9));
}

#[test]
fn continuous_beam_middle_support_takes_five_eighths() {
    // Two equal spans with a line load: middle reaction 5wL/4, hogging moment wL²/8 there.
    let (l, w) = (4.0, 3_000.0);
    let pts = [DVec3::ZERO, DVec3::new(l, 0.0, 0.0), DVec3::new(2.0 * l, 0.0, 0.0)];
    let mut m = member(pts[0], pts[2]);
    m.line_load_n_m = DVec3::new(0.0, 0.0, -w);
    let mut inp = frame(vec![m]);
    inp.supports.push(FrameSupport { point: pts[0], fixed: [true, true, true, true, false, false] });
    inp.supports.push(FrameSupport { point: pts[1], fixed: [false, true, true, false, false, false] });
    inp.supports.push(FrameSupport { point: pts[2], fixed: [false, true, true, false, false, false] });
    let r = analyze_frame(&inp).unwrap();
    assert!(close(r.reactions_n[1].z, 5.0 * w * l / 4.0, 1e-9));
    assert!(close(r.reactions_n[0].z, 3.0 * w * l / 8.0, 1e-9));
    assert!(close(station_at(&r, 0, l).my, w * l * l / 8.0, 1e-9));
    // Largest sagging moment 9wL²/128 at 3L/8 from the end support.
    assert!(close(station_at(&r, 0, 3.0 * l / 8.0).my, -9.0 * w * l * l / 128.0, 1e-9));
}

/// Portal frame in the x-z plane: columns of height `h`, beam of span `l`, lateral load `hx`
/// at the top of the left column. Axial strains made negligible.
fn portal(base_fixed: bool, h: f64, l: f64, hx: f64) -> FrameResult {
    let mut sec = section(1e-4, 1e-4, 1e-4);
    sec.area_m2 = 10.0;
    let (a, b, c, d) = (DVec3::ZERO, DVec3::new(0.0, 0.0, h), DVec3::new(l, 0.0, h), DVec3::new(l, 0.0, 0.0));
    let mut members = vec![member(a, b), member(b, c), member(c, d)];
    for m in &mut members {
        m.section = sec;
    }
    let mut inp = frame(members);
    let fix = if base_fixed { [true; 6] } else { [true, true, true, true, false, true] };
    inp.supports.push(FrameSupport { point: a, fixed: fix });
    inp.supports.push(FrameSupport { point: d, fixed: fix });
    inp.loads.push(load(b, DVec3::new(hx, 0.0, 0.0)));
    analyze_frame(&inp).unwrap()
}

#[test]
fn fixed_base_portal_matches_textbook_moments() {
    // Equal stiffness k = (Ib/L)/(Ic/h) = 1: base moments Hh(3k+1)/(2(6k+1)) = 4Hh/14,
    // knee moments 3kHh/(2(6k+1)) = 3Hh/14 (Kleinlogel).
    let (h, l, hx) = (4.0, 4.0, 10_000.0);
    let r = portal(true, h, l, hx);
    let base = hx * h * 4.0 / 14.0;
    let knee = hx * h * 3.0 / 14.0;
    for col in [0, 2] {
        let s = &r.stations[col];
        let (start, end) = (s.first().unwrap(), s.last().unwrap());
        let (m_base, m_knee) = if col == 0 { (start.my, end.my) } else { (end.my, start.my) };
        assert!(close(m_base.abs(), base, 1e-5), "column {col} base {m_base}");
        assert!(close(m_knee.abs(), knee, 1e-5), "column {col} knee {m_knee}");
    }
    assert!(close(r.reactions_n[0].x + r.reactions_n[1].x, -hx, 1e-9));
    assert!(close(r.reactions_n[0].x, -hx / 2.0, 1e-5));
}

#[test]
fn pinned_base_portal_knee_moment_is_hh_over_2() {
    let (h, l, hx) = (3.0, 6.0, 12_000.0);
    let r = portal(false, h, l, hx);
    let knee = hx * h / 2.0;
    assert!(close(r.stations[0].last().unwrap().my.abs(), knee, 1e-6));
    assert!(r.stations[0][0].my.abs() < 1e-6 * knee);
    assert!(r.reaction_moments_nm[0].y.abs() < 1e-9);
}

#[test]
fn torque_on_a_cantilever_twists_by_tl_over_gj() {
    let (l, t) = (2.0, 1_500.0);
    let tip = DVec3::new(l, 0.0, 0.0);
    let mut inp = frame(vec![member(DVec3::ZERO, tip)]);
    inp.supports.push(fixed(DVec3::ZERO));
    inp.loads.push(FrameLoad { point: tip, force_n: DVec3::ZERO, moment_nm: DVec3::new(t, 0.0, 0.0) });
    let r = analyze_frame(&inp).unwrap();
    assert!(close(r.rotations[1].x, t * l / (G * SEC.j_m4), 1e-9));
    assert!(close(r.torsion_nm[0], t, 1e-9));
    assert!(close(r.reaction_moments_nm[0].x, -t, 1e-9));
}

#[test]
fn l_shaped_cantilever_bends_and_twists() {
    // Leg a along x from the fixed end, leg b along y, load P down at the free tip:
    // δ = P a³/3EI + P b³/3EI + P b² a/GJ.
    let (a, b, p) = (2.0, 1.5, 5_000.0);
    let sec = section(3e-5, 3e-5, 2e-5);
    let corner = DVec3::new(a, 0.0, 0.0);
    let tip = DVec3::new(a, b, 0.0);
    let mut m1 = member(DVec3::ZERO, corner);
    let mut m2 = member(corner, tip);
    m1.section = sec;
    m2.section = sec;
    m1.section.area_m2 = 10.0;
    m2.section.area_m2 = 10.0;
    let mut inp = frame(vec![m1, m2]);
    inp.supports.push(fixed(DVec3::ZERO));
    inp.loads.push(load(tip, DVec3::new(0.0, 0.0, -p)));
    let r = analyze_frame(&inp).unwrap();
    let ei = E * sec.iy_m4;
    let expected = p * a.powi(3) / (3.0 * ei) + p * b.powi(3) / (3.0 * ei) + p * b * b * a / (G * sec.j_m4);
    assert!(close(r.displacements[node_at(&r, tip)].z, -expected, 1e-9));
    assert!(close(r.torsion_nm[0].abs(), p * b, 1e-9));
}

#[test]
fn pin_ended_members_match_the_truss_solver() {
    // A small pyramid of pin-ended bars carries axial force only, as in analyze_truss.
    let apex = DVec3::new(0.3, -0.2, 1.5);
    let base = [DVec3::new(-1.0, -1.0, 0.0), DVec3::new(1.0, -1.0, 0.0), DVec3::new(0.0, 1.2, 0.0)];
    let segments: Vec<[DVec3; 2]> = base.iter().map(|&b| [b, apex]).collect();
    let f = DVec3::new(2_000.0, 1_000.0, -9_000.0);
    let mut inp = frame(
        segments
            .iter()
            .map(|&[a, b]| {
                let mut m = member(a, b);
                m.release = [true, true];
                m
            })
            .collect(),
    );
    for &b in &base {
        inp.supports.push(fixed(b));
    }
    inp.loads.push(load(apex, f));
    let r = analyze_frame(&inp).unwrap();
    let truss = analyze_truss(&TrussInput {
        segments,
        sections: vec![
            TrussSection { area_m2: SEC.area_m2, e_modulus_pa: E, yield_pa: 355e6, inertia_m4: 0.0, density_kg_m3: 0.0 };
            3
        ],
        supports: base.iter().map(|&b| (b, [true; 3])).collect(),
        loads: vec![(apex, f)],
        self_weight: false,
        tolerance_m: 1e-6,
        split_at_nodes: true,
    })
    .unwrap();
    for (n_frame, n_truss) in r.axial_n.iter().zip(&truss.axial_forces_n) {
        assert!(close(*n_frame, *n_truss, 1e-9), "{n_frame} vs {n_truss}");
    }
    for m in 0..3 {
        assert!(r.moment_y_nm[m].abs() < 1e-6 && r.moment_z_nm[m].abs() < 1e-6 && r.torsion_nm[m].abs() < 1e-6);
    }
    let ia = node_at(&r, apex);
    let it = truss.nodes.iter().position(|n| n.distance(apex) < 1e-9).unwrap();
    assert!(r.displacements[ia].distance(truss.displacements[it]) < 1e-12 * truss.max_displacement_m().max(1e-3));
}

#[test]
fn reactions_balance_loads_and_self_weight() {
    // A sloping, twisted 3D frame: forces and moments about the origin must balance.
    let pts = [
        DVec3::ZERO,
        DVec3::new(0.0, 0.0, 3.0),
        DVec3::new(4.0, 1.0, 3.5),
        DVec3::new(4.0, 1.0, 0.0),
        DVec3::new(2.0, 3.0, 3.2),
    ];
    let mut members = vec![member(pts[0], pts[1]), member(pts[1], pts[2]), member(pts[2], pts[3]), member(pts[1], pts[4])];
    members[1].line_load_n_m = DVec3::new(500.0, 0.0, -2_000.0);
    members[3].up = DVec3::new(0.3, 0.2, 1.0);
    members[3].release = [false, true];
    let mut inp = frame(members);
    inp.self_weight = true;
    inp.supports.push(fixed(pts[0]));
    inp.supports.push(FrameSupport { point: pts[3], fixed: [true, true, true, false, false, false] });
    inp.loads.push(FrameLoad { point: pts[2], force_n: DVec3::new(0.0, 1_000.0, -3_000.0), moment_nm: DVec3::new(200.0, 0.0, 0.0) });
    let r = analyze_frame(&inp).unwrap();
    // Total applied force and moment, line loads integrated exactly.
    let mut force = inp.loads[0].force_n;
    let mut moment = inp.loads[0].moment_nm + inp.loads[0].point.cross(inp.loads[0].force_n);
    for m in &inp.members {
        let len = m.ends[0].distance(m.ends[1]);
        let w = m.line_load_n_m - DVec3::Z * m.section.density_kg_m3 * m.section.area_m2 * GRAVITY_M_S2;
        let total = w * len;
        force += total;
        moment += ((m.ends[0] + m.ends[1]) / 2.0).cross(total);
    }
    let mut rf = DVec3::ZERO;
    let mut rm = DVec3::ZERO;
    for (s, (f, m)) in inp.supports.iter().zip(r.reactions_n.iter().zip(&r.reaction_moments_nm)) {
        rf += *f;
        rm += *m + s.point.cross(*f);
    }
    assert!((rf + force).length() < 1e-6 * force.length(), "{rf} {force}");
    assert!((rm + moment).length() < 1e-6 * moment.length(), "{rm} {moment}");
    // The released end carries no bending moment.
    let s = *r.stations[3].last().unwrap();
    assert!(s.my.abs() < 1e-6 && s.mz.abs() < 1e-6, "{s:?}");
    assert!(r.stations[3][0].my.abs() > 1.0);
}

#[test]
fn hinge_with_a_load_is_reported_as_a_mechanism() {
    let mid = DVec3::new(1.0, 0.0, 0.0);
    let tip = DVec3::new(2.0, 0.0, 0.0);
    let mut m1 = member(DVec3::ZERO, mid);
    let mut m2 = member(mid, tip);
    m1.release = [false, true];
    m2.release = [true, false];
    let mut inp = frame(vec![m1, m2]);
    inp.supports.push(fixed(DVec3::ZERO));
    inp.loads.push(load(tip, DVec3::new(0.0, 0.0, -1_000.0)));
    let err = analyze_frame(&inp).unwrap_err().to_string();
    assert!(err.contains("mechanism"), "{err}");
}

#[test]
fn missing_support_and_bad_sections_are_rejected() {
    let inp = frame(vec![member(DVec3::ZERO, DVec3::X)]);
    assert!(analyze_frame(&inp).unwrap_err().to_string().contains("support"));
    let mut inp = frame(vec![member(DVec3::ZERO, DVec3::X)]);
    inp.members[0].section.iy_m4 = 0.0;
    inp.supports.push(fixed(DVec3::ZERO));
    assert!(analyze_frame(&inp).unwrap_err().to_string().contains("Iy"));
    let mut inp = frame(vec![member(DVec3::ZERO, DVec3::X)]);
    inp.supports.push(fixed(DVec3::new(5.0, 5.0, 5.0)));
    assert!(analyze_frame(&inp).unwrap_err().to_string().contains("not on any member"));
}

#[test]
fn rotated_cantilever_matches_the_axis_aligned_one() {
    // The same cantilever along an oblique direction, loaded square to it along its local z.
    let (l, p) = (3.0, 10_000.0);
    let dir = DVec3::new(1.0, 2.0, 0.5).normalize();
    let tip = dir * l;
    let mut inp = frame(vec![member(DVec3::ZERO, tip)]);
    let [_, _, z] = member_axes(DVec3::ZERO, tip, DVec3::Z);
    inp.supports.push(fixed(DVec3::ZERO));
    inp.loads.push(load(tip, -z * p));
    let r = analyze_frame(&inp).unwrap();
    let d = r.displacements[1];
    assert!(d.distance(-z * p * l.powi(3) / (3.0 * E * SEC.iy_m4)) < 1e-12, "{d}");
    assert!(close(r.moment_y_nm[0], p * l, 1e-9));
}

#[test]
fn euler_buckling_raises_utilization_of_a_column() {
    let h = 4.0;
    let top = DVec3::new(0.0, 0.0, h);
    let mut inp = frame(vec![member(DVec3::ZERO, top)]);
    inp.supports.push(fixed(DVec3::ZERO));
    inp.loads.push(load(top, DVec3::new(0.0, 0.0, -50_000.0)));
    let r = analyze_frame(&inp).unwrap();
    let n_cr = PI * PI * E * SEC.iz_m4 / (h * h);
    assert!(close(r.utilization[0], 50_000.0 / n_cr, 1e-9));
    assert!(close(r.axial_n[0], -50_000.0, 1e-9));
}

#[test]
fn a_load_point_does_not_shorten_the_buckling_length() {
    // A point that only carries a load splits the column but does not hold it sideways, so both
    // pieces still buckle over the full height; a support halfway up does hold it.
    let h = 8.0;
    let (mid, top) = (DVec3::new(0.0, 0.0, h / 2.0), DVec3::new(0.0, 0.0, h));
    let column = |loads: Vec<FrameLoad>| {
        let mut inp = frame(vec![member(DVec3::ZERO, top)]);
        inp.supports.push(fixed(DVec3::ZERO));
        inp.loads = loads;
        inp
    };
    let push = load(top, DVec3::new(0.0, 0.0, -50_000.0));
    let n_cr = PI * PI * E * SEC.iz_m4 / (h * h);

    let r = analyze_frame(&column(vec![push, load(mid, DVec3::ZERO)])).unwrap();
    assert_eq!(r.members.len(), 2);
    for u in &r.utilization {
        assert!(close(*u, 50_000.0 / n_cr, 1e-9), "{u}");
    }
    // Each piece is checked with its own axial force.
    let r = analyze_frame(&column(vec![push, load(mid, DVec3::new(0.0, 0.0, -20_000.0))])).unwrap();
    assert!(close(r.utilization[0], 70_000.0 / n_cr, 1e-9), "{:?}", r.utilization);
    assert!(close(r.utilization[1], 50_000.0 / n_cr, 1e-9), "{:?}", r.utilization);

    let mut held = column(vec![push, load(mid * 0.5, DVec3::ZERO)]);
    held.supports.push(FrameSupport { point: mid, fixed: [true, true, false, false, false, false] });
    let r = analyze_frame(&held).unwrap();
    assert_eq!(r.members.len(), 3);
    let stress = 50_000.0 / SEC.area_m2 / SEC.yield_pa;
    for u in &r.utilization {
        assert!(close(*u, (50_000.0 / (4.0 * n_cr)).max(stress), 1e-9), "{u}");
    }
}

/// Utilisation of every piece of a column under 50 kN, as a multiple of `50 kN / Euler load` over
/// height `h`: 1 where the piece buckles over the full height, 1/4 over half of it.
fn buckling_ratios(inp: &FrameInput, h: f64) -> Vec<f64> {
    let n_cr = PI * PI * E * SEC.iz_m4 / (h * h);
    let r = analyze_frame(inp).unwrap();
    r.utilization.iter().map(|u| u * n_cr / 50_000.0).collect()
}

/// Members through `pts` in turn, clamped at the first point, with 50 kN down on the last.
fn stacked_column(pts: &[DVec3]) -> FrameInput {
    let mut inp = frame(pts.windows(2).map(|w| member(w[0], w[1])).collect());
    inp.supports.push(fixed(pts[0]));
    inp.loads.push(load(pts[pts.len() - 1], DVec3::new(0.0, 0.0, -50_000.0)));
    inp
}

#[test]
fn a_column_drawn_in_pieces_buckles_over_its_full_height() {
    let h = 12.0;
    let at = |z: f64| DVec3::new(0.0, 0.0, z);
    let all = |r: &[f64], v: f64| r.iter().all(|u| close(*u, v, 1e-9));

    // A polyline with vertices, in uneven pieces.
    let r = buckling_ratios(&stacked_column(&[at(0.0), at(6.0), at(h)]), h);
    assert!(r.len() == 2 && all(&r, 1.0), "{r:?}");
    let r = buckling_ratios(&stacked_column(&[at(0.0), at(1.0), at(5.0), at(5.5), at(h)]), h);
    assert!(r.len() == 4 && all(&r, 1.0), "{r:?}");

    // Two lines end to end, whichever way they are drawn and in either order.
    for (m1, m2) in [([0.0, 6.0], [h, 6.0]), ([6.0, 0.0], [6.0, h]), ([6.0, h], [0.0, 6.0])] {
        let mut inp = stacked_column(&[at(0.0), at(h)]);
        inp.members = [m1, m2].map(|m| member(at(m[0]), at(m[1]))).to_vec();
        let r = buckling_ratios(&inp, h);
        assert!(r.len() == 2 && all(&r, 1.0), "{r:?}");
    }

    // A load point next to the joint, slightly off the axis but within the tolerance.
    let mut inp = stacked_column(&[at(0.0), at(6.0), at(h)]);
    inp.tolerance_m = 1e-3;
    inp.loads.push(load(DVec3::new(9e-4, 0.0, 6.05), DVec3::ZERO));
    let r = buckling_ratios(&inp, h);
    assert!(r.len() == 3 && all(&r[..1], 1.0) && r.iter().all(|u| close(*u, 1.0, 0.05)), "{r:?}");

    // A hinge in the joint holds nothing either. (Clamped at the top too, or it could fold.)
    let mut inp = stacked_column(&[at(0.0), at(6.0), at(h)]);
    inp.members[0].release[1] = true;
    inp.supports.push(FrameSupport { point: at(h), fixed: [true, true, false, true, true, true] });
    let r = buckling_ratios(&inp, h);
    assert!(r.len() == 2 && all(&r, 1.0), "{r:?}");

    // Each piece is checked with its own section over the full height.
    let mut inp = stacked_column(&[at(0.0), at(6.0), at(h)]);
    inp.members[0].section.iz_m4 *= 2.0;
    let r = buckling_ratios(&inp, h);
    assert!(close(r[0], 0.5, 1e-9) && close(r[1], 1.0, 1e-9), "{r:?}");
}

#[test]
fn supports_braces_and_corners_still_end_the_buckling_length() {
    let h = 24.0;
    let (mid, top) = (DVec3::new(0.0, 0.0, h / 2.0), DVec3::new(0.0, 0.0, h));
    let pieces = [DVec3::ZERO, mid, top];
    let quarter = |r: &[f64]| r.iter().all(|u| close(*u, 0.25, 1e-9));

    // A support at the joint.
    let mut inp = stacked_column(&pieces);
    inp.supports.push(FrameSupport { point: mid, fixed: [true, true, false, false, false, false] });
    let r = buckling_ratios(&inp, h);
    assert!(quarter(&r), "{r:?}");

    // A brace that meets the column at the joint, or inside a column drawn in one piece.
    let far = mid + DVec3::new(3.0, 0.0, 0.0);
    for pts in [&pieces[..], &[DVec3::ZERO, top]] {
        let mut inp = stacked_column(pts);
        inp.members.push(FrameMember { release: [true; 2], ..member(mid, far) });
        inp.supports.push(fixed(far));
        let r = buckling_ratios(&inp, h);
        assert!(r.len() == 3 && quarter(&r[..2]), "{r:?}");
    }

    // A corner: the post of an L is as long as itself, not as the whole L.
    let mut inp = stacked_column(&[DVec3::ZERO, mid]);
    inp.members.push(member(mid, far));
    let r = buckling_ratios(&inp, h);
    assert!(close(r[0], 0.25, 1e-9), "{r:?}");
}

/// A two-storey braced frame with hinged braces, a sloping member and a load inside a beam.
fn storeys() -> FrameInput {
    let p = |x: f64, z: f64| DVec3::new(x, 0.0, z);
    let mut brace = member(p(0.0, 0.0), p(6.0, 3.5));
    brace.release = [true, true];
    let mut inp = frame(vec![
        member(p(0.0, 0.0), p(0.0, 7.0)),
        member(p(6.0, 0.0), p(6.0, 7.0)),
        member(p(0.0, 3.5), p(6.0, 3.5)),
        member(p(0.0, 7.0), p(6.0, 7.0)),
        member(p(6.0, 3.5), DVec3::new(8.0, 1.5, 4.0)),
        brace,
    ]);
    inp.supports = vec![fixed(p(0.0, 0.0)), fixed(p(6.0, 0.0))];
    inp
}

#[test]
fn load_sets_match_one_analysis_each() {
    let mut inp = storeys();
    let down = DVec3::new(0.0, 0.0, -8_000.0);
    let sets = [
        FrameLoadSet {
            name: "gravity".into(),
            loads: vec![load(DVec3::new(2.0, 0.0, 7.0), DVec3::new(0.0, 0.0, -20_000.0))],
            line_loads_n_m: vec![DVec3::ZERO, DVec3::ZERO, down, down, DVec3::ZERO, DVec3::ZERO],
            self_weight: 1.35,
        },
        FrameLoadSet {
            name: "wind".into(),
            loads: vec![FrameLoad {
                point: DVec3::new(0.0, 0.0, 7.0),
                force_n: DVec3::new(15_000.0, 2_000.0, 0.0),
                moment_nm: DVec3::new(0.0, 500.0, 0.0),
            }],
            line_loads_n_m: Vec::new(),
            self_weight: 0.9,
        },
    ];
    let together = analyze_frame_sets(&inp, &sets).unwrap();
    for (set, r) in sets.iter().zip(&together) {
        // The same loads put on the frame itself, with the other set's load point there too.
        inp.loads.clone_from(&set.loads);
        inp.loads.extend(sets.iter().flat_map(|s| &s.loads).map(|l| load(l.point, DVec3::ZERO)));
        for (i, m) in inp.members.iter_mut().enumerate() {
            let own = SEC.density_kg_m3 * SEC.area_m2 * GRAVITY_M_S2 * set.self_weight;
            m.line_load_n_m = set.line_loads_n_m.get(i).copied().unwrap_or_default() - DVec3::Z * own;
        }
        let alone = analyze_frame(&inp).unwrap();
        assert_eq!(r.members.len(), alone.members.len());
        for mi in 0..r.members.len() {
            let i = (0..alone.members.len())
                .find(|&i| alone.nodes[alone.members[i][0]] == r.nodes[r.members[mi][0]] && alone.nodes[alone.members[i][1]] == r.nodes[r.members[mi][1]])
                .unwrap();
            assert!(close(r.utilization[mi], alone.utilization[i], 1e-9), "{mi}");
            assert!((r.moment_y_nm[mi] - alone.moment_y_nm[i]).abs() < 1e-5);
            assert!((r.axial_n[mi] - alone.axial_n[i]).abs() < 1e-5);
        }
        for (a, b) in r.reactions_n.iter().zip(&alone.reactions_n) {
            assert!(a.distance(*b) < 1e-5);
        }
        assert!(close(r.max_displacement_m(), alone.max_displacement_m(), 1e-9));
    }
}

#[test]
fn own_loads_act_with_every_set() {
    let tip = DVec3::new(3.0, 0.0, 0.0);
    let mut inp = frame(vec![member(DVec3::ZERO, tip)]);
    inp.supports.push(fixed(DVec3::ZERO));
    inp.loads.push(load(tip, DVec3::new(0.0, 0.0, -1_000.0)));
    let set = |f: f64| FrameLoadSet { loads: vec![load(tip, DVec3::new(0.0, 0.0, f))], ..Default::default() };
    let r = analyze_frame_sets(&inp, &[set(0.0), set(-2_000.0), set(4_000.0)]).unwrap();
    let m: Vec<f64> = r.iter().map(|r| r.moment_y_nm[0]).collect();
    // The largest in magnitude: +3, +9 and -9 kN·m.
    assert!(close(m[0], 3_000.0, 1e-9) && close(m[1], 9_000.0, 1e-9) && close(m[2], -9_000.0, 1e-9), "{m:?}");
}

#[test]
fn envelope_takes_each_value_from_its_worst_result() {
    // A cantilever column: heavy axial load, side load, and the same side load the other way.
    let top = DVec3::new(0.0, 0.0, 4.0);
    let mut inp = frame(vec![member(DVec3::ZERO, top)]);
    inp.supports.push(fixed(DVec3::ZERO));
    let set = |f: DVec3| FrameLoadSet { loads: vec![load(top, f)], ..Default::default() };
    let sets = [set(DVec3::new(0.0, 0.0, -90_000.0)), set(DVec3::new(9_000.0, 0.0, 30_000.0)), set(DVec3::new(-9_000.0, 0.0, 30_000.0))];
    let results = analyze_frame_sets(&inp, &sets).unwrap();
    let all: Vec<&FrameResult> = results.iter().collect();
    let worst = FrameEnvelope::of(&all);
    assert!(close(worst.axial_n[0], -90_000.0, 1e-9));
    assert!(close(worst.moment_y_nm[0].abs(), 36_000.0, 1e-9) && close(worst.max_moment_nm, 36_000.0, 1e-9));
    // Bending gives 180 + 6 MPa of 355; compression 90 kN over the Euler load of 648 kN. Both
    // wind directions are equally bad, so the first one is named.
    assert_eq!((worst.governing[0], worst.most_displaced), (1, 1));
    assert!(close(worst.utilization[0], 186.0 / 355.0, 1e-9), "{}", worst.utilization[0]);
    assert!(close(worst.max_displacement_m, results[1].max_displacement_m(), 1e-12));
    assert!(close(worst.reactions_n[0].length(), 90_000.0, 1e-9));
    assert!(close(worst.reaction_moments_nm[0].length(), 36_000.0, 1e-9));
    // One result is its own envelope.
    let one = FrameEnvelope::of(&all[..1]);
    assert_eq!((&one.axial_n, &one.utilization), (&results[0].axial_n, &results[0].utilization));
}

#[test]
fn errors_name_the_load_set() {
    let mut inp = frame(vec![member(DVec3::ZERO, DVec3::X)]);
    inp.supports.push(fixed(DVec3::ZERO));
    let set = |name: &str, p: DVec3| FrameLoadSet { name: name.into(), loads: vec![load(p, -DVec3::Z)], ..Default::default() };
    let err = analyze_frame_sets(&inp, &[set("ULS 1", DVec3::X), set("ULS 2", DVec3::Y)]).unwrap_err().to_string();
    assert!(err.contains("load combination 'ULS 2': load 0") && err.contains("not on any member"), "{err}");
    // A bar hinged at both ends, held at one: only the set that pushes it sideways fails.
    inp.members[0].release = [true, true];
    let push = |name: &str, f: DVec3| FrameLoadSet { name: name.into(), loads: vec![load(DVec3::X, f)], ..Default::default() };
    assert!(analyze_frame_sets(&inp, &[push("pull", DVec3::X)]).is_ok());
    let err = analyze_frame_sets(&inp, &[push("pull", DVec3::X), push("lift", DVec3::Z)]).unwrap_err().to_string();
    assert!(err.contains("load combination 'lift': the frame is a mechanism"), "{err}");
}
