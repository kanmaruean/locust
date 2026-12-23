use glam::{DMat3, DVec2, DVec3};

use super::nest::{Stock, centroid, convex_hull, corners, pack, smallest_box, twice_area};
use super::*;
use crate::building::{Building, BuildingMember, Material, MaterialKind, MemberKind};
use crate::geometry::Polyline;
use crate::random::Rng;

fn distance(a: &[DVec2], b: &[DVec2]) -> f64 {
    let sides = |l: &[DVec2]| (0..l.len()).map(|i| (l[i], l[(i + 1) % l.len()])).collect::<Vec<_>>();
    let to = |p: DVec2, (a, b): (DVec2, DVec2)| {
        let t = ((p - a).dot(b - a) / (b - a).length_squared()).clamp(0.0, 1.0);
        p.distance(a.lerp(b, t))
    };
    let near = |points: &[DVec2], l: &[DVec2]| {
        points.iter().flat_map(|&p| sides(l).into_iter().map(move |s| to(p, s))).fold(f64::INFINITY, f64::min)
    };
    if a.iter().any(|&p| lettering::contains(b, p)) || b.iter().any(|&p| lettering::contains(a, p)) {
        return 0.0;
    }
    near(a, b).min(near(b, a))
}

/// Outlines with 3 to 7 corners, some of them hollow.
fn random_outlines(n: usize, seed: u64) -> Vec<Vec<DVec2>> {
    let mut rng = Rng::new(seed);
    (0..n)
        .map(|_| {
            let k = 3 + rng.below(5) as usize;
            let size = 60.0 + 340.0 * rng.next_f64();
            let from = rng.next_f64();
            (0..k)
                .map(|i| DVec2::from_angle((i as f64 + from) / k as f64 * std::f64::consts::TAU) * size * (0.5 + 0.5 * rng.next_f64()))
                .collect()
        })
        .collect()
}

#[test]
fn packed_parts_keep_their_distance() {
    // Few parts and many take different efforts.
    for (n, seed, turning) in [(30, 1, Turning::Free), (30, 2, Turning::Quarter), (30, 3, Turning::Grain), (101, 4, Turning::Free)] {
        let outlines = random_outlines(n, seed);
        let refs: Vec<&[DVec2]> = outlines.iter().map(Vec::as_slice).collect();
        let stock = Stock { size: DVec2::new(2400.0, 1200.0), spacing: 7.0 };
        let places: Vec<_> = pack(&refs, &stock, turning).into_iter().map(Option::unwrap).collect();
        let put: Vec<Vec<DVec2>> = outlines.iter().zip(&places).map(|(o, at)| o.iter().map(|&p| at.put(p)).collect()).collect();
        let sheets = 1 + places.iter().map(|p| p.sheet).max().unwrap();
        for (i, a) in put.iter().enumerate() {
            let (lo, hi) = corners(a);
            assert!(lo.min_element() > -1e-5 && (stock.size - hi).min_element() > -1e-5, "{lo} {hi}");
            for (j, b) in put.iter().enumerate().take(i) {
                assert!(places[i].sheet != places[j].sheet || distance(a, b) > stock.spacing - 1e-5, "{i} and {j}");
            }
            let quarter = places[i].angle / std::f64::consts::FRAC_PI_2;
            match turning {
                Turning::Free => {}
                Turning::Quarter => assert!((quarter - quarter.round()).abs() < 1e-12),
                Turning::Grain => assert!((quarter.abs() - 1.0).abs() < 1e-12),
            }
        }
        let area: f64 = outlines.iter().map(|o| 0.5 * twice_area(o)).sum();
        assert!(sheets as f64 <= (area / (0.55 * stock.size.x * stock.size.y)).ceil(), "{sheets} sheets for {area}");
        if turning == Turning::Grain {
            assert_eq!(places, pack(&refs, &stock, turning).into_iter().map(Option::unwrap).collect::<Vec<_>>());
        }
    }
}

#[test]
fn rectangles_and_triangles_fill_a_sheet() {
    // Eight 500 x 500 squares with 10 mm between fit a 2030 x 1010 sheet exactly.
    let square = [DVec2::ZERO, DVec2::new(500.0, 0.0), DVec2::splat(500.0), DVec2::new(0.0, 500.0)];
    let stock = Stock { size: DVec2::new(2030.0, 1010.0), spacing: 10.0 };
    let sheets = |parts: &[&[DVec2]], stock| pack(parts, &stock, Turning::Free).iter().map(|p| p.unwrap().sheet + 1).max().unwrap();
    assert_eq!(sheets(&[&square[..]; 8], stock), 1);
    assert_eq!(sheets(&[&square[..]; 9], stock), 2);
    // Halved squares lie head to tail: more of them on a sheet than there is room for whole ones.
    let half = [DVec2::ZERO, DVec2::new(500.0, 0.0), DVec2::new(0.0, 500.0)];
    assert_eq!(sheets(&[&half[..]; 14], Stock { size: DVec2::new(2160.0, 1040.0), spacing: 10.0 }), 1);
    // Exactly as big as the sheet, and a hair bigger.
    let whole = [DVec2::ZERO, DVec2::new(1010.0, 0.0), DVec2::new(1010.0, 2030.0), DVec2::new(0.0, 2030.0)];
    assert!(pack(&[&whole], &stock, Turning::Free)[0].is_some());
    assert_eq!(pack(&[&whole.map(|p| p * 1.0001)], &stock, Turning::Free), [None]);
}

#[test]
fn hulls_boxes_and_middles() {
    let l = [[0.0, 0.0], [4.0, 0.0], [4.0, 1.0], [1.0, 1.0], [1.0, 3.0], [0.0, 3.0]].map(DVec2::from);
    let hull = convex_hull(&l);
    assert_eq!(hull.len(), 5);
    assert_eq!(0.5 * twice_area(&l), 6.0);
    assert_eq!(0.5 * twice_area(&hull), 9.0);
    // Two bars: 4 x 1 about (2, 0.5) and 1 x 2 about (0.5, 2).
    assert!(centroid(&l).distance(DVec2::new(9.0 / 6.0, 1.0)) < 1e-12);
    let turned: Vec<DVec2> = [[0.0, 0.0], [3.0, 0.0], [3.0, 2.0], [0.0, 2.0]].map(|p| DVec2::from_angle(0.7).rotate(p.into())).to_vec();
    assert!(smallest_box(&convex_hull(&turned)).distance(DVec2::new(3.0, 2.0)) < 1e-12);
}

fn spec() -> CuttingSpec {
    CuttingSpec {
        unit_m: 1.0,
        sheet_mm: DVec2::new(2440.0, 1220.0),
        margin_mm: 10.0,
        spacing_mm: 10.0,
        turning: Turning::Free,
        flat_tolerance_mm: 1.0,
        label_mm: 40.0,
    }
}

fn plywood() -> PanelStock {
    PanelStock { material: "Plywood".into(), thickness_mm: 18.0, density_kg_m3: 600.0 }
}

fn plan(outlines: &[Polyline], holes: &[Polyline], stock: &[PanelStock], labels: &[&str], spec: &CuttingSpec) -> Result<CuttingPlan, String> {
    let labels: Vec<String> = labels.iter().map(|l| l.to_string()).collect();
    let (outlines, holes): (Vec<_>, Vec<_>) = (outlines.iter().collect(), holes.iter().collect());
    plan_cutting(&CuttingJob { outlines: &outlines, holes: &holes, labels: &labels, stock }, spec).map_err(|e| e.to_string())
}

/// Closed curve through points in a plane that is turned and moved in space.
fn standing(points: &[[f64; 2]], turn: f64) -> Polyline {
    let q = DMat3::from_rotation_z(turn) * DMat3::from_rotation_x(1.1);
    Polyline::new(points.iter().map(|&[x, y]| q * DVec3::new(x, y, 0.0) + DVec3::new(3.0, -2.0, 5.0)).collect(), true).unwrap()
}

#[test]
fn a_panel_lies_flat_at_its_true_size() {
    let shape = [[0.0, 0.0], [0.9, 0.0], [0.9, 0.3], [0.5, 0.6], [0.0, 0.5]];
    let hole = [[0.1, 0.1], [0.3, 0.1], [0.3, 0.2], [0.1, 0.2]];
    let out = plan(&[standing(&shape, 0.4)], &[standing(&hole, 0.4)], &[plywood()], &[], &spec()).unwrap();
    let p = &out.panels[0];
    assert_eq!((p.label.as_str(), p.sheet, p.problem.as_str()), ("P1", Some(1), ""));
    // By hand: 0.9 x 0.6, less the corner triangles 0.4 x 0.3 / 2 and 0.5 x 0.1 / 2, less the hole.
    let area = 0.54 - 0.06 - 0.025 - 0.02;
    assert!((p.area_m2.unwrap() - area).abs() < 1e-12);
    assert!(p.off_flat_mm < 1e-9);
    // Every distance between corners is the one in space, and the outline runs the same way round.
    let all: Vec<DVec2> = p.placed.iter().flatten().copied().collect();
    let want: Vec<[f64; 2]> = shape.iter().chain(&hole).copied().collect();
    assert_eq!(all.len(), want.len());
    for i in 0..all.len() {
        for j in 0..i {
            let far = 1000.0 * DVec2::from(want[i]).distance(want[j].into());
            assert!((all[i].distance(all[j]) - far).abs() < 1e-9);
        }
    }
    assert!(twice_area(&p.placed[0]) > 0.0);
    let kg = area * 0.018 * 600.0;
    assert_eq!(out.table.lines().nth(1).unwrap(), format!("P1,1,900.0,600.0,{area:.4},18,Plywood,{kg:.2},0.00,"));
    assert!((out.sheets[0].used - area / (2.44 * 1.22)).abs() < 1e-12);
}

#[test]
fn the_arrow_points_to_the_top() {
    // A wall panel 0.4 wide and 0.8 high, seen from the front, with its top edge named by its height.
    let wall = Polyline::new([[0.0, 0.0], [0.4, 0.0], [0.4, 0.8], [0.0, 0.8]].map(|[x, z]| DVec3::new(x, 0.0, z)).to_vec(), true).unwrap();
    let out = plan(&[wall], &[], &[plywood()], &[], &spec()).unwrap();
    let o = &out.panels[0].placed[0];
    let up = (0.5 * (o[2] + o[3]) - 0.5 * (o[0] + o[1])).normalize();
    // The first stroke of the label is the arrow's shaft.
    let labels = out.drawing.layers.iter().position(|l| l.name == "LABELS").unwrap();
    let Shape::Path(shaft) = &out.drawing.entities.iter().find(|e| e.layer == labels).unwrap().shape else { panic!() };
    let shaft = shaft.vertices[1].0 - shaft.vertices[0].0;
    assert!(shaft.normalize().distance(up) < 1e-9, "{shaft} {up}");
    assert!((shaft.length() - 40.0).abs() < 1e-9);
}

#[test]
fn panels_that_cannot_be_cut_are_named_everywhere() {
    let square = |x: f64, lift: f64, size: f64| {
        let p = [[0.0, 0.0, lift], [size, 0.0, -lift], [size, size, lift], [0.0, size, -lift]];
        Polyline::new(p.map(|p| DVec3::from(p) + DVec3::X * x).to_vec(), true).unwrap()
    };
    let bow = Polyline::new([[0.0, 0.0], [0.5, 0.4], [0.5, 0.0], [0.0, 0.3]].map(|[x, y]| DVec3::new(x + 9.0, y, 0.0)).to_vec(), true).unwrap();
    let out = plan(&[square(0.0, 0.0, 0.5), square(2.0, 0.012, 0.5), square(4.0, 0.0, 1.5), square(7.0, 0.0009, 0.5), bow], &[], &[plywood()], &[], &spec()).unwrap();
    let why: Vec<&str> = out.panels.iter().map(|p| p.problem.as_str()).collect();
    assert_eq!(why, ["", "not flat: corners 12.0 mm off one plane", "too big for the sheet", "", "its outline crosses itself"]);
    let row = |i: usize| out.table.lines().nth(i + 1).unwrap().to_string();
    assert_eq!(row(1), "P2,,,,,18,Plywood,,12.00,not flat: corners 12.0 mm off one plane");
    assert_eq!(row(2), "P3,,1500.0,1500.0,2.2500,18,Plywood,24.30,0.00,too big for the sheet");
    assert_eq!(out.sheets.iter().map(|s| s.parts).sum::<usize>(), 2);
    let on = |d: &crate::drawing::Drawing, layer: &str| {
        let l = d.layers.iter().position(|l| l.name == layer).unwrap();
        d.entities.iter().filter(|e| e.layer == l).count()
    };
    assert_eq!((on(&out.drawing, "CUT"), on(&out.key, "KEY"), on(&out.key, "KEY-LEFT-OUT")), (2, 2, 3));
    // Three more lines of notes than when nothing is missing.
    let whole = plan(&[square(0.0, 0.0, 0.5), square(7.0, 0.0, 0.5)], &[], &[plywood()], &[], &spec()).unwrap();
    assert!(on(&out.drawing, "NOTES") > on(&whole.drawing, "NOTES") + 60);
    // Nothing to cut at all is a mistake worth stopping for.
    let err = plan(&[square(0.0, 0.05, 0.5)], &[], &[plywood()], &[], &spec()).unwrap_err();
    assert!(err.contains("none of the 1 panels") && err.contains("50.0 mm off"), "{err}");
}

#[test]
fn each_sheet_has_one_material() {
    let squares: Vec<Polyline> = (0..4).map(|i| standing(&[[0.0, 0.0], [0.3, 0.0], [0.3, 0.3], [0.0, 0.3]], f64::from(i))).collect();
    let steel = PanelStock { material: "Steel, S235".into(), thickness_mm: 3.0, density_kg_m3: 7850.0 };
    let out = plan(&squares, &[], &[plywood(), steel.clone(), plywood(), steel], &["a1", "A2", "a3", "a4"], &spec()).unwrap();
    assert_eq!(out.panels.iter().map(|p| p.sheet.unwrap()).collect::<Vec<_>>(), [1, 2, 1, 2]);
    assert!(out.table.lines().nth(2).unwrap().starts_with("A2,2,300.0,300.0,0.0900,3,\"Steel, S235\",2.12,"), "{}", out.table);
}

#[test]
fn the_key_shows_each_panel_from_the_side_it_faces() {
    // The outside of a 1 m box without its bottom: four walls and a roof.
    let c = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let mut faces: Vec<Vec<DVec3>> = (0..4)
        .map(|i| {
            let ([ax, ay], [bx, by]) = (c[i], c[(i + 1) % 4]);
            vec![DVec3::new(ax, ay, 0.0), DVec3::new(bx, by, 0.0), DVec3::new(bx, by, 1.0), DVec3::new(ax, ay, 1.0)]
        })
        .collect();
    faces.push(c.iter().map(|&[x, y]| DVec3::new(x, y, 1.0)).collect());
    let faces: Vec<Polyline> = faces.into_iter().map(|f| Polyline::new(f, true).unwrap()).collect();
    let out = plan(&faces, &[], &[plywood()], &[], &spec()).unwrap();
    let key = out.key.layers.iter().position(|l| l.name == "KEY").unwrap();
    let squares: Vec<_> = out.key.entities.iter().filter(|e| e.layer == key).map(|e| e.shape.outlines(0.0).remove(0).0).collect();
    assert_eq!(squares.len(), 5);
    // Side by side, each seen square on.
    let mut from: Vec<f64> = squares
        .iter()
        .map(|s| {
            let (lo, hi) = corners(s);
            assert!((hi - lo).distance(DVec2::splat(1000.0)) < 1e-9);
            lo.x
        })
        .collect();
    from.sort_by(f64::total_cmp);
    assert!(from.windows(2).all(|w| w[1] - w[0] > 1000.0));
}

#[test]
fn wrong_jobs_say_what_is_wrong() {
    let square = || standing(&[[0.0, 0.0], [0.3, 0.0], [0.3, 0.3], [0.0, 0.3]], 0.0);
    let fails = |labels: &[&str], change: fn(&mut CuttingSpec)| {
        let mut s = spec();
        change(&mut s);
        plan(&[square(), square()], &[], &[plywood()], labels, &s).unwrap_err()
    };
    assert!(fails(&["A", "a"], |_| ()).contains("two panels have the label 'a'"));
    assert!(fails(&["A", "ก"], |_| ()).contains("can't be engraved"));
    assert!(fails(&["A", " "], |_| ()).contains("empty"));
    assert!(fails(&["A"], |_| ()).contains("1 labels for 2 panels"));
    assert!(fails(&[], |s| s.unit_m = 1e-6).contains("model_unit_m"));
    assert!(fails(&[], |s| s.unit_m = 1e3).contains("too big for the sheet"));
    assert!(fails(&[], |s| s.margin_mm = 700.0).contains("leaves nothing"));
    assert!(fails(&[], |s| s.spacing_mm = f64::NAN).contains("spacing_mm"));
    let hole = standing(&[[0.2, 0.1], [0.4, 0.1], [0.4, 0.2]], 0.0);
    assert!(plan(&[square()], &[hole], &[plywood()], &[], &spec()).unwrap_err().contains("hole 0 lies in none"));
    let open = Polyline::new(vec![DVec3::ZERO, DVec3::X, DVec3::Y], false).unwrap();
    assert!(plan(&[open], &[], &[plywood()], &[], &spec()).unwrap_err().contains("open curve"));
}

/// Start, end, section and name.
type Bar<'a> = ([f64; 3], [f64; 3], &'a str, Option<&'a str>);

fn frame(members: &[Bar]) -> Building {
    let steel = Material { name: "S235".into(), kind: MaterialKind::Steel, density_kg_m3: 7850.0, e_modulus_pa: None, yield_pa: None };
    let members = members
        .iter()
        .enumerate()
        .map(|(i, &(a, b, shape, name))| BuildingMember {
            ends: [a.into(), b.into()],
            up: DVec3::Z,
            shape: shape.parse().unwrap(),
            material: steel.clone(),
            kind: if a[0] == b[0] { MemberKind::Column } else { MemberKind::Beam },
            name: name.map(str::to_string),
            key: i.to_string(),
        })
        .collect();
    Building { unit_m: 1.0, members, ..Default::default() }
}

#[test]
fn members_cut_alike_are_one_part() {
    let b = frame(&[
        ([0.0, 0.0, 3.0], [4.0, 0.0, 3.0], "box 60x100x4", None),
        ([0.0, 0.0, 0.0], [0.0, 0.0, 3.0], "tube 100x5", Some("Post, left")),
        // Drawn the other way and a third of a millimetre shorter.
        ([4.0, 0.0, 6.0], [0.0003, 0.0, 6.0], "box 60x100x4", None),
        ([4.0, 0.0, 0.0], [4.0, 0.0, 3.0], "tube 100x5", None),
        ([0.0, 0.0, 9.0], [3.9, 0.0, 9.0], "box 60x100x4", None),
    ]);
    let list = member_parts(&[&b], &[0.0]).unwrap();
    assert_eq!(list.part_of, [1, 0, 1, 0, 2]);
    // By hand: a 60 x 100 x 4 box has 60 * 100 - 52 * 92 = 1216 mm²; a 100 x 5 tube pi * 95 * 5.
    let boxed = 1216e-6 * 7850.0;
    let tube = std::f64::consts::PI * 95.0 * 5.0 * 1e-6 * 7850.0;
    let rows: Vec<&str> = list.table.lines().skip(1).collect();
    assert_eq!(rows[0], format!("M1,2,column,CHS 100x5,S235,3000.0,,{:.2},6.000,{:.2},1.885,\"Post, left; Column 2\"", 3.0 * tube, 6.0 * tube));
    assert_eq!(rows[1], format!("M2,2,beam,RHS 100x60x4,S235,4000.0,,{:.2},8.000,{:.2},2.560,Beam 1; Beam 2", 4.0 * boxed, 8.0 * boxed));
    assert!((list.total_kg() - b.mass_kg().unwrap()).abs() < 1e-3 * boxed);

    // With the beams cut back, and a second building in millimetres.
    let mut mm = frame(&[([0.0, 0.0, 0.0], [0.0, 0.0, 3000.0], "tube 100x5", None)]);
    mm.unit_m = 0.001;
    let list = member_parts(&[&b, &mm], &[50.0, 0.0, 50.0, 0.0, 50.0, 0.0]).unwrap();
    assert_eq!(list.part_of, [1, 0, 1, 0, 2, 0]);
    let row = list.table.lines().nth(2).unwrap();
    assert!(row.contains(",4000.0,3900.0,") && row.contains(&format!(",{:.2},7.800,", 3.9 * boxed)), "{row}");
}

#[test]
fn members_are_named_as_in_the_ifc_file() {
    let b = frame(&[
        ([0.0, 0.0, 0.0], [0.0, 0.0, 3.0], "tube 100x5", None),
        ([0.0, 0.0, 3.0], [4.0, 0.0, 3.0], "box 60x100x4", Some("Lintel")),
        ([0.0, 0.0, 6.0], [4.0, 0.0, 6.0], "box 60x100x4", None),
    ]);
    let mut ifc = Vec::new();
    crate::ifc::write_ifc(&b, "", &mut ifc).unwrap();
    let ifc = String::from_utf8(ifc).unwrap();
    let list = member_parts(&[&b], &[0.0]).unwrap();
    let names: Vec<&str> = list.table.lines().skip(1).flat_map(|l| l.rsplit(',').next().unwrap().split("; ")).collect();
    assert_eq!(names, ["Column 1", "Lintel", "Beam 2"]);
    for name in names {
        assert!(ifc.contains(&format!("'{name}'")), "{name}");
    }
}

#[test]
fn wrong_trims_are_refused() {
    let b = frame(&[([0.0, 0.0, 3.0], [0.1, 0.0, 3.0], "box 60x100x4", None), ([0.0, 0.0, 6.0], [4.0, 0.0, 6.0], "box 60x100x4", None)]);
    let fails = |trims: &[f64]| member_parts(&[&b], trims).unwrap_err().to_string();
    assert!(fails(&[50.0]).contains("Beam 1 is 100.0 mm long"));
    assert!(fails(&[0.0, 1.0, 2.0]).contains("3 values for 2 members"));
    assert!(fails(&[f64::NAN]).contains("leaves nothing"));
}
