//! The families are BIM4GIB's (MIT, `tests/revit/LICENSE`): one revolution each, made with Revit
//! 2020 and exported by it to IFC too, where the sizes and volumes here come from.

use super::*;
use std::f64::consts::PI;

/// A full ring of 800 mm across its middle, 200 mm thick.
const RING: &[u8] = include_bytes!("../../tests/revit/arc_a_2020.rfa");
/// A quarter turn of a rectangle, on a tilted work plane.
const TILTED: &[u8] = include_bytes!("../../tests/revit/rev_bt_2020.rfa");

fn volume(mesh: &Mesh) -> f64 {
    signed_volume(mesh.vertices(), mesh.faces())
}

fn close(a: f64, b: f64, by: f64) -> bool {
    (a - b).abs() <= by
}

#[test]
fn a_ring_has_the_size_and_volume_it_has_in_revit() {
    let family = read_rfa(RING, 1.0, &[]).unwrap();
    assert_eq!(family.release, 2020);
    assert_eq!(family.parts.len(), 1, "{:?}", family.notes);
    let part = &family.parts[0];
    assert!(part.complete);
    assert!(part.mesh.stats().is_watertight);
    let size = part.mesh.bbox().unwrap().size();
    assert!(
        close(size[0], 1000.0, 0.6) && close(size[1], 1000.0, 0.6),
        "{size:?}"
    );
    assert!(close(size[2], 200.0, 0.7), "{size:?}");
    let exact = 2.0 * PI * PI * 400.0 * 100.0 * 100.0;
    let v = volume(&part.mesh);
    assert!(v < exact && v > 0.995 * exact, "{v} of {exact}");
}

#[test]
fn a_tilted_part_turn_stays_where_the_family_puts_it() {
    let family = read_rfa(TILTED, 1.0, &[]).unwrap();
    let mesh = &family.parts[0].mesh;
    let size = mesh.bbox().unwrap().size();
    for (got, revit) in size.iter().zip([683.01, 339.7, 290.5]) {
        assert!(close(*got, revit, 0.5), "{size:?}");
    }
    assert!(close(volume(mesh) / 12_565_068.6, 1.0, 0.001));
    let doubled = read_rfa(TILTED, 2.0, &[]).unwrap();
    let twice = doubled.parts[0].mesh.bbox().unwrap().size();
    assert!(close(twice[0], 2.0 * size[0], 1e-6));
}

#[test]
fn damaged_and_foreign_files_are_refused_with_a_reason() {
    let refused = |bytes: &[u8]| read_rfa(bytes, 1.0, &[]).unwrap_err().to_string();
    assert!(refused(b"solid ball").contains("Revit file does"));
    let mut only_header = COMPOUND_FILE.to_vec();
    only_header.resize(2048, 0);
    assert!(refused(&only_header).contains("cannot import the Revit file"));
    // Cut short, or with bytes changed inside: an error or a family, never a panic.
    let _ = read_rfa(&RING[..RING.len() / 2], 1.0, &[]);
    for at in (4096..RING.len()).step_by(40_009) {
        let mut damaged = RING.to_vec();
        for b in &mut damaged[at..(at + 64).min(RING.len())] {
            *b ^= 0x5A;
        }
        let _ = read_rfa(&damaged, 1.0, &[]);
    }
}

fn solid(category: i64) -> Form {
    Form {
        class: "ExtrusionElem".into(),
        category: Some(category),
        ..Form::default()
    }
}

/// The forms of a hosted speaker as Crestron's families have them: a host, a back can cut by a
/// void, drawn once in full and once simplified, a sound cone and a form switched off.
#[test]
fn only_what_is_the_product_is_shown() {
    let mut records = Records {
        categories: BTreeMap::from([
            (1, "Host".into()),
            (2, "Speaker Coverage".into()),
            (3, "Can".into()),
        ]),
        hosts: BTreeSet::from([10]),
        combinations: BTreeMap::from([(30, vec![11]), (31, vec![12])]),
        ..Records::default()
    };
    let coarse = Form {
        not_in_fine: true,
        ..solid(3)
    };
    let void = Form {
        cutting: true,
        ..solid(3)
    };
    let off = Form {
        hidden: true,
        ..solid(3)
    };
    let joined = Form {
        class: "FamilyGeomCombination".into(),
        ..Form::default()
    };
    records.forms = BTreeMap::from([
        (10, solid(1)),
        (11, solid(3)),
        (12, coarse),
        (13, void),
        (14, solid(2)),
        (15, off),
        (30, joined.clone()),
        (31, joined),
    ]);
    let mut notes = Vec::new();
    let shown = choose(&records, &["coverage".into()], &mut notes);
    let ids: Vec<u64> = shown.iter().map(|(id, _)| *id).collect();
    assert_eq!(ids, [30], "{notes:?}");
    assert_eq!(shown[0].1.name(&records), "Can");
    assert_eq!(notes.len(), 4, "{notes:?}");

    let all = choose(&records, &[], &mut Vec::new());
    assert_eq!(all.iter().map(|(id, _)| *id).collect::<Vec<_>>(), [14, 30]);
}

#[test]
fn faces_that_divide_an_edge_differently_are_joined() {
    // A box whose top has a corner in the middle of one edge, 0.2 mm off it.
    let mm = |p: [f64; 3]| p.map(|c| c / FOOT);
    let face = |points: &[[f64; 3]]| rvt::research::native_saved_mesh::Primitive {
        source_owner_id: None,
        object_index: 0,
        face_tag: 0,
        render_style_id: -1,
        material_id: None,
        vertices: points.iter().map(|&p| mm(p)).collect(),
        normals: Vec::new(),
        triangles: (2..points.len() as u32).map(|i| [0, i - 1, i]).collect(),
        hidden: false,
        filtered: false,
        regions: Vec::new(),
    };
    let (o, a) = (0.0, 100.0);
    let faces = [
        face(&[[o, o, o], [o, a, o], [a, a, o], [a, o, o]]),
        face(&[[50.0, -0.2, a], [a, o, a], [a, a, a], [o, a, a], [o, o, a]]),
        face(&[[o, o, o], [a, o, o], [a, o, a], [o, o, a]]),
        face(&[[a, o, o], [a, a, o], [a, a, a], [a, o, a]]),
        face(&[[a, a, o], [o, a, o], [o, a, a], [a, a, a]]),
        face(&[[o, a, o], [o, o, o], [o, o, a], [o, a, a]]),
    ];
    let (mesh, closed) = join(&faces, 1.0).unwrap();
    assert!(closed);
    assert!(mesh.stats().is_watertight);
    assert!(close(volume(&mesh), 1e6, 2e3));
    let (_, closed) = join(&faces[1..], 1.0).unwrap();
    assert!(!closed, "a missing face is never closed over");
}
