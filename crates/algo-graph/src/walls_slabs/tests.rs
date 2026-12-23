use algo_core::MaterialKind;
use algo_core::building::{DoorLeaves, Filling, FillingKind, OpensTo, WindowPanes};
use serde_json::{Value as Json, json};

use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

fn try_run(graph: Json) -> crate::Result<EvalOutput> {
    evaluate(&serde_json::from_value::<GraphDoc>(graph).unwrap(), &default_registry())
}

fn numbers(out: &EvalOutput, end: &str) -> Vec<f64> {
    out.outputs.iter().find(|(e, _)| e == end).unwrap().1.iter_items().map(|v| v.as_number().unwrap()).collect()
}

/// A 5 by 4 room drawn in millimetres: walls around it, a slab under it and a partition from
/// another node.
fn house(walls: Json, slabs: Json) -> Json {
    let with = |mut base: Json, more: Json| {
        base.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
        base
    };
    json!({ "name": "Hut", "nodes": [
        { "id": "ring", "op": "polyline", "inputs": { "points": [[0, 0, 0], [5000, 0, 0], [5000, 4000, 0], [0, 4000, 0]], "closed": true } },
        { "id": "line", "op": "line", "inputs": { "start": [2000, 0, 0], "end": [2000, 4000, 0] } },
        { "id": "hole", "op": "polyline", "inputs": { "points": [[3000, 1000, 0], [4000, 1000, 0], [4000, 2000, 0]], "closed": true } },
        { "id": "w", "op": "building_walls", "inputs": with(json!({ "height": 3000, "model_unit_m": 0.001 }), walls) },
        { "id": "p", "op": "building_walls", "inputs": { "height": 3000, "thickness_mm": 100, "model_unit_m": 0.001 } },
        { "id": "s", "op": "building_slabs", "inputs": with(json!({ "model_unit_m": 0.001 }), slabs) },
        { "id": "m", "op": "merge_lists" }, { "id": "n", "op": "merge_lists" },
        { "id": "all", "op": "building_join", "inputs": { "storey_levels": [0, 3000], "storey_names": ["Ground", "Roof"], "project_name": "Huts" } }
    ], "wires": [
        { "from": "ring.curve", "to": "w.lines" }, { "from": "line.curve", "to": "p.lines" },
        { "from": "ring.curve", "to": "s.outlines" }, { "from": "hole.curve", "to": "s.openings" },
        { "from": "w.building", "to": "m.a" }, { "from": "p.building", "to": "m.b" },
        { "from": "m.list", "to": "n.a" }, { "from": "s.building", "to": "n.b" }, { "from": "n.list", "to": "all.parts" }
    ], "outputs": ["all.building", "all.mesh", "all.mass_kg", "w.areas_m2", "w.volumes_m3", "s.areas_m2", "p.mass_kg"] })
}

#[test]
fn parts_of_several_nodes_make_one_building() {
    let out = try_run(house(
        json!({ "opening_points": [[1000, 0, 0], [5000, 2000, 900]], "opening_width_mm": [900, 1200], "opening_height_mm": [2100, 1300], "opening_names": ["D1", ""], "material_kind": "brick" }),
        json!({ "kind": "base", "names": "Base" }),
    ))
    .unwrap();
    let b = out.collect_building().unwrap();
    assert_eq!((b.project.as_str(), b.walls.len(), b.slabs.len(), b.part_count()), ("Huts", 5, 1, 9));
    assert_eq!((b.walls[0].key.as_str(), b.walls[4].key.as_str()), ("all.building/{0}/0/0/0/0", "all.building/{0}/0/1/0/0"));
    assert_eq!(b.walls[0].openings[0].name.as_deref(), Some("D1"));
    // On its own the partition runs from line to line; in the building it stops at the faces.
    let bodies = b.wall_bodies().unwrap().0;
    assert!((bodies[4].length() - 3.8).abs() < 1e-9);
    assert!((numbers(&out, "p.mass_kg")[0] - 4.0 * 3.0 * 0.1 * 2400.0).abs() < 1e-6);
    let areas = numbers(&out, "w.areas_m2");
    for (got, want) in areas.iter().zip([15.0 - 0.9 * 2.1, 12.0 - 1.2 * 1.3, 15.0, 12.0]) {
        assert!((got - want).abs() < 1e-9, "{areas:?}");
    }
    assert!((numbers(&out, "s.areas_m2")[0] - 19.5).abs() < 1e-9);
    let mass = (areas.iter().sum::<f64>() * 0.2 * 1800.0) + (3.8 * 3.0 * 0.1 + 19.5 * 0.2) * 2400.0;
    assert!((numbers(&out, "all.mass_kg")[0] - mass).abs() < 1e-6);
    // The joined mesh stays in the graph's millimetres.
    let size = out.collect_merged_mesh().unwrap().stats().size.unwrap();
    for (got, want) in size.iter().zip([5200.0, 4200.0, 3200.0]) {
        assert!((got - want).abs() < 1e-6, "{size:?}");
    }
}

#[test]
fn the_example_is_the_building_that_was_checked() {
    let doc: GraphDoc = serde_json::from_str(include_str!("../../../../examples/small_building_ifc.json")).unwrap();
    let out = evaluate(&doc, &default_registry()).unwrap();
    let report = serde_json::to_value(out.inspection_report(&doc)).unwrap();
    let stats = &report["outputs"][0]["building_stats"];
    assert_eq!(stats["members"], json!({ "column": 6, "beam": 10, "brace": 0 }));
    assert_eq!([&stats["walls"], &stats["slabs"], &stats["openings"]], [11, 3, 16]);
    assert_eq!([&stats["doors"], &stats["windows"]], [4, 11]);
    assert_eq!(stats["storeys"][1], json!({ "name": "First floor", "elevation_m": 3.2, "members": 5, "walls": 5, "slabs": 1 }));
    assert_eq!(out.collect_building().unwrap().wall_bodies().unwrap().1.len(), 14);
    assert!(out.collect_merged_mesh().unwrap().stats().is_watertight);
}

#[test]
fn openings_get_the_doors_and_windows_asked_for() {
    let points = json!([[1000, 0, 0], [3000, 0, 900], [5000, 1000, 0], [5000, 3000, 900], [1000, 4000, 0]]);
    let walls = |more: Json| {
        let mut inputs = json!({ "opening_points": points, "opening_height_mm": 1500, "opening_names": ["", "W", "", "", ""] });
        inputs.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
        try_run(house(inputs, json!({}))).unwrap()
    };
    let placed = |out: &EvalOutput| -> Vec<Option<Filling>> {
        out.collect_building().unwrap().walls.iter().flat_map(|w| &w.openings).map(|o| o.filling).collect()
    };
    let bare = walls(json!({}));
    assert_eq!(placed(&bare), [None; 5]);

    // By where they start: doors at the wall's foot, windows above it.
    let auto = walls(json!({ "opening_kind": "auto", "frame_material": "steel" }));
    let steel = |kind| Some(Filling { kind, frame: MaterialKind::Steel });
    let door = |leaves, opens_to| FillingKind::Door { leaves, opens_to };
    let (left, window) = (door(DoorLeaves::HingedLeft, OpensTo::Left), |panes| FillingKind::Window { panes });
    let one = window(WindowPanes::One);
    assert_eq!(placed(&auto), [left, one, left, one, left].map(steel));

    let each = walls(json!({
        "opening_kind": ["door_right", "window_3_panes", "opening", "window_2_panes", "door_double"],
        "door_opens_to": ["right", "left", "left", "left", "left"],
        "frame_material": ["wood", "aluminium", "wood", "other", "wood"]
    }));
    let with = |kind, frame| Some(Filling { kind, frame });
    assert_eq!(placed(&each), [
        with(door(DoorLeaves::HingedRight, OpensTo::Right), MaterialKind::Wood),
        with(window(WindowPanes::Three), MaterialKind::Aluminium),
        None,
        with(window(WindowPanes::Two), MaterialKind::Other),
        with(door(DoorLeaves::Double, OpensTo::Left), MaterialKind::Wood),
    ]);

    // Weights and areas stay the wall's own, and the mesh gets the doors and windows.
    for end in ["w.areas_m2", "w.volumes_m3", "all.mass_kg"] {
        assert_eq!(numbers(&bare, end), numbers(&each, end));
    }
    let mesh = each.collect_merged_mesh().unwrap();
    assert!(mesh.stats().is_watertight);
    assert!(mesh.face_colors().unwrap().contains(&MaterialKind::Glass.color()));
    assert!(!bare.collect_merged_mesh().unwrap().face_colors().unwrap().contains(&MaterialKind::Glass.color()));
}

#[test]
fn an_opening_in_a_corner_two_nodes_make_is_reported_on_export() {
    // The partition is fine alone, but its door sits in the outer wall it stops at.
    let mut g = house(json!({}), json!({}));
    g["nodes"][4]["inputs"]["opening_points"] = json!([[2000, 450, 0]]);
    g["outputs"] = json!(["w.building", "p.building"]);
    let out = try_run(g).unwrap();
    let b = out.collect_building().unwrap();
    assert!(b.to_mesh().unwrap_err().to_string().contains("wall 4: opening 0 runs from 0 to 900 mm"));
}

#[test]
fn wrong_inputs_say_what_to_change() {
    for (walls, slabs, says) in [
        (json!({ "side": "inside" }), json!({}), "center, left or right"),
        (json!({ "height": 0 }), json!({}), "wall 0: the height must be at least 1 mm"),
        (json!({ "opening_points": [[0, 0, 0], [1000, 1000, 0]] }), json!({}), "opening_points 1: (1000.000, 1000.000, 0.000) is on no wall"),
        (json!({ "opening_points": [[1000, 0, 0]], "opening_names": ["A", "B"] }), json!({}), "one per point"),
        (json!({ "opening_points": [[1000, 0, 0]], "opening_kind": "hatch" }), json!({}),
            "opening_kind must be one of opening, auto, door, door_left, door_right, door_double, window, window_2_panes, window_3_panes, got 'hatch'"),
        (json!({ "opening_points": [[1000, 0, 0]], "door_opens_to": "in" }), json!({}), "door_opens_to must be left or right, got 'in'"),
        (json!({ "opening_points": [[1000, 0, 0]], "frame_material": "oak" }), json!({}), "frame_material must be steel, aluminium, wood, concrete, brick, glass or other, got 'oak'"),
        (json!({ "opening_points": [[1000, 0, 0]], "opening_kind": ["door", "door"] }), json!({}), "opening_kind has 2 values for 1 items"),
        (json!({ "material_kind": "straw" }), json!({}), "brick, glass or other, got 'straw'"),
        (json!({}), json!({ "outline_at": "side" }), "top, middle or bottom"),
        (json!({}), json!({ "kind": "wall" }), "auto, floor, roof, base or landing"),
        (json!({}), json!({ "thickness_mm": 0 }), "thickness must be at least 1 mm"),
    ] {
        let err = try_run(house(walls.clone(), slabs.clone())).unwrap_err().to_string();
        assert!(err.contains(says), "{walls} {slabs}: {err}");
    }
    let mut open = house(json!({}), json!({}));
    open["nodes"][2]["inputs"]["closed"] = json!(false);
    assert!(try_run(open).unwrap_err().to_string().contains("openings 0 is an open curve"));
}
