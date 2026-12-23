use algo_core::Value;
use serde_json::{Value as Json, json};

use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

fn try_run(graph: Json) -> Result<EvalOutput, String> {
    evaluate(&serde_json::from_value::<GraphDoc>(graph).unwrap(), &default_registry()).map_err(|e| e.to_string())
}

fn items(out: &EvalOutput, end: &str) -> Vec<Value> {
    out.outputs.iter().find(|(e, _)| e == end).unwrap().1.iter_items().cloned().collect()
}

fn texts(out: &EvalOutput, end: &str) -> Vec<String> {
    items(out, end).iter().map(|v| v.as_text().unwrap().to_string()).collect()
}

/// The outside of a box 1.2 x 0.6 x 0.6 m, two faces divided in two, on sheets.
fn box_sides(inputs: Json) -> Json {
    json!({
        "nodes": [
            { "id": "b", "op": "brep_box", "inputs": { "size_x": 1.2, "size_y": 0.6, "size_z": 0.6 } },
            { "id": "g", "op": "surface_grid", "inputs": { "faces": "normal:y", "separate_faces": true, "u_count": 2, "v_count": 1 } },
            { "id": "p", "op": "surface_panels", "inputs": { "opening": 0.25 } },
            { "id": "cs", "op": "cutting_sheets", "inputs": inputs }
        ],
        "wires": [
            { "from": "b.brep", "to": "g.surface" }, { "from": "g.points", "to": "p.points" },
            { "from": "p.outlines", "to": "cs.outlines" }, { "from": "p.openings", "to": "cs.holes" }
        ],
        "outputs": ["cs.drawing", "cs.table", "cs.labels", "cs.sheet_numbers", "cs.left_out", "cs.sheet_count", "cs.used"]
    })
}

#[test]
fn panels_of_several_surfaces_make_one_job() {
    let out = try_run(box_sides(json!({ "material": "Plywood", "thickness_mm": 18, "density_kg_m3": 600, "margin_mm": 5 }))).unwrap();
    // One branch per face going in, the same coming out, and labels that run on.
    let labels = &out.outputs[2].1;
    assert_eq!(labels.branches().values().map(Vec::len).collect::<Vec<_>>(), [2, 2]);
    assert_eq!(texts(&out, "cs.labels"), ["P1", "P2", "P3", "P4"]);
    assert_eq!(items(&out, "cs.sheet_numbers"), vec![Value::Int(1); 4]);
    assert_eq!(items(&out, "cs.sheet_count"), [Value::Int(1)]);
    assert!(texts(&out, "cs.left_out").is_empty());
    // Four panels of 600 x 600 less a quarter; with 5 and 10 mm between, two fill the height exactly.
    let used = items(&out, "cs.used")[0].as_number().unwrap();
    assert!((used - 4.0 * 0.27 / (2.44 * 1.22)).abs() < 1e-9, "{used}");
    let table = &texts(&out, "cs.table")[0];
    assert_eq!(table.lines().nth(4).unwrap(), "P4,1,600.0,600.0,0.2700,18,Plywood,2.92,0.00,");
    let d = items(&out, "cs.drawing")[0].as_drawing().unwrap().clone();
    let count = |layer: &str| d.entities.iter().filter(|e| d.layers[e.layer].name == layer).count();
    assert_eq!((count("CUT"), count("CUT-HOLES"), count("SHEET")), (4, 4, 1));
}

#[test]
fn inputs_per_panel_run_through_all_branches() {
    let out = try_run(box_sides(json!({ "material": ["Glass", "Steel", "Glass", "Steel"], "labels": ["n1", "n2", "s1", "s2"] }))).unwrap();
    assert_eq!(items(&out, "cs.sheet_numbers"), [1, 2, 1, 2].map(Value::Int));
    assert_eq!(texts(&out, "cs.labels"), ["n1", "n2", "s1", "s2"]);
    for (inputs, says) in [
        (json!({ "material": ["Glass", "Steel"] }), "material has 2 values for 4 items"),
        (json!({ "labels": ["a", "b"] }), "2 labels for 4 panels"),
        (json!({ "turning": "upside down" }), "use free, quarter, grain"),
        (json!({ "sheet_width_mm": [2440, 3000] }), "sheet_width_mm takes one value"),
        (json!({ "sheet_width_mm": 500 }), "P1 (600 x 600 mm) is too big for the sheet"),
        (json!({ "model_unit_m": 0.001 }), "check `model_unit_m`"),
    ] {
        let err = try_run(box_sides(inputs.clone())).unwrap_err();
        assert!(err.contains(says), "{inputs}: {err}");
    }
}

#[test]
fn bent_panels_are_left_out_unless_made_flat() {
    let run = |flat: bool| {
        try_run(json!({
            "nodes": [
                { "id": "a", "op": "line", "inputs": { "start": [0, 0, 0], "end": [4, 0, 0] } },
                { "id": "b", "op": "line", "inputs": { "start": [0, 0, 1], "end": [4, 0.8, 1] } },
                { "id": "ab", "op": "merge_lists" },
                { "id": "g", "op": "surface_grid", "inputs": { "u_count": 4, "v_count": 1 } },
                { "id": "p", "op": "surface_panels", "inputs": { "flat": flat } },
                { "id": "cs", "op": "cutting_sheets", "inputs": { "flat_tolerance_mm": 49.5 } }
            ],
            "wires": [
                { "from": "a.curve", "to": "ab.a" }, { "from": "b.curve", "to": "ab.b" }, { "from": "ab.list", "to": "g.surface" },
                { "from": "g.points", "to": "p.points" }, { "from": "p.outlines", "to": "cs.outlines" }, { "from": "p.openings", "to": "cs.holes" }
            ],
            "outputs": ["p.warp", "cs.left_out", "cs.sheet_numbers", "cs.table"]
        }))
        .unwrap()
    };
    // Each panel's far top corner leans out 200 mm more than its near one, so all are about 50 mm off:
    // which ones are left out goes by the same number `surface_panels` gives as `warp`.
    let out = run(false);
    let warp: Vec<f64> = items(&out, "p.warp").iter().map(|v| 1000.0 * v.as_number().unwrap()).collect();
    let sheets: Vec<i64> = items(&out, "cs.sheet_numbers").iter().map(|v| v.as_int().unwrap()).collect();
    assert!(warp.iter().any(|w| *w > 49.5) && warp.iter().any(|w| *w <= 49.5), "{warp:?}");
    for (w, s) in warp.iter().zip(&sheets) {
        assert_eq!(*w > 49.5, *s == 0, "{warp:?} {sheets:?}");
    }
    let left = texts(&out, "cs.left_out");
    assert_eq!(left.len(), sheets.iter().filter(|s| **s == 0).count());
    assert!(left[0].starts_with("P1: not flat: corners "), "{left:?}");
    assert!(texts(&run(true), "cs.left_out").is_empty());
}

#[test]
fn the_example_is_the_shelter_that_was_checked() {
    let doc: GraphDoc = serde_json::from_str(include_str!("../../../../examples/shelter_for_workshop.json")).unwrap();
    let out = evaluate(&doc, &default_registry()).unwrap();
    assert!(texts(&out, "sheets.left_out").is_empty());
    assert_eq!(items(&out, "sheets.sheet_count"), [Value::Int(9)]);
    // Both lists in one file, an empty line between them.
    let table = out.collect_table().unwrap();
    let tables: Vec<&str> = table.split("\n\n").collect();
    assert_eq!(tables.iter().map(|t| t.lines().count()).collect::<Vec<_>>(), [1 + 11, 1 + 48]);
    assert!(tables[0].contains("\nM7,2,beam,RHS 100x60x4,S235,1700.0,1620.0,"), "{table}");
    // 0.06 x 0.1 m boxes of 4 mm and 0.08 m square ones, 7850 kg/m3, rafters 80 mm short.
    let kg = items(&out, "parts.total_kg")[0].as_number().unwrap();
    let rafters: f64 = [1.7, 1.7, 1.634778, 1.597742, 1.581139, 1.529706].iter().map(|l| l - 0.08).sum();
    let beams = rafters + 6.0 + 6.007495 + 6.003332;
    let columns = 4.0 * 2.4 + 2.5 + 2.6;
    let want = 7850.0 * (1216e-6 * (beams + columns));
    assert!((kg - want).abs() < 0.01, "{kg} {want}");
}

#[test]
fn marks_follow_the_members_in_their_branches() {
    let out = try_run(json!({
        "nodes": [
            { "id": "l", "op": "line", "inputs": { "start": [[0, 0, 0], [0, 0, 3], [5, 0, 3]], "end": [[0, 0, 3], [5, 0, 3], [5, 0, 0]] } },
            { "id": "f", "op": "building_frame", "inputs": { "section": "tube 60.3x4" } },
            { "id": "p", "op": "parts_list", "inputs": { "end_trim_mm": [0, 30, 0] } }
        ],
        "wires": [{ "from": "l.curve", "to": "f.elements" }, { "from": "f.building", "to": "p.building" }],
        "outputs": ["p.marks", "p.lengths_mm", "p.table"]
    }))
    .unwrap();
    assert_eq!(texts(&out, "p.marks"), ["M1", "M2", "M1"]);
    let lengths: Vec<f64> = items(&out, "p.lengths_mm").iter().map(|v| v.as_number().unwrap()).collect();
    assert_eq!(lengths, [3000.0, 4940.0, 3000.0]);
    // Marks are single words, no table.
    let mut alone = out;
    alone.outputs.pop();
    assert!(alone.collect_table().unwrap_err().contains("parts_list or cutting_sheets"));
}
