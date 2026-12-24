use algo_core::Drawing;
use algo_core::drawing::{Ink, Shape};
use glam::DVec2;
use serde_json::{Value as Json, json};

use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

fn eval(nodes: Json, wires: &[(&str, &str)], outputs: &[&str]) -> Result<EvalOutput, String> {
    let wires: Vec<Json> = wires.iter().map(|(from, to)| json!({ "from": from, "to": to })).collect();
    let doc = json!({ "version": "0.1", "nodes": nodes, "wires": wires, "outputs": outputs });
    let doc: GraphDoc = serde_json::from_value(doc).unwrap();
    evaluate(&doc, &default_registry()).map_err(|e| e.to_string())
}

fn drawing(nodes: Json, wires: &[(&str, &str)], output: &str) -> Drawing {
    eval(nodes, wires, &[output]).unwrap().collect_drawing().unwrap()
}

/// A cabinet 400 wide, 300 deep and 600 high whose back is at the wall, y = 0.
fn cabinet() -> Json {
    json!({ "id": "box", "op": "brep_box", "inputs": { "center": [0.0, -150.0, 300.0], "size_x": 400.0, "size_y": 300.0, "size_z": 600.0 } })
}

fn inserts(d: &Drawing) -> Vec<(&str, DVec2)> {
    d.entities.iter().filter_map(|e| if let Shape::Insert(i) = &e.shape { Some((i.block.name.as_str(), i.at)) } else { None }).collect()
}

#[test]
fn one_model_gives_a_block_for_each_side() {
    let run = |inputs: Json, out: &[&str]| eval(json!([cabinet(), { "id": "eq", "op": "equipment_blocks", "inputs": inputs }]), &[("box.brep", "eq.geometry")], out);
    let names = |inputs: Json| -> Vec<String> {
        let out = run(inputs, &["eq.names"]).unwrap();
        out.outputs[0].1.iter_items().map(|v| v.as_text().unwrap().to_string()).collect()
    };
    assert_eq!(names(json!({ "name": "SPEAKER 12" })), ["SPEAKER 12-TOP", "SPEAKER 12-FRONT", "SPEAKER 12-SIDE"]);
    assert_eq!(names(json!({ "name": "SPEAKER 1.2", "views": ["front", "side"], "suffixes": ["_FV", "_SV"] })), ["SPEAKER 1.2_FV", "SPEAKER 1.2_SV"]);
    // A side that is not asked for leaves its output empty.
    let out = run(json!({ "name": "SPEAKER", "views": ["front"] }), &["eq.top", "eq.front"]).unwrap();
    assert_eq!(out.outputs.iter().map(|o| o.1.iter_items().count()).collect::<Vec<_>>(), [0, 1]);
    for (inputs, says) in [
        (json!({ "name": "S", "views": ["front", "Front"] }), "has front twice"),
        (json!({ "name": "S", "views": ["upside"] }), "unknown view 'upside'"),
        (json!({ "name": "S", "suffixes": ["_A"] }), "1 items in `suffixes` for 3 view(s)"),
        (json!({ "name": "S", "suffixes": ["_A", "_B", "_A"] }), "two blocks one name"),
        (json!({ "name": " " }), "needs a `name`"),
        (json!({ "name": "S", "color": 256 }), "from 1 to 255"),
        (json!({ "name": "S", "tag_side": "under" }), "below, above, left, right or center"),
    ] {
        let err = run(inputs, &["eq.names"]).map(|_| ()).unwrap_err();
        assert!(err.contains(says), "{err}");
    }
}

#[test]
fn the_same_points_place_blocks_on_the_plan_and_the_elevation() {
    let nodes = |view: &str| {
        json!([
            cabinet(),
            { "id": "eq", "op": "equipment_blocks", "inputs": { "name": "SPEAKER", "tags": ["ID"] } },
            { "id": "put", "op": "insert_blocks", "inputs": { "points": [[1000.0, 5000.0, 2300.0], [8000.0, 5000.0, 2500.0]], "values": ["SP-01", "ID=SP-02"], "view": view } }
        ])
    };
    let plan = drawing(nodes("auto"), &[("box.brep", "eq.geometry"), ("eq.top", "put.block")], "put.drawing");
    assert_eq!(inserts(&plan), [("SPEAKER-TOP", DVec2::new(1000.0, 5000.0)), ("SPEAKER-TOP", DVec2::new(8000.0, 5000.0))]);
    let front = drawing(nodes("front"), &[("box.brep", "eq.geometry"), ("eq.front", "put.block")], "put.drawing");
    assert_eq!(inserts(&front), [("SPEAKER-FRONT", DVec2::new(1000.0, 2300.0)), ("SPEAKER-FRONT", DVec2::new(8000.0, 2500.0))]);
    let side = drawing(nodes("right"), &[("box.brep", "eq.geometry"), ("eq.side", "put.block")], "put.drawing");
    assert_eq!(inserts(&side)[0], ("SPEAKER-SIDE", DVec2::new(5000.0, 2300.0)));
    let texts = |d: &Drawing| -> Vec<String> {
        d.flat().entities.iter().filter_map(|e| if let Shape::Text { text, .. } = &e.shape { Some(text.clone()) } else { None }).collect()
    };
    assert_eq!((texts(&plan), texts(&front)), (vec!["SP-01".to_string(), "SP-02".into()], vec!["SP-01".to_string(), "SP-02".into()]));
    // An output that `views` left out says so where it is used.
    let mut left_out = nodes("auto");
    left_out[1]["inputs"]["views"] = json!(["front"]);
    let err = eval(left_out, &[("box.brep", "eq.geometry"), ("eq.top", "put.block")], &["put.drawing"]).map(|_| ()).unwrap_err();
    assert!(err.contains("block"), "{err}");
}

/// A drawing with blocks A-FRONT, A-TOP and RACK 19 on it, the way an imported file has them.
fn library() -> Json {
    json!([
        { "id": "line", "op": "line", "inputs": { "start": [10.0, 10.0, 0.0], "end": [[50.0, 10.0, 0.0], [10.0, 40.0, 0.0]] } },
        { "id": "curves", "op": "drawing_curves", "inputs": { "layer": "BODY" } },
        { "id": "one", "op": "drawing_block", "inputs": { "name": "A-FRONT" } },
        { "id": "two", "op": "drawing_block", "inputs": { "name": "A-TOP" } },
        { "id": "three", "op": "drawing_block", "inputs": { "name": "RACK 19", "tags": ["U"], "values": ["42"] } },
        { "id": "ab", "op": "merge_lists" },
        { "id": "abc", "op": "merge_lists" }
    ])
}

const LIBRARY: [(&str, &str); 8] = [
    ("line.curve", "curves.curves"), ("curves.drawing", "one.drawing"), ("curves.drawing", "two.drawing"), ("curves.drawing", "three.drawing"),
    ("one.block", "ab.a"), ("two.block", "ab.b"), ("ab.list", "abc.a"), ("three.block", "abc.b"),
];

fn picked(inputs: Json) -> Result<Drawing, String> {
    let mut nodes = library();
    nodes.as_array_mut().unwrap().push(json!({ "id": "pick", "op": "dxf_block", "inputs": inputs }));
    let wires: Vec<(&str, &str)> = LIBRARY.into_iter().chain([("abc.list", "pick.drawing")]).collect();
    eval(nodes, &wires, &["pick.block"]).map(|out| out.collect_drawing().unwrap())
}

#[test]
fn blocks_are_picked_by_name() {
    for (name, found) in [("a-top", "A-TOP"), ("*FRONT*", "A-FRONT"), ("RACK*", "RACK 19")] {
        let d = picked(json!({ "block": name })).unwrap();
        assert_eq!(d.as_insert().unwrap().block.name, found);
    }
    let d = picked(json!({ "block": "RACK 19", "name": "RACK", "base": "lower_left", "scale": 25.4, "layer": "AV" })).unwrap();
    let insert = d.as_insert().unwrap();
    assert_eq!((insert.block.name.as_str(), insert.block.base, insert.scale), ("RACK", DVec2::splat(10.0), DVec2::splat(25.4)));
    assert_eq!((insert.block.attributes[0].default.as_str(), d.layers[0].name.as_str()), ("42", "AV"));
    for (inputs, says) in [
        (json!({ "block": "RACK 91" }), "there is no block 'RACK 91'; there is RACK 19, "),
        (json!({ "block": "A*" }), "'A*' fits 2 blocks; name one of them: A-TOP, A-FRONT"),
        (json!({}), "name one of the 3 blocks in `block`"),
        (json!({ "block": "A-TOP", "base": "middle" }), "keep, center, bottom, lower_left"),
        (json!({ "block": "A-TOP", "scale": 0.0 }), "scale must be more than 0"),
    ] {
        let err = picked(inputs).map(|_| ()).unwrap_err();
        assert!(err.contains(says), "{err}");
    }
}

#[test]
fn a_block_inside_another_can_be_picked_too() {
    let mut nodes = library();
    nodes.as_array_mut().unwrap().extend([
        json!({ "id": "put", "op": "insert_blocks", "inputs": { "points": [0.0, 0.0, 0.0] } }),
        json!({ "id": "outer", "op": "drawing_block", "inputs": { "name": "ROOM" } }),
        json!({ "id": "pick", "op": "dxf_block", "inputs": { "block": "RACK*" } }),
    ]);
    let wires: Vec<(&str, &str)> =
        LIBRARY.into_iter().chain([("three.block", "put.block"), ("put.drawing", "outer.drawing"), ("outer.block", "pick.drawing")]).collect();
    let d = eval(nodes, &wires, &["pick.block"]).unwrap().collect_drawing().unwrap();
    assert_eq!(d.as_insert().unwrap().block.name, "RACK 19");
}

#[test]
fn a_drawing_with_a_view_of_its_own_takes_no_other() {
    let nodes = json!([
        cabinet(),
        { "id": "eq", "op": "equipment_blocks", "inputs": { "name": "SPEAKER" } },
        { "id": "room", "op": "drawing_view", "inputs": { "view": "front" } },
        { "id": "put", "op": "insert_blocks", "inputs": { "points": [0.0, 0.0, 0.0], "view": "top" } }
    ]);
    let wires = [("box.brep", "eq.geometry"), ("box.brep", "room.geometry"), ("room.drawing", "put.drawing"), ("eq.front", "put.block")];
    let err = eval(nodes, &wires, &["put.drawing"]).map(|_| ()).unwrap_err();
    assert!(err.contains("is not seen from top; leave `view` out"), "{err}");
}

/// Lines on layer 0 of a block and in its colour take that of the layer it is put on; what the
/// block draws on a layer of its own stays as it was.
#[test]
fn blocks_put_on_a_new_layer_can_have_its_colour() {
    let put = |color: i64| {
        let nodes = json!([
            cabinet(),
            { "id": "block", "op": "equipment_blocks", "inputs": { "name": "CAB", "views": ["top"], "color": 3 } },
            { "id": "put", "op": "insert_blocks", "inputs": { "points": [[0.0, 0.0, 0.0]], "layer": "AV-RACK", "color": color } }
        ]);
        eval(nodes, &[("box.brep", "block.geometry"), ("block.top", "put.block")], &["put.drawing"]).map(|o| o.collect_drawing().unwrap())
    };
    for (given, shown) in [(0, 3), (1, 1), (5, 5)] {
        let d = put(given).unwrap();
        assert_eq!(d.layers.iter().map(|l| (l.name.as_str(), l.color)).collect::<Vec<_>>(), [("AV-RACK", shown)]);
    }
    // On a layer that has another colour already, it is the block's own.
    let nodes = json!([
        cabinet(),
        { "id": "line", "op": "line", "inputs": { "start": [0.0, 0.0, 0.0], "end": [9.0, 0.0, 0.0] } },
        { "id": "there", "op": "drawing_curves", "inputs": { "layer": "AV-RACK", "color": 5 } },
        { "id": "block", "op": "equipment_blocks", "inputs": { "name": "CAB", "views": ["top"] } },
        { "id": "put", "op": "insert_blocks", "inputs": { "points": [[0.0, 0.0, 0.0]], "layer": "AV-RACK", "color": 1 } }
    ]);
    let wires = [("box.brep", "block.geometry"), ("block.top", "put.block"), ("line.curve", "there.curves"), ("there.drawing", "put.drawing")];
    let d = drawing(nodes, &wires, "put.drawing");
    assert_eq!((d.layers[0].color, d.entities[1].ink), (5, Ink::Index(1)));
    let red = d.flat().entities.iter().filter(|e| e.ink == Ink::Index(1)).count();
    assert!(red >= 4, "the lines of the cabinet are drawn in red: {red}");
    assert!(put(256).unwrap_err().contains("color must be from 1 to 255"));
}
