use std::sync::Arc;

use algo_core::Drawing;
use algo_core::drawing::{Block, Entity, Insert, Layer, Linetype, Shape, write_dxf};
use glam::DVec2;
use serde_json::{Value as Json, json};

use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

const EXAMPLE: &str = include_str!("../../../../examples/drawing_equipment_list.json");

fn run(doc: Json) -> Result<EvalOutput, String> {
    let doc: GraphDoc = serde_json::from_value(doc).unwrap();
    evaluate(&doc, &default_registry()).map_err(|e| e.to_string())
}

fn example() -> Json {
    serde_json::from_str(EXAMPLE).unwrap()
}

/// The inputs of one node of a graph.
fn inputs<'a>(doc: &'a mut Json, id: &str) -> &'a mut Json {
    let node = doc["nodes"].as_array_mut().unwrap().iter_mut().find(|n| n["id"] == id).unwrap();
    &mut node["inputs"]
}

fn texts(d: &Drawing) -> Vec<String> {
    let of = |e: &Entity| if let Shape::Text { text, .. } = &e.shape { Some(text.clone()) } else { None };
    d.flat().entities.iter().filter_map(of).collect()
}

/// The quantities in the legend of each sheet, in its order.
fn legends(out: &EvalOutput) -> Vec<Vec<String>> {
    let d = out.collect_drawing().unwrap();
    let quantities = |sheet: &Drawing| -> Vec<String> {
        let all = texts(sheet);
        let from = all.iter().position(|t| t == "QTY").expect("a legend with its headings") + 1;
        all[from..].iter().filter(|t| t.parse::<u32>().is_ok()).cloned().collect()
    };
    d.layouts.iter().map(|l| quantities(&l.sheet)).collect()
}

/// Counted by hand on the plans of the two rooms.
#[test]
fn the_example_counts_its_sheets() {
    let out = run(example()).unwrap();
    let expected = "equipment,description,model,quantity,AV-101,AV-102,ids\n\
        CEILING-SPEAKER,\"Ceiling speaker 6.5\"\", CS-6\",CS-6,10,6,4,\n\
        WALL-SPEAKER,\"Wall speaker, LS-12\",LS-12,2,2,0,\"SP-01, SP-02\"\n\
        WALL-SPEAKER,\"Wall speaker, LS-8\",LS-8,2,0,2,\"SP-03, SP-04\"\n\
        PROJECTOR,\"Laser projector, VP-8\",VP-8,1,1,0,PJ-01\n\
        DISPLAY,\"Display 65\"\", TV-65\",TV-65,1,0,1,DP-01\n\
        CAMERA,\"Camera, PTZ-20\",PTZ-20,2,1,1,\"CAM-01, CAM-02\"\n\
        FLOOR-BOX,\"Floor box, 2 x HDMI, 2 x data\",,3,2,1,\"FB-01, FB-02, FB-03\"\n";
    assert_eq!(out.collect_table().unwrap(), expected);
    assert_eq!(legends(&out), [vec!["6", "2", "1", "1", "2"], vec!["4", "2", "1", "1", "1"]]);
    // Counting the finished set again, legends and all, gives the same.
    let mut doc = example();
    doc["nodes"].as_array_mut().unwrap().push(json!({ "id": "again", "op": "equipment_list" }));
    doc["wires"].as_array_mut().unwrap().push(json!({ "from": "set.drawing", "to": "again.drawing" }));
    doc["outputs"] = json!(["again.total", "equipment.total"]);
    let totals: Vec<i64> = run(doc).unwrap().outputs.iter().map(|o| o.1.iter_items().next().unwrap().as_int().unwrap()).collect();
    assert_eq!(totals, [21, 21]);
}

#[test]
fn a_changed_layout_changes_legend_and_list() {
    // A ceiling speaker more in the training room, and a floor box moved to the meeting room.
    let mut doc = example();
    let ceiling = inputs(&mut doc, "ceiling_at");
    ceiling["x"].as_array_mut().unwrap().push(json!(4500.0));
    ceiling["y"].as_array_mut().unwrap().push(json!(6000.0));
    inputs(&mut doc, "boxes_at")["x"] = json!([3000.0, 13000.0, 12000.0]);
    let out = run(doc).unwrap();
    let table = out.collect_table().unwrap();
    assert!(table.contains(",CS-6,11,7,4,\n") && table.contains("2 x data\",,3,1,2,"), "{table}");
    assert_eq!(legends(&out), [vec!["7", "2", "1", "1", "1"], vec!["4", "2", "1", "1", "2"]]);
    // A layer frozen on a sheet takes its devices off that sheet's legend, and off the list when no
    // other sheet has them.
    let mut doc = example();
    inputs(&mut doc, "sheet_a")["frozen_layers"] = json!(["AV-SPEAKERS", "AV-SPEAKERS", "AV-*"]);
    let out = run(doc).unwrap();
    assert!(out.collect_table().unwrap().contains(",CS-6,4,0,4,\n"));
    assert_eq!(legends(&out)[0], ["1", "1", "2"]);
    let notes: Vec<&str> = out.outputs.iter().find(|o| o.0 == "equipment.notes").unwrap().1.iter_items().map(|v| v.as_text().unwrap()).collect();
    assert!(notes.iter().any(|n| n.contains("on no sheet: 6 CEILING-SPEAKER, 2 WALL-SPEAKER")), "{notes:?}");
}

#[test]
fn a_legend_too_high_for_its_room_is_refused() {
    let mut doc = example();
    for sheet in ["template_a", "template_b"] {
        inputs(&mut doc, sheet)["legend_height_mm"] = json!(30.0);
    }
    let err = run(doc).map(|_| ()).unwrap_err();
    assert!(err.contains("sheet AV-101") && err.contains("room for 30"), "{err}");
}

#[test]
fn bad_settings_are_explained() {
    for (node, port, value, says) in [
        ("set", "sheets", json!(["AV-101", "AV-109"]), "there is no sheet 'AV-109'; the sheets are AV-101, AV-102"),
        ("set", "sheets", json!(["AV-101", "AV-102", "AV-101"]), "2 drawings for 3 `sheets`"),
        ("equipment", "descriptions", json!(["SPEAKER"]), "`descriptions` needs a name, a colon"),
        ("equipment", "same_device", json!(["TV:"]), "`same_device` needs a name, a colon"),
        ("equipment", "blocks", json!(["LIGHT*"]), "no block on the drawing is called LIGHT*"),
    ] {
        let mut doc = example();
        doc["wires"].as_array_mut().unwrap().retain(|w| w["to"] != format!("{node}.{port}"));
        let all = doc["nodes"].as_array_mut().unwrap().iter_mut().find(|n| n["id"] == node).unwrap();
        if all.get("inputs").is_none() {
            all["inputs"] = json!({});
        }
        all["inputs"][port] = value;
        let err = run(doc).map(|_| ()).unwrap_err();
        assert!(err.contains(says), "{err}");
    }
}

/// A file with a dynamic block, whose variants CAD programs keep as nameless blocks.
#[test]
fn variants_of_a_dynamic_block_count_together() {
    let record = |name: &str, handle: &str, of: &str| {
        let of = if of.is_empty() { String::new() } else { format!("1001\nAcDbBlockRepBTag\n1070\n1\n1005\n{of}\n") };
        format!("0\nBLOCK_RECORD\n5\n{handle}\n100\nAcDbSymbolTableRecord\n100\nAcDbBlockTableRecord\n2\n{name}\n{of}")
    };
    let block = |name: &str, to: i32| format!("0\nBLOCK\n8\n0\n2\n{name}\n70\n0\n10\n0\n20\n0\n0\nLINE\n8\n0\n10\n0\n20\n0\n11\n{to}\n21\n0\n0\nENDBLK\n");
    let insert = |name: &str, x: i32| format!("0\nINSERT\n8\n0\n2\n{name}\n10\n{x}\n20\n0\n");
    let file = [
        "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1032\n0\nENDSEC\n0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nBLOCK_RECORD\n".to_string(),
        record("LAMP", "A1", ""),
        record("*U7", "A2", "A1"),
        record("*U8", "A3", "A1"),
        "0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nBLOCKS\n".to_string(),
        block("LAMP", 5),
        block("*U7", 7),
        block("*U8", 9),
        "0\nENDSEC\n0\nSECTION\n2\nENTITIES\n".to_string(),
        [("LAMP", 0), ("*U7", 100), ("*U8", 200), ("*U8", 300)].map(|(n, x)| insert(n, x)).concat(),
        "0\nENDSEC\n0\nEOF\n".to_string(),
    ]
    .concat();
    let doc = |more: Json| {
        json!({
            "version": "0.1",
            "nodes": [{ "id": "plan", "op": "import_dxf", "inputs": { "file": file } }, { "id": "list", "op": "equipment_list", "inputs": more }],
            "wires": [{ "from": "plan.drawing", "to": "list.drawing" }],
            "outputs": ["list.table", "list.notes"]
        })
    };
    let out = run(doc(json!({}))).unwrap();
    assert_eq!(out.collect_table().unwrap(), "equipment,description,quantity,ids\nLAMP,LAMP,4,\n");
    let notes = out.outputs[1].1.iter_items().next().unwrap().as_text().unwrap().to_string();
    assert!(notes.contains("1 as LAMP, 1 as LAMP_U7, 2 as LAMP_U8"), "{notes}");
    let told = run(doc(json!({ "same_device": ["BIG LAMP: LAMP_U8"] }))).unwrap();
    assert_eq!(told.collect_table().unwrap(), "equipment,description,quantity,ids\nLAMP,LAMP,2,\nBIG LAMP,BIG LAMP,2,\n");
}

/// Two of each block without an ID, one row for each, written to a DXF file and read back.
fn table_of_file(blocks: &[&str], more: Json) -> (String, Vec<String>) {
    let mut d = Drawing::default();
    let layer = d.layer(Layer::new("AV", 7, Linetype::Continuous, 25));
    for (row, name) in blocks.iter().enumerate() {
        let mut lines = Drawing::default();
        let zero = lines.layer(Layer::new("0", 7, Linetype::Continuous, 25));
        lines.push(zero, Shape::Circle { center: DVec2::ZERO, radius: 100.0 });
        let block = Arc::new(Block::new(*name, DVec2::ZERO, lines, Vec::new()));
        for x in [0.0, 1000.0] {
            d.push(layer, Shape::Insert(Insert::new(Arc::clone(&block), DVec2::new(x, 1000.0 * row as f64))));
        }
    }
    let mut file = Vec::new();
    write_dxf(&d, &mut file).unwrap();
    let out = run(json!({
        "version": "0.1",
        "nodes": [
            { "id": "plan", "op": "import_dxf", "inputs": { "file": String::from_utf8(file).unwrap() } },
            { "id": "list", "op": "equipment_list", "inputs": more }
        ],
        "wires": [{ "from": "plan.drawing", "to": "list.drawing" }],
        "outputs": ["list.table", "list.notes"]
    }))
    .unwrap();
    (out.collect_table().unwrap(), out.outputs[1].1.iter_items().map(|v| v.as_text().unwrap().to_string()).collect())
}

#[test]
fn left_and_right_views_from_a_file_add_no_devices() {
    let (table, notes) = table_of_file(&["SPEAKER-TOP", "SPEAKER-FRONT", "SPEAKER-LEFT", "SPEAKER-RIGHT"], json!({}));
    assert_eq!(table, "equipment,description,quantity,ids\nSPEAKER,SPEAKER,2,\n", "{notes:?}");
    assert!(notes.len() == 2 && notes[0].contains("SPEAKER-LEFT is taken for a view of SPEAKER"), "{notes:?}");
}

#[test]
fn a_handed_pair_from_a_file_stays_two_devices() {
    let (table, notes) = table_of_file(&["HORN-LEFT", "HORN-RIGHT"], json!({}));
    assert_eq!(table, "equipment,description,quantity,ids\nHORN-LEFT,HORN-LEFT,2,\nHORN-RIGHT,HORN-RIGHT,2,\n", "{notes:?}");
}
