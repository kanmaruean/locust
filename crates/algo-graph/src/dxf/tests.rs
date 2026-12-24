use algo_core::drawing::{Ink, UNITS, write_dxf};

use super::*;
use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

/// A plan of a room: walls, two chairs of one block, a name in Thai, and a layer that is frozen.
const PLAN: &str = "0 SECTION|2 HEADER|9 $ACADVER|1 AC1032|9 $INSUNITS|70 0|0 ENDSEC
    |0 SECTION|2 TABLES|0 TABLE|2 LAYER|0 LAYER|2 WALLS|70 0|62 4|0 LAYER|2 SEATS|70 0|62 2|0 LAYER|2 PIPES|70 1|62 1|0 ENDTAB|0 ENDSEC
    |0 SECTION|2 BLOCKS|0 BLOCK|8 0|2 CHAIR|70 0|10 0|20 0|0 CIRCLE|8 0|10 0|20 0|40 250|0 ENDBLK
    |0 BLOCK|8 0|2 SPARE|70 0|10 0|20 0|0 LINE|8 0|10 0|20 0|11 9|21 0|0 ENDBLK|0 ENDSEC
    |0 SECTION|2 ENTITIES|0 LWPOLYLINE|8 WALLS|90 4|70 1|10 0|20 0|10 8000|20 0|10 8000|20 5000|10 0|20 5000
    |0 INSERT|8 SEATS|2 CHAIR|10 2000|20 2000|0 INSERT|8 SEATS|2 CHAIR|10 3000|20 2000
    |0 LINE|8 PIPES|10 0|20 0|11 100|21 100|0 TEXT|8 WALLS|10 1000|20 4000|40 300|1 ห้องประชุม|0 REGION|8 WALLS|0 ENDSEC|0 EOF";

fn plan() -> String {
    PLAN.split('|').map(|pair| pair.trim().split_once(' ').unwrap()).map(|(code, value)| format!("{code}\n{value}\n")).collect()
}

fn run(nodes: serde_json::Value, wires: serde_json::Value, outputs: serde_json::Value) -> Result<EvalOutput, String> {
    let doc: GraphDoc =
        serde_json::from_value(json!({ "version": "0.1", "nodes": nodes, "wires": wires, "outputs": outputs })).unwrap();
    evaluate(&doc, &default_registry()).map_err(|e| e.to_string())
}

fn items(out: &EvalOutput, i: usize) -> Vec<Value> {
    out.outputs[i].1.iter_items().cloned().collect()
}

fn said(out: &EvalOutput, i: usize) -> Vec<String> {
    items(out, i).iter().map(|v| v.as_text().unwrap().to_string()).collect()
}

fn import(more: serde_json::Value) -> serde_json::Value {
    let mut inputs = json!({ "file": plan() });
    inputs.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
    json!({ "id": "plan", "op": "import_dxf", "inputs": inputs })
}

/// The plan as a reference set up by `inputs`, and the names of its layers.
fn referenced(inputs: serde_json::Value) -> Result<(Drawing, Vec<String>), String> {
    let out = run(
        json!([import(json!({})), { "id": "ref", "op": "drawing_xref", "inputs": inputs }]),
        json!([{ "from": "plan.drawing", "to": "ref.drawing" }]),
        json!(["ref.drawing", "ref.layers"]),
    )?;
    Ok((items(&out, 0)[0].as_drawing().unwrap().clone(), said(&out, 1)))
}

fn dxf(d: &Drawing) -> String {
    let mut file = Vec::new();
    write_dxf(d, &mut file).unwrap();
    String::from_utf8(file).unwrap().replace("\r\n", "\n")
}

#[test]
fn a_plan_comes_in_with_its_blocks_and_a_report() {
    let all = json!(["plan.drawing", "plan.blocks", "plan.block_names", "plan.layers", "plan.base", "plan.report"]);
    let out = run(json!([import(json!({}))]), json!([]), all).unwrap();
    let drawing = items(&out, 0)[0].as_drawing().unwrap().clone();
    assert_eq!(drawing.bounds().unwrap(), (DVec2::ZERO, DVec2::new(8000.0, 5000.0)));
    let blocks = items(&out, 1);
    assert_eq!(blocks[0].as_drawing().unwrap().as_insert().unwrap().block.name, "CHAIR");
    assert_eq!((said(&out, 2), said(&out, 3)), (vec!["CHAIR".into(), "SPARE".into()], vec!["WALLS".into(), "SEATS".into(), "PIPES".into(), "0".into()]));
    let report = said(&out, 5).remove(0);
    for says in [
        "AutoCAD 2018", "its unit is not set, so mm are taken", "5 entities in the model, 2 named blocks, 4 layers", "8000 x 5000 mm",
        "frozen in the file, and so not shown: PIPES", "REGION 1",
    ] {
        assert!(report.contains(says), "{says}: {report}");
    }
}

#[test]
fn units_and_layers_can_be_chosen() {
    assert!(NAMED_UNITS.iter().all(|n| UNITS.iter().any(|u| u.1 == *n)));
    let read = |more| run(json!([import(more)]), json!([]), json!(["plan.drawing", "plan.report"]));
    let out = read(json!({ "unit": "m", "scale": 0.5, "skip_layers": ["SEATS", "P*"] })).unwrap();
    let d = items(&out, 0)[0].as_drawing().unwrap().clone();
    assert_eq!((d.bounds().unwrap().1, d.entities.len()), (DVec2::new(4e6, 2.5e6), 2));
    assert!(said(&out, 1)[0].contains("read in m, as `unit` says"));
    assert_eq!(items(&read(json!({ "layers": "SEATS" })).unwrap(), 0)[0].as_drawing().unwrap().entities.len(), 2);
    for (more, says) in [
        (json!({ "unit": "furlong" }), "unknown unit 'furlong'; use auto, mm, cm, m, inch, foot"),
        (json!({ "scale": 0.0 }), "scale must be"),
        (json!({ "file": "" }), "--file NODE.file=PATH"),
        (json!({ "file": "AC1032 and more" }), "DWG"),
    ] {
        let err = read(more).unwrap_err();
        assert!(err.contains(says), "{err}");
    }
}

#[test]
fn a_plan_is_referenced_as_often_as_needed() {
    let points = json!([[0.0, 0.0, 0.0], [10000.0, 0.0, 0.0], [20000.0, 0.0, 0.0], [30000.0, 0.0, 0.0]]);
    let (d, layers) = referenced(json!({ "path": "../plans/level-1.dwg", "points": points })).unwrap();
    assert_eq!(layers, ["XREF-level-1", "level-1|WALLS", "level-1|SEATS", "level-1|PIPES"]);
    assert_eq!(d.bounds().unwrap(), (DVec2::ZERO, DVec2::new(38000.0, 5000.0)));
    assert_eq!(d.flat().entities.len(), 4 * 4, "a wall, two chairs and a name; what is frozen or unknown is not shown");
    let file = dxf(&d);
    assert_eq!((file.matches("\nINSERT\n").count(), file.matches("\n..\\plans\\level-1.dwg\n").count()), (4, 1));
    assert!(!file.contains("CHAIR") && file.contains("\nlevel-1|SEATS\n"));
}

#[test]
fn a_reference_can_do_without_a_copy() {
    let one = json!([{ "id": "ref", "op": "drawing_xref", "inputs": { "path": "C:\\work\\plan.v2.dwg", "name": "PLAN", "overlay": true } }]);
    let out = run(one, json!([]), json!(["ref.drawing", "ref.layers"])).unwrap();
    assert_eq!(said(&out, 1), ["XREF-PLAN"]);
    let file = dxf(items(&out, 0)[0].as_drawing().unwrap());
    let block: Vec<&str> = file.split("\nBLOCK\n").last().unwrap().lines().map(str::trim).collect();
    assert!(block.contains(&"C:\\work\\plan.v2.dwg") && block.windows(2).any(|p| p == ["70", "12"]), "overlaid: {block:?}");
}

#[test]
fn a_plan_can_stand_back_in_grey() {
    let (d, _) = referenced(json!({ "path": "plan.dwg", "color": 8, "lineweight_mm": 0.09, "layer": "BACK", "angle_deg": 90.0, "scale": 2.0 })).unwrap();
    let flat = d.flat();
    assert!(!flat.entities.is_empty());
    for e in &flat.entities {
        let layer = &flat.layers[e.layer];
        let color = if let Ink::Index(c) = e.ink { c } else { layer.color };
        assert_eq!((color, e.pen.lineweight.unwrap_or(layer.lineweight)), (8, 9), "{}", layer.name);
    }
    let (lo, hi) = d.bounds().unwrap();
    assert!(lo.distance(DVec2::new(-10000.0, 0.0)) < 1e-6 && hi.distance(DVec2::new(0.0, 16000.0)) < 1e-6, "{lo} {hi}");
}

#[test]
fn the_plan_shows_in_one_viewport_without_what_another_has() {
    let out = run(
        json!([
            import(json!({})),
            { "id": "ref", "op": "drawing_xref", "inputs": { "path": "plan.dwg" } },
            { "id": "sheet", "op": "drawing_layout", "inputs": {
                "name": "P-1", "corners": [[20.0, 20.0, 0.0], [220.0, 20.0, 0.0], [220.0, 160.0, 0.0]], "widths_mm": 180.0, "heights_mm": 120.0,
                "scales": 50.0, "frozen_layers": ["", "PLAN|SEATS", "XREF-PLAN"]
            } }
        ]),
        json!([{ "from": "plan.drawing", "to": "ref.drawing" }, { "from": "ref.drawing", "to": "sheet.drawing" }]),
        json!(["sheet.drawing"]),
    );
    let d = out.unwrap().collect_drawing().unwrap();
    let view = d.sheet_view(0).unwrap();
    // How many shapes of a layer lie in each viewport, by their middle on the paper.
    let seen = |layer: &str| {
        let mut n = [0; 3];
        for e in view.entities.iter().filter(|e| view.layers[e.layer].name.eq_ignore_ascii_case(layer)) {
            let alone = Drawing { layers: view.layers.clone(), entities: vec![e.clone()], plot_scale: 1.0, ..Drawing::default() };
            let (lo, hi) = alone.bounds().unwrap();
            let mid = 0.5 * (lo + hi);
            n[if mid.x < 210.0 { 0 } else if mid.y < 150.0 { 1 } else { 2 }] += 1;
        }
        n
    };
    assert_eq!(seen("plan|SEATS"), [2, 0, 0]);
    assert_eq!(seen("plan|WALLS"), [2, 2, 0]);

    // In the file the same: each viewport names the layers it freezes by their handles.
    let file = dxf(&d);
    let lines: Vec<&str> = file.lines().map(str::trim).collect();
    let pairs: Vec<(&str, &str)> = lines.as_chunks::<2>().0.iter().map(|p| (p[0], p[1])).collect();
    let mut handles = BTreeMap::new();
    let mut frozen: Vec<Vec<&str>> = Vec::new();
    let mut entity = "";
    let mut handle = "";
    for (code, value) in pairs {
        match (code, entity) {
            ("0", _) => {
                entity = value;
                if value == "VIEWPORT" {
                    frozen.push(Vec::new());
                }
            }
            ("5", "LAYER") => handle = value,
            ("2", "LAYER") => drop(handles.insert(handle, value)),
            ("331", "VIEWPORT") => frozen.last_mut().unwrap().push(value),
            _ => {}
        }
    }
    let names: Vec<Vec<&str>> = frozen.iter().map(|f| f.iter().map(|h| handles[h]).collect()).collect();
    assert_eq!(names[1..], [vec![], vec!["plan|SEATS"], vec!["XREF-plan"]]);
}

#[test]
fn bad_references_are_explained() {
    for (inputs, says) in [
        (json!({ "path": " " }), "`../plans/level-1.dwg`"),
        (json!({ "path": "plans/level-1.dxf" }), "--file NODE.file=plans/level-1.dxf"),
        (json!({ "path": "a.dwg", "color": 300 }), "color must be from 1 to 255, or 0"),
        (json!({ "path": "a.dwg", "lineweight_mm": 3.0 }), "from 0 to 2.11"),
        (json!({ "path": "a.dwg", "scale": -1.0 }), "`scale` must be more than 0"),
        (json!({ "path": "a.dwg", "angle_deg": [0.0, 90.0] }), "2 `angle_deg` for 1 point"),
    ] {
        let err = referenced(inputs).unwrap_err();
        assert!(err.contains(says), "{err}");
    }
}

#[test]
fn annotative_texts_can_be_left_out() {
    let note = "|1001 AcadAnnotative|1000 AnnotativeData|1002 {|1070 1|1070 1|1002 }|0 REGION";
    let pairs = PLAN.replace("|0 REGION", note);
    let file: String = pairs.split('|').map(|pair| pair.trim().split_once(' ').unwrap()).map(|(code, value)| format!("{code}\n{value}\n")).collect();
    let read = |annotative: bool| {
        let node = import(json!({ "file": file, "annotative": annotative }));
        let out = run(json!([node]), json!([]), json!(["plan.drawing", "plan.report"])).unwrap();
        (items(&out, 0)[0].as_drawing().unwrap().entities.len(), said(&out, 1).remove(0))
    };
    let (all, fewer) = (read(true), read(false));
    assert_eq!((all.0, fewer.0), (5, 4));
    assert!(all.1.contains("1 annotative") && all.1.contains("`annotative` false") && fewer.1.contains("left out, as `annotative` is false"), "{} {}", all.1, fewer.1);
}

/// A sheet of all the parts: the plan in grey under chairs picked from its own blocks, a legend of
/// that chair, a template with Thai on it, and a key plan without the seats.
#[test]
fn a_whole_sheet_is_made_from_an_imported_plan() {
    let out = run(
        json!([
            import(json!({})),
            { "id": "ref", "op": "drawing_xref", "inputs": { "path": "plan.dwg", "color": 8 } },
            { "id": "chair", "op": "dxf_block", "inputs": { "block": "CHAIR" } },
            { "id": "chairs", "op": "insert_blocks", "inputs": { "points": [[5000.0, 2000.0, 0.0], [6000.0, 2000.0, 0.0]], "layer": "NEW" } },
            { "id": "both", "op": "merge_lists" },
            { "id": "model", "op": "drawing_model", "inputs": { "apart": false, "plot_scales": 50.0 } },
            { "id": "legend", "op": "drawing_legend", "inputs": { "descriptions": ["เก้าอี้ใหม่"], "quantities": [2] } },
            { "id": "frame", "op": "title_block_side", "inputs": { "title": "ผังเก้าอี้", "number": "P-1", "key_plan_height_mm": 40.0 } },
            { "id": "sheet", "op": "drawing_layout", "inputs": {
                "name": "P-1", "corners": [[20.0, 20.0, 0.0], [220.0, 20.0, 0.0]], "widths_mm": [180.0, 60.0], "heights_mm": [120.0, 40.0],
                "scales": [50.0, 200.0], "frozen_layers": ["", "PLAN|SEATS, NEW"]
            } }
        ]),
        json!([
            { "from": "plan.drawing", "to": "ref.drawing" }, { "from": "plan.blocks", "to": "chair.drawing" },
            { "from": "chair.block", "to": "chairs.block" }, { "from": "ref.drawing", "to": "both.a" },
            { "from": "chairs.drawing", "to": "both.b" }, { "from": "both.list", "to": "model.drawings" },
            { "from": "chair.block", "to": "legend.symbols" }, { "from": "legend.drawing", "to": "frame.legend" },
            { "from": "model.drawing", "to": "sheet.drawing" }, { "from": "frame.drawing", "to": "sheet.title_block" }
        ]),
        json!(["sheet.drawing"]),
    );
    let d = out.unwrap().collect_drawing().unwrap();
    let view = d.sheet_view(0).unwrap();
    let circles = |layer: &str| -> Vec<(i64, u8)> {
        let of = |e: &algo_core::drawing::Entity| match e.shape {
            Shape::Circle { radius, .. } if view.layers[e.layer].name.eq_ignore_ascii_case(layer) => {
                Some(((radius * 100.0).round() as i64, if let Ink::Index(c) = e.ink { c } else { view.layers[e.layer].color }))
            }
            _ => None,
        };
        view.entities.iter().filter_map(of).collect()
    };
    // 250 at 1:50 is 5 on paper; nothing in the key plan. The reference is grey, new chairs are not.
    assert_eq!(circles("plan|SEATS"), [(500, 8); 2]);
    let new = circles("NEW");
    assert!(new.len() == 2 && new.iter().all(|c| c.0 == 500 && c.1 != 8), "{new:?}");
    // The legend's chair is as big as its box lets it be.
    let all: Vec<i64> = view.layers.iter().flat_map(|l| circles(&l.name)).map(|c| c.0).collect();
    assert_eq!(all.iter().filter(|r| **r != 500).count(), 1, "{all:?}");

    let file = dxf(&d);
    assert!(file.contains("\nmicross.ttf\n"), "a font with Thai letters");
    let back = algo_core::drawing::read_dxf(file.as_bytes()).unwrap();
    assert!(back.blocks.iter().any(|b| b.link.as_ref().is_some_and(|l| l.path == "plan.dwg")));
}

#[test]
fn the_example_reads_its_plan() {
    let mut doc: GraphDoc = serde_json::from_str(include_str!("../../../../examples/drawing_referenced_plan.json")).unwrap();
    let plan = include_str!("../../../../examples/files/hall_plan.dxf");
    doc.nodes.iter_mut().find(|n| n.id == "plan").unwrap().inputs.insert("file".into(), json!(plan));
    let out = evaluate(&doc, &default_registry()).unwrap();
    let report = said(&out, 1).remove(0);
    assert!(report.contains("43 entities in the model, 4 named blocks") && report.contains("read as Thai"), "{report}");
    let view = out.collect_drawing().unwrap().sheet_view(0).unwrap();
    let on = |layer: &str| view.entities.iter().filter(|e| view.layers[e.layer].name == layer).count();
    // 18 rows of 8 seats, two shapes each, in the plan alone; four speakers there too.
    assert_eq!((on("HALL|A-SEATS"), on("HALL|M-PIPES")), (18 * 8 * 2, 0));
    let texts = view.entities.iter().filter_map(|e| if let Shape::Text { text, .. } = &e.shape { Some(text.as_str()) } else { None });
    assert_eq!(texts.filter(|t| ["S1", "S2", "S3", "S4", "ห้องประชุม"].contains(t)).count(), 5);
}

#[test]
fn a_reference_shows_only_its_clip() {
    let (whole, _) = referenced(json!({ "path": "plan.dwg" })).unwrap();
    let (part, _) = referenced(json!({ "path": "plan.dwg", "clip": [[1000.0, 1000.0, 0.0], [2500.0, 3000.0, 0.0]] })).unwrap();
    let count = |d: &Drawing| d.display().lines.len();
    assert!(count(&part) < count(&whole) && count(&part) > 0, "one of two chairs, and no walls");
    let mut file = Vec::new();
    write_dxf(&part, &mut file).unwrap();
    assert!(String::from_utf8(file).unwrap().contains("SPATIAL_FILTER"));
    let err = referenced(json!({ "path": "plan.dwg", "clip": [[1000.0, 1000.0, 0.0]] })).unwrap_err();
    assert!(err.contains("`clip`") && err.contains("opposite corners"), "{err}");
}
