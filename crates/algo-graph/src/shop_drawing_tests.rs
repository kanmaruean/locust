//! From a 3D model to a shop drawing on an office's own template: `examples/drawing_shop_drawing.json`.

use algo_core::Drawing;
use algo_core::drawing::write_dxf;
use serde_json::{Value as Json, json};

use crate::{GraphDoc, default_registry, evaluate};

const GRAPH: &str = include_str!("../../../examples/drawing_shop_drawing.json");
const TEMPLATE: &str = include_str!("../../../examples/files/heron_template.dxf");

fn shop_drawing(change: impl Fn(&mut Json)) -> Drawing {
    let mut doc: Json = serde_json::from_str(GRAPH).unwrap();
    for node in doc["nodes"].as_array_mut().unwrap() {
        if node["id"] == "template" || node["id"] == "office" {
            node["inputs"]["file"] = json!(TEMPLATE);
        }
    }
    change(&mut doc);
    let doc: GraphDoc = serde_json::from_value(doc).unwrap();
    evaluate(&doc, &default_registry()).unwrap().collect_drawing().unwrap()
}

#[test]
fn a_model_becomes_a_shop_drawing_on_the_offices_template() {
    let d = shop_drawing(|_| ());
    // One sheet with the plan, the front wall and the key plan.
    let [sheet] = &d.layouts[..] else { panic!("{} sheets", d.layouts.len()) };
    assert_eq!((sheet.name.as_str(), sheet.viewports.len()), ("HR-07", 3));
    // Everything of the model is on layers of the office, but for notes, symbols and tags.
    let ours = ["WALLS", "AV-EQUIPMENT", "DIMENSIONS", "NOTES", "SYMBOLS"];
    let odd: Vec<_> = d.entities.iter().map(|e| d.layers[e.layer].name.as_str()).filter(|n| !ours.contains(n)).collect();
    assert!(odd.is_empty(), "{odd:?}");
    let blocks: Vec<String> = d.blocks().iter().map(|b| b.name.clone()).collect();
    assert!(["SPEAKER-TOP", "SPEAKER-FRONT"].iter().all(|n| blocks.iter().any(|b| b == n)), "{blocks:?}");

    // The title block says the new words, and the dimensions have the office's style.
    let mut out = Vec::new();
    write_dxf(&d, &mut out).unwrap();
    let dxf = String::from_utf8(out).unwrap();
    let count = |text: &str| dxf.lines().filter(|l| *l == text).count();
    assert_eq!((count("Riverside Learning Centre"), count("CLIENT NAME"), count("PROJECT NAME")), (1, 0, 0));
    // Its own record, and one for each of the seven sizes.
    assert!(count("HERON 1-30") >= 8, "{}", count("HERON 1-30"));
}

#[test]
fn the_drawing_follows_the_model() {
    // Where the equipment's lines are, all together, with the left speaker's 3D point at `x`.
    let lines = |x: f64| {
        let d = shop_drawing(|doc| {
            let nodes = doc["nodes"].as_array_mut().unwrap();
            let at = nodes.iter_mut().find(|n| n["id"] == "speaker_at").unwrap();
            at["inputs"]["x"][0] = json!(x);
        });
        let flat = d.flat();
        let on = flat.layers.iter().position(|l| l.name == "AV-EQUIPMENT").unwrap();
        let all = flat.entities.iter().filter(|e| e.layer == on);
        all.map(|e| e.shape.outlines(1.0).iter().flat_map(|o| o.0.iter().map(|p| p.x)).sum::<f64>()).sum::<f64>()
    };
    assert!((lines(1200.0) - lines(1700.0)).abs() > 500.0);
}
