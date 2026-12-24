use algo_core::Drawing;
use algo_core::drawing::Shape;
use glam::DVec2;
use serde_json::{Value as Json, json};

use crate::{GraphDoc, default_registry, evaluate};

fn eval(op: &str, inputs: Json) -> Result<Drawing, String> {
    let doc = json!({ "version": "0.1", "nodes": [{ "id": "s", "op": op, "inputs": inputs }], "wires": [], "outputs": ["s.drawing"] });
    let doc: GraphDoc = serde_json::from_value(doc).unwrap();
    evaluate(&doc, &default_registry()).map(|out| out.collect_drawing().unwrap()).map_err(|e| e.to_string())
}

/// Where each symbol is, and what its attributes say.
fn symbols(d: &Drawing) -> Vec<(DVec2, String)> {
    let said = |e: &algo_core::drawing::Entity| {
        let Shape::Insert(i) = &e.shape else { return None };
        Some((i.at, i.values.iter().map(|v| format!("{}={}", v.0, v.1)).collect::<Vec<_>>().join(" ")))
    };
    d.entities.iter().filter_map(said).collect()
}

#[test]
fn titles_are_numbered_and_filled_in() {
    let d = eval("title_symbol", json!({ "titles": ["PLAN", "SECTION"], "points": [[0.0, 0.0, 0.0], [0.0, 90.0, 0.0]], "sheets": ["A-1"], "scales": ["1:50", "NTS"] })).unwrap();
    assert_eq!(
        symbols(&d),
        [(DVec2::ZERO, "NUMBER=1 SHEET=A-1 TITLE=PLAN SCALE=SCALE 1:50".into()), (DVec2::new(0.0, 90.0), "NUMBER=2 SHEET=A-1 TITLE=SECTION SCALE=NTS".into())]
    );
    let err = eval("title_symbol", json!({ "titles": ["PLAN", "SECTION"] })).unwrap_err();
    assert!(err.contains("0 points for 2 symbol(s)"), "{err}");
    let err = eval("title_symbol", json!({ "titles": ["PLAN"], "numbers": ["1", "2"] })).unwrap_err();
    assert!(err.contains("2 items in `numbers` for 1 symbol(s)"), "{err}");
}

#[test]
fn a_mark_takes_as_many_elevations_as_it_is_told() {
    let marks = json!({ "points": [[0.0, 0.0, 0.0], [900.0, 0.0, 0.0]], "elevations_per_mark": [2, 1], "angles_deg": [90.0, 270.0, 0.0], "sheets": ["A-1", "A-1", "A-2"] });
    let d = eval("elevation_symbol", marks).unwrap();
    assert_eq!(symbols(&d), [(DVec2::ZERO, "NUMBER=1 SHEET=A-1 NUMBER2=2 SHEET2=A-1".into()), (DVec2::new(900.0, 0.0), "NUMBER=3 SHEET=A-2".into())]);
    for (inputs, says) in [
        (json!({ "elevations_per_mark": [0] }), "must be 1 or more"),
        (json!({ "elevations_per_mark": [2, 1], "points": [[0.0, 0.0, 0.0]] }), "1 points for 2 symbol(s)"),
        (json!({ "angles_deg": [0.0, 90.0] }), "2 items in `angles_deg` for 1 symbol(s)"),
        (json!({ "circle_mm": 1.0 }), "from 2 to 200"),
    ] {
        let err = eval("elevation_symbol", inputs).unwrap_err();
        assert!(err.contains(says), "{err}");
    }
}

#[test]
fn section_marks_need_both_ends() {
    let d = eval("section_symbol", json!({ "from": [[0.0, 0.0, 0.0]], "to": [[0.0, 9000.0, 0.0]], "direction": [1.0, 0.0, 0.0], "numbers": ["A"] })).unwrap();
    assert_eq!(symbols(&d), [(DVec2::ZERO, "NUMBER=A".into()), (DVec2::new(0.0, 9000.0), "NUMBER=A".into())]);
    let err = eval("section_symbol", json!({ "from": [[0.0, 0.0, 0.0]], "to": [[0.0, 9.0, 0.0], [1.0, 0.0, 0.0]] })).unwrap_err();
    assert!(err.contains("every line needs both"), "{err}");
}
