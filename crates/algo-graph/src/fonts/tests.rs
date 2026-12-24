use std::collections::BTreeMap;

use algo_core::Drawing;
use algo_core::drawing::{Font, write_dxf};
use serde_json::{Value as Json, json};

use crate::{GraphDoc, default_registry, evaluate};

/// The drawing at the end of a chain of nodes, each wired to the next one's `drawing`.
fn chain(nodes: &[(&str, Json)]) -> Result<Drawing, String> {
    let ids: Vec<String> = (0..nodes.len()).map(|i| format!("n{i}")).collect();
    let all: Vec<Json> = nodes.iter().zip(&ids).map(|((op, inputs), id)| json!({ "id": id, "op": op, "inputs": inputs })).collect();
    let wires: Vec<Json> = (1..nodes.len())
        .map(|i| json!({ "from": format!("n{}.drawing", i - 1), "to": format!("n{i}.drawing") }))
        .collect();
    let last = nodes.len() - 1;
    let doc = json!({ "version": "0.1", "nodes": all, "wires": wires, "outputs": [format!("n{last}.drawing")] });
    let doc: GraphDoc = serde_json::from_value(doc).unwrap();
    evaluate(&doc, &default_registry()).map(|out| out.collect_drawing().unwrap()).map_err(|e| e.to_string())
}

/// The text style of every text of the DXF by what it says, blocks included.
fn styles(d: &Drawing) -> BTreeMap<String, String> {
    let mut out = Vec::new();
    write_dxf(d, &mut out).unwrap();
    let text = String::from_utf8(out).unwrap();
    let lines: Vec<&str> = text.lines().map(str::trim).collect();
    let mut all: BTreeMap<String, String> = BTreeMap::new();
    let mut now: (&str, &str, &str) = ("", "", "Standard");
    for pair in lines.as_chunks::<2>().0 {
        match pair[0] {
            "0" => {
                if ["TEXT", "MTEXT", "ATTRIB"].contains(&now.0) {
                    all.insert(now.1.into(), now.2.into());
                }
                now = (pair[1], "", "Standard");
            }
            "1" => now.1 = pair[1],
            "7" => now.2 = pair[1],
            _ => {}
        }
    }
    all
}

fn style<'a>(all: &'a BTreeMap<String, String>, text: &str) -> &'a str {
    all.get(text).unwrap_or_else(|| panic!("no text {text}: {all:?}"))
}

#[test]
fn a_column_has_one_font_for_its_headings_and_one_for_the_rest() {
    let block = json!({
        "font": "Arial", "heading_font": "Arial Narrow Bold", "project": "HALL", "notes": ["Check on site."], "status": "DRAFT",
        "revisions": ["A | 2026-03-02 | FIRST | KM"], "sections": ["project", "notes", "revisions", "status", "PHASE: 2"]
    });
    let all = styles(&chain(&[("title_block_side", block)]).unwrap());
    for heading in ["PROJECT", "GENERAL NOTES", "DESCRIPTION", "PHASE"] {
        assert_eq!(style(&all, heading), "ARIAL-NARROW-BOLD", "{heading}");
    }
    for (text, wanted) in [("HALL", "ARIAL-BOLD"), ("Check on site.", "ARIAL"), ("FIRST", "ARIAL"), ("DRAFT", "ARIAL-BOLD"), ("2", "ARIAL")] {
        assert_eq!(style(&all, text), wanted, "{text}");
    }
}

#[test]
fn every_node_that_writes_takes_a_font() {
    let line = json!({ "start": [0.0, 0.0, 0.0], "end": [900.0, 0.0, 0.0] });
    let doc = |op: &str, more: Json| {
        let mut inputs = json!({ "font": "Arial Narrow" });
        inputs.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
        let doc = json!({
            "version": "0.1",
            "nodes": [
                { "id": "l", "op": "line", "inputs": line }, { "id": "d", "op": "drawing_curves", "inputs": {} },
                { "id": "x", "op": op, "inputs": inputs }
            ],
            "wires": [{ "from": "l.curve", "to": "d.curves" }, { "from": "d.drawing", "to": "x.drawing" }],
            "outputs": ["x.drawing"]
        });
        let doc: GraphDoc = serde_json::from_value(doc).unwrap();
        styles(&evaluate(&doc, &default_registry()).unwrap_or_else(|e| panic!("{op}: {e}")).collect_drawing().unwrap())
    };
    let at = json!([0.0, 0.0, 0.0]);
    let written = [
        (doc("drawing_dimensions", json!({})), "900"),
        (doc("drawing_angle_dimensions", json!({ "vertex": at, "from": [9.0, 0.0, 0.0], "to": [0.0, 9.0, 0.0] })), "90%%d"),
        (doc("drawing_notes", json!({ "points": at, "texts": ["PLAIN"] })), "PLAIN"),
        (doc("drawing_notes", json!({ "points": at, "texts": ["BENT"], "elbow_angle_deg": 90.0 })), "BENT"),
        (doc("drawing_notes", json!({ "points": at, "texts": ["ROOM"], "arrow": false })), "ROOM"),
        (doc("title_symbol", json!({ "titles": ["PLAN"] })), "PLAN"),
        (doc("elevation_symbol", json!({ "points": at, "numbers": ["E1"] })), "E1"),
        (doc("section_symbol", json!({ "from": at, "to": [900.0, 0.0, 0.0], "numbers": ["S1"] })), "S1"),
    ];
    for (all, text) in written {
        assert_eq!(style(&all, text), "ARIAL-NARROW", "{text}");
    }
    let table = chain(&[("drawing_table", json!({ "rows": ["A | B"], "headings": ["ONE", "TWO"], "font": "romans", "heading_font": "Tahoma Bold" }))]).unwrap();
    assert_eq!((style(&styles(&table), "A"), style(&styles(&table), "ONE")), ("ROMANS", "TAHOMA-BOLD"));
}

#[test]
fn a_font_for_the_whole_set_leaves_what_has_one() {
    let block = json!({ "heading_font": "Arial Narrow Bold", "project": "HALL", "title": "PLAN" });
    let nodes = [
        ("title_block_side", block),
        ("drawing_layout", json!({ "name": "S1" })),
        ("drawing_font", json!({ "font": "Browallia New" })),
    ];
    let d = chain(&nodes).unwrap();
    let all = styles(&d);
    assert_eq!((style(&all, "HALL"), style(&all, "PROJECT")), ("BROWALLIA-NEW-BOLD", "ARIAL-NARROW-BOLD"));
    assert!(d.layouts[0].sheet.layers.iter().all(|l| l.letters.font.map(Font::name) == Some("Browallia New")));
    let err = chain(&[("title_block_side", json!({})), ("drawing_font", json!({ "font": " " }))]).unwrap_err();
    assert!(err.contains("leave this node out to keep Arial"), "{err}");
    let err = chain(&[("title_block_side", json!({ "font": "Arial, Helvetica" }))]).unwrap_err();
    assert!(err.contains("give a family as Windows calls it"), "{err}");
}
