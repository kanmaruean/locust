use std::collections::BTreeMap;

use algo_core::Drawing;
use algo_core::drawing::{Font, Ink, Shape, write_dxf};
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

/// What each text of the DXF says with its height in paper millimetres, exactly as they are written.
fn heights(d: &Drawing) -> BTreeMap<String, f64> {
    let mut out = Vec::new();
    write_dxf(&Drawing { plot_scale: 1.0, ..d.clone() }, &mut out).unwrap();
    let text = String::from_utf8(out).unwrap();
    let lines: Vec<&str> = text.lines().map(str::trim).collect();
    let mut all = BTreeMap::new();
    let mut now = ("", "", 0.0);
    for pair in lines.as_chunks::<2>().0 {
        match pair[0] {
            "0" => {
                if ["TEXT", "MTEXT", "ATTRIB"].contains(&now.0) {
                    all.insert(now.1.to_string(), now.2);
                }
                now = (pair[1], "", 0.0);
            }
            "1" => now.1 = pair[1],
            "40" => now.2 = pair[1].parse().unwrap(),
            _ => {}
        }
    }
    all
}

fn check_heights(d: &Drawing, wanted: &[(&str, f64)]) {
    let all = heights(d);
    for (text, height) in wanted {
        assert_eq!(all.get(*text), Some(height), "{text}: {all:?}");
    }
}

#[test]
fn every_height_given_is_the_height_written() {
    let title = json!({
        "titles": ["HALL"], "scales": ["SCALE 1:50"], "numbers": ["12"], "sheets": ["AV 05"], "text_height_mm": 3.0, "scale_height_mm": 2.0,
        "number_height_mm": 3.0, "sheet_height_mm": 2.043, "circle_mm": 12.0
    });
    check_heights(&chain(&[("title_symbol", title)]).unwrap(), &[("HALL", 3.0), ("SCALE 1:50", 2.0), ("12", 3.0), ("AV 05", 2.043)]);
    // Bigger than what the circle would take by itself.
    let mark = json!({ "points": [[0, 0, 0]], "numbers": ["104"], "sheets": ["AV-105"], "number_height_mm": 2.5, "sheet_height_mm": 2.0 });
    check_heights(&chain(&[("elevation_symbol", mark)]).unwrap(), &[("104", 2.5), ("AV-105", 2.0)]);

    let block = json!({
        "project": "HALL", "client": "NORTH STUDIO", "number": "AV 05", "sheet": "3 / 12", "notes": ["Check on site."],
        "revisions": ["A | 2026-03-02 | FIRST | KM"], "sections": ["project", "client", "number", "notes", "revisions", "PHASE=2", "ZONE=B"],
        "text_heights": ["labels: 1.835", "headings: 2.002", "project: 1.986", "number: 2.043", "notes: 1.511", "revisions: 1.499",
            "revision_headings: 1.6", "fields: 1.7", "zone: 1.9"]
    });
    let column = chain(&[("title_block_side", block)]).unwrap();
    check_heights(&column, &[
        ("PROJECT", 1.835), ("DRAWING NO.", 1.835), ("GENERAL NOTES", 2.002), ("HALL", 1.986), ("AV 05", 2.043), ("NORTH STUDIO", 3.0),
        ("Check on site.", 1.511), ("FIRST", 1.499), ("DESCRIPTION", 1.6), ("2", 1.7), ("B", 1.9),
    ]);

    let table = json!({
        "title": "RACK", "headings": ["NO", "ITEM"], "rows": ["1 | AMPLIFIER"], "separator": "|", "width_mm": 60.0, "text_height_mm": 1.986,
        "heading_height_mm": 1.835, "title_height_mm": 2.043
    });
    check_heights(&chain(&[("drawing_table", table)]).unwrap(), &[("RACK", 2.043), ("ITEM", 1.835), ("AMPLIFIER", 1.986)]);
}

#[test]
fn notes_can_have_narrow_letters() {
    let widths = |more: Json| {
        let mut note = json!({ "points": [[0, 0, 0]], "texts": ["JUNCTION BOX"], "letter_width": 0.85 });
        note.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
        let d = chain(&[("title_symbol", json!({ "titles": ["HALL"] })), ("drawing_notes", note)])?;
        Ok::<_, String>(d.entities.iter().filter_map(|e| e.letters).map(|l| (l.font.is_some(), l.width)).collect::<Vec<_>>())
    };
    assert_eq!(widths(json!({ "arrow": false })).unwrap(), [(false, 0.85)]);
    assert_eq!(widths(json!({})).unwrap(), [(false, 0.85)]);
    assert_eq!(widths(json!({ "elbow_angle_deg": 90.0, "font": "Tahoma" })).unwrap(), [(true, 0.85)]);
    assert!(widths(json!({ "letter_width": 3.0 })).unwrap_err().contains("letter_width is 1 for the usual letters"));
}

#[test]
fn notes_can_have_a_colour() {
    let inks = |more: Json| {
        let mut note = json!({ "points": [[0, 0, 0]], "texts": ["AV RACK"], "color": 1 });
        note.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
        let d = chain(&[("title_symbol", json!({ "titles": ["HALL"] })), ("drawing_notes", note)])?;
        Ok::<_, String>(d.entities[1..].iter().map(|e| e.ink).collect::<Vec<_>>())
    };
    for how in [json!({ "arrow": false }), json!({}), json!({ "elbow_angle_deg": 90.0 })] {
        assert_eq!(inks(how).unwrap(), [Ink::Index(1)]);
    }
    assert_eq!(inks(json!({ "color": 0 })).unwrap(), [Ink::ByLayer]);
    assert!(inks(json!({ "color": 300 })).unwrap_err().contains("color must be from 1 to 255"));
}

#[test]
fn circles_of_marks_can_be_thicker_than_the_other_lines() {
    let lines = |op: &str, more: Json| {
        let mut mark = json!({ "points": [[0, 0, 0]], "numbers": ["1"], "sheets": ["A-2"] });
        mark.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
        let d = chain(&[(op, mark)])?;
        let Shape::Insert(i) = &d.entities[0].shape else { panic!("no block") };
        let of = |circle: bool| i.block.drawing.entities.iter().filter(move |e| matches!(e.shape, Shape::Circle { .. }) == circle).map(|e| e.pen.lineweight);
        assert!(of(false).all(|w| w.is_none()));
        Ok::<_, String>((of(true).collect::<Vec<_>>(), i.block.name.clone()))
    };
    let (thin, usual) = lines("elevation_symbol", json!({})).unwrap();
    let (thick, name) = lines("elevation_symbol", json!({ "circle_lineweight_mm": 0.25 })).unwrap();
    assert_eq!((thin, thick), (vec![None], vec![Some(25)]));
    // Two that look different can't share a block.
    assert_ne!(usual, name);
    assert_eq!(lines("title_symbol", json!({ "titles": ["HALL"], "circle_lineweight_mm": 0.35 })).unwrap().0, [Some(35)]);
    assert!(lines("elevation_symbol", json!({ "circle_lineweight_mm": 5.0 })).unwrap_err().contains("from 0.01 to 2.11"));
}

/// The ports of an office's schematic: 0.39 mm on A3, read by zooming in.
#[test]
fn text_far_too_small_for_paper_is_written_as_asked() {
    let note = |more: Json| {
        let mut note = json!({ "points": [[0, 0, 0]], "texts": ["USB-C"], "arrow": false, "text_height_mm": 0.392 });
        note.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
        chain(&[("title_symbol", json!({ "titles": ["HALL"] })), ("drawing_notes", note)])
    };
    check_heights(&note(json!({})).unwrap(), &[("USB-C", 0.392)]);
    let leader = note(json!({ "arrow": true, "arrow_mm": 0.3, "gap_mm": 0.1 })).unwrap();
    check_heights(&leader, &[("USB-C", 0.392)]);
    let table = json!({ "rows": ["01 | HDMI"], "separator": "|", "width_mm": 10.0, "text_height_mm": 0.392 });
    check_heights(&chain(&[("drawing_table", table)]).unwrap(), &[("HDMI", 0.392)]);
    // 2.5 mm typed in metres.
    let e = note(json!({ "text_height_mm": 0.0025 })).err().unwrap();
    assert!(e.contains("text_height_mm must be from 0.1 to 100, got 0.0025"), "{e}");
}

#[test]
fn text_only_shrinks_where_it_may() {
    let table = |shrink: bool| {
        json!({
            "headings": ["ITEM"], "rows": ["LOUDSPEAKERS"], "separator": "|", "column_widths_mm": [27.0], "text_height_mm": 2.5, "shrink_to_fit": shrink
        })
    };
    let small = heights(&chain(&[("drawing_table", table(true))]).unwrap())["LOUDSPEAKERS"];
    assert!(small < 2.5, "{small}");
    let e = chain(&[("drawing_table", table(false))]).err().unwrap();
    assert!(e.contains("LOUDSPEAKERS") && e.contains("written 2.5 mm high") && e.contains("smaller height"), "{e}");

    let block = |more: Json| {
        let mut block = json!({ "sections": ["title", "number"], "number": "AV-PLAN-LEVEL-02-105", "sheet": "", "revision": "" });
        block.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
        chain(&[("title_block_side", block)])
    };
    let small = heights(&block(json!({})).unwrap())["AV-PLAN-LEVEL-02-105"];
    assert!(small < 5.0, "{small}");
    for more in [json!({ "shrink_to_fit": false }), json!({ "text_heights": ["number: 5"] })] {
        let e = block(more).err().unwrap();
        assert!(e.contains("AV-PLAN-LEVEL-02-105") && e.contains("written 5 mm high"), "{e}");
    }
    for (heights, wanted) in [("nubmer: 3", "no text named `nubmer`"), ("number: big", "needs a number of millimetres"), ("number: 50", "from 0.1 to 20 mm")] {
        let e = block(json!({ "text_heights": [heights] })).err().unwrap();
        assert!(e.contains(wanted), "{e}");
    }
}
