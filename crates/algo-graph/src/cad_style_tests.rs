//! Dimensions in a style of a made-up office's file.

use algo_core::Drawing;
use algo_core::drawing::{Along, CadStyle, DimStyle, Layer, LinearSpec, Linetype, Shape, Side, Sizes, write_dxf};
use glam::{DVec2, DVec3};
use serde_json::{Value as Json, json};

use crate::{GraphDoc, default_registry, evaluate};

/// A DXF file whose dimensions have the style `HERON 1-60`.
fn office() -> String {
    let values = [(40, 30.0), (41, 2.0), (42, 1.5), (44, 1.5), (140, 2.5), (147, 1.0), (73, 0.0), (74, 0.0), (77, 1.0), (174, 1.0), (271, 0.0)];
    let style = CadStyle { name: "HERON 1-60".into(), values: values.into(), post: "MM".into(), ..CadStyle::default() };
    let mut d = Drawing { plot_scale: 30.0, ..Drawing::default() };
    let on = d.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    d.push(on, Shape::Line(DVec2::ZERO, DVec2::X * 900.0));
    let points = vec![DVec3::ZERO, DVec3::X * 900.0];
    let style = DimStyle::from_cad(&style, false).unwrap();
    let (along, side, sizes) = (Along::Horizontal, Side::Above, Sizes::Chain);
    d.add_linear(&LinearSpec { points, along, side, sizes, offset: 10.0, at: None, texts: Vec::new(), style }).unwrap();
    let mut out = Vec::new();
    write_dxf(&d, &mut out).unwrap();
    String::from_utf8(out).unwrap()
}

fn run(op: &str, wired: bool, mut inputs: Json, extra: Json) -> Result<Drawing, String> {
    inputs.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
    let mut wires = vec![json!({ "from": "line.curve", "to": "plan.curves" }), json!({ "from": "plan.drawing", "to": "sheet.drawings" }), json!({ "from": "sheet.drawing", "to": "dim.drawing" })];
    if wired {
        wires.push(json!({ "from": "office.drawing", "to": "dim.style_from" }));
    }
    let doc = json!({
        "version": "0.1",
        "nodes": [
            { "id": "office", "op": "import_dxf", "inputs": { "file": office() } },
            { "id": "line", "op": "polygon", "inputs": { "radius": 1500.0, "sides": 64 } },
            { "id": "plan", "op": "drawing_curves", "inputs": { "layer": "WALLS" } },
            { "id": "sheet", "op": "drawing_sheet", "inputs": { "arrange": "overlay", "plot_scale": 60.0 } },
            { "id": "dim", "op": op, "inputs": inputs }
        ],
        "wires": wires,
        "outputs": ["dim.drawing"]
    });
    let doc: GraphDoc = serde_json::from_value(doc).unwrap();
    evaluate(&doc, &default_registry()).map(|o| o.collect_drawing().unwrap()).map_err(|e| e.to_string())
}

/// The text heights of a drawing in the model, by what they say.
fn heights(d: &Drawing) -> Vec<(String, f64)> {
    let flat = d.flat();
    let scale = flat.resolved_scale();
    let text = |s: &Shape, k: f64| if let Shape::Text { height, text, .. } = s { Some((text.clone(), (height * k * 1e6).round() / 1e6)) } else { None };
    flat.entities.iter().filter_map(|e| text(&e.shape, e.scale.unwrap_or(scale))).collect()
}

#[test]
fn dimensions_take_a_style_of_an_imported_file() {
    let ports = json!({ "points": [[-1500, 0, 0], [1500, 0, 0]], "style": "heron 1-60" });
    let d = run("drawing_dimensions", true, ports.clone(), json!({})).unwrap();
    assert_eq!(heights(&d), [("3000MM".to_string(), 75.0)]);
    let d = run("drawing_dimensions", true, ports.clone(), json!({ "style_scale": "plot" })).unwrap();
    assert_eq!(heights(&d), [("3000MM".to_string(), 150.0)]);
    let mut out = Vec::new();
    write_dxf(&d, &mut out).unwrap();
    assert!(String::from_utf8(out).unwrap().contains("HERON 1-60"));

    let corner = json!({ "vertex": [[0, 0, 0]], "from": [[1500, 0, 0]], "to": [[0, 1500, 0]], "style": "HERON 1-60" });
    assert_eq!(heights(&run("drawing_angle_dimensions", true, corner, json!({})).unwrap()), [("90°".to_string(), 75.0)]);

    for (wired, extra, says) in [
        (true, json!({ "style": "HERON" }), "it has `Standard`, `HERON 1-60`"),
        (true, json!({ "style": "" }), "`style` must name"),
        (false, json!({}), "wire the `drawing` of `import_dxf` to `style_from`"),
        (true, json!({ "ends": "tick" }), "decides about ends"),
        (true, json!({ "text_height_mm": 3.0 }), "leave `ends`"),
        (true, json!({ "font": "Arial" }), "leave `ends`"),
        (true, json!({ "style_scale": "paper" }), "use own, plot"),
    ] {
        let e = run("drawing_dimensions", wired, ports.clone(), extra).err().unwrap();
        assert!(e.contains(says), "{says}: {e}");
    }
}

#[test]
fn the_example_is_drawn_in_the_offices_style() {
    let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/");
    let read = |name: &str| std::fs::read_to_string(format!("{folder}{name}")).unwrap();
    let mut doc: Json = serde_json::from_str(&read("drawing_office_style.json")).unwrap();
    doc["nodes"][0]["inputs"] = json!({ "file": read("files/heron_office.dxf") });
    let doc: GraphDoc = serde_json::from_value(doc).unwrap();
    let d = evaluate(&doc, &default_registry()).unwrap().collect_drawing().unwrap();
    let all = heights(&d);
    for (text, height) in [("7400MM", 75.0), ("2025MM", 75.0), ("287.5MM", 75.0), ("165\" SCREEN", 60.0), ("FRONT WALL", 90.0)] {
        assert!(all.contains(&(text.to_string(), height)), "{text}: {all:?}");
    }
}
