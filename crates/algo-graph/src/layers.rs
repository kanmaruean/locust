//! The node that gives a drawing an office's own layers. The work is done by `algo_core::drawing`.

use std::collections::BTreeMap;

use algo_core::drawing::{Layer, Linetype, Relayer};
use algo_core::{CoreError, DataTree, Value, ValueType};
use serde_json::json;

use crate::drawing::{bad, flag, number, texts};
use crate::finish::per_branch_with;
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

/// `CONDUIT=E-CONDUIT-LOW` as the layer and the one it goes onto.
fn move_of(line: &str) -> Result<(String, String), CoreError> {
    match line.split_once('=').map(|(from, to)| (from.trim(), to.trim())) {
        Some((from, to)) if !from.is_empty() && !to.is_empty() => Ok((from.into(), to.into())),
        _ => Err(bad(format!("a line of `move` is `LAYER=NEW LAYER`, such as `VISIBLE=A-EQUIPMENT`; got '{line}'"))),
    }
}

/// `E-CONDUIT-LOW: colour 1, 0.05 mm`
fn described(l: &Layer) -> String {
    let dashes = if l.linetype == Linetype::Continuous { String::new() } else { format!(", {}", l.linetype.name()) };
    format!("{}: colour {}, {:.2} mm{dashes}", l.name, l.color, f64::from(l.lineweight) / 100.0)
}

pub(crate) struct DrawingLayersNode;
impl NodeOp for DrawingLayersNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_layers".into(),
            category: "drawing".into(),
            description: "Give a drawing your office's own layers. Wire the `drawing` of `import_dxf`, reading any DXF of the office, to `like`: layers with the same name get its colour, line type and thickness. `move` puts Locust's layers onto them (`VISIBLE=A-EQUIPMENT`). Blocks and the sheets of `drawing_layout` are changed too, so one node at the end does a whole set; external references keep the layers of their file.".into(),
            inputs: vec![
                port("drawing", ValueType::Drawing, ParamAccess::Item, None, "The drawing or set of sheets"),
                optional_port("like", ValueType::Drawing, ParamAccess::Item, "A drawing with the layers to use: `drawing` of `import_dxf`. What is drawn on it doesn't matter"),
                optional_port("move", ValueType::Text, ParamAccess::List, "One line per layer: `LAYER=NEW LAYER`. `*` in the first stands for any letters (`AV-*=E-DEVICES`), and the first line that fits counts. With `like`, the new layer must be one of its layers or of the drawing's"),
                optional_port("lineweight_mm", ValueType::Number, ParamAccess::Item, "Line thickness on paper of every layer that `like` doesn't have, 0 to 2.11 mm (many offices use 0.05 for all). Unwired: they keep theirs"),
                port("keep_look", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "What looked different before keeps its colour, line type and thickness as its own, such as 0.25 mm conduits on a layer of 0.05 mm, or red devices on a blue layer"),
                port("add_all", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Add the layers of `like` that nothing lies on too: whoever opens the DXF then has the office's whole set to draw on, and sheets can freeze any of them"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "The drawing on its new layers"),
                out_port("layers", ValueType::Text, "Its layers now, each with colour, thickness and line type, those of blocks and sheets included"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let optional = ["like", "move", "lineweight_mm"];
        per_branch_with(inputs, &["drawing", "keep_look", "add_all"], &optional, &["drawing", "layers"], |b, optional| {
            let like = match optional[0] {
                [] => Vec::new(),
                d => single_item(d, "like")?.as_drawing()?.layer_table(),
            };
            let lines = texts(optional[1])?;
            let lines = lines.iter().flat_map(|t| t.lines()).filter(|t| !t.trim().is_empty());
            let lineweight = match optional[2] {
                [] => None,
                w => match number(w, "lineweight_mm")? {
                    mm if (0.0..=2.11).contains(&mm) => Some((mm * 100.0).round() as u16),
                    mm => return Err(bad(format!("lineweight_mm must be from 0 to 2.11, got {mm}"))),
                },
            };
            let by = Relayer {
                like: &like,
                moves: lines.map(move_of).collect::<Result<_, _>>()?,
                lineweight,
                keep_look: flag(b[1], "keep_look")?,
                add_all: flag(b[2], "add_all")?,
            };
            let drawing = single_item(b[0], "drawing")?.as_drawing()?.relayered(&by)?;
            let layers = drawing.layer_table().iter().map(|l| Value::Text(described(l))).collect();
            Ok(vec![vec![Value::Drawing(drawing)], layers])
        })
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use crate::{GraphDoc, default_registry, evaluate};

    fn run(inputs: serde_json::Value) -> Result<Vec<String>, String> {
        let office = "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n0\nLAYER\n2\nE-LOW\n70\n0\n62\n1\n6\nCONTINUOUS\n370\n5\n0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n0\nLINE\n8\nE-LOW\n10\n0\n20\n0\n11\n1\n21\n0\n0\nENDSEC\n0\nEOF\n";
        let doc: GraphDoc = serde_json::from_value(json!({
            "version": "0.1",
            "nodes": [
                { "id": "office", "op": "import_dxf", "inputs": { "file": office } },
                { "id": "line", "op": "line", "inputs": { "start": [0.0, 0.0, 0.0], "end": [100.0, 0.0, 0.0] } },
                { "id": "conduit", "op": "drawing_curves", "inputs": { "layer": "CONDUIT", "color": 5, "lineweight_mm": 0.25 } },
                { "id": "layers", "op": "drawing_layers", "inputs": inputs }
            ],
            "wires": [
                { "from": "line.curve", "to": "conduit.curves" }, { "from": "conduit.drawing", "to": "layers.drawing" },
                { "from": "office.drawing", "to": "layers.like" }
            ],
            "outputs": ["layers.layers"]
        })).unwrap();
        let out = evaluate(&doc, &default_registry()).map_err(|e| e.to_string())?;
        Ok(out.outputs[0].1.iter_items().map(|v| v.as_text().unwrap().to_string()).collect())
    }

    #[test]
    fn a_drawing_is_put_on_the_layers_of_a_dxf() {
        assert_eq!(run(json!({ "move": ["conduit = E-LOW"] })).unwrap(), ["E-LOW: colour 1, 0.05 mm"]);
        assert_eq!(run(json!({ "lineweight_mm": 0.09 })).unwrap(), ["CONDUIT: colour 5, 0.09 mm"]);
        assert!(run(json!({ "move": ["CONDUIT=E-LOV"] })).unwrap_err().contains("no layer 'E-LOV' in `like`; it has"));
        assert!(run(json!({ "move": ["CONDUIT"] })).unwrap_err().contains("`LAYER=NEW LAYER`"));
        assert!(run(json!({ "lineweight_mm": 5.0 })).unwrap_err().contains("0 to 2.11"));
    }
}
