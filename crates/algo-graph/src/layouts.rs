//! Nodes for sets of sheets: drawings made for different scales in one model, and sheets of paper
//! that show it through viewports. The work is done by `algo_core::drawing`.

use std::collections::BTreeMap;

use algo_core::drawing::{Layout, Viewport, model_space};
use algo_core::{CoreError, DataTree, Drawing, Value, ValueType};
use glam::DVec2;
use serde_json::json;

use crate::drawing::{bad, flag, number, paper_named, texts};
use crate::finish::{per_branch_with, points};
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

fn numbers(values: &[Value]) -> Result<Vec<f64>, CoreError> {
    values.iter().map(Value::as_number).collect()
}

/// The item for the `i`th of something; shorter lists repeat their last value.
fn nth<T: Copy>(list: &[T], i: usize) -> Option<T> {
    list.get(i).or(list.last()).copied()
}

pub(crate) struct DrawingModelNode;
impl NodeOp for DrawingModelNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_model".into(),
            category: "drawing".into(),
            description: "Put drawings made for different scales in one model, for the sheets of `drawing_layout` to look at: a plan for 1:200 beside its details for 1:50. Each keeps its own `plot_scale`, so its text, dimensions and hatching have their size on paper in a viewport of that scale. They stand side by side, far enough apart that a viewport on one doesn't show the next, with everything at real size. Dimension and note each drawing before it goes in: here they no longer lie at the model's coordinates.".into(),
            inputs: vec![
                port("drawings", ValueType::Drawing, ParamAccess::List, None, "The drawings, in order (use `merge_lists` to join several wires)"),
                optional_port("plot_scales", ValueType::Number, ParamAccess::List, "The scale each is made for: 200 for 1:200, one per drawing (the last repeats); 0 keeps the drawing's own. Unwired, all keep their own, and one that has none takes the scale of the first viewport of the first sheet"),
                port("apart", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Set the drawings side by side, the first where it is; off leaves all where they are, for drawings that belong on top of each other"),
                port("gap", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Space between drawings in mm at real size; 0 picks 420 mm on paper at the bigger of their scales"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "One drawing with all of them in its model"),
                out_port("centers", ValueType::Point, "The middle of each drawing there, in the order of the list: wire them to `drawing_layout`'s `look_at`"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch_with(inputs, &["drawings", "apart", "gap"], &["plot_scales"], &["drawing", "centers"], |b, optional| {
            let drawings: Vec<&Drawing> = b[0].iter().map(Value::as_drawing).collect::<Result<_, _>>()?;
            if drawings.is_empty() {
                return Err(bad("nothing is wired to `drawings`, or its list is empty"));
            }
            let scales = numbers(optional[0])?;
            if scales.len() > drawings.len() {
                return Err(bad(format!("{} plot_scales for {} drawing(s); give one per drawing at most", scales.len(), drawings.len())));
            }
            if let Some(i) = drawings.iter().position(|d| d.entities.is_empty()) {
                return Err(bad(format!("drawing {} of `drawings` is empty: there is nothing of it to put in the model", i + 1)));
            }
            let parts: Vec<_> = drawings.iter().enumerate().map(|(i, d)| (*d, nth(&scales, i).filter(|s| *s != 0.0))).collect();
            let gap = number(b[2], "gap")?;
            let (model, centers) = model_space(&parts, flag(b[1], "apart")?.then_some(gap))?;
            let centers = centers.into_iter().map(|p| Value::Point(p.extend(0.0))).collect();
            Ok(vec![vec![Value::Drawing(model)], centers])
        })
    }
}

/// How far a viewport of no given size stays from the paper's edge, in millimetres.
const MARGIN: f64 = 10.0;

pub(crate) struct DrawingLayoutNode;
impl NodeOp for DrawingLayoutNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_layout".into(),
            category: "drawing".into(),
            description: "Add a sheet of paper to a drawing: a layout tab in CAD programs, with viewports that look at the drawing's model, each at its own scale and with layers of its own hidden. One plan can so be shown at 1:200, its details at 1:50 and the whole again as a small key plan at 1:1000 without most layers, all from one model. Chain this node for more sheets. A `title_block` comes with a border; everything else on the paper itself comes in at `sheet`, in paper millimetres. DXF holds every sheet; a PDF has a page for each sheet, to print; PNG, SVG and the preview show the sheets instead of the model (`--sheet NAME` picks one). For one framed sheet without viewports `drawing_sheet` is enough.".into(),
            inputs: vec![
                port("drawing", ValueType::Drawing, ParamAccess::Item, None, "The model: a view, a section, or several from `drawing_model`; with the sheets it already has"),
                port("name", ValueType::Text, ParamAccess::Item, Some(json!("")), "The sheet's name, on its tab, different for every sheet: its drawing number, for one. Empty gives `Sheet 1`, `Sheet 2`, ..."),
                port("paper", ValueType::Text, ParamAccess::Item, Some(json!("A3")), "`A0` to `A4`, lying (add ` portrait` to stand it up), or `WIDTHxHEIGHT` in mm"),
                optional_port("corners", ValueType::Point, ParamAccess::List, "Lower left corner of each viewport, in mm from the paper's lower left corner (z is ignored). Unwired: a sheet without viewports, such as a cover"),
                port("widths_mm", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "Width of each viewport on paper (the last repeats); 0 reaches to 10 mm from the paper's right edge"),
                port("heights_mm", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "Height of each viewport on paper (the last repeats); 0 reaches to 10 mm from the paper's top edge"),
                optional_port("look_at", ValueType::Point, ParamAccess::List, "The point of the drawing in the middle of each viewport (the last repeats), such as a center from `drawing_model`. Unwired: the middle of all the viewport shows"),
                port("scales", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "Scale of each viewport: 200 for 1:200, 0.5 for 2:1 (the last repeats); 0 picks the first usual scale at which all it shows fits"),
                port("turns_deg", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "How far the drawing is turned in each viewport, counterclockwise (the last repeats)"),
                port("frozen_layers", ValueType::Text, ParamAccess::List, Some(json!("")), "Layers hidden in each viewport, one text per viewport with commas between names (the last repeats). `*` stands for any letters: `*-TEXT, DIMENSIONS`, or `PLAN|*` for all of the external reference PLAN. Hiding the layer a block is put on hides the whole block"),
                port("borders", ValueType::Bool, ParamAccess::List, Some(json!(false)), "Plot the edge of each viewport (the last repeats)"),
                optional_port("border_layers", ValueType::Text, ParamAccess::List, "The layer of the sheet the edge of each viewport lies on, as `dxf_sheet` gives them (the last repeats). Whether that layer is plotted then counts, not `borders`"),
                optional_port("title_block", ValueType::Drawing, ParamAccess::Item, "From a `title_block` node, or a drawing of your own in paper millimetres; goes in the lower right corner, with a border round the sheet as `drawing_sheet` draws it. A whole template from `title_block_side` brings its own border and goes corner to corner"),
                optional_port("sheet", ValueType::Drawing, ParamAccess::List, "What is on the paper: drawings in mm from its lower left corner, laid over each other. A framed `drawing_sheet` of the same `paper` works too. `<SCALE>`, `<PAPER>` and `<SHEET>` in their texts, and in the title block's, are filled in; with viewports of different scales the scale is `AS SHOWN`"),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with the sheet added; wire it to the next `drawing_layout`, or export it with `--out set.dxf`")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["drawing", "name", "paper", "widths_mm", "heights_mm", "scales", "turns_deg", "frozen_layers", "borders"];
        per_branch_with(inputs, &ports, &["corners", "look_at", "title_block", "sheet", "border_layers"], &["drawing"], |b, optional| {
            let mut drawing = single_item(b[0], "drawing")?.as_drawing()?.clone();
            let corners: Vec<DVec2> = points(optional[0])?.iter().map(|p| p.truncate()).collect();
            let look_at: Vec<DVec2> = points(optional[1])?.iter().map(|p| p.truncate()).collect();
            let (widths, heights) = (numbers(b[3])?, numbers(b[4])?);
            let (scales, turns) = (numbers(b[5])?, numbers(b[6])?);
            let frozen = texts(b[7])?;
            let edges = texts(optional[4])?;
            let borders: Vec<bool> = b[8].iter().map(Value::as_bool).collect::<Result<_, _>>()?;
            for (name, given) in [
                ("widths_mm", widths.len()),
                ("heights_mm", heights.len()),
                ("look_at", look_at.len()),
                ("scales", scales.len()),
                ("turns_deg", turns.len()),
                ("frozen_layers", frozen.len()),
                ("borders", borders.len()),
                ("border_layers", edges.len()),
            ] {
                if given > corners.len().max(1) {
                    return Err(bad(format!("{given} `{name}` for {} viewport(s): each viewport needs a corner in `corners`", corners.len())));
                }
            }
            let paper = paper_named(single_item(b[2], "paper")?.as_text()?)?;
            let mut name = single_item(b[1], "name")?.as_text()?.trim().to_string();
            if name.is_empty() {
                let taken = |n: &String| drawing.layouts.iter().any(|l| l.name.eq_ignore_ascii_case(n));
                name = (1..).map(|k| format!("Sheet {k}")).find(|n| !taken(n)).unwrap_or_default();
            }
            let sheet: Vec<&Drawing> = optional[3].iter().map(Value::as_drawing).collect::<Result<_, _>>()?;
            let mut viewports = Vec::new();
            for (i, &at) in corners.iter().enumerate() {
                let of = |list: &[f64]| nth(list, i).unwrap_or(0.0);
                let (width, height, scale) = (of(&widths), of(&heights), of(&scales));
                if !scale.is_finite() || scale < 0.0 {
                    return Err(bad(format!("viewport {} has a scale of {scale}; give 50 for 1:50, or 0 to fit", i + 1)));
                }
                let rest = paper.size - at - DVec2::splat(MARGIN);
                let size = DVec2::new(if width == 0.0 { rest.x } else { width }, if height == 0.0 { rest.y } else { height });
                if size.min_element().is_nan() || size.min_element() <= 0.0 {
                    return Err(bad(format!(
                        "viewport {} comes out {} x {} mm; its corner must lie on the paper ({} x {} mm for {}) and `widths_mm` and `heights_mm` be more than 0",
                        i + 1, size.x, size.y, paper.size.x, paper.size.y, paper.name
                    )));
                }
                let layers = frozen.get(i).or(frozen.last()).map_or("", String::as_str);
                let edge = edges.get(i).or(edges.last()).map(|l| l.trim()).filter(|l| !l.is_empty());
                let on = |name: &str| {
                    let found = sheet.iter().flat_map(|d| &d.layers).find(|l| l.name.eq_ignore_ascii_case(name));
                    found.ok_or_else(|| bad(format!("viewport {}: the drawing in `sheet` has no layer '{name}' for `border_layers`", i + 1)))
                };
                let edge = edge.map(on).transpose()?;
                let mut viewport = Viewport {
                    at,
                    size,
                    look_at: DVec2::ZERO,
                    scale,
                    turn: of(&turns).to_radians(),
                    frozen: layers.split(',').map(str::trim).filter(|l| !l.is_empty()).map(str::to_string).collect(),
                    border: edge.map_or(nth(&borders, i).unwrap_or(false), |l| l.plotted && !l.frozen && !l.off),
                    edge: edge.map(|l| l.name.clone()),
                };
                drawing.aim(&mut viewport, nth(&look_at, i));
                viewports.push(viewport);
            }
            let title_block = match optional[2] {
                [] => None,
                t => Some(single_item(t, "title_block")?.as_drawing()?),
            };
            drawing.add_layout(Layout::new(&name, paper, title_block, &sheet, viewports)?)?;
            Ok(vec![vec![Value::Drawing(drawing)]])
        })
    }
}

#[cfg(test)]
mod tests {
    use algo_core::drawing::{Shape, write_dxf};

    use super::*;
    use crate::{GraphDoc, default_registry, evaluate};

    /// Runs nodes on two plates, `big` for 1:20 and `small` for 1:5, joined by `both`.
    fn run(nodes: serde_json::Value, wires: serde_json::Value, outputs: serde_json::Value) -> Result<crate::EvalOutput, String> {
        let mut all = vec![
            json!({ "id": "outlines", "op": "rectangle", "inputs": { "center": [[0.0, 0.0, 0.0], [300.0, 40.0, 0.0]], "width": [1200.0, 100.0], "depth": [800.0, 60.0] } }),
            json!({ "id": "big_line", "op": "list_item", "inputs": { "index": 0 } }),
            json!({ "id": "small_line", "op": "list_item", "inputs": { "index": 1 } }),
            json!({ "id": "big", "op": "drawing_curves", "inputs": { "layer": "PLATE" } }),
            json!({ "id": "small", "op": "drawing_curves", "inputs": { "layer": "DETAIL" } }),
            json!({ "id": "both", "op": "merge_lists" }),
        ];
        all.extend(nodes.as_array().unwrap().iter().cloned());
        let mut joins = vec![
            json!({ "from": "outlines.curve", "to": "big_line.list" }), json!({ "from": "outlines.curve", "to": "small_line.list" }),
            json!({ "from": "big_line.item", "to": "big.curves" }), json!({ "from": "small_line.item", "to": "small.curves" }),
            json!({ "from": "big.drawing", "to": "both.a" }), json!({ "from": "small.drawing", "to": "both.b" }),
        ];
        joins.extend(wires.as_array().unwrap().iter().cloned());
        let doc: GraphDoc =
            serde_json::from_value(json!({ "version": "0.1", "nodes": all, "wires": joins, "outputs": outputs })).unwrap();
        evaluate(&doc, &default_registry()).map_err(|e| e.to_string())
    }

    fn model() -> serde_json::Value {
        json!({ "id": "model", "op": "drawing_model", "inputs": { "plot_scales": [20.0, 5.0] } })
    }

    fn layout(id: &str, inputs: serde_json::Value) -> serde_json::Value {
        json!({ "id": id, "op": "drawing_layout", "inputs": inputs })
    }

    /// A sheet of both plates, set up by `inputs`.
    fn one(inputs: serde_json::Value) -> Result<Drawing, String> {
        run(
            json!([model(), layout("sheet", inputs)]),
            json!([
                { "from": "both.list", "to": "model.drawings" }, { "from": "model.drawing", "to": "sheet.drawing" },
                { "from": "model.centers", "to": "sheet.look_at" }
            ]),
            json!(["sheet.drawing"]),
        )?
        .collect_drawing()
    }

    /// Lower and upper corners of each outline on a layer.
    fn corners(d: &Drawing, layer: &str) -> Vec<(DVec2, DVec2)> {
        let on = |e: &&algo_core::drawing::Entity| d.layers[e.layer].name == layer;
        let ends = |(points, _): (Vec<DVec2>, bool)| points.iter().fold((points[0], points[0]), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
        d.entities.iter().filter(on).flat_map(|e| e.shape.outlines(1e-6)).map(ends).collect()
    }

    #[test]
    fn two_scales_and_a_key_plan_share_a_sheet() {
        let inputs = json!({
            "name": "P-1", "corners": [[20.0, 100.0, 0.0], [120.0, 100.0, 0.0]], "widths_mm": [80.0], "heights_mm": [60.0, 50.0],
            "scales": [20.0, 5.0], "frozen_layers": ["", "PLATE"], "borders": true
        });
        let d = one(inputs).unwrap();
        assert_eq!((d.plot_scale, d.layouts.len(), d.layouts[0].name.as_str()), (20.0, 1, "P-1"));
        // Seen at 1:20 and 1:5 in the middle of their viewports.
        let view = d.sheet_view(0).unwrap();
        let near = |(lo, hi): (DVec2, DVec2), center: DVec2, size: DVec2| {
            assert!((0.5 * (lo + hi)).distance(center) < 1e-9 && (hi - lo).distance(size) < 1e-9, "{lo} {hi}");
        };
        let (plate, detail) = (corners(&view, "PLATE"), corners(&view, "DETAIL"));
        assert_eq!((plate.len(), detail.len()), (1, 1));
        near(plate[0], DVec2::new(60.0, 130.0), DVec2::new(60.0, 40.0));
        near(detail[0], DVec2::new(160.0, 125.0), DVec2::new(20.0, 12.0));
        assert_eq!(corners(&view, "VIEWPORT-BORDERS").len(), 2, "one value counts for all viewports");
        let mut file = Vec::new();
        write_dxf(&d, &mut file).unwrap();
        assert_eq!(String::from_utf8(file).unwrap().matches("\r\nVIEWPORT\r\n").count(), 3, "with the sheet's own");
    }

    #[test]
    fn a_viewport_left_alone_shows_everything() {
        let nodes = json!([layout("first", json!({ "corners": [10.0, 10.0, 0.0] })), layout("cover", json!({ "paper": "A4 portrait" }))]);
        let wires = json!([{ "from": "big.drawing", "to": "first.drawing" }, { "from": "first.drawing", "to": "cover.drawing" }]);
        let d = run(nodes, wires, json!(["cover.drawing"])).unwrap().collect_drawing().unwrap();
        let v = &d.layouts[0].viewports[0];
        // 1200 mm on 400 fits at 1:5, and the 800 on 277.
        assert_eq!((v.size, v.scale, v.look_at, d.plot_scale), (DVec2::new(400.0, 277.0), 5.0, DVec2::ZERO, 5.0));
        let names: Vec<_> = d.layouts.iter().map(|l| (l.name.as_str(), l.paper.size, l.viewports.len())).collect();
        assert_eq!(names, [("Sheet 1", DVec2::new(420.0, 297.0), 1), ("Sheet 2", DVec2::new(210.0, 297.0), 0)]);
    }

    #[test]
    fn the_paper_gets_a_title_block_and_drawings_of_its_own() {
        let nodes = json!([
            { "id": "block", "op": "title_block", "inputs": { "title": "Plates" } },
            { "id": "words", "op": "drawing_notes", "inputs": { "points": [[30.0, 20.0, 0.0]], "texts": ["SEE <SHEET> AT <SCALE>"], "arrow": false } },
            { "id": "mark", "op": "drawing_curves", "inputs": { "layer": "MARK" } },
            layout("sheet", json!({ "name": "P-7", "corners": [[30.0, 100.0, 0.0]], "widths_mm": 100.0, "heights_mm": 100.0, "scales": 20.0 }))
        ]);
        let wires = json!([
            { "from": "small_line.item", "to": "mark.curves" }, { "from": "mark.drawing", "to": "words.drawing" },
            { "from": "big.drawing", "to": "sheet.drawing" }, { "from": "block.title_block", "to": "sheet.title_block" },
            { "from": "words.drawing", "to": "sheet.sheet" }
        ]);
        let d = run(nodes, wires, json!(["sheet.drawing"])).unwrap().collect_drawing().unwrap();
        let said: Vec<&str> = d.layouts[0]
            .sheet
            .entities
            .iter()
            .filter_map(|e| if let Shape::Text { text, .. } | Shape::Leader { text, .. } = &e.shape { Some(text.as_str()) } else { None })
            .collect();
        for words in ["SEE P-7 AT 1:20", "Plates", "1:20", "A3"] {
            assert!(said.contains(&words), "{said:?}");
        }
    }

    #[test]
    fn outputs_with_sheets_join_and_those_without_do_as_before() {
        let sheet = |name: &str| json!({ "name": name, "corners": [[10.0, 10.0, 0.0]], "widths_mm": 100.0, "heights_mm": 100.0 });
        let nodes = json!([layout("a", sheet("A")), layout("b", sheet("B")), layout("c", sheet("C"))]);
        let wires = json!([
            { "from": "big.drawing", "to": "a.drawing" }, { "from": "a.drawing", "to": "b.drawing" }, { "from": "small.drawing", "to": "c.drawing" }
        ]);
        let of = |outputs| run(nodes.clone(), wires.clone(), outputs).unwrap().collect_drawing().unwrap();
        let d = of(json!(["a.drawing", "b.drawing", "c.drawing"]));
        assert_eq!(d.layouts.iter().map(|l| l.name.as_str()).collect::<Vec<_>>(), ["A", "B", "C"]);
        assert_eq!(d.entities.len(), 2, "the model A and B share is there once");
        let views = [1, 2].map(|i| d.sheet_view(i).unwrap());
        assert_eq!(views.each_ref().map(|v| (corners(v, "PLATE").len(), corners(v, "DETAIL").len())), [(1, 0), (0, 1)]);
        assert!(of(json!(["big.drawing", "small.drawing"])).layouts.is_empty());
    }

    #[test]
    fn a_model_keeps_drawings_apart_or_where_they_are() {
        let centers = |inputs| {
            let node = json!({ "id": "model", "op": "drawing_model", "inputs": inputs });
            let out = run(json!([node]), json!([{ "from": "both.list", "to": "model.drawings" }]), json!(["model.centers"])).unwrap();
            let points: Vec<_> = out.outputs[0].1.iter_items().map(|v| v.as_point().unwrap().truncate()).collect();
            points
        };
        assert_eq!(centers(json!({ "apart": false })), [DVec2::ZERO, DVec2::new(300.0, 40.0)]);
        // From the first's right edge at 600, 50 on, with bottoms level.
        assert_eq!(centers(json!({ "gap": 50.0 })), [DVec2::ZERO, DVec2::new(700.0, -370.0)]);
        assert_eq!(centers(json!({ "plot_scales": [20.0, 5.0] })), [DVec2::ZERO, DVec2::new(600.0 + 8400.0 + 50.0, -370.0)]);
    }

    #[test]
    fn bad_settings_are_explained() {
        let sheet = |more: serde_json::Value| {
            let mut inputs = json!({ "name": "1", "corners": [[10.0, 10.0, 0.0], [120.0, 10.0, 0.0]], "widths_mm": 100.0, "heights_mm": 100.0 });
            inputs.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
            one(inputs).unwrap_err()
        };
        for (inputs, says) in [
            (json!({ "frozen_layers": ["", "PLATE, LIGHTS"] }), "viewport 2 can't freeze 'LIGHTS': the drawing has no layer of that name. Its layers are DETAIL, PLATE"),
            (json!({ "widths_mm": 350.0 }), "viewport 2 reaches from 120, 10 to 470, 110 mm, off the 420 x 297 mm"),
            (json!({ "corners": [500.0, 10.0, 0.0], "widths_mm": 0.0, "scales": 0.0 }), "2 `look_at` for 1 viewport(s)"),
            (json!({ "scales": [5.0, 5.0, 5.0] }), "3 `scales` for 2 viewport(s)"),
            (json!({ "scales": -5.0 }), "or 0 to fit"),
            (json!({ "paper": "B7" }), "unknown paper"),
            (json!({ "name": "model" }), "drawing number"),
            (json!({ "corners": [[10.0, 10.0, 0.0], [415.0, 10.0, 0.0]], "widths_mm": 0.0 }), "its corner must lie on the paper"),
        ] {
            let err = sheet(inputs);
            assert!(err.contains(says), "{err}");
        }
        let twice = run(
            json!([layout("a", json!({ "name": "A" })), layout("b", json!({ "name": "a" }))]),
            json!([{ "from": "big.drawing", "to": "a.drawing" }, { "from": "a.drawing", "to": "b.drawing" }]),
            json!(["b.drawing"]),
        );
        assert!(twice.unwrap_err().contains("already a sheet called 'a'"));
        let model = |inputs| {
            let node = json!({ "id": "model", "op": "drawing_model", "inputs": inputs });
            run(json!([node]), json!([{ "from": "both.list", "to": "model.drawings" }]), json!(["model.drawing"])).unwrap_err()
        };
        assert!(model(json!({ "plot_scales": [1.0, 2.0, 3.0] })).contains("3 plot_scales for 2 drawing(s)"));
        assert!(model(json!({ "gap": -1.0 })).contains("zero or more"));
    }
}
