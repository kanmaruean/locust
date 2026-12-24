//! Drawing nodes: sections and contours as curves, and 2D drawings (plans, elevations, sections)
//! on layers, for DXF, SVG and PDF export. The work is done by `algo_core::drawing`.

use std::collections::BTreeMap;

use algo_core::drawing::{
    Arrange, Fill, Layer, Linetype, Page, Paper, SectionSpec, Source, ViewFrame, ViewSpec, contour_curves, curves_drawing,
    section_curves, section_drawing, sheet, view_drawing,
};
use algo_core::{CoreError, DataTree, Drawing, Polyline, Value, ValueType, zip_longest};
use serde_json::json;

use crate::finish::{per_branch, per_branch_with};
use crate::lists::whole;
use crate::nodes::{require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, eval_generator_node, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const GEOMETRY: &str = "What to draw: B-Rep solids, meshes and curves, in one list (use `merge_lists` to join several wires)";
const TOLERANCE: &str = "Largest distance between a B-Rep's curved faces and the mesh used to find what hides what, and the finest detail on freeform faces, in mm; 0 picks 0.02% of each solid's size. Lines, arcs and ellipses are exact at any setting";
const PREFIX: &str = "Put before the layer names, one per item (the last repeats): `WALL` gives `WALL-CUT`, `WALL-VISIBLE`, ... so parts can be told apart in CAD";
const CREASE: &str = "Mesh edges are drawn where the surface turns by more than this: lower it to show gentler folds, or set 180 to draw only the outline of an organic mesh (`multipipe`, lattices, gyroids). B-Rep edges are always drawn, except where two faces run on smoothly";

pub(crate) fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

fn sources(values: &[Value], tolerance: f64) -> Result<Vec<Source>, CoreError> {
    if values.is_empty() {
        return Err(bad("nothing is wired to `geometry`, or its list is empty"));
    }
    values.iter().map(|v| Source::new(v, tolerance)).collect()
}

pub(crate) fn texts(values: &[Value]) -> Result<Vec<String>, CoreError> {
    values.iter().map(|v| v.as_text().map(str::to_string)).collect()
}

pub(crate) fn number(slice: &[Value], label: &str) -> Result<f64, CoreError> {
    single_item(slice, label)?.as_number()
}

pub(crate) fn flag(slice: &[Value], label: &str) -> Result<bool, CoreError> {
    single_item(slice, label)?.as_bool()
}

pub(crate) fn paper_named(name: &str) -> Result<Paper, CoreError> {
    Paper::from_name(name).ok_or_else(|| {
        bad(format!("unknown paper '{name}'; use A0, A1, A2, A3 or A4, with ` portrait` to stand it up, or WIDTHxHEIGHT in mm from 100 to 5000"))
    })
}

/// The view named by `view`, unless a direction is given.
fn frame(view: &[Value], direction: &[Value]) -> Result<ViewFrame, CoreError> {
    match direction {
        [] => ViewFrame::named(single_item(view, "view")?.as_text()?),
        d => ViewFrame::looking(single_item(d, "direction")?.as_vector()?),
    }
}

fn view_ports() -> [PortSpec; 2] {
    [
        port("view", ValueType::Text, ParamAccess::Item, Some(json!("top")), "`top` (plan: x right, y up), `front` (looking along +y: x right, z up), `back`, `left`, `right`, `bottom` or `iso`"),
        optional_port("direction", ValueType::Vector, ParamAccess::Item, "Look along this direction instead of a named view; z stays up"),
    ]
}

pub(crate) struct SectionCurvesNode;
impl NodeOp for SectionCurvesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "section_curves".into(),
            category: "drawing".into(),
            description: "Cut a solid or mesh with a plane and get the outlines as curves in space: closed where the shape is closed, open for an open mesh. On a B-Rep every point lies on the exact surface; arcs come out as chords. A cut exactly along a flat face outlines the material on the side away from `normal`. Give several origins for several cuts, or use `contour_curves`; for a dimension-ready drawing use `drawing_section`.".into(),
            inputs: vec![
                port("shape", ValueType::Any, ParamAccess::Item, None, "B-Rep solid or mesh to cut"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Any point on the plane"),
                port("normal", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Direction square to the plane"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Largest distance between an arc and its chords in mm; 0 picks 0.01% of the shape's size"),
            ],
            outputs: vec![out_port("curves", ValueType::Curve, "The outlines (none where the plane misses)")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_generator_node(inputs, &["shape", "origin", "normal", "tolerance"], "curves", |row| {
            let tolerance = row[3].as_number()?;
            let source = Source::new(row[0], tolerance)?;
            let curves = section_curves(&source, row[1].as_point()?, row[2].as_vector()?, tolerance)?;
            Ok(curves.into_iter().map(Value::Curve).collect())
        })
    }
}

pub(crate) struct ContourCurvesNode;
impl NodeOp for ContourCurvesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "contour_curves".into(),
            category: "drawing".into(),
            description: "Cut a solid or mesh with evenly spaced parallel planes: contour lines of a terrain, floor outlines of a tower, slices for laser cutting. One branch of curves per level that meets the shape.".into(),
            inputs: vec![
                port("shape", ValueType::Any, ParamAccess::Item, None, "B-Rep solid or mesh to cut"),
                port("spacing", ValueType::Number, ParamAccess::Item, None, "Distance between planes in mm"),
                port("direction", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Direction square to the planes"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "A point one of the planes passes through (levels are measured from it)"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Largest distance between an arc and its chords in mm; 0 picks 0.01% of the shape's size"),
            ],
            outputs: vec![
                out_port("curves", ValueType::Curve, "The outlines, one branch per level"),
                out_port("levels", ValueType::Number, "Each branch's distance from `origin` along `direction`"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let trees: Vec<&DataTree<Value>> = ["shape", "spacing", "direction", "origin", "tolerance"]
            .iter()
            .map(|n| require_input(inputs, n))
            .collect::<Result<_, _>>()?;
        let (mut curves, mut levels) = (DataTree::new(), DataTree::new());
        for (path, slices) in DataTree::match_branches(&trees) {
            let rows = zip_longest(&slices);
            for (i, row) in rows.iter().enumerate() {
                let tolerance = row[4].as_number()?;
                let source = Source::new(row[0], tolerance)?;
                let found =
                    contour_curves(&source, row[3].as_point()?, row[2].as_vector()?, row[1].as_number()?, tolerance)?;
                let base = if rows.len() == 1 { path.clone() } else { path.child(i) };
                for (k, (level, outlines)) in found.into_iter().enumerate() {
                    curves.insert_branch(base.child(k), outlines.into_iter().map(Value::Curve).collect());
                    levels.insert_branch(base.child(k), vec![Value::Number(level)]);
                }
            }
        }
        Ok([("curves".to_string(), curves), ("levels".to_string(), levels)].into())
    }
}

pub(crate) struct DrawingViewNode;
impl NodeOp for DrawingViewNode {
    fn meta(&self) -> NodeMeta {
        let [view, direction] = view_ports();
        NodeMeta {
            op: "drawing_view".into(),
            category: "drawing".into(),
            description: "A 2D drawing of solids, meshes and curves seen from one side, at real size, with hidden lines removed or dashed: a plan, elevation or isometric for DXF, SVG or PDF export. Visible lines go on layer `VISIBLE`, hidden ones on `HIDDEN`. A B-Rep's straight edges, circles and the outlines of its cylinders, cones and spheres are exact lines, arcs and ellipses; freeform faces give polylines. Overlapping lines are drawn once. Drawing coordinates are the model's own (a plan keeps x and y).".into(),
            inputs: vec![
                port("geometry", ValueType::Any, ParamAccess::List, None, GEOMETRY),
                view,
                direction,
                port("hidden_lines", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Draw hidden lines, dashed, on layer `HIDDEN`"),
                port("layer_prefix", ValueType::Text, ParamAccess::List, Some(json!("")), PREFIX),
                port("crease_angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(30.0)), CREASE),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), TOLERANCE),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing; export it with `--out view.dxf`, or put several on a `drawing_sheet`")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(
            inputs,
            &["geometry", "view", "hidden_lines", "layer_prefix", "crease_angle_deg", "tolerance"],
            &["direction"],
            &["drawing"],
            |b, direction| {
                let spec = ViewSpec {
                    frame: frame(b[1], direction)?,
                    hidden: flag(b[2], "hidden_lines")?,
                    crease_deg: number(b[4], "crease_angle_deg")?,
                    prefixes: texts(b[3])?,
                };
                let sources = sources(b[0], number(b[5], "tolerance")?)?;
                Ok(vec![vec![Value::Drawing(view_drawing(&sources, &spec)?)]])
            },
        )
    }
}

pub(crate) struct DrawingSectionNode;
impl NodeOp for DrawingSectionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_section".into(),
            category: "drawing".into(),
            description: "A 2D section drawing at real size: cut outlines on layer `CUT` (closed polylines and circles, with true arcs), hatching on `HATCH`, and what lies behind the plane on `VISIBLE`. `direction` is the way you look: `[0, 0, -1]` with the origin 1200 above a floor is a floor plan, `[0, 1, 0]` a section seen from the front. Each item is cut and hatched on its own, so parts that touch keep the line between them. A cut exactly along a flat face takes the material behind the face.".into(),
            inputs: vec![
                port("geometry", ValueType::Any, ParamAccess::List, None, GEOMETRY),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Any point on the cutting plane"),
                port("direction", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 1.0, 0.0])), "The direction you look in, square to the plane; what lies on your side is cut away"),
                port("beyond", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Draw what lies behind the plane"),
                port("depth", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "How far behind the plane to draw, in mm; 0 draws everything"),
                port("hidden_lines", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Draw hidden lines behind the plane too, dashed, on layer `HIDDEN`"),
                port("hatch", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Fill the cut faces with 45 degree hatching"),
                port("layer_prefix", ValueType::Text, ParamAccess::List, Some(json!("")), PREFIX),
                port("crease_angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(30.0)), CREASE),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), TOLERANCE),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing; export it with `--out section.dxf`, or put several on a `drawing_sheet`")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = [
            "geometry", "origin", "direction", "beyond", "depth", "hidden_lines", "hatch", "layer_prefix",
            "crease_angle_deg", "tolerance",
        ];
        per_branch(inputs, &ports, &[], &["drawing"], |b, _| {
            let spec = SectionSpec {
                origin: single_item(b[1], "origin")?.as_point()?,
                view: ViewSpec {
                    frame: ViewFrame::looking(single_item(b[2], "direction")?.as_vector()?)?,
                    hidden: flag(b[5], "hidden_lines")?,
                    crease_deg: number(b[8], "crease_angle_deg")?,
                    prefixes: texts(b[7])?,
                },
                beyond: flag(b[3], "beyond")?,
                depth: number(b[4], "depth")?,
                hatch: flag(b[6], "hatch")?,
            };
            let sources = sources(b[0], number(b[9], "tolerance")?)?;
            Ok(vec![vec![Value::Drawing(section_drawing(&sources, &spec)?)]])
        })
    }
}

pub(crate) struct DrawingCurvesNode;
impl NodeOp for DrawingCurvesNode {
    fn meta(&self) -> NodeMeta {
        let [view, direction] = view_ports();
        NodeMeta {
            op: "drawing_curves".into(),
            category: "drawing".into(),
            description: "Put curves on a drawing layer of their own, with its colour, line type and weight: grid lines, centre lines, contours, setting-out. `fill` fills closed curves with colour or hatching: a room on a key plan, trunking, a wall. Curves are projected as `view` sees them and nothing is hidden. Lay them over a view or section with `drawing_sheet` and `arrange: \"overlay\"`.".into(),
            inputs: vec![
                port("curves", ValueType::Curve, ParamAccess::List, None, "The curves"),
                port("layer", ValueType::Text, ParamAccess::Item, Some(json!("CURVES")), "Layer name"),
                port("color", ValueType::Int, ParamAccess::Item, Some(json!(7)), "AutoCAD colour index, 1 to 255 (1 red, 2 yellow, 3 green, 4 cyan, 5 blue, 6 magenta, 7 black/white, 8 grey)"),
                port("linetype", ValueType::Text, ParamAccess::Item, Some(json!("continuous")), "`continuous`, `hidden`, `dashed` or `center`"),
                port("lineweight_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.25)), "Line thickness on paper, 0 to 2.11 mm"),
                port("fill", ValueType::Text, ParamAccess::Item, Some(json!("none")), "Fill closed curves, in the layer's colour and under the lines: `none`, `solid`, `lines` (at 45 degrees) or `cross` (both ways). Each curve is filled whole, those inside others too. With `fill_from`, the name of a pattern there"),
                port("fill_spacing", ValueType::Number, ParamAccess::Item, Some(json!(25.0)), "Distance between the lines of the fill in mm at real size, so 25 is 0.5 mm on paper at 1:50. 0 leaves a pattern of `fill_from` as it is"),
                optional_port("fill_from", ValueType::Drawing, ParamAccess::Item, "A drawing with hatches, such as `drawing` of `import_dxf`: `fill` can then name one of its patterns (`GRAVEL`), and the DXF gets it under that name"),
                view,
                direction,
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch_with(
            inputs,
            &["curves", "layer", "color", "linetype", "lineweight_mm", "view", "fill", "fill_spacing"],
            &["direction", "fill_from"],
            &["drawing"],
            |b, optional| {
                let curves: Vec<&Polyline> = b[0].iter().map(Value::as_curve).collect::<Result<_, _>>()?;
                let color = whole(single_item(b[2], "color")?, "color")?;
                let color = u8::try_from(color)
                    .ok()
                    .filter(|c| *c > 0)
                    .ok_or_else(|| bad(format!("color must be from 1 to 255, got {color}")))?;
                let name = single_item(b[3], "linetype")?.as_text()?;
                let linetype = Linetype::from_name(name).ok_or_else(|| {
                    bad(format!("unknown linetype '{name}'; use continuous, hidden, dashed or center"))
                })?;
                let weight = number(b[4], "lineweight_mm")?;
                if !(0.0..=2.11).contains(&weight) {
                    return Err(bad(format!("lineweight_mm must be from 0 to 2.11, got {weight}")));
                }
                let layer = single_item(b[1], "layer")?.as_text()?;
                let layer = Layer::new(layer, color, linetype, (weight * 100.0).round() as u16);
                let mut drawing = curves_drawing(&curves, &frame(b[5], optional[0])?, layer);
                let fill = single_item(b[6], "fill")?.as_text()?.trim();
                if !matches!(fill, "" | "none") {
                    let spacing = number(b[7], "fill_spacing")?;
                    let patterns = match optional[1] {
                        [] => Vec::new(),
                        d => single_item(d, "fill_from")?.as_drawing()?.patterns(),
                    };
                    let own = patterns.iter().find(|p| p.name.eq_ignore_ascii_case(fill));
                    if !(spacing.is_finite() && (spacing > 0.0 || own.is_some() && spacing == 0.0)) {
                        return Err(bad(format!("fill_spacing must be more than 0, got {spacing}")));
                    }
                    if let Some(open) = curves.iter().position(|c| !c.is_closed()) {
                        return Err(bad(format!("curve {} (counted from 1) is open, and only closed curves can be filled: close it, or put open curves on the drawing with another `drawing_curves`", open + 1)));
                    }
                    match (own, fill) {
                        (Some(pattern), _) => drawing.fill_paths(|l| pattern.like(l, spacing)),
                        (_, "solid") => drawing.fill_paths(Fill::solid),
                        (_, "lines") => drawing.fill_paths(|l| Fill::lines(l, spacing)),
                        (_, "cross") => drawing.fill_paths(|l| Fill::cross(l, spacing)),
                        (_, other) => {
                            let names: Vec<&str> = patterns.iter().map(|p| p.name.as_str()).collect();
                            let more = match (optional[1], &names[..]) {
                                ([], _) => " (or wire a drawing with other patterns to `fill_from`)".into(),
                                (_, []) => ", as `fill_from` has no patterns".into(),
                                (_, names) => format!(", or a pattern of `fill_from`: {}", names.join(", ")),
                            };
                            return Err(bad(format!("unknown fill '{other}'; use none, solid, lines or cross{more}")));
                        }
                    }
                }
                Ok(vec![vec![Value::Drawing(drawing)]])
            },
        )
    }
}

pub(crate) struct DrawingSheetNode;
impl NodeOp for DrawingSheetNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_sheet".into(),
            category: "drawing".into(),
            description: "Put drawings together: side by side in a `row` (bottoms level) or `column` (left edges level), with a title and scale under each, or on top of each other (`overlay`). With `paper` the sheet is framed at that size, with a `title_block` and general `notes`. Geometry stays at real size; `plot_scale` sizes text, hatching, dashes and line widths so they read right when plotted at that scale. The first drawing keeps its coordinates.".into(),
            inputs: vec![
                port("drawings", ValueType::Drawing, ParamAccess::List, None, "The drawings, in order (use `merge_lists` to join several wires)"),
                port("arrange", ValueType::Text, ParamAccess::Item, Some(json!("row")), "`row`, `column` or `overlay`"),
                optional_port("titles", ValueType::Text, ParamAccess::List, "A title under each drawing, in order; leave one empty for none"),
                port("gap", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Space between drawings in mm at real size; 0 picks 20 mm on paper"),
                port("plot_scale", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "The scale it will be plotted at: 50 for 1:50, 0.5 for 2:1; 0 picks a usual scale that fits the paper (A3 when there is none)"),
                port("paper", ValueType::Text, ParamAccess::Item, Some(json!("none")), "Frame the sheet on `A0` to `A4` paper (add ` portrait` to stand it up) or `WIDTHxHEIGHT` in mm; `none` for no frame, unless there is a title block or notes: then A3"),
                optional_port("title_block", ValueType::Drawing, ParamAccess::Item, "From a `title_block` node, or a drawing of your own in paper millimetres; goes in the lower right corner"),
                optional_port("notes", ValueType::Text, ParamAccess::List, "General notes, numbered and wrapped beside the title block"),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "One drawing with everything on it")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["drawings", "arrange", "gap", "plot_scale", "paper"];
        per_branch_with(inputs, &ports, &["titles", "title_block", "notes"], &["drawing"], |b, optional| {
            let drawings: Vec<&Drawing> = b[0].iter().map(Value::as_drawing).collect::<Result<_, _>>()?;
            let name = single_item(b[1], "arrange")?.as_text()?;
            let arrange = Arrange::from_name(name)
                .ok_or_else(|| bad(format!("unknown arrangement '{name}'; use row, column or overlay")))?;
            let titles = texts(optional[0])?;
            if titles.len() > drawings.len() {
                return Err(bad(format!("{} titles for {} drawing(s); give one per drawing at most", titles.len(), drawings.len())));
            }
            let titles: Vec<&str> = titles.iter().map(String::as_str).collect();
            let title_block = match optional[1] {
                [] => None,
                t => Some(single_item(t, "title_block")?.as_drawing()?.clone()),
            };
            let notes = texts(optional[2])?;
            let paper = match single_item(b[4], "paper")?.as_text()?.trim() {
                "" | "none" if title_block.is_none() && notes.is_empty() => None,
                "" | "none" => Some("A3"),
                name => Some(name),
            };
            let page = paper
                .map(|name| Ok::<_, CoreError>(Page { paper: paper_named(name)?, title_block, notes }))
                .transpose()?;
            let (gap, scale) = (number(b[2], "gap")?, number(b[3], "plot_scale")?);
            let sheet = sheet(&drawings, arrange, gap, &titles, scale, page.as_ref())?;
            Ok(vec![vec![Value::Drawing(sheet)]])
        })
    }
}

#[cfg(test)]
mod tests {
    use algo_core::drawing::Shape;

    use super::*;
    use crate::{GraphDoc, default_registry, evaluate};

    fn run(graph: serde_json::Value) -> crate::EvalOutput {
        let doc: GraphDoc = serde_json::from_value(graph).unwrap();
        evaluate(&doc, &default_registry()).unwrap()
    }

    fn fails(graph: serde_json::Value) -> String {
        let doc: GraphDoc = serde_json::from_value(graph).unwrap();
        evaluate(&doc, &default_registry()).unwrap_err().to_string()
    }

    /// Two posts on a slab, with whatever drawing nodes a test adds.
    fn posts(nodes: serde_json::Value, wires: serde_json::Value, outputs: serde_json::Value) -> serde_json::Value {
        let mut all = vec![
            json!({ "id": "slab", "op": "brep_box", "inputs": { "center": [0.0, 0.0, -50.0], "size_x": 2000.0, "size_y": 1000.0, "size_z": 100.0 } }),
            json!({ "id": "posts", "op": "brep_cylinder", "inputs": { "base": [[-600.0, 0.0, 0.0], [600.0, 0.0, 0.0]], "radius": 150.0, "height": 2500.0 } }),
            json!({ "id": "all", "op": "merge_lists" }),
        ];
        all.extend(nodes.as_array().unwrap().iter().cloned());
        let mut joins = vec![json!({ "from": "posts.brep", "to": "all.a" }), json!({ "from": "slab.brep", "to": "all.b" })];
        joins.extend(wires.as_array().unwrap().iter().cloned());
        json!({ "version": "0.1", "nodes": all, "wires": joins, "outputs": outputs })
    }

    #[test]
    fn plan_section_and_elevation_share_a_sheet() {
        let out = run(posts(
            json!([
                { "id": "plan", "op": "drawing_section", "inputs": { "origin": [0.0, 0.0, 1200.0], "direction": [0.0, 0.0, -1.0], "layer_prefix": ["POST", "POST", "SLAB"] } },
                { "id": "front", "op": "drawing_view", "inputs": { "view": "front", "layer_prefix": ["POST", "POST", "SLAB"] } },
                { "id": "both", "op": "merge_lists" },
                { "id": "sheet", "op": "drawing_sheet", "inputs": { "titles": ["PLAN"], "plot_scale": 20.0 } }
            ]),
            json!([
                { "from": "all.list", "to": "plan.geometry" }, { "from": "all.list", "to": "front.geometry" },
                { "from": "plan.drawing", "to": "both.a" }, { "from": "front.drawing", "to": "both.b" },
                { "from": "both.list", "to": "sheet.drawings" }
            ]),
            json!(["sheet.drawing"]),
        ));
        let d = out.collect_drawing().unwrap();
        let on = |name: &str| -> Vec<&Shape> {
            d.entities.iter().filter(|e| d.layers[e.layer].name == name).map(|e| &e.shape).collect()
        };
        let cut = on("POST-CUT");
        assert_eq!(cut.len(), 2);
        assert!(cut.iter().all(|s| matches!(s, Shape::Circle { center, radius } if (radius - 150.0).abs() < 1e-9 && (center.x.abs() - 600.0).abs() < 1e-9)));
        assert_eq!(on("POST-HATCH").len(), 2);
        assert_eq!((on("SLAB-VISIBLE").len(), on("TEXT").len(), d.plot_scale), (8, 2, 20.0));

        // The report says what is on the drawing.
        let doc: GraphDoc = serde_json::from_value(posts(json!([]), json!([]), json!([]))).unwrap();
        let report = serde_json::to_value(out.inspection_report(&doc)).unwrap();
        assert_eq!(report["outputs"][0]["drawing_stats"][0]["layers"]["POST-CUT"], 2);
    }

    #[test]
    fn contours_give_a_branch_per_level() {
        let out = run(json!({ "version": "0.1", "nodes": [
            { "id": "s", "op": "brep_sphere", "inputs": { "radius": 10.0 } },
            { "id": "c", "op": "contour_curves", "inputs": { "spacing": 6.0 } },
            { "id": "one", "op": "section_curves", "inputs": { "origin": [[0.0, 0.0, 6.0], [0.0, 0.0, 60.0]] } }
        ], "wires": [{ "from": "s.brep", "to": "c.shape" }, { "from": "s.brep", "to": "one.shape" }],
        "outputs": ["c.curves", "c.levels", "one.curves"] }));
        let levels: Vec<f64> = out.outputs[1].1.iter_items().map(|v| v.as_number().unwrap()).collect();
        assert_eq!(levels, [-6.0, 0.0, 6.0]);
        assert_eq!((out.outputs[0].1.branch_count(), out.outputs[0].1.item_count()), (3, 3));
        // Points of each contour lie on the exact circle.
        for (v, r) in out.outputs[0].1.iter_items().zip([8.0f64, 10.0, 8.0]) {
            let c = v.as_curve().unwrap();
            assert!(c.is_closed() && c.points().iter().all(|p| (p.truncate().length() - r).abs() < 1e-9));
        }
        // A plane that misses gives an empty branch.
        let counts: Vec<usize> = out.outputs[2].1.branches().iter().map(|b| b.1.len()).collect();
        assert_eq!(counts, [1, 0]);
    }

    #[test]
    fn curves_go_on_their_own_layer_and_scripts_pass_drawings_on() {
        let out = run(json!({ "version": "0.1", "nodes": [
            { "id": "l", "op": "line", "inputs": { "start": [0.0, 0.0, 0.0], "end": [0.0, 0.0, 3000.0] } },
            { "id": "d", "op": "drawing_curves", "inputs": { "layer": "AXIS", "color": 1, "linetype": "Center", "lineweight_mm": 0.18, "view": "front" } },
            { "id": "s", "op": "script", "inputs": { "code": "a = x;" } }
        ], "wires": [{ "from": "l.curve", "to": "d.curves" }, { "from": "d.drawing", "to": "s.x" }], "outputs": ["s.a"] }));
        let d = out.collect_drawing().unwrap();
        assert_eq!(d.layers, [Layer::new("AXIS", 1, Linetype::Center, 18)]);
        assert!(matches!(d.entities[0].shape, Shape::Line(a, b) if (b - a).abs_diff_eq(glam::DVec2::new(0.0, 3000.0), 1e-9)));
    }

    #[test]
    fn closed_curves_are_filled_under_their_outlines() {
        let graph = |fill: serde_json::Value| {
            json!({ "version": "0.1", "nodes": [
                { "id": "tray", "op": "rectangle", "inputs": { "width": 400.0, "depth": 100.0 } },
                { "id": "d", "op": "drawing_curves", "inputs": fill }
            ], "wires": [{ "from": "tray.curve", "to": "d.curves" }], "outputs": ["d.drawing"] })
        };
        for (fill, name, families) in [("solid", "SOLID", 0), ("lines", "ANSI31", 1), ("cross", "ANSI37", 2)] {
            let d = run(graph(json!({ "layer": "TRAY", "color": 1, "fill": fill, "fill_spacing": 20.0 }))).collect_drawing().unwrap();
            let [under, over] = &d.entities[..] else { panic!("{:?}", d.entities) };
            let Shape::Fill(f) = &under.shape else { panic!("{under:?}") };
            assert_eq!((f.name.as_str(), f.lines.len()), (name, families));
            assert!(matches!(&over.shape, Shape::Path(p) if p.closed && f.loops == [p.clone()]));
            for l in &f.lines {
                let apart = l.step.dot(glam::DVec2::from_angle(l.angle).perp()).abs();
                assert!((apart - 20.0).abs() < 1e-9 && l.step.dot(glam::DVec2::from_angle(l.angle)).abs() < 1e-9);
            }
        }
        // CAD programs draw the hatch again from these when it is edited: 20 is 6.3 times 3.175.
        let d = run(graph(json!({ "fill": "cross", "fill_spacing": 20.0 }))).collect_drawing().unwrap();
        let mut file = Vec::new();
        algo_core::drawing::write_dxf(&d, &mut file).unwrap();
        let file = String::from_utf8(file).unwrap().replace("\r\n", "\n");
        let hatch = &file[file.find("AcDbHatch").unwrap()..];
        let times: f64 = hatch.split("\n 41\n").nth(1).unwrap().lines().next().unwrap().trim().parse().unwrap();
        assert!(hatch.contains("ANSI37") && (times - 20.0 / 3.175).abs() < 1e-6, "{times}");

        // A pattern of another drawing, by its name there: as it is, and twice as wide.
        let like = |inputs: serde_json::Value| json!({ "version": "0.1", "nodes": [
            { "id": "tray", "op": "rectangle", "inputs": { "width": 400.0, "depth": 100.0 } },
            { "id": "other", "op": "drawing_curves", "inputs": { "fill": "cross", "fill_spacing": 20.0 } },
            { "id": "d", "op": "drawing_curves", "inputs": inputs }
        ], "wires": [
            { "from": "tray.curve", "to": "other.curves" }, { "from": "tray.curve", "to": "d.curves" }, { "from": "other.drawing", "to": "d.fill_from" }
        ], "outputs": ["d.drawing"] });
        for (spacing, apart) in [(0.0, 20.0), (40.0, 40.0)] {
            let d = run(like(json!({ "fill": "ansi37", "fill_spacing": spacing }))).collect_drawing().unwrap();
            let Shape::Fill(f) = &d.entities[0].shape else { panic!("{:?}", d.entities[0]) };
            assert_eq!((f.name.as_str(), f.lines.len()), ("ANSI37", 2));
            assert!(f.lines.iter().all(|l| (l.step.length() - apart).abs() < 1e-9));
        }
        assert!(fails(like(json!({ "fill": "GRAVEL" }))).contains("or a pattern of `fill_from`: ANSI37"));

        assert!(fails(graph(json!({ "fill": "dots" }))).contains("none, solid, lines or cross"));
        assert!(fails(graph(json!({ "fill": "lines", "fill_spacing": 0.0 }))).contains("fill_spacing"));
        let open = json!({ "version": "0.1", "nodes": [
            { "id": "l", "op": "line", "inputs": { "start": [0.0, 0.0, 0.0], "end": [90.0, 0.0, 0.0] } }, { "id": "d", "op": "drawing_curves", "inputs": { "fill": "solid" } }
        ], "wires": [{ "from": "l.curve", "to": "d.curves" }], "outputs": ["d.drawing"] });
        assert!(fails(open).contains("curve 1 (counted from 1) is open"));
    }

    #[test]
    fn exports_curves_alone_but_not_mixed_with_drawings() {
        let graph = |outputs: serde_json::Value| {
            json!({ "version": "0.1", "nodes": [
                { "id": "rim", "op": "rectangle", "inputs": { "width": 4.0, "depth": 2.0 } },
                { "id": "d", "op": "drawing_curves" }, { "id": "b", "op": "box" }
            ], "wires": [{ "from": "rim.curve", "to": "d.curves" }], "outputs": outputs })
        };
        let d = run(graph(json!(["rim.curve", "b.mesh"]))).collect_drawing().unwrap();
        assert_eq!((d.layers[0].name.as_str(), d.entities.len()), ("rim", 1));
        let err = run(graph(json!(["rim.curve", "d.drawing"]))).collect_drawing().unwrap_err();
        assert!(err.contains("1 drawing(s) and 1 curve(s)"), "{err}");
        let err = run(graph(json!(["b.mesh"]))).collect_drawing().unwrap_err();
        assert!(err.contains("drawing_view"), "{err}");
    }

    #[test]
    fn bad_settings_are_explained() {
        let with = |node: serde_json::Value| {
            fails(posts(json!([node]), json!([{ "from": "all.list", "to": "d.geometry" }]), json!(["d.drawing"])))
        };
        assert!(with(json!({ "id": "d", "op": "drawing_view", "inputs": { "view": "north" } })).contains("top, bottom, front"));
        assert!(with(json!({ "id": "d", "op": "drawing_section", "inputs": { "direction": [0.0, 0.0, 0.0] } })).contains("zero vector"));
        assert!(with(json!({ "id": "d", "op": "drawing_section", "inputs": { "origin": [0.0, 0.0, -900.0], "direction": [0.0, 0.0, -1.0] } })).contains("misses the geometry"));
        assert!(with(json!({ "id": "d", "op": "drawing_section", "inputs": { "depth": -1.0 } })).contains("depth"));
    }
}
