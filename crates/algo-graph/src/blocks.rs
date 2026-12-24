//! Block nodes: equipment as a block for each of its sides, any drawing as a block, blocks taken
//! from other drawings, and blocks put in place. The work is done by `algo_core::drawing`.

use std::collections::BTreeMap;
use std::sync::Arc;

use algo_core::drawing::{
    BasePoint, Block, EQUIPMENT_VIEWS, Equipment, Layer, Linetype, Placing, Reuse, Shape, Source, TagSide, Tags, ViewFrame,
    matches_name,
};
use algo_core::{CoreError, DataTree, Drawing, Value, ValueType};
use serde_json::json;

use crate::drawing::{bad, flag, number, texts};
use crate::eval::levenshtein;
use crate::finish::{per_branch_with, points};
use crate::lists::whole;
use crate::nodes::{numbers, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const LAYER: &str = "Layer to put them on instead of the one the block brings; it looks the same if it is new. The block's lines on layer 0 take the colour and weight of this layer";
const BASE_POINT: &str = "The insertion point itself, in the block's own coordinates, instead of `base`";

fn text(slice: &[Value], port: &str) -> Result<String, CoreError> {
    Ok(single_item(slice, port)?.as_text()?.trim().to_string())
}

/// A text port that may be left empty.
fn given(slice: &[Value], port: &str) -> Result<Option<String>, CoreError> {
    Ok(Some(text(slice, port)?).filter(|t| !t.is_empty()))
}

/// The ports every node that makes attributes has.
fn tag_ports() -> [PortSpec; 5] {
    [
        optional_port("tags", ValueType::Text, ParamAccess::List, "Names of attributes the block gets: texts filled in where it is inserted, and edited and listed in CAD (`[\"ID\", \"MODEL\"]`)"),
        optional_port("values", ValueType::Text, ParamAccess::List, "What each attribute says until `insert_blocks` says something else, one per tag"),
        optional_port("hidden_tags", ValueType::Text, ParamAccess::List, "Attributes kept as data but not drawn, by name; `*` stands for any letters, so `[\"*\"]` hides them all"),
        port("tag_side", ValueType::Text, ParamAccess::Item, Some(json!("below")), "Where the attributes stand, one under another and clear of the block's lines: `below`, `above`, `left`, `right`, or `center` for a block with room inside"),
        port("tag_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(2.5)), "Height of the attributes' capitals on paper in mm"),
    ]
}

/// The attributes of the ports of [`tag_ports`], the first three optional.
fn tags_of(optional: &[&[Value]], side: &[Value], height: &[Value]) -> Result<Tags, CoreError> {
    let side = match text(side, "tag_side")?.to_ascii_lowercase().as_str() {
        "below" => TagSide::Below,
        "above" => TagSide::Above,
        "left" => TagSide::Left,
        "right" => TagSide::Right,
        "center" => TagSide::Center,
        other => return Err(bad(format!("unknown tag_side '{other}'; use below, above, left, right or center"))),
    };
    Ok(Tags {
        tags: texts(optional[0])?,
        values: texts(optional[1])?,
        hidden: texts(optional[2])?,
        side,
        height: number(height, "tag_height_mm")?,
    })
}

/// The base point named by `base`, unless a point is given.
fn base_of(base: &[Value], point: &[Value]) -> Result<BasePoint, CoreError> {
    if !point.is_empty() {
        return Ok(BasePoint::At(single_item(point, "base_point")?.as_point()?.truncate()));
    }
    let name = text(base, "base")?.to_ascii_lowercase();
    BasePoint::NAMES.iter().find(|n| n.0 == name).map(|n| n.1).ok_or_else(|| {
        bad(format!("unknown base '{name}'; use {}, or give a point in `base_point`", BasePoint::NAMES.map(|n| n.0).join(", ")))
    })
}

fn base_port(description: &str) -> PortSpec {
    port("base", ValueType::Text, ParamAccess::Item, Some(json!("keep")), description)
}

pub(crate) struct EquipmentBlocksNode;
impl NodeOp for EquipmentBlocksNode {
    fn meta(&self) -> NodeMeta {
        let [tags, values, hidden, side, height] = tag_ports();
        NodeMeta {
            op: "equipment_blocks".into(),
            category: "drawing".into(),
            description: "Make drawing blocks of one 3D model, a block for each side it is needed from, named after it: `SPEAKER-TOP` for plans, `SPEAKER-FRONT` and `SPEAKER-SIDE` for elevations. Model the equipment facing -y with z up: its front is what is seen from -y, and `side` is what is seen from its right, from +x (front pointing left). The point `base` of the model is the insertion point of every block, so all sides line up on it. Put them in place with `insert_blocks`; each block is written to DXF once, however often it is used. Blocks are at real size; their lines lie on layer 0, so they take the colour and weight of the layer they are inserted on.".into(),
            inputs: vec![
                port("geometry", ValueType::Any, ParamAccess::List, None, "The model: B-Rep solids, meshes and curves in one list (use `merge_lists` to join several wires)"),
                port("name", ValueType::Text, ParamAccess::Item, None, "Name of the equipment, such as `SPEAKER`"),
                port("views", ValueType::Text, ParamAccess::List, Some(json!(["top", "front", "side"])), "The sides to make blocks of: `top`, `front`, `side`, and also `back`, `left`, `right`, `bottom`"),
                optional_port("suffixes", ValueType::Text, ParamAccess::List, "What follows `name` in the name of each block, one per view, for an office with names of its own: `[\"_PV\", \"_FV\", \"_SV\"]` gives `SPEAKER_PV`, `SPEAKER_FV` and `SPEAKER_SV`. `-TOP`, `-FRONT` and so on when left out"),
                port("base", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "The point of the model that is the insertion point in every view, such as the middle of its bracket"),
                port("hidden_lines", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Draw hidden lines too, dashed, on layer `EQUIPMENT-HIDDEN` (after `layer`)"),
                port("layer", ValueType::Text, ParamAccess::Item, Some(json!("EQUIPMENT")), "The layer the blocks go on, unless `insert_blocks` names another. Attributes go on it with `-TAGS` after its name, so they can be frozen on their own"),
                port("color", ValueType::Int, ParamAccess::Item, Some(json!(7)), "Colour index of the layer, 1 to 255 (1 red, 2 yellow, 3 green, 4 cyan, 5 blue, 6 magenta, 7 black/white, 8 grey)"),
                port("lineweight_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.25)), "Line thickness of the layer on paper, 0 to 2.11 mm"),
                port("plot_scale", ValueType::Number, ParamAccess::Item, Some(json!(50.0)), "The scale of the drawing or viewport they are for (50 for 1:50). Sizes the attributes and dashes only; for tags at two scales make the blocks twice, under two names"),
                tags,
                values,
                hidden,
                side,
                height,
                port("crease_angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(30.0)), "Mesh edges are drawn where the surface turns by more than this"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Finest detail on freeform faces, in mm; 0 picks 0.02% of each solid's size"),
            ],
            outputs: vec![
                out_port("top", ValueType::Drawing, "The block seen from above (x right, y up); empty when `views` leaves it out"),
                out_port("front", ValueType::Drawing, "The block seen from the front (x right, z up)"),
                out_port("side", ValueType::Drawing, "The block seen from its right, from +x (y right, z up)"),
                out_port("blocks", ValueType::Drawing, "Every block, in the order of `views`"),
                out_port("names", ValueType::Text, "Their names"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = [
            "geometry", "name", "views", "base", "hidden_lines", "layer", "color", "lineweight_mm", "plot_scale", "tag_side",
            "tag_height_mm", "crease_angle_deg", "tolerance",
        ];
        let outs = ["top", "front", "side", "blocks", "names"];
        per_branch_with(inputs, &ports, &["tags", "values", "hidden_tags", "suffixes"], &outs, |b, optional| {
            if b[0].is_empty() {
                return Err(bad("nothing is wired to `geometry`, or its list is empty"));
            }
            let color = whole(single_item(b[6], "color")?, "color")?;
            let color = u8::try_from(color)
                .ok()
                .filter(|c| *c > 0)
                .ok_or_else(|| bad(format!("color must be from 1 to 255, got {color}")))?;
            let weight = number(b[7], "lineweight_mm")?;
            if !(0.0..=2.11).contains(&weight) {
                return Err(bad(format!("lineweight_mm must be from 0 to 2.11, got {weight}")));
            }
            let equipment = Equipment {
                name: text(b[1], "name")?,
                base: single_item(b[3], "base")?.as_point()?,
                hidden_lines: flag(b[4], "hidden_lines")?,
                crease_deg: number(b[11], "crease_angle_deg")?,
                layer: Layer::new(text(b[5], "layer")?, color, Linetype::Continuous, (weight * 100.0).round() as u16),
                tags: tags_of(optional, b[9], b[10])?,
                plot_scale: number(b[8], "plot_scale")?,
            };
            let tolerance = number(b[12], "tolerance")?;
            let sources = b[0].iter().map(|v| Source::new(v, tolerance)).collect::<Result<Vec<_>, _>>()?;
            let views: Vec<String> = texts(b[2])?.iter().map(|v| v.trim().to_ascii_lowercase()).collect();
            let suffixes = texts(optional[3])?;
            if !suffixes.is_empty() && suffixes.len() != views.len() {
                return Err(bad(format!("{} items in `suffixes` for {} view(s); give one per view, or none", suffixes.len(), views.len())));
            }
            if let Some(s) = suffixes.iter().enumerate().find_map(|(i, s)| suffixes[..i].contains(s).then_some(s)) {
                return Err(bad(format!("`suffixes` has '{s}' twice, which would give two blocks one name")));
            }
            let blocks = views
                .iter()
                .enumerate()
                .map(|(i, view)| {
                    if views[..i].contains(view) {
                        return Err(bad(format!("`views` has {view} twice")));
                    }
                    equipment.block(&sources, view, suffixes.get(i).map(String::as_str))
                })
                .collect::<Result<Vec<Drawing>, _>>()?;
            if blocks.is_empty() {
                return Err(bad(format!("`views` is empty; name one side or more of {}", EQUIPMENT_VIEWS.join(", "))));
            }
            let seen = |view: &str| -> Vec<Value> {
                views.iter().zip(&blocks).filter(|(v, _)| *v == view).map(|(_, d)| Value::Drawing(d.clone())).collect()
            };
            let mut out: Vec<Vec<Value>> = ["top", "front", "side"].map(seen).into();
            let names = blocks.iter().filter_map(Drawing::as_insert).map(|i| Value::Text(i.block.name.clone())).collect();
            out.push(blocks.into_iter().map(Value::Drawing).collect());
            out.push(names);
            Ok(out)
        })
    }
}

pub(crate) struct DrawingBlockNode;
impl NodeOp for DrawingBlockNode {
    fn meta(&self) -> NodeMeta {
        let [tags, values, hidden, side, height] = tag_ports();
        NodeMeta {
            op: "drawing_block".into(),
            category: "drawing".into(),
            description: "Make a named block of any drawing (views, sections, curves with notes on them), to put in place as often as needed with `insert_blocks`. Everything in it keeps its layers; what lies on layer `0` takes the layer it is inserted on.".into(),
            inputs: vec![
                port("drawing", ValueType::Drawing, ParamAccess::Item, None, "What the block shows"),
                port("name", ValueType::Text, ParamAccess::Item, None, "Name of the block"),
                base_port("Its insertion point: `keep` for the drawing's origin, or the `center`, the middle of the lower edge (`bottom`) or the `lower_left` corner of its lines"),
                optional_port("base_point", ValueType::Point, ParamAccess::Item, BASE_POINT),
                port("plot_scale", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "The scale of the drawing it is for (50 for 1:50), which sizes its text, dimensions and attributes for good; 0 takes that of `drawing`, or one that fits it on A3. 1 for a symbol drawn in paper millimetres"),
                tags,
                values,
                hidden,
                side,
                height,
            ],
            outputs: vec![out_port("block", ValueType::Drawing, "The block, for `insert_blocks`")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["drawing", "name", "base", "plot_scale", "tag_side", "tag_height_mm"];
        per_branch_with(inputs, &ports, &["tags", "values", "hidden_tags", "base_point"], &["block"], |b, optional| {
            let drawing = single_item(b[0], "drawing")?.as_drawing()?;
            let tags = tags_of(optional, b[4], b[5])?;
            let block =
                drawing.to_block(&text(b[1], "name")?, base_of(b[2], optional[3])?, &tags, number(b[3], "plot_scale")?)?;
            Ok(vec![vec![Value::Drawing(block)]])
        })
    }
}

/// The blocks a list of drawings holds: first those on the drawings themselves, each with the
/// layer it lies on, then those inside them.
fn blocks_in(drawings: &[&Drawing]) -> Vec<(Arc<Block>, Option<Layer>)> {
    let mut out: Vec<(Arc<Block>, Option<Layer>)> = Vec::new();
    let mut add = |block: &Arc<Block>, layer: Option<Layer>| {
        if !out.iter().any(|(b, _)| Arc::ptr_eq(b, block) || b.name.eq_ignore_ascii_case(&block.name)) {
            out.push((Arc::clone(block), layer));
        }
    };
    for d in drawings {
        for e in &d.entities {
            if let Shape::Insert(i) = &e.shape {
                add(&i.block, Some(d.layers[e.layer].clone()));
            }
        }
    }
    for d in drawings {
        d.blocks().iter().for_each(|b| add(b, None));
    }
    out
}

/// The block meant by `name`, in which `*` stands for any letters.
fn pick(known: &[(Arc<Block>, Option<Layer>)], name: &str) -> Result<usize, CoreError> {
    if known.is_empty() {
        return Err(bad("there are no blocks on `drawing`: wire the `blocks` of an `import_dxf` node, or a drawing that blocks are inserted on"));
    }
    if let Some(i) = known.iter().position(|(b, _)| b.name.eq_ignore_ascii_case(name)) {
        return Ok(i);
    }
    let pattern = if name.is_empty() { "*" } else { name };
    let found: Vec<usize> = (0..known.len()).filter(|&i| matches_name(pattern, &known[i].0.name)).collect();
    if let [i] = found[..] {
        return Ok(i);
    }
    // The names there are, nearest first: those that hold the letters asked for, then by typing
    // errors away.
    let wanted = name.replace('*', "").to_uppercase();
    let mut names: Vec<&str> =
        if found.is_empty() { known.iter().map(|k| k.0.name.as_str()).collect() } else { found.iter().map(|&i| known[i].0.name.as_str()).collect() };
    names.sort_by_cached_key(|n| {
        let n = n.to_uppercase();
        (wanted.is_empty() || !n.contains(&wanted), levenshtein(&wanted, &n), n)
    });
    let more = names.len().saturating_sub(20);
    let mut list = names[..names.len() - more].join(", ");
    if more > 0 {
        list += &format!(" and {more} more");
    }
    Err(bad(match (found.len(), name.is_empty()) {
        (_, true) => format!("name one of the {} blocks in `block`: {list}", known.len()),
        (0, _) => format!("there is no block '{name}'; there is {list}"),
        (n, _) => format!("'{name}' fits {n} blocks; name one of them: {list}"),
    }))
}

pub(crate) struct DxfBlockNode;
impl NodeOp for DxfBlockNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "dxf_block".into(),
            category: "drawing".into(),
            description: "Take one block, by name, from an imported DXF or from any drawing with blocks on it, to use on another drawing with `insert_blocks`: manufacturers' equipment blocks, symbols of a template. What it shows is kept exactly as it was, with its layers, however much there is. It can get another name and insertion point, and be turned and scaled for a drawing in other units.".into(),
            inputs: vec![
                port("drawing", ValueType::Drawing, ParamAccess::List, None, "The `blocks` of an `import_dxf` node, or drawings that blocks are inserted on"),
                port("block", ValueType::Text, ParamAccess::Item, Some(json!("")), "Name of the block; `*` stands for any letters (`*FRONT*`). May be left empty when there is only one"),
                port("name", ValueType::Text, ParamAccess::Item, Some(json!("")), "A new name for it; empty keeps its own"),
                base_port("Its insertion point: `keep`, or the `center`, the middle of the lower edge (`bottom`) or the `lower_left` corner of its lines"),
                optional_port("base_point", ValueType::Point, ParamAccess::Item, BASE_POINT),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Turn it counterclockwise about its insertion point, for a block drawn facing another way"),
                port("scale", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Make it this many times bigger: 25.4 for a file in inches, 1000 for one in metres, on a drawing in mm"),
                port("layer", ValueType::Text, ParamAccess::Item, Some(json!("")), "The layer it goes on, unless `insert_blocks` names another; empty keeps the one it lay on. What it shows stays on its own layers, but freezing this one hides it all"),
            ],
            outputs: vec![
                out_port("block", ValueType::Drawing, "The block, for `insert_blocks`"),
                out_port("names", ValueType::Text, "The names of all blocks there are"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["drawing", "block", "name", "base", "angle_deg", "scale", "layer"];
        per_branch_with(inputs, &ports, &["base_point"], &["block", "names"], |b, optional| {
            let drawings: Vec<&Drawing> = b[0].iter().map(Value::as_drawing).collect::<Result<_, _>>()?;
            let known = blocks_in(&drawings);
            let (block, layer) = &known[pick(&known, &text(b[1], "block")?)?];
            let reuse = Reuse {
                name: given(b[2], "name")?,
                base: base_of(b[3], optional[0])?,
                angle_deg: number(b[4], "angle_deg")?,
                scale: number(b[5], "scale")?,
                layer: given(b[6], "layer")?,
            };
            let layer = layer.clone().unwrap_or(Layer::new("0", 7, Linetype::Continuous, 25));
            let names = known.iter().map(|k| Value::Text(k.0.name.clone())).collect();
            Ok(vec![vec![Value::Drawing(reuse.apply(block, &layer)?)], names])
        })
    }
}

/// The drawing symbols or blocks go on, seen as `view` says: `auto` keeps the drawing's own view,
/// or places by x and y without one.
pub(crate) fn host(drawing: &[Value], view: &[Value]) -> Result<Drawing, CoreError> {
    let mut d = match drawing {
        [] => Drawing::default(),
        d => single_item(d, "drawing")?.as_drawing()?.clone(),
    };
    match text(view, "view")?.to_ascii_lowercase().as_str() {
        "auto" | "" => {}
        name if drawing.is_empty() => d.frame = Some(ViewFrame::named(name)?),
        name => {
            let frame = ViewFrame::named(name)?;
            if d.frame.is_some_and(|f| f != frame) {
                return Err(bad(format!("`drawing` is not seen from {name}; leave `view` out, and points are placed as its own view sees them")));
            }
            d.frame = Some(frame);
        }
    }
    Ok(d)
}

pub(crate) fn view_port() -> PortSpec {
    port("view", ValueType::Text, ParamAccess::Item, Some(json!("auto")), "How points of the model land on the drawing: `auto` places them as the view of `drawing` sees them, or by x and y without one. For an elevation made of blocks alone name its view (`front`, `right`, ...), and 3D points find their place on it")
}

pub(crate) struct InsertBlocksNode;
impl NodeOp for InsertBlocksNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "insert_blocks".into(),
            category: "drawing".into(),
            description: "Put a block on a drawing at every point, turned, scaled or mirrored, with its attributes filled in: equipment on plans and elevations, symbols. In DXF these are real block inserts whose attributes can be edited and listed. Points are points of the model, so the same ones serve the plan and the elevations. Attributes keep reading from below or from the right however a block is turned or mirrored.".into(),
            inputs: vec![
                port("block", ValueType::Drawing, ParamAccess::List, None, "The block, from `equipment_blocks`, `drawing_block` or `dxf_block`; or one per point (the last repeats)"),
                port("points", ValueType::Point, ParamAccess::List, None, "Where its insertion point goes"),
                port("angles_deg", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "Turned counterclockwise on the drawing, one per point (the last repeats)"),
                port("scales", ValueType::Number, ParamAccess::List, Some(json!(1.0)), "How many times bigger, one per point (the last repeats)"),
                port("mirror", ValueType::Bool, ParamAccess::List, Some(json!(false)), "Turned over left to right before it is turned round, one per point (the last repeats): for the handed one of a pair"),
                optional_port("values", ValueType::Text, ParamAccess::List, "What the attributes say, one line per point, or one line for all: `ID=SP-01; MODEL=X12`. A line without a tag (`SP-01`) fills the first attribute; attributes not named keep their value"),
                port("layer", ValueType::Text, ParamAccess::Item, Some(json!("")), LAYER),
                port("color", ValueType::Int, ParamAccess::Item, Some(json!(0)), "AutoCAD colour index the blocks are put in, 1 to 255 (1 red, 5 blue): a new layer gets it, and on a layer of another colour it is the blocks' own. What a block draws in colours of its own keeps them. 0 goes by the layer"),
                port("on_paper", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "The block is drawn in paper millimetres and keeps that size at every plot scale: for symbols. Those of `title_symbol` and `elevation_symbol` always do"),
                optional_port("drawing", ValueType::Drawing, ParamAccess::Item, "The drawing to put them on: a plan, elevation or sheet; without one they make a drawing of their own"),
                view_port(),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with the blocks on it")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["block", "points", "angles_deg", "scales", "mirror", "layer", "on_paper", "view", "color"];
        per_branch_with(inputs, &ports, &["values", "drawing"], &["drawing"], |b, optional| {
            let blocks: Vec<&Drawing> = b[0].iter().map(Value::as_drawing).collect::<Result<_, _>>()?;
            if blocks.is_empty() {
                return Err(bad("nothing is wired to `block`, or its list is empty: an `equipment_blocks` node only fills the outputs its `views` name"));
            }
            let mut drawing = host(optional[1], b[7])?;
            let color = whole(single_item(b[8], "color")?, "color")?;
            let color = u8::try_from(color).map_err(|_| bad(format!("color must be from 1 to 255, or 0 for the block's own, got {color}")))?;
            let put = Placing {
                color: (color > 0).then_some(color),
                points: drawing.points_on(&points(b[1])?),
                angles_deg: numbers(b[2])?,
                scales: numbers(b[3])?,
                mirror: b[4].iter().map(Value::as_bool).collect::<Result<_, _>>()?,
                layer: given(b[5], "layer")?,
                on_paper: flag(b[6], "on_paper")?,
                values: texts(optional[0])?,
            };
            drawing.place_blocks(&blocks, &put)?;
            Ok(vec![vec![Value::Drawing(drawing)]])
        })
    }
}

#[cfg(test)]
mod tests;
