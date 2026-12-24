//! DXF nodes: files read as drawings and blocks, and references to drawings that stay in files of
//! their own. The work is done by `algo_core::drawing`.

use std::collections::BTreeMap;
use std::sync::Arc;

use algo_core::drawing::{
    Block, DxfImport, DxfOptions, Insert, Layer, Linetype, Link, Shape, clip_outline, layer_name, read_dxf_with,
};
use algo_core::import::file_bytes;
use algo_core::{CoreError, DataTree, Drawing, Value, ValueType};
use glam::DVec2;
use serde_json::json;

use crate::drawing::{bad, flag, number, texts};
use crate::finish::{per_branch_with, points};
use crate::import::{Cache, file_text, scale_of};
use crate::lists::whole;
use crate::nodes::{numbers, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

/// The units a file can be told to be in.
const NAMED_UNITS: [&str; 5] = ["mm", "cm", "m", "inch", "foot"];

static CACHE: Cache<DxfImport> = Cache::new();

fn count(n: usize, one: &str, more: &str) -> String {
    format!("{n} {}", if n == 1 { one } else { more })
}

/// What was read, and what is worth knowing about it.
fn report(read: &DxfImport, asked: bool) -> String {
    let d = &read.drawing;
    let unit = match (asked, read.unit_known) {
        (true, _) => format!("read in {}, as `unit` says", read.unit),
        (false, true) => format!("in {}", read.unit),
        (false, false) => "its unit is not set, so mm are taken; if sizes come out wrong, give the right one in `unit`".into(),
    };
    let mut lines = vec![
        format!("DXF for {}; {unit}", read.version),
        format!(
            "{} in the model, {}, {}",
            count(d.entities.len(), "entity", "entities"),
            count(read.blocks.len(), "named block", "named blocks"),
            count(d.layers.len(), "layer", "layers")
        ),
    ];
    if let Some((lo, hi)) = d.bounds() {
        let size = hi - lo;
        lines.push(format!("the model is {:.0} x {:.0} mm, from ({:.0}, {:.0}) to ({:.0}, {:.0})", size.x, size.y, lo.x, lo.y, hi.x, hi.y));
    }
    if read.base != DVec2::ZERO {
        lines.push(format!("its insertion base point is ({}, {}): wire `base` to that of `drawing_xref`, or the reference is shown that far off", read.base.x, read.base.y));
    }
    let hidden = |what: &str, is: fn(&Layer) -> bool| {
        let names: Vec<&str> = d.layers.iter().filter(|l| is(l)).map(|l| l.name.as_str()).collect();
        (!names.is_empty()).then(|| format!("{what} in the file, and so not shown: {}", names.join(", ")))
    };
    lines.extend(hidden("layers frozen", |l| l.frozen));
    lines.extend(hidden("layers turned off", |l| l.off && !l.frozen));
    lines.extend(read.notes.iter().cloned());
    lines.join("\n")
}

pub(crate) struct ImportDxfNode;
impl NodeOp for ImportDxfNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "import_dxf".into(),
            category: "import".into(),
            description: "Read a DXF file (text or binary, release 12 to 2018) as a 2D drawing seen from the top, in mm: a floor plan to show where its DWG is referenced (wire `drawing` to `drawing_xref`), or equipment blocks to put on a drawing (wire `blocks` to `dxf_block`). Layers, colours, line types, blocks with attributes, hatches and Thai text come in; dimensions, tables and leaders come in as the lines and text they show. DWG files can't be read: save a DXF copy from the CAD program (SAVEAS, or DXFOUT), or convert one with LibreDWG's free `dwg2dxf`. `report` says what was left out. Give the file with `--file NODE.file=plan.dxf` on `locust eval`, `validate`, `render`, `optimize` or `preview`, the MCP `files` argument, or the Open file button in the preview.".into(),
            inputs: vec![
                port("file", ValueType::Text, ParamAccess::Item, Some(json!("")), "The DXF file's contents: its text, or a `data:...;base64,` URL for a binary file (as `--file` gives it)"),
                port("unit", ValueType::Text, ParamAccess::Item, Some(json!("auto")), "The unit the file is drawn in: `mm`, `cm`, `m`, `inch` or `foot`. `auto` goes by the file, and takes mm where the file doesn't say"),
                port("scale", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Multiplies every coordinate after the unit is converted to mm"),
                optional_port("layers", ValueType::Text, ParamAccess::List, "Read only what lies on these layers; `*` stands for any letters (`A-*`). Unwired: all"),
                optional_port("skip_layers", ValueType::Text, ParamAccess::List, "Leave out what lies on these layers, such as `*FURNITURE*`"),
                port("annotative", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Show annotative texts, dimensions and blocks. AutoCAD shows each only in views of the scales it was made for, and Locust in all of them: try false when a plan shows more text than its plot from CAD does (`report` counts them)"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "The file's model, with its blocks in place"),
                out_port("blocks", ValueType::Drawing, "Every named block of the file, used in its model or not: wire them to `dxf_block` to pick one"),
                out_port("block_names", ValueType::Text, "Their names, in the same order"),
                out_port("layers", ValueType::Text, "The names of the layers"),
                out_port("base", ValueType::Point, "The point of the file that lands where it is referenced (INSBASE in CAD), nearly always 0,0: for `base` of `drawing_xref`"),
                out_port("dimension_styles", ValueType::Text, "The names of its dimension styles, for `style` of `drawing_dimensions` with this node's `drawing` as `style_from`"),
                out_port("report", ValueType::Text, "What was read: version, unit, size, and anything left out or changed"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let outs = ["drawing", "blocks", "block_names", "layers", "base", "dimension_styles", "report"];
        per_branch_with(inputs, &["file", "unit", "scale", "annotative"], &["layers", "skip_layers"], &outs, |b, optional| {
            let text = file_text(single_item(b[0], "file")?)?;
            let name = single_item(b[1], "unit")?.as_text()?.trim().to_ascii_lowercase();
            let unit = match name.as_str() {
                "" | "auto" => None,
                n => Some(NAMED_UNITS.iter().find(|u| **u == n).copied().ok_or_else(|| {
                    bad(format!("unknown unit '{name}'; use auto, {}", NAMED_UNITS.join(", ")))
                })?),
            };
            let patterns = |values: &[Value]| -> Result<Vec<String>, CoreError> {
                Ok(texts(values)?.into_iter().filter(|t| !t.trim().is_empty()).collect())
            };
            let options = DxfOptions {
                unit,
                scale: scale_of(single_item(b[2], "scale")?)?,
                layers: patterns(optional[0])?,
                skip_layers: patterns(optional[1])?,
                annotative: flag(b[3], "annotative")?,
            };
            let read = CACHE.get_or(text, &format!("{options:?}"), || read_dxf_with(&file_bytes(text)?, &options))?;
            let names = read.drawing.layers.iter().map(|l| Value::Text(l.name.clone())).collect();
            Ok(vec![
                vec![Value::Drawing(read.drawing.clone())],
                read.blocks.iter().map(|b| Value::Drawing(Drawing::of_block(Arc::clone(b)))).collect(),
                read.blocks.iter().map(|b| Value::Text(b.name.clone())).collect(),
                names,
                vec![Value::Point(read.base.extend(0.0))],
                read.drawing.dim_styles.iter().map(|s| Value::Text(s.name.clone())).collect(),
                vec![Value::Text(report(&read, unit.is_some()))],
            ])
        })
    }
}

/// The name of a file without its folders and ending, in Windows' and everyone else's way.
fn stem(path: &str) -> &str {
    let file = path.rsplit(['/', '\\']).next().unwrap_or(path);
    file.rsplit_once('.').map_or(file, |(name, _)| name)
}

pub(crate) struct DrawingXrefNode;
impl NodeOp for DrawingXrefNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_xref".into(),
            category: "drawing".into(),
            description: "Reference a drawing that stays in a DWG file of its own (an external reference, or xref), such as the architect's floor plan under a layout: the DXF holds only the path, and CAD programs load the plan from it, always as it is now. Locust can't read DWG, so give it a DXF copy at `drawing` (from `import_dxf`) to show the plan in the preview, PNG, SVG and PDF and to know its layers; without one the reference is written all the same, but Locust shows nothing of it. Its layers are called `NAME|LAYER` here: freeze them in single viewports with `frozen_layers` of `drawing_layout` (`PLAN|*` is all of them). Lay it under drawings of your own with `drawing_model` and `apart` off.".into(),
            inputs: vec![
                port("path", ValueType::Text, ParamAccess::Item, None, "The DWG file as the drawing should name it, best relative to the folder the DXF is saved in: `plan.dwg` beside it, `xref/plan.dwg`, `../plans/level-1.dwg`"),
                port("name", ValueType::Text, ParamAccess::Item, Some(json!("")), "What the reference is called; empty takes the file's name without its ending"),
                optional_port("drawing", ValueType::Drawing, ParamAccess::Item, "What Locust shows for it: the `drawing` of an `import_dxf` node with a DXF copy of the same file"),
                port("points", ValueType::Point, ParamAccess::List, Some(json!([[0.0, 0.0, 0.0]])), "Where its origin goes; several points place it several times, which is still one reference"),
                port("angle_deg", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "Turned counterclockwise, one per point (the last repeats)"),
                port("scale", ValueType::Number, ParamAccess::List, Some(json!(1.0)), "How many times bigger, one per point (the last repeats)"),
                port("overlay", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Leave it out when this drawing is itself referenced by another (overlay instead of attach)"),
                port("layer", ValueType::Text, ParamAccess::Item, Some(json!("")), "The layer the reference is put on, which shows what the file has on layer 0; freezing it hides the whole reference. Empty gives it one of its own, `XREF-NAME`"),
                port("color", ValueType::Int, ParamAccess::Item, Some(json!(0)), "Show all of it in one colour (AutoCAD index: 8 grey, 9 light grey, 250 to 255 greys), to stand back behind your own work; 0 keeps the colours of the file"),
                optional_port("lineweight_mm", ValueType::Number, ParamAccess::Item, "Draw all its lines this thick on paper, 0 to 2.11 mm (0.09 for a faint plan). Unwired: as in the file"),
                optional_port("base", ValueType::Point, ParamAccess::Item, "The point of the file that lands on each point, set in the file itself (INSBASE in CAD): the `base` of `import_dxf`. Unwired: its origin"),
                optional_port("clip", ValueType::Point, ParamAccess::List, "Show only this part of the file (XCLIP in CAD): two opposite corners of a rectangle, or the corners of an outline that nowhere bends inwards, in the file's own coordinates. The same for every point"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "The reference in place"),
                out_port("layers", ValueType::Text, "Its layers as they are called here, for `frozen_layers` of `drawing_layout`"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["path", "name", "points", "angle_deg", "scale", "overlay", "layer", "color"];
        per_branch_with(inputs, &ports, &["drawing", "lineweight_mm", "base", "clip"], &["drawing", "layers"], |b, optional| {
            let text = |slice, label| -> Result<String, CoreError> { Ok(single_item(slice, label)?.as_text()?.trim().to_string()) };
            let path = text(b[0], "path")?;
            if path.is_empty() || path.chars().any(char::is_control) {
                return Err(bad("`path` must name the DWG file to reference, as the drawing should find it: `../plans/level-1.dwg`, from the folder the DXF is saved in"));
            }
            if path.to_ascii_lowercase().ends_with(".dxf") {
                return Err(bad(format!("CAD programs reference DWG files, not DXF: name the DWG in `path`, and wire the DXF copy to `drawing` through an `import_dxf` node with `--file NODE.file={path}`")));
            }
            let name = Some(text(b[1], "name")?).filter(|n| !n.is_empty()).unwrap_or_else(|| stem(&path).to_string());
            let name = layer_name(&name);
            let color = whole(single_item(b[7], "color")?, "color")?;
            let color = u8::try_from(color).map_err(|_| bad(format!("color must be from 1 to 255, or 0 for the file's own, got {color}")))?;
            let color = (color > 0).then_some(color);
            let lineweight = match optional[1] {
                [] => None,
                w => {
                    let mm = number(w, "lineweight_mm")?;
                    if !(0.0..=2.11).contains(&mm) {
                        return Err(bad(format!("lineweight_mm must be from 0 to 2.11, got {mm}")));
                    }
                    Some((mm * 100.0).round() as u16)
                }
            };
            let base = match optional[2] {
                [] => DVec2::ZERO,
                p => single_item(p, "base")?.as_point()?.truncate(),
            };
            let shown = match optional[0] {
                [] => Drawing::default(),
                d => Drawing { layouts: Vec::new(), ..single_item(d, "drawing")?.as_drawing()?.clone() },
            };
            let clip = match optional[3] {
                [] => None,
                p => Some(clip_outline(&points(p)?.iter().map(|p| p.truncate()).collect::<Vec<_>>()).map_err(|e| bad(format!("`clip`: {e}")))?),
            };
            let at = points(b[2])?;
            let (angles, scales) = (numbers(b[3])?, numbers(b[4])?);
            for (port, n) in [("angle_deg", angles.len()), ("scale", scales.len())] {
                if n == 0 || n > at.len().max(1) {
                    return Err(bad(format!("{n} `{port}` for {}; give one for each, or one for all", count(at.len(), "point", "points"))));
                }
            }
            if let Some(s) = scales.iter().find(|s| !s.is_finite() || **s <= 0.0) {
                return Err(bad(format!("`scale` must be more than 0, got {s}")));
            }
            let layer = Some(text(b[6], "layer")?).filter(|l| !l.is_empty()).unwrap_or_else(|| format!("XREF-{name}"));

            let link = Link { path, overlay: flag(b[5], "overlay")?, color, lineweight };
            let block = Arc::new(Block::new(name.as_str(), base, shown, Vec::new()).linked(link));
            let mut out = Drawing::default();
            let layer = out.layer(Layer::new(layer_name(&layer), color.unwrap_or(7), Linetype::Continuous, lineweight.unwrap_or(25)));
            for (i, p) in at.iter().enumerate() {
                let nth = |list: &[f64]| list.get(i).or(list.last()).copied().unwrap_or_default();
                let insert = Insert { scale: DVec2::splat(nth(&scales)), angle: nth(&angles).to_radians(), clip: clip.clone(), ..Insert::new(Arc::clone(&block), p.truncate()) };
                out.push(layer, Shape::Insert(insert));
            }
            let layers = out.all_layers().into_iter().map(|l| Value::Text(l.name)).collect();
            Ok(vec![vec![Value::Drawing(out)], layers])
        })
    }
}

#[cfg(test)]
mod tests;
