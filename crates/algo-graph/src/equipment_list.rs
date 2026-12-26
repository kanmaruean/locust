//! `equipment_list` counts the devices the sheets of a drawing show, for a CSV table and for legends,
//! and `drawing_on_sheets` puts such legends on the finished sheets. The work is done by
//! `algo_core::drawing`.

use std::collections::BTreeMap;

use algo_core::drawing::{CountSpec, EquipmentLine, equipment_list, matches_name};
use algo_core::{CoreError, DataPath, DataTree, Drawing, Value, ValueType};
use serde_json::json;

use crate::drawing::{bad, flag, number, texts};
use crate::nodes::{require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

/// Everything wired to a port as one list; empty when nothing is. One node makes one list, so nothing
/// is counted twice.
fn all(inputs: &Outputs, name: &str) -> Vec<Value> {
    inputs.get(name).map(|t| t.iter_items().cloned().collect()).unwrap_or_default()
}

fn words(inputs: &Outputs, name: &str) -> Result<Vec<String>, CoreError> {
    Ok(texts(&all(inputs, name))?.iter().map(|t| t.trim().to_string()).filter(|t| !t.is_empty()).collect())
}

/// `NAME: what about it`, for a port called `port`.
fn named(inputs: &Outputs, port: &str, example: &str) -> Result<Vec<(String, String)>, CoreError> {
    let split = |t: &String| {
        let parts = t.split_once(':').map(|(name, more)| (name.trim().to_string(), more.trim().to_string()));
        parts.filter(|p| !p.0.is_empty() && !p.1.is_empty()).ok_or_else(|| {
            bad(format!("`{port}` needs a name, a colon and what belongs to it, such as `{example}`; got '{t}'"))
        })
    };
    words(inputs, port)?.iter().map(split).collect()
}

fn list(values: impl IntoIterator<Item = Value>) -> DataTree<Value> {
    DataTree::from_list(values.into_iter().collect())
}

pub(crate) struct EquipmentListNode;
impl NodeOp for EquipmentListNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "equipment_list".into(),
            category: "drawing".into(),
            description: "Count the devices on a set of sheets: export `table` with `--out equipment.csv`, and wire the other outputs into `drawing_legend`. The counts follow whenever the layout changes. A device is a block from `insert_blocks` or a DXF file. With sheets (`drawing_layout`) the devices counted are those their viewports show, by the middle of the block and with the viewport's frozen layers left out; without sheets, all of the drawing. One block in the model is one device, however many viewports and sheets show it. Blocks of one device from several sides, such as `SPEAKER-TOP` on the plan and `SPEAKER-FRONT` on an elevation, are one device when they have the same ID (attribute `ID`). Those without an ID are counted on the plan only, or on the first side there is, so elevations never add to them. What lies on the paper itself, such as legends and title blocks, never counts. For a legend on every sheet with that sheet's own numbers, wire `sheet_symbols`, `sheet_descriptions` and `sheet_quantities` into one `drawing_legend`, and that and `sheet_names` into `drawing_on_sheets`. Read `notes`: it says what was left out or could be meant otherwise.".into(),
            inputs: vec![
                port("drawing", ValueType::Drawing, ParamAccess::Tree, None, "The finished drawing with its sheets, or the plans and elevations before they are framed; several make one list"),
                optional_port("blocks", ValueType::Text, ParamAccess::Tree, "The blocks that are devices, by the name of the block or of the equipment; `*` stands for any letters (`SPEAKER*`). Other blocks are looked into, so devices inside a room's block are found. Unwired: every block of the model is a device, with all that is in it"),
                optional_port("skip_blocks", ValueType::Text, ParamAccess::Tree, "Blocks that don't count, nor anything inside them, such as `DOOR*` of an imported plan"),
                port("in_references", ValueType::Bool, ParamAccess::Tree, Some(json!(false)), "Count blocks of external references (`drawing_xref`) too, as Locust knows them from their DXF copy. One reference put in several places counts once"),
                optional_port("same_device", ValueType::Text, ParamAccess::Tree, "Blocks that show one device from several sides under names of their own, as `NAME: block, block`: `DISPLAY: TV55_PLAN, TV55_ELEV*`. The first there is on the drawing is the one that counts for those without an ID. Not needed for blocks of `equipment_blocks`"),
                port("view_suffixes", ValueType::Text, ParamAccess::Tree, Some(json!(["-TOP", "-FRONT", "-SIDE", "-BACK", "-BOTTOM"])), "Ends of block names that tell the side a device is seen from, the one that counts first, for blocks that came from a file. `-LEFT` and `-RIGHT` need not be given: they are views when the drawing has the device from another side too, and otherwise a handed pair, two devices"),
                port("id_tags", ValueType::Text, ParamAccess::Tree, Some(json!(["ID"])), "The attribute with a device's own number; of several the first a block has. One with a `?` in it, such as `SP-?`, or that every block has alike, is as good as none"),
                port("kind_tags", ValueType::Text, ParamAccess::Tree, Some(json!(["MODEL"])), "Attributes that tell kinds of one device apart: each gets a column, and devices that differ in one a line of their own"),
                optional_port("descriptions", ValueType::Text, ParamAccess::Tree, "What to call each device, in the order to list them, as `NAME: words`: `SPEAKER: Wall loudspeaker <MODEL>`, where `<MODEL>` is filled in from the attribute. Others follow by their names"),
            ],
            outputs: vec![
                out_port("table", ValueType::Text, "The list as CSV, one line per kind of device: equipment, description, a column for each of `kind_tags`, quantity, how many each sheet shows (a device on two sheets is in both columns, but once in the quantity), ids"),
                out_port("names", ValueType::Text, "The name of each kind of device, such as SPEAKER"),
                out_port("symbols", ValueType::Drawing, "Its block without attributes, for `drawing_legend`"),
                out_port("descriptions", ValueType::Text, "What it is called, for `drawing_legend`"),
                out_port("quantities", ValueType::Int, "How many there are in all, for `drawing_legend`"),
                out_port("total", ValueType::Int, "How many devices there are of all kinds"),
                out_port("sheet_names", ValueType::Text, "The sheets with devices on them, each in a branch of its own"),
                out_port("sheet_symbols", ValueType::Drawing, "The symbols of what each of these sheets shows, a branch for each"),
                out_port("sheet_descriptions", ValueType::Text, "What they are called, in the same branches"),
                out_port("sheet_quantities", ValueType::Int, "How many of them that sheet shows, in the same branches"),
                out_port("notes", ValueType::Text, "What was left out, and what could be meant otherwise"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let same_device = named(inputs, "same_device", "DISPLAY: TV55_PLAN, TV55_ELEV")?;
        let patterns = |t: &str| t.split(',').map(|p| p.trim().to_string()).filter(|p| !p.is_empty()).collect();
        let spec = CountSpec {
            blocks: words(inputs, "blocks")?,
            skip_blocks: words(inputs, "skip_blocks")?,
            in_references: flag(&all(inputs, "in_references"), "in_references")?,
            same_device: same_device.into_iter().map(|(name, blocks)| (name, patterns(&blocks))).collect(),
            view_suffixes: words(inputs, "view_suffixes")?,
            id_tags: words(inputs, "id_tags")?,
            kind_tags: words(inputs, "kind_tags")?,
            descriptions: named(inputs, "descriptions", "SPEAKER: Wall loudspeaker")?,
        };
        let drawings: Vec<&Drawing> = require_input(inputs, "drawing")?.iter_items().map(Value::as_drawing).collect::<Result<_, _>>()?;
        if drawings.is_empty() {
            return Err(bad("nothing is wired to `drawing`, or its list is empty"));
        }
        let found = equipment_list(&drawings, &spec)?;
        let lines = &found.lines;
        let symbol = |l: &EquipmentLine| Value::Drawing(l.symbol.clone());
        let description = |l: &EquipmentLine| Value::Text(l.description.clone());
        let count = |n: usize| Value::Int(n as i64);
        let by_sheet = |of: &dyn Fn(&EquipmentLine, usize) -> Value| {
            let mut tree = DataTree::new();
            for n in 0..found.sheets.len() {
                let there = lines.iter().filter(|l| l.on_sheets[n] > 0).map(|l| of(l, l.on_sheets[n]));
                tree.insert_branch(DataPath::new(vec![n]), there.collect());
            }
            tree
        };
        let mut names = DataTree::new();
        for (n, name) in found.sheets.iter().enumerate() {
            names.insert_branch(DataPath::new(vec![n]), vec![Value::Text(name.clone())]);
        }
        Ok([
            ("table", DataTree::singleton(Value::Text(found.table()))),
            ("names", list(lines.iter().map(|l| Value::Text(l.name.clone())))),
            ("symbols", list(lines.iter().map(symbol))),
            ("descriptions", list(lines.iter().map(description))),
            ("quantities", list(lines.iter().map(|l| count(l.quantity)))),
            ("total", DataTree::singleton(count(found.total()))),
            ("sheet_names", names),
            ("sheet_symbols", by_sheet(&|l, _| symbol(l))),
            ("sheet_descriptions", by_sheet(&|l, _| description(l))),
            ("sheet_quantities", by_sheet(&|_, n| count(n))),
            ("notes", list(found.notes.iter().cloned().map(Value::Text))),
        ]
        .map(|(n, t)| (n.to_string(), t))
        .into())
    }
}

pub(crate) struct DrawingOnSheetsNode;
impl NodeOp for DrawingOnSheetsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_on_sheets".into(),
            category: "drawing".into(),
            description: "Put something on the paper of sheets that are finished, over what is there: legends filled in from the sheets themselves by `equipment_list`, a table, a stamp. Keep room for a legend in the column of `title_block_side` with its `legend_height_mm`, and give the `drawing_legend` the `legend_corner` as its `top_left`.".into(),
            inputs: vec![
                port("drawing", ValueType::Drawing, ParamAccess::Tree, None, "The drawing with its sheets, from the last `drawing_layout`"),
                port("put", ValueType::Drawing, ParamAccess::Tree, None, "What to put on them, in paper mm from the paper's lower left corner: one drawing for each of `sheets`, or one for all"),
                optional_port("sheets", ValueType::Text, ParamAccess::Tree, "The names of the sheets, such as `sheet_names` of `equipment_list`; `*` stands for any letters. Unwired: all sheets"),
                port("room_height_mm", ValueType::Number, ParamAccess::Tree, Some(json!(0.0)), "The height there is room for, such as `legend_height_mm` of `title_block_side`: anything higher is refused instead of running over what is under it. 0 for no limit"),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with these on its sheets; export it with `--out set.dxf` or `set.pdf`")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let given = all(inputs, "drawing");
        let mut drawing = single_item(&given, "drawing")?.as_drawing()?.clone();
        let put = all(inputs, "put");
        let put: Vec<&Drawing> = put.iter().map(Value::as_drawing).collect::<Result<_, _>>()?;
        let mut sheets = words(inputs, "sheets")?;
        let room = number(&all(inputs, "room_height_mm"), "room_height_mm")?;
        if !(room.is_finite() && room >= 0.0) {
            return Err(bad(format!("room_height_mm must be 0 or more, got {room}")));
        }
        if drawing.layouts.is_empty() {
            return Err(bad("the drawing has no sheets to put anything on: add them with `drawing_layout`"));
        }
        if put.is_empty() {
            return Err(bad("nothing is wired to `put`, or its list is empty"));
        }
        if sheets.is_empty() {
            if put.len() > 1 {
                return Err(bad(format!("{} drawings to put on sheets, and no `sheets` to say which goes where", put.len())));
            }
            sheets.push("*".into());
        }
        if put.len() != 1 && put.len() != sheets.len() {
            return Err(bad(format!("{} drawings for {} `sheets`; give one for each, or one for all", put.len(), sheets.len())));
        }
        for (i, sheet) in sheets.iter().enumerate() {
            let d = put.get(i).unwrap_or(&put[0]);
            let on: Vec<usize> = (0..drawing.layouts.len()).filter(|n| matches_name(sheet, &drawing.layouts[*n].name)).collect();
            if on.is_empty() {
                let names: Vec<&str> = drawing.layouts.iter().map(|l| l.name.as_str()).collect();
                return Err(bad(format!("there is no sheet '{sheet}'; the sheets are {}", names.join(", "))));
            }
            if let Some((lo, hi)) = d.bounds()
                && room > 0.0
                && hi.y - lo.y > room + 0.01
            {
                return Err(bad(format!(
                    "what goes on sheet {} is {} mm high, and there is room for {room}: make the room higher (`legend_height_mm` of `title_block_side`), or its texts and symbols smaller",
                    drawing.layouts[on[0]].name,
                    ((hi.y - lo.y) * 10.0).ceil() / 10.0
                )));
            }
            on.into_iter().try_for_each(|n| drawing.put_on_sheet(n, d))?;
        }
        Ok([("drawing".to_string(), DataTree::singleton(Value::Drawing(drawing)))].into())
    }
}

#[cfg(test)]
mod tests;
