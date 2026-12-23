//! From a design to the workshop: `parts_list` lists the members of a building with lengths and
//! weights, `cutting_sheets` lays panels flat on sheets of material. The work is done by
//! `algo_core::fabrication`.

use std::collections::BTreeMap;

use algo_core::fabrication::{CuttingJob, CuttingSpec, PanelStock, Turning, member_parts, plan_cutting};
use algo_core::{Building, CoreError, DataPath, DataTree, Polyline, Value, ValueType};
use glam::DVec2;
use serde_json::json;

use crate::nodes::{numbers, one_or_each, require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Everything in a tree as one list. One node makes one job, so its labels never repeat.
fn all(inputs: &Outputs, name: &str) -> Result<Vec<Value>, CoreError> {
    Ok(require_input(inputs, name)?.iter_items().cloned().collect())
}

fn all_numbers(inputs: &Outputs, name: &str) -> Result<Vec<f64>, CoreError> {
    numbers(&all(inputs, name)?)
}

fn number(inputs: &Outputs, name: &str) -> Result<f64, CoreError> {
    single_item(&all(inputs, name)?, name)?.as_number()
}

/// One value per item of `counts`, back in the branches they were counted in.
fn in_branches(counts: &[(DataPath, usize)], values: impl IntoIterator<Item = Value>) -> DataTree<Value> {
    let mut values = values.into_iter();
    let mut tree = DataTree::new();
    for (path, n) in counts {
        tree.insert_branch(path.clone(), values.by_ref().take(*n).collect());
    }
    tree
}

fn one(value: Value) -> DataTree<Value> {
    DataTree::singleton(value)
}

pub(crate) struct PartsListNode;
impl NodeOp for PartsListNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "parts_list".into(),
            category: "fabrication".into(),
            description: "List the beams, columns and braces of a building for the workshop: export `table` with `--out parts.csv` for a spreadsheet. Members of the same kind, section, material and length (within 0.5 mm) are one part with a mark (M1, M2, ...), a quantity, its length, weight and outside surface, and the names of the members it is for, as an IFC file of the same building calls them. Lengths run along the centre lines from joint to joint: the real cut is usually shorter, so set `end_trim_mm` once the joints are known, and the table gets a cut length. Walls and slabs are not listed. All buildings wired in make one list.".into(),
            inputs: vec![
                port("building", ValueType::Building, ParamAccess::Tree, None, "The building, from `building_frame` or `building_join`; several make one list (use `merge_lists` to join wires)"),
                port("end_trim_mm", ValueType::Number, ParamAccess::Tree, Some(json!(0.0)), "Cut off each end of a member, in mm, to make room at the joints, such as half the column a beam runs into; negative adds length. One for all members, or one per member in the building's order, that of `building_frame.kinds`. 0 for all leaves the cut length out of the table"),
            ],
            outputs: vec![
                out_port("table", ValueType::Text, "The list as CSV, one line per part: mark, quantity, kind, section, material, centre_line_mm, cut_length_mm, weight_each_kg, total_length_m, total_weight_kg, surface_m2 (outside, for paint), members"),
                out_port("marks", ValueType::Text, "Each member's part, such as M3, in the order of `building_frame.kinds`"),
                out_port("lengths_mm", ValueType::Number, "Each member's length less its trims, in the same order"),
                out_port("total_kg", ValueType::Number, "Weight of all parts"),
                out_port("key", ValueType::Drawing, "The members' centre lines with their marks, seen from a corner"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let tree = require_input(inputs, "building")?;
        let buildings: Vec<&Building> = tree.iter_items().map(Value::as_building).collect::<Result<_, _>>()?;
        let mut counts = Vec::new();
        for (path, items) in tree.branches() {
            let n = items.iter().map(|b| Ok(b.as_building()?.members.len())).sum::<Result<usize, CoreError>>()?;
            counts.push((path.clone(), n));
        }
        let list = member_parts(&buildings, &all_numbers(inputs, "end_trim_mm")?)?;
        let part = |i: &usize| &list.parts[*i];
        let marks = in_branches(&counts, list.part_of.iter().map(|i| Value::Text(part(i).mark.clone())));
        let lengths = in_branches(&counts, list.part_of.iter().map(|i| Value::Number(part(i).cut_mm)));
        Ok([
            ("table", one(Value::Text(list.table.clone()))),
            ("marks", marks),
            ("lengths_mm", lengths),
            ("total_kg", one(Value::Number(list.total_kg()))),
            ("key", one(Value::Drawing(list.key.clone()))),
        ]
        .map(|(n, t)| (n.to_string(), t))
        .into())
    }
}

pub(crate) struct CuttingSheetsNode;
impl NodeOp for CuttingSheetsNode {
    fn meta(&self) -> NodeMeta {
        let each = "one for all panels, or one per panel";
        NodeMeta {
            op: "cutting_sheets".into(),
            category: "fabrication".into(),
            description: "Lay panels flat at real size and pack them on sheets of plywood, glass or metal, each with a label that leads back to its place: export `drawing` with `--out sheets.dxf` for the cutter and `table` with `--out panels.csv` for a spreadsheet. Wire in `surface_panels.outlines` and `surface_panels.openings`, or any flat closed curves. A panel that isn't flat has no true size on a sheet, so it is left out, and the table, the drawing and `left_out` say so: set `flat` on `surface_panels`, or use triangles. Parts are packed by their outline (one with a hollow by the convex outline around it), turned but never turned over: you see the side the panel's normal points to. On each part an arrow before the label points to its top in the design. Layers: `CUT` for outlines, `CUT-HOLES` for openings, `LABELS` for marks made of single lines that can be engraved, `SHEET` and `NOTES` for reading only. The cutter's own width is not taken off: leave it to the machine, and give it room with `spacing_mm`. All panels wired in make one job.".into(),
            inputs: vec![
                port("outlines", ValueType::Curve, ParamAccess::Tree, None, "Closed outline of each panel, such as `surface_panels.outlines`, counterclockwise as you look at the side that lies up on the sheet"),
                optional_port("holes", ValueType::Curve, ParamAccess::Tree, "Closed outlines cut out of the panels, such as `surface_panels.openings`; each goes to the panel it lies in"),
                optional_port("labels", ValueType::Text, ParamAccess::Tree, "A label per panel (A to Z, digits and - _ . , : / + = # ( ) ?); left out, they are numbered P1, P2, ... in the panels' order"),
                port("sheet_width_mm", ValueType::Number, ParamAccess::Item, Some(json!(2440.0)), "Width of a sheet of material (its grain runs this way)"),
                port("sheet_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(1220.0)), "Height of a sheet of material"),
                port("margin_mm", ValueType::Number, ParamAccess::Item, Some(json!(10.0)), "Kept free along the edges of the sheet"),
                port("spacing_mm", ValueType::Number, ParamAccess::Item, Some(json!(10.0)), "Kept free between parts, at least the width of the cut"),
                port("turning", ValueType::Text, ParamAccess::Item, Some(json!("free")), "`free` turns parts to pack them best, `quarter` only by quarter turns, `grain` keeps each part's up direction along the width of the sheet"),
                port("flat_tolerance_mm", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "A panel with a corner further than this from one plane is left out"),
                port("material", ValueType::Text, ParamAccess::Tree, Some(json!("")), &format!("Material for the table and the sheets, e.g. \"Plywood\"; {each}. Each sheet holds one material and thickness")),
                port("thickness_mm", ValueType::Number, ParamAccess::Tree, Some(json!(0.0)), &format!("Thickness of the material; {each}. 0 leaves it and the weight out")),
                port("density_kg_m3", ValueType::Number, ParamAccess::Tree, Some(json!(0.0)), &format!("Density for the weights, e.g. steel 7850, aluminium 2700, glass 2500, plywood 600; {each}. 0 leaves the weight out")),
                port("label_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(40.0)), "Height of the labels on the parts; smaller where there is no room"),
                port("model_unit_m", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Length of one model unit in metres: 1 for metres, 0.001 for millimetres"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "The sheets with the parts on them, at real size in mm"),
                out_port("table", ValueType::Text, "CSV, one line per panel: label, sheet, length_mm and width_mm (of the smallest rectangle around it), area_m2, thickness_mm, material, weight_kg, off_flat_mm, left_out_because"),
                out_port("key", ValueType::Drawing, "Where each part goes: the panels in place with their labels, seen from the top, front, right, back, left and bottom, each panel in the view it faces; left-out ones on layer `KEY-LEFT-OUT`"),
                out_port("labels", ValueType::Text, "Each panel's label, in the branches of `outlines`"),
                out_port("sheet_numbers", ValueType::Int, "The sheet each panel is on, from 1; 0 for one left out"),
                out_port("left_out", ValueType::Text, "The label of each panel that is on no sheet, with the reason"),
                out_port("sheet_count", ValueType::Int, "How many sheets it takes"),
                out_port("used", ValueType::Number, "Share of each sheet's area that ends up as parts, 0 to 1"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let given = |name: &str| -> Result<Vec<Value>, CoreError> {
            if inputs.contains_key(name) { all(inputs, name) } else { Ok(Vec::new()) }
        };
        let texts = |values: Vec<Value>| values.iter().map(|v| v.as_text().map(str::to_string)).collect::<Result<Vec<_>, _>>();
        let (outlines, holes) = (all(inputs, "outlines")?, given("holes")?);
        let curves = |values: &'_ [Value]| values.iter().map(|v| v.as_curve().cloned()).collect::<Result<Vec<Polyline>, _>>();
        let (outlines, holes) = (curves(&outlines)?, curves(&holes)?);
        let n = outlines.len();
        if n == 0 {
            return Err(bad("nothing is wired to `outlines`, or its list is empty"));
        }

        let materials = one_or_each(texts(all(inputs, "material")?)?, n, "material")?;
        let thicknesses = one_or_each(all_numbers(inputs, "thickness_mm")?, n, "thickness_mm")?;
        let densities = one_or_each(all_numbers(inputs, "density_kg_m3")?, n, "density_kg_m3")?;
        let stock: Vec<PanelStock> = materials
            .into_iter()
            .zip(thicknesses)
            .zip(densities)
            .map(|((m, thickness_mm), density_kg_m3)| PanelStock { material: m.trim().to_string(), thickness_mm, density_kg_m3 })
            .collect();
        let turning = all(inputs, "turning")?;
        let turning = single_item(&turning, "turning")?.as_text()?;
        let turning = Turning::from_name(turning)
            .ok_or_else(|| bad(format!("unknown turning '{turning}'; use {}", Turning::NAMES.join(", "))))?;
        let spec = CuttingSpec {
            unit_m: number(inputs, "model_unit_m")?,
            sheet_mm: DVec2::new(number(inputs, "sheet_width_mm")?, number(inputs, "sheet_height_mm")?),
            margin_mm: number(inputs, "margin_mm")?,
            spacing_mm: number(inputs, "spacing_mm")?,
            turning,
            flat_tolerance_mm: number(inputs, "flat_tolerance_mm")?,
            label_mm: number(inputs, "label_height_mm")?,
        };
        let labels = texts(given("labels")?)?;
        let (outlines, holes): (Vec<&Polyline>, Vec<&Polyline>) = (outlines.iter().collect(), holes.iter().collect());
        let plan = plan_cutting(&CuttingJob { outlines: &outlines, holes: &holes, labels: &labels, stock: &stock }, &spec)?;

        let counts: Vec<(DataPath, usize)> =
            require_input(inputs, "outlines")?.branches().iter().map(|(p, items)| (p.clone(), items.len())).collect();
        let labels = in_branches(&counts, plan.panels.iter().map(|p| Value::Text(p.label.clone())));
        let sheets = in_branches(&counts, plan.panels.iter().map(|p| Value::Int(p.sheet.unwrap_or(0) as i64)));
        let left_out =
            plan.panels.iter().filter(|p| p.sheet.is_none()).map(|p| Value::Text(format!("{}: {}", p.label, p.problem))).collect();
        Ok([
            ("drawing", one(Value::Drawing(plan.drawing))),
            ("table", one(Value::Text(plan.table))),
            ("key", one(Value::Drawing(plan.key))),
            ("labels", labels),
            ("sheet_numbers", sheets),
            ("left_out", DataTree::from_list(left_out)),
            ("sheet_count", one(Value::Int(plan.sheets.len() as i64))),
            ("used", DataTree::from_list(plan.sheets.iter().map(|s| Value::Number(s.used)).collect())),
        ]
        .map(|(n, t)| (n.to_string(), t))
        .into())
    }
}

#[cfg(test)]
mod tests;
