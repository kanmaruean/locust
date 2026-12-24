//! Symbol nodes: view titles, elevation marks and section marks, as blocks whose texts can be
//! edited in CAD. The work is done by `algo_core::drawing`.

use std::collections::BTreeMap;

use algo_core::drawing::{Layer, MarkSizes, Pointer, SectionMark, TitleSizes, elevation_symbol, scale_text, symbol_layer, title_symbol};
use algo_core::{CoreError, DataTree, Drawing, Value, ValueType};
use glam::{DVec2, DVec3};
use serde_json::json;

use crate::annotate::line_of;
use crate::blocks::{host, view_port};
use crate::drawing::{bad, number, texts};
use crate::finish::{per_branch_with, points};
use crate::fonts::{font_port, letters, size_of, size_port};
use crate::lists::whole;
use crate::nodes::{numbers, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const DRAWING: &str = "The drawing to put it on: a plan or view in the model, or a sheet; without one the symbol is a drawing of its own, to use with `insert_blocks` or `drawing_sheet`";
const SHEETS: &str = "Number of the sheet it is on, in the lower half of the circle, one per symbol (the last repeats); leave out for a circle with the number alone";

fn layer_port() -> PortSpec {
    port("layer", ValueType::Text, ParamAccess::Item, Some(json!("SYMBOLS")), "Layer to put it on")
}

fn layer_of(slice: &[Value]) -> Result<Layer, CoreError> {
    Ok(symbol_layer(single_item(slice, "layer")?.as_text()?))
}

/// Numbers of symbols as they are written: `1`, `2`, ... when none are given.
fn numbered(given: &[Value], count: usize) -> Result<Vec<String>, CoreError> {
    let given = texts(given)?;
    match given.len() {
        0 => Ok((1..=count).map(|i| i.to_string()).collect()),
        n if n == count => Ok(given),
        n => Err(bad(format!("{n} items in `numbers` for {count} symbol(s); give one per symbol, or none to count from 1"))),
    }
}

/// The ports for the heights of the texts in a circle.
fn mark_ports() -> [PortSpec; 3] {
    [
        size_port("number_height_mm", "Height of the capitals of the number in the circle in mm, written exactly so; 0 goes by the size of the circle, and gets smaller where the number would not fit"),
        size_port("sheet_height_mm", "The same for the number of the sheet under it"),
        size_port("circle_lineweight_mm", "Thickness of the circle's line on paper in mm, such as 0.25 for one that stands out from thin lines; 0 for that of the layer"),
    ]
}

fn mark_sizes([number, sheet, line]: [&[Value]; 3]) -> Result<MarkSizes, CoreError> {
    let line = line_of(line, "circle_lineweight_mm")?;
    Ok(MarkSizes { number: size_of(number, "number_height_mm")?, sheet: size_of(sheet, "sheet_height_mm")?, line })
}

fn nth(list: &[String], i: usize) -> &str {
    list.get(i).or(list.last()).map_or("", String::as_str)
}

fn check_count(many: usize, port: &str, count: usize) -> Result<(), CoreError> {
    if many <= count { Ok(()) } else { Err(bad(format!("{many} items in `{port}` for {count} symbol(s); give one per symbol at most"))) }
}

/// The points symbols go to: those given, one per symbol, or none for a single one on its own.
fn places(given: &[Value], count: usize, drawing: &Drawing) -> Result<Option<Vec<DVec2>>, CoreError> {
    let given = points(given)?;
    match given.len() {
        0 if count == 1 => Ok(None),
        n if n == count => Ok(Some(drawing.points_on(&given))),
        n => Err(bad(format!("{n} points for {count} symbol(s); give one per symbol"))),
    }
}

pub(crate) struct TitleSymbolNode;
impl NodeOp for TitleSymbolNode {
    fn meta(&self) -> NodeMeta {
        let [number_height, sheet_height, circle_line] = mark_ports();
        NodeMeta {
            op: "title_symbol".into(),
            category: "drawing".into(),
            description: "The titles under the views of a drawing sheet: a circle with the number of the view (over the number of the sheet), and a line as long as the title needs, with the title over it and the scale under it. Each is a block sized in paper millimetres, with the attributes NUMBER, SHEET, TITLE and SCALE to edit in CAD. Works in the model at any plot scale and on sheets of paper.".into(),
            inputs: vec![
                port("titles", ValueType::Text, ParamAccess::List, None, "What each view shows, such as `STAGE ELEVATION`"),
                optional_port("numbers", ValueType::Text, ParamAccess::List, "Number of each view; counts from 1 when left out"),
                optional_port("sheets", ValueType::Text, ParamAccess::List, SHEETS),
                optional_port("scales", ValueType::Text, ParamAccess::List, "The scale of each view as it should read (the last repeats): `1:50` is written `SCALE 1:50`, other words such as `NTS` as they are; leave out for none"),
                optional_port("points", ValueType::Point, ParamAccess::List, "Where the left end of each title's line goes, a point of the drawing (paper millimetres on a sheet). One title without a point goes under the middle of `drawing`"),
                port("text_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(4.0)), "Height of the title's capitals on paper in mm; what is not given below keeps in proportion"),
                size_port("scale_height_mm", "Height of the capitals of the scale under it, written exactly so; 0 for 0.625 of the title's"),
                size_port("circle_mm", "Diameter of the circle on paper in mm; 0 for 3.25 times the height of the title"),
                number_height,
                sheet_height,
                circle_line,
                font_port(),
                layer_port(),
                optional_port("drawing", ValueType::Drawing, ParamAccess::Item, DRAWING),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with its titles")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let optional = ["numbers", "sheets", "scales", "points", "drawing"];
        let ports = ["titles", "text_height_mm", "layer", "font", "scale_height_mm", "circle_mm", "number_height_mm", "sheet_height_mm", "circle_lineweight_mm"];
        per_branch_with(inputs, &ports, &optional, &["drawing"], |b, optional| {
            let titles = texts(b[0])?;
            let numbers = numbered(optional[0], titles.len())?;
            let (sheets, scales) = (texts(optional[1])?, texts(optional[2])?);
            check_count(sheets.len(), "sheets", titles.len())?;
            check_count(scales.len(), "scales", titles.len())?;
            let mut drawing = host(optional[4], &[Value::Text("auto".into())])?;
            let (at, layer, font) = (places(optional[3], titles.len(), &drawing)?, layer_of(b[2])?, letters(b[3], "font")?);
            let sizes = TitleSizes {
                title: number(b[1], "text_height_mm")?,
                scale: size_of(b[4], "scale_height_mm")?,
                circle: size_of(b[5], "circle_mm")?,
                mark: mark_sizes([b[6], b[7], b[8]])?,
            };
            for (i, title) in titles.iter().enumerate() {
                let scale = scale_text(nth(&scales, i));
                let symbol = title_symbol(&numbers[i], nth(&sheets, i), title, &scale, &sizes, font)?;
                let at = at.as_ref().map_or_else(|| drawing.below_for(&symbol), |p| p[i]);
                drawing.add_symbol(symbol, at, &layer);
            }
            Ok(vec![vec![Value::Drawing(drawing)]])
        })
    }
}

pub(crate) struct ElevationSymbolNode;
impl NodeOp for ElevationSymbolNode {
    fn meta(&self) -> NodeMeta {
        let [number_height, sheet_height, circle_line] = mark_ports();
        NodeMeta {
            op: "elevation_symbol".into(),
            category: "drawing".into(),
            description: "Elevation marks for plans: a circle with the number of the elevation (over the number of the sheet it is on) on a filled triangle that points the way it looks. The numbers stay upright whichever way that is. A mark for two elevations or more (`elevations_per_mark`) has a circle for each, side by side round its point. Each mark is a block sized in paper millimetres, with the attributes NUMBER and SHEET (NUMBER2, SHEET2 for its second elevation) to edit in CAD. For the mark of a section, with its cutting line, use `section_symbol`.".into(),
            inputs: vec![
                optional_port("points", ValueType::Point, ParamAccess::List, "Where the middle of each mark goes, points of the model"),
                port("angles_deg", ValueType::Number, ParamAccess::List, Some(json!(90.0)), "The way each elevation looks on the drawing: 0 right, 90 up, 180 left, 270 down (the last repeats)"),
                optional_port("numbers", ValueType::Text, ParamAccess::List, "Number of each elevation; counts from 1 when left out"),
                optional_port("sheets", ValueType::Text, ParamAccess::List, SHEETS),
                optional_port("elevations_per_mark", ValueType::Int, ParamAccess::List, "How many of the elevations each mark points at, in order: `[2, 1]` makes a mark of the first two and one of the third. One each when left out"),
                port("circle_mm", ValueType::Number, ParamAccess::Item, Some(json!(12.0)), "Diameter of the circle on paper in mm; the texts keep in proportion unless they have heights of their own"),
                number_height,
                sheet_height,
                circle_line,
                font_port(),
                layer_port(),
                optional_port("drawing", ValueType::Drawing, ParamAccess::Item, DRAWING),
                view_port(),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with its marks")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let optional = ["points", "numbers", "sheets", "drawing", "elevations_per_mark"];
        let ports = ["angles_deg", "circle_mm", "layer", "view", "font", "number_height_mm", "sheet_height_mm", "circle_lineweight_mm"];
        per_branch_with(inputs, &ports, &optional, &["drawing"], |b, optional| {
            let angles = numbers(b[0])?;
            let mut counts = Vec::new();
            for v in optional[4] {
                let n = whole(v, "elevations_per_mark")?;
                counts.push(usize::try_from(n).ok().filter(|n| *n > 0).ok_or_else(|| {
                    bad(format!("`elevations_per_mark` must be 1 or more for every mark, got {n}"))
                })?);
            }
            if counts.is_empty() {
                counts = vec![1; optional[0].len().max(1)];
            }
            let count = counts.iter().sum();
            check_count(angles.len(), "angles_deg", count)?;
            let (labels, sheets) = (numbered(optional[1], count)?, texts(optional[2])?);
            check_count(sheets.len(), "sheets", count)?;
            let mut drawing = host(optional[3], b[3])?;
            let (at, layer) = (places(optional[0], counts.len(), &drawing)?, layer_of(b[2])?);
            let (radius, font) = (0.5 * number(b[1], "circle_mm")?, letters(b[4], "font")?);
            let sizes = mark_sizes([b[5], b[6], b[7]])?;
            let pointers: Vec<Pointer> = labels
                .iter()
                .enumerate()
                .map(|(i, number)| {
                    let angle_deg = angles.get(i).or(angles.last()).copied().unwrap_or(90.0);
                    Pointer { number, sheet: nth(&sheets, i), angle_deg }
                })
                .collect();
            let mut first = 0;
            for (i, count) in counts.into_iter().enumerate() {
                let symbol = elevation_symbol(&pointers[first..first + count], radius, sizes, font)?;
                first += count;
                drawing.add_symbol(symbol, at.as_ref().map_or(DVec2::ZERO, |p| p[i]), &layer);
            }
            Ok(vec![vec![Value::Drawing(drawing)]])
        })
    }
}

pub(crate) struct SectionSymbolNode;
impl NodeOp for SectionSymbolNode {
    fn meta(&self) -> NodeMeta {
        let [number_height, sheet_height, circle_line] = mark_ports();
        NodeMeta {
            op: "section_symbol".into(),
            category: "drawing".into(),
            description: "Section marks for plans: the cutting line from one point to another, and at each end a circle with the number of the section (over the number of the sheet it is on) and a filled pointer the way it looks. The circles are blocks sized in paper millimetres, with the attributes NUMBER and SHEET to edit in CAD; the line stops at them at every plot scale. Give it the points and `direction` of the `drawing_section` it stands for.".into(),
            inputs: vec![
                port("from", ValueType::Point, ParamAccess::List, None, "Where each cutting line starts, a point of the model"),
                port("to", ValueType::Point, ParamAccess::List, None, "Where it ends"),
                optional_port("direction", ValueType::Vector, ParamAccess::List, "The way each section looks, as for `drawing_section` (the last repeats); left of the way from `from` to `to` when left out"),
                optional_port("numbers", ValueType::Text, ParamAccess::List, "Number or letter of each section; counts from 1 when left out"),
                optional_port("sheets", ValueType::Text, ParamAccess::List, SHEETS),
                port("circle_mm", ValueType::Number, ParamAccess::Item, Some(json!(12.0)), "Diameter of the circles on paper in mm; the texts keep in proportion unless they have heights of their own"),
                number_height,
                sheet_height,
                circle_line,
                font_port(),
                layer_port(),
                optional_port("drawing", ValueType::Drawing, ParamAccess::Item, DRAWING),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with its marks; the lines lie on the layer with `-LINE` after its name")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let optional = ["direction", "numbers", "sheets", "drawing"];
        let ports = ["from", "to", "circle_mm", "layer", "font", "number_height_mm", "sheet_height_mm", "circle_lineweight_mm"];
        per_branch_with(inputs, &ports, &optional, &["drawing"], |b, optional| {
            let (from, to) = (points(b[0])?, points(b[1])?);
            if from.len() != to.len() {
                return Err(bad(format!("{} points in `from` and {} in `to`; every line needs both", from.len(), to.len())));
            }
            let mut drawing = host(optional[3], &[Value::Text("auto".into())])?;
            let (labels, sheets) = (numbered(optional[1], from.len())?, texts(optional[2])?);
            let ways: Vec<DVec3> = optional[0].iter().map(Value::as_vector).collect::<Result<_, _>>()?;
            check_count(sheets.len(), "sheets", from.len())?;
            check_count(ways.len(), "direction", from.len())?;
            let (from, to, ways) = (drawing.points_on(&from), drawing.points_on(&to), drawing.points_on(&ways));
            let layer = layer_of(b[3])?;
            for (i, label) in labels.iter().enumerate() {
                let mark = SectionMark {
                    from: from[i],
                    to: to[i],
                    look: ways.get(i).or(ways.last()).copied(),
                    number: label,
                    sheet: nth(&sheets, i),
                    radius: 0.5 * number(b[2], "circle_mm")?,
                    sizes: mark_sizes([b[5], b[6], b[7]])?,
                    letters: letters(b[4], "font")?,
                };
                drawing.add_section_mark(&mark, &layer)?;
            }
            Ok(vec![vec![Value::Drawing(drawing)]])
        })
    }
}

#[cfg(test)]
mod tests;
