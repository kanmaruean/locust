//! Nodes that make a sheet's template: pictures, tables, legends and the title block down the
//! right side. The work is done by `algo_core::drawing`.

use std::collections::BTreeMap;
use std::sync::Arc;

use algo_core::drawing::{
    Align, Cell, Column, Image, KeyPlanAt, Labelled, Laid, Layer, LegendItem, LegendStyle, Linetype, Paper, Picture, Section, Shape,
    SideBlock, Table, layer_sample, legend,
};
use algo_core::import::file_bytes;
use algo_core::{CoreError, DataTree, Drawing, Value, ValueType};
use glam::{DVec2, DVec3};
use serde_json::json;

use crate::drawing::{bad, flag, number, texts};
use crate::finish::per_branch_with;
use crate::fonts::{both, font_port, heading_port, size_of, size_port};
use crate::import::Cache;
use crate::lists::whole;
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, OutputPortSpec, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const TOP_LEFT: &str = "Where its upper left corner goes on the paper, from the paper's lower left corner in mm. Stack things by wiring `bottom_left` of one to `top_left` of the next";

pub(crate) const LETTERS: &str = "Width of the letters: 1 as the font has them, 0.85 for the narrow ones often used in tables";

const SHRINK: &str = "Write a text a little smaller where a word would not fit; false writes every text exactly as high as given, and says which one doesn't fit";
const TITLE_HEIGHT: &str = "Height of the title's capitals; 0 for 1.1 times the texts'";
const HEADING_HEIGHT: &str = "Height of the headings' capitals; 0 for that of the texts";

/// The pictures read last: a graph that runs again doesn't read them again.
static IMAGES: Cache<Arc<Image>> = Cache::new();

fn drawings(values: &[Value]) -> Result<Vec<Drawing>, CoreError> {
    values.iter().map(|v| v.as_drawing().cloned()).collect()
}

/// `Label: value`, for a port called `name`.
fn labelled(texts: &[String], name: &str, example: &str) -> Result<Vec<(String, String)>, CoreError> {
    texts
        .iter()
        .filter(|t| !t.trim().is_empty())
        .map(|t| {
            let (label, value) = t.split_once(':').ok_or_else(|| {
                bad(format!("`{name}` needs a label and a value with a colon between, such as `{example}`; got '{t}'"))
            })?;
            Ok((label.trim().to_string(), value.trim().to_string()))
        })
        .collect()
}

/// A row of boxes: `LABEL=value` with the value under its label, `LABEL: value` beside it, boxes side
/// by side apart by `|`.
fn boxes(text: &str) -> Result<Vec<Labelled>, CoreError> {
    let row = text
        .split('|')
        .map(|cell| {
            let (at, sign) = cell.char_indices().find(|(_, c)| matches!(c, '=' | ':')).ok_or_else(|| {
                bad(format!(
                    "a row of boxes is written `LABEL=value` with the value under the label, or `LABEL: value` with it beside, and `|` between boxes: `CHECKED BY=K. Aran | DATE=`; got '{text}'"
                ))
            })?;
            let tidy = |t: &str| t.split('\n').map(str::trim).collect::<Vec<_>>().join("\n").trim().to_string();
            Ok(Labelled { label: tidy(&cell[..at]), value: tidy(&cell[at + 1..]), beside: sign == ':' })
        })
        .collect::<Result<Vec<_>, CoreError>>()?;
    if row.len() > 6 {
        return Err(bad(format!("a row can have at most 6 boxes, '{text}' has {}", row.len())));
    }
    Ok(row)
}

/// A drawn table with its corner in place, as the outputs of a node.
fn stacked(laid: Laid, top_left: &[Value]) -> Result<Vec<Vec<Value>>, CoreError> {
    let at = single_item(top_left, "top_left")?.as_point()?;
    Ok(vec![
        vec![Value::Drawing(laid.drawing.at(at.truncate()))],
        vec![Value::Number(laid.size.x)],
        vec![Value::Number(laid.size.y)],
        vec![Value::Point(at - DVec3::new(0.0, laid.size.y, 0.0))],
    ])
}

const STACKED: [&str; 4] = ["drawing", "width_mm", "height_mm", "bottom_left"];

fn stacked_ports(what: &str) -> Vec<OutputPortSpec> {
    vec![
        out_port("drawing", ValueType::Drawing, &format!("The {what} in paper millimetres")),
        out_port("width_mm", ValueType::Number, "Its width"),
        out_port("height_mm", ValueType::Number, "Its height"),
        out_port("bottom_left", ValueType::Point, "Its lower left corner, to put the next thing under it"),
    ]
}

pub(crate) struct DrawingImageNode;
impl NodeOp for DrawingImageNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_image".into(),
            category: "drawing".into(),
            description: "A picture on a drawing, from a PNG or JPEG file: a logo, a watermark, a photo. Give the file with `--file NODE.file=logo.png`, the MCP `files` argument, or the Open file button in the preview. SVG, PDF and PNG exports hold the picture itself; a DXF can only hold its `path`, so `locust eval --out sheet.dxf` writes the picture file next to the DXF as well: keep the two together. A path out of the DXF's folder is kept as given and nothing is written there. Pictures lie behind all lines and text. Wire it to `title_block_side` as a logo or watermark, or lay it over a drawing with `drawing_sheet` and `arrange: \"overlay\"`.".into(),
            inputs: vec![
                port("file", ValueType::Text, ParamAccess::Item, Some(json!("")), "The picture file's contents, as `--file` gives them (a `data:...;base64,` URL)"),
                port("path", ValueType::Text, ParamAccess::Item, Some(json!("")), "What a DXF calls the picture file: `logo.png`, `pictures/logo.png` for a folder next to the DXF, or a picture shared by a set, `..\\..\\logo.png`. Empty makes up a name from the contents"),
                port("position", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Its lower left corner"),
                port("width_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Its width; the height follows, so it is never stretched. With a height as well, the biggest size that fits in both; without either 40"),
                port("height_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Its height; the width follows"),
                port("fade", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "How far it fades into the paper, from 0 to 100; 80 or so for a watermark"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Turned counterclockwise about its lower left corner"),
                port("layer", ValueType::Text, ParamAccess::Item, Some(json!("PICTURE")), "Layer it goes on"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "The picture as a drawing"),
                out_port("width_mm", ValueType::Number, "Its width"),
                out_port("height_mm", ValueType::Number, "Its height"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["file", "path", "position", "width_mm", "height_mm", "fade", "angle_deg", "layer"];
        per_branch_with(inputs, &ports, &[], &["drawing", "width_mm", "height_mm"], |b, _| {
            let file = crate::import::file_text(single_item(b[0], "file")?)?;
            let path = single_item(b[1], "path")?.as_text()?;
            let image = Arc::clone(&*IMAGES.get_or(file, path, || {
                Ok(Arc::new(Image::read(path, file_bytes(file)?.into_owned())?))
            })?);
            let pixels = DVec2::new(f64::from(image.pixels[0]), f64::from(image.pixels[1]));
            let room = DVec2::new(number(b[3], "width_mm")?, number(b[4], "height_mm")?);
            for (v, name) in [(room.x, "width_mm"), (room.y, "height_mm")] {
                if !(0.0..=1e6).contains(&v) {
                    return Err(bad(format!("{name} of a picture must be zero or more, got {v}")));
                }
            }
            let times = match (room.x > 0.0, room.y > 0.0) {
                (true, true) => (room / pixels).min_element(),
                (true, false) => room.x / pixels.x,
                (false, true) => room.y / pixels.y,
                (false, false) => 40.0 / pixels.x,
            };
            let size = pixels * times;
            let fade = number(b[5], "fade")?;
            if !(0.0..=100.0).contains(&fade) {
                return Err(bad(format!("fade must be from 0 to 100, got {fade}")));
            }
            let across = DVec2::from_angle(number(b[6], "angle_deg")?.to_radians());
            let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
            let layer = d.layer(Layer::new(single_item(b[7], "layer")?.as_text()?, 7, Linetype::Continuous, 0));
            d.push(layer, Shape::Image(Picture {
                image,
                at: single_item(b[2], "position")?.as_point()?.truncate(),
                across: across * size.x,
                up: across.perp() * size.y,
                window: None,
                look: None,
                fade: fade.round() as u8,
            }));
            Ok(vec![vec![Value::Drawing(d)], vec![Value::Number(size.x)], vec![Value::Number(size.y)]])
        })
    }
}

/// The records of a CSV text: fields between commas, quoted ones with any letters in them.
fn csv(text: &str) -> Vec<Vec<String>> {
    let mut rows = vec![vec![String::new()]];
    let mut quoted = false;
    let mut letters = text.trim_start_matches('\u{feff}').trim_end().chars().peekable();
    while let Some(c) = letters.next() {
        let row = rows.last_mut().expect("never empty");
        let field = row.last_mut().expect("never empty");
        match c {
            '"' if quoted && letters.peek() == Some(&'"') => {
                letters.next();
                field.push('"');
            }
            '"' => quoted = !quoted,
            ',' if !quoted => row.push(String::new()),
            '\r' if !quoted => {}
            '\n' if !quoted => rows.push(vec![String::new()]),
            c => field.push(c),
        }
    }
    rows
}

/// Rows of cells from their texts.
fn split_rows(rows: &[String], separator: &str) -> Result<Vec<Vec<String>>, CoreError> {
    if separator == "," {
        return Ok(rows.iter().filter(|r| !r.trim().is_empty()).flat_map(|r| csv(r)).collect());
    }
    if separator.is_empty() {
        return Err(bad("`separator` can't be empty; use | or , for CSV"));
    }
    Ok(rows.iter().map(|r| r.split(separator).map(|c| c.trim().to_string()).collect()).collect())
}

/// `<2>` in a cell stands for the second of the drawings given.
fn cell(text: String, drawings: &[Drawing]) -> Result<Cell, CoreError> {
    let number = text.trim().strip_prefix('<').and_then(|t| t.strip_suffix('>')).and_then(|t| t.parse::<usize>().ok());
    let Some(n) = number else { return Ok(Cell::Text(text)) };
    let found = n.checked_sub(1).and_then(|i| drawings.get(i));
    found
        .map(|d| Cell::Drawing(Box::new(d.clone())))
        .ok_or_else(|| bad(format!("a cell asks for drawing <{n}>, and `drawings` has {}; they count from 1", drawings.len())))
}

pub(crate) struct DrawingTableNode;
impl NodeOp for DrawingTableNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_table".into(),
            category: "drawing".into(),
            description: "A table on paper: schedules, equipment lists, revision tables. Each item of `rows` is a row, its cells apart by `|`: `A | 2026-03-02 | ISSUED FOR APPROVAL | KM`. Text wraps inside its cell and rows grow with it; a cell of `<1>` shows the first of `drawings`, scaled to fit. For a CSV table, such as `parts_list.table`, set `separator` to `,` and `heading_row` to true. A revision table that grows upwards has its headings at the bottom (`heading_at: \"bottom\"`), the first row over them, and `empty_rows` to fill in by hand. Sizes are paper millimetres: put it on a sheet with `drawing_layout`, or make it a title block's `legend`.".into(),
            inputs: vec![
                optional_port("rows", ValueType::Text, ParamAccess::List, "The rows, each with its cells apart by `separator`; `\\n` in a cell starts a new line"),
                optional_port("headings", ValueType::Text, ParamAccess::List, "One heading per column"),
                port("heading_row", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Take the headings from the first row"),
                port("separator", ValueType::Text, ParamAccess::Item, Some(json!("|")), "What stands between cells; `,` reads each item as CSV, with quotes and a row per line"),
                port("title", ValueType::Text, ParamAccess::Item, Some(json!("")), "Written over the table"),
                port("width_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Width of the whole table; 0 for as wide as its contents need"),
                optional_port("column_widths_mm", ValueType::Number, ParamAccess::List, "Width of each column, 0 for one that shares what is left by what it holds. All are shared when unwired"),
                port("align", ValueType::Text, ParamAccess::List, Some(json!(["left"])), "`left`, `center` or `right` for each column; the last repeats"),
                port("text_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(2.5)), "Height of capitals"),
                size_port("title_height_mm", TITLE_HEIGHT),
                size_port("heading_height_mm", HEADING_HEIGHT),
                port("shrink_to_fit", ValueType::Bool, ParamAccess::Item, Some(json!(true)), SHRINK),
                port("row_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Rows are at least this high; 0 for as high as their text"),
                port("empty_rows", ValueType::Int, ParamAccess::Item, Some(json!(0)), "Empty rows after the others, to fill in by hand"),
                port("heading_at", ValueType::Text, ParamAccess::Item, Some(json!("top")), "`top`, the rows running down, or `bottom`, the rows running up from it"),
                optional_port("drawings", ValueType::Drawing, ParamAccess::List, "Drawings or blocks for cells of `<1>`, `<2>`, ..."),
                port("drawing_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(8.0)), "The most height a drawing in a cell takes"),
                font_port(),
                heading_port(),
                port("letter_width", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), LETTERS),
                port("lines", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Lines between rows and columns"),
                port("border", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "A line round the table"),
                port("top_left", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), TOP_LEFT),
            ],
            outputs: stacked_ports("table"),
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = [
            "heading_row", "separator", "title", "width_mm", "align", "text_height_mm", "row_height_mm", "empty_rows",
            "heading_at", "drawing_height_mm", "lines", "border", "top_left", "letter_width",
            "font", "heading_font", "title_height_mm", "heading_height_mm", "shrink_to_fit",
        ];
        per_branch_with(inputs, &ports, &["rows", "headings", "column_widths_mm", "drawings"], &STACKED, |b, optional| {
            let mut rows = split_rows(&texts(optional[0])?, single_item(b[1], "separator")?.as_text()?)?;
            let mut headings = texts(optional[1])?;
            if flag(b[0], "heading_row")? {
                if !headings.is_empty() {
                    return Err(bad("give either `headings` or `heading_row`, not both"));
                }
                if rows.is_empty() {
                    return Err(bad("`heading_row` takes the headings from the first of `rows`, and there are none"));
                }
                headings = rows.remove(0);
            }
            let widths = optional[2].iter().map(Value::as_number).collect::<Result<Vec<_>, _>>()?;
            let n = if headings.is_empty() {
                rows.iter().map(Vec::len).max().unwrap_or(0).max(widths.len())
            } else {
                headings.len()
            };
            if widths.len() > n {
                return Err(bad(format!("{} column widths for {n} column(s)", widths.len())));
            }
            let aligns = texts(b[4])?
                .iter()
                .map(|a| match a.trim().to_ascii_lowercase().as_str() {
                    "left" => Ok(Align::Left),
                    "center" | "centre" => Ok(Align::Center),
                    "right" => Ok(Align::Right),
                    other => Err(bad(format!("unknown alignment '{other}'; use left, center or right"))),
                })
                .collect::<Result<Vec<_>, _>>()?;
            let columns = (0..n)
                .map(|i| Column {
                    heading: headings.get(i).cloned().unwrap_or_default(),
                    width: widths.get(i).copied().unwrap_or(0.0),
                    align: aligns.get(i).or(aligns.last()).copied().unwrap_or(Align::Left),
                })
                .collect();
            let empty = whole(single_item(b[7], "empty_rows")?, "empty_rows")?;
            let empty = usize::try_from(empty).ok().filter(|n| *n <= 1000).ok_or_else(|| {
                bad(format!("empty_rows must be from 0 to 1000, got {empty}"))
            })?;
            let shown = drawings(optional[3])?;
            let mut cells = rows
                .into_iter()
                .map(|r| r.into_iter().map(|c| cell(c, &shown)).collect::<Result<Vec<_>, _>>())
                .collect::<Result<Vec<_>, _>>()?;
            cells.resize(cells.len() + empty, Vec::new());
            let (letters, heading) = both(b[14], b[15], b[13])?;
            let laid = Table {
                title: single_item(b[2], "title")?.as_text()?.to_string(),
                columns,
                rows: cells,
                width: number(b[3], "width_mm")?,
                text_height: number(b[5], "text_height_mm")?,
                row_height: number(b[6], "row_height_mm")?,
                drawing_height: number(b[9], "drawing_height_mm")?,
                upward: upward(b[8], "heading_at", ["top", "bottom"])?,
                rules: flag(b[10], "lines")?,
                frame: flag(b[11], "border")?,
                letters,
                heading,
                title_height: size_of(b[16], "title_height_mm")?,
                heading_height: size_of(b[17], "heading_height_mm")?,
                exact: !flag(b[18], "shrink_to_fit")?,
                ..Table::default()
            }
            .draw()?;
            stacked(laid, b[12])
        })
    }
}

/// Whether a port says the second of two words.
fn upward(slice: &[Value], name: &str, words: [&str; 2]) -> Result<bool, CoreError> {
    let word = single_item(slice, name)?.as_text()?.trim().to_ascii_lowercase();
    match word.as_str() {
        w if w == words[0] => Ok(false),
        w if w == words[1] => Ok(true),
        _ => Err(bad(format!("{name} must be `{}` or `{}`, got '{word}'", words[0], words[1]))),
    }
}

pub(crate) struct DrawingLegendNode;
impl NodeOp for DrawingLegendNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_legend".into(),
            category: "drawing".into(),
            description: "A legend: symbols with what they stand for, and how many there are if `quantities` are given. Symbols can be blocks or any drawings; each is shown at a readable size, whatever its real one. Wire a drawing to `layers_of` to add its layers, each as a piece of line in the layer's colour, weight and dashes, or as a filled bar. Sizes are paper millimetres. The usual width fits the column of `title_block_side`; with `lines`, give it the column's whole width (60) and its frame joins the column's. Several legends, such as equipment and cable routes, can stand under each other there.".into(),
            inputs: vec![
                optional_port("symbols", ValueType::Drawing, ParamAccess::List, "The symbols, in order"),
                optional_port("descriptions", ValueType::Text, ParamAccess::List, "What each symbol stands for"),
                optional_port("quantities", ValueType::Int, ParamAccess::List, "How many there are of each"),
                optional_port("layers_of", ValueType::Drawing, ParamAccess::Item, "A drawing whose layers to show, after the symbols"),
                optional_port("layer_descriptions", ValueType::Text, ParamAccess::List, "The layers to show and what they stand for, each as `LAYER: description`, in this order. Without it, every layer something is drawn on, by its name"),
                optional_port("layer_bars_mm", ValueType::Number, ParamAccess::List, "Show layers as filled bars this wide on paper instead of lines, one number per layer shown, 0 for a line: trunking 50 wide on a 1:50 plan is 1"),
                port("title", ValueType::Text, ParamAccess::Item, Some(json!("LEGEND")), "Written over the legend; empty for none"),
                port("width_mm", ValueType::Number, ParamAccess::Item, Some(json!(56.0)), "Width of the whole legend"),
                port("symbol_width_mm", ValueType::Number, ParamAccess::Item, Some(json!(12.0)), "The most width a symbol takes"),
                port("symbol_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(6.0)), "The most height a symbol takes"),
                port("text_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(2.0)), "Height of capitals"),
                size_port("title_height_mm", TITLE_HEIGHT),
                size_port("heading_height_mm", HEADING_HEIGHT),
                port("shrink_to_fit", ValueType::Bool, ParamAccess::Item, Some(json!(true)), SHRINK),
                font_port(),
                heading_port(),
                port("letter_width", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), LETTERS),
                port("lines", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Draw it as a table with lines and a row of headings"),
                port("top_left", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), TOP_LEFT),
            ],
            outputs: stacked_ports("legend"),
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = [
            "title", "width_mm", "symbol_width_mm", "symbol_height_mm", "text_height_mm", "lines", "top_left", "letter_width",
            "font", "heading_font", "title_height_mm", "heading_height_mm", "shrink_to_fit",
        ];
        let optional = ["symbols", "descriptions", "quantities", "layers_of", "layer_descriptions", "layer_bars_mm"];
        per_branch_with(inputs, &ports, &optional, &STACKED, |b, optional| {
            let symbols = drawings(optional[0])?;
            let descriptions = texts(optional[1])?;
            let quantities = optional[2].iter().map(|v| whole(v, "quantities")).collect::<Result<Vec<_>, _>>()?;
            if symbols.len() != descriptions.len() {
                return Err(bad(format!("{} symbols and {} descriptions; give one for each", symbols.len(), descriptions.len())));
            }
            if !quantities.is_empty() && quantities.len() != symbols.len() {
                return Err(bad(format!("{} quantities for {} symbols; give one for each, or none", quantities.len(), symbols.len())));
            }
            let mut items: Vec<LegendItem> = symbols
                .into_iter()
                .zip(descriptions)
                .enumerate()
                .map(|(i, (symbol, description))| LegendItem {
                    symbol: Some(symbol),
                    description,
                    quantity: quantities.get(i).map(i64::to_string).unwrap_or_default(),
                })
                .collect();
            let width = number(b[2], "symbol_width_mm")?;
            if !optional[3].is_empty() {
                let of = single_item(optional[3], "layers_of")?.as_drawing()?;
                let shown = layers(of, &texts(optional[4])?)?;
                let bars = optional[5].iter().map(Value::as_number).collect::<Result<Vec<_>, _>>()?;
                if !bars.is_empty() && bars.len() != shown.len() {
                    return Err(bad(format!("{} `layer_bars_mm` for {} layers; give one for each, 0 for a line", bars.len(), shown.len())));
                }
                if let Some(b) = bars.iter().find(|b| !(0.0..=100.0).contains(*b)) {
                    return Err(bad(format!("`layer_bars_mm` are 0 to 100 mm wide on paper, got {b}")));
                }
                for (i, (layer, description)) in shown.into_iter().enumerate() {
                    let sample = layer_sample(layer, width, bars.get(i).copied().unwrap_or(0.0));
                    items.push(LegendItem { symbol: Some(sample), description, quantity: String::new() });
                }
            } else if !optional[4].is_empty() || !optional[5].is_empty() {
                return Err(bad("`layer_descriptions` and `layer_bars_mm` tell about the layers of a drawing: wire it to `layers_of`"));
            }
            let (letters, heading) = both(b[8], b[9], b[7])?;
            let style = LegendStyle {
                title: single_item(b[0], "title")?.as_text()?.to_string(),
                width: number(b[1], "width_mm")?,
                symbol: DVec2::new(width, number(b[3], "symbol_height_mm")?),
                text_height: number(b[4], "text_height_mm")?,
                rules: flag(b[5], "lines")?,
                letters,
                heading,
                title_height: size_of(b[10], "title_height_mm")?,
                heading_height: size_of(b[11], "heading_height_mm")?,
                exact: !flag(b[12], "shrink_to_fit")?,
            };
            stacked(legend(items, &style)?, b[6])
        })
    }
}

/// The layers of a drawing to show in a legend: those described, or all that something is on.
fn layers<'a>(d: &'a Drawing, described: &[String]) -> Result<Vec<(&'a Layer, String)>, CoreError> {
    if described.is_empty() {
        let used = d.layers.iter().enumerate().filter(|(i, l)| l.plotted && !l.frozen && d.entities.iter().any(|e| e.layer == *i));
        return Ok(used.map(|(_, l)| (l, l.name.clone())).collect());
    }
    labelled(described, "layer_descriptions", "CABLE: Speaker cable")?
        .into_iter()
        .map(|(name, text)| {
            let layer = d.layers.iter().find(|l| l.name.eq_ignore_ascii_case(&name)).ok_or_else(|| {
                let names: Vec<&str> = d.layers.iter().map(|l| l.name.as_str()).collect();
                bad(format!("the drawing has no layer `{name}`; it has {}", names.join(", ")))
            })?;
            Ok((layer, text))
        })
        .collect()
}

pub(crate) struct TitleBlockSideNode;
impl NodeOp for TitleBlockSideNode {
    fn meta(&self) -> NodeMeta {
        let text = |name: &str, default: &str, description: &str| {
            port(name, ValueType::Text, ParamAccess::Item, Some(json!(default)), description)
        };
        let size = |name: &str, default: f64, description: &str| {
            port(name, ValueType::Number, ParamAccess::Item, Some(json!(default)), description)
        };
        let sections: Vec<&str> = Section::ALL.iter().map(|s| s.name()).collect();
        NodeMeta {
            op: "title_block_side".into(),
            category: "drawing".into(),
            description: "The whole template of a sheet: a frame with a column down the right side, filled from top to bottom with logos, client, project, general notes, legend, key plan, revision table, status stamp, drawing title, names, scale, date and drawing number, and a pale `watermark` behind the drawing. Sections without contents are left out; the main boxes stay to be filled in later. Text too long for its box wraps, then gets smaller, and is refused if it still doesn't fit. Frame and boxes are one block whose texts are attributes, so CAD programs list them for editing (longer texts take one attribute per line: `TITLE`, `TITLE_2`); notes, legend and revisions stay plain text. Put it on a sheet by wiring it to `title_block` or `sheet` of `drawing_layout` (one of the two; it brings the border), with viewports in the free area (`area_corner`, `area_width_mm`, `area_height_mm`) and the key plan's in its box. `<SCALE>`, `<PAPER>` and `<SHEET>` in any text become the sheet's. It also exports alone. For a small block in the lower right corner use `title_block`.".into(),
            inputs: vec![
                text("paper", "A3", "`A0` to `A4` (add ` portrait` to stand it up) or `WIDTHxHEIGHT` in mm"),
                size("margin_mm", 10.0, "From the paper's edge to the frame"),
                optional_port("left_margin_mm", ValueType::Number, ParamAccess::Item, "The left margin, where sheets are bound: 20 is usual; like the others when unwired"),
                size("width_mm", 60.0, "Width of the column"),
                port("sections", ValueType::Text, ParamAccess::List, Some(json!(sections)), "What the column shows, from top to bottom, by these names. Also `space`, empty paper that takes the free height, and rows of boxes of your own, written as in `fields`: `DESIGNED BY=N. Phumi | DATE=2026-03-09`"),
                text("free_room", "auto", "The section that takes the height the others leave; `auto` picks `space`, the notes, the legend, the key plan or the title, the first there is"),
                optional_port("logos", ValueType::Drawing, ParamAccess::List, "Logos side by side: pictures from `drawing_image`, or any drawings"),
                size("logo_height_mm", 16.0, "Height of the logos"),
                text("company", "", "Who draws the sheet: the name on the first line, the address on the next (`\\n` between)"),
                text("client", "", "Who it is for"),
                text("project", "", "The project"),
                optional_port("fields", ValueType::Text, ParamAccess::List, "More rows of boxes, written `LABEL=value` with the value under its label or `LABEL: value` with it beside, and `|` between boxes: `CONSULTANT=North Studio | PHASE=2`, `PR NUMBER: 1042`. For rows apart from each other put them among the `sections` instead"),
                optional_port("notes", ValueType::Text, ParamAccess::List, "General notes; numbered when there is more than one"),
                size("notes_text_height_mm", 2.0, "Height of the notes' capitals; made smaller, down to 1.8, when the column is too full, unless `shrink_to_fit` is off"),
                optional_port("text_heights", ValueType::Text, ParamAccess::List, "Heights of capitals in mm for some of the texts, as `text: height` (`title: 3`, `number: 2.043`), written exactly so and refused where they don't fit. Texts: labels (the words over the boxes), headings (of the notes and the key plan), company, address, client, project, title, drawn_by, checked_by, approved_by, scale, paper, date, number, sheet, revision, notes, revisions, revision_headings, key_plan (its name in a corner), status, fields (boxes of your own), or the label of one of those"),
                port("shrink_to_fit", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Write a text smaller where its box or the column is too full; false writes every text at its usual height or the one given, and says which one doesn't fit"),
                optional_port("legend", ValueType::Drawing, ParamAccess::List, "From `drawing_legend`, or any drawing in paper millimetres that fits the column, such as a `drawing_table`. Several stand one under the other; one as wide as the column shares its lines"),
                size("legend_height_mm", 0.0, "Height kept free in the column for a legend that is only known once the sheets are finished, as `equipment_list` counts it: put it there with `drawing_on_sheets`. The outputs say where. A `legend` wired as well goes under it"),
                text("key_plan_at", "column", "Where the key plan goes: in the `column`, or in a corner of the drawing area with its name under it: `top_left`, `top_right`, `bottom_left` or `bottom_right`. Keep the main viewports clear of it there"),
                size("key_plan_width_mm", 75.0, "Width of a key plan in a corner; in the column it takes the column's"),
                size("key_plan_height_mm", 0.0, "Height of the key plan, or of its box in the column; 0 for none. The outputs say where its viewport goes"),
                optional_port("revisions", ValueType::Text, ParamAccess::List, "The revisions, oldest first, their cells apart by `|`: `A | 2026-03-02 | FOR APPROVAL | KM`"),
                port("revision_headings", ValueType::Text, ParamAccess::List, Some(json!(["REV.", "DATE", "DESCRIPTION", "BY"])), "Headings of the revision table"),
                port("revision_rows", ValueType::Int, ParamAccess::Item, Some(json!(4)), "Rows the revision table has at least, the empty ones to fill in later; 0 for no table without revisions"),
                text("newest_revision", "top", "`top`: the headings at the bottom and the newest revision over the older ones, so a sheet reads the same when one is added; `bottom`: the headings over them, the newest last"),
                text("status", "", "A stamp such as `FOR APPROVAL`"),
                port("status_color", ValueType::Int, ParamAccess::Item, Some(json!(1)), "AutoCAD colour index of the stamp, 1 to 255 (1 red, 7 black)"),
                text("title", "", "What the sheet shows"),
                text("drawn_by", "", "Who drew it"),
                text("checked_by", "", "Who checked it"),
                text("approved_by", "", "Who approved it"),
                text("scale", "<SCALE>", "The scale as it should read. `<SCALE>` is filled in by `drawing_layout`: the scale of its viewports, or `AS SHOWN` when they differ"),
                text("date", "", "Date, as it should read"),
                text("number", "", "Drawing number"),
                text("sheet", "", "The sheet's place in the set, such as `3 / 12`; no box when empty"),
                text("revision", "", "Revision mark; empty takes the newest of `revisions`"),
                optional_port("labels", ValueType::Text, ParamAccess::List, "Other words over the boxes, as `box: words` (`client: OWNER`, `title: ชื่อแบบ / TITLE`). Boxes: client, project, notes, key_plan, revisions (none unless given), title, drawn_by, checked_by, approved_by, scale, paper, date, number, sheet, revision"),
                optional_port("watermark", ValueType::Drawing, ParamAccess::Item, "Shown in the middle of the drawing area, behind everything: a `drawing_image` with a `fade` of 80 or so"),
                text("align", "left", "Texts of the boxes at their `left` or in their `center`"),
                text("frame", "single", "`single` or `double` lines round the sheet and the status stamp; of the double one the outer line is 1 mm outside the margins"),
                size("lineweight_mm", 0.25, "Thickness of the lines between boxes; 0.13 is the thinnest usual one"),
                size("frame_lineweight_mm", 0.7, "Thickness of the lines round the sheet and round the column"),
                font_port(),
                heading_port(),
                size("letter_width", 1.0, LETTERS),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "The template in paper millimetres from the paper's lower left corner; wire it to `title_block` or `sheet` of `drawing_layout`"),
                out_port("area_corner", ValueType::Point, "Lower left corner of the free area for viewports"),
                out_port("area_width_mm", ValueType::Number, "Its width"),
                out_port("area_height_mm", ValueType::Number, "Its height"),
                out_port("key_plan_corner", ValueType::Point, "Lower left corner of the key plan's place (the paper's corner without one)"),
                out_port("key_plan_width_mm", ValueType::Number, "Its width; 0 without a key plan"),
                out_port("key_plan_height_mm", ValueType::Number, "Its height; 0 without a key plan"),
                out_port("legend_corner", ValueType::Point, "Upper left corner of the room kept by `legend_height_mm` (the paper's corner without any): the `top_left` of a `drawing_legend`"),
                out_port("legend_width_mm", ValueType::Number, "Its width, for a legend with `lines`; 0 without"),
                out_port("legend_height_mm", ValueType::Number, "Its height, for `room_height_mm` of `drawing_on_sheets`; 0 without"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = [
            "paper", "margin_mm", "width_mm", "sections", "free_room", "logo_height_mm", "company", "client", "project",
            "notes_text_height_mm", "key_plan_at", "key_plan_width_mm", "key_plan_height_mm", "revision_headings", "revision_rows", "newest_revision",
            "status", "title", "drawn_by", "checked_by", "approved_by", "scale", "date", "number", "sheet", "revision",
            "align", "frame", "lineweight_mm", "letter_width", "status_color", "frame_lineweight_mm",
            "font", "heading_font", "shrink_to_fit", "legend_height_mm",
        ];
        let optional = ["left_margin_mm", "logos", "fields", "notes", "legend", "revisions", "labels", "watermark", "text_heights"];
        let outs = [
            "drawing", "area_corner", "area_width_mm", "area_height_mm", "key_plan_corner", "key_plan_width_mm",
            "key_plan_height_mm", "legend_corner", "legend_width_mm", "legend_height_mm",
        ];
        per_branch_with(inputs, &ports, &optional, &outs, |b, more| {
            let slot = |name: &str| ports.iter().position(|p| *p == name).map_or(&[][..], |i| b[i]);
            let word = |name: &str| Ok::<_, CoreError>(single_item(slot(name), name)?.as_text()?.to_string());
            let size = |name: &str| number(slot(name), name);
            let one = |i: usize| match more[i] {
                [] => Ok::<_, CoreError>(None),
                d => Ok(Some(single_item(d, optional[i])?.as_drawing()?.clone())),
            };
            let section = |name: &str| {
                Section::from_name(name).ok_or_else(|| {
                    let names: Vec<&str> = Section::ALL.iter().map(|s| s.name()).collect();
                    bad(format!("unknown section '{name}'; use {}, space, or a row of your own such as `PHASE=2 | ZONE=B`", names.join(", ")))
                })
            };
            let mut rows = Vec::new();
            let mut sections = Vec::new();
            for s in texts(slot("sections"))? {
                sections.push(if s.contains(['=', ':', '|']) {
                    rows.push(boxes(&s)?);
                    Section::Row(rows.len() - 1)
                } else {
                    section(&s)?
                });
            }
            let paper = word("paper")?;
            let paper = Paper::from_name(&paper).ok_or_else(|| {
                bad(format!("unknown paper '{paper}'; use A0, A1, A2, A3 or A4, with ` portrait` to stand it up, or WIDTHxHEIGHT in mm from 100 to 5000"))
            })?;
            let margin = size("margin_mm")?;
            let key_plan_at = word("key_plan_at")?;
            let key_plan_at = KeyPlanAt::from_name(&key_plan_at).ok_or_else(|| {
                bad(format!("unknown place '{key_plan_at}' for the key plan; use column, top_left, top_right, bottom_left or bottom_right"))
            })?;
            let revision_rows = whole(single_item(slot("revision_rows"), "revision_rows")?, "revision_rows")?;
            let status_color = whole(single_item(slot("status_color"), "status_color")?, "status_color")?;
            let weight = |port: &str| match size(port)? {
                w if (0.0..=2.11).contains(&w) => Ok((w * 100.0).round() as u16),
                w => Err(bad(format!("{port} must be from 0 to 2.11, got {w}"))),
            };
            let (letters, heading) = both(slot("font"), slot("heading_font"), slot("letter_width"))?;
            let block = SideBlock {
                paper,
                margin,
                left_margin: if more[0].is_empty() { margin } else { number(more[0], "left_margin_mm")? },
                width: size("width_mm")?,
                sections,
                rows,
                free_room: match word("free_room")?.trim() {
                    "" | "auto" => None,
                    name => Some(section(name)?),
                },
                logos: drawings(more[1])?,
                logo_height: size("logo_height_mm")?,
                company: word("company")?,
                client: word("client")?,
                project: word("project")?,
                fields: texts(more[2])?.iter().filter(|t| !t.trim().is_empty()).map(|t| boxes(t)).collect::<Result<_, _>>()?,
                notes: texts(more[3])?,
                notes_height: size("notes_text_height_mm")?,
                legends: drawings(more[4])?,
                legend_height: size("legend_height_mm")?,
                key_plan_at,
                key_plan_width: size("key_plan_width_mm")?,
                key_plan_height: size("key_plan_height_mm")?,
                revision_headings: texts(slot("revision_headings"))?,
                revisions: split_rows(&texts(more[5])?, "|")?,
                revision_rows: usize::try_from(revision_rows)
                    .map_err(|_| bad(format!("revision_rows can't be negative, got {revision_rows}")))?,
                newest_on_top: !upward(slot("newest_revision"), "newest_revision", ["top", "bottom"])?,
                frame_lineweight: weight("frame_lineweight_mm")?,
                status: word("status")?,
                status_color: u8::try_from(status_color).ok().filter(|c| *c > 0).ok_or_else(|| {
                    bad(format!("status_color must be from 1 to 255, got {status_color}"))
                })?,
                title: word("title")?,
                drawn_by: word("drawn_by")?,
                checked_by: word("checked_by")?,
                approved_by: word("approved_by")?,
                scale: word("scale")?,
                date: word("date")?,
                number: word("number")?,
                sheet: word("sheet")?,
                revision: word("revision")?,
                labels: labelled(&texts(more[6])?, "labels", "client: OWNER")?
                    .into_iter()
                    .map(|(name, words)| (name.to_lowercase().replace([' ', '-'], "_"), words))
                    .collect(),
                watermark: one(7)?,
                centered: upward(slot("align"), "align", ["left", "center"])?,
                double_frame: upward(slot("frame"), "frame", ["single", "double"])?,
                lineweight: weight("lineweight_mm")?,
                letters,
                heading,
                heights: labelled(&texts(more[8])?, "text_heights", "title: 3")?
                    .into_iter()
                    .map(|(name, height)| match height.parse::<f64>() {
                        Ok(h) => Ok((name.to_lowercase().replace([' ', '-'], "_"), h)),
                        Err(_) => Err(bad(format!("`text_heights` needs a number of millimetres after `{name}:`, such as `{name}: 2.5`; got '{height}'"))),
                    })
                    .collect::<Result<_, _>>()?,
                exact: !flag(slot("shrink_to_fit"), "shrink_to_fit")?,
            };
            let template = block.draw()?;
            let point = |p: DVec2| vec![Value::Point(p.extend(0.0))];
            let (corner, area) = template.area;
            let (key, room) = template.key_plan.unwrap_or_default();
            let (legend, kept) = template.legend.unwrap_or_default();
            Ok(vec![
                vec![Value::Drawing(template.drawing)],
                point(corner),
                vec![Value::Number(area.x)],
                vec![Value::Number(area.y)],
                point(key),
                vec![Value::Number(room.x)],
                vec![Value::Number(room.y)],
                point(legend),
                vec![Value::Number(kept.x)],
                vec![Value::Number(kept.y)],
            ])
        })
    }
}

#[cfg(test)]
mod tests {
    use algo_core::drawing::{Drawing, Entity, Shape, write_dxf};
    use base64::Engine;

    use super::*;
    use crate::{GraphDoc, default_registry, evaluate};

    /// The outputs of one node, by name.
    fn run(op: &str, inputs: serde_json::Value) -> Result<impl Fn(&str) -> Value, String> {
        let meta = default_registry().get(op).unwrap().meta();
        let outs: Vec<String> = meta.outputs.iter().map(|o| format!("n.{}", o.name)).collect();
        let doc = json!({ "version": "0.1", "nodes": [{ "id": "n", "op": op, "inputs": inputs }], "wires": [], "outputs": outs });
        let doc: GraphDoc = serde_json::from_value(doc).unwrap();
        let out = evaluate(&doc, &default_registry()).map_err(|e| e.to_string())?;
        Ok(move |name: &str| out.values[&("n".to_string(), name.to_string())].iter_items().next().unwrap().clone())
    }

    fn error(op: &str, inputs: serde_json::Value) -> String {
        run(op, inputs).err().expect("this has to be refused")
    }

    const LOGO: &[u8] = include_bytes!("../../../examples/files/heron_reed_logo.png");

    fn logo() -> String {
        format!("data:;base64,{}", base64::engine::general_purpose::STANDARD.encode(LOGO))
    }

    fn texts(d: &Drawing) -> String {
        let of = |e: &Entity| if let Shape::Text { text, .. } = &e.shape { Some(text.clone()) } else { None };
        d.flat().entities.iter().filter_map(of).collect::<Vec<_>>().join("\n")
    }

    fn size(d: &Drawing) -> [f64; 2] {
        let (lo, hi) = d.bounds().unwrap();
        [hi.x - lo.x, hi.y - lo.y]
    }

    fn close(a: [f64; 2], b: [f64; 2]) -> bool {
        (a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6
    }

    #[test]
    fn a_picture_keeps_its_proportions() {
        // 480 x 200 pixels.
        let by = |more: serde_json::Value| {
            let mut inputs = json!({ "file": logo(), "path": "logo.png" });
            inputs.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
            run("drawing_image", inputs).unwrap()("drawing").as_drawing().unwrap().clone()
        };
        assert!(close(size(&by(json!({ "width_mm": 48.0 }))), [48.0, 20.0]));
        assert!(close(size(&by(json!({ "height_mm": 10.0 }))), [24.0, 10.0]));
        assert!(close(size(&by(json!({ "width_mm": 48.0, "angle_deg": 90.0 }))), [20.0, 48.0]));
        assert!(close(size(&by(json!({ "width_mm": 24.0, "height_mm": 24.0 }))), [24.0, 10.0]), "fits in both, never stretched");
        assert!(error("drawing_image", json!({ "file": logo(), "fade": 120.0 })).contains("fade must be from 0 to 100"));
        assert!(error("drawing_image", json!({ "file": "data:;base64,R0lGODlh" })).contains("PNG or JPEG"));
        let none = error("drawing_image", json!({}));
        assert!(none.contains("file"), "{none}");
    }

    #[test]
    fn tables_come_from_rows_of_text() {
        let table = run("drawing_table", json!({
            "rows": ["REV | NOTE", "A | First issue", "B | Rack moved, \"as built\""], "heading_row": true, "empty_rows": 2,
            "width_mm": 80.0, "column_widths_mm": [12.0, 0.0], "heading_at": "bottom", "top_left": [10.0, 200.0, 0.0]
        })).unwrap();
        let drawing = table("drawing").as_drawing().unwrap().clone();
        for word in ["REV", "First issue", "Rack moved, \"as built\""] {
            assert!(texts(&drawing).contains(word), "{}", texts(&drawing));
        }
        let [w, h] = [table("width_mm"), table("height_mm")].map(|v| v.as_number().unwrap());
        assert!((w - 80.0).abs() < 1e-9 && close(size(&drawing), [w, h]));
        let under = table("bottom_left").as_point().unwrap();
        assert!(close([under.x, under.y], [10.0, 200.0 - h]), "where the next one goes");

        let comma = run("drawing_table", json!({ "rows": ["\"a, b\",2"], "separator": "," })).unwrap();
        assert!(texts(comma("drawing").as_drawing().unwrap()).contains("a, b"));
        let e = error("drawing_table", json!({ "rows": ["a | <2>"] }));
        assert!(e.contains("<2>") && e.contains("`drawings` has 0"), "{e}");
        let e = error("drawing_table", json!({ "rows": ["a"], "headings": ["A"], "heading_row": true }));
        assert!(e.contains("not both"), "{e}");
        assert!(error("drawing_table", json!({ "rows": ["a"], "align": ["middle"] })).contains("left, center or right"));
    }

    #[test]
    fn titles_come_with_boxes_in_any_order() {
        let inputs = json!({
            "sections": ["title", "PHASE=2 | ZONE=B", "space", "CHECKED: J. Doe", "number"], "title": "Rack elevations",
            "number": "AV-7", "scale": "1:20", "labels": ["title: ชื่อแบบ / TITLE"], "width_mm": 70.0
        });
        let block = run("title_block_side", inputs).unwrap();
        let drawing = block("drawing").as_drawing().unwrap().clone();
        let words = texts(&drawing);
        for word in ["PHASE", "ZONE", "J. Doe", "ชื่อแบบ / TITLE", "Rack elevations", "AV-7"] {
            assert!(words.contains(word), "no {word} in {words}");
        }
        assert!(!words.contains("SCALE"), "only the sections asked for");
        assert_eq!(block("key_plan_width_mm").as_number().unwrap(), 0.0);
        let [w, h] = [block("area_width_mm"), block("area_height_mm")].map(|v| v.as_number().unwrap());
        assert!(close([w, h], [420.0 - 20.0 - 70.0, 277.0]), "{w} {h}");

        let plain = run("title_block_side", json!({ "status": "AS BUILT" })).unwrap()("drawing").as_drawing().unwrap().clone();
        let own = json!({ "status": "AS BUILT", "status_color": 7, "frame_lineweight_mm": 0.25, "frame": "double" });
        let own = run("title_block_side", own).unwrap()("drawing").as_drawing().unwrap().clone();
        let look = |d: &Drawing, name: &str| {
            let blocks = d.blocks();
            let all = d.layers.iter().chain(blocks.iter().flat_map(|b| &b.drawing.layers));
            all.filter(|l| l.name == name).map(|l| (l.color, l.lineweight)).collect::<std::collections::BTreeSet<_>>()
        };
        assert_eq!((look(&plain, "STATUS"), look(&plain, "BORDER")), ([(1, 50)].into(), [(7, 70)].into()));
        assert_eq!((look(&own, "STATUS"), look(&own, "BORDER")), ([(7, 50)].into(), [(7, 25)].into()));
        assert!(error("title_block_side", json!({ "status_color": 0 })).contains("status_color must be from 1 to 255"));
        assert!(error("title_block_side", json!({ "frame_lineweight_mm": 3.0 })).contains("frame_lineweight_mm must be from 0 to 2.11"));

        let e = error("title_block_side", json!({ "sections": ["titel"] }));
        assert!(e.contains("unknown section 'titel'") && e.contains("PHASE=2 | ZONE=B"), "{e}");
        assert!(error("title_block_side", json!({ "paper": "A9" })).contains("unknown paper 'A9'"));
        assert!(error("title_block_side", json!({ "key_plan_at": "left" })).contains("top_right"));
        assert!(error("title_block_side", json!({ "labels": ["owner: X"] })).contains("owner"));
    }

    /// The example is a whole sheet: two views, the template with one border, one picture file.
    #[test]
    fn the_template_example_is_a_sheet() {
        let mut graph: serde_json::Value = serde_json::from_str(include_str!("../../../examples/drawing_sheet_template.json")).unwrap();
        for node in graph["nodes"].as_array_mut().unwrap() {
            if node["op"] == "drawing_image" {
                node["inputs"]["file"] = json!(logo());
            }
        }
        let doc: GraphDoc = serde_json::from_value(graph).unwrap();
        let out = evaluate(&doc, &default_registry()).unwrap();
        let drawing = out.collect_drawing().unwrap();
        assert_eq!(drawing.layouts.len(), 1);
        assert_eq!(drawing.layouts[0].viewports.iter().map(|v| v.scale).collect::<Vec<_>>(), [50.0, 200.0]);
        assert_eq!(drawing.pictures().unwrap().len(), 1);
        let words = texts(&drawing.layouts[0].sheet);
        for word in ["AS SHOWN", "Lecture Hall 2", "ผังลำโพงเพดาน", "Ceiling speaker 6.5\"", "CONTAINMENT", "FOR APPROVAL"] {
            assert!(words.contains(word), "no {word}");
        }
        let mut file = Vec::new();
        write_dxf(&drawing, &mut file).unwrap();
        let again = evaluate(&doc, &default_registry()).unwrap().collect_drawing().unwrap();
        let mut same = Vec::new();
        write_dxf(&again, &mut same).unwrap();
        assert!(file == same, "the same graph gives the same file");
    }

    #[test]
    fn legends_match_symbols_with_words() {
        let circle = json!([{ "id": "c", "op": "polygon", "inputs": { "radius": 2.0, "sides": 24 } }, { "id": "s", "op": "drawing_curves", "inputs": { "layer": "AV-DEVICE" } }]);
        let legend = |inputs: serde_json::Value, to: &str| {
            let mut nodes = circle.as_array().unwrap().clone();
            nodes.push(json!({ "id": "n", "op": "drawing_legend", "inputs": inputs }));
            let doc = json!({ "version": "0.1", "nodes": nodes, "wires": [{ "from": "c.curve", "to": "s.curves" }, { "from": "s.drawing", "to": format!("n.{to}") }], "outputs": ["n.drawing"] });
            let doc: GraphDoc = serde_json::from_value(doc).unwrap();
            evaluate(&doc, &default_registry()).map(|o| texts(&o.collect_drawing().unwrap())).map_err(|e| e.to_string())
        };
        let words = legend(json!({ "descriptions": ["Wall speaker"], "quantities": [8] }), "symbols").unwrap();
        assert!(words.contains("Wall speaker") && words.contains('8') && words.contains("QTY"), "{words}");
        assert!(legend(json!({ "descriptions": ["a", "b"] }), "symbols").unwrap_err().contains("1 symbols and 2 descriptions"));
        let words = legend(json!({ "layer_descriptions": ["AV-DEVICE: Devices"] }), "layers_of").unwrap();
        assert!(words.contains("Devices"), "{words}");
        let e = legend(json!({ "layer_descriptions": ["AV-RACK: Racks"] }), "layers_of").unwrap_err();
        assert!(e.contains("no layer `AV-RACK`") && e.contains("AV-DEVICE"), "{e}");
    }
}
