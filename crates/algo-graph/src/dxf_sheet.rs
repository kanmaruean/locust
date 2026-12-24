//! A paper sheet out of a DXF file, to draw on with the title block, fonts and symbols of whoever
//! made it. The work is done by `algo_core::drawing`.

use std::collections::{BTreeMap, BTreeSet};
use std::hash::{DefaultHasher, Hash, Hasher};
use std::sync::{Arc, Mutex};

use algo_core::drawing::{DxfSheet, Image, Said, Shape, SheetOptions, read_dxf_sheet};
use algo_core::import::file_bytes;
use algo_core::{CoreError, DataTree, Value, ValueType};
use glam::DVec2;
use serde_json::json;

use crate::drawing::{bad, texts};
use crate::eval::levenshtein;
use crate::finish::{per_branch_with, points};
use crate::import::file_text;
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

/// Sheets read before, by what they were read from: the file's length and two hashes of it and the
/// settings. Files can be a hundred megabytes, too much to keep for comparing.
type Known = ([u64; 3], Arc<DxfSheet>);
static KNOWN: Mutex<Vec<Known>> = Mutex::new(Vec::new());
const KEPT: usize = 16;

fn read(text: &str, options: &SheetOptions) -> Result<Arc<DxfSheet>, CoreError> {
    let hash = |start: u8| {
        let mut h = DefaultHasher::new();
        start.hash(&mut h);
        text.hash(&mut h);
        (&options.sheet, &options.skip_layers, &options.skip_blocks).hash(&mut h);
        format!("{:?}", options.clear).hash(&mut h);
        options.pictures.iter().for_each(|p| (&p.path, &p.file).hash(&mut h));
        h.finish()
    };
    let key = [text.len() as u64, hash(0), hash(1)];
    let known = || KNOWN.lock().unwrap_or_else(|e| e.into_inner());
    if let Some((_, sheet)) = known().iter().find(|k| k.0 == key) {
        return Ok(Arc::clone(sheet));
    }
    let sheet = Arc::new(read_dxf_sheet(&file_bytes(text)?, options)?);
    let mut all = known();
    all.push((key, Arc::clone(&sheet)));
    if all.len() > KEPT {
        all.remove(0);
    }
    Ok(sheet)
}

fn count(n: usize, one: &str, more: &str) -> String {
    format!("{n} {}", if n == 1 { one } else { more })
}

/// What came in, and what is worth knowing about it.
fn report(sheet: &DxfSheet) -> String {
    const MOST: usize = 24;
    let d = &sheet.drawing;
    let mut kinds: BTreeMap<&str, usize> = BTreeMap::new();
    let mut blocks: BTreeMap<&str, Vec<DVec2>> = BTreeMap::new();
    for e in &d.entities {
        let kind = match &e.shape {
            Shape::Insert(i) => {
                blocks.entry(&i.block.name).or_default().push(i.at);
                "blocks"
            }
            Shape::Styled(_) | Shape::Text { .. } => "texts",
            Shape::Image(_) => "pictures",
            Shape::Fill(_) | Shape::Hatch(_) | Shape::Solid(_) => "fills",
            Shape::Note(_) => "notes with leaders",
            _ => "lines and curves",
        };
        *kinds.entry(kind).or_insert(0) += 1;
    }
    // The edge of the paper is Locust's.
    if let Some(n) = kinds.get_mut("lines and curves") {
        *n -= 1;
    }
    let holds: Vec<String> = kinds.iter().filter(|k| *k.1 > 0).map(|(kind, n)| format!("{n} {kind}")).collect();
    let size = sheet.paper.size;
    let mut lines = vec![
        format!("DXF for {}; sheet {} of {}: {}", sheet.version, sheet.name, sheet.names.len(), sheet.names.join(", ")),
        format!("{} x {} mm of paper with {}; {}", size.x, size.y, holds.join(", "), count(sheet.viewports.len(), "viewport", "viewports")),
    ];
    if !blocks.is_empty() {
        let place = |at: &DVec2| format!("({:.1}, {:.1})", at.x, at.y);
        let all = blocks.iter().take(MOST).map(|(name, at)| {
            let more = if at.len() > 4 { format!(" and {} more", at.len() - 4) } else { String::new() };
            format!("{name} at {}{more}", at.iter().take(4).map(place).collect::<Vec<_>>().join(", "))
        });
        lines.push(format!("blocks, in mm on the paper: {}", all.collect::<Vec<_>>().join("; ")));
    }
    if let Ok(pictures) = d.pictures() {
        let missing: Vec<&str> = pictures.iter().filter(|p| p.is_missing()).map(|p| p.path.as_str()).collect();
        if !missing.is_empty() {
            lines.push(format!(
                "pictures named by the file but not given, so Locust shows nothing there: {}. The DXF names them all the same; wire `drawing_image` nodes with these files to `pictures` to see them",
                missing.join(", ")
            ));
        }
    }
    lines.extend(sheet.notes.iter().cloned());
    lines.join("\n")
}

/// A text as `texts` gives and takes it, on one line.
fn on_one_line(said: &Said) -> String {
    let words = said.words.lines().map(str::trim_end).collect::<Vec<_>>().join("\\P");
    said.tag.as_ref().map_or(words.clone(), |tag| format!("#{tag}={words}"))
}

/// Tell which texts there are that are nearly what a change looks for.
fn no_such_text(change: &str, all: &[String]) -> CoreError {
    const SHOWN: usize = 5;
    let old = change.rsplit_once('=').map_or(change, |(old, _)| old).trim();
    if !change.contains('=') {
        return bad(format!("`texts`: '{change}' has no `=`: write the text to change, `=` and what it is to say, as `DRAWN BY=A. B.`"));
    }
    let own = |text: &str| if old.starts_with('#') { text.split('=').next().unwrap_or(text).to_uppercase() } else { text.to_uppercase() };
    let mut near: Vec<(usize, &String)> = all.iter().map(|t| (levenshtein(&old.to_uppercase(), &own(t)), t)).collect();
    near.sort_by_key(|n| n.0);
    near.dedup_by_key(|n| n.1);
    let near: Vec<String> = near.iter().take(SHOWN).map(|(_, t)| format!("'{t}'")).collect();
    bad(format!(
        "`texts`: no text on the sheet says just '{old}'. The nearest are {}. Give a whole text as the output `texts` has it, or `#TAG=` for an attribute",
        near.join(", ")
    ))
}

pub(crate) struct DxfSheetNode;
impl NodeOp for DxfSheetNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "dxf_sheet".into(),
            category: "import".into(),
            description: "Take a paper sheet (a layout) out of a DXF file as it is, to draw on an office's own template: border, title block, logos, notes and symbols come with their fonts, sizes, colours, line weights and places, and go into a new DXF unchanged. Wire `drawing` to `sheet` of `drawing_layout` (without a `title_block`: it brings its own) and `paper` to its `paper`; `corners`, `widths_mm`, `heights_mm`, `scales`, `look_at`, `turns_deg`, `frozen_layers` and `border_layers` are the sheet's viewports, for the ports of the same names. Leave out what belongs to that one sheet with `clear`, `skip_blocks` and `skip_layers`. Its layers keep their look: a layer of the same name in the model takes it over. DWG files can't be read: save a DXF copy from the CAD program. Give the file with `--file NODE.file=template.dxf`, the MCP `files` argument, or the Open file button in the preview.".into(),
            inputs: vec![
                port("file", ValueType::Text, ParamAccess::Item, Some(json!("")), "The DXF file's contents: its text, or a `data:...;base64,` URL for a binary file (as `--file` gives it)"),
                port("sheet", ValueType::Text, ParamAccess::Item, Some(json!("")), "The name on the sheet's tab; empty takes the first. `sheets` lists them all"),
                optional_port("texts", ValueType::Text, ParamAccess::List, "What texts are to say instead, one per item or line: `A-01=A-07` changes every text that says just `A-01`, `#SHEETNUMBER=A-07` the attributes with that tag; `\\P` starts a new line, and nothing after `=` takes the text away. Font, size, colour and place stay. The output `texts` lists all there are"),
                optional_port("skip_blocks", ValueType::Text, ParamAccess::List, "Leave out these blocks, such as the symbols of that one sheet; `*` stands for any letters. `report` names all there are"),
                optional_port("skip_layers", ValueType::Text, ParamAccess::List, "Leave out what lies on these layers, in blocks too; `*` stands for any letters"),
                optional_port("clear", ValueType::Point, ParamAccess::List, "Parts of the paper to empty, each given by two opposite corners in mm from its lower left corner: what lies wholly inside is left out. Pictures stay, as watermarks do. Of a block that is only partly inside, such as a title block, the texts and attributes that lie wholly inside are left out and its lines stay: a row of its revision table is emptied that way"),
                optional_port("pictures", ValueType::Drawing, ParamAccess::List, "The picture files the sheet shows, each from a `drawing_image` node: found by their file names, they take the place, size and path the DXF gives them. Without them the DXF still names its pictures, but Locust doesn't show them"),
            ],
            outputs: vec![
                out_port("drawing", ValueType::Drawing, "What lies on the paper, for `sheet` of `drawing_layout`"),
                out_port("texts", ValueType::Text, "All its texts as the file has them, to copy into the input `texts`: attributes as `#TAG=what it says`, `\\P` where a new line starts"),
                out_port("corners", ValueType::Point, "Lower left corner of each viewport, in mm from the paper's"),
                out_port("widths_mm", ValueType::Number, "Their widths on paper"),
                out_port("heights_mm", ValueType::Number, "Their heights on paper"),
                out_port("scales", ValueType::Number, "Their scales: 60 for 1:60"),
                out_port("look_at", ValueType::Point, "The point of the file's model in the middle of each"),
                out_port("turns_deg", ValueType::Number, "How far the model is turned in each, counterclockwise"),
                out_port("frozen_layers", ValueType::Text, "The layers hidden in each, with commas between them. A `?` after a name lets a drawing without that layer pass"),
                out_port("border_layers", ValueType::Text, "The layer the edge of each lies on, which says how it is plotted, or not at all"),
                out_port("paper", ValueType::Text, "The paper, as `drawing_layout` takes it"),
                out_port("sheets", ValueType::Text, "The names of all sheets of the file"),
                out_port("report", ValueType::Text, "What is on the sheet: counts, blocks and their places, pictures to give, and anything left out or changed"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let outs = [
            "drawing", "texts", "corners", "widths_mm", "heights_mm", "scales", "look_at", "turns_deg", "frozen_layers", "border_layers", "paper",
            "sheets", "report",
        ];
        per_branch_with(inputs, &["file", "sheet"], &["skip_blocks", "skip_layers", "clear", "pictures", "texts"], &outs, |b, optional| {
            let text = file_text(single_item(b[0], "file")?)?;
            let patterns = |values: &[Value]| -> Result<Vec<String>, CoreError> {
                Ok(texts(values)?.into_iter().filter(|t| !t.trim().is_empty()).collect())
            };
            let corners: Vec<DVec2> = points(optional[2])?.iter().map(|p| p.truncate()).collect();
            let (clear, rest) = corners.as_chunks::<2>();
            if !rest.is_empty() {
                return Err(bad(format!("`clear` has {} points; it takes two for each part of the paper, its opposite corners", corners.len())));
            }
            let mut pictures: Vec<Arc<Image>> = Vec::new();
            for d in optional[3] {
                pictures.extend(d.as_drawing()?.pictures()?);
            }
            let options = SheetOptions {
                sheet: single_item(b[1], "sheet")?.as_text()?.to_string(),
                skip_blocks: patterns(optional[0])?,
                skip_layers: patterns(optional[1])?,
                clear: clear.to_vec(),
                pictures,
            };
            let sheet = read(text, &options)?;
            let mut said: Vec<String> = sheet.drawing.said().iter().map(on_one_line).collect();
            let changes = texts(optional[4])?;
            let changes: Vec<String> = changes.iter().flat_map(|t| t.lines()).filter(|l| !l.trim().is_empty()).map(str::to_string).collect();
            let drawing = match changes.is_empty() {
                true => sheet.drawing.clone(),
                false => {
                    let (drawing, unfit) = sheet.drawing.reworded(&changes);
                    if let Some(change) = unfit.first() {
                        return Err(no_such_text(change, &said));
                    }
                    drawing
                }
            };
            let mut seen = BTreeSet::new();
            said.retain(|t| seen.insert(t.clone()));
            let views = &sheet.viewports;
            let point = |p: DVec2| Value::Point(p.extend(0.0));
            Ok(vec![
                vec![Value::Drawing(drawing)],
                said.into_iter().map(Value::Text).collect(),
                views.iter().map(|v| point(v.at)).collect(),
                views.iter().map(|v| Value::Number(v.size.x)).collect(),
                views.iter().map(|v| Value::Number(v.size.y)).collect(),
                views.iter().map(|v| Value::Number(v.scale)).collect(),
                views.iter().map(|v| point(v.look_at)).collect(),
                views.iter().map(|v| Value::Number(v.turn.to_degrees())).collect(),
                views.iter().map(|v| Value::Text(v.frozen.join(", "))).collect(),
                views.iter().map(|v| Value::Text(v.edge.clone().unwrap_or_default())).collect(),
                vec![Value::Text(sheet.paper.name.clone())],
                sheet.names.iter().map(|n| Value::Text(n.clone())).collect(),
                vec![Value::Text(report(&sheet))],
            ])
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{GraphDoc, default_registry, evaluate};

    /// The sheet of a made-up office.
    const TEMPLATE: &str = include_str!("../../../examples/files/heron_template.dxf");

    /// What comes out of these ports for these inputs.
    fn run(inputs: serde_json::Value, ports: &[&str]) -> Result<Vec<Vec<Value>>, String> {
        let mut node = json!({ "id": "t", "op": "dxf_sheet", "inputs": inputs });
        node["inputs"]["file"] = json!(TEMPLATE);
        let outputs: Vec<String> = ports.iter().map(|p| format!("t.{p}")).collect();
        let doc: GraphDoc = serde_json::from_value(json!({ "version": "0.1", "nodes": [node], "wires": [], "outputs": outputs })).unwrap();
        let out = evaluate(&doc, &default_registry()).map_err(|e| e.to_string())?;
        Ok(out.outputs.iter().map(|o| o.1.iter_items().cloned().collect()).collect())
    }

    fn words(values: &[Value]) -> Vec<&str> {
        values.iter().map(|v| v.as_text().unwrap()).collect()
    }

    #[test]
    fn a_sheet_gives_its_views_and_tells_what_is_on_it() {
        let out = run(json!({}), &["scales", "frozen_layers", "border_layers", "paper", "sheets", "report", "widths_mm", "corners"]).unwrap();
        assert_eq!(out[0].iter().map(|v| v.as_number().unwrap()).collect::<Vec<_>>(), [50.0, 200.0]);
        assert_eq!(words(&out[1]), ["", "AV-EQUIPMENT?, DIMENSIONS?"]);
        assert_eq!((words(&out[2]), words(&out[3]), words(&out[4])), (vec!["VIEWPORTS"; 2], vec!["A3"], vec!["HR-00"]));
        let report = words(&out[5])[0];
        assert!(report.contains("sheet HR-00 of 1") && report.contains("420 x 297 mm of paper with 1 blocks") && report.contains("2 viewports"), "{report}");
        assert_eq!((out[6].len(), out[7].len()), (2, 2));
    }

    #[test]
    fn texts_of_the_sheet_change_by_what_the_file_says() {
        let was = run(json!({}), &["texts"]).unwrap().remove(0);
        let was = words(&was);
        assert!(was.contains(&"#NUMBER=HR-00") && was.contains(&"GENERAL NOTES"), "{was:?}");
        let out = run(json!({ "texts": ["#number=HR-03\n#TITLE=STAGE LIGHTS", "GENERAL NOTES=NOTES"] }), &["drawing", "texts"]).unwrap();
        assert_eq!(words(&out[1]), was, "still those of the file");
        let mut new: Vec<String> = out[0][0].as_drawing().unwrap().said().iter().map(on_one_line).collect();
        let mut seen = BTreeSet::new();
        new.retain(|t| seen.insert(t.clone()));
        let want: Vec<&str> = was
            .iter()
            .map(|t| match *t {
                "#NUMBER=HR-00" => "#NUMBER=HR-03",
                "#TITLE=DRAWING NAME" => "#TITLE=STAGE LIGHTS",
                "GENERAL NOTES" => "NOTES",
                other => other,
            })
            .collect();
        assert_eq!(new, want);
    }

    #[test]
    fn wrong_inputs_say_what_would_be_right() {
        let error = |inputs| run(inputs, &["drawing"]).unwrap_err();
        let e = error(json!({ "texts": ["GENERAL NOTE=NOTES"] }));
        assert!(e.contains("no text on the sheet says just 'GENERAL NOTE'. The nearest are 'GENERAL NOTES'"), "{e}");
        let e = error(json!({ "texts": ["#NUMBR=HR-03"] }));
        assert!(e.contains("The nearest are '#NUMBER=HR-00'"), "{e}");
        assert!(error(json!({ "texts": ["HR-03"] })).contains("has no `=`"));
        assert!(error(json!({ "clear": [[0.0, 0.0, 0.0]] })).contains("takes two for each part of the paper"));
        assert!(error(json!({ "sheet": "HR-9" })).contains("its sheets are HR-00"));
    }
}
