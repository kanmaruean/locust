//! Nodes that finish a drawing: dimensions, notes and the title block. The work is done by
//! `algo_core::drawing`.

use std::collections::BTreeMap;

use algo_core::drawing::{
    Align, Along, CadStyle, DimStyle, Ends, Ink, LeaderEnd, LeaderMeets, Letters, LinearSpec, NotePlace, NotesSpec, RoundKind, RoundSpec, Side, Sizes, TitleBlock,
    check_letters, note_text,
};
use algo_core::{CoreError, DataTree, Drawing, Value, ValueType};
use glam::{DVec2, DVec3};
use serde_json::json;

use crate::drawing::{bad, flag, number, texts};
use crate::finish::{per_branch_with, points};
use crate::fonts::{both, font_port, letters, size_of, size_port};
use crate::lists::whole;
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, optional_port, out_port, port};
use crate::template::LETTERS;

type Outputs = BTreeMap<String, DataTree<Value>>;

const DRAWING: &str = "The drawing to add to: a view, section or `overlay` sheet. Points are given in the model's coordinates and placed as its view sees them (on a sheet of several views, x and y are the sheet's own)";
const TEXTS: &str = "Text in place of the size, one per dimension; `<>` stands for the size (`<> TYP.`). Empty keeps the size";
const DECIMALS: &str = "Most decimals written; zeros at the end are left out";
const TEXT_HEIGHT: &str = "Height of capitals on paper in mm; arrows and gaps keep in proportion";

fn drawing_port() -> PortSpec {
    port("drawing", ValueType::Drawing, ParamAccess::Item, None, DRAWING)
}

fn style_ports() -> [PortSpec; 2] {
    [
        port("decimals", ValueType::Int, ParamAccess::Item, Some(json!(2)), DECIMALS),
        port("text_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(2.5)), TEXT_HEIGHT),
    ]
}

fn style(ends: Ends, decimals: &[Value], height: &[Value]) -> Result<DimStyle, CoreError> {
    let decimals = whole(single_item(decimals, "decimals")?, "decimals")?;
    let decimals =
        u8::try_from(decimals).ok().filter(|d| *d <= 8).ok_or_else(|| bad(format!("decimals must be from 0 to 8, got {decimals}")))?;
    Ok(DimStyle { ends, decimals, text_height: number(height, "text_height_mm")?, cad: None })
}

/// The ports for a dimension style of an office. The first is optional and stands apart from the others.
fn cad_ports() -> [PortSpec; 3] {
    [
        optional_port("style_from", ValueType::Drawing, ParamAccess::Item, "The `drawing` of an `import_dxf` node, straight from it, whose dimension styles to use: any DXF saved from a drawing of your office. The dimensions are then drawn as `style` there says: text height and font, arrows, offsets, gaps, what stands after the size, colours; and the DXF gets that style and its arrows under their own names, so CAD programs edit them like the office's own"),
        port("style", ValueType::Text, ParamAccess::Item, Some(json!("")), "The name of one of its dimension styles, which decides instead of `ends`, `decimals`, `text_height_mm` and `font`"),
        port("style_scale", ValueType::Text, ParamAccess::Item, Some(json!("own")), "`own`: the style's own overall scale, as in CAD (at DIMSCALE 30, text of 2.5 is 75 mm high in the model); `plot`: sized for the plot scale of the drawing"),
    ]
}

/// The style of an office, when one is wired; `usual` is what the other ports say.
fn cad_style(usual: DimStyle, from: &[Value], name: &[Value], scale: &[Value], font: &[Value]) -> Result<DimStyle, CoreError> {
    let named = single_item(name, "style")?.as_text()?;
    let to_plot = choice(scale, "style_scale", &[("own", false), ("plot", true)])?;
    if from.is_empty() {
        if !named.trim().is_empty() {
            return Err(bad(format!("`style` names the dimension style `{named}`, but there is no file to take it from: wire the `drawing` of `import_dxf` to `style_from`")));
        }
        return Ok(usual);
    }
    let style = CadStyle::named(&single_item(from, "style_from")?.as_drawing()?.dim_styles, named)?;
    if (usual.ends, usual.decimals, usual.text_height) != (Ends::Arrow, 2, 2.5) || !single_item(font, "font")?.as_text()?.trim().is_empty() {
        return Err(bad(format!(
            "the dimension style `{}` decides about ends, decimals, text height and font: leave `ends`, `decimals`, `text_height_mm` and `font` as they are, or change the style in the CAD program",
            style.name
        )));
    }
    DimStyle::from_cad(style, to_plot)
}

fn drawing_of(slice: &[Value]) -> Result<Drawing, CoreError> {
    Ok(single_item(slice, "drawing")?.as_drawing()?.clone())
}

/// Write what was added to a drawing after its first `before` entities in the font a port names.
fn in_font(drawing: &mut Drawing, before: usize, font: &[Value]) -> Result<(), CoreError> {
    in_letters(drawing, before, letters(font, "font")?);
    Ok(())
}

fn in_letters(drawing: &mut Drawing, before: usize, own: Letters) {
    if own.font.is_some() || own.width != 1.0 {
        drawing.entities[before..].iter_mut().for_each(|e| e.letters = Some(own));
    }
}

/// The colour whose index a port gives; 0 for its `usual` one.
fn ink_of(slice: &[Value], port: &str, usual: &str) -> Result<Ink, CoreError> {
    match whole(single_item(slice, port)?, port)? {
        0 => Ok(Ink::ByLayer),
        c => u8::try_from(c).map(Ink::Index).map_err(|_| bad(format!("{port} must be from 1 to 255, or 0 for {usual}; got {c}"))),
    }
}

/// The thickness of a line a port gives in millimetres, in hundredths of one; 0 for that of the layer.
pub(crate) fn line_of(slice: &[Value], port: &str) -> Result<Option<u16>, CoreError> {
    match size_of(slice, port)? {
        None => Ok(None),
        Some(w) if (0.01..=2.11).contains(&w) => Ok(Some((w * 100.0).round() as u16)),
        Some(w) => Err(bad(format!("{port} must be from 0.01 to 2.11, or 0 for that of the layer; got {w}"))),
    }
}

/// One of a few words, whatever its case.
fn choice<T: Copy>(slice: &[Value], port: &str, options: &[(&str, T)]) -> Result<T, CoreError> {
    let text = single_item(slice, port)?.as_text()?.trim().to_ascii_lowercase();
    options.iter().find(|o| o.0 == text).map(|o| o.1).ok_or_else(|| {
        let names: Vec<&str> = options.iter().map(|o| o.0).collect();
        bad(format!("unknown {port} '{text}'; use {}", names.join(", ")))
    })
}

pub(crate) struct DrawingDimensionsNode;
impl NodeOp for DrawingDimensionsNode {
    fn meta(&self) -> NodeMeta {
        let [decimals, height] = style_ports();
        let [style_from, style, style_scale] = cad_ports();
        NodeMeta {
            op: "drawing_dimensions".into(),
            category: "drawing".into(),
            description: "Add dimensions to a plan, elevation or section: a chain through `points`, or the drawing's overall size when none are given. The dimension line stands clear of the drawing, and further dimensions on the same side stack outside it. In DXF they are real dimensions, which CAD programs measure, restyle and edit as their own, on layer `DIMENSIONS`. Chain this node for each side; sizes are always the model's, whatever the plot scale.".into(),
            inputs: vec![
                drawing_port(),
                optional_port("points", ValueType::Point, ParamAccess::List, "Points of the model to measure between, in any order; those above one another count once. Leave unwired for the overall size"),
                port("along", ValueType::Text, ParamAccess::Item, Some(json!("horizontal")), "`horizontal` or `vertical` on the drawing, or `aligned` with the line from the first point to the last, which gives true lengths on isometric and slanted views too"),
                port("sizes", ValueType::Text, ParamAccess::Item, Some(json!("chain")), "`chain` between neighbouring points, `total` from first to last, or `both`"),
                port("side", ValueType::Text, ParamAccess::Item, Some(json!("auto")), "Where the dimension line stands: `below`, `above`, `left`, `right`; `auto` is below, left for vertical sizes, and above for aligned ones"),
                port("offset_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Paper distance from the edge of the drawing (from the points, for `aligned`) to the first dimension line; 0 picks the next free row"),
                optional_port("line_at", ValueType::Point, ParamAccess::Item, "A point of the model the dimension line passes through instead, to dimension inside a drawing"),
                port("ends", ValueType::Text, ParamAccess::Item, Some(json!("arrow")), "`arrow`, or `tick` for the slanted strokes of building drawings"),
                optional_port("texts", ValueType::Text, ParamAccess::List, "Text in place of the size, one per dimension from left to right or bottom to top, the total last; `<>` stands for the size (`<> TYP.`). Empty keeps the size"),
                decimals,
                height,
                font_port(),
                style_from,
                style,
                style_scale,
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with its dimensions")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch_with(
            inputs,
            &["drawing", "along", "sizes", "side", "offset_mm", "ends", "decimals", "text_height_mm", "font", "style", "style_scale"],
            &["points", "line_at", "texts", "style_from"],
            &["drawing"],
            |b, optional| {
                let mut drawing = drawing_of(b[0])?;
                let before = drawing.entities.len();
                let ends = choice(b[5], "ends", &[("arrow", Ends::Arrow), ("tick", Ends::Tick)])?;
                let points = points(optional[0])?;
                if points.len() == 1 {
                    return Err(bad("one point has no size to it; give two or more, or none for the overall size"));
                }
                drawing.add_linear(&LinearSpec {
                    points,
                    along: choice(b[1], "along", &[
                        ("horizontal", Along::Horizontal),
                        ("vertical", Along::Vertical),
                        ("aligned", Along::Aligned),
                    ])?,
                    sizes: choice(b[2], "sizes", &[("chain", Sizes::Chain), ("total", Sizes::Total), ("both", Sizes::Both)])?,
                    side: choice(b[3], "side", &[
                        ("auto", Side::Auto),
                        ("below", Side::Below),
                        ("above", Side::Above),
                        ("left", Side::Left),
                        ("right", Side::Right),
                    ])?,
                    offset: number(b[4], "offset_mm")?,
                    at: match optional[1] {
                        [] => None,
                        p => Some(single_item(p, "line_at")?.as_point()?),
                    },
                    texts: texts(optional[2])?,
                    style: cad_style(style(ends, b[6], b[7])?, optional[3], b[9], b[10], b[8])?,
                })?;
                in_font(&mut drawing, before, b[8])?;
                Ok(vec![vec![Value::Drawing(drawing)]])
            },
        )
    }
}

pub(crate) struct DrawingRadiusDimensionsNode;
impl NodeOp for DrawingRadiusDimensionsNode {
    fn meta(&self) -> NodeMeta {
        let [decimals, height] = style_ports();
        let [style_from, style, style_scale] = cad_ports();
        NodeMeta {
            op: "drawing_radius_dimensions".into(),
            category: "drawing".into(),
            description: "Add diameters of circles (`Ø12`) and radii of arcs (`R5`) to a drawing, read from the circles and arcs on it: those nearest `points`, or, with none given, every different size once with its count (`4x Ø12`). Holes, shafts and rounded edges of `brep_*` solids show as true circles when seen along their axis; meshes have none. Real radius and diameter dimensions in DXF, on layer `DIMENSIONS`.".into(),
            inputs: vec![
                drawing_port(),
                optional_port("points", ValueType::Point, ParamAccess::List, "Points of the model near the centre or edge of each circle to dimension. Leave unwired for every size once"),
                port("kind", ValueType::Text, ParamAccess::Item, Some(json!("auto")), "`diameter`, `radius`, or `auto`: diameters of whole circles and radii of arcs"),
                port("angle_deg", ValueType::Number, ParamAccess::List, Some(json!(45.0)), "Direction from the centre to the text, one per circle (the last repeats); an arc not drawn there takes its middle"),
                port("offset_mm", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "Paper distance from the circle to its text, one per circle (the last repeats); 0 brings the text just outside the drawing where that is near"),
                optional_port("texts", ValueType::Text, ParamAccess::List, "Text in place of the size, one per circle; `<>` stands for the size (`<> H7`). Empty keeps the size"),
                decimals,
                height,
                font_port(),
                style_from,
                style,
                style_scale,
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with its dimensions")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch_with(
            inputs,
            &["drawing", "kind", "angle_deg", "offset_mm", "decimals", "text_height_mm", "font", "style", "style_scale"],
            &["points", "texts", "style_from"],
            &["drawing"],
            |b, optional| {
                let mut drawing = drawing_of(b[0])?;
                let before = drawing.entities.len();
                let numbers = |v: &[Value]| v.iter().map(Value::as_number).collect::<Result<Vec<f64>, _>>();
                drawing.add_round(&RoundSpec {
                    points: points(optional[0])?,
                    kind: choice(b[1], "kind", &[
                        ("auto", RoundKind::Auto),
                        ("diameter", RoundKind::Diameter),
                        ("radius", RoundKind::Radius),
                    ])?,
                    angles_deg: numbers(b[2])?,
                    offsets: numbers(b[3])?,
                    texts: texts(optional[1])?,
                    style: cad_style(style(Ends::Arrow, b[4], b[5])?, optional[2], b[7], b[8], b[6])?,
                })?;
                in_font(&mut drawing, before, b[6])?;
                Ok(vec![vec![Value::Drawing(drawing)]])
            },
        )
    }
}

pub(crate) struct DrawingAngleDimensionsNode;
impl NodeOp for DrawingAngleDimensionsNode {
    fn meta(&self) -> NodeMeta {
        let [decimals, height] = style_ports();
        let [style_from, style, style_scale] = cad_ports();
        NodeMeta {
            op: "drawing_angle_dimensions".into(),
            category: "drawing".into(),
            description: "Add angles to a drawing: at each `vertex`, counterclockwise on the drawing from the direction of `from` to that of `to`. Roof pitches, bends, truss members. Real angular dimensions in DXF, on layer `DIMENSIONS`.".into(),
            inputs: vec![
                drawing_port(),
                port("vertex", ValueType::Point, ParamAccess::List, None, "Corner of each angle, a point of the model"),
                port("from", ValueType::Point, ParamAccess::List, None, "A point on the first side of each angle"),
                port("to", ValueType::Point, ParamAccess::List, None, "A point on the second side of each angle"),
                port("radius_mm", ValueType::Number, ParamAccess::Item, Some(json!(15.0)), "Radius of the dimension arc on paper"),
                optional_port("texts", ValueType::Text, ParamAccess::List, TEXTS),
                decimals,
                height,
                font_port(),
                style_from,
                style,
                style_scale,
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with its dimensions")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch_with(
            inputs,
            &["drawing", "vertex", "from", "to", "radius_mm", "decimals", "text_height_mm", "font", "style", "style_scale"],
            &["texts", "style_from"],
            &["drawing"],
            |b, optional| {
                let mut drawing = drawing_of(b[0])?;
                let before = drawing.entities.len();
                let corners: Vec<Vec<DVec3>> = b[1..4].iter().map(|v| points(v)).collect::<Result<_, _>>()?;
                let count = corners.iter().map(Vec::len).max().unwrap_or(0);
                if corners.iter().any(Vec::is_empty) {
                    return Err(bad("an angle needs a `vertex`, a `from` and a `to`, and one of them is empty"));
                }
                let texts = texts(optional[0])?;
                if texts.len() > count {
                    return Err(bad(format!("{} texts for {count} angle(s); give one per angle at most", texts.len())));
                }
                let style = cad_style(style(Ends::Arrow, b[5], b[6])?, optional[1], b[8], b[9], b[7])?;
                for i in 0..count {
                    let at = |k: usize| corners[k][i.min(corners[k].len() - 1)];
                    let text = texts.get(i).map_or("", String::as_str);
                    drawing.add_angle([at(0), at(1), at(2)], number(b[4], "radius_mm")?, text, style)?;
                }
                in_font(&mut drawing, before, b[7])?;
                Ok(vec![vec![Value::Drawing(drawing)]])
            },
        )
    }
}

pub(crate) struct DrawingNotesNode;
impl NodeOp for DrawingNotesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_notes".into(),
            category: "drawing".into(),
            description: "Write on a drawing: text at the end of an arrow to each point (materials, treatments, levels), or centred on the point with `arrow` off (room names, part marks). A line break in a text starts a new line, and `width_mm` wraps long ones. For the notes of a shop drawing set `elbow_angle_deg` (90: leaders run level from the text, then straight down or up to the point), `column` with `side` `both` (texts under one another left and right of the drawing, in the order in which their leaders don't cross) or `text_at` (put each text yourself), and `tips_per_note` where one text is about several points. Goes on layer `NOTES`; in DXF as leaders, tied to their text when any of the settings after `text_height_mm` is used, so that they follow it when it is moved. General notes for the whole sheet go in `drawing_sheet`'s `notes`.".into(),
            inputs: vec![
                drawing_port(),
                port("points", ValueType::Point, ParamAccess::List, None, "Points of the model the notes are about"),
                port("texts", ValueType::Text, ParamAccess::List, None, "What to write, one per note (the last repeats), a note being one point unless `tips_per_note` says otherwise; an empty one is left out"),
                port("arrow", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Draw an arrow to the point with the text at its end; off centres the text on the point, or begins (`side` `right`) or ends it there (`left`)"),
                port("offset_mm", ValueType::Vector, ParamAccess::List, Some(json!([12.0, 12.0, 0.0])), "From the point to the end of its arrow on paper, right and up, one per note (the last repeats)"),
                port("text_height_mm", ValueType::Number, ParamAccess::Item, Some(json!(2.5)), "Height of capitals on paper in mm"),
                font_port(),
                port("letter_width", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), LETTERS),
                port("width_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Wrap the text into lines no wider than this on paper; 0 breaks lines only where the text does"),
                port("align", ValueType::Text, ParamAccess::Item, Some(json!("auto")), "How the lines of a text line up: `auto` at the end near its leader, so at their ends for a text left of its points; `left` at their beginnings on either side"),
                port("side", ValueType::Text, ParamAccess::Item, Some(json!("auto")), "`left` or `right` of the points; `auto` goes by where `offset_mm`, `text_at` or `column_x` puts the text, and puts a column on the right. With `column` also `both`: a column on each side, every note in the one nearer to its points. With `arrow` off, `right` begins the text at its point and `left` ends it there"),
                port("ends", ValueType::Text, ParamAccess::Item, Some(json!("arrow")), "What a leader has at its point: `arrow`, `dot` (for a point on a surface, not at an edge) or `none`"),
                port("arrow_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Length of the arrows on paper, a third as wide; dots are half that across. 0 makes them as long as the text is high, up to 3.5 mm"),
                port("color", ValueType::Int, ParamAccess::Item, Some(json!(0)), "Colour index of the texts, 1 to 255 (1 red), and of their leaders where `leader_color` says no other; 0 for that of layer `NOTES`"),
                port("leader_color", ValueType::Int, ParamAccess::Item, Some(json!(0)), "Colour index of the leaders, 1 to 255 (1 red), for leaders that stand out from their text; 0 draws both in the colour of layer `NOTES`"),
                size_port("leader_lineweight_mm", "Thickness of the leaders on paper in mm, such as 0.05; 0 for that of layer `NOTES`"),
                optional_port("gap_mm", ValueType::Number, ParamAccess::Item, "Between the end of a leader and its text on paper, 0 or more; half a letter's height when left out"),
                optional_port("dogleg_mm", ValueType::Number, ParamAccess::Item, "The level piece of a leader before its text on paper, 0 for none; a letter's height when left out. With `elbow_angle_deg` it is the least"),
                port("leader_meets", ValueType::Text, ParamAccess::Item, Some(json!("first_line")), "Where the leader reaches the text: `first_line`, just before it and level with it; `underline`, in a line under the text, which stands on it; or `between`, in a line between the first line of the text and the rest, all centred on it (`THIS DRAWING` over a room name)"),
                port("elbow_angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Leaders run level from the text, then at this angle from level to their point: 90 for right-angled ones, 45 and 60 for slanted ones, and flatter where an arrow would find no room. 0 runs them straight from just before the text"),
                optional_port("elbow_at", ValueType::Point, ParamAccess::List, "Points of the model the leaders bend at instead, one per point"),
                optional_port("text_at", ValueType::Point, ParamAccess::List, "Where each text begins (where its leader ends), as points of the model, one per note; in place of `offset_mm`"),
                optional_port("tips_per_note", ValueType::Int, ParamAccess::List, "How many of the `points` each note is about, in order: `[3, 1]` gives the first note three leaders and the second one"),
                port("column", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Line the texts up under one another beside the drawing (on its `side`), each as level with its point as room allows. Add dimensions first, so that the column stands clear of them"),
                optional_port("column_x", ValueType::Number, ParamAccess::Item, "Line the texts up with their leaders ending at this x of the drawing instead, left or right of all the points"),
                port("bare_leaders", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Draw the leaders of empty texts too, with nothing at their end, instead of leaving those notes out"),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing with its notes")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = [
            "drawing", "points", "texts", "arrow", "offset_mm", "text_height_mm", "width_mm", "ends", "leader_meets", "side",
            "elbow_angle_deg", "column", "align", "bare_leaders", "arrow_mm", "leader_color", "font", "leader_lineweight_mm",
            "letter_width", "color",
        ];
        let optional = ["elbow_at", "text_at", "tips_per_note", "column_x", "gap_mm", "dogleg_mm"];
        per_branch_with(inputs, &ports, &optional, &["drawing"], |b, optional| {
            let mut drawing = drawing_of(b[0])?;
            let (points, texts) = (points(b[1])?, texts(b[2])?);
            let (width, height) = (number(b[6], "width_mm")?, number(b[5], "text_height_mm")?);
            let font = both(b[16], b[16], b[18])?.0;
            check_letters(font.width)?;
            let end = choice(b[7], "ends", &[("arrow", LeaderEnd::Arrow), ("dot", LeaderEnd::Dot), ("none", LeaderEnd::Plain)])?;
            let meets = [
                ("first_line", LeaderMeets::FirstLine), ("underline", LeaderMeets::Underline), ("between", LeaderMeets::Between),
            ];
            let meets = choice(b[8], "leader_meets", &meets)?;
            let side = choice(b[9], "side", &[("auto", ""), ("left", "left"), ("right", "right"), ("both", "both")])?;
            let leftward = ["left", "right"].contains(&side).then_some(side == "left");
            let lean_deg = number(b[10], "elbow_angle_deg")?;
            let column = flag(b[11], "column")? || !optional[3].is_empty();
            let flush_left = choice(b[12], "align", &[("auto", false), ("left", true)])?;
            let (bare, arrow) = (flag(b[13], "bare_leaders")?, number(b[14], "arrow_mm")?);
            let ink = ink_of(b[15], "leader_color", "the colour of the text")?;
            let (before, own) = (drawing.entities.len(), ink_of(b[19], "color", "that of the layer")?);
            let painted = |mut d: Drawing| {
                if own != Ink::ByLayer {
                    d.entities[before..].iter_mut().for_each(|e| e.ink = own);
                }
                vec![vec![Value::Drawing(d)]]
            };
            let lineweight = line_of(b[17], "leader_lineweight_mm")?;
            let given = |i: usize| if optional[i].is_empty() { Ok(None) } else { number(optional[i], ["gap_mm", "dogleg_mm"][i - 4]).map(Some) };
            let (gap, landing) = (given(4)?, given(5)?);
            if side == "both" && (!column || !optional[3].is_empty()) {
                return Err(bad("`side` can be `both` for the notes of a `column` beside the drawing: set `column` and leave `column_x` out, or use `left`, `right` or `auto`"));
            }
            let placed = column || optional[..3].iter().any(|o| !o.is_empty());
            let looks = (width, end, meets, arrow, ink) != (0.0, LeaderEnd::Arrow, LeaderMeets::FirstLine, 0.0, Ink::ByLayer);
            let looks = looks || lineweight.is_some() || gap.is_some() || landing.is_some();
            let bent = placed || looks || !side.is_empty() || lean_deg != 0.0 || flush_left || bare;
            if !flag(b[3], "arrow")? {
                if placed {
                    return Err(bad("with `arrow` off a text is centred on its point, which leaves no use for `column`, `column_x`, `text_at`, `elbow_at` and `tips_per_note`: leave them out, or set `ends` to `none` for leaders without arrows"));
                }
                let texts = texts.iter().map(|t| note_text(t, width, height, font)).collect::<Result<Vec<_>, _>>()?;
                let align = leftward.map_or(Align::Center, |left| if left { Align::Right } else { Align::Left });
                return write_notes(drawing, &points, &texts, Err(align), height, font).map(painted);
            }
            let offsets: Vec<DVec2> = b[4].iter().map(|v| Ok(v.as_vector()?.truncate())).collect::<Result<_, CoreError>>()?;
            if !bent {
                return write_notes(drawing, &points, &texts, Ok(&offsets), height, font).map(painted);
            }
            let [elbows, text_at] = [optional[0], optional[1]].map(crate::finish::points);
            let place = match (text_at?, column) {
                (at, false) if !at.is_empty() => NotePlace::At(at),
                (at, true) if at.is_empty() && side == "both" => NotePlace::Columns,
                (at, true) if at.is_empty() => {
                    let x = (!optional[3].is_empty()).then(|| number(optional[3], "column_x")).transpose()?;
                    NotePlace::Column(x)
                }
                (_, true) => return Err(bad("a column gives every text its place, so `text_at` can't be used with it; leave one of them out")),
                _ => NotePlace::Offset(offsets),
            };
            let elbows = elbows?;
            if column && !elbows.is_empty() {
                return Err(bad("in a column the leaders bend where they don't cross, so `elbow_at` can't be used with it; leave one of them out"));
            }
            let counts = optional[2]
                .iter()
                .map(|v| usize::try_from(whole(v, "tips_per_note")?).map_err(|_| bad("tips_per_note can't be negative")))
                .collect::<Result<Vec<_>, _>>()?;
            drawing.add_notes(&NotesSpec {
                points,
                texts,
                bare,
                counts,
                via: elbows,
                place,
                leftward,
                flush_left,
                lean_deg,
                end,
                arrow,
                meets,
                gap,
                landing,
                ink,
                lineweight,
                width,
                height,
                letters: font,
            })?;
            Ok(painted(drawing))
        })
    }
}

/// Notes with an arrow each, straight to the text at `offsets`, or without arrows, lined up with their points.
fn write_notes(
    mut drawing: Drawing,
    points: &[DVec3],
    texts: &[String],
    offsets: Result<&[DVec2], Align>,
    height: f64,
    font: Letters,
) -> Result<Drawing, CoreError> {
    let before = drawing.entities.len();
    if texts.len() > points.len() {
        return Err(bad(format!("{} texts for {} point(s); give one per point at most", texts.len(), points.len())));
    }
    for (i, &p) in points.iter().enumerate() {
        let Some(text) = texts.get(i).or(texts.last()) else { break };
        match offsets {
            Ok(o) => drawing.add_note(p, text, Some(o.get(i).or(o.last()).copied().unwrap_or(DVec2::splat(12.0))), height)?,
            Err(align) => drawing.add_label(p, text, height, align)?,
        }
    }
    in_letters(&mut drawing, before, font);
    Ok(drawing)
}

pub(crate) struct TitleBlockNode;
impl NodeOp for TitleBlockNode {
    fn meta(&self) -> NodeMeta {
        let field = |name: &str, description: &str| {
            port(name, ValueType::Text, ParamAccess::Item, Some(json!("")), description)
        };
        NodeMeta {
            op: "title_block".into(),
            category: "drawing".into(),
            description: "A title block for `drawing_sheet`'s `title_block`: 180 mm wide on paper, with boxes for the project, title, drawing number, revision, names and date; the sheet fills in the scale and paper size. Boxes left empty stay on the sheet to fill in by hand. For a block of your own, draw it in paper millimetres with `drawing_curves` and `drawing_notes`; `<SCALE>` and `<PAPER>` in its text are filled in too.".into(),
            inputs: vec![
                field("project", "Project name"),
                field("title", "What the sheet shows"),
                field("number", "Drawing number, such as `A-101`"),
                field("revision", "Revision, such as `B`"),
                field("company", "Company, in a box of its own on top; left out when empty"),
                field("drawn_by", "Who drew it"),
                field("checked_by", "Who checked it"),
                field("date", "Date, as it should read"),
                optional_port("more", ValueType::Text, ParamAccess::List, "More boxes, each written `Label: value` (`Client: ACME`, `Material: S275`)"),
            ],
            outputs: vec![out_port("title_block", ValueType::Drawing, "The title block")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["project", "title", "number", "revision", "company", "drawn_by", "checked_by", "date"];
        per_branch_with(inputs, &ports, &["more"], &["title_block"], |b, optional| {
            let field = |i: usize| Ok::<_, CoreError>(single_item(b[i], ports[i])?.as_text()?.to_string());
            let more = texts(optional[0])?
                .iter()
                .filter(|t| !t.trim().is_empty())
                .map(|t| {
                    let (label, value) = t
                        .split_once(':')
                        .ok_or_else(|| bad(format!("`more` needs a label and a value with a colon between, such as `Client: ACME`; got '{t}'")))?;
                    Ok((label.trim().to_uppercase(), value.trim().to_string()))
                })
                .collect::<Result<Vec<_>, CoreError>>()?;
            let block = TitleBlock {
                project: field(0)?,
                title: field(1)?,
                number: field(2)?,
                revision: field(3)?,
                company: field(4)?,
                drawn_by: field(5)?,
                checked_by: field(6)?,
                date: field(7)?,
                more,
            };
            Ok(vec![vec![Value::Drawing(block.drawing())]])
        })
    }
}

#[cfg(test)]
mod tests {
    use algo_core::drawing::{Note, Shape, write_dxf};

    use super::*;
    use crate::{GraphDoc, default_registry, evaluate};

    /// A 100 x 60 x 10 block with a bore of 12 and whatever drawing nodes a test adds.
    fn run(nodes: serde_json::Value, wires: serde_json::Value, output: &str) -> Result<Drawing, String> {
        let mut all = vec![
            json!({ "id": "block", "op": "brep_box", "inputs": { "size_x": 100.0, "size_y": 60.0, "size_z": 10.0 } }),
            json!({ "id": "bore", "op": "brep_cylinder", "inputs": { "base": [20.0, 10.0, -20.0], "radius": 6.0, "height": 40.0 } }),
            json!({ "id": "part", "op": "brep_difference", "inputs": { "tolerance": 0.01 } }),
            json!({ "id": "plan", "op": "drawing_view", "inputs": { "view": "top" } }),
        ];
        all.extend(nodes.as_array().unwrap().iter().cloned());
        let mut joins = vec![
            json!({ "from": "block.brep", "to": "part.a" }),
            json!({ "from": "bore.brep", "to": "part.b" }),
            json!({ "from": "part.brep", "to": "plan.geometry" }),
        ];
        joins.extend(wires.as_array().unwrap().iter().cloned());
        let doc: GraphDoc =
            serde_json::from_value(json!({ "version": "0.1", "nodes": all, "wires": joins, "outputs": [output] })).unwrap();
        evaluate(&doc, &default_registry()).map_err(|e| e.to_string())?.collect_drawing()
    }

    fn dimension_texts(d: &Drawing) -> Vec<String> {
        let mut out = Vec::new();
        write_dxf(d, &mut out).unwrap();
        let text = String::from_utf8(out).unwrap();
        // The text entities inside the dimensions' own blocks.
        let blocks = text.split("SECTION\r\n  2\r\nBLOCKS").nth(1).unwrap().split("ENDSEC").next().unwrap();
        blocks.split("AcDbText\r\n").skip(1).step_by(2).filter_map(|t| t.split("  1\r\n").nth(1)?.lines().next().map(str::to_string)).collect()
    }

    #[test]
    fn a_dimensioned_plan_goes_on_a_framed_sheet() {
        let d = run(
            json!([
                { "id": "across", "op": "drawing_dimensions", "inputs": { "points": [[-50.0, 0.0, 0.0], [20.0, 10.0, 0.0], [50.0, 0.0, 0.0]], "sizes": "both" } },
                { "id": "up", "op": "drawing_dimensions", "inputs": { "along": "vertical", "texts": ["<> TYP."] } },
                { "id": "holes", "op": "drawing_radius_dimensions" },
                { "id": "corner", "op": "drawing_angle_dimensions", "inputs": { "vertex": [-50.0, -30.0, 0.0], "from": [50.0, -30.0, 0.0], "to": [-50.0, 30.0, 0.0] } },
                { "id": "notes", "op": "drawing_notes", "inputs": { "points": [[0.0, 0.0, 5.0], [-20.0, 0.0, 5.0]], "texts": ["FACE A", ""] } },
                { "id": "block_1", "op": "title_block", "inputs": { "project": "Jig", "more": ["Client: ACME"] } },
                { "id": "sheet", "op": "drawing_sheet", "inputs": { "titles": ["PLAN"], "paper": "A4", "notes": ["Deburr."] } }
            ]),
            json!([
                { "from": "plan.drawing", "to": "across.drawing" }, { "from": "across.drawing", "to": "up.drawing" },
                { "from": "up.drawing", "to": "holes.drawing" }, { "from": "holes.drawing", "to": "corner.drawing" },
                { "from": "corner.drawing", "to": "notes.drawing" }, { "from": "notes.drawing", "to": "sheet.drawings" },
                { "from": "block_1.title_block", "to": "sheet.title_block" }
            ]),
            "sheet.drawing",
        )
        .unwrap();
        assert_eq!(dimension_texts(&d), ["70", "30", "100", "60 TYP.", "%%c12", "90%%d"]);
        assert_eq!(d.page.map(|p| p.1), Some(DVec2::new(297.0, 210.0)));
        let notes = d.entities.iter().filter(|e| matches!(&e.shape, Shape::Leader { text, .. } if text == "FACE A")).count();
        assert_eq!(notes, 1);
    }

    #[test]
    fn a_title_block_alone_frames_the_sheet_on_a3() {
        let d = run(
            json!([{ "id": "tb", "op": "title_block" }, { "id": "sheet", "op": "drawing_sheet" }]),
            json!([{ "from": "plan.drawing", "to": "sheet.drawings" }, { "from": "tb.title_block", "to": "sheet.title_block" }]),
            "sheet.drawing",
        )
        .unwrap();
        assert_eq!((d.page.map(|p| p.1), d.plot_scale), (Some(DVec2::new(420.0, 297.0)), 0.5));
    }

    fn notes_with(inputs: serde_json::Value) -> Result<Drawing, String> {
        run(json!([{ "id": "n", "op": "drawing_notes", "inputs": inputs }]), json!([{ "from": "plan.drawing", "to": "n.drawing" }]), "n.drawing")
    }

    #[test]
    fn notes_only_become_shop_notes_when_asked_to() {
        let points = json!([[-40.0, 20.0, 5.0], [45.0, -20.0, 5.0], [40.0, 25.0, 5.0]]);
        let leaders = |d: &Drawing| d.entities.iter().filter(|e| matches!(e.shape, Shape::Leader { .. })).count();
        let notes = |d: &Drawing| -> Vec<Note> {
            d.entities.iter().filter_map(|e| if let Shape::Note(n) = &e.shape { Some((**n).clone()) } else { None }).collect()
        };
        let plain = notes_with(json!({ "points": points, "texts": ["A"], "offset_mm": [10.0, 5.0, 0.0], "text_height_mm": 3.0 })).unwrap();
        assert_eq!((leaders(&plain), notes(&plain).len()), (3, 0), "as they always were");

        let shop = json!({
            "points": points, "texts": ["SPEAKERS:\n\n(1X) LEFT", "(1X) RIGHT"], "tips_per_note": [2, 1], "column": true, "side": "both",
            "elbow_angle_deg": 90.0, "arrow_mm": 4.0, "leader_color": 1, "text_height_mm": 2.0
        });
        let d = notes_with(shop).unwrap();
        let n = notes(&d);
        assert_eq!((leaders(&d), n.len(), n[0].tips.len(), n[1].tips.len()), (0, 2, 2, 1));
        assert_eq!(n.iter().map(|n| (n.arrow, n.ink, n.leftward)).collect::<Vec<_>>(), [(4.0, Ink::Index(1), false), (4.0, Ink::Index(1), false)]);
        let one = notes_with(json!({ "points": [[-40.0, 20.0, 5.0], [45.0, -20.0, 5.0]], "texts": ["A"], "column": true, "side": "both" })).unwrap();
        assert_eq!(notes(&one).iter().map(|n| n.leftward).collect::<Vec<_>>(), [true, false]);
        // Without arrows, `side` says which end of the text is at the point.
        for (side, wanted) in [("auto", Align::Center), ("right", Align::Left), ("left", Align::Right)] {
            let label = notes_with(json!({ "points": [0.0, 0.0, 5.0], "texts": ["TO RACK\nPORT 1"], "arrow": false, "side": side })).unwrap();
            let Shape::Text { at, align, .. } = &label.entities.last().unwrap().shape else { panic!("{side}") };
            assert_eq!((*align, at.x), (wanted, 0.0), "{side}");
        }
        // Without arrows a text stands on its point, wrapped all the same.
        let names = notes_with(json!({ "points": [0.0, 0.0, 5.0], "texts": ["CONTROL ROOM AND STORE"], "arrow": false, "width_mm": 20.0 })).unwrap();
        assert!(names.entities.iter().any(|e| matches!(&e.shape, Shape::Text { text, .. } if text.lines().count() > 1)));
    }

    #[test]
    fn leaders_take_a_gap_a_dogleg_and_a_line_weight_of_their_own() {
        let written = |more: serde_json::Value| {
            let mut inputs = json!({
                "points": [[5.0, 5.0, 5.0]], "texts": ["SPEAKER"], "text_at": [[60.0, 40.0, 0.0]], "elbow_angle_deg": 45.0,
                "arrow_mm": 4.0, "leader_color": 1, "text_height_mm": 2.0
            });
            inputs.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
            let d = notes_with(inputs).unwrap();
            let Some(Shape::Note(n)) = d.entities.iter().map(|e| &e.shape).find(|s| matches!(s, Shape::Note(_))) else { panic!("no note") };
            let mut out = Vec::new();
            algo_core::drawing::write_dxf(&d, &mut out).unwrap();
            let text = String::from_utf8(out).unwrap().replace("\r\n", "\n");
            let leader = text.split("\nLEADER\n").nth(1).unwrap().split("\n  0\n").next().unwrap().to_string();
            let mut svg = Vec::new();
            algo_core::drawing::write_svg(&d, &mut svg).unwrap();
            let svg = String::from_utf8(svg).unwrap();
            ((n.gap, n.landing, n.lineweight), leader, svg)
        };
        let (own, leader, svg) = written(json!({ "gap_mm": 0.0, "dogleg_mm": 20.0, "leader_lineweight_mm": 0.05 }));
        assert_eq!(own, (Some(0.0), 20.0, Some(5)));
        let codes: Vec<&str> = leader.lines().map(str::trim).collect();
        assert!(codes.as_chunks::<2>().0.contains(&["370", "5"]), "{leader}");
        assert!(leader.contains("GAP0"), "{leader}");
        // 0.05 mm on paper, in a drawing plotted at twice its size.
        assert!(svg.contains(r##"stroke="#ff0000" stroke-width="0.025""##), "{svg}");
        // Left out they are as they were.
        let (usual, leader, _) = written(json!({}));
        assert_eq!(usual, (None, 2.0, None));
        assert!(!leader.contains("GAP") && !leader.contains("370"), "{leader}");
        for (inputs, says) in [
            (json!({ "leader_lineweight_mm": 5.0 }), "leader_lineweight_mm must be from 0.01 to 2.11"),
            (json!({ "gap_mm": -1.0 }), "gap_mm must be from 0 to 200"),
            (json!({ "dogleg_mm": 900.0 }), "dogleg_mm must be from 0 to 200"),
        ] {
            let mut all = json!({ "points": [[5.0, 5.0, 5.0]], "texts": ["A"] });
            all.as_object_mut().unwrap().extend(inputs.as_object().unwrap().clone());
            let e = notes_with(all).err().unwrap();
            assert!(e.contains(says), "{e}");
        }
    }

    #[test]
    fn notes_say_which_settings_go_together() {
        for (inputs, says) in [
            (json!({ "arrow": false, "column": true }), "`ends` to `none` for leaders without arrows"),
            (json!({ "column": true, "text_at": [[0.0, 0.0, 0.0]] }), "`text_at` can't be used with it"),
            (json!({ "column": true, "elbow_at": [[0.0, 0.0, 0.0]] }), "`elbow_at` can't be used with it"),
            (json!({ "side": "both" }), "set `column`"),
            (json!({ "side": "both", "column_x": 90.0 }), "leave `column_x` out"),
            (json!({ "leader_color": 300 }), "from 1 to 255, or 0"),
            (json!({ "leader_meets": "above" }), "first_line"),
            (json!({ "tips_per_note": [2] }), "count each of the 1 point(s) once"),
            (json!({ "elbow_angle_deg": 120.0 }), "from 0 to 90"),
        ] {
            let mut all = json!({ "points": [[10.0, 0.0, 5.0]], "texts": ["A"] });
            all.as_object_mut().unwrap().extend(inputs.as_object().unwrap().clone());
            let err = notes_with(all).unwrap_err();
            assert!(err.contains(says), "{err}");
        }
    }

    #[test]
    fn bad_settings_are_explained() {
        let with = |node: serde_json::Value| {
            run(json!([node]), json!([{ "from": "plan.drawing", "to": "d.drawing" }]), "d.drawing").unwrap_err()
        };
        for (inputs, says) in [
            (json!({ "along": "sideways" }), "horizontal, vertical, aligned"),
            (json!({ "side": "left" }), "`below` or `above`"),
            (json!({ "points": [[0.0, 0.0, 0.0]] }), "one point"),
            (json!({ "points": [[0.0, 0.0, 0.0], [0.0, 9.0, 0.0]] }), "apart horizontally"),
            (json!({ "along": "aligned" }), "at least two"),
            (json!({ "texts": ["a", "b"] }), "2 texts for 1"),
            (json!({ "decimals": 12 }), "from 0 to 8"),
            (json!({ "text_height_mm": 0.0 }), "text_height_mm"),
        ] {
            let err = with(json!({ "id": "d", "op": "drawing_dimensions", "inputs": inputs }));
            assert!(err.contains(says), "{err}");
        }
        let sheet = |inputs: serde_json::Value| {
            run(json!([{ "id": "s", "op": "drawing_sheet", "inputs": inputs }]), json!([{ "from": "plan.drawing", "to": "s.drawings" }]), "s.drawing")
                .unwrap_err()
        };
        assert!(sheet(json!({ "paper": "B7" })).contains("unknown paper"));
        assert!(sheet(json!({ "paper": "A4", "plot_scale": 0.1 })).contains("do not fit A4 paper"));
        let err = run(json!([{ "id": "t", "op": "title_block", "inputs": { "more": ["no colon"] } }]), json!([]), "t.title_block").unwrap_err();
        assert!(err.contains("Client: ACME"), "{err}");
    }
}
