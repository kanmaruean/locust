//! The fonts of drawings: the ports that name one, and the node that gives a whole drawing its usual
//! one. The work is done by `algo_core::drawing`.

use std::collections::BTreeMap;

use algo_core::drawing::Letters;
use algo_core::{CoreError, DataTree, Value, ValueType};
use serde_json::json;

use crate::drawing::{bad, number};
use crate::finish::per_branch_with;
use crate::nodes::single_item;
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const FONT: &str = "Font of the texts, as Windows names it: `Arial Narrow`, `Browallia New`, with ` Bold` after it for bold letters; or an AutoCAD font file such as `romans.shx`. Empty for the usual one: Arial, or what `drawing_font` gives the whole drawing";
const HEADING_FONT: &str = "Font of the labels and headings, written like `font` (`Arial Narrow Bold`); empty for that of the other texts";

pub(crate) fn font_port() -> PortSpec {
    port("font", ValueType::Text, ParamAccess::Item, Some(json!("")), FONT)
}

pub(crate) fn heading_port() -> PortSpec {
    port("heading_font", ValueType::Text, ParamAccess::Item, Some(json!("")), HEADING_FONT)
}

/// A height or another size that goes by the others when it is left at 0.
pub(crate) fn size_port(name: &str, what: &str) -> PortSpec {
    port(name, ValueType::Number, ParamAccess::Item, Some(json!(0.0)), what)
}

/// Its value.
pub(crate) fn size_of(slice: &[Value], name: &str) -> Result<Option<f64>, CoreError> {
    Ok(Some(number(slice, name)?).filter(|v| *v != 0.0))
}

/// The letters a `font` port names.
pub(crate) fn letters(slice: &[Value], name: &str) -> Result<Letters, CoreError> {
    Letters::named(single_item(slice, name)?.as_text()?)
}

/// Those of the texts and, where they have a font of their own, of the headings, both `width` wide.
pub(crate) fn both(font: &[Value], heading: &[Value], width: &[Value]) -> Result<(Letters, Option<Letters>), CoreError> {
    let width = number(width, "letter_width")?;
    let own = Letters { width, ..letters(heading, "heading_font")? };
    Ok((Letters { width, ..letters(font, "font")? }, own.font.map(|_| own)))
}

pub(crate) struct DrawingFontNode;
impl NodeOp for DrawingFontNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "drawing_font".into(),
            category: "drawing".into(),
            description: "Give a whole drawing one font: every text, dimension and attribute on it, on its sheets and in its blocks that has no font of its own yet. Parts whose own `font` was set keep it, and so do texts that `import_dxf` read with a font and files that are only referenced. Put it last, after `drawing_layout`. Text heights and places stay; line breaks and texts made smaller to fit stay as they were for Arial, so for a font with wider letters set `font` on the title block, tables and notes themselves. In DXF each font becomes a text style (`ARIAL-NARROW-BOLD`). The font itself is not in the file: it has to be on the computer that opens it.".into(),
            inputs: vec![
                port("drawing", ValueType::Drawing, ParamAccess::Item, None, "The drawing, with its sheets if it has any"),
                port("font", ValueType::Text, ParamAccess::Item, None, "The font as Windows names it: `Arial Narrow`, `Browallia New`, with ` Bold` after it for bold letters; or an AutoCAD font file such as `romans.shx`"),
            ],
            outputs: vec![out_port("drawing", ValueType::Drawing, "The drawing in that font")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch_with(inputs, &["drawing", "font"], &[], &["drawing"], |b, _| {
            let usual = letters(b[1], "font")?;
            if usual.font.is_none() {
                return Err(bad("`font` is empty; name one, such as `Arial Narrow`, or leave this node out to keep Arial"));
            }
            let drawing = single_item(b[0], "drawing")?.as_drawing()?;
            Ok(vec![vec![Value::Drawing(drawing.with_font(usual))]])
        })
    }
}

#[cfg(test)]
mod tests;
