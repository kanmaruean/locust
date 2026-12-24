//! The dimension styles of a file, for new dimensions to use.

use std::collections::BTreeMap;
use std::sync::Arc;

use super::build::Build;
use super::pairs::Pair;
use crate::drawing::cad_style::VARIABLES;
use crate::drawing::CadStyle;

/// The record of a dimension style.
pub(super) struct Record<'a> {
    pub name: String,
    pub pairs: Vec<Pair<'a>>,
}

/// The group codes of the arrows of a style: a handle, and in old files a name.
const HEADS: [(i32, i32); 4] = [(341, 0), (342, 5), (343, 6), (344, 7)];

impl<'a> Build<'a, '_> {
    /// The dimension styles, their sizes for a drawing in millimetres. The styles for one kind of
    /// dimensions (`NAME$0`) are in the ones they belong to.
    pub fn dim_styles(&mut self) -> Arc<Vec<CadStyle>> {
        let records = std::mem::take(&mut self.tables.dim_records);
        let mut styles: Vec<CadStyle> = records.iter().map(|r| self.dim_style(r)).collect();

        let kind = |name: &str| -> Option<(String, u8)> {
            let (parent, kind) = name.rsplit_once('$')?;
            Some((parent.to_uppercase(), kind.parse().ok()?))
        };
        let names: Vec<String> = styles.iter().map(|s| s.name.to_uppercase()).collect();
        let mut kinds: BTreeMap<usize, Vec<(u8, CadStyle)>> = BTreeMap::new();
        for i in (0..styles.len()).rev() {
            let Some((parent, kind)) = kind(&styles[i].name) else { continue };
            if let Some(p) = names.iter().position(|n| *n == parent).filter(|p| *p != i) {
                kinds.entry(p).or_default().push((kind, std::mem::take(&mut styles[i])));
            }
        }
        for (p, all) in kinds {
            styles[p].kinds.extend(all);
        }
        styles.retain(|s| !s.name.is_empty());
        Arc::new(styles)
    }

    fn dim_style(&mut self, record: &Record<'a>) -> CadStyle {
        let first = |code: i32| record.pairs.iter().find(|p| p.code == code);
        let mut values: BTreeMap<u16, f64> = BTreeMap::new();
        for (code, ..) in VARIABLES {
            let value = first(i32::from(code)).and_then(Pair::real).filter(|v| v.is_finite());
            values.extend(value.map(|v| (code, v)));
        }
        if self.unit != 1.0 {
            // Sizes in the file's unit, and what it says about them.
            let of = |code| values.get(&code).copied().unwrap_or(1.0);
            let (scale, factor) = (of(40) * self.unit, of(144) / self.unit);
            values.extend([(40, scale), (144, factor)]);
        }
        let mut heads = BTreeMap::new();
        for (code, old) in HEADS {
            let handle = first(code).map(|p| self.letters.name(p.text()).to_uppercase());
            let named = first(old).filter(|_| old > 0).map(|p| self.letters.name(p.text()));
            let name = handle.and_then(|h| self.tables.block_names.get(&h).cloned()).or(named);
            // They are one unit long, whatever that is.
            heads.extend(self.whole_block(&name.unwrap_or_default().to_uppercase()).map(|b| (code as u16, b)));
        }
        let text = first(340).and_then(|p| self.tables.style_handles.get(&self.letters.name(p.text()).to_uppercase()));
        let text = text.or_else(|| self.tables.text_styles.get("STANDARD")).cloned();
        let look = text.as_ref().and_then(|t| self.tables.styles.get(&t.name.to_uppercase()));
        let post = |code: i32| first(code).map(|p| self.letters.name(p.text())).unwrap_or_default();
        CadStyle {
            name: record.name.clone(),
            values,
            post: post(3),
            other_post: post(4),
            heads,
            letters: look.map(|s| s.lettering).unwrap_or_default(),
            text,
            kinds: BTreeMap::new(),
        }
    }
}
