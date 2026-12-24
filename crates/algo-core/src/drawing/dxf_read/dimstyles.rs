//! The dimension styles of a file, for new dimensions to use.

use std::collections::BTreeMap;
use std::sync::Arc;

use super::build::Build;
use super::pairs::Pair;
use crate::drawing::cad_style::VARIABLES;
use crate::drawing::color::nearest_index;
use crate::drawing::CadStyle;

/// The record of a dimension style.
pub(super) struct Record<'a> {
    pub name: String,
    pub pairs: Vec<Pair<'a>>,
}

/// The group codes of the arrows of a style: a handle, and in old files a name.
const HEADS: [(i32, i32); 4] = [(341, 0), (342, 5), (343, 6), (344, 7)];

/// The index of a colour, which LibreDWG writes the way DWG files hold it: its kind in the top byte.
fn color(value: f64) -> f64 {
    let raw = value as i64;
    if value.abs() <= 256.0 || !(i64::from(i32::MIN)..=i64::from(u32::MAX)).contains(&raw) {
        return value;
    }
    let [kind, r, g, b] = (raw as u32).to_be_bytes();
    match kind {
        0xC1 => 0.0,
        0xC2 => f64::from(nearest_index([r, g, b])),
        0xC3 => f64::from(b),
        // By layer, as for a colour that says nothing.
        _ => 256.0,
    }
}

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
            let value = if (176..=178).contains(&code) { value.map(color) } else { value };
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

#[cfg(test)]
mod tests {
    use super::color;

    #[test]
    fn colors_as_dwg_files_hold_them_are_read() {
        let raw = |v: u32| f64::from(v as i32);
        assert_eq!([0.0, 7.0, 256.0].map(color), [0.0, 7.0, 256.0]);
        assert_eq!([0xC000_0000, 0xC100_0000, 0xC300_0005, 0xC2FF_0000].map(|v| color(raw(v))), [256.0, 0.0, 5.0, 1.0]);
        assert_eq!(color(f64::from(0xC000_0000_u32)), 256.0);
    }
}
