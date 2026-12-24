//! Which part of a block an insert shows, where a file clips it: a `SPATIAL_FILTER` in dictionaries
//! of the insert's own.

use std::collections::HashMap;

use glam::{DAffine3, DMat3, DVec2, DVec3};

use super::pairs::{Item, Pair, handle, points};

/// The edges of what inserts show, in the file's coordinates of their blocks, by the handles of the
/// inserts' dictionaries. `None` stands for one with broken numbers.
pub(super) type Clips = HashMap<u64, Option<Vec<DVec2>>>;

pub(super) fn clips(objects: &[Item]) -> Clips {
    let mut filters = HashMap::new();
    for o in objects.iter().filter(|o| o.kind == "SPATIAL_FILTER") {
        let own = o.pairs.iter().position(|p| p.code == 100).map_or(&[][..], |n| &o.pairs[n..]);
        // One that is turned off cuts nothing away.
        let is_on = own.iter().find(|p| p.code == 71).and_then(Pair::whole) != Some(0);
        if let Some(own_handle) = o.text(5).and_then(handle).filter(|_| is_on) {
            filters.insert(own_handle, outline(own));
        }
    }
    // The insert's dictionary has one of filters, and that has the filter.
    let within = |name: &[u8], inner: &Clips| -> Clips {
        let all = objects.iter().filter(|o| o.kind == "DICTIONARY" && !inner.is_empty());
        all.filter_map(|o| Some((o.text(5).and_then(handle)?, inner.get(&entry(o, name)?)?.clone()))).collect()
    };
    within(b"ACAD_FILTER", &within(b"SPATIAL", &filters))
}

/// The handle of what a dictionary has under a name.
fn entry(dictionary: &Item, name: &[u8]) -> Option<u64> {
    let mut rest = dictionary.pairs.iter();
    rest.find(|p| p.code == 3 && p.text().trim_ascii().eq_ignore_ascii_case(name))?;
    rest.next().filter(|p| matches!(p.code, 350 | 360)).and_then(|p| handle(p.text()))
}

fn outline(filter: &[Pair]) -> Option<Vec<DVec2>> {
    let corners = match points(filter, 10)[..] {
        // Two points are opposite corners of a rectangle.
        [a, b] => vec![a, DVec3::new(b.x, a.y, 0.0), b, DVec3::new(a.x, b.y, 0.0)],
        ref all if all.len() > 2 => all.to_vec(),
        _ => return None,
    };
    // A distance to a plane in front can come before the matrices.
    let numbers: Vec<f64> = filter.iter().filter(|p| p.code == 40).map_while(Pair::real).collect();
    let (to_block, to_edge) = numbers[numbers.len().checked_sub(24)?..].split_at(12);
    let whole = matrix(to_block) * matrix(to_edge).inverse();
    let out: Vec<DVec2> = corners.into_iter().map(|p| whole.transform_point3(p.truncate().extend(0.0)).truncate()).collect();
    out.iter().all(|p| p.is_finite()).then_some(out)
}

/// Rows of three numbers for the turn and one for the place.
fn matrix(m: &[f64]) -> DAffine3 {
    let row = |r: usize| DVec3::new(m[4 * r], m[4 * r + 1], m[4 * r + 2]);
    let at = DVec3::new(m[3], m[7], m[11]);
    DAffine3::from_mat3_translation(DMat3::from_cols(row(0), row(1), row(2)).transpose(), at)
}
