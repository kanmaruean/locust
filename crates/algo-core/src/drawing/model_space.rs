//! Drawings made for different plot scales together in one model, for sheets to look at.

use glam::DVec2;

use super::{Drawing, Layout, bad};
use crate::error::Result;

/// Paper kept clear between drawings, at the bigger of their scales: a viewport as wide as A3 that
/// looks at the middle of one never shows the next.
const CLEAR: f64 = 420.0;

/// Drawings in one model space, each keeping the plot scale of its own that is given with it or
/// that it has. `gap` sets them side by side, the first where it is, that far apart (0 picks what
/// keeps them out of each other's viewports); without one they stay where they are. Sheets they
/// have come along, looking at what they looked at. Also gives the middle of each.
pub fn model_space(drawings: &[(&Drawing, Option<f64>)], gap: Option<f64>) -> Result<(Drawing, Vec<DVec2>)> {
    let scales = drawings.iter().map(|(d, s)| s.or(Some(d.plot_scale)).filter(|s| *s > 0.0));
    let scales: Vec<Option<f64>> = scales.collect();
    if let Some(s) = drawings.iter().filter_map(|d| d.1).find(|s| !s.is_finite() || *s < 0.0) {
        return Err(bad(format!("a plot scale must be zero or more, got {s}")));
    }
    if let Some(g) = gap.filter(|g| !g.is_finite() || *g < 0.0) {
        return Err(bad(format!("the gap between drawings must be zero or more, got {g}")));
    }
    // One that has no scale yet leaves the whole without, for the first sheet to settle.
    let usual = if scales.iter().all(Option::is_some) { scales.first().copied().flatten() } else { None };
    let mut out = Drawing { plot_scale: usual.unwrap_or(0.0), ..Drawing::default() };
    let mut middles = Vec::new();
    // The bottom of the first, and the right edge and scale of the last.
    let mut placed: Option<(f64, f64, f64)> = None;
    for ((d, _), own) in drawings.iter().zip(&scales) {
        let scale = own.unwrap_or_else(|| d.resolved_scale());
        let corners = d.bounds_at(scale, |_| true);
        let (lo, hi) = corners.unwrap_or_default();
        let by = match (gap, placed) {
            (Some(gap), Some((bottom, right, last))) if corners.is_some() => {
                let gap = if gap > 0.0 { gap } else { CLEAR * scale.max(last) };
                // Whole millimetres, so that sizes stay easy to read.
                DVec2::new((right + gap - lo.x).ceil(), (bottom - lo.y).round())
            }
            _ => DVec2::ZERO,
        };
        let first = out.entities.len();
        out.add_moved(d, by);
        for e in &mut out.entities[first..] {
            e.scale = e.scale.or(*own).filter(|s| Some(*s) != usual);
        }
        if corners.is_some() {
            placed = Some((placed.map_or(lo.y, |p| p.0), hi.x + by.x, scale));
        }
        middles.push(0.5 * (lo + hi) + by);
    }
    // Drawings that kept their place and view can still be dimensioned in the model's coordinates.
    let mut frames = drawings.iter().map(|(d, _)| d.frame);
    let frame = frames.next().flatten();
    if drawings.len() == 1 || (gap.is_none() && frames.all(|f| f == frame)) {
        out.frame = frame;
    }
    name_apart(&mut out.layouts);
    Ok((out, middles))
}

/// Drawings with sheets as one: the same model given several times is there once, with the sheets
/// of each, and different ones stand side by side.
pub fn join_sheets(drawings: &[&Drawing]) -> Result<Drawing> {
    let mut models: Vec<Drawing> = Vec::new();
    for d in drawings {
        let same = |m: &&mut Drawing| m.plot_scale == d.plot_scale && m.layers == d.layers && m.entities == d.entities;
        match models.iter_mut().find(same) {
            Some(m) => {
                let new: Vec<_> = d.layouts.iter().filter(|l| !m.layouts.contains(l)).cloned().collect();
                m.layouts.extend(new);
            }
            None => models.push((*d).clone()),
        }
    }
    let mut out = match &models[..] {
        [_] => models.remove(0),
        _ => model_space(&models.iter().map(|m| (m, None)).collect::<Vec<_>>(), Some(0.0))?.0,
    };
    name_apart(&mut out.layouts);
    Ok(out)
}

/// Give sheets that share a name a number after it, all but the first.
fn name_apart(layouts: &mut [Layout]) {
    for i in 1..layouts.len() {
        let name = layouts[i].name.clone();
        let numbered = (2..).map(|k| format!("{name} ({k})"));
        let free = |n: &String| !layouts[..i].iter().any(|l| l.name.eq_ignore_ascii_case(n));
        if let Some(free) = std::iter::once(name.clone()).chain(numbered).find(free) {
            layouts[i].name = free;
        }
    }
}
