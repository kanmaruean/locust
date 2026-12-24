//! Sheets as they plot: what each viewport shows moved, turned, scaled and cut off at its edges, and
//! what is on the paper over it. SVG, PDF, PNG and the preview show a drawing with sheets
//! this way.

use std::borrow::Cow;

use glam::DVec2;

use super::clip::Window;
use super::fill::hatch_pattern;
use super::sheet::{PAPER_EDGE, rectangle};
use super::{Drawing, Entity, Fill, HATCH_SPACING, Layer, Layout, Linetype, Pen, Plotting, Shape, Viewport, bad};
use crate::error::Result;

/// Room left between sheets shown side by side, in millimetres.
const GAP: f64 = 20.0;

/// How far chords may lie off an arc on the paper, where it can't stay an arc.
const FINE: f64 = 0.01;

/// The model as every viewport that hides the same layers sees it, and the corners of its shapes.
struct Seen<'a> {
    frozen: &'a [String],
    model: Cow<'a, Drawing>,
    corners: Vec<Option<(DVec2, DVec2)>>,
}

impl Drawing {
    /// A sheet as it plots, in paper millimetres at a plot scale of 1, with the edge of the paper.
    pub fn sheet_view(&self, index: usize) -> Result<Drawing> {
        let layout = self.layouts.get(index).ok_or_else(|| {
            bad(format!("there is no sheet {}: the drawing has {}", index + 1, self.layouts.len()))
        })?;
        self.check()?;
        Ok(self.view_of(layout, &mut Vec::new()))
    }

    /// Every sheet as it plots, one after the other: together they take less work than each alone.
    pub(super) fn sheet_views(&self) -> impl Iterator<Item = Drawing> + '_ {
        let mut seen = Vec::new();
        self.layouts.iter().map(move |l| self.view_of(l, &mut seen))
    }

    /// What there is to look at: the sheets side by side, or the drawing itself without any.
    pub(super) fn shown(&self) -> Cow<'_, Drawing> {
        if self.layouts.is_empty() {
            return Cow::Borrowed(self);
        }
        let mut views = self.sheet_views();
        if self.layouts.len() == 1 {
            return Cow::Owned(views.next().unwrap_or_default());
        }
        let mut out = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let mut left = 0.0;
        for (view, layout) in views.zip(&self.layouts) {
            out.add_moved(&view, DVec2::X * left);
            left += layout.paper.size.x + GAP;
        }
        Cow::Owned(out)
    }

    fn view_of<'a>(&'a self, layout: &'a Layout, seen: &mut Vec<Seen<'a>>) -> Drawing {
        let paper = layout.paper.size;
        let mut out = Drawing { plot_scale: 1.0, page: Some((DVec2::ZERO, paper)), ..Drawing::default() };
        let edge = out.layer(Layer::new(PAPER_EDGE, 8, Linetype::Continuous, 0));
        out.push(edge, rectangle(DVec2::ZERO, paper));
        // A layer both the model and the paper have is the model's, as in a file; but a sheet that came
        // with a file keeps its layers.
        let sheet = layout.sheet.flat();
        let kept = layout.plotting.is_some();
        let layer = |i: usize| {
            let l = &sheet.layers[i];
            self.layers.iter().find(|m| !kept && m.name.eq_ignore_ascii_case(&l.name)).unwrap_or(l).clone()
        };
        if kept {
            sheet.layers.iter().for_each(|l| {
                out.layer(l.clone());
            });
        }
        let (pictures, rest) = sheet.pictures_behind();
        // Pictures on the paper lie under the views, as a watermark does. Those of files lie over
        // them, as everything on the paper does when CAD programs plot it.
        for e in pictures {
            let layer = out.layer(layer(e.layer));
            out.entities.push(Entity { layer, ..e.clone() });
        }
        for v in &layout.viewports {
            let known = seen.iter().position(|s| s.frozen == v.frozen).unwrap_or_else(|| {
                let finest = self.layouts.iter().flat_map(|l| &l.viewports).map(|v| v.scale).fold(f64::INFINITY, f64::min);
                let model = self.flat_without(&|l| v.hides(l), Some(FINE * finest));
                let usual = model.resolved_scale();
                let bounds = |e: &Entity| e.shape.bounds_in(e.scale.unwrap_or(usual), model.letters_of(e));
                let corners = model.entities.iter().map(bounds).collect();
                seen.push(Seen { frozen: &v.frozen, model, corners });
                seen.len() - 1
            });
            out.look_through(v, &seen[known], layout.plotting.as_deref());
        }
        for v in layout.viewports.iter().filter(|v| v.border) {
            let edge = v.edge_layer(|n| sheet.layers.iter().chain(&self.layers).find(|l| l.name.eq_ignore_ascii_case(n)));
            let edge = out.layer(edge);
            let (lo, hi) = v.corners();
            out.push(edge, rectangle(lo, hi));
        }
        let map: Vec<usize> = (0..sheet.layers.len()).map(|i| out.layer(layer(i))).collect();
        let rest = rest.into_iter().map(|e| {
            // Lines of blocks keep their width, whatever scale those are put on the paper at.
            let sized = e.shape.on_paper() || matches!(e.shape, Shape::Hatch(_));
            let letters = sheet.letters_on(e, &out.layers[map[e.layer]]);
            Entity { layer: map[e.layer], scale: e.scale.filter(|_| sized), letters, ..e.clone() }
        });
        let rest: Vec<Entity> = rest.collect();
        out.entities.extend(rest);
        out
    }

    /// Add what is seen through a viewport, dashes as long as the sheet's `plotting` makes them.
    fn look_through(&mut self, v: &Viewport, seen: &Seen, plotting: Option<&Plotting>) {
        let model = &*seen.model;
        let usual = model.resolved_scale();
        let to_paper = v.transform();
        let (lo, hi) = v.corners();
        let window = Window::new(lo, hi);
        // Its box in the model, a little big when it is turned.
        let to_model = to_paper.inverse();
        let corners = |lo: DVec2, hi: DVec2| [lo, hi, DVec2::new(lo.x, hi.y), DVec2::new(hi.x, lo.y)];
        let places = corners(lo, hi).map(|p| to_model.transform_point2(p));
        let from = places.into_iter().fold(DVec2::splat(f64::INFINITY), DVec2::min);
        let to = places.into_iter().fold(DVec2::splat(f64::NEG_INFINITY), DVec2::max);
        let mut layers = vec![None; model.layers.len()];
        for (e, bounds) in model.entities.iter().zip(&seen.corners) {
            let Some((lo, hi)) = *bounds else { continue };
            if lo.x > to.x || lo.y > to.y || hi.x < from.x || hi.y < from.y {
                continue;
            }
            let layer = *layers[e.layer].get_or_insert_with(|| self.layer(model.layers[e.layer].clone()));
            let whole = corners(lo, hi).iter().all(|p| window.holds(to_paper.transform_point2(*p)));
            let paper = e.scale.unwrap_or(usual);
            let letters = model.letters_of(e);
            for part in e.shape.drawn_in(paper, letters).iter() {
                let placed = match part {
                    // The lines of a hatch start from the model's origin and turn with it.
                    Shape::Hatch(loops) => {
                        let lines = vec![hatch_pattern(HATCH_SPACING * paper)];
                        Shape::Fill(Fill { name: "ANSI31".into(), loops: loops.clone(), lines, size: None }).transformed(&to_paper, FINE)
                    }
                    part => part.transformed(&to_paper, FINE),
                };
                // Lines keep their width and dashes at any scale; text is made for one.
                let sized = matches!(placed, Shape::Text { .. });
                let scale = Some(paper / v.scale).filter(|s| sized && *s != 1.0);
                let mut pen = e.pen;
                if let Some(p) = plotting {
                    let linetype = pen.linetype.unwrap_or(model.layers[e.layer].linetype);
                    let long = pen.dashes.unwrap_or(1.0);
                    if pen.goes_by_sheet(linetype) {
                        let long = long * p.dashes / if p.dashes_on_paper { 1.0 } else { v.scale };
                        pen = Pen { dashes: Some(long), counted: false, ..pen };
                    } else if !p.dashes_on_paper && paper != v.scale {
                        pen.dashes = Some(long * paper / v.scale);
                    }
                }
                let own = Some(letters).filter(|l| sized && *l != self.layers[layer].letters);
                let mut add = |shape| self.entities.push(Entity { layer, shape, ink: e.ink, pen, scale, letters: own });
                if whole {
                    add(placed);
                } else {
                    window.cut_in(&placed, paper / v.scale, letters).into_iter().for_each(&mut add);
                }
            }
        }
    }
}
