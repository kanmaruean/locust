//! Emptying parts of a sheet: what lies wholly in one goes, and of a block that only reaches into one
//! its texts there, so that a table keeps its lines.

use std::collections::HashMap;
use std::sync::Arc;

use glam::{DAffine2, DVec2};

use crate::drawing::flat::mean_scale;
use crate::drawing::{Block, Drawing, Entity, Insert, Shape};

/// The most texts looked at: blocks in blocks can make any number of them.
const MOST: usize = 1_000_000;

/// The parts of a sheet to empty, in millimetres on the paper.
pub(super) struct Clear {
    parts: Vec<[DVec2; 2]>,
    /// How many texts of blocks were left out.
    pub texts: usize,
    looked_at: usize,
    /// Whether there are texts in a block, or in those in it.
    says: HashMap<*const Block, bool>,
}

impl Clear {
    /// By two opposite corners each.
    pub fn new(parts: &[[DVec2; 2]]) -> Self {
        let parts = parts.iter().map(|[a, b]| [a.min(*b), a.max(*b)]).collect();
        Self { parts, texts: 0, looked_at: 0, says: HashMap::new() }
    }

    /// Whether a box lies wholly in one of them.
    pub fn holds(&self, lo: DVec2, hi: DVec2) -> bool {
        self.parts.iter().any(|[a, b]| lo.cmpge(*a).all() && hi.cmple(*b).all())
    }

    /// Whether a text of a block goes, which `there` puts on the paper.
    fn takes(&mut self, text: &Shape, scale: f64, there: &DAffine2) -> bool {
        self.looked_at += 1;
        if self.looked_at > MOST {
            return false;
        }
        let bounds = text.transformed(there, 0.01).bounds(scale * mean_scale(&there.matrix2));
        let goes = bounds.is_some_and(|(lo, hi)| self.holds(lo, hi));
        self.texts += usize::from(goes);
        goes
    }

    /// What an insert on the sheet became, one or taken apart, without its texts in these parts.
    pub fn block_on_sheet(&mut self, entities: Vec<Entity>) -> Vec<Entity> {
        let mut d = Drawing { entities, plot_scale: 1.0, ..Drawing::default() };
        self.drawing(&mut d, &DAffine2::IDENTITY);
        d.entities
    }

    /// The block's texts in these parts are gone where `i` puts it, and only there.
    fn insert(&mut self, i: &mut Insert, onto: &DAffine2) {
        if self.parts.is_empty() || i.block.link.is_some() {
            return;
        }
        let there = *onto * i.transform(1.0);
        let scale = i.block.drawing.plot_scale;
        let shown: Vec<(usize, Shape)> = {
            let values = i.all_values();
            let says = |n: usize| values.get(n).map_or("", |v| v.1.as_str());
            let all = i.attributes_by_number().into_iter().filter(|(n, a)| !a.invisible && !says(*n).trim().is_empty());
            all.map(|(n, a)| (n, a.text(says(n), &DAffine2::IDENTITY, false))).collect()
        };
        let gone: Vec<usize> = shown.into_iter().filter(|(_, text)| self.takes(text, scale, &there)).map(|(n, _)| n).collect();
        if !gone.is_empty() {
            i.values = i.all_values();
            i.own.retain(|o| !gone.contains(&o.0));
            i.own.extend(gone.into_iter().map(|n| (n, None)));
        }
        if let Some(block) = self.block(&i.block, &there) {
            i.block = block;
        }
    }

    /// The block without its texts in these parts; none when it has none there.
    fn block(&mut self, b: &Arc<Block>, there: &DAffine2) -> Option<Arc<Block>> {
        if self.looked_at > MOST || !self.says(b) {
            return None;
        }
        let before = self.texts;
        let mut inside = b.drawing.clone();
        self.drawing(&mut inside, there);
        (self.texts > before).then(|| Arc::new(Block::new(b.name.clone(), b.base, inside, b.attributes.clone()).showing(b.side.clone())))
    }

    fn drawing(&mut self, d: &mut Drawing, there: &DAffine2) {
        let usual = d.plot_scale;
        d.entities.retain_mut(|e| match &mut e.shape {
            Shape::Text { .. } | Shape::Styled(_) => !self.takes(&e.shape, e.scale.unwrap_or(usual), there),
            Shape::Insert(i) => {
                self.insert(i, there);
                true
            }
            _ => true,
        });
    }

    fn says(&mut self, b: &Arc<Block>) -> bool {
        if let Some(known) = self.says.get(&Arc::as_ptr(b)) {
            return *known;
        }
        let says = b.drawing.entities.iter().any(|e| match &e.shape {
            Shape::Text { .. } | Shape::Styled(_) => true,
            Shape::Insert(i) => !i.attributes_by_number().is_empty() || self.says(&i.block),
            _ => false,
        });
        self.says.insert(Arc::as_ptr(b), says);
        says
    }
}
