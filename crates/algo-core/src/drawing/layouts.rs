//! Sheets of paper (layouts in CAD programs): what is drawn on the paper itself, and viewports
//! that look at the model, each at its own scale and with its own layers hidden.

use glam::DVec2;

use super::{Drawing, Paper};

/// One sheet.
#[derive(Debug, Clone, PartialEq)]
pub struct Layout {
    /// The name on its tab.
    pub name: String,
    pub paper: Paper,
    /// Drawn on the paper: border, title block, view titles and notes, in millimetres from the
    /// lower left corner, at a plot scale of 1.
    pub sheet: Drawing,
    pub viewports: Vec<Viewport>,
}

/// A window in a sheet through which the model is seen.
#[derive(Debug, Clone, PartialEq)]
pub struct Viewport {
    /// Its lower left corner and size on the paper, in millimetres.
    pub at: DVec2,
    pub size: DVec2,
    /// The point of the model in its middle.
    pub look_at: DVec2,
    /// Model millimetres per paper millimetre: 50 for 1:50.
    pub scale: f64,
    /// How far the model is turned in it, counterclockwise in radians.
    pub turn: f64,
    /// Names of the layers hidden in it alone. `*` stands for any letters, so `PLAN|*` is every
    /// layer of the external reference `PLAN`.
    pub frozen: Vec<String>,
    /// Whether its edge is drawn when the sheet is plotted.
    pub border: bool,
}

impl Viewport {
    /// Whether `layer` is hidden in this viewport.
    pub fn hides(&self, layer: &str) -> bool {
        self.frozen.iter().any(|pattern| matches_name(pattern, layer))
    }

    /// Lower and upper corners on the paper.
    pub fn corners(&self) -> (DVec2, DVec2) {
        (self.at, self.at + self.size)
    }
}

/// Whether a layer is meant by a name in which `*` stands for any letters; case doesn't matter.
pub fn matches_name(pattern: &str, name: &str) -> bool {
    let (pattern, name) = (pattern.trim().to_uppercase(), name.trim().to_uppercase());
    let mut parts = pattern.split('*');
    let Some(mut rest) = parts.next().and_then(|first| name.strip_prefix(first)) else { return false };
    let mut parts = parts.peekable();
    if parts.peek().is_none() {
        return rest.is_empty();
    }
    while let Some(part) = parts.next() {
        if parts.peek().is_none() {
            return rest.ends_with(part);
        }
        match rest.find(part) {
            Some(i) => rest = &rest[i + part.len()..],
            None => return false,
        }
    }
    true
}
