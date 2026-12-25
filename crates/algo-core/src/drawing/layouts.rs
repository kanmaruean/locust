//! Sheets of paper (layouts in CAD programs): what is drawn on the paper itself, and viewports
//! that look at the model, each at its own scale and with its own layers hidden.

use std::collections::BTreeSet;
use std::sync::Arc;

use glam::{DAffine2, DVec2};

use super::sheet::PAPER_EDGE;
use super::{
    Arrange, Block, Drawing, Entity, Layer, Linetype, Page, Paper, Shape, bad, host_layer, scale_label, standard_scale, tidy,
};
use crate::error::Result;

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
    /// How it is plotted, when it was made from the sheet of a file.
    pub plotting: Option<Arc<Plotting>>,
}

/// What the file a sheet comes from says about plotting it and about dashes, for a file that has to
/// plot alike.
#[derive(Debug, Clone, PartialEq)]
pub struct Plotting {
    /// The plotter and the paper in it, by the names it has for them.
    pub device: [String; 2],
    /// The table of pens it is plotted with, such as `office.ctb`.
    pub styles: String,
    /// Whether that table and the thickness of lines count, and whether thickness grows with the
    /// scale of the plot.
    pub with_styles: bool,
    pub with_weights: bool,
    pub scaled_weights: bool,
    /// Whether the thickness of lines is seen on screen.
    pub weights_on_screen: bool,
    /// How much longer all dashes are than line types have them (`LTSCALE`).
    pub dashes: f64,
    /// Whether they are that long on paper (`PSLTSCALE`), and not in the model.
    pub dashes_on_paper: bool,
    /// How the file has the sheet lie on its paper, for things to keep their numbers there.
    pub page: Option<PageSetup>,
}

/// Where a sheet of a file lies on its paper: CAD programs count from wherever they like.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PageSetup {
    /// The paper's lower left corner, in the coordinates of the file's sheet.
    pub corner: DVec2,
    /// What the plotter can't reach on the left, below, on the right and above, in millimetres.
    pub margins: [f64; 4],
    /// Where the plot starts from there.
    pub origin: DVec2,
    /// The file's marks for how it is plotted: centred on the paper, with its line weights, and so on.
    pub flags: i64,
    /// The part of the sheet that is plotted, when not all of it is.
    pub window: Option<[DVec2; 2]>,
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
    /// The layer its edge lies on, by name. None for Locust's own, or when the sheet has no such
    /// layer.
    pub edge: Option<String>,
}

impl Layout {
    /// The paper's lower left corner in the coordinates the sheet has in a file.
    pub(crate) fn corner(&self) -> DVec2 {
        self.page_setup().map_or(DVec2::ZERO, |p| p.corner)
    }

    pub(crate) fn page_setup(&self) -> Option<&PageSetup> {
        self.plotting.as_ref()?.page.as_ref()
    }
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

    /// From the model to the paper.
    pub fn transform(&self) -> DAffine2 {
        DAffine2::from_scale_angle_translation(DVec2::splat(1.0 / self.scale), self.turn, self.at + 0.5 * self.size)
            * DAffine2::from_translation(-self.look_at)
    }

    /// Whether its numbers can be drawn.
    fn is_sound(&self) -> bool {
        self.at.is_finite()
            && self.look_at.is_finite()
            && self.turn.is_finite()
            && [self.scale, self.size.x, self.size.y].iter().all(|x| x.is_finite() && *x > 0.0)
    }
}

impl Viewport {
    /// The layer its edge lies on, of those `taken` finds by name.
    pub(crate) fn edge_layer<'a>(&self, taken: impl Fn(&str) -> Option<&'a Layer>) -> Layer {
        self.edge.as_deref().and_then(&taken).cloned().unwrap_or_else(|| edge_layer(self.border, taken))
    }
}

/// The layer the edges of viewports lie on: one that is not plotted, unless `border` is set. A
/// name `taken` gives a layer for that does the opposite is not used.
pub(crate) fn edge_layer<'a>(border: bool, taken: impl Fn(&str) -> Option<&'a Layer>) -> Layer {
    let (name, color) = if border { ("VIEWPORT-BORDERS", 7) } else { ("VIEWPORTS", 8) };
    let free = |n: &String| taken(n).is_none_or(|l| l.plotted == border && !l.frozen);
    let name = std::iter::once(name.to_string()).chain((2..).map(|k| format!("{name}_{k}"))).find(free).unwrap_or_default();
    // One that is there already keeps its look.
    let new = || Layer { plotted: border, ..Layer::new(name.as_str(), color, Linetype::Continuous, 25) };
    taken(&name).cloned().unwrap_or_else(new)
}

impl Layout {
    /// A sheet with `drawings` laid over each other on it. They are in millimetres from the paper's
    /// lower left corner; those framed on paper of this size are put on it corner to corner. A
    /// `title_block` goes in the lower right corner of a border, as on a framed `sheet`, unless it
    /// is framed itself, as a [`super::SideBlock`] is: a sheet has one frame.
    /// `<SCALE>`, `<PAPER>` and `<SHEET>` in their texts become the sheet's.
    pub fn new(name: &str, paper: Paper, title_block: Option<&Drawing>, drawings: &[&Drawing], viewports: Vec<Viewport>) -> Result<Self> {
        let filled = |d: &Drawing| filled(d, name, &paper, &viewports);
        let mut sheet = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let frames = drawings.iter().filter(|d| d.page.is_some()).count();
        if frames + title_block.is_some() as usize > 1 {
            return Err(bad("this sheet would get two borders: a `title_block` brings one, and so does each framed drawing given for the paper, such as a `title_block_side` or a framed `drawing_sheet`; keep one of them"));
        }
        if let Some(block) = title_block.filter(|b| b.page.is_some()) {
            sheet.add_moved(&filled(&on_paper(block, &paper)?), DVec2::ZERO);
        } else if let Some(block) = title_block {
            let page = Page { paper: paper.clone(), title_block: Some(filled(&on_paper(block, &paper)?)), notes: Vec::new() };
            let framed = super::sheet(&[], Arrange::Overlay, 0.0, &[], 1.0, Some(&page))?;
            sheet.add_moved(&on_paper(&framed, &paper)?, DVec2::ZERO);
        }
        for d in drawings {
            sheet.add_moved(&filled(&on_paper(d, &paper)?), DVec2::ZERO);
        }
        sheet.square_ends = Default::default();
        let plotting = title_block.into_iter().chain(drawings.iter().copied()).find_map(|d| d.plotting.clone());
        Ok(Self { name: name.trim().to_string(), paper, sheet, viewports, plotting })
    }
}

/// A drawing with the signs for what its sheet is filled in.
fn filled(d: &Drawing, name: &str, paper: &Paper, viewports: &[Viewport]) -> Drawing {
    let scales = || viewports.iter().map(|v| v.scale);
    let scale = match scales().next() {
        None => String::new(),
        Some(first) if scales().all(|s| s == first) => scale_label(first),
        Some(_) => "AS SHOWN".into(),
    };
    let words = [("<SCALE>", scale.as_str()), ("<PAPER>", paper.name.as_str()), ("<SHEET>", name.trim())];
    let mut d = d.clone();
    d.entities.iter_mut().for_each(|e| fill_in(&mut e.shape, &words));
    d
}

/// A drawing in millimetres on the paper, at a plot scale of 1.
fn on_paper(d: &Drawing, paper: &Paper) -> Result<Drawing> {
    if !d.layouts.is_empty() {
        return Err(bad("the drawing put on this sheet has sheets of its own; give it only what goes on the paper: a border, a title block, titles"));
    }
    if let Some((corner, size)) = d.page {
        if (size - paper.size).abs().max_element() > 0.01 {
            return Err(bad(format!(
                "the drawing put on this sheet is framed on {} x {} mm paper, but the sheet is {} ({} x {} mm); give both the same `paper`",
                tidy(size.x), tidy(size.y), paper.name, tidy(paper.size.x), tidy(paper.size.y)
            )));
        }
        let k = 1.0 / d.resolved_scale();
        let mut out = Drawing { plot_scale: 1.0, ..Drawing::default() };
        if d.plotting.is_some() {
            // Edges of viewports can lie on layers of a file with nothing else on them.
            d.layers.iter().filter(|l| l.name != PAPER_EDGE).for_each(|l| {
                out.layer(l.clone());
            });
        }
        for e in &d.entities {
            // The paper's edge is not drawn on the paper itself.
            if d.layers[e.layer].name != PAPER_EDGE {
                let layer = out.layer(d.layers[e.layer].clone());
                out.entities.push(Entity { layer, shape: e.shape.moved(-corner).scaled(k), scale: e.scale.map(|s| s * k), ..*e });
            }
        }
        return Ok(out);
    }
    if d.plot_scale != 0.0 && d.plot_scale != 1.0 {
        return Err(bad(format!(
            "the drawing put on this sheet is made for a plot scale of {}, but what goes on the paper is drawn in paper millimetres at `plot_scale` 1. Views of the model are shown through the sheet's viewports instead",
            scale_label(d.plot_scale)
        )));
    }
    Ok(d.clone())
}

/// Replace signs such as `<SCALE>` in what a shape says.
pub(super) fn fill_in(shape: &mut Shape, words: &[(&str, &str)]) {
    let fill = |text: &mut String| {
        for (sign, word) in words {
            if text.contains(sign) {
                *text = text.replace(sign, word);
            }
        }
    };
    match shape {
        Shape::Text { text, .. } | Shape::Leader { text, .. } => fill(text),
        Shape::Note(n) => fill(&mut n.text),
        Shape::Styled(t) => fill(&mut t.raw),
        Shape::Insert(i) => {
            // An attribute that says so by itself needs a value of its own here, and then the others
            // with its tag do too.
            let mut own = i.all_values();
            if own.iter().any(|(_, value)| words.iter().any(|(sign, _)| value.contains(sign))) {
                own.iter_mut().for_each(|(_, value)| fill(value));
                i.values = own;
            }
        }
        _ => {}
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

impl Drawing {
    /// Every layer of the model by its name in a file, those of blocks (`PLAN|WALLS` for one of
    /// the external reference `PLAN`) after its own.
    pub fn all_layers(&self) -> Vec<Layer> {
        fn add(d: &Drawing, link: Option<&Block>, seen: &mut BTreeSet<(*const Block, String)>, out: &mut Drawing) {
            let name = link.map(|b| b.name.as_str());
            for l in &d.layers {
                if link.is_none() || l.name != "0" {
                    let shown = link.and_then(|b| b.link.as_ref()).map_or_else(|| l.clone(), |k| k.shown(l));
                    out.layer(Layer { name: host_layer(name, &l.name), ..shown });
                }
            }
            for e in &d.entities {
                if let Shape::Insert(i) = &e.shape {
                    let link = if i.block.link.is_some() { Some(&*i.block) } else { link };
                    if seen.insert((Arc::as_ptr(&i.block), link.map_or(String::new(), |b| b.name.clone()))) {
                        add(&i.block.drawing, link, seen, out);
                    }
                }
            }
        }
        let mut out = Drawing::default();
        add(self, None, &mut BTreeSet::new(), &mut out);
        out.layers
    }

    /// Point a viewport at `look_at`, or at the middle of all it shows, and give one of scale 0
    /// the first usual scale at which all it shows fits.
    pub fn aim(&self, viewport: &mut Viewport, look_at: Option<DVec2>) {
        if let Some(p) = look_at {
            viewport.look_at = p;
        }
        if look_at.is_some() && viewport.scale != 0.0 {
            return;
        }
        let shown = if viewport.frozen.is_empty() { self.bounds() } else { self.flat_without(&|l| viewport.hides(l), None).bounds() };
        let Some((lo, hi)) = shown else {
            viewport.scale = if viewport.scale == 0.0 { 1.0 } else { viewport.scale };
            return;
        };
        if look_at.is_none() {
            viewport.look_at = 0.5 * (lo + hi);
        }
        if viewport.scale == 0.0 {
            let turn = DVec2::from_angle(viewport.turn);
            let need = [lo, hi, DVec2::new(lo.x, hi.y), DVec2::new(hi.x, lo.y)]
                .into_iter()
                .map(|p| (2.0 * turn.rotate(p - viewport.look_at).abs() / viewport.size).max_element())
                .fold(0.0, f64::max);
            viewport.scale = if need > 0.0 { standard_scale(need) } else { 1.0 };
        }
    }

    /// Add a sheet, whose name must be new and whose viewports must lie on its paper. A drawing
    /// with no plot scale yet takes that of the sheet's first viewport, so its text and dimensions
    /// have their size on paper there.
    pub fn add_layout(&mut self, mut layout: Layout) -> Result<()> {
        let name = &layout.name;
        if name.is_empty() || name.eq_ignore_ascii_case("model") {
            return Err(bad(format!("a sheet can't be called '{name}'; give it a name such as its drawing number")));
        }
        let names: Vec<&str> = self.layouts.iter().map(|l| l.name.as_str()).collect();
        if names.iter().any(|n| n.eq_ignore_ascii_case(name)) {
            return Err(bad(format!(
                "there is already a sheet called '{name}'; every sheet needs a `name` of its own (so far: {})",
                names.join(", ")
            )));
        }
        let paper = &layout.paper;
        for (i, v) in layout.viewports.iter().enumerate() {
            if !v.is_sound() {
                return Err(bad(format!(
                    "viewport {} is {} x {} mm at a scale of {}; its width, height and scale must be more than 0",
                    i + 1, tidy(v.size.x), tidy(v.size.y), tidy(v.scale)
                )));
            }
            let (lo, hi) = v.corners();
            if lo.min_element() < -1e-6 || (paper.size - hi).min_element() < -1e-6 {
                return Err(bad(format!(
                    "viewport {} reaches from {}, {} to {}, {} mm, off the {} x {} mm of {} paper; move its corner, make it smaller or use a bigger `paper`",
                    i + 1, tidy(lo.x), tidy(lo.y), tidy(hi.x), tidy(hi.y), tidy(paper.size.x), tidy(paper.size.y), paper.name
                )));
            }
        }
        if layout.viewports.iter().any(|v| !v.frozen.is_empty()) {
            let layers = self.all_layers();
            for (i, v) in layout.viewports.iter().enumerate() {
                let must = v.frozen.iter().filter(|f| !f.ends_with('?'));
                if let Some(f) = must.into_iter().find(|f| !layers.iter().any(|l| matches_name(f, &l.name))) {
                    let mut names: Vec<&str> = layers.iter().map(|l| l.name.as_str()).collect();
                    names.sort_unstable();
                    let more = names.len().saturating_sub(60);
                    names.truncate(60);
                    let more = if more > 0 { format!(" and {more} more") } else { String::new() };
                    return Err(bad(format!(
                        "viewport {} can't freeze '{f}': the drawing has no layer of that name. Its layers are {}{more}",
                        i + 1, names.join(", ")
                    )));
                }
            }
        }
        if let (true, Some(first)) = (self.plot_scale <= 0.0, layout.viewports.first()) {
            self.plot_scale = first.scale;
        }
        // `NAME?` freezes the layer when there is one.
        for f in layout.viewports.iter_mut().flat_map(|v| &mut v.frozen) {
            f.truncate(f.trim_end_matches('?').len());
        }
        self.layouts.push(layout);
        Ok(())
    }

    /// Lay `d` over what is on the paper of a sheet already, in millimetres from the paper's lower
    /// left corner, with its signs such as `<SHEET>` filled in.
    pub fn put_on_sheet(&mut self, index: usize, d: &Drawing) -> Result<()> {
        let count = self.layouts.len();
        let layout = self.layouts.get_mut(index).ok_or_else(|| bad(format!("there is no sheet {}: the drawing has {count}", index + 1)))?;
        if d.page.is_some() {
            return Err(bad(format!("sheet {} has its border already, and the drawing to put on it is framed on paper of its own; give only what goes on the sheet", layout.name)));
        }
        let d = filled(&on_paper(d, &layout.paper)?, &layout.name, &layout.paper, &layout.viewports);
        if let Some((lo, hi)) = d.bounds()
            && (lo.min_element() < -1e-6 || (layout.paper.size - hi).min_element() < -1e-6)
        {
            return Err(bad(format!(
                "what is put on sheet {} reaches from {}, {} to {}, {} mm, off its {} x {} mm of {} paper",
                layout.name, tidy(lo.x), tidy(lo.y), tidy(hi.x), tidy(hi.y), tidy(layout.paper.size.x), tidy(layout.paper.size.y), layout.paper.name
            )));
        }
        // Its texts keep their size and letters whatever was on the sheet before.
        layout.sheet.add_moved(&d, DVec2::ZERO);
        Ok(())
    }

    /// The drawing with only the sheet called `name`.
    pub fn with_sheet(mut self, name: &str) -> Result<Self> {
        let names: Vec<&str> = self.layouts.iter().map(|l| l.name.as_str()).collect();
        if names.is_empty() {
            return Err(bad(format!("there is no sheet '{name}': the drawing has no sheets. Add them with drawing_layout")));
        }
        if !names.iter().any(|n| n.eq_ignore_ascii_case(name.trim())) {
            return Err(bad(format!("there is no sheet '{name}'; the sheets are {}", names.join(", "))));
        }
        self.layouts.retain(|l| l.name.eq_ignore_ascii_case(name.trim()));
        Ok(self)
    }

    /// Whether the sheets hold only numbers that can be drawn.
    pub(super) fn layouts_are_sound(&self) -> bool {
        self.layouts.iter().all(|l| {
            l.paper.size.is_finite() && l.viewports.iter().all(Viewport::is_sound) && l.sheet.check().is_ok()
        })
    }
}
