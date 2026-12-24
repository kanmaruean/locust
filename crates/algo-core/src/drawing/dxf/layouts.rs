//! Sheets: the tab each has, the paper space its entities lie in, and its viewports.

use std::borrow::Cow;
use std::io::Write;

use glam::{DVec2, DVec3};

use super::annotations::DimBlock;
use super::blocks::Definition;
use super::{Dxf, LAYOUTS, PAPER, PAPER_BEGIN, PAPER_END, PAPER_LAYOUT, dxf_text};
use crate::drawing::{Layout, Paper, Plotting, Viewport, layer_name};
use crate::error::Result;

/// A tab of the file, the model's or a sheet's.
pub(super) struct Tab<'a> {
    pub name: &'a str,
    pub handle: u32,
    pub block: u32,
    pub order: usize,
    /// None for a tab that is not set up for plotting: the model's, or the empty one a file
    /// without sheets has.
    pub paper: Option<&'a Paper>,
    pub extents: (DVec2, DVec2),
    /// The sheet's main viewport.
    pub viewport: Option<u32>,
    pub plotting: Option<&'a Plotting>,
}

/// A sheet, or the empty one of a file without any.
pub(super) struct Space<'a> {
    /// The first sheet's is empty: its entities go with the model's.
    pub definition: Definition,
    pub layout: u32,
    pub name: String,
    pub paper: Option<&'a Paper>,
    pub extents: (DVec2, DVec2),
    pub viewport: Option<u32>,
    pub plotting: Option<&'a Plotting>,
}

/// The driver sheets are set up for, which every AutoCAD has.
const PLOTTER: &str = "DWG To PDF.pc3";

// Flags of a viewport: always set, its axes shown at its origin, what the main one has besides,
// and its scale locked.
const VIEWPORT_ON: u32 = 0x8060;
const VIEWPORT_MAIN: u32 = 0x80000;
const VIEWPORT_LOCKED: u32 = 0x4000;

impl Space<'_> {
    /// What a file without sheets has.
    pub(super) fn empty() -> Self {
        Self {
            definition: Definition::space(PAPER, PAPER_BEGIN, PAPER_END, "*Paper_Space"),
            layout: PAPER_LAYOUT,
            name: "Layout1".into(),
            paper: None,
            extents: (DVec2::ZERO, DVec2::new(420.0, 297.0)),
            viewport: None,
            plotting: None,
        }
    }

    pub(super) fn tab(&self, order: usize) -> Tab<'_> {
        Tab {
            name: &self.name,
            handle: self.layout,
            block: self.definition.record,
            order,
            paper: self.paper,
            extents: self.extents,
            viewport: self.viewport,
            plotting: self.plotting,
        }
    }
}

impl Definition {
    /// The block a tab's entities lie in.
    pub(super) fn space(record: u32, begin: u32, end: u32, name: &str) -> Self {
        Self { record, begin, end, name: name.into(), base: DVec2::ZERO, flags: 0, path: String::new(), body: Vec::new() }
    }
}

/// The names of the tabs: those of the sheets as CAD programs accept them, each once.
fn tab_names(layouts: &[Layout]) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for l in layouts {
        let wanted = dxf_text(&layer_name(&l.name));
        let free = |n: &String| !n.eq_ignore_ascii_case("Model") && !out.iter().any(|o| o.eq_ignore_ascii_case(n));
        let name = std::iter::once(wanted.clone()).chain((2..).map(|k| format!("{wanted} ({k})"))).find(free);
        out.push(name.unwrap_or(wanted));
    }
    out
}

/// What [`PLOTTER`] calls a sheet of paper without margins. It has none of its own for sizes that
/// are not A0 to A4, which are then chosen when plotting.
fn media(paper: &Paper) -> String {
    let kind = if paper.name.starts_with('A') { format!("ISO_full_bleed_{}", paper.name) } else { "Custom".into() };
    format!("{kind}_({:.2}_x_{:.2}_MM)", paper.size.x, paper.size.y)
}

impl<'a, W: Write> Dxf<'a, W> {
    /// The paper spaces of all sheets. The first sheet's entities are written where `self` writes,
    /// those of the others into their definitions, as AutoCAD keeps them.
    pub(super) fn paper_spaces<'l>(&mut self, layouts: &'l [Layout], dims: &mut Vec<DimBlock>) -> Result<Vec<Space<'l>>> {
        let mut out = Vec::new();
        for (i, (l, name)) in layouts.iter().zip(tab_names(layouts)).enumerate() {
            let (mut definition, layout) = if i == 0 {
                (Space::empty().definition, PAPER_LAYOUT)
            } else {
                let (record, begin, end) = (self.free(), self.free(), self.free());
                (Definition::space(record, begin, end, &format!("*Paper_Space{}", i - 1)), self.free())
            };
            let mut body = Vec::new();
            let mut inside = Dxf::inside(&mut body, self, definition.record);
            inside.paper = true;
            inside.dashes = 1.0;
            let viewport = inside.sheet(l, dims)?;
            self.next = inside.next;
            if i == 0 {
                self.w.write_all(&body)?;
            } else {
                definition.body = body;
            }
            let extents = l.sheet.bounds().unwrap_or((DVec2::ZERO, l.paper.size));
            let extents = (extents.0 + l.corner(), extents.1 + l.corner());
            let plotting = l.plotting.as_deref();
            out.push(Space { definition, layout, name, paper: Some(&l.paper), extents, viewport: Some(viewport), plotting });
        }
        Ok(out)
    }

    /// Everything on a sheet, its main viewport first; returns that one's handle.
    fn sheet(&mut self, layout: &Layout, dims: &mut Vec<DimBlock>) -> Result<u32> {
        let paper = layout.paper.size;
        // The main viewport is the sheet itself, as the tab shows it.
        let corner = layout.corner();
        let whole = Viewport {
            at: corner,
            size: paper,
            look_at: corner + 0.5 * paper,
            edge: None,
            scale: 1.0,
            turn: 0.0,
            frozen: Vec::new(),
            border: false,
        };
        let main = self.viewport(&whole, 1)?;
        // Pictures next: what comes later covers them, and a watermark lies under the views.
        let scale = layout.sheet.resolved_scale();
        let sheet = if corner == DVec2::ZERO {
            Cow::Borrowed(&layout.sheet)
        } else {
            let mut moved = layout.sheet.clone();
            moved.entities.iter_mut().for_each(|e| e.shape = e.shape.moved(corner));
            Cow::Owned(moved)
        };
        let (pictures, rest) = sheet.pictures_apart();
        self.entities_of(&sheet, pictures, scale, dims)?;
        for (i, v) in layout.viewports.iter().enumerate() {
            self.viewport(&Viewport { at: v.at + corner, ..v.clone() }, i + 2)?;
        }
        self.entities_of(&sheet, rest, scale, dims)?;
        Ok(main)
    }

    fn viewport(&mut self, v: &Viewport, number: usize) -> Result<u32> {
        let tables = self.tables;
        let handle = self.entity("VIEWPORT", tables.edge(v), "AcDbViewport")?;
        self.at3(10, (v.at + 0.5 * v.size).extend(0.0))?;
        self.num(40, v.size.x)?;
        self.num(41, v.size.y)?;
        self.put(68, number)?;
        self.put(69, number)?;
        // The middle of what it shows, from the target at the origin and already turned.
        self.at(12, DVec2::from_angle(v.turn).rotate(v.look_at))?;
        for (code, p) in [(13, DVec2::ZERO), (14, DVec2::splat(10.0)), (15, DVec2::splat(10.0))] {
            self.at(code, p)?;
        }
        self.at3(16, DVec3::Z)?;
        self.at3(17, DVec3::ZERO)?;
        self.num(42, 50.0)?;
        self.num(43, 0.0)?;
        self.num(44, 0.0)?;
        self.put(45, format_args!("{:?}", v.size.y * v.scale))?;
        self.num(50, 0.0)?;
        self.put(51, format_args!("{:?}", v.turn.to_degrees()))?;
        self.put(72, 1000)?;
        for layer in tables.layers.iter().filter(|l| v.hides(&l.host)) {
            self.handle(331, layer.handle)?;
        }
        self.put(90, VIEWPORT_ON | if number == 1 { VIEWPORT_MAIN } else { VIEWPORT_LOCKED })?;
        self.put(1, "")?;
        for (code, x) in [(281, 0), (71, 1), (74, 0)] {
            self.put(code, x)?;
        }
        for (code, p) in [(110, DVec3::ZERO), (111, DVec3::X), (112, DVec3::Y)] {
            self.at3(code, p)?;
        }
        self.put(79, 0)?;
        self.num(146, 0.0)?;
        Ok(handle)
    }

    /// Header variables of a file with sheets: open on the first, with its size and extents.
    pub(super) fn sheet_header(&mut self, layout: &Layout) -> Result<()> {
        self.put(9, "$TILEMODE")?;
        self.put(70, 0)?;
        let (paper, corner) = (layout.paper.size, layout.corner());
        let (lo, hi) = layout.sheet.bounds().unwrap_or((DVec2::ZERO, paper));
        for (name, p) in [("$PINSBASE", DVec2::ZERO), ("$PEXTMIN", lo + corner), ("$PEXTMAX", hi + corner)] {
            self.put(9, name)?;
            self.at3(10, p.extend(0.0))?;
        }
        for (name, p) in [("$PLIMMIN", corner), ("$PLIMMAX", corner + paper)] {
            self.put(9, name)?;
            self.at(10, p)?;
        }
        Ok(())
    }

    /// A tab and how it is plotted: a sheet at its own size, 1:1, to its edges.
    pub(super) fn layout(&mut self, tab: &Tab) -> Result<()> {
        let size = tab.paper.map_or(DVec2::new(420.0, 297.0), |p| p.size);
        let page = tab.plotting.and_then(|p| p.page);
        let margins = page.map_or(if tab.paper.is_some() { [0.0; 4] } else { [7.5, 20.0, 7.5, 20.0] }, |p| p.margins);
        let corner = page.map_or(DVec2::ZERO, |p| p.corner);
        self.put(0, "LAYOUT")?;
        self.handle(5, tab.handle)?;
        self.handle(330, LAYOUTS)?;
        self.put(100, "AcDbPlotSettings")?;
        self.put(1, "")?;
        match tab.paper {
            Some(paper) => {
                let own = tab.plotting.filter(|p| p.page.is_some()).map(|p| p.device.each_ref().map(|d| dxf_text(d)));
                let [plotter, media] = own.unwrap_or_else(|| [PLOTTER.into(), media(paper)]);
                self.put(2, plotter)?;
                self.put(4, media)?;
            }
            None => self.put(4, "A3")?,
        }
        self.put(6, "")?;
        for (code, v) in (40..44).zip(margins).chain([(44, size.x), (45, size.y)]) {
            self.num(code, v)?;
        }
        let origin = page.map_or(DVec2::ZERO, |p| p.origin);
        let window = page.and_then(|p| p.window);
        let [from, to] = window.unwrap_or_default();
        for (code, v) in [(46, origin.x), (47, origin.y), (48, from.x), (49, from.y), (140, to.x), (141, to.y)] {
            self.num(code, v)?;
        }
        self.num(142, 1.0)?;
        self.num(143, 1.0)?;
        // The model's tab; or viewports first, with line weights and plot styles at a usual scale.
        let how = tab.plotting.map_or(128 + 32, |p| {
            32 * i64::from(p.with_styles) + 64 * i64::from(p.scaled_weights) + 128 * i64::from(p.with_weights)
        });
        let how = page.map_or(512 + 16 + how, |p| p.flags);
        self.put(70, if tab.order == 0 { 1024 } else if tab.paper.is_some() { how } else { 0 })?;
        // In millimetres, not turned, and the whole sheet or a window of it.
        for (code, v) in [(72, 1), (73, 0), (74, if window.is_some() { 4 } else { 5 })] {
            self.put(code, v)?;
        }
        self.put(7, tab.plotting.map_or(String::new(), |p| dxf_text(&p.styles)))?;
        self.put(75, 16)?;
        self.num(147, 1.0)?;
        self.num(148, 0.0)?;
        self.num(149, 0.0)?;
        self.put(100, "AcDbLayout")?;
        self.put(1, tab.name)?;
        self.put(70, 1)?;
        self.put(71, tab.order)?;
        self.at(10, corner)?;
        self.at(11, corner + size)?;
        self.at3(12, DVec3::ZERO)?;
        self.at3(14, tab.extents.0.extend(0.0))?;
        self.at3(15, tab.extents.1.extend(0.0))?;
        self.num(146, 0.0)?;
        self.at3(13, DVec3::ZERO)?;
        self.at3(16, DVec3::X)?;
        self.at3(17, DVec3::Y)?;
        self.put(76, 0)?;
        self.handle(330, tab.block)?;
        match tab.viewport {
            Some(h) => self.handle(331, h),
            None => Ok(()),
        }
    }
}
