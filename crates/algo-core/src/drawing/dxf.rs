//! Writing a drawing as ASCII DXF, AutoCAD 2000 format (AC1015): millimetres at real size, with
//! layers, line types and line weights, dimensions, and all the tables and dictionaries AutoCAD
//! expects.

mod annotations;
mod blocks;
mod cad_styles;
mod clips;
mod fonts;
mod images;
mod layouts;
mod notes;
mod own;
mod tables;

use std::fmt::Display;
use std::io::Write;

use glam::{DVec2, DVec3};

use annotations::DimBlock;
use blocks::Definition;
use images::Pictures;
use layouts::{Space, Tab};
use tables::Tables;

use super::{Drawing, Entity, Fill, HATCH_SPACING, Ink, Letters, Linetype, Path, Pen, Shape, tidy};
use crate::error::{CoreError, Result};

/// The line weights DXF knows, in hundredths of a millimetre.
const LINEWEIGHTS: [u16; 24] =
    [0, 5, 9, 13, 15, 18, 20, 25, 30, 35, 40, 50, 53, 60, 70, 80, 90, 100, 106, 120, 140, 158, 200, 211];

fn nearest_lineweight(w: u16) -> u16 {
    LINEWEIGHTS.into_iter().min_by_key(|k| k.abs_diff(w)).unwrap_or(25)
}

/// Spacing of ANSI31's lines in the standard metric pattern file, which its scale multiplies.
const ANSI31_SPACING: f64 = 3.175;

// Handles of the fixed records; entities count up from `FIRST_FREE`.
const T_VPORT: u32 = 0x8;
const T_LTYPE: u32 = 0x5;
const T_LAYER: u32 = 0x2;
const T_STYLE: u32 = 0x3;
const T_VIEW: u32 = 0x6;
const T_UCS: u32 = 0x7;
const T_APPID: u32 = 0x9;
const T_DIMSTYLE: u32 = 0xA;
const T_BLOCK: u32 = 0x1;
const ROOT: u32 = 0xC;
const GROUPS: u32 = 0xD;
const PLOT_STYLES: u32 = 0xE;
const PLOT_NORMAL: u32 = 0xF;
const MLINE_STYLES: u32 = 0x17;
const MLINE_STANDARD: u32 = 0x18;
const LAYOUTS: u32 = 0x1A;
const PAPER: u32 = 0x1B;
const PAPER_BEGIN: u32 = 0x1C;
const PAPER_END: u32 = 0x1D;
const PAPER_LAYOUT: u32 = 0x1E;
const MODEL: u32 = 0x1F;
const MODEL_BEGIN: u32 = 0x20;
const MODEL_END: u32 = 0x21;
const MODEL_LAYOUT: u32 = 0x22;
const STYLE_STANDARD: u32 = 0x11;
const STYLE_STANDARD_NAME: &str = "Standard";
const FIRST_FREE: u32 = 0x100;

/// Text as DXF 2000 stores it: ASCII, other characters as `\U+XXXX`.
fn dxf_text(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c as u32 {
            0..=31 | 127 => out.push(' '),
            32..=126 => out.push(c),
            n if n <= 0xFFFF => out.push_str(&format!("\\U+{n:04X}")),
            _ => out.push('?'),
        }
    }
    out
}

/// Group code and value pairs.
struct Dxf<'a, W: Write> {
    w: &'a mut W,
    next: u32,
    /// The block entities are written into: model space, a sheet, or a block's own.
    owner: u32,
    /// Entities lie on a sheet of paper, not in the model.
    paper: bool,
    /// The colour, line type and line weight of the entity being written.
    ink: Ink,
    pen: Pen,
    /// How many units of the drawing the dashes of the entity count for one: its plot scale, where
    /// dashes are sized in the model.
    dashes: f64,
    /// How its texts are written.
    letters: Letters,
    /// The dictionary of the next entity's own.
    dictionary: Option<u32>,
    tables: &'a Tables,
}

impl<'a, W: Write> Dxf<'a, W> {
    /// For writing entities of model space, with handles from `next` on.
    fn new(w: &'a mut W, next: u32, tables: &'a Tables) -> Self {
        let (ink, pen, letters) = (Ink::ByLayer, Pen::default(), Letters::default());
        Self { w, next, owner: MODEL, paper: false, ink, pen, dashes: 1.0, letters, dictionary: None, tables }
    }

    /// For writing the entities of the block `owner` into memory, with handles after `from`'s and in
    /// the same letters.
    fn inside(w: &'a mut W, from: &Dxf<'a, impl Write>, owner: u32) -> Self {
        Self { owner, dashes: from.dashes, letters: from.letters, ..Self::new(w, from.next, from.tables) }
    }

    fn put(&mut self, code: u16, value: impl Display) -> Result<()> {
        write!(self.w, "{code:>3}\r\n{value}\r\n")?;
        Ok(())
    }

    fn num(&mut self, code: u16, value: f64) -> Result<()> {
        // Always with a decimal point: some readers take a bare `25` for a whole number.
        self.put(code, format_args!("{:?}", tidy(value)))
    }

    fn at(&mut self, code: u16, p: DVec2) -> Result<()> {
        self.num(code, p.x)?;
        self.num(code + 10, p.y)
    }

    fn at3(&mut self, code: u16, p: DVec3) -> Result<()> {
        self.at(code, p.truncate())?;
        self.num(code + 20, p.z)
    }

    fn handle(&mut self, code: u16, h: u32) -> Result<()> {
        self.put(code, format_args!("{h:X}"))
    }

    fn free(&mut self) -> u32 {
        self.next += 1;
        self.next - 1
    }

    fn section(&mut self, name: &str) -> Result<()> {
        self.put(0, "SECTION")?;
        self.put(2, name)
    }

    fn table(&mut self, name: &str, handle: u32, count: usize) -> Result<()> {
        self.put(0, "TABLE")?;
        self.put(2, name)?;
        self.handle(5, handle)?;
        self.handle(330, 0)?;
        self.put(100, "AcDbSymbolTable")?;
        self.put(70, count)
    }

    fn record(&mut self, kind: &str, handle: u32, owner: u32, class: &str, name: &str) -> Result<()> {
        self.put(0, kind)?;
        self.handle(if kind == "DIMSTYLE" { 105 } else { 5 }, handle)?;
        self.handle(330, owner)?;
        self.put(100, "AcDbSymbolTableRecord")?;
        self.put(100, class)?;
        self.put(2, name)
    }

    /// The start of an entity; returns its handle.
    fn entity(&mut self, kind: &str, layer: &str, class: &str) -> Result<u32> {
        let h = self.free();
        self.part(kind, h, self.owner, layer, &[class])?;
        Ok(h)
    }

    fn part(&mut self, kind: &str, handle: u32, owner: u32, layer: &str, classes: &[&str]) -> Result<()> {
        self.tied(kind, handle, &[], owner, layer, classes)
    }

    /// The start of an entity that the entities `to` are told about when it changes.
    fn tied(&mut self, kind: &str, handle: u32, to: &[u32], owner: u32, layer: &str, classes: &[&str]) -> Result<()> {
        self.put(0, kind)?;
        self.handle(5, handle)?;
        if let Some(own) = self.dictionary.take() {
            self.put(102, "{ACAD_XDICTIONARY")?;
            self.handle(360, own)?;
            self.put(102, "}")?;
        }
        if !to.is_empty() {
            self.put(102, "{ACAD_REACTORS")?;
            to.iter().try_for_each(|h| self.handle(330, *h))?;
            self.put(102, "}")?;
        }
        self.handle(330, owner)?;
        self.put(100, "AcDbEntity")?;
        if self.paper {
            self.put(67, 1)?;
        }
        self.put(8, layer)?;
        if self.pen.linetype_by_block {
            self.put(6, "BYBLOCK")?;
        } else if let Some(l) = self.pen.linetype {
            self.put(6, self.tables.lines.name(l))?;
        }
        match self.ink {
            Ink::ByLayer => {}
            Ink::ByBlock => self.put(62, 0)?,
            Ink::Index(c) => self.put(62, c)?,
        }
        if self.pen.weight_by_block {
            self.put(370, -2)?;
        } else if self.pen.usual_weight {
            self.put(370, -3)?;
        } else if let Some(w) = self.pen.lineweight {
            self.put(370, nearest_lineweight(w))?;
        }
        if let Some(k) = self.tables.dashes_of(layer, self.pen, self.dashes) {
            self.num(48, k)?;
        }
        classes.iter().try_for_each(|c| self.put(100, c))
    }

    fn dictionary(&mut self, handle: u32, owner: u32, entries: &[(&str, u32)]) -> Result<()> {
        self.put(0, "DICTIONARY")?;
        self.handle(5, handle)?;
        self.handle(330, owner)?;
        self.put(100, "AcDbDictionary")?;
        self.put(281, 1)?;
        for (name, h) in entries {
            self.put(3, name)?;
            self.handle(350, *h)?;
        }
        Ok(())
    }

    fn lwpolyline(&mut self, layer: &str, path: &Path, elevation: f64) -> Result<()> {
        self.entity("LWPOLYLINE", layer, "AcDbPolyline")?;
        self.put(90, path.vertices.len())?;
        self.put(70, path.closed as u8)?;
        self.num(43, 0.0)?;
        if elevation != 0.0 {
            self.num(38, elevation)?;
        }
        for &(p, bulge) in &path.vertices {
            self.at(10, p)?;
            if bulge != 0.0 {
                self.bulge(bulge)?;
            }
        }
        Ok(())
    }

    /// A bulge in full precision: rounding it would move the arc's centre.
    fn bulge(&mut self, bulge: f64) -> Result<()> {
        self.put(42, format_args!("{bulge:?}"))
    }

    /// Everything on a drawing, whose plot scale is `scale`, into the block being written.
    fn entities(&mut self, drawing: &Drawing, scale: f64, dims: &mut Vec<DimBlock>) -> Result<()> {
        self.entities_of(drawing, drawing.back_to_front(), scale, dims)
    }

    /// The same for some of its entities.
    fn entities_of<'e>(
        &mut self,
        drawing: &Drawing,
        some: impl IntoIterator<Item = &'e Entity>,
        scale: f64,
        dims: &mut Vec<DimBlock>,
    ) -> Result<()> {
        let names = self.tables.layer_names(drawing);
        for e in some {
            (self.ink, self.pen, self.letters) = (e.ink, e.pen, drawing.letters_of(e));
            let scale = e.scale.unwrap_or(scale);
            // Blocks are drawn once for all places, and what is on paper is sized there.
            if self.owner == MODEL {
                self.dashes = scale;
            }
            self.shape(&names[e.layer], &e.shape, scale, dims)?;
        }
        (self.ink, self.pen, self.letters) = (Ink::ByLayer, Pen::default(), Letters::default());
        Ok(())
    }

    fn shape(&mut self, layer: &str, shape: &Shape, scale: f64, blocks: &mut Vec<DimBlock>) -> Result<()> {
        match shape {
            Shape::Line(a, b) => {
                self.entity("LINE", layer, "AcDbLine")?;
                self.at3(10, a.extend(0.0))?;
                self.at3(11, b.extend(0.0))
            }
            Shape::Circle { center, radius } => {
                self.entity("CIRCLE", layer, "AcDbCircle")?;
                self.at3(10, center.extend(0.0))?;
                self.num(40, *radius)
            }
            Shape::Arc { center, radius, start, end } => {
                self.entity("ARC", layer, "AcDbCircle")?;
                self.at3(10, center.extend(0.0))?;
                self.num(40, *radius)?;
                self.put(100, "AcDbArc")?;
                self.num(50, start.to_degrees().rem_euclid(360.0))?;
                self.num(51, end.to_degrees().rem_euclid(360.0))
            }
            Shape::Ellipse { center, major, ratio, start, end } => {
                self.entity("ELLIPSE", layer, "AcDbEllipse")?;
                self.at3(10, center.extend(0.0))?;
                self.at3(11, major.extend(0.0))?;
                self.at3(210, DVec3::Z)?;
                self.num(40, *ratio)?;
                let turn = std::f64::consts::TAU;
                let whole = end - start >= turn - 1e-9;
                let (start, end) = if whole { (0.0, turn) } else { (start.rem_euclid(turn), end.rem_euclid(turn)) };
                self.put(41, format_args!("{start:?}"))?;
                self.put(42, format_args!("{end:?}"))
            }
            Shape::Path(p) => self.lwpolyline(layer, p, 0.0),
            Shape::Hatch(loops) => self.hatch(layer, loops, HATCH_SPACING * scale),
            Shape::Fill(f) => self.fill(layer, f),
            Shape::Solid(p) => self.solid(layer, *p),
            Shape::Insert(i) => self.insert(layer, i, scale),
            Shape::Image(p) => self.picture(layer, p),
            Shape::Text { at, height, text, angle, align, valign } => {
                self.text(layer, *at, height * scale, text, *angle, (*align, *valign))
            }
            Shape::Dimension(d) => self.dimensions(layer, d, scale, blocks),
            Shape::Leader { .. } => self.leader(layer, shape, scale),
            Shape::Note(n) => self.note(layer, n, scale),
            Shape::Styled(t) => self.styled(layer, t),
            Shape::Wide(w) => self.wide(layer, w),
            Shape::Curve(c) => {
                let pts = c.points();
                let z = pts[0].z;
                if pts.iter().all(|p| p.z == z) {
                    let vertices = pts.iter().map(|p| (p.truncate(), 0.0)).collect();
                    return self.lwpolyline(layer, &Path { vertices, closed: c.is_closed() }, z);
                }
                let owner = self.entity("POLYLINE", layer, "AcDb3dPolyline")?;
                self.put(66, 1)?;
                self.at3(10, DVec3::ZERO)?;
                self.put(70, 8 | c.is_closed() as u8)?;
                for &p in pts {
                    let h = self.free();
                    self.part("VERTEX", h, owner, layer, &["AcDbVertex", "AcDb3dPolylineVertex"])?;
                    self.at3(10, p)?;
                    self.put(70, 32)?;
                }
                let h = self.free();
                self.part("SEQEND", h, owner, layer, &[])
            }
        }
    }

    /// The start of a hatch: its name and boundary.
    fn region(&mut self, layer: &str, name: &str, solid: bool, loops: &[Path]) -> Result<()> {
        self.entity("HATCH", layer, "AcDbHatch")?;
        self.at3(10, DVec3::ZERO)?;
        self.at3(210, DVec3::Z)?;
        self.put(2, name)?;
        self.put(70, solid as u8)?;
        self.put(71, 0)?;
        self.put(91, loops.len())?;
        for (i, l) in loops.iter().enumerate() {
            // A polyline boundary; the first is the region's outside.
            self.put(92, if i == 0 { 3 } else { 2 })?;
            let bulged = l.vertices.iter().any(|v| v.1 != 0.0);
            self.put(72, bulged as u8)?;
            self.put(73, 1)?;
            self.put(93, l.vertices.len())?;
            for &(p, bulge) in &l.vertices {
                self.at(10, p)?;
                if bulged {
                    self.bulge(bulge)?;
                }
            }
            self.put(97, 0)?;
        }
        self.put(75, 0)?;
        self.put(76, 1)
    }

    fn fill(&mut self, layer: &str, fill: &Fill) -> Result<()> {
        let name = if fill.is_solid() { "SOLID".to_string() } else { dxf_text(&super::layer_name(&fill.name)) };
        self.region(layer, &name, fill.is_solid(), &fill.loops)?;
        if !fill.is_solid() {
            // Angle and scale of the patterns CAD programs have themselves: they draw the hatch again
            // from its name and these when it is edited.
            let (angle, times) = match (&name[..], &fill.lines[..]) {
                ("ANSI31", [l]) | ("ANSI37", [l, _]) => {
                    (l.angle.to_degrees() - 45.0, l.step.dot(DVec2::from_angle(l.angle).perp()).abs() / ANSI31_SPACING)
                }
                _ => (0.0, 1.0),
            };
            let (angle, times) = fill.size.map_or((angle, times), |s| (s.angle.to_degrees(), s.scale));
            self.num(52, tidy(angle))?;
            self.num(41, times)?;
            self.put(77, 0)?;
            self.put(78, fill.lines.len())?;
            for l in &fill.lines {
                self.put(53, format_args!("{:?}", tidy(l.angle.to_degrees())))?;
                for (code, v) in [(43, l.base.x), (44, l.base.y), (45, l.step.x), (46, l.step.y)] {
                    self.num(code, v)?;
                }
                self.put(79, l.dashes.len())?;
                l.dashes.iter().try_for_each(|d| self.num(49, *d))?;
            }
        }
        self.put(98, 1)?;
        self.at(10, DVec2::ZERO)
    }

    fn hatch(&mut self, layer: &str, loops: &[Path], spacing: f64) -> Result<()> {
        self.region(layer, "ANSI31", false, loops)?;
        self.num(52, 0.0)?;
        self.num(41, spacing / ANSI31_SPACING)?;
        self.put(77, 0)?;
        self.put(78, 1)?;
        self.num(53, 45.0)?;
        self.num(43, 0.0)?;
        self.num(44, 0.0)?;
        let step = spacing * std::f64::consts::FRAC_1_SQRT_2;
        self.num(45, -step)?;
        self.num(46, step)?;
        self.put(79, 0)?;
        self.put(98, 1)?;
        self.at(10, DVec2::ZERO)
    }
}

/// Write `drawing` as DXF.
pub fn write_dxf<W: Write>(drawing: &Drawing, writer: &mut W) -> Result<()> {
    drawing.check()?;
    // Sheets can stand without a model, such as a cover.
    let first = drawing.layouts.first();
    let (lo, hi) = drawing
        .bounds()
        .or(first.map(|l| (DVec2::ZERO, l.paper.size)))
        .ok_or_else(|| CoreError::InvalidParameter("the drawing is empty".into()))?;
    let scale = drawing.resolved_scale();

    // Entities first, into memory, so the header can say which handles are taken.
    let mut tables = Tables::of(drawing);
    tables.pictures = Pictures::of(drawing)?;
    let tables = tables;
    let styles = &tables.styles;
    let mut body = Vec::new();
    let mut dims = Vec::new();
    let zero = drawing.layers.iter().any(|l| l.name == "0");
    let named = tables.layers.len() - !zero as usize;
    let fixed = FIRST_FREE + (2 * named + styles.len()) as u32 + 16;
    let next = tables.own.number(tables.lines.number(tables.fonts.number(tables.pictures.number(fixed))));
    let mut d = Dxf::new(&mut body, next, &tables);
    d.entities(drawing, scale, &mut dims)?;
    let mut sheets = d.paper_spaces(&drawing.layouts, &mut dims)?;
    if sheets.is_empty() {
        sheets.push(Space::empty());
    }
    let mut blocks: Vec<Definition> = Vec::new();
    for b in &tables.blocks {
        d.dashes = if b.on_paper { 1.0 } else { scale };
        blocks.push(d.definition(&b.name, &b.block, &mut dims)?);
    }
    blocks.extend(dims.into_iter().map(Definition::from));
    blocks.extend(d.dot_block()?);
    // Fonts are known once every text that uses them is written.
    styles.iter().for_each(|s| s.register(&tables.fonts));
    let seed = tables.fonts.number_rest(d.next);

    let mut d = Dxf::new(writer, FIRST_FREE, &tables);
    d.put(999, "Written by Locust")?;
    d.section("HEADER")?;
    d.put(9, "$ACADVER")?;
    d.put(1, "AC1015")?;
    d.put(9, "$DWGCODEPAGE")?;
    d.put(3, "ANSI_1252")?;
    d.put(9, "$HANDSEED")?;
    d.handle(5, seed)?;
    d.put(9, "$EXTMIN")?;
    d.at3(10, lo.extend(0.0))?;
    d.put(9, "$EXTMAX")?;
    d.at3(10, hi.extend(0.0))?;
    // Dashes are sized for the plot scale, or on the sheets, where every viewport shows them alike.
    // A sheet that came with a file brings its way of sizing them.
    let plotting = tables.plotting.as_deref();
    let dashes = plotting.map_or(if first.is_some() { 1.0 } else { scale }, |p| p.dashes);
    let on_paper = plotting.map_or(first.is_some(), |p| p.dashes_on_paper);
    let on_screen = plotting.is_none_or(|p| p.weights_on_screen);
    let style = styles.iter().find(|s| s.for_dimensions());
    let overall = style.map_or(scale, |s| s.overall(scale));
    for (name, code, value) in [("$LTSCALE", 40, dashes), ("$DIMSCALE", 40, overall), ("$TEXTSIZE", 40, 2.5 * scale)] {
        d.put(9, name)?;
        d.num(code, value)?;
    }
    if let Some(style) = style {
        style.header(&mut d)?;
    }
    if let Some(layout) = first {
        d.sheet_header(layout)?;
    }
    // Millimetres, metric patterns, line weights shown, dashes sized in model units without sheets.
    for (name, code, value) in
        [("$INSUNITS", 70, 4), ("$MEASUREMENT", 70, 1), ("$LWDISPLAY", 290, on_screen as u8), ("$PSLTSCALE", 70, on_paper as u8), ("$LUNITS", 70, 2)]
    {
        d.put(9, name)?;
        d.put(code, value)?;
    }
    if let Some(p) = plotting {
        // Pens by colour (`.ctb`), or by name (`.stb`).
        d.put(9, "$PSTYLEMODE")?;
        d.put(290, !p.styles.to_ascii_lowercase().ends_with(".stb") as u8)?;
    }
    if tables.linked() {
        // Layers of external references look as this file says, not as theirs do.
        d.put(9, "$VISRETAIN")?;
        d.put(70, 1)?;
    }
    d.put(0, "ENDSEC")?;

    d.section("CLASSES")?;
    for (name, class) in [
        ("ACDBDICTIONARYWDFLT", "AcDbDictionaryWithDefault"),
        ("ACDBPLACEHOLDER", "AcDbPlaceHolder"),
        ("LAYOUT", "AcDbLayout"),
    ] {
        d.put(0, "CLASS")?;
        d.put(1, name)?;
        d.put(2, class)?;
        d.put(3, "ObjectDBX Classes")?;
        d.put(90, 0)?;
        d.put(280, 0)?;
        d.put(281, 0)?;
    }
    d.picture_classes()?;
    if tables.has_clips() {
        d.clip_class()?;
    }
    d.put(0, "ENDSEC")?;

    d.section("TABLES")?;
    let h = d.free();
    d.table("VPORT", T_VPORT, 1)?;
    d.record("VPORT", h, T_VPORT, "AcDbViewportTableRecord", "*Active")?;
    let size = hi - lo;
    let height = 1.1 * size.y.max(size.x / 1.8).max(f64::MIN_POSITIVE);
    d.put(70, 0)?;
    for (code, p) in [
        (10, DVec2::ZERO),
        (11, DVec2::ONE),
        (12, 0.5 * (lo + hi)),
        (13, DVec2::ZERO),
        (14, DVec2::splat(10.0)),
        (15, DVec2::splat(10.0)),
    ] {
        d.at(code, p)?;
    }
    d.at3(16, DVec3::Z)?;
    d.at3(17, DVec3::ZERO)?;
    for (code, v) in [(40, height), (41, 1.8), (42, 50.0), (43, 0.0), (44, 0.0), (50, 0.0), (51, 0.0)] {
        d.num(code, v)?;
    }
    for (code, v) in [(71, 0), (72, 1000), (73, 1), (74, 3), (75, 0), (76, 0), (77, 0), (78, 0)] {
        d.put(code, v)?;
    }
    d.put(0, "ENDTAB")?;

    let linetypes: Vec<Linetype> = Linetype::ALL.into_iter().filter(|l| *l != Linetype::Continuous).collect();
    d.table("LTYPE", T_LTYPE, 3 + linetypes.len() + tables.lines.own.len())?;
    for (handle, name) in [(0x14, "ByBlock"), (0x15, "ByLayer"), (0x16, "Continuous")] {
        d.record("LTYPE", handle, T_LTYPE, "AcDbLinetypeTableRecord", name)?;
        d.put(70, 0)?;
        d.put(3, "")?;
        d.put(72, 65)?;
        d.put(73, 0)?;
        d.num(40, 0.0)?;
    }
    for l in linetypes {
        let h = d.free();
        d.record("LTYPE", h, T_LTYPE, "AcDbLinetypeTableRecord", &tables.lines.name(l))?;
        d.put(70, 0)?;
        d.put(3, match l {
            Linetype::Hidden => "Hidden __ __ __ __ __ __",
            Linetype::Dashed => "Dashed ____ ____ ____ ____",
            _ => "Center ____ _ ____ _ ____",
        })?;
        d.put(72, 65)?;
        d.put(73, l.pattern().len())?;
        d.num(40, l.pattern().iter().map(|x| x.abs()).sum())?;
        for &x in l.pattern() {
            d.num(49, x)?;
            d.put(74, 0)?;
        }
    }
    d.own_lines()?;
    d.put(0, "ENDTAB")?;

    d.table("LAYER", T_LAYER, tables.layers.len())?;
    d.next = tables.after_layers();
    for file in &tables.layers {
        let l = &file.layer;
        d.record("LAYER", file.handle, T_LAYER, "AcDbLayerTableRecord", &file.name)?;
        // Frozen; and 16 for a layer of an external reference. AutoCAD adds 32 once it has found the
        // file, which nobody has looked for here.
        d.put(70, l.frozen as u8 + if file.linked { 16 } else { 0 })?;
        // A layer that is off has a negative colour.
        let color = i16::from(l.color.max(1));
        d.put(62, if l.off { -color } else { color })?;
        d.put(6, tables.lines.name(l.linetype))?;
        if !l.plotted {
            d.put(290, 0)?;
        }
        if l.usual_weight {
            d.put(370, -3)?;
        } else {
            d.put(370, nearest_lineweight(l.lineweight))?;
        }
        d.handle(390, PLOT_NORMAL)?;
    }
    d.put(0, "ENDTAB")?;

    d.text_styles(blocks.iter().chain(sheets.iter().map(|s| &s.definition)).map(|b| &b.body[..]).chain([&body[..]]))?;
    for (name, h) in [("VIEW", T_VIEW), ("UCS", T_UCS)] {
        d.table(name, h, 0)?;
        d.put(0, "ENDTAB")?;
    }
    d.table("APPID", T_APPID, 1)?;
    d.record("APPID", 0x12, T_APPID, "AcDbRegAppTableRecord", "ACAD")?;
    d.put(70, 0)?;
    d.put(0, "ENDTAB")?;
    // An office can have a style of that name itself.
    let standard = styles.iter().find(|s| s.is_standard());
    d.table("DIMSTYLE", T_DIMSTYLE, styles.len() + standard.is_none() as usize)?;
    d.put(100, "AcDbDimStyleTable")?;
    if let Some(s) = standard {
        d.dimstyle(0x27, T_DIMSTYLE, s, &blocks)?;
    } else {
        d.record("DIMSTYLE", 0x27, T_DIMSTYLE, "AcDbDimStyleTableRecord", "Standard")?;
        d.put(70, 0)?;
        for (code, v) in [(40, scale), (41, 2.5), (42, 0.625), (43, 3.75), (44, 1.25), (140, 2.5), (141, 2.5), (147, 0.625)] {
            d.num(code, v)?;
        }
        for (code, v) in [(73, 0), (74, 0), (77, 1), (78, 8), (271, 0), (278, 46)] {
            d.put(code, v)?;
        }
        d.handle(340, STYLE_STANDARD)?;
    }
    for s in styles.iter().filter(|s| !s.is_standard()) {
        let h = d.free();
        d.dimstyle(h, T_DIMSTYLE, s, &blocks)?;
    }
    d.put(0, "ENDTAB")?;
    d.table("BLOCK_RECORD", T_BLOCK, 1 + sheets.len() + blocks.len())?;
    d.record("BLOCK_RECORD", MODEL, T_BLOCK, "AcDbBlockTableRecord", "*Model_Space")?;
    d.handle(340, MODEL_LAYOUT)?;
    for s in &sheets {
        d.record("BLOCK_RECORD", s.definition.record, T_BLOCK, "AcDbBlockTableRecord", &s.definition.name)?;
        d.handle(340, s.layout)?;
    }
    for b in &blocks {
        d.record("BLOCK_RECORD", b.record, T_BLOCK, "AcDbBlockTableRecord", &b.name)?;
        d.handle(340, 0)?;
    }
    d.put(0, "ENDTAB")?;
    d.put(0, "ENDSEC")?;

    d.section("BLOCKS")?;
    let model = Definition::space(MODEL, MODEL_BEGIN, MODEL_END, "*Model_Space");
    let papers = sheets.iter().map(|s| (&s.definition, true));
    let all = std::iter::once((&model, false)).chain(papers).chain(blocks.iter().map(|b| (b, false)));
    for (Definition { record: owner, begin, end, name, base, flags, path, body }, on_paper) in all {
        let (owner, begin, end) = (*owner, *begin, *end);
        for (kind, h, class) in [("BLOCK", begin, "AcDbBlockBegin"), ("ENDBLK", end, "AcDbBlockEnd")] {
            d.put(0, kind)?;
            d.handle(5, h)?;
            d.handle(330, owner)?;
            d.put(100, "AcDbEntity")?;
            if on_paper {
                d.put(67, 1)?;
            }
            d.put(8, "0")?;
            d.put(100, class)?;
            if kind == "BLOCK" {
                d.put(2, name)?;
                d.put(70, flags)?;
                d.at3(10, base.extend(0.0))?;
                d.put(3, name)?;
                d.put(1, path)?;
                d.w.write_all(body)?;
            }
        }
    }
    d.put(0, "ENDSEC")?;

    d.section("ENTITIES")?;
    d.w.write_all(&body)?;
    d.put(0, "ENDSEC")?;

    d.section("OBJECTS")?;
    let mut root = vec![
        ("ACAD_GROUP", GROUPS),
        ("ACAD_LAYOUT", LAYOUTS),
        ("ACAD_MLINESTYLE", MLINE_STYLES),
        ("ACAD_PLOTSTYLENAME", PLOT_STYLES),
    ];
    root.splice(1..1, tables.pictures.dictionaries());
    d.dictionary(ROOT, 0, &root)?;
    d.dictionary(GROUPS, ROOT, &[])?;
    let tabs = std::iter::once(("Model", MODEL_LAYOUT)).chain(sheets.iter().map(|s| (s.name.as_str(), s.layout)));
    d.dictionary(LAYOUTS, ROOT, &tabs.collect::<Vec<_>>())?;
    d.dictionary(MLINE_STYLES, ROOT, &[("Standard", MLINE_STANDARD)])?;
    d.put(0, "ACDBDICTIONARYWDFLT")?;
    d.handle(5, PLOT_STYLES)?;
    d.handle(330, ROOT)?;
    d.put(100, "AcDbDictionary")?;
    d.put(281, 1)?;
    d.put(3, "Normal")?;
    d.handle(350, PLOT_NORMAL)?;
    d.put(100, "AcDbDictionaryWithDefault")?;
    d.handle(340, PLOT_NORMAL)?;
    d.put(0, "ACDBPLACEHOLDER")?;
    d.handle(5, PLOT_NORMAL)?;
    d.handle(330, PLOT_STYLES)?;
    d.put(0, "MLINESTYLE")?;
    d.handle(5, MLINE_STANDARD)?;
    d.handle(330, MLINE_STYLES)?;
    d.put(100, "AcDbMlineStyle")?;
    d.put(2, "STANDARD")?;
    d.put(70, 0)?;
    d.put(3, "")?;
    d.put(62, 256)?;
    d.num(51, 90.0)?;
    d.num(52, 90.0)?;
    d.put(71, 2)?;
    for v in [0.5, -0.5] {
        d.num(49, v)?;
        d.put(62, 256)?;
        d.put(6, "BYLAYER")?;
    }
    d.picture_objects()?;
    d.clip_objects()?;
    d.layout(&Tab { name: "Model", handle: MODEL_LAYOUT, block: MODEL, order: 0, paper: None, extents: (lo, hi), viewport: None, plotting: None })?;
    for (i, s) in sheets.iter().enumerate() {
        d.layout(&s.tab(i + 1))?;
    }
    d.put(0, "ENDSEC")?;
    d.put(0, "EOF")?;
    Ok(())
}
