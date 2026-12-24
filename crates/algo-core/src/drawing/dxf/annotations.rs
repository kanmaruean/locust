//! Text, dimensions and leaders in DXF: real `DIMENSION` entities, which CAD programs measure and
//! edit as their own, each with the block that shows it and a dimension style.

use std::io::Write;

use glam::DVec2;

use super::blocks::Definition;
use super::cad_styles::{kind_of, style_of};
use super::notes::{DOT, DOT_ACROSS};
use super::fonts::{Fonts, style_name};
use super::{Dxf, dxf_text};
use crate::drawing::annotate::{Drawn, Measure, leader_line};
use crate::drawing::text::text_size;
use crate::drawing::layer_name;
use crate::drawing::{Align, CadStyle, DimStyle, Dimension, Ends, LeaderEnd, LeaderMeets, Letters, Note, Shape, VAlign};
use crate::error::Result;

/// The block of one dimension: its handles, name and entities.
pub(super) struct DimBlock {
    pub record: u32,
    pub begin: u32,
    pub end: u32,
    pub name: String,
    pub body: Vec<u8>,
}

/// A dimension style of the file: sizes along lines and arcs have text along the line; the rest
/// (radii, diameters, leaders) level text at the end of a bent line.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Style {
    look: DimStyle,
    level: bool,
    /// Real size over size on the drawing.
    times: f64,
    /// The plot scale its sizes are for, and whether it is not the drawing's.
    scale: f64,
    other: bool,
    letters: Letters,
    note: Option<NoteLook>,
    /// The style of an office it is instead, or what that does another way for a kind of dimensions.
    cad: Option<(&'static CadStyle, Option<u8>)>,
}

/// What sets the leaders of a [`Note`] apart from those of dimensions.
#[derive(Debug, Clone, Copy, PartialEq)]
struct NoteLook {
    /// Length of the arrow, or how far the dot is across.
    size: f64,
    dot: bool,
    /// Between the leader and the text, and whether that is its own.
    gap: f64,
    set: bool,
    /// Text stands on the end of its leader, not beside it.
    above: bool,
}

impl NoteLook {
    fn of(n: &Note) -> Self {
        let dot = n.end == LeaderEnd::Dot;
        Self { size: if dot { n.dot() } else { n.arrow }, dot, gap: n.gap(), set: n.gap.is_some(), above: n.meets == LeaderMeets::Underline }
    }
}

impl Style {
    /// The style of a shape in `letters`, drawn at `scale` on a drawing of scale `usual`.
    pub(super) fn of(shape: &Shape, scale: f64, usual: f64, letters: Letters) -> Option<Self> {
        if let Some(style) = style_of(shape) {
            return Some(Self::cad(style, None));
        }
        let mut note = None;
        let (look, level, times) = match shape {
            Shape::Dimension(d) => (d.style(), matches!(d, Dimension::Round { .. }), d.times()),
            // As `leader_parts` draws them: arrows no longer than 3.5 mm.
            Shape::Leader { height, .. } => {
                (DimStyle { ends: Ends::Arrow, decimals: 2, text_height: height.min(3.5), cad: None }, true, 1.0)
            }
            Shape::Note(n) => {
                note = Some(NoteLook::of(n));
                (DimStyle { ends: Ends::Arrow, decimals: 2, text_height: n.height, cad: None }, true, 1.0)
            }
            _ => return None,
        };
        let letters = match shape {
            Shape::Dimension(d) => letters.for_text(&d.own_texts()),
            // Their text is an entity of its own, with its own style.
            _ => Letters::default(),
        };
        Some(Self { look, level, times, scale, other: scale != usual, letters, note, cad: None })
    }

    pub(super) fn cad(style: &'static CadStyle, kind: Option<u8>) -> Self {
        let look = DimStyle { ends: Ends::Arrow, decimals: 0, text_height: 2.5, cad: None };
        Self { look, level: false, times: 1.0, scale: 1.0, other: false, letters: Letters::default(), note: None, cad: Some((style, kind)) }
    }

    /// Whether it takes the place of the style every file has.
    pub(super) fn is_standard(&self) -> bool {
        self.cad.is_some() && self.name().eq_ignore_ascii_case("Standard")
    }

    /// Add the style a shape needs to `out`, once.
    pub(super) fn add(shape: &Shape, scale: f64, usual: f64, letters: Letters, out: &mut Vec<Self>) {
        if let Some(style) = style_of(shape) {
            let new = Self::records(style).filter(|s| !out.contains(s)).collect::<Vec<_>>();
            return out.extend(new);
        }
        let Some(s) = Self::of(shape, scale, usual, letters) else { return };
        // New dimensions start with the first style, which must measure as is.
        for s in [Self { times: 1.0, ..s }, s] {
            if !out.contains(&s) {
                out.push(s);
            }
        }
    }

    /// The style new dimensions start with, as header variables, for programs that go by them.
    pub(super) fn header(&self, d: &mut Dxf<impl Write>) -> Result<()> {
        if let Some((style, _)) = self.cad {
            return d.cad_header(&d.tables.name_of(self), style);
        }
        d.put(9, "$DIMSTYLE")?;
        d.put(2, self.name())?;
        for (name, v) in [
            ("$DIMASZ", self.arrow()),
            ("$DIMEXO", self.look.gap()),
            ("$DIMEXE", self.look.beyond()),
            ("$DIMTXT", self.look.text_height),
            ("$DIMGAP", self.gap()),
            ("$DIMTSZ", self.tick()),
        ] {
            d.put(9, name)?;
            d.num(40, v)?;
        }
        for (name, v) in [("$DIMDEC", self.look.decimals), ("$DIMADEC", self.look.decimals), ("$DIMZIN", 8), ("$DIMAZIN", 2)] {
            d.put(9, name)?;
            d.put(70, v)?;
        }
        Ok(())
    }

    /// See to it that the file has the text style it writes with.
    pub(super) fn register(&self, fonts: &Fonts) {
        if self.cad.is_none() {
            fonts.style(self.letters);
        }
    }

    /// Whether new dimensions can start with it: not when it is one for notes alone.
    pub(super) fn for_dimensions(&self) -> bool {
        self.note.is_none()
    }

    pub(super) fn has_dot(&self) -> bool {
        self.note.is_some_and(|n| n.dot)
    }

    /// The length of an arrow; a dot is a part of it across.
    fn arrow(&self) -> f64 {
        self.note.map_or(self.look.arrow(), |n| if n.dot { n.size / DOT_ACROSS } else { n.size })
    }

    fn gap(&self) -> f64 {
        self.note.map_or(self.look.gap(), |n| n.gap)
    }

    fn tick(&self) -> f64 {
        if !self.level && self.look.ends == Ends::Tick { self.look.tick() } else { 0.0 }
    }

    /// Its overall scale, on a drawing of scale `usual`.
    pub(super) fn overall(&self, usual: f64) -> f64 {
        self.cad.map_or(usual, |c| c.0.real(40))
    }

    pub(super) fn name(&self) -> String {
        if let Some((style, kind)) = self.cad {
            let kind = kind.map_or(String::new(), |k| format!("${k}"));
            return dxf_text(&layer_name(&style.name)) + &kind;
        }
        let kind = match (self.level, self.look.ends) {
            (true, _) => "RADIAL",
            (false, Ends::Arrow) => "ARROW",
            (false, Ends::Tick) => "TICK",
        };
        let times = if self.times == 1.0 { String::new() } else { format!("-X{}", self.times) };
        let scale = if self.other { format!("-AT{}", self.scale) } else { String::new() };
        if let Some(n) = self.note {
            let (end, above) = (if n.dot { "DOT" } else { "ARROW" }, if n.above { "-ABOVE" } else { "" });
            let gap = if n.set { format!("-GAP{}", n.gap) } else { String::new() };
            return format!("LOCUST-NOTE-{}MM-{end}-{}MM{gap}{above}{scale}", self.look.text_height, n.size).replace('.', "_");
        }
        let letters = if self.letters == Letters::default() { String::new() } else { format!("-{}", style_name(self.letters)) };
        format!("LOCUST-{kind}-{}-{}MM{times}{scale}{letters}", self.look.decimals, self.look.text_height).replace('.', "_")
    }
}

/// Text for a `TEXT` or `MTEXT` entity or a dimension: signs as CAD fonts have them.
pub(super) fn words(text: &str, many: bool) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            'Ø' | '⌀' => out.push_str("%%c"),
            '°' => out.push_str("%%d"),
            '±' => out.push_str("%%p"),
            '^' => out.push_str("^ "),
            '\n' if many => out.push_str("\\P"),
            '\\' | '{' | '}' if many => {
                out.push('\\');
                out.push(c);
            }
            c => out.push_str(&dxf_text(c.encode_utf8(&mut [0; 4]))),
        }
    }
    out
}

impl<W: Write> Dxf<'_, W> {
    /// One table entry for each style a drawing uses.
    pub(super) fn dimstyle(&mut self, handle: u32, table: u32, style: &Style, blocks: &[Definition]) -> Result<()> {
        if let Some((cad, kind)) = style.cad {
            return self.cad_style(handle, table, &self.tables.name_of(style), kind.map_or(cad, |k| cad.of_kind(k)), blocks);
        }
        self.record("DIMSTYLE", handle, table, "AcDbDimStyleTableRecord", &style.name())?;
        self.put(70, 0)?;
        let look = style.look;
        // Scale, arrow, extension line offset, row spacing, extension beyond, text height, centre
        // marks, ticks, gap.
        for (code, v) in [
            (40, style.scale),
            (41, style.arrow()),
            (42, look.gap()),
            (43, 3.2 * look.text_height),
            (44, look.beyond()),
            (140, look.text_height),
            (141, 0.0),
            (142, style.tick()),
            (147, style.gap()),
        ] {
            self.num(code, v)?;
        }
        if style.times != 1.0 {
            self.num(144, style.times)?;
        }
        // Text level or along the line; over the line, or at its end; zeros at the end dropped.
        let level = style.level as u8;
        for (code, v) in [
            (73, level),
            (74, level),
            (77, 1 - level + style.note.is_some_and(|n| n.above) as u8),
            (78, 8),
            (79, 2),
            (179, look.decimals),
            (271, look.decimals),
            (275, 0),
            (277, 2),
            (278, 46),
            (279, 2),
        ] {
            self.put(code, v)?;
        }
        self.handle(340, self.tables.fonts.handle(style.letters))?;
        if style.has_dot() { self.handle(341, DOT) } else { Ok(()) }
    }

    pub(super) fn text(
        &mut self,
        layer: &str,
        at: DVec2,
        h: f64,
        text: &str,
        angle: f64,
        (align, valign): (Align, VAlign),
    ) -> Result<()> {
        let column = match align {
            Align::Left => 0,
            Align::Center => 1,
            Align::Right => 2,
        };
        if text.contains('\n') {
            self.entity("MTEXT", layer, "AcDbMText")?;
            return self.mtext(at, h, text, angle, (align, valign));
        }
        self.entity("TEXT", layer, "AcDbText")?;
        // The lower left corner, which programs work out again from the text's own anchor.
        let width = text_size(text).x * h * self.letters.stretch_of(text);
        let letters = self.letters.for_text(text);
        let left = -0.5 * f64::from(column) * width;
        let down = match valign {
            VAlign::Top => h,
            VAlign::Middle => 0.5 * h,
            VAlign::Base => 0.0,
        };
        self.at3(10, (at + DVec2::from_angle(angle).rotate(DVec2::new(left, -down))).extend(0.0))?;
        self.num(40, h)?;
        self.put(1, words(text, false))?;
        if angle != 0.0 {
            self.num(50, angle.to_degrees())?;
        }
        if letters != Letters::default() {
            self.num(41, letters.width)?;
            self.put(7, self.tables.fonts.style_for(letters, text))?;
        } else {
            self.tables.fonts.style_for(letters, text);
        }
        self.put(72, column)?;
        self.at3(11, at.extend(0.0))?;
        self.put(100, "AcDbText")?;
        self.put(73, match valign {
            VAlign::Top => 3,
            VAlign::Middle => 2,
            VAlign::Base => 0,
        })
    }

    /// What an `MTEXT` says, after its start.
    pub(super) fn mtext(&mut self, at: DVec2, h: f64, text: &str, angle: f64, (align, valign): (Align, VAlign)) -> Result<()> {
        let column = match align {
            Align::Left => 0,
            Align::Center => 1,
            Align::Right => 2,
        };
        self.at3(10, at.extend(0.0))?;
        self.num(40, h)?;
        // Lines are broken already, so there is no width to wrap to.
        self.num(41, 0.0)?;
        let row = match valign {
            VAlign::Top => 0,
            VAlign::Middle => 1,
            VAlign::Base => 2,
        };
        self.put(71, 3 * row + column + 1)?;
        self.put(72, 1)?;
        // Long text goes in pieces of up to 250 characters, cut between codes.
        let mut piece = String::new();
        for c in text.chars() {
            let next = words(c.encode_utf8(&mut [0; 4]), true);
            if piece.len() + next.len() > 250 {
                self.put(3, &piece)?;
                piece.clear();
            }
            piece += &next;
        }
        self.put(1, piece)?;
        self.put(7, self.tables.fonts.style_for(self.letters.for_text(text), text))?;
        self.num(50, angle.to_degrees())?;
        self.put(73, 1)?;
        self.num(44, 1.0)
    }

    pub(super) fn solid(&mut self, layer: &str, p: [DVec2; 3]) -> Result<()> {
        self.entity("SOLID", layer, "AcDbTrace")?;
        for (code, p) in [(10, p[0]), (11, p[1]), (12, p[2]), (13, p[2])] {
            self.at3(code, p.extend(0.0))?;
        }
        Ok(())
    }

    /// A `LEADER` with its text beside it.
    pub(super) fn leader(&mut self, layer: &str, shape: &Shape, scale: f64) -> Result<()> {
        let Shape::Leader { tip, out, height, text } = shape else { return Ok(()) };
        let (points, at, align) = leader_line(*tip, *out, *height, scale);
        self.entity("LEADER", layer, "AcDbLeader")?;
        self.put(3, self.tables.style_name(shape, scale, self.letters))?;
        // With an arrowhead, straight, its text not tied to it.
        for (code, v) in [(71, 1), (72, 0), (73, 3), (74, 0), (75, 0)] {
            self.put(code, v)?;
        }
        self.num(40, height * scale)?;
        self.num(41, 0.0)?;
        self.put(76, points.len())?;
        for p in points {
            self.at3(10, p.extend(0.0))?;
        }
        self.text(layer, at, height * scale, text, 0.0, (align, VAlign::Middle))
    }

    /// The `DIMENSION` entities of `dim`, and the blocks they show.
    pub(super) fn dimensions(&mut self, layer: &str, dim: &Dimension, scale: f64, blocks: &mut Vec<DimBlock>) -> Result<()> {
        let shape = Shape::Dimension(dim.clone());
        let style = self.tables.style_name(&shape, scale, self.letters);
        for drawn in dim.drawn(scale, self.letters) {
            let record = self.free();
            let (begin, end) = (self.free(), self.free());
            let name = format!("*D{}", blocks.len() + 1);
            let mut body = Vec::new();
            let mut inside = Dxf::inside(&mut body, self, record);
            for (k, part) in drawn.parts.iter().enumerate() {
                (inside.ink, inside.pen) = drawn.look(k).unwrap_or_default();
                // Layer 0 in a block takes the layer the dimension is on.
                match (part, style_of(&shape)) {
                    (Shape::Text { at, height, text, angle, .. }, Some(cad)) => {
                        inside.cad_text(cad.of_kind(kind_of(dim)), *at, height * scale, text, *angle)?;
                    }
                    _ => inside.shape("0", part, scale, &mut Vec::new())?,
                }
            }
            self.next = inside.next;
            self.dimension(layer, &name, &style, &drawn, drawn.size / dim.times())?;
            if let Some(cad) = dim.style().cad {
                self.cad_overrides(cad, kind_of(dim), dim.times(), scale)?;
            }
            blocks.push(DimBlock { record, begin, end, name, body });
        }
        Ok(())
    }

    fn dimension(&mut self, layer: &str, block: &str, style: &str, drawn: &Drawn, measured: f64) -> Result<()> {
        // An angle is given by its two sides, which more programs read than three points; those
        // are for angles past half a turn, where the sides alone would say the other one.
        let wide = drawn.size >= std::f64::consts::PI - 1e-9;
        let (kind, defined) = match drawn.measure {
            Measure::Linear { line, .. } => (0, line),
            Measure::Radius { center, .. } => (4, center),
            Measure::Diameter { far, .. } => (3, far),
            Measure::Angle { arc, .. } if wide => (5, arc),
            Measure::Angle { b, .. } => (2, b),
        };
        self.entity("DIMENSION", layer, "AcDbDimension")?;
        self.put(2, block)?;
        self.at3(10, defined.extend(0.0))?;
        self.at3(11, drawn.text_at.extend(0.0))?;
        // The block is this dimension's alone; 128 keeps text that was moved where it is.
        self.put(70, kind + 32 + if drawn.moved { 128 } else { 0 })?;
        self.put(71, 5)?;
        self.put(72, 1)?;
        self.num(41, 1.0)?;
        self.put(42, format_args!("{measured:?}"))?;
        // Without a text of its own it shows the size measured.
        if !drawn.text.is_empty() {
            self.put(1, words(&drawn.text, true))?;
        }
        self.put(3, style)?;
        match drawn.measure {
            Measure::Linear { a, b, angle, .. } => {
                self.put(100, "AcDbAlignedDimension")?;
                self.at3(13, a.extend(0.0))?;
                self.at3(14, b.extend(0.0))?;
                self.put(50, format_args!("{:?}", angle.to_degrees()))?;
                self.put(100, "AcDbRotatedDimension")
            }
            Measure::Radius { on, .. } | Measure::Diameter { on, .. } => {
                self.put(100, if kind == 4 { "AcDbRadialDimension" } else { "AcDbDiametricDimension" })?;
                self.at3(15, on.extend(0.0))?;
                self.num(40, 0.0)
            }
            Measure::Angle { vertex, a, arc, .. } if !wide => {
                self.put(100, "AcDb2LineAngularDimension")?;
                self.at3(13, vertex.extend(0.0))?;
                self.at3(14, a.extend(0.0))?;
                self.at3(15, vertex.extend(0.0))?;
                self.at3(16, arc.extend(0.0))
            }
            Measure::Angle { vertex, a, b, .. } => {
                self.put(100, "AcDb3PointAngularDimension")?;
                self.at3(13, a.extend(0.0))?;
                self.at3(14, b.extend(0.0))?;
                self.at3(15, vertex.extend(0.0))
            }
        }
    }
}
