//! Drawing symbols as blocks in paper millimetres: view titles, elevation marks and section
//! marks. What they say are attributes, so it can be edited in CAD.

use std::sync::Arc;

use glam::DVec2;

use super::text::line_width;
use super::{
    Align, AttributeDef, Block, Drawing, Fill, Insert, Layer, Letters, Linetype, Path, Shape, VAlign, bad, check_text_height, tidy,
};
use crate::error::Result;

/// The layer symbols go on.
pub fn symbol_layer(name: &str) -> Layer {
    Layer::new(super::layer_name(name), 7, Linetype::Continuous, 25)
}

fn one_line(text: &str) -> String {
    text.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// Capital heights in paper millimetres of a circle's texts. One that is given is written exactly so,
/// whether it fits or not; the others go by the size of the circle and get smaller to fit it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MarkSizes {
    pub number: Option<f64>,
    pub sheet: Option<f64>,
    /// Thickness of the circle in hundredths of a millimetre, where it is not the layer's.
    pub line: Option<u16>,
}

/// Sizes of a view's title in paper millimetres. Those not given go by the height of the title.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TitleSizes {
    /// Capital height of the title.
    pub title: f64,
    pub scale: Option<f64>,
    /// Diameter of the circle.
    pub circle: Option<f64>,
    pub mark: MarkSizes,
}

impl TitleSizes {
    /// Everything in proportion to the title.
    pub fn of(title: f64) -> Self {
        Self { title, scale: None, circle: None, mark: MarkSizes::default() }
    }
}

impl MarkSizes {
    fn check(&self) -> Result<()> {
        self.number.into_iter().chain(self.sheet).try_for_each(check_text_height)
    }
}

/// The height, up to `usual`, at which a text fits a circle or one half of it, and how far its
/// middle then lies from the circle's; all as parts of the radius. `exact` is a height to keep.
fn fitted(text: &str, usual: f64, half: bool, letters: Letters, exact: Option<f64>) -> (f64, f64) {
    let wide = line_width(&one_line(text)) * letters.stretch_of(text);
    // As wide as the circle is where the far corners of the letters are.
    let fits = |h: f64, off: f64| {
        let far = off + 0.5 * h;
        far < 1.0 && wide * h <= 2.0 * (1.0 - far * far).sqrt() - 0.16
    };
    let off = |h: f64, gap: f64| if half { gap + 0.5 * h } else { 0.0 };
    // Smaller, and closer to the line across, step by step.
    if let Some(h) = exact {
        return (h, off(h, if fits(h, off(h, 0.2)) { 0.2 } else { 0.14 }));
    }
    let smaller = (4..).map(|k| (usual - 0.01 * f64::from(k), 0.14)).take_while(|s| s.0 > 0.08);
    let (h, gap) = std::iter::once((usual, 0.2)).chain(smaller).find(|&(h, gap)| fits(h, off(h, gap))).unwrap_or((0.08, 0.14));
    (h, off(h, gap))
}

/// A block being drawn on layer 0, whose attributes become the values of its one insert.
struct Symbol {
    drawing: Drawing,
    attributes: Vec<AttributeDef>,
    values: Vec<(String, String)>,
    name: String,
    letters: Letters,
    sizes: MarkSizes,
}

impl Symbol {
    fn new(name: String, letters: Letters, sizes: MarkSizes) -> Self {
        let mut drawing = Drawing { plot_scale: 1.0, ..Drawing::default() };
        drawing.layer(symbol_layer("0"));
        Self { drawing, attributes: Vec::new(), values: Vec::new(), name, letters, sizes }
    }

    fn draw(&mut self, shape: Shape) {
        self.drawing.push(0, shape);
    }

    fn write(&mut self, tag: String, value: &str, at: DVec2, height: f64, align: Align, valign: VAlign) {
        self.values.push((tag.clone(), one_line(value)));
        let letters = self.letters.unless(Letters::default());
        self.attributes.push(AttributeDef { prompt: tag.clone(), align, valign, letters, ..AttributeDef::new(tag, at, height) });
    }

    /// The symbol on its own, its base point at the origin.
    fn done(self) -> Insert {
        let block = Block::new(self.name, DVec2::ZERO, self.drawing, self.attributes);
        Insert { on_paper: true, values: self.values, ..Insert::new(Arc::new(block), DVec2::ZERO) }
    }

    /// A circle with a number in it, over the number of a sheet when there is one. `more` goes
    /// after the names of the attributes, for a second pair of them.
    fn numbered(&mut self, center: DVec2, radius: f64, number: &str, sheet: &str, more: &str) {
        self.draw(Shape::Circle { center, radius });
        if let (Some(w), Some(circle)) = (self.sizes.line, self.drawing.entities.last_mut()) {
            circle.pen.lineweight = Some(w);
            if more.is_empty() {
                self.name += &format!("-W{w}");
            }
        }
        let halves = !sheet.trim().is_empty();
        if halves {
            self.draw(Shape::Line(center - DVec2::X * radius, center + DVec2::X * radius));
        }
        let parts = [
            ("NUMBER", number, 1.0, if halves { 0.5 } else { 0.7 }, self.sizes.number),
            ("SHEET", sheet, -1.0, 0.36, self.sizes.sheet),
        ];
        for (tag, value, up, usual, exact) in parts.into_iter().take(1 + halves as usize) {
            let (height, off) = fitted(value, usual, halves, self.letters, exact.map(|h| h / radius));
            let size = exact.unwrap_or(height * radius);
            // Letters of another size make another block, whose name says so.
            if height != usual {
                self.name += &format!("-{}{}", &tag[..1], in_name(size));
            }
            let at = center + DVec2::Y * (up * off * radius);
            self.write(format!("{tag}{more}"), value, at, size, Align::Center, VAlign::Middle);
        }
    }

    /// The filled triangle a circle lies on: half a square round it, whose tip points along `angle`.
    fn pointer(&mut self, center: DVec2, radius: f64, angle: f64) {
        let on = |turn: f64, r: f64| center + DVec2::from_angle(angle + turn) * r;
        let (quarter, corner) = (std::f64::consts::FRAC_PI_2, radius * std::f64::consts::SQRT_2);
        // Back along the front half of the circle.
        let vertices = vec![
            (on(quarter, radius), -1.0),
            (on(-quarter, radius), 0.0),
            (on(-quarter, corner), 0.0),
            (on(0.0, corner), 0.0),
            (on(quarter, corner), 0.0),
        ];
        self.draw(Shape::Fill(Fill::solid(vec![Path { vertices, closed: true }])));
    }
}

/// A number as a part of a block's name.
fn in_name(x: f64) -> String {
    format!("{}", tidy((x * 1000.0).round() / 1000.0)).replace('.', "_")
}

/// A direction in degrees from 0 to 360.
fn whole_turn(deg: f64) -> f64 {
    let deg = (deg * 1000.0).round() / 1000.0;
    deg.rem_euclid(360.0) + 0.0
}

fn check_radius(radius: f64) -> Result<()> {
    if (1.0..=100.0).contains(&radius) {
        Ok(())
    } else {
        Err(bad(format!("circle_mm must be from 2 to 200, got {}", 2.0 * radius)))
    }
}

/// How a scale reads under a title: `1:50`, or a number for it, is written after `SCALE`; other
/// words (`NTS`) stand alone.
pub fn scale_text(scale: &str) -> String {
    let scale = scale.trim();
    match scale.parse::<f64>() {
        Ok(n) if n.is_finite() && n > 0.0 => format!("SCALE {}", super::scale_label(n)),
        _ if scale.starts_with(|c: char| c.is_ascii_digit()) => format!("SCALE {scale}"),
        _ => scale.to_string(),
    }
}

/// The title of a view: a circle with its number (over that of the sheet it is on), and a line
/// as long as the title over it needs, with the scale under it. The base point is the left end.
pub fn title_symbol(number: &str, sheet: &str, title: &str, scale: &str, sizes: &TitleSizes, letters: Letters) -> Result<Insert> {
    let height = sizes.title;
    check_text_height(height)?;
    sizes.scale.map_or(Ok(()), check_text_height)?;
    sizes.mark.check()?;
    let radius = sizes.circle.map_or(1.625 * height, |d| 0.5 * d);
    if sizes.circle.is_some() {
        check_radius(radius)?;
    }
    let [title, scale] = [title, scale].map(one_line);
    let small = sizes.scale.unwrap_or(0.625 * height);
    // In steps, so that titles of about one length share a block.
    let wide = |text: &str, height: f64| line_width(text) * height * letters.stretch_of(text);
    let wide = wide(&title, height).max(wide(&scale, small)) + height;
    let long = 5.0 * (wide / 5.0).ceil();
    let mut usual = if height == 4.0 { String::new() } else { format!("-H{}", in_name(height)) };
    for (sign, size) in [("C", sizes.scale), ("D", sizes.circle)] {
        usual += &size.map_or(String::new(), |s| format!("-{sign}{}", in_name(s)));
    }
    let kind = if sheet.trim().is_empty() { "VIEW-TITLE" } else { "VIEW-TITLE-SHEET" };
    let mut s = Symbol::new(format!("{kind}-{}{usual}", in_name(long)), letters, sizes.mark);
    s.numbered(DVec2::X * radius, radius, number, sheet, "");
    let from = DVec2::X * (2.0 * radius);
    s.draw(Shape::Line(from, from + DVec2::X * long));
    let x = from.x + 0.5 * height;
    s.write("TITLE".into(), &title, DVec2::new(x, 0.4 * height), height, Align::Left, VAlign::Base);
    s.write("SCALE".into(), &scale, DVec2::new(x, -0.4 * height), small, Align::Left, VAlign::Top);
    Ok(s.done())
}

/// One elevation a mark points at.
#[derive(Debug, Clone, PartialEq)]
pub struct Pointer<'a> {
    pub number: &'a str,
    pub sheet: &'a str,
    /// The way it looks on the drawing, counterclockwise from right.
    pub angle_deg: f64,
}

/// An elevation mark: a circle with the number of the elevation (over that of its sheet), on a
/// filled triangle that points the way it looks. The base point is the middle of the circle. A mark for
/// several elevations has a circle for each, side by side round the base point.
pub fn elevation_symbol(pointers: &[Pointer], radius: f64, sizes: MarkSizes, letters: Letters) -> Result<Insert> {
    check_radius(radius)?;
    sizes.check()?;
    if pointers.is_empty() || pointers.iter().any(|p| !p.angle_deg.is_finite()) {
        return Err(bad("a mark needs a finite angle for each elevation it points at"));
    }
    let angles: Vec<f64> = pointers.iter().map(|p| whole_turn(p.angle_deg)).collect();
    let sheet = pointers.iter().map(|p| p.sheet.trim()).find(|s| !s.is_empty()).unwrap_or_default();
    let mut s = Symbol::new(mark_name("ELEVATION-MARK", sheet, radius, &angles), letters, sizes);
    let way = |deg: f64| DVec2::from_angle(deg.to_radians());
    // The smallest angle between two that look apart.
    let apart = (0..angles.len())
        .flat_map(|i| (0..i).map(move |j| (i, j)))
        .map(|(i, j)| way(angles[i]).angle_to(way(angles[j])).abs())
        .fold(f64::INFINITY, f64::min);
    let centers: Vec<DVec2> = match angles[..] {
        [_] => vec![DVec2::ZERO],
        // As close as neither circles nor triangles overlap.
        _ if apart >= 1.0 => {
            let half = 0.5 * apart;
            let off = (1.0 / half.sin()).max(std::f64::consts::SQRT_2 / half.tan()) * radius;
            angles.iter().map(|&a| way(a) * off).collect()
        }
        // Looking nearly the same way, they stand beside each other across it: the one that looks
        // further round on that side, or the first on the left or on top.
        [a, b] => {
            let across = (way(a) + way(b)).normalize().perp() * (radius * std::f64::consts::SQRT_2);
            let turned = way(a).dot(across);
            let first = if turned.abs() > 1e-9 * radius {
                turned > 0.0
            } else {
                across.x < -1e-9 || (across.x.abs() <= 1e-9 && across.y > 0.0)
            };
            let across = if first { across } else { -across };
            vec![across, -across]
        }
        _ => return Err(bad("a mark for more than two elevations needs them at least 60 degrees apart; use a mark of its own for some of them")),
    };
    for (i, (p, center)) in pointers.iter().zip(centers).enumerate() {
        s.pointer(center, radius, angles[i].to_radians());
        s.numbered(center, radius, p.number, p.sheet, &if i == 0 { String::new() } else { (i + 1).to_string() });
    }
    Ok(s.done())
}

fn mark_name(kind: &str, sheet: &str, radius: f64, angles: &[f64]) -> String {
    let sheet = if sheet.trim().is_empty() { "" } else { "-SHEET" };
    let usual = if radius == 6.0 { String::new() } else { format!("-D{}", in_name(2.0 * radius)) };
    let angles: String = angles.iter().map(|&a| format!("-{}", in_name(a))).collect();
    format!("{kind}{sheet}{angles}{usual}")
}

/// The mark at one end of a cutting line that comes from the direction opposite `out_deg`: a
/// circle past the end, on a filled triangle that points along `look_deg`. The base point is the end of the
/// line, which thus stops at the circle at every plot scale.
fn section_end(mark: &SectionMark, out_deg: f64, look_deg: f64) -> Insert {
    let SectionMark { number, sheet, radius, .. } = *mark;
    let (out, look) = (whole_turn(out_deg), whole_turn(look_deg));
    let mut s = Symbol::new(mark_name("SECTION-MARK", sheet, radius, &[out, look]), mark.letters, mark.sizes);
    let center = DVec2::from_angle(out.to_radians()) * radius;
    s.pointer(center, radius, look.to_radians());
    s.numbered(center, radius, number, sheet, "");
    s.done()
}

/// A section mark: where a section is cut, and which way it looks.
#[derive(Debug, Clone, PartialEq)]
pub struct SectionMark<'a> {
    pub from: DVec2,
    pub to: DVec2,
    /// The way the section looks, on the drawing; without one, to the left going from `from` to
    /// `to`. Only the side of the line it is on counts.
    pub look: Option<DVec2>,
    pub number: &'a str,
    pub sheet: &'a str,
    pub radius: f64,
    pub sizes: MarkSizes,
    pub letters: Letters,
}

impl Drawing {
    /// Put symbols on the drawing at points of it, on `layer`.
    pub fn add_symbol(&mut self, symbol: Insert, at: DVec2, layer: &Layer) {
        let layer = self.layer(layer.clone());
        self.push(layer, Shape::Insert(Insert { at, ..symbol }));
    }

    /// Mark a section: the cutting line, and a circle with an arrow at both of its ends.
    pub fn add_section_mark(&mut self, mark: &SectionMark, layer: &Layer) -> Result<()> {
        check_radius(mark.radius)?;
        mark.sizes.check()?;
        let along = mark.to - mark.from;
        if !along.is_finite() || along.length() <= 1e-9 * (1.0 + mark.from.length()) {
            return Err(bad("a section mark needs `from` and `to` apart on the drawing"));
        }
        let left = along.perp().normalize();
        let look = match mark.look {
            None => left,
            Some(l) if l.is_finite() && l.dot(left).abs() > 1e-6 * l.length() => left * l.dot(left).signum(),
            Some(_) => {
                return Err(bad("`direction` runs along the cutting line; give the way the section looks, square to the line from `from` to `to`"));
            }
        };
        let line = self.layer(Layer { name: format!("{}-LINE", layer.name), linetype: Linetype::Center, lineweight: 35, ..layer.clone() });
        self.push(line, Shape::Line(mark.from, mark.to));
        let deg = |v: DVec2| v.to_angle().to_degrees();
        for (at, out) in [(mark.from, -along), (mark.to, along)] {
            let end = section_end(mark, deg(out), deg(look));
            self.add_symbol(end, at, layer);
        }
        Ok(())
    }

    /// Where a symbol's base point goes for it to stand under the middle of the drawing, clear of
    /// everything on it.
    pub fn below_for(&self, symbol: &Insert) -> DVec2 {
        let scale = self.resolved_scale();
        let Some((lo, hi)) = self.bounds() else { return DVec2::ZERO };
        let (a, b) = symbol.bounds(1.0).unwrap_or_default();
        DVec2::new(0.5 * (lo.x + hi.x) - 0.5 * (a.x + b.x) * scale, lo.y - (b.y + 8.0) * scale)
    }
}

#[cfg(test)]
mod tests;
