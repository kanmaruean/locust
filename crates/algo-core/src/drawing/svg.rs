//! Writing a drawing as SVG: real size in millimetres, one group per layer.

use std::io::Write;

use glam::DVec2;

use super::{Drawing, HATCH_SPACING, Path, Shape, bulge_arc, hatch_lines, tidy};
use crate::error::{CoreError, Result};

/// The screen colour of an AutoCAD colour index: the named ones, black for 7, grey for the rest.
fn css_color(index: u8) -> &'static str {
    match index {
        1 => "#ff0000",
        2 => "#c8a800",
        3 => "#00a000",
        4 => "#00a0a0",
        5 => "#0000ff",
        6 => "#c000c0",
        7 => "#000000",
        8 => "#808080",
        9 => "#a0a0a0",
        _ => "#606060",
    }
}

fn escape(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            c if c.is_control() => out.push(' '),
            c => out.push(c),
        }
    }
    out
}

/// Write `drawing` as SVG. The page is the drawing's real size in millimetres, so it opens to
/// scale; line widths and dashes are sized for the drawing's plot scale.
pub fn write_svg<W: Write>(drawing: &Drawing, w: &mut W) -> Result<()> {
    drawing.check()?;
    let (lo, hi) = drawing.bounds().ok_or_else(|| CoreError::InvalidParameter("the drawing is empty".into()))?;
    let scale = drawing.resolved_scale();
    let margin = 10.0 * scale;
    let (lo, hi) = (lo - DVec2::splat(margin), hi + DVec2::splat(margin));
    let size = hi - lo;
    // SVG's y runs down; everything is placed from the top left corner.
    let at = |p: DVec2| format!("{} {}", tidy(p.x - lo.x), tidy(hi.y - p.y));
    let path = |p: &Path| {
        let mut d = String::new();
        for (i, (a, b, bulge)) in p.segments().enumerate() {
            if i == 0 {
                d += &format!("M{}", at(a));
            }
            if bulge == 0.0 || a == b {
                d += &format!("L{}", at(b));
            } else {
                let (_, r, _, sweep) = bulge_arc(a, b, bulge);
                let r = tidy(r);
                let large = (sweep.abs() > std::f64::consts::PI) as u8;
                d += &format!("A{r} {r} 0 {large} {} {}", (sweep < 0.0) as u8, at(b));
            }
        }
        if p.closed {
            d.push('Z');
        }
        d
    };
    writeln!(w, r#"<?xml version="1.0" encoding="UTF-8"?>"#)?;
    writeln!(
        w,
        r#"<svg xmlns="http://www.w3.org/2000/svg" xmlns:inkscape="http://www.inkscape.org/namespaces/inkscape" width="{0}mm" height="{1}mm" viewBox="0 0 {0} {1}">"#,
        tidy(size.x),
        tidy(size.y)
    )?;
    writeln!(w, r##"<rect width="100%" height="100%" fill="#ffffff"/>"##)?;
    for (i, layer) in drawing.layers.iter().enumerate() {
        let name = escape(&layer.name);
        let dash: Vec<String> = layer.linetype.pattern().iter().map(|x| tidy(x.abs() * scale).to_string()).collect();
        let dash = if dash.is_empty() { String::new() } else { format!(r#" stroke-dasharray="{}""#, dash.join(" ")) };
        writeln!(
            w,
            r#"<g id="layer{i}" inkscape:groupmode="layer" inkscape:label="{name}" data-layer="{name}" fill="none" stroke="{}" stroke-width="{}" stroke-linecap="round" stroke-linejoin="round"{dash}>"#,
            css_color(layer.color),
            tidy(f64::from(layer.lineweight) / 100.0 * scale),
        )?;
        for e in drawing.entities.iter().filter(|e| e.layer == i) {
            match &e.shape {
                Shape::Line(a, b) => writeln!(w, r#"<path d="M{}L{}"/>"#, at(*a), at(*b))?,
                Shape::Circle { center, radius } => writeln!(
                    w,
                    r#"<circle cx="{}" cy="{}" r="{}"/>"#,
                    tidy(center.x - lo.x),
                    tidy(hi.y - center.y),
                    tidy(*radius)
                )?,
                Shape::Arc { center, radius, start, end } => {
                    let (a, b) = (DVec2::from_angle(*start), DVec2::from_angle(*end));
                    let r = tidy(*radius);
                    let large = (end - start > std::f64::consts::PI) as u8;
                    writeln!(
                        w,
                        r#"<path d="M{}A{r} {r} 0 {large} 0 {}"/>"#,
                        at(*center + a * *radius),
                        at(*center + b * *radius)
                    )?;
                }
                Shape::Ellipse { center, major, ratio, start, end } => {
                    let minor = major.perp() * *ratio;
                    let on = |t: f64| *center + *major * t.cos() + minor * t.sin();
                    let turn = tidy(-major.to_angle().to_degrees());
                    let (rx, ry) = (tidy(major.length()), tidy(major.length() * ratio));
                    // Two halves, since one arc command cannot draw a whole ellipse.
                    let mid = 0.5 * (start + end);
                    write!(w, r#"<path d="M{}"#, at(on(*start)))?;
                    for t in [mid, *end] {
                        write!(w, "A{rx} {ry} {turn} 0 0 {}", at(on(t)))?;
                    }
                    writeln!(w, r#""/>"#)?;
                }
                Shape::Path(p) => writeln!(w, r#"<path d="{}"/>"#, path(p))?,
                Shape::Hatch(loops) => {
                    let mut d = String::new();
                    for (a, b) in hatch_lines(loops, HATCH_SPACING * scale, 1e-4 * size.length()) {
                        d += &format!("M{}L{}", at(a), at(b));
                    }
                    if !d.is_empty() {
                        writeln!(w, r#"<path d="{d}"/>"#)?;
                    }
                }
                Shape::Text { at: p, height, text } => {
                    // A capital letter is about 0.72 of the font size in common sans-serif fonts.
                    writeln!(
                        w,
                        r##"<text x="{}" y="{}" font-size="{}" font-family="Arial, Helvetica, sans-serif" text-anchor="middle" fill="{}" stroke="none">{}</text>"##,
                        tidy(p.x - lo.x),
                        tidy(hi.y - p.y + height * scale),
                        tidy(height * scale / 0.72),
                        css_color(layer.color),
                        escape(text)
                    )?;
                }
                Shape::Curve(_) => {
                    for (pts, closed) in e.shape.outlines(0.0) {
                        let p = Path { vertices: pts.into_iter().map(|p| (p, 0.0)).collect(), closed };
                        writeln!(w, r#"<path d="{}"/>"#, path(&p))?;
                    }
                }
            }
        }
        writeln!(w, "</g>")?;
    }
    writeln!(w, "</svg>")?;
    Ok(())
}
