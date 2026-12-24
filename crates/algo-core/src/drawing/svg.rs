//! Writing a drawing as SVG: real size in millimetres, one group per layer, or on sheets one per run
//! of a layer in the order things are drawn.

use std::io::Write;

use glam::DVec2;

use super::font::is_thai;
use super::glyphs::letter_room;
use super::sheet::PAPER_EDGE;
use super::text::lay_lines;
use super::{
    Align, Drawing, Entity, Font, HATCH_SPACING, Ink, Letters, Path, Pen, Picture, Shape, THINNEST, bulge_arc, hatch_lines, index_rgb, tidy,
    color::plotted_rgb,
};
use crate::error::{CoreError, Result};

/// An AutoCAD colour index on white paper: the named ones a little darker than on screen, black
/// for 7, grey for white. `plotted` gives them as they come out of a plotter instead.
fn css_color(index: u8, plotted: bool) -> String {
    let [r, g, b] = match index {
        i if plotted => plotted_rgb(i),
        2 => [0xc8, 0xa8, 0x00],
        3 => [0x00, 0xa0, 0x00],
        4 => [0x00, 0xa0, 0xa0],
        6 => [0xc0, 0x00, 0xc0],
        7 => [0x00; 3],
        9 => [0xa0; 3],
        0 | 255 => [0x60; 3],
        i => index_rgb(i),
    };
    format!("#{r:02x}{g:02x}{b:02x}")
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
/// scale; a sheet framed on paper is that paper's size, so it prints at the plot scale. Line
/// widths and dashes are sized for the plot scale. A drawing with sheets shows those, side by side.
pub fn write_svg<W: Write>(drawing: &Drawing, w: &mut W) -> Result<()> {
    drawing.check()?;
    // Sheets as they come out of a plotter; other drawings in colours that read well on a screen.
    let plotted = !drawing.layouts.is_empty();
    let drawing = &*drawing.shown();
    let (lo, hi) = drawing.bounds().ok_or_else(|| CoreError::InvalidParameter("the drawing is empty".into()))?;
    let scale = drawing.resolved_scale();
    let margin = DVec2::splat(10.0 * scale);
    let (lo, hi, paper) = match drawing.page {
        Some((corner, paper)) => (corner, corner + paper * scale, paper),
        None => (lo - margin, hi + margin, hi - lo + 2.0 * margin),
    };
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
        r#"<svg xmlns="http://www.w3.org/2000/svg" xmlns:inkscape="http://www.inkscape.org/namespaces/inkscape" width="{}mm" height="{}mm" viewBox="0 0 {} {}">"#,
        tidy(paper.x),
        tidy(paper.y),
        tidy(size.x),
        tidy(size.y)
    )?;
    writeln!(w, r##"<rect width="100%" height="100%" fill="#ffffff"/>"##)?;
    let flat = drawing.flat();
    // The file of each picture is there once, however often it is placed.
    let mut files: Vec<String> = Vec::new();
    let mut picture = |w: &mut W, p: &Picture| -> Result<Option<String>> {
        if p.image.is_missing() {
            return Ok(None);
        }
        let name = p.image.svg_name();
        if !files.contains(&name) {
            writeln!(w, "<defs>{}</defs>", p.image.svg())?;
            files.push(name);
        }
        Ok(Some(p.svg(|p| DVec2::new(p.x - lo.x, hi.y - p.y))))
    };
    // Pictures lie behind everything, whichever layer they are on. On a sheet those that came with a
    // file stay where they are.
    let in_place = |p: &Picture| plotted && p.look.is_some();
    for e in flat.entities.iter().filter(|e| flat.layers[e.layer].plotted) {
        let Shape::Image(p) = &e.shape else { continue };
        if !in_place(p) && let Some(image) = picture(w, p)? {
            writeln!(w, r#"<g data-layer="{}">{image}</g>"#, escape(&flat.layers[e.layer].name))?;
        }
    }
    // One group per layer; on sheets one per run of a layer, so that what covers something still does.
    let mut groups: Vec<(usize, Vec<&Entity>)> = Vec::new();
    if plotted {
        for e in &flat.entities {
            match groups.last_mut() {
                Some((layer, run)) if *layer == e.layer => run.push(e),
                _ => groups.push((e.layer, vec![e])),
            }
        }
    } else {
        groups = (0..flat.layers.len()).map(|i| (i, Vec::new())).collect();
        flat.entities.iter().for_each(|e| groups[e.layer].1.push(e));
    }
    for (k, (i, on_layer)) in groups.iter().enumerate().filter(|(_, g)| flat.layers[g.0].plotted) {
        let layer = &flat.layers[*i];
        let name = escape(&layer.name);
        let pen = |color: &str, scale: f64, own: Pen| {
            let linetype = own.linetype.unwrap_or(layer.linetype);
            let dash: Vec<String> = own.dashed(linetype).iter().map(|x| tidy(x.abs() * scale).to_string()).collect();
            let dash = match own.linetype {
                _ if !dash.is_empty() => format!(r#" stroke-dasharray="{}""#, dash.join(" ")),
                None if linetype.pattern().is_empty() => String::new(),
                _ => r#" stroke-dasharray="none""#.to_string(),
            };
            // No line of the paper's own edge: the picture ends there.
            let least = if layer.name == PAPER_EDGE { 0 } else { THINNEST };
            let width = tidy(f64::from(own.lineweight.unwrap_or(layer.lineweight).max(least)) / 100.0 * scale);
            (format!(r#"stroke="{color}" stroke-width="{width}""#), dash)
        };
        let (stroke, dash) = pen(&css_color(layer.color, plotted), scale, Pen::default());
        writeln!(
            w,
            r#"<g id="layer{k}" inkscape:groupmode="layer" inkscape:label="{name}" data-layer="{name}" fill="none" {stroke} stroke-linecap="round" stroke-linejoin="round"{dash}>"#,
        )?;
        let usual = (layer.color, scale, Pen::default());
        // Entities in a colour or with a pen of their own, or drawn for another plot scale, get
        // groups of theirs.
        let look = |e: &Entity| match e.ink {
            Ink::Index(c) => (c, e.scale.unwrap_or(scale), e.pen),
            _ => (layer.color, e.scale.unwrap_or(scale), e.pen),
        };
        let mut open = usual;
        for &e in on_layer {
            if look(e) != open {
                if open != usual {
                    writeln!(w, "</g>")?;
                }
                open = look(e);
                if open != usual {
                    let (stroke, dash) = pen(&css_color(open.0, plotted), open.1, open.2);
                    writeln!(w, "<g {stroke}{dash}>")?;
                }
            }
            let (color, scale) = (css_color(open.0, plotted), open.1);
            let letters = flat.letters_of(e);
            for shape in e.shape.drawn_in(scale, letters).iter() {
                match shape {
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
                    Shape::Solid(p) => {
                        let d = format!("M{}L{}L{}Z", at(p[0]), at(p[1]), at(p[2]));
                        writeln!(w, r#"<path d="{d}" fill="{color}" stroke="none"/>"#)?;
                    }
                    Shape::Fill(f) if f.is_solid() => {
                        let d: String = f.loops.iter().map(&path).collect();
                        writeln!(w, r#"<path d="{d}" fill="{color}" fill-rule="evenodd" stroke="none"/>"#)?;
                    }
                    Shape::Fill(f) => {
                        let d: String =
                            f.pattern(1e-4 * size.length()).into_iter().map(|(a, b)| format!("M{}L{}", at(a), at(b))).collect();
                        if !d.is_empty() {
                            writeln!(w, r#"<path d="{d}"/>"#)?;
                        }
                    }
                    Shape::Image(p) => {
                        if in_place(p) && let Some(image) = picture(w, p)? {
                            writeln!(w, "{image}")?;
                        }
                    }
                    Shape::Insert(_) => unreachable!("taken apart above"),
                    Shape::Text { at: p, height, text, angle, align, valign } => {
                        let h = height * scale;
                        let turn = DVec2::from_angle(*angle);
                        let anchor = match align {
                            Align::Left => "start",
                            Align::Center => "middle",
                            Align::Right => "end",
                        };
                        for (start, line) in lay_lines(text, *align, *valign).into_iter().filter(|l| !l.1.trim().is_empty()) {
                            let p = *p + turn.rotate(DVec2::new(0.0, start.y * h));
                            let (x, y) = (tidy(p.x - lo.x), tidy(hi.y - p.y));
                            let mut changes = Vec::new();
                            if tidy(angle.to_degrees()) != 0.0 {
                                changes.push(format!("rotate({} {x} {y})", tidy(-angle.to_degrees())));
                            }
                            if letters.width != 1.0 {
                                let k = tidy(letters.width);
                                changes.push(format!("matrix({k} 0 0 1 {} 0)", tidy(x * (1.0 - k))));
                            }
                            let mut turned = String::new();
                            if !changes.is_empty() {
                                turned = format!(r#" transform="{}""#, changes.join(" "));
                            }
                            if letters.is_bold() {
                                turned += r#" font-weight="bold""#;
                            }
                            // SVG leaves out spaces at the start and one of two, but pieces of a line keep them.
                            if line.starts_with(' ') || line.contains("  ") {
                                turned += r#" xml:space="preserve""#;
                            }
                            // Few programs have the fonts of CAD programs: whatever they take is as wide.
                            if letters.font.is_some_and(Font::is_shx) && !is_thai(line) {
                                let plain = Letters { width: 1.0, ..letters };
                                let long: f64 = line.chars().map(|c| letter_room(c, plain).0).sum();
                                turned += &format!(r#" textLength="{}" lengthAdjust="spacingAndGlyphs""#, tidy(long * h));
                            }
                            writeln!(
                                w,
                                r##"<text x="{x}" y="{y}" font-size="{}" font-family="{}"{} text-anchor="{anchor}" fill="{}" stroke="none"{turned}>{}</text>"##,
                                tidy(h / letters.capital()),
                                letters.css_family(),
                                letters.css_adjust(),
                                color,
                                escape(line)
                            )?;
                        }
                    }
                    Shape::Dimension(_) | Shape::Leader { .. } | Shape::Note(_) | Shape::Styled(_) | Shape::Wide(_) => {
                        unreachable!("drawn as lines and text above")
                    }
                    Shape::Curve(_) => {
                        for (pts, closed) in shape.outlines(0.0) {
                            let p = Path { vertices: pts.into_iter().map(|p| (p, 0.0)).collect(), closed };
                            writeln!(w, r#"<path d="{}"/>"#, path(&p))?;
                        }
                    }
                }
            }
        }
        if open != usual {
            writeln!(w, "</g>")?;
        }
        writeln!(w, "</g>")?;
    }
    writeln!(w, "</svg>")?;
    Ok(())
}
