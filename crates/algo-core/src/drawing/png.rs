//! A quick PNG of a drawing, black on white, to look it over without a CAD program.

use std::io::Write;

use glam::DVec2;

use super::text::{lay_lines, strokes};
use super::{Align, Drawing, HATCH_SPACING, Ink, Shape, hatch_lines, index_rgb};
use crate::error::{CoreError, Result};
use crate::render::glyph_5x7;

/// Coverage of each pixel, darkest line first.
struct Canvas {
    w: usize,
    h: usize,
    rgb: Vec<u8>,
}

impl Canvas {
    /// A line `width` pixels thick with soft edges, dashed by `pattern` starting `phase` along.
    fn line(&mut self, a: DVec2, b: DVec2, width: f64, color: [u8; 3], pattern: &[f64], phase: f64) {
        let length = a.distance(b);
        let dir = (b - a).normalize_or_zero();
        let half = 0.5 * width.max(1.0);
        let strength = width.clamp(0.35, 1.0);
        let period: f64 = pattern.iter().map(|x| x.abs()).sum();
        let drawn = |s: f64| {
            if period <= 0.0 {
                return true;
            }
            let mut at = (s + phase).rem_euclid(period);
            for x in pattern {
                if at < x.abs() {
                    return *x > 0.0;
                }
                at -= x.abs();
            }
            true
        };
        let pad = half + 1.0;
        let across_x = (b.x - a.x).abs() >= (b.y - a.y).abs();
        let (lo, hi) = if across_x { (a.x.min(b.x), a.x.max(b.x)) } else { (a.y.min(b.y), a.y.max(b.y)) };
        let limit = if across_x { self.w } else { self.h };
        let other = if across_x { self.h } else { self.w };
        let first = (lo - pad).floor().max(0.0) as usize;
        let last = ((hi + pad).ceil().max(0.0) as usize).min(limit);
        // How far off the line's axis a pixel can be and still be touched.
        let slant = pad * 1.5;
        for u in first..last {
            let along = u as f64 + 0.5;
            let (p, q) = if across_x { (a.x, a.y) } else { (a.y, a.x) };
            let (r, s) = if across_x { (b.x, b.y) } else { (b.y, b.x) };
            let mid = if (r - p).abs() < 1e-9 { q } else { q + (s - q) * ((along - p) / (r - p)).clamp(0.0, 1.0) };
            let from = (mid - slant).floor().max(0.0) as usize;
            let to = ((mid + slant).ceil().max(0.0) as usize).min(other);
            for v in from..to {
                let (x, y) = if across_x { (u, v) } else { (v, u) };
                let c = DVec2::new(x as f64 + 0.5, y as f64 + 0.5);
                let t = (c - a).dot(dir).clamp(0.0, length);
                let cover = (half + 0.5 - c.distance(a + dir * t)).clamp(0.0, 1.0) * strength;
                if cover > 0.0 && drawn(t) {
                    self.blend(x, y, color, cover);
                }
            }
        }
    }

    fn blend(&mut self, x: usize, y: usize, color: [u8; 3], cover: f64) {
        let i = 3 * (y * self.w + x);
        for (dst, &src) in self.rgb[i..i + 3].iter_mut().zip(&color) {
            let mixed = 255.0 + (f64::from(src) - 255.0) * cover;
            // Lines darken; crossing lines don't add up.
            *dst = (*dst).min(mixed.round() as u8);
        }
    }

    /// A filled triangle.
    fn solid(&mut self, p: [DVec2; 3], color: [u8; 3]) {
        let around = (p[1] - p[0]).perp_dot(p[2] - p[0]);
        if around.abs() < 1e-12 {
            return;
        }
        let lo = p[0].min(p[1]).min(p[2]).floor().max(DVec2::ZERO);
        let hi = p[0].max(p[1]).max(p[2]).ceil().min(DVec2::new(self.w as f64, self.h as f64));
        for y in lo.y as usize..hi.y.max(0.0) as usize {
            for x in lo.x as usize..hi.x.max(0.0) as usize {
                // Covered by a quarter for each of four points of the pixel inside.
                let inside = [(0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75)].into_iter().filter(|&(u, v)| {
                    let c = DVec2::new(x as f64 + u, y as f64 + v);
                    (0..3).all(|k| (p[(k + 1) % 3] - p[k]).perp_dot(c - p[k]) * around >= 0.0)
                });
                let cover = inside.count() as f64 / 4.0;
                if cover > 0.0 {
                    self.blend(x, y, color, cover);
                }
            }
        }
    }

    /// The region inside an odd number of `loops`, sampled at four points of each pixel.
    fn region(&mut self, loops: &[Vec<DVec2>], color: [u8; 3]) {
        let ys = || loops.iter().flatten().map(|p| p.y);
        let lo = ys().fold(f64::INFINITY, f64::min).floor().max(0.0) as usize;
        let hi = (ys().fold(f64::NEG_INFINITY, f64::max).ceil().max(0.0) as usize).min(self.h);
        let mut cover = vec![0u8; self.w];
        for y in lo..hi {
            cover.fill(0);
            for part in [0.25, 0.75] {
                let v = y as f64 + part;
                let mut xs: Vec<f64> = Vec::new();
                for l in loops {
                    for (i, a) in l.iter().enumerate() {
                        let b = l[(i + 1) % l.len()];
                        if (a.y <= v) != (b.y <= v) {
                            xs.push(a.x + (b.x - a.x) * (v - a.y) / (b.y - a.y));
                        }
                    }
                }
                xs.sort_by(f64::total_cmp);
                for &[from, to] in xs.as_chunks().0 {
                    // The two points of a pixel lie a quarter in from its sides.
                    let half = |x: f64| ((2.0 * x - 0.5).ceil().max(0.0) as usize).min(2 * self.w);
                    for k in half(from)..half(to) {
                        cover[k / 2] += 1;
                    }
                }
            }
            for (x, &c) in cover.iter().enumerate().filter(|(_, c)| **c > 0) {
                self.blend(x, y, color, f64::from(c) / 4.0);
            }
        }
    }

    /// Upright text as sharp pixels, its middle, left or right end at `top.x`.
    fn text(&mut self, top: DVec2, height: f64, text: &str, align: Align, color: [u8; 3]) {
        let px = height / 7.0;
        let width = px * (6.0 * text.chars().count() as f64 - 1.0);
        let before = match align {
            Align::Left => 0.0,
            Align::Center => 0.5 * width,
            Align::Right => width,
        };
        for (k, ch) in text.chars().enumerate() {
            let left = top.x - before + 6.0 * px * k as f64;
            for (row, bits) in glyph_5x7(ch.to_ascii_uppercase()).into_iter().enumerate() {
                for col in (0..5).filter(|c| bits >> (4 - c) & 1 == 1) {
                    let lo = DVec2::new(left + px * col as f64, top.y + px * row as f64);
                    let hi = lo + DVec2::splat(px);
                    let range = |a: f64, b: f64, n: usize| {
                        (a.round().max(0.0) as usize).min(n)..(b.round().max(0.0) as usize).min(n)
                    };
                    for y in range(lo.y, hi.y, self.h) {
                        for x in range(lo.x, hi.x, self.w) {
                            self.blend(x, y, color, 1.0);
                        }
                    }
                }
            }
        }
    }
}

/// Draw `drawing` into a PNG of the given size in pixels: its sheets, when it has any.
pub fn render_drawing_png<W: Write>(drawing: &Drawing, width: u32, height: u32, writer: &mut W) -> Result<()> {
    if !(32..=4096).contains(&width) || !(32..=4096).contains(&height) {
        return Err(CoreError::InvalidParameter(format!(
            "render dimensions must be between 32 and 4096, got {width}x{height}"
        )));
    }
    drawing.check()?;
    let drawing = &*drawing.shown();
    let (lo, hi) = drawing.bounds().ok_or_else(|| CoreError::InvalidParameter("the drawing is empty".into()))?;
    let (w, h) = (f64::from(width), f64::from(height));
    let size = (hi - lo).max(DVec2::splat(1e-9 * (hi - lo).length()));
    // A framed sheet brings its own margin.
    let fill = if drawing.page.is_some() { 0.99 } else { 0.92 };
    let zoom = (fill * w / size.x).min(fill * h / size.y);
    let mid = 0.5 * (lo + hi);
    let at = |p: DVec2| DVec2::new(0.5 * w + (p.x - mid.x) * zoom, 0.5 * h - (p.y - mid.y) * zoom);
    let usual = drawing.resolved_scale();
    let tol = 0.1 / zoom;
    let mut canvas = Canvas { w: width as usize, h: height as usize, rgb: vec![255; width as usize * height as usize * 3] };
    let flat = drawing.flat();
    for e in flat.back_to_front() {
        let layer = &flat.layers[e.layer];
        if !layer.plotted {
            continue;
        }
        let scale = e.scale.unwrap_or(usual);
        let index = if let Ink::Index(c) = e.ink { c } else { layer.color };
        let color = match index {
            1 => [220, 0, 0],
            2 => [190, 150, 0],
            3 => [0, 140, 0],
            4 => [0, 140, 150],
            5 => [0, 0, 220],
            6 => [180, 0, 180],
            7 => [0, 0, 0],
            0 | 8 | 9 | 255 => [120, 120, 120],
            i => index_rgb(i),
        };
        // Widths as on a sheet about 1000 pixels across, whatever the plot scale.
        let letters = layer.letters;
        let thick = f64::from(e.pen.lineweight.unwrap_or(layer.lineweight)) / 25.0 * w.min(h) / 800.0;
        let longer = scale * zoom * e.pen.dashes.unwrap_or(1.0);
        let pattern: Vec<f64> = e.pen.linetype.unwrap_or(layer.linetype).pattern().iter().map(|x| x * longer).collect();
        for shape in e.shape.drawn(scale).iter() {
            match shape {
                Shape::Solid(p) => canvas.solid(p.map(at), color),
                Shape::Text { at: p, height, text, angle, align, valign } => {
                    let h = height * scale;
                    let thai = text.chars().any(|c| ('\u{0E01}'..='\u{0E5B}').contains(&c));
                    // Letters of 7 pixels and more show every dot of the pixel font; smaller ones
                    // would lose some. It has no Thai.
                    if *angle == 0.0 && (7.0..10.0).contains(&(h * zoom)) && letters.width == 1.0 && !thai {
                        for (start, line) in lay_lines(text, *align, *valign) {
                            canvas.text(at(*p + DVec2::new(0.0, start.y + 1.0) * h), h * zoom, line, *align, color);
                        }
                    } else {
                        let turn = DVec2::from_angle(*angle) * h;
                        // Thai has rings and marks that a thick pen would fill.
                        let pen = match (thai, letters.bold) {
                            (false, false) => 0.12,
                            (false, true) => 0.18,
                            (true, false) => 0.085,
                            (true, true) => 0.11,
                        };
                        let thick = (pen * h * zoom).max(1.0);
                        let wide = DVec2::new(letters.stretch(), 1.0);
                        for (a, b) in strokes(text, *align, *valign) {
                            canvas.line(at(*p + turn.rotate(a * wide)), at(*p + turn.rotate(b * wide)), thick, color, &[], 0.0);
                        }
                    }
                }
                Shape::Dimension(_) | Shape::Leader { .. } | Shape::Note(_) | Shape::Styled(_) | Shape::Wide(_) => {
                    unreachable!("drawn as lines and text above")
                }
                Shape::Image(p) => p.paint(&mut canvas.rgb, [canvas.w, canvas.h], at),
                Shape::Hatch(loops) => {
                    let spacing = (HATCH_SPACING * scale).max(4.0 / zoom);
                    for (a, b) in hatch_lines(loops, spacing, tol) {
                        canvas.line(at(a), at(b), thick, color, &[], 0.0);
                    }
                }
                Shape::Fill(f) if f.is_solid() => {
                    let loops: Vec<Vec<DVec2>> =
                        f.loops.iter().map(|l| l.flatten(tol).into_iter().map(at).collect()).collect();
                    canvas.region(&loops, color);
                }
                Shape::Fill(f) => {
                    for (a, b) in f.pattern(tol) {
                        canvas.line(at(a), at(b), thick, color, &[], 0.0);
                    }
                }
                shape => {
                    for (mut pts, closed) in shape.outlines(tol) {
                        if closed {
                            pts.push(pts[0]);
                        }
                        let mut phase = 0.0;
                        for pair in pts.windows(2) {
                            let (a, b) = (at(pair[0]), at(pair[1]));
                            canvas.line(a, b, thick, color, &pattern, phase);
                            phase += a.distance(b);
                        }
                    }
                }
            }
        }
    }
    let fail = |e: png::EncodingError| CoreError::Io(std::io::Error::other(e));
    let mut encoder = png::Encoder::new(writer, width, height);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    encoder.write_header().map_err(fail)?.write_image_data(&canvas.rgb).map_err(fail)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::{Layer, Linetype, VAlign};

    /// The letters of a sheet's notes come out about 6 pixels high, where a pixel font would lose
    /// a bar of the E in some places.
    #[test]
    fn small_letters_keep_all_their_strokes() {
        for step in 0..10 {
            let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
            let layer = d.layer(Layer::new("0", 7, Linetype::Continuous, 1));
            // Two hairlines hold the drawing at one unit a pixel.
            for x in [0.0, 92.0] {
                d.push(layer, Shape::Line(DVec2::new(x, 0.0), DVec2::new(x, 92.0)));
            }
            let at = DVec2::new(40.0, 40.0 + 0.1 * f64::from(step));
            let text = "E".to_string();
            d.push(layer, Shape::Text { at, height: 6.0, text, angle: 0.0, align: Align::Left, valign: VAlign::Base });
            let mut file = Vec::new();
            render_drawing_png(&d, 100, 100, &mut file).unwrap();
            let mut reader = png::Decoder::new(std::io::Cursor::new(file)).read_info().unwrap();
            let mut rgb = vec![0; reader.output_buffer_size()];
            reader.next_frame(&mut rgb).unwrap();
            // Down through the right half of the letter: three dark bars with lighter gaps.
            let dark: Vec<bool> = (40..65).map(|y| rgb[3 * (y * 100 + 46)] < 170).collect();
            let bars = dark.windows(2).filter(|w| w[1] && !w[0]).count();
            assert_eq!(bars, 3, "{at}: {dark:?}");
        }
    }
}
