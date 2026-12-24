//! A quick PNG of a drawing, black on white, to look it over without a CAD program.

use std::f64::consts::PI;
use std::io::Write;

use glam::DVec2;

use super::glyphs::outlines;
use super::sheet::PAPER_EDGE;
use super::{Drawing, HATCH_SPACING, Ink, Shape, THINNEST, color::plotted_rgb, hatch_lines, index_rgb};
use crate::error::{CoreError, Result};

/// Coverage of each pixel, darkest line first.
struct Canvas {
    w: usize,
    h: usize,
    rgb: Vec<u8>,
    /// What comes later covers what is there, as in a plot, and white does too. Otherwise the darkest
    /// stays.
    covers: bool,
}

impl Canvas {
    /// A line `width` pixels thick with soft edges (one thinner than a pixel is fainter instead), dashed by `pattern` starting `phase` along.
    fn line(&mut self, a: DVec2, b: DVec2, width: f64, color: [u8; 3], pattern: &[f64], phase: f64) {
        let length = a.distance(b);
        let dir = (b - a).normalize_or_zero();
        if self.covers {
            return self.plotted_line(a, dir, length, width, color, pattern, phase);
        }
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

    /// A line as a plotter draws it, each dash with round ends and each pixel as dark as the exact
    /// share of it that is covered: patterns and symbols on a sheet can be finer than a pixel.
    #[allow(clippy::too_many_arguments)]
    fn plotted_line(&mut self, a: DVec2, dir: DVec2, length: f64, width: f64, color: [u8; 3], pattern: &[f64], phase: f64) {
        let half = 0.5 * width.max(0.35);
        let mut dash = |from: f64, to: f64| {
            // Each end is half round in `n` steps, more of them for wide lines. The corners between
            // the line's edges lie a little further out, so that the end has a half circle's area.
            let n = if half < 1.0 { 3 } else { (PI * half.sqrt()).ceil() as usize + 2 };
            let turn = PI / n as f64;
            let more = (n - 2) as f64;
            let out = ((1.0 + more * PI / turn.sin()).sqrt() - 1.0) / more;
            let ahead = if dir == DVec2::ZERO { DVec2::X } else { dir } * half;
            let corner = |k: usize| {
                let far = if k == 0 || k == n { 1.0 } else { out };
                ahead.rotate(DVec2::from_angle(k as f64 * turn - 0.5 * PI)) * far
            };
            let outline: Vec<DVec2> =
                (0..=n).map(|k| a + dir * to + corner(k)).chain((0..=n).map(|k| a + dir * from - corner(k))).collect();
            self.convex(&outline, color);
        };
        let period: f64 = pattern.iter().map(|x| x.abs()).sum();
        // Dashes too fine to tell apart make a whole line.
        if period < 0.5 {
            return dash(0.0, length);
        }
        let mut at = -phase.rem_euclid(period);
        while at < length {
            for x in pattern {
                let (from, to) = (at.max(0.0), (at + x.abs()).min(length));
                if *x > 0.0 && (from < to || length == 0.0 && at <= 0.0 && at + x > 0.0) {
                    dash(from, to);
                }
                at += x.abs();
            }
            if length == 0.0 {
                break;
            }
        }
    }

    /// What a convex outline goes round, like [`Self::solid`], touching only the pixels it is on.
    fn convex(&mut self, outline: &[DVec2], color: [u8; 3]) {
        let sides = || outline.iter().copied().zip(outline.iter().copied().cycle().skip(1));
        let top = outline.iter().fold(f64::INFINITY, |m, p| m.min(p.y)).floor().max(0.0);
        let bottom = outline.iter().fold(f64::NEG_INFINITY, |m, p| m.max(p.y)).ceil().min(self.h as f64);
        let mut change = Vec::new();
        for y in top as usize..bottom.max(0.0) as usize {
            let row = y as f64;
            let (mut left, mut right) = (f64::INFINITY, f64::NEG_INFINITY);
            for (a, b) in sides().filter(|(a, b)| a.y.min(b.y) < row + 1.0 && a.y.max(b.y) > row) {
                for v in [row.clamp(a.y.min(b.y), a.y.max(b.y)), (row + 1.0).clamp(a.y.min(b.y), a.y.max(b.y))] {
                    let x = if a.y == b.y { a.x } else { a.x + (b.x - a.x) * (v - a.y) / (b.y - a.y) };
                    (left, right) = (left.min(x), right.max(x));
                }
            }
            let (left, right) = (left.floor().max(0.0), right.ceil().min(self.w as f64));
            if left >= right {
                continue;
            }
            change.clear();
            change.resize((right - left) as usize + 2, 0.0);
            let from = DVec2::new(left, 0.0);
            sides().for_each(|(a, b)| cover_row(&mut change, a - from, b - from, y));
            self.shade(left as usize, y, &change, color);
        }
    }

    /// Colour a row of pixels from what [`cover_row`] gave.
    fn shade(&mut self, left: usize, y: usize, change: &[f64], color: [u8; 3]) {
        let mut covered: f64 = 0.0;
        for (x, by) in change[..change.len() - 2].iter().enumerate() {
            covered += by;
            let share = covered.abs().min(1.0);
            if share > 1e-6 {
                self.blend(left + x, y, color, share);
            }
        }
    }

    fn blend(&mut self, x: usize, y: usize, color: [u8; 3], cover: f64) {
        let i = 3 * (y * self.w + x);
        for (dst, &src) in self.rgb[i..i + 3].iter_mut().zip(&color) {
            let under = if self.covers { f64::from(*dst) } else { 255.0 };
            let mixed = (under + (f64::from(src) - under) * cover).round() as u8;
            // Lines that only darken don't add up where they cross.
            *dst = if self.covers { mixed } else { mixed.min(*dst) };
        }
    }

    /// What `loops` go around, each pixel as dark as the exact share of it that is covered. A loop
    /// the other way round inside another leaves a hole, as in letters.
    fn solid(&mut self, loops: &[Vec<DVec2>], color: [u8; 3]) {
        let points = || loops.iter().flatten().copied();
        let lo = points().fold(DVec2::INFINITY, DVec2::min).floor().max(DVec2::ZERO);
        let hi = points().fold(DVec2::NEG_INFINITY, DVec2::max).ceil().min(DVec2::new(self.w as f64, self.h as f64));
        if !(lo.x < hi.x && lo.y < hi.y) {
            return;
        }
        let (w, h) = ((hi.x - lo.x) as usize, (hi.y - lo.y) as usize);
        let mut change = vec![0.0; (w + 2) * h];
        for l in loops {
            for (a, b) in l.iter().zip(l.iter().cycle().skip(1)) {
                let (a, b) = (*a - lo, *b - lo);
                for y in a.y.min(b.y).max(0.0) as usize..(a.y.max(b.y).ceil().max(0.0) as usize).min(h) {
                    cover_row(&mut change[y * (w + 2)..][..w + 2], a, b, y);
                }
            }
        }
        for (y, row) in change.chunks(w + 2).enumerate() {
            self.shade(lo.x as usize, lo.y as usize + y, row, color);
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
}

/// What one side of an outline covers in row `y` of pixels: all that is to its right, counted off
/// again by the side the outline ends at. Kept as the change from one pixel to the next, so that a
/// side only touches the pixels it is on. The row has two places more than it has pixels.
fn cover_row(row: &mut [f64], a: DVec2, b: DVec2, y: usize) {
    let (top, bottom, way) = if a.y < b.y { (a, b, 1.0) } else { (b, a, -1.0) };
    let (from, to) = (top.y.max(y as f64), bottom.y.min(y as f64 + 1.0));
    if from >= to {
        return;
    }
    let slope = (bottom.x - top.x) / (bottom.y - top.y);
    let w = (row.len() - 2) as f64;
    let [p, q] = [from, to].map(|y| (top.x + slope * (y - top.y)).clamp(0.0, w));
    let (left, right) = (p.min(q), p.max(q));
    // The mean room between the side and an upright line to its right, along the row.
    let room = |x: f64| {
        if x >= right {
            x - 0.5 * (left + right)
        } else if x > left {
            0.5 * (x - left).powi(2) / (right - left)
        } else {
            0.0
        }
    };
    let mut before = 0.0;
    let (first, last) = (left as usize, right as usize);
    for (x, pixel) in row[first..=last + 1].iter_mut().enumerate() {
        let x = (first + x) as f64;
        let share = room(x + 1.0) - room(x);
        *pixel += way * (to - from) * (share - before);
        before = share;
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
    // Sheets as they come out of a plotter; other drawings in colours that read well on a screen.
    let plotted = !drawing.layouts.is_empty();
    let sheets = drawing.page.is_some() || plotted;
    let drawing = &*drawing.shown();
    // What sticks out over the edge of a sheet is cut off, as on paper.
    let paper = drawing.page.filter(|_| plotted).map(|(at, size)| (at, at + size));
    let (lo, hi) = paper.or_else(|| drawing.bounds()).ok_or_else(|| CoreError::InvalidParameter("the drawing is empty".into()))?;
    let (w, h) = (f64::from(width), f64::from(height));
    let size = (hi - lo).max(DVec2::splat(1e-9 * (hi - lo).length()));
    // A sheet is all of the picture; a framed one brings its own margin.
    let fill = match drawing.page {
        Some(_) if plotted => 1.0,
        Some(_) => 0.99,
        None => 0.92,
    };
    let zoom = (fill * w / size.x).min(fill * h / size.y);
    let mid = 0.5 * (lo + hi);
    let at = |p: DVec2| DVec2::new(0.5 * w + (p.x - mid.x) * zoom, 0.5 * h - (p.y - mid.y) * zoom);
    let usual = drawing.resolved_scale();
    let tol = 0.1 / zoom;
    // Pixels for a millimetre of a pen's width: as on a sheet about 1000 pixels across, whatever the
    // plot scale. On sheets of paper it is the true width, but not under four pixels, or thick and
    // thin lines would look the same in a small picture.
    let by_picture = w.min(h) / 200.0;
    let pens = if sheets { by_picture.min(4.0).max(usual * zoom) } else { by_picture };
    let mut canvas = Canvas { w: width as usize, h: height as usize, rgb: vec![255; width as usize * height as usize * 3], covers: plotted };
    let flat = drawing.flat();
    let (pictures, rest) = flat.pictures_behind();
    for e in pictures.into_iter().chain(rest) {
        let layer = &flat.layers[e.layer];
        if !layer.plotted || plotted && layer.name == PAPER_EDGE {
            continue;
        }
        let scale = e.scale.unwrap_or(usual);
        let index = if let Ink::Index(c) = e.ink { c } else { layer.color };
        let color = match index {
            i if plotted => plotted_rgb(i),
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
        let thick = f64::from(e.pen.lineweight.unwrap_or(layer.lineweight).max(THINNEST)) / 100.0 * pens;
        let linetype = e.pen.linetype.unwrap_or(layer.linetype);
        let pattern: Vec<f64> = e.pen.dashed(linetype).iter().map(|x| x * scale * zoom).collect();
        let letters = flat.letters_of(e);
        for shape in e.shape.drawn_in(scale, letters).iter() {
            match shape {
                Shape::Solid(p) => canvas.solid(&[p.map(at).to_vec()], color),
                Shape::Text { at: p, height, text, angle, align, valign } => {
                    let turn = DVec2::from_angle(*angle) * height * scale;
                    let tol = 0.05 / (height * scale * zoom);
                    for mut letter in outlines(text, *align, *valign, letters, tol) {
                        letter.iter_mut().flatten().for_each(|q| *q = at(*p + turn.rotate(*q)));
                        canvas.solid(&letter, color);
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
    use crate::drawing::{Align, Layer, Linetype, Path, VAlign};

    /// How dark each pixel of a `w` x `h` picture is, from 0 to 1, with `loops` filled in black.
    fn shares(w: usize, h: usize, loops: &[Vec<DVec2>]) -> Vec<f64> {
        let mut canvas = Canvas { w, h, rgb: vec![255; 3 * w * h], covers: false };
        canvas.solid(loops, [0, 0, 0]);
        canvas.rgb.chunks(3).map(|p| 1.0 - f64::from(p[0]) / 255.0).collect()
    }

    #[test]
    fn pixels_are_as_dark_as_they_are_covered() {
        let p = DVec2::new;
        let close = |got: &[f64], want: &[f64]| got.iter().zip(want).all(|(a, b)| (a - b).abs() < 0.003);
        // Upright and level sides, on the edges of pixels and between them, either way round.
        let square = vec![p(1.0, 0.5), p(2.25, 0.5), p(2.25, 2.0), p(1.0, 2.0)];
        let square = [square];
        let back = [square[0].iter().rev().copied().collect::<Vec<_>>()];
        let want = [0.0, 0.5, 0.125, 0.0, 0.0, 1.0, 0.25, 0.0];
        assert!(close(&shares(4, 2, &square), &want) && close(&shares(4, 2, &back), &want));
        // Going round twice the same way still fills once, and the other way round leaves a hole.
        assert!(shares(4, 2, &[square.clone(), square.clone()].concat())[5] == 1.0);
        assert!(shares(4, 2, &[square, back].concat()).iter().all(|&s| s == 0.0));
        // Slanted sides: half of each pixel on the diagonal, and across three pixels of one row.
        assert!(close(&shares(2, 2, &[vec![p(0.0, 0.0), p(2.0, 2.0), p(0.0, 2.0)]]), &[0.5, 0.0, 1.0, 0.5]));
        let wedge = vec![p(0.0, 0.0), p(3.0, 1.0), p(0.0, 1.0)];
        assert!(close(&shares(3, 1, &[wedge]), &[5.0 / 6.0, 0.5, 1.0 / 6.0]));
        // What sticks out of the picture is cut off.
        let wide = vec![p(-3.0, -2.0), p(9.0, -2.0), p(9.0, 1.5), p(-3.0, 1.5)];
        assert!(close(&shares(3, 2, &[wide]), &[1.0, 1.0, 1.0, 0.5, 0.5, 0.5]));
        assert!(shares(3, 2, &[vec![p(-3.0, 0.0), p(-1.0, 0.0), p(-1.0, 2.0)]]).iter().all(|&s| s == 0.0));
    }

    /// How dark each pixel of a drawing's picture is, from 0 to 1.
    fn ink(d: &Drawing, w: u32, h: u32) -> Vec<f64> {
        let mut file = Vec::new();
        render_drawing_png(d, w, h, &mut file).unwrap();
        let mut reader = png::Decoder::new(std::io::Cursor::new(file)).read_info().unwrap();
        let mut rgb = vec![0; reader.output_buffer_size()];
        reader.next_frame(&mut rgb).unwrap();
        rgb.chunks(3).map(|p| 1.0 - f64::from(p[0]) / 255.0).collect()
    }

    #[test]
    fn lines_of_a_sheet_are_as_wide_as_on_paper() {
        let weights = [0, 5, 13, 25, 100];
        let sheet = |size: DVec2| {
            let mut d = Drawing { plot_scale: 1.0, page: Some((DVec2::ZERO, size)), ..Drawing::default() };
            let corners = [DVec2::ZERO, DVec2::X * size, size, DVec2::Y * size].map(|p| (p, 0.0)).to_vec();
            let edge = d.layer(Layer::new("EDGE", 7, Linetype::Continuous, 0));
            d.push(edge, Shape::Path(Path { vertices: corners, closed: true }));
            for (i, weight) in weights.into_iter().enumerate() {
                let layer = d.layer(Layer::new(format!("{weight}"), 7, Linetype::Continuous, weight));
                let y = size.y * (i as f64 + 1.03) / 6.0;
                d.push(layer, Shape::Line(DVec2::new(0.2 * size.x, y), DVec2::new(0.8 * size.x, y)));
            }
            d
        };
        // The ink on an upright line through the picture, near each of the lines.
        let widths = |size: DVec2, w: usize, h: usize| {
            let ink = ink(&sheet(size), w as u32, h as u32);
            let zoom = 0.99 * w as f64 / size.x;
            weights.map(|weight| {
                let i = weights.iter().position(|x| *x == weight).unwrap() as f64;
                let y = 0.5 * h as f64 + (0.5 - (i + 1.03) / 6.0) * size.y * zoom;
                (y as usize - 12..y as usize + 12).map(|y| ink[y * w + w / 2]).sum::<f64>()
            })
        };
        // 420 mm in 3640 pixels: a line of 0.05 mm is less than half a pixel, and so much fainter.
        let a3 = widths(DVec2::new(420.0, 297.0), 3640, 2574);
        for (got, mm) in a3.into_iter().zip([0.05, 0.05, 0.13, 0.25, 1.0]) {
            assert!((got - mm * 0.99 * 3640.0 / 420.0).abs() < 0.02, "{mm} mm: {got} pixels");
        }
        // A quick look: thin lines can still be seen, and thick ones are thicker.
        let small = widths(DVec2::new(420.0, 297.0), 800, 566);
        assert!(small[1] > 0.3 && small[1] < small[2] && small[3] < small[4], "{small:?}");
    }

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
            let ink = ink(&d, 100, 100);
            // Down through the right half of the letter: three dark bars with lighter gaps.
            let dark: Vec<f64> = (40..65).map(|y| ink[y * 100 + 46]).collect();
            let bars = dark.windows(3).filter(|w| w[1] > 0.3 && w[1] > w[0] && w[1] >= w[2]).count();
            assert_eq!(bars, 3, "{at}: {dark:?}");
        }
    }

    /// However short they are, strokes on a sheet are as dark as their area, dash by dash.
    #[test]
    fn strokes_of_a_sheet_count_for_their_area() {
        let dark = |length: f64, width: f64, pattern: &[f64]| {
            let mut c = Canvas { w: 40, h: 40, rgb: vec![255; 4800], covers: true };
            let a = DVec2::new(8.3, 20.6);
            c.line(a, a + DVec2::from_angle(0.4) * length, width, [0; 3], pattern, 1.0);
            c.rgb.iter().step_by(3).map(|v| 1.0 - f64::from(*v) / 255.0).sum::<f64>()
        };
        let area = |length: f64, width: f64| width * (length + 0.25 * PI * width);
        for (length, width) in [(0.0, 0.43), (0.1, 0.43), (3.0, 0.43), (15.0, 0.43), (0.2, 0.9), (12.0, 2.2), (9.0, 5.0)] {
            let (got, want) = (dark(length, width, &[]), area(length, width));
            assert!((got - want).abs() < 0.03 + 0.01 * want, "{length} x {width}: {got} for {want}");
        }
        // From 1 on in a pattern of 4 and 2: dashes of 3, 4 and 4 in 15.
        let got = dark(15.0, 0.5, &[4.0, -2.0]);
        assert!((got - area(3.0, 0.5) - 2.0 * area(4.0, 0.5)).abs() < 0.05, "{got}");
    }
}
