//! Showing pictures: in place, turned and faded, in SVG and in the PNG of a drawing.

use std::borrow::Cow;

use base64::Engine;
use glam::{DMat2, DVec2};

use super::{Image, Kind, Picture, fingerprint, shrunk};
use crate::drawing::tidy;

impl Image {
    /// A name for the picture inside an SVG file, the same for the same picture.
    pub(crate) fn svg_name(&self) -> String {
        format!("picture-{:08x}", fingerprint(&self.file))
    }

    /// The picture as an SVG element with the file in it, one unit a pixel, to be placed by
    /// [`Picture::svg`].
    pub(crate) fn svg(&self) -> String {
        let [w, h] = self.pixels;
        // Browsers show nothing of a picture with too many pixels: then what is shown here goes in.
        let (mime, file) = match self.shown == self.pixels {
            true => (Kind::of(&self.file).map_or("image/png", Kind::mime), Cow::Borrowed(&self.file)),
            false => ("image/png", Cow::Owned(self.shown_as_png())),
        };
        let data = base64::engine::general_purpose::STANDARD.encode(&*file);
        format!(
            r#"<image id="{}" width="{w}" height="{h}" preserveAspectRatio="none" href="data:{mime};base64,{data}"/>"#,
            self.svg_name()
        )
    }
}

impl Image {
    fn shown_as_png(&self) -> Vec<u8> {
        let mut out = Vec::new();
        let mut encoder = png::Encoder::new(&mut out, self.shown[0], self.shown[1]);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        // Writing to memory with as many pixels as it says can't fail.
        if let Ok(mut writer) = encoder.write_header() {
            let _ = writer.write_image_data(&self.rgba);
        }
        out
    }
}

impl Picture {
    /// How much of its colour is left on the paper, from 0 to 1.
    fn strength(&self) -> f64 {
        1.0 - f64::from(self.fade.min(100)) / 100.0
    }

    /// The picture's place as an SVG element: a use of [`Image::svg`]. `place` takes a point of the
    /// drawing to the page, whose y runs down.
    pub(crate) fn svg(&self, place: impl Fn(DVec2) -> DVec2) -> String {
        let [w, h] = self.image.pixels;
        let top = place(self.at + self.up);
        // From pixels, counted from the picture's top left corner, to the page.
        let across = (place(self.at + self.up + self.across) - top) / f64::from(w);
        let down = (place(self.at) - top) / f64::from(h);
        let matrix = [across.x, across.y, down.x, down.y, top.x, top.y].map(|x| format!("{x}")).join(" ");
        let faded = if self.fade == 0 { String::new() } else { format!(r#" opacity="{}""#, tidy(self.strength())) };
        let shown = format!(r##"<use href="#{}" transform="matrix({matrix})"{faded}/>"##, self.image.svg_name());
        let Some(window) = self.window else { return shown };
        // A page inside the page, which cuts off what is outside it.
        let [a, b] = window.map(place);
        let (at, size) = (a.min(b), (b - a).abs());
        let [x, y, w, h] = [at.x, at.y, size.x, size.y].map(tidy);
        format!(r#"<svg x="{x}" y="{y}" width="{w}" height="{h}" viewBox="{x} {y} {w} {h}">{shown}</svg>"#)
    }

    /// Paint the picture over an image of `size` pixels, three bytes each. `place` takes a point of
    /// the drawing to pixels, y down. Each pixel gets the average of the part of the picture it
    /// covers, so small pictures stay readable.
    pub(crate) fn paint(&self, rgb: &mut [u8], size: [usize; 2], place: impl Fn(DVec2) -> DVec2) {
        if self.image.is_missing() {
            return;
        }
        let corners = self.corners().map(&place);
        let top = corners[3];
        let sides = DMat2::from_cols(corners[2] - top, corners[0] - top);
        if sides.determinant().abs() < 1e-9 {
            return;
        }
        let back = sides.inverse();
        let pixels = self.image.shown.map(f64::from);
        // Whole factors first, then points between pixels.
        let by = [0, 1].map(|k| (pixels[k] / sides.col(k).length().max(1e-9)).floor().clamp(1.0, pixels[k]) as usize);
        let (rgba, [w, h]) = shrunk(&self.image, by);
        let texel = |x: isize, y: isize| {
            let i = 4 * (y.clamp(0, h as isize - 1) as usize * w + x.clamp(0, w as isize - 1) as usize);
            let a = f64::from(rgba[i + 3]) / 255.0;
            [f64::from(rgba[i]) * a, f64::from(rgba[i + 1]) * a, f64::from(rgba[i + 2]) * a, a]
        };
        let lo = corners.into_iter().fold(DVec2::INFINITY, DVec2::min).floor().max(DVec2::ZERO);
        let hi = corners.into_iter().fold(DVec2::NEG_INFINITY, DVec2::max).ceil();
        let hi = hi.min(DVec2::new(size[0] as f64, size[1] as f64)).max(DVec2::ZERO);
        let (lo, hi) = self.window.map_or((lo, hi), |w| {
            let [a, b] = w.map(&place);
            (lo.max(a.min(b).round()), hi.min(a.max(b).round()))
        });
        for y in lo.y as usize..hi.y as usize {
            for x in lo.x as usize..hi.x as usize {
                let mut sum = [0.0; 4];
                for (u, v) in [(0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75)] {
                    let on = back * (DVec2::new(x as f64 + u, y as f64 + v) - top);
                    if !(0.0..1.0).contains(&on.x) || !(0.0..1.0).contains(&on.y) {
                        continue;
                    }
                    let px = on.x * pixels[0] / by[0] as f64 - 0.5;
                    let py = on.y * pixels[1] / by[1] as f64 - 0.5;
                    let (fx, fy) = (px - px.floor(), py - py.floor());
                    for (dx, dy, part) in
                        [(0, 0, (1.0 - fx) * (1.0 - fy)), (1, 0, fx * (1.0 - fy)), (0, 1, (1.0 - fx) * fy), (1, 1, fx * fy)]
                    {
                        let t = texel(px.floor() as isize + dx, py.floor() as isize + dy);
                        sum.iter_mut().zip(t).for_each(|(s, t)| *s += 0.25 * part * t);
                    }
                }
                let i = 3 * (y * size[0] + x);
                let strength = self.strength();
                for (dst, c) in rgb[i..i + 3].iter_mut().zip(sum) {
                    *dst = (f64::from(*dst) * (1.0 - sum[3] * strength) + c * strength).round().clamp(0.0, 255.0) as u8;
                }
            }
        }
    }
}
