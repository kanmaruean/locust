//! The pictures of a PDF, each there once however often it is placed: photos as the JPEG file they
//! came as, others pixel by pixel, packed without loss.

use std::io::Write;
use std::sync::Arc;

use super::super::image::{Image, Picture, jpeg_as_it_is, shrunk};
use super::file::File;
use crate::error::{CoreError, Result};

/// Most pixels to a millimetre of paper: 600 to the inch, finer than pictures are printed.
const FINEST: f64 = 600.0 / 25.4;

struct Used {
    image: Arc<Image>,
    /// Pixels to a millimetre where it is biggest, across and down.
    fine: [f64; 2],
    object: Option<usize>,
}

#[derive(Default)]
pub(super) struct Pictures(Vec<Used>);

impl Pictures {
    /// The number of a picture that is `size` millimetres wide and high somewhere.
    pub fn uses(&mut self, picture: &Picture, size: [f64; 2]) -> usize {
        let image = &picture.image;
        let fine = [0, 1].map(|k| f64::from(image.shown[k]) / size[k].max(1e-9));
        let same = |u: &Used| Arc::ptr_eq(&u.image, image) || u.image.file == image.file;
        if let Some(k) = self.0.iter().position(same) {
            self.0[k].fine = [0, 1].map(|n| self.0[k].fine[n].min(fine[n]));
            return k;
        }
        self.0.push(Used { image: Arc::clone(image), fine, object: None });
        self.0.len() - 1
    }

    /// The number its object has in the file.
    pub fn object<W: Write>(&mut self, k: usize, file: &mut File<W>) -> usize {
        *self.0[k].object.get_or_insert_with(|| file.reserve())
    }

    pub fn write<W: Write>(&self, file: &mut File<W>) -> Result<()> {
        self.0.iter().filter_map(|u| Some((u, u.object?))).try_for_each(|(u, object)| u.write(object, file))
    }
}

impl Used {
    fn write<W: Write>(&self, object: usize, file: &mut File<W>) -> Result<()> {
        let about = |[w, h]: [usize; 2], space: &str| {
            format!("/Type/XObject/Subtype/Image/Width {w}/Height {h}/ColorSpace/{space}/BitsPerComponent 8/Interpolate true")
        };
        if let Some(grey) = jpeg_as_it_is(&self.image) {
            let space = if grey { "DeviceGray" } else { "DeviceRGB" };
            let about = about(self.image.pixels.map(|n| n as usize), space);
            return file.data(object, &format!("{about}/Filter/DCTDecode"), &self.image.file);
        }
        let by = self.fine.map(|f| (f / FINEST).floor().max(1.0) as usize);
        let (rgba, size) = shrunk(&self.image, by);
        let pixels = rgba.as_chunks::<4>().0;
        let clear = if pixels.iter().any(|p| p[3] < 255) {
            let mask = file.reserve();
            let shares: Vec<u8> = pixels.iter().map(|p| p[3]).collect();
            let (packed, how) = packed(&shares, size, png::ColorType::Grayscale)?;
            file.data(mask, &format!("{}{how}", about(size, "DeviceGray")), &packed)?;
            format!("/SMask {mask} 0 R")
        } else {
            String::new()
        };
        let grey = pixels.iter().all(|&[r, g, b, _]| r == g && g == b);
        let (kind, space) = if grey { (png::ColorType::Grayscale, "DeviceGray") } else { (png::ColorType::Rgb, "DeviceRGB") };
        let colours: Vec<u8> = pixels.iter().flat_map(|p| &p[..if grey { 1 } else { 3 }]).copied().collect();
        let (packed, how) = packed(&colours, size, kind)?;
        file.data(object, &format!("{}{how}{clear}", about(size, space)), &packed)
    }
}

/// Pixels packed as in a PNG file, which PDF reads too, and what to say about that.
fn packed(data: &[u8], [w, h]: [usize; 2], kind: png::ColorType) -> Result<(Vec<u8>, String)> {
    let fail = |e: png::EncodingError| CoreError::Io(std::io::Error::other(e));
    let mut file = Vec::new();
    let mut encoder = png::Encoder::new(&mut file, w as u32, h as u32);
    encoder.set_color(kind);
    encoder.set_depth(png::BitDepth::Eight);
    encoder.set_adaptive_filter(png::AdaptiveFilterType::Adaptive);
    encoder.write_header().map_err(fail)?.write_image_data(data).map_err(fail)?;
    // After 8 bytes come parts of a length, a name, data and a check sum.
    let (mut out, mut rest) = (Vec::new(), &file[8..]);
    while let Some((size, name)) = rest.first_chunk::<4>().zip(rest.get(4..8)) {
        let end = 8 + u32::from_be_bytes(*size) as usize;
        if name == b"IDAT" {
            out.extend_from_slice(&rest[8..end]);
        }
        rest = &rest[end + 4..];
    }
    let colours = kind.samples();
    Ok((out, format!("/Filter/FlateDecode/DecodeParms<</Predictor 15/Colors {colours}/Columns {w}>>")))
}
