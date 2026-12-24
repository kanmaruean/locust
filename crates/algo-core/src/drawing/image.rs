//! Pictures on drawings: logos and watermarks, read from PNG and JPEG files. A DXF file can't hold
//! a picture, only its path, so the picture's own file goes with it.

mod paint;

use std::borrow::Cow;
use std::sync::Arc;

use glam::DVec2;

use super::clip::Window;
use super::{Block, Drawing, Entity, Path, Shape, bad};
use crate::error::Result;

/// Largest picture file, in bytes.
const MAX_FILE: usize = 32 * 1024 * 1024;
/// Most pixels shown of one picture: A3 at 450 dots to the inch. Bigger ones, such as logos made for
/// posters, are read smaller; a DXF file still has their own size and file.
const MAX_SHOWN: u64 = 40_000_000;
/// Most pixels of a picture that is read smaller.
const MAX_PIXELS: u64 = 400_000_000;
/// Longest side in pixels, the longest a JPEG can have.
const MAX_SIDE: u32 = 65_535;

/// A picture file.
#[derive(Debug, Clone, PartialEq)]
pub struct Image {
    pub name: String,
    /// Where CAD programs look for it: absolute, or relative to where the drawing is saved.
    pub path: String,
    /// The file as it is; empty when only its path is known, as for the pictures of a DXF.
    pub file: Vec<u8>,
    /// Width and height in pixels.
    pub pixels: [u32; 2],
    /// Width and height of what is shown of it here: fewer pixels when the file has very many.
    pub shown: [u32; 2],
    /// The pixels shown, row by row from the top: red, green, blue and opacity.
    pub rgba: Vec<u8>,
}

/// A picture put on a drawing.
#[derive(Debug, Clone, PartialEq)]
pub struct Picture {
    pub image: Arc<Image>,
    /// Its lower left corner.
    pub at: DVec2,
    /// Its bottom edge from there, and its left edge.
    pub across: DVec2,
    pub up: DVec2,
    /// How far it is faded to the paper's colour, from 0 to 100, as CAD programs count it.
    pub fade: u8,
    /// The lower and upper corners of the part shown, when not all of it is: what a viewport on a
    /// sheet lets see, or what a file has cut off.
    pub window: Option<[DVec2; 2]>,
    /// How a file says it looks, where that is not the usual way.
    pub look: Option<PictureLook>,
}

/// How CAD programs change a picture's look, 50 being the usual for the first two.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PictureLook {
    pub brightness: u8,
    pub contrast: u8,
    /// The paper shows where the picture is clear.
    pub clear: bool,
    /// What is behind it shows through. DXF 2000 has no word for that: there it is faded, and drawn
    /// before everything else to cover nothing.
    pub see_through: bool,
}

impl Picture {
    /// Its four corners, counterclockwise from the lower left.
    pub fn corners(&self) -> [DVec2; 4] {
        [self.at, self.at + self.across, self.at + self.across + self.up, self.at + self.up]
    }

    /// The corners of what is shown of it; none when that is nothing.
    pub(crate) fn outline(&self) -> Vec<DVec2> {
        let Some([lo, hi]) = self.window else { return self.corners().to_vec() };
        let whole = Path { vertices: self.corners().map(|p| (p, 0.0)).to_vec(), closed: true };
        Window::new(lo, hi).loops(&[whole]).into_iter().flat_map(|l| l.vertices).map(|v| v.0).collect()
    }

    /// A part of an upright picture, as DXF counts its pixels: from the middle of the upper left one,
    /// y down. None for a picture that is turned.
    pub(crate) fn pixels_of(&self, window: [DVec2; 2]) -> Option<[DVec2; 2]> {
        let upright = self.across.y == 0.0 && self.up.x == 0.0 && self.across.x > 0.0 && self.up.y > 0.0;
        let size = DVec2::new(self.image.pixels[0].into(), self.image.pixels[1].into());
        let one = DVec2::new(self.across.x, self.up.y) / size;
        let [lo, hi] = window.map(|p| (p - self.at) / one);
        upright.then(|| [DVec2::new(lo.x, size.y - hi.y) - 0.5, DVec2::new(hi.x, size.y - lo.y) - 0.5])
    }

    /// The picture with its corners and window moved by `place`, which keeps upright windows upright.
    pub(crate) fn placed(&self, place: impl Fn(DVec2) -> DVec2) -> Self {
        let at = place(self.at);
        let window = self.window.map(|w| {
            let [a, b] = w.map(&place);
            [a.min(b), a.max(b)]
        });
        Self { at, across: place(self.at + self.across) - at, up: place(self.at + self.up) - at, window, ..self.clone() }
    }
}

/// The kinds of picture file both read here and shown by CAD programs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Png,
    Jpeg,
}

impl Kind {
    fn of(file: &[u8]) -> Result<Self> {
        if file.starts_with(b"\x89PNG\r\n\x1a\n") {
            return Ok(Self::Png);
        }
        if file.starts_with(b"\xFF\xD8\xFF") {
            return Ok(Self::Jpeg);
        }
        let head = String::from_utf8_lossy(&file[..file.len().min(400)]).to_ascii_lowercase();
        let found = match file {
            _ if head.contains("<svg") => "an SVG file",
            [b'G', b'I', b'F', ..] => "a GIF file",
            [b'B', b'M', ..] => "a BMP file",
            [b'%', b'P', b'D', b'F', ..] => "a PDF file",
            [b'I', b'I', b'*', 0, ..] | [b'M', b'M', 0, b'*', ..] => "a TIFF file",
            [b'R', b'I', b'F', b'F', _, _, _, _, b'W', b'E', b'B', b'P', ..] => "a WebP file",
            _ => "something else",
        };
        Err(bad(format!("a picture has to be a PNG or JPEG file, and this is {found}; save it as PNG and give that")))
    }

    fn name(self) -> &'static str {
        match self {
            Self::Png => "PNG",
            Self::Jpeg => "JPEG",
        }
    }

    fn endings(self) -> &'static [&'static str] {
        match self {
            Self::Png => &["png"],
            Self::Jpeg => &["jpg", "jpeg"],
        }
    }

    fn mime(self) -> &'static str {
        match self {
            Self::Png => "image/png",
            Self::Jpeg => "image/jpeg",
        }
    }
}

/// Whether a path starts at a disk's root, on Windows or elsewhere.
fn is_absolute(path: &str) -> bool {
    let b = path.as_bytes();
    path.starts_with(['/', '\\']) || (b.len() > 1 && b[0].is_ascii_alphabetic() && b[1] == b':')
}

impl Image {
    /// Read a PNG or JPEG file. `path` is what a DXF file will call it; when empty, a name made
    /// from the file's contents, so that two pictures never get the same one.
    pub fn read(path: &str, file: Vec<u8>) -> Result<Self> {
        if file.len() > MAX_FILE {
            return Err(bad(format!("the picture file is larger than {} MB; make the picture smaller", MAX_FILE >> 20)));
        }
        let kind = Kind::of(&file)?;
        let path = match path.trim() {
            "" => format!("picture-{:08x}.{}", fingerprint(&file), kind.endings()[0]),
            p => checked_path(p, kind)?,
        };
        let name = path.rsplit(['/', '\\']).next().unwrap_or(&path);
        let name = name.rsplit_once('.').map_or(name, |(stem, _)| stem).to_string();
        let Pixels { size, shown, rgba } = match kind {
            Kind::Png => read_png(&file)?,
            Kind::Jpeg => read_jpeg(&file)?,
        };
        Ok(Self { name, path, file, pixels: size, shown, rgba })
    }

    /// A picture file that is not at hand: a drawing can name it, but nothing of it is seen here.
    pub fn missing(path: &str, pixels: [u32; 2]) -> Self {
        let name = path.rsplit(['/', '\\']).next().unwrap_or(path);
        let name = name.rsplit_once('.').map_or(name, |(stem, _)| stem).to_string();
        Self { name, path: path.to_string(), file: Vec::new(), pixels: pixels.map(|p| p.max(1)), shown: [0; 2], rgba: Vec::new() }
    }

    pub fn is_missing(&self) -> bool {
        self.file.is_empty()
    }

    /// Whether any of it lets the paper show through.
    pub fn is_transparent(&self) -> bool {
        self.rgba.iter().skip(3).step_by(4).any(|&a| a < 255)
    }

    /// The folders and file name to write the picture to, from where a drawing is saved; none when
    /// its path is absolute or leads out of that folder.
    pub fn beside_drawing(&self) -> Option<Vec<&str>> {
        let parts: Vec<&str> = self.path.split(['/', '\\']).filter(|p| !p.is_empty() && *p != ".").collect();
        (!is_absolute(&self.path) && !parts.is_empty() && !parts.contains(&"..")).then_some(parts)
    }
}

/// A path as given, checked for what no system takes. It may lead out of the drawing's folder
/// (`..\\..\\logo.jpg`): sets of drawings often share their logos.
fn checked_path(path: &str, kind: Kind) -> Result<String> {
    let drive = if is_absolute(path) { 2 } else { 0 };
    if path.chars().any(char::is_control) || path.chars().skip(drive).any(|c| "<>:\"|?*".contains(c)) {
        return Err(bad(format!("`{path}` can't be a file's path: leave out < > : \" | ? *")));
    }
    let ending = path.rsplit(['/', '\\']).next().unwrap_or("").rsplit_once('.').map(|(_, e)| e.to_ascii_lowercase());
    if !ending.is_some_and(|e| kind.endings().contains(&e.as_str())) {
        return Err(bad(format!("the picture is a {} file, so its path has to end in .{}; got `{path}`", kind.name(), kind.endings()[0])));
    }
    Ok(path.to_string())
}

/// A short number that tells files apart (FNV-1a).
fn fingerprint(file: &[u8]) -> u32 {
    file.iter().fold(0x811c_9dc5, |h: u32, b| (h ^ u32::from(*b)).wrapping_mul(0x0100_0193))
}

/// The size of a picture, and of what is shown of it.
struct Pixels {
    size: [u32; 2],
    shown: [u32; 2],
    rgba: Vec<u8>,
}

/// How many times smaller a picture of `w` x `h` pixels has to be read: 1, 2, 4 or 8.
fn times_smaller(w: u32, h: u32) -> Result<u32> {
    if w == 0 || h == 0 {
        return Err(bad("the picture has no pixels"));
    }
    let all = u64::from(w) * u64::from(h);
    if w > MAX_SIDE || h > MAX_SIDE || all > MAX_PIXELS {
        return Err(bad(format!(
            "the picture is {w} x {h} pixels; at most {} million pixels and {MAX_SIDE} on a side can be used. Make it smaller: 300 pixels to the inch is plenty on paper",
            MAX_PIXELS / 1_000_000
        )));
    }
    if all <= MAX_SHOWN {
        return Ok(1);
    }
    Ok([2, 4].into_iter().find(|k| all / (k * k) <= MAX_SHOWN / 4).unwrap_or(8) as u32)
}

fn read_png(file: &[u8]) -> Result<Pixels> {
    let fail = |e: png::DecodingError| bad(format!("the PNG file can't be read: {e}"));
    let limits = png::Limits { bytes: 8 * MAX_SHOWN as usize };
    let mut decoder = png::Decoder::new_with_limits(file, limits);
    // Palettes, few bits and 16 bits all become 8 bits a channel, transparent colours opacity.
    decoder.set_transformations(png::Transformations::normalize_to_color8());
    let mut reader = decoder.read_info().map_err(fail)?;
    let size = [reader.info().width, reader.info().height];
    let by = times_smaller(size[0], size[1])?;
    let kind = reader.output_color_type().0;
    if by == 1 {
        let mut data = vec![0; reader.output_buffer_size()];
        let frame = reader.next_frame(&mut data).map_err(fail)?;
        data.truncate(frame.buffer_size());
        return whole(size, size, rgba_of(kind, data));
    }
    if reader.info().interlaced {
        return Err(bad(format!("the PNG file is interlaced, and with {} x {} pixels too big for that; save it without interlacing", size[0], size[1])));
    }
    // A few rows at a time, so that the whole never has to fit in memory.
    let (w, by) = (size[0] as usize, by as usize);
    let (mut rgba, mut rows) = (Vec::new(), Vec::new());
    loop {
        let row = reader.next_row().map_err(fail)?;
        if let Some(row) = &row {
            rows.extend(rgba_of(kind, row.data().to_vec()));
        }
        if !rows.is_empty() && (row.is_none() || rows.len() == 4 * w * by) {
            let tall = rows.len() / (4 * w);
            rgba.extend(averaged(&rows, [w, tall], [by, by]).0);
            rows.clear();
        }
        if row.is_none() {
            break;
        }
    }
    whole(size, size.map(|n| n.div_ceil(by as u32)), rgba)
}

/// Pixels of a PNG file with 8 bits a channel, as red, green, blue and opacity.
fn rgba_of(kind: png::ColorType, data: Vec<u8>) -> Vec<u8> {
    match kind {
        png::ColorType::Rgba => data,
        png::ColorType::Rgb => data.as_chunks().0.iter().flat_map(|&[r, g, b]| [r, g, b, 255]).collect(),
        png::ColorType::GrayscaleAlpha => data.as_chunks().0.iter().flat_map(|&[g, a]| [g, g, g, a]).collect(),
        _ => data.iter().flat_map(|&g| [g, g, g, 255]).collect(),
    }
}

fn read_jpeg(file: &[u8]) -> Result<Pixels> {
    use jpeg_decoder::{Decoder, PixelFormat};

    let fail = |e: jpeg_decoder::Error| bad(format!("the JPEG file can't be read: {e}"));
    let mut decoder = Decoder::new(file);
    decoder.set_max_decoding_buffer_size(4 * MAX_SHOWN as usize);
    decoder.read_info().map_err(fail)?;
    let info = decoder.info().ok_or_else(|| bad("the JPEG file doesn't say how big it is"))?;
    let size = [info.width, info.height];
    let by = times_smaller(size[0].into(), size[1].into())? as u16;
    let (w, h) = decoder.scale(size[0].div_ceil(by), size[1].div_ceil(by)).map_err(fail)?;
    let data = decoder.decode().map_err(fail)?;
    let rgba = match info.pixel_format {
        PixelFormat::RGB24 => data.as_chunks().0.iter().flat_map(|&[r, g, b]| [r, g, b, 255]).collect(),
        PixelFormat::L8 => data.iter().flat_map(|&g| [g, g, g, 255]).collect(),
        // Inks of a picture made for print, 255 being all of it.
        PixelFormat::CMYK32 => data
            .as_chunks()
            .0
            .iter()
            .flat_map(|&[c, m, y, k]| {
                let left = |ink: u8| ((255 - u32::from(ink)) * (255 - u32::from(k)) / 255) as u8;
                [left(c), left(m), left(y), 255]
            })
            .collect(),
        PixelFormat::L16 => return Err(bad("the JPEG file has 16 bits a pixel; save it as PNG and give that")),
    };
    whole(size.map(u32::from), [w, h].map(u32::from), rgba)
}

/// Whether a picture's file is a JPEG that other programs show in the same colours when it is put
/// in their file as it is, and then whether it is grey. Not one that is read smaller, nor one in
/// inks or with its colours written in a way that has to be guessed.
pub(crate) fn jpeg_as_it_is(image: &Image) -> Option<bool> {
    let file = &image.file;
    if image.shown != image.pixels || !matches!(Kind::of(file), Ok(Kind::Jpeg)) {
        return None;
    }
    let (mut at, mut usual) = (2, false);
    // Parts of a mark, a length and data, up to the one that says what the pixels are.
    loop {
        while file.get(at) == Some(&0xFF) && file.get(at + 1) == Some(&0xFF) {
            at += 1;
        }
        let &[0xFF, mark, a, b] = file.get(at..at + 4)? else { return None };
        let part = file.get(at + 4..at + 2 + usize::from(u16::from_be_bytes([a, b])))?;
        match mark {
            0xE0 if part.starts_with(b"JFIF\0") => usual = true,
            // Adobe's programs say how the colours are written: 1 is the usual way.
            0xEE if part.starts_with(b"Adobe") => match part.get(11)? {
                1 => usual = true,
                _ => return None,
            },
            0xC0..=0xC2 => {
                return match part {
                    [8, _, _, _, _, 1, ..] => Some(true),
                    [8, _, _, _, _, 3, one, _, _, two, _, _, three, ..] if usual || [*one, *two, *three] == [1, 2, 3] => Some(false),
                    _ => None,
                };
            }
            0xC3..=0xCF if mark != 0xC4 && mark != 0xC8 && mark != 0xCC => return None,
            _ => {}
        }
        at += 2 + usize::from(u16::from_be_bytes([a, b]));
    }
}

fn whole(size: [u32; 2], shown: [u32; 2], rgba: Vec<u8>) -> Result<Pixels> {
    if rgba.len() as u64 != 4 * u64::from(shown[0]) * u64::from(shown[1]) {
        return Err(bad("the picture file ends before the picture does"));
    }
    Ok(Pixels { size, shown, rgba })
}

impl Drawing {
    /// What is on the drawing in the order a DXF has it: pictures first, so that a watermark or a
    /// logo never covers lines and text, then the rest as it comes.
    pub(crate) fn back_to_front(&self) -> impl Iterator<Item = &Entity> {
        let (pictures, rest) = self.pictures_apart();
        pictures.into_iter().chain(rest)
    }

    /// The pictures that go below everything else in a DXF, and that. A picture that came with a
    /// file stays where it is, unless what is behind it shows through, which only this keeps so.
    pub(crate) fn pictures_apart(&self) -> (Vec<&Entity>, Vec<&Entity>) {
        self.entities.iter().partition(|e| matches!(&e.shape, Shape::Image(p) if p.look.is_none_or(|l| l.see_through)))
    }

    /// The same where a picture can let show through what is behind it, as on screen and paper: all
    /// that came with a file stay where they are.
    pub(crate) fn pictures_behind(&self) -> (Vec<&Entity>, Vec<&Entity>) {
        self.entities.iter().partition(|e| matches!(&e.shape, Shape::Image(p) if p.look.is_none()))
    }

    /// The pictures on the drawing, its blocks and its sheets, each file once: a DXF of it holds
    /// only their paths. Fails when two different pictures go by one path.
    pub fn pictures(&self) -> Result<Vec<Arc<Image>>> {
        fn add(d: &Drawing, seen: &mut Vec<*const Block>, out: &mut Vec<Arc<Image>>) -> Result<()> {
            for e in &d.entities {
                match &e.shape {
                    Shape::Image(p) => add_picture(out, &p.image)?,
                    // What an external reference shows is in its own file.
                    Shape::Insert(i) if i.block.link.is_none() && !seen.contains(&Arc::as_ptr(&i.block)) => {
                        seen.push(Arc::as_ptr(&i.block));
                        add(&i.block.drawing, seen, out)?;
                    }
                    _ => {}
                }
            }
            Ok(())
        }
        let (mut seen, mut out) = (Vec::new(), Vec::new());
        add(self, &mut seen, &mut out)?;
        self.layouts.iter().try_for_each(|l| add(&l.sheet, &mut seen, &mut out))?;
        Ok(out)
    }
}

/// The place in `list` of the file a picture shows.
pub(crate) fn picture_file(list: &[Arc<Image>], image: &Arc<Image>) -> Option<usize> {
    // Windows and macOS take paths that differ only in case for one file.
    let plain = |i: &Image| i.path.to_lowercase().replace('\\', "/").trim_start_matches("./").to_string();
    let wanted = plain(image);
    list.iter().position(|i| Arc::ptr_eq(i, image) || plain(i) == wanted)
}

/// Add a picture's file unless it is there already.
fn add_picture(list: &mut Vec<Arc<Image>>, image: &Arc<Image>) -> Result<()> {
    match picture_file(list, image) {
        Some(i) if Arc::ptr_eq(&list[i], image) || list[i].file == image.file || image.is_missing() => {}
        Some(i) if list[i].is_missing() => list[i] = Arc::clone(image),
        Some(_) => {
            return Err(bad(format!("two different pictures both have the path `{}`; give each a `path` of its own", image.path)));
        }
        None => list.push(Arc::clone(image)),
    }
    Ok(())
}

/// A picture made smaller by whole factors.
pub(crate) fn shrunk(image: &Image, by: [usize; 2]) -> (Cow<'_, [u8]>, [usize; 2]) {
    let size = image.shown.map(|n| n as usize);
    if by == [1, 1] {
        return (Cow::Borrowed(&image.rgba), size);
    }
    let (rgba, size) = averaged(&image.rgba, size, by);
    (Cow::Owned(rgba), size)
}

/// Averages of blocks of pixels.
fn averaged(rgba: &[u8], [w, h]: [usize; 2], by: [usize; 2]) -> (Vec<u8>, [usize; 2]) {
    let size = [w.div_ceil(by[0]), h.div_ceil(by[1])];
    let mut out = Vec::with_capacity(4 * size[0] * size[1]);
    for y in 0..size[1] {
        for x in 0..size[0] {
            let (mut sum, mut count) = ([0u64; 4], 0);
            for row in y * by[1]..((y + 1) * by[1]).min(h) {
                let start = 4 * (row * w + x * by[0]);
                let end = 4 * (row * w + ((x + 1) * by[0]).min(w));
                for &[r, g, b, a] in rgba[start..end].as_chunks().0 {
                    let a = u64::from(a);
                    // Clear pixels have no colour to add.
                    for (s, c) in sum.iter_mut().zip([r, g, b]) {
                        *s += u64::from(c) * a;
                    }
                    sum[3] += a;
                    count += 1;
                }
            }
            let part = |s: u64| (s + sum[3] / 2).checked_div(sum[3]).unwrap_or(255) as u8;
            out.extend([part(sum[0]), part(sum[1]), part(sum[2]), ((sum[3] + count / 2) / count.max(1)) as u8]);
        }
    }
    (out, size)
}
