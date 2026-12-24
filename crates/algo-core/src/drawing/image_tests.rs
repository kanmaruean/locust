use std::sync::Arc;

use base64::Engine;
use glam::DVec2;

use super::*;

fn at(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

fn encoded(color: ::png::ColorType, depth: ::png::BitDepth, size: [u32; 2], data: &[u8], set: impl Fn(&mut ::png::Encoder<&mut Vec<u8>>)) -> Vec<u8> {
    let mut file = Vec::new();
    let mut encoder = ::png::Encoder::new(&mut file, size[0], size[1]);
    encoder.set_color(color);
    encoder.set_depth(depth);
    set(&mut encoder);
    encoder.write_header().unwrap().write_image_data(data).unwrap();
    file
}

const RED: [u8; 4] = [255, 0, 0, 255];
const BLUE: [u8; 4] = [0, 0, 255, 255];
const CLEAR: [u8; 4] = [0, 0, 0, 0];

/// Four pixels: red and blue over clear and blue.
fn four(path: &str) -> Arc<Image> {
    let data = [RED, BLUE, CLEAR, BLUE].concat();
    Arc::new(Image::read(path, encoded(::png::ColorType::Rgba, ::png::BitDepth::Eight, [2, 2], &data, |_| {})).unwrap())
}

/// The picture lying on its side, 20 mm wide, its lower left corner at 10, 5 before that.
fn placed(image: &Arc<Image>, fade: u8) -> Drawing {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let layer = d.layer(Layer::new("LOGO", 7, Linetype::Continuous, 25));
    // Lines drawn before the picture and after it both show over it.
    d.push(layer, Shape::Line(at(-10.0, 15.0), at(50.0, 15.0)));
    let picture = Picture { image: Arc::clone(image), at: at(30.0, 5.0), across: at(0.0, 20.0), up: at(-20.0, 0.0), fade, window: None, look: None };
    d.push(layer, Shape::Image(picture));
    d
}

fn dxf(d: &Drawing) -> String {
    let mut out = Vec::new();
    write_dxf(d, &mut out).unwrap();
    String::from_utf8(out).unwrap()
}

fn svg(d: &Drawing) -> String {
    let mut out = Vec::new();
    write_svg(d, &mut out).unwrap();
    String::from_utf8(out).unwrap()
}

/// The records of a file by kind, as group code and value pairs.
fn records<'a>(text: &'a str, kind: &str) -> Vec<Vec<(i32, &'a str)>> {
    let lines: Vec<&str> = text.lines().collect();
    let pairs: Vec<(i32, &str)> = lines.as_chunks::<2>().0.iter().map(|p| (p[0].trim().parse().unwrap(), p[1].trim())).collect();
    let starts: Vec<usize> = (0..pairs.len()).filter(|&i| pairs[i].0 == 0).chain([pairs.len()]).collect();
    starts.windows(2).map(|w| pairs[w[0]..w[1]].to_vec()).filter(|r| r[0].1 == kind).collect()
}

/// What the entities section holds, in order: kind and layer.
fn drawn(text: &str) -> Vec<(&str, &str)> {
    let lines: Vec<&str> = text.lines().map(str::trim).collect();
    let start = lines.iter().position(|l| *l == "ENTITIES").unwrap() + 1;
    let pairs = lines[start..].as_chunks::<2>().0.iter().take_while(|p| p[1] != "ENDSEC");
    let mut out = Vec::new();
    for p in pairs {
        match (p[0], out.last_mut()) {
            ("0", _) => out.push((p[1], "")),
            ("8", Some(last)) => last.1 = p[1],
            _ => {}
        }
    }
    out
}

fn value<'a>(record: &[(i32, &'a str)], code: i32) -> &'a str {
    record.iter().find(|p| p.0 == code).map_or("", |p| p.1)
}

fn num(record: &[(i32, &str)], code: i32) -> f64 {
    value(record, code).parse().unwrap()
}

#[test]
fn every_kind_of_png_is_read_with_its_opacity() {
    use ::png::{BitDepth, ColorType};
    let read = |file: Vec<u8>| Image::read("a.png", file).unwrap().rgba;
    let plain = |_: &mut ::png::Encoder<&mut Vec<u8>>| {};
    let palette = |e: &mut ::png::Encoder<&mut Vec<u8>>| {
        e.set_palette(vec![255, 0, 0, 0, 0, 255]);
        e.set_trns(vec![255, 0]);
    };
    assert_eq!(read(encoded(ColorType::Rgb, BitDepth::Eight, [2, 1], &[255, 0, 0, 0, 0, 255], plain)), [RED, BLUE].concat());
    assert_eq!(read(encoded(ColorType::Grayscale, BitDepth::One, [2, 1], &[0b0100_0000], plain)), [0, 0, 0, 255, 255, 255, 255, 255]);
    assert_eq!(read(encoded(ColorType::GrayscaleAlpha, BitDepth::Eight, [1, 1], &[90, 40], plain)), [90, 90, 90, 40]);
    assert_eq!(read(encoded(ColorType::Indexed, BitDepth::Two, [2, 1], &[0b0001_0000], palette)), [255, 0, 0, 255, 0, 0, 255, 0]);
    let deep = read(encoded(ColorType::Rgba, BitDepth::Sixteen, [1, 1], &[255, 255, 0, 0, 128, 0, 255, 255], plain));
    assert_eq!(deep, [255, 0, 128, 255]);
    assert!(four("a.png").is_transparent());
}

#[test]
fn jpeg_is_read_and_other_files_say_what_they_are() {
    // 16 x 8 pixels, the left half red, the right half blue.
    let jpeg = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAMCAgMCAgMDAwMEAwMEBQgFBQQEBQoHBwYIDAoMDAsKCwsNDhIQDQ4RDgsLEBYQERMUFRUVDA8XGBYUGBIUFRT/2wBDAQMEBAUEBQkFBQkUDQsNFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBT/wAARCAAIABADASIAAhEBAxEB/8QAFQABAQAAAAAAAAAAAAAAAAAAAAf/xAAUEAEAAAAAAAAAAAAAAAAAAAAA/8QAFAEBAAAAAAAAAAAAAAAAAAAAB//EABkRAAIDAQAAAAAAAAAAAAAAAAAHRIPDRf/aAAwDAQACEQMRAD8AgSUgS0x0KtBfbUGzM//Z";
    let jpeg = base64::engine::general_purpose::STANDARD.decode(jpeg).unwrap();
    let image = Image::read("photo.JPG", jpeg.clone()).unwrap();
    assert_eq!((image.pixels, image.name.as_str(), image.is_transparent()), ([16, 8], "photo", false));
    let near = |x: usize, want: [i32; 3]| (0..3).all(|c| (i32::from(image.rgba[4 * (3 * 16 + x) + c]) - want[c]).abs() < 12);
    assert!(near(2, [200, 30, 30]) && near(13, [30, 30, 200]), "{:?}", &image.rgba[..64]);

    let fails = |path: &str, file: &[u8]| Image::read(path, file.to_vec()).unwrap_err().to_string();
    assert!(fails("photo.png", &jpeg).contains("JPEG file, so its path has to end in .jpg"));
    assert!(fails("a.png", b"GIF89a").contains("GIF"));
    assert!(fails("a.png", b"<?xml version=\"1.0\"?><svg/>").contains("an SVG file; save it as PNG"));
    assert!(fails("a.png", &four("a.png").file[..60]).contains("can't be read"));
    assert!(fails("a?.png", &four("a.png").file).contains("can't be a file's path"));
    // The same made for print, in inks: red, and a dark cyan.
    let inks = "/9j/7gAOQWRvYmUAZAAAAAAA/9sAQwANCQoLCggNCwoLDg4NDxMgFRMSEhMnHB4XIC4pMTAuKS0sMzpKPjM2RjcsLUBXQUZMTlJTUjI+WmFaUGBKUVJP/8AAFAgACAAQBEMRAE0RAFkRAEsRAP/EAB8AAAEFAQEBAQEBAAAAAAAAAAABAgMEBQYHCAkKC//EALUQAAIBAwMCBAMFBQQEAAABfQECAwAEEQUSITFBBhNRYQcicRQygZGhCCNCscEVUtHwJDNicoIJChYXGBkaJSYnKCkqNDU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6g4SFhoeIiYqSk5SVlpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2drh4uPk5ebn6Onq8fLz9PX29/j5+v/aAA4EQwBNAFkASwAAPwD06vMK8wr06vmKvp2vp2uAr//Z";
    let inks = Image::read("inks.jpg", base64::engine::general_purpose::STANDARD.decode(inks).unwrap()).unwrap();
    let near = |x: usize, want: [i32; 3]| (0..3).all(|c| (i32::from(inks.rgba[4 * x + c]) - want[c]).abs() < 12);
    assert!(near(2, [255, 0, 0]) && near(13, [0, 153, 153]), "{:?}", &inks.rgba[..64]);

    // A small file that claims 900 million pixels is refused before room is made for them.
    let mut huge = four("a.png").file.clone();
    huge[16..24].copy_from_slice(&[0, 0, 0x75, 0x30, 0, 0, 0x75, 0x30]);
    let crc = huge[12..29].iter().fold(!0u32, |c, b| (0..8).fold(c ^ u32::from(*b), |c, _| (c >> 1) ^ (0xEDB8_8320 & (c & 1).wrapping_neg())));
    huge[29..33].copy_from_slice(&(!crc).to_be_bytes());
    assert!(fails("a.png", &huge).contains("30000 x 30000 pixels"));
}

/// A logo made for posters is shown from fewer pixels; its file and its size stay what they are.
#[test]
fn a_very_big_picture_is_shown_smaller() {
    let size = [9001u32, 5000];
    // Left half red, right half clear; compressed it is small.
    let row: Vec<u8> = (0..size[0]).flat_map(|x| if x < size[0] / 2 { RED } else { [0; 4] }).collect();
    let file = encoded(::png::ColorType::Rgba, ::png::BitDepth::Eight, size, &row.repeat(size[1] as usize), |_| {});
    let image = Image::read("poster.png", file.clone()).unwrap();
    assert_eq!((image.pixels, image.shown, image.file.len()), (size, [2251, 1250], file.len()));
    let at = |x: usize, y: usize| &image.rgba[4 * (y * 2251 + x)..][..4];
    assert_eq!((at(0, 0), at(1100, 1249), at(1200, 600)[3], at(2250, 1249)[3]), (&RED[..], &RED[..], 0, 0));
    let shown = image.svg();
    assert!(shown.contains(r#"width="9001" height="5000""#) && shown.contains("data:image/png;base64,"));
    assert!(shown.len() < 200_000, "the smaller picture, not the file: {}", shown.len());
}

#[test]
fn only_pictures_in_the_drawings_folder_are_written_there() {
    let parts = |path: &str| four(path).beside_drawing().map(|p| p.join("+"));
    assert_eq!(parts("logo.png").as_deref(), Some("logo.png"));
    assert_eq!(parts(r"pictures\logo.png").as_deref(), Some("pictures+logo.png"));
    assert_eq!(parts("./a/logo.png").as_deref(), Some("a+logo.png"));
    for outside in ["../logo.png", r"..\..\logo.png", "a/../../logo.png", "/logo.png", r"C:\logo.png", r"\\server\logo.png"] {
        assert_eq!(parts(outside), None, "{outside}");
        assert_eq!(four(outside).path, outside, "written as given");
    }
    // Without a path, the name comes from what is in the file.
    let (a, b) = (four(""), four(""));
    assert_eq!(a.path, b.path);
    assert!(a.path.starts_with("picture-") && a.path.ends_with(".png"));
}

#[test]
fn dxf_has_one_definition_for_a_picture_placed_twice() {
    let image = four("pictures/logo.png");
    let mut d = placed(&image, 80);
    // Once more, inside a block.
    let block = Block::new("TITLE", DVec2::ZERO, placed(&image, 0), Vec::new());
    d.add_moved(&Drawing::of_block(Arc::new(block)), at(100.0, 0.0));
    let text = dxf(&d);
    let (images, defs) = (records(&text, "IMAGE"), records(&text, "IMAGEDEF"));
    assert_eq!((images.len(), defs.len()), (2, 1));
    let def = &defs[0];
    assert_eq!((value(def, 1), num(def, 10), num(def, 20)), ("pictures/logo.png", 2.0, 2.0));
    for i in &images {
        assert_eq!(value(i, 340), value(def, 5));
        assert_eq!((num(i, 13), num(i, 23)), (2.0, 2.0));
        // Corner, and one pixel across and up: 10 mm each, a quarter turn round.
        assert_eq!([10, 20, 11, 21, 12, 22].map(|c| num(i, c)), [30.0, 5.0, 0.0, 10.0, -10.0, 0.0]);
        // Shown, turned or not, with the clear pixels clear.
        assert_eq!(value(i, 70), "11");
        // Its reactor points back, and the definition knows that one.
        let reactors = records(&text, "IMAGEDEF_REACTOR");
        let own = reactors.iter().find(|r| value(r, 5) == value(i, 360)).unwrap();
        assert_eq!(own.iter().rfind(|p| p.0 == 330).unwrap().1, value(i, 5));
        assert!(def.contains(&(330, value(i, 360))));
    }
    let faded: Vec<&str> = images.iter().map(|i| value(i, 283)).collect();
    assert!(faded.contains(&"80") && faded.contains(&"0"));
    // No frame round pictures, and every class declared.
    assert_eq!(value(&records(&text, "RASTERVARIABLES")[0], 70), "0");
    let classes: Vec<&str> = records(&text, "CLASS").iter().map(|c| value(c, 1)).collect();
    for c in ["IMAGE", "IMAGEDEF", "IMAGEDEF_REACTOR", "RASTERVARIABLES"] {
        assert!(classes.contains(&c), "{c}");
    }
    // Handles are used once each and lie under the seed.
    let handles: Vec<u32> = ["IMAGE", "IMAGEDEF", "IMAGEDEF_REACTOR", "RASTERVARIABLES", "LINE", "LAYER", "INSERT", "LAYOUT"]
        .iter()
        .flat_map(|k| records(&text, k))
        .map(|r| u32::from_str_radix(value(&r, 5), 16).unwrap())
        .collect();
    let mut once = handles.clone();
    once.sort_unstable();
    once.dedup();
    assert_eq!(once.len(), handles.len());
    let seed = text.split("$HANDSEED").nth(1).unwrap().lines().nth(2).unwrap();
    assert!(u32::from_str_radix(seed.trim(), 16).unwrap() > *once.last().unwrap());
    // The picture lies under the line drawn before it.
    let kinds: Vec<&str> = drawn(&text).iter().map(|e| e.0).collect();
    assert_eq!(kinds, ["IMAGE", "LINE", "INSERT"]);
}

#[test]
fn different_pictures_need_different_paths() {
    let other = Image::read("LOGO.png", encoded(::png::ColorType::Grayscale, ::png::BitDepth::Eight, [1, 1], &[9], |_| {})).unwrap();
    let mut d = placed(&four("logo.png"), 0);
    assert_eq!(d.pictures().unwrap().len(), 1);
    d.add_moved(&placed(&Arc::new(other), 0), at(50.0, 0.0));
    let err = write_dxf(&d, &mut Vec::new()).unwrap_err().to_string();
    assert!(err.contains("path"), "{err}");
}

#[test]
fn svg_holds_a_picture_once_and_png_paints_it_under_the_lines() {
    let image = four("logo.png");
    let mut d = placed(&image, 50);
    d.add_moved(&placed(&image, 0), at(40.0, 0.0));
    let text = svg(&d);
    assert_eq!(text.matches("data:image/png;base64,").count(), 1);
    assert_eq!(text.matches("<use ").count(), 2);
    assert!(text.contains(r#"opacity="0.5""#));
    assert!(text.rfind("<use ").unwrap() < text.find("<path").unwrap(), "pictures come first");

    let mut d = placed(&image, 0);
    d.layers[0].lineweight = 200;
    let mut file = Vec::new();
    render_drawing_png(&d, 600, 400, &mut file).unwrap();
    let mut reader = ::png::Decoder::new(&file[..]).read_info().unwrap();
    let mut rgb = vec![0; reader.output_buffer_size()];
    reader.next_frame(&mut rgb).unwrap();
    let (lo, hi) = d.bounds().unwrap();
    let zoom = (0.92 * 600.0 / (hi - lo).x).min(0.92 * 400.0 / (hi - lo).y);
    let look = |p: DVec2| {
        let q = (p - 0.5 * (lo + hi)) * zoom;
        let i = 3 * ((200.0 - q.y) as usize * 600 + (300.0 + q.x) as usize);
        // Pixels between two of the picture's blend a little.
        [rgb[i], rgb[i + 1], rgb[i + 2]].map(|c| if c < 8 { 0 } else if c > 247 { 255 } else { c })
    };
    // A quarter turn counterclockwise: the top left pixel is at the bottom left now.
    assert_eq!(look(at(15.0, 10.0)), [255, 0, 0]);
    assert_eq!(look(at(15.0, 20.0)), [0, 0, 255]);
    assert_eq!(look(at(25.0, 10.0)), [255, 255, 255], "the paper shows through");
    assert_eq!(look(at(25.0, 20.0)), [0, 0, 255]);
    assert_eq!(look(at(15.0, 15.0)), [0, 0, 0], "the line is over it");
}

#[test]
fn a_picture_cut_by_a_viewport_shows_its_part_only() {
    let image = four("logo.png");
    let window = super::clip::Window::new(at(0.0, 0.0), at(20.0, 40.0));
    let Shape::Image(picture) = placed(&image, 0).entities[1].shape.clone() else { panic!() };
    let cut = window.cut(&Shape::Image(picture.clone()), 1.0);
    let [Shape::Image(half)] = &cut[..] else { panic!("{cut:?}") };
    assert!(Arc::ptr_eq(&half.image, &image), "no new pixels");
    let is = |s: &Shape, lo: DVec2, hi: DVec2| s.bounds(1.0).is_some_and(|(a, b)| a.distance(lo) + b.distance(hi) < 1e-9);
    assert!(is(&cut[0], at(10.0, 5.0), at(20.0, 25.0)));
    assert!(window.cut(&Shape::Image(picture.placed(|p| p + at(100.0, 0.0))), 1.0).is_empty());
    assert!(is(&cut[0].moved(at(5.0, 1.0)), at(15.0, 6.0), at(25.0, 26.0)));

    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let layer = d.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    d.push(layer, cut[0].clone());
    d.push(layer, Shape::Line(at(0.0, 0.0), at(40.0, 0.0)));
    assert!(svg(&d).contains(r#"<svg x="10" y="-5" width="20" height="40" viewBox="10 -5 20 40"><use "#));
}

#[test]
fn a_watermark_lies_under_the_views_of_a_sheet() {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let layer = d.layer(Layer::new("PLAN", 7, Linetype::Continuous, 25));
    d.push(layer, Shape::Line(at(0.0, 0.0), at(50.0, 0.0)));
    let viewport = Viewport { at: at(20.0, 20.0), size: at(100.0, 80.0), look_at: at(25.0, 0.0), scale: 1.0, turn: 0.0, frozen: vec![], border: true, edge: None };
    let paper = Paper::from_name("A4").unwrap();
    d.add_layout(Layout::new("S1", paper, None, &[&placed(&four("logo.png"), 80)], vec![viewport]).unwrap()).unwrap();
    let text = dxf(&d);
    // The model's line, the sheet itself, the picture, the view, then what is on the paper.
    let want = [("LINE", "PLAN"), ("VIEWPORT", "VIEWPORTS"), ("IMAGE", "LOGO"), ("VIEWPORT", "VIEWPORT-BORDERS"), ("LINE", "LOGO")];
    assert_eq!(drawn(&text), want);
    assert_eq!(d.pictures().unwrap().len(), 1);
    let view = d.sheet_view(0).unwrap();
    assert!(matches!(view.entities[1].shape, Shape::Image(_)), "after the paper's edge");
    assert!(!d.display().lines.is_empty());
}

/// CAD programs plot the views of a sheet first and then what is on its paper, in its order: a picture
/// of a file covers what comes before it, or lets it show through, and not what comes after.
#[test]
fn a_picture_of_a_file_stays_in_its_place_on_a_sheet() {
    let sheet = |see_through: bool| {
        let mut on_paper = placed(&four("logo.png"), if see_through { 60 } else { 0 });
        on_paper.layers[0].lineweight = 200;
        let Shape::Image(p) = &mut on_paper.entities[1].shape else { panic!() };
        p.look = Some(PictureLook { brightness: 50, contrast: 50, clear: true, see_through });
        // After the picture, over its blue half as the line before it is.
        on_paper.push(0, Shape::Line(at(-10.0, 24.0), at(50.0, 24.0)));
        on_paper.entities[0].shape = Shape::Line(at(-10.0, 21.0), at(50.0, 21.0));
        let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
        let layer = d.layer(Layer::new("PLAN", 7, Linetype::Continuous, 200));
        d.push(layer, Shape::Line(at(0.0, 0.0), at(0.0, 50.0)));
        let viewport = Viewport { at: at(5.0, 0.0), size: at(40.0, 50.0), look_at: at(5.0, 25.0), scale: 1.0, turn: 0.0, frozen: vec![], border: false, edge: None };
        d.add_layout(Layout::new("S1", Paper::from_name("A4").unwrap(), None, &[&on_paper], vec![viewport]).unwrap()).unwrap();
        d
    };
    let colors = |d: &Drawing| {
        let mut file = Vec::new();
        render_drawing_png(d, 1188, 840, &mut file).unwrap();
        let mut reader = ::png::Decoder::new(&file[..]).read_info().unwrap();
        let mut rgb = vec![0; reader.output_buffer_size()];
        reader.next_frame(&mut rgb).unwrap();
        let look = |x: f64, y: f64| {
            let i = 3 * ((840.0 - 4.0 * y) as usize * 1188 + (4.0 * x) as usize);
            [rgb[i], rgb[i + 1], rgb[i + 2]]
        };
        // The view's line and the paper's first under the picture, the paper's last, the picture alone.
        [look(20.0, 22.5), look(15.0, 21.0), look(15.0, 24.0), look(25.0, 22.5)]
    };
    let see_through = sheet(true);
    assert_eq!(colors(&see_through), [[0, 0, 102], [0, 0, 102], [0, 0, 0], [153, 153, 255]]);
    assert_eq!(colors(&sheet(false)), [[0, 0, 255], [0, 0, 255], [0, 0, 0], [0, 0, 255]]);
    // The same order in SVG, where a logo that covers what is under it shows as well.
    for (d, opacity) in [(&see_through, r#" opacity="0.4""#), (&sheet(false), "")] {
        let text = svg(d);
        let place = |what: &str| text.find(what).unwrap_or_else(|| panic!("{what} in {text}"));
        let picture = place("<use ");
        assert!(text[picture..].lines().next().unwrap().contains(opacity));
        assert!(place(r#"d="M20 210L20 160""#) < picture && place(r#"M-10 189L50 189"#) < picture && picture < place(r#"M-10 186L50 186"#));
    }
    // DXF 2000 can only fade it: there it comes first, and covers nothing.
    let kinds: Vec<String> = drawn(&dxf(&see_through)).iter().map(|d| d.0.to_string()).collect();
    assert_eq!(kinds, ["LINE", "VIEWPORT", "IMAGE", "VIEWPORT", "LINE", "LINE"]);
}
