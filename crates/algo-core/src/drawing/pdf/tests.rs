use std::sync::Arc;

use base64::Engine;
use rustybuzz::ttf_parser::{Face, GlyphId, OutlineBuilder};

use super::super::*;
use super::*;

/// What a file is made of: each object's text and, where it has one, its data.
struct Parts(Vec<(String, Vec<u8>)>);

fn pdf(d: &Drawing) -> Vec<u8> {
    let mut out = Vec::new();
    write_pdf(d, "Hall", &mut out).unwrap();
    out
}

fn find(file: &[u8], what: &str) -> Option<usize> {
    file.windows(what.len()).position(|w| w == what.as_bytes())
}

/// Read a file by the list at its end, as programs do.
fn read(file: &[u8]) -> Parts {
    let tail = String::from_utf8_lossy(&file[file.len() - 40..]).into_owned();
    let list: usize = tail.split("startxref\n").nth(1).unwrap().lines().next().unwrap().parse().unwrap();
    let list = std::str::from_utf8(&file[list..]).unwrap();
    assert!(file.starts_with(b"%PDF-1.7\n") && list.starts_with("xref\n0 "));
    let places = list.lines().skip(3).take_while(|l| l.ends_with(" n ")).map(|l| l[..10].parse::<usize>().unwrap());
    let object = |(k, at): (usize, usize)| {
        let head = format!("{} 0 obj\n", k + 1);
        assert!(file[at..].starts_with(head.as_bytes()), "object {} is where the list says", k + 1);
        let body = &file[at + head.len()..];
        let text = |b: &[u8]| String::from_utf8(b.to_vec()).unwrap();
        let end = find(body, "\nendobj").unwrap();
        let Some(start) = find(body, ">>\nstream\n").filter(|s| *s < end) else { return (text(&body[..end]), Vec::new()) };
        let about = text(&body[..start + 2]);
        let length: usize = about.rsplit("/Length ").next().unwrap().trim_end_matches('>').parse().unwrap();
        let data = &body[start + 10..][..length];
        assert!(body[start + 10 + length..].starts_with(b"\nendstream"));
        let packed = about.contains("/FlateDecode");
        (about, if packed { miniz_oxide::inflate::decompress_to_vec_zlib(data).unwrap() } else { data.to_vec() })
    };
    Parts(places.enumerate().map(object).collect())
}

impl Parts {
    fn with<'a>(&'a self, what: &'a str) -> impl Iterator<Item = &'a (String, Vec<u8>)> + 'a {
        self.0.iter().filter(move |o| o.0.contains(what))
    }

    /// What is drawn on each page.
    fn pages(&self) -> Vec<String> {
        let number = |page: &str| page.split("/Contents ").nth(1).unwrap().split(' ').next().unwrap().parse::<usize>().unwrap();
        self.with("/Type/Page/").map(|p| String::from_utf8(self.0[number(&p.0) - 1].1.clone()).unwrap()).collect()
    }
}

fn at(x: f64, y: f64) -> DVec2 {
    DVec2::new(x, y)
}

/// A sheet of 100 x 50 mm with these things on it.
fn sheet(name: &str, things: Vec<Shape>) -> Layout {
    let mut sheet = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let layer = sheet.layer(Layer::new("PEN", 7, Linetype::Continuous, 35));
    things.into_iter().for_each(|s| sheet.push(layer, s));
    let paper = Paper { size: at(100.0, 50.0), ..Paper::from_name("A4").unwrap() };
    Layout { name: name.into(), paper, sheet, viewports: Vec::new(), plotting: None }
}

fn sheets(layouts: Vec<Layout>) -> Drawing {
    Drawing { plot_scale: 1.0, layouts, ..Drawing::default() }
}

fn text(words: &str) -> Shape {
    Shape::Text { at: at(10.0, 20.0), height: 3.0, text: words.into(), angle: 0.0, align: Align::Left, valign: VAlign::Base }
}

#[test]
fn every_sheet_is_a_page_as_big_as_its_paper() {
    let line = |x: f64| vec![Shape::Line(at(x, 10.0), at(x, 40.0))];
    let d = sheets(vec![sheet("AV-01", line(20.0)), sheet("แปลน (2)", line(30.0))]);
    let file = pdf(&d);
    let parts = read(&file);
    // 100 x 50 mm in points.
    assert_eq!(parts.with("/MediaBox[0 0 283.4646 141.7323]").count(), 2);
    assert!(parts.with("/Type/Pages/Count 2").count() == 1 && parts.with("/PrintScaling/None").count() == 1);
    assert!(parts.with("(AV-01)").count() == 1 && parts.with("<FEFF0E410E1B0E250E190020002800320029>").count() == 1);
    assert!(parts.with("/Title(Hall)").count() == 1);
    let pages = parts.pages();
    // Drawn in millimetres, 0.35 thick and black as black ink; the paper's edge is no line.
    assert!(pages[0].starts_with("2.834645669 0 0 2.834645669 0 0 cm\n"), "{}", pages[0]);
    assert!(pages[0].ends_with("0 G\n0.35 w\n20 10 m\n20 40 l\nS\n") && pages[1].contains("30 10 m\n30 40 l\n"), "{pages:?}");
    // The same drawing gives the same file, and one sheet of it one page.
    assert!(file == pdf(&d));
    assert_eq!(read(&pdf(&d.with_sheet("av-01").unwrap())).pages(), pages[..1]);
}

#[test]
fn a_drawing_without_sheets_is_one_page_at_its_plot_scale() {
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let layer = d.layer(Layer::new("DIMS", 2, Linetype::Hidden, 25));
    d.push(layer, Shape::Line(at(1000.0, 1000.0), at(5000.0, 3000.0)));
    let parts = read(&pdf(&d));
    // 80 x 40 mm on paper and 10 all round; yellow dark enough to be read on white.
    assert_eq!(parts.with("/MediaBox[0 0 283.4646 170.0787]").count(), 1);
    let page = &parts.pages()[0];
    assert!(page.contains("0.7843 0.6588 0 RG\n0.25 w\n[3 1.5] 0 d\n10 10 m\n90 50 l\nS"), "{page}");
    // A page longer than programs take, 14400 points, counts in bigger units.
    d.push(layer, Shape::Line(at(0.0, 0.0), at(400_000.0, 0.0)));
    let parts = read(&pdf(&d));
    assert_eq!(parts.with("/MediaBox[0 0 11366.9291 113.3858]/UserUnit 2/").count(), 1);
    assert!(parts.pages()[0].starts_with("1.417322835 0 0"));
    assert!(write_pdf(&Drawing::default(), "", &mut Vec::new()).unwrap_err().to_string().contains("empty"));
}

#[test]
fn shapes_stay_what_they_are() {
    let square = |lo: f64, hi: f64| Path { vertices: [(lo, lo), (hi, lo), (hi, hi), (lo, hi)].map(|(x, y)| (at(x, y), 0.0)).to_vec(), closed: true };
    let mut l = sheet("A", vec![
        Shape::Fill(Fill::solid(vec![square(5.0, 45.0), square(10.0, 40.0)])),
        Shape::Solid([at(0.0, 0.0), at(3.0, 0.0), at(0.0, 3.0)]),
        Shape::Line(at(120.0, 0.0), at(130.0, 10.0)),
        Shape::Path(Path::default()),
        Shape::Circle { center: at(50.0, 25.0), radius: 20.0 },
    ]);
    // White covers what is under it, as on a plotter.
    l.sheet.entities[1].ink = Ink::Index(255);
    let page = read(&pdf(&sheets(vec![l]))).pages().remove(0);
    let lines: Vec<&str> = page.lines().skip(2).collect();
    assert_eq!(lines[..3], ["0 g", "5 5 m", "45 5 l"]);
    assert_eq!(page.matches("f*\n").count(), 1, "a hole, not two squares");
    assert!(page.contains("1 g\n0 0 m\n3 0 l\n0 3 l\nf\n"), "{page}");
    assert!(!page.contains("120"), "what lies beside the paper is left out");
    // The curves of a circle stay on it, in between their ends too.
    let mut from = at(70.0, 25.0);
    let curves: Vec<&str> = lines.iter().copied().filter(|l| l.ends_with(" c")).collect();
    assert_eq!(curves.len(), 8);
    for c in curves {
        let n: Vec<f64> = c.split(' ').take(6).map(|n| n.parse().unwrap()).collect();
        let [a, b, to] = [at(n[0], n[1]), at(n[2], n[3]), at(n[4], n[5])];
        for t in [0.1, 0.3, 0.5, 0.8, 1.0] {
            let s = 1.0 - t;
            let p = from * (s * s * s) + a * (3.0 * s * s * t) + b * (3.0 * s * t * t) + to * (t * t * t);
            assert!((p.distance(at(50.0, 25.0)) - 20.0).abs() < 3e-4, "{p}");
        }
        from = to;
    }
    assert!(from.distance(at(70.0, 25.0)) < 1e-3);
}

#[test]
fn dashes_start_with_a_dash_and_end_with_a_gap() {
    /// Whether a line is drawn so far along it, by a pattern and by what a PDF is told.
    fn drawn(pattern: &[f64], x: f64) -> [bool; 2] {
        let period: f64 = pattern.iter().map(|p| p.abs()).sum();
        let mut left = x % period;
        let of_file = pattern.iter().find(|p| { left -= p.abs(); left < 0.0 }).is_some_and(|p| *p > 0.0);
        let (lengths, start) = dashes(pattern);
        assert!(lengths.len() % 2 == 0 && (lengths.iter().sum::<f64>() - period).abs() < 1e-12);
        let mut left = (x + start) % period;
        [of_file, lengths.iter().position(|p| { left -= p; left < 0.0 }).is_some_and(|k| k % 2 == 0)]
    }
    for pattern in [&[6.0, -3.0][..], &[16.0, -3.0, 3.0, -3.0], &[1.0, 2.0, -4.0], &[2.0, -1.0, 5.0], &[-1.0, 4.0], &[-1.0, 4.0, -2.0], &[-1.0, 2.0, -1.0, 3.0]] {
        for x in 0..200 {
            let [want, got] = drawn(pattern, 0.13 * f64::from(x) + 0.01);
            assert_eq!(got, want, "{pattern:?} at {x}");
        }
    }
    // Dots stay, and what has no gaps is a line.
    assert_eq!(dashes(&[0.0, -1.0]), (vec![0.0, 1.0], 0.0));
    assert_eq!((dashes(&[]), dashes(&[3.0])), ((vec![], 0.0), (vec![], 0.0)));
}

/// A glyph's outline, to compare.
#[derive(Default, PartialEq, Debug)]
struct Outline(Vec<f32>);

impl OutlineBuilder for Outline {
    fn move_to(&mut self, x: f32, y: f32) {
        self.0.extend([x, y]);
    }
    fn line_to(&mut self, x: f32, y: f32) {
        self.0.extend([x, y]);
    }
    fn quad_to(&mut self, a: f32, b: f32, x: f32, y: f32) {
        self.0.extend([a, b, x, y]);
    }
    fn curve_to(&mut self, _: f32, _: f32, _: f32, _: f32, _: f32, _: f32) {}
    fn close(&mut self) {}
}

#[test]
fn letters_are_text_in_fonts_that_come_with_the_file() {
    let parts = read(&pdf(&sheets(vec![sheet("A", vec![text("Café Ø22"), text("ห้องน้ำ 漢")])])));
    let page = &parts.pages()[0];
    // Capitals of 3 mm; the letters in one go, as they are as wide as the font has them.
    let latin = page.lines().find(|l| l.contains(">]TJ")).unwrap();
    assert!(!latin.trim_start_matches("[<").trim_end_matches(">]TJ").contains('>'), "{latin}");
    assert!(page.contains(" 0.000000 0.000000 1.000000 10 20 Tm\n"), "{page}");
    // Thai says what it says in one piece, and so does a sign no font of Locust has.
    assert!(page.contains(&format!("/Span<</ActualText<FEFF{}>>>BDC", file::utf16("ห้องน้ำ"))), "{page}");
    assert!(page.contains(&format!("/Span<</ActualText<FEFF{}>>>BDC", file::utf16(" 漢"))), "{page}");
    assert_eq!(page.matches("BDC").count(), page.matches("EMC").count());
    // Letters can be searched for: the list from glyphs to letters has é and Ø.
    let lists: String = parts.0.iter().filter(|o| o.1.starts_with(b"/CIDInit")).map(|o| String::from_utf8_lossy(&o.1).into_owned()).collect();
    assert!(["00E9", "00D8", "0E2B", "0E49"].iter().all(|c| lists.contains(&format!("<{c}>\n"))), "{lists}");
    // Of the fonts only the glyphs used are there, each with its outline and width.
    let fonts: Vec<&Vec<u8>> = parts.with("/Length1").map(|o| &o.1).collect();
    let whole = [include_bytes!("../../../fonts/LiberationSans-Regular.ttf").as_slice(), include_bytes!("../../../fonts/NotoSansThaiLooped-Regular.ttf")];
    assert_eq!(fonts.len(), 2);
    for (part, (whole, letters)) in fonts.into_iter().zip(whole.into_iter().zip(["Café Ø2", "หองน"])) {
        assert!(part.len() < 12_000, "{}", part.len());
        let sum = part.chunks(4).fold(0u32, |s, b| s.wrapping_add(u32::from_be_bytes(b.try_into().unwrap())));
        assert_eq!(sum, 0xB1B0_AFBA, "as the format wants it");
        let [part, whole] = [part.as_slice(), whole].map(|f| Face::parse(f, 0).unwrap());
        for c in letters.chars() {
            let glyph = whole.glyph_index(c).unwrap();
            let look = |f: &Face| {
                let mut o = Outline::default();
                f.outline_glyph(glyph, &mut o);
                (o, f.glyph_hor_advance(glyph))
            };
            assert_eq!(look(&part), look(&whole), "{c}");
        }
        let unused = whole.glyph_index(if whole.glyph_index('B').is_some() { 'B' } else { 'ก' }).unwrap();
        assert!(part.outline_glyph(GlyphId(unused.0), &mut Outline::default()).is_none());
    }
}

/// ⌀ is drawn as Ø and a hyphen that keeps words together as a plain one. Texts with the plain ones
/// are found by them, whichever comes first.
#[test]
fn signs_drawn_as_others_leave_those_searchable() {
    for words in [["⌀22 AV\u{2011}01", "Ø16 AV-02"], ["Ø16 AV-02", "⌀22 AV\u{2011}01"]] {
        let parts = read(&pdf(&sheets(vec![sheet("A", words.map(text).to_vec())])));
        let lists: String = parts.0.iter().filter(|o| o.1.starts_with(b"/CIDInit")).map(|o| String::from_utf8_lossy(&o.1).into_owned()).collect();
        let has = |c: &str| lists.contains(&format!("><{c}>\n"));
        assert!(has("00D8") && has("002D") && !has("2300") && !has("2011"), "{lists}");
        let said = format!("/Span<</ActualText<FEFF{}>>>BDC", file::utf16("⌀22 AV\u{2011}01"));
        assert_eq!(parts.pages()[0].matches(&said).count(), 1, "the signs themselves are said in full");
    }
}

/// Where the glyphs of a text start on the page, by what the file says and the widths of its fonts.
fn starts(parts: &Parts) -> Vec<DVec2> {
    let page = parts.pages().remove(0);
    let (mut size, mut m, mut rise, mut out) = (0.0, [0.0; 6], 0.0, Vec::new());
    let mut widths = std::collections::HashMap::new();
    for line in page.lines() {
        let words: Vec<&str> = line.split(' ').collect();
        match *words.last().unwrap() {
            "Tf" => {
                size = words[1].parse().unwrap();
                let name = format!("{} ", words[0]);
                let of = |text: &str, key: &str| text.split(key).nth(1).unwrap().split([' ', '[']).next().unwrap().parse::<usize>().unwrap();
                let page = &parts.with("/Type/Page/").next().unwrap().0;
                let below = &parts.0[of(page, &name) - 1].0;
                let widths_of = &parts.0[of(below, "/DescendantFonts[") - 1].0;
                let list = widths_of.split("/W[").nth(1).unwrap().trim_end_matches("]>>");
                widths = list.split_terminator(']').map(|w| w.split_once('[').unwrap()).map(|(g, w)| (g.parse::<u16>().unwrap(), w.parse::<f64>().unwrap())).collect();
            }
            "Tm" => m = std::array::from_fn(|k| words[k].parse().unwrap()),
            _ if line.ends_with("TJ") || line.contains("]TJ ") => {
                let mut x = 0.0;
                for part in line.split(['[', ']']) {
                    if let Some(up) = part.strip_prefix("TJ ").and_then(|p| p.strip_suffix(" Ts ")) {
                        rise = up.parse().unwrap();
                        continue;
                    }
                    for piece in part.split_inclusive(['<', '>']) {
                        if let Some(glyphs) = piece.strip_suffix('>') {
                            for g in glyphs.as_bytes().chunks(4) {
                                out.push(at(m[4] + m[0] * x + m[2] * rise, m[5] + m[1] * x + m[3] * rise));
                                x += widths[&u16::from_str_radix(std::str::from_utf8(g).unwrap(), 16).unwrap()] / 1000.0 * size;
                            }
                        } else if let Some(Ok(back)) = piece.strip_suffix('<').filter(|p| !p.is_empty()).map(str::parse::<f64>) {
                            x -= back / 1000.0 * size;
                        }
                    }
                }
                rise = 0.0;
            }
            _ => {}
        }
    }
    out
}

/// Text stands where the PNG has it, to a hundredth of a millimetre, letter by letter.
#[test]
fn letters_stand_where_the_png_has_them() {
    let narrow = Letters { font: Font::named("Arial Narrow").unwrap(), bold: true, width: 0.9 };
    let browallia = Letters::of(Font::named("Browallia New").unwrap());
    for letters in [Letters::default(), narrow, browallia] {
        for (angle, align) in [(0.0, Align::Left), (0.7, Align::Center), (-2.0, Align::Right)] {
            let words = "ห้องประชุมที่ 12 ปู่ น้ำ\nCEILING Ø20 漢 plan";
            let mut l = sheet("A", vec![Shape::Text { at: at(50.0, 25.0), height: 2.5, text: words.into(), angle, align, valign: VAlign::Middle }]);
            l.sheet.layers[0].letters = letters;
            let got = starts(&read(&pdf(&sheets(vec![l]))));
            let set = glyphs::set(words, align, VAlign::Middle, letters);
            let seen = set.iter().filter(|s| !s.text.trim().is_empty()).flat_map(|s| &s.glyphs);
            let want: Vec<DVec2> = seen.map(|g| at(50.0, 25.0) + DVec2::from_angle(angle).rotate(g.1 * 2.5)).collect();
            assert_eq!(got.len(), want.len());
            for (got, want) in got.iter().zip(&want) {
                assert!(got.distance(*want) < 0.01, "{letters:?} {angle}: {got} for {want}");
            }
        }
    }
}

#[test]
fn pictures_are_there_once_with_what_shows_through() {
    let encoded = |kind, data: &[u8]| {
        let mut file = Vec::new();
        let mut encoder = ::png::Encoder::new(&mut file, 2, 2);
        encoder.set_color(kind);
        encoder.set_depth(::png::BitDepth::Eight);
        encoder.write_header().unwrap().write_image_data(data).unwrap();
        Arc::new(Image::read("logo.png", file).unwrap())
    };
    let logo = encoded(::png::ColorType::Rgba, &[255, 0, 0, 255, 0, 0, 255, 255, 0, 0, 0, 0, 0, 0, 255, 128]);
    let grey = encoded(::png::ColorType::Grayscale, &[0, 50, 100, 255]);
    let jpeg = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAMCAgMCAgMDAwMEAwMEBQgFBQQEBQoHBwYIDAoMDAsKCwsNDhIQDQ4RDgsLEBYQERMUFRUVDA8XGBYUGBIUFRT/2wBDAQMEBAUEBQkFBQkUDQsNFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBT/wAARCAAIABADASIAAhEBAxEB/8QAFQABAQAAAAAAAAAAAAAAAAAAAAf/xAAUEAEAAAAAAAAAAAAAAAAAAAAA/8QAFAEBAAAAAAAAAAAAAAAAAAAAB//EABkRAAIDAQAAAAAAAAAAAAAAAAAHRIPDRf/aAAwDAQACEQMRAD8AgSUgS0x0KtBfbUGzM//Z";
    let jpeg = base64::engine::general_purpose::STANDARD.decode(jpeg).unwrap();
    let photo = Arc::new(Image::read("photo.jpg", jpeg.clone()).unwrap());
    let put = |image: &Arc<Image>, x: f64, fade: u8, window| {
        Shape::Image(Picture { image: Arc::clone(image), at: at(x, 5.0), across: at(0.0, 20.0), up: at(-10.0, 0.0), fade, window, look: None })
    };
    let missing = Arc::new(Image::missing("gone.png", [4, 4]));
    let things = vec![
        Shape::Line(at(0.0, 0.0), at(9.0, 9.0)),
        put(&logo, 20.0, 0, None),
        put(&logo, 40.0, 85, Some([at(30.0, 10.0), at(35.0, 15.0)])),
        put(&grey, 60.0, 0, None),
        put(&photo, 80.0, 0, None),
        put(&missing, 90.0, 0, None),
    ];
    let parts = read(&pdf(&sheets(vec![sheet("A", things.clone()), sheet("B", things)])));
    let page = &parts.pages()[0];
    // Below the lines, turned as on the drawing, cut off and faded where they are.
    assert!(page.contains("q\n0 20 -10 0 20 5 cm /P0 Do\nQ\n"), "{page}");
    assert!(page.contains("q\n30 10 5 5 re W n\n/S15 gs\n0 20 -10 0 40 5 cm /P0 Do\nQ\n"), "{page}");
    assert!(page.rfind(" Do").unwrap() < page.find("0 0 m").unwrap() && page.matches(" Do").count() == 4);
    assert_eq!(parts.with("/S15<</ca 0.15>>").count(), 2, "on both pages");
    // Three pictures and what of the logo is clear. Rows of a PNG start with how they are packed.
    let images: Vec<_> = parts.with("/Subtype/Image").collect();
    assert_eq!(images.len(), 4);
    let plain = |o: &(String, Vec<u8>)| -> Vec<u8> {
        let png = ["/Colors 1", "/Colors 3"].iter().position(|c| o.0.contains(c)).unwrap() * 2 + 1;
        let mut rows: Vec<Vec<u8>> = vec![vec![0; 2 * png]];
        for row in o.1.chunks(1 + 2 * png) {
            let above = rows[rows.len() - 1].clone();
            let mut out: Vec<u8> = Vec::new();
            for (k, x) in row[1..].iter().enumerate() {
                let (left, up) = (if k >= png { out[k - png] } else { 0 }, above[k]);
                let corner = if k >= png { above[k - png] } else { 0 };
                let guess = i32::from(left) + i32::from(up) - i32::from(corner);
                let near = [left, up, corner].into_iter().min_by_key(|c| (guess - i32::from(*c)).abs()).unwrap();
                out.push(x.wrapping_add([0, left, up, ((u16::from(left) + u16::from(up)) / 2) as u8, near][usize::from(row[0])]));
            }
            rows.push(out);
        }
        rows[1..].concat()
    };
    let one = |what: &str| images.iter().find(|o| o.0.contains(what)).unwrap();
    assert_eq!(plain(one("/SMask")), [255, 0, 0, 0, 0, 255, 0, 0, 0, 0, 0, 255]);
    let greys: Vec<Vec<u8>> = images.iter().filter(|o| o.0.contains("/Colors 1")).map(|o| plain(o)).collect();
    assert!(greys.contains(&vec![255, 255, 0, 128]) && greys.contains(&vec![0, 50, 100, 255]), "{greys:?}");
    // A photo is the file it came as.
    assert!(one("/DCTDecode").1 == jpeg && one("/DCTDecode").0.contains("/Width 16/Height 8/ColorSpace/DeviceRGB"));
}

#[test]
fn a_jpeg_goes_in_as_it_is_only_when_its_colours_are_plain() {
    use super::super::image::jpeg_as_it_is;
    // The marks before the pixels are all that is looked at.
    let image = |marks: &[&[u8]]| {
        let file = [&[0xFF, 0xD8][..], &marks.concat(), &[0xFF, 0xDA]].concat();
        Image { file, shown: [4, 4], ..Image::missing("a.jpg", [4, 4]) }
    };
    let jfif = b"\xFF\xE0\x00\x07JFIF\0";
    let adobe = |how: u8| [b"\xFF\xEE\x00\x0EAdobe\0\x64\0\0\0\0".as_slice(), &[how]].concat();
    let frame = |ids: &[u8]| {
        let mut f = vec![0xFF, 0xC0, 0, 8 + 3 * ids.len() as u8, 8, 0, 4, 0, 4, ids.len() as u8];
        ids.iter().for_each(|i| f.extend([*i, 0x11, 0]));
        f
    };
    assert_eq!(jpeg_as_it_is(&image(&[jfif, &frame(&[1, 2, 3])])), Some(false));
    assert_eq!(jpeg_as_it_is(&image(&[&frame(&[1])])), Some(true));
    assert_eq!(jpeg_as_it_is(&image(&[&adobe(1), &frame(&[0, 1, 2])])), Some(false));
    assert_eq!(jpeg_as_it_is(&image(&[&frame(b"RGB")])), None);
    assert_eq!(jpeg_as_it_is(&image(&[&adobe(0), &frame(&[1, 2, 3])])), None);
    assert_eq!(jpeg_as_it_is(&image(&[&adobe(2), &frame(&[1, 2, 3, 4])])), None);
    assert_eq!(jpeg_as_it_is(&image(&[])), None);
    let shrunk = Image { shown: [2, 2], ..image(&[&frame(&[1])]) };
    assert_eq!(jpeg_as_it_is(&shrunk), None);
}
