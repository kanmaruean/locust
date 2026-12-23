//! The app's pixel-art icon: a locust whose big hind leg is a wire joining three nodes.
//!
//! The drawing sits on a grid of 32 cells across the whole icon, so at 32, 64, 128, 256, 512 and
//! 1024 pixels every cell is a whole number of pixels and stays sharp. 16 pixels has a simpler
//! drawing of its own.

use std::fmt::Write as _;

type Rgb = [u8; 3];

/// Behind the locust.
const TILE: Rgb = [0x23, 0x28, 0x2d];
/// The tile's margin and corner radius, as parts of the icon's width (Apple's 1024-pixel grid).
const MARGIN: f64 = 100.0 / 1024.0;
const RADIUS: f64 = 186.0 / 1024.0;

/// A drawing in text: one letter per cell, `.` where there is nothing.
pub struct Sprite {
    rows: &'static [&'static str],
    /// Cells across the whole icon, the empty edge included.
    grid: usize,
}

/// The app's icon.
pub const LEAP: Sprite = Sprite {
    rows: &[
        "....WWW............",
        "....WKW.........LL.",
        "....WWW........L...",
        "....WWWW......LL...",
        "...WW.WWW...LLLLLL.",
        "...WW..WWW.LGGGGGGG",
        "...W....WWWGGGGKKGG",
        "..WW.....WWWGGGKKGG",
        "..W....DDDWWWGGGGGG",
        ".WW..DDDDDWKWGGGGG.",
        ".WW.DDDDDDWWWGGG...",
        ".W.DDDDDDGGGGGG....",
        ".W.GGGGGGGGGGG.....",
        "WWW..GGGGGG.D......",
        "WKW..........D.....",
        "WWW..........DD....",
    ],
    grid: 32,
};

/// The icon at 16 pixels.
pub const LEAP_SMALL: Sprite = Sprite {
    rows: &[
        ".WW.....L",
        ".WW....L.",
        ".WWW.GGGG",
        ".W.WWGGKG",
        ".W.DWWGGG",
        "W.DDGWWG.",
        "W.GGGWWG.",
        "WW.GGG.D.",
        "WW.....D.",
    ],
    grid: 16,
};

/// The locust from the front, for the start window.
pub const INVADER: Sprite = Sprite {
    rows: &[
        "...LL..........LL...",
        ".....L........L.....",
        "......L......L......",
        "......GGGGGGGG......",
        "WW...GGGGGGGGGG...WW",
        "WWW.GWWWGGGGWWWG.WWW",
        "W.WWGWKKGGGGKKWGWW.W",
        "W..WGWKKGGGGKKWGW..W",
        "W...GGGGGGGGGGGG...W",
        "W...GGGGGGGGGGGG...W",
        "W....GGDDDDDDGG....W",
        "W....GGGGGGGGGG....W",
        "WW...DGDDGGDDGD...WW",
        "WW...D..D..D..D...WW",
    ],
    grid: 32,
};

fn colour(letter: u8) -> Option<Rgb> {
    match letter {
        b'G' => Some([0x7c, 0xc4, 0xa0]),
        b'D' => Some([0x4c, 0x92, 0x72]),
        b'L' => Some([0xa5, 0xdc, 0xc0]),
        b'W' => Some([0xea, 0xf7, 0xf0]),
        b'K' => Some([0x1d, 0x20, 0x24]),
        _ => None,
    }
}

impl Sprite {
    fn width(&self) -> usize {
        self.rows.iter().map(|r| r.len()).max().unwrap_or(0)
    }

    /// The colour of a cell of the icon's grid, with the drawing in the middle.
    fn cell(&self, x: usize, y: usize) -> Option<Rgb> {
        let x = x.checked_sub((self.grid - self.width()) / 2)?;
        let y = y.checked_sub((self.grid - self.rows.len()) / 2)?;
        colour(*self.rows.get(y)?.as_bytes().get(x)?)
    }

    /// The icon as `size` x `size` RGBA pixels, on its tile.
    pub fn render(&self, size: usize) -> Vec<u8> {
        let mut pixels = Vec::with_capacity(size * size * 4);
        for y in 0..size {
            for x in 0..size {
                let [r, g, b] = self
                    .cell(x * self.grid / size, y * self.grid / size)
                    .unwrap_or(TILE);
                pixels.extend([r, g, b, tile_cover(x, y, size)]);
            }
        }
        pixels
    }

    /// One picture of a Windows `.ico` file: a bitmap with its rows from the bottom up, then a
    /// mask of the pixels to leave out, which the alpha already says.
    fn ico_picture(&self, size: usize) -> Vec<u8> {
        let mut picture = Vec::new();
        for n in [40, size as u32, 2 * size as u32] {
            picture.extend(n.to_le_bytes());
        }
        picture.extend([1, 0, 32, 0]); // one plane, 32 bits a pixel
        picture.extend([0; 24]); // not compressed
        for row in self.render(size).chunks_exact(size * 4).rev() {
            for [r, g, b, a] in row.as_chunks().0 {
                picture.extend([b, g, r, a]);
            }
        }
        picture.resize(picture.len() + size.div_ceil(32) * 4 * size, 0);
        picture
    }

    /// The icon as an SVG picture. Without its tile, the picture is cut to the drawing.
    pub fn svg(&self, tile: bool) -> String {
        let mut svg = String::new();
        let (grid, width, height) = (self.grid, self.width(), self.rows.len());
        let (left, top) = ((grid - width) / 2, (grid - height) / 2);
        if tile {
            let (edge, radius) = (grid as f64 * MARGIN, grid as f64 * RADIUS);
            let side = grid as f64 - 2.0 * edge;
            let _ = write!(
                svg,
                r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {grid} {grid}"><rect x="{edge}" y="{edge}" width="{side}" height="{side}" rx="{radius}" fill="{}"/>"#,
                hex(TILE)
            );
        } else {
            let _ = write!(
                svg,
                r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="{left} {top} {width} {height}">"#
            );
        }
        for letter in *b"DGKLW" {
            let path = self.path(|x, y| self.letter(x, y) == letter);
            if let (Some(rgb), false) = (colour(letter), path.is_empty()) {
                let _ = write!(
                    svg,
                    r#"<path shape-rendering="crispEdges" fill="{}" d="{path}"/>"#,
                    hex(rgb)
                );
            }
        }
        svg.push_str("</svg>");
        svg
    }

    /// The drawing in one colour, that of the text around it. A gap keeps the leg (white in the
    /// icon) off the body it crosses.
    pub fn one_colour_svg(&self) -> String {
        let (width, height) = (self.width(), self.rows.len());
        let (left, top) = ((self.grid - width) / 2, (self.grid - height) / 2);
        let by_leg = |x: usize, y: usize| {
            (x.saturating_sub(1)..=x + 1)
                .any(|x| (y.saturating_sub(1)..=y + 1).any(|y| self.letter(x, y) == b'W'))
        };
        let path = self.path(|x, y| match self.letter(x, y) {
            b'W' => true,
            b'.' | b'K' => false,
            _ => !by_leg(x, y),
        });
        format!(
            r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="{left} {top} {width} {height}"><path shape-rendering="crispEdges" fill="currentColor" d="{path}"/></svg>"#
        )
    }

    /// The letter of a cell of the drawing.
    fn letter(&self, x: usize, y: usize) -> u8 {
        let cell = self.rows.get(y).and_then(|r| r.as_bytes().get(x));
        cell.copied().unwrap_or(b'.')
    }

    /// An SVG path around the wanted cells of the drawing, run by run.
    fn path(&self, wanted: impl Fn(usize, usize) -> bool) -> String {
        let (left, top) = (
            (self.grid - self.width()) / 2,
            (self.grid - self.rows.len()) / 2,
        );
        let mut path = String::new();
        for y in 0..self.rows.len() {
            let cells: Vec<bool> = (0..self.width()).map(|x| wanted(x, y)).collect();
            let mut x = left;
            for run in cells.chunk_by(|a, b| a == b) {
                if run[0] {
                    let _ = write!(path, "M{x} {}h{}v1h-{1}z", top + y, run.len());
                }
                x += run.len();
            }
        }
        path
    }
}

/// The app's icon as a Windows `.ico` file, in every size where the cells stay whole.
pub fn ico() -> Vec<u8> {
    let sizes = [16, 32, 64, 128, 256];
    let mut file = vec![0, 0, 1, 0, sizes.len() as u8, 0];
    let mut pictures = Vec::new();
    for size in sizes {
        let sprite = if size < 32 { &LEAP_SMALL } else { &LEAP };
        let picture = sprite.ico_picture(size);
        let at = 6 + 16 * sizes.len() + pictures.len();
        // 256 is written as 0.
        file.extend([size as u8, size as u8, 0, 0, 1, 0, 32, 0]);
        file.extend((picture.len() as u32).to_le_bytes());
        file.extend((at as u32).to_le_bytes());
        pictures.extend(picture);
    }
    file.extend(pictures);
    file
}

fn hex([r, g, b]: Rgb) -> String {
    format!("#{r:02x}{g:02x}{b:02x}")
}

/// How much of a pixel the tile covers (0 to 255), from 8 x 8 points in it.
fn tile_cover(x: usize, y: usize, size: usize) -> u8 {
    const POINTS: usize = 8;
    // How far a point is past the straight part of the tile's side, towards its corner.
    let past = |pixel: usize, i: usize| {
        let at = (pixel as f64 + (i as f64 + 0.5) / POINTS as f64) / size as f64;
        ((at - 0.5).abs() - (0.5 - MARGIN - RADIUS)).max(0.0)
    };
    let inside = (0..POINTS * POINTS)
        .filter(|i| past(x, i % POINTS).hypot(past(y, i / POINTS)) <= RADIUS)
        .count();
    (inside * 255 / (POINTS * POINTS)) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drawings_are_even_and_known() {
        for sprite in [&LEAP, &LEAP_SMALL, &INVADER] {
            for row in sprite.rows {
                assert_eq!(row.len(), sprite.width(), "{row}");
                assert!(
                    row.bytes().all(|c| c == b'.' || colour(c).is_some()),
                    "{row}"
                );
            }
        }
    }

    #[test]
    fn every_cell_is_one_flat_square_at_every_size() {
        for size in [32, 64, 128, 256, 512, 1024] {
            let (pixels, cell) = (LEAP.render(size), size / LEAP.grid);
            let rgb = |x: usize, y: usize| &pixels[(y * size + x) * 4..][..3];
            for y in 0..size {
                for x in 0..size {
                    assert_eq!(
                        rgb(x, y),
                        rgb(x / cell * cell, y / cell * cell),
                        "size {size} at {x}, {y}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_drawing_stays_on_the_tile() {
        for (sprite, size) in [(&LEAP, 32), (&LEAP_SMALL, 16)] {
            for (x, y) in (0..size * size).map(|i| (i % size, i / size)) {
                if sprite.cell(x, y).is_some() {
                    assert_eq!(tile_cover(x, y, size), 255, "{x}, {y} at {size}");
                }
            }
            assert_eq!(tile_cover(0, 0, size), 0);
        }
    }

    #[test]
    fn the_windows_icon_holds_the_same_pictures() {
        let file = ico();
        let number = |at: usize| u32::from_le_bytes(file[at..at + 4].try_into().unwrap()) as usize;
        assert_eq!(file[..6], [0, 0, 1, 0, 5, 0]);
        let mut end = 6 + 5 * 16;
        for (i, size) in [16, 32, 64, 128, 256].into_iter().enumerate() {
            let entry = 6 + i * 16;
            assert_eq!(file[entry], (size % 256) as u8);
            assert_eq!(number(entry + 12), end);
            assert_eq!(number(end + 4), size);
            assert_eq!(number(end + 8), 2 * size);
            // A pixel in the middle, counted from the bottom.
            let sprite = if size == 16 { &LEAP_SMALL } else { &LEAP };
            let (x, y) = (size / 2, size / 2 + size / 8);
            let from = (y * size + x) * 4;
            let [r, g, b, a] = sprite.render(size)[from..from + 4] else {
                unreachable!()
            };
            let at = end + 40 + ((size - 1 - y) * size + x) * 4;
            assert_eq!(file[at..at + 4], [b, g, r, a]);
            end += number(entry + 8);
        }
        assert_eq!(end, file.len());
    }

    /// The logos in `docs` are this icon; `cargo run -p algo-app --example icon` writes them again.
    #[test]
    fn the_logos_in_the_docs_are_up_to_date() {
        for (file, svg) in [
            (include_str!("../../../docs/logo.svg"), LEAP.svg(true)),
            (
                include_str!("../../../docs/logo-mono.svg"),
                LEAP.one_colour_svg(),
            ),
        ] {
            assert_eq!(file.trim_end(), svg);
        }
    }
}
