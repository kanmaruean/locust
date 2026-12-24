//! AutoCAD colour indices.

/// The colour of an entity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Ink {
    /// Its layer's.
    #[default]
    ByLayer,
    /// That of the insert its block is put on the drawing with.
    ByBlock,
    /// An index of its own, 1 to 255.
    Index(u8),
}

/// What the lines of an entity look like where that is not as its layer says.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Pen {
    pub linetype: Option<super::Linetype>,
    /// Thickness on paper in hundredths of a millimetre.
    pub lineweight: Option<u16>,
}

/// The screen colour of an index, as red, green and blue. 7 is white (black on paper).
pub fn index_rgb(index: u8) -> [u8; 3] {
    match index {
        1 => [255, 0, 0],
        2 => [255, 255, 0],
        3 => [0, 255, 0],
        4 => [0, 255, 255],
        5 => [0, 0, 255],
        6 => [255, 0, 255],
        0 | 7 | 255 => [255, 255, 255],
        8 => [128, 128, 128],
        9 => [192, 192, 192],
        250 => [51, 51, 51],
        251 => [80, 80, 80],
        252 => [105, 105, 105],
        253 => [130, 130, 130],
        254 => [190, 190, 190],
        // 24 hues, 15 degrees apart; each in five shades, plain and half mixed with white.
        _ => {
            let hue = f64::from(index / 10 - 1) / 4.0;
            let shade = [1.0, 0.65, 0.5, 0.3, 0.15][usize::from(index % 10 / 2)];
            let pale = index % 2 == 1;
            [5.0, 3.0, 1.0].map(|n: f64| {
                let k = (n + hue) % 6.0;
                let full = 1.0 - k.min(4.0 - k).clamp(0.0, 1.0);
                (255.0 * shade * if pale { 0.5 + 0.5 * full } else { full }) as u8
            })
        }
    }
}

/// The colour an index is plotted in on white paper: its own, but black for 7. 255 is white, which
/// covers what lies under it.
pub(super) fn plotted_rgb(index: u8) -> [u8; 3] {
    if index == 7 { [0; 3] } else { index_rgb(index) }
}

/// The index nearest a colour, for files that can't hold true colours. Black gives 7, which is
/// black on paper.
pub fn nearest_index(rgb: [u8; 3]) -> u8 {
    if rgb == [0; 3] {
        return 7;
    }
    let off = |i: &u8| -> i32 {
        index_rgb(*i).into_iter().zip(rgb).map(|(a, b)| (i32::from(a) - i32::from(b)).pow(2)).sum()
    };
    (1..=254).min_by_key(off).unwrap_or(7)
}
