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
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Pen {
    pub linetype: Option<super::Linetype>,
    /// Thickness on paper in hundredths of a millimetre.
    pub lineweight: Option<u16>,
    /// Its thickness is left to the CAD program, as [`super::Layer::usual_weight`] says.
    pub usual_weight: bool,
    /// Its line type is that of the insert its block is put on the drawing with, and so is its thickness.
    pub linetype_by_block: bool,
    pub weight_by_block: bool,
    /// How much longer its dashes are than its line type has them, where a file says so.
    pub dashes: Option<f64>,
    /// And that is times as long as the drawing that shows it has all dashes of files: what files say
    /// of single entities.
    pub counted: bool,
}

impl Pen {
    /// How much longer than `linetype` has them its dashes are on paper, where no sheet says how long
    /// those of files are.
    pub(super) fn longer(&self, linetype: super::Linetype) -> f64 {
        match linetype {
            super::Linetype::Own(l) if self.goes_by_sheet(linetype) => l.usual,
            _ => self.dashes.unwrap_or(1.0),
        }
    }

    /// Its dashes and, below zero, gaps in mm on paper; none where they are too fine to be told from
    /// a line.
    pub(super) fn dashed(&self, linetype: super::Linetype) -> Vec<f64> {
        const FINEST: f64 = 0.01;
        let longer = self.longer(linetype);
        let all: Vec<f64> = linetype.pattern().iter().map(|x| x * longer).collect();
        if all.iter().map(|x| x.abs()).sum::<f64>() < FINEST { Vec::new() } else { all }
    }

    /// Whether the sheet it is seen on says how long its dashes are.
    pub(super) fn goes_by_sheet(&self, linetype: super::Linetype) -> bool {
        self.counted || self.dashes.is_none() && matches!(linetype, super::Linetype::Own(_))
    }

    /// What the entities of a layer have when they say nothing else.
    pub(super) fn of(layer: &super::Layer) -> Self {
        let (linetype, lineweight) = (Some(layer.linetype), Some(layer.lineweight));
        Self { linetype, lineweight, usual_weight: layer.usual_weight, ..Self::default() }
    }

    /// What it is in a block put on the drawing with the pen `host`; `layer` is that of the insert's
    /// layer, where the entity lies on another.
    pub(super) fn in_block(self, host: Self, layer: Option<Self>) -> Self {
        let mut out = Self { linetype_by_block: false, weight_by_block: false, ..self };
        if self.linetype_by_block {
            out.linetype = host.linetype.or(layer.and_then(|l| l.linetype));
            out.linetype_by_block = host.linetype_by_block;
        }
        if self.weight_by_block {
            out.lineweight = host.lineweight.or(layer.and_then(|l| l.lineweight));
            out.usual_weight = host.usual_weight || host.lineweight.is_none() && layer.is_some_and(|l| l.usual_weight);
            out.weight_by_block = host.weight_by_block;
        }
        out
    }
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

/// An index on white paper where it has to read well: the named ones a little darker than on screen,
/// black for 7, grey for white. `plotted` gives them as they come out of a plotter instead.
pub(super) fn paper_rgb(index: u8, plotted: bool) -> [u8; 3] {
    match index {
        i if plotted => plotted_rgb(i),
        2 => [0xc8, 0xa8, 0x00],
        3 => [0x00, 0xa0, 0x00],
        4 => [0x00, 0xa0, 0xa0],
        6 => [0xc0, 0x00, 0xc0],
        7 => [0x00; 3],
        9 => [0xa0; 3],
        0 | 255 => [0x60; 3],
        i => index_rgb(i),
    }
}

/// The index nearest a colour, for files that can't hold true colours. 7 stands for black, which it is
/// on paper, and never for white: that is 255, in which CAD programs plot nothing.
pub fn nearest_index(rgb: [u8; 3]) -> u8 {
    let off = |i: &u8| -> i32 {
        plotted_rgb(*i).into_iter().zip(rgb).map(|(a, b)| (i32::from(a) - i32::from(b)).pow(2)).sum()
    };
    (1..=255).min_by_key(off).unwrap_or(7)
}
