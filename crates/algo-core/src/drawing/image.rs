//! Pictures on drawings: logos and watermarks. A DXF file can't hold a picture, only its path, so
//! the picture's own file goes with it.

use std::sync::Arc;

use glam::DVec2;

/// A picture file.
#[derive(Debug, Clone, PartialEq)]
pub struct Image {
    pub name: String,
    /// Where CAD programs look for it: absolute, or relative to where the drawing is saved.
    pub path: String,
    /// The file as it is.
    pub file: Vec<u8>,
    /// Width and height in pixels.
    pub pixels: [u32; 2],
    /// Its pixels, row by row from the top: red, green, blue and opacity.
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
}

impl Picture {
    /// Its four corners, counterclockwise from the lower left.
    pub fn corners(&self) -> [DVec2; 4] {
        [self.at, self.at + self.across, self.at + self.across + self.up, self.at + self.up]
    }
}
