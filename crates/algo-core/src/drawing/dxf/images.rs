//! Pictures: an `IMAGE` wherever one is put, and once for each file an `IMAGEDEF` with its path.
//! The picture itself stays in its own file, which has to lie where the path says.

use std::cell::{Cell, RefCell};
use std::io::Write;
use std::sync::Arc;

use glam::DVec2;

use super::{Dxf, ROOT};
use crate::drawing::image::picture_file;
use crate::drawing::{Drawing, Image, Picture, layer_name};
use crate::error::Result;

/// The picture files a DXF names, and the pictures put on it so far.
#[derive(Default)]
pub(super) struct Pictures {
    files: Vec<Arc<Image>>,
    /// Handle of the first file's `IMAGEDEF`; the others follow, then the dictionary of all of them
    /// and the settings.
    first: Cell<u32>,
    placed: RefCell<Vec<Placed>>,
}

/// An `IMAGE` entity: its file, its handle, and that of the object that ties the two together.
struct Placed {
    file: usize,
    entity: u32,
    reactor: u32,
}

impl Pictures {
    pub fn of(drawing: &Drawing) -> Result<Self> {
        Ok(Self { files: drawing.pictures()?, ..Self::default() })
    }

    /// Take handles from `first` on; returns the next free one.
    pub fn number(&self, first: u32) -> u32 {
        self.first.set(first);
        if self.files.is_empty() { first } else { first + self.files.len() as u32 + 2 }
    }

    fn dictionary(&self) -> u32 {
        self.first.get() + self.files.len() as u32
    }

    /// Entries for the file's root dictionary; none without pictures.
    pub fn dictionaries(&self) -> Vec<(&'static str, u32)> {
        let all = [("ACAD_IMAGE_DICT", self.dictionary()), ("ACAD_IMAGE_VARS", self.dictionary() + 1)];
        all.into_iter().filter(|_| !self.files.is_empty()).collect()
    }
}

impl<W: Write> Dxf<'_, W> {
    pub(super) fn picture(&mut self, layer: &str, p: &Picture) -> Result<()> {
        let pictures = &self.tables.pictures;
        let file = picture_file(&pictures.files, &p.image).unwrap_or_default();
        let [w, h] = p.image.pixels.map(f64::from);
        let entity = self.entity("IMAGE", layer, "AcDbRasterImage")?;
        let reactor = self.free();
        self.put(90, 0)?;
        self.at3(10, p.at.extend(0.0))?;
        // The size and direction of one pixel, in full precision: there are thousands of them.
        for (code, v) in [(11, p.across / w), (12, p.up / h)] {
            for (more, x) in [(0, v.x), (10, v.y), (20, 0.0)].map(|(more, x)| (more, x + 0.0)) {
                self.put(code + more, format_args!("{x:?}"))?;
            }
        }
        self.at(13, DVec2::new(w, h))?;
        self.handle(340, pictures.first.get() + file as u32)?;
        // Shown, also when turned; 8 lets the paper through where the picture is clear.
        let clear = p.look.map_or_else(|| p.image.is_transparent(), |l| l.clear);
        let part = p.window.and_then(|w| p.pixels_of(w));
        self.put(70, 3 + if part.is_some() { 4 } else { 0 } + if clear { 8 } else { 0 })?;
        self.put(280, part.is_some() as u8)?;
        self.put(281, p.look.map_or(50, |l| l.brightness.min(100)))?;
        self.put(282, p.look.map_or(50, |l| l.contrast.min(100)))?;
        self.put(283, p.fade.min(100))?;
        self.handle(360, reactor)?;
        // Its outline, from the middle of the first pixel's corner, or what a file has left of it.
        let [lo, hi] = part.unwrap_or([DVec2::splat(-0.5), DVec2::new(w - 0.5, h - 0.5)]);
        self.put(71, 1)?;
        self.put(91, 2)?;
        self.at(14, lo)?;
        self.at(14, hi)?;
        pictures.placed.borrow_mut().push(Placed { file, entity, reactor });
        Ok(())
    }

    /// The classes AutoCAD wants declared for what isn't built into it.
    pub(super) fn picture_classes(&mut self) -> Result<()> {
        if self.tables.pictures.files.is_empty() {
            return Ok(());
        }
        for (name, class, flags, entity) in [
            ("IMAGE", "AcDbRasterImage", 2175, 1),
            ("IMAGEDEF", "AcDbRasterImageDef", 0, 0),
            ("IMAGEDEF_REACTOR", "AcDbRasterImageDefReactor", 1, 0),
            ("RASTERVARIABLES", "AcDbRasterVariables", 0, 0),
        ] {
            self.put(0, "CLASS")?;
            self.put(1, name)?;
            self.put(2, class)?;
            self.put(3, "ISM")?;
            self.put(90, flags)?;
            self.put(280, 0)?;
            self.put(281, entity)?;
        }
        Ok(())
    }

    /// The start of an object owned by `owner`, which is told when it changes, with `more`.
    fn object(&mut self, kind: &str, handle: u32, owner: u32, more: &[u32], class: &str) -> Result<()> {
        self.put(0, kind)?;
        self.handle(5, handle)?;
        self.put(102, "{ACAD_REACTORS")?;
        self.handle(330, owner)?;
        more.iter().try_for_each(|h| self.handle(330, *h))?;
        self.put(102, "}")?;
        self.handle(330, owner)?;
        self.put(100, class)
    }

    /// The files' dictionary and definitions, the ties to where they are put, and the settings: no
    /// frames round pictures, on screen or plotted.
    pub(super) fn picture_objects(&mut self) -> Result<()> {
        let pictures = &self.tables.pictures;
        if pictures.files.is_empty() {
            return Ok(());
        }
        let dictionary = pictures.dictionary();
        let mut names: Vec<String> = Vec::new();
        for file in &pictures.files {
            let wanted = super::dxf_text(&layer_name(&file.name));
            let mut name = wanted.clone();
            for k in 2.. {
                if !names.iter().any(|n| n.eq_ignore_ascii_case(&name)) {
                    break;
                }
                name = format!("{wanted}_{k}");
            }
            names.push(name);
        }
        let entries: Vec<(&str, u32)> = names.iter().map(String::as_str).zip(pictures.first.get()..).collect();
        self.dictionary(dictionary, ROOT, &entries)?;
        let placed = pictures.placed.borrow();
        for (i, file) in pictures.files.iter().enumerate() {
            let ties: Vec<u32> = placed.iter().filter(|p| p.file == i).map(|p| p.reactor).collect();
            let [w, h] = file.pixels.map(f64::from);
            self.object("IMAGEDEF", entries[i].1, dictionary, &ties, "AcDbRasterImageDef")?;
            self.put(90, 0)?;
            self.put(1, super::dxf_text(&file.path))?;
            self.at(10, DVec2::new(w, h))?;
            // One pixel's usual size, for pictures put in by hand: the whole 1 mm wide.
            self.at(11, DVec2::splat(1.0 / w))?;
            self.put(280, 1)?;
            self.put(281, 0)?;
        }
        for p in placed.iter() {
            self.put(0, "IMAGEDEF_REACTOR")?;
            self.handle(5, p.reactor)?;
            self.handle(330, p.entity)?;
            self.put(100, "AcDbRasterImageDefReactor")?;
            self.put(90, 2)?;
            self.handle(330, p.entity)?;
        }
        self.object("RASTERVARIABLES", dictionary + 1, ROOT, &[], "AcDbRasterVariables")?;
        self.put(90, 0)?;
        self.put(70, 0)?;
        self.put(71, 1)?;
        self.put(72, 1)
    }
}
