//! What sheets hold, kept the way the file has it so that it can be written again: texts with their
//! formatting, attributes and pictures.

use std::sync::Arc;

use glam::{DVec2, DVec3};

use super::build::{Build, Look, Place, Target, matched};
use super::pairs::{Item, points};
use super::tables::seen_through;
use super::texts::holds_font;
use crate::drawing::{
    Align, AttributeDef, Form, Image, Insert, Picture, PictureLook, Shape, StyledText, TextStyle, VAlign,
};

/// A picture file the drawing names.
#[derive(Debug, Clone)]
pub(super) struct PictureFile {
    pub path: String,
    pub pixels: [u32; 2],
}

impl<'a, 'f> Build<'a, 'f> {
    pub fn text_style(&self, i: &Item<'a, 'f>) -> Arc<TextStyle> {
        let name = self.letters.name(i.text(7).unwrap_or(b"Standard"));
        let known = self.tables.text_styles.get(&name.to_uppercase()).cloned();
        known.unwrap_or_else(|| Arc::new(TextStyle { name, font: "txt".into(), width: 1.0, ..TextStyle::default() }))
    }

    /// A text of the file, whose letters may be stored as others.
    pub fn styled(&self, at: DVec2, height: f64, angle: f64, style: Arc<TextStyle>, raw: &[u8], form: Form) -> StyledText {
        let keys = self.tables.styles.get(&style.name.to_uppercase()).is_some_and(|s| s.thai_keys) && !holds_font(raw);
        StyledText { at, height, angle, style, raw: self.letters.raw(raw), stored: Default::default(), form }.found_stored(keys)
    }

    /// `TEXT`, `ATTRIB` or `ATTDEF`, where it goes on the drawing.
    pub fn styled_line(&self, i: &Item<'a, 'f>, place: &Place) -> Option<StyledText> {
        let at = i.point(10)?;
        let height = i.real(40).filter(|h| *h > 0.0)?;
        let (across, up) = (i.flags(72), i.flags(if i.kind == "TEXT" { 73 } else { 74 }));
        let form = Form::Line {
            // Programs write any point here for texts that start at their left end.
            to: i.point(11).map(DVec3::truncate).filter(|_| across != 0 || up != 0),
            across,
            up,
            width: i.real(41).filter(|w| *w > 0.0).unwrap_or(1.0),
            oblique: i.real(51).unwrap_or(0.0),
            drawn: i.flags(71) & 6,
        };
        let angle = i.real(50).unwrap_or(0.0).to_radians();
        let text = self.styled(at.truncate(), height, angle, self.text_style(i), i.text(1).unwrap_or(b""), form);
        Some(text.transformed(&self.plane(i, place, at.z)))
    }

    /// `MTEXT` where it goes on the drawing; `None` for one seen from behind or aslant.
    fn styled_paragraph(&self, i: &Item<'a, 'f>, place: &Place) -> Option<StyledText> {
        let up = i.point(210).unwrap_or(DVec3::Z).normalize_or_zero();
        if up.z < 1.0 - 1e-9 {
            return None;
        }
        let at = i.point(10)?;
        let style = self.text_style(i);
        // The direction given last counts.
        let turned = i.pairs.iter().rev().find(|p| p.code == 50 || p.code == 11).map(|p| p.code);
        let angle = match (turned, i.point(11)) {
            (Some(11), Some(way)) => way.truncate().to_angle(),
            _ => i.real(50).unwrap_or(0.0).to_radians(),
        };
        let form = Form::Paragraph {
            width: i.real(41).unwrap_or(0.0).max(0.0),
            place: i.whole(71).unwrap_or(1).clamp(1, 9),
            spacing: (i.whole(73).unwrap_or(1).clamp(1, 2), i.real(44).filter(|k| *k > 0.0).unwrap_or(1.0)),
            tall: i.real(43),
        };
        let usual = if style.height > 0.0 { style.height } else { 1.0 };
        let height = i.real(40).filter(|h| *h > 0.0).unwrap_or(usual);
        let text = self.styled(at.truncate(), height, angle, style, &self.joined(i.pairs, &[3, 1]), form);
        Some(text.transformed(&self.normal_plane(DVec3::Z, place, at.z)))
    }

    /// Put a text on the drawing with all its formatting. False when it has to come in as a plain one.
    pub fn write_styled(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) -> bool {
        let text = if i.kind == "MTEXT" { self.styled_paragraph(i, place) } else { self.styled_line(i, place) };
        let Some(text) = text else { return i.kind != "MTEXT" };
        if i.kind == "MTEXT" && i.flags(90) & 3 != 0 {
            self.notes.count("# texts lose the colour behind them, which DXF 2000 has no place for");
        }
        self.note_stored(text.stored);
        if !text.words().trim().is_empty() {
            self.add(target, look, Shape::Styled(Box::new(text)));
        }
        true
    }

    /// The definition of an attribute as the file has it.
    pub fn styled_attribute(&self, i: &Item<'a, 'f>, place: &Place, layer: usize, look: Look) -> Option<AttributeDef> {
        let text = self.styled_line(i, place)?;
        Some(AttributeDef {
            prompt: self.letters.line(i.text(3).unwrap_or(b"")),
            default: text.raw.clone(),
            align: Align::Left,
            valign: VAlign::Base,
            angle: text.angle,
            layer,
            ink: look.ink,
            pen: Some(look.pen),
            invisible: i.flags(70) & 1 != 0,
            ..AttributeDef::new(self.letters.name(i.text(2).unwrap_or(b"")), text.at, text.height)
        })
        .map(|def| AttributeDef { styled: Some(Box::new(text)), ..def })
    }

    /// Give an insert its attributes just as they stand here.
    pub fn exact_values(&mut self, i: &Item<'a, 'f>, place: &Place, insert: &mut Insert, target: &Target) {
        let block = Arc::clone(&insert.block);
        let there = insert.transform(1.0);
        let back = there.inverse();
        let mut found = Vec::new();
        for a in &i.parts {
            let Some(look) = self.look(a, place, target) else { continue };
            let name = &self.tables.layers[look.layer].name;
            // The block has all layers its attributes lie on anywhere.
            let layer = block.drawing.layers.iter().position(|l| l.name.eq_ignore_ascii_case(name)).unwrap_or(0);
            found.extend(self.styled_attribute(a, place, layer, look));
        }
        let at = |def: &AttributeDef| def.styled.as_ref().map_or(def.at, |t| t.at);
        let tags: Vec<String> = block.attributes.iter().map(|d| d.tag.to_uppercase()).collect();
        let upper: Vec<String> = found.iter().map(|d| d.tag.to_uppercase()).collect();
        let texts: Vec<(&str, DVec2)> = upper.iter().zip(&found).map(|(tag, d)| (tag.as_str(), at(d))).collect();
        let places: Vec<[DVec2; 2]> = block.attributes.iter().map(|d| [there.transform_point2(at(d)); 2]).collect();
        let numbers = matched(&texts, &tags, &places);
        insert.values = block.attributes.iter().map(|d| (d.tag.clone(), String::new())).collect();
        insert.own = (0..tags.len()).filter(|n| !numbers.contains(&Some(*n))).map(|n| (n, None)).collect();
        let mut next = tags.len();
        for (def, n) in found.into_iter().zip(numbers) {
            let styled = def.styled.as_ref().map(|t| Box::new(t.transformed(&back)));
            match n {
                Some(n) => insert.values[n].1.clone_from(&def.default),
                None => insert.values.push((def.tag.clone(), def.default.clone())),
            }
            let n = n.unwrap_or_else(|| {
                next += 1;
                next - 1
            });
            insert.own.push((n, Some(AttributeDef { styled, ..def })));
        }
    }

    /// `IMAGE`: a picture, or an empty space for one whose file isn't at hand.
    pub fn picture(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        const SHOWN: i64 = 1;
        const CLEAR: i64 = 8;
        let handle = i.text(340).map(|h| self.letters.name(h).to_uppercase()).unwrap_or_default();
        let (Some(file), Some(at), Some(u), Some(v)) = (self.picture_files.get(&handle), i.point(10), i.point(11), i.point(12)) else {
            return self.notes.left_out("IMAGE without its file's name");
        };
        if i.flags(70) & SHOWN == 0 {
            return self.notes.count("# pictures that are turned off are left out");
        }
        let count = |code: i32, usual: u32| i.real(code).filter(|n| *n >= 1.0).unwrap_or(usual.into());
        let pixels = DVec2::new(count(13, file.pixels[0]), count(23, file.pixels[1]));
        let image = self.images.get(&handle).cloned().unwrap_or_else(|| {
            let name = |path: &str| path.rsplit(['/', '\\']).next().unwrap_or(path).trim().to_lowercase();
            let given = self.pictures.iter().find(|p| name(&p.path) == name(&file.path));
            Arc::new(match given {
                Some(p) => Image { path: file.path.clone(), ..Image::clone(p) },
                None => Image::missing(&file.path, [pixels.x as u32, pixels.y as u32]),
            })
        });
        self.images.insert(handle, Arc::clone(&image));
        let on = |p: DVec3| place.at.transform_vector3(p).truncate();
        let (across, up) = (on(u) * pixels.x, on(v) * pixels.y);
        // Transparency, which DXF 2000 has no place for, does the same to a picture as fading it.
        let fade = i.whole(283).unwrap_or(0).clamp(0, 100) as f64 / 100.0;
        let through = i.whole(440).and_then(seen_through).unwrap_or_else(|| self.tables.see_through.get(&look.layer).copied().unwrap_or(0.0));
        let mut picture = Picture {
            image,
            at: place.at.transform_point3(at).truncate(),
            across,
            up,
            fade: (100.0 * (1.0 - (1.0 - fade) * (1.0 - through))).round() as u8,
            window: None,
            look: Some(PictureLook {
                brightness: i.whole(281).unwrap_or(50).clamp(0, 100) as u8,
                contrast: i.whole(282).unwrap_or(50).clamp(0, 100) as u8,
                clear: i.flags(70) & CLEAR != 0,
                see_through: through > 0.0,
            }),
        };
        let cut: Vec<DVec2> = points(i.pairs, 14).into_iter().map(DVec3::truncate).collect();
        if i.flags(280) == 1 && cut.len() > 1 {
            let (lo, hi) = cut.iter().fold((cut[0], cut[0]), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
            let whole = lo.cmple(DVec2::splat(-0.5 + 1e-6)).all() && hi.cmpge(pixels - 0.5 - 1e-6).all();
            if !whole && (across.y != 0.0 || up.x != 0.0) {
                self.notes.count("# pictures that are turned and cut off are shown whole");
            } else if !whole {
                // Pixels count from the middle of the upper left one, down.
                let on = |x: f64, y: f64| picture.at + across * ((x + 0.5) / pixels.x) + up * (1.0 - (y + 0.5) / pixels.y);
                let (a, b) = (on(lo.x, hi.y), on(hi.x, lo.y));
                picture.window = Some([a.min(b), a.max(b)]);
                if i.whole(71) == Some(2) && cut.len() != 5 {
                    self.notes.count("# pictures cut to an outline are cut to the box around it");
                }
            }
        }
        self.add(target, look, Shape::Image(picture));
    }
}
