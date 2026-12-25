//! Giving a drawing the layers of an office: colour, line type and thickness from a drawing that
//! has them, by name, and Locust's own layers moved onto them.

use std::collections::HashMap;
use std::sync::Arc;

use super::blocks::Block;
use super::layouts::edge_layer;
use super::{Drawing, Entity, Ink, Layer, Pen, Shape, bad, layer_name, matches_name};
use crate::error::Result;

/// What to change about the layers of a drawing.
#[derive(Debug, Clone, Default)]
pub struct Relayer<'a> {
    /// Layers named like one of these look like it.
    pub like: &'a [Layer],
    /// Layers and the one each goes onto. `*` stands for any letters in the first; of several that
    /// fit, the first counts.
    pub moves: Vec<(String, String)>,
    /// Thickness of the layers `like` doesn't have, in hundredths of a millimetre on paper.
    pub lineweight: Option<u16>,
    /// What looks different on its new layer keeps its colour, line type and thickness as its own.
    pub keep_look: bool,
    /// The layers of `like` that nothing lies on are added too.
    pub add_all: bool,
}

impl Relayer<'_> {
    /// Which of the moves a layer makes, and to where.
    fn goes_to(&self, layer: &str) -> Option<(usize, &String)> {
        self.moves.iter().enumerate().find(|(_, (from, _))| matches_name(from, layer)).map(|(k, (_, to))| (k, to))
    }
}

/// The layers and blocks met so far.
struct Work<'a> {
    by: &'a Relayer<'a>,
    /// Which of the moves found a layer.
    moved: Vec<bool>,
    blocks: HashMap<*const Block, Arc<Block>>,
}

impl Work<'_> {
    /// What becomes of a layer. Layer 0 of a block stays: it is whatever the block is put on.
    fn layer(&mut self, old: &Layer, in_block: bool) -> Layer {
        let name = match self.by.goes_to(&old.name) {
            Some((k, to)) if !(in_block && old.name == "0") => {
                self.moved[k] = true;
                to.clone()
            }
            _ => old.name.clone(),
        };
        match self.by.like.iter().find(|l| l.name.eq_ignore_ascii_case(&name)) {
            // Hidden or not is this drawing's own business, and so are its letters.
            Some(l) => Layer { frozen: old.frozen, off: old.off, letters: old.letters, ..l.clone() },
            None => Layer { name, lineweight: self.by.lineweight.unwrap_or(old.lineweight), ..old.clone() },
        }
    }

    /// The new layers, and where each of the old ones is among them.
    fn layers(&mut self, old: &[Layer], in_block: bool) -> (Vec<Layer>, Vec<usize>) {
        let mut out: Vec<Layer> = Vec::new();
        let place = old.iter().map(|l| {
            let new = self.layer(l, in_block);
            out.iter().position(|o| o.name.eq_ignore_ascii_case(&new.name)).unwrap_or_else(|| {
                out.push(new);
                out.len() - 1
            })
        });
        let place = place.collect();
        (out, place)
    }

    fn drawing(&mut self, d: &Drawing, in_block: bool) -> Drawing {
        let (layers, place) = self.layers(&d.layers, in_block);
        let entities = d.entities.iter().map(|e| {
            let (was, is) = (&d.layers[e.layer], &layers[place[e.layer]]);
            // Several layers can have become one: texts keep the letters they had.
            let letters = d.letters_on(e, is);
            let mut new = Entity { layer: place[e.layer], letters, ..e.clone() };
            if let Shape::Insert(i) = &mut new.shape {
                let new = self.block(&i.block);
                for a in i.own.iter_mut().filter_map(|o| o.1.as_mut()) {
                    let was = &i.block.drawing.layers[a.layer];
                    let name = self.layer(was, true).name;
                    a.layer = new.drawing.layers.iter().position(|l| l.name.eq_ignore_ascii_case(&name)).unwrap_or(0);
                }
                i.block = new;
            }
            if self.by.keep_look && !(in_block && was.name == "0") {
                if e.ink == Ink::ByLayer && was.color != is.color {
                    new.ink = Ink::Index(was.color);
                }
                new.pen = Pen {
                    linetype: e.pen.linetype.or((was.linetype != is.linetype).then_some(was.linetype)),
                    lineweight: e.pen.lineweight.or((was.lineweight != is.lineweight).then_some(was.lineweight)),
                    ..e.pen
                };
            }
            new
        });
        let entities = entities.collect();
        Drawing { layers, entities, layouts: Vec::new(), ..d.clone() }
    }

    fn block(&mut self, b: &Arc<Block>) -> Arc<Block> {
        // The layers of a referenced file are the file's.
        if b.link.is_some() {
            return Arc::clone(b);
        }
        if let Some(done) = self.blocks.get(&Arc::as_ptr(b)) {
            return Arc::clone(done);
        }
        let inside = self.drawing(&b.drawing, true);
        let mut attributes = b.attributes.clone();
        for a in &mut attributes {
            let was = &b.drawing.layers[a.layer];
            let name = self.layer(was, true).name;
            a.layer = inside.layers.iter().position(|l| l.name.eq_ignore_ascii_case(&name)).unwrap_or(0);
            let is = inside.layers.get(a.layer).map_or(was.letters, |l| l.letters);
            a.letters = a.letters.or((was.letters != is).then_some(was.letters));
        }
        let new = Arc::new(Block::new(b.name.clone(), b.base, inside, attributes).showing(b.side.clone()));
        self.blocks.insert(Arc::as_ptr(b), Arc::clone(&new));
        new
    }
}

impl Drawing {
    /// The same drawing on other layers, or on layers that look otherwise: also in its blocks and on
    /// its sheets. External references stay as they are.
    pub fn relayered(&self, by: &Relayer) -> Result<Self> {
        for (from, to) in &by.moves {
            if layer_name(to) != *to {
                return Err(bad(format!("'{to}' can't be the name of a layer; '{}' can", layer_name(to))));
            }
            let has = |layers: &[Layer]| layers.iter().any(|l| l.name.eq_ignore_ascii_case(to));
            if !by.like.is_empty() && !has(by.like) && !has(&self.layers) {
                return Err(bad(format!("'{from}={to}': there is no layer '{to}' in `like`; it has {}", some_names(by.like))));
            }
        }
        let mut work = Work { by, moved: vec![false; by.moves.len()], blocks: HashMap::new() };
        let mut out = work.drawing(self, false);
        let moved = |l: Layer| by.goes_to(&l.name).map(|(_, to)| (l.name, to.clone()));
        let gone: Vec<(String, String)> = self.all_layers().into_iter().filter_map(moved).collect();
        if by.add_all {
            // Those of references in that file are no layers of this one.
            by.like.iter().filter(|l| !l.name.contains('|')).for_each(|l| {
                out.layer(l.clone());
            });
        }
        out.layouts = self.layouts.clone();
        for layout in &mut out.layouts {
            layout.sheet = work.drawing(&layout.sheet, false);
            if let Some(lineweight) = by.lineweight.filter(|_| layout.viewports.iter().any(|v| v.border)) {
                let edge = edge_layer(true, |n| layout.sheet.layers.iter().find(|l| l.name.eq_ignore_ascii_case(n)));
                layout.sheet.layer(Layer { lineweight, ..edge });
            }
            for view in &mut layout.viewports {
                // What was hidden stays hidden on its new layer.
                for (from, to) in &gone {
                    if view.hides(from) && !view.hides(to) {
                        view.frozen.push(to.clone());
                    }
                }
                if let Some((_, to)) = view.edge.as_ref().and_then(|e| gone.iter().find(|(from, _)| from.eq_ignore_ascii_case(e))) {
                    view.edge = Some(to.clone());
                }
                view.frozen.retain(|name| !gone.iter().any(|(from, to)| from.eq_ignore_ascii_case(name) && !to.eq_ignore_ascii_case(name)));
            }
        }
        if let Some(k) = work.moved.iter().position(|m| !m) {
            let own: Vec<Layer> = self.layer_table().into_iter().filter(|l| !l.name.contains('|')).collect();
            let (from, to) = &by.moves[k];
            return Err(bad(format!("'{from}={to}' moves nothing: there is no such layer; the drawing has {}", some_names(&own))));
        }
        Ok(out)
    }

    /// The layers of the drawing, its blocks and its sheets, by their names in a file, each once.
    pub fn layer_table(&self) -> Vec<Layer> {
        let sheets = self.layouts.iter().flat_map(|l| l.sheet.all_layers());
        let mut out = Self::default();
        self.all_layers().into_iter().chain(sheets).for_each(|l| {
            out.layer(l);
        });
        out.layers
    }
}

/// The names of the first layers, for messages.
fn some_names(layers: &[Layer]) -> String {
    let names: Vec<&str> = layers.iter().take(40).map(|l| l.name.as_str()).collect();
    let more = layers.len() - names.len();
    format!("{}{}", names.join(", "), if more > 0 { format!(" and {more} more") } else { String::new() })
}

#[cfg(test)]
mod tests {
    use super::super::{Align, Insert, Layout, Letters, Linetype, Paper, VAlign, Viewport};
    use super::*;
    use glam::DVec2;

    fn line(d: &mut Drawing, layer: Layer) {
        let layer = d.layer(layer);
        d.push(layer, Shape::Line(DVec2::ZERO, DVec2::X));
    }

    fn look(l: &Layer) -> (&str, u8, u16) {
        (&l.name, l.color, l.lineweight)
    }

    /// A drawing with a block on it and a sheet, as Locust makes them.
    fn set() -> Drawing {
        let mut inside = Drawing { plot_scale: 1.0, ..Drawing::default() };
        line(&mut inside, Layer::new("0", 7, Linetype::Continuous, 25));
        line(&mut inside, Layer::new("VISIBLE", 7, Linetype::Continuous, 35));
        let block = Arc::new(Block::new("CAB", DVec2::ZERO, inside, Vec::new()));
        let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
        line(&mut d, Layer::new("CONDUIT", 1, Linetype::Dashed, 25));
        line(&mut d, Layer::new("VISIBLE", 7, Linetype::Continuous, 35));
        let on = d.layer(Layer::new("AV-RACK", 7, Linetype::Continuous, 35));
        for x in [0.0, 5.0] {
            d.push(on, Shape::Insert(Insert::new(Arc::clone(&block), DVec2::new(x, 0.0))));
        }
        let mut sheet = Drawing { plot_scale: 1.0, ..Drawing::default() };
        line(&mut sheet, Layer::new("BORDER", 7, Linetype::Continuous, 70));
        let view = Viewport {
            at: DVec2::ZERO, size: DVec2::splat(100.0), look_at: DVec2::ZERO, scale: 50.0, turn: 0.0,
            frozen: vec!["CONDUIT".into(), "PLAN|*".into()], border: false, edge: None,
        };
        d.layouts = vec![Layout { name: "AV-01".into(), paper: Paper::from_name("A3").unwrap(), sheet, viewports: vec![view], plotting: None }];
        d
    }

    #[test]
    fn a_drawing_takes_the_layers_of_an_office() {
        let like = [
            Layer::new("Office-Lines", 3, Linetype::Continuous, 5),
            Layer::new("av-rack", 5, Linetype::Hidden, 5),
            Layer::new("BORDER", 8, Linetype::Continuous, 5),
        ];
        let moves = vec![("CONDUIT".to_string(), "Office-Lines".to_string()), ("VIS*".into(), "Office-Lines".into())];
        let by = Relayer { like: &like, moves, lineweight: Some(9), ..Relayer::default() };
        let d = set().relayered(&by).unwrap();
        assert_eq!(d.layers.iter().map(look).collect::<Vec<_>>(), [("Office-Lines", 3, 5), ("av-rack", 5, 5)]);
        assert_eq!(d.layers[1].linetype, Linetype::Hidden);
        assert_eq!(d.entities.iter().map(|e| e.layer).collect::<Vec<_>>(), [0, 0, 1, 1]);
        assert!(d.entities.iter().all(|e| e.pen == Pen::default() && e.ink == Ink::ByLayer));

        let blocks = d.blocks();
        assert_eq!(blocks.len(), 1, "one block, still used twice");
        let inside = &blocks[0].drawing;
        assert_eq!(inside.layers.iter().map(look).collect::<Vec<_>>(), [("0", 7, 9), ("Office-Lines", 3, 5)]);

        assert_eq!(look(&d.layouts[0].sheet.layers[0]), ("BORDER", 8, 5));
        assert_eq!(d.layouts[0].viewports[0].frozen, ["PLAN|*", "Office-Lines"]);
        assert_eq!((d.plot_scale, d.bounds()), (50.0, set().bounds()));
    }

    #[test]
    fn texts_keep_their_letters_on_a_shared_layer() {
        let mut d = Drawing::default();
        for (name, bold) in [("HEAD", true), ("BODY", false)] {
            let plain = Layer::new(name, 7, Linetype::Continuous, 25);
            let layer = d.layer(Layer { letters: Letters { bold, ..plain.letters }, ..plain });
            let text = Shape::Text { at: DVec2::ZERO, height: 2.5, text: name.into(), angle: 0.0, align: Align::Left, valign: VAlign::Middle };
            d.push(layer, text);
        }
        let by = Relayer { moves: vec![("*".into(), "NOTES".into())], ..Relayer::default() };
        let d = d.relayered(&by).unwrap();
        assert_eq!(d.layers.len(), 1);
        let bold = |k: usize| d.entities[k].letters.unwrap_or(d.layers[0].letters).bold;
        assert!(bold(0) && !bold(1));
    }

    #[test]
    fn the_borders_of_viewports_get_the_thickness_too() {
        let mut d = set();
        d.layouts[0].viewports[0].border = true;
        let d = d.relayered(&Relayer { lineweight: Some(5), ..Relayer::default() }).unwrap();
        let seen = d.sheet_view(0).unwrap();
        assert!(seen.layers.iter().any(|l| l.name == "VIEWPORT-BORDERS" && l.lineweight == 5));
        assert_eq!(seen.layers.iter().filter(|l| l.name.starts_with("VIEWPORT-BORDERS")).count(), 1);
    }

    #[test]
    fn all_layers_of_the_office_can_be_added() {
        let like = ["ONE", "AV-RACK", "PLAN|WALLS"].map(|n| Layer::new(n, 3, Linetype::Continuous, 5));
        let d = set().relayered(&Relayer { like: &like, add_all: true, ..Relayer::default() }).unwrap();
        assert_eq!(d.layers.iter().map(|l| l.name.as_str()).collect::<Vec<_>>(), ["CONDUIT", "VISIBLE", "AV-RACK", "ONE"]);
    }

    #[test]
    fn what_a_viewport_hides_stays_hidden() {
        let mut d = set();
        d.layouts[0].viewports[0].frozen = vec!["AV-*".into()];
        let by = Relayer { moves: vec![("AV-RACK".into(), "EQUIPMENT".into()), ("CONDUIT".into(), "LOW".into())], ..Relayer::default() };
        let d = d.relayered(&by).unwrap();
        assert_eq!(d.layouts[0].viewports[0].frozen, ["AV-*", "EQUIPMENT"]);
    }

    #[test]
    fn what_looks_different_can_keep_its_look() {
        let like = [Layer::new("OFFICE", 1, Linetype::Continuous, 5)];
        let by = Relayer { like: &like, moves: vec![("CONDUIT".into(), "OFFICE".into()), ("VISIBLE".into(), "OFFICE".into())], keep_look: true, ..Relayer::default() };
        let d = set().relayered(&by).unwrap();
        assert_eq!(d.entities[0].ink, Ink::ByLayer, "red on red");
        assert_eq!(d.entities[0].pen, Pen { linetype: Some(Linetype::Dashed), lineweight: Some(25), ..Pen::default() });
        assert_eq!((d.entities[1].ink, d.entities[1].pen), (Ink::Index(7), Pen { linetype: None, lineweight: Some(35), ..Pen::default() }));
    }

    #[test]
    fn wrong_names_are_told() {
        let like = [Layer::new("OFFICE", 1, Linetype::Continuous, 5)];
        let error = |from: &str, to: &str| {
            let by = Relayer { like: &like, moves: vec![(from.into(), to.into())], ..Relayer::default() };
            set().relayered(&by).unwrap_err().to_string()
        };
        assert!(error("CONDUIT", "OFICE").contains("no layer 'OFICE' in `like`; it has OFFICE"));
        assert!(error("CONDIUT", "OFFICE").contains("moves nothing: there is no such layer; the drawing has CONDUIT, VISIBLE, AV-RACK, 0, BORDER"));
        assert!(error("CONDUIT", "A/B").contains("'A_B' can"));
    }
}
