//! The layers, blocks and dimension styles a file needs, gathered before anything is written, so
//! that entities can name them and point to their handles.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;

use super::annotations::Style;
use super::fonts::Fonts;
use super::images::Pictures;
use super::{FIRST_FREE, dxf_text};
use crate::drawing::layouts::edge_layer;
use crate::drawing::{Block, Drawing, Layer, Letters, Linetype, Link, Shape, host_layer, layer_name};

/// A layer of the file.
pub(super) struct FileLayer {
    /// As the file has it: `PLAN|WALLS` for one of the external reference `PLAN`.
    pub name: String,
    /// The name it goes by in the drawing, which viewports freeze it by.
    pub host: String,
    pub layer: Layer,
    pub handle: u32,
    /// Belongs to an external reference.
    pub linked: bool,
}

/// A block of the file.
pub(super) struct FileBlock {
    pub name: String,
    pub block: Arc<Block>,
}

#[derive(Default)]
pub(super) struct Tables {
    /// The layers written, layer `0` first unless the drawing has one of its own.
    pub layers: Vec<FileLayer>,
    pub blocks: Vec<FileBlock>,
    pub styles: Vec<Style>,
    pub pictures: Pictures,
    pub fonts: Fonts,
    /// Place in `blocks` by the address of the block an insert points to.
    known: BTreeMap<usize, usize>,
    /// Places in `blocks` by the name a block came with.
    named: HashMap<String, Vec<usize>>,
    /// Names of layers and blocks that are taken, in upper case.
    layer_names: HashSet<String>,
    block_names: HashSet<String>,
    /// Blocks inside external references that are done with, by their address.
    inside: HashSet<(usize, String)>,
    /// The layers of the edges of viewports: of those not plotted, and of those that are.
    edges: [String; 2],
    /// The drawing's own plot scale.
    scale: f64,
}

fn address(block: &Arc<Block>) -> usize {
    Arc::as_ptr(block) as usize
}

/// A layer's name in the file; `link` is the external reference it belongs to.
fn file_layer(link: Option<&str>, name: &str) -> String {
    let name = layer_name(name);
    dxf_text(&host_layer(link, &name))
}

impl Tables {
    pub fn of(drawing: &Drawing) -> Self {
        let mut t = Self { scale: drawing.resolved_scale(), ..Self::default() };
        if !drawing.layers.iter().any(|l| l.name == "0") {
            t.layer(None, &Layer::new("0", 7, Linetype::Continuous, 25));
        }
        t.add(drawing);
        drawing.layouts.iter().for_each(|l| t.add(&l.sheet));
        for border in [false, true] {
            let used = drawing.layouts.iter().any(|l| !border || l.viewports.iter().any(|v| v.border));
            if used {
                let layer = edge_layer(border, |n| t.layers.iter().find(|l| l.name.eq_ignore_ascii_case(n)).map(|l| &l.layer));
                t.edges[border as usize].clone_from(&layer.name);
                t.layer(None, &layer);
            }
        }
        // The viewport table entry and three line types come before the layers.
        let mut next = FIRST_FREE + 4;
        for l in &mut t.layers {
            l.handle = if l.name == "0" { 0x10 } else { next };
            next += (l.name != "0") as u32;
        }
        t.fonts = Fonts::of(&t.layers);
        t
    }

    /// The first handle after those of the layers.
    pub fn after_layers(&self) -> u32 {
        self.layers.iter().map(|l| l.handle + 1).max().unwrap_or(0).max(FIRST_FREE + 4)
    }

    /// Add a layer; `link` is the external reference it belongs to, by its names in the file and on
    /// the drawing.
    fn layer(&mut self, link: Option<(&str, &str)>, layer: &Layer) {
        let name = file_layer(link.map(|l| l.0), &layer.name);
        if self.layer_names.insert(name.to_ascii_uppercase()) {
            let host = host_layer(link.map(|l| l.1), &layer.name);
            self.layers.push(FileLayer { name, host, layer: layer.clone(), handle: 0, linked: link.is_some() });
        }
    }

    fn add(&mut self, drawing: &Drawing) {
        drawing.layers.iter().for_each(|l| self.layer(None, l));
        let usual = drawing.resolved_scale();
        for e in &drawing.entities {
            Style::add(&e.shape, e.scale.unwrap_or(usual), self.scale, drawing.letters_of(e), &mut self.styles);
            if let Shape::Insert(i) = &e.shape {
                self.block(&i.block);
            }
        }
    }

    /// The layers of an external reference, called `name` in the file and `host` on the drawing: all
    /// that is needed of it, as the rest is in its own file.
    fn add_linked(&mut self, block: &Arc<Block>, link: &Link, name: &str, host: &str) {
        if !self.inside.insert((address(block), name.to_string())) {
            return;
        }
        block.drawing.layers.iter().for_each(|l| self.layer(Some((name, host)), &link.shown(l)));
        for e in &block.drawing.entities {
            if let Shape::Insert(i) = &e.shape {
                // One reference inside another brings its layers under its own name.
                match &i.block.link {
                    Some(_) => self.add_linked(&i.block, link, &dxf_text(&layer_name(&i.block.name)), &i.block.name),
                    None => self.add_linked(&i.block, link, name, host),
                }
            }
        }
    }

    fn block(&mut self, block: &Arc<Block>) {
        if self.known.contains_key(&address(block)) {
            return;
        }
        if block.link.is_none() {
            self.add(&block.drawing);
        }
        let same = self.named.get(&block.name).and_then(|all| all.iter().copied().find(|&i| *self.blocks[i].block == **block));
        let place = same.unwrap_or_else(|| {
            let wanted = dxf_text(&layer_name(&block.name));
            let taken = |n: &str| self.block_names.contains(&n.to_ascii_uppercase());
            let name = std::iter::once(wanted.clone())
                .chain((2..).map(|k| format!("{wanted}_{k}")))
                .find(|n| !taken(n))
                .unwrap_or(wanted);
            self.block_names.insert(name.to_ascii_uppercase());
            self.named.entry(block.name.clone()).or_default().push(self.blocks.len());
            self.blocks.push(FileBlock { name: name.clone(), block: Arc::clone(block) });
            if let Some(link) = &block.link {
                self.add_linked(block, link, &name, &block.name);
            }
            self.blocks.len() - 1
        });
        self.known.insert(address(block), place);
    }

    /// Whether the file has external references.
    pub fn linked(&self) -> bool {
        self.blocks.iter().any(|b| b.block.link.is_some())
    }

    /// The names a drawing's layers have in the file, in their order.
    pub fn layer_names(&self, drawing: &Drawing) -> Vec<String> {
        drawing.layers.iter().map(|l| file_layer(None, &l.name)).collect()
    }

    /// The layer the edge of a viewport lies on, plotted or not.
    pub fn edge(&self, border: bool) -> &str {
        &self.edges[border as usize]
    }

    pub fn block_name(&self, block: &Arc<Block>) -> &str {
        self.known.get(&address(block)).map_or("", |&i| &self.blocks[i].name)
    }

    /// The name of the dimension style an entity in `letters` is written with at a plot scale.
    pub fn style_name(&self, shape: &Shape, scale: f64, letters: Letters) -> String {
        Style::of(shape, scale, self.scale, letters).map(|s| s.name()).unwrap_or_default()
    }
}
