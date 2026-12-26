//! Counting the equipment of a drawing: the blocks of its model that its sheets show, each device
//! once however many views, sheets and viewports it is on.
//!
//! What stands at one place of the model is one device, whichever viewports look at it. Blocks that
//! show one kind of equipment from several sides ([`SeenFrom`], names such as `SPEAKER-TOP` and
//! `SPEAKER-FRONT`, or as the user says) are views of the same devices: those with an ID are told
//! apart by it, and of those without, the first view there is counts, the plan before elevations.

use std::cmp::Ordering;
use std::collections::{BTreeSet, HashMap, HashSet};
use std::sync::Arc;

use glam::{DAffine2, DVec2};

use super::clip::Window;
use super::equipment::EQUIPMENT_VIEWS;
use super::{Block, Drawing, Entity, Ink, Insert, Layer, Layout, Shape, SeenFrom, StyledText, bad, host_layer, join_sheets, matches_name};
use crate::error::Result;
use crate::fabrication::csv;

/// Blocks this deep inside each other are looked at, as many as a drawing can use.
const MAX_DEPTH: usize = 64;
/// Blocks looked at on one way through the model: those of files can stand in each other without end.
const MOST: usize = 300_000;

/// What to count, and how devices are told apart. `*` in names of blocks stands for any letters.
#[derive(Debug, Clone, Default)]
pub struct CountSpec {
    /// The blocks that are devices, by the name of the block or of the equipment; empty for all.
    /// Blocks that are none are looked into.
    pub blocks: Vec<String>,
    /// Blocks left out, with all that is in them.
    pub skip_blocks: Vec<String>,
    /// Whether the blocks of external references count too.
    pub in_references: bool,
    /// Blocks that show one kind of equipment, under its name: one pattern for each side it is seen
    /// from, the one that counts first.
    pub same_device: Vec<(String, Vec<String>)>,
    /// Ends of block names that say from where a block shows its equipment.
    pub view_suffixes: Vec<String>,
    /// Attributes with the number of a device, the first a block has.
    pub id_tags: Vec<String>,
    /// Attributes that tell apart kinds of one equipment, such as its model.
    pub kind_tags: Vec<String>,
    /// What to call equipment, by its name. `<TAG>` is what one of `kind_tags` says.
    pub descriptions: Vec<(String, String)>,
}

/// One kind of equipment.
#[derive(Debug, Clone)]
pub struct EquipmentLine {
    /// The name its blocks share.
    pub name: String,
    pub description: String,
    /// What each of [`EquipmentList::kind_tags`] says.
    pub kind: Vec<String>,
    pub quantity: usize,
    /// How many of them each of [`EquipmentList::sheets`] shows.
    pub on_sheets: Vec<usize>,
    /// The numbers of those that have one, in order.
    pub ids: Vec<String>,
    /// Its block without attributes, for a legend.
    pub symbol: Drawing,
}

#[derive(Debug, Clone, Default)]
pub struct EquipmentList {
    pub lines: Vec<EquipmentLine>,
    /// The sheets with equipment on them.
    pub sheets: Vec<String>,
    /// Those of the attributes asked for that some block has.
    pub kind_tags: Vec<String>,
    /// What was left out or could be meant otherwise.
    pub notes: Vec<String>,
}

impl EquipmentList {
    pub fn total(&self) -> usize {
        self.lines.iter().map(|l| l.quantity).sum()
    }

    /// The list as CSV.
    pub fn table(&self) -> String {
        let tags: Vec<String> = self.kind_tags.iter().map(|t| t.to_lowercase()).collect();
        let mut header = vec!["equipment", "description"];
        header.extend(tags.iter().map(String::as_str));
        header.push("quantity");
        header.extend(self.sheets.iter().map(String::as_str));
        header.push("ids");
        let row = |l: &EquipmentLine| {
            let mut row = vec![l.name.clone(), l.description.clone()];
            row.extend(l.kind.iter().cloned());
            row.push(l.quantity.to_string());
            row.extend(l.on_sheets.iter().map(usize::to_string));
            row.push(l.ids.join(", "));
            row
        };
        csv(&header, self.lines.iter().map(row))
    }
}

/// The equipment of `drawings`. With sheets, those devices count that a viewport shows; without
/// any, those that aren't on hidden layers.
pub fn equipment_list(drawings: &[&Drawing], spec: &CountSpec) -> Result<EquipmentList> {
    let joined;
    let models: Vec<&Drawing> = if drawings.iter().any(|d| !d.layouts.is_empty()) {
        joined = join_sheets(drawings)?;
        vec![&joined]
    } else {
        drawings.to_vec()
    };
    if models.iter().any(|d| d.page.is_some() && d.layouts.is_empty()) {
        return Err(bad("this drawing is framed on paper already, and its legends and title block hold blocks too: count the plans and elevations before `drawing_sheet` puts them on it"));
    }
    let mut count = Count::new(spec);
    count.look_for_views(&models);
    for d in &models {
        count.model(d)?;
    }
    count.list(models[..].first().map_or(&[], |d| &d.layouts))
}

/// Whether what lies on a layer is to be seen, and whether blocks put on it are.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct Shows {
    lines: bool,
    blocks: bool,
}

/// Where in the drawings a block stands: the model or the external reference it is in, and the
/// numbers of the entities on the way to it. A reference put in several places is still one drawing.
type Place = (usize, Vec<usize>);

/// One place a device's block stands at.
struct Found {
    place: Place,
    equipment: usize,
    /// How soon its view is the one to count, and what it is called.
    view: (usize, String),
    id: Option<String>,
    /// Whether the block says that by itself, wherever it is put.
    usual_id: bool,
    /// The drawing or block it stands in.
    within: *const Drawing,
    /// For each of the tags asked for, what it says and whether that was filled in here.
    kind: Vec<Option<(String, bool)>>,
    /// Where it can be seen: on each sheet, or at all without sheets.
    seen: Vec<bool>,
    symbol: Drawing,
}

/// A drawing being gone through, and what holds for all that is in it.
struct Inside<'a> {
    drawing: &'a Drawing,
    to_model: DAffine2,
    /// The external reference it lies in.
    link: Option<&'a Block>,
    /// How the layer its block is put on shows; none for the model itself.
    host: Option<Shows>,
    place: Place,
    clips: Vec<Window>,
    depth: usize,
}

/// What a walk through the model does with the devices it meets.
enum Task<'v> {
    /// Notes every one of them.
    Find,
    /// Marks those seen while layers are hidden: in windows on the sheets with these numbers, or
    /// anywhere.
    See { hides: &'v dyn Fn(&str) -> bool, windows: Vec<(usize, Option<(DAffine2, Window)>)> },
}

/// What a block shows.
struct Side {
    of: String,
    /// How soon this view is the one to count, and what it is called.
    view: (usize, String),
    /// Whether it is taken for a view only because there are others of the same equipment.
    guessed: bool,
}

struct Count<'a> {
    spec: &'a CountSpec,
    names: Vec<String>,
    /// The equipment there are other views of than from the left and the right, in upper case.
    viewed: HashSet<String>,
    /// Blocks taken for views from the left or the right, and what they show.
    guessed: BTreeSet<(String, String)>,
    /// The external references met so far.
    links: Vec<Arc<Block>>,
    models: usize,
    found: Vec<Found>,
    known: HashMap<Place, usize>,
    /// Whether there are devices in a block.
    holds: HashMap<*const Block, bool>,
    /// Whether anything in a block shows, by the reference it lies in and the layer it is put on.
    visible: HashMap<(*const Block, *const Block, Shows), bool>,
    /// The layers of the model gone through, by their names in upper case.
    layers: HashMap<String, Layer>,
    skipped_links: Vec<(String, usize)>,
    /// Devices made of other blocks.
    closed: BTreeSet<String>,
    looked_at: usize,
}

/// The views a name can end in by themselves, in the order they count.
fn view_rank(view: &str) -> Option<usize> {
    if view.is_empty() { Some(0) } else { EQUIPMENT_VIEWS.iter().position(|v| v.eq_ignore_ascii_case(view)).map(|i| i + 1) }
}

/// Ends of names that are as often a handed pair, which is two devices, as two views of one.
const HANDED: [&str; 2] = ["-LEFT", "-RIGHT"];

/// Where a name ends in `end`, with something before it.
fn ends_in(name: &str, end: &str) -> Option<usize> {
    let at = name.len().checked_sub(end.len()).filter(|at| *at > 0 && !end.is_empty() && name.is_char_boundary(*at))?;
    name[at..].eq_ignore_ascii_case(end).then_some(at)
}

/// Texts in the order people count: `SP-2` before `SP-10`.
fn natural(a: &str, b: &str) -> Ordering {
    let digit = |c: &char| c.is_ascii_digit();
    let (mut x, mut y) = (a.chars().peekable(), b.chars().peekable());
    loop {
        let order = match (x.peek().copied(), y.peek().copied()) {
            (Some(p), Some(q)) if digit(&p) && digit(&q) => {
                let number = |t: &mut std::iter::Peekable<std::str::Chars>| -> String {
                    let all: String = std::iter::from_fn(|| t.next_if(digit)).collect();
                    all.trim_start_matches('0').to_string()
                };
                let (p, q) = (number(&mut x), number(&mut y));
                p.len().cmp(&q.len()).then(p.cmp(&q))
            }
            (Some(p), Some(q)) => {
                x.next();
                y.next();
                p.to_uppercase().cmp(q.to_uppercase())
            }
            (None, None) => return a.cmp(b),
            (p, q) => return p.is_some().cmp(&q.is_some()),
        };
        if order.is_ne() {
            return order;
        }
    }
}

fn plural(n: usize, one: &str, more: &str) -> String {
    format!("{n} {}", if n == 1 { one } else { more })
}

impl<'a> Count<'a> {
    fn new(spec: &'a CountSpec) -> Self {
        Self {
            spec,
            names: Vec::new(),
            viewed: HashSet::new(),
            guessed: BTreeSet::new(),
            links: Vec::new(),
            models: 0,
            found: Vec::new(),
            known: HashMap::new(),
            holds: HashMap::new(),
            visible: HashMap::new(),
            layers: HashMap::new(),
            skipped_links: Vec::new(),
            closed: BTreeSet::new(),
            looked_at: 0,
        }
    }

    /// Find the devices of a model, and which of its sheets show them.
    fn model(&mut self, d: &Drawing) -> Result<()> {
        self.layers.clear();
        for l in &d.layers {
            self.layers.entry(l.name.to_ascii_uppercase()).or_insert_with(|| l.clone());
        }
        // References have numbers of their own, from the other end.
        let number = self.models;
        self.models += 1;
        let whole = || Inside {
            drawing: d,
            to_model: DAffine2::IDENTITY,
            link: None,
            host: None,
            place: (number, Vec::new()),
            clips: Vec::new(),
            depth: 0,
        };
        self.looked_at = 0;
        self.walk(&whole(), &Task::Find)?;
        self.looked_at = 0;
        if d.layouts.is_empty() {
            self.visible.clear();
            return self.walk(&whole(), &Task::See { hides: &|_| false, windows: vec![(0, None)] });
        }
        // Viewports that hide the same layers see the same, so one walk does for them.
        let mut hidden: Vec<&[String]> = Vec::new();
        for v in d.layouts.iter().flat_map(|l| &l.viewports) {
            if !hidden.contains(&&v.frozen[..]) {
                hidden.push(&v.frozen);
            }
        }
        for frozen in hidden {
            let mut windows = Vec::new();
            for (n, l) in d.layouts.iter().enumerate() {
                for v in l.viewports.iter().filter(|v| v.frozen == frozen) {
                    let (lo, hi) = v.corners();
                    windows.push((n, Some((v.transform(), Window::new(lo, hi)))));
                }
            }
            self.visible.clear();
            self.looked_at = 0;
            self.walk(&whole(), &Task::See { hides: &|layer| frozen.iter().any(|f| matches_name(f, layer)), windows })?;
        }
        Ok(())
    }

    /// Note the equipment that some block shows from another side than the left or the right.
    fn look_for_views(&mut self, models: &[&Drawing]) {
        let mut met: HashSet<*const Block> = HashSet::new();
        let mut left: Vec<&Drawing> = models.to_vec();
        while let Some(d) = left.pop() {
            for e in &d.entities {
                let Shape::Insert(i) = &e.shape else { continue };
                if i.on_paper || !met.insert(Arc::as_ptr(&i.block)) {
                    continue;
                }
                if i.block.link.is_none() || self.spec.in_references {
                    left.push(&i.block.drawing);
                }
                let side = self.side_of(&i.block);
                if side.view.0 > 0 && !HANDED.iter().any(|h| h[1..] == side.view.1) {
                    self.viewed.insert(side.of.to_uppercase());
                }
            }
        }
    }

    /// The equipment a block shows and from where, by what the user says, what the block knows, or
    /// its name.
    fn side_of(&self, block: &Block) -> Side {
        let sure = |of: &str, view: (usize, String)| Side { of: of.to_string(), view, guessed: false };
        for (name, patterns) in &self.spec.same_device {
            if let Some(i) = patterns.iter().position(|p| matches_name(p, &block.name)) {
                return sure(name, (i + 1, patterns[i].clone()));
            }
        }
        let name = match &block.side {
            Some(SeenFrom { of, view }) if !view.is_empty() => {
                return sure(of, (view_rank(view).unwrap_or(EQUIPMENT_VIEWS.len() + 1), view.to_uppercase()));
            }
            Some(side) => &side.of,
            None => &block.name,
        };
        for (i, suffix) in self.spec.view_suffixes.iter().enumerate() {
            if let Some(at) = ends_in(name, suffix.trim()) {
                let view = name[at..].trim_matches(|c: char| !c.is_alphanumeric());
                let rank = view_rank(view).filter(|r| *r > 0).unwrap_or(i + 1);
                return sure(&name[..at], (rank, view.to_uppercase()));
            }
        }
        let handed = HANDED.iter().find_map(|h| ends_in(name, h).map(|at| (&name[..at], &h[1..])));
        if let Some((of, view)) = handed.filter(|(of, _)| self.viewed.contains(&of.to_uppercase())) {
            return Side { of: of.to_string(), view: (view_rank(view).unwrap_or_default(), view.to_string()), guessed: true };
        }
        sure(name, (0, String::new()))
    }

    fn fits(&self, patterns: &[String], block: &Block) -> bool {
        patterns.iter().any(|p| matches_name(p, &block.name) || matches_name(p, &self.side_of(block).of))
    }

    fn skips(&self, insert: &Insert) -> bool {
        // Symbols, such as marks of elevations and titles of views, are drawn in paper millimetres.
        insert.on_paper || self.fits(&self.spec.skip_blocks, &insert.block)
    }

    fn is_device(&self, block: &Block) -> bool {
        self.spec.blocks.is_empty() || self.fits(&self.spec.blocks, block)
    }

    /// Whether there are devices inside a block.
    fn holds(&mut self, block: &Block, depth: usize) -> bool {
        let key = std::ptr::from_ref(block);
        if let Some(known) = self.holds.get(&key) {
            return *known;
        }
        let inside = block.drawing.entities.iter().any(|e| match &e.shape {
            Shape::Insert(i) if depth < MAX_DEPTH && !self.skips(i) => {
                (i.block.link.is_none() && self.is_device(&i.block)) || self.holds(&i.block, depth + 1)
            }
            _ => false,
        });
        self.holds.insert(key, inside);
        inside
    }

    /// How a layer shows: as the model has it, or else the block it came with.
    fn shows(&self, layer: &Layer, inside: (Option<&Block>, Option<Shows>), hides: &dyn Fn(&str) -> bool) -> Shows {
        let of = |l: &Layer, name: &str| {
            let blocks = !l.frozen && !hides(name);
            Shows { lines: blocks && !l.off && l.plotted, blocks }
        };
        match inside {
            (_, None) => of(layer, &layer.name),
            _ if layer.frozen => Shows { lines: false, blocks: false },
            (_, Some(host)) if layer.name == "0" => host,
            (link, _) => {
                let name = host_layer(link.map(|b| b.name.as_str()), &layer.name);
                of(self.layers.get(&name.to_ascii_uppercase()).unwrap_or(layer), &name)
            }
        }
    }

    /// Whether any line of a block shows, or any text of one that has nothing else.
    fn is_seen(&mut self, insert: &Insert, link: Option<&Block>, host: Shows, hides: &dyn Fn(&str) -> bool, depth: usize) -> bool {
        let block = &*insert.block;
        let key = (std::ptr::from_ref(block), link.map_or(std::ptr::null(), std::ptr::from_ref), host);
        if let Some(known) = self.visible.get(&key) {
            return *known;
        }
        let d = &block.drawing;
        let mut seen = d.entities.is_empty()
            && insert.shown().any(|(a, _)| d.layers.get(a.layer).map_or(host, |l| self.shows(l, (link, Some(host)), hides)).lines);
        for e in &d.entities {
            let on = self.shows(&d.layers[e.layer], (link, Some(host)), hides);
            seen = match &e.shape {
                Shape::Insert(i) => on.blocks && depth < MAX_DEPTH && self.is_seen(i, link, on, hides, depth + 1),
                _ => on.lines,
            };
            if seen {
                break;
            }
        }
        self.visible.insert(key, seen);
        seen
    }

    fn walk(&mut self, inside: &Inside, task: &Task) -> Result<()> {
        for (n, e) in inside.drawing.entities.iter().enumerate() {
            let Shape::Insert(i) = &e.shape else { continue };
            self.looked_at += 1;
            if self.looked_at > MOST {
                return Err(bad("there are too many blocks inside each other to count them; name the ones that are equipment in `blocks`"));
            }
            if self.skips(i) {
                continue;
            }
            let never = |_: &str| false;
            let hides = if let Task::See { hides, .. } = task { *hides } else { &never };
            let on = self.shows(&inside.drawing.layers[e.layer], (inside.link, inside.host), hides);
            if matches!(task, Task::See { .. }) && !on.blocks {
                continue;
            }
            let device = i.block.link.is_none() && self.is_device(&i.block);
            let to_model = inside.to_model * i.transform(1.0);
            let mut clips = inside.clips.clone();
            if let Some(clip) = &i.clip {
                clips.extend(Window::outline(&clip.iter().map(|p| to_model.transform_point2(*p)).collect::<Vec<_>>()));
            }
            let mut place = inside.place.clone();
            place.1.push(n);
            if device {
                match task {
                    Task::Find => self.find(place, e, i, inside),
                    Task::See { windows, .. } => {
                        let middle = to_model.transform_point2(i.block.middle());
                        if clips.iter().all(|c| c.holds(middle)) && self.is_seen(i, inside.link, on, hides, inside.depth + 1) {
                            self.see(&place, middle, windows);
                        }
                    }
                }
                continue;
            }
            let link = i.block.link.as_ref().map(|_| &i.block);
            if !self.holds(&i.block, 0) || inside.depth >= MAX_DEPTH {
                continue;
            }
            if let Some(link) = link {
                if !self.spec.in_references {
                    if !self.skipped_links.iter().any(|s| s.0 == link.name) {
                        let blocks = link.drawing.entities.iter().filter(|e| matches!(&e.shape, Shape::Insert(i) if !self.skips(i))).count();
                        self.skipped_links.push((link.name.clone(), blocks));
                    }
                    continue;
                }
                let number = self.links.iter().position(|l| l == link).unwrap_or_else(|| {
                    self.links.push(Arc::clone(link));
                    self.links.len() - 1
                });
                place = (usize::MAX - number, Vec::new());
            }
            let inner = Inside {
                drawing: &i.block.drawing,
                to_model,
                link: link.map(|l| &**l).or(inside.link),
                host: Some(on),
                place,
                clips,
                depth: inside.depth + 1,
            };
            self.walk(&inner, task)?;
        }
        Ok(())
    }

    fn see(&mut self, place: &Place, middle: DVec2, windows: &[(usize, Option<(DAffine2, Window)>)]) {
        let Some(&known) = self.known.get(place) else { return };
        let seen = &mut self.found[known].seen;
        for (sheet, window) in windows {
            if window.as_ref().is_none_or(|(to_paper, w)| w.holds(to_paper.transform_point2(middle))) {
                if seen.len() <= *sheet {
                    seen.resize(sheet + 1, false);
                }
                seen[*sheet] = true;
            }
        }
    }

    fn find(&mut self, place: Place, e: &Entity, insert: &Insert, inside: &Inside) {
        if self.known.contains_key(&place) {
            return;
        }
        let Side { of: name, view, guessed } = self.side_of(&insert.block);
        if guessed {
            self.guessed.insert((insert.block.name.clone(), name.clone()));
        }
        let equipment = self.names.iter().position(|n| n.eq_ignore_ascii_case(&name)).unwrap_or_else(|| {
            self.names.push(name);
            self.names.len() - 1
        });
        let made_of = |e: &Entity| matches!(&e.shape, Shape::Insert(i) if !i.on_paper);
        if self.spec.blocks.is_empty() && insert.block.drawing.entities.iter().any(made_of) {
            self.closed.insert(insert.block.name.clone());
        }
        let mut said: Vec<(&str, String, bool)> = Vec::new();
        for (def, value) in insert.attributes() {
            let words = |raw: &str| match &def.styled {
                Some(t) => StyledText { raw: raw.into(), ..StyledText::clone(t) }.words(),
                None => raw.to_string(),
            };
            let tidy = words(value).split_whitespace().collect::<Vec<_>>().join(" ");
            said.push((&def.tag, tidy, value != def.default));
        }
        let of = |tag: &String| said.iter().find(|s| s.0.eq_ignore_ascii_case(tag.trim()));
        // `SP-?` waits for its number.
        let id = self.spec.id_tags.iter().find_map(of).filter(|s| !s.1.is_empty() && !s.1.contains('?'));
        let (id, usual_id) = (id.map(|s| s.1.clone()), id.is_some_and(|s| !s.2));
        let kind = self.spec.kind_tags.iter().map(|t| of(t).map(|s| (s.1.clone(), s.2))).collect();
        let bare = Insert { own: (0..insert.block.attributes.len()).map(|n| (n, None)).collect(), ..Insert::new(Arc::clone(&insert.block), DVec2::ZERO) };
        let bare = if insert.block.drawing.bounds().is_some() { bare } else { Insert { at: DVec2::ZERO, ..insert.clone() } };
        let layer = &inside.drawing.layers[e.layer];
        let layer = Layer { frozen: false, off: false, plotted: true, ..layer.clone() };
        let mut symbol = Drawing::carrying(bare, layer);
        symbol.entities[0].ink = if e.ink == Ink::ByBlock { Ink::ByLayer } else { e.ink };
        self.known.insert(place.clone(), self.found.len());
        self.found.push(Found { place, equipment, view, id, usual_id, within: inside.drawing, kind, seen: Vec::new(), symbol });
    }

    /// Take away the IDs that can't tell devices apart: those of a device inside a block that is put in
    /// several places, and a block's own that nobody changed where it stands more than once.
    fn drop_vain_ids(&mut self, notes: &mut Vec<String>) {
        let mut copies: HashMap<(*const Drawing, Option<&usize>), usize> = HashMap::new();
        let mut unchanged: HashMap<(usize, usize, &Option<String>), usize> = HashMap::new();
        for f in self.found.iter().filter(|f| f.id.is_some()) {
            *copies.entry((f.within, f.place.1.last())).or_default() += 1;
            if f.usual_id {
                *unchanged.entry((f.equipment, f.view.0, &f.id)).or_default() += 1;
            }
        }
        let inner = |f: &Found| copies.get(&(f.within, f.place.1.last())).is_some_and(|n| *n > 1);
        let usual = |f: &Found| f.usual_id && unchanged.get(&(f.equipment, f.view.0, &f.id)).is_some_and(|n| *n > 1);
        let vain: Vec<bool> = self.found.iter().map(|f| f.id.is_some() && (inner(f) || usual(f))).collect();
        if let Some(f) = self.found.iter().find(|f| f.id.is_some() && inner(f)) {
            notes.push(format!(
                "{} stands in a block that is put in several places, so all of those have the ID {}; they are counted without it",
                self.names[f.equipment],
                f.id.as_deref().unwrap_or_default()
            ));
        }
        for (f, _) in self.found.iter_mut().zip(vain).filter(|(_, vain)| *vain) {
            f.id = None;
        }
    }

    /// Variants of a dynamic block count together, whatever sets them apart.
    fn remark_variants(&self, equipment: usize, seen: &[&Found], notes: &mut Vec<String>) {
        let mut variants: Vec<(&str, usize)> = Vec::new();
        let mut dynamic = false;
        for f in seen.iter().filter(|f| f.view.0 == 0) {
            let Some(block) = f.symbol.as_insert().map(|i| &*i.block) else { continue };
            dynamic |= block.side.is_some();
            match variants.iter_mut().find(|v| v.0 == block.name) {
                Some(v) => v.1 += 1,
                None => variants.push((&block.name, 1)),
            }
        }
        if dynamic && variants.len() > 1 {
            const SHOWN: usize = 8;
            let mut list: Vec<String> = variants.iter().take(SHOWN).map(|(name, n)| format!("{n} as {name}")).collect();
            if variants.len() > SHOWN {
                list.push(format!("and {} more variants", variants.len() - SHOWN));
            }
            notes.push(format!(
                "{} is a dynamic block, whose variants count together: {}. If some of them show it from another side or are another device, tell them apart in `same_device`",
                self.names[equipment],
                list.join(", ")
            ));
        }
    }

    fn list(mut self, layouts: &[Layout]) -> Result<EquipmentList> {
        let mut notes = Vec::new();
        if self.found.is_empty() {
            return Err(self.nothing_found(layouts));
        }
        self.drop_vain_ids(&mut notes);
        let mut all: Vec<Vec<&Found>> = vec![Vec::new(); self.names.len()];
        self.found.iter().for_each(|f| all[f.equipment].push(f));
        let where_seen = |on: &dyn Fn(&Found) -> bool| -> Vec<Vec<&Found>> {
            all.iter().map(|list| list.iter().copied().filter(|f| on(f)).collect()).collect()
        };
        let seen = where_seen(&|f| f.seen.contains(&true));
        let tags: Vec<usize> = (0..self.spec.kind_tags.len()).filter(|t| seen.iter().flatten().any(|f| f.kind[*t].is_some())).collect();
        let mut lines: Vec<(usize, EquipmentLine)> = Vec::new();
        let mut line_of: HashMap<(usize, String), usize> = HashMap::new();
        let mut hidden = Vec::new();
        for (equipment, name) in self.names.iter().enumerate() {
            let devices = Devices::of(&seen[equipment]);
            let more = Devices::of(&all[equipment]).total().saturating_sub(devices.total());
            if more > 0 {
                hidden.push(format!("{more} {name}"));
            }
            devices.remark(name, &self.spec.kind_tags, &mut notes);
            self.remark_variants(equipment, &seen[equipment], &mut notes);
            for (id, f, kind) in devices.each(&tags) {
                let at = lines.iter().position(|(e, l)| *e == equipment && l.kind == kind).unwrap_or_else(|| {
                    let line = EquipmentLine {
                        name: name.clone(),
                        description: String::new(),
                        kind,
                        quantity: 0,
                        on_sheets: Vec::new(),
                        ids: Vec::new(),
                        symbol: f.symbol.clone(),
                    };
                    lines.push((equipment, line));
                    lines.len() - 1
                });
                lines[at].1.quantity += 1;
                if let Some(id) = id {
                    line_of.insert((equipment, id.to_uppercase()), at);
                    lines[at].1.ids.push(id.to_string());
                }
            }
        }
        if lines.is_empty() {
            let what = if layouts.is_empty() { "all of it lies on layers that are frozen, off or not plotted" } else { "no viewport of a sheet shows any of it" };
            return Err(bad(format!("there is equipment in the model, but {what}: {}", hidden.join(", "))));
        }
        if !hidden.is_empty() {
            let why = if layouts.is_empty() { "on layers that are frozen, off or not plotted" } else { "in the model but on no sheet" };
            notes.push(format!("not counted, as they are {why}: {}", hidden.join(", ")));
        }
        self.remark_ids(&seen, &mut notes);
        for (block, of) in &self.guessed {
            notes.push(format!(
                "{block} is taken for a view of {of}, which is there from other sides too, and not for a device of its own; if it is one, say `{block}: {block}` in `same_device`"
            ));
        }
        if !self.closed.is_empty() {
            notes.push(format!(
                "{} made of other blocks and counted as one; to count what is inside, name the devices in `blocks`",
                match &self.closed.iter().map(String::as_str).collect::<Vec<_>>()[..] {
                    [one] => format!("{one} is"),
                    many => format!("{} are each", many.join(", ")),
                }
            ));
        }

        let mut sheets = Vec::new();
        for (n, layout) in layouts.iter().enumerate() {
            let mut counts = vec![0; lines.len()];
            for (equipment, on) in where_seen(&|f| f.seen.get(n) == Some(&true)).iter().enumerate() {
                let mut own: Vec<usize> = (0..lines.len()).filter(|l| lines[*l].0 == equipment).collect();
                let devices = Devices::of(on);
                for (id, _, kind) in devices.each(&tags) {
                    // Elevations can show a device more often than there is one; those left without
                    // a line of their kind go where there is still room.
                    own.sort_by_key(|l| lines[*l].1.kind != kind);
                    let known = id.and_then(|id| line_of.get(&(equipment, id.to_uppercase())).copied());
                    let room = own.iter().copied().find(|l| counts[*l] < lines[*l].1.quantity);
                    if let Some(l) = known.or(room) {
                        counts[l] = (counts[l] + 1).min(lines[l].1.quantity);
                    }
                }
            }
            if counts.iter().any(|c| *c > 0) {
                sheets.push(layout.name.clone());
                lines.iter_mut().zip(counts).for_each(|((_, l), c)| l.on_sheets.push(c));
            }
        }

        self.describe(&mut lines, &tags, &mut notes);
        for (link, blocks) in &self.skipped_links {
            notes.push(format!("the reference {link} has {} of its own, not counted; `in_references` counts those too", plural(*blocks, "block", "blocks")));
        }
        Ok(EquipmentList {
            lines: lines.into_iter().map(|l| l.1).collect(),
            sheets,
            kind_tags: tags.iter().map(|t| self.spec.kind_tags[*t].trim().to_uppercase()).collect(),
            notes,
        })
    }

    fn nothing_found(&self, layouts: &[Layout]) -> crate::error::CoreError {
        if let [(link, _), ..] = &self.skipped_links[..] {
            return bad(format!("the only blocks to count are those of the reference {link}; set `in_references` to count them, and name the ones that are equipment in `blocks`"));
        }
        let on_paper = layouts.iter().any(|l| l.sheet.entities.iter().any(|e| matches!(e.shape, Shape::Insert(_))));
        let more = if on_paper { ". What is put on the paper of a sheet itself, such as a legend, isn't counted, only what its viewports show" } else { "" };
        if self.spec.blocks.is_empty() {
            return bad(format!("there is no equipment to count: devices are blocks, put on the drawing with `insert_blocks` or read from a DXF{more}"));
        }
        bad(format!("no block on the drawing is called {}{more}", self.spec.blocks.join(" or ")))
    }

    /// The same number on two kinds of equipment.
    fn remark_ids(&self, seen: &[Vec<&Found>], notes: &mut Vec<String>) {
        let mut taken: HashMap<String, usize> = HashMap::new();
        let mut said = HashSet::new();
        for f in seen.iter().flatten() {
            let Some(id) = &f.id else { continue };
            let other = *taken.entry(id.to_uppercase()).or_insert(f.equipment);
            if other != f.equipment && said.insert(id.to_uppercase()) {
                notes.push(format!("{} and {} both have a device with the ID {id}; they are counted as two", self.names[other], self.names[f.equipment]));
            }
        }
    }

    /// Give every line its words, and put the ones with a description first, in the order of those.
    fn describe(&self, lines: &mut [(usize, EquipmentLine)], tags: &[usize], notes: &mut Vec<String>) {
        let words = |name: &str| self.spec.descriptions.iter().position(|d| matches_name(&d.0, name));
        for d in &self.spec.descriptions {
            if !lines.iter().any(|(_, l)| matches_name(&d.0, &l.name)) {
                notes.push(format!("there is a description for {}, but none of it is counted", d.0));
            }
        }
        lines.sort_by_key(|(_, l)| words(&l.name).unwrap_or(usize::MAX));
        for (_, l) in lines.iter_mut() {
            let mut text = words(&l.name).map_or_else(|| l.name.clone(), |i| self.spec.descriptions[i].1.clone());
            for (t, says) in tags.iter().zip(&l.kind) {
                text = text.replace(&format!("<{}>", self.spec.kind_tags[*t].trim().to_uppercase()), says);
            }
            l.description = text.trim().to_string();
        }
        // Lines that read alike say what tells them apart.
        let same = |l: &EquipmentLine| lines.iter().filter(|(_, o)| o.description == l.description && o.name == l.name).count() > 1;
        let alike: Vec<bool> = lines.iter().map(|(_, l)| same(l)).collect();
        for ((_, l), _) in lines.iter_mut().zip(alike).filter(|(_, alike)| *alike) {
            let kind: Vec<&str> = l.kind.iter().map(String::as_str).filter(|k| !k.is_empty()).collect();
            if !kind.is_empty() {
                l.description = format!("{}, {}", l.description, kind.join(", "));
            }
        }
    }
}

/// The devices of one kind of equipment.
struct Devices<'f> {
    /// Those with a number, in order, each with the blocks that show it.
    numbered: Vec<(&'f str, Vec<&'f Found>)>,
    /// Those without: the ones of the view that counts, as many as are not among the numbered.
    others: Vec<&'f Found>,
    /// The view that counts, all of its blocks without a number, and what the other views show.
    first: Option<&'f (usize, String)>,
    blank: usize,
    more: Vec<(&'f str, usize)>,
}

impl<'f> Devices<'f> {
    fn of(found: &[&'f Found]) -> Self {
        let mut numbered: Vec<(&str, Vec<&Found>)> = Vec::new();
        let mut at: HashMap<String, usize> = HashMap::new();
        for f in found {
            let Some(id) = f.id.as_deref() else { continue };
            let at = *at.entry(id.to_uppercase()).or_insert_with(|| {
                numbered.push((id, Vec::new()));
                numbered.len() - 1
            });
            numbered[at].1.push(f);
        }
        numbered.sort_by(|a, b| natural(a.0, b.0));
        numbered.iter_mut().for_each(|n| n.1.sort_by_key(|f| f.view.0));
        let first = found.iter().map(|f| &f.view).min();
        let count = |view: &(usize, String)| {
            let blank = found.iter().filter(|f| f.id.is_none() && f.view.0 == view.0).count();
            (blank, numbered.iter().filter(|n| n.1.iter().any(|f| f.view.0 == view.0)).count() + blank)
        };
        let (blank, shown) = first.map_or((0, 0), count);
        let others = found.iter().copied().filter(|f| f.id.is_none() && Some(f.view.0) == first.map(|v| v.0));
        let others: Vec<&Found> = others.take(shown.saturating_sub(numbered.len())).collect();
        let total = numbered.len() + others.len();
        let mut views: Vec<&(usize, String)> = found.iter().map(|f| &f.view).collect();
        views.sort();
        views.dedup_by_key(|v| v.0);
        let more = views.into_iter().map(|v| (v.1.as_str(), count(v))).filter(|(_, (blank, shown))| *blank > 0 && *shown > total);
        let more = more.map(|(v, (_, shown))| (v, shown)).collect();
        Self { numbered, others, first, blank, more }
    }

    fn total(&self) -> usize {
        self.numbered.len() + self.others.len()
    }

    /// Every device with its number, the block that stands for it, and what its attributes say.
    fn each<'s>(&'s self, tags: &'s [usize]) -> impl Iterator<Item = (Option<&'f str>, &'f Found, Vec<String>)> + 's {
        let says = |found: &[&Found]| -> Vec<String> {
            let of = |t: &usize| {
                let all = || found.iter().filter_map(|f| f.kind[*t].as_ref());
                all().find(|k| k.1 && !k.0.is_empty()).or_else(|| all().next()).map_or(String::new(), |k| k.0.clone())
            };
            tags.iter().map(of).collect()
        };
        let numbered = self.numbered.iter().map(move |(id, f)| (Some(*id), f[0], says(f)));
        numbered.chain(self.others.iter().map(move |f| (None, *f, says(&[*f]))))
    }

    /// What the user should know about how they were counted.
    fn remark(&self, name: &str, tags: &[String], notes: &mut Vec<String>) {
        // The same number twice on a plan: drawn again on a detail, or a slip.
        let twice = |n: &&(&str, Vec<&Found>)| n.1.iter().filter(|f| f.view.0 <= 1).count() > 1;
        let twice: Vec<&str> = self.numbered.iter().filter(twice).map(|n| n.0).collect();
        if !twice.is_empty() {
            notes.push(format!(
                "{name} {} on the plans more than once and counted once; if those are different devices, give each an ID of its own",
                if twice.len() == 1 { format!("{} is", twice[0]) } else { format!("{} are", twice.join(", ")) }
            ));
        }
        for (view, shown) in &self.more {
            let first = self.first.map_or("", |v| v.1.as_str());
            let of = |view: &str| if view.is_empty() { "without a view in their name".to_string() } else { format!("seen as {view}") };
            notes.push(format!(
                "{name}: {shown} blocks {} against {} {}; without IDs, only the latter count",
                of(view), self.total(), of(first)
            ));
        }
        if !self.numbered.is_empty() && self.blank > 0 {
            notes.push(format!("{name}: {} without an ID beside {} with one", plural(self.blank, "block is", "blocks are"), self.numbered.len()));
        }
        for (id, found) in &self.numbered {
            for (t, tag) in tags.iter().enumerate() {
                let given: Vec<&String> = found.iter().filter_map(|f| f.kind[t].as_ref()).filter(|k| k.1 && !k.0.is_empty()).map(|k| &k.0).collect();
                if let Some(other) = given.iter().find(|g| **g != given[0]) {
                    notes.push(format!("{name} {id} has two values for {tag}: {} and {other}; the first counts", given[0]));
                }
            }
        }
    }
}
