//! The paper sheets of a file (its layouts), to be used as a template: everything on one stays the
//! way the file has it, and where it plots.

use std::sync::Arc;

use glam::{DAffine3, DVec2, DVec3};

use super::build::{Build, File, Place};
use super::clear::Clear;
use super::exact::PictureFile;
use super::pairs::{self, Item, Pair, items};
use super::tables::Tables;
use super::{DxfOptions, Letters, UNITS, cannot, opened};
use crate::drawing::sheet::{PAPER_EDGE, rectangle};
use crate::drawing::{Drawing, Image, Layer, Linetype, PageSetup, Paper, Plotting, Shape, Viewport, matches_name, tidy};
use crate::error::Result;

/// Which sheet to read, and what of it.
#[derive(Debug, Clone, Default)]
pub struct SheetOptions {
    /// Its name; the first when empty.
    pub sheet: String,
    /// Not what lies on these layers, nor these blocks; `*` stands for any letters.
    pub skip_layers: Vec<String>,
    pub skip_blocks: Vec<String>,
    /// Opposite corners of parts of the paper to leave empty: what lies wholly inside one is left
    /// out, unless it is a picture, and so are the texts of a block that is only partly inside.
    pub clear: Vec<[DVec2; 2]>,
    /// The pictures the sheet shows, found by their file names.
    pub pictures: Vec<Arc<Image>>,
}

/// One sheet of a file.
#[derive(Debug, Clone)]
pub struct DxfSheet {
    pub name: String,
    /// The names of all sheets, in the order of their tabs.
    pub names: Vec<String>,
    pub paper: Paper,
    /// What lies on the paper, in millimetres from its lower left corner, framed by its edge.
    pub drawing: Drawing,
    /// Its views of the model. A layer frozen in one has a `?` after its name: it need not be there.
    pub viewports: Vec<Viewport>,
    pub version: String,
    /// What was left out or came in as something else, and what else is worth knowing.
    pub notes: Vec<String>,
}

/// Coordinates and sizes past this are garbage, such as programs that convert files leave behind.
const FARTHEST: f64 = 1e7;

/// A sheet as the file has it.
struct Tab<'a> {
    name: String,
    order: i64,
    /// The block its entities lie in, by name in upper case.
    space: String,
    /// What it says about plotting, and the rest.
    plot: Vec<Pair<'a>>,
    own: Vec<Pair<'a>>,
}

fn part<'a, 'f>(pairs: &'f [Pair<'a>]) -> Item<'a, 'f> {
    Item { kind: "", pairs, extra: &[], parts: Vec::new() }
}

impl<'a> Tab<'a> {
    fn of(i: &Item<'a, '_>, letters: &Letters, tables: &Tables) -> Option<Self> {
        // The same codes mean other things in its two parts.
        let at = |class: &[u8]| i.pairs.iter().position(|p| p.code == 100 && p.text().trim_ascii() == class);
        let (plot, own) = (at(b"AcDbPlotSettings"), at(b"AcDbLayout")?);
        let plot = plot.filter(|p| *p < own).map_or(Vec::new(), |p| i.pairs[p..own].to_vec());
        let own = i.pairs[own..].to_vec();
        let item = part(&own);
        let record = own.iter().rev().find(|p| p.code == 330).map(|p| letters.name(p.text()).to_uppercase())?;
        let space = tables.block_names.get(&record)?.to_uppercase();
        Some(Self { name: letters.name(item.text(1)?), order: item.whole(71).unwrap_or(0), space, plot, own })
    }
}

/// How a sheet lies on its paper.
struct Page {
    size: DVec2,
    /// Millimetres on paper for one unit of the sheet, and where the sheet's origin comes to lie.
    scale: f64,
    shift: DVec2,
    setup: Option<PageSetup>,
}

impl Page {
    /// By the page setup: what is plotted has its lower left corner at the plot's origin, counted from
    /// the edge of what the plotter reaches.
    fn of(tab: &Tab, notes: &mut Vec<String>) -> Self {
        const FITTED: i64 = 16;
        let plot = part(&tab.plot);
        let own = part(&tab.own);
        let real = |code: i32| plot.real(code).filter(|x| x.abs() < FARTHEST).unwrap_or(0.0);
        let turned = plot.flags(73) & 1 == 1;
        let swap = |v: DVec2| if turned { DVec2::new(v.y, v.x) } else { v };
        let mut size = swap(DVec2::new(real(44), real(45)));
        if size.min_element() < 1.0 {
            let limits = own.point(10).zip(own.point(11)).map(|(a, b)| (b - a).truncate());
            size = limits.filter(|s| s.min_element() >= 1.0 && s.max_element() < FARTHEST).unwrap_or(DVec2::new(420.0, 297.0));
            notes.push(format!("the sheet's page setup has no paper size: {} x {} mm were taken from its limits", tidy(size.x), tidy(size.y)));
        }
        // Counterclockwise from the left when the paper is turned, the lower edge lies on its right.
        let margins = [40, 41, 42, 43].map(real);
        let from = if turned { DVec2::new(margins[1], margins[2]) } else { DVec2::new(margins[0], margins[1]) };
        let to = if turned { DVec2::new(margins[3], margins[0]) } else { DVec2::new(margins[2], margins[3]) };
        let window = match plot.whole(74) {
            Some(1) => own.point(14).zip(own.point(15)).map(|(a, b)| [a.truncate(), b.truncate()]),
            Some(4) => Some([DVec2::new(real(48), real(49)), DVec2::new(real(140), real(141))]),
            _ => None,
        };
        let window = window.map(|[a, b]| [a.min(b), a.max(b)]).filter(|[a, b]| {
            (*b - *a).min_element() > 0.0 && a.abs().max(b.abs()).max_element() < FARTHEST
        });
        let inches = if plot.whole(72) == Some(0) { 25.4 } else { 1.0 };
        let ratio = real(142) / real(143);
        let ratio = if ratio.is_finite() && ratio > 0.0 { ratio * inches } else { 1.0 };
        let scale = match window {
            Some([a, b]) if plot.flags(70) & FITTED != 0 && plot.whole(75) == Some(0) => ((size - from - to) / (b - a)).min_element(),
            _ => ratio,
        };
        let scale = if scale.is_finite() && (1e-6..=1e6).contains(&scale) { scale } else { 1.0 };
        let origin = DVec2::new(real(46), real(47));
        let shift = from + origin - window.map_or(DVec2::ZERO, |w| w[0]) * scale;
        // Kept as it is where a millimetre is a millimetre, so that things keep their numbers.
        let plain = !turned && scale == 1.0;
        let setup = plain.then(|| PageSetup { corner: -shift, margins, origin, flags: plot.flags(70), window: window.filter(|_| plot.whole(74) == Some(4)) });
        Self { size, scale, shift, setup }
    }
}

/// The paper of a size, with a name that gives the same size again.
fn paper(size: DVec2) -> Paper {
    let near = |p: &Paper| (p.size - size).abs().max_element() < 0.01;
    let named = ["A0", "A1", "A2", "A3", "A4"].iter().flat_map(|n| [n.to_string(), format!("{n} portrait")]);
    let named = named.filter_map(|n| Paper::from_name(&n).map(|p| (n, p))).find(|(_, p)| near(p));
    match named {
        Some((name, p)) => Paper { name, size: p.size },
        None => {
            let size = DVec2::new(tidy(size.x), tidy(size.y));
            Paper { name: format!("{}x{}", size.x, size.y), size }
        }
    }
}

/// Read one sheet of a DXF file, to be put on paper again as it is.
pub fn read_dxf_sheet(bytes: &[u8], options: &SheetOptions) -> Result<DxfSheet> {
    let sections = pairs::read(bytes)?;
    let (letters, tables, version) = opened(&sections);
    let file = File::of(&sections, &letters, &tables);
    let objects = items(&sections.objects);
    let mut tabs: Vec<Tab> = objects.iter().filter(|o| o.kind == "LAYOUT").filter_map(|o| Tab::of(o, &letters, &tables)).collect();
    tabs.retain(|t| !t.space.starts_with("*MODEL") && !t.space.starts_with("$MODEL"));
    tabs.sort_by_key(|t| t.order);
    let on_paper = |i: &&Item| i.flags(67) == 1;
    if tabs.is_empty() && file.model.iter().any(|i| on_paper(&i)) {
        // Before release 13 a file had one sheet, without a name.
        let limits = |name: &str| tables.point(name).map(DVec2::from_array);
        let size = limits("$PLIMMIN").zip(limits("$PLIMMAX")).map_or(DVec2::ZERO, |(a, b)| b - a);
        let number = |code, x| Pair { code, value: pairs::Value::Real(x) };
        let plot = vec![number(44, size.x), number(45, size.y)];
        tabs.push(Tab { name: "Layout1".into(), order: 1, space: "*PAPER_SPACE".into(), plot, own: Vec::new() });
    }
    let names: Vec<String> = tabs.iter().map(|t| t.name.clone()).collect();
    let wanted = options.sheet.trim();
    if tabs.is_empty() {
        return Err(cannot("it has no paper sheets (layouts), only a model, which `import_dxf` reads"));
    }
    let tab = if wanted.is_empty() { tabs.first() } else { tabs.iter().find(|t| t.name.trim().eq_ignore_ascii_case(wanted)) };
    let Some(tab) = tab else {
        return Err(cannot(format!("it has no sheet called '{wanted}'; its sheets are {}", names.join(", "))));
    };

    let mut notes = Vec::new();
    let page = Page::of(tab, &mut notes);
    // The sheet open when the file was saved has its entities with those of the model.
    let record = tables.block_names.iter().find(|(_, name)| name.to_uppercase() == tab.space).map(|(handle, _)| handle.clone());
    let open = !tabs.iter().any(|t| t.space == "*PAPER_SPACE") || tab.space == "*PAPER_SPACE";
    let mut here: Vec<Item> = file.sheets.get(&tab.space).cloned().unwrap_or_default();
    here.extend(file.model.iter().filter(on_paper).filter(|i| {
        let owner = i.owner().map(|o| letters.name(o).to_uppercase());
        let known = owner.as_ref().filter(|o| tables.block_names.contains_key(*o));
        known.map_or(open, |o| Some(o) == record.as_ref())
    }).cloned());
    file.sort(&tab.space, &mut here);

    let number = |name: &str| tables.number(name);
    let plot = part(&tab.plot);
    let plotting = Plotting {
        device: [2, 4].map(|code| plot.text(code).map(|t| letters.name(t)).unwrap_or_default()),
        styles: plot.text(7).map(|t| letters.name(t)).unwrap_or_default(),
        with_styles: plot.flags(70) & 32 != 0,
        scaled_weights: plot.flags(70) & 64 != 0,
        with_weights: plot.flags(70) & 128 != 0,
        weights_on_screen: number("$LWDISPLAY") == Some(1.0),
        dashes: number("$LTSCALE").filter(|k| *k > 0.0 && *k < FARTHEST).unwrap_or(1.0),
        dashes_on_paper: number("$PSLTSCALE") != Some(0.0),
        page: page.setup,
    };
    let model_unit = number("$INSUNITS").and_then(|n| UNITS.iter().find(|u| u.0 == n as i64)).map_or(1.0, |u| u.2);

    let own_options = DxfOptions { skip_layers: options.skip_layers.clone(), ..DxfOptions::default() };
    let mut build = Build::plain(&file, letters, tables, page.scale, &own_options);
    build.exact = true;
    build.pictures.clone_from(&options.pictures);
    for o in objects.iter().filter(|o| o.kind == "IMAGEDEF") {
        // Its own handle comes before its path.
        if let (Some(handle), Some(path)) = (o.text(5), o.text(1)) {
            let pixels = [10, 20].map(|c| o.real(c).unwrap_or(1.0).clamp(1.0, 1e6) as u32);
            let path = build.letters.name(path);
            build.picture_files.insert(build.letters.name(handle).to_uppercase(), PictureFile { path, pixels });
        }
    }
    for i in here.iter().chain(build.in_blocks()).filter(|i| i.kind == "INSERT" && !i.parts.is_empty()) {
        let block = build.letters.name(i.text(2).unwrap_or(b"")).to_uppercase();
        for a in &i.parts {
            let layer = build.tables.layer_named(build.letters.name(a.text(8).unwrap_or(b"0")));
            build.attribute_layers.entry(block.clone()).or_default().insert(layer);
        }
    }

    let mut target = build.target(false);
    let place = Place {
        at: DAffine3::from_translation(page.shift.extend(0.0)) * DAffine3::from_scale(DVec3::splat(page.scale)),
        host: None,
    };
    let (mut outside, mut cleared, mut skipped) = (0, 0, 0);
    let mut clear = Clear::new(&options.clear);
    for i in here.iter().filter(|i| i.kind != "VIEWPORT") {
        if i.kind == "INSERT" {
            let name = build.letters.name(i.text(2).unwrap_or(b""));
            let shown = build.shown_name(&name.to_uppercase(), &name);
            if options.skip_blocks.iter().any(|p| matches_name(p, &name) || matches_name(p, &shown)) {
                skipped += 1;
                continue;
            }
        }
        let before = target.drawing.entities.len();
        build.entity(i, &place, &mut target);
        let new = &target.drawing.entities[before..];
        let bounds = new.iter().filter_map(|e| e.shape.bounds(1.0)).reduce(|(lo, hi), (a, b)| (lo.min(a), hi.max(b)));
        let Some((lo, hi)) = bounds else { continue };
        let off = hi.cmplt(DVec2::ZERO).any() || lo.cmpgt(page.size).any();
        let picture = matches!(new, [e] if matches!(e.shape, Shape::Image(_)));
        if off {
            outside += 1;
        } else if !picture && clear.holds(lo, hi) {
            cleared += 1;
        } else {
            if i.kind == "INSERT" {
                let of_block = target.drawing.entities.split_off(before);
                target.drawing.entities.extend(clear.block_on_sheet(of_block));
            }
            continue;
        }
        target.drawing.entities.truncate(before);
    }
    for (n, what) in [
        (outside, "lie wholly outside the paper and are left out"),
        (skipped, "are blocks to skip and are left out"),
    ] {
        if n > 0 {
            notes.push(format!("{n} of the things on the sheet {what}"));
        }
    }
    let things = (cleared > 0).then(|| format!("{cleared} of the things on the sheet"));
    let texts = (clear.texts > 0).then(|| format!("{} texts inside its blocks, whose lines stay,", clear.texts));
    let gone: Vec<String> = things.into_iter().chain(texts).collect();
    if !gone.is_empty() {
        notes.push(format!("{} lie wholly in the parts of the paper to `clear` and are left out", gone.join(" and ")));
    }

    let viewports = views(&here, &mut build, &page, model_unit);
    let mut drawing = target.drawing;
    for v in &viewports {
        let edge = build.tables.layers.iter().find(|l| Some(&l.name) == v.edge.as_ref()).cloned();
        edge.map(|l| drawing.layer(l));
    }
    drawing.plotting = Some(Arc::new(plotting));
    // As a framed sheet, whose border is its own.
    let edge = drawing.layer(Layer::new(PAPER_EDGE, 8, Linetype::Continuous, 0));
    let paper = paper(page.size);
    drawing.push(edge, rectangle(DVec2::ZERO, paper.size));
    drawing.page = Some((DVec2::ZERO, paper.size));
    drawing.dim_styles = build.dim_styles();
    notes.extend(build.notes.lines());
    Ok(DxfSheet { name: tab.name.clone(), names, paper, drawing, viewports, version, notes })
}

/// The windows of a sheet through which the model is seen, without the one that is the sheet itself.
fn views(here: &[Item], build: &mut Build, page: &Page, model_unit: f64) -> Vec<Viewport> {
    const OFF: i64 = 0x20000;
    const CUT: i64 = 0x10000;
    const SMALLEST: f64 = 1e-6;
    let all: Vec<&Item> = here.iter().filter(|i| i.kind == "VIEWPORT").collect();
    // The sheet's own has the number 1. In files that count them anew it is the first of the file.
    let first = |i: &&&Item| i.text(5).and_then(|h| u64::from_str_radix(&build.letters.name(h), 16).ok()).unwrap_or(u64::MAX);
    let main = all.iter().position(|i| i.whole(69) == Some(1));
    let main = main.or_else(|| all.iter().min_by_key(first).and_then(|m| all.iter().position(|i| std::ptr::eq(*i, *m))));
    let mut out = Vec::new();
    for (n, i) in all.iter().enumerate().filter(|(n, _)| Some(*n) != main) {
        let _ = n;
        let status = i.flags(90);
        if status & OFF != 0 || i.whole(68) == Some(0) && !i.has(90) {
            build.notes.count("# viewports that are turned off are left out");
            continue;
        }
        let real = |code: i32| i.real(code).filter(|x| x.abs() < 1e13);
        let seen = (real(40), real(41), real(45), i.point(10));
        let (Some(width), Some(height), Some(tall), Some(middle)) = seen else {
            build.notes.count("# viewports without a size are left out");
            continue;
        };
        if width.min(height).min(tall) < SMALLEST {
            build.notes.count("# viewports without a size are left out");
            continue;
        }
        let way = i.point(16).unwrap_or(DVec3::Z).normalize_or(DVec3::Z);
        if way.z < 1.0 - 1e-9 {
            build.notes.count("# viewports that don't look at the model from the top are left out");
            continue;
        }
        if status & CUT != 0 {
            build.notes.count("# viewports cut to an outline are whole rectangles here");
        }
        let twist = i.real(51).unwrap_or(0.0).to_radians();
        let target = i.point(17).unwrap_or(DVec3::ZERO).truncate();
        let look_at = target + DVec2::from_angle(-twist).rotate(i.point(12).unwrap_or(DVec3::ZERO).truncate());
        let size = DVec2::new(width, height) * page.scale;
        let layer = build.tables.layer_named(build.letters.name(i.text(8).unwrap_or(b"0")));
        let layer = &build.tables.layers[layer];
        let hidden = i.pairs.iter().filter(|p| p.code == 331 || p.code == 341);
        let mut frozen: Vec<String> = Vec::new();
        for p in hidden {
            // Only the layers of handles that are layers.
            if let Some(name) = build.tables.layer_handles.get(&build.letters.name(p.text()).to_uppercase()) {
                let name = format!("{name}?");
                if !frozen.contains(&name) {
                    frozen.push(name);
                }
            }
        }
        let whole = Viewport {
            at: middle.truncate() * page.scale + page.shift - 0.5 * size,
            size,
            look_at: look_at * model_unit,
            scale: tidy(tall * model_unit / size.y),
            turn: twist,
            frozen,
            border: layer.plotted && !layer.frozen && !layer.off,
            edge: Some(layer.name.clone()),
        };
        // On paper a view ends where the paper does.
        let (lo, hi) = whole.corners();
        let (from, to) = (lo.max(DVec2::ZERO), hi.min(page.size));
        if (to - from).min_element() < SMALLEST {
            build.notes.count("# viewports that lie outside the paper are left out");
        } else if (from - lo).max_element() > SMALLEST || (hi - to).max_element() > SMALLEST {
            build.notes.count("# viewports that reach off the paper end at its edge here");
            let look_at = whole.transform().inverse().transform_point2(0.5 * (from + to));
            out.push(Viewport { at: from, size: to - from, look_at, ..whole });
        } else {
            out.push(whole);
        }
    }
    out
}
