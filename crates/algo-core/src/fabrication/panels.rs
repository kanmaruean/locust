//! Laying panels flat, labelling them and putting them on sheets of material.

use std::collections::{BTreeMap, BTreeSet};

use glam::{DVec2, DVec3};

use super::lettering::{self, UP, contains};
use super::nest::{Place, Stock, Turning, convex_hull, corners, pack, smallest_box, twice_area};
use super::{bad, closed_path, csv, layer};
use crate::drawing::{Drawing, Linetype, ViewFrame, Shape};
use crate::error::{CoreError, Result};
use crate::geometry::Polyline;

/// Most panels one plan takes.
const MAX_PANELS: usize = 5000;
/// Smallest side of a panel in mm; less than this means the unit is wrong.
const MIN_SIDE_MM: f64 = 1.0;
/// Corners this close, in mm, to the line between their neighbours are left out.
const STRAIGHT_MM: f64 = 1e-3;
/// Normals this close to straight up or down (the sine of the angle) leave a panel no up
/// direction of its own; y is then up, as on a plan.
const LEVEL: f64 = 1e-3;

/// What a panel is cut from.
#[derive(Debug, Clone, PartialEq)]
pub struct PanelStock {
    /// Empty when not given.
    pub material: String,
    /// Zero when not given.
    pub thickness_mm: f64,
    /// Zero when not given.
    pub density_kg_m3: f64,
}

/// Panels to cut, in space.
#[derive(Debug, Clone, Copy)]
pub struct CuttingJob<'a> {
    /// Closed outlines, counterclockwise around the side that ends up facing up.
    pub outlines: &'a [&'a Polyline],
    /// Openings in the panels, in any order.
    pub holes: &'a [&'a Polyline],
    /// One per panel; none to number them P1, P2, ...
    pub labels: &'a [String],
    /// One for all panels, or one each.
    pub stock: &'a [PanelStock],
}

#[derive(Debug, Clone, PartialEq)]
pub struct CuttingSpec {
    /// Metres per unit of the panels.
    pub unit_m: f64,
    pub sheet_mm: DVec2,
    /// Kept free along the sheet's edges.
    pub margin_mm: f64,
    /// Kept free between parts.
    pub spacing_mm: f64,
    pub turning: Turning,
    /// Panels with a corner further than this from one plane are not cut.
    pub flat_tolerance_mm: f64,
    /// Height of the labels, smaller on parts without the room.
    pub label_mm: f64,
}

/// What became of one panel.
#[derive(Debug, Clone, PartialEq)]
pub struct PanelResult {
    pub label: String,
    /// The sheet it is on, from 1; none when it was left out.
    pub sheet: Option<usize>,
    /// Longer and shorter side of the smallest rectangle around it, in mm; none if it isn't flat.
    pub size_mm: Option<DVec2>,
    /// Without its openings; none if it isn't flat.
    pub area_m2: Option<f64>,
    /// How far its corners are from one plane, at most.
    pub off_flat_mm: f64,
    /// Why it was left out; empty when it is on a sheet.
    pub problem: String,
    /// Its outline and openings as cut, where they lie on the drawing.
    pub placed: Vec<Vec<DVec2>>,
}

/// One sheet of the plan.
#[derive(Debug, Clone, PartialEq)]
pub struct SheetUse {
    pub stock: PanelStock,
    pub parts: usize,
    /// Share of the sheet's area that ends up as parts.
    pub used: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CuttingPlan {
    pub panels: Vec<PanelResult>,
    pub sheets: Vec<SheetUse>,
    /// The sheets with the labelled parts on them.
    pub drawing: Drawing,
    /// Where each part goes in the design: outlines with labels, seen from the sides they face.
    pub key: Drawing,
    /// One line per panel, as CSV.
    pub table: String,
}

/// A panel laid flat, in mm, seen from the side its normal points to, its up direction along y.
struct FlatPanel {
    outline: Vec<DVec2>,
    holes: Vec<Vec<DVec2>>,
}

/// A panel in space, in mm, with the plane through it.
struct Panel {
    outline: Vec<DVec3>,
    holes: Vec<Vec<DVec3>>,
    middle: DVec3,
    normal: DVec3,
    off_flat: f64,
}

impl Panel {
    fn new(outline: Vec<DVec3>) -> Result<Self> {
        let middle = outline.iter().sum::<DVec3>() / outline.len() as f64;
        let n = outline.len();
        let normal = (0..n)
            .map(|i| (outline[i] - middle).cross(outline[(i + 1) % n] - middle))
            .sum::<DVec3>()
            .try_normalize()
            .ok_or_else(|| bad("its corners enclose no area"))?;
        let off_flat = outline.iter().map(|p| (*p - middle).dot(normal).abs()).fold(0.0, f64::max);
        Ok(Self { outline, holes: Vec::new(), middle, normal, off_flat })
    }

    /// The panel's right and up directions, seen from the side its normal points to.
    fn axes(&self) -> [DVec3; 2] {
        let level = DVec3::Z.cross(self.normal).length() < LEVEL;
        let up = if level { DVec3::Y } else { DVec3::Z };
        let right = up.cross(self.normal).normalize_or(DVec3::X);
        [right, self.normal.cross(right)]
    }

    fn flat(&self) -> FlatPanel {
        let [right, up] = self.axes();
        let lay = |l: &[DVec3]| {
            let l: Vec<DVec2> = l.iter().map(|p| DVec2::new((*p - self.middle).dot(right), (*p - self.middle).dot(up))).collect();
            without_straight_corners(l)
        };
        FlatPanel { outline: lay(&self.outline), holes: self.holes.iter().map(|h| lay(h)).collect() }
    }
}

fn without_straight_corners(mut l: Vec<DVec2>) -> Vec<DVec2> {
    let mut i = 0;
    while l.len() > 3 && i < l.len() {
        let n = l.len();
        let (a, p, b) = (l[(i + n - 1) % n], l[i], l[(i + 1) % n]);
        let side = b - a;
        let along = (p - a).dot(side) / side.length_squared();
        let off = (p - a).perp_dot(side).abs() / side.length();
        // A corner that turns back on itself stays: it is no part of a straight side.
        if p.distance(a) <= STRAIGHT_MM || (off <= STRAIGHT_MM && (0.0..=1.0).contains(&along)) {
            l.remove(i);
        } else {
            i += 1;
        }
    }
    l
}

/// Whether a closed outline crosses or touches itself.
fn crosses_itself(l: &[DVec2]) -> bool {
    let n = l.len();
    let side = |a: DVec2, b: DVec2, p: DVec2| (b - a).perp_dot(p - a);
    (0..n).any(|i| {
        let (a, b) = (l[i], l[(i + 1) % n]);
        (i + 2..n).filter(|&j| (j + 1) % n != i).any(|j| {
            let (c, d) = (l[j], l[(j + 1) % n]);
            a.min(b).cmple(c.max(d)).all()
                && c.min(d).cmple(a.max(b)).all()
                && side(a, b, c) * side(a, b, d) <= 0.0
                && side(c, d, a) * side(c, d, b) <= 0.0
        })
    })
}

/// Put each hole in the panel it lies in.
fn put_holes(panels: &mut [Panel], holes: &[Vec<DVec3>], tolerance: f64) -> Result<()> {
    let flats: Vec<(DVec3, f64, Vec<DVec2>)> = panels
        .iter()
        .map(|p| {
            let reach = p.outline.iter().map(|q| q.distance(p.middle)).fold(0.0, f64::max);
            (p.middle, reach, p.flat().outline)
        })
        .collect();
    for (k, hole) in holes.iter().enumerate() {
        let at = hole.iter().sum::<DVec3>() / hole.len() as f64;
        let mut home: Option<(f64, usize)> = None;
        for (i, (middle, reach, outline)) in flats.iter().enumerate() {
            if at.distance(*middle) > *reach {
                continue;
            }
            let p = &panels[i];
            let [right, up] = p.axes();
            let off = hole.iter().map(|q| (*q - *middle).dot(p.normal).abs()).fold(0.0, f64::max);
            let inside = |q: &DVec3| contains(outline, DVec2::new((*q - *middle).dot(right), (*q - *middle).dot(up)));
            if off <= p.off_flat + tolerance && hole.iter().all(inside) && home.is_none_or(|(o, _)| off < o) {
                home = Some((off, i));
            }
        }
        let Some((_, i)) = home else {
            return Err(bad(format!("hole {k} lies in none of the panels; every hole has to be inside an outline and in its plane")));
        };
        panels[i].holes.push(hole.clone());
    }
    Ok(())
}

fn check(job: &CuttingJob, spec: &CuttingSpec) -> Result<()> {
    let n = job.outlines.len();
    if n == 0 {
        return Err(bad("there are no panels to cut"));
    }
    if n > MAX_PANELS {
        return Err(bad(format!("{n} panels are more than the {MAX_PANELS} one plan takes; cut them in parts")));
    }
    if job.stock.len() != 1 && job.stock.len() != n {
        return Err(bad(format!("{} materials for {n} panels; give one for all or one per panel", job.stock.len())));
    }
    if !job.labels.is_empty() && job.labels.len() != n {
        return Err(bad(format!("{} labels for {n} panels; give one per panel", job.labels.len())));
    }
    let mut seen = BTreeSet::new();
    for l in job.labels {
        lettering::check_label(l)?;
        if !seen.insert(l.trim().to_ascii_uppercase()) {
            return Err(bad(format!("two panels have the label '{}'; each needs its own", l.trim())));
        }
    }
    let above = |v: f64, what: &str| {
        if v.is_finite() && v > 0.0 { Ok(()) } else { Err(bad(format!("{what} must be more than 0, got {v}"))) }
    };
    let least = |v: f64, what: &str| {
        if v.is_finite() && v >= 0.0 { Ok(()) } else { Err(bad(format!("{what} must be 0 or more, got {v}"))) }
    };
    above(spec.unit_m, "model_unit_m")?;
    above(spec.sheet_mm.x, "sheet_width_mm")?;
    above(spec.sheet_mm.y, "sheet_height_mm")?;
    above(spec.label_mm, "label_height_mm")?;
    least(spec.margin_mm, "margin_mm")?;
    least(spec.spacing_mm, "spacing_mm")?;
    least(spec.flat_tolerance_mm, "flat_tolerance_mm")?;
    if 2.0 * spec.margin_mm >= spec.sheet_mm.min_element() {
        return Err(bad(format!("a margin of {} mm leaves nothing of the sheet", spec.margin_mm)));
    }
    for s in job.stock {
        least(s.thickness_mm, "thickness_mm")?;
        least(s.density_kg_m3, "density_kg_m3")?;
    }
    Ok(())
}

/// Lay the panels of `job` flat and put them on sheets, one material and thickness to a sheet.
pub fn plan_cutting(job: &CuttingJob, spec: &CuttingSpec) -> Result<CuttingPlan> {
    check(job, spec)?;
    let mm = 1000.0 * spec.unit_m;
    let loops = |curves: &[&Polyline], what: &str| -> Result<Vec<Vec<DVec3>>> {
        curves
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let mut pts: Vec<DVec3> = c.points().iter().map(|p| *p * mm).collect();
                // An open curve that comes back to its start is closed too.
                let returns = pts.len() > 3 && pts[0].distance(pts[pts.len() - 1]) <= STRAIGHT_MM;
                if returns {
                    pts.pop();
                } else if !c.is_closed() {
                    return Err(bad(format!("{what} {i} is an open curve; it needs a closed outline")));
                }
                if pts.iter().any(|p| !p.is_finite()) {
                    return Err(CoreError::NonFiniteCoordinate { context: "panel outline" });
                }
                Ok(pts)
            })
            .collect()
    };
    let labels: Vec<String> = match job.labels {
        [] => (1..=job.outlines.len()).map(|i| format!("P{i}")).collect(),
        given => given.iter().map(|l| l.trim().to_string()).collect(),
    };
    let mut panels = loops(job.outlines, "panel")?
        .into_iter()
        .zip(&labels)
        .map(|(o, label)| Panel::new(o).map_err(|e| bad(format!("panel {label}: {}", reason(e)))))
        .collect::<Result<Vec<_>>>()?;
    put_holes(&mut panels, &loops(job.holes, "hole")?, spec.flat_tolerance_mm.max(STRAIGHT_MM))?;

    // Which panels can be cut, and what from.
    let usable = spec.sheet_mm - DVec2::splat(2.0 * spec.margin_mm);
    let stock_of = |i: usize| &job.stock[if job.stock.len() == 1 { 0 } else { i }];
    let flats: Vec<FlatPanel> = panels.iter().map(Panel::flat).collect();
    let mut results: Vec<PanelResult> = Vec::new();
    for ((p, flat), label) in panels.iter().zip(&flats).zip(&labels) {
        let size = smallest_box(&convex_hull(&flat.outline));
        if size.y < MIN_SIDE_MM {
            return Err(bad(format!(
                "panel {label} is {:.3} x {:.3} mm, too small to cut; check `model_unit_m` (1 for metres, 0.001 for millimetres)",
                size.x, size.y
            )));
        }
        let problem = if p.off_flat > spec.flat_tolerance_mm {
            format!("not flat: corners {:.1} mm off one plane", p.off_flat)
        } else if crosses_itself(&flat.outline) {
            "its outline crosses itself".to_string()
        } else {
            String::new()
        };
        let known = problem.is_empty();
        let area = 0.5 * (twice_area(&flat.outline).abs() - flat.holes.iter().map(|h| twice_area(h).abs()).sum::<f64>());
        results.push(PanelResult {
            label: label.clone(),
            sheet: None,
            size_mm: known.then_some(size),
            area_m2: known.then_some(area * 1e-6),
            off_flat_mm: p.off_flat,
            problem,
            placed: Vec::new(),
        });
    }
    let mut groups: Vec<(&PanelStock, Vec<usize>)> = Vec::new();
    for i in (0..panels.len()).filter(|&i| results[i].problem.is_empty()) {
        match groups.iter_mut().find(|(s, _)| *s == stock_of(i)) {
            Some((_, members)) => members.push(i),
            None => groups.push((stock_of(i), vec![i])),
        }
    }

    let mut sheets: Vec<SheetUse> = Vec::new();
    let mut places: Vec<Option<Place>> = vec![None; panels.len()];
    for (stock, members) in groups {
        let outlines: Vec<&[DVec2]> = members.iter().map(|&i| &flats[i].outline[..]).collect();
        let packed = pack(&outlines, &Stock { size: usable, spacing: spec.spacing_mm }, spec.turning);
        let first = sheets.len();
        for (&i, place) in members.iter().zip(packed) {
            let Some(place) = place else {
                results[i].problem = "too big for the sheet".to_string();
                continue;
            };
            let sheet = first + place.sheet;
            while sheets.len() <= sheet {
                sheets.push(SheetUse { stock: stock.clone(), parts: 0, used: 0.0 });
            }
            sheets[sheet].parts += 1;
            sheets[sheet].used += results[i].area_m2.unwrap_or(0.0) * 1e6 / (spec.sheet_mm.x * spec.sheet_mm.y);
            results[i].sheet = Some(sheet + 1);
            places[i] = Some(Place { sheet, by: place.by + DVec2::splat(spec.margin_mm), ..place });
        }
    }
    if sheets.is_empty() {
        let first = &results[0];
        let size = first.size_mm.map(|s| format!(" ({:.0} x {:.0} mm)", s.x, s.y)).unwrap_or_default();
        return Err(bad(format!(
            "none of the {} panels can be cut; {}{size} is {}. Set `flat` on surface_panels or use triangles for panels that aren't flat, \
             and check the sheet's size and `model_unit_m` for ones too big",
            results.len(),
            first.label,
            first.problem
        )));
    }

    let drawing = draw_sheets(&flats, &places, &mut results, &sheets, spec);
    let key = draw_key(&panels, &results, spec);
    let table = table(&results, |i| stock_of(i));
    Ok(CuttingPlan { panels: results, sheets, drawing, key, table })
}

fn reason(e: CoreError) -> String {
    match e {
        CoreError::InvalidParameter(m) => m,
        other => other.to_string(),
    }
}

/// `9`, `12.5`: a size as people write it.
fn short(v: f64) -> String {
    format!("{}", (v * 10.0).round() / 10.0)
}

fn draw_sheets(
    flats: &[FlatPanel],
    places: &[Option<Place>],
    results: &mut [PanelResult],
    sheets: &[SheetUse],
    spec: &CuttingSpec,
) -> Drawing {
    let mut d = Drawing::default();
    let cut = d.layer(layer("CUT", 1, Linetype::Continuous));
    let holes = d.layer(layer("CUT-HOLES", 6, Linetype::Continuous));
    let labels = d.layer(layer("LABELS", 5, Linetype::Continuous));
    let edges = d.layer(layer("SHEET", 8, Linetype::Continuous));
    let notes = d.layer(layer("NOTES", 8, Linetype::Continuous));
    let add = |d: &mut Drawing, l: usize, shapes: Vec<Shape>| shapes.into_iter().for_each(|s| d.push(l, s));

    // Sheets in rows of about as many as there are rows, the first at the origin.
    let size = spec.sheet_mm;
    let gap = 0.15 * size.max_element();
    let across = ((sheets.len() as f64 * size.y / size.x).sqrt().ceil() as usize).max(1);
    let corner = |s: usize| DVec2::new((s % across) as f64 * (size.x + gap), -((s / across) as f64) * (size.y + gap));
    let note = 0.025 * size.max_element();
    // A line of text no longer than a row of sheets is wide.
    let line = |text: &str, left: DVec2, room: f64| {
        let height = note.min(room / lettering::width(text));
        lettering::letter(text, left + DVec2::new(0.5 * lettering::width(text) * height, 0.0), height, DVec2::X)
    };
    for (s, sheet) in sheets.iter().enumerate() {
        let at = corner(s);
        let around = [DVec2::ZERO, DVec2::new(size.x, 0.0), size, DVec2::new(0.0, size.y)];
        d.push(edges, closed_path(around.map(|p| at + p)));
        let mut title = format!("SHEET {} OF {}  {} X {} MM", s + 1, sheets.len(), short(size.x), short(size.y));
        if sheet.stock.thickness_mm > 0.0 {
            title += &format!("  T={}", short(sheet.stock.thickness_mm));
        }
        if !sheet.stock.material.is_empty() {
            title += &format!("  {}", sheet.stock.material);
        }
        add(&mut d, notes, line(&title, at + DVec2::new(0.0, -1.2 * note), size.x));
    }
    for ((flat, place), r) in flats.iter().zip(places).zip(results.iter_mut()) {
        let Some(place) = place else { continue };
        let at = corner(place.sheet);
        let put = |p: DVec2| place.put(p) + at;
        let lay = |l: &[DVec2]| l.iter().map(|&p| put(p)).collect::<Vec<_>>();
        r.placed = std::iter::once(&flat.outline).chain(&flat.holes).map(|l| lay(l)).collect();
        d.push(cut, closed_path(r.placed[0].iter().copied()));
        for h in &r.placed[1..] {
            d.push(holes, closed_path(h.iter().copied()));
        }
        let text = format!("{UP}{}", r.label);
        let (middle, height) = lettering::fit(&text, &flat.outline, &flat.holes, spec.label_mm);
        add(&mut d, labels, lettering::letter(&text, put(middle), height, DVec2::from_angle(place.angle)));
    }

    // What is missing is said on the drawing too, since the table may not travel with it.
    let mut left_out: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for r in results.iter().filter(|r| !r.problem.is_empty()) {
        left_out.entry(r.problem.split(':').next().unwrap_or_default()).or_default().push(&r.label);
    }
    let rows = sheets.len().div_ceil(across);
    let mut at = DVec2::new(0.0, corner((rows - 1) * across).y - 5.0 * note);
    for (why, who) in left_out {
        const SHOWN: usize = 20;
        let more = if who.len() > SHOWN { format!(" AND {} MORE", who.len() - SHOWN) } else { String::new() };
        let text = format!("NOT ON THE SHEETS, {why}: {}{more}", who[..who.len().min(SHOWN)].join(", "));
        add(&mut d, notes, line(&text, at, across as f64 * (size.x + gap) - gap));
        at.y -= 2.0 * note;
    }
    d
}

/// The panels as they stand, seen from the sides they face.
fn draw_key(panels: &[Panel], results: &[PanelResult], spec: &CuttingSpec) -> Drawing {
    let mut d = Drawing::default();
    let lines = d.layer(layer("KEY", 7, Linetype::Continuous));
    let labels = d.layer(layer("KEY-LABELS", 5, Linetype::Continuous));
    let missing = d.layer(layer("KEY-LEFT-OUT", 1, Linetype::Continuous));
    // A view for each side, each panel on the one it faces most; ties go to the first.
    let views: Vec<(&str, ViewFrame)> = ["top", "front", "right", "back", "left", "bottom"]
        .into_iter()
        .filter_map(|n| Some((n, ViewFrame::named(n).ok()?)))
        .collect();
    let mut on: Vec<Vec<usize>> = vec![Vec::new(); views.len()];
    for (i, p) in panels.iter().enumerate() {
        let mut faces = 0;
        for v in 1..views.len() {
            if p.normal.dot(views[v].1.eye) > p.normal.dot(views[faces].1.eye) + 1e-6 {
                faces = v;
            }
        }
        on[faces].push(i);
    }
    let seen: Vec<_> = views
        .iter()
        .zip(&on)
        .filter(|(_, on)| !on.is_empty())
        .map(|((name, frame), on)| {
            let flat = |l: &Vec<DVec3>| l.iter().map(|p| DVec2::new(p.dot(frame.right), p.dot(frame.up))).collect::<Vec<_>>();
            let outlines: Vec<(usize, Vec<Vec<DVec2>>)> =
                on.iter().map(|&i| (i, std::iter::once(&panels[i].outline).chain(&panels[i].holes).map(flat).collect())).collect();
            let points: Vec<DVec2> = outlines.iter().flat_map(|(_, l)| l[0].iter().copied()).collect();
            (*name, outlines, corners(&points))
        })
        .collect();
    let biggest = seen.iter().map(|(.., (lo, hi))| (*hi - *lo).max_element()).fold(0.0, f64::max);
    let title = 0.03 * biggest;
    let mut x = 0.0;
    for (name, outlines, (lo, hi)) in seen {
        let by = DVec2::new(x, 0.0) - lo;
        for (i, loops) in outlines {
            let r = &results[i];
            let l = if r.problem.is_empty() { lines } else { missing };
            let loops: Vec<Vec<DVec2>> = loops.into_iter().map(|l| l.into_iter().map(|p| p + by).collect()).collect();
            loops.iter().for_each(|o| d.push(l, closed_path(o.iter().copied())));
            let (at, height) = lettering::fit(&r.label, &loops[0], &loops[1..], 4.0 * spec.label_mm);
            lettering::letter(&r.label, at, height, DVec2::X).into_iter().for_each(|s| d.push(labels, s));
        }
        let middle = DVec2::new(x + 0.5 * (hi.x - lo.x), -2.0 * title);
        lettering::letter(name, middle, title, DVec2::X).into_iter().for_each(|s| d.push(labels, s));
        x += (hi.x - lo.x).max(lettering::width(name) * title) + 0.1 * biggest;
    }
    d
}

fn table<'a>(results: &[PanelResult], stock_of: impl Fn(usize) -> &'a PanelStock) -> String {
    let header = [
        "label", "sheet", "length_mm", "width_mm", "area_m2", "thickness_mm", "material", "weight_kg", "off_flat_mm", "left_out_because",
    ];
    let known = |v: Option<String>| v.unwrap_or_default();
    csv(
        &header,
        results.iter().enumerate().map(|(i, r)| {
            let s = stock_of(i);
            let weight = r.area_m2.map(|a| a * 1e-3 * s.thickness_mm * s.density_kg_m3).filter(|w| *w > 0.0);
            vec![
                r.label.clone(),
                known(r.sheet.map(|s| s.to_string())),
                known(r.size_mm.map(|s| format!("{:.1}", s.x))),
                known(r.size_mm.map(|s| format!("{:.1}", s.y))),
                known(r.area_m2.map(|a| format!("{a:.4}"))),
                known((s.thickness_mm > 0.0).then(|| s.thickness_mm.to_string())),
                s.material.clone(),
                known(weight.map(|w| format!("{w:.2}"))),
                format!("{:.2}", r.off_flat_mm),
                r.problem.clone(),
            ]
        }),
    )
}
