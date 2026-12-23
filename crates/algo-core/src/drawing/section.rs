//! Cutting solids and meshes with a plane.
//!
//! The mesh is cut first: its triangles give crossing points that chain into loops, closed
//! wherever the mesh is. On an exact solid each point is then moved onto the solid's own faces
//! and the plane, and the run of points on one face becomes a line, an arc or, on a freeform
//! face, a polyline of exact points.
//!
//! A vertex lying in the plane counts as in front of it, so a cut exactly along a flat face
//! outlines the material behind that face, if there is any.

use std::collections::{BTreeMap, HashMap};

use glam::{DVec2, DVec3};

use super::merge::{Piece, Rank};
use super::source::{Source, extent, settle};
use super::view::{
    Blinds, Caps, Chord, Exact, ViewFrame, ViewSpec, check_crease, drawing_size, edge_pieces, feature_chords,
    finish, fit_circle, is_straight, prefix_of, prefixed, square_ends,
};
use super::{Drawing, Layer, Linetype, Path, Shape, arc_points, arc_steps, bad, unit};
use crate::error::{CoreError, Result};
use crate::geometry::Polyline;

/// A section drawing's cut and what shows behind it.
#[derive(Debug, Clone)]
pub struct SectionSpec {
    /// Any point on the cutting plane.
    pub origin: DVec3,
    /// The view, looking squarely at the plane.
    pub view: ViewSpec,
    /// Draw what lies behind the plane.
    pub beyond: bool,
    /// How far behind the plane to show; zero shows everything.
    pub depth: f64,
    /// Fill the cut faces with hatching.
    pub hatch: bool,
}

/// One piece of a cut outline.
#[derive(Debug, Clone, Copy)]
enum Seg {
    Line(DVec2, DVec2),
    Arc { center: DVec2, radius: f64, from: DVec2, to: DVec2, sweep: f64 },
}

impl Seg {
    fn ends(&self) -> (DVec2, DVec2) {
        match *self {
            Self::Line(a, b) | Self::Arc { from: a, to: b, .. } => (a, b),
        }
    }

    /// This piece with `next` added, when the two are one line or one arc.
    fn joined(&self, next: &Self, tol: f64) -> Option<Self> {
        match (*self, *next) {
            (Self::Line(a, b), Self::Line(_, c)) => {
                let d = (c - a).try_normalize()?;
                (d.perp_dot(b - a).abs() <= tol && d.dot(b - a) > 0.0 && d.dot(c - b) > 0.0).then_some(Self::Line(a, c))
            }
            (
                Self::Arc { center, radius, from, sweep, .. },
                Self::Arc { center: c, radius: r, to, sweep: more, .. },
            ) => (center.distance(c) <= 10.0 * tol
                && (radius - r).abs() <= 10.0 * tol
                && sweep * more > 0.0
                && (sweep + more).abs() < std::f64::consts::TAU + 1e-6)
                .then_some(Self::Arc { center, radius, from, to, sweep: sweep + more }),
            _ => None,
        }
    }
}

/// One outline of a cut.
struct CutLoop {
    path: Path,
    /// The crossing points on the mesh itself, for working out what the cut hides.
    raw: Vec<DVec2>,
}

/// The plane as a view: drawing axes, and the plane's height towards the viewer.
#[derive(Clone, Copy)]
struct Plane<'a> {
    frame: &'a ViewFrame,
    height: f64,
}

impl Plane<'_> {
    fn above(&self, p: DVec3) -> f64 {
        p.dot(self.frame.eye) - self.height
    }
}

/// A mesh crossing: the mesh edge crossed, by its vertices.
type EdgeKey = (u32, u32);

fn cut(source: &Source, plane: Plane, size: f64) -> Vec<CutLoop> {
    let snap = 1e-9 * size;
    let above: Vec<f64> = source
        .vertices
        .iter()
        .map(|&v| {
            let s = plane.above(v);
            if s.abs() <= snap { 0.0 } else { s }
        })
        .collect();
    // One segment per crossed triangle, from the edge that goes down through the plane to the
    // edge that comes back up, so neighbours run on from each other.
    let mut segs: Vec<(EdgeKey, EdgeKey, Option<u32>)> = Vec::new();
    for (t, f) in source.faces.iter().enumerate() {
        let up = f.map(|i| above[i as usize] >= 0.0);
        if up[0] == up[1] && up[1] == up[2] {
            continue;
        }
        let (mut down, mut back) = (None, None);
        for k in 0..3 {
            let (a, b) = (f[k], f[(k + 1) % 3]);
            let key = (a.min(b), a.max(b));
            match (up[k], up[(k + 1) % 3]) {
                (true, false) => down = Some(key),
                (false, true) => back = Some(key),
                _ => {}
            }
        }
        if let (Some(down), Some(back)) = (down, back) {
            segs.push((down, back, source.face_of.get(t).copied().flatten()));
        }
    }

    let mut starts: HashMap<EdgeKey, Vec<usize>> = HashMap::new();
    let mut stops: HashMap<EdgeKey, Vec<usize>> = HashMap::new();
    for (i, s) in segs.iter().enumerate() {
        starts.entry(s.0).or_default().push(i);
        stops.entry(s.1).or_default().push(i);
    }
    // Open outlines first, each from its start, then the closed ones.
    let mut order: Vec<usize> = (0..segs.len()).filter(|&i| !stops.contains_key(&segs[i].0)).collect();
    order.extend(0..segs.len());
    let mut used = vec![false; segs.len()];
    let mut loops = Vec::new();
    for first in order {
        if used[first] {
            continue;
        }
        used[first] = true;
        let mut keys = vec![segs[first].0, segs[first].1];
        let mut tags = vec![segs[first].2];
        loop {
            let at = keys[keys.len() - 1];
            if at == keys[0] {
                break;
            }
            let free = |list: Option<&Vec<usize>>| list?.iter().copied().find(|&i| !used[i]);
            // Neighbours wound the other way (a badly oriented mesh) are walked backwards.
            let (i, end) = match (free(starts.get(&at)), free(stops.get(&at))) {
                (Some(i), _) => (i, segs[i].1),
                (None, Some(i)) => (i, segs[i].0),
                (None, None) => break,
            };
            used[i] = true;
            keys.push(end);
            tags.push(segs[i].2);
        }
        let closed = keys.len() > 1 && keys[0] == keys[keys.len() - 1];
        if closed {
            keys.pop();
        }
        let points: Vec<DVec3> = keys
            .iter()
            .map(|&(a, b)| {
                let (sa, sb) = (above[a as usize], above[b as usize]);
                source.vertices[a as usize].lerp(source.vertices[b as usize], sa / (sa - sb))
            })
            .collect();
        if let Some(l) = outline(source, plane, &points, &tags, closed, size) {
            loops.push(l);
        }
    }
    loops
}

/// Turn a chain of crossing points into a path; `tags[k]` is the surface between points `k`
/// and `k + 1`.
fn outline(source: &Source, plane: Plane, points: &[DVec3], tags: &[Option<u32>], closed: bool, size: f64) -> Option<CutLoop> {
    let frame = plane.frame;
    let tol = 1e-7 * size;
    let raw: Vec<DVec2> = points.iter().map(|&p| frame.flat(p)).collect();
    let (n, count) = (points.len(), tags.len());
    let mut segs: Vec<Seg> = Vec::new();
    if source.surfs.is_empty() {
        segs.extend((0..count).map(|k| Seg::Line(raw[k], raw[(k + 1) % n])));
    } else {
        let on_plane = [(frame.eye * plane.height, frame.eye)];
        let reach = 0.02 * size;
        let exact = |p: DVec3, faces: &[Option<u32>]| -> DVec2 {
            let mut surfs = Vec::new();
            for f in faces.iter().flatten() {
                surfs.push(&source.surfs[*f as usize]);
            }
            let moved = settle(p, &surfs, &on_plane, reach).or_else(|| settle(p, &surfs[..surfs.len().min(1)], &on_plane, reach));
            frame.flat(moved.unwrap_or(p))
        };
        // Start where the face changes, so each face's run is whole.
        let shift = if closed { (0..count).find(|&k| tags[k] != tags[(k + count - 1) % count]).unwrap_or(0) } else { 0 };
        let one_face = closed && tags.iter().all(|t| *t == tags[0]);
        let mut k = 0;
        while k < count {
            let tag = tags[(shift + k) % count];
            let mut len = 1;
            while k + len < count && tags[(shift + k + len) % count] == tag {
                len += 1;
            }
            let at = |j: usize| points[(shift + k + j) % n];
            let before = if closed || k > 0 { tags[(shift + k + count - 1) % count] } else { tag };
            let after = if closed || k + len < count { tags[(shift + k + len) % count] } else { tag };
            let start = exact(at(0), &[tag, before]);
            let end = exact(at(len), &[tag, after]);
            let surf = tag.map(|f| &source.surfs[f as usize]);
            if surf.is_some_and(|s| s.is_flat()) && !one_face {
                segs.push(Seg::Line(start, end));
            } else {
                // Points between, with midpoints so a short run still shows its shape.
                let mut run = vec![start];
                for j in 0..len {
                    if surf.is_some() {
                        run.push(exact(0.5 * (at(j) + at(j + 1)), &[tag]));
                    }
                    run.push(if j + 1 == len { end } else { exact(at(j + 1), &[tag]) });
                }
                segs.extend(run_segments(&run, one_face, tol));
            }
            k += len;
        }
    }
    segs.retain(|s| {
        let (a, b) = s.ends();
        matches!(s, Seg::Arc { .. }) || a.distance(b) > tol
    });
    // Join pieces that carry on, then the last with the first.
    let mut joined: Vec<Seg> = Vec::with_capacity(segs.len());
    for s in segs {
        match joined.last().and_then(|l| l.joined(&s, 0.1 * tol)) {
            Some(both) => *joined.last_mut().expect("just matched") = both,
            None => joined.push(s),
        }
    }
    if closed
        && joined.len() > 2
        && let Some(both) = joined[joined.len() - 1].joined(&joined[0], 0.1 * tol)
    {
        joined[0] = both;
        joined.pop();
    }
    let mut vertices = Vec::with_capacity(joined.len() + 1);
    for s in &joined {
        match *s {
            Seg::Line(a, _) => vertices.push((a, 0.0)),
            Seg::Arc { center, radius, from, sweep, .. } => {
                // At most half a turn each, which every CAD program reads exactly.
                let parts = if sweep.abs() > std::f64::consts::PI + 1e-9 { 2 } else { 1 };
                let part = sweep / parts as f64;
                let bulge = (0.25 * part).tan();
                vertices.push((from, bulge));
                if parts == 2 {
                    let a = (from - center).to_angle() + part;
                    vertices.push((center + DVec2::from_angle(a) * radius, bulge));
                }
            }
        }
    }
    if !closed && let Some(last) = joined.last() {
        vertices.push((last.ends().1, 0.0));
    }
    let straight = vertices.iter().all(|v| v.1 == 0.0);
    let enough = if closed && straight { 3 } else { 2 };
    (vertices.len() >= enough).then_some(CutLoop { path: Path { vertices, closed }, raw })
}

/// The points of one curved face's run as a line, an arc, or a polyline.
fn run_segments(run: &[DVec2], whole: bool, tol: f64) -> Vec<Seg> {
    let (first, last) = (run[0], run[run.len() - 1]);
    if !whole && is_straight(run, tol) {
        return vec![Seg::Line(first, last)];
    }
    if let Some((center, radius)) = fit_circle(run, tol) {
        let sweep: f64 = run.windows(2).map(|w| (w[0] - center).angle_to(w[1] - center)).sum();
        return vec![Seg::Arc { center, radius, from: first, to: last, sweep }];
    }
    run.windows(2).map(|w| Seg::Line(w[0], w[1])).collect()
}

/// Group closed loops into regions: each outline with the holes directly inside it.
fn regions(loops: &[CutLoop], tol: f64) -> Vec<Vec<Path>> {
    let flat: Vec<Vec<DVec2>> = loops.iter().map(|l| l.path.flatten(tol)).collect();
    let inside = |p: DVec2, l: &[DVec2]| {
        (0..l.len())
            .filter(|&i| {
                let (a, b) = (l[i], l[(i + 1) % l.len()]);
                (a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y)
            })
            .count()
            % 2
            == 1
    };
    let closed: Vec<usize> = (0..loops.len()).filter(|&i| loops[i].path.closed).collect();
    let area: Vec<f64> = loops.iter().map(|l| l.path.area().abs()).collect();
    let around: BTreeMap<usize, Vec<usize>> = closed
        .iter()
        .map(|&i| {
            // Several points vote, since one may lie on a loop that touches this one.
            let l = &flat[i];
            let votes: Vec<DVec2> = (0..5).map(|k| l[k * l.len() / 5].lerp(l[(k * l.len() / 5 + 1) % l.len()], 0.37)).collect();
            let outer = closed
                .iter()
                .copied()
                .filter(|&j| j != i && area[j] > area[i] && votes.iter().filter(|&&p| inside(p, &flat[j])).count() >= 3)
                .collect();
            (i, outer)
        })
        .collect();
    let mut out: BTreeMap<usize, Vec<Path>> = BTreeMap::new();
    for &i in &closed {
        if around[&i].len().is_multiple_of(2) {
            out.insert(i, vec![loops[i].path.clone()]);
        }
    }
    for &i in &closed {
        if around[&i].len() % 2 == 1
            && let Some(&parent) = around[&i].iter().min_by(|a, b| area[**a].total_cmp(&area[**b]))
            && let Some(region) = out.get_mut(&parent)
        {
            region.push(loops[i].path.clone());
        }
    }
    out.into_values().collect()
}

/// The curves where a plane through `origin` with normal `normal` cuts `source`, in space. Arcs
/// are cut into chords at most `tolerance` off (zero picks 0.01% of the size).
pub fn section_curves(source: &Source, origin: DVec3, normal: DVec3, tolerance: f64) -> Result<Vec<Polyline>> {
    let frame = ViewFrame::looking(-unit(normal, "a section plane's normal")?)?;
    if !origin.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context: "section plane origin" });
    }
    cut_curves(source, Plane { frame: &frame, height: origin.dot(frame.eye) }, tolerance)
}

fn cut_curves(source: &Source, plane: Plane, tolerance: f64) -> Result<Vec<Polyline>> {
    if source.curve.is_some() {
        return Err(bad("a curve has no section; wire meshes or B-Rep solids"));
    }
    let Some((lo, hi)) = source.extent() else { return Ok(Vec::new()) };
    let size = (hi - lo).length();
    let tolerance = if tolerance > 0.0 { tolerance } else { 1e-4 * size };
    cut(source, plane, size)
        .iter()
        .map(|l| {
            let pts = match l.path.as_circle() {
                Some((c, r)) => {
                    let n = arc_steps(r, std::f64::consts::TAU, tolerance).max(24);
                    arc_points(0.0, std::f64::consts::TAU, n).take(n).map(|t| c + DVec2::from_angle(t) * r).collect()
                }
                None => l.path.flatten(tolerance),
            };
            Polyline::new(pts.into_iter().map(|p| plane.frame.lift(p, plane.height)).collect(), l.path.closed)
        })
        .collect()
}

/// Most planes one contour call cuts.
const MAX_CONTOURS: f64 = 10_000.0;

/// Sections at every multiple of `spacing` along `direction` (measured from `origin`), as each
/// level's distance and curves.
pub fn contour_curves(
    source: &Source,
    origin: DVec3,
    direction: DVec3,
    spacing: f64,
    tolerance: f64,
) -> Result<Vec<(f64, Vec<Polyline>)>> {
    let frame = ViewFrame::looking(-unit(direction, "a contour direction")?)?;
    if !origin.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context: "contour origin" });
    }
    if !(spacing.is_finite() && spacing > 0.0) {
        return Err(bad(format!("contour spacing must be > 0, got {spacing}")));
    }
    let base = origin.dot(frame.eye);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for &v in &source.vertices {
        let h = v.dot(frame.eye) - base;
        lo = lo.min(h);
        hi = hi.max(h);
    }
    if lo > hi {
        return if source.curve.is_some() { Err(bad("a curve has no contours; wire meshes or B-Rep solids")) } else { Ok(Vec::new()) };
    }
    let (first, last) = ((lo / spacing - 1e-9).ceil(), (hi / spacing + 1e-9).floor());
    if last - first >= MAX_CONTOURS {
        return Err(bad(format!(
            "a spacing of {spacing} gives {} contours; at most {MAX_CONTOURS} are cut, so use a wider spacing",
            last - first + 1.0
        )));
    }
    let mut out = Vec::new();
    let mut k = first;
    while k <= last {
        let level = k * spacing;
        let curves = cut_curves(source, Plane { frame: &frame, height: base + level }, tolerance)?;
        if !curves.is_empty() {
            out.push((level, curves));
        }
        k += 1.0;
    }
    Ok(out)
}

/// The part of a polygon below height zero.
fn below(tri: [DVec3; 3]) -> Vec<DVec3> {
    let mut out = Vec::with_capacity(4);
    for i in 0..3 {
        let (a, b) = (tri[i], tri[(i + 1) % 3]);
        if a.z <= 0.0 {
            out.push(a);
        }
        if (a.z < 0.0 && b.z > 0.0) || (a.z > 0.0 && b.z < 0.0) {
            out.push(a.lerp(b, a.z / (a.z - b.z)));
        }
    }
    out
}

/// The part of a chord with heights between `-depth` and zero; `None` when nothing is left.
fn clip(c: Chord, depth: f64, slack: f64) -> Option<Chord> {
    let (mut s, mut t) = (0.0f64, 1.0f64);
    let mut keep = |a: f64, b: f64| {
        if a < 0.0 && b < 0.0 {
            t = -1.0;
        } else if a < 0.0 {
            s = s.max(a / (a - b));
        } else if b < 0.0 {
            t = t.min(a / (a - b));
        }
    };
    keep(slack - c.a.z, slack - c.b.z);
    if depth > 0.0 {
        keep(c.a.z + depth + slack, c.b.z + depth + slack);
    }
    if t - s <= 1e-9 {
        return None;
    }
    let mix = |a: f64, b: f64, f: f64| a + (b - a) * f;
    let exact = match c.exact {
        Exact::Line(a, b) => Exact::Line(a.lerp(b, s), a.lerp(b, t)),
        Exact::Circle { center, radius, from, to } => {
            Exact::Circle { center, radius, from: mix(from, to, s), to: mix(from, to, t) }
        }
        Exact::Ellipse { center, major, ratio, from, to } => {
            Exact::Ellipse { center, major, ratio, from: mix(from, to, s), to: mix(from, to, t) }
        }
    };
    Some(Chord { a: c.a.lerp(c.b, s), b: c.a.lerp(c.b, t), exact, ..c })
}

/// Pieces that stand for a cut outline, so nothing else is drawn over it.
fn cover(path: &Path) -> impl Iterator<Item = (Rank, Piece)> + '_ {
    path.segments().filter(|(a, b, _)| a != b).map(|(a, b, bulge)| {
        let piece = if bulge == 0.0 {
            Piece::Line(a, b)
        } else {
            let (center, radius, start, sweep) = super::bulge_arc(a, b, bulge);
            Piece::Circle { center, radius, start: start.min(start + sweep), end: start.max(start + sweep) }
        };
        (Rank { level: 0, layer: None }, piece)
    })
}

/// Draw `sources` cut by a plane, looking at the plane.
pub fn section_drawing(sources: &[Source], spec: &SectionSpec) -> Result<Drawing> {
    check_crease(spec.view.crease_deg)?;
    if !spec.origin.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context: "section plane origin" });
    }
    if !spec.depth.is_finite() || spec.depth < 0.0 {
        return Err(bad(format!("section depth must be zero (no limit) or more, got {}", spec.depth)));
    }
    let size = drawing_size(sources)?;
    let frame = &spec.view.frame;
    let plane = Plane { frame, height: spec.origin.dot(frame.eye) };
    let cuts: Vec<Vec<CutLoop>> = sources.iter().map(|s| cut(s, plane, size)).collect();

    let mut drawing = Drawing { frame: Some(*frame), ..Drawing::default() };
    for (i, loops) in cuts.iter().enumerate() {
        let prefix = prefix_of(&spec.view.prefixes, i);
        if loops.is_empty() {
            continue;
        }
        if spec.hatch && loops.iter().any(|l| l.path.closed) {
            let layer = drawing.layer(Layer::new(prefixed(prefix, "HATCH"), 8, Linetype::Continuous, 13));
            for region in regions(loops, 1e-5 * size) {
                drawing.push(layer, Shape::Hatch(region));
            }
        }
        let layer = drawing.layer(Layer::new(prefixed(prefix, "CUT"), 7, Linetype::Continuous, 50));
        for l in loops {
            let shape = match (l.path.as_circle(), &l.path.vertices[..]) {
                (Some((center, radius)), _) => Shape::Circle { center, radius },
                (None, &[(a, 0.0), (b, _)]) if !l.path.closed => Shape::Line(a, b),
                _ => Shape::Path(l.path.clone()),
            };
            drawing.push(layer, shape);
        }
    }

    let mut pieces: Vec<(Rank, Piece)> = cuts.iter().flatten().flat_map(|l| cover(&l.path)).collect();
    // What is cut lies in the cutting plane.
    let mut edges: Vec<(DVec3, DVec3, bool)> = cuts
        .iter()
        .flatten()
        .flat_map(|l| l.raw.windows(2).map(|w| (w[0], w[1])).chain(l.path.closed.then(|| (l.raw[l.raw.len() - 1], l.raw[0]))))
        .map(|(a, b)| (a.extend(plane.height), b.extend(plane.height), false))
        .collect();
    if spec.beyond {
        let drop = |mut p: DVec3| {
            p.z -= plane.height;
            p
        };
        let mut triangles = Vec::new();
        for (item, s) in sources.iter().enumerate() {
            for (t, f) in s.faces.iter().enumerate() {
                let owner = (item, s.face_of.get(t).copied().flatten());
                let part = below(f.map(|i| drop(frame.project(s.vertices[i as usize]))));
                for k in 2..part.len() {
                    triangles.push((owner, [part[0], part[k - 1], part[k]]));
                }
            }
        }
        let slack = 1e-9 * size;
        let chords: Vec<Chord> = sources
            .iter()
            .enumerate()
            .flat_map(|(i, s)| feature_chords(s, i, frame, spec.view.crease_deg, size))
            .filter_map(|c| clip(Chord { a: drop(c.a), b: drop(c.b), ..c }, spec.depth, slack))
            .collect();
        let back = DVec3::Z * plane.height;
        edges.extend(chords.iter().map(|c| (c.a + back, c.b + back, c.round.is_some())));
        let caps = Caps::new(
            cuts.iter()
                .map(|loops| loops.iter().filter(|l| l.path.closed).map(|l| l.raw.clone()).collect())
                .collect(),
        );
        pieces.extend(edge_pieces(&mut drawing, &chords, &Blinds::new(&triangles, size), Some(&caps), &spec.view, size));
    }
    drawing.square_ends = square_ends(&edges);
    finish(&mut drawing, pieces, size);
    if drawing.entities.is_empty() {
        let (lo, hi) = extent(sources).expect("checked above");
        let ends: Vec<f64> = (0..8)
            .map(|k| plane.above(DVec3::new([lo.x, hi.x][k & 1], [lo.y, hi.y][k >> 1 & 1], [lo.z, hi.z][k >> 2])))
            .collect();
        if ends.iter().all(|&h| h > 0.0) {
            return Err(bad(
                "the section plane misses the geometry, which lies wholly on the viewer's side; move the plane or turn the direction round",
            ));
        }
        return Err(bad("the section plane misses the geometry and nothing shows behind it; move the plane"));
    }
    Ok(drawing)
}
