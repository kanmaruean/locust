//! Cutting a grid of points into panels: quads, triangles, diamonds, hexagons and brick bond,
//! with joints between them, openings in them, a thickness, and flat versions for sheet material.

use std::str::FromStr;

use glam::{DVec2, DVec3};

use super::{PointGrid, bad};
use crate::error::{CoreError, Result};
use crate::geometry::{Mesh, Polyline};
use crate::import::triangulate_polygon;

/// The shape panels are cut in. All take their corners from the grid's points.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PanelPattern {
    /// One panel per cell.
    Quad,
    /// Each cell split along its shorter diagonal.
    Triangle,
    /// Diamonds two cells across, with triangles along the edges.
    Diamond,
    /// Hexagons four cells wide and two high (three cells of width each, as they interlock).
    Hexagon,
    /// Panels two cells wide, each row shifted by one cell.
    Brick,
}

impl FromStr for PanelPattern {
    type Err = CoreError;
    fn from_str(s: &str) -> Result<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "quad" => Ok(Self::Quad),
            "triangle" => Ok(Self::Triangle),
            "diamond" => Ok(Self::Diamond),
            "hexagon" => Ok(Self::Hexagon),
            "brick" => Ok(Self::Brick),
            other => Err(bad(format!("unknown pattern '{other}'; use quad, triangle, diamond, hexagon or brick"))),
        }
    }
}

/// How to make panels.
#[derive(Debug, Clone, PartialEq)]
pub struct PanelSpec {
    pub pattern: PanelPattern,
    /// Turn the pattern by 90 degrees, so its rows run along v.
    pub turn: bool,
    /// Width of the joint between panels; each panel is cut back by half of it all round.
    pub gap: f64,
    /// Thickness along each panel's normal (negative: behind the surface; 0: a sheet).
    pub thickness: f64,
    /// Move each panel's corners onto one plane.
    pub flat: bool,
}

/// One panel.
#[derive(Debug, Clone, PartialEq)]
pub struct Panel {
    /// Its outline, counterclockwise around its normal.
    pub outline: Polyline,
    pub opening: Option<Polyline>,
    pub mesh: Mesh,
    pub center: DVec3,
    pub normal: DVec3,
    /// Area of the panel's face, less its opening.
    pub area: f64,
    /// How far the grid's corners of the panel are from one plane, at most.
    pub warp: f64,
}

/// A panel's corners as `(i, j)` in the grid (`i` may run past the end where u wraps).
type Tile = Vec<(i64, i64)>;

impl PanelPattern {
    fn name(self) -> &'static str {
        match self {
            Self::Quad => "quad",
            Self::Triangle => "triangle",
            Self::Diamond => "diamond",
            Self::Hexagon => "hexagon",
            Self::Brick => "brick",
        }
    }

    /// Cells after which the pattern repeats, along its rows and across them.
    fn period(self) -> (i64, i64) {
        match self {
            Self::Quad | Self::Triangle => (1, 1),
            Self::Diamond | Self::Brick => (2, 2),
            Self::Hexagon => (6, 2),
        }
    }

    /// Every tile that may touch `0..=n` by `0..=m`, before trimming. A closed direction (`x`
    /// for the pattern's rows, `y` across them) gets each tile once.
    fn tiles(self, n: i64, m: i64, closed_x: bool, closed_y: bool) -> Vec<((i64, i64), Tile)> {
        let mut out = Vec::new();
        let xs = if closed_x { 0..n } else { -3..n + 4 };
        for y in if closed_y { 0..m } else { -2..m + 3 } {
            for x in xs.clone() {
                let shape: &[(i64, i64)] = match self {
                    Self::Quad | Self::Triangle => &[(0, 0), (1, 0), (1, 1), (0, 1)],
                    Self::Brick if (x + y).rem_euclid(2) == 0 => &[(0, 0), (2, 0), (2, 1), (0, 1)],
                    Self::Diamond if (x + y).rem_euclid(2) == 1 => &[(1, 0), (0, 1), (-1, 0), (0, -1)],
                    Self::Hexagon if x.rem_euclid(3) == 0 && (y - x.rem_euclid(6) / 3).rem_euclid(2) == 0 => {
                        &[(2, 0), (1, 1), (-1, 1), (-2, 0), (-1, -1), (1, -1)]
                    }
                    _ => continue,
                };
                out.push(((x, y), shape.iter().map(|&(a, b)| (x + a, y + b)).collect()));
            }
        }
        out
    }
}

/// Keep the part of `tile` with `side(corner) >= 0`. Every edge runs along a grid line or a cell
/// diagonal, so cuts fall on grid points.
fn trim(tile: Tile, side: impl Fn((i64, i64)) -> i64) -> Tile {
    let mut out = Tile::new();
    for k in 0..tile.len() {
        let (a, b) = (tile[k], tile[(k + 1) % tile.len()]);
        let (sa, sb) = (side(a), side(b));
        if sa >= 0 {
            out.push(a);
        }
        if (sa > 0 && sb < 0) || (sa < 0 && sb > 0) {
            let (num, den) = (sa, sa - sb);
            out.push((a.0 + (b.0 - a.0) * num / den, a.1 + (b.1 - a.1) * num / den));
        }
    }
    out.dedup();
    if out.len() > 1 && out[0] == out[out.len() - 1] {
        out.pop();
    }
    out
}

/// Add the grid points an edge passes over, so a long edge follows the surface.
fn fill_edges(tile: &Tile) -> Tile {
    let mut out = Tile::new();
    for (k, &a) in tile.iter().enumerate() {
        let b = tile[(k + 1) % tile.len()];
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let steps = dx.abs().max(dy.abs()).max(1);
        out.extend((0..steps).map(|s| (a.0 + dx * s / steps, a.1 + dy * s / steps)));
    }
    out
}

fn twice_area(tile: &Tile) -> i64 {
    (0..tile.len())
        .map(|k| {
            let (a, b) = (tile[k], tile[(k + 1) % tile.len()]);
            a.0 * b.1 - b.0 * a.1
        })
        .sum()
}

fn tiles_of(grid: &PointGrid, pattern: PanelPattern, turn: bool) -> Result<Vec<Tile>> {
    let (nu, nv) = (grid.nu as i64, grid.nv as i64);
    // The pattern's own directions: x along its rows.
    let (n, m) = if turn { (nv, nu) } else { (nu, nv) };
    let (closed_x, closed_y) = (grid.closed && !turn, grid.closed && turn);
    let period = pattern.period();
    let repeat = if turn { period.1 } else { period.0 };
    if grid.closed && nu % repeat != 0 {
        return Err(bad(format!(
            "the {} pattern only closes around this surface when the number of cells along u is a multiple of {repeat}; it is {nu}",
            pattern.name()
        )));
    }
    let mut tiles: Vec<((i64, i64), Tile)> = pattern
        .tiles(n, m, closed_x, closed_y)
        .into_iter()
        .map(|(at, mut tile)| {
            if !closed_x {
                tile = trim(trim(tile, |p| p.0), |p| n - p.0);
            }
            if !closed_y {
                tile = trim(trim(tile, |p| p.1), |p| m - p.1);
            }
            (at, tile)
        })
        .filter(|(_, t)| t.len() >= 3 && twice_area(t) > 0)
        .collect();
    if turn {
        for (at, t) in &mut tiles {
            *at = (at.1, at.0);
            for p in t.iter_mut() {
                *p = (p.1, p.0);
            }
            // Mirroring turned the tile over; turn it back, from the same corner.
            t[1..].reverse();
        }
    }
    tiles.sort_by_key(|(at, _)| (at.1, at.0));
    Ok(tiles.into_iter().map(|(_, t)| t).collect())
}

/// Cut `grid` into panels. `openings` is the share of each panel's area left open: one value
/// for all, or one per panel.
pub fn make_panels(grid: &PointGrid, spec: &PanelSpec, openings: &[f64]) -> Result<Vec<Panel>> {
    for (name, v) in [("gap", spec.gap), ("thickness", spec.thickness)] {
        if !v.is_finite() {
            return Err(bad(format!("{name} must be a finite number, got {v}")));
        }
    }
    if spec.gap < 0.0 {
        return Err(bad(format!("gap must be 0 or more, got {}", spec.gap)));
    }
    if let Some(o) = openings.iter().find(|o| !(0.0..=0.95).contains(*o)) {
        return Err(bad(format!("opening must be from 0 (closed) to 0.95 of the panel's area, got {o}")));
    }
    let wrap = |(i, j): (i64, i64)| {
        let i = if grid.closed { i.rem_euclid(grid.nu as i64) } else { i };
        grid.point(i as usize, j as usize)
    };
    let eps = 1e-9 * grid.size;
    let mut shapes: Vec<Vec<DVec3>> = Vec::new();
    for tile in tiles_of(grid, spec.pattern, spec.turn)? {
        let pts: Vec<DVec3> = fill_edges(&tile).into_iter().map(wrap).collect();
        let pieces = if spec.pattern == PanelPattern::Triangle {
            // The shorter diagonal; equal ones all lean the same way.
            if pts[0].distance(pts[2]) <= pts[1].distance(pts[3]) + eps {
                vec![vec![pts[0], pts[1], pts[2]], vec![pts[0], pts[2], pts[3]]]
            } else {
                vec![vec![pts[0], pts[1], pts[3]], vec![pts[1], pts[2], pts[3]]]
            }
        } else {
            vec![pts]
        };
        for mut p in pieces {
            // A grid drawn to a point has cells with an edge of no length.
            p.dedup_by(|a, b| a.distance(*b) <= eps);
            while p.len() > 1 && p[0].distance(p[p.len() - 1]) <= eps {
                p.pop();
            }
            if p.len() >= 3 {
                shapes.push(p);
            }
        }
    }
    if openings.len() != 1 && openings.len() != shapes.len() {
        return Err(bad(format!(
            "opening has {} values for {} panels; give one for all or one per panel",
            openings.len(),
            shapes.len()
        )));
    }
    shapes
        .iter()
        .enumerate()
        .map(|(k, pts)| {
            let open = openings[if openings.len() == 1 { 0 } else { k }];
            panel(pts, spec, open).map_err(|e| match e {
                CoreError::InvalidParameter(m) => bad(format!("panel {k}: {m}")),
                other => other,
            })
        })
        .collect()
}

/// The plane panels are drawn in: a middle point, two directions and the normal.
struct Plane {
    mid: DVec3,
    x: DVec3,
    y: DVec3,
    n: DVec3,
}

impl Plane {
    /// The plane through the middle of `pts`, square to the area they enclose. A quad's corners
    /// are then all equally far from it.
    fn of(pts: &[DVec3]) -> Result<Self> {
        let mid = pts.iter().sum::<DVec3>() / pts.len() as f64;
        let n = (0..pts.len())
            .map(|k| (pts[k] - mid).cross(pts[(k + 1) % pts.len()] - mid))
            .sum::<DVec3>()
            .try_normalize()
            .ok_or_else(|| bad("its corners enclose no area"))?;
        let along = pts[1] - pts[0];
        let x = (along - n * along.dot(n)).try_normalize().unwrap_or_else(|| n.any_orthonormal_vector());
        Ok(Self { mid, x, y: n.cross(x), n })
    }

    fn flat(&self, p: DVec3) -> DVec2 {
        DVec2::new((p - self.mid).dot(self.x), (p - self.mid).dot(self.y))
    }
}

/// Move every side of an outline inward by `d`, sliding corners along the sides that meet there.
fn cut_back(pts: &[DVec3], plane: &Plane, d: f64) -> Result<Vec<DVec3>> {
    let n = pts.len();
    let at = |k: usize| pts[k % n];
    let mut out = Vec::with_capacity(n);
    for k in 0..n {
        let (p, before, after) = (at(k), at(k + n - 1), at(k + 1));
        let (e, f) = (p - before, after - p);
        let (e2, f2) = (plane.flat(p) - plane.flat(before), plane.flat(after) - plane.flat(p));
        let (el, fl) = (e2.length(), f2.length());
        if el <= 0.0 || fl <= 0.0 {
            return Err(bad("two of its corners lie on top of each other"));
        }
        let (e2, f2) = (e2 / el, f2 / fl);
        // In the plane, inward by `d` from both sides.
        let inward = (e2.perp() + f2.perp()) * (d / (1.0 + e2.dot(f2)));
        // At a real corner, also up or down with the sides, so a warped panel keeps its shape. In
        // the middle of a side the two directions differ only by how the side bends.
        let sin = e2.perp_dot(f2);
        let rise = if sin.abs() > 0.25 { (f.dot(plane.n) / fl - e.dot(plane.n) / el) * d / sin } else { 0.0 };
        let q = p + plane.x * inward.x + plane.y * inward.y + plane.n * rise;
        if !q.is_finite() {
            return Err(bad("two of its sides fold back on each other"));
        }
        out.push(q);
    }
    // Too far, and a side turns round.
    let turned = (0..n).any(|k| {
        let was = plane.flat(at(k + 1)) - plane.flat(at(k));
        let now = plane.flat(out[(k + 1) % n]) - plane.flat(out[k]);
        was.dot(now) <= 0.0
    });
    if turned {
        return Err(bad(format!("a gap of {} leaves nothing of it", 2.0 * d)));
    }
    Ok(out)
}

fn panel(corners: &[DVec3], spec: &PanelSpec, open: f64) -> Result<Panel> {
    let plane = Plane::of(corners)?;
    let warp = corners.iter().map(|&p| (p - plane.mid).dot(plane.n).abs()).fold(0.0, f64::max);
    let mut pts = corners.to_vec();
    if spec.flat {
        for p in &mut pts {
            *p -= plane.n * (*p - plane.mid).dot(plane.n);
        }
    }
    if spec.gap > 0.0 {
        pts = cut_back(&pts, &plane, 0.5 * spec.gap)?;
    }
    let n = pts.len();
    let faces = fill(&pts, &plane);
    let (mut area, mut center) = (0.0, DVec3::ZERO);
    let whole: Vec<DVec3> = pts.iter().copied().chain([mean(&pts)]).collect();
    for t in &faces {
        let [a, b, c] = t.map(|i| whole[i]);
        let s = 0.5 * (b - a).cross(c - a).length();
        area += s;
        center += (a + b + c) / 3.0 * s;
    }
    if area <= 0.0 {
        return Err(bad("it has no area"));
    }
    center /= area;

    // The face: the outline filled, or a ring around the opening.
    let mut points;
    let mut tris: Vec<[usize; 3]>;
    let mut rims: Vec<Vec<usize>> = vec![(0..n).collect()];
    let mut opening = None;
    if open > 0.0 {
        let hole: Vec<DVec3> = pts.iter().map(|&p| center + (p - center) * open.sqrt()).collect();
        tris = Vec::with_capacity(2 * n);
        for k in 0..n {
            let l = (k + 1) % n;
            // Each quad of the ring is split from the corner of the hole it starts at.
            tris.push([k, l, n + k]);
            tris.push([l, n + l, n + k]);
        }
        points = pts.clone();
        points.extend_from_slice(&hole);
        rims.push((0..n).rev().map(|k| n + k).collect());
        area = tris.iter().map(|t| 0.5 * (points[t[1]] - points[t[0]]).cross(points[t[2]] - points[t[0]]).length()).sum();
        opening = Some(Polyline::new(hole, true)?);
    } else {
        points = pts.clone();
        if faces.iter().flatten().any(|&i| i == n) {
            points.push(whole[n]);
        }
        tris = faces;
    }
    if spec.thickness != 0.0 {
        let count = points.len();
        let lift = plane.n * spec.thickness;
        for k in 0..count {
            points.push(points[k] + lift);
        }
        let sheet = tris.clone();
        tris.clear();
        // The grid's side faces back, the lifted one out.
        tris.extend(sheet.iter().map(|&[a, b, c]| [a, c, b]));
        tris.extend(sheet.iter().map(|t| t.map(|i| i + count)));
        for rim in &rims {
            for (k, &a) in rim.iter().enumerate() {
                let b = rim[(k + 1) % rim.len()];
                tris.push([a, b, b + count]);
                tris.push([a, b + count, a + count]);
            }
        }
        if spec.thickness < 0.0 {
            for t in &mut tris {
                t.swap(1, 2);
            }
        }
    }
    let mesh = Mesh::new(points, tris.into_iter().map(|t| t.map(|i| i as u32)).collect())?;
    Ok(Panel { outline: Polyline::new(pts, true)?, opening, mesh, center, normal: plane.n, area, warp })
}

fn mean(pts: &[DVec3]) -> DVec3 {
    pts.iter().sum::<DVec3>() / pts.len() as f64
}

/// Triangles filling an outline; index `pts.len()` stands for its middle point.
fn fill(pts: &[DVec3], plane: &Plane) -> Vec<[usize; 3]> {
    let n = pts.len();
    let flat: Vec<DVec2> = pts.iter().map(|&p| plane.flat(p)).collect();
    let turn = |a: DVec2, b: DVec2, c: DVec2| (b - a).perp_dot(c - a);
    match n {
        3 => vec![[0, 1, 2]],
        4 => {
            let inside = |a: usize, b: usize, c: usize, d: usize| {
                turn(flat[a], flat[b], flat[c]) > 0.0 && turn(flat[a], flat[c], flat[d]) > 0.0
            };
            let (first, second) = (inside(0, 1, 2, 3), inside(1, 2, 3, 0));
            let shorter = pts[0].distance(pts[2]) <= pts[1].distance(pts[3]) * (1.0 + 1e-9);
            if first && (shorter || !second) { vec![[0, 1, 2], [0, 2, 3]] } else { vec![[0, 1, 3], [1, 2, 3]] }
        }
        _ => {
            let mid = plane.flat(mean(pts));
            if (0..n).all(|k| turn(mid, flat[k], flat[(k + 1) % n]) > 0.0) {
                (0..n).map(|k| [k, (k + 1) % n, n]).collect()
            } else {
                triangulate_polygon(pts)
            }
        }
    }
}
