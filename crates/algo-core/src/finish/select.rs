//! Numbering a solid's edges and faces, and picking some of them by number, by rule or by a
//! point near them.
//!
//! Edges and faces are numbered in the order the solid stores them, which is the same every time
//! the same graph runs; an operation that changes the solid renumbers them. A selector is text:
//! terms separated by commas are added together, and words joined by `&` must all hold. Words:
//!
//! - `all`, or a number (`0 3 7`): every edge (face), or those numbered;
//! - `parallel:x` (`y`, `z`): straight edges along that axis;
//! - `normal:+z` (`-z`, `z` for either way, and so on): flat faces facing that way;
//! - `at:+z` (`-z`, `+x`, ...): edges (faces) lying in the solid's highest (lowest) plane along
//!   that axis, such as the top edges of a box;
//! - `convex` / `concave`: edges where the solid turns outward / inward;
//! - `flat` / `curved`: faces by shape, or edges between two flat faces / on a curved one.

use std::collections::BTreeSet;

use glam::DVec3;

use crate::brep::Brep;
use crate::error::{CoreError, Result};

use super::model::{Model, Use};

/// One edge of a solid, for listing and picking.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeInfo {
    pub index: usize,
    /// Points along the edge in world coordinates (two for a straight edge).
    pub points: Vec<DVec3>,
    pub length: f64,
    pub midpoint: DVec3,
    pub straight: bool,
    /// For an edge between two flat faces: whether the solid turns outward there.
    pub convex: Option<bool>,
    /// The faces on either side.
    pub faces: Vec<usize>,
}

/// One face of a solid, for listing and picking.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceInfo {
    pub index: usize,
    /// The face's centre (of area, from a mesh) in world coordinates.
    pub center: DVec3,
    /// Outward normal of a flat face.
    pub normal: Option<DVec3>,
    /// Area (from a mesh, so curved faces are slightly under).
    pub area: f64,
    /// Its boundary loops as closed point lists in world coordinates.
    pub outline: Vec<Vec<DVec3>>,
}

fn err(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

pub(crate) fn convexity(model: &Model, uses: &[Vec<Use>], e: usize) -> Option<bool> {
    if uses[e].len() != 2 {
        return None;
    }
    let (a, b) = (model.flat(uses[e][0].face)?, model.flat(uses[e][1].face)?);
    let ed = &model.edges[e];
    let t = (model.verts[ed.b] - model.verts[ed.a]).normalize_or_zero();
    let dir0 = if uses[e][0].fwd { t } else { -t };
    let d0 = a.normal.cross(dir0);
    if a.normal.cross(b.normal).length() < 1e-9 {
        return None;
    }
    Some(d0.dot(b.normal) < 0.0)
}

/// Every edge of `brep`.
pub fn edge_list(brep: &Brep) -> Result<Vec<EdgeInfo>> {
    let model = Model::from_solid(brep.solid())?;
    let uses = model.uses();
    let o = brep.origin();
    Ok((0..model.edges.len())
        .map(|e| {
            let points: Vec<DVec3> = model.edge_points(e, 33).into_iter().map(|p| p + o).collect();
            let length = points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
            let midpoint = super::model::dv(truck_modeling::ParametricCurve::subs(
                &model.edges[e].curve,
                {
                    let (a, b) = truck_modeling::BoundedCurve::range_tuple(&model.edges[e].curve);
                    0.5 * (a + b)
                },
            )) + o;
            EdgeInfo {
                index: e,
                straight: model.is_straight(e),
                convex: convexity(&model, &uses, e),
                faces: uses[e].iter().map(|u| u.face).collect(),
                points,
                length,
                midpoint,
            }
        })
        .collect())
}

/// Every face of `brep`.
pub fn face_list(brep: &Brep) -> Result<Vec<FaceInfo>> {
    let model = Model::from_solid(brep.solid())?;
    let o = brep.origin();
    let (lo, hi) = crate::brep::vertex_bounds(brep.solid());
    let tol = ((hi - lo).length() * 2e-3).max(Brep::MIN_TESSELLATION_TOL);
    let mut out = Vec::new();
    let mut fi = 0;
    for shell in brep.solid().boundaries() {
        let meshed = crate::brep::triangulate_shell_robust(shell, tol);
        for mf in meshed.face_iter() {
            let (mut area, mut moment) = (0.0, DVec3::ZERO);
            if let Some(poly) = mf.surface() {
                let pos: Vec<DVec3> = poly.positions().iter().map(|p| DVec3::new(p.x, p.y, p.z)).collect();
                for t in poly.tri_faces() {
                    let (a, b, c) = (pos[t[0].pos], pos[t[1].pos], pos[t[2].pos]);
                    let ar = (b - a).cross(c - a).length() * 0.5;
                    area += ar;
                    moment += (a + b + c) / 3.0 * ar;
                }
            }
            let outline = model.faces[fi]
                .loops
                .iter()
                .map(|lp| {
                    let mut pts = Vec::new();
                    for &(e, fwd) in lp {
                        let mut p = model.edge_points(e, 17);
                        if !fwd {
                            p.reverse();
                        }
                        p.pop();
                        pts.extend(p.into_iter().map(|q| q + o));
                    }
                    pts
                })
                .collect();
            out.push(FaceInfo {
                index: fi,
                center: if area > 0.0 { moment / area + o } else { o },
                normal: model.flat(fi).map(|f| f.normal),
                area,
                outline,
            });
            fi += 1;
        }
    }
    Ok(out)
}

fn axis(word: &str) -> Option<(usize, f64)> {
    let (sign, rest) = match word.as_bytes().first()? {
        b'+' => (1.0, &word[1..]),
        b'-' => (-1.0, &word[1..]),
        _ => (0.0, word),
    };
    let i = match rest {
        "x" => 0,
        "y" => 1,
        "z" => 2,
        _ => return None,
    };
    Some((i, sign))
}

/// The ways each word can hold for an item.
enum Item<'a> {
    Edge(&'a EdgeInfo),
    Face(&'a FaceInfo),
}

fn word_holds(word: &str, item: &Item, lo: DVec3, hi: DVec3, tol: f64) -> Result<bool> {
    let w = word.trim().to_ascii_lowercase();
    if w == "all" {
        return Ok(true);
    }
    if let Ok(n) = w.parse::<usize>() {
        return Ok(match item {
            Item::Edge(e) => e.index == n,
            Item::Face(f) => f.index == n,
        });
    }
    let pts: Vec<DVec3> = match item {
        Item::Edge(e) => e.points.clone(),
        Item::Face(f) => f.outline.iter().flatten().copied().collect(),
    };
    if let Some(ax) = w.strip_prefix("at:") {
        let (i, sign) = axis(ax).filter(|a| a.1 != 0.0).ok_or_else(|| {
            err(format!("'{word}': write at:+x, at:-x, at:+y, at:-y, at:+z or at:-z"))
        })?;
        let level = if sign > 0.0 { hi[i] } else { lo[i] };
        return Ok(pts.iter().all(|p| (p[i] - level).abs() <= tol));
    }
    match item {
        Item::Edge(e) => {
            if let Some(ax) = w.strip_prefix("parallel:") {
                let (i, _) = axis(ax).ok_or_else(|| err(format!("'{word}': write parallel:x, parallel:y or parallel:z")))?;
                let d = (e.points[e.points.len() - 1] - e.points[0]).normalize_or_zero();
                return Ok(e.straight && d[i].abs() > 1.0 - 1e-9);
            }
            match w.as_str() {
                "convex" => Ok(e.convex == Some(true)),
                "concave" => Ok(e.convex == Some(false)),
                "flat" => Ok(e.convex.is_some()),
                "curved" => Ok(e.convex.is_none()),
                _ => Err(err(format!(
                    "unknown edge selector word '{word}': use all, edge numbers, parallel:x, at:+z, convex, concave, flat or curved"
                ))),
            }
        }
        Item::Face(f) => {
            if let Some(ax) = w.strip_prefix("normal:") {
                let (i, sign) = axis(ax).ok_or_else(|| err(format!("'{word}': write normal:+z, normal:-x, normal:y and so on")))?;
                return Ok(f.normal.is_some_and(|n| {
                    let c = n[i];
                    if sign == 0.0 { c.abs() > 1.0 - 1e-9 } else { c * sign > 1.0 - 1e-9 }
                }));
            }
            match w.as_str() {
                "flat" => Ok(f.normal.is_some()),
                "curved" => Ok(f.normal.is_none()),
                _ => Err(err(format!(
                    "unknown face selector word '{word}': use all, face numbers, normal:+z, at:+z, flat or curved"
                ))),
            }
        }
    }
}

fn pick(selector: &str, items: &[Item], near: &[DVec3], what: &str) -> Result<Vec<usize>> {
    let pts: Vec<DVec3> = items
        .iter()
        .flat_map(|i| match i {
            Item::Edge(e) => e.points.clone(),
            Item::Face(f) => f.outline.iter().flatten().copied().collect(),
        })
        .collect();
    let lo = pts.iter().fold(DVec3::splat(f64::INFINITY), |a, &p| a.min(p));
    let hi = pts.iter().fold(DVec3::splat(f64::NEG_INFINITY), |a, &p| a.max(p));
    let tol = 1e-6 * (hi - lo).length().max(1e-9) + 1e-9 * lo.abs().max(hi.abs()).max_element();
    let mut chosen = BTreeSet::new();
    let text = selector.replace(';', ",");
    for term in text.split(',') {
        let term = term.trim();
        if term.is_empty() {
            continue;
        }
        let words: Vec<&str> = if term.contains('&') {
            term.split('&').map(str::trim).filter(|w| !w.is_empty()).collect()
        } else {
            term.split_whitespace().collect()
        };
        let and = term.contains('&');
        for (k, item) in items.iter().enumerate() {
            let mut hits = words.iter().map(|w| word_holds(w, item, lo, hi, tol));
            let ok = if and {
                hits.try_fold(true, |acc, h| h.map(|h| acc && h))?
            } else {
                hits.try_fold(false, |acc, h| h.map(|h| acc || h))?
            };
            if ok {
                chosen.insert(k);
            }
        }
        // A number that matches nothing is a mistake worth saying.
        for w in &words {
            if let Ok(n) = w.parse::<usize>()
                && n >= items.len()
            {
                return Err(err(format!(
                    "{what} {n} does not exist: the solid has {} {what}s (0 to {})",
                    items.len(),
                    items.len().saturating_sub(1)
                )));
            }
        }
    }
    for &p in near {
        if !p.is_finite() {
            return Err(err(format!("a point to pick {what}s by is not finite")));
        }
        let best = items
            .iter()
            .enumerate()
            .map(|(k, item)| {
                let d = match item {
                    Item::Edge(e) => polyline_distance(p, &e.points, false),
                    Item::Face(f) => f
                        .outline
                        .iter()
                        .map(|l| polyline_distance(p, l, true))
                        .fold(f64::INFINITY, f64::min)
                        .min(f.center.distance(p)),
                };
                (k, d)
            })
            .min_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((k, _)) = best {
            chosen.insert(k);
        }
    }
    Ok(chosen.into_iter().collect())
}

fn polyline_distance(p: DVec3, pts: &[DVec3], closed: bool) -> f64 {
    let n = pts.len();
    if n == 1 {
        return pts[0].distance(p);
    }
    let segs = if closed { n } else { n - 1 };
    (0..segs)
        .map(|i| {
            let (a, b) = (pts[i], pts[(i + 1) % n]);
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-300)).clamp(0.0, 1.0);
            (a + ab * t).distance(p)
        })
        .fold(f64::INFINITY, f64::min)
}

/// The edges a selector (and points near edges) picks, by number.
pub fn select_edges(edges: &[EdgeInfo], selector: &str, near: &[DVec3]) -> Result<Vec<usize>> {
    let items: Vec<Item> = edges.iter().map(Item::Edge).collect();
    pick(selector, &items, near, "edge")
}

/// The faces a selector (and points near faces) picks, by number.
pub fn select_faces(faces: &[FaceInfo], selector: &str, near: &[DVec3]) -> Result<Vec<usize>> {
    let items: Vec<Item> = faces.iter().map(Item::Face).collect();
    pick(selector, &items, near, "face")
}
