//! Shapes cut from each other: `IfcBooleanResult` and `IfcBooleanClippingResult`, half spaces, and
//! the openings (`IfcRelVoidsElement`) that doors, windows and pipes go through.

use std::collections::BTreeMap;

use glam::{DMat4, DVec3, Vec4Swizzles};

use super::curves::outline;
use super::faces::{Triangles, fill, volume};
use super::file::Entity;
use super::tidy::tidied;
use super::{Piece, Reader, Res, cut};
use crate::csg::{CsgOp, boolean};
use crate::geometry::Mesh;

/// Meshes with more faces than this together aren't given to `csg`, where they could take minutes.
const MOST_FACES: usize = 1000;

/// Faces a shape may grow to by cuts, besides those its own faces and the tools' explain.
const MOST_SPLINTERS: usize = 10_000;

/// The box around a mesh: its middle, and half its size with some room to spare.
fn room(mesh: &Mesh) -> (DVec3, f64) {
    let bbox = mesh.bbox().expect("a mesh with faces has a box");
    let (min, max) = (DVec3::from(bbox.min), DVec3::from(bbox.max));
    ((min + max) / 2.0, min.distance(max) * 0.6 + 10.0)
}

/// A mesh made larger than any tolerance here, yet not so that it shows. It crosses faces that the
/// mesh itself only touches, or misses by a rounding.
fn grown(mesh: &Mesh) -> Mesh {
    const BY: f64 = 0.005;
    let bbox = mesh.bbox().expect("a mesh with faces has a box");
    let (min, max) = (DVec3::from(bbox.min), DVec3::from(bbox.max));
    let (middle, half) = ((min + max) / 2.0, ((max - min) / 2.0).max(DVec3::splat(BY)));
    let points = mesh
        .vertices()
        .iter()
        .map(|&p| middle + (p - middle) * (1.0 + BY / half))
        .collect();
    Mesh::new(points, mesh.faces().to_vec()).expect("the same faces on as many points")
}

/// `a` with `b` taken away, added or kept, checked for the volume that
/// must come out; `None` when nothing is left.
pub(super) fn combine(a: &Mesh, b: &Mesh, op: CsgOp) -> Res<Option<Mesh>> {
    let closed = |m: &Mesh| m.stats().open_boundary_edges == 0;
    let closed = closed(a) && closed(b);
    let (va, vb) = (volume(a), volume(b));
    let fits = |v: f64| {
        let slack = 1e-6 * va.max(vb);
        match op {
            CsgOp::Difference => v <= va + slack && v >= va - vb - slack,
            CsgOp::Intersection => v <= va.min(vb) + slack && v >= -slack,
            CsgOp::Union => v >= va.max(vb) - slack && v <= va + vb + slack,
        }
    };
    let whole = |m: Mesh| {
        (!m.faces().is_empty()).then(|| {
            tidied(&m)
                .filter(|t| (volume(t) - volume(&m)).abs() <= 1e-6 * va)
                .unwrap_or(m)
        })
    };
    let cut = |b: &Mesh| cut::boolean(a, b, op).filter(|m| !closed || fits(volume(m)));
    if let Some(out) = cut(b).or_else(|| cut(&grown(b))) {
        return Ok(whole(out));
    }
    if a.faces().len() + b.faces().len() > MOST_FACES {
        return Err("a cut went wrong".into());
    }
    let out = boolean(a, b, op).map_err(|e| e.to_string())?;
    if closed && !fits(volume(&out)) {
        return Err("a cut went wrong".into());
    }
    Ok(whole(out))
}

/// A tool that ends a hair under the surface of `body` would leave a film there: its faces that do
/// are drawn out past the surface. Programs that turn parts by rounded angles leave such gaps.
fn through(body: &Mesh, tool: &Mesh) -> Option<Mesh> {
    const FILM: f64 = 0.2;
    const MOST_PAIRS: usize = 50_000_000;
    if body.faces().len() * tool.faces().len() > MOST_PAIRS {
        return None;
    }
    let read = |mesh: &Mesh| -> Vec<([DVec3; 3], DVec3, DVec3, DVec3)> {
        let faces = mesh
            .faces()
            .iter()
            .map(|f| f.map(|i| mesh.vertices()[i as usize]));
        let all = faces.map(|t @ [a, b, c]| {
            (
                t,
                (b - a).cross(c - a).normalize_or_zero(),
                a.min(b).min(c),
                a.max(b).max(c),
            )
        });
        all.collect()
    };
    let surface = read(body);
    let mut moves: BTreeMap<u32, Vec<DVec3>> = BTreeMap::new();
    for (ids, (corners, normal, low, high)) in tool.faces().iter().zip(read(tool)) {
        let films = |(other, n, l, h): &&([DVec3; 3], DVec3, DVec3, DVec3)| {
            if n.dot(normal) < 0.999_999
                || (low - FILM).cmpgt(*h).any()
                || (*l - FILM).cmpgt(high).any()
            {
                return false;
            }
            let over = corners.map(|p| (p - other[0]).dot(*n));
            let (least, most) = over
                .iter()
                .fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(*x), b.max(*x)));
            least < -cut::NEAR && least > -FILM && most < FILM
        };
        if let Some((_, n, ..)) = surface.iter().find(films) {
            for &i in ids {
                let on = moves.entry(i).or_default();
                if on.iter().all(|m| m.dot(*n) < 0.9) {
                    on.push(*n);
                }
            }
        }
    }
    if moves.is_empty() {
        return None;
    }
    let mut points = tool.vertices().to_vec();
    for (i, by) in moves {
        points[i as usize] += by.into_iter().sum::<DVec3>() * (1.5 * FILM);
    }
    Mesh::new(points, tool.faces().to_vec()).ok()
}

const CUT_NOT_MADE: &str = "cuts that could not be made (the shape is kept whole there)";

/// `body` without `tools`, and how many of them could not be cut from it. Each cut divides
/// faces, and the next cut the pieces, so tools that are clear of each other are cut at one go.
pub(super) fn take_away(body: Mesh, tools: &[Mesh]) -> (Option<Mesh>, usize) {
    const GAP: f64 = 0.1;
    let boxed = |m: &Mesh| {
        m.bbox()
            .map(|b| (DVec3::from(b.min) - GAP, DVec3::from(b.max) + GAP))
    };
    let clear = |a: (DVec3, DVec3), b: (DVec3, DVec3)| a.1.cmplt(b.0).any() || b.1.cmplt(a.0).any();
    let Some(around) = boxed(&body) else {
        return (None, 0);
    };
    let mut groups: Vec<Vec<(&Mesh, (DVec3, DVec3))>> = Vec::new();
    let longer: Vec<Option<Mesh>> = tools.iter().map(|tool| through(&body, tool)).collect();
    let tools = tools
        .iter()
        .zip(&longer)
        .map(|(tool, longer)| longer.as_ref().unwrap_or(tool));
    for (tool, room) in tools.filter_map(|t| Some((t, boxed(t)?))) {
        if clear(room, around) {
            continue;
        }
        match groups
            .iter_mut()
            .find(|g| g.iter().all(|(_, other)| clear(room, *other)))
        {
            Some(group) => group.push((tool, room)),
            None => groups.push(vec![(tool, room)]),
        }
    }
    // Tools that all but touch each other can leave more splinters with every cut; past this many
    // faces the rest is not cut.
    let mut most = MOST_SPLINTERS.max(10 * body.faces().len());
    let mut body = Some(body);
    let mut failed = 0;
    for group in groups {
        most += group
            .iter()
            .map(|(tool, _)| 2 * tool.faces().len())
            .sum::<usize>();
        if body.as_ref().is_some_and(|b| b.faces().len() > most) {
            failed += group.len();
            continue;
        }
        let Some(from) = &body else { break };
        let meshes: Vec<&Mesh> = group.iter().map(|(m, _)| *m).collect();
        let together = if meshes.len() > 1 {
            Mesh::merge(&meshes).ok()
        } else {
            None
        };
        if let Some(Ok(next)) = together.map(|tool| combine(from, &tool, CsgOp::Difference)) {
            body = next;
            continue;
        }
        for tool in meshes {
            let Some(from) = &body else { break };
            match combine(from, tool, CsgOp::Difference) {
                Ok(next) => body = next,
                Err(_) => failed += 1,
            }
        }
    }
    (body, failed)
}

impl Reader<'_> {
    /// A boolean result as one shape, with the colour of the shape that was cut.
    pub fn boolean_result(&self, e: &Entity) -> Res<Vec<Piece>> {
        // Cuts are nested one in the other, sometimes by the hundred: gather them, then cut from
        // the innermost shape out.
        let mut cuts = Vec::new();
        let mut id = e.id;
        let mut colors = Vec::new();
        loop {
            let e = self.file.get(id)?;
            colors.push(self.colors.get(&id).copied());
            if !matches!(e.kind, "IFCBOOLEANRESULT" | "IFCBOOLEANCLIPPINGRESULT") {
                break;
            }
            let op = match e.arg(0).as_word() {
                Some("DIFFERENCE") => CsgOp::Difference,
                Some("UNION") => CsgOp::Union,
                Some("INTERSECTION") => CsgOp::Intersection,
                _ => return Err(format!("{} #{id} is incomplete", e.kind)),
            };
            cuts.push((op, e.need(2)?));
            id = e.need(1)?;
            if cuts.len() > 100_000 {
                return Err("cuts are nested in a circle".into());
            }
        }
        let pieces = self.item(id)?;
        let color = colors
            .into_iter()
            .flatten()
            .next()
            .or_else(|| pieces.iter().find_map(|p| p.color));
        let mut body = merged(&pieces)?;
        cuts.reverse();
        // Shapes taken away one after the other go together.
        for run in cuts.chunk_by(|a, b| a.0 == CsgOp::Difference && b.0 == CsgOp::Difference) {
            let mut tools = Vec::with_capacity(run.len());
            for &(_, other) in run {
                let tool = if self.file.kind(other).contains("HALFSPACE") {
                    self.half_space(&self.file.get(other)?, &body)
                } else {
                    self.item(other).and_then(|p| merged(&p))
                };
                match tool {
                    Ok(tool) => tools.push(tool),
                    Err(_) => self.leave_out(CUT_NOT_MADE, 1),
                }
            }
            let (cut, failed) = if run[0].0 == CsgOp::Difference {
                take_away(body, &tools)
            } else {
                match tools.first().map(|tool| combine(&body, tool, run[0].0)) {
                    Some(Ok(cut)) => (cut, 0),
                    Some(Err(_)) => (Some(body), 1),
                    None => (Some(body), 0),
                }
            };
            if failed > 0 {
                self.leave_out(CUT_NOT_MADE, failed);
            }
            body = cut.ok_or("nothing is left of a shape after its cuts")?;
        }
        Ok(vec![Piece {
            mesh: body,
            color,
            solids: Vec::new(),
        }])
    }

    /// The part of a half space around `body`, as a closed mesh.
    fn half_space(&self, e: &Entity, body: &Mesh) -> Res<Mesh> {
        let surface = self.file.get(e.need(0)?)?;
        if surface.kind != "IFCPLANE" {
            return Err(self.unread("IfcHalfSpaceSolid with a curved face"));
        }
        let plane = self.axes(surface.need(0)?)?;
        // The solid is on the side the plane's normal points away from when the flag is set.
        let normal = plane.z_axis.xyz() * if e.flag(1, true) { 1.0 } else { -1.0 };
        let on_plane = plane.w_axis.xyz();
        let (middle, reach) = room(body);
        if e.kind == "IFCPOLYGONALBOUNDEDHALFSPACE" {
            let frame = self.axes(e.need(2)?)?;
            let ring = outline(&self.curve(e.need(3)?)?);
            return bounded_half_space(&frame, &ring, normal, on_plane, middle, reach);
        }
        let x = normal.any_orthonormal_vector();
        let y = normal.cross(x);
        let foot = middle - normal * (middle - on_plane).dot(normal);
        let depth = (middle - on_plane).dot(normal).abs() + reach;
        let frame = DMat4::from_cols(
            x.extend(0.0),
            y.extend(0.0),
            normal.extend(0.0),
            (foot - normal * (depth / 2.0)).extend(1.0),
        );
        let block = Mesh::box_centered(DVec3::ZERO, DVec3::new(2.0 * reach, 2.0 * reach, depth))
            .map_err(|e| e.to_string())?;
        super::placed(&block, &frame)
    }

    /// The shape with each opening cut out of it.
    pub fn cut_openings(&self, pieces: Vec<Piece>, openings: &[Mesh]) -> Res<Vec<Piece>> {
        let mut out = Vec::with_capacity(pieces.len());
        for piece in pieces {
            let (body, failed) = take_away(piece.mesh.clone(), openings);
            if failed > 0 {
                self.leave_out(
                    "openings that could not be cut (the object is kept whole there)",
                    failed,
                );
            }
            let cut = body.as_ref() != Some(&piece.mesh);
            if let Some(mesh) = body {
                if cut && !piece.solids.is_empty() {
                    self.leave_out(
                        "exact solids with openings, which came in as meshes only",
                        1,
                    );
                }
                out.push(Piece {
                    mesh,
                    color: piece.color,
                    solids: if cut { Vec::new() } else { piece.solids },
                });
            }
        }
        if out.is_empty() {
            Err("nothing is left of an object after its openings".into())
        } else {
            Ok(out)
        }
    }
}

/// The pieces of a shape as one mesh, without colours.
pub(super) fn merged(pieces: &[Piece]) -> Res<Mesh> {
    match pieces {
        [] => Err("a shape is empty".into()),
        [one] => Mesh::new(one.mesh.vertices().to_vec(), one.mesh.faces().to_vec())
            .map_err(|e| e.to_string()),
        [first, rest @ ..] => {
            // Shapes that overlap must become one before they can cut or be cut.
            let mut all = merged(std::slice::from_ref(first))?;
            for piece in rest {
                all = combine(&all, &piece.mesh, CsgOp::Union)?.ok_or("a shape is empty")?;
            }
            Ok(all)
        }
    }
}

/// A prism over `ring` (in the plane of `frame`), endless on the side `-normal` of the plane
/// through `on_plane` and ending there: as much of it as a body around `middle` can meet.
fn bounded_half_space(
    frame: &DMat4,
    ring: &[glam::DVec2],
    normal: DVec3,
    on_plane: DVec3,
    middle: DVec3,
    reach: f64,
) -> Res<Mesh> {
    if ring.len() < 3 {
        return Err("a half space has no outline".into());
    }
    let back = frame.inverse();
    let height = back.transform_point3(middle).z;
    let axis = frame.z_axis.xyz();
    let steep = normal.dot(axis);
    let prism = |ends: &dyn Fn(DVec3) -> (f64, f64)| -> Res<Mesh> {
        let mut out = Triangles::default();
        let n = ring.len() as u32;
        let feet: Vec<DVec3> = ring
            .iter()
            .map(|p| frame.transform_point3(p.extend(0.0)))
            .collect();
        let ends: Vec<(f64, f64)> = feet.iter().map(|&p| ends(p)).collect();
        out.points
            .extend(feet.iter().zip(&ends).map(|(p, e)| *p + axis * e.0));
        out.points
            .extend(feet.iter().zip(&ends).map(|(p, e)| *p + axis * e.1));
        for i in 0..n {
            let j = (i + 1) % n;
            out.faces.extend([[i, j, n + j], [i, n + j, n + i]]);
        }
        let caps = fill(&[ring]);
        out.faces.extend(caps.iter().map(|&[a, b, c]| [a, c, b]));
        out.faces.extend(caps.iter().map(|f| f.map(|i| i + n)));
        out.into_mesh()
    };
    let (low, high) = (height - reach, height + reach);
    if steep.abs() < 1e-6 {
        // The plane stands along the prism: cut a whole one by it.
        let whole = prism(&|_| (low, high))?;
        let x = normal.any_orthonormal_vector();
        let (center, size) = room(&whole);
        let depth = (center - on_plane).dot(normal).abs() + size;
        let foot = center - normal * (center - on_plane).dot(normal);
        let place = DMat4::from_cols(
            x.extend(0.0),
            normal.cross(x).extend(0.0),
            normal.extend(0.0),
            (foot - normal * (depth / 2.0)).extend(1.0),
        );
        let block = Mesh::box_centered(DVec3::ZERO, DVec3::new(2.0 * size, 2.0 * size, depth))
            .map_err(|e| e.to_string())?;
        return combine(&whole, &super::placed(&block, &place)?, CsgOp::Intersection)?
            .ok_or_else(|| "a half space misses its shape".into());
    }
    let meets = |p: DVec3| (on_plane - p).dot(normal) / steep;
    let feet = ring
        .iter()
        .map(|p| meets(frame.transform_point3(p.extend(0.0))));
    if steep > 0.0 {
        let far = feet.fold(low, f64::min) - reach;
        prism(&|p| (far, meets(p)))
    } else {
        let far = feet.fold(high, f64::max) + reach;
        prism(&|p| (meets(p), far))
    }
}
