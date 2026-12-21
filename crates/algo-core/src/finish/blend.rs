//! Fillets (constant-radius round edges) and chamfers (equal-distance bevels) on straight edges
//! between flat faces.
//!
//! The result is built face by face rather than by booleans, so every surface is exact: a fillet
//! is a rational NURBS cylinder tangent to both faces, a chamfer a plane, and their ends are exact
//! conic arcs. What happens where an edge ends depends on the corner, and only corners where
//! exactly three flat faces meet are handled:
//!
//! - one of the corner's edges is rounded: the fillet (or chamfer) runs into the third face, which
//!   gets the exact cut curve (an arc of an ellipse);
//! - two are rounded: they meet in a mitre along the plane halfway between them (the third edge
//!   stays sharp), which needs the corner to be mirror-symmetric about that plane, as the corners
//!   of a box or of any straight extrusion are;
//! - all three are rounded: fillets meet in a ball corner (an exact patch of a sphere) and
//!   chamfers in a triangular corner face.
//!
//! Anything else (a corner where four faces meet, an edge on a curved face, a radius so large
//! that the rounded edges run into other edges) is refused with an error that names the edge or
//! corner, rather than built wrong.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use glam::DVec3;
use truck_modeling::{
    BSplineCurve, BSplineSurface, Curve, KnotVec, Line, NurbsCurve, NurbsSurface, ParametricCurve,
    ParametricSurface3D, Plane, Surface, Vector4,
};

use crate::brep::{Brep, to_pt3};
use crate::error::{CoreError, Result};

use super::model::{Flat, MEdge, MFace, Model, dv, dvec, line_plane, planes3};

/// Which blend to put on the edges.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Blend {
    /// Round the edges with this radius.
    Fillet(f64),
    /// Bevel the edges, cutting back this far along both faces.
    Chamfer(f64),
}

impl Blend {
    fn size(self) -> f64 {
        match self {
            Blend::Fillet(r) | Blend::Chamfer(r) => r,
        }
    }
    fn name(self) -> &'static str {
        match self {
            Blend::Fillet(_) => "fillet",
            Blend::Chamfer(_) => "chamfer",
        }
    }
}

fn err(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Why an edge cannot take a blend, or `None` if it can.
pub(crate) fn blendable(model: &Model, uses: &[Vec<super::model::Use>], e: usize) -> Option<String> {
    if uses[e].len() != 2 {
        return Some(format!("edge {e} is not shared by exactly two faces"));
    }
    let (f1, f2) = (uses[e][0].face, uses[e][1].face);
    if f1 == f2 {
        return Some(format!("edge {e} is a seam inside one face"));
    }
    let (Some(a), Some(b)) = (model.flat(f1), model.flat(f2)) else {
        return Some(format!(
            "edge {e} lies on a curved face: only edges between two flat faces can be rounded or bevelled"
        ));
    };
    if a.normal.cross(b.normal).length() < 0.02 {
        return Some(format!(
            "the two faces at edge {e} are (nearly) flush, so the edge has no corner to round off"
        ));
    }
    if !model.is_straight(e) {
        return Some(format!("edge {e} is not straight"));
    }
    None
}

/// Why a corner cannot take the blends of the edges that end there, or `None`.
pub(crate) fn corner_ok(model: &Model, vfaces: &BTreeSet<usize>, vedges: &[usize], v: usize) -> Option<String> {
    if vfaces.len() != 3 || vedges.len() != 3 {
        return Some(format!(
            "the corner at vertex {v} joins {} faces and {} edges; only corners where exactly three faces meet can take a fillet or chamfer",
            vfaces.len(),
            vedges.len()
        ));
    }
    if vfaces.iter().any(|&f| model.flat(f).is_none()) {
        return Some(format!(
            "a curved face meets the corner at vertex {v}; corners of fillets and chamfers need three flat faces"
        ));
    }
    None
}

/// Per-edge geometry of the blend.
#[derive(Clone, Debug)]
struct EdgeBlend {
    faces: [usize; 2],
    /// +1 for a convex edge (material is cut away), -1 for a concave one (material is added).
    sigma: f64,
    /// Unit direction from the edge's vertex `a` to `b`.
    t: DVec3,
    /// A point on each face's contact line (where the blend leaves the face).
    contact: [DVec3; 2],
    /// Fillet: a point on the axis; chamfer: unused.
    axis: DVec3,
    /// Fillet: unit radial directions to the two contact lines; the arc's angle.
    e1: DVec3,
    e2: DVec3,
    span: f64,
    /// Chamfer: the bevel plane, normal outward.
    plane: Flat,
}

impl EdgeBlend {
    fn side(&self, f: usize) -> usize {
        if self.faces[0] == f { 0 } else { 1 }
    }
    /// The point at angle `phi` (from the first contact line) on the fillet's section through
    /// `axis`.
    fn arc_point(&self, r: f64, phi: f64) -> DVec3 {
        self.axis + (self.e1 * phi.cos() + self.e2 * phi.sin()) * r
    }
}

/// A new straight edge, an exact conic arc or the original curve, with its new end vertices.
#[derive(Clone, Debug)]
struct NewEdge {
    a: usize,
    b: usize,
    curve: Curve,
}

/// Endpoint keys at a corner: where a blend's contact line ends on a face, or where an unblended
/// edge now ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum End {
    Contact(usize, usize),
    Moved(usize),
}

#[derive(Default)]
struct Corner {
    /// New vertex for each endpoint key.
    points: HashMap<End, usize>,
    /// The curve that closes each blended edge's end here (the same curve for both edges of a
    /// mitre), as an index into the new edges.
    end_curve: HashMap<usize, usize>,
    /// The face that gets the end curve put into its boundary (a fillet running into a face).
    insert: Option<(usize, usize)>,
    /// A corner patch closing a three-edge corner: its surface and the three end curves.
    patch: Option<(Surface, [usize; 3], usize)>,
}

fn line(p: DVec3, q: DVec3) -> Curve {
    Curve::Line(Line(to_pt3(p), to_pt3(q)))
}

/// The arc `cc + cos(phi) u + sin(phi) v` for `phi` from `a0` to `a1` (less than half a turn
/// apart), as an exact rational quadratic.
fn conic(cc: DVec3, u: DVec3, v: DVec3, a0: f64, a1: f64) -> Curve {
    let d = a1 - a0;
    let m = 0.5 * (a0 + a1);
    let w = (0.5 * d).cos();
    let p0 = cc + u * a0.cos() + v * a0.sin();
    let p2 = cc + u * a1.cos() + v * a1.sin();
    let p1 = cc + (u * m.cos() + v * m.sin()) / w;
    let h = |p: DVec3, w: f64| Vector4::new(p.x * w, p.y * w, p.z * w, w);
    Curve::NurbsCurve(NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![h(p0, 1.0), h(p1, w), h(p2, 1.0)],
    )))
}

pub(crate) fn plane_surface(point: DVec3, normal: DVec3) -> Surface {
    let n = normal.normalize();
    let u = n.any_orthonormal_vector();
    let v = n.cross(u);
    Surface::Plane(Plane::new(to_pt3(point), to_pt3(point + u), to_pt3(point + v)))
}

fn homogeneous(p: DVec3, w: f64) -> Vector4 {
    Vector4::new(p.x * w, p.y * w, p.z * w, w)
}

/// A rational patch from rows of (point, weight), turned so its normal agrees with `outward` at
/// its middle.
fn nurbs_patch(rows: Vec<Vec<(DVec3, f64)>>, deg: (usize, usize), outward: impl Fn(DVec3) -> DVec3) -> Surface {
    nurbs_patch_knots(rows, (KnotVec::bezier_knot(deg.0), KnotVec::bezier_knot(deg.1)), outward)
}

/// [`nurbs_patch`] on given knot vectors (the first must be symmetric, as a uniform split is).
pub(crate) fn nurbs_patch_knots(
    rows: Vec<Vec<(DVec3, f64)>>,
    knots: (KnotVec, KnotVec),
    outward: impl Fn(DVec3) -> DVec3,
) -> Surface {
    let build = |rows: &Vec<Vec<(DVec3, f64)>>| {
        let ctrl: Vec<Vec<Vector4>> = rows
            .iter()
            .map(|r| r.iter().map(|&(p, w)| homogeneous(p, w)).collect())
            .collect();
        NurbsSurface::new(BSplineSurface::new(knots.clone(), ctrl))
    };
    let s = build(&rows);
    let (u0, u1) = (knots.0[0], knots.0[knots.0.len() - 1]);
    let (v0, v1) = (knots.1[0], knots.1[knots.1.len() - 1]);
    let (um, vm) = (0.5 * (u0 + u1) + 0.123 * (u1 - u0) * 0.1, 0.5 * (v0 + v1));
    let mid = dv(s.subs(um, vm));
    if dvec(s.normal(um, vm)).dot(outward(mid)) < 0.0 {
        let mut rev = rows;
        rev.reverse();
        return Surface::NurbsSurface(build(&rev));
    }
    Surface::NurbsSurface(s)
}

/// Round (`Blend::Fillet`) or bevel (`Blend::Chamfer`) `edges` (indices into the solid's edge
/// list, as [`super::edge_list`] numbers them).
pub(crate) fn blend(brep: &Brep, edges: &[usize], kind: Blend) -> Result<Brep> {
    let size = kind.size();
    if !size.is_finite() || size <= 0.0 {
        return Err(err(format!("{} size must be a finite number > 0, got {size}", kind.name())));
    }
    let orig = Model::from_solid(brep.solid())?;
    let mut picked = Vec::with_capacity(edges.len());
    for &e in edges {
        if e >= orig.edges.len() {
            return Err(err(format!(
                "edge {e} does not exist: the solid has {} edges (0 to {})",
                orig.edges.len(),
                orig.edges.len().saturating_sub(1)
            )));
        }
    }
    // A flat face split in two (as STEP files and booleans leave them) acts as one face.
    let (model, merge) = orig.merged()?;
    for &e in edges {
        match merge.edge[e] {
            Some(m) => picked.push(m),
            None => {
                return Err(err(format!(
                    "edge {e} only splits a flat face in two (both sides lie in one plane), so it has no corner to {}",
                    kind.name()
                )));
            }
        }
    }
    let out = blend_model(&model, &picked, kind)?;
    let solid = out.build()?;
    let result = Brep::placed(solid, brep.origin(), kind.name())?;
    // The result must mesh into a closed surface: anything else would be a broken solid.
    let mesh = result.to_mesh_auto()?;
    let st = mesh.stats();
    if !st.is_watertight {
        return Err(err(format!(
            "the {} result did not come out as a closed solid ({} open edges); try a smaller size",
            kind.name(),
            st.open_boundary_edges
        )));
    }
    if let Some((a, _)) = super::intersect::first_crossing(&mesh) {
        return Err(err(format!(
            "the {} would make the solid pass through itself near ({:.6}, {:.6}, {:.6}); try a smaller size",
            kind.name(),
            a.x,
            a.y,
            a.z
        )));
    }
    Ok(result)
}

fn blend_model(model: &Model, edges: &[usize], kind: Blend) -> Result<Model> {
    let r = kind.size();
    let uses = model.uses();
    let selected: BTreeSet<usize> = edges.iter().copied().collect();
    if selected.is_empty() {
        return Err(err(format!("no edges to {}", kind.name())));
    }
    for &e in &selected {
        if e >= model.edges.len() {
            return Err(err(format!(
                "edge {e} does not exist: the solid has {} edges (0 to {})",
                model.edges.len(),
                model.edges.len().saturating_sub(1)
            )));
        }
        if let Some(why) = blendable(model, &uses, e) {
            return Err(err(why));
        }
    }
    let scale = model
        .verts
        .iter()
        .fold(0.0f64, |m, p| m.max(p.abs().max_element()))
        .max(r)
        .max(1e-9);
    let eps = 1e-9 * scale;

    // Incidence at each vertex.
    let mut vedges: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut vfaces: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for (e, ed) in model.edges.iter().enumerate() {
        for v in [ed.a, ed.b] {
            vedges.entry(v).or_default().push(e);
            for u in &uses[e] {
                vfaces.entry(v).or_default().insert(u.face);
            }
        }
    }

    // Per-edge geometry.
    let mut geo: BTreeMap<usize, EdgeBlend> = BTreeMap::new();
    for &e in &selected {
        let ed = &model.edges[e];
        let (pa, pb) = (model.verts[ed.a], model.verts[ed.b]);
        let t = (pb - pa).normalize();
        let faces = [uses[e][0].face, uses[e][1].face];
        let flats = [model.flat(faces[0]).unwrap(), model.flat(faces[1]).unwrap()];
        // Interior direction of each face, across the edge.
        let dir0 = if uses[e][0].fwd { t } else { -t };
        let d = [flats[0].normal.cross(dir0), flats[1].normal.cross(-dir0)];
        let sigma = if d[0].dot(flats[1].normal) < 0.0 { 1.0 } else { -1.0 };
        let mut g = EdgeBlend {
            faces,
            sigma,
            t,
            contact: [pa; 2],
            axis: pa,
            e1: DVec3::ZERO,
            e2: DVec3::ZERO,
            span: 0.0,
            plane: flats[0],
        };
        match kind {
            Blend::Fillet(r) => {
                let shifted = |f: &Flat| Flat {
                    point: f.point - f.normal * (sigma * r),
                    normal: f.normal,
                };
                let c = planes3(&shifted(&flats[0]), &shifted(&flats[1]), &Flat { point: pa, normal: t })
                    .ok_or_else(|| err(format!("could not place the fillet of edge {e}")))?;
                g.axis = c;
                g.contact = [c + flats[0].normal * (sigma * r), c + flats[1].normal * (sigma * r)];
                g.e1 = (g.contact[0] - c) / r;
                let w = g.contact[1] - c;
                g.e2 = (w - g.e1 * g.e1.dot(w)).normalize();
                g.span = g.e2.dot(w).atan2(g.e1.dot(w));
                if !(g.span > 1e-6 && g.span < std::f64::consts::PI - 1e-6) {
                    return Err(err(format!("the faces at edge {e} meet at too sharp an angle to fillet")));
                }
            }
            Blend::Chamfer(dist) => {
                g.contact = [pa + d[0] * dist, pa + d[1] * dist];
                let mut n = (g.contact[1] - g.contact[0]).cross(t).normalize();
                if n.dot(flats[0].normal + flats[1].normal) < 0.0 {
                    n = -n;
                }
                g.plane = Flat {
                    point: g.contact[0],
                    normal: n,
                };
            }
        }
        geo.insert(e, g);
    }

    // The new model starts as a copy; changed faces and edges are rebuilt below.
    let mut out = Model {
        verts: model.verts.clone(),
        edges: model.edges.clone(),
        faces: model.faces.clone(),
        shells: model.shells,
    };
    let mut new_edges: Vec<NewEdge> = Vec::new();
    let add_vert = |out: &mut Model, p: DVec3| {
        out.verts.push(p);
        out.verts.len() - 1
    };

    // Corners.
    let mut corners: BTreeMap<usize, Corner> = BTreeMap::new();
    let corner_vertices: BTreeSet<usize> = selected
        .iter()
        .flat_map(|&e| [model.edges[e].a, model.edges[e].b])
        .collect();
    for &v in &corner_vertices {
        let es = &vedges[&v];
        let fs = &vfaces[&v];
        if let Some(why) = corner_ok(model, fs, es, v) {
            return Err(err(why));
        }
        let chosen: Vec<usize> = es.iter().copied().filter(|e| selected.contains(e)).collect();
        let other_face = |faces: [usize; 2]| *fs.iter().find(|f| !faces.contains(f)).unwrap();
        let edge_with = |fa: usize, fb: usize| -> usize {
            *es.iter()
                .find(|&&x| {
                    let f: Vec<usize> = uses[x].iter().map(|u| u.face).collect();
                    f.contains(&fa) && f.contains(&fb)
                })
                .unwrap()
        };
        let mut c = Corner::default();
        match chosen.len() {
            1 => {
                let e = chosen[0];
                let g = &geo[&e];
                let f3 = other_face(g.faces);
                let flat3 = model.flat(f3).unwrap();
                let tn = flat3.normal.dot(g.t);
                if tn.abs() < 0.05 {
                    return Err(err(format!(
                        "edge {e} meets face {f3} almost along it at vertex {v}, so its {} has no clean end there",
                        kind.name()
                    )));
                }
                let mut pts = [DVec3::ZERO; 2];
                for (s, pt) in pts.iter_mut().enumerate() {
                    *pt = line_plane(g.contact[s], g.t, &flat3).unwrap();
                    let id = add_vert(&mut out, *pt);
                    c.points.insert(End::Contact(e, g.faces[s]), id);
                    let m = edge_with(g.faces[s], f3);
                    c.points.insert(End::Moved(m), id);
                }
                let curve = match kind {
                    Blend::Fillet(r) => {
                        let n = flat3.normal;
                        let cc = g.axis - g.t * (flat3.dist(g.axis) / tn);
                        let u = g.e1 * r - g.t * (r * n.dot(g.e1) / tn);
                        let w = g.e2 * r - g.t * (r * n.dot(g.e2) / tn);
                        conic(cc, u, w, 0.0, g.span)
                    }
                    Blend::Chamfer(_) => line(pts[0], pts[1]),
                };
                new_edges.push(NewEdge {
                    a: c.points[&End::Contact(e, g.faces[0])],
                    b: c.points[&End::Contact(e, g.faces[1])],
                    curve,
                });
                c.end_curve.insert(e, new_edges.len() - 1);
                c.insert = Some((f3, new_edges.len() - 1));
            }
            2 => {
                let (ea, eb) = (chosen[0], chosen[1]);
                let (ga, gb) = (&geo[&ea], &geo[&eb]);
                if ga.sigma != gb.sigma {
                    return Err(err(format!(
                        "edges {ea} and {eb} meet at vertex {v} but one is convex and the other concave; {} them in separate steps",
                        kind.name()
                    )));
                }
                let fa = *ga.faces.iter().find(|f| gb.faces.contains(f)).unwrap();
                let fb = *ga.faces.iter().find(|&&f| f != fa).unwrap();
                let fc = *gb.faces.iter().find(|&&f| f != fa).unwrap();
                let (flat_a, flat_b, flat_c) = (
                    model.flat(fa).unwrap(),
                    model.flat(fb).unwrap(),
                    model.flat(fc).unwrap(),
                );
                let q_b = line_plane(ga.contact[ga.side(fb)], ga.t, &flat_c);
                let q_c = line_plane(gb.contact[gb.side(fc)], gb.t, &flat_b);
                let (Some(q_b), Some(q_c)) = (q_b, q_c) else {
                    return Err(err(format!("the {}s of edges {ea} and {eb} do not meet at vertex {v}", kind.name())));
                };
                if q_b.distance(q_c) > 1e-6 * r.max(scale * 1e-3) {
                    return Err(err(format!(
                        "edges {ea} and {eb} meet at vertex {v} at a corner that is not mirror-symmetric, so their {}s cannot be mitred; {} all three edges there, or one",
                        kind.name(),
                        kind.name()
                    )));
                }
                let q = 0.5 * (q_b + q_c);
                let a_pt = match kind {
                    Blend::Fillet(r) => {
                        let sh = |f: &Flat| Flat {
                            point: f.point - f.normal * (ga.sigma * r),
                            normal: f.normal,
                        };
                        let centre = planes3(&sh(&flat_a), &sh(&flat_b), &sh(&flat_c))
                            .ok_or_else(|| err(format!("could not place the corner at vertex {v}")))?;
                        centre + flat_a.normal * (ga.sigma * r)
                    }
                    Blend::Chamfer(_) => planes3(&flat_a, &ga.plane, &gb.plane)
                        .ok_or_else(|| err(format!("the chamfers meet badly at vertex {v}")))?,
                };
                let ia = add_vert(&mut out, a_pt);
                let iq = add_vert(&mut out, q);
                c.points.insert(End::Contact(ea, fa), ia);
                c.points.insert(End::Contact(eb, fa), ia);
                c.points.insert(End::Contact(ea, fb), iq);
                c.points.insert(End::Contact(eb, fc), iq);
                c.points.insert(End::Moved(edge_with(fb, fc)), iq);
                let curve = match kind {
                    Blend::Fillet(r) => {
                        // The mitre lies in the plane through the shared contact point, the
                        // point on the sharp edge, and the ball centre.
                        let centre = a_pt - flat_a.normal * (ga.sigma * r);
                        let mn = (a_pt - centre).cross(q - centre);
                        let mitre = Flat {
                            point: centre,
                            normal: mn.normalize(),
                        };
                        let tn = mitre.normal.dot(ga.t);
                        if tn.abs() < 1e-3 {
                            return Err(err(format!("could not mitre the fillets at vertex {v}")));
                        }
                        let n = mitre.normal;
                        let cc = ga.axis - ga.t * (mitre.dist(ga.axis) / tn);
                        let u = ga.e1 * r - ga.t * (r * n.dot(ga.e1) / tn);
                        let w = ga.e2 * r - ga.t * (r * n.dot(ga.e2) / tn);
                        let (s_a, s_b) = if ga.faces[0] == fa { (0.0, ga.span) } else { (ga.span, 0.0) };
                        let curve = conic(cc, u, w, s_a, s_b);
                        // The mitre must lie on the second fillet too.
                        let mid = dv(curve.subs(0.5));
                        let rel = mid - gb.axis;
                        let off = (rel - gb.t * gb.t.dot(rel)).length() - r;
                        if off.abs() > 1e-6 * r.max(1e-9) + eps {
                            return Err(err(format!(
                                "edges {ea} and {eb} meet at vertex {v} at a corner that is not mirror-symmetric, so their fillets cannot be mitred; fillet all three edges there, or one"
                            )));
                        }
                        curve
                    }
                    Blend::Chamfer(_) => line(a_pt, q),
                };
                new_edges.push(NewEdge { a: ia, b: iq, curve });
                c.end_curve.insert(ea, new_edges.len() - 1);
                c.end_curve.insert(eb, new_edges.len() - 1);
            }
            3 => {
                let gs: Vec<&EdgeBlend> = chosen.iter().map(|e| &geo[e]).collect();
                if gs.iter().any(|g| g.sigma != gs[0].sigma) {
                    return Err(err(format!(
                        "the edges at vertex {v} mix convex and concave; {} them in separate steps",
                        kind.name()
                    )));
                }
                let sigma = gs[0].sigma;
                let fl: Vec<usize> = fs.iter().copied().collect();
                let flats: Vec<Flat> = fl.iter().map(|&f| model.flat(f).unwrap()).collect();
                let mut corner_pt: HashMap<usize, (usize, DVec3)> = HashMap::new();
                let centre = match kind {
                    Blend::Fillet(r) => {
                        let sh = |f: &Flat| Flat {
                            point: f.point - f.normal * (sigma * r),
                            normal: f.normal,
                        };
                        let centre = planes3(&sh(&flats[0]), &sh(&flats[1]), &sh(&flats[2]))
                            .ok_or_else(|| err(format!("could not place the ball corner at vertex {v}")))?;
                        for (i, &f) in fl.iter().enumerate() {
                            let p = centre + flats[i].normal * (sigma * r);
                            corner_pt.insert(f, (add_vert(&mut out, p), p));
                        }
                        centre
                    }
                    Blend::Chamfer(_) => {
                        for (i, &f) in fl.iter().enumerate() {
                            let planes: Vec<&Flat> = chosen
                                .iter()
                                .filter(|e| geo[e].faces.contains(&f))
                                .map(|e| &geo[e].plane)
                                .collect();
                            let p = planes3(&flats[i], planes[0], planes[1])
                                .ok_or_else(|| err(format!("the chamfers meet badly at vertex {v}")))?;
                            corner_pt.insert(f, (add_vert(&mut out, p), p));
                        }
                        DVec3::ZERO
                    }
                };
                let mut ends = [0usize; 3];
                for (k, &e) in chosen.iter().enumerate() {
                    let g = &geo[&e];
                    let (i0, p0) = corner_pt[&g.faces[0]];
                    let (i1, p1) = corner_pt[&g.faces[1]];
                    c.points.insert(End::Contact(e, g.faces[0]), i0);
                    c.points.insert(End::Contact(e, g.faces[1]), i1);
                    let curve = match kind {
                        Blend::Fillet(r) => conic(centre, g.e1 * r, g.e2 * r, 0.0, g.span),
                        Blend::Chamfer(_) => line(p0, p1),
                    };
                    new_edges.push(NewEdge { a: i0, b: i1, curve });
                    c.end_curve.insert(e, new_edges.len() - 1);
                    ends[k] = new_edges.len() - 1;
                }
                let shell = model.faces[fl[0]].shell;
                let surface = match kind {
                    Blend::Fillet(r) => sphere_patch(
                        centre,
                        r,
                        sigma,
                        &fl.iter().map(|f| corner_pt[f].1).collect::<Vec<_>>(),
                    )
                    .ok_or_else(|| err(format!("could not build the ball corner at vertex {v}")))?,
                    Blend::Chamfer(_) => {
                        let p: Vec<DVec3> = fl.iter().map(|f| corner_pt[f].1).collect();
                        let mut n = (p[1] - p[0]).cross(p[2] - p[0]);
                        let out_dir = flats[0].normal + flats[1].normal + flats[2].normal;
                        if n.dot(out_dir) < 0.0 {
                            n = -n;
                        }
                        if n.length() <= eps * eps {
                            return Err(err(format!("the chamfers at vertex {v} close to a point")));
                        }
                        plane_surface(p[0], n)
                    }
                };
                c.patch = Some((surface, ends, shell));
            }
            _ => unreachable!(),
        }
        corners.insert(v, c);
    }

    // Contact lines, one per blended edge and face.
    let mut contact_edge: HashMap<(usize, usize), usize> = HashMap::new();
    for (&e, g) in &geo {
        let ed = &model.edges[e];
        for s in 0..2 {
            let f = g.faces[s];
            let a = corners[&ed.a].points[&End::Contact(e, f)];
            let b = corners[&ed.b].points[&End::Contact(e, f)];
            let (pa, pb) = (out.verts[a], out.verts[b]);
            if (pb - pa).dot(g.t) <= eps {
                return Err(err(format!(
                    "the {} of edge {e} is too big for the edge: its two ends overlap on face {f}",
                    kind.name()
                )));
            }
            new_edges.push(NewEdge { a, b, curve: line(pa, pb) });
            contact_edge.insert((e, f), new_edges.len() - 1);
        }
    }
    // Unblended edges with a moved end.
    let mut moved_edge: HashMap<usize, usize> = HashMap::new();
    for (e, ed) in model.edges.iter().enumerate() {
        if selected.contains(&e) {
            continue;
        }
        let na = corners.get(&ed.a).map(|c| c.points[&End::Moved(e)]);
        let nb = corners.get(&ed.b).map(|c| c.points[&End::Moved(e)]);
        if na.is_none() && nb.is_none() {
            continue;
        }
        let a = na.unwrap_or(ed.a);
        let b = nb.unwrap_or(ed.b);
        let (pa, pb) = (out.verts[a], out.verts[b]);
        let old = model.verts[ed.b] - model.verts[ed.a];
        if (pb - pa).dot(old) <= eps * old.length() {
            return Err(err(format!(
                "the {} is too big: it uses up all of edge {e}",
                kind.name()
            )));
        }
        new_edges.push(NewEdge { a, b, curve: line(pa, pb) });
        moved_edge.insert(e, new_edges.len() - 1);
    }
    let base = out.edges.len();
    for ne in &new_edges {
        out.edges.push(MEdge {
            a: ne.a,
            b: ne.b,
            curve: ne.curve.clone(),
        });
    }
    let nid = |i: usize| base + i;

    // Faces touching a blend or a corner are rebuilt.
    let touched: BTreeSet<usize> = geo
        .values()
        .flat_map(|g| g.faces)
        .chain(corner_vertices.iter().flat_map(|v| vfaces[v].iter().copied()))
        .collect();
    let insert_at: HashMap<(usize, usize), usize> = corners
        .iter()
        .filter_map(|(&v, c)| c.insert.map(|(f, ne)| ((f, v), nid(ne))))
        .collect();
    for &f in &touched {
        let flat = model.flat(f).unwrap();
        let mut loops = Vec::new();
        for lp in &model.faces[f].loops {
            let mut emitted: Vec<(usize, bool, usize)> = Vec::new(); // (edge, fwd, original end vertex)
            for &(e, fwd) in lp {
                let (_, end_v) = model.ends(e, fwd);
                let ne = if geo.contains_key(&e) {
                    nid(contact_edge[&(e, f)])
                } else if let Some(&m) = moved_edge.get(&e) {
                    nid(m)
                } else {
                    e
                };
                emitted.push((ne, fwd, end_v));
            }
            let n = emitted.len();
            let mut new_loop = Vec::new();
            for i in 0..n {
                let (e, fwd, v) = emitted[i];
                new_loop.push((e, fwd));
                let (next, nfwd, _) = emitted[(i + 1) % n];
                let end = out.ends(e, fwd).1;
                let start = out.ends(next, nfwd).0;
                if end != start {
                    let Some(&ins) = insert_at.get(&(f, v)) else {
                        return Err(err(format!(
                            "internal: face {f} came apart at vertex {v} while building the {}",
                            kind.name()
                        )));
                    };
                    let ie = &out.edges[ins];
                    let ifwd = if ie.a == end && ie.b == start {
                        true
                    } else if ie.b == end && ie.a == start {
                        false
                    } else {
                        return Err(err(format!("internal: corner curve at vertex {v} does not fit face {f}")));
                    };
                    new_loop.push((ins, ifwd));
                }
            }
            loops.push(new_loop);
        }
        out.faces[f] = MFace {
            surface: plane_surface(flat.point, flat.normal),
            loops,
            shell: model.faces[f].shell,
        };
        check_flat_face(&out, f, &flat, kind)?;
    }

    // The blend faces.
    for (&e, g) in &geo {
        let ed = &model.edges[e];
        let use0 = uses[e][0];
        // `a` is where face 0 starts the edge.
        let (va, vb) = if use0.fwd { (ed.a, ed.b) } else { (ed.b, ed.a) };
        let l0 = nid(contact_edge[&(e, g.faces[0])]);
        let l1 = nid(contact_edge[&(e, g.faces[1])]);
        let end_a = nid(corners[&va].end_curve[&e]);
        let end_b = nid(corners[&vb].end_curve[&e]);
        let orient = |edge: usize, from: usize| -> Result<(usize, bool)> {
            let me = &out.edges[edge];
            if me.a == from {
                Ok((edge, true))
            } else if me.b == from {
                Ok((edge, false))
            } else {
                Err(err(format!("internal: the {} of edge {e} does not close", kind.name())))
            }
        };
        let mut lp = Vec::new();
        let mut at = out.ends(l0, use0.fwd).1; // the b-side end of contact line 0
        for edge in [l0, end_a, l1, end_b] {
            let o = orient(edge, at)?;
            at = out.ends(o.0, o.1).1;
            lp.push(o);
        }
        if at != out.ends(lp[0].0, lp[0].1).0 {
            return Err(err(format!("internal: the {} of edge {e} does not close", kind.name())));
        }
        let surface = match kind {
            Blend::Fillet(r) => {
                // Axial extent of the face, from its boundary.
                let mut lo = f64::INFINITY;
                let mut hi = f64::NEG_INFINITY;
                for &(edge, _) in &lp {
                    for p in out.edge_points(edge, 9) {
                        let s = g.t.dot(p - g.axis);
                        lo = lo.min(s);
                        hi = hi.max(s);
                    }
                }
                check_fillet_ends(&out, end_a, end_b, g, e)?;
                let m = 0.05 * (hi - lo) + r * 0.05;
                let (lo, hi) = (lo - m, hi + m);
                let w = (0.5 * g.span).cos();
                let q0 = g.contact[0] - g.t * g.t.dot(g.contact[0] - g.axis);
                let q2 = g.arc_point(r, g.span);
                let q1 = g.arc_point(r / w, 0.5 * g.span);
                let rows = vec![
                    vec![(q0 + g.t * lo, 1.0), (q0 + g.t * hi, 1.0)],
                    vec![(q1 + g.t * lo, w), (q1 + g.t * hi, w)],
                    vec![(q2 + g.t * lo, 1.0), (q2 + g.t * hi, 1.0)],
                ];
                let (axis, t, sigma) = (g.axis, g.t, g.sigma);
                nurbs_patch(rows, (2, 1), move |p| {
                    let rel = p - axis;
                    (rel - t * t.dot(rel)) * sigma
                })
            }
            Blend::Chamfer(_) => plane_surface(g.plane.point, g.plane.normal),
        };
        out.faces.push(MFace {
            surface,
            loops: vec![lp],
            shell: model.faces[g.faces[0]].shell,
        });
        if matches!(kind, Blend::Chamfer(_)) {
            let fi = out.faces.len() - 1;
            check_flat_face(&out, fi, &g.plane, kind)?;
        }
    }

    // Corner patches: each end curve, walked the other way round from its blend face.
    for (&v, c) in &corners {
        let Some((surface, ends, shell)) = &c.patch else { continue };
        let mut dir: HashMap<usize, bool> = HashMap::new();
        for f in &out.faces[model.faces.len()..] {
            for &(e, fwd) in f.loops.iter().flatten() {
                if ends.iter().any(|&x| nid(x) == e) {
                    dir.insert(e, !fwd);
                }
            }
        }
        let mut lp: Vec<(usize, bool)> = Vec::new();
        let mut left: Vec<usize> = ends.iter().map(|&x| nid(x)).collect();
        let first = left.remove(0);
        lp.push((first, dir[&first]));
        while !left.is_empty() {
            let at = out.ends(lp.last().unwrap().0, lp.last().unwrap().1).1;
            let Some(k) = left.iter().position(|&x| out.ends(x, dir[&x]).0 == at) else {
                return Err(err(format!("internal: the corner at vertex {v} does not close")));
            };
            let x = left.remove(k);
            lp.push((x, dir[&x]));
        }
        out.faces.push(MFace {
            surface: surface.clone(),
            loops: vec![lp],
            shell: *shell,
        });
        if matches!(kind, Blend::Chamfer(_)) {
            let fi = out.faces.len() - 1;
            if let Some(flat) = super::model::flat_of(surface) {
                check_flat_face(&out, fi, &flat, kind)?;
            }
        }
    }
    Ok(out)
}

/// A patch of the sphere around `centre` that covers the corner triangle with corners `pts`.
fn sphere_patch(centre: DVec3, r: f64, sigma: f64, pts: &[DVec3]) -> Option<Surface> {
    let dirs: Vec<DVec3> = pts.iter().map(|&p| (p - centre).normalize()).collect();
    // Sample the triangle's sides (great circles) to size the patch.
    let mut samples = Vec::new();
    for i in 0..3 {
        let (a, b) = (dirs[i], dirs[(i + 1) % 3]);
        for k in 0..=16 {
            let s = k as f64 / 16.0;
            samples.push((a * (1.0 - s) + b * s).normalize());
        }
    }
    sphere_patch_dirs(centre, r, sigma, &samples)
}

/// A patch of the sphere around `centre` that covers the unit directions `samples` (from the
/// centre), which must lie within about 80 degrees of their mean.
pub(crate) fn sphere_patch_dirs(centre: DVec3, r: f64, sigma: f64, samples: &[DVec3]) -> Option<Surface> {
    let dirs = samples;
    let m = dirs.iter().fold(DVec3::ZERO, |a, &d| a + d).normalize();
    if !m.is_finite() {
        return None;
    }
    let mut best: Option<(f64, f64, DVec3)> = None;
    for &d in dirs.iter().step_by((dirs.len() / 8).max(1)) {
        for turn in 0..4 {
            let base = (d - m * m.dot(d)).try_normalize().unwrap_or(m.any_orthonormal_vector());
            let th = turn as f64 * std::f64::consts::FRAC_PI_4;
            let a = base * th.cos() + m.cross(base) * th.sin();
            let b = a.cross(m);
            let mut lat: f64 = 0.0;
            let mut lon: f64 = 0.0;
            for s in samples {
                lat = lat.max(s.dot(a).asin().abs());
                lon = lon.max(s.dot(b).atan2(s.dot(m)).abs());
            }
            if best.is_none_or(|(bl, bo, _)| lat.max(lon) < bl.max(bo)) {
                best = Some((lat, lon, a));
            }
        }
    }
    let (lat, lon, a) = best?;
    let (lat, lon) = (lat * 1.1 + 0.02, lon * 1.1 + 0.02);
    if lat >= 1.45 || lon >= 1.45 {
        return None;
    }
    let b = a.cross(m);
    // Meridian (in the m-a plane), then revolved about the axis along `a`.
    let wl = lat.cos();
    let meridian = [
        (centre + (m * lat.cos() - a * lat.sin()) * r, 1.0),
        (centre + m * (r / wl), wl),
        (centre + (m * lat.cos() + a * lat.sin()) * r, 1.0),
    ];
    let wo = lon.cos();
    let rows: Vec<Vec<(DVec3, f64)>> = [-1.0, 0.0, 1.0]
        .iter()
        .map(|&j: &f64| {
            meridian
                .iter()
                .map(|&(p, w)| {
                    let rel = p - centre;
                    let h = rel.dot(a);
                    let rho = rel.dot(m);
                    if j == 0.0 {
                        (centre + a * h + m * (rho / wo), w * wo)
                    } else {
                        (centre + a * h + (m * lon.cos() + b * (j * lon.sin())) * rho, w)
                    }
                })
                .collect()
        })
        .collect();
    Some(nurbs_patch(rows, (2, 2), move |p| (p - centre) * sigma))
}

/// A rebuilt flat face must still be a simple region: every loop a simple polygon, the outer one
/// counterclockwise about the outward normal, the holes clockwise and none crossing another.
fn check_flat_face(model: &Model, f: usize, flat: &Flat, kind: Blend) -> Result<()> {
    check_flat_face_named(model, f, flat, kind.name())
}

/// [`check_flat_face`] for an operation named `what`.
pub(crate) fn check_flat_face_named(model: &Model, f: usize, flat: &Flat, what: &str) -> Result<()> {
    let u = flat.normal.any_orthonormal_vector();
    let v = flat.normal.cross(u);
    let to2 = |p: DVec3| glam::DVec2::new((p - flat.point).dot(u), (p - flat.point).dot(v));
    let mut polys = Vec::new();
    for lp in &model.faces[f].loops {
        let mut pts = Vec::new();
        for &(e, fwd) in lp {
            let mut p = model.edge_points(e, 9);
            if !fwd {
                p.reverse();
            }
            p.pop();
            pts.extend(p.into_iter().map(to2));
        }
        polys.push(pts);
    }
    let size = polys
        .iter()
        .flatten()
        .fold(0.0f64, |m, p| m.max(p.abs().max_element()))
        .max(1e-12);
    let area = |p: &[glam::DVec2]| -> f64 {
        (0..p.len()).map(|i| p[i].perp_dot(p[(i + 1) % p.len()])).sum::<f64>() * 0.5
    };
    let bad = || {
        err(format!(
            "the {what} is too big for face {f}: its edges would cross each other there; try a smaller size"
        ))
    };
    for (i, p) in polys.iter().enumerate() {
        let a = area(p);
        if (i == 0) != (a > 0.0) || a.abs() <= 1e-12 * size * size {
            return Err(bad());
        }
    }
    let segs: Vec<(usize, usize, glam::DVec2, glam::DVec2)> = polys
        .iter()
        .enumerate()
        .flat_map(|(li, p)| (0..p.len()).map(move |i| (li, i, p[i], p[(i + 1) % p.len()])))
        .collect();
    let tol = 1e-9 * size;
    for i in 0..segs.len() {
        for j in i + 1..segs.len() {
            let (li, ii, a, b) = segs[i];
            let (lj, jj, c, d) = segs[j];
            if li == lj {
                let n = polys[li].len();
                if jj == (ii + 1) % n || ii == (jj + 1) % n {
                    continue;
                }
            }
            if segments_cross(a, b, c, d, tol) {
                return Err(bad());
            }
        }
    }
    Ok(())
}

fn segments_cross(a: glam::DVec2, b: glam::DVec2, c: glam::DVec2, d: glam::DVec2, tol: f64) -> bool {
    let o = |p: glam::DVec2, q: glam::DVec2, r: glam::DVec2| (q - p).perp_dot(r - p);
    let (d1, d2) = (o(c, d, a), o(c, d, b));
    let (d3, d4) = (o(a, b, c), o(a, b, d));
    let s = |x: f64| if x > tol * (b - a).length().max((d - c).length()) { 1 } else if x < -tol * (b - a).length().max((d - c).length()) { -1 } else { 0 };
    let (s1, s2, s3, s4) = (s(d1), s(d2), s(d3), s(d4));
    if s1 * s2 < 0 && s3 * s4 < 0 {
        return true;
    }
    // Touching or overlapping without crossing: count a shared point inside both as a crossing.
    let on = |p: glam::DVec2, q: glam::DVec2, r: glam::DVec2| {
        (r - p).dot(q - p) > tol && (r - q).dot(p - q) > tol
    };
    (s1 == 0 && on(c, d, a)) || (s2 == 0 && on(c, d, b)) || (s3 == 0 && on(a, b, c)) || (s4 == 0 && on(a, b, d))
}

/// The two ends of a fillet face must stay apart along the edge all the way across.
fn check_fillet_ends(model: &Model, end_a: usize, end_b: usize, g: &EdgeBlend, e: usize) -> Result<()> {
    let pa = model.edge_points(end_a, 17);
    let mut pb = model.edge_points(end_b, 17);
    // Both run across the fillet; pair them by angle.
    let ang = |p: DVec3| {
        let rel = p - g.axis;
        g.e2.dot(rel).atan2(g.e1.dot(rel))
    };
    if (ang(pa[0]) - ang(pb[0])).abs() > (ang(pa[0]) - ang(pb[pb.len() - 1])).abs() {
        pb.reverse();
    }
    let s0: Vec<f64> = pa.iter().map(|&p| g.t.dot(p - g.axis)).collect();
    let s1: Vec<f64> = pb.iter().map(|&p| g.t.dot(p - g.axis)).collect();
    let sign = (s1[0] - s0[0]).signum();
    if s0.iter().zip(&s1).any(|(a, b)| (b - a) * sign <= 0.0) {
        return Err(err(format!(
            "the fillet of edge {e} is too big for the edge: its two ends cross"
        )));
    }
    Ok(())
}
