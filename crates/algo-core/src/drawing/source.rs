//! Geometry made ready for drawing: a welded mesh and, for an exact solid, the surface under
//! each triangle and the solid's own edges, so drawn lines can be put back on the exact shape.

use std::collections::{BTreeSet, HashMap, HashSet};

use glam::DVec3;
use truck_modeling::{ParametricSurface, ParametricSurface3D, SearchNearestParameter, Surface};

use crate::brep::{Brep, tessellate_solid_faces, to_pt3, vertex_bounds};
use crate::brep_bool::analytic::{AnalyticSurface, recognize_surface};
use crate::error::Result;
use crate::finish::model::{Model, Use, curve_points, dv, dvec};
use crate::finish::offset::shortest_step;
use crate::geometry::{Mesh, Polyline};
use crate::value::Value;

use super::bad;

/// Points an exact edge is sampled at to recognize its shape once projected.
const EDGE_SAMPLES: usize = 17;

/// Chord tolerance used when none is asked for, as a fraction of the solid's size.
const AUTO_TOLERANCE: f64 = 2e-4;

/// An exact face's surface.
pub(crate) enum Surf {
    Known(AnalyticSurface),
    /// Any other surface, turned so its normal points out of the solid, with its solid's origin.
    General(Box<Surface>, DVec3),
}

impl Surf {
    fn of(surface: Surface, origin: DVec3) -> Self {
        match recognize_surface(&surface) {
            Some(AnalyticSurface::Plane { origin: o, normal }) => {
                Self::Known(AnalyticSurface::Plane { origin: o + origin, normal })
            }
            Some(AnalyticSurface::Cylinder { origin: o, axis, radius, outward }) => {
                Self::Known(AnalyticSurface::Cylinder { origin: o + origin, axis, radius, outward })
            }
            Some(AnalyticSurface::Sphere { center, radius, outward }) => {
                Self::Known(AnalyticSurface::Sphere { center: center + origin, radius, outward })
            }
            Some(AnalyticSurface::Cone { apex, axis, half_angle, outward }) => {
                Self::Known(AnalyticSurface::Cone { apex: apex + origin, axis, half_angle, outward })
            }
            None => Self::General(Box::new(surface), origin),
        }
    }

    pub fn is_flat(&self) -> bool {
        matches!(self, Self::Known(AnalyticSurface::Plane { .. }))
    }

    /// Signed distance from the surface near `p`, and the outward unit normal there.
    pub fn eval(&self, p: DVec3) -> Option<(f64, DVec3)> {
        let side = |outward: bool| if outward { 1.0 } else { -1.0 };
        let (d, n) = match self {
            Self::Known(AnalyticSurface::Plane { origin, normal }) => ((p - *origin).dot(*normal), *normal),
            Self::Known(AnalyticSurface::Cylinder { origin, axis, radius, outward }) => {
                let rel = p - *origin;
                let radial = rel - *axis * rel.dot(*axis);
                let r = radial.length();
                (side(*outward) * (r - radius), radial.try_normalize()? * side(*outward))
            }
            Self::Known(AnalyticSurface::Sphere { center, radius, outward }) => {
                let rel = p - *center;
                (side(*outward) * (rel.length() - radius), rel.try_normalize()? * side(*outward))
            }
            Self::Known(AnalyticSurface::Cone { apex, axis, half_angle, outward }) => {
                let rel = p - *apex;
                let h = rel.dot(*axis);
                let radial = rel - *axis * h;
                let (sin, cos) = half_angle.sin_cos();
                let n = radial.try_normalize()? * cos - *axis * sin;
                (side(*outward) * (radial.length() * cos - h * sin), n * side(*outward))
            }
            Self::General(surface, origin) => {
                let local = p - *origin;
                let (u, v) = surface.search_nearest_parameter(to_pt3(local), None, 30)?;
                let n = dvec(surface.normal(u, v)).try_normalize()?;
                ((local - dv(surface.subs(u, v))).dot(n), n)
            }
        };
        (d.is_finite() && n.is_finite()).then_some((d, n))
    }
}

/// Faces on one surface (a cylinder's three sides, a flat face a boolean split) share one entry:
/// returns the surfaces and each face's entry.
fn shared_surfaces(faces: Vec<Surf>, size: f64) -> (Vec<Surf>, Vec<u32>) {
    let step = 1e-6 * size;
    let place = |p: DVec3| (p / step).round().to_array().map(|x| x as i64);
    let along = |d: DVec3| (d * 1e7).round().to_array().map(|x| x as i64);
    // Kind, side, two vectors and a size, rounded.
    type Key = (u8, bool, [i64; 3], [i64; 3], i64);
    let mut known: HashMap<Key, u32> = HashMap::new();
    let mut surfs = Vec::new();
    let mut entry = Vec::with_capacity(faces.len());
    for s in faces {
        let key = match &s {
            Surf::Known(AnalyticSurface::Plane { origin, normal }) => {
                Some((0, true, along(*normal), [0; 3], (origin.dot(*normal) / step).round() as i64))
            }
            Surf::Known(AnalyticSurface::Cylinder { origin, axis, radius, outward }) => {
                let axis = if *axis.to_array().iter().find(|x| x.abs() > 1e-6).unwrap_or(&1.0) < 0.0 { -*axis } else { *axis };
                let foot = *origin - axis * origin.dot(axis);
                Some((1, *outward, along(axis), place(foot), (radius / step).round() as i64))
            }
            Surf::Known(AnalyticSurface::Sphere { center, radius, outward }) => {
                Some((2, *outward, place(*center), [0; 3], (radius / step).round() as i64))
            }
            Surf::Known(AnalyticSurface::Cone { apex, axis, half_angle, outward }) => {
                Some((3, *outward, along(*axis), place(*apex), (half_angle * 1e7).round() as i64))
            }
            Surf::General(..) => None,
        };
        let next = surfs.len() as u32;
        let i = key.map_or(next, |k| *known.entry(k).or_insert(next));
        if i == next {
            surfs.push(s);
        }
        entry.push(i);
    }
    (surfs, entry)
}

/// Move `p` onto all of `surfs` and `planes` (point, unit normal) by the shortest way, or `None`
/// if that takes it further than `reach`.
pub(crate) fn settle(p: DVec3, surfs: &[&Surf], planes: &[(DVec3, DVec3)], reach: f64) -> Option<DVec3> {
    let mut x = p;
    for _ in 0..30 {
        let mut rows = Vec::with_capacity(surfs.len() + planes.len());
        for &(o, n) in planes {
            rows.push((-(x - o).dot(n), n));
        }
        for s in surfs {
            let (d, n) = s.eval(x)?;
            rows.push((-d, n));
        }
        let step = shortest_step(&rows);
        x += step;
        if !x.is_finite() || x.distance(p) > reach {
            return None;
        }
        if step.length() <= 1e-13 * (1.0 + x.abs().max_element()) {
            break;
        }
    }
    let off = surfs.iter().map(|s| s.eval(x).map_or(f64::INFINITY, |e| e.0.abs())).fold(0.0, f64::max);
    (off <= 1e-7 * (1.0 + reach)).then_some(x)
}

/// `brep_sphere` closes its poles with flat discs 2% of the radius wide. Take them for part of the
/// sphere, which they leave by 0.02% of the radius, so a ball is drawn as a plain circle.
fn round_off_poles(model: &Model, uses: &[Vec<Use>], faces: &mut [Surf], origin: DVec3) {
    for f in 0..faces.len() {
        if !faces[f].is_flat() {
            continue;
        }
        let edges = || model.faces[f].loops.iter().flatten().map(|&(e, _)| e);
        let mut ball = None;
        let all_on_ball = edges().all(|e| {
            uses[e].iter().filter(|u| u.face != f).all(|u| match faces[u.face] {
                Surf::Known(s @ AnalyticSurface::Sphere { center, radius, .. }) => {
                    let AnalyticSurface::Sphere { center: c, radius: r, .. } =
                        *ball.get_or_insert(s)
                    else {
                        return false;
                    };
                    c.distance(center) <= 1e-6 * r && (radius - r).abs() <= 1e-6 * r
                }
                _ => false,
            })
        });
        if let (true, Some(s @ AnalyticSurface::Sphere { center, radius, .. })) = (all_on_ball, ball) {
            let mid = edges().map(|e| model.verts[model.edges[e].a] + origin).sum::<DVec3>() / edges().count() as f64;
            if edges().all(|e| (model.verts[model.edges[e].a] + origin).distance(mid) <= 0.05 * radius)
                && center.distance(mid) > 0.9 * radius
            {
                faces[f] = Surf::Known(s);
            }
        }
    }
}

/// An exact solid's edge where its faces meet at an angle.
pub(crate) struct SharpEdge {
    /// As the mesh divides it.
    pub points: Vec<DVec3>,
    /// Evenly spread points of the exact curve.
    pub samples: Vec<DVec3>,
    /// The surfaces on either side.
    pub sides: [u32; 2],
    /// Whether the solid turns outward here, as on a box, rather than inward, as where a wall
    /// stands on a floor.
    pub convex: bool,
}

/// One item to draw.
pub struct Source {
    pub(crate) vertices: Vec<DVec3>,
    pub(crate) faces: Vec<[u32; 3]>,
    /// Index into `surfs` of the surface under each triangle; empty for a mesh.
    pub(crate) face_of: Vec<Option<u32>>,
    pub(crate) surfs: Vec<Surf>,
    pub(crate) edges: Vec<SharpEdge>,
    /// Pairs of surfaces that meet at an angle.
    pub(crate) sharp_pairs: HashSet<(u32, u32)>,
    pub(crate) curve: Option<Polyline>,
}

impl Source {
    /// Ready a mesh, solid or curve. `tolerance` is the largest distance between a solid's curved
    /// faces and the mesh used to work out what hides what; zero picks 0.02% of its size.
    pub fn new(value: &Value, tolerance: f64) -> Result<Self> {
        if !tolerance.is_finite() || tolerance < 0.0 {
            return Err(bad(format!("drawing tolerance must be zero (automatic) or more, got {tolerance}")));
        }
        match value {
            Value::Mesh(m) => Ok(Self::from_mesh(m)),
            Value::Brep(b) => Self::from_brep(b, tolerance),
            Value::Curve(c) => Ok(Self { curve: Some(c.clone()), ..Self::empty() }),
            other => Err(bad(format!("only meshes, B-Rep solids and curves can be drawn, got a {}", other.value_type()))),
        }
    }

    fn empty() -> Self {
        Self {
            vertices: Vec::new(),
            faces: Vec::new(),
            face_of: Vec::new(),
            surfs: Vec::new(),
            edges: Vec::new(),
            sharp_pairs: HashSet::new(),
            curve: None,
        }
    }

    /// The mesh with vertices at one place joined, so neighbouring triangles share edges.
    fn from_mesh(mesh: &Mesh) -> Self {
        let size = mesh.bbox().map_or(0.0, |b| DVec3::from_array(b.size()).length());
        let tol = (1e-9 * size).max(f64::MIN_POSITIVE);
        let cell = |p: DVec3| (p / (4.0 * tol)).round().to_array().map(|x| x as i64);
        let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::with_capacity(mesh.vertices().len());
        let mut vertices: Vec<DVec3> = Vec::with_capacity(mesh.vertices().len());
        let mut map = Vec::with_capacity(mesh.vertices().len());
        for &p in mesh.vertices() {
            let c = cell(p);
            let found = (0..27).find_map(|code| {
                let k = [c[0] + code % 3 - 1, c[1] + code / 3 % 3 - 1, c[2] + code / 9 - 1];
                grid.get(&k)?.iter().copied().find(|&v| vertices[v as usize].distance(p) <= tol)
            });
            map.push(found.unwrap_or_else(|| {
                vertices.push(p);
                let v = (vertices.len() - 1) as u32;
                grid.entry(c).or_default().push(v);
                v
            }));
        }
        let faces = mesh
            .faces()
            .iter()
            .map(|t| t.map(|i| map[i as usize]))
            .filter(|[a, b, c]| a != b && b != c && c != a)
            .collect();
        Self { vertices, faces, ..Self::empty() }
    }

    fn from_brep(brep: &Brep, tolerance: f64) -> Result<Self> {
        let solid = brep.solid();
        let origin = brep.origin();
        let (lo, hi) = vertex_bounds(solid);
        let size = (hi - lo).length();
        let tolerance = if tolerance > 0.0 { tolerance } else { AUTO_TOLERANCE * size };
        let mesh = tessellate_solid_faces(solid, tolerance.max(Brep::MIN_TESSELLATION_TOL))?;
        let model = Model::from_solid(solid)?;
        let mut faces: Vec<Surf> = model.faces.iter().map(|f| Surf::of(f.surface.clone(), origin)).collect();
        let uses = model.uses();
        round_off_poles(&model, &uses, &mut faces, origin);
        let (surfs, entry) = shared_surfaces(faces, size);

        let mut edges = Vec::new();
        let mut sharp = BTreeSet::new();
        let mut smooth = BTreeSet::new();
        for (e, uses) in uses.iter().enumerate() {
            let samples: Vec<DVec3> =
                curve_points(&model.edges[e].curve, EDGE_SAMPLES).into_iter().map(|p| p + origin).collect();
            let [a, b] = uses[..] else { continue };
            let a_forward = a.fwd;
            let (a, b) = (entry[a.face], entry[b.face]);
            // Tangent to within half a degree everywhere counts as smooth.
            let is_smooth = (a == b && !matches!(surfs[a as usize], Surf::General(..)))
                || [1, 4, 8, 12, 15].iter().all(|&k| {
                    let normal = |f: u32| surfs[f as usize].eval(samples[k]).map(|e| e.1);
                    match (normal(a), normal(b)) {
                        (Some(m), Some(n)) => m.dot(n) > 0.99996,
                        _ => false,
                    }
                });
            let pair = (a.min(b), a.max(b));
            if is_smooth {
                smooth.insert(pair);
                continue;
            }
            sharp.insert(pair);
            let points = mesh.edge_points[e].iter().map(|&p| p + origin).collect();
            let tangent = (samples[9] - samples[7]) * if a_forward { 1.0 } else { -1.0 };
            let normal = |f: u32| surfs[f as usize].eval(samples[8]).map_or(DVec3::ZERO, |e| e.1);
            // `normal x tangent` points into face `a`, which lies below face `b` on a convex edge.
            let convex = normal(a).cross(tangent).dot(normal(b)) < 0.0;
            edges.push(SharpEdge { points, samples, sides: [a, b], convex });
        }
        Ok(Self {
            vertices: mesh.vertices.iter().map(|&p| p + origin).collect(),
            faces: mesh.faces,
            face_of: mesh.face_of.into_iter().map(|f| f.map(|f| entry[f as usize])).collect(),
            surfs,
            edges,
            sharp_pairs: sharp.difference(&smooth).copied().collect(),
            curve: None,
        })
    }

    /// The exact surface under triangle `t`.
    pub(crate) fn surf(&self, t: usize) -> Option<&Surf> {
        self.face_of.get(t).copied().flatten().map(|f| &self.surfs[f as usize])
    }

    /// Lowest and highest corners.
    pub(crate) fn extent(&self) -> Option<(DVec3, DVec3)> {
        let curve = self.curve.as_ref().map_or(&[][..], |c| c.points());
        self.vertices
            .iter()
            .chain(curve)
            .fold(None, |acc: Option<(DVec3, DVec3)>, &p| Some(acc.map_or((p, p), |(lo, hi)| (lo.min(p), hi.max(p)))))
    }
}

/// The corners around several sources.
pub(crate) fn extent(sources: &[Source]) -> Option<(DVec3, DVec3)> {
    sources.iter().filter_map(Source::extent).reduce(|(a, b), (c, d)| (a.min(c), b.max(d)))
}
