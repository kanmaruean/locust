use std::collections::{HashMap, HashSet};
use std::ops::{Deref, DerefMut};

use truck_geometry::prelude::IntersectionCurve;
use truck_meshalgo::prelude::PolygonMesh;
use truck_modeling::{
    BoundedCurve, Curve, Cut, D1, InnerSpace, MetricSpace, ParametricCurve, ParametricSurface,
    ParametricSurface3D, Point3, PolylineCurve, SearchNearestParameter, SearchParameter, Surface,
    TOLERANCE, Tolerance, Vector3,
};
use truck_topology::{Edge, EdgeID, Face, Shell, Vertex, Wire};

use crate::error::{CoreError, Result};
use crate::surface_search::search_nearest_parameter;

use super::BBox3;
use super::analytic::{AnalyticSurface, SurfaceContact, recognize_surface, surface_contact};
use super::coplanar::{
    CoplanarImprintInput, CoplanarInfo, FaceLoopRef, GrazingTols, PlanarFace2D,
    imprint_coplanar_faces, is_boundary_grazing_polyline,
};
use super::divide::FaceDomain;
use super::intersection::{
    IntersectionCurveWithParameters, curve_surface_projection, intersection_curves,
    promote_intersection_curve,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ShapesOpStatus {
    Unknown,
    And,
    Or,
}

impl ShapesOpStatus {
    pub(crate) fn not(self) -> Self {
        match self {
            Self::Unknown => Self::Unknown,
            Self::And => Self::Or,
            Self::Or => Self::And,
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) struct BoundaryWire<P, C> {
    wire: Wire<P, C>,
    status: ShapesOpStatus,
}

impl<P, C> BoundaryWire<P, C> {
    #[inline]
    pub(crate) fn new(wire: Wire<P, C>, status: ShapesOpStatus) -> Self {
        Self { wire, status }
    }

    #[inline]
    pub(crate) fn status(&self) -> ShapesOpStatus {
        self.status
    }

    #[inline]
    pub(crate) fn inverse(&self) -> Self {
        Self {
            wire: self.wire.inverse(),
            status: self.status.not(),
        }
    }
}

impl<P, C> Deref for BoundaryWire<P, C> {
    type Target = Wire<P, C>;
    #[inline]
    fn deref(&self) -> &Self::Target {
        &self.wire
    }
}

impl<P, C> DerefMut for BoundaryWire<P, C> {
    #[inline]
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.wire
    }
}

#[derive(Clone, Debug)]
pub(crate) struct Loops<P, C>(Vec<BoundaryWire<P, C>>);

#[derive(Clone, Debug)]
pub(crate) struct LoopsStore<P, C>(Vec<Loops<P, C>>);

impl<P, C> Deref for Loops<P, C> {
    type Target = Vec<BoundaryWire<P, C>>;
    #[inline]
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl<P, C> DerefMut for Loops<P, C> {
    #[inline]
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

impl<P, C> Deref for LoopsStore<P, C> {
    type Target = Vec<Loops<P, C>>;
    #[inline]
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl<P, C> DerefMut for LoopsStore<P, C> {
    #[inline]
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

impl<P, C> FromIterator<BoundaryWire<P, C>> for Loops<P, C> {
    fn from_iter<I: IntoIterator<Item = BoundaryWire<P, C>>>(iter: I) -> Self {
        Self(Vec::from_iter(iter))
    }
}

impl<'a, P, C, S> From<&'a Face<P, C, S>> for Loops<P, C> {
    fn from(face: &'a Face<P, C, S>) -> Loops<P, C> {
        face.absolute_boundaries()
            .iter()
            .map(|wire| BoundaryWire::new(wire.clone(), ShapesOpStatus::Unknown))
            .collect()
    }
}

impl<'a, P: 'a, C: 'a, S: 'a> FromIterator<&'a Face<P, C, S>> for LoopsStore<P, C> {
    fn from_iter<I: IntoIterator<Item = &'a Face<P, C, S>>>(iter: I) -> Self {
        Self(iter.into_iter().map(Loops::from).collect())
    }
}

impl<'a, P, C> IntoIterator for &'a LoopsStore<P, C> {
    type Item = <&'a Vec<Loops<P, C>> as IntoIterator>::Item;
    type IntoIter = <&'a Vec<Loops<P, C>> as IntoIterator>::IntoIter;
    fn into_iter(self) -> Self::IntoIter {
        self.0.iter()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum ParameterKind {
    Front,
    Back,
    Inner(f64),
}

impl ParameterKind {
    fn from_range(t: f64, (t0, t1): (f64, f64)) -> Option<ParameterKind> {
        if t <= t0 + TOLERANCE {
            if t >= t0 - TOLERANCE {
                Some(ParameterKind::Front)
            } else {
                None
            }
        } else if t >= t1 - TOLERANCE {
            if t <= t1 + TOLERANCE {
                Some(ParameterKind::Back)
            } else {
                None
            }
        } else {
            Some(ParameterKind::Inner(t))
        }
    }
}

impl<C: Clone> Loops<Point3, C> {
    fn search_parameter_tolerant(
        &self,
        pt: Point3,
        snap_tol: f64,
    ) -> Option<(usize, usize, ParameterKind)>
    where
        C: BoundedCurve<Point = Point3>
            + SearchParameter<D1, Point = Point3>
            + SearchNearestParameter<D1, Point = Point3>,
    {
        self.find_exact_vertex(pt)
            .or_else(|| self.find_exact_curve_point(pt))
            .or_else(|| self.find_nearest_within(pt, snap_tol))
    }

    fn find_exact_vertex(&self, pt: Point3) -> Option<(usize, usize, ParameterKind)> {
        for (i, wire) in self.iter().enumerate() {
            for (j, edge) in wire.iter().enumerate() {
                if edge.absolute_front().point().near(&pt) {
                    return Some((i, j, ParameterKind::Front));
                }
                if edge.absolute_back().point().near(&pt) {
                    return Some((i, j, ParameterKind::Back));
                }
            }
        }
        None
    }

    fn find_exact_curve_point(&self, pt: Point3) -> Option<(usize, usize, ParameterKind)>
    where
        C: BoundedCurve<Point = Point3> + SearchParameter<D1, Point = Point3>,
    {
        for (i, wire) in self.iter().enumerate() {
            for (j, edge) in wire.iter().enumerate() {
                let curve = edge.curve();
                if let Some(t) = curve.search_parameter(pt, None, 1)
                    && let Some(kind) = ParameterKind::from_range(t, curve.range_tuple())
                {
                    return Some((i, j, kind));
                }
            }
        }
        None
    }

    fn find_nearest_within(
        &self,
        pt: Point3,
        snap_tol: f64,
    ) -> Option<(usize, usize, ParameterKind)>
    where
        C: BoundedCurve<Point = Point3> + SearchNearestParameter<D1, Point = Point3>,
    {
        let mut best: Option<(f64, usize, usize, ParameterKind)> = None;
        for (i, wire) in self.iter().enumerate() {
            for (j, edge) in wire.iter().enumerate() {
                let df = edge.absolute_front().point().distance(pt);
                if df <= snap_tol && best.as_ref().is_none_or(|b| df < b.0) {
                    best = Some((df, i, j, ParameterKind::Front));
                }
                let db = edge.absolute_back().point().distance(pt);
                if db <= snap_tol && best.as_ref().is_none_or(|b| db < b.0) {
                    best = Some((db, i, j, ParameterKind::Back));
                }
            }
        }
        if let Some((_, i, j, kind)) = best {
            return Some((i, j, kind));
        }

        for (i, wire) in self.iter().enumerate() {
            for (j, edge) in wire.iter().enumerate() {
                let curve = edge.curve();
                if let Some(t) = curve.search_nearest_parameter(pt, None, 4) {
                    let dist = curve.subs(t).distance(pt);
                    if dist <= snap_tol
                        && let Some(kind) = ParameterKind::from_range(t, curve.range_tuple())
                        && best.as_ref().is_none_or(|b| dist < b.0)
                    {
                        best = Some((dist, i, j, kind));
                    }
                }
            }
        }
        best.map(|(_, i, j, kind)| (i, j, kind))
    }
}

impl<P: Copy, C: Clone> Loops<P, C> {
    fn change_vertex(
        &mut self,
        old_vertex: &Vertex<P>,
        new_vertex: &Vertex<P>,
        emap: &mut HashMap<EdgeID<C>, Edge<P, C>>,
    ) -> Result<()> {
        if old_vertex == new_vertex {
            return Ok(());
        }
        for bwire in &mut self.0 {
            let mut kept = Vec::with_capacity(bwire.len());
            for edge in bwire.iter() {
                let front = edge.absolute_front();
                let back = edge.absolute_back();
                let next_front = if front == old_vertex {
                    new_vertex
                } else {
                    front
                };
                let next_back = if back == old_vertex { new_vertex } else { back };
                if next_front == next_back {
                    if edge.count() == 1 {
                        emap.remove(&edge.id());
                    }
                    continue;
                }
                if front != old_vertex && back != old_vertex {
                    kept.push(edge.clone());
                    continue;
                }
                let mut new_edge = if let Some(cached) = emap.get(&edge.id()) {
                    cached.clone()
                } else {
                    let built =
                        Edge::try_new(next_front, next_back, edge.curve()).map_err(|e| {
                            CoreError::InvalidParameter(format!(
                                "brep boolean failed updating wire vertex: {e}"
                            ))
                        })?;
                    emap.insert(edge.id(), built.clone());
                    built
                };
                if !edge.orientation() {
                    new_edge.invert();
                }
                if edge.count() == 1 {
                    emap.remove(&edge.id());
                }
                kept.push(new_edge);
            }
            bwire.wire = Wire::from(kept);
        }
        self.0.retain(|w| !w.is_empty());
        Ok(())
    }

    fn swap_edge_into_wire(&mut self, edge_id: EdgeID<C>, new_wire: &Wire<P, C>) {
        self.iter_mut().for_each(|wire| {
            let mut iter = wire.iter().enumerate();
            if let Some((idx, edge)) = iter.find(|(_, edge)| edge.id() == edge_id) {
                if edge.orientation() {
                    wire.swap_edge_into_wire(idx, new_wire.clone());
                } else {
                    wire.swap_edge_into_wire(idx, new_wire.inverse());
                }
            }
        });
    }

    #[inline]
    fn add_independent_loop(&mut self, r#loop: BoundaryWire<P, C>) {
        self.push(r#loop.inverse());
        self.push(r#loop);
    }

    fn add_edge(&mut self, edge0: Edge<P, C>, status: ShapesOpStatus) -> Result<()> {
        let a = self.iter().enumerate().find_map(|(i, wire)| {
            wire.iter()
                .enumerate()
                .find_map(|(j, edge)| (edge.front() == edge0.back()).then_some((i, j)))
        });
        let b = self.iter().enumerate().find_map(|(i, wire)| {
            wire.iter()
                .enumerate()
                .find_map(|(j, edge)| (edge.front() == edge0.front()).then_some((i, j)))
        });
        if let (Some((w0, e0)), Some((w1, e1))) = (a, b)
            && w0 == w1
            && (self[w0].len() < 2 || e0 == e1)
        {
            return Err(CoreError::InvalidParameter(
                "brep boolean failed splitting degenerate wire loop".into(),
            ));
        }
        if let Some((wire_index0, edge_index0)) = a {
            self[wire_index0].rotate_left(edge_index0);
            self[wire_index0].push_front(edge0.clone());
            self[wire_index0].push_back(edge0.inverse());
        }
        match (a, b) {
            (Some((wire_index0, edge_index0)), Some((wire_index1, edge_index1))) => {
                if wire_index0 == wire_index1 {
                    let len = self[wire_index0].len() - 2;
                    let split_at = (len + edge_index1 - edge_index0) % len + 1;
                    let new_wire = self[wire_index0].split_off(split_at);
                    self[wire_index0].status = status;
                    self.push(BoundaryWire::new(new_wire, status.not()));
                } else {
                    let mut new_wire0 = self[wire_index1].clone();
                    let mut new_wire1 = new_wire0.split_off(edge_index1);
                    new_wire0.append(&mut self[wire_index0]);
                    new_wire0.append(&mut new_wire1);
                    self[wire_index0] = new_wire0;
                    self.swap_remove(wire_index1);
                }
            }
            (None, Some((wire_index1, edge_index1))) => {
                self[wire_index1].rotate_left(edge_index1);
                self[wire_index1].push_front(edge0.inverse());
                self[wire_index1].push_back(edge0);
            }
            (None, None) => self.push(BoundaryWire::new(
                vec![edge0.inverse(), edge0].into(),
                ShapesOpStatus::Unknown,
            )),
            _ => {}
        }
        Ok(())
    }
}

impl<P: Copy + Tolerance, C: Clone> LoopsStore<P, C> {
    fn change_vertex(
        &mut self,
        old_vertex: &Vertex<P>,
        new_vertex: &Vertex<P>,
        emap: &mut HashMap<EdgeID<C>, Edge<P, C>>,
    ) -> Result<()> {
        for loops in self.iter_mut() {
            loops.change_vertex(old_vertex, new_vertex, emap)?;
        }
        Ok(())
    }

    fn swap_edge_into_wire(&mut self, edge_id: EdgeID<C>, new_wire: &Wire<P, C>) {
        self.iter_mut()
            .for_each(|loops| loops.swap_edge_into_wire(edge_id, new_wire));
    }
}

pub(crate) fn change_vertex_both<P: Copy + Tolerance, C: Clone>(
    store0: &mut LoopsStore<P, C>,
    store1: &mut LoopsStore<P, C>,
    old_vertex: &Vertex<P>,
    new_vertex: &Vertex<P>,
) -> Result<()> {
    if old_vertex == new_vertex {
        return Ok(());
    }
    let mut emap = HashMap::default();
    store0.change_vertex(old_vertex, new_vertex, &mut emap)?;
    store1.change_vertex(old_vertex, new_vertex, &mut emap)?;
    Ok(())
}

pub(crate) fn swap_edge_both<P: Copy + Tolerance, C: Clone>(
    store0: &mut LoopsStore<P, C>,
    store1: &mut LoopsStore<P, C>,
    edge_id: EdgeID<C>,
    new_wire: &Wire<P, C>,
) {
    store0.swap_edge_into_wire(edge_id, new_wire);
    store1.swap_edge_into_wire(edge_id, new_wire);
}

pub(crate) struct StoreBundle<'a> {
    pub(crate) poly0: &'a mut LoopsStore<Point3, PolylineCurve<Point3>>,
    pub(crate) poly1: &'a mut LoopsStore<Point3, PolylineCurve<Point3>>,
    pub(crate) geom0: &'a mut LoopsStore<Point3, Curve>,
    pub(crate) geom1: &'a mut LoopsStore<Point3, Curve>,
}

struct EndpointQuery<'a> {
    face0: usize,
    surface0: &'a Surface,
    face1: usize,
    surface1: &'a Surface,
    raw_pt: Point3,
    ic_pt: Point3,
    snap_tol: f64,
    label: &'a str,
}

#[derive(Clone, Debug)]
struct InnerSplitInfo {
    poly_edge: Edge<Point3, PolylineCurve<Point3>>,
    t_poly: f64,
    poly_pt: Point3,
    geom_edge: Edge<Point3, Curve>,
    t_geom: f64,
    geom_pt: Point3,
}

#[derive(Clone, Debug)]
enum EndpointMatch {
    Existing {
        pv: Vertex<Point3>,
        gv: Vertex<Point3>,
    },
    InnerSplit(InnerSplitInfo),
}

fn inspect_endpoint(
    poly_store: &LoopsStore<Point3, PolylineCurve<Point3>>,
    geom_store: &LoopsStore<Point3, Curve>,
    face_idx: usize,
    query: &EndpointQuery<'_>,
    another_surface: &Surface,
) -> Result<Option<EndpointMatch>> {
    let Some((wire_idx, edge_idx, poly_kind)) =
        poly_store[face_idx].search_parameter_tolerant(query.raw_pt, query.snap_tol)
    else {
        return Ok(None);
    };

    let poly_edge = poly_store
        .get(face_idx)
        .and_then(|l| l.get(wire_idx))
        .and_then(|w| w.get(edge_idx))
        .ok_or_else(|| {
            CoreError::InvalidParameter(format!(
                "brep boolean failed in {}: missing polygon edge ({face_idx}, {wire_idx}, {edge_idx})",
                query.label
            ))
        })?;
    let geom_edge = geom_store
        .get(face_idx)
        .and_then(|l| l.get(wire_idx))
        .and_then(|w| w.get(edge_idx))
        .ok_or_else(|| {
            CoreError::InvalidParameter(format!(
                "brep boolean failed in {}: missing geometry edge ({face_idx}, {wire_idx}, {edge_idx})",
                query.label
            ))
        })?;

    match poly_kind {
        ParameterKind::Front => Ok(Some(EndpointMatch::Existing {
            pv: poly_edge.absolute_front().clone(),
            gv: geom_edge.absolute_front().clone(),
        })),
        ParameterKind::Back => Ok(Some(EndpointMatch::Existing {
            pv: poly_edge.absolute_back().clone(),
            gv: geom_edge.absolute_back().clone(),
        })),
        ParameterKind::Inner(t_poly) => {
            let geom_curve = geom_edge.curve();
            let (gt0, gt1) = geom_curve.range_tuple();
            let projected = curve_surface_projection(
                &geom_curve,
                None,
                another_surface,
                None,
                query.ic_pt,
                100,
            )
            .or_else(|| {
                curve_surface_projection(
                    &geom_curve,
                    None,
                    another_surface,
                    None,
                    query.raw_pt,
                    100,
                )
            });

            let projected = projected.map(|(pt, t, _)| (pt, t)).or_else(|| {
                nearest_on_edge_lying_on(&geom_curve, another_surface, query.ic_pt, query.snap_tol)
            });
            let (geom_pt, t_geom) = match projected {
                Some(found) => found,
                None => {
                    let df = geom_edge.absolute_front().point().distance(query.ic_pt);
                    let db = geom_edge.absolute_back().point().distance(query.ic_pt);
                    if df <= query.snap_tol * 4.0 && df <= db {
                        return Ok(Some(EndpointMatch::Existing {
                            pv: poly_edge.absolute_front().clone(),
                            gv: geom_edge.absolute_front().clone(),
                        }));
                    }
                    if db <= query.snap_tol * 4.0 {
                        return Ok(Some(EndpointMatch::Existing {
                            pv: poly_edge.absolute_back().clone(),
                            gv: geom_edge.absolute_back().clone(),
                        }));
                    }
                    return Err(CoreError::InvalidParameter(format!(
                        "brep boolean failed in {}: curve_surface_projection failed near {:?}",
                        query.label, query.ic_pt
                    )));
                }
            };

            if t_geom <= gt0 + TOLERANCE || geom_pt.near(&geom_edge.absolute_front().point()) {
                return Ok(Some(EndpointMatch::Existing {
                    pv: poly_edge.absolute_front().clone(),
                    gv: geom_edge.absolute_front().clone(),
                }));
            }
            if t_geom >= gt1 - TOLERANCE || geom_pt.near(&geom_edge.absolute_back().point()) {
                return Ok(Some(EndpointMatch::Existing {
                    pv: poly_edge.absolute_back().clone(),
                    gv: geom_edge.absolute_back().clone(),
                }));
            }

            let poly_pt = poly_edge.curve().subs(t_poly);
            Ok(Some(EndpointMatch::InnerSplit(InnerSplitInfo {
                poly_edge: poly_edge.absolute_clone(),
                t_poly,
                poly_pt,
                geom_edge: geom_edge.absolute_clone(),
                t_geom,
                geom_pt,
            })))
        }
    }
}

/// Where `point` sits on `curve` when the curve lies on `surface` there.
///
/// Projecting the curve onto the surface finds where it crosses it, which fails when it does not
/// cross but runs along it, as the rim of a cylinder's cap runs along a sphere of the same radius
/// centred on it. The intersection point is then simply the nearest point of the curve, if that
/// point is on the surface too.
fn nearest_on_edge_lying_on(
    curve: &Curve,
    surface: &Surface,
    point: Point3,
    snap_tol: f64,
) -> Option<(Point3, f64)> {
    let (t0, t1) = curve.range_tuple();
    let t = curve
        .search_nearest_parameter(point, None, 100)?
        .clamp(t0, t1);
    let on = curve.subs(t);
    let near_tol = (snap_tol * 4.0).max(TOLERANCE * 100.0);
    if on.distance(point) > near_tol {
        return None;
    }
    let (u, v) = search_nearest_parameter(surface, on, None, 100)?;
    (surface.subs(u, v).distance(on) <= near_tol).then_some((on, t))
}

fn split_both_stores_with_vertex(
    stores: &mut StoreBundle<'_>,
    split: &InnerSplitInfo,
    pv: &Vertex<Point3>,
    gv: &Vertex<Point3>,
    label: &str,
) -> Result<()> {
    if pv == split.poly_edge.absolute_front()
        || pv == split.poly_edge.absolute_back()
        || gv == split.geom_edge.absolute_front()
        || gv == split.geom_edge.absolute_back()
    {
        return Err(CoreError::InvalidParameter(format!(
            "brep boolean failed in {label}: split vertex coincides with edge endpoint"
        )));
    }
    let poly_id = split.poly_edge.id();
    let (pe0, pe1) = split
        .poly_edge
        .cut_with_parameter(pv, split.t_poly)
        .ok_or_else(|| {
            CoreError::InvalidParameter(format!(
                "brep boolean failed in {label}: polygon edge cut failed at t={}",
                split.t_poly
            ))
        })?;
    let p_wire: Wire<_, _> = vec![pe0, pe1].into();
    swap_edge_both(stores.poly0, stores.poly1, poly_id, &p_wire);

    let geom_id = split.geom_edge.id();
    let (ge0, ge1) = split
        .geom_edge
        .cut_with_parameter(gv, split.t_geom)
        .ok_or_else(|| {
            CoreError::InvalidParameter(format!(
                "brep boolean failed in {label}: geometry edge cut failed at t={}",
                split.t_geom
            ))
        })?;
    let g_wire: Wire<_, _> = vec![ge0, ge1].into();
    swap_edge_both(stores.geom0, stores.geom1, geom_id, &g_wire);
    Ok(())
}

struct EndpointResolution {
    pv: Vertex<Point3>,
    gv: Vertex<Point3>,
    merged_poly: Option<(Vertex<Point3>, Vertex<Point3>)>,
    merged_geom: Option<(Vertex<Point3>, Vertex<Point3>)>,
}

fn resolve_and_attach_endpoint(
    stores: &mut StoreBundle<'_>,
    query: &EndpointQuery<'_>,
) -> Result<EndpointResolution> {
    let match0 = inspect_endpoint(
        stores.poly0,
        stores.geom0,
        query.face0,
        query,
        query.surface1,
    )?;
    let match1 = inspect_endpoint(
        stores.poly1,
        stores.geom1,
        query.face1,
        query,
        query.surface0,
    )?;

    match (match0, match1) {
        (None, None) => Ok(EndpointResolution {
            pv: Vertex::new(query.raw_pt),
            gv: Vertex::new(query.ic_pt),
            merged_poly: None,
            merged_geom: None,
        }),
        (Some(EndpointMatch::Existing { pv, gv }), None)
        | (None, Some(EndpointMatch::Existing { pv, gv })) => Ok(EndpointResolution {
            pv,
            gv,
            merged_poly: None,
            merged_geom: None,
        }),
        (Some(EndpointMatch::InnerSplit(split)), None)
        | (None, Some(EndpointMatch::InnerSplit(split))) => {
            let pv = Vertex::new(split.poly_pt);
            let gv = Vertex::new(split.geom_pt);
            split_both_stores_with_vertex(stores, &split, &pv, &gv, query.label)?;
            Ok(EndpointResolution {
                pv,
                gv,
                merged_poly: None,
                merged_geom: None,
            })
        }
        (
            Some(EndpointMatch::Existing { pv: pv0, gv: gv0 }),
            Some(EndpointMatch::Existing { pv: pv1, gv: gv1 }),
        ) => {
            change_vertex_both(stores.poly0, stores.poly1, &pv1, &pv0)?;
            change_vertex_both(stores.geom0, stores.geom1, &gv1, &gv0)?;
            Ok(EndpointResolution {
                pv: pv0.clone(),
                gv: gv0.clone(),
                merged_poly: (pv1 != pv0).then_some((pv1, pv0)),
                merged_geom: (gv1 != gv0).then_some((gv1, gv0)),
            })
        }
        (Some(EndpointMatch::Existing { pv, gv }), Some(EndpointMatch::InnerSplit(split)))
        | (Some(EndpointMatch::InnerSplit(split)), Some(EndpointMatch::Existing { pv, gv })) => {
            if (&pv == split.poly_edge.absolute_front() && &gv == split.geom_edge.absolute_front())
                || (&pv == split.poly_edge.absolute_back()
                    && &gv == split.geom_edge.absolute_back())
            {
                return Ok(EndpointResolution {
                    pv,
                    gv,
                    merged_poly: None,
                    merged_geom: None,
                });
            }
            if &pv == split.poly_edge.absolute_front()
                || &pv == split.poly_edge.absolute_back()
                || &gv == split.geom_edge.absolute_front()
                || &gv == split.geom_edge.absolute_back()
            {
                let pv_split = Vertex::new(split.poly_pt);
                let gv_split = Vertex::new(split.geom_pt);
                split_both_stores_with_vertex(stores, &split, &pv_split, &gv_split, query.label)?;
                change_vertex_both(stores.poly0, stores.poly1, &pv_split, &pv)?;
                change_vertex_both(stores.geom0, stores.geom1, &gv_split, &gv)?;
                return Ok(EndpointResolution {
                    pv,
                    gv,
                    merged_poly: None,
                    merged_geom: None,
                });
            }
            if split.poly_edge.curve().subs(split.t_poly).near(&pv.point())
                && split.geom_edge.curve().subs(split.t_geom).near(&gv.point())
            {
                split_both_stores_with_vertex(stores, &split, &pv, &gv, query.label)?;
                Ok(EndpointResolution {
                    pv,
                    gv,
                    merged_poly: None,
                    merged_geom: None,
                })
            } else {
                let pv_split = Vertex::new(split.poly_pt);
                let gv_split = Vertex::new(split.geom_pt);
                split_both_stores_with_vertex(stores, &split, &pv_split, &gv_split, query.label)?;
                change_vertex_both(stores.poly0, stores.poly1, &pv_split, &pv)?;
                change_vertex_both(stores.geom0, stores.geom1, &gv_split, &gv)?;
                Ok(EndpointResolution {
                    pv,
                    gv,
                    merged_poly: None,
                    merged_geom: None,
                })
            }
        }
        (Some(EndpointMatch::InnerSplit(split0)), Some(EndpointMatch::InnerSplit(split1))) => {
            if split0.poly_edge.id() == split1.poly_edge.id() {
                let pv = Vertex::new(split0.poly_pt);
                let gv = Vertex::new(split0.geom_pt);
                split_both_stores_with_vertex(stores, &split0, &pv, &gv, query.label)?;
                return Ok(EndpointResolution {
                    pv,
                    gv,
                    merged_poly: None,
                    merged_geom: None,
                });
            }
            let pv = Vertex::new(split0.poly_pt);
            let gv = Vertex::new(split0.geom_pt);
            split_both_stores_with_vertex(stores, &split0, &pv, &gv, query.label)?;
            let pv1 = Vertex::new(split1.poly_edge.curve().subs(split1.t_poly));
            let gv1 = Vertex::new(split1.geom_edge.curve().subs(split1.t_geom));
            split_both_stores_with_vertex(stores, &split1, &pv1, &gv1, query.label)?;
            change_vertex_both(stores.poly0, stores.poly1, &pv1, &pv)?;
            change_vertex_both(stores.geom0, stores.geom1, &gv1, &gv)?;
            Ok(EndpointResolution {
                pv,
                gv,
                merged_poly: None,
                merged_geom: None,
            })
        }
    }
}

fn create_independent_loop<C: Cut<Point = Point3> + Into<Curve>>(
    mut curve0: C,
) -> Result<Wire<Point3, Curve>> {
    let (t0, t1) = curve0.range_tuple();
    if !t0.is_finite() || !t1.is_finite() || t1 - t0 <= 1e-12 {
        return Err(CoreError::InvalidParameter(
            "brep boolean failed creating independent loop: degenerate curve range".into(),
        ));
    }
    let t = (t0 + t1) * 0.5;
    let curve1 = curve0.cut(t);
    let v0 = Vertex::new(curve0.front());
    let v1 = Vertex::new(curve1.front());
    let edge0 = Edge::try_new(&v0, &v1, curve0.into()).map_err(|e| {
        CoreError::InvalidParameter(format!(
            "brep boolean failed creating independent loop edge 0: {e}"
        ))
    })?;
    let edge1 = Edge::try_new(&v1, &v0, curve1.into()).map_err(|e| {
        CoreError::InvalidParameter(format!(
            "brep boolean failed creating independent loop edge 1: {e}"
        ))
    })?;
    Ok(vec![edge0, edge1].into())
}

fn create_poly_independent_loop(
    mut poly_curve0: PolylineCurve<Point3>,
) -> Result<Wire<Point3, PolylineCurve<Point3>>> {
    if poly_curve0.len() < 2 {
        return Err(CoreError::InvalidParameter(
            "brep boolean failed creating polygon loop: polyline has fewer than 2 points".into(),
        ));
    }
    let (t0, t1) = poly_curve0.range_tuple();
    if !t0.is_finite() || !t1.is_finite() || t1 - t0 <= 1e-12 {
        return Err(CoreError::InvalidParameter(
            "brep boolean failed creating polygon loop: degenerate curve range".into(),
        ));
    }
    let t = (t0 + t1) * 0.5;
    let poly_curve1 = poly_curve0.cut(t);
    let v0 = Vertex::new(poly_curve0.front());
    let v1 = Vertex::new(poly_curve1.front());
    let edge0 = Edge::try_new(&v0, &v1, poly_curve0).map_err(|e| {
        CoreError::InvalidParameter(format!(
            "brep boolean failed creating polygon loop edge 0: {e}"
        ))
    })?;
    let edge1 = Edge::try_new(&v1, &v0, poly_curve1).map_err(|e| {
        CoreError::InvalidParameter(format!(
            "brep boolean failed creating polygon loop edge 1: {e}"
        ))
    })?;
    Ok(vec![edge0, edge1].into())
}

pub(crate) struct LoopsStoreQuadruple {
    pub(crate) geom_loops_store0: LoopsStore<Point3, Curve>,
    pub(crate) geom_loops_store1: LoopsStore<Point3, Curve>,
    pub(crate) coplanar: CoplanarInfo,
    /// Pairs of faces, one of each solid, that lie on the same curved surface.
    pub(crate) cosurface: Vec<(usize, usize)>,
    /// Boundary edges of one solid that also divide a face of the other: the other solid's
    /// surface runs along them, so a face on one side of one tells nothing of the face beyond.
    pub(crate) contact_edges: HashSet<EdgeID<Curve>>,
}

pub(crate) fn create_loops_stores(
    geom_shell0: &Shell<Point3, Curve, Surface>,
    poly_shell0: &Shell<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>,
    geom_shell1: &Shell<Point3, Curve, Surface>,
    poly_shell1: &Shell<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>,
    tol: f64,
    nudge: Vector3,
) -> Result<LoopsStoreQuadruple> {
    let mut geom_loops_store0: LoopsStore<_, _> = geom_shell0.face_iter().collect();
    let mut poly_loops_store0: LoopsStore<_, _> = poly_shell0.face_iter().collect();
    let mut geom_loops_store1: LoopsStore<_, _> = geom_shell1.face_iter().collect();
    let mut poly_loops_store1: LoopsStore<_, _> = poly_shell1.face_iter().collect();

    let store0_len = geom_loops_store0.len();
    let store1_len = geom_loops_store1.len();

    let mut bboxes0 = Vec::with_capacity(store0_len);
    for (idx, face) in poly_shell0.iter().enumerate() {
        let poly = face.surface().ok_or_else(|| {
            CoreError::InvalidParameter(format!(
                "brep boolean failed in loops: shell 0 face {idx} did not tessellate"
            ))
        })?;
        bboxes0.push(BBox3::from_polygon_mesh(&poly));
    }

    let mut bboxes1 = Vec::with_capacity(store1_len);
    for (idx, face) in poly_shell1.iter().enumerate() {
        let poly = face.surface().ok_or_else(|| {
            CoreError::InvalidParameter(format!(
                "brep boolean failed in loops: shell 1 face {idx} did not tessellate"
            ))
        })?;
        bboxes1.push(BBox3::from_polygon_mesh(&poly));
    }

    let cull_tol = tol.max(TOLERANCE * 10.0);
    let snap_tol = (TOLERANCE * 5.0).max(5e-6);

    let coplanar = {
        let mut stores = StoreBundle {
            poly0: &mut poly_loops_store0,
            poly1: &mut poly_loops_store1,
            geom0: &mut geom_loops_store0,
            geom1: &mut geom_loops_store1,
        };
        imprint_coplanar_faces(
            &CoplanarImprintInput {
                shell0: geom_shell0,
                shell1: geom_shell1,
                bboxes0: &bboxes0,
                bboxes1: &bboxes1,
                cull_tol,
                snap_tol,
                tol,
            },
            &mut stores,
        )?
    };

    let pre_transverse = coplanar.has_any_coplanar().then(|| {
        (
            geom_loops_store0.clone(),
            poly_loops_store0.clone(),
            geom_loops_store1.clone(),
            poly_loops_store1.clone(),
        )
    });

    let mut analytic0: Vec<Option<Option<AnalyticSurface>>> = vec![None; store0_len];
    let mut analytic1: Vec<Option<Option<AnalyticSurface>>> = vec![None; store1_len];
    let mut cosurface = Vec::new();
    let mut imprinted: Vec<Curve> = Vec::new();
    let mut imprinted_ids = HashSet::new();
    let mut domains0: Vec<Option<Option<FaceDomain>>> = (0..store0_len).map(|_| None).collect();
    let mut domains1: Vec<Option<Option<FaceDomain>>> = (0..store1_len).map(|_| None).collect();

    for face_index0 in 0..store0_len {
        for face_index1 in 0..store1_len {
            if coplanar.are_coplanar(face_index0, face_index1) {
                continue;
            }
            if !bboxes0[face_index0].overlaps(&bboxes1[face_index1], cull_tol) {
                continue;
            }
            let contact = face_contact(
                [&mut analytic0[face_index0], &mut analytic1[face_index1]],
                [&geom_shell0[face_index0], &geom_shell1[face_index1]],
            );
            if let Some(contact) = contact {
                if contact == SurfaceContact::Coincident {
                    cosurface.push((face_index0, face_index1));
                }
                continue;
            }
            let ori0 = geom_shell0[face_index0].orientation();
            let ori1 = geom_shell1[face_index1].orientation();
            let surface0 = geom_shell0[face_index0].surface();
            let surface1 = geom_shell1[face_index1].surface();
            let polygon0 = poly_shell0[face_index0].surface().ok_or_else(|| {
                CoreError::InvalidParameter(format!(
                    "brep boolean failed in loops: missing polygon mesh for shell 0 face {face_index0}"
                ))
            })?;
            let polygon1 = poly_shell1[face_index1].surface().ok_or_else(|| {
                CoreError::InvalidParameter(format!(
                    "brep boolean failed in loops: missing polygon mesh for shell 1 face {face_index1}"
                ))
            })?;

            let mut curves: Vec<_> = intersection_curves(
                surface0.clone(),
                &polygon0,
                surface1.clone(),
                &polygon1,
                tol,
                nudge,
            )
            .into_iter()
            .map(|(polyline, ic)| (polyline, ic, None))
            .collect();
            // Where a boundary edge of one face lies on the other face's surface, the meshes
            // only graze along it and give broken pieces: take the edge itself instead.
            for side in 0..2 {
                let (face_a, face_b, analytic_b, domain_b) = if side == 0 {
                    (
                        &geom_shell0[face_index0],
                        &geom_shell1[face_index1],
                        &mut analytic1[face_index1],
                        &mut domains1[face_index1],
                    )
                } else {
                    (
                        &geom_shell1[face_index1],
                        &geom_shell0[face_index0],
                        &mut analytic0[face_index0],
                        &mut domains0[face_index0],
                    )
                };
                let surface_b = face_b.surface();
                // Straight edges on a plane are found by the mesh intersection and the seam
                // handling; only an edge lying on a curved face is taken here.
                if matches!(surface_b, Surface::Plane(_)) {
                    continue;
                }
                let analytic_b = face_analytic(analytic_b, face_b);
                let Some(domain_b) = domain_b
                    .get_or_insert_with(|| FaceDomain::new(face_b, tol))
                    .as_ref()
                else {
                    continue;
                };
                for piece in edge_pieces_on(face_a, &surface_b, analytic_b, domain_b) {
                    let ic = IntersectionCurveWithParameters::try_new(
                        surface0.clone(),
                        surface1.clone(),
                        piece.clone(),
                        tol,
                    );
                    curves.push((piece, ic, Some(side)));
                }
            }
            for (polyline, maybe_ic, from_edge) in curves {
                if let Some((ref pre_g0, ref pre_p0, ref pre_g1, ref pre_p1)) = pre_transverse
                    && coplanar.pair_touches_coplanar(face_index0, face_index1)
                {
                    let face0_ref = FaceLoopRef {
                        geom: &pre_g0[face_index0],
                        poly: &pre_p0[face_index0],
                    };
                    let face1_ref = FaceLoopRef {
                        geom: &pre_g1[face_index1],
                        poly: &pre_p1[face_index1],
                    };
                    let (check_poly, grazing_tols) = match maybe_ic.as_ref() {
                        Some(ic_with_params) => {
                            (ic_with_params.leader(), GrazingTols::for_leader(tol))
                        }
                        None => (&polyline, GrazingTols::for_mesh_polyline(tol)),
                    };
                    if is_boundary_grazing_polyline(face0_ref, face1_ref, check_poly, grazing_tols)
                    {
                        continue;
                    }
                }
                let mut along = maybe_ic.as_ref().map_or([false; 2], |ic| {
                    runs_along_an_edge(
                        ic.leader(),
                        [&geom_shell0[face_index0], &geom_shell1[face_index1]],
                    )
                });
                if along[0] && along[1] {
                    continue;
                }
                match from_edge {
                    Some(side) => along = [side == 0, side == 1],
                    // A curve the meshes give along a boundary edge is that edge itself.
                    None if along[0] || along[1] => continue,
                    None => {}
                }
                let ic_with_params = maybe_ic.ok_or_else(|| {
                    CoreError::InvalidParameter(format!(
                        "brep boolean failed in intersection_curves between faces ({face_index0}, {face_index1})"
                    ))
                })?;
                let is_or = ic_with_params.leader_status().ok_or_else(|| {
                    CoreError::InvalidParameter(format!(
                        "brep boolean failed in status classification between faces ({face_index0}, {face_index1})"
                    ))
                })?;
                let status = if is_or {
                    ShapesOpStatus::Or
                } else {
                    ShapesOpStatus::And
                };
                let (status0, status1) = match (ori0, ori1) {
                    (true, true) => (status, status.not()),
                    (true, false) => (status.not(), status.not()),
                    (false, true) => (status, status),
                    (false, false) => (status.not(), status),
                };

                let mut ic: IntersectionCurve<PolylineCurve<Point3>, Surface> =
                    ic_with_params.into_ic();

                if polyline.front().near(&polyline.back()) {
                    let poly_wire = create_poly_independent_loop(polyline)?;
                    poly_loops_store0[face_index0]
                        .add_independent_loop(BoundaryWire::new(poly_wire.clone(), status0));
                    poly_loops_store1[face_index1]
                        .add_independent_loop(BoundaryWire::new(poly_wire, status1));

                    let promoted = promote_intersection_curve(&ic, tol, 0.0, 0.0)?;
                    let geom_wire = create_independent_loop(promoted)?;
                    geom_loops_store0[face_index0]
                        .add_independent_loop(BoundaryWire::new(geom_wire.clone(), status0));
                    geom_loops_store1[face_index1]
                        .add_independent_loop(BoundaryWire::new(geom_wire, status1));
                } else {
                    let raw0 = polyline.front();
                    let raw1 = polyline.back();
                    let ic0 = ic.leader().front();
                    let ic1 = ic.leader().back();
                    let mut stores = StoreBundle {
                        poly0: &mut poly_loops_store0,
                        poly1: &mut poly_loops_store1,
                        geom0: &mut geom_loops_store0,
                        geom1: &mut geom_loops_store1,
                    };
                    let l0 = format!("endpoint0({face_index0},{face_index1})");
                    let r0 = resolve_and_attach_endpoint(
                        &mut stores,
                        &EndpointQuery {
                            face0: face_index0,
                            surface0: &surface0,
                            face1: face_index1,
                            surface1: &surface1,
                            raw_pt: raw0,
                            ic_pt: ic0,
                            snap_tol,
                            label: &l0,
                        },
                    )?;
                    let (mut pv0, mut gv0) = (r0.pv, r0.gv);
                    let l1 = format!("endpoint1({face_index0},{face_index1})");
                    let r1 = resolve_and_attach_endpoint(
                        &mut stores,
                        &EndpointQuery {
                            face0: face_index0,
                            surface0: &surface0,
                            face1: face_index1,
                            surface1: &surface1,
                            raw_pt: raw1,
                            ic_pt: ic1,
                            snap_tol,
                            label: &l1,
                        },
                    )?;
                    if let Some((old_pv, new_pv)) = r1.merged_poly
                        && pv0 == old_pv
                    {
                        pv0 = new_pv;
                    }
                    if let Some((old_gv, new_gv)) = r1.merged_geom
                        && gv0 == old_gv
                    {
                        gv0 = new_gv;
                    }
                    let (pv1, gv1) = (r1.pv, r1.gv);

                    if pv0 == pv1 || gv0 == gv1 {
                        // A crumb at a corner can go. A curve that runs out into the faces and
                        // back to the same boundary point is a real cut: without it the solids
                        // would look apart, or one inside the other, and the result be wrong
                        // with no sign of it. Other meshes tell its two ends apart.
                        let reach = polyline.iter().map(|p| p.distance(raw0)).fold(0.0, f64::max);
                        if reach > tol * 4.0 {
                            return Err(CoreError::InvalidParameter(format!(
                                "brep boolean failed: the ends of an intersection curve between faces ({face_index0}, {face_index1}) fell together"
                            )));
                        }
                        continue;
                    }

                    if along[0] || along[1] {
                        // The curve is a boundary edge of one face crossing the other: that
                        // edge, split where the curve ends, divides the other face.
                        let leader = ic.leader();
                        let (src, dst, dst_status) = if along[0] {
                            (face_index0, face_index1, status1)
                        } else {
                            (face_index1, face_index0, status0)
                        };
                        let src_geom = if along[0] {
                            &geom_loops_store0
                        } else {
                            &geom_loops_store1
                        };
                        let mut path = edge_path_along(&src_geom[src], &gv0, &gv1, leader, tol);
                        if path.is_none() {
                            // An end of the piece where it leaves the other face is on this
                            // face's edge too, which the end search did not split there.
                            let mut stores = StoreBundle {
                                poly0: &mut poly_loops_store0,
                                poly1: &mut poly_loops_store1,
                                geom0: &mut geom_loops_store0,
                                geom1: &mut geom_loops_store1,
                            };
                            let src_side = usize::from(along[1]);
                            for (pv, gv) in [(&pv0, &gv0), (&pv1, &gv1)] {
                                put_vertex_on_boundary(&mut stores, src_side, src, pv, gv)?;
                            }
                            let src_geom = if along[0] {
                                &geom_loops_store0
                            } else {
                                &geom_loops_store1
                            };
                            path = edge_path_along(&src_geom[src], &gv0, &gv1, leader, tol);
                        }
                        let (src_geom, src_poly) = if along[0] {
                            (&geom_loops_store0, &poly_loops_store0)
                        } else {
                            (&geom_loops_store1, &poly_loops_store1)
                        };
                        let Some(path) = path else {
                            // No run of boundary edges between the ends: leave this piece
                            // out, as pieces along an edge always were.
                            continue;
                        };
                        let gedges: Vec<Edge<Point3, Curve>> = path
                            .iter()
                            .map(|&(w, e, forward)| oriented(&src_geom[src][w][e], forward))
                            .collect();
                        let pedges: Vec<Edge<Point3, PolylineCurve<Point3>>> = path
                            .iter()
                            .map(|&(w, e, forward)| oriented(&src_poly[src][w][e], forward))
                            .collect();
                        let ends_match = pedges.first().is_some_and(|e| e.front() == &pv0)
                            && pedges.last().is_some_and(|e| e.back() == &pv1);
                        if !ends_match {
                            continue;
                        }
                        let (dst_geom, dst_poly) = if along[0] {
                            (&mut geom_loops_store1, &mut poly_loops_store1)
                        } else {
                            (&mut geom_loops_store0, &mut poly_loops_store0)
                        };
                        for (pedge, gedge) in pedges.into_iter().zip(gedges) {
                            if !imprinted_ids.insert((along[0], dst, gedge.id())) {
                                continue;
                            }
                            imprinted.push(gedge.curve());
                            dst_poly[dst].add_edge(pedge, dst_status)?;
                            dst_geom[dst].add_edge(gedge, dst_status)?;
                        }
                        continue;
                    }

                    let gv0_pt = gv0.point();
                    let gv1_pt = gv1.point();
                    let start_shift = ic0.distance(gv0_pt);
                    let end_shift = ic1.distance(gv1_pt);
                    {
                        let leader = ic.editor().leader;
                        if let Some(first) = leader.first_mut() {
                            *first = gv0_pt;
                        }
                        if let Some(last) = leader.last_mut() {
                            *last = gv1_pt;
                        }
                    }

                    let promoted = promote_intersection_curve(&ic, tol, start_shift, end_shift)?;
                    let pedge = Edge::try_new(&pv0, &pv1, polyline).map_err(|e| {
                        CoreError::InvalidParameter(format!(
                            "brep boolean failed adding polygon intersection edge ({face_index0}, {face_index1}): {e}"
                        ))
                    })?;
                    let gedge = Edge::try_new(&gv0, &gv1, promoted).map_err(|e| {
                        CoreError::InvalidParameter(format!(
                            "brep boolean failed adding geometry intersection edge ({face_index0}, {face_index1}): {e}"
                        ))
                    })?;
                    poly_loops_store0[face_index0].add_edge(pedge.clone(), status0)?;
                    geom_loops_store0[face_index0].add_edge(gedge.clone(), status0)?;
                    poly_loops_store1[face_index1].add_edge(pedge, status1)?;
                    geom_loops_store1[face_index1].add_edge(gedge, status1)?;
                }
            }
        }
    }

    close_slits_along_seams(
        [&mut geom_loops_store0, &mut geom_loops_store1],
        [geom_shell0, geom_shell1],
        tol,
    );
    close_slits_along_seams(
        [&mut geom_loops_store1, &mut geom_loops_store0],
        [geom_shell1, geom_shell0],
        tol,
    );

    let contact_edges = edges_along([&geom_loops_store0, &geom_loops_store1], &imprinted, tol);

    Ok(LoopsStoreQuadruple {
        geom_loops_store0,
        geom_loops_store1,
        coplanar,
        cosurface,
        contact_edges,
    })
}

/// Makes `gv` (and `pv`) a vertex of the loops of face `face` of solid `side`, splitting the
/// boundary edge it lies on, unless it is one already.
fn put_vertex_on_boundary(
    stores: &mut StoreBundle<'_>,
    side: usize,
    face: usize,
    pv: &Vertex<Point3>,
    gv: &Vertex<Point3>,
) -> Result<()> {
    let (poly, geom) = if side == 0 {
        (&*stores.poly0, &*stores.geom0)
    } else {
        (&*stores.poly1, &*stores.geom1)
    };
    let loops = &geom[face];
    let edges = || {
        loops
            .iter()
            .enumerate()
            .flat_map(|(w, wire)| wire.iter().enumerate().map(move |(e, edge)| (w, e, edge)))
    };
    if edges().any(|(_, _, edge)| edge.front() == gv || edge.back() == gv) {
        return Ok(());
    }
    let p = gv.point();
    let near_tol = TOLERANCE * 100.0;
    let mut best: Option<(f64, usize, usize, f64)> = None;
    for (w, e, edge) in edges() {
        let curve = edge.curve();
        let (t0, t1) = curve.range_tuple();
        let Some(t) = curve.search_nearest_parameter(p, None, 100) else {
            continue;
        };
        let margin = (t1 - t0).mul_add(1e-6, 0.0).max(TOLERANCE);
        if t <= t0 + margin || t >= t1 - margin {
            continue;
        }
        let d = curve.subs(t).distance(p);
        if d <= near_tol && best.is_none_or(|(bd, ..)| d < bd) {
            best = Some((d, w, e, t));
        }
    }
    let Some((_, w, e, t_geom)) = best else {
        return Ok(());
    };
    let geom_edge = geom[face][w][e].absolute_clone();
    let poly_edge = poly[face][w][e].absolute_clone();
    let poly_curve = poly_edge.curve();
    let (pt0, pt1) = poly_curve.range_tuple();
    let Some(t_poly) = poly_curve
        .search_nearest_parameter(pv.point(), None, 100)
        .filter(|&t| t > pt0 + TOLERANCE && t < pt1 - TOLERANCE)
    else {
        return Ok(());
    };
    let split = InnerSplitInfo {
        poly_pt: poly_curve.subs(t_poly),
        geom_pt: geom_edge.curve().subs(t_geom),
        poly_edge,
        t_poly,
        geom_edge,
        t_geom,
    };
    let pv_split = Vertex::new(split.poly_pt);
    let gv_split = Vertex::new(split.geom_pt);
    split_both_stores_with_vertex(stores, &split, &pv_split, &gv_split, "edge imprint")?;
    change_vertex_both(stores.poly0, stores.poly1, &pv_split, pv)?;
    change_vertex_both(stores.geom0, stores.geom1, &gv_split, gv)
}

fn oriented<C: Clone>(edge: &Edge<Point3, C>, forward: bool) -> Edge<Point3, C> {
    if forward {
        edge.clone()
    } else {
        edge.inverse()
    }
}

/// The parts of the boundary edges of `face` that lie on `surface` inside `domain`, each as a
/// polyline from end to end.
fn edge_pieces_on(
    face: &Face<Point3, Curve, Surface>,
    surface: &Surface,
    analytic: Option<AnalyticSurface>,
    domain: &FaceDomain,
) -> Vec<PolylineCurve<Point3>> {
    const SAMPLES: usize = 48;
    const PIECE_POINTS: usize = 32;
    let on_tol = TOLERANCE * 10.0;
    let on_surface = |p: Point3| match analytic {
        Some(s) => s.distance_to_point(p) <= on_tol,
        None => search_nearest_parameter(surface, p, None, 100)
            .is_some_and(|(u, v)| surface.subs(u, v).distance(p) <= on_tol),
    };
    let mut pieces = Vec::new();
    for edge in face.boundaries().iter().flat_map(|w| w.edge_iter()) {
        let curve = edge.curve();
        let (t0, t1) = curve.range_tuple();
        let at = |f: f64| t0 + (t1 - t0) * f;
        if !(0..=6).all(|k| on_surface(curve.subs(at(k as f64 / 6.0)))) {
            continue;
        }
        let inside = |t: f64| domain.contains(curve.subs(t));
        let mut samples = Vec::with_capacity(SAMPLES + 2);
        samples.push(at(1e-5));
        samples.extend((0..SAMPLES).map(|i| at((i as f64 + 0.5) / SAMPLES as f64)));
        samples.push(at(1.0 - 1e-5));
        let flags: Vec<bool> = samples.iter().map(|&t| inside(t)).collect();
        let crossing = |mut t_in: f64, mut t_out: f64| {
            for _ in 0..50 {
                let mid = (t_in + t_out) * 0.5;
                if inside(mid) {
                    t_in = mid;
                } else {
                    t_out = mid;
                }
            }
            (t_in + t_out) * 0.5
        };
        let n = samples.len();
        let mut i = 0;
        while i < n {
            if !flags[i] {
                i += 1;
                continue;
            }
            let start = i;
            while i < n && flags[i] {
                i += 1;
            }
            let ta = if start == 0 {
                t0
            } else {
                crossing(samples[start], samples[start - 1])
            };
            let tb = if i == n {
                t1
            } else {
                crossing(samples[i - 1], samples[i])
            };
            let closed = ta == t0 && tb == t1 && curve.subs(t0).near(&curve.subs(t1));
            let ranges = if closed {
                let mid = (ta + tb) * 0.5;
                vec![(ta, mid), (mid, tb)]
            } else {
                vec![(ta, tb)]
            };
            for (a, b) in ranges {
                pieces.push(PolylineCurve(
                    (0..=PIECE_POINTS)
                        .map(|k| curve.subs(a + (b - a) * k as f64 / PIECE_POINTS as f64))
                        .collect(),
                ));
            }
        }
    }
    pieces
}

/// The analytic surface of a face, recognized once.
fn face_analytic(
    slot: &mut Option<Option<AnalyticSurface>>,
    face: &Face<Point3, Curve, Surface>,
) -> Option<AnalyticSurface> {
    *slot.get_or_insert_with(|| recognize_surface(&face.surface()))
}

/// Whether two faces lie on one surface or on surfaces that only touch (see [`surface_contact`]).
fn face_contact(
    slots: [&mut Option<Option<AnalyticSurface>>; 2],
    faces: [&Face<Point3, Curve, Surface>; 2],
) -> Option<SurfaceContact> {
    if matches!(faces[0].surface(), Surface::Plane(_))
        && matches!(faces[1].surface(), Surface::Plane(_))
    {
        return None;
    }
    let [slot0, slot1] = slots;
    let a = face_analytic(slot0, faces[0])?;
    let b = face_analytic(slot1, faces[1])?;
    surface_contact(a, b)
}

fn polyline_distance(poly: &PolylineCurve<Point3>, p: Point3) -> f64 {
    poly.windows(2)
        .map(|w| {
            let (a, b) = (w[0], w[1]);
            let ab = b - a;
            let len2 = ab.magnitude2();
            let t = if len2 > 0.0 {
                ((p - a).dot(ab) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (a + ab * t).distance(p)
        })
        .fold(f64::INFINITY, f64::min)
}

/// The run of edges in `loops` from `from` to `to` that follows `leader`, as (wire, edge,
/// forward) positions, each edge taken in its wire's direction or against it.
fn edge_path_along(
    loops: &Loops<Point3, Curve>,
    from: &Vertex<Point3>,
    to: &Vertex<Point3>,
    leader: &PolylineCurve<Point3>,
    tol: f64,
) -> Option<Vec<(usize, usize, bool)>> {
    let on_leader = |edge: &Edge<Point3, Curve>| {
        let curve = edge.curve();
        let (t0, t1) = curve.range_tuple();
        [0.25, 0.5, 0.75]
            .iter()
            .all(|f| polyline_distance(leader, curve.subs(t0 + (t1 - t0) * f)) <= tol)
    };
    for (w, wire) in loops.iter().enumerate() {
        let n = wire.len();
        for forward in [true, false] {
            for start in 0..n {
                let first = &wire[start];
                let starts_here = if forward {
                    first.front() == from
                } else {
                    first.back() == from
                };
                if !starts_here {
                    continue;
                }
                let mut path = Vec::new();
                for step in 0..n {
                    let e = if forward {
                        (start + step) % n
                    } else {
                        (start + n - step) % n
                    };
                    let edge = &wire[e];
                    if !on_leader(edge) {
                        break;
                    }
                    path.push((w, e, forward));
                    let end = if forward { edge.back() } else { edge.front() };
                    if end == to {
                        return Some(path);
                    }
                }
            }
        }
    }
    None
}

/// The edges in the loops of either solid that lie along one of `curves`.
fn edges_along(
    stores: [&LoopsStore<Point3, Curve>; 2],
    curves: &[Curve],
    tol: f64,
) -> HashSet<EdgeID<Curve>> {
    let mut found = HashSet::new();
    if curves.is_empty() {
        return found;
    }
    let on_tol = tol.max(TOLERANCE * 10.0);
    let on_curve = |curve: &Curve, p: Point3| {
        let (t0, t1) = curve.range_tuple();
        curve
            .search_nearest_parameter(p, None, 100)
            .is_some_and(|t| curve.subs(t.clamp(t0, t1)).distance(p) <= on_tol)
    };
    for store in stores {
        for edge in store
            .iter()
            .flat_map(|l| l.iter())
            .flat_map(|w| w.edge_iter())
        {
            if found.contains(&edge.id()) {
                continue;
            }
            let curve = edge.curve();
            let (t0, t1) = curve.range_tuple();
            let mid = curve.subs((t0 + t1) * 0.5);
            if curves.iter().any(|c| on_curve(c, mid)) {
                found.insert(edge.id());
            }
        }
    }
    found
}

/// Closes the open ends of a cut with an edge the other solid already has.
///
/// When a face cuts the other solid exactly along one of its seams (the line where two faces of a
/// cylinder meet, or a meridian of a sphere), the intersection runs along a face boundary and is
/// not found, so the cut on this face stops short at both ends of the seam. The seam edge itself
/// is the missing piece: if it joins two loose ends and lies on this face, it is added here with
/// the same in/out status an intersection curve along it would have, and the other solid's faces
/// along the seam, which no curve divided, get that status too, so the two sides of the seam are
/// not taken as one piece.
///
/// `stores[0]` and `shells[0]` are the side whose faces are cut; they may be either operand.
fn close_slits_along_seams(
    stores: [&mut LoopsStore<Point3, Curve>; 2],
    shells: [&Shell<Point3, Curve, Surface>; 2],
    tol: f64,
) {
    let [store, other_store] = stores;
    let [shell, other] = shells;
    let on_tol = tol.max(TOLERANCE * 10.0);
    // The surfaces of `other`, each recognized at most once: that takes a fit through dozens of
    // points, and every face here asks about the same few.
    let mut analytic = vec![None; other.len()];
    for (face_index, face) in shell.face_iter().enumerate() {
        let is_plane = matches!(face.surface(), Surface::Plane(_));
        let flat = PlanarFace2D::from_face(face, tol);
        loop {
            let tips = slit_tips(&store[face_index]);
            let wires = || store[face_index].iter().flat_map(|wire| wire.edge_iter());
            let corners: Vec<Vertex<Point3>> = wires().map(|e| e.front().clone()).collect();
            let held: Vec<EdgeID<Curve>> = wires().map(|e| e.id()).collect();
            let boundary: Vec<Curve> = wires().map(|e| e.curve()).collect();
            // A cut along a seam from one side of this face to the other leaves no loose end:
            // the seam edge joins two corners on the face's boundary and crosses the face. A
            // curved seam between two such corners can also leave the face: around one of its
            // corners, or out of its plane where the seam only dips through it.
            let crosses_face = |edge: &Edge<Point3, Curve>| {
                let curve = edge.curve();
                let (t0, t1) = curve.range_tuple();
                let at = |s: f64| curve.subs(t0 + (t1 - t0) * s);
                let mid = at(0.5);
                !boundary.iter().any(|b| {
                    let (b0, b1) = b.range_tuple();
                    b.search_nearest_parameter(mid, None, 100)
                        .is_some_and(|t| b.subs(t.clamp(b0, b1)).distance(mid) <= on_tol)
                }) && flat.as_ref().is_some_and(|f| {
                    // Exact curves: a seam that lies in the plane is in it to rounding error.
                    let plane_tol = (TOLERANCE * 100.0).min(on_tol);
                    [0.25, 0.5, 0.75]
                        .iter()
                        .all(|&s| f.holds(at(s), plane_tol, on_tol))
                })
            };
            // The other solid's edges as its loops hold them now, split where cuts ended on them.
            let found = other_store
                .iter()
                .enumerate()
                .find_map(|(other_index, loops)| {
                    let other_face = &other[other_index];
                    loops
                        .iter()
                        .flat_map(|wire| wire.edge_iter())
                        .find_map(|edge| {
                            // It starts at a loose end and ends at another, or on the face's boundary.
                            let (front, back) = (edge.front(), edge.back());
                            // Only a flat face against a cylinder or a sphere.
                            let joins = (tips.contains(front) && corners.contains(back))
                                || (tips.contains(back) && corners.contains(front))
                                || (is_plane
                                    && corners.contains(front)
                                    && corners.contains(back)
                                    && matches!(
                                        face_analytic(&mut analytic[other_index], other_face),
                                        Some(
                                            AnalyticSurface::Cylinder { .. }
                                                | AnalyticSurface::Sphere { .. }
                                        )
                                    )
                                    && crosses_face(edge));
                            if !joins || front == back || held.contains(&edge.id()) {
                                return None;
                            }
                            let statuses = seam_status(face, other_face, edge, on_tol)?;
                            Some((edge.clone(), other_face.orientation(), statuses))
                        })
                });
            let Some((edge, other_ori, (status, other_status))) = found else {
                break;
            };
            if store[face_index].add_edge(edge.clone(), status).is_err() {
                break;
            }
            for (other_index, loops) in other_store.iter_mut().enumerate() {
                let face_ori = other[other_index].orientation();
                for wire in loops.iter_mut() {
                    if wire.status != ShapesOpStatus::Unknown {
                        continue;
                    }
                    if let Some(along) = wire.edge_iter().find(|e| e.id() == edge.id()) {
                        let same =
                            (along.orientation() == face_ori) == (edge.orientation() == other_ori);
                        wire.status = if same {
                            other_status
                        } else {
                            other_status.not()
                        };
                    }
                }
            }
        }
    }
}

/// For each of the two faces an intersection curve was found on: whether the curve runs along that
/// face's boundary, all the way along one edge (as where a cut grazes a seam of a curved face) or
/// along edges that meet at a corner. Such a piece is part of edges the face already has: the
/// other face gets a copy of them, and `close_slits_along_seams` puts them in where a cut needs
/// them.
///
/// `leader` holds points refined onto both surfaces, so along a seam they sit on its edge to
/// rounding error; a real crossing that only comes close to a seam stays clear of it by far more.
fn runs_along_an_edge(
    leader: &PolylineCurve<Point3>,
    faces: [&Face<Point3, Curve, Surface>; 2],
) -> [bool; 2] {
    if leader.len() < 2 || leader.front().near(&leader.back()) {
        return [false; 2];
    }
    let on_tol = TOLERANCE * 10.0;
    let distance = |curve: &Curve, p: Point3| {
        let (t0, t1) = curve.range_tuple();
        curve
            .search_nearest_parameter(p, None, 100)
            .map_or(f64::INFINITY, |t| curve.subs(t.clamp(t0, t1)).distance(p))
    };
    faces.map(|face| {
        let curves: Vec<Curve> = face
            .boundaries()
            .iter()
            .flatten()
            .map(|e| e.curve())
            .collect();
        if curves
            .iter()
            .any(|curve| leader.iter().all(|&p| distance(curve, p) <= on_tol))
        {
            return true;
        }
        // Across a corner of the face: every point, and the middle of every step, is on its edges.
        // Straight edges have no chord sagitta, so only curved edges get the step-length slack.
        let near_edges = |p: Point3, tol: f64| curves.iter().any(|curve| distance(curve, p) <= tol);
        leader.iter().all(|&p| near_edges(p, on_tol))
            && leader.windows(2).all(|step| {
                let (p, q) = (step[0], step[1]);
                let mid = p + (q - p) * 0.5;
                let curved_tol = on_tol.max(p.distance(q) * 0.05);
                curves.iter().any(|curve| {
                    let tol = if matches!(curve, Curve::Line(_)) {
                        on_tol
                    } else {
                        curved_tol
                    };
                    distance(curve, mid) <= tol
                })
            })
    })
}

/// The loose ends of the cuts in one face's loops: where a wire runs out along an edge and turns
/// straight back along it.
fn slit_tips(loops: &Loops<Point3, Curve>) -> Vec<Vertex<Point3>> {
    let mut tips = Vec::new();
    for wire in loops.iter() {
        let edges: Vec<_> = wire.edge_iter().collect();
        let n = edges.len();
        for i in 0..n {
            let (a, b) = (edges[i], edges[(i + 1) % n]);
            if n >= 2 && a.id() == b.id() && a.orientation() != b.orientation() {
                tips.push(a.back().clone());
            }
        }
    }
    tips
}

/// The statuses an intersection curve running along `edge` would give `face` and `other_face`,
/// or `None` if `edge` does not lie on `face`'s surface.
fn seam_status(
    face: &Face<Point3, Curve, Surface>,
    other_face: &Face<Point3, Curve, Surface>,
    edge: &Edge<Point3, Curve>,
    on_tol: f64,
) -> Option<(ShapesOpStatus, ShapesOpStatus)> {
    let curve = edge.oriented_curve();
    let (t0, t1) = curve.range_tuple();
    let surface = face.surface();
    let other_surface = other_face.surface();
    let mut normals = None;
    for frac in [0.25, 0.5, 0.75] {
        let t = t0 + (t1 - t0) * frac;
        let pt = curve.subs(t);
        let (u, v) = search_nearest_parameter(&surface, pt, None, 100)?;
        if surface.subs(u, v).distance(pt) > on_tol {
            return None;
        }
        if frac == 0.5 {
            let (ou, ov) = search_nearest_parameter(&other_surface, pt, None, 100)?;
            normals = Some((
                surface.normal(u, v),
                other_surface.normal(ou, ov),
                curve.der(t),
            ));
        }
    }
    let (normal, other_normal, der) = normals?;
    // The same rule as for an intersection curve between the two faces.
    let sign = normal.cross(der).dot(other_normal);
    if !sign.is_finite() || sign.abs() <= 1e-18 {
        return None;
    }
    let status = if sign > 0.0 {
        ShapesOpStatus::Or
    } else {
        ShapesOpStatus::And
    };
    Some(match (face.orientation(), other_face.orientation()) {
        (true, true) => (status, status.not()),
        (true, false) => (status.not(), status.not()),
        (false, true) => (status, status),
        (false, false) => (status.not(), status),
    })
}

#[cfg(test)]
mod tests {
    use glam::DVec3;

    use super::super::analytic::RECOGNIZED;
    use super::*;
    use crate::Brep;

    /// Looking for the seams that close a cut fits a surface to each face of the two solids at
    /// most once. It did so again for every edge of every face, so merging a truss of 21 pieces
    /// spent most of its time there.
    #[test]
    fn seam_search_recognizes_each_face_at_most_once() {
        let block = Brep::box_centered(DVec3::ZERO, DVec3::splat(4.0)).unwrap();
        let rod = Brep::cylinder(DVec3::new(0.0, 0.0, -3.0), 1.0, 6.0).unwrap();
        let drilled = block.difference(&rod, 0.01).unwrap();
        // Two solids with no corner in common, and one against itself, sharing every corner.
        for (what, a, b) in [("block and rod", &block, &rod), ("itself", &drilled, &drilled)] {
            let shells = [&a.solid().boundaries()[0], &b.solid().boundaries()[0]];
            let [mut store, mut other_store] =
                shells.map(|s| s.face_iter().collect::<LoopsStore<Point3, Curve>>());
            let before = RECOGNIZED.with(|n| n.get());
            close_slits_along_seams([&mut store, &mut other_store], shells, 0.01);
            let fits = RECOGNIZED.with(|n| n.get()) - before;
            let faces = shells[0].len() + shells[1].len();
            assert!(fits <= faces, "{what}: {fits} fits for {faces} faces");
        }
    }
}
