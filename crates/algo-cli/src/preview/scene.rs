//! Geometry of an evaluated graph as plain arrays for the preview window's WebGL viewer.
//!
//! Layers are kept between runs ([`SceneCache`]): a layer whose node did not change is not
//! tessellated again, and the page, which keeps what it already drew, is not sent it again
//! ([`encode_binary`]).

use std::collections::{BTreeMap, BTreeSet};
use std::hash::{DefaultHasher, Hash, Hasher};

use algo_core::{Brep, DataTree, Value};
use algo_graph::eval::DEFAULT_BREP_TESSELLATION_TOL;
use serde::ser::SerializeSeq;
use serde::{Serialize, Serializer};
use serde_json::{Value as JsonValue, json};

/// Most triangles sent to the viewer over all layers; beyond this a layer is cut and says so.
pub const MAX_PREVIEW_TRIANGLES: usize = 4_000_000;
/// Most curve segments and points sent to the viewer over all layers.
pub const MAX_PREVIEW_SEGMENTS: usize = 4_000_000;
/// Most vertices (mesh vertices, curve vertices and points) sent to the viewer over all layers.
pub const MAX_PREVIEW_VERTICES: usize = 2_000_000;

/// Grey for faces without a colour, in a layer where other faces have one.
const UNCOLORED_FACE: [u8; 3] = [205, 205, 200];

/// The viewer draws in 32-bit floats. A scene whose f32 rounding is coarser than this (in model
/// units, so about 8.4 m from the origin in millimetres) and than the fraction below of the
/// scene's size is sent relative to its own center; anything nearer is sent exactly as before.
const F32_STEP_ALWAYS_OK: f64 = 1e-3;
const RECENTER_RELATIVE_STEP: f64 = 1e-6;

/// xyz triples. They stay in f64 world coordinates until [`place_scene`] takes the scene's
/// origin off, and go to the viewer as f32.
#[derive(Debug, Default, Clone)]
pub struct Positions(Vec<f64>);

impl Positions {
    fn push(&mut self, p: [f64; 3]) {
        self.0.extend(p);
    }

    /// Number of xyz triples.
    fn count(&self) -> usize {
        self.0.len() / 3
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    fn shift(&mut self, origin: [f64; 3]) {
        for xyz in self.0.as_chunks_mut::<3>().0 {
            for (v, o) in xyz.iter_mut().zip(origin) {
                *v -= o;
            }
        }
    }

    /// The values the viewer gets.
    #[cfg(test)]
    pub fn as_f32(&self) -> Vec<f32> {
        self.0.iter().map(|&v| v as f32).collect()
    }
}

impl Serialize for Positions {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut seq = serializer.serialize_seq(Some(self.0.len()))?;
        for &v in &self.0 {
            seq.serialize_element(&(v as f32))?;
        }
        seq.end()
    }
}

/// How finely solids are tessellated.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Detail {
    /// [`DEFAULT_BREP_TESSELLATION_TOL`], as everywhere else.
    Full,
    /// Coarser, for quick redraws while a slider is dragged: [`DRAFT_RELATIVE_TOL`] of each
    /// solid's size, never finer than `Full`.
    Draft,
}

/// Chord tolerance of a draft tessellation, as a fraction of the solid's diagonal.
pub const DRAFT_RELATIVE_TOL: f64 = 4e-3;

impl Detail {
    pub fn tolerance(self, brep: &Brep) -> f64 {
        match self {
            Detail::Full => DEFAULT_BREP_TESSELLATION_TOL,
            Detail::Draft => {
                (brep.vertex_diagonal() * DRAFT_RELATIVE_TOL).max(DEFAULT_BREP_TESSELLATION_TOL)
            }
        }
    }
}

/// One drawable layer: the geometry of one output endpoint.
#[derive(Debug, Default, Clone, Serialize)]
pub struct Layer {
    /// `"node_id.port"`.
    pub endpoint: String,
    /// Names this layer's geometry as sent (node, detail and the scene's origin): the same key
    /// means the same arrays, so the page can keep what it already has. Empty when unknown.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub key: String,
    /// Some of its geometry was left out to keep the scene within the limits.
    #[serde(skip)]
    pub cut: bool,
    /// `"output"` for a declared output, `"preview"` for one the user turned on in the window.
    pub source: &'static str,
    /// Triangle mesh: xyz per vertex, three indices per triangle.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mesh: Option<MeshData>,
    /// Curve segments: xyz per vertex, two indices per segment.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lines: Option<LineData>,
    /// Letters and arrowheads of drawings: xyz per corner, three indices per triangle, in the
    /// colour of the lines and without the shading of a mesh.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub solids: Option<LineData>,
    /// Points: xyz per point.
    #[serde(skip_serializing_if = "Positions::is_empty")]
    pub points: Positions,
    /// `[min, max]` corners over all geometry in the layer, in world coordinates (the positions
    /// are relative to the scene's origin).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bbox: Option<[[f64; 3]; 2]>,
    /// Problems turning values into drawable geometry (e.g. a solid that would not tessellate).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
}

#[derive(Debug, Default, Clone, Serialize)]
pub struct MeshData {
    pub positions: Positions,
    pub indices: Vec<u32>,
    /// RGB per triangle, when any triangle in the layer has a colour.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub colors: Option<Vec<u8>>,
}

#[derive(Debug, Default, Clone, Serialize)]
pub struct LineData {
    pub positions: Positions,
    pub indices: Vec<u32>,
}

/// Running totals, so the limits hold over the whole scene.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Budget {
    pub triangles: usize,
    pub segments: usize,
    pub vertices: usize,
}

impl Budget {
    fn vertices_fit(&self, n: usize) -> bool {
        self.vertices + n <= MAX_PREVIEW_VERTICES
    }
}

impl Layer {
    #[cfg(test)]
    fn is_empty(&self) -> bool {
        self.mesh.is_none() && self.lines.is_none() && self.solids.is_none() && self.points.is_empty()
    }
}

fn grow(bbox: &mut Option<[[f64; 3]; 2]>, p: [f64; 3]) {
    match bbox {
        Some([lo, hi]) => {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        None => *bbox = Some([p, p]),
    }
}

/// Build the layer for one endpoint's tree. Numbers, text and vectors draw nothing.
#[cfg(test)]
pub fn build_layer(endpoint: &str, source: &'static str, tree: &DataTree<Value>, budget: &mut Budget) -> Layer {
    build_layer_at(endpoint, source, tree, budget, Detail::Full)
}

/// [`build_layer`] with solids tessellated at `detail`.
pub fn build_layer_at(
    endpoint: &str,
    source: &'static str,
    tree: &DataTree<Value>,
    budget: &mut Budget,
    detail: Detail,
) -> Layer {
    let mut layer = Layer {
        endpoint: endpoint.to_string(),
        source,
        ..Layer::default()
    };
    let mut mesh = MeshData::default();
    let mut face_colors: Vec<Option<[u8; 3]>> = Vec::new();
    let mut lines = LineData::default();
    let mut solids = LineData::default();
    let mut cut_mesh = false;
    let mut cut_lines = false;
    let mut cut_letters = false;

    for value in tree.iter_items() {
        match value {
            Value::Mesh(_) | Value::Brep(_) | Value::Building(_) => {
                // Once the budget is spent, skip a solid before tessellating it.
                if budget.triangles >= MAX_PREVIEW_TRIANGLES || !budget.vertices_fit(1) {
                    cut_mesh = true;
                    continue;
                }
                let tessellated;
                let m = match value {
                    Value::Mesh(m) => m,
                    Value::Brep(b) => match b.to_mesh(detail.tolerance(b)) {
                        Ok(m) => {
                            tessellated = m;
                            &tessellated
                        }
                        Err(e) => {
                            layer.notes.push(format!("a solid could not be tessellated: {e}"));
                            continue;
                        }
                    },
                    Value::Building(b) => match b.to_mesh() {
                        Ok(m) => {
                            tessellated = m;
                            &tessellated
                        }
                        Err(e) => {
                            layer.notes.push(format!("a building could not be shown: {e}"));
                            continue;
                        }
                    },
                    _ => unreachable!(),
                };
                if budget.triangles + m.faces().len() > MAX_PREVIEW_TRIANGLES
                    || !budget.vertices_fit(m.vertices().len())
                {
                    cut_mesh = true;
                    continue;
                }
                budget.triangles += m.faces().len();
                budget.vertices += m.vertices().len();
                let base = mesh.positions.count() as u32;
                for v in m.vertices() {
                    mesh.positions.push([v.x, v.y, v.z]);
                    grow(&mut layer.bbox, [v.x, v.y, v.z]);
                }
                for f in m.faces() {
                    mesh.indices.extend(f.iter().map(|i| base + i));
                }
                match m.face_colors() {
                    Some(colors) => face_colors.extend(colors.iter().copied().map(Some)),
                    None => face_colors.extend(std::iter::repeat_n(None, m.faces().len())),
                }
            }
            Value::Curve(c) => {
                let pts = c.points();
                let seg_count = if c.is_closed() { pts.len() } else { pts.len() - 1 };
                if budget.segments + seg_count > MAX_PREVIEW_SEGMENTS || !budget.vertices_fit(pts.len()) {
                    cut_lines = true;
                    continue;
                }
                budget.segments += seg_count;
                budget.vertices += pts.len();
                let base = lines.positions.count() as u32;
                for p in pts {
                    lines.positions.push([p.x, p.y, p.z]);
                    grow(&mut layer.bbox, [p.x, p.y, p.z]);
                }
                let n = pts.len() as u32;
                for i in 0..seg_count as u32 {
                    lines.indices.extend([base + i, base + (i + 1) % n]);
                }
            }
            // A drawing lies on the ground plane, as its DXF would.
            Value::Drawing(d) => {
                let shown = d.display();
                for (corners, triangles) in &shown.solids {
                    if budget.triangles + triangles.len() > MAX_PREVIEW_TRIANGLES || !budget.vertices_fit(corners.len()) {
                        cut_letters = true;
                        break;
                    }
                    budget.triangles += triangles.len();
                    budget.vertices += corners.len();
                    let base = solids.positions.count() as u32;
                    for p in corners {
                        solids.positions.push([p.x, p.y, 0.0]);
                        grow(&mut layer.bbox, [p.x, p.y, 0.0]);
                    }
                    solids.indices.extend(triangles.iter().flatten().map(|i| base + i));
                }
                for (pts, closed) in shown.lines {
                    let seg_count = if closed { pts.len() } else { pts.len() - 1 };
                    if budget.segments + seg_count > MAX_PREVIEW_SEGMENTS || !budget.vertices_fit(pts.len()) {
                        cut_lines = true;
                        break;
                    }
                    budget.segments += seg_count;
                    budget.vertices += pts.len();
                    let base = lines.positions.count() as u32;
                    for p in &pts {
                        lines.positions.push([p.x, p.y, 0.0]);
                        grow(&mut layer.bbox, [p.x, p.y, 0.0]);
                    }
                    let n = pts.len() as u32;
                    for i in 0..seg_count as u32 {
                        lines.indices.extend([base + i, base + (i + 1) % n]);
                    }
                }
            }
            // A plane shows as its origin: how big to draw the rest depends on the model.
            Value::Point(_) | Value::Plane(_) => {
                let p = match value {
                    Value::Plane(plane) => plane.origin(),
                    other => other.as_point().unwrap_or_default(),
                };
                if budget.segments >= MAX_PREVIEW_SEGMENTS || !budget.vertices_fit(1) {
                    cut_lines = true;
                    continue;
                }
                budget.segments += 1;
                budget.vertices += 1;
                layer.points.push([p.x, p.y, p.z]);
                grow(&mut layer.bbox, [p.x, p.y, p.z]);
            }
            _ => {}
        }
    }

    if !mesh.indices.is_empty() {
        if face_colors.iter().any(Option::is_some) {
            mesh.colors = Some(face_colors.iter().flat_map(|c| c.unwrap_or(UNCOLORED_FACE)).collect());
        }
        layer.mesh = Some(mesh);
    }
    if !lines.indices.is_empty() {
        layer.lines = Some(lines);
    }
    if !solids.indices.is_empty() {
        layer.solids = Some(solids);
    }
    layer.cut = cut_mesh || cut_lines || cut_letters;
    if cut_mesh {
        layer.notes.push(format!(
            "some meshes were left out: the preview shows at most {MAX_PREVIEW_TRIANGLES} triangles and {MAX_PREVIEW_VERTICES} vertices in all"
        ));
    }
    if cut_lines {
        layer.notes.push(format!(
            "some curves or points were left out: the preview shows at most {MAX_PREVIEW_SEGMENTS} segments and points and {MAX_PREVIEW_VERTICES} vertices in all"
        ));
    }
    if cut_letters {
        layer.notes.push(format!(
            "some texts were left out: the preview shows at most {MAX_PREVIEW_TRIANGLES} triangles and {MAX_PREVIEW_VERTICES} vertices in all"
        ));
    }
    layer
}

/// Pick the point the viewer's coordinates start from and make every layer's positions relative
/// to it, so f32 keeps the detail of a model far from the origin (survey coordinates, say).
/// The origin is zero unless f32 rounding at the scene's position would be visible.
pub fn place_scene(layers: &mut [Layer]) -> [f64; 3] {
    let mut bbox = None;
    for [lo, hi] in layers.iter().filter_map(|l| l.bbox) {
        grow(&mut bbox, lo);
        grow(&mut bbox, hi);
    }
    let Some([lo, hi]) = bbox else {
        return [0.0; 3];
    };
    let reach = (0..3).map(|k| lo[k].abs().max(hi[k].abs())).fold(0.0, f64::max);
    let size = (0..3).map(|k| hi[k] - lo[k]).fold(0.0, f64::max);
    let step = reach * f64::from(f32::EPSILON);
    if step <= F32_STEP_ALWAYS_OK || step <= size * RECENTER_RELATIVE_STEP {
        return [0.0; 3];
    }
    // Rounded to whole units so the origin reads cleanly; the leftover is far below f32's reach.
    let origin = [0, 1, 2].map(|k| ((lo[k] + hi[k]) * 0.5).round());
    for layer in layers.iter_mut() {
        if let Some(m) = &mut layer.mesh {
            m.positions.shift(origin);
        }
        for l in [&mut layer.lines, &mut layer.solids].into_iter().flatten() {
            l.positions.shift(origin);
        }
        layer.points.shift(origin);
    }
    origin
}

/// Layers built in the last run, by what they were built from, so a layer whose node did not
/// change is copied instead of built again (a solid is not tessellated again).
#[derive(Debug, Default)]
pub struct SceneCache {
    layers: BTreeMap<u64, CachedLayer>,
}

#[derive(Debug)]
struct CachedLayer {
    /// In world coordinates, before [`place_scene`].
    layer: Layer,
    /// The budget spent before it, and what it took.
    start: Budget,
    used: Budget,
}

impl CachedLayer {
    /// Would building the layer again, after `start` of the budget is spent, give this layer?
    /// One that lost nothing to the limits does while all of it still fits; one that was cut
    /// only from the same start.
    fn fits_after(&self, start: &Budget) -> bool {
        if self.layer.cut {
            return self.start == *start;
        }
        start.triangles + self.used.triangles <= MAX_PREVIEW_TRIANGLES
            && start.segments + self.used.segments <= MAX_PREVIEW_SEGMENTS
            && start.vertices + self.used.vertices <= MAX_PREVIEW_VERTICES
    }
}

/// What a layer is built from: the endpoint, the signature of its node's inputs (equal
/// signatures, equal values) and the detail.
fn build_key(endpoint: &str, source: &str, signature: u64, detail: Detail) -> u64 {
    let mut h = DefaultHasher::new();
    (endpoint, source, signature, detail).hash(&mut h);
    h.finish()
}

/// Builds a run's layers, taking unchanged ones from the cache.
pub struct SceneBuilder<'a> {
    old: BTreeMap<u64, CachedLayer>,
    cache: &'a mut SceneCache,
    pub detail: Detail,
    pub budget: Budget,
    pub layers: Vec<Layer>,
    build_keys: Vec<Option<u64>>,
    /// Layers copied from the cache in this run.
    pub reused: usize,
}

impl<'a> SceneBuilder<'a> {
    pub fn new(cache: &'a mut SceneCache, detail: Detail) -> Self {
        Self {
            old: std::mem::take(&mut cache.layers),
            cache,
            detail,
            budget: Budget::default(),
            layers: Vec::new(),
            build_keys: Vec::new(),
            reused: 0,
        }
    }

    /// Add the layer of one endpoint. `signature` is its node's (see `EvalCache::signature`);
    /// without one the layer is built and not kept.
    pub fn add(
        &mut self,
        endpoint: &str,
        source: &'static str,
        tree: &DataTree<Value>,
        signature: Option<u64>,
    ) {
        let key = signature.map(|s| build_key(endpoint, source, s, self.detail));
        // While dragging, a layer whose node did not change keeps its full detail.
        let full = match self.detail {
            Detail::Draft => signature.map(|s| build_key(endpoint, source, s, Detail::Full)),
            Detail::Full => None,
        };
        let budget = self.budget;
        let hit = [full, key]
            .into_iter()
            .flatten()
            .find(|k| self.old.get(k).is_some_and(|c| c.fits_after(&budget)));
        if let Some(k) = hit {
            let hit = self.old.remove(&k).expect("found above");
            self.budget.triangles += hit.used.triangles;
            self.budget.segments += hit.used.segments;
            self.budget.vertices += hit.used.vertices;
            self.layers.push(hit.layer.clone());
            self.cache.layers.insert(
                k,
                CachedLayer {
                    start: budget,
                    ..hit
                },
            );
            self.build_keys.push(Some(k));
            self.reused += 1;
            return;
        }
        let start = self.budget;
        let layer = build_layer_at(endpoint, source, tree, &mut self.budget, self.detail);
        if let Some(k) = key {
            let used = Budget {
                triangles: self.budget.triangles - start.triangles,
                segments: self.budget.segments - start.segments,
                vertices: self.budget.vertices - start.vertices,
            };
            self.cache.layers.insert(
                k,
                CachedLayer {
                    layer: layer.clone(),
                    start,
                    used,
                },
            );
        }
        self.layers.push(layer);
        self.build_keys.push(key);
    }

    /// Place the scene (see [`place_scene`]) and name each layer's arrays with its key. Layers
    /// not used in this run leave the cache.
    pub fn finish(mut self) -> (Vec<Layer>, [f64; 3], Budget, usize) {
        let origin = place_scene(&mut self.layers);
        for (layer, key) in self.layers.iter_mut().zip(&self.build_keys) {
            if let Some(k) = key {
                let mut h = DefaultHasher::new();
                (k, origin.map(f64::to_bits)).hash(&mut h);
                layer.key = format!("{:016x}", h.finish());
            }
        }
        (self.layers, origin, self.budget, self.reused)
    }
}

/// The points of one `form_find` node that the window shows for pulling, or why it can't be pulled.
#[derive(Debug)]
pub struct Particles {
    pub node: String,
    /// Where the model has each point, and where it is now.
    pub points: Result<[Vec<[f64; 3]>; 2], String>,
}

/// Start of a binary scene: these 4 bytes, the length of the JSON part as a little-endian u32,
/// the JSON, zero bytes up to a multiple of 4, then the arrays.
pub const BINARY_MAGIC: &[u8; 4] = b"LCS1";

/// The answer to `/api/eval` with `"format": "binary"`: `meta` (the JSON answer without its
/// layers) with `layers` added, where each array is `{ "at": byte offset into the arrays, "len":
/// number of values }`: positions as little-endian f32 xyz, indices as u32, colours as u8 RGB per
/// triangle. A layer whose key is in `have` (the page already holds it) is sent as
/// `"reuse": true` with its counts and no arrays.
///
/// `particles` come as `{ "node", "start", "points" }` with little-endian f64 xyz in world
/// coordinates, as the graph names a pulled point by where it starts, or as `{ "node", "problem" }`.
pub fn encode_binary(mut meta: JsonValue, layers: &[Layer], have: &BTreeSet<String>, particles: &[Particles]) -> Vec<u8> {
    let mut bin: Vec<u8> = Vec::new();
    let put_f32 = |bin: &mut Vec<u8>, p: &Positions| {
        let at = bin.len();
        bin.reserve(p.0.len() * 4);
        for &v in &p.0 {
            bin.extend_from_slice(&(v as f32).to_le_bytes());
        }
        json!({ "at": at, "len": p.0.len() })
    };
    let put_u32 = |bin: &mut Vec<u8>, v: &[u32]| {
        let at = bin.len();
        bin.reserve(v.len() * 4);
        for &i in v {
            bin.extend_from_slice(&i.to_le_bytes());
        }
        json!({ "at": at, "len": v.len() })
    };
    let put_u8 = |bin: &mut Vec<u8>, v: &[u8]| {
        let at = bin.len();
        bin.extend_from_slice(v);
        // Keep later arrays 4-byte aligned for Float32Array / Uint32Array views.
        bin.resize(bin.len().next_multiple_of(4), 0);
        json!({ "at": at, "len": v.len() })
    };
    let mut out_layers = Vec::with_capacity(layers.len());
    for layer in layers {
        let reuse = !layer.key.is_empty() && have.contains(&layer.key);
        let mut l = json!({ "endpoint": layer.endpoint, "source": layer.source });
        if !layer.key.is_empty() {
            l["key"] = json!(layer.key);
        }
        if reuse {
            l["reuse"] = json!(true);
        }
        if let Some(m) = &layer.mesh {
            let mut o = json!({ "triangles": m.indices.len() / 3, "vertices": m.positions.count(), "colored": m.colors.is_some() });
            if !reuse {
                o["positions"] = put_f32(&mut bin, &m.positions);
                o["indices"] = put_u32(&mut bin, &m.indices);
                if let Some(c) = &m.colors {
                    o["colors"] = put_u8(&mut bin, c);
                }
            }
            l["mesh"] = o;
        }
        if let Some(lines) = &layer.lines {
            let mut o =
                json!({ "segments": lines.indices.len() / 2, "vertices": lines.positions.count() });
            if !reuse {
                o["positions"] = put_f32(&mut bin, &lines.positions);
                o["indices"] = put_u32(&mut bin, &lines.indices);
            }
            l["lines"] = o;
        }
        if let Some(solids) = &layer.solids {
            let mut o = json!({ "triangles": solids.indices.len() / 3, "vertices": solids.positions.count() });
            if !reuse {
                o["positions"] = put_f32(&mut bin, &solids.positions);
                o["indices"] = put_u32(&mut bin, &solids.indices);
            }
            l["solids"] = o;
        }
        if !layer.points.is_empty() {
            let mut o = json!({ "count": layer.points.count() });
            if !reuse {
                o["positions"] = put_f32(&mut bin, &layer.points);
            }
            l["points"] = o;
        }
        if let Some(b) = layer.bbox {
            l["bbox"] = json!(b);
        }
        if !layer.notes.is_empty() {
            l["notes"] = json!(layer.notes);
        }
        out_layers.push(l);
    }
    meta["layers"] = JsonValue::Array(out_layers);
    let mut put_f64 = |points: &[[f64; 3]]| {
        let at = bin.len();
        bin.extend(points.iter().flatten().flat_map(|v| v.to_le_bytes()));
        json!({ "at": at, "len": points.len() * 3 })
    };
    if !particles.is_empty() {
        meta["particles"] = particles
            .iter()
            .map(|p| match &p.points {
                Ok([start, now]) => json!({ "node": p.node, "start": put_f64(start), "points": put_f64(now) }),
                Err(problem) => json!({ "node": p.node, "problem": problem }),
            })
            .collect();
    }
    let text = serde_json::to_vec(&meta).unwrap_or_default();
    let mut out = Vec::with_capacity(8 + text.len() + 3 + bin.len());
    out.extend_from_slice(BINARY_MAGIC);
    out.extend_from_slice(&(text.len() as u32).to_le_bytes());
    out.extend_from_slice(&text);
    out.resize(out.len().next_multiple_of(4), b' ');
    out.extend_from_slice(&bin);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use algo_core::{Mesh, Polyline};
    use glam::DVec3;

    #[test]
    fn builds_mesh_curve_and_point_layers() {
        let mut mesh = Mesh::box_centered(DVec3::ZERO, DVec3::new(2.0, 2.0, 2.0)).unwrap();
        let faces = mesh.faces().len();
        let colored = mesh.clone().with_face_colors(vec![[255, 0, 0]; faces]).unwrap();
        let tree = DataTree::from_list(vec![
            Value::Mesh(mesh.clone()),
            Value::Mesh(colored),
            Value::Curve(Polyline::new(vec![DVec3::ZERO, DVec3::X, DVec3::Y], true).unwrap()),
            Value::Point(DVec3::new(0.0, 0.0, 5.0)),
            Value::Number(3.0),
        ]);
        let mut budget = Budget::default();
        let layer = build_layer("a.mesh", "output", &tree, &mut budget);
        let m = layer.mesh.as_ref().unwrap();
        assert_eq!(m.indices.len(), faces * 6);
        assert_eq!(m.positions.count(), mesh.vertices().len() * 2);
        assert!(m.indices.iter().all(|&i| (i as usize) < m.positions.count()));
        let colors = m.colors.as_ref().unwrap();
        assert_eq!(colors.len(), faces * 6);
        assert_eq!(&colors[..3], &UNCOLORED_FACE);
        assert_eq!(&colors[colors.len() - 3..], &[255, 0, 0]);
        let l = layer.lines.as_ref().unwrap();
        assert_eq!(l.indices, vec![0, 1, 1, 2, 2, 0], "closed curve gets its closing segment");
        assert_eq!(layer.points.as_f32(), vec![0.0, 0.0, 5.0]);
        let [lo, hi] = layer.bbox.unwrap();
        assert_eq!(lo, [-1.0, -1.0, -1.0]);
        assert_eq!(hi, [1.0, 1.0, 5.0]);
        assert_eq!(budget.triangles, faces * 2);
        assert_eq!(budget.vertices, mesh.vertices().len() * 2 + 3 + 1);

        mesh = Mesh::empty();
        let empty = build_layer("b.x", "preview", &DataTree::singleton(Value::Mesh(mesh)), &mut budget);
        assert!(empty.is_empty());
        let numbers = build_layer("c.values", "output", &DataTree::singleton(Value::Number(1.0)), &mut budget);
        assert!(numbers.is_empty());
    }

    /// Layers for a 10 x 10 x 3 box with a curve along one edge and a point on top, at `center`.
    fn box_scene(center: DVec3) -> (Mesh, Vec<Layer>) {
        let mesh = Mesh::box_centered(center, DVec3::new(10.0, 10.0, 3.0)).unwrap();
        let edge = Polyline::new(vec![center - DVec3::new(5.0, 5.0, 1.5), center + DVec3::new(5.0, -5.0, -1.5)], false).unwrap();
        let mut budget = Budget::default();
        let layers = vec![
            build_layer("a.mesh", "output", &DataTree::singleton(Value::Mesh(mesh.clone())), &mut budget),
            build_layer("b.curve", "preview", &DataTree::singleton(Value::Curve(edge)), &mut budget),
            build_layer("c.point", "preview", &DataTree::singleton(Value::Point(center + DVec3::Z * 1.5)), &mut budget),
        ];
        (mesh, layers)
    }

    #[test]
    fn far_scene_keeps_its_detail_in_f32() {
        // At 5e8 f32 holds steps of 32 units, so a 10 x 10 x 3 box sent in world coordinates
        // collapses onto one x and one y value.
        let center = DVec3::new(5e8, 3e8, 1.5);
        let (mesh, mut layers) = box_scene(center);
        let world_x: std::collections::BTreeSet<u32> =
            mesh.vertices().iter().map(|v| (v.x as f32).to_bits()).collect();
        assert_eq!(world_x.len(), 1, "f32 world coordinates collapse");

        let origin = place_scene(&mut layers);
        assert_eq!(origin, [5e8, 3e8, 2.0]);
        let positions = layers[0].mesh.as_ref().unwrap().positions.as_f32();
        for (v, p) in mesh.vertices().iter().zip(positions.as_chunks::<3>().0) {
            let back = DVec3::new(f64::from(p[0]) + origin[0], f64::from(p[1]) + origin[1], f64::from(p[2]) + origin[2]);
            assert!(back.distance(*v) < 1e-6, "{v} came back as {back}");
        }
        assert_eq!(layers[1].lines.as_ref().unwrap().positions.as_f32(), vec![-5.0, -5.0, -2.0, 5.0, -5.0, -2.0]);
        assert_eq!(layers[2].points.as_f32(), vec![0.0, 0.0, 1.0]);
        // The bounding box stays in world coordinates, for the viewer to place the grid and camera.
        assert_eq!(layers[0].bbox, Some([[5e8 - 5.0, 3e8 - 5.0, 0.0], [5e8 + 5.0, 3e8 + 5.0, 3.0]]));
        let json = serde_json::to_value(&layers[2]).unwrap();
        assert_eq!(json["points"], serde_json::json!([0.0, 0.0, 1.0]));
    }

    #[test]
    fn near_scene_is_sent_as_before() {
        for center in [DVec3::new(0.0, 0.0, 1.5), DVec3::new(8000.0, -3000.0, 0.0), DVec3::new(1e6, 0.0, 0.0)] {
            let (mesh, mut layers) = box_scene(center);
            if center.x < 1e4 {
                assert_eq!(place_scene(&mut layers), [0.0; 3], "{center}");
                let expected: Vec<f32> = mesh.vertices().iter().flat_map(|v| [v.x as f32, v.y as f32, v.z as f32]).collect();
                assert_eq!(layers[0].mesh.as_ref().unwrap().positions.as_f32(), expected);
            } else {
                // A 10 mm part 1 km out is moved: f32 steps there (0.06) are 1/170 of its size.
                assert_eq!(place_scene(&mut layers), [1e6, 0.0, 0.0]);
            }
        }
        // Nothing to draw: nothing to move.
        assert_eq!(place_scene(&mut []), [0.0; 3]);
    }

    #[test]
    fn budget_cuts_layers() {
        let mesh = Mesh::box_centered(DVec3::ZERO, DVec3::ONE).unwrap();
        let mut budget = Budget {
            triangles: MAX_PREVIEW_TRIANGLES - 1,
            ..Budget::default()
        };
        let layer = build_layer("a.mesh", "output", &DataTree::singleton(Value::Mesh(mesh.clone())), &mut budget);
        assert!(layer.mesh.is_none());
        assert_eq!(layer.notes.len(), 1);

        // Vertices count too: a dense curve or a point cloud is cut once they run out.
        let mut budget = Budget {
            vertices: MAX_PREVIEW_VERTICES - 2,
            ..Budget::default()
        };
        let tree = DataTree::from_list(vec![
            Value::Curve(Polyline::new(vec![DVec3::ZERO, DVec3::X, DVec3::Y], false).unwrap()),
            Value::Point(DVec3::Z),
            Value::Point(DVec3::Z),
            Value::Point(DVec3::Z),
            Value::Mesh(mesh),
        ]);
        let layer = build_layer("b.x", "output", &tree, &mut budget);
        assert!(layer.lines.is_none());
        assert_eq!(layer.points.count(), 2, "two of the three points fit");
        assert!(layer.mesh.is_none());
        assert_eq!(budget.vertices, MAX_PREVIEW_VERTICES);
        assert_eq!(layer.notes.len(), 2);
    }

    #[test]
    fn scene_builder_keeps_unchanged_layers_and_forgets_unused_ones() {
        let mesh = |size: f64| {
            DataTree::singleton(Value::Mesh(
                Mesh::box_centered(DVec3::ZERO, DVec3::splat(size)).unwrap(),
            ))
        };
        let mut cache = SceneCache::default();
        let run = |cache: &mut SceneCache, layers: &[(&str, f64, u64)]| {
            let mut scene = SceneBuilder::new(cache, Detail::Full);
            for (ep, size, sig) in layers {
                scene.add(ep, "output", &mesh(*size), Some(*sig));
            }
            scene.finish()
        };
        let (first, _, _, reused) = run(&mut cache, &[("a.mesh", 1.0, 1), ("b.mesh", 2.0, 2)]);
        assert_eq!(reused, 0);
        assert!(first.iter().all(|l| !l.key.is_empty()));

        // "a" changed and now has more to draw before "b": "b" is still kept, as it still fits.
        let (second, _, budget, reused) =
            run(&mut cache, &[("a.mesh", 3.0, 3), ("b.mesh", 2.0, 2)]);
        assert_eq!(reused, 1);
        assert_eq!(second[1].key, first[1].key);
        assert_ne!(second[0].key, first[0].key);
        assert_eq!(
            budget.triangles, 24,
            "a kept layer still counts toward the limits"
        );

        // Layers that were not in the last run are gone: "a" at size 1 is built again.
        let (_, _, _, reused) = run(&mut cache, &[("a.mesh", 1.0, 1)]);
        assert_eq!(reused, 0);
        // Without a signature a layer is built every time.
        let mut scene = SceneBuilder::new(&mut cache, Detail::Full);
        scene.add("c.mesh", "output", &mesh(1.0), None);
        let (layers, ..) = scene.finish();
        assert!(layers[0].key.is_empty());
    }

    #[test]
    fn draft_tolerance_grows_with_the_solid_and_is_never_finer_than_full() {
        let small = Brep::box_centered(DVec3::ZERO, DVec3::splat(0.5)).unwrap();
        let big = Brep::box_centered(DVec3::ZERO, DVec3::splat(500.0)).unwrap();
        assert_eq!(Detail::Full.tolerance(&big), DEFAULT_BREP_TESSELLATION_TOL);
        assert_eq!(
            Detail::Draft.tolerance(&small),
            DEFAULT_BREP_TESSELLATION_TOL
        );
        let t = Detail::Draft.tolerance(&big);
        assert!(
            (t - 500.0 * 3f64.sqrt() * DRAFT_RELATIVE_TOL).abs() < 1e-9,
            "{t}"
        );
    }

    #[test]
    fn a_plane_shows_as_its_origin() {
        let plane = algo_core::Plane::new(DVec3::new(1.0, 2.0, 3.0), DVec3::X, None).unwrap();
        let mut budget = Budget::default();
        let layer = build_layer("p.plane", "preview", &DataTree::singleton(Value::Plane(plane)), &mut budget);
        assert_eq!(layer.points.count(), 1);
        assert_eq!(layer.bbox, Some([[1.0, 2.0, 3.0]; 2]));
    }
}
