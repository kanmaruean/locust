//! Geometry of an evaluated graph as plain arrays for the preview window's WebGL viewer.

use algo_core::{DataTree, Value};
use algo_graph::eval::DEFAULT_BREP_TESSELLATION_TOL;
use serde::ser::SerializeSeq;
use serde::{Serialize, Serializer};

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
#[derive(Debug, Default)]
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

/// One drawable layer: the geometry of one output endpoint.
#[derive(Debug, Default, Serialize)]
pub struct Layer {
    /// `"node_id.port"`.
    pub endpoint: String,
    /// `"output"` for a declared output, `"preview"` for one the user turned on in the window.
    pub source: &'static str,
    /// Triangle mesh: xyz per vertex, three indices per triangle.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mesh: Option<MeshData>,
    /// Curve segments: xyz per vertex, two indices per segment.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lines: Option<LineData>,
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

#[derive(Debug, Default, Serialize)]
pub struct MeshData {
    pub positions: Positions,
    pub indices: Vec<u32>,
    /// RGB per triangle, when any triangle in the layer has a colour.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub colors: Option<Vec<u8>>,
}

#[derive(Debug, Default, Serialize)]
pub struct LineData {
    pub positions: Positions,
    pub indices: Vec<u32>,
}

/// Running totals, so the limits hold over the whole scene.
#[derive(Debug, Default)]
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
        self.mesh.is_none() && self.lines.is_none() && self.points.is_empty()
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
pub fn build_layer(endpoint: &str, source: &'static str, tree: &DataTree<Value>, budget: &mut Budget) -> Layer {
    let mut layer = Layer {
        endpoint: endpoint.to_string(),
        source,
        ..Layer::default()
    };
    let mut mesh = MeshData::default();
    let mut face_colors: Vec<Option<[u8; 3]>> = Vec::new();
    let mut lines = LineData::default();
    let mut cut_mesh = false;
    let mut cut_lines = false;

    for value in tree.iter_items() {
        match value {
            Value::Mesh(_) | Value::Brep(_) => {
                // Once the budget is spent, skip a solid before tessellating it.
                if budget.triangles >= MAX_PREVIEW_TRIANGLES || !budget.vertices_fit(1) {
                    cut_mesh = true;
                    continue;
                }
                let tessellated;
                let m = match value {
                    Value::Mesh(m) => m,
                    Value::Brep(b) => match b.to_mesh(DEFAULT_BREP_TESSELLATION_TOL) {
                        Ok(m) => {
                            tessellated = m;
                            &tessellated
                        }
                        Err(e) => {
                            layer.notes.push(format!("a solid could not be tessellated: {e}"));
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
            Value::Point(p) => {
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
        if let Some(l) = &mut layer.lines {
            l.positions.shift(origin);
        }
        layer.points.shift(origin);
    }
    origin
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
}
