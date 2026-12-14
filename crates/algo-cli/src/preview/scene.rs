//! Geometry of an evaluated graph as plain arrays for the preview window's WebGL viewer.

use algo_core::{DataTree, Value};
use algo_graph::eval::DEFAULT_BREP_TESSELLATION_TOL;
use serde::Serialize;

/// Most triangles sent to the viewer over all layers; beyond this a layer is cut and says so.
pub const MAX_PREVIEW_TRIANGLES: usize = 4_000_000;
/// Most curve segments and points sent to the viewer over all layers.
pub const MAX_PREVIEW_SEGMENTS: usize = 4_000_000;
/// Most vertices (mesh vertices, curve vertices and points) sent to the viewer over all layers.
pub const MAX_PREVIEW_VERTICES: usize = 2_000_000;

/// Grey for faces without a colour, in a layer where other faces have one.
const UNCOLORED_FACE: [u8; 3] = [205, 205, 200];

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
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub points: Vec<f32>,
    /// `[min, max]` corners over all geometry in the layer.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bbox: Option<[[f64; 3]; 2]>,
    /// Problems turning values into drawable geometry (e.g. a solid that would not tessellate).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
}

#[derive(Debug, Default, Serialize)]
pub struct MeshData {
    pub positions: Vec<f32>,
    pub indices: Vec<u32>,
    /// RGB per triangle, when any triangle in the layer has a colour.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub colors: Option<Vec<u8>>,
}

#[derive(Debug, Default, Serialize)]
pub struct LineData {
    pub positions: Vec<f32>,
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
                let base = (mesh.positions.len() / 3) as u32;
                for v in m.vertices() {
                    mesh.positions.extend([v.x as f32, v.y as f32, v.z as f32]);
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
                let base = (lines.positions.len() / 3) as u32;
                for p in pts {
                    lines.positions.extend([p.x as f32, p.y as f32, p.z as f32]);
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
                layer.points.extend([p.x as f32, p.y as f32, p.z as f32]);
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
        assert_eq!(m.positions.len(), mesh.vertices().len() * 6);
        assert!(m.indices.iter().all(|&i| (i as usize) < m.positions.len() / 3));
        let colors = m.colors.as_ref().unwrap();
        assert_eq!(colors.len(), faces * 6);
        assert_eq!(&colors[..3], &UNCOLORED_FACE);
        assert_eq!(&colors[colors.len() - 3..], &[255, 0, 0]);
        let l = layer.lines.as_ref().unwrap();
        assert_eq!(l.indices, vec![0, 1, 1, 2, 2, 0], "closed curve gets its closing segment");
        assert_eq!(layer.points, vec![0.0, 0.0, 5.0]);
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
        assert_eq!(layer.points.len(), 6, "two of the three points fit");
        assert!(layer.mesh.is_none());
        assert_eq!(budget.vertices, MAX_PREVIEW_VERTICES);
        assert_eq!(layer.notes.len(), 2);
    }
}
