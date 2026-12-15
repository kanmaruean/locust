//! Lattice operators: fill a closed shape (a mesh or a B-Rep) with unit-cell or Voronoi struts,
//! scatter points in it, thicken struts into a printable part with a skin, and fill it with
//! gyroid-type surface lattices.

use std::collections::BTreeMap;

use algo_core::{
    CellType, CoreError, DataTree, DataPath, Polyline, Solid, StrutLattice, TpmsSpec, TpmsType, TrimMode, Value,
    ValueType, lattice_mesh, populate_solid, tpms_lattice, unit_cell_lattice, voronoi_lattice, zip_longest,
};
use glam::DVec3;
use serde_json::json;

use crate::nodes::require_input;
use crate::registry::{
    NodeMeta, NodeOp, ParamAccess, eval_generator_node, eval_generator_node_multi, eval_item_node, optional_port,
    out_port, port,
};

type Outputs = BTreeMap<String, DataTree<Value>>;

const SHAPE_DESC: &str = "Closed shape to fill: a watertight mesh (e.g. from `box`) or a B-Rep solid";
const TRIM_DESC: &str = "How struts meet the shape: `clip` cuts them at the surface, `inside` keeps only whole struts inside, `none` keeps whole cells covering the shape's bounding box";

/// The solid region of a shape port: a closed mesh as is, a B-Rep tessellated first.
fn solid_of(value: &Value) -> Result<Solid, CoreError> {
    match value {
        Value::Mesh(m) => Solid::from_mesh(m),
        Value::Brep(b) => Solid::from_mesh(&b.to_mesh_auto()?),
        other => Err(CoreError::TypeMismatch {
            expected: "mesh or brep (the shape to fill)".into(),
            actual: other.value_type().to_string(),
        }),
    }
}

fn finite(v: f64, label: &str) -> Result<f64, CoreError> {
    if !v.is_finite() {
        return Err(CoreError::InvalidParameter(format!("{label} must be finite, got {v}")));
    }
    Ok(v)
}

fn count(v: i64, label: &str) -> Result<usize, CoreError> {
    usize::try_from(v).map_err(|_| CoreError::InvalidParameter(format!("{label} must be >= 0, got {v}")))
}

fn strut_outputs(lat: StrutLattice) -> Result<Vec<Vec<Value>>, CoreError> {
    let curves = lat.curves()?.into_iter().map(Value::Curve).collect();
    let nodes = lat.nodes.into_iter().map(Value::Point).collect();
    let surface = lat.surface_nodes.into_iter().map(Value::Point).collect();
    Ok(vec![curves, nodes, surface])
}

fn strut_out_ports() -> Vec<crate::registry::OutputPortSpec> {
    vec![
        out_port("struts", ValueType::Curve, "Strut lines, ready for `lattice_mesh`, `multipipe`, `brep_pipe` or `truss_analysis.elements`"),
        out_port("nodes", ValueType::Point, "Every strut end, once each"),
        out_port("surface_nodes", ValueType::Point, "Strut ends made where `clip` cut struts at the surface, once each (e.g. supports for `truss_analysis`)"),
    ]
}

pub(crate) struct UnitCellLatticeNode;
impl NodeOp for UnitCellLatticeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "unit_cell_lattice".into(),
            category: "lattice".into(),
            description: "Fill a closed shape with a strut lattice of repeating unit cells (cubic, bcc, bccz, fcc, octet, diamond or kelvin), trimmed to the shape. Struts shared by neighbouring cells appear once, and struts that would cross inside a cell are split where they meet, so the network is connected for `truss_analysis`.".into(),
            inputs: vec![
                port("shape", ValueType::Any, ParamAccess::Item, None, SHAPE_DESC),
                port("cell", ValueType::Text, ParamAccess::Item, Some(json!("bcc")), "Unit cell: `cubic`, `bcc` (centre to corners), `bccz` (bcc plus vertical edges), `fcc` (an X on every face), `octet` (fcc plus an inner octahedron, stiff and stretch-dominated), `diamond` (4 struts per node, very open) or `kelvin` (truncated octahedron foam)"),
                port("cell_x", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Cell size along X (> 0)"),
                port("cell_y", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Cell size along Y (> 0)"),
                port("cell_z", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Cell size along Z (> 0)"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "A cell corner sits here; move it to shift the pattern inside the shape"),
                port("trim", ValueType::Text, ParamAccess::Item, Some(json!("clip")), TRIM_DESC),
                port("min_length", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Pieces cut at the surface shorter than this are dropped; 0 means 10% of the smallest cell size"),
            ],
            outputs: strut_out_ports(),
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_generator_node_multi(
            inputs,
            &["shape", "cell", "cell_x", "cell_y", "cell_z", "origin", "trim", "min_length"],
            &["struts", "nodes", "surface_nodes"],
            |row| {
                let solid = solid_of(row[0])?;
                let cell: CellType = row[1].as_text()?.parse()?;
                let size = DVec3::new(row[2].as_number()?, row[3].as_number()?, row[4].as_number()?);
                let origin = row[5].as_point()?;
                let trim: TrimMode = row[6].as_text()?.parse()?;
                let min_length = finite(row[7].as_number()?, "unit_cell_lattice min_length")?;
                strut_outputs(unit_cell_lattice(&solid, cell, size, origin, trim, min_length)?)
            },
        )
    }
}

pub(crate) struct VoronoiLatticeNode;
impl NodeOp for VoronoiLatticeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "voronoi_lattice".into(),
            category: "lattice".into(),
            description: "Fill a closed shape with the edges of the 3D Voronoi cells of seed points (e.g. from `populate_solid`), trimmed to the shape: an irregular, foam-like strut lattice. Denser seeds make smaller cells.".into(),
            inputs: vec![
                port("shape", ValueType::Any, ParamAccess::Item, None, SHAPE_DESC),
                port("points", ValueType::Point, ParamAccess::List, None, "Seed points, one Voronoi cell each; seeds outside the shape's bounding box are ignored"),
                port("trim", ValueType::Text, ParamAccess::Item, Some(json!("clip")), TRIM_DESC),
                port("min_length", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Voronoi corners closer than this are merged (removing very short struts), and pieces cut at the surface shorter than this are dropped; 0 means 5% of the mean seed spacing"),
            ],
            outputs: strut_out_ports(),
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let names = ["shape", "points", "trim", "min_length"];
        let trees: Vec<&DataTree<Value>> = names.iter().map(|n| require_input(inputs, n)).collect::<Result<_, _>>()?;
        let mut outs = [DataTree::new(), DataTree::new(), DataTree::new()];
        for (path, slices) in DataTree::match_branches(&trees) {
            let seeds: Vec<DVec3> = slices[1].iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let rows = zip_longest(&[slices[0], slices[2], slices[3]]);
            let single = rows.len() == 1;
            for (i, row) in rows.iter().enumerate() {
                let solid = solid_of(row[0])?;
                let trim: TrimMode = row[1].as_text()?.parse()?;
                let min_length = finite(row[2].as_number()?, "voronoi_lattice min_length")?;
                let lists = strut_outputs(voronoi_lattice(&solid, &seeds, trim, min_length)?)?;
                let out_path: DataPath = if single { path.clone() } else { path.child(i) };
                for (tree, list) in outs.iter_mut().zip(lists) {
                    tree.insert_branch(out_path.clone(), list);
                }
            }
        }
        let [a, b, c] = outs;
        Ok(BTreeMap::from([("struts".into(), a), ("nodes".into(), b), ("surface_nodes".into(), c)]))
    }
}

pub(crate) struct PopulateSolidNode;
impl NodeOp for PopulateSolidNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "populate_solid".into(),
            category: "lattice".into(),
            description: "Scatter seeded random points inside a closed shape (the same seed gives the same points). With `even`, points keep apart for evenly sized Voronoi cells.".into(),
            inputs: vec![
                port("shape", ValueType::Any, ParamAccess::Item, None, SHAPE_DESC),
                port("count", ValueType::Int, ParamAccess::Item, Some(json!(50)), "Number of points (0..=100000)"),
                port("seed", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Random seed"),
                port("even", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Spread points evenly (best of 10 candidates each) instead of purely at random"),
            ],
            outputs: vec![out_port("points", ValueType::Point, "Points inside the shape")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_generator_node(inputs, &["shape", "count", "seed", "even"], "points", |row| {
            let solid = solid_of(row[0])?;
            let n = count(row[1].as_int()?, "populate_solid count")?;
            let seed = row[2].as_int()? as u64;
            Ok(populate_solid(&solid, n, seed, row[3].as_bool()?)?.into_iter().map(Value::Point).collect())
        })
    }
}

pub(crate) struct LatticeMeshNode;
impl NodeOp for LatticeMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "lattice_mesh".into(),
            category: "lattice".into(),
            description: "Thicken lattice struts into one watertight mesh with smooth joints. With a `shape`, the lattice is cut exactly at the shape's surface, and `skin` > 0 adds a closed outer wall of that thickness joined to the struts: a printable part. Without a shape it works like `multipipe`.".into(),
            inputs: vec![
                port("curves", ValueType::Curve, ParamAccess::List, None, "Strut curves, e.g. `unit_cell_lattice.struts`"),
                port("radius", ValueType::Number, ParamAccess::List, Some(json!(0.06)), "Strut radius (> 0): one value for every curve, or one value per curve in the same order (graded lattices)"),
                optional_port("shape", ValueType::Any, ParamAccess::Item, "Optional closed shape (mesh or B-Rep) to cut the lattice to and to follow with the skin"),
                port("skin", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Thickness of a closed wall inside the shape's surface (>= 0; 0 = no skin, open lattice). Needs `shape`"),
                port("blend", ValueType::Number, ParamAccess::Item, Some(json!(0.04)), "Smooth fillet radius at joints and where struts meet the skin (>= 0)"),
                port("voxel_size", ValueType::Number, ParamAccess::Item, Some(json!(0.03)), "Sampling resolution (> 0); keep it well under the strut radius"),
                port("smooth_iters", ValueType::Int, ParamAccess::Item, Some(json!(2)), "Taubin smoothing passes after extraction (0..=1000)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Watertight lattice mesh")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let has_shape = inputs.contains_key("shape");
        let mut names = vec!["curves", "radius", "skin", "blend", "voxel_size", "smooth_iters"];
        if has_shape {
            names.push("shape");
        }
        let trees: Vec<&DataTree<Value>> = names.iter().map(|n| require_input(inputs, n)).collect::<Result<_, _>>()?;
        let mut out_tree = DataTree::new();
        for (path, slices) in DataTree::match_branches(&trees) {
            let curves: Vec<Polyline> = slices[0].iter().map(|v| v.as_curve().cloned()).collect::<Result<_, _>>()?;
            let radii: Vec<f64> = slices[1].iter().map(Value::as_number).collect::<Result<_, _>>()?;
            let radii = match radii.len() {
                1 => vec![radii[0]; curves.len()],
                n if n == curves.len() => radii,
                n => {
                    return Err(CoreError::InvalidParameter(format!(
                        "lattice_mesh radius has {n} values for {} curves in branch {path}; give one radius for all curves or one per curve",
                        curves.len()
                    )));
                }
            };
            let mut meshes = Vec::new();
            for row in zip_longest(&slices[2..]) {
                let solid = if has_shape { Some(solid_of(row[4])?) } else { None };
                let smooth = count(row[3].as_int()?, "lattice_mesh smooth_iters")?;
                meshes.push(Value::Mesh(lattice_mesh(
                    &curves,
                    &radii,
                    solid.as_ref(),
                    row[0].as_number()?,
                    row[1].as_number()?,
                    row[2].as_number()?,
                    smooth,
                )?));
            }
            out_tree.insert_branch(path, meshes);
        }
        Ok(BTreeMap::from([("mesh".to_string(), out_tree)]))
    }
}

pub(crate) struct TpmsLatticeNode;
impl NodeOp for TpmsLatticeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "tpms_lattice".into(),
            category: "lattice".into(),
            description: "Fill a closed shape with a triply periodic minimal surface lattice (gyroid, schwarz_p, diamond or neovius): smooth, self-supporting walls with no struts or sharp joints, popular for 3D printing and heat exchangers. `sheet` makes walls of `thickness` around the surface; `network` fills one side of it. Cut at the shape's surface, with an optional `skin`; output is one watertight mesh.".into(),
            inputs: vec![
                port("shape", ValueType::Any, ParamAccess::Item, None, SHAPE_DESC),
                port("surface", ValueType::Text, ParamAccess::Item, Some(json!("gyroid")), "Surface type: `gyroid`, `schwarz_p`, `diamond` (Schwarz D) or `neovius`"),
                port("cell_x", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Period along X (> 0)"),
                port("cell_y", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Period along Y (> 0)"),
                port("cell_z", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Period along Z (> 0)"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Where the pattern starts; move it to shift the pattern"),
                port("mode", ValueType::Text, ParamAccess::Item, Some(json!("sheet")), "`sheet` (walls of `thickness` centred on the surface) or `network` (the solid on one side of the surface)"),
                port("thickness", ValueType::Number, ParamAccess::Item, Some(json!(0.1)), "Wall thickness for `sheet` mode, in model units (> 0, at least 1.5 x voxel_size)"),
                port("offset", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "For `network` mode: moves the surface outward by this distance (> 0 thicker, < 0 thinner, 0 = half the volume)"),
                port("skin", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Thickness of a closed wall inside the shape's surface (>= 0; 0 = no skin)"),
                port("blend", ValueType::Number, ParamAccess::Item, Some(json!(0.03)), "Smooth fillet radius where the lattice meets the skin (>= 0)"),
                port("voxel_size", ValueType::Number, ParamAccess::Item, Some(json!(0.04)), "Sampling resolution (> 0); keep it well under the wall thickness"),
                port("smooth_iters", ValueType::Int, ParamAccess::Item, Some(json!(2)), "Taubin smoothing passes after extraction (0..=1000)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Watertight surface lattice mesh")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(
            inputs,
            &["shape", "surface", "cell_x", "cell_y", "cell_z", "origin", "mode", "thickness", "offset", "skin", "blend", "voxel_size", "smooth_iters"],
            "mesh",
            |row| {
                let solid = solid_of(row[0])?;
                let surface: TpmsType = row[1].as_text()?.parse()?;
                let sheet = match row[6].as_text()?.trim().to_ascii_lowercase().as_str() {
                    "sheet" => true,
                    "network" | "solid" => false,
                    other => {
                        return Err(CoreError::InvalidParameter(format!("unknown tpms_lattice mode '{other}'; use sheet or network")));
                    }
                };
                let spec = TpmsSpec {
                    surface,
                    cell: DVec3::new(row[2].as_number()?, row[3].as_number()?, row[4].as_number()?),
                    origin: row[5].as_point()?,
                    sheet,
                    thickness: row[7].as_number()?,
                    offset: row[8].as_number()?,
                    skin: row[9].as_number()?,
                    blend: row[10].as_number()?,
                    voxel_size: row[11].as_number()?,
                    smooth_iters: count(row[12].as_int()?, "tpms_lattice smooth_iters")?,
                };
                Ok(Value::Mesh(tpms_lattice(&solid, spec)?))
            },
        )
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use crate::{GraphDoc, default_registry, evaluate};

    fn run(graph: serde_json::Value) -> Result<crate::EvalOutput, crate::GraphError> {
        let doc: GraphDoc = serde_json::from_value(graph).unwrap();
        evaluate(&doc, &default_registry())
    }

    fn count(out: &crate::EvalOutput, idx: usize) -> usize {
        out.outputs[idx].1.iter_items().count()
    }

    #[test]
    fn octet_lattice_in_a_brep_box_is_in_world_coordinates_and_analysable() {
        // An off-centre B-Rep box checks that the tessellated shape keeps its world position.
        let out = run(json!({
            "nodes": [
                {"id": "b", "op": "brep_box", "inputs": {"center": [10.0, 5.0, 2.0], "size_x": 2.0, "size_y": 2.0, "size_z": 2.0}},
                {"id": "l", "op": "unit_cell_lattice", "inputs": {"cell": "octet", "origin": [0.5, 0.5, 0.5]}},
                {"id": "t", "op": "truss_analysis", "inputs": {"area_mm2": 50.0, "load_points": [[10.5, 5.5, 2.5]], "loads_kn": [[0.0, 0.0, -1.0]]}}
            ],
            "wires": [
                {"from": "b.brep", "to": "l.shape"},
                {"from": "l.struts", "to": "t.elements"},
                {"from": "l.surface_nodes", "to": "t.supports"}
            ],
            "outputs": ["l.struts", "l.nodes", "l.surface_nodes", "t.max_displacement_mm"]
        }))
        .unwrap();
        assert!(count(&out, 0) > 50);
        for p in out.outputs[1].1.iter_items() {
            let p = p.as_point().unwrap();
            assert!((p.x - 10.0).abs() <= 1.0 + 1e-9 && (p.y - 5.0).abs() <= 1.0 + 1e-9 && (p.z - 2.0).abs() <= 1.0 + 1e-9, "{p}");
        }
        assert!(count(&out, 2) > 10);
        let d = out.outputs[3].1.iter_items().next().unwrap().as_number().unwrap();
        assert!(d.is_finite() && d > 0.0, "{d}");
    }

    #[test]
    fn voronoi_fill_of_a_sphere_thickens_into_a_watertight_part() {
        let out = run(json!({
            "nodes": [
                {"id": "s", "op": "sphere", "inputs": {"radius": 1.0, "u_segments": 32, "v_segments": 16}},
                {"id": "p", "op": "populate_solid", "inputs": {"count": 20, "seed": 7}},
                {"id": "v", "op": "voronoi_lattice"},
                {"id": "m", "op": "lattice_mesh", "inputs": {"radius": 0.05, "skin": 0.08, "voxel_size": 0.04, "blend": 0.03}}
            ],
            "wires": [
                {"from": "s.mesh", "to": "p.shape"},
                {"from": "s.mesh", "to": "v.shape"},
                {"from": "p.points", "to": "v.points"},
                {"from": "v.struts", "to": "m.curves"},
                {"from": "s.mesh", "to": "m.shape"}
            ],
            "outputs": ["p.points", "v.struts", "m.mesh"]
        }))
        .unwrap();
        assert_eq!(count(&out, 0), 20);
        assert!(count(&out, 1) > 40);
        let mesh = out.outputs[2].1.iter_items().next().unwrap().as_mesh().unwrap().clone();
        let stats = mesh.stats();
        assert!(stats.is_watertight, "{stats:?}");
    }

    #[test]
    fn gyroid_and_bad_inputs() {
        let out = run(json!({
            "nodes": [
                {"id": "c", "op": "box", "inputs": {"size_x": 2.0, "size_y": 2.0, "size_z": 2.0}},
                {"id": "g", "op": "tpms_lattice", "inputs": {"surface": "gyroid", "thickness": 0.15, "voxel_size": 0.06, "skin": 0.1}}
            ],
            "wires": [{"from": "c.mesh", "to": "g.shape"}],
            "outputs": ["g.mesh"]
        }))
        .unwrap();
        let mesh = out.outputs[0].1.iter_items().next().unwrap().as_mesh().unwrap().clone();
        assert!(mesh.stats().is_watertight);

        // A curve is not a shape, and an unknown cell name is refused with the valid names.
        let err = run(json!({
            "nodes": [
                {"id": "c", "op": "box"},
                {"id": "l", "op": "unit_cell_lattice", "inputs": {"cell": "honeycomb"}}
            ],
            "wires": [{"from": "c.mesh", "to": "l.shape"}],
            "outputs": ["l.struts"]
        }))
        .unwrap_err()
        .to_string();
        assert!(err.contains("octet"), "{err}");
    }
}
