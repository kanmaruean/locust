//! Surface panelling operators: divide a surface into a grid of points with normals, cut the
//! grid into panels, and place a part in every cell.
//!
//! A grid travels between them as a tree of points with one branch per row, `{...;row}`, so
//! nodes in between can move its points.

use std::collections::BTreeMap;

use algo_core::finish;
use algo_core::panel::{
    CellBox, Cells, GridSpec, PanelPattern, PanelSpec, Placement, PointGrid, SurfaceGrid, grid_from_brep,
    grid_from_curves, grid_from_mesh, make_panels,
};
use algo_core::{CoreError, DataPath, DataTree, Polyline, Value, ValueType};
use glam::DVec3;
use serde_json::json;

use crate::lists::whole;
use crate::nodes::{require_bounded_count, require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const GRID: &str = "Grid points, one branch per row, such as `surface_grid.points`. Moved or built by hand, they must keep one branch per row with the same number of points in each";

/// Most mesh and curve points `place_in_cells` may make in all.
const MAX_PLACED_POINTS: usize = 20_000_000;

fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

fn number(slice: &[Value], label: &str) -> Result<f64, CoreError> {
    single_item(slice, label)?.as_number()
}

fn count(slice: &[Value], label: &str) -> Result<usize, CoreError> {
    let v = whole(single_item(slice, label)?, label)?;
    usize::try_from(v).map_err(|_| bad(format!("{label} must be 1 or more, got {v}")))
}

fn numbers(values: &[Value]) -> Result<Vec<f64>, CoreError> {
    values.iter().map(Value::as_number).collect()
}

/// `values[k]`, where a single value counts for every `k`.
fn pick<T: Copy>(values: &[T], k: usize) -> T {
    values[if values.len() == 1 { 0 } else { k }]
}

fn one_or_each(len: usize, cells: usize, label: &str, what: &str) -> Result<(), CoreError> {
    if len == 1 || len == cells {
        return Ok(());
    }
    Err(bad(format!("{label} has {len} values for {cells} {what}s; give one for all or one per {what}")))
}

pub(crate) struct SurfaceGridNode;
impl NodeOp for SurfaceGridNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "surface_grid".into(),
            category: "panel".into(),
            description: "Divide a surface into a grid of cells, with the surface's normal at every point: the start of a panelled facade, roof or canopy (then `surface_panels` or `place_in_cells`). Takes an open mesh (`mesh_plane`, `loft`, `form_find.meshes`), faces of a B-Rep solid (points and normals are on the exact surface), or two or more curves to run a surface through. A sheet is divided between its four corners, found where its edge turns most; a band that closes around, such as an uncapped tube, is divided all the way round. Grid lines are spaced by length along the edges and spread evenly between them.".into(),
            inputs: vec![
                port("surface", ValueType::Any, ParamAccess::List, None, "An open mesh or a B-Rep solid (several are divided one by one), or at least 2 curves in order, all open or all closed, for the surface through them"),
                port("u_count", ValueType::Int, ParamAccess::Item, Some(json!(10)), "Cells along u (around, on a band)"),
                port("v_count", ValueType::Int, ParamAccess::Item, Some(json!(10)), "Cells along v (up, on a standing surface)"),
                port("max_width", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "When above 0, replaces `u_count` with enough cells that their mean width is at most this"),
                port("max_height", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "When above 0, replaces `v_count` with enough cells that their mean height is at most this"),
                port("faces", ValueType::Text, ParamAccess::Item, Some(json!("all")), "On a B-Rep, which faces: numbers from `brep_faces`, `normal:+z`, `at:+z`, `flat`, `curved` or `all`, combined as in `brep_faces`"),
                port("separate_faces", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "On a B-Rep, divide every face on its own; otherwise faces that share an edge are divided as one surface"),
                port("smooth", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Between curves, bend the surface smoothly through all of them instead of running straight from one to the next"),
                port("flip", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Turn the surface over, so its normals point the other way"),
                port("fill_holes", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Divide a sheet with holes, such as a wall with windows, as if the holes were closed; `on_surface` then says which cells are over one. Without it, a sheet with one hole is divided in rings around the hole"),
                optional_port("corners", ValueType::Point, ParamAccess::List, "On a mesh or B-Rep: one point near the corner where the grid should start, or four points near the four corners (the grid starts at the first)"),
            ],
            outputs: vec![
                out_port("points", ValueType::Point, "Grid points, one branch per row along v; a row on a band ends on its first point again"),
                out_port("normals", ValueType::Vector, "The surface's unit normal at each point, in the same branches"),
                out_port("cells", ValueType::Curve, "Each cell's outline, row by row in one list per surface"),
                out_port("centers", ValueType::Point, "Each cell's middle (the mean of its corners), in the order of `cells`"),
                out_port("cell_normals", ValueType::Vector, "Each cell's unit normal, in the order of `cells`"),
                out_port("on_surface", ValueType::Bool, "For each cell, in the order of `cells`: false where its middle is over a hole closed by `fill_holes` (use it as a `cull_pattern`)"),
                out_port("u_count", ValueType::Int, "Cells along u, per surface"),
                out_port("v_count", ValueType::Int, "Cells along v, per surface"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let names = [
            "surface", "u_count", "v_count", "max_width", "max_height", "faces", "separate_faces", "smooth", "flip",
            "fill_holes",
        ];
        let mut trees: Vec<&DataTree<Value>> = names.iter().map(|n| require_input(inputs, n)).collect::<Result<_, _>>()?;
        let corners = inputs.get("corners").filter(|t| !t.is_empty());
        trees.extend(corners);
        const OUTS: [&str; 8] =
            ["points", "normals", "cells", "centers", "cell_normals", "u_count", "v_count", "on_surface"];
        let mut outs: [DataTree<Value>; 8] = Default::default();
        let mut total = 0usize;
        for (path, s) in DataTree::match_branches(&trees) {
            let spec = GridSpec {
                u_count: count(s[1], "u_count")?,
                v_count: count(s[2], "v_count")?,
                max_width: number(s[3], "max_width")?,
                max_height: number(s[4], "max_height")?,
                corners: s.get(10).map_or(Ok(Vec::new()), |c| c.iter().map(Value::as_point).collect())?,
                flip: single_item(s[8], "flip")?.as_bool()?,
                fill_holes: single_item(s[9], "fill_holes")?.as_bool()?,
            };
            let selector = single_item(s[5], "faces")?.as_text()?;
            let separate = single_item(s[6], "separate_faces")?.as_bool()?;
            let smooth = single_item(s[7], "smooth")?.as_bool()?;
            let grids = divide(s[0], &spec, selector, separate, smooth)?;
            let single = grids.len() == 1;
            for (g, SurfaceGrid { grid, normals, on_surface }) in grids.into_iter().enumerate() {
                total = require_bounded_count(total + (grid.nu + 1) * (grid.nv + 1), "surface_grid points")?;
                let base = if single { path.clone() } else { path.child(g) };
                let cells = || (0..grid.nv).flat_map(|j| (0..grid.nu).map(move |i| (i, j)));
                outs[2].insert_branch(
                    base.clone(),
                    cells().map(|(i, j)| Ok(Value::Curve(Polyline::new(grid.cell(i, j).to_vec(), true)?))).collect::<Result<_, CoreError>>()?,
                );
                outs[3].insert_branch(
                    base.clone(),
                    cells().map(|(i, j)| Value::Point(0.25 * grid.cell(i, j).iter().sum::<DVec3>())).collect(),
                );
                outs[4].insert_branch(base.clone(), cells().map(|(i, j)| Value::Vector(grid.cell_normal(i, j))).collect());
                outs[5].insert_branch(base.clone(), vec![Value::Int(grid.nu as i64)]);
                outs[6].insert_branch(base.clone(), vec![Value::Int(grid.nv as i64)]);
                outs[7].insert_branch(base.clone(), on_surface.into_iter().map(Value::Bool).collect());
                for (j, (row, ns)) in grid.rows.into_iter().zip(normals).enumerate() {
                    outs[0].insert_branch(base.child(j), row.into_iter().map(Value::Point).collect());
                    outs[1].insert_branch(base.child(j), ns.into_iter().map(Value::Vector).collect());
                }
            }
        }
        Ok(OUTS.iter().map(|n| n.to_string()).zip(outs).collect())
    }
}

fn divide(
    surface: &[Value],
    spec: &GridSpec,
    selector: &str,
    separate: bool,
    smooth: bool,
) -> Result<Vec<SurfaceGrid>, CoreError> {
    if surface.iter().any(|v| matches!(v, Value::Curve(_))) {
        let curves: Vec<&Polyline> = surface
            .iter()
            .map(|v| v.as_curve().map_err(|_| bad("give surface_grid either curves or surfaces in one list, not both")))
            .collect::<Result<_, _>>()?;
        return Ok(vec![grid_from_curves(&curves, smooth, spec)?]);
    }
    let mut out = Vec::new();
    for v in surface {
        out.extend(match v {
            Value::Mesh(m) => grid_from_mesh(m, spec)?,
            Value::Brep(b) => {
                let faces = finish::select_faces(&finish::face_list(b)?, selector, &[])?;
                if faces.is_empty() {
                    return Err(bad(format!("the selector '{selector}' picks no faces")));
                }
                grid_from_brep(b, &faces, separate, spec)?
            }
            other => {
                return Err(CoreError::TypeMismatch {
                    expected: "mesh, brep or curves (the surface to divide)".into(),
                    actual: other.value_type().to_string(),
                });
            }
        });
    }
    Ok(out)
}

/// The grids in a tree of rows, each with the path its rows share.
fn read_grids(tree: &DataTree<Value>) -> Result<Vec<(DataPath, PointGrid)>, CoreError> {
    let mut groups: BTreeMap<Vec<usize>, Vec<Vec<DVec3>>> = BTreeMap::new();
    for (path, items) in tree.branches() {
        let parent = path.0[..path.0.len() - 1].to_vec();
        groups.entry(parent).or_default().push(items.iter().map(Value::as_point).collect::<Result<_, _>>()?);
    }
    groups.into_iter().map(|(p, rows)| Ok((DataPath::new(p), PointGrid::new(rows)?))).collect()
}

/// One branch per grid, holding its number, to match other inputs' branches with.
fn grid_index(grids: &[(DataPath, PointGrid)]) -> DataTree<Value> {
    let mut tree = DataTree::new();
    for (k, (path, _)) in grids.iter().enumerate() {
        tree.insert_branch(path.clone(), vec![Value::Int(k as i64)]);
    }
    tree
}

pub(crate) struct SurfacePanelsNode;
impl NodeOp for SurfacePanelsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "surface_panels".into(),
            category: "panel".into(),
            description: "Cut a grid from `surface_grid` into panels, one mesh and outline each: quads, triangles, diamonds, hexagons or brick bond, with a joint between them, a thickness, and an opening in each that can vary from panel to panel. `warp` says how far each panel is from flat, and `flat` makes every panel exactly flat for glass or sheet material (neighbours then no longer meet at every corner). `outlines` are ready for cutting or further modelling.".into(),
            inputs: vec![
                port("points", ValueType::Point, ParamAccess::Tree, None, GRID),
                port("pattern", ValueType::Text, ParamAccess::Item, Some(json!("quad")), "`quad` (one per cell), `triangle` (each cell split on its shorter diagonal), `diamond` (two cells across), `hexagon` (four cells by two, interlocking every three) or `brick` (two cells wide, alternate rows shifted). Patterns wider than a cell are cut off at the surface's edges; around a closed surface `diamond` and `brick` need an even `u_count` and `hexagon` a multiple of 6 (turned: even)"),
                port("turn", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Turn the pattern by 90 degrees, so bricks and hexagons run along v"),
                port("gap", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Width of the joint between panels (half is taken off every side, also along the surface's edges)"),
                port("thickness", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Thickness along each panel's normal, making closed solid meshes: positive in front of the surface, negative behind it, 0 for sheets"),
                port("opening", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "Share of each panel's area cut out of its middle, 0 to 0.95: one for all, or one per panel in the order of `outlines` (for example from the sun or the distance to a point)"),
                port("flat", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Move each panel's corners onto one plane, by the distance `warp` gives"),
            ],
            outputs: vec![
                out_port("meshes", ValueType::Mesh, "One mesh per panel"),
                out_port("outlines", ValueType::Curve, "Each panel's outline, closed"),
                out_port("openings", ValueType::Curve, "Outlines of the openings (only for panels that have one)"),
                out_port("centers", ValueType::Point, "Each panel's centre of area (opening ignored)"),
                out_port("normals", ValueType::Vector, "Each panel's unit normal"),
                out_port("areas", ValueType::Number, "Each panel's face area, less its opening"),
                out_port("warp", ValueType::Number, "How far each panel's corners on the grid are from its plane at most (0 = flat)"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let grids = read_grids(require_input(inputs, "points")?)?;
        let index = grid_index(&grids);
        let mut trees = vec![&index];
        for name in ["pattern", "turn", "gap", "thickness", "opening", "flat"] {
            trees.push(require_input(inputs, name)?);
        }
        const OUTS: [&str; 7] = ["meshes", "outlines", "openings", "centers", "normals", "areas", "warp"];
        let mut outs: [DataTree<Value>; 7] = Default::default();
        let mut total = 0;
        for (path, s) in DataTree::match_branches(&trees) {
            let (_, grid) = &grids[single_item(s[0], "points")?.as_int()? as usize];
            total = require_bounded_count(total + 2 * grid.nu * grid.nv, "surface_panels panels")?;
            let spec = PanelSpec {
                pattern: single_item(s[1], "pattern")?.as_text()?.parse::<PanelPattern>()?,
                turn: single_item(s[2], "turn")?.as_bool()?,
                gap: number(s[3], "gap")?,
                thickness: number(s[4], "thickness")?,
                flat: single_item(s[6], "flat")?.as_bool()?,
            };
            let mut lists: [Vec<Value>; 7] = Default::default();
            for p in make_panels(grid, &spec, &numbers(s[5])?)? {
                lists[0].push(Value::Mesh(p.mesh));
                lists[1].push(Value::Curve(p.outline));
                lists[2].extend(p.opening.map(Value::Curve));
                lists[3].push(Value::Point(p.center));
                lists[4].push(Value::Vector(p.normal));
                lists[5].push(Value::Number(p.area));
                lists[6].push(Value::Number(p.warp));
            }
            for (tree, list) in outs.iter_mut().zip(lists) {
                tree.insert_branch(path.clone(), list);
            }
        }
        Ok(OUTS.iter().map(|n| n.to_string()).zip(outs).collect())
    }
}

pub(crate) struct PlaceInCellsNode;
impl NodeOp for PlaceInCellsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "place_in_cells".into(),
            category: "panel".into(),
            description: "Place a part (mesh, B-Rep solid or curve) in every cell of a grid from `surface_grid`. Draw the part once, lying in the xy plane with z pointing out of the surface. `morph` bends it so its rectangle in x and y fills each cell and its height follows the surface's normals, so parts that reach the rectangle's edges join up with their neighbours; `fit` keeps its shape and scales it to fit the cell; `rigid` keeps shape and size and puts the part's origin at the cell's middle. With several parts, `part_index` says which goes where.".into(),
            inputs: vec![
                port("points", ValueType::Point, ParamAccess::Tree, None, GRID),
                port("parts", ValueType::Any, ParamAccess::List, None, "The part, or several to choose from. Exact solids work with `fit` and `rigid`; use `brep_to_mesh` first to `morph` them"),
                port("mode", ValueType::Text, ParamAccess::Item, Some(json!("morph")), "`morph`, `fit` or `rigid`"),
                port("part_index", ValueType::Number, ParamAccess::List, Some(json!(0)), "Which part goes in each cell, from 0, rounded to a whole number; -1 leaves the cell empty. One for all cells, or one per cell row by row (as `surface_grid.centers`)"),
                port("scale", ValueType::Number, ParamAccess::List, Some(json!(1.0)), "`morph`: multiplies the part's height; `fit` and `rigid`: multiplies its whole size (above 0). One for all cells, or one per cell"),
                optional_port("normals", ValueType::Vector, ParamAccess::Tree, "For `morph`: directions the part's height follows at the grid points, such as `surface_grid.normals`; left out, they are worked out from the points"),
                optional_port("cell_box", ValueType::Point, ParamAccess::List, "For `morph` and `fit`: two opposite corners (x and y) of the rectangle that stands for one cell in the parts' own drawing. Left out, the rectangle around all the parts"),
            ],
            outputs: vec![
                out_port("parts", ValueType::Any, "The placed parts, cell by cell"),
                out_port("cells", ValueType::Int, "Which cell each placed part is in, counted row by row from 0"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let grids = read_grids(require_input(inputs, "points")?)?;
        let normals = read_normals(inputs, &grids)?;
        let index = grid_index(&grids);
        let mut trees = vec![&index];
        for name in ["parts", "mode", "part_index", "scale"] {
            trees.push(require_input(inputs, name)?);
        }
        let cell_box = inputs.get("cell_box").filter(|t| !t.is_empty());
        trees.extend(cell_box);
        let (mut placed, mut where_) = (DataTree::new(), DataTree::new());
        let (mut total, mut points) = (0, 0usize);
        for (path, s) in DataTree::match_branches(&trees) {
            let g = single_item(s[0], "points")?.as_int()? as usize;
            let cells = Cells::new(&grids[g].1, normals.get(g).cloned())?;
            total = require_bounded_count(total + cells.count(), "place_in_cells cells")?;
            let mode: Placement = single_item(s[2], "mode")?.as_text()?.parse()?;
            if s[1].is_empty() {
                return Err(bad("nothing is wired to `parts`, or its list is empty"));
            }
            let chosen: Vec<Option<usize>> = numbers(s[3])?
                .into_iter()
                .map(|v| match v.round() {
                    -1.0 => Ok(None),
                    r if r >= 0.0 && r < s[1].len() as f64 => Ok(Some(r as usize)),
                    _ => Err(bad(format!(
                        "part_index {v} is out of range: there are {} part(s), 0 to {}, or -1 for an empty cell",
                        s[1].len(),
                        s[1].len() - 1
                    ))),
                })
                .collect::<Result<_, _>>()?;
            let scales = numbers(s[4])?;
            one_or_each(chosen.len(), cells.count(), "part_index", "cell")?;
            one_or_each(scales.len(), cells.count(), "scale", "cell")?;
            let around = match (mode, s.get(5)) {
                (Placement::Rigid, _) => None,
                (_, Some([a, b])) => Some(CellBox::between(a.as_point()?, b.as_point()?)?),
                (_, Some(c)) => return Err(bad(format!("cell_box needs two points, got {}", c.len()))),
                (_, None) => Some(CellBox::around(s[1])?),
            };
            let (mut parts, mut at) = (Vec::new(), Vec::new());
            for k in 0..cells.count() {
                let Some(part) = pick(&chosen, k) else { continue };
                let part = &s[1][part];
                points += match part {
                    Value::Mesh(m) => m.vertices().len(),
                    Value::Curve(c) => c.points().len(),
                    _ => 0,
                };
                if points > MAX_PLACED_POINTS {
                    return Err(bad(format!(
                        "the placed parts come to more than {MAX_PLACED_POINTS} points; use fewer cells or a simpler part"
                    )));
                }
                parts.push(cells.place(part, k, mode, around.as_ref(), pick(&scales, k))?);
                at.push(Value::Int(k as i64));
            }
            placed.insert_branch(path.clone(), parts);
            where_.insert_branch(path, at);
        }
        Ok([("parts".to_string(), placed), ("cells".to_string(), where_)].into())
    }
}

/// Normals for each grid, or nothing when they are left out.
fn read_normals(inputs: &Outputs, grids: &[(DataPath, PointGrid)]) -> Result<Vec<Vec<Vec<DVec3>>>, CoreError> {
    let Some(tree) = inputs.get("normals").filter(|t| !t.is_empty()) else { return Ok(Vec::new()) };
    let rows: usize = grids.iter().map(|(_, g)| g.nv + 1).sum();
    if tree.branch_count() != rows {
        return Err(bad(format!(
            "normals has {} branches for {rows} rows of points; wire surface_grid.normals, or leave it out",
            tree.branch_count()
        )));
    }
    let mut left = tree.branches().values();
    grids
        .iter()
        .map(|(_, g)| {
            left.by_ref().take(g.nv + 1).map(|items| items.iter().map(Value::as_vector).collect()).collect()
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use algo_core::Value;
    use serde_json::json;

    use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

    fn run(graph: serde_json::Value) -> Result<EvalOutput, String> {
        let doc: GraphDoc = serde_json::from_value(graph).unwrap();
        evaluate(&doc, &default_registry()).map_err(|e| e.to_string())
    }

    fn items(out: &EvalOutput, k: usize) -> Vec<Value> {
        out.outputs[k].1.iter_items().cloned().collect()
    }

    fn numbers(out: &EvalOutput, k: usize) -> Vec<f64> {
        items(out, k).iter().map(|v| v.as_number().unwrap()).collect()
    }

    #[test]
    fn a_grid_keeps_one_branch_per_row_and_one_list_per_surface() {
        let out = run(json!({
            "nodes": [
                {"id": "b", "op": "brep_box", "inputs": {"size_x": 4.0, "size_y": 2.0, "size_z": 3.0}},
                {"id": "g", "op": "surface_grid", "inputs": {"faces": "normal:z", "u_count": 4, "v_count": 2}},
                {"id": "p", "op": "surface_panels", "inputs": {"gap": 0.1, "thickness": [0.05]}}
            ],
            "wires": [{"from": "b.brep", "to": "g.surface"}, {"from": "g.points", "to": "p.points"}],
            "outputs": ["g.points", "g.normals", "g.centers", "p.meshes", "p.normals", "g.u_count"]
        }))
        .unwrap();
        // Two faces, each 3 rows of 5 points.
        let paths: Vec<Vec<usize>> = out.outputs[0].1.branches().keys().map(|p| p.0.clone()).collect();
        assert_eq!(paths, [[0, 0, 0], [0, 0, 1], [0, 0, 2], [0, 1, 0], [0, 1, 1], [0, 1, 2]]);
        assert!(out.outputs[0].1.branches().values().all(|r| r.len() == 5));
        assert_eq!(out.outputs[2].1.branch_count(), 2);
        assert_eq!(out.outputs[3].1.branch_count(), 2);
        assert_eq!(items(&out, 3).len(), 16);
        // The panels face away from the box on both sides.
        for v in items(&out, 4).iter().zip(items(&out, 3)) {
            let z = v.0.as_vector().unwrap().z;
            let bb = v.1.as_mesh().unwrap().bbox().unwrap();
            assert!((z.abs() - 1.0).abs() < 1e-9);
            assert!((bb.max[2].abs().max(bb.min[2].abs()) - 1.55).abs() < 1e-9 && bb.center()[2] * z > 0.0);
        }
        assert_eq!(numbers(&out, 5), [4.0, 4.0]);
    }

    #[test]
    fn a_wall_with_a_window_leaves_the_cells_over_it_out() {
        let out = run(json!({
            "nodes": [
                {"id": "wall", "op": "rectangle", "inputs": {"width": 6.0, "depth": 4.0}},
                {"id": "window", "op": "rectangle", "inputs": {"width": 2.0, "depth": 2.0}},
                {"id": "b", "op": "brep_extrude_holes", "inputs": {"vector": [0, 0, 0.2]}},
                {"id": "g", "op": "surface_grid", "inputs": {"faces": "normal:+z", "u_count": 6, "v_count": 4, "fill_holes": true}},
                {"id": "p", "op": "surface_panels"},
                {"id": "c", "op": "cull_pattern"}
            ],
            "wires": [
                {"from": "wall.curve", "to": "b.curve"}, {"from": "window.curve", "to": "b.holes"},
                {"from": "b.brep", "to": "g.surface"}, {"from": "g.points", "to": "p.points"},
                {"from": "p.meshes", "to": "c.list"}, {"from": "g.on_surface", "to": "c.pattern"}
            ],
            "outputs": ["c.list", "p.areas"]
        }))
        .unwrap();
        assert_eq!(items(&out, 0).len(), 20);
        assert!(numbers(&out, 1).iter().all(|a| (a - 1.0).abs() < 1e-9));
    }

    #[test]
    fn parts_are_chosen_cell_by_cell() {
        let graph = |index: serde_json::Value, mode: &str| {
            json!({
                "nodes": [
                    {"id": "s", "op": "mesh_plane", "inputs": {"width": 3.0, "depth": 1.0, "u_count": 3, "v_count": 1}},
                    {"id": "g", "op": "surface_grid", "inputs": {"u_count": 3, "v_count": 1}},
                    {"id": "low", "op": "brep_box", "inputs": {"center": [0, 0, 0.5]}},
                    {"id": "high", "op": "brep_box", "inputs": {"center": [0, 0, 1.0], "size_z": 2.0}},
                    {"id": "parts", "op": "merge_lists"},
                    {"id": "p", "op": "place_in_cells", "inputs": {"mode": mode, "part_index": index}}
                ],
                "wires": [
                    {"from": "s.mesh", "to": "g.surface"}, {"from": "g.points", "to": "p.points"},
                    {"from": "low.brep", "to": "parts.a"}, {"from": "high.brep", "to": "parts.b"},
                    {"from": "parts.list", "to": "p.parts"}
                ],
                "outputs": ["p.parts", "p.cells"]
            })
        };
        let out = run(graph(json!([1, -1, 0.2]), "fit")).unwrap();
        let tops: Vec<f64> =
            items(&out, 0).iter().map(|v| v.as_brep().unwrap().to_mesh_auto().unwrap().bbox().unwrap().max[2]).collect();
        assert!(tops.len() == 2 && (tops[0] - 2.0).abs() < 1e-9 && (tops[1] - 1.0).abs() < 1e-9, "{tops:?}");
        assert_eq!(numbers(&out, 1), [0.0, 2.0]);
        assert!(run(graph(json!([1, 2, 0]), "fit")).unwrap_err().contains("out of range"));
        assert!(run(graph(json!([1, 0]), "fit")).unwrap_err().contains("one per cell"));
        assert!(run(graph(json!(0), "morph")).unwrap_err().contains("brep_to_mesh"));
    }

    #[test]
    fn inputs_that_do_not_fit_say_what_to_do() {
        let err = run(json!({
            "nodes": [
                {"id": "s", "op": "mesh_plane"},
                {"id": "g", "op": "surface_grid"},
                {"id": "f", "op": "flatten"},
                {"id": "p", "op": "surface_panels"}
            ],
            "wires": [{"from": "s.mesh", "to": "g.surface"}, {"from": "g.points", "to": "f.data"}, {"from": "f.data", "to": "p.points"}],
            "outputs": ["p.meshes"]
        }))
        .unwrap_err();
        assert!(err.contains("one row per branch"), "{err}");
        for (inputs, want) in [
            (json!({"u_count": 0}), "at least 1"),
            (json!({"u_count": -3}), "1 or more"),
            (json!({"max_width": 1e-9}), "over the limit"),
            (json!({"max_height": -1.0}), "max_height"),
        ] {
            let err = run(json!({
                "nodes": [{"id": "s", "op": "mesh_plane"}, {"id": "g", "op": "surface_grid", "inputs": inputs}],
                "wires": [{"from": "s.mesh", "to": "g.surface"}],
                "outputs": ["g.points"]
            }))
            .unwrap_err();
            assert!(err.contains(want), "{err}");
        }
    }

    #[test]
    fn panel_examples_run() {
        let load = |text: &str| run(serde_json::from_str(text).unwrap()).unwrap();
        let out = load(include_str!("../../../examples/hexagon_canopy.json"));
        assert!(items(&out, 0)[0].as_bool().unwrap());
        assert!(items(&out, 1).iter().all(|m| m.as_mesh().unwrap().stats().is_watertight));
        assert!(numbers(&out, 2).iter().all(|w| *w < 0.15), "{:?}", numbers(&out, 2));
        let out = load(include_str!("../../../examples/panelled_facade.json"));
        assert!(items(&out, 0).iter().all(|m| m.as_mesh().unwrap().stats().is_watertight));
        let out = load(include_str!("../../../examples/tower_shading_parts.json"));
        assert_eq!(items(&out, 0).len(), 24 * 20);
    }
}
