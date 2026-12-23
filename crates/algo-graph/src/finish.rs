//! Finishing operators for exact B-Rep solids: list and pick edges and faces, fillet and chamfer
//! edges, offset and shell solids, and measure area, volume and centre of mass.
//!
//! Edges and faces are picked with a selector (text) and, optionally, points near them: see
//! `algo_core::finish` for the selector words. `brep_edges` and `brep_faces` show what a selector
//! picks, so a preview can draw the edges before they are rounded.

use std::collections::BTreeMap;

use algo_core::finish::{self, EdgeInfo, FaceInfo};
use algo_core::{Brep, CoreError, DataTree, Polyline, Value, ValueType};
use glam::DVec3;
use serde_json::json;

use crate::nodes::{require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const EDGE_SELECTOR: &str = "Which edges: `all`, edge numbers (`0 4 7`, from `brep_edges`), `parallel:z`, `at:+z` (in the solid's top plane; also -z, +x, ...), `convex`, `concave`, `flat` or `curved`; terms separated by commas add up, words joined by `&` must all hold (`parallel:x & at:+z`)";
const FACE_SELECTOR: &str = "Which faces: `all`, face numbers (`0 5`, from `brep_faces`), `normal:+z` (facing that way; also -z, +x, z for either), `at:+z` (in the solid's top plane), `flat` or `curved`; terms separated by commas add up, words joined by `&` must all hold";
const NEAR_EDGES: &str = "Optional points: the edge nearest each point is picked too";
const NEAR_FACES: &str = "Optional points: the face nearest each point is picked too";

/// Evaluate `f` once per matched branch of `ports` (an optional port left unwired, or wired to
/// nothing, is matched as empty); it returns one list per output.
pub(crate) fn per_branch(
    inputs: &BTreeMap<String, DataTree<Value>>,
    ports: &[&str],
    optional: &[&str],
    outs: &[&str],
    mut f: impl FnMut(&[&[Value]], &[Value]) -> Result<Vec<Vec<Value>>, CoreError>,
) -> Result<Outputs, CoreError> {
    per_branch_with(inputs, ports, optional, outs, |b, more| f(b, more.first().copied().unwrap_or(&[])))
}

/// [`per_branch`] for any number of optional ports: `f` gets a list for each, empty when it is
/// unwired.
pub(crate) fn per_branch_with(
    inputs: &BTreeMap<String, DataTree<Value>>,
    ports: &[&str],
    optional: &[&str],
    outs: &[&str],
    mut f: impl FnMut(&[&[Value]], &[&[Value]]) -> Result<Vec<Vec<Value>>, CoreError>,
) -> Result<Outputs, CoreError> {
    let mut trees: Vec<&DataTree<Value>> = ports
        .iter()
        .map(|n| require_input(inputs, n))
        .collect::<Result<_, _>>()?;
    let opt: Vec<Option<&DataTree<Value>>> = optional
        .iter()
        .map(|n| inputs.get(*n).filter(|t| t.branches().iter().any(|(_, items)| !items.is_empty())))
        .collect();
    trees.extend(opt.iter().flatten());
    let mut out_trees: Vec<DataTree<Value>> = outs.iter().map(|_| DataTree::new()).collect();
    for (path, slices) in DataTree::match_branches(&trees) {
        let (main, extra) = slices.split_at(ports.len());
        let mut given = extra.iter().copied();
        let more: Vec<&[Value]> =
            opt.iter().map(|o| o.and_then(|_| given.next()).unwrap_or(&[])).collect();
        let lists = f(main, &more)?;
        for (tree, items) in out_trees.iter_mut().zip(lists) {
            tree.insert_branch(path.clone(), items);
        }
    }
    Ok(outs.iter().map(|n| n.to_string()).zip(out_trees).collect())
}

pub(crate) fn points(values: &[Value]) -> Result<Vec<DVec3>, CoreError> {
    values.iter().map(Value::as_point).collect()
}

fn edge_curve(e: &EdgeInfo) -> Result<Value, CoreError> {
    Ok(Value::Curve(Polyline::new(e.points.clone(), false)?))
}

fn face_outline(f: &FaceInfo) -> Result<Vec<Value>, CoreError> {
    f.outline
        .iter()
        .filter(|l| l.len() >= 3)
        .map(|l| Ok(Value::Curve(Polyline::new(l.clone(), true)?)))
        .collect()
}

fn kind_of(e: &EdgeInfo) -> &'static str {
    match e.convex {
        Some(true) => "convex",
        Some(false) => "concave",
        None => "curved",
    }
}

/// Every edge, the picked ones, and notes on any skipped.
type Picked = (Vec<EdgeInfo>, Vec<usize>, Vec<String>);

fn edges_for(brep: &Brep, selector: &str, near: &[DVec3], what: &str) -> Result<Picked, CoreError> {
    let infos = finish::edge_list(brep)?;
    let mut chosen = finish::select_edges(&infos, selector, near)?;
    let mut notes = Vec::new();
    // `all` means every edge the operation can take; anything else must be taken as asked.
    if selector.trim().eq_ignore_ascii_case("all") && near.is_empty() {
        let (ok, unsupported, concave) = finish::blend_all_edges(brep)?;
        chosen = ok;
        if unsupported > 0 {
            notes.push(format!(
                "{unsupported} edge{} skipped: only straight edges between flat faces, at corners of three flat faces, can take a {what}",
                if unsupported == 1 { "" } else { "s" }
            ));
        }
        if concave > 0 {
            notes.push(format!(
                "{concave} concave edge{} skipped where {} a convex one, since one corner cannot take both; give `concave` alone to {what} those instead",
                if concave == 1 { "" } else { "s" },
                if concave == 1 { "it meets" } else { "they meet" }
            ));
        }
    }
    if chosen.is_empty() {
        return Err(CoreError::InvalidParameter(format!(
            "the selector '{selector}' picks no edges to {what}"
        )));
    }
    Ok((infos, chosen, notes))
}

pub(crate) struct BrepEdgesNode;
impl NodeOp for BrepEdgesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_edges".into(),
            category: "brep".into(),
            description: "List a B-Rep solid's edges, or the ones a selector picks: each edge as a curve with its number, midpoint, length and kind (`convex` or `concave` between flat faces, `curved` otherwise). Use it to see which edges `brep_fillet` and `brep_chamfer` will take. Numbers follow the solid's own order and change when an operation rebuilds the solid.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "B-Rep solid"),
                port("edges", ValueType::Text, ParamAccess::Item, Some(json!("all")), EDGE_SELECTOR),
                optional_port("near", ValueType::Point, ParamAccess::List, NEAR_EDGES),
            ],
            outputs: vec![
                out_port("curves", ValueType::Curve, "The picked edges as curves"),
                out_port("index", ValueType::Int, "Each picked edge's number"),
                out_port("midpoints", ValueType::Point, "Each picked edge's midpoint"),
                out_port("lengths", ValueType::Number, "Each picked edge's length"),
                out_port("kind", ValueType::Text, "`convex`, `concave` or `curved`"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        per_branch(
            inputs,
            &["brep", "edges"],
            &["near"],
            &["curves", "index", "midpoints", "lengths", "kind"],
            |b, near| {
                let brep = single_item(b[0], "brep")?.as_brep()?;
                let selector = single_item(b[1], "edges")?.as_text()?;
                let infos = finish::edge_list(brep)?;
                let chosen = finish::select_edges(&infos, selector, &points(near)?)?;
                let mut out = vec![Vec::new(); 5];
                for &e in &chosen {
                    let info = &infos[e];
                    out[0].push(edge_curve(info)?);
                    out[1].push(Value::Int(e as i64));
                    out[2].push(Value::Point(info.midpoint));
                    out[3].push(Value::Number(info.length));
                    out[4].push(Value::Text(kind_of(info).into()));
                }
                Ok(out)
            },
        )
    }
}

pub(crate) struct BrepFacesNode;
impl NodeOp for BrepFacesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_faces".into(),
            category: "brep".into(),
            description: "List a B-Rep solid's faces, or the ones a selector picks: each face's outline, number, centre, outward normal (zero for a curved face) and area. Use it to see which faces `brep_shell` will leave open. Numbers follow the solid's own order and change when an operation rebuilds the solid.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "B-Rep solid"),
                port("faces", ValueType::Text, ParamAccess::Item, Some(json!("all")), FACE_SELECTOR),
                optional_port("near", ValueType::Point, ParamAccess::List, NEAR_FACES),
            ],
            outputs: vec![
                out_port("outlines", ValueType::Curve, "The picked faces' boundary loops, as closed curves"),
                out_port("index", ValueType::Int, "Each picked face's number"),
                out_port("centers", ValueType::Point, "Each picked face's centre of area"),
                out_port("normals", ValueType::Vector, "Each picked face's outward normal (zero for a curved face)"),
                out_port("areas", ValueType::Number, "Each picked face's area (from a mesh: curved faces come out a little small)"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        per_branch(
            inputs,
            &["brep", "faces"],
            &["near"],
            &["outlines", "index", "centers", "normals", "areas"],
            |b, near| {
                let brep = single_item(b[0], "brep")?.as_brep()?;
                let selector = single_item(b[1], "faces")?.as_text()?;
                let infos = finish::face_list(brep)?;
                let chosen = finish::select_faces(&infos, selector, &points(near)?)?;
                let mut out = vec![Vec::new(); 5];
                for &f in &chosen {
                    let info = &infos[f];
                    out[0].extend(face_outline(info)?);
                    out[1].push(Value::Int(f as i64));
                    out[2].push(Value::Point(info.center));
                    out[3].push(Value::Vector(info.normal.unwrap_or(DVec3::ZERO)));
                    out[4].push(Value::Number(info.area));
                }
                Ok(out)
            },
        )
    }
}

fn blend_meta(op: &str, size_port: &str, size_desc: &str, description: &str) -> NodeMeta {
    NodeMeta {
        op: op.into(),
        category: "brep".into(),
        description: description.into(),
        inputs: vec![
            port("brep", ValueType::Brep, ParamAccess::Item, None, "B-Rep solid"),
            port("edges", ValueType::Text, ParamAccess::Item, Some(json!("all")), EDGE_SELECTOR),
            optional_port("near", ValueType::Point, ParamAccess::List, NEAR_EDGES),
            port(size_port, ValueType::Number, ParamAccess::Item, Some(json!(1.0)), size_desc),
        ],
        outputs: vec![
            out_port("brep", ValueType::Brep, "The solid with the edges finished"),
            out_port("edges", ValueType::Curve, "The edges that were finished (as they were before), for the preview"),
            out_port("report", ValueType::Text, "How many edges were finished, and any skipped"),
        ],
    }
}

fn eval_blend(inputs: &BTreeMap<String, DataTree<Value>>, size_port: &str, fillet: bool) -> Result<Outputs, CoreError> {
    let what = if fillet { "fillet" } else { "chamfer" };
    per_branch(inputs, &["brep", "edges", size_port], &["near"], &["brep", "edges", "report"], |b, near| {
        let brep = single_item(b[0], "brep")?.as_brep()?;
        let selector = single_item(b[1], "edges")?.as_text()?;
        let size = single_item(b[2], size_port)?.as_number()?;
        let (infos, chosen, notes) = edges_for(brep, selector, &points(near)?, what)?;
        let result = if fillet {
            finish::fillet(brep, &chosen, size)?
        } else {
            finish::chamfer(brep, &chosen, size)?
        };
        let mut report = vec![format!(
            "{what}: {} edge{} at {size}",
            chosen.len(),
            if chosen.len() == 1 { "" } else { "s" }
        )];
        report.extend(notes);
        Ok(vec![
            vec![Value::Brep(result)],
            chosen.iter().map(|&e| edge_curve(&infos[e])).collect::<Result<_, _>>()?,
            vec![Value::Text(report.join("\n"))],
        ])
    })
}

pub(crate) struct BrepFilletNode;
impl NodeOp for BrepFilletNode {
    fn meta(&self) -> NodeMeta {
        blend_meta(
            "brep_fillet",
            "radius",
            "Fillet radius (> 0)",
            "Round edges of a B-Rep solid with a constant radius: an exact cylinder tangent to both faces, ending in an exact curve where it runs into a face, a mitre where two rounded edges meet at a box-like corner, and a ball corner where three meet. Works on straight edges between flat faces whose corners join three flat faces (boxes, extrusions, plates with holes, shells); convex edges lose material, concave (inside) edges gain it. `all` takes every such edge and skips the rest. Refused, with an error naming the edge or corner: edges on curved faces, corners of four or more faces, two rounded edges at a corner that is not mirror-symmetric, convex and concave rounded edges meeting at one corner, and radii that would use up an edge or face.",
        )
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        eval_blend(inputs, "radius", true)
    }
}

pub(crate) struct BrepChamferNode;
impl NodeOp for BrepChamferNode {
    fn meta(&self) -> NodeMeta {
        blend_meta(
            "brep_chamfer",
            "distance",
            "How far the bevel cuts back along each face from the edge (> 0)",
            "Bevel edges of a B-Rep solid with a flat face cut back `distance` along both faces. Takes the same edges and corners as `brep_fillet`: where three bevelled edges meet, a triangular face closes the corner; where two meet at a box-like corner, they mitre.",
        )
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        eval_blend(inputs, "distance", false)
    }
}

pub(crate) struct BrepOffsetNode;
impl NodeOp for BrepOffsetNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_offset".into(),
            category: "brep".into(),
            description: "Grow (positive `distance`) or shrink (negative) a B-Rep solid by moving every face along its normal: planes stay planes, cylinders and spheres keep their axis or centre with a new radius, sharp corners stay sharp and rounded edges stay tangent. For solids whose faces are flat, cylindrical or spherical patches (boxes, extrusions, holes, filleted solids). Refused with an error: other face shapes, whole spheres, and distances that would make a face vanish or the solid pass through itself (a wall thinner than the shrink).".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "B-Rep solid"),
                port("distance", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Offset distance: positive grows, negative shrinks (not 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "The offset solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["brep", "distance"], &[], &["brep"], |b, _| {
            let brep = single_item(b[0], "brep")?.as_brep()?;
            let d = single_item(b[1], "distance")?.as_number()?;
            Ok(vec![vec![Value::Brep(finish::offset(brep, d)?)]])
        })
    }
}

pub(crate) struct BrepShellNode;
impl NodeOp for BrepShellNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_shell".into(),
            category: "brep".into(),
            description: "Hollow a B-Rep solid into walls `thickness` thick, measured inward, leaving the faces `open` picks open (a box with `normal:+z` open becomes a tray). With no faces open the result is a closed solid with a hollow inside. Takes the same solids as `brep_offset`; open faces must be flat and meet their neighbours at an angle (shell first, then round the edges).".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "B-Rep solid"),
                port("thickness", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Wall thickness (> 0)"),
                port("open", ValueType::Text, ParamAccess::Item, Some(json!("")), &format!("Faces to leave open (empty: none). {FACE_SELECTOR}")),
                optional_port("near", ValueType::Point, ParamAccess::List, "Optional points: the face nearest each point is left open too"),
            ],
            outputs: vec![
                out_port("brep", ValueType::Brep, "The hollowed solid"),
                out_port("open", ValueType::Curve, "Outlines of the faces left open (as they were before), for the preview"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["brep", "thickness", "open"], &["near"], &["brep", "open"], |b, near| {
            let brep = single_item(b[0], "brep")?.as_brep()?;
            let t = single_item(b[1], "thickness")?.as_number()?;
            let selector = single_item(b[2], "open")?.as_text()?;
            let near = points(near)?;
            let infos = finish::face_list(brep)?;
            let open = if selector.trim().is_empty() && near.is_empty() {
                Vec::new()
            } else {
                finish::select_faces(&infos, selector, &near)?
            };
            let result = finish::shell(brep, t, &open)?;
            let mut outlines = Vec::new();
            for &f in &open {
                outlines.extend(face_outline(&infos[f])?);
            }
            Ok(vec![vec![Value::Brep(result)], outlines])
        })
    }
}

pub(crate) struct BrepMeasureNode;
impl NodeOp for BrepMeasureNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_measure".into(),
            category: "brep".into(),
            description: "Surface area, volume and centre of mass (at uniform density) of a B-Rep solid, from its exact surfaces: flat faces come out exact and curved ones to about 1 part in 10 million (a smaller `tolerance` gets closer, slower). Multiply the volume by a density for the mass.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "B-Rep solid"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "How closely curved face boundaries are followed (0: automatic, 1/5000 of the solid's size)"),
            ],
            outputs: vec![
                out_port("area", ValueType::Number, "Total surface area"),
                out_port("volume", ValueType::Number, "Enclosed volume"),
                out_port("centroid", ValueType::Point, "Centre of mass at uniform density"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["brep", "tolerance"], &[], &["area", "volume", "centroid"], |b, _| {
            let brep = single_item(b[0], "brep")?.as_brep()?;
            let tol = single_item(b[1], "tolerance")?.as_number()?;
            let tol = if tol == 0.0 { None } else { Some(tol) };
            let m = finish::measure(brep, tol)?;
            Ok(vec![
                vec![Value::Number(m.area)],
                vec![Value::Number(m.volume)],
                vec![Value::Point(m.centroid)],
            ])
        })
    }
}

#[cfg(test)]
mod tests {
    use crate::{GraphDoc, default_registry, evaluate};
    use algo_core::Value;

    fn run(json: &str) -> crate::EvalOutput {
        let doc: GraphDoc = serde_json::from_str(json).unwrap();
        evaluate(&doc, &default_registry()).unwrap()
    }

    fn values(out: &crate::EvalOutput, ep: &str) -> Vec<Value> {
        out.outputs.iter().find(|(e, _)| e == ep).unwrap().1.iter_items().cloned().collect()
    }

    fn number(out: &crate::EvalOutput, ep: &str) -> f64 {
        values(out, ep)[0].as_number().unwrap()
    }

    #[test]
    fn finishing_examples_match_opencascade() {
        // Exact by hand: rounded outer outline 120 x 80 (r 10) less the inner 114 x 74 (r 7).
        let out = run(include_str!("../../../examples/rounded_tray.json"));
        let k = 4.0 - std::f64::consts::PI;
        let expected = (9600.0 - k * 100.0) * 40.0 - (8436.0 - k * 49.0) * 37.0;
        assert!((number(&out, "mass.volume") - expected).abs() < 1e-6 * expected);
        // OpenCascade 7.8 on the same steps.
        let out = run(include_str!("../../../examples/chamfered_bracket.json"));
        assert!((number(&out, "mass.volume") - 32_724.026_64).abs() < 1e-6 * 32_724.0);
        assert_eq!(values(&out, "chamfer_edges.curves").len(), 5);
        let out = run(include_str!("../../../examples/mould_cavity.json"));
        assert!((number(&out, "cavity.volume") - 25_196.442_09).abs() < 1e-6 * 25_196.0);
    }

    #[test]
    fn finishing_nodes_pick_and_report() {
        let out = run(r#"{
            "nodes": [
                { "id": "b", "op": "brep_box", "inputs": { "size_x": 10, "size_y": 10, "size_z": 10 } },
                { "id": "e", "op": "brep_edges", "inputs": { "edges": "at:+z" } },
                { "id": "f", "op": "brep_faces", "inputs": { "faces": "", "near": [[0, 0, 9]] } },
                { "id": "r", "op": "brep_fillet", "inputs": { "edges": "", "near": [[5, 0, 5], [0, 5, 5]], "radius": 1 } },
                { "id": "s", "op": "brep_shell", "inputs": { "thickness": 1, "open": "normal:+z" } }
            ],
            "wires": [
                { "from": "b.brep", "to": "e.brep" },
                { "from": "b.brep", "to": "f.brep" },
                { "from": "b.brep", "to": "r.brep" },
                { "from": "b.brep", "to": "s.brep" }
            ],
            "outputs": ["e.index", "e.kind", "f.normals", "r.edges", "r.report", "s.open", "s.brep"]
        }"#);
        assert_eq!(values(&out, "e.index").len(), 4);
        assert!(values(&out, "e.kind").iter().all(|k| k.as_text().unwrap() == "convex"));
        assert_eq!(values(&out, "f.normals")[0].as_vector().unwrap(), glam::DVec3::Z);
        assert_eq!(values(&out, "r.edges").len(), 2);
        assert!(values(&out, "r.report")[0].as_text().unwrap().contains("2 edges"));
        assert_eq!(values(&out, "s.open").len(), 1);
        // A selector that picks nothing is an error, not a silent no-op.
        let doc: GraphDoc = serde_json::from_str(r#"{
            "nodes": [
                { "id": "b", "op": "brep_box", "inputs": {} },
                { "id": "r", "op": "brep_chamfer", "inputs": { "edges": "concave", "distance": 0.1 } }
            ],
            "wires": [{ "from": "b.brep", "to": "r.brep" }],
            "outputs": ["r.brep"]
        }"#).unwrap();
        let err = evaluate(&doc, &default_registry()).unwrap_err().to_string();
        assert!(err.contains("picks no edges"), "{err}");
    }
}
