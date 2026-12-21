//! Seeded random operators: numbers, points in a box, vectors, jittered points and points on a
//! mesh. The same seed gives the same values on every run and every computer (see
//! `algo_core::random`), so random designs can be saved, compared and optimized.

use std::collections::BTreeMap;

use algo_core::{CoreError, DataTree, Rng, Value, ValueType, populate_mesh};
use glam::DVec3;
use serde_json::json;

use crate::lists::{per_branch, whole};
use crate::nodes::{require_count, require_finite, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, eval_generator_node, eval_generator_node_multi, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const SEED_DESC: &str = "Random seed: the same seed gives the same result every time; change it for a new pattern";

fn seed_port() -> crate::registry::PortSpec {
    port("seed", ValueType::Int, ParamAccess::Item, Some(json!(1)), SEED_DESC)
}

/// Whole-number range limit for `integers`: every whole number up to 2^53 is an exact `f64`.
const MAX_EXACT_INT: f64 = 9.007_199_254_740_992e15;

pub(crate) struct RandomNumbersNode;
impl NodeOp for RandomNumbersNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "random_numbers".into(),
            category: "random".into(),
            description: "Generate `count` random numbers between `min` and `max`, evenly spread. With `integers`, whole numbers from `min` to `max` inclusive. Seeded: the same seed gives the same numbers on every run and computer.".into(),
            inputs: vec![
                port("count", ValueType::Int, ParamAccess::Item, Some(json!(10)), "How many numbers (0..=1000000)"),
                port("min", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Smallest value"),
                port("max", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Largest value"),
                port("integers", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Whole numbers from `min` to `max` (both included) instead of decimals"),
                seed_port(),
            ],
            outputs: vec![out_port("values", ValueType::Number, "Random numbers (whole numbers with `integers`)")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_generator_node(inputs, &["count", "min", "max", "integers", "seed"], "values", |row| {
            let count = require_count(whole(row[0], "random_numbers count")?, "random_numbers count")?;
            let a = require_finite(row[1].as_number()?, "random_numbers min")?;
            let b = require_finite(row[2].as_number()?, "random_numbers max")?;
            let (lo, hi) = (a.min(b), a.max(b));
            let mut rng = Rng::seeded(whole(row[4], "random_numbers seed")?, "random_numbers");
            if row[3].as_bool()? {
                let (lo, hi) = (lo.ceil(), hi.floor());
                if lo > hi {
                    return Err(CoreError::InvalidParameter(format!(
                        "random_numbers has no whole number between {a} and {b}"
                    )));
                }
                if lo.abs() > MAX_EXACT_INT || hi.abs() > MAX_EXACT_INT {
                    return Err(CoreError::InvalidParameter(
                        "random_numbers with `integers` needs min and max within ±9007199254740992".into(),
                    ));
                }
                let span = (hi - lo) as u64 + 1;
                return Ok((0..count).map(|_| Value::Int(lo as i64 + rng.below(span) as i64)).collect());
            }
            Ok((0..count).map(|_| Value::Number(lo + (hi - lo) * rng.next_f64())).collect())
        })
    }
}

pub(crate) struct RandomPointsNode;
impl NodeOp for RandomPointsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "random_points".into(),
            category: "random".into(),
            description: "Scatter `count` random points evenly through the box between two corners (corners in any order; a flat box gives points in a rectangle). Seeded. For points inside any closed shape use `populate_solid`, on a surface `populate_mesh`.".into(),
            inputs: vec![
                port("count", ValueType::Int, ParamAccess::Item, Some(json!(20)), "How many points (0..=1000000)"),
                port("corner_a", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "One corner of the box"),
                port("corner_b", ValueType::Point, ParamAccess::Item, Some(json!([10.0, 10.0, 10.0])), "The opposite corner"),
                seed_port(),
            ],
            outputs: vec![out_port("points", ValueType::Point, "Random points")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_generator_node(inputs, &["count", "corner_a", "corner_b", "seed"], "points", |row| {
            let count = require_count(whole(row[0], "random_points count")?, "random_points count")?;
            let (a, b) = (row[1].as_point()?, row[2].as_point()?);
            let mut rng = Rng::seeded(whole(row[3], "random_points seed")?, "random_points");
            Ok((0..count).map(|_| Value::Point(rng.in_box(a.min(b), a.max(b)))).collect())
        })
    }
}

pub(crate) struct RandomVectorsNode;
impl NodeOp for RandomVectorsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "random_vectors".into(),
            category: "random".into(),
            description: "Generate `count` vectors pointing in random directions, spread evenly over all directions, with lengths evenly between `min_length` and `max_length` (equal for one length). Set `flat` for directions in the XY plane only. Seeded.".into(),
            inputs: vec![
                port("count", ValueType::Int, ParamAccess::Item, Some(json!(10)), "How many vectors (0..=1000000)"),
                port("min_length", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Shortest length (>= 0)"),
                port("max_length", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Longest length (>= 0)"),
                port("flat", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Directions in the XY plane only (z = 0)"),
                seed_port(),
            ],
            outputs: vec![out_port("vectors", ValueType::Vector, "Random vectors")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_generator_node(inputs, &["count", "min_length", "max_length", "flat", "seed"], "vectors", |row| {
            let count = require_count(whole(row[0], "random_vectors count")?, "random_vectors count")?;
            let a = require_finite(row[1].as_number()?, "random_vectors min_length")?;
            let b = require_finite(row[2].as_number()?, "random_vectors max_length")?;
            if a < 0.0 || b < 0.0 {
                return Err(CoreError::InvalidParameter("random_vectors lengths must be >= 0".into()));
            }
            let (lo, hi) = (a.min(b), a.max(b));
            let flat = row[3].as_bool()?;
            let mut rng = Rng::seeded(whole(row[4], "random_vectors seed")?, "random_vectors");
            Ok((0..count)
                .map(|_| {
                    let dir = if flat { flat_direction(&mut rng) } else { rng.unit_vector() };
                    let len = if hi > lo { lo + (hi - lo) * rng.next_f64() } else { lo };
                    Value::Vector(dir * len)
                })
                .collect())
        })
    }
}

/// Uniform direction in the XY plane (a point in the unit disc pushed out to its rim).
fn flat_direction(rng: &mut Rng) -> DVec3 {
    loop {
        let p = DVec3::new(2.0 * rng.next_f64() - 1.0, 2.0 * rng.next_f64() - 1.0, 0.0);
        let l2 = p.length_squared();
        if l2 > 1e-6 && l2 <= 1.0 {
            return p / l2.sqrt();
        }
    }
}

pub(crate) struct JitterPointsNode;
impl NodeOp for JitterPointsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "jitter_points".into(),
            category: "random".into(),
            description: "Move each point of each list branch by a random amount, at most `distance` (evenly inside a ball, or a disc with `flat`), to break up a regular grid or pattern. `moves` gives the vectors used. Seeded: each branch with the same seed and length moves the same way, so give branches different seeds for different moves.".into(),
            inputs: vec![
                port("points", ValueType::Point, ParamAccess::List, None, "Points to move"),
                port("distance", ValueType::Number, ParamAccess::Item, Some(json!(0.5)), "Largest move (>= 0)"),
                port("flat", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Move in the XY plane only"),
                seed_port(),
            ],
            outputs: vec![
                out_port("points", ValueType::Point, "Moved points"),
                out_port("moves", ValueType::Vector, "Move of each point"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["points", "distance", "flat", "seed"], &["points", "moves"], |s| {
            let distance = require_finite(single_item(s[1], "jitter_points distance")?.as_number()?, "jitter_points distance")?;
            if distance < 0.0 {
                return Err(CoreError::InvalidParameter(format!("jitter_points distance must be >= 0, got {distance}")));
            }
            let flat = single_item(s[2], "jitter_points flat")?.as_bool()?;
            let mut rng = Rng::seeded(whole(single_item(s[3], "jitter_points seed")?, "jitter_points seed")?, "jitter_points");
            let mut points = Vec::with_capacity(s[0].len());
            let mut moves = Vec::with_capacity(s[0].len());
            for v in s[0] {
                let p = v.as_point()?;
                let m = if flat {
                    // Even over the disc: radius from the square root of an even draw.
                    flat_direction(&mut rng) * rng.next_f64().sqrt()
                } else {
                    rng.in_unit_ball()
                } * distance;
                points.push(Value::Point(p + m));
                moves.push(Value::Vector(m));
            }
            Ok(vec![points, moves])
        })
    }
}

pub(crate) struct PopulateMeshNode;
impl NodeOp for PopulateMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "populate_mesh".into(),
            category: "random".into(),
            description: "Scatter `count` random points over the surface of a mesh, evenly by area (a face twice as big gets twice as many points on average), with the normal of the face under each point. Seeded. Wire a B-Rep through `brep_to_mesh` first.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Mesh to scatter points on"),
                port("count", ValueType::Int, ParamAccess::Item, Some(json!(100)), "How many points (0..=1000000)"),
                seed_port(),
            ],
            outputs: vec![
                out_port("points", ValueType::Point, "Points on the surface"),
                out_port("normals", ValueType::Vector, "Unit normal of the face under each point (follows the face winding)"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_generator_node_multi(inputs, &["mesh", "count", "seed"], &["points", "normals"], |row| {
            let mesh = row[0].as_mesh()?;
            let count = require_count(whole(row[1], "populate_mesh count")?, "populate_mesh count")?;
            let seed = whole(row[2], "populate_mesh seed")?;
            let (points, normals) = populate_mesh(mesh, count, seed)?;
            Ok(vec![
                points.into_iter().map(Value::Point).collect(),
                normals.into_iter().map(Value::Vector).collect(),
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

    fn items(out: &crate::EvalOutput, ep: &str) -> Vec<Value> {
        out.outputs.iter().find(|(e, _)| e == ep).unwrap().1.iter_items().cloned().collect()
    }

    #[test]
    fn numbers_are_seeded_and_in_range() {
        let graph = r#"{ "nodes": [
            { "id": "a", "op": "random_numbers", "inputs": { "count": 500, "min": 5, "max": -3, "seed": 7 } },
            { "id": "i", "op": "random_numbers", "inputs": { "count": 3000, "min": 1.5, "max": 4.5, "integers": true } }
        ], "wires": [], "outputs": ["a.values", "i.values"] }"#;
        let out = run(graph);
        let a = items(&out, "a.values");
        assert_eq!(a.len(), 500);
        assert!(a.iter().all(|v| (-3.0..5.0).contains(&v.as_number().unwrap())));
        assert_eq!(items(&run(graph), "a.values"), a);
        let i: Vec<i64> = items(&out, "i.values").iter().map(|v| v.as_int().unwrap()).collect();
        for k in 2..=4 {
            assert!(i.iter().filter(|&&x| x == k).count() > 900, "{k}");
        }
        assert!(i.iter().all(|x| (2..=4).contains(x)));
        // Pinned: a change here changes every seeded design.
        assert_eq!(a[0].as_number().unwrap(), 3.744_074_599_524_085);
    }

    #[test]
    fn points_vectors_jitter() {
        let out = run(r#"{ "nodes": [
            { "id": "p", "op": "random_points", "inputs": { "count": 200, "corner_a": [2, 2, 0], "corner_b": [0, 0, 1] } },
            { "id": "v", "op": "random_vectors", "inputs": { "count": 200, "min_length": 1, "max_length": 2 } },
            { "id": "f", "op": "random_vectors", "inputs": { "count": 50, "flat": true } },
            { "id": "g", "op": "grid_2d", "inputs": { "count_x": 5, "count_y": 5 } },
            { "id": "j", "op": "jitter_points", "inputs": { "distance": 0.25 } }
        ], "wires": [ { "from": "g.points", "to": "j.points" } ],
        "outputs": ["p.points", "v.vectors", "f.vectors", "g.points", "j.points", "j.moves"] }"#);
        for v in items(&out, "p.points") {
            let p = v.as_point().unwrap();
            assert!((0.0..2.0).contains(&p.x) && (0.0..2.0).contains(&p.y) && (0.0..1.0).contains(&p.z));
        }
        for v in items(&out, "v.vectors") {
            let l = v.as_vector().unwrap().length();
            assert!((1.0 - 1e-12..=2.0 + 1e-12).contains(&l), "{l}");
        }
        for v in items(&out, "f.vectors") {
            let d = v.as_vector().unwrap();
            assert_eq!(d.z, 0.0);
            assert!((d.length() - 1.0).abs() < 1e-12);
        }
        let grid = items(&out, "g.points");
        let moved = items(&out, "j.points");
        let moves = items(&out, "j.moves");
        assert_eq!(grid.len(), moved.len());
        for ((g, m), d) in grid.iter().zip(&moved).zip(&moves) {
            let (g, m, d) = (g.as_point().unwrap(), m.as_point().unwrap(), d.as_vector().unwrap());
            assert!(d.length() <= 0.25);
            assert!((g + d - m).length() < 1e-12);
        }
    }

    #[test]
    fn populate_mesh_on_a_box() {
        let out = run(r#"{ "nodes": [
            { "id": "b", "op": "box", "inputs": { "size_x": 2, "size_y": 2, "size_z": 2 } },
            { "id": "p", "op": "populate_mesh", "inputs": { "count": 300, "seed": 3 } }
        ], "wires": [ { "from": "b.mesh", "to": "p.mesh" } ], "outputs": ["p.points", "p.normals"] }"#);
        let pts = items(&out, "p.points");
        assert_eq!(pts.len(), 300);
        for (p, n) in pts.iter().zip(items(&out, "p.normals")) {
            let (p, n) = (p.as_point().unwrap(), n.as_vector().unwrap());
            // On the box surface: one coordinate at ±1 (box centred on its centre point).
            let on_face = [p.x, p.y, p.z].iter().any(|c| (c.abs() - 1.0).abs() < 1e-9);
            assert!(on_face, "{p}");
            assert!((n.length() - 1.0).abs() < 1e-9);
        }
    }
}
