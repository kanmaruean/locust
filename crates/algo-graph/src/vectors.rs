//! Vector maths, and the coordinates of points and vectors.

use std::collections::BTreeMap;

use algo_core::plane::unit;
use algo_core::{CoreError, DataTree, RigidMove, Value, ValueType};
use glam::DVec3;
use serde_json::json;

use crate::nodes::require_finite;
use crate::planes::wired;
use crate::registry::{
    NodeMeta, NodeOp, ParamAccess, PortSpec, eval_item_node, eval_item_node_multi, optional_port, out_port, port,
};

type Outputs = BTreeMap<String, DataTree<Value>>;

fn vector_in(name: &str, description: &str) -> PortSpec {
    port(name, ValueType::Vector, ParamAccess::Item, None, description)
}

fn meta(op: &str, description: &str, inputs: Vec<PortSpec>, output: (&str, ValueType, &str)) -> NodeMeta {
    NodeMeta {
        op: op.into(),
        category: "vector".into(),
        description: description.into(),
        inputs,
        outputs: vec![out_port(output.0, output.1, output.2)],
    }
}

fn vector(v: DVec3) -> Result<Value, CoreError> {
    if v.is_finite() { Ok(Value::Vector(v)) } else { Err(CoreError::NonFiniteCoordinate { context: "vector result" }) }
}

pub(crate) struct VectorAddNode;
impl NodeOp for VectorAddNode {
    fn meta(&self) -> NodeMeta {
        meta(
            "vector_add",
            "Add two vectors (`a + b`).",
            vec![vector_in("a", "First vector"), vector_in("b", "Second vector")],
            ("vector", ValueType::Vector, "The sum"),
        )
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["a", "b"], "vector", |row| vector(row[0].as_vector()? + row[1].as_vector()?))
    }
}

pub(crate) struct VectorSubNode;
impl NodeOp for VectorSubNode {
    fn meta(&self) -> NodeMeta {
        meta(
            "vector_sub",
            "Subtract two vectors (`a - b`). For the step from one point to another use `vector_between`.",
            vec![vector_in("a", "First vector"), vector_in("b", "Vector to take away")],
            ("vector", ValueType::Vector, "The difference"),
        )
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["a", "b"], "vector", |row| vector(row[0].as_vector()? - row[1].as_vector()?))
    }
}

pub(crate) struct VectorScaleNode;
impl NodeOp for VectorScaleNode {
    fn meta(&self) -> NodeMeta {
        meta(
            "vector_scale",
            "Multiply a vector by a number: -1 turns it around, a `series` of factors gives the steps of a row of copies.",
            vec![
                vector_in("vector", "Vector to scale"),
                port("factor", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Multiplier"),
            ],
            ("vector", ValueType::Vector, "The scaled vector"),
        )
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["vector", "factor"], "vector", |row| vector(row[0].as_vector()? * row[1].as_number()?))
    }
}

pub(crate) struct VectorBetweenNode;
impl NodeOp for VectorBetweenNode {
    fn meta(&self) -> NodeMeta {
        meta(
            "vector_between",
            "The vector from point `from` to point `to` (`to - from`).",
            vec![
                port("from", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Start point"),
                port("to", ValueType::Point, ParamAccess::Item, None, "End point"),
            ],
            ("vector", ValueType::Vector, "The step from one to the other"),
        )
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["from", "to"], "vector", |row| vector(row[1].as_point()? - row[0].as_point()?))
    }
}

pub(crate) struct VectorUnitNode;
impl NodeOp for VectorUnitNode {
    fn meta(&self) -> NodeMeta {
        meta(
            "vector_unit",
            "Give a vector a set `length`, keeping its direction: 1 for a unit vector. A vector of zero length is an error, since it has no direction.",
            vec![
                vector_in("vector", "Vector whose direction to keep"),
                port("length", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "New length (negative turns it around)"),
            ],
            ("vector", ValueType::Vector, "The vector at that length"),
        )
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["vector", "length"], "vector", |row| {
            vector(unit(row[0].as_vector()?, "`vector`")? * row[1].as_number()?)
        })
    }
}

pub(crate) struct VectorLengthNode;
impl NodeOp for VectorLengthNode {
    fn meta(&self) -> NodeMeta {
        meta(
            "vector_length",
            "The length of a vector.",
            vec![vector_in("vector", "Vector to measure")],
            ("length", ValueType::Number, "Its length"),
        )
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["vector"], "length", |row| {
            Ok(Value::Number(require_finite(row[0].as_vector()?.length(), "vector_length result")?))
        })
    }
}

pub(crate) struct VectorDotNode;
impl NodeOp for VectorDotNode {
    fn meta(&self) -> NodeMeta {
        meta(
            "vector_dot",
            "Dot product of two vectors: 0 when they are square to each other, positive when they point the same way. With a unit vector as `b`, it is how far `a` reaches along `b`.",
            vec![vector_in("a", "First vector"), vector_in("b", "Second vector")],
            ("result", ValueType::Number, "`a · b`"),
        )
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["a", "b"], "result", |row| {
            Ok(Value::Number(require_finite(row[0].as_vector()?.dot(row[1].as_vector()?), "vector_dot result")?))
        })
    }
}

pub(crate) struct VectorCrossNode;
impl NodeOp for VectorCrossNode {
    fn meta(&self) -> NodeMeta {
        meta(
            "vector_cross",
            "Cross product of two vectors: a vector square to both (right-hand rule: x × y = z), as long as the area they span. Zero when they are parallel.",
            vec![vector_in("a", "First vector"), vector_in("b", "Second vector")],
            ("vector", ValueType::Vector, "`a × b`"),
        )
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["a", "b"], "vector", |row| vector(row[0].as_vector()?.cross(row[1].as_vector()?)))
    }
}

pub(crate) struct VectorAngleNode;
impl NodeOp for VectorAngleNode {
    fn meta(&self) -> NodeMeta {
        meta(
            "vector_angle",
            "Angle between two vectors in degrees, from 0 to 180. With `normal` wired, the turn from `a` to `b` counter-clockwise around it, from 0 to 360 (e.g. a direction's bearing in plan with `a` = [1, 0, 0] and `normal` = [0, 0, 1]).",
            vec![
                vector_in("a", "First vector"),
                vector_in("b", "Second vector"),
                optional_port("normal", ValueType::Vector, ParamAccess::Item, "Axis to measure the turn around; the vectors are flattened square to it first"),
            ],
            ("angle_deg", ValueType::Number, "The angle in degrees"),
        )
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let mut ports = vec!["a", "b"];
        ports.extend(wired(inputs, &["normal"]));
        eval_item_node(inputs, &ports, "angle_deg", |row| {
            let (a, b) = (unit(row[0].as_vector()?, "`a`")?, unit(row[1].as_vector()?, "`b`")?);
            let Some(normal) = row.get(2) else {
                return Ok(Value::Number(a.cross(b).length().atan2(a.dot(b)).to_degrees()));
            };
            let n = unit(normal.as_vector()?, "`normal`")?;
            let flat = |v: DVec3, name: &str| {
                let f = v - n * v.dot(n);
                if f.length() < 1e-9 {
                    return Err(CoreError::InvalidParameter(format!("`{name}` is parallel to `normal`, so it has no direction around it")));
                }
                Ok(f)
            };
            let (a, b) = (flat(a, "a")?, flat(b, "b")?);
            let turn = a.cross(b).dot(n).atan2(a.dot(b)).to_degrees();
            // A hair below zero would round up to a full turn.
            Ok(Value::Number(if turn < 0.0 { (turn + 360.0) % 360.0 } else { turn }))
        })
    }
}

pub(crate) struct VectorRotateNode;
impl NodeOp for VectorRotateNode {
    fn meta(&self) -> NodeMeta {
        meta(
            "vector_rotate",
            "Turn a vector around an axis by `angle_deg` degrees, counter-clockwise when the axis points at you.",
            vec![
                vector_in("vector", "Vector to turn"),
                port("axis", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Axis to turn around"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(90.0)), "Angle in degrees"),
            ],
            ("vector", ValueType::Vector, "The turned vector"),
        )
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["vector", "axis", "angle_deg"], "vector", |row| {
            let turn = RigidMove::rotation(DVec3::ZERO, row[1].as_vector()?, row[2].as_number()?)?;
            vector(turn.direction(row[0].as_vector()?))
        })
    }
}

pub(crate) struct CoordinatesNode;
impl NodeOp for CoordinatesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "coordinates".into(),
            category: "point".into(),
            description: "The x, y and z numbers of points or vectors (the opposite of `point` and `vector`): sort points by height, or make a value depend on where a point is.".into(),
            inputs: vec![port("value", ValueType::Any, ParamAccess::Item, None, "Points or vectors. A typed-in point is written [[x, y, z]]")],
            outputs: vec![
                out_port("x", ValueType::Number, "X"),
                out_port("y", ValueType::Number, "Y"),
                out_port("z", ValueType::Number, "Z"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node_multi(inputs, &["value"], &["x", "y", "z"], |row| match row[0] {
            Value::Point(p) | Value::Vector(p) => Ok(p.to_array().map(Value::Number).to_vec()),
            other => Err(CoreError::TypeMismatch {
                expected: "point or vector (a typed-in point is written [[x, y, z]])".into(),
                actual: other.value_type().to_string(),
            }),
        })
    }
}
