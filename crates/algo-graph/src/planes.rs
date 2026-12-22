//! Planes, and the moves that need one or work on any kind of geometry: mirror, orient and polar
//! array. The work is done by `algo_core::plane`.

use std::collections::BTreeMap;

use algo_core::{CoreError, DataTree, Plane, RigidMove, Value, ValueType};
use serde_json::json;

use crate::lists::whole;
use crate::loops::history_weight;
use crate::nodes::require_count;
use crate::registry::{
    NodeMeta, NodeOp, ParamAccess, PortSpec, eval_generator_node, eval_item_node, eval_item_node_multi, optional_port,
    out_port, port,
};

type Outputs = BTreeMap<String, DataTree<Value>>;

const GEOMETRY: &str = "Points, vectors, planes, curves, meshes or B-Rep solids, of any mix. A typed-in point is written [[x, y, z]]";

fn geometry_port() -> PortSpec {
    port("geometry", ValueType::Any, ParamAccess::Item, None, GEOMETRY)
}

/// The ports of `all` a graph gives a value for, so an optional port can be left unwired.
pub(crate) fn wired<'a>(inputs: &Outputs, all: &[&'a str]) -> Vec<&'a str> {
    all.iter().copied().filter(|p| inputs.get(*p).is_some_and(|t| t.item_count() > 0)).collect()
}

pub(crate) struct PlaneNode;
impl NodeOp for PlaneNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "plane".into(),
            category: "plane".into(),
            description: "A plane through `origin` square to `normal`, for placing parts with `orient`, mirroring, arcs and offsets. Its x and y axes lie in the plane; on a sloping or upright plane without an `x_axis`, x runs level and y points up. World planes can also be typed straight into any plane input as \"XY\", \"XZ\" or \"YZ\".".into(),
            inputs: vec![
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Point the plane passes through; its own zero"),
                port("normal", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Direction square to the plane"),
                optional_port("x_axis", ValueType::Vector, ParamAccess::Item, "Direction of the plane's x axis (only its part along the plane counts)"),
            ],
            outputs: vec![out_port("plane", ValueType::Plane, "The plane")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let mut ports = vec!["origin", "normal"];
        ports.extend(wired(inputs, &["x_axis"]));
        eval_item_node(inputs, &ports, "plane", |row| {
            let x_axis = row.get(2).map(|v| v.as_vector()).transpose()?;
            Ok(Value::Plane(Plane::new(row[0].as_point()?, row[1].as_vector()?, x_axis)?))
        })
    }
}

pub(crate) struct Plane3PtNode;
impl NodeOp for Plane3PtNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "plane_3pt".into(),
            category: "plane".into(),
            description: "A plane through three points: its origin, a point its x axis runs through, and a point on the side its y axis points to.".into(),
            inputs: vec![
                port("origin", ValueType::Point, ParamAccess::Item, None, "The plane's origin"),
                port("x_point", ValueType::Point, ParamAccess::Item, None, "A point along the x axis"),
                port("y_point", ValueType::Point, ParamAccess::Item, None, "A point on the y side, not on the line through the other two"),
            ],
            outputs: vec![out_port("plane", ValueType::Plane, "The plane")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["origin", "x_point", "y_point"], "plane", |row| {
            Ok(Value::Plane(Plane::from_points(row[0].as_point()?, row[1].as_point()?, row[2].as_point()?)?))
        })
    }
}

pub(crate) struct PlanePartsNode;
impl NodeOp for PlanePartsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "plane_parts".into(),
            category: "plane".into(),
            description: "Take a plane apart into its origin, unit axes and normal.".into(),
            inputs: vec![port("plane", ValueType::Plane, ParamAccess::Item, None, "A plane")],
            outputs: vec![
                out_port("origin", ValueType::Point, "Origin"),
                out_port("x_axis", ValueType::Vector, "Unit x axis"),
                out_port("y_axis", ValueType::Vector, "Unit y axis"),
                out_port("normal", ValueType::Vector, "Unit normal"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node_multi(inputs, &["plane"], &["origin", "x_axis", "y_axis", "normal"], |row| {
            let p = row[0].as_plane()?;
            Ok(vec![Value::Point(p.origin()), Value::Vector(p.x_axis()), Value::Vector(p.y_axis()), Value::Vector(p.normal())])
        })
    }
}

pub(crate) struct MirrorNode;
impl NodeOp for MirrorNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "mirror".into(),
            category: "transform".into(),
            description: "Mirror any geometry across a plane. The result is the mirrored copy alone: join it with the original through `merge_lists` to keep both halves. Meshes and solids keep facing outward, and solids stay exact.".into(),
            inputs: vec![
                geometry_port(),
                port("plane", ValueType::Plane, ParamAccess::Item, Some(json!("YZ")), "Mirror plane. \"YZ\" swaps left and right, \"XZ\" front and back, \"XY\" top and bottom"),
            ],
            outputs: vec![out_port("geometry", ValueType::Any, "The mirrored copy")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["geometry", "plane"], "geometry", |row| {
            RigidMove::mirror(row[1].as_plane()?).value(row[0])
        })
    }
}

pub(crate) struct OrientNode;
impl NodeOp for OrientNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "orient".into(),
            category: "transform".into(),
            description: "Carry any geometry from one plane to another, keeping its size: what sat at the origin of `from`, along its axes, ends up the same way on `to`. Draw a part once on the ground at [0, 0, 0] and give a list of planes to place a copy on each.".into(),
            inputs: vec![
                geometry_port(),
                port("from", ValueType::Plane, ParamAccess::Item, Some(json!("XY")), "Plane the geometry was drawn on"),
                port("to", ValueType::Plane, ParamAccess::Item, None, "Plane to place it on"),
            ],
            outputs: vec![out_port("geometry", ValueType::Any, "The placed copy")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["geometry", "from", "to"], "geometry", |row| {
            RigidMove::between(row[1].as_plane()?, row[2].as_plane()?).value(row[0])
        })
    }
}

/// Largest array, counted in the points, vertices and faces of all copies together, so a huge
/// count stops with an error before it runs out of memory.
const MAX_ARRAY_SIZE: usize = 20_000_000;

pub(crate) struct PolarArrayNode;
impl NodeOp for PolarArrayNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "polar_array".into(),
            category: "transform".into(),
            description: "Copies of any geometry turned evenly around an axis: spokes, bolt holes, columns of a round hall. The original is the first copy. Over a full 360 degrees the copies are 360 / count apart; over a smaller `angle_deg` the last copy sits exactly at that angle. Several items each get their own branch of copies.".into(),
            inputs: vec![
                geometry_port(),
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Point the axis passes through"),
                port("axis", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Axis to turn around"),
                port("count", ValueType::Int, ParamAccess::Item, Some(json!(6)), "Number of copies, the original included"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(360.0)), "Angle to fill, from -360 to 360; counter-clockwise when the axis points at you"),
            ],
            outputs: vec![out_port("geometry", ValueType::Any, "The copies, in order")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_generator_node(inputs, &["geometry", "center", "axis", "count", "angle_deg"], "geometry", |row| {
            let count = require_count(whole(row[3], "polar_array count")?, "polar_array count")?;
            if history_weight(row[0]).saturating_mul(count) > MAX_ARRAY_SIZE {
                return Err(CoreError::InvalidParameter(format!(
                    "{count} copies of this geometry would hold more than {MAX_ARRAY_SIZE} points, vertices and faces; use fewer copies or a coarser mesh"
                )));
            }
            let fill = row[4].as_number()?;
            if !(-360.0..=360.0).contains(&fill) {
                return Err(CoreError::InvalidParameter(format!("polar_array angle_deg must be from -360 to 360, got {fill}")));
            }
            let gaps = if fill.abs() == 360.0 { count } else { count.saturating_sub(1) }.max(1) as f64;
            (0..count)
                .map(|i| {
                    let turn = RigidMove::rotation(row[1].as_point()?, row[2].as_vector()?, fill * i as f64 / gaps)?;
                    let copy = turn.value(row[0])?;
                    Ok(if i == 0 { row[0].clone() } else { copy })
                })
                .collect()
        })
    }
}
