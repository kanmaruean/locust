//! Arc and curve-offset nodes. The work is done by `algo_core::arc` and `algo_core::curve_offset`.

use std::collections::BTreeMap;

use algo_core::{Arc, CoreError, Corners, DataTree, Value, ValueType, offset_curve};
use serde_json::json;

use crate::lists::whole;
use crate::nodes::require_count;
use crate::planes::wired;
use crate::registry::{
    NodeMeta, NodeOp, OutputPortSpec, ParamAccess, PortSpec, eval_generator_node, eval_item_node, eval_item_node_multi,
    optional_port, out_port, port,
};

type Outputs = BTreeMap<String, DataTree<Value>>;

fn segments_port() -> PortSpec {
    port("segments", ValueType::Int, ParamAccess::Item, Some(json!(32)), "Number of straight pieces the arc is drawn with; every point lies on the true circle")
}

fn drawn(arc: &Arc, segments: &Value) -> Result<Value, CoreError> {
    let segments = require_count(whole(segments, "arc segments")?, "arc segments")?;
    Ok(Value::Curve(arc.polyline(segments)?))
}

pub(crate) struct ArcNode;
impl NodeOp for ArcNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "arc".into(),
            category: "curve".into(),
            description: "A circular arc around the origin of `plane`, starting at `start_angle_deg` from the plane's x axis and sweeping `sweep_angle_deg` on (negative = clockwise). A sweep of 360 gives a closed circle.".into(),
            inputs: vec![
                port("plane", ValueType::Plane, ParamAccess::Item, Some(json!("XY")), "Plane to draw on; its origin is the center"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Radius (> 0)"),
                port("start_angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Where the arc starts, in degrees from the x axis toward the y axis"),
                port("sweep_angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(180.0)), "How far it goes from there, from -360 to 360 degrees"),
                segments_port(),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "The arc (closed for a full circle)")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_item_node(inputs, &["plane", "radius", "start_angle_deg", "sweep_angle_deg", "segments"], "curve", |row| {
            let arc = Arc::on_plane(row[0].as_plane()?, row[1].as_number()?, row[2].as_number()?, row[3].as_number()?)?;
            drawn(&arc, row[4])
        })
    }
}

fn found_circle() -> Vec<OutputPortSpec> {
    vec![
        out_port("curve", ValueType::Curve, "The arc"),
        out_port("center", ValueType::Point, "Center of its circle"),
        out_port("radius", ValueType::Number, "Its radius"),
    ]
}

fn eval_found(
    inputs: &Outputs,
    ports: &[&str; 4],
    f: impl Fn(&[&Value]) -> Result<Arc, CoreError>,
) -> Result<Outputs, CoreError> {
    eval_item_node_multi(inputs, ports, &["curve", "center", "radius"], |row| {
        let arc = f(row)?;
        Ok(vec![drawn(&arc, row[3])?, Value::Point(arc.center), Value::Number(arc.radius)])
    })
}

pub(crate) struct Arc3PtNode;
impl NodeOp for Arc3PtNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "arc_3pt".into(),
            category: "curve".into(),
            description: "The circular arc from `start` through `through` to `end`. Three points on one line are an error.".into(),
            inputs: vec![
                port("start", ValueType::Point, ParamAccess::Item, None, "Start point"),
                port("through", ValueType::Point, ParamAccess::Item, None, "Any point on the arc between the ends"),
                port("end", ValueType::Point, ParamAccess::Item, None, "End point"),
                segments_port(),
            ],
            outputs: found_circle(),
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_found(inputs, &["start", "through", "end", "segments"], |row| {
            Arc::through(row[0].as_point()?, row[1].as_point()?, row[2].as_point()?)
        })
    }
}

pub(crate) struct ArcTangentNode;
impl NodeOp for ArcTangentNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "arc_tangent".into(),
            category: "curve".into(),
            description: "The circular arc that leaves `start` along `direction` and ends at `end`, for running smoothly on from a line. An `end` straight ahead or behind is an error.".into(),
            inputs: vec![
                port("start", ValueType::Point, ParamAccess::Item, None, "Start point"),
                port("direction", ValueType::Vector, ParamAccess::Item, None, "Direction the arc sets off in"),
                port("end", ValueType::Point, ParamAccess::Item, None, "End point"),
                segments_port(),
            ],
            outputs: found_circle(),
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        eval_found(inputs, &["start", "direction", "end", "segments"], |row| {
            Arc::tangent(row[0].as_point()?, row[1].as_vector()?, row[2].as_point()?)
        })
    }
}

pub(crate) struct OffsetCurveNode;
impl NodeOp for OffsetCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "offset_curve".into(),
            category: "curve".into(),
            description: "A parallel copy of a flat curve at a fixed distance: wall thickness from an outline, a setback, a frame around a panel. A closed curve grows with a positive `distance` and shrinks with a negative one, whichever way it was drawn; an open one moves to its right, seen from above, when positive and to its left when negative. Where the offset would run into itself it is trimmed, so the result never crosses itself and can be several curves (largest first). Offsetting inward past the middle is an error. Several curves or distances each get their own branch; `flatten` gives one list.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Flat curve, open or closed, in any plane"),
                port("distance", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Distance; its sign picks the side"),
                port("corners", ValueType::Text, ParamAccess::Item, Some(json!("sharp")), "Outside corners: `sharp` runs the sides on until they meet (corners under about 11 degrees are rounded), `round` draws an arc around the corner in steps of at most 10 degrees"),
                optional_port("plane", ValueType::Plane, ParamAccess::Item, "The curve's plane, needed only for a vertical line or to choose from which side an open curve's right is seen (its normal points at the viewer). Upright curves are otherwise seen from the front (-Y) or, along Y, from the right (+X)"),
            ],
            outputs: vec![out_port("curves", ValueType::Curve, "The offset curves, running the same way as the input")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let mut ports = vec!["curve", "distance", "corners"];
        ports.extend(wired(inputs, &["plane"]));
        eval_generator_node(inputs, &ports, "curves", |row| {
            let plane = row.get(3).map(|v| v.as_plane()).transpose()?;
            let corners = Corners::parse(row[2].as_text()?)?;
            let curves = offset_curve(row[0].as_curve()?, row[1].as_number()?, plane, corners)?;
            Ok(curves.into_iter().map(Value::Curve).collect())
        })
    }
}

#[cfg(test)]
#[path = "everyday_tests.rs"]
mod tests;
