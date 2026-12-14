use std::collections::BTreeMap;

use algo_core::{
    Brep, CoreError, CsgOp, DataPath, DataTree, Mesh, Polyline, SpaceTrussSpec, Value, ValueType,
    color_mesh_by_curves, csg, multipipe_radii, space_truss_dish, zip_longest,
};
use glam::DVec3;
use serde_json::json;

use crate::registry::{
    NodeMeta, NodeOp, NodeRegistry, ParamAccess, eval_generator_node, eval_item_node,
    eval_list_node, out_port, port,
};

/// Build the default node registry containing all standard Grasshopper-inspired operators.
pub fn default_registry() -> NodeRegistry {
    let mut reg = NodeRegistry::new();

    // Lists & DataTree
    reg.register(SeriesNode);
    reg.register(RangeNode);
    reg.register(FlattenNode);
    reg.register(GraftNode);
    reg.register(ListItemNode);
    reg.register(MergeListsNode);

    // Math
    reg.register(MathAddNode);
    reg.register(MathMulNode);
    reg.register(MathSinNode);
    reg.register(MathCosNode);
    reg.register(RemapNode);

    // Points & Vectors
    reg.register(PointNode);
    reg.register(VectorNode);
    reg.register(Grid2DNode);
    reg.register(DistanceNode);
    reg.register(PointOffsetNode);

    // Curves (Polylines & Splines)
    reg.register(PolygonNode);
    reg.register(RectangleNode);
    reg.register(PolylineNode);
    reg.register(LineNode);
    reg.register(BezierCurveNode);
    reg.register(BSplineCurveNode);
    reg.register(SpaceTrussDishNode);
    reg.register(MoveCurveNode);
    reg.register(RotateCurveNode);
    reg.register(ScaleCurveNode);

    // Meshes, Subdivision, MultiPipe & CSG Booleans
    reg.register(BoxNode);
    reg.register(CylinderNode);
    reg.register(SphereNode);
    reg.register(ExtrudeNode);
    reg.register(LoftNode);
    reg.register(MultiPipeNode);
    reg.register(ColorByCurvesNode);
    reg.register(MoveMeshNode);
    reg.register(RotateMeshNode);
    reg.register(ScaleMeshNode);
    reg.register(MergeMeshNode);
    reg.register(SubdivideMeshNode);
    reg.register(SmoothMeshNode);
    reg.register(CsgUnionNode);
    reg.register(CsgDifferenceNode);
    reg.register(CsgIntersectionNode);

    // Exact NURBS B-Rep CAD Solids (STEP AP214/AP242 compatible)
    reg.register(BrepBoxNode);
    reg.register(BrepCylinderNode);
    reg.register(BrepSphereNode);
    reg.register(BrepExtrudeNode);
    reg.register(BrepRevolveNode);
    reg.register(BrepLoftNode);
    reg.register(BrepPipeNode);
    reg.register(MoveBrepNode);
    reg.register(RotateBrepNode);
    reg.register(ScaleBrepNode);
    reg.register(BrepUnionNode);
    reg.register(BrepDifferenceNode);
    reg.register(BrepIntersectionNode);
    reg.register(BrepToMeshNode);

    reg
}

const MAX_GENERATED_ITEMS: usize = 1_000_000;

fn require_non_negative_usize(val: i64, label: &str) -> Result<usize, CoreError> {
    usize::try_from(val).map_err(|_| {
        CoreError::InvalidParameter(format!("{label} must be >= 0, got {val}"))
    })
}

fn require_bounded_count(count: usize, label: &str) -> Result<usize, CoreError> {
    if count > MAX_GENERATED_ITEMS {
        return Err(CoreError::InvalidParameter(format!(
            "{label} ({count}) exceeds safety limit ({MAX_GENERATED_ITEMS})"
        )));
    }
    Ok(count)
}

/// A non-negative count that is also capped at `MAX_GENERATED_ITEMS`, so a huge input
/// returns an error instead of aborting the process on allocation.
fn require_count(val: i64, label: &str) -> Result<usize, CoreError> {
    require_bounded_count(require_non_negative_usize(val, label)?, label)
}

/// Cap the product of two counts (e.g. a grid of `a * b` cells), rejecting overflow.
fn require_bounded_product(a: usize, b: usize, label: &str) -> Result<usize, CoreError> {
    let total = a
        .checked_mul(b)
        .ok_or_else(|| CoreError::InvalidParameter(format!("{label} overflowed ({a} x {b})")))?;
    require_bounded_count(total, label)
}

fn require_input<'a>(
    inputs: &'a BTreeMap<String, DataTree<Value>>,
    name: &str,
) -> Result<&'a DataTree<Value>, CoreError> {
    inputs
        .get(name)
        .ok_or_else(|| CoreError::InvalidParameter(format!("missing input port '{name}'")))
}

fn require_finite(val: f64, context: &'static str) -> Result<f64, CoreError> {
    if !val.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context });
    }
    Ok(val)
}

// ============================================================================
// Lists & DataTree
// ============================================================================

struct SeriesNode;
impl NodeOp for SeriesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "series".into(),
            category: "list".into(),
            description: "Generate an arithmetic series of `count` numbers starting at `start` with increment `step`.".into(),
            inputs: vec![
                port("start", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "First number in the series"),
                port("step", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Increment between consecutive values"),
                port("count", ValueType::Int, ParamAccess::Item, Some(json!(10)), "Number of values to generate"),
            ],
            outputs: vec![out_port("values", ValueType::Number, "Generated arithmetic series")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_generator_node(inputs, &["start", "step", "count"], "values", |row| {
            let start = require_finite(row[0].as_number()?, "series start")?;
            let step = require_finite(row[1].as_number()?, "series step")?;
            let count = require_bounded_count(
                require_non_negative_usize(row[2].as_int()?, "series count")?,
                "series count",
            )?;
            let mut out = Vec::with_capacity(count);
            for i in 0..count {
                let v = require_finite(start + step * (i as f64), "series value")?;
                out.push(Value::Number(v));
            }
            Ok(out)
        })
    }
}

struct RangeNode;
impl NodeOp for RangeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "range".into(),
            category: "list".into(),
            description: "Generate `steps + 1` evenly spaced numbers from `start` to `end` inclusive.".into(),
            inputs: vec![
                port("start", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Start of numeric domain"),
                port("end", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "End of numeric domain"),
                port("steps", ValueType::Int, ParamAccess::Item, Some(json!(10)), "Number of subdivisions (>= 1)"),
            ],
            outputs: vec![out_port("values", ValueType::Number, "Generated evenly spaced values")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_generator_node(inputs, &["start", "end", "steps"], "values", |row| {
            let start = require_finite(row[0].as_number()?, "range start")?;
            let end = require_finite(row[1].as_number()?, "range end")?;
            let steps = require_bounded_count(
                require_non_negative_usize(row[2].as_int()?, "range steps")?,
                "range steps",
            )?;
            if steps == 0 {
                return Err(CoreError::InvalidParameter("range steps must be >= 1".into()));
            }
            let mut out = Vec::with_capacity(steps + 1);
            for i in 0..=steps {
                let t = (i as f64) / (steps as f64);
                let v = require_finite(start + (end - start) * t, "range value")?;
                out.push(Value::Number(v));
            }
            Ok(out)
        })
    }
}

struct FlattenNode;
impl NodeOp for FlattenNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "flatten".into(),
            category: "tree".into(),
            description: "Flatten all DataTree branches into a single root list `{0}`.".into(),
            inputs: vec![port("data", ValueType::Any, ParamAccess::Tree, None, "Input DataTree")],
            outputs: vec![out_port("data", ValueType::Any, "Flattened DataTree")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let tree = inputs
            .get("data")
            .ok_or_else(|| CoreError::InvalidParameter("missing input 'data'".into()))?;
        let mut out = BTreeMap::new();
        out.insert("data".into(), tree.flatten());
        Ok(out)
    }
}

struct GraftNode;
impl NodeOp for GraftNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "graft".into(),
            category: "tree".into(),
            description: "Place every item into its own child DataTree branch `{path;index}`.".into(),
            inputs: vec![port("data", ValueType::Any, ParamAccess::Tree, None, "Input DataTree")],
            outputs: vec![out_port("data", ValueType::Any, "Grafted DataTree")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let tree = inputs
            .get("data")
            .ok_or_else(|| CoreError::InvalidParameter("missing input 'data'".into()))?;
        let mut out = BTreeMap::new();
        out.insert("data".into(), tree.graft());
        Ok(out)
    }
}

struct ListItemNode;
impl NodeOp for ListItemNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "list_item".into(),
            category: "list".into(),
            description: "Retrieve an item from each list branch at `index` (optionally wrapping around).".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, "List branch to index"),
                port("index", ValueType::Int, ParamAccess::Item, Some(json!(0)), "Zero-based item index"),
                port("wrap", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Wrap out-of-bounds indices modulo list length"),
            ],
            outputs: vec![out_port("item", ValueType::Any, "Selected item(s)")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "list", &["index", "wrap"], "item", |list, row| {
            if list.is_empty() {
                return Ok(Vec::new());
            }
            let raw_idx = row[0].as_int()?;
            let wrap = row[1].as_bool()?;
            let len = list.len() as i64;
            let idx = if wrap {
                raw_idx.rem_euclid(len) as usize
            } else if raw_idx >= 0 && raw_idx < len {
                raw_idx as usize
            } else {
                return Err(CoreError::InvalidParameter(format!(
                    "list index {raw_idx} out of bounds for length {len} with wrap=false"
                )));
            };
            Ok(vec![list[idx].clone()])
        })
    }
}

struct MergeListsNode;
impl NodeOp for MergeListsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "merge_lists".into(),
            category: "list".into(),
            description: "Concatenate two lists (`a` followed by `b`) branch-by-branch.".into(),
            inputs: vec![
                port("a", ValueType::Any, ParamAccess::List, None, "First list"),
                port("b", ValueType::Any, ParamAccess::List, None, "Second list"),
            ],
            outputs: vec![out_port("list", ValueType::Any, "Concatenated list")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let a = require_input(inputs, "a")?;
        let b = require_input(inputs, "b")?;
        // Branch matching yields nothing when either side has no branches at all
        // (e.g. `graft` of an empty list), which would silently drop the other list.
        if a.branch_count() == 0 || b.branch_count() == 0 {
            let other = if a.branch_count() == 0 { b } else { a };
            let mut out = BTreeMap::new();
            out.insert("list".into(), other.clone());
            return Ok(out);
        }
        let mut out_tree = DataTree::new();
        for (path, slices) in DataTree::match_branches(&[a, b]) {
            let mut combined = Vec::with_capacity(slices[0].len() + slices[1].len());
            combined.extend_from_slice(slices[0]);
            combined.extend_from_slice(slices[1]);
            out_tree.insert_branch(path, combined);
        }
        let mut out = BTreeMap::new();
        out.insert("list".into(), out_tree);
        Ok(out)
    }
}

// ============================================================================
// Math
// ============================================================================

struct MathAddNode;
impl NodeOp for MathAddNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "math_add".into(),
            category: "math".into(),
            description: "Add two numbers (`a + b`).".into(),
            inputs: vec![
                port("a", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "First operand"),
                port("b", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Second operand"),
            ],
            outputs: vec![out_port("result", ValueType::Number, "Sum `a + b`")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "result", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_number()? + row[1].as_number()?,
                "math_add result",
            )?))
        })
    }
}

struct MathMulNode;
impl NodeOp for MathMulNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "math_mul".into(),
            category: "math".into(),
            description: "Multiply two numbers (`a * b`).".into(),
            inputs: vec![
                port("a", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "First operand"),
                port("b", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Second operand"),
            ],
            outputs: vec![out_port("result", ValueType::Number, "Product `a * b`")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "result", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_number()? * row[1].as_number()?,
                "math_mul result",
            )?))
        })
    }
}

struct MathSinNode;
impl NodeOp for MathSinNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "math_sin".into(),
            category: "math".into(),
            description: "Compute `sin(radians)`.".into(),
            inputs: vec![port("radians", ValueType::Number, ParamAccess::Item, None, "Angle in radians")],
            outputs: vec![out_port("result", ValueType::Number, "Sine value in [-1, 1]")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["radians"], "result", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_number()?.sin(),
                "math_sin result",
            )?))
        })
    }
}

struct MathCosNode;
impl NodeOp for MathCosNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "math_cos".into(),
            category: "math".into(),
            description: "Compute `cos(radians)`.".into(),
            inputs: vec![port("radians", ValueType::Number, ParamAccess::Item, None, "Angle in radians")],
            outputs: vec![out_port("result", ValueType::Number, "Cosine value in [-1, 1]")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["radians"], "result", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_number()?.cos(),
                "math_cos result",
            )?))
        })
    }
}

struct RemapNode;
impl NodeOp for RemapNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "remap".into(),
            category: "math".into(),
            description: "Remap a list of numbers from its own [min, max] bounds into `[target_min, target_max]`.".into(),
            inputs: vec![
                port("values", ValueType::Number, ParamAccess::List, None, "Numbers to remap"),
                port("target_min", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Output value for source minimum"),
                port("target_max", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Output value for source maximum"),
            ],
            outputs: vec![out_port("values", ValueType::Number, "Remapped numbers")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "values", &["target_min", "target_max"], "values", |list, row| {
            if list.is_empty() {
                return Ok(Vec::new());
            }
            let t_min = row[0].as_number()?;
            let t_max = row[1].as_number()?;
            let nums: Vec<f64> = list
                .iter()
                .map(Value::as_number)
                .collect::<Result<_, _>>()?;
            let s_min = nums.iter().copied().fold(f64::INFINITY, f64::min);
            let s_max = nums.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let span = require_finite(s_max - s_min, "remap source range")?;
            let t_span = require_finite(t_max - t_min, "remap target range")?;
            nums.into_iter()
                .map(|v| {
                    let t = if span.abs() <= 1e-12 {
                        0.5
                    } else {
                        (v - s_min) / span
                    };
                    require_finite(t_min + t_span * t, "remap value").map(Value::Number)
                })
                .collect()
        })
    }
}

// ============================================================================
// Points & Vectors
// ============================================================================

struct PointNode;
impl NodeOp for PointNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "point".into(),
            category: "point".into(),
            description: "Construct 3D point(s) from `(x, y, z)` coordinates.".into(),
            inputs: vec![
                port("x", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "X coordinate"),
                port("y", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Y coordinate"),
                port("z", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Z coordinate"),
            ],
            outputs: vec![out_port("point", ValueType::Point, "Constructed 3D point")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["x", "y", "z"], "point", |row| {
            Ok(Value::Point(DVec3::new(
                row[0].as_number()?,
                row[1].as_number()?,
                row[2].as_number()?,
            )))
        })
    }
}

struct VectorNode;
impl NodeOp for VectorNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "vector".into(),
            category: "vector".into(),
            description: "Construct 3D vector(s) from `(x, y, z)` components.".into(),
            inputs: vec![
                port("x", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "X component"),
                port("y", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Y component"),
                port("z", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Z component"),
            ],
            outputs: vec![out_port("vector", ValueType::Vector, "Constructed 3D vector")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["x", "y", "z"], "vector", |row| {
            Ok(Value::Vector(DVec3::new(
                row[0].as_number()?,
                row[1].as_number()?,
                row[2].as_number()?,
            )))
        })
    }
}

struct Grid2DNode;
impl NodeOp for Grid2DNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "grid_2d".into(),
            category: "point".into(),
            description: "Create a 2D XY grid of points with one DataTree branch `{0;ix}` per X column.".into(),
            inputs: vec![
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Corner origin of the grid"),
                port("count_x", ValueType::Int, ParamAccess::Item, Some(json!(5)), "Number of columns along X"),
                port("count_y", ValueType::Int, ParamAccess::Item, Some(json!(5)), "Number of rows along Y"),
                port("spacing_x", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Step distance along X"),
                port("spacing_y", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Step distance along Y"),
            ],
            outputs: vec![out_port("points", ValueType::Point, "Grid points grouped by X column")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let first = |k: &str| -> Result<&Value, CoreError> {
            require_input(inputs, k)?
                .iter_items()
                .next()
                .ok_or_else(|| CoreError::InvalidParameter(format!("grid_2d missing '{k}'")))
        };
        let origin = first("origin")?.as_point()?;
        let count_x = require_non_negative_usize(first("count_x")?.as_int()?, "grid_2d count_x")?;
        let count_y = require_non_negative_usize(first("count_y")?.as_int()?, "grid_2d count_y")?;
        let total = count_x
            .checked_mul(count_y)
            .ok_or_else(|| CoreError::InvalidParameter("grid_2d size overflowed".into()))?;
        require_bounded_count(total, "grid_2d point count")?;
        let spacing_x = require_finite(first("spacing_x")?.as_number()?, "grid_2d spacing_x")?;
        let spacing_y = require_finite(first("spacing_y")?.as_number()?, "grid_2d spacing_y")?;
        if !origin.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "grid_2d origin" });
        }

        let mut tree = DataTree::new();
        for ix in 0..count_x {
            let mut col = Vec::with_capacity(count_y);
            for iy in 0..count_y {
                let p = origin + DVec3::new((ix as f64) * spacing_x, (iy as f64) * spacing_y, 0.0);
                if !p.is_finite() {
                    return Err(CoreError::NonFiniteCoordinate { context: "grid_2d point" });
                }
                col.push(Value::Point(p));
            }
            tree.insert_branch(DataPath::new(vec![0, ix]), col);
        }

        let mut out = BTreeMap::new();
        out.insert("points".into(), tree);
        Ok(out)
    }
}

struct DistanceNode;
impl NodeOp for DistanceNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "distance".into(),
            category: "point".into(),
            description: "Euclidean distance between point `a` and point `b`.".into(),
            inputs: vec![
                port("a", ValueType::Point, ParamAccess::Item, None, "First point"),
                port("b", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Second point"),
            ],
            outputs: vec![out_port("distance", ValueType::Number, "Euclidean distance")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "distance", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_point()?.distance(row[1].as_point()?),
                "distance result",
            )?))
        })
    }
}

struct PointOffsetNode;
impl NodeOp for PointOffsetNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "point_offset".into(),
            category: "point".into(),
            description: "Translate a point by a vector (`point + vector`).".into(),
            inputs: vec![
                port("point", ValueType::Point, ParamAccess::Item, None, "Base point"),
                port("vector", ValueType::Vector, ParamAccess::Item, None, "Translation vector"),
            ],
            outputs: vec![out_port("point", ValueType::Point, "Translated point")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["point", "vector"], "point", |row| {
            let p = row[0].as_point()? + row[1].as_vector()?;
            if !p.is_finite() {
                return Err(CoreError::NonFiniteCoordinate { context: "point_offset result" });
            }
            Ok(Value::Point(p))
        })
    }
}

// ============================================================================
// Curves (Polylines)
// ============================================================================

struct PolygonNode;
impl NodeOp for PolygonNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "polygon".into(),
            category: "curve".into(),
            description: "Create a regular closed polygon in the XY plane.".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Polygon center"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Circumradius (> 0)"),
                port("sides", ValueType::Int, ParamAccess::Item, Some(json!(6)), "Number of sides (>= 3)"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Closed polygon polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "radius", "sides"], "curve", |row| {
            let sides = require_count(row[2].as_int()?, "polygon sides")?;
            Ok(Value::Curve(Polyline::polygon(
                row[0].as_point()?,
                row[1].as_number()?,
                sides,
            )?))
        })
    }
}

struct RectangleNode;
impl NodeOp for RectangleNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "rectangle".into(),
            category: "curve".into(),
            description: "Create an axis-aligned closed rectangle in the XY plane.".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Rectangle center"),
                port("width", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Width along X (> 0)"),
                port("depth", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Depth along Y (> 0)"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Closed rectangle polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "width", "depth"], "curve", |row| {
            Ok(Value::Curve(Polyline::rectangle(
                row[0].as_point()?,
                row[1].as_number()?,
                row[2].as_number()?,
            )?))
        })
    }
}

struct PolylineNode;
impl NodeOp for PolylineNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "polyline".into(),
            category: "curve".into(),
            description: "Build a polyline curve from a list of 3D points.".into(),
            inputs: vec![
                port("points", ValueType::Point, ParamAccess::List, None, "Ordered control points"),
                port("closed", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Whether to close the loop"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Constructed polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "points", &["closed"], "curve", |list, row| {
            let pts: Vec<DVec3> = list.iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let closed = row[0].as_bool()?;
            Ok(vec![Value::Curve(Polyline::new(pts, closed)?)])
        })
    }
}

struct LineNode;
impl NodeOp for LineNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "line".into(),
            category: "curve".into(),
            description: "Straight line from `start` to `end` (an open 2-point polyline). Item access: a list of starts and a list of ends make one line per pair, e.g. the struts of a truss for `multipipe`.".into(),
            inputs: vec![
                port("start", ValueType::Point, ParamAccess::Item, None, "Start point"),
                port("end", ValueType::Point, ParamAccess::Item, None, "End point (must differ from start)"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Open 2-point polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["start", "end"], "curve", |row| {
            let (start, end) = (row[0].as_point()?, row[1].as_point()?);
            if start.distance_squared(end) <= 1e-18 {
                return Err(CoreError::InvalidParameter(format!(
                    "line start and end are the same point {start}"
                )));
            }
            Ok(Value::Curve(Polyline::new(vec![start, end], false)?))
        })
    }
}

struct BezierCurveNode;
impl NodeOp for BezierCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "bezier_curve".into(),
            category: "curve".into(),
            description: "Evaluate an arbitrary-degree Bezier curve sampled into `segments` subdivisions.".into(),
            inputs: vec![
                port("points", ValueType::Point, ParamAccess::List, None, "Ordered Bezier control points (>= 2)"),
                port("segments", ValueType::Int, ParamAccess::Item, Some(json!(24)), "Number of curve segments"),
                port("closed", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Close curve back to start control point"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Sampled Bezier polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "points", &["segments", "closed"], "curve", |list, row| {
            let pts: Vec<DVec3> = list.iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let segments = require_count(row[0].as_int()?, "bezier segments")?;
            let closed = row[1].as_bool()?;
            Ok(vec![Value::Curve(Polyline::bezier(&pts, segments, closed)?)])
        })
    }
}

struct BSplineCurveNode;
impl NodeOp for BSplineCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "bspline_curve".into(),
            category: "curve".into(),
            description: "Evaluate a clamped open or periodic closed B-Spline curve (NURBS with uniform weights).".into(),
            inputs: vec![
                port("points", ValueType::Point, ParamAccess::List, None, "Ordered control points (>= degree + 1)"),
                port("degree", ValueType::Int, ParamAccess::Item, Some(json!(3)), "Spline degree (e.g., 2=quadratic, 3=cubic)"),
                port("segments", ValueType::Int, ParamAccess::Item, Some(json!(32)), "Number of sampled curve segments"),
                port("closed", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Periodic closed spline loop"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Sampled B-Spline polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "points", &["degree", "segments", "closed"], "curve", |list, row| {
            let pts: Vec<DVec3> = list.iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let degree = require_non_negative_usize(row[0].as_int()?, "bspline degree")?;
            let segments = require_count(row[1].as_int()?, "bspline segments")?;
            let closed = row[2].as_bool()?;
            Ok(vec![Value::Curve(Polyline::bspline(&pts, degree, segments, closed)?)])
        })
    }
}

struct SpaceTrussDishNode;
impl NodeOp for SpaceTrussDishNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "space_truss_dish".into(),
            category: "curve".into(),
            description: "Generate a double-layer offset square space-truss dish/basket network (chords, diagonal webs, and combined struts).".into(),
            inputs: vec![
                port("bays_x", ValueType::Int, ParamAccess::Item, Some(json!(5)), "Number of bays along upper X rim (>= 2)"),
                port("bays_y", ValueType::Int, ParamAccess::Item, Some(json!(5)), "Number of bays along upper Y rim (>= 2)"),
                port("top_size_x", ValueType::Number, ParamAccess::Item, Some(json!(12.0)), "Outer top rim width along X"),
                port("top_size_y", ValueType::Number, ParamAccess::Item, Some(json!(12.0)), "Outer top rim depth along Y"),
                port("bottom_size_x", ValueType::Number, ParamAccess::Item, Some(json!(8.2)), "Flat bottom base width along X"),
                port("bottom_size_y", ValueType::Number, ParamAccess::Item, Some(json!(8.2)), "Flat bottom base depth along Y"),
                port("height", ValueType::Number, ParamAccess::Item, Some(json!(3.4)), "Rim height above z = 0"),
                port("floor_z", ValueType::Number, ParamAccess::Item, Some(json!(0.75)), "Inner upper floor elevation above z = 0"),
            ],
            outputs: vec![
                out_port("chords", ValueType::Curve, "Upper and lower orthogonal chord struts"),
                out_port("webs", ValueType::Curve, "Diagonal web struts connecting lower and upper layers"),
                out_port("all_struts", ValueType::Curve, "All chords and webs combined"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let first = |k: &str| -> Result<&Value, CoreError> {
            require_input(inputs, k)?
                .iter_items()
                .next()
                .ok_or_else(|| CoreError::InvalidParameter(format!("missing '{k}'")))
        };
        let bays_x = require_count(first("bays_x")?.as_int()?, "bays_x")?;
        let bays_y = require_count(first("bays_y")?.as_int()?, "bays_y")?;
        require_bounded_product(bays_x, bays_y, "bays_x * bays_y")?;
        let top_x = first("top_size_x")?.as_number()?;
        let top_y = first("top_size_y")?.as_number()?;
        let bot_x = first("bottom_size_x")?.as_number()?;
        let bot_y = first("bottom_size_y")?.as_number()?;
        let height = first("height")?.as_number()?;
        let floor_z = first("floor_z")?.as_number()?;

        let frame = space_truss_dish(SpaceTrussSpec {
            bays_x,
            bays_y,
            top_size_x: top_x,
            top_size_y: top_y,
            bottom_size_x: bot_x,
            bottom_size_y: bot_y,
            height,
            floor_z,
        })?;
        let chord_vals: Vec<Value> = frame.chords.into_iter().map(Value::Curve).collect();
        let web_vals: Vec<Value> = frame.webs.into_iter().map(Value::Curve).collect();
        let mut all_vals = Vec::with_capacity(chord_vals.len() + web_vals.len());
        all_vals.extend(chord_vals.iter().cloned());
        all_vals.extend(web_vals.iter().cloned());

        let mut out = BTreeMap::new();
        out.insert("chords".into(), DataTree::from_list(chord_vals));
        out.insert("webs".into(), DataTree::from_list(web_vals));
        out.insert("all_struts".into(), DataTree::from_list(all_vals));
        Ok(out)
    }
}

struct MoveCurveNode;
impl NodeOp for MoveCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "move_curve".into(),
            category: "transform".into(),
            description: "Translate a curve by a vector.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Input curve"),
                port("vector", ValueType::Vector, ParamAccess::Item, None, "Translation vector"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Translated curve")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "vector"], "curve", |row| {
            Ok(Value::Curve(row[0].as_curve()?.translate(row[1].as_vector()?)?))
        })
    }
}

struct RotateCurveNode;
impl NodeOp for RotateCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "rotate_curve".into(),
            category: "transform".into(),
            description: "Rotate a curve around an axis passing through `origin` by `angle_deg` degrees.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Input curve"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of rotation"),
                port("axis", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Rotation axis vector"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Rotation angle in degrees"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Rotated curve")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "origin", "axis", "angle_deg"], "curve", |row| {
            Ok(Value::Curve(row[0].as_curve()?.rotate_axis(
                row[1].as_point()?,
                row[2].as_vector()?,
                row[3].as_number()?,
            )?))
        })
    }
}

struct ScaleCurveNode;
impl NodeOp for ScaleCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scale_curve".into(),
            category: "transform".into(),
            description: "Uniformly scale a curve around `origin` by `factor`.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Input curve"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of scaling"),
                port("factor", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Uniform scale multiplier"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Scaled curve")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "origin", "factor"], "curve", |row| {
            let factor = row[2].as_number()?;
            Ok(Value::Curve(row[0].as_curve()?.scale_about(
                row[1].as_point()?,
                DVec3::splat(factor),
            )?))
        })
    }
}

// ============================================================================
// Meshes
// ============================================================================

struct BoxNode;
impl NodeOp for BoxNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "box".into(),
            category: "mesh".into(),
            description: "Create a watertight axis-aligned box mesh centered at `center`.".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Box center"),
                port("size_x", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along X (> 0)"),
                port("size_y", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along Y (> 0)"),
                port("size_z", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along Z (> 0)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Watertight box mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "size_x", "size_y", "size_z"], "mesh", |row| {
            let size = DVec3::new(row[1].as_number()?, row[2].as_number()?, row[3].as_number()?);
            Ok(Value::Mesh(Mesh::box_centered(row[0].as_point()?, size)?))
        })
    }
}

struct CylinderNode;
impl NodeOp for CylinderNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "cylinder".into(),
            category: "mesh".into(),
            description: "Create a watertight Z-aligned cylinder mesh starting at `base`.".into(),
            inputs: vec![
                port("base", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of bottom cap"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Cylinder radius (> 0)"),
                port("height", ValueType::Number, ParamAccess::Item, Some(json!(2.0)), "Cylinder height (> 0)"),
                port("segments", ValueType::Int, ParamAccess::Item, Some(json!(24)), "Radial subdivisions (>= 3)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Watertight cylinder mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["base", "radius", "height", "segments"], "mesh", |row| {
            let segs = require_count(row[3].as_int()?, "cylinder segments")?;
            Ok(Value::Mesh(Mesh::cylinder(
                row[0].as_point()?,
                row[1].as_number()?,
                row[2].as_number()?,
                segs,
            )?))
        })
    }
}

struct SphereNode;
impl NodeOp for SphereNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "sphere".into(),
            category: "mesh".into(),
            description: "Create a watertight UV sphere mesh centered at `center`.".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Sphere center"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Sphere radius (> 0)"),
                port("u_segments", ValueType::Int, ParamAccess::Item, Some(json!(24)), "Longitudinal segments (>= 3)"),
                port("v_segments", ValueType::Int, ParamAccess::Item, Some(json!(16)), "Latitudinal segments (>= 2)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Watertight sphere mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "radius", "u_segments", "v_segments"], "mesh", |row| {
            let u = require_count(row[2].as_int()?, "sphere u_segments")?;
            let v = require_count(row[3].as_int()?, "sphere v_segments")?;
            require_bounded_product(u, v, "sphere u_segments * v_segments")?;
            Ok(Value::Mesh(Mesh::sphere(
                row[0].as_point()?,
                row[1].as_number()?,
                u,
                v,
            )?))
        })
    }
}

struct ExtrudeNode;
impl NodeOp for ExtrudeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "extrude".into(),
            category: "mesh".into(),
            description: "Extrude a polyline curve along `vector` into a triangle mesh.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Profile polyline"),
                port("vector", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Extrusion vector"),
                port("cap", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Cap ends when profile is closed"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Extruded mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "vector", "cap"], "mesh", |row| {
            Ok(Value::Mesh(Mesh::extrude(
                row[0].as_curve()?,
                row[1].as_vector()?,
                row[2].as_bool()?,
            )?))
        })
    }
}

struct LoftNode;
impl NodeOp for LoftNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "loft".into(),
            category: "mesh".into(),
            description: "Loft an ordered list of curves (matching vertex count) into a triangle mesh.".into(),
            inputs: vec![
                port("curves", ValueType::Curve, ParamAccess::List, None, "Ordered section curves"),
                port("cap", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Cap both ends when sections are closed"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Lofted mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "curves", &["cap"], "mesh", |list, row| {
            let curves: Vec<Polyline> = list
                .iter()
                .map(|v| v.as_curve().cloned())
                .collect::<Result<_, _>>()?;
            let cap = row[0].as_bool()?;
            Ok(vec![Value::Mesh(Mesh::loft(&curves, cap)?)])
        })
    }
}

struct MultiPipeNode;
impl NodeOp for MultiPipeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "multipipe".into(),
            category: "mesh".into(),
            description: "Thicken a network of 3D curves into a single watertight, organically blended lattice mesh (Grasshopper MultiPipe / Dendro style).".into(),
            inputs: vec![
                port("curves", ValueType::Curve, ParamAccess::List, None, "Strut / wireframe curves"),
                port("radius", ValueType::Number, ParamAccess::List, Some(json!(0.14)), "Strut pipe radius (> 0): one value for every curve, or one value per curve in the same order"),
                port("blend", ValueType::Number, ParamAccess::Item, Some(json!(0.09)), "Organic smooth junction blend radius (>= 0)"),
                port("voxel_size", ValueType::Number, ParamAccess::Item, Some(json!(0.075)), "Surface Nets sampling resolution (> 0)"),
                port("smooth_iters", ValueType::Int, ParamAccess::Item, Some(json!(2)), "Post-extraction Taubin smoothing iterations"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Seamless watertight MultiPipe mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let ports = ["curves", "radius", "blend", "voxel_size", "smooth_iters"];
        let trees: Vec<&DataTree<Value>> = ports
            .iter()
            .map(|name| {
                inputs.get(*name).ok_or_else(|| {
                    CoreError::InvalidParameter(format!("missing input port '{name}'"))
                })
            })
            .collect::<Result<_, _>>()?;

        // `curves` and `radius` are both read a whole branch at a time; the other ports are
        // items, and each matched row of them makes one mesh, as with any list node.
        let mut out_tree = DataTree::new();
        for (path, slices) in DataTree::match_branches(&trees) {
            let curves: Vec<Polyline> = slices[0]
                .iter()
                .map(|v| v.as_curve().cloned())
                .collect::<Result<_, _>>()?;
            let radii: Vec<f64> = slices[1].iter().map(Value::as_number).collect::<Result<_, _>>()?;
            let radii = match radii.len() {
                1 => vec![radii[0]; curves.len()],
                n if n == curves.len() => radii,
                n => {
                    return Err(CoreError::InvalidParameter(format!(
                        "multipipe radius has {n} values for {} curves in branch {path}; give one radius for all curves or one per curve",
                        curves.len()
                    )));
                }
            };
            let mut meshes = Vec::new();
            for row in zip_longest(&slices[2..]) {
                let smooth_iters =
                    require_non_negative_usize(row[2].as_int()?, "multipipe smooth_iters")?;
                meshes.push(Value::Mesh(multipipe_radii(
                    &curves,
                    &radii,
                    row[0].as_number()?,
                    row[1].as_number()?,
                    smooth_iters,
                )?));
            }
            out_tree.insert_branch(path, meshes);
        }

        let mut out = BTreeMap::new();
        out.insert("mesh".to_string(), out_tree);
        Ok(out)
    }
}

struct ColorByCurvesNode;
impl NodeOp for ColorByCurvesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "color_by_curves".into(),
            category: "mesh".into(),
            description: "Assign per-face RGB colors (`[r, g, b]` in 0..255) by proximity to `curves_a` vs `curves_b`.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input mesh"),
                port("curves_a", ValueType::Curve, ParamAccess::List, None, "Primary curve group"),
                port("curves_b", ValueType::Curve, ParamAccess::List, None, "Secondary curve group"),
                port("color_a", ValueType::Vector, ParamAccess::Item, Some(json!([242.0, 192.0, 34.0])), "RGB color for primary group (0..255)"),
                port("color_b", ValueType::Vector, ParamAccess::Item, Some(json!([78.0, 82.0, 88.0])), "RGB color for secondary group (0..255)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Colored mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let to_rgb = |v: DVec3| -> [u8; 3] {
            [
                v.x.clamp(0.0, 255.0).round() as u8,
                v.y.clamp(0.0, 255.0).round() as u8,
                v.z.clamp(0.0, 255.0).round() as u8,
            ]
        };
        let curves_a: Vec<Polyline> = require_input(inputs, "curves_a")?
            .iter_items()
            .map(|v| v.as_curve().cloned())
            .collect::<Result<_, _>>()?;
        let curves_b: Vec<Polyline> = require_input(inputs, "curves_b")?
            .iter_items()
            .map(|v| v.as_curve().cloned())
            .collect::<Result<_, _>>()?;

        eval_item_node(inputs, &["mesh", "color_a", "color_b"], "mesh", |row| {
            let mesh = row[0].as_mesh()?;
            let ca = to_rgb(row[1].as_vector()?);
            let cb = to_rgb(row[2].as_vector()?);
            Ok(Value::Mesh(color_mesh_by_curves(
                mesh, &curves_a, &curves_b, ca, cb,
            )?))
        })
    }
}

struct MoveMeshNode;
impl NodeOp for MoveMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "move_mesh".into(),
            category: "transform".into(),
            description: "Translate a mesh by a vector.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input mesh"),
                port("vector", ValueType::Vector, ParamAccess::Item, None, "Translation vector"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Translated mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["mesh", "vector"], "mesh", |row| {
            Ok(Value::Mesh(row[0].as_mesh()?.translate(row[1].as_vector()?)?))
        })
    }
}

struct RotateMeshNode;
impl NodeOp for RotateMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "rotate_mesh".into(),
            category: "transform".into(),
            description: "Rotate a mesh around an axis passing through `origin` by `angle_deg` degrees.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input mesh"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of rotation"),
                port("axis", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Rotation axis vector"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Rotation angle in degrees"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Rotated mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["mesh", "origin", "axis", "angle_deg"], "mesh", |row| {
            Ok(Value::Mesh(row[0].as_mesh()?.rotate_axis(
                row[1].as_point()?,
                row[2].as_vector()?,
                row[3].as_number()?,
            )?))
        })
    }
}

struct ScaleMeshNode;
impl NodeOp for ScaleMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scale_mesh".into(),
            category: "transform".into(),
            description: "Non-uniformly scale a mesh around `origin` by vector `factor`.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input mesh"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of scaling"),
                port("factor", ValueType::Vector, ParamAccess::Item, Some(json!([1.0, 1.0, 1.0])), "Per-axis scale factors [sx, sy, sz]"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Scaled mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["mesh", "origin", "factor"], "mesh", |row| {
            Ok(Value::Mesh(row[0].as_mesh()?.scale_about(
                row[1].as_point()?,
                row[2].as_vector()?,
            )?))
        })
    }
}

struct MergeMeshNode;
impl NodeOp for MergeMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "merge_mesh".into(),
            category: "mesh".into(),
            description: "Combine a list of meshes in each branch into a single triangle mesh.".into(),
            inputs: vec![port("meshes", ValueType::Mesh, ParamAccess::List, None, "Meshes to combine")],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Combined mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "meshes", &[], "mesh", |list, _| {
            let meshes: Vec<&Mesh> = list
                .iter()
                .map(Value::as_mesh)
                .collect::<Result<_, _>>()?;
            Ok(vec![Value::Mesh(Mesh::merge(&meshes)?)])
        })
    }
}

struct SubdivideMeshNode;
impl NodeOp for SubdivideMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "subdivide_mesh".into(),
            category: "mesh".into(),
            description: "Smoothly refine a triangle mesh using Loop subdivision (4x faces per iteration, max 6).".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input triangle mesh"),
                port("iterations", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Subdivision iterations (0..=6)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Subdivided mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["mesh", "iterations"], "mesh", |row| {
            let iters = require_non_negative_usize(row[1].as_int()?, "subdivide_mesh iterations")?;
            Ok(Value::Mesh(row[0].as_mesh()?.subdivide_loop(iters)?))
        })
    }
}

struct SmoothMeshNode;
impl NodeOp for SmoothMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "smooth_mesh".into(),
            category: "mesh".into(),
            description: "Apply non-shrinking Taubin smoothing to a triangle mesh.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input triangle mesh"),
                port("iterations", ValueType::Int, ParamAccess::Item, Some(json!(2)), "Smoothing iterations (>= 0)"),
                port("factor", ValueType::Number, ParamAccess::Item, Some(json!(0.5)), "Smoothing strength lambda in (0, 1)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Smoothed mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["mesh", "iterations", "factor"], "mesh", |row| {
            let iters = require_non_negative_usize(row[1].as_int()?, "smooth_mesh iterations")?;
            let factor = row[2].as_number()?;
            Ok(Value::Mesh(row[0].as_mesh()?.smooth_taubin(iters, factor)?))
        })
    }
}

struct CsgUnionNode;
impl NodeOp for CsgUnionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "csg_union".into(),
            category: "boolean".into(),
            description: "Solid boolean union (`a ∪ b`) of two watertight meshes.".into(),
            inputs: vec![
                port("a", ValueType::Mesh, ParamAccess::Item, None, "First solid mesh"),
                port("b", ValueType::Mesh, ParamAccess::Item, None, "Second solid mesh"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Union solid mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "mesh", |row| {
            Ok(Value::Mesh(csg::boolean(row[0].as_mesh()?, row[1].as_mesh()?, CsgOp::Union)?))
        })
    }
}

struct CsgDifferenceNode;
impl NodeOp for CsgDifferenceNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "csg_difference".into(),
            category: "boolean".into(),
            description: "Solid boolean difference (`a \\ b`), subtracting mesh `b` from mesh `a`.".into(),
            inputs: vec![
                port("a", ValueType::Mesh, ParamAccess::Item, None, "Base solid mesh"),
                port("b", ValueType::Mesh, ParamAccess::Item, None, "Subtracting cutter mesh"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Difference solid mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "mesh", |row| {
            Ok(Value::Mesh(csg::boolean(row[0].as_mesh()?, row[1].as_mesh()?, CsgOp::Difference)?))
        })
    }
}

struct CsgIntersectionNode;
impl NodeOp for CsgIntersectionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "csg_intersection".into(),
            category: "boolean".into(),
            description: "Solid boolean intersection (`a ∩ b`), keeping only overlapping volume.".into(),
            inputs: vec![
                port("a", ValueType::Mesh, ParamAccess::Item, None, "First solid mesh"),
                port("b", ValueType::Mesh, ParamAccess::Item, None, "Second solid mesh"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Intersection solid mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "mesh", |row| {
            Ok(Value::Mesh(csg::boolean(row[0].as_mesh()?, row[1].as_mesh()?, CsgOp::Intersection)?))
        })
    }
}

// ============================================================================
// Exact NURBS B-Rep CAD Solids (STEP exportable)
// ============================================================================

struct BrepBoxNode;
impl NodeOp for BrepBoxNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_box".into(),
            category: "brep".into(),
            description: "Create an exact 6-plane NURBS B-Rep box solid centered at `center` (exports to STEP).".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Box center"),
                port("size_x", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along X (> 0)"),
                port("size_y", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along Y (> 0)"),
                port("size_z", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along Z (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Exact B-Rep box solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "size_x", "size_y", "size_z"], "brep", |row| {
            let size = DVec3::new(row[1].as_number()?, row[2].as_number()?, row[3].as_number()?);
            Ok(Value::Brep(Brep::box_centered(row[0].as_point()?, size)?))
        })
    }
}

struct BrepCylinderNode;
impl NodeOp for BrepCylinderNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_cylinder".into(),
            category: "brep".into(),
            description: "Create an exact NURBS cylinder B-Rep solid along +Z starting at `base` (exports to STEP).".into(),
            inputs: vec![
                port("base", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of bottom cap"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Cylinder radius (> 0)"),
                port("height", ValueType::Number, ParamAccess::Item, Some(json!(2.0)), "Cylinder height (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Exact NURBS cylinder solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["base", "radius", "height"], "brep", |row| {
            Ok(Value::Brep(Brep::cylinder(
                row[0].as_point()?,
                row[1].as_number()?,
                row[2].as_number()?,
            )?))
        })
    }
}

struct BrepSphereNode;
impl NodeOp for BrepSphereNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_sphere".into(),
            category: "brep".into(),
            description: "Create an exact rational NURBS sphere B-Rep solid centered at `center` (exports to STEP).".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Sphere center"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Sphere radius (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Exact NURBS sphere solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "radius"], "brep", |row| {
            Ok(Value::Brep(Brep::sphere(row[0].as_point()?, row[1].as_number()?)?))
        })
    }
}

struct BrepExtrudeNode;
impl NodeOp for BrepExtrudeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_extrude".into(),
            category: "brep".into(),
            description: "Extrude a closed planar curve along `vector` into an exact B-Rep solid (exports to STEP).".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Closed planar profile curve"),
                port("vector", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Extrusion vector"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Extruded B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "vector"], "brep", |row| {
            Ok(Value::Brep(Brep::extrude_curve(
                row[0].as_curve()?,
                row[1].as_vector()?,
            )?))
        })
    }
}

struct BrepRevolveNode;
impl NodeOp for BrepRevolveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_revolve".into(),
            category: "brep".into(),
            description: "Revolve a planar profile curve around `(origin, axis)` by `angle_deg` into an exact NURBS B-Rep solid.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Profile curve (closed planar cross-section, or open axis-to-axis profile for 360°)"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Point on revolution axis"),
                port("axis", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Revolution axis direction"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(360.0)), "Sweep angle in degrees"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Revolved NURBS B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "origin", "axis", "angle_deg"], "brep", |row| {
            Ok(Value::Brep(Brep::revolve_curve(
                row[0].as_curve()?,
                row[1].as_point()?,
                row[2].as_vector()?,
                row[3].as_number()?,
            )?))
        })
    }
}

struct BrepLoftNode;
impl NodeOp for BrepLoftNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_loft".into(),
            category: "brep".into(),
            description: "Loft closed planar curves (matching point counts) into an exact ruled B-Rep solid (exports to STEP).".into(),
            inputs: vec![port("curves", ValueType::Curve, ParamAccess::List, None, "Ordered closed section curves")],
            outputs: vec![out_port("brep", ValueType::Brep, "Lofted B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "curves", &[], "brep", |list, _| {
            let curves: Vec<Polyline> = list
                .iter()
                .map(|v| v.as_curve().cloned())
                .collect::<Result<_, _>>()?;
            Ok(vec![Value::Brep(Brep::loft_curves(&curves)?)])
        })
    }
}

struct BrepPipeNode;
impl NodeOp for BrepPipeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_pipe".into(),
            category: "brep".into(),
            description: "Build exact NURBS cylindrical struts along a curve network with optional deduplicated NURBS spheres at nodes (exports compact NURBS STEP).".into(),
            inputs: vec![
                port("curves", ValueType::Curve, ParamAccess::List, None, "Strut / wireframe curves"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(0.11)), "Cylindrical strut radius (> 0)"),
                port("node_radius", ValueType::Number, ParamAccess::Item, Some(json!(0.15)), "Optional sphere radius at unique vertices (0 disables spheres)"),
            ],
            outputs: vec![out_port("breps", ValueType::Brep, "Exact NURBS cylindrical struts and optional node spheres")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "curves", &["radius", "node_radius"], "breps", |list, row| {
            let curves: Vec<Polyline> = list
                .iter()
                .map(|v| v.as_curve().cloned())
                .collect::<Result<_, _>>()?;
            let radius = row[0].as_number()?;
            let node_radius = row[1].as_number()?;
            let solids = Brep::pipe_network(&curves, radius, node_radius)?;
            Ok(solids.into_iter().map(Value::Brep).collect())
        })
    }
}

struct MoveBrepNode;
impl NodeOp for MoveBrepNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "move_brep".into(),
            category: "transform".into(),
            description: "Translate an exact B-Rep solid by `vector`.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "Input B-Rep solid"),
                port("vector", ValueType::Vector, ParamAccess::Item, None, "Translation vector"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Translated B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["brep", "vector"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.translate(row[1].as_vector()?)?))
        })
    }
}

struct RotateBrepNode;
impl NodeOp for RotateBrepNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "rotate_brep".into(),
            category: "transform".into(),
            description: "Rotate an exact B-Rep solid around `(origin, axis)` by `angle_deg` degrees.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "Input B-Rep solid"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of rotation"),
                port("axis", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Rotation axis"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Rotation angle in degrees"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Rotated B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["brep", "origin", "axis", "angle_deg"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.rotate_axis(
                row[1].as_point()?,
                row[2].as_vector()?,
                row[3].as_number()?,
            )?))
        })
    }
}

struct ScaleBrepNode;
impl NodeOp for ScaleBrepNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scale_brep".into(),
            category: "transform".into(),
            description: "Scale an exact B-Rep solid around `origin` by positive `[sx, sy, sz]` factors.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "Input B-Rep solid"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of scaling"),
                port("factor", ValueType::Vector, ParamAccess::Item, Some(json!([1.0, 1.0, 1.0])), "Positive scale factors [sx, sy, sz]"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Scaled B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["brep", "origin", "factor"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.scale_about(
                row[1].as_point()?,
                row[2].as_vector()?,
            )?))
        })
    }
}

struct BrepUnionNode;
impl NodeOp for BrepUnionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_union".into(),
            category: "brep".into(),
            description: "Exact NURBS B-Rep solid boolean union (`a ∪ b`).".into(),
            inputs: vec![
                port("a", ValueType::Brep, ParamAccess::Item, None, "First B-Rep solid"),
                port("b", ValueType::Brep, ParamAccess::Item, None, "Second B-Rep solid"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.01)), "Intersection tolerance (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Union B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b", "tolerance"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.union(row[1].as_brep()?, row[2].as_number()?)?))
        })
    }
}

struct BrepDifferenceNode;
impl NodeOp for BrepDifferenceNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_difference".into(),
            category: "brep".into(),
            description: "Exact NURBS B-Rep solid boolean difference (`a \\ b`).".into(),
            inputs: vec![
                port("a", ValueType::Brep, ParamAccess::Item, None, "Base B-Rep solid"),
                port("b", ValueType::Brep, ParamAccess::Item, None, "Cutter B-Rep solid"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.01)), "Intersection tolerance (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Difference B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b", "tolerance"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.difference(row[1].as_brep()?, row[2].as_number()?)?))
        })
    }
}

struct BrepIntersectionNode;
impl NodeOp for BrepIntersectionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_intersection".into(),
            category: "brep".into(),
            description: "Exact NURBS B-Rep solid boolean intersection (`a ∩ b`).".into(),
            inputs: vec![
                port("a", ValueType::Brep, ParamAccess::Item, None, "First B-Rep solid"),
                port("b", ValueType::Brep, ParamAccess::Item, None, "Second B-Rep solid"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.01)), "Intersection tolerance (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Intersection B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b", "tolerance"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.intersection(row[1].as_brep()?, row[2].as_number()?)?))
        })
    }
}

struct BrepToMeshNode;
impl NodeOp for BrepToMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_to_mesh".into(),
            category: "brep".into(),
            description: "Tessellate an exact NURBS B-Rep solid into a triangle mesh with chord `tolerance`.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "Input B-Rep solid"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.02)), "Surface chord error tolerance (> 0)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Tessellated triangle mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["brep", "tolerance"], "mesh", |row| {
            Ok(Value::Mesh(row[0].as_brep()?.to_mesh(row[1].as_number()?)?))
        })
    }
}
