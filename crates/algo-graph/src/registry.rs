use std::collections::BTreeMap;
use std::sync::Arc;

use algo_core::{CoreError, DataTree, Plane, Value, ValueType, zip_longest};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use serde_json::Value as JsonValue;

/// How a node input port consumes a `DataTree<Value>`, matching Grasshopper's GH_ParamAccess.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ParamAccess {
    Item,
    List,
    Tree,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PortSpec {
    pub name: String,
    pub value_type: ValueType,
    pub access: ParamAccess,
    pub required: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub default: Option<JsonValue>,
    pub description: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OutputPortSpec {
    pub name: String,
    pub value_type: ValueType,
    pub description: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NodeMeta {
    pub op: String,
    pub category: String,
    pub description: String,
    pub inputs: Vec<PortSpec>,
    pub outputs: Vec<OutputPortSpec>,
}

pub trait NodeOp: Send + Sync {
    fn meta(&self) -> NodeMeta;
    fn eval(
        &self,
        inputs: &BTreeMap<String, DataTree<Value>>,
    ) -> std::result::Result<BTreeMap<String, DataTree<Value>>, CoreError>;
}

/// Registry of all available parametric node operators.
#[derive(Default, Clone)]
pub struct NodeRegistry {
    ops: BTreeMap<String, Arc<dyn NodeOp>>,
}

impl NodeRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn register<N: NodeOp + 'static>(&mut self, node: N) {
        let meta = node.meta();
        self.ops.insert(meta.op, Arc::new(node));
    }

    pub fn get(&self, op: &str) -> Option<&Arc<dyn NodeOp>> {
        self.ops.get(op)
    }

    pub fn op_names(&self) -> Vec<&str> {
        self.ops.keys().map(String::as_str).collect()
    }

    pub fn catalog(&self) -> Vec<NodeMeta> {
        self.ops.values().map(|n| n.meta()).collect()
    }
}

/// Convert a JSON literal (scalar or array of scalars) into a `DataTree<Value>` matching `expected`.
pub fn json_to_tree(json: &JsonValue, expected: ValueType) -> std::result::Result<DataTree<Value>, String> {
    // Points and Vectors are encoded as 3-element number arrays `[x, y, z]`.
    // A list of points/vectors is encoded as `[[x, y, z], ...]`.
    match expected {
        ValueType::Point | ValueType::Vector => {
            if let Ok(v) = json_to_single_value(json, expected) {
                return Ok(DataTree::singleton(v));
            }
            if let Some(arr) = json.as_array() {
                let mut items = Vec::with_capacity(arr.len());
                for (i, elem) in arr.iter().enumerate() {
                    let v = json_to_single_value(elem, expected)
                        .map_err(|e| format!("element {i}: {e}"))?;
                    items.push(v);
                }
                return Ok(DataTree::from_list(items));
            }
            Err(format!("expected {expected} as [x, y, z] or list of [x, y, z]"))
        }
        _ => {
            if let Some(arr) = json.as_array() {
                let mut items = Vec::with_capacity(arr.len());
                for (i, elem) in arr.iter().enumerate() {
                    let v = json_to_single_value(elem, expected)
                        .map_err(|e| format!("element {i}: {e}"))?;
                    items.push(v);
                }
                Ok(DataTree::from_list(items))
            } else {
                Ok(DataTree::singleton(json_to_single_value(json, expected)?))
            }
        }
    }
}

pub fn json_to_single_value(json: &JsonValue, expected: ValueType) -> std::result::Result<Value, String> {
    match expected {
        ValueType::Number => {
            let n = json
                .as_f64()
                .ok_or_else(|| format!("expected number, got {json}"))?;
            if !n.is_finite() {
                return Err("number must be finite".into());
            }
            Ok(Value::Number(n))
        }
        ValueType::Int => {
            let i = json
                .as_i64()
                .ok_or_else(|| format!("expected integer, got {json}"))?;
            Ok(Value::Int(i))
        }
        ValueType::Bool => {
            let b = json
                .as_bool()
                .ok_or_else(|| format!("expected boolean, got {json}"))?;
            Ok(Value::Bool(b))
        }
        ValueType::Text => json
            .as_str()
            .map(|t| Value::Text(t.to_string()))
            .ok_or_else(|| format!("expected text (a JSON string), got {json}")),
        ValueType::Point => Ok(Value::Point(parse_vec3(json, "point")?)),
        ValueType::Vector => Ok(Value::Vector(parse_vec3(json, "vector")?)),
        ValueType::Plane => parse_plane(json).map(Value::Plane),
        ValueType::Any => {
            if let Some(b) = json.as_bool() {
                Ok(Value::Bool(b))
            } else if let Some(i) = json.as_i64() {
                Ok(Value::Int(i))
            } else if let Some(n) = json.as_f64() {
                Ok(Value::Number(n))
            } else if let Ok(v) = parse_vec3(json, "point") {
                Ok(Value::Point(v))
            } else if json.is_string() {
                Err(format!(
                    "text literal {json} is not accepted here; only text ports (such as a script's `code`) take text, so write a number without quotes"
                ))
            } else {
                Err(format!("cannot interpret JSON literal {json} as value"))
            }
        }
        ValueType::Curve
        | ValueType::Mesh
        | ValueType::Brep
        | ValueType::Drawing
        | ValueType::Building
        | ValueType::LoadCase => Err(format!(
            "cannot construct a literal {expected} inline; wire it from another node"
        )),
    }
}

/// `"XY"`, `"XZ"`, `"YZ"`, or `{"origin": [..], "normal": [..], "x_axis": [..]}` with any of the
/// three left out.
fn parse_plane(json: &JsonValue) -> std::result::Result<Plane, String> {
    if let Some(name) = json.as_str() {
        return Plane::named(name).map_err(|e| e.to_string());
    }
    let Some(parts) = json.as_object() else {
        return Err(format!(
            "expected a plane as \"XY\", \"XZ\", \"YZ\" or {{\"origin\": [x, y, z], \"normal\": [x, y, z], \"x_axis\": [x, y, z]}}, got {json}"
        ));
    };
    if let Some(key) = parts.keys().find(|k| !["origin", "normal", "x_axis"].contains(&k.as_str())) {
        return Err(format!("a plane has no {key:?}; use \"origin\", \"normal\" and \"x_axis\""));
    }
    let part = |key: &str| parts.get(key).map(|v| parse_vec3(v, &format!("plane {key}"))).transpose();
    let origin = part("origin")?.unwrap_or(DVec3::ZERO);
    let normal = part("normal")?.unwrap_or(DVec3::Z);
    Plane::new(origin, normal, part("x_axis")?).map_err(|e| e.to_string())
}

fn parse_vec3(json: &JsonValue, label: &str) -> std::result::Result<DVec3, String> {
    let arr = json
        .as_array()
        .ok_or_else(|| format!("expected {label} as [x, y, z], got {json}"))?;
    if arr.len() != 3 {
        return Err(format!("expected {label} with 3 numbers, got {}", arr.len()));
    }
    let mut coords = [0.0f64; 3];
    for (i, item) in arr.iter().enumerate() {
        let n = item
            .as_f64()
            .ok_or_else(|| format!("{label}[{i}] must be a number, got {item}"))?;
        if !n.is_finite() {
            return Err(format!("{label}[{i}] must be finite"));
        }
        coords[i] = n;
    }
    Ok(DVec3::from_array(coords))
}

/// Evaluate a pure item-access node across matched branches using Grasshopper longest-list rules.
pub fn eval_item_node<F>(
    inputs: &BTreeMap<String, DataTree<Value>>,
    in_ports: &[&str],
    out_port: &str,
    mut f: F,
) -> std::result::Result<BTreeMap<String, DataTree<Value>>, CoreError>
where
    F: FnMut(&[&Value]) -> std::result::Result<Value, CoreError>,
{
    let trees: Vec<&DataTree<Value>> = in_ports
        .iter()
        .map(|name| {
            inputs.get(*name).ok_or_else(|| {
                CoreError::InvalidParameter(format!("missing input port '{name}'"))
            })
        })
        .collect::<std::result::Result<_, _>>()?;

    let mut out_tree = DataTree::new();
    for (path, slices) in DataTree::match_branches(&trees) {
        let rows = zip_longest(&slices);
        let mut results = Vec::with_capacity(rows.len());
        for row in rows {
            results.push(f(&row)?);
        }
        out_tree.insert_branch(path, results);
    }

    let mut out = BTreeMap::new();
    out.insert(out_port.to_string(), out_tree);
    Ok(out)
}

/// Evaluate a generator node where each matched item tuple produces a list of values.
/// If a branch has 1 input tuple, the generated list stays at `path`; otherwise tuple `i` is placed at `path.child(i)`.
pub fn eval_generator_node<F>(
    inputs: &BTreeMap<String, DataTree<Value>>,
    in_ports: &[&str],
    out_port: &str,
    mut f: F,
) -> std::result::Result<BTreeMap<String, DataTree<Value>>, CoreError>
where
    F: FnMut(&[&Value]) -> std::result::Result<Vec<Value>, CoreError>,
{
    let trees: Vec<&DataTree<Value>> = in_ports
        .iter()
        .map(|name| {
            inputs.get(*name).ok_or_else(|| {
                CoreError::InvalidParameter(format!("missing input port '{name}'"))
            })
        })
        .collect::<std::result::Result<_, _>>()?;

    let mut out_tree = DataTree::new();
    for (path, slices) in DataTree::match_branches(&trees) {
        let rows = zip_longest(&slices);
        if rows.len() == 1 {
            out_tree.insert_branch(path, f(&rows[0])?);
        } else {
            for (idx, row) in rows.iter().enumerate() {
                out_tree.insert_branch(path.child(idx), f(row)?);
            }
        }
    }

    let mut out = BTreeMap::new();
    out.insert(out_port.to_string(), out_tree);
    Ok(out)
}

/// Like [`eval_item_node`], but each matched item tuple yields one value per output port
/// (in `out_ports` order), and every output tree keeps the same branch paths.
pub fn eval_item_node_multi<F>(
    inputs: &BTreeMap<String, DataTree<Value>>,
    in_ports: &[&str],
    out_ports: &[&str],
    mut f: F,
) -> std::result::Result<BTreeMap<String, DataTree<Value>>, CoreError>
where
    F: FnMut(&[&Value]) -> std::result::Result<Vec<Value>, CoreError>,
{
    let trees = collect_input_trees(inputs, in_ports)?;
    let mut out_trees: Vec<DataTree<Value>> = out_ports.iter().map(|_| DataTree::new()).collect();
    for (path, slices) in DataTree::match_branches(&trees) {
        let rows = zip_longest(&slices);
        let mut columns: Vec<Vec<Value>> = out_ports.iter().map(|_| Vec::with_capacity(rows.len())).collect();
        for row in rows {
            let values = f(&row)?;
            if values.len() != out_ports.len() {
                return Err(CoreError::InvalidParameter(format!(
                    "node produced {} values for {} output ports",
                    values.len(),
                    out_ports.len()
                )));
            }
            for (col, v) in columns.iter_mut().zip(values) {
                col.push(v);
            }
        }
        for (tree, col) in out_trees.iter_mut().zip(columns) {
            tree.insert_branch(path.clone(), col);
        }
    }
    Ok(out_ports.iter().map(|p| p.to_string()).zip(out_trees).collect())
}

/// Like [`eval_generator_node`], but each matched item tuple yields one list per output port
/// (in `out_ports` order). Branch placement follows [`eval_generator_node`] for every output.
pub fn eval_generator_node_multi<F>(
    inputs: &BTreeMap<String, DataTree<Value>>,
    in_ports: &[&str],
    out_ports: &[&str],
    mut f: F,
) -> std::result::Result<BTreeMap<String, DataTree<Value>>, CoreError>
where
    F: FnMut(&[&Value]) -> std::result::Result<Vec<Vec<Value>>, CoreError>,
{
    let trees = collect_input_trees(inputs, in_ports)?;
    let mut out_trees: Vec<DataTree<Value>> = out_ports.iter().map(|_| DataTree::new()).collect();
    for (path, slices) in DataTree::match_branches(&trees) {
        let rows = zip_longest(&slices);
        let single = rows.len() == 1;
        for (idx, row) in rows.iter().enumerate() {
            let lists = f(row)?;
            if lists.len() != out_ports.len() {
                return Err(CoreError::InvalidParameter(format!(
                    "node produced {} lists for {} output ports",
                    lists.len(),
                    out_ports.len()
                )));
            }
            let out_path = if single { path.clone() } else { path.child(idx) };
            for (tree, list) in out_trees.iter_mut().zip(lists) {
                tree.insert_branch(out_path.clone(), list);
            }
        }
    }
    Ok(out_ports.iter().map(|p| p.to_string()).zip(out_trees).collect())
}

fn collect_input_trees<'a>(
    inputs: &'a BTreeMap<String, DataTree<Value>>,
    in_ports: &[&str],
) -> std::result::Result<Vec<&'a DataTree<Value>>, CoreError> {
    in_ports
        .iter()
        .map(|name| {
            inputs.get(*name).ok_or_else(|| {
                CoreError::InvalidParameter(format!("missing input port '{name}'"))
            })
        })
        .collect()
}

/// Evaluate a node with one `List` input port and zero or more `Item` parameter ports.
/// The closure receives `(list_slice, matched_item_row)` and returns zero or more output values for that branch.
pub fn eval_list_node<F>(
    inputs: &BTreeMap<String, DataTree<Value>>,
    list_port: &str,
    item_ports: &[&str],
    out_port: &str,
    mut f: F,
) -> std::result::Result<BTreeMap<String, DataTree<Value>>, CoreError>
where
    F: FnMut(&[Value], &[&Value]) -> std::result::Result<Vec<Value>, CoreError>,
{
    let mut trees = Vec::with_capacity(1 + item_ports.len());
    trees.push(inputs.get(list_port).ok_or_else(|| {
        CoreError::InvalidParameter(format!("missing input port '{list_port}'"))
    })?);
    for name in item_ports {
        trees.push(inputs.get(*name).ok_or_else(|| {
            CoreError::InvalidParameter(format!("missing input port '{name}'"))
        })?);
    }

    let mut out_tree = DataTree::new();
    for (path, slices) in DataTree::match_branches(&trees) {
        let list_slice = slices[0];
        if item_ports.is_empty() {
            out_tree.insert_branch(path, f(list_slice, &[])?);
        } else {
            let item_rows = zip_longest(&slices[1..]);
            let mut branch_out = Vec::new();
            for row in item_rows {
                branch_out.extend(f(list_slice, &row)?);
            }
            out_tree.insert_branch(path, branch_out);
        }
    }

    let mut out = BTreeMap::new();
    out.insert(out_port.to_string(), out_tree);
    Ok(out)
}

/// Helper to build a `PortSpec` concisely.
pub fn port(
    name: &str,
    value_type: ValueType,
    access: ParamAccess,
    default: Option<JsonValue>,
    description: &str,
) -> PortSpec {
    PortSpec {
        name: name.to_string(),
        value_type,
        access,
        required: default.is_none(),
        default,
        description: description.to_string(),
    }
}

/// An input port that may be left unwired with no default: the operator then gets no tree for
/// it at all, which lets it tell "unwired" apart from "wired to an empty list".
pub fn optional_port(name: &str, value_type: ValueType, access: ParamAccess, description: &str) -> PortSpec {
    PortSpec {
        name: name.to_string(),
        value_type,
        access,
        required: false,
        default: None,
        description: description.to_string(),
    }
}

pub fn out_port(name: &str, value_type: ValueType, description: &str) -> OutputPortSpec {
    OutputPortSpec {
        name: name.to_string(),
        value_type,
        description: description.to_string(),
    }
}
