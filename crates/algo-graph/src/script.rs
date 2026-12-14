//! GhPython-style scripting nodes: `script` and `script_list` run a [Rhai](https://rhai.rs)
//! script, a small pure-Rust language, so a graph can hold custom logic that no built-in
//! operator covers.
//!
//! Inputs `x`, `y`, `z` are bound as script variables; the script assigns results to `a`, `b`,
//! `c`. If it leaves `a` unset, the value of its last expression goes to `a`, so `x * 2` is a
//! complete script. Lines it prints go to the `out` port.
//!
//! Scripts are sandboxed and deterministic: no file, network or clock access, no `eval`, no
//! module imports, and every run is capped by an operation budget plus size limits on strings,
//! arrays and nesting.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

use algo_core::{Brep, CoreError, DataTree, Mesh, Polyline, Value, ValueType, zip_longest};
use glam::DVec3;
use rhai::{AST, Array, Dynamic, Engine, EvalAltResult, ImmutableString, Position, Scope};
use serde_json::json;

use crate::registry::{NodeMeta, NodeOp, ParamAccess, out_port, port};

/// Script variables bound from the data input ports, in port order.
const DATA_INPUTS: [&str; 3] = ["x", "y", "z"];
/// Script variables read back into the data output ports, in port order.
const DATA_OUTPUTS: [&str; 3] = ["a", "b", "c"];

/// Default operation budget for one script run.
pub const DEFAULT_MAX_OPERATIONS: i64 = 1_000_000;
/// Largest operation budget a graph may ask for, per run.
pub const MAX_OPERATIONS_LIMIT: i64 = 100_000_000;

const MAX_STRING_BYTES: usize = 1 << 20;
const MAX_ARRAY_ITEMS: usize = 1_000_000;
const MAX_MAP_ENTRIES: usize = 100_000;
const MAX_CALL_LEVELS: usize = 64;
const MAX_EXPR_DEPTH: usize = 64;
const MAX_LOG_LINES: usize = 1_000;
const MAX_LOG_BYTES: usize = 100_000;

type RhaiResult<T> = Result<T, Box<EvalAltResult>>;

// ============================================================================
// Node operators
// ============================================================================

/// Item access: runs once per matched `(x, y, z)` item tuple, like a GhPython component whose
/// inputs are set to item access.
pub(crate) struct ScriptNode;

/// List access: runs once per matched branch with `x`, `y`, `z` bound as arrays.
pub(crate) struct ScriptListNode;

fn script_meta(op: &str, access: ParamAccess, description: &str) -> NodeMeta {
    let input_desc = |name: &str| match access {
        ParamAccess::List => format!(
            "Bound to the script variable `{name}` as an array of this branch's items. Leave unwired and `{name}` is `()`."
        ),
        _ => format!(
            "Bound to the script variable `{name}`, one item per run (longest-list matching with the other inputs). Leave unwired and `{name}` is `()`."
        ),
    };
    let output_desc = |name: &str| match access {
        ParamAccess::List => format!(
            "Value the script assigns to `{name}`; an array gives one item per element, `()` gives none."
        ),
        _ => format!(
            "Value the script assigns to `{name}`; an array gives several items (one branch per run when a branch has several runs), `()` gives none."
        ),
    };
    let mut inputs = vec![port(
        "code",
        ValueType::Text,
        ParamAccess::Item,
        None,
        "Rhai script source. Reads `x`, `y`, `z`; assigns `a`, `b`, `c` (or ends with an expression for `a`). Geometry: point(x, y, z), vector(x, y, z), polyline(points, closed), line(p, q); vectors support + - * /, dot, cross, length, unit; curves have length, points, point_at(t), closest_point(p), is_closed; meshes have vertices, vertex_count, face_count. print() goes to `out`.",
    )];
    for name in DATA_INPUTS {
        inputs.push(port(name, ValueType::Any, access, Some(json!([])), &input_desc(name)));
    }
    inputs.push(port(
        "max_operations",
        ValueType::Int,
        ParamAccess::Item,
        Some(json!(DEFAULT_MAX_OPERATIONS)),
        "Operation budget for each run of the script, 1 to 100000000; a run that goes over fails instead of hanging",
    ));
    let mut outputs: Vec<_> = DATA_OUTPUTS
        .iter()
        .map(|name| out_port(name, ValueType::Any, &output_desc(name)))
        .collect();
    outputs.push(out_port(
        "out",
        ValueType::Text,
        "Everything the script printed with print() or debug(), one line per call; no item when nothing was printed",
    ));
    NodeMeta {
        op: op.into(),
        category: "script".into(),
        description: description.into(),
        inputs,
        outputs,
    }
}

impl NodeOp for ScriptNode {
    fn meta(&self) -> NodeMeta {
        script_meta(
            "script",
            ParamAccess::Item,
            "Run a Rhai script once per matched (x, y, z) item, like GhPython with item access. Results go to a, b, c; printed lines go to out.",
        )
    }

    fn eval(
        &self,
        inputs: &BTreeMap<String, DataTree<Value>>,
    ) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        run_script_node(inputs, false)
    }
}

impl NodeOp for ScriptListNode {
    fn meta(&self) -> NodeMeta {
        script_meta(
            "script_list",
            ParamAccess::List,
            "Run a Rhai script once per matched branch with x, y, z bound as arrays, like GhPython with list access. Results go to a, b, c; printed lines go to out.",
        )
    }

    fn eval(
        &self,
        inputs: &BTreeMap<String, DataTree<Value>>,
    ) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        run_script_node(inputs, true)
    }
}

/// One run's result for one output port: its items, and whether the script gave an array.
type PortResult = Option<(Vec<Value>, bool)>;

fn run_script_node(
    inputs: &BTreeMap<String, DataTree<Value>>,
    list_mode: bool,
) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
    let code = single_item(inputs, "code")?.as_text()?.to_string();
    let max_ops = single_item(inputs, "max_operations")?.as_int()?;
    if !(1..=MAX_OPERATIONS_LIMIT).contains(&max_ops) {
        return Err(CoreError::InvalidParameter(format!(
            "max_operations must be between 1 and {MAX_OPERATIONS_LIMIT}, got {max_ops}"
        )));
    }

    let log = Rc::new(RefCell::new(ScriptLog::default()));
    let engine = build_engine(max_ops as u64, Rc::clone(&log));
    let mut template = Scope::new();
    for name in DATA_INPUTS.iter().chain(&DATA_OUTPUTS) {
        template.push_dynamic(*name, Dynamic::UNIT);
    }
    let ast = engine
        .compile_with_scope(&template, &code)
        .map_err(|e| CoreError::Script(format!("does not compile: {e}")))?;

    // Only inputs that carry data take part in branch matching; the rest are `()`.
    let active: Vec<(usize, &DataTree<Value>)> = DATA_INPUTS
        .iter()
        .enumerate()
        .filter_map(|(idx, name)| inputs.get(*name).filter(|t| t.item_count() > 0).map(|t| (idx, t)))
        .collect();
    let trees: Vec<&DataTree<Value>> = active.iter().map(|(_, t)| *t).collect();

    let mut out_trees: [DataTree<Value>; 3] = Default::default();
    let mut assigned = [false; 3];
    for (path, slices) in DataTree::match_branches(&trees) {
        if list_mode {
            let mut bound = [Dynamic::UNIT, Dynamic::UNIT, Dynamic::UNIT];
            for ((idx, _), slice) in active.iter().zip(&slices) {
                bound[*idx] = Dynamic::from_array(slice.iter().map(value_to_dynamic).collect());
            }
            let results = run_once(&engine, &ast, bound, &format!("branch {path}"))?;
            for (k, result) in results.into_iter().enumerate() {
                assigned[k] |= result.is_some();
                let items = result.map(|(items, _)| items).unwrap_or_default();
                out_trees[k].insert_branch(path.clone(), items);
            }
        } else {
            let rows = zip_longest(&slices);
            let mut per_row: Vec<[PortResult; 3]> = Vec::with_capacity(rows.len());
            for (i, row) in rows.iter().enumerate() {
                let mut bound = [Dynamic::UNIT, Dynamic::UNIT, Dynamic::UNIT];
                for ((idx, _), value) in active.iter().zip(row) {
                    bound[*idx] = value_to_dynamic(value);
                }
                per_row.push(run_once(&engine, &ast, bound, &format!("branch {path}, item {i}"))?);
            }
            let run_count = per_row.len();
            for k in 0..DATA_OUTPUTS.len() {
                assigned[k] |= per_row.iter().any(|r| r[k].is_some());
                let any_array = per_row.iter().any(|r| matches!(r[k], Some((_, true))));
                if any_array && run_count > 1 {
                    // Like GhPython: a list from an item-access run gets its own child branch.
                    for (i, row) in per_row.iter_mut().enumerate() {
                        let items = row[k].take().map(|(items, _)| items).unwrap_or_default();
                        out_trees[k].insert_branch(path.child(i), items);
                    }
                } else {
                    let items = per_row
                        .iter_mut()
                        .flat_map(|row| row[k].take().map(|(items, _)| items).unwrap_or_default())
                        .collect();
                    out_trees[k].insert_branch(path.clone(), items);
                }
            }
        }
    }

    let mut out = BTreeMap::new();
    for ((name, tree), was_assigned) in DATA_OUTPUTS.iter().zip(out_trees).zip(assigned) {
        // An output the script never set stays empty instead of holding empty branches.
        let tree = if was_assigned { tree } else { DataTree::new() };
        out.insert((*name).to_string(), tree);
    }
    let log_text = log.borrow().text();
    out.insert(
        "out".to_string(),
        log_text.map(|t| DataTree::singleton(Value::Text(t))).unwrap_or_default(),
    );
    Ok(out)
}

fn single_item<'a>(
    inputs: &'a BTreeMap<String, DataTree<Value>>,
    name: &str,
) -> Result<&'a Value, CoreError> {
    let tree = inputs
        .get(name)
        .ok_or_else(|| CoreError::InvalidParameter(format!("missing input port '{name}'")))?;
    let mut items = tree.iter_items();
    match (items.next(), items.next()) {
        (Some(v), None) => Ok(v),
        _ => Err(CoreError::InvalidParameter(format!(
            "'{name}' takes exactly one item, got {}",
            tree.item_count()
        ))),
    }
}

/// Run the script once with fresh variables and read back `a`, `b`, `c`.
fn run_once(
    engine: &Engine,
    ast: &AST,
    bound: [Dynamic; 3],
    at: &str,
) -> Result<[PortResult; 3], CoreError> {
    let mut scope = Scope::new();
    for (name, value) in DATA_INPUTS.iter().zip(bound) {
        scope.push_dynamic(*name, value);
    }
    for name in DATA_OUTPUTS {
        scope.push_dynamic(name, Dynamic::UNIT);
    }
    let last = engine
        .eval_ast_with_scope::<Dynamic>(&mut scope, ast)
        .map_err(|e| CoreError::Script(format!("failed at {at}: {e}")))?;

    let mut results: [PortResult; 3] = [None, None, None];
    for (k, name) in DATA_OUTPUTS.iter().enumerate() {
        let mut value = scope.get_value::<Dynamic>(name).unwrap_or(Dynamic::UNIT);
        if k == 0 && value.is_unit() {
            value = last.clone();
        }
        results[k] = dynamic_to_values(engine, value).map_err(|msg| {
            CoreError::Script(format!("output '{name}' at {at}: {msg}"))
        })?;
    }
    Ok(results)
}

// ============================================================================
// Engine and log
// ============================================================================

#[derive(Default)]
struct ScriptLog {
    lines: Vec<String>,
    bytes: usize,
    truncated: bool,
}

impl ScriptLog {
    fn push(&mut self, line: String) {
        if self.truncated {
            return;
        }
        if self.lines.len() >= MAX_LOG_LINES || self.bytes + line.len() > MAX_LOG_BYTES {
            self.truncated = true;
            return;
        }
        self.bytes += line.len();
        self.lines.push(line);
    }

    fn text(&self) -> Option<String> {
        if self.lines.is_empty() && !self.truncated {
            return None;
        }
        let mut text = self.lines.join("\n");
        if self.truncated {
            text.push_str(&format!(
                "\n... log cut off after {} lines; print less to see more",
                self.lines.len()
            ));
        }
        Some(text)
    }
}

fn build_engine(max_operations: u64, log: Rc<RefCell<ScriptLog>>) -> Engine {
    let mut engine = Engine::new();
    engine
        .set_max_operations(max_operations)
        .set_max_call_levels(MAX_CALL_LEVELS)
        .set_max_expr_depths(MAX_EXPR_DEPTH, MAX_EXPR_DEPTH)
        .set_max_string_size(MAX_STRING_BYTES)
        .set_max_array_size(MAX_ARRAY_ITEMS)
        .set_max_map_size(MAX_MAP_ENTRIES)
        .set_strict_variables(true)
        .disable_symbol("eval");

    // Never let print() reach stdout: the MCP server speaks JSON-RPC there.
    let print_log = Rc::clone(&log);
    engine.on_print(move |s| print_log.borrow_mut().push(s.to_string()));
    engine.on_debug(move |s, _source, pos: Position| {
        let line = if pos.is_none() { s.to_string() } else { format!("[{pos}] {s}") };
        log.borrow_mut().push(line);
    });

    register_geometry(&mut engine);
    engine
}

// ============================================================================
// Value <-> Dynamic
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq)]
struct ScriptPoint(DVec3);

#[derive(Debug, Clone, Copy, PartialEq)]
struct ScriptVector(DVec3);

#[derive(Debug, Clone)]
struct ScriptCurve(Polyline);

#[derive(Debug, Clone)]
struct ScriptMesh(Mesh);

#[derive(Debug, Clone)]
struct ScriptBrep(Brep);

fn value_to_dynamic(value: &Value) -> Dynamic {
    match value {
        Value::Number(n) => Dynamic::from_float(*n),
        Value::Int(i) => Dynamic::from_int(*i),
        Value::Bool(b) => Dynamic::from_bool(*b),
        Value::Point(p) => Dynamic::from(ScriptPoint(*p)),
        Value::Vector(v) => Dynamic::from(ScriptVector(*v)),
        Value::Curve(c) => Dynamic::from(ScriptCurve(c.clone())),
        Value::Mesh(m) => Dynamic::from(ScriptMesh(m.clone())),
        Value::Brep(b) => Dynamic::from(ScriptBrep(b.clone())),
        Value::Text(t) => Dynamic::from(ImmutableString::from(t.as_str())),
    }
}

/// `()` gives no result; an array gives its elements; anything else gives one item.
fn dynamic_to_values(engine: &Engine, value: Dynamic) -> Result<PortResult, String> {
    if value.is_unit() {
        return Ok(None);
    }
    if value.is_array() {
        let array = value.into_array().map_err(str::to_string)?;
        let mut items = Vec::with_capacity(array.len());
        for (i, element) in array.into_iter().enumerate() {
            if element.is_unit() {
                continue;
            }
            if element.is_array() {
                return Err(format!(
                    "element {i} is an array; return a flat array (nested arrays are not supported)"
                ));
            }
            items.push(scalar_to_value(engine, element).map_err(|m| format!("element {i}: {m}"))?);
        }
        return Ok(Some((items, true)));
    }
    Ok(Some((vec![scalar_to_value(engine, value)?], false)))
}

fn scalar_to_value(engine: &Engine, value: Dynamic) -> Result<Value, String> {
    let finite = |v: DVec3, what: &str| {
        if v.is_finite() {
            Ok(v)
        } else {
            Err(format!("{what} has a non-finite coordinate"))
        }
    };
    if let Ok(n) = value.as_float() {
        return if n.is_finite() {
            Ok(Value::Number(n))
        } else {
            Err("number is not finite (NaN or infinity)".into())
        };
    }
    if let Ok(i) = value.as_int() {
        return Ok(Value::Int(i));
    }
    if let Ok(b) = value.as_bool() {
        return Ok(Value::Bool(b));
    }
    if let Ok(c) = value.as_char() {
        return Ok(Value::Text(c.to_string()));
    }
    if value.is_string() {
        return value.into_string().map(Value::Text).map_err(str::to_string);
    }
    if value.is::<ScriptPoint>() {
        return Ok(Value::Point(finite(value.cast::<ScriptPoint>().0, "point")?));
    }
    if value.is::<ScriptVector>() {
        return Ok(Value::Vector(finite(value.cast::<ScriptVector>().0, "vector")?));
    }
    if value.is::<ScriptCurve>() {
        return Ok(Value::Curve(value.cast::<ScriptCurve>().0));
    }
    if value.is::<ScriptMesh>() {
        return Ok(Value::Mesh(value.cast::<ScriptMesh>().0));
    }
    if value.is::<ScriptBrep>() {
        return Ok(Value::Brep(value.cast::<ScriptBrep>().0));
    }
    Err(format!(
        "cannot output a value of type '{}'; use numbers, ints, bools, strings, points, vectors, curves, meshes, breps or a flat array of them",
        engine.map_type_name(value.type_name())
    ))
}

// ============================================================================
// Geometry API for scripts
// ============================================================================

fn number(value: &Dynamic, what: &str) -> RhaiResult<f64> {
    let n = if let Ok(f) = value.as_float() {
        f
    } else if let Ok(i) = value.as_int() {
        i as f64
    } else {
        return Err(format!("{what} must be a number, got {}", value.type_name()).into());
    };
    if !n.is_finite() {
        return Err(format!("{what} must be finite").into());
    }
    Ok(n)
}

fn checked(v: DVec3, what: &str) -> RhaiResult<DVec3> {
    if v.is_finite() {
        Ok(v)
    } else {
        Err(format!("{what} produced a non-finite coordinate").into())
    }
}

fn xyz(x: &Dynamic, y: &Dynamic, z: &Dynamic, what: &str) -> RhaiResult<DVec3> {
    Ok(DVec3::new(
        number(x, &format!("{what} x"))?,
        number(y, &format!("{what} y"))?,
        number(z, &format!("{what} z"))?,
    ))
}

fn core_err(e: CoreError) -> Box<EvalAltResult> {
    e.to_string().into()
}

fn fmt_xyz(name: &str, v: DVec3) -> String {
    format!("{name}({}, {}, {})", v.x, v.y, v.z)
}

fn array_to_points(points: &Array) -> RhaiResult<Vec<DVec3>> {
    points
        .iter()
        .enumerate()
        .map(|(i, p)| {
            p.clone()
                .try_cast::<ScriptPoint>()
                .map(|p| p.0)
                .ok_or_else(|| format!("polyline element {i} is not a point").into())
        })
        .collect()
}

fn points_to_array(points: &[DVec3]) -> Array {
    points.iter().map(|p| Dynamic::from(ScriptPoint(*p))).collect()
}

macro_rules! register_xyz_accessors {
    ($engine:expr, $ty:ty) => {
        $engine
            .register_get("x", |p: &mut $ty| p.0.x)
            .register_get("y", |p: &mut $ty| p.0.y)
            .register_get("z", |p: &mut $ty| p.0.z)
            .register_set("x", |p: &mut $ty, v: Dynamic| -> RhaiResult<()> {
                p.0.x = number(&v, "x")?;
                Ok(())
            })
            .register_set("y", |p: &mut $ty, v: Dynamic| -> RhaiResult<()> {
                p.0.y = number(&v, "y")?;
                Ok(())
            })
            .register_set("z", |p: &mut $ty, v: Dynamic| -> RhaiResult<()> {
                p.0.z = number(&v, "z")?;
                Ok(())
            });
    };
}

fn register_geometry(engine: &mut Engine) {
    // Points
    engine
        .register_type_with_name::<ScriptPoint>("Point")
        .register_fn("point", |x: Dynamic, y: Dynamic, z: Dynamic| -> RhaiResult<ScriptPoint> {
            Ok(ScriptPoint(xyz(&x, &y, &z, "point")?))
        })
        .register_fn("to_string", |p: &mut ScriptPoint| fmt_xyz("point", p.0))
        .register_fn("to_debug", |p: &mut ScriptPoint| fmt_xyz("point", p.0))
        .register_fn("==", |a: ScriptPoint, b: ScriptPoint| a == b)
        .register_fn("!=", |a: ScriptPoint, b: ScriptPoint| a != b)
        .register_fn("+", |p: ScriptPoint, v: ScriptVector| -> RhaiResult<ScriptPoint> {
            Ok(ScriptPoint(checked(p.0 + v.0, "point + vector")?))
        })
        .register_fn("-", |p: ScriptPoint, v: ScriptVector| -> RhaiResult<ScriptPoint> {
            Ok(ScriptPoint(checked(p.0 - v.0, "point - vector")?))
        })
        .register_fn("-", |p: ScriptPoint, q: ScriptPoint| -> RhaiResult<ScriptVector> {
            Ok(ScriptVector(checked(p.0 - q.0, "point - point")?))
        })
        .register_fn("distance", |p: ScriptPoint, q: ScriptPoint| p.0.distance(q.0))
        .register_fn("to_vector", |p: ScriptPoint| ScriptVector(p.0));
    register_xyz_accessors!(engine, ScriptPoint);

    // Vectors
    engine
        .register_type_with_name::<ScriptVector>("Vector")
        .register_fn("vector", |x: Dynamic, y: Dynamic, z: Dynamic| -> RhaiResult<ScriptVector> {
            Ok(ScriptVector(xyz(&x, &y, &z, "vector")?))
        })
        .register_fn("to_string", |v: &mut ScriptVector| fmt_xyz("vector", v.0))
        .register_fn("to_debug", |v: &mut ScriptVector| fmt_xyz("vector", v.0))
        .register_fn("==", |a: ScriptVector, b: ScriptVector| a == b)
        .register_fn("!=", |a: ScriptVector, b: ScriptVector| a != b)
        .register_fn("+", |a: ScriptVector, b: ScriptVector| -> RhaiResult<ScriptVector> {
            Ok(ScriptVector(checked(a.0 + b.0, "vector + vector")?))
        })
        .register_fn("-", |a: ScriptVector, b: ScriptVector| -> RhaiResult<ScriptVector> {
            Ok(ScriptVector(checked(a.0 - b.0, "vector - vector")?))
        })
        .register_fn("-", |v: ScriptVector| ScriptVector(-v.0))
        .register_fn("*", |v: ScriptVector, s: f64| -> RhaiResult<ScriptVector> {
            Ok(ScriptVector(checked(v.0 * s, "vector * number")?))
        })
        .register_fn("*", |v: ScriptVector, s: i64| -> RhaiResult<ScriptVector> {
            Ok(ScriptVector(checked(v.0 * s as f64, "vector * number")?))
        })
        .register_fn("*", |s: f64, v: ScriptVector| -> RhaiResult<ScriptVector> {
            Ok(ScriptVector(checked(v.0 * s, "number * vector")?))
        })
        .register_fn("*", |s: i64, v: ScriptVector| -> RhaiResult<ScriptVector> {
            Ok(ScriptVector(checked(v.0 * s as f64, "number * vector")?))
        })
        .register_fn("/", |v: ScriptVector, s: f64| -> RhaiResult<ScriptVector> {
            Ok(ScriptVector(checked(v.0 / s, "vector / number")?))
        })
        .register_fn("/", |v: ScriptVector, s: i64| -> RhaiResult<ScriptVector> {
            Ok(ScriptVector(checked(v.0 / s as f64, "vector / number")?))
        })
        .register_fn("length", |v: &mut ScriptVector| v.0.length())
        .register_fn("unit", |v: &mut ScriptVector| -> RhaiResult<ScriptVector> {
            v.0.try_normalize()
                .map(ScriptVector)
                .ok_or_else(|| "cannot take the unit vector of a zero-length vector".into())
        })
        .register_fn("dot", |a: ScriptVector, b: ScriptVector| a.0.dot(b.0))
        .register_fn("cross", |a: ScriptVector, b: ScriptVector| ScriptVector(a.0.cross(b.0)))
        .register_fn("angle_deg", |a: ScriptVector, b: ScriptVector| -> RhaiResult<f64> {
            if a.0.length_squared() == 0.0 || b.0.length_squared() == 0.0 {
                return Err("cannot measure the angle of a zero-length vector".into());
            }
            Ok(a.0.angle_between(b.0).to_degrees())
        })
        .register_fn("to_point", |v: ScriptVector| ScriptPoint(v.0));
    register_xyz_accessors!(engine, ScriptVector);

    // Curves
    engine
        .register_type_with_name::<ScriptCurve>("Curve")
        .register_fn("polyline", |points: Array, closed: bool| -> RhaiResult<ScriptCurve> {
            Polyline::new(array_to_points(&points)?, closed).map(ScriptCurve).map_err(core_err)
        })
        .register_fn("polyline", |points: Array| -> RhaiResult<ScriptCurve> {
            Polyline::new(array_to_points(&points)?, false).map(ScriptCurve).map_err(core_err)
        })
        .register_fn("line", |a: ScriptPoint, b: ScriptPoint| -> RhaiResult<ScriptCurve> {
            Polyline::new(vec![a.0, b.0], false).map(ScriptCurve).map_err(core_err)
        })
        .register_fn("to_string", |c: &mut ScriptCurve| {
            format!("curve({} points, {})", c.0.points().len(), if c.0.is_closed() { "closed" } else { "open" })
        })
        .register_fn("to_debug", |c: &mut ScriptCurve| {
            format!("curve({} points, {})", c.0.points().len(), if c.0.is_closed() { "closed" } else { "open" })
        })
        .register_fn("length", |c: &mut ScriptCurve| -> RhaiResult<f64> { c.0.length().map_err(core_err) })
        .register_fn("points", |c: &mut ScriptCurve| points_to_array(c.0.points()))
        .register_fn("is_closed", |c: &mut ScriptCurve| c.0.is_closed())
        .register_fn("point_at", |c: &mut ScriptCurve, t: Dynamic| -> RhaiResult<ScriptPoint> {
            c.0.point_at(number(&t, "t")?).map(ScriptPoint).map_err(core_err)
        })
        .register_fn("closest_point", |c: &mut ScriptCurve, p: ScriptPoint| -> RhaiResult<ScriptPoint> {
            c.0.closest_point(p.0).map(|(q, _, _)| ScriptPoint(q)).map_err(core_err)
        });

    // Meshes and B-Reps pass through scripts; meshes expose their vertices.
    engine
        .register_type_with_name::<ScriptMesh>("Mesh")
        .register_fn("to_string", |m: &mut ScriptMesh| {
            format!("mesh({} vertices, {} faces)", m.0.vertices().len(), m.0.faces().len())
        })
        .register_fn("to_debug", |m: &mut ScriptMesh| {
            format!("mesh({} vertices, {} faces)", m.0.vertices().len(), m.0.faces().len())
        })
        .register_fn("vertex_count", |m: &mut ScriptMesh| m.0.vertices().len() as i64)
        .register_fn("face_count", |m: &mut ScriptMesh| m.0.faces().len() as i64)
        .register_fn("vertices", |m: &mut ScriptMesh| points_to_array(m.0.vertices()));
    engine
        .register_type_with_name::<ScriptBrep>("Brep")
        .register_fn("to_string", |_: &mut ScriptBrep| "brep".to_string())
        .register_fn("to_debug", |_: &mut ScriptBrep| "brep".to_string());
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{GraphDoc, default_registry, evaluate};

    fn run(doc: serde_json::Value) -> crate::Result<crate::EvalOutput> {
        let doc: GraphDoc = serde_json::from_value(doc).expect("graph json");
        evaluate(&doc, &default_registry())
    }

    fn tree(out: &crate::EvalOutput, node: &str, port: &str) -> DataTree<Value> {
        out.values.get(&(node.to_string(), port.to_string())).cloned().unwrap_or_default()
    }

    fn items(out: &crate::EvalOutput, node: &str, port: &str) -> Vec<Value> {
        tree(out, node, port).iter_items().cloned().collect()
    }

    fn err_text(result: crate::Result<crate::EvalOutput>) -> String {
        match result {
            Ok(_) => panic!("expected an error"),
            Err(e) => match e {
                crate::GraphError::Eval { message, .. } => message,
                other => other.to_string(),
            },
        }
    }

    #[test]
    fn item_script_maps_each_item_and_last_expression_goes_to_a() {
        let out = run(json!({
            "nodes": [
                {"id": "s", "op": "series", "inputs": {"start": 0.0, "step": 1.5, "count": 3}},
                {"id": "sc", "op": "script", "inputs": {"code": "x * 2"}}
            ],
            "wires": [{"from": "s.values", "to": "sc.x"}],
            "outputs": ["sc.a"]
        }))
        .unwrap();
        assert_eq!(
            items(&out, "sc", "a"),
            vec![Value::Number(0.0), Value::Number(3.0), Value::Number(6.0)]
        );
        assert!(tree(&out, "sc", "b").is_empty(), "unset outputs stay empty");
    }

    #[test]
    fn item_script_matches_inputs_longest_list_and_fills_several_outputs() {
        let out = run(json!({
            "nodes": [{
                "id": "sc", "op": "script",
                "inputs": {
                    "x": [1, 2, 3],
                    "y": 10,
                    "code": "a = x + y; b = x > 1; c = `item ${x}`;"
                }
            }]
        }))
        .unwrap();
        assert_eq!(items(&out, "sc", "a"), vec![Value::Int(11), Value::Int(12), Value::Int(13)]);
        assert_eq!(
            items(&out, "sc", "b"),
            vec![Value::Bool(false), Value::Bool(true), Value::Bool(true)]
        );
        assert_eq!(
            items(&out, "sc", "c"),
            vec![
                Value::Text("item 1".into()),
                Value::Text("item 2".into()),
                Value::Text("item 3".into())
            ]
        );
    }

    #[test]
    fn script_builds_points_vectors_and_curves() {
        let code = r#"
            let pts = [];
            for i in 0..=x {
                let t = i.to_float() / x.to_float() * 2.0 * PI();
                pts.push(point(cos(t), sin(t), i));
            }
            a = polyline(pts);
            b = pts[1] - pts[0];
            c = a.point_at(1.0);
        "#;
        let out = run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"x": 4, "code": code}}]
        }))
        .unwrap();
        let curve = items(&out, "sc", "a");
        let Value::Curve(c) = &curve[0] else { panic!("expected a curve, got {curve:?}") };
        assert_eq!(c.points().len(), 5);
        let Value::Vector(v) = items(&out, "sc", "b")[0] else { panic!("expected a vector") };
        assert!((v - DVec3::new(-1.0, 1.0, 1.0)).length() < 1e-12);
        let Value::Point(end) = items(&out, "sc", "c")[0] else { panic!("expected a point") };
        assert!((end - DVec3::new(1.0, 0.0, 4.0)).length() < 1e-9);
    }

    #[test]
    fn script_reads_wired_geometry() {
        let out = run(json!({
            "nodes": [
                {"id": "poly", "op": "polygon", "inputs": {"radius": 1.0, "sides": 4}},
                {"id": "sc", "op": "script", "inputs": {
                    "code": "a = x.length(); b = x.points().len(); c = x.is_closed();"
                }}
            ],
            "wires": [{"from": "poly.curve", "to": "sc.x"}]
        }))
        .unwrap();
        let Value::Number(len) = items(&out, "sc", "a")[0] else { panic!("expected a number") };
        assert!((len - 4.0 * 2f64.sqrt()).abs() < 1e-9);
        assert_eq!(items(&out, "sc", "b"), vec![Value::Int(4)]);
        assert_eq!(items(&out, "sc", "c"), vec![Value::Bool(true)]);
    }

    #[test]
    fn item_script_returning_arrays_puts_each_run_in_its_own_branch() {
        let out = run(json!({
            "nodes": [{
                "id": "sc", "op": "script",
                "inputs": {"x": [2, 3], "code": "let r = []; for i in 0..x { r.push(i); } r"}
            }]
        }))
        .unwrap();
        let t = tree(&out, "sc", "a");
        let branches: Vec<(String, usize)> =
            t.branches().iter().map(|(p, v)| (p.to_string(), v.len())).collect();
        assert_eq!(branches, vec![("{0;0}".to_string(), 2), ("{0;1}".to_string(), 3)]);
    }

    #[test]
    fn list_script_sees_whole_branches() {
        let out = run(json!({
            "nodes": [
                {"id": "s", "op": "series", "inputs": {"start": 1.0, "step": 1.0, "count": 4}},
                {"id": "sc", "op": "script_list", "inputs": {
                    "code": "let total = 0.0; for v in x { total += v; } a = total; b = x.len(); c = x.filter(|v| v > 2.0);"
                }}
            ],
            "wires": [{"from": "s.values", "to": "sc.x"}]
        }))
        .unwrap();
        assert_eq!(items(&out, "sc", "a"), vec![Value::Number(10.0)]);
        assert_eq!(items(&out, "sc", "b"), vec![Value::Int(4)]);
        assert_eq!(items(&out, "sc", "c"), vec![Value::Number(3.0), Value::Number(4.0)]);
    }

    #[test]
    fn print_goes_to_out_not_stdout() {
        let out = run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"x": [1, 2], "code": "print(`x is ${x}`);"}}]
        }))
        .unwrap();
        assert_eq!(items(&out, "sc", "out"), vec![Value::Text("x is 1\nx is 2".into())]);
        assert!(tree(&out, "sc", "a").is_empty());
    }

    #[test]
    fn syntax_errors_and_unknown_variables_fail_before_running() {
        let msg = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "a = (1 + ;"}}]
        })));
        assert!(msg.contains("does not compile"), "{msg}");
        let msg = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "a = w + 1;"}}]
        })));
        assert!(msg.contains("does not compile") && msg.contains('w'), "{msg}");
    }

    #[test]
    fn runaway_scripts_hit_the_operation_budget() {
        let msg = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "loop { }", "max_operations": 10000}}]
        })));
        assert!(msg.contains("script error: failed") && msg.contains("Too many operations"), "{msg}");
        let msg = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "1", "max_operations": 0}}]
        })));
        assert!(msg.contains("max_operations"), "{msg}");
    }

    #[test]
    fn scripts_cannot_eval_import_or_output_bad_values() {
        let msg = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "eval(\"1\")"}}]
        })));
        assert!(msg.contains("does not compile"), "{msg}");
        let msg = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "import \"x\" as m; 1"}}]
        })));
        assert!(msg.contains("does not compile"), "{msg}");
        let msg = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "#{ k: 1 }"}}]
        })));
        assert!(msg.contains("cannot output"), "{msg}");
        let msg = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "1.0 / 0.0"}}]
        })));
        assert!(msg.contains("not finite"), "{msg}");
        let msg = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "[[1], [2]]"}}]
        })));
        assert!(msg.contains("nested"), "{msg}");
    }

    #[test]
    fn script_output_feeds_downstream_nodes() {
        let out = run(json!({
            "nodes": [
                {"id": "sc", "op": "script", "inputs": {
                    "code": "[point(0, 0, 0), point(10, 0, 0), point(10, 5, 0)]"
                }},
                {"id": "pl", "op": "polyline", "inputs": {"closed": true}},
                {"id": "len", "op": "curve_length"}
            ],
            "wires": [
                {"from": "sc.a", "to": "pl.points"},
                {"from": "pl.curve", "to": "len.curve"}
            ],
            "outputs": ["len.length"]
        }))
        .unwrap();
        let Value::Number(len) = items(&out, "len", "length")[0] else { panic!("expected a number") };
        assert!((len - (10.0 + 5.0 + 125f64.sqrt())).abs() < 1e-9);
    }
}
