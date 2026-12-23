//! GhPython-style scripting nodes: `script` and `script_list` run a [Rhai](https://rhai.rs)
//! script, a small pure-Rust language, so a graph can hold custom logic that no built-in
//! operator covers.
//!
//! Inputs `x`, `y`, `z` are bound as script variables; the script assigns results to `a`, `b`,
//! `c`. If it leaves `a` unset, the value of its last expression goes to `a`, so `x * 2` is a
//! complete script. Lines it prints go to the `out` port.
//!
//! Scripts are sandboxed: no file, network or clock access, no `eval`, no module imports. Every
//! run is capped by an operation budget plus size limits on strings, arrays and nesting, and all
//! runs of one node together are capped by [`MAX_NODE_OPERATIONS`] and by the node's
//! `time_limit_s` input (default [`DEFAULT_TIME_LIMIT_S`], at most [`MAX_TIME_LIMIT_S`] seconds).
//!
//! An unwired data input reads as `()`. A data input that is wired but holds no items means
//! there is nothing to run on, so every output is empty and the script does not run.

use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::rc::Rc;
use std::time::{Duration, Instant};

use algo_core::{
    Brep, Building, CoreError, DataPath, DataTree, Drawing, LoadCase, Mesh, Plane, Polyline, Value, ValueType, zip_longest,
};
use glam::DVec3;
use rhai::{AST, Array, Dynamic, Engine, EvalAltResult, ImmutableString, Position, Scope};
use serde_json::json;

use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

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
/// Most geometry one run may copy into its outputs, counted as curve points, mesh vertices plus
/// faces and solid faces plus edges plus vertices. An array holding the same curve or mesh many
/// times costs nothing inside the script but becomes one copy per item on the way out.
const MAX_OUTPUT_COPY_SIZE: usize = 10_000_000;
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
            "Bound to the script variable `{name}` as an array of this branch's items. Leave unwired and `{name}` is `()`; wired but empty, the script does not run."
        ),
        _ => format!(
            "Bound to the script variable `{name}`, one item per run (longest-list matching with the other inputs). Leave unwired and `{name}` is `()`; wired but empty, the script does not run."
        ),
    };
    let output_desc = |name: &str| match access {
        ParamAccess::List => format!(
            "Value the script assigns to `{name}`; an array gives one item per element, `()` gives none."
        ),
        _ => format!(
            "Value the script assigns to `{name}`; an array gives several items, and then every output gets one branch per run (when the node runs more than once), `()` gives none."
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
        inputs.push(optional_port(name, ValueType::Any, access, &input_desc(name)));
    }
    inputs.push(port(
        "max_operations",
        ValueType::Int,
        ParamAccess::Item,
        Some(json!(DEFAULT_MAX_OPERATIONS)),
        "Operation budget for each run of the script, 1 to 100000000. A run that goes over fails instead of hanging; all runs of the node together are also capped at 100000000 operations and `time_limit_s`",
    ));
    inputs.push(port(
        "time_limit_s",
        ValueType::Number,
        ParamAccess::Item,
        Some(json!(DEFAULT_TIME_LIMIT_S)),
        "Wall-clock limit in seconds for all runs of the node together, above 0 and at most 600. The node fails once it runs longer; this also bounds native calls (such as sorting a large array) that the operation budget counts as one operation",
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
            "Run a Rhai script once per matched (x, y, z) item (item access). Results go to a, b, c; printed lines go to out.",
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
            "Run a Rhai script once per matched branch with x, y, z bound as arrays (list access). Results go to a, b, c; printed lines go to out.",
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

/// Total operations one node may use across all its runs.
pub const MAX_NODE_OPERATIONS: u64 = 100_000_000;
/// Default wall-clock limit in seconds for one node's runs together (`time_limit_s`). Rhai counts
/// a native call such as sorting a large array as one operation, so the operation budget alone
/// does not bound time.
pub const DEFAULT_TIME_LIMIT_S: f64 = 30.0;
/// Largest `time_limit_s` a graph may ask for.
pub const MAX_TIME_LIMIT_S: f64 = 600.0;

fn run_script_node(
    inputs: &BTreeMap<String, DataTree<Value>>,
    list_mode: bool,
) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
    let time_limit = single_item(inputs, "time_limit_s")?.as_number()?;
    if !(time_limit > 0.0 && time_limit <= MAX_TIME_LIMIT_S) {
        return Err(CoreError::InvalidParameter(format!(
            "time_limit_s must be above 0 and at most {MAX_TIME_LIMIT_S} seconds, got {time_limit}"
        )));
    }
    let budget = NodeBudget::new(MAX_NODE_OPERATIONS, Duration::from_secs_f64(time_limit));
    run_script_node_within(inputs, list_mode, budget)
}

fn run_script_node_within(
    inputs: &BTreeMap<String, DataTree<Value>>,
    list_mode: bool,
    budget: NodeBudget,
) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
    let code = single_item(inputs, "code")?.as_text()?.to_string();
    let max_ops = single_item(inputs, "max_operations")?.as_int()?;
    if !(1..=MAX_OPERATIONS_LIMIT).contains(&max_ops) {
        return Err(CoreError::InvalidParameter(format!(
            "max_operations must be between 1 and {MAX_OPERATIONS_LIMIT}, got {max_ops}"
        )));
    }

    // Unwired data ports are absent and read as `()`. A port that is wired (or given a literal)
    // but holds no items means there is nothing to run on, as with any other operator.
    let active: Vec<(usize, &DataTree<Value>)> = DATA_INPUTS
        .iter()
        .enumerate()
        .filter_map(|(idx, name)| inputs.get(*name).map(|t| (idx, t)))
        .collect();
    if active.iter().any(|(_, t)| t.item_count() == 0) {
        return Ok(empty_outputs());
    }

    let log = Rc::new(RefCell::new(ScriptLog::default()));
    let budget = Rc::new(budget);
    let engine = build_engine(max_ops as u64, Rc::clone(&log), Rc::clone(&budget));
    let mut template = Scope::new();
    for name in DATA_INPUTS.iter().chain(&DATA_OUTPUTS) {
        template.push_dynamic(*name, Dynamic::UNIT);
    }
    let ast = engine
        .compile_with_scope(&template, &code)
        .map_err(|e| CoreError::Script(format!("does not compile: {e}")))?;

    let trees: Vec<&DataTree<Value>> = active.iter().map(|(_, t)| *t).collect();
    // Every run's results, grouped by branch.
    let mut branches: Vec<(DataPath, Vec<[PortResult; 3]>)> = Vec::new();
    for (path, slices) in DataTree::match_branches(&trees) {
        // Convert each item once per branch; heavy geometry is shared, not copied, per run.
        let converted: Vec<Vec<Dynamic>> = slices
            .iter()
            .map(|slice| slice.iter().map(value_to_dynamic).collect())
            .collect();
        let mut runs = Vec::new();
        if list_mode {
            let mut bound = [Dynamic::UNIT, Dynamic::UNIT, Dynamic::UNIT];
            for ((idx, _), items) in active.iter().zip(converted) {
                bound[*idx] = Dynamic::from_array(items);
            }
            runs.push(run_once(&engine, &ast, &budget, bound, &format!("branch {path}"))?);
        } else {
            let lists: Vec<&[Dynamic]> = converted.iter().map(Vec::as_slice).collect();
            for (i, row) in zip_longest(&lists).into_iter().enumerate() {
                let mut bound = [Dynamic::UNIT, Dynamic::UNIT, Dynamic::UNIT];
                for ((idx, _), value) in active.iter().zip(row) {
                    bound[*idx] = value.clone();
                }
                runs.push(run_once(&engine, &ast, &budget, bound, &format!("branch {path}, item {i}"))?);
            }
        }
        branches.push((path, runs));
    }

    // Like GhPython, a list from an item-access run gets its own child branch. The choice is made
    // once for the whole node, for every output together, so all outputs keep the same tree shape
    // and each run's results stay paired by path.
    let total_runs: usize = branches.iter().map(|(_, runs)| runs.len()).sum();
    let graft = !list_mode
        && total_runs > 1
        && branches
            .iter()
            .flat_map(|(_, runs)| runs)
            .any(|r| r.iter().any(|port| matches!(port, Some((_, true)))));

    let mut out_trees: [DataTree<Value>; 3] = Default::default();
    let mut assigned = [false; 3];
    for (path, mut runs) in branches {
        for (k, out_tree) in out_trees.iter_mut().enumerate() {
            assigned[k] |= runs.iter().any(|r| r[k].is_some());
            if graft {
                for (i, run) in runs.iter_mut().enumerate() {
                    let items = run[k].take().map(|(items, _)| items).unwrap_or_default();
                    insert_new_branch(out_tree, path.child(i), items, DATA_OUTPUTS[k])?;
                }
            } else {
                let items = runs
                    .iter_mut()
                    .flat_map(|run| run[k].take().map(|(items, _)| items).unwrap_or_default())
                    .collect();
                insert_new_branch(out_tree, path.clone(), items, DATA_OUTPUTS[k])?;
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

fn empty_outputs() -> BTreeMap<String, DataTree<Value>> {
    DATA_OUTPUTS
        .iter()
        .chain(&["out"])
        .map(|name| ((*name).to_string(), DataTree::new()))
        .collect()
}

/// Insert a branch, failing instead of overwriting when the path is already taken (an input
/// tree holding both `{p}` and `{p;i}` branches would otherwise collide once grafted).
fn insert_new_branch(
    tree: &mut DataTree<Value>,
    path: DataPath,
    items: Vec<Value>,
    port: &str,
) -> Result<(), CoreError> {
    if tree.branches().contains_key(&path) {
        return Err(CoreError::Script(format!(
            "output '{port}' would write branch {path} twice; the input tree has branches nested inside each other, so flatten or simplify it first"
        )));
    }
    tree.insert_branch(path, items);
    Ok(())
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

/// Stands in for an output variable the script has not assigned yet, so an explicit `a = ()`
/// (no result) can be told apart from leaving `a` alone (its last expression becomes `a`).
#[derive(Debug, Clone, Copy)]
struct Unset;

/// Run the script once with fresh variables and read back `a`, `b`, `c`.
fn run_once(
    engine: &Engine,
    ast: &AST,
    budget: &NodeBudget,
    bound: [Dynamic; 3],
    at: &str,
) -> Result<[PortResult; 3], CoreError> {
    budget.check_time().map_err(|msg| CoreError::Script(format!("stopped before {at}: {msg}")))?;
    let mut scope = Scope::new();
    for (name, value) in DATA_INPUTS.iter().zip(bound) {
        scope.push_dynamic(*name, value);
    }
    for name in DATA_OUTPUTS {
        scope.push_dynamic(name, Dynamic::from(Unset));
    }
    let result = engine.eval_ast_with_scope::<Dynamic>(&mut scope, ast);
    budget.finish_run();
    let last = result.map_err(|e| match *e {
        EvalAltResult::ErrorTerminated(reason, _) => {
            CoreError::Script(format!("stopped at {at}: {reason}"))
        }
        e => CoreError::Script(format!("failed at {at}: {e}")),
    })?;

    let mut results: [PortResult; 3] = [None, None, None];
    let mut copied = 0usize;
    for (k, name) in DATA_OUTPUTS.iter().enumerate() {
        let mut value = scope.get_value::<Dynamic>(name).unwrap_or(Dynamic::UNIT);
        if value.is::<Unset>() {
            value = if k == 0 { last.clone() } else { Dynamic::UNIT };
        }
        if value.is::<Unset>() {
            value = Dynamic::UNIT;
        }
        results[k] = dynamic_to_values(engine, value, &mut copied).map_err(|msg| {
            CoreError::Script(format!("output '{name}' at {at}: {msg}"))
        })?;
    }
    Ok(results)
}

/// Work done by one node across all its runs, checked from the engine's progress callback.
struct NodeBudget {
    /// Operations used by finished runs.
    spent: Cell<u64>,
    /// Operations used so far by the current run.
    current: Cell<u64>,
    max_operations: u64,
    max_time: Duration,
    deadline: Instant,
}

impl NodeBudget {
    fn new(max_operations: u64, max_time: Duration) -> Self {
        Self {
            spent: Cell::new(0),
            current: Cell::new(0),
            max_operations,
            max_time,
            deadline: Instant::now() + max_time,
        }
    }

    fn check_time(&self) -> Result<(), String> {
        if Instant::now() > self.deadline {
            Err(format!(
                "the script node ran longer than {} seconds in all; give it less work or fewer items, or raise time_limit_s",
                self.max_time.as_secs_f64()
            ))
        } else {
            Ok(())
        }
    }

    /// Called with the current run's operation count; `Err` stops the script.
    fn progress(&self, ops: u64) -> Result<(), String> {
        self.current.set(ops);
        if self.spent.get() + ops > self.max_operations {
            return Err(format!(
                "the script node went over {} operations across all its runs; give it less work or fewer items",
                self.max_operations
            ));
        }
        // Reading the clock every operation would be slow; every 256 is plenty.
        if ops & 0xFF == 0 {
            self.check_time()?;
        }
        Ok(())
    }

    fn finish_run(&self) {
        self.spent.set(self.spent.get() + self.current.replace(0));
    }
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

fn build_engine(max_operations: u64, log: Rc<RefCell<ScriptLog>>, budget: Rc<NodeBudget>) -> Engine {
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
    engine.on_progress(move |ops| budget.progress(ops).err().map(Dynamic::from));
    engine.register_type_with_name::<Unset>("unset");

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

#[derive(Debug, Clone, Copy, PartialEq)]
struct ScriptPlane(Plane);

#[derive(Debug, Clone)]
struct ScriptCurve(Rc<Polyline>);

#[derive(Debug, Clone)]
struct ScriptMesh(Rc<Mesh>);

#[derive(Debug, Clone)]
struct ScriptBrep(Rc<Brep>);

/// Scripts can pass a drawing on, but not look inside it.
#[derive(Debug, Clone)]
struct ScriptDrawing(Rc<Drawing>);

/// Scripts can pass a building on, but not look inside it.
#[derive(Debug, Clone)]
struct ScriptBuilding(Rc<Building>);

/// Scripts can pass a load case on, but not look inside it.
#[derive(Debug, Clone)]
struct ScriptLoadCase(Rc<LoadCase>);

fn value_to_dynamic(value: &Value) -> Dynamic {
    match value {
        Value::Number(n) => Dynamic::from_float(*n),
        Value::Int(i) => Dynamic::from_int(*i),
        Value::Bool(b) => Dynamic::from_bool(*b),
        Value::Point(p) => Dynamic::from(ScriptPoint(*p)),
        Value::Vector(v) => Dynamic::from(ScriptVector(*v)),
        Value::Plane(p) => Dynamic::from(ScriptPlane(*p)),
        Value::Curve(c) => Dynamic::from(ScriptCurve(Rc::new(c.clone()))),
        Value::Mesh(m) => Dynamic::from(ScriptMesh(Rc::new(m.clone()))),
        Value::Brep(b) => Dynamic::from(ScriptBrep(Rc::new(b.clone()))),
        Value::Drawing(d) => Dynamic::from(ScriptDrawing(Rc::new(d.clone()))),
        Value::Building(b) => Dynamic::from(ScriptBuilding(Rc::new(b.clone()))),
        Value::LoadCase(c) => Dynamic::from(ScriptLoadCase(Rc::new(c.clone()))),
        Value::Text(t) => Dynamic::from(ImmutableString::from(t.as_str())),
    }
}

/// Take shared geometry out of its `Rc`, copying only when a script still holds another handle.
/// `size` is the geometry's size for [`MAX_OUTPUT_COPY_SIZE`]; `copied` adds up what was copied.
fn unshare<T: Clone>(
    rc: Rc<T>,
    size: impl FnOnce(&T) -> usize,
    copied: &mut usize,
) -> Result<T, String> {
    match Rc::try_unwrap(rc) {
        Ok(owned) => Ok(owned),
        Err(rc) => {
            *copied = copied.saturating_add(size(&rc).max(1));
            if *copied > MAX_OUTPUT_COPY_SIZE {
                return Err(format!(
                    "the output repeats the same geometry so often that copying it would take more than {MAX_OUTPUT_COPY_SIZE} points, vertices and faces; output fewer copies"
                ));
            }
            Ok((*rc).clone())
        }
    }
}

/// `()` gives no result; an array gives its elements; anything else gives one item.
fn dynamic_to_values(
    engine: &Engine,
    value: Dynamic,
    copied: &mut usize,
) -> Result<PortResult, String> {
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
            items.push(
                scalar_to_value(engine, element, copied)
                    .map_err(|m| format!("element {i}: {m}"))?,
            );
        }
        return Ok(Some((items, true)));
    }
    Ok(Some((vec![scalar_to_value(engine, value, copied)?], false)))
}

fn scalar_to_value(engine: &Engine, value: Dynamic, copied: &mut usize) -> Result<Value, String> {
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
    if value.is::<ScriptPlane>() {
        return Ok(Value::Plane(value.cast::<ScriptPlane>().0));
    }
    if value.is::<ScriptCurve>() {
        let curve = unshare(value.cast::<ScriptCurve>().0, |c| c.points().len(), copied)?;
        return Ok(Value::Curve(curve));
    }
    if value.is::<ScriptMesh>() {
        let mesh = unshare(
            value.cast::<ScriptMesh>().0,
            |m| m.vertices().len() + m.faces().len(),
            copied,
        )?;
        return Ok(Value::Mesh(mesh));
    }
    if value.is::<ScriptDrawing>() {
        let drawing = unshare(value.cast::<ScriptDrawing>().0, |d| d.entities.len(), copied)?;
        return Ok(Value::Drawing(drawing));
    }
    if value.is::<ScriptBuilding>() {
        let building = unshare(value.cast::<ScriptBuilding>().0, |b| b.part_count(), copied)?;
        return Ok(Value::Building(building));
    }
    if value.is::<ScriptLoadCase>() {
        let size = |c: &LoadCase| c.point_loads.len() + c.line_loads_kn_m.len();
        return Ok(Value::LoadCase(unshare(value.cast::<ScriptLoadCase>().0, size, copied)?));
    }
    if value.is::<ScriptBrep>() {
        let size = |b: &Brep| {
            let s = b.stats();
            s.face_count + s.edge_count + s.vertex_count
        };
        return Ok(Value::Brep(unshare(
            value.cast::<ScriptBrep>().0,
            size,
            copied,
        )?));
    }
    Err(format!(
        "cannot output a value of type '{}'; use numbers, ints, bools, strings, points, vectors, planes, curves, meshes, breps or a flat array of them",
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

    // Planes
    let show = |p: &mut ScriptPlane| {
        format!("plane({}, {})", fmt_xyz("point", p.0.origin()), fmt_xyz("vector", p.0.normal()))
    };
    engine
        .register_type_with_name::<ScriptPlane>("Plane")
        .register_fn("plane", |origin: ScriptPoint, normal: ScriptVector| -> RhaiResult<ScriptPlane> {
            Plane::new(origin.0, normal.0, None).map(ScriptPlane).map_err(core_err)
        })
        .register_fn("plane", |origin: ScriptPoint, normal: ScriptVector, x_axis: ScriptVector| -> RhaiResult<ScriptPlane> {
            Plane::new(origin.0, normal.0, Some(x_axis.0)).map(ScriptPlane).map_err(core_err)
        })
        .register_fn("to_string", show)
        .register_fn("to_debug", show)
        .register_get("origin", |p: &mut ScriptPlane| ScriptPoint(p.0.origin()))
        .register_get("x_axis", |p: &mut ScriptPlane| ScriptVector(p.0.x_axis()))
        .register_get("y_axis", |p: &mut ScriptPlane| ScriptVector(p.0.y_axis()))
        .register_get("normal", |p: &mut ScriptPlane| ScriptVector(p.0.normal()))
        .register_fn("point_at", |p: &mut ScriptPlane, x: Dynamic, y: Dynamic| -> RhaiResult<ScriptPoint> {
            Ok(ScriptPoint(checked(p.0.at(number(&x, "x")?, number(&y, "y")?), "point on plane")?))
        });

    // Curves
    engine
        .register_type_with_name::<ScriptCurve>("Curve")
        .register_fn("polyline", |points: Array, closed: bool| -> RhaiResult<ScriptCurve> {
            Polyline::new(array_to_points(&points)?, closed).map(|c| ScriptCurve(Rc::new(c))).map_err(core_err)
        })
        .register_fn("polyline", |points: Array| -> RhaiResult<ScriptCurve> {
            Polyline::new(array_to_points(&points)?, false).map(|c| ScriptCurve(Rc::new(c))).map_err(core_err)
        })
        .register_fn("line", |a: ScriptPoint, b: ScriptPoint| -> RhaiResult<ScriptCurve> {
            Polyline::new(vec![a.0, b.0], false).map(|c| ScriptCurve(Rc::new(c))).map_err(core_err)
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
    fn outputting_one_curve_many_times_is_an_error_not_an_out_of_memory_abort() {
        // Inside the script the array holds a million handles to one 20,000-point curve; copying
        // each into the output would take hundreds of gigabytes.
        let code = "let pts = []; for i in 0..20000 { pts.push(point(i.to_float(), 0.0, 0.0)); } \
                    let c = polyline(pts); let a = []; a.pad(1000000, c); a";
        let msg = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": code, "max_operations": 10000000}}]
        })));
        assert!(msg.contains("output fewer copies"), "{msg}");

        // A handful of copies is fine.
        let out = run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "let c = polyline([point(0.0, 0.0, 0.0), point(1.0, 0.0, 0.0)]); [c, c, c]"}}]
        }))
        .unwrap();
        assert_eq!(items(&out, "sc", "a").len(), 3);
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

    fn inputs_with(code: &str, data: &[(&str, DataTree<Value>)]) -> BTreeMap<String, DataTree<Value>> {
        let mut inputs = BTreeMap::new();
        inputs.insert("code".to_string(), DataTree::singleton(Value::Text(code.into())));
        inputs.insert(
            "max_operations".to_string(),
            DataTree::singleton(Value::Int(DEFAULT_MAX_OPERATIONS)),
        );
        inputs.insert("time_limit_s".to_string(), DataTree::singleton(Value::Number(DEFAULT_TIME_LIMIT_S)));
        for (name, tree) in data {
            inputs.insert((*name).to_string(), tree.clone());
        }
        inputs
    }

    #[test]
    fn wired_but_empty_input_gives_empty_outputs_without_running() {
        let out = run(json!({
            "nodes": [
                {"id": "src", "op": "script", "inputs": {"code": "a = []"}},
                {"id": "lit", "op": "script", "inputs": {"code": "x * 2", "x": []}},
                {"id": "sc", "op": "script", "inputs": {"code": "print(\"ran\"); x * 2"}},
                {"id": "mixed", "op": "script", "inputs": {"code": "a = x + y", "x": [1, 2]}}
            ],
            "wires": [
                {"from": "src.a", "to": "sc.x"},
                {"from": "src.a", "to": "mixed.y"}
            ]
        }))
        .unwrap();
        for node in ["lit", "sc", "mixed"] {
            assert!(tree(&out, node, "a").is_empty(), "{node}.a should be empty");
            assert!(tree(&out, node, "out").is_empty(), "{node} should not have run");
        }
    }

    #[test]
    fn explicit_unit_keeps_a_empty_but_untouched_a_takes_last_expression() {
        let out = run(json!({
            "nodes": [
                {"id": "set", "op": "script", "inputs": {"x": [1, 2], "code": "b = x * 2; a = (); x"}},
                {"id": "last", "op": "script", "inputs": {"x": [1, 2], "code": "b = x * 2; x + 100"}}
            ]
        }))
        .unwrap();
        assert!(tree(&out, "set", "a").is_empty());
        assert_eq!(items(&out, "set", "b"), vec![Value::Int(2), Value::Int(4)]);
        assert_eq!(items(&out, "last", "a"), vec![Value::Int(101), Value::Int(102)]);
    }

    #[test]
    fn grafting_is_decided_once_for_every_output_and_branch() {
        let mut x = DataTree::new();
        x.insert_branch(DataPath::new(vec![0]), vec![Value::Int(1), Value::Int(2), Value::Int(3)]);
        x.insert_branch(DataPath::new(vec![1]), vec![Value::Int(7)]);
        let out = run_script_node(&inputs_with("a = [x, x * 10]; b = x;", &[("x", x)]), false).unwrap();
        let paths = |port: &str| out[port].branches().keys().map(|p| p.to_string()).collect::<Vec<_>>();
        let expected = vec!["{0;0}", "{0;1}", "{0;2}", "{1;0}"];
        assert_eq!(paths("a"), expected);
        assert_eq!(paths("b"), expected, "b keeps the same shape as a, so results stay paired");
        assert_eq!(out["b"].branches()[&DataPath::new(vec![0, 2])], vec![Value::Int(3)]);
        assert_eq!(out["a"].branches()[&DataPath::new(vec![1, 0])], vec![Value::Int(7), Value::Int(70)]);
    }

    #[test]
    fn node_wide_operation_total_stops_many_cheap_runs() {
        let x = DataTree::from_list((0..50).map(Value::Int).collect());
        let budget = NodeBudget::new(20_000, Duration::from_secs(60));
        let err = run_script_node_within(&inputs_with("let t = 0; for i in 0..1000 { t += i; } x", &[("x", x)]), false, budget)
            .unwrap_err()
            .to_string();
        assert!(err.contains("operations across all its runs"), "{err}");
    }

    #[test]
    fn time_limit_is_set_per_node_and_checked() {
        let code = "let s = []; s.pad(100000, 1.0); for i in 0..100000 { s.reverse(); } 1";
        let started = Instant::now();
        let err = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": code, "time_limit_s": 0.2}}]
        })));
        assert!(err.contains("ran longer than 0.2 seconds"), "{err}");
        assert!(started.elapsed() < Duration::from_secs(10), "stopped too late: {:?}", started.elapsed());

        for bad in [json!(0), json!(-1.0), json!(601)] {
            let err = err_text(run(json!({
                "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "1", "time_limit_s": bad}}]
            })));
            assert!(err.contains("time_limit_s must be above 0 and at most 600"), "{err}");
        }
        let ok = run(json!({
            "nodes": [{"id": "sc", "op": "script_list", "inputs": {"code": "1", "time_limit_s": 600}}]
        }));
        assert!(ok.is_ok(), "{:?}", ok.err());
    }

    #[test]
    fn wall_clock_limit_stops_expensive_native_calls() {
        let code = "let s = []; s.pad(100000, 1.0); for i in 0..100000 { s.reverse(); } 1";
        let budget = NodeBudget::new(MAX_NODE_OPERATIONS, Duration::from_millis(200));
        let started = Instant::now();
        let err = run_script_node_within(&inputs_with(code, &[]), false, budget).unwrap_err().to_string();
        assert!(err.contains("ran longer than"), "{err}");
        assert!(started.elapsed() < Duration::from_secs(10), "stopped too late: {:?}", started.elapsed());
    }

    #[test]
    fn text_literals_are_rejected_on_data_ports() {
        let err = err_text(run(json!({
            "nodes": [{"id": "sc", "op": "script", "inputs": {"code": "x", "x": "5"}}]
        })));
        assert!(err.contains("text literal"), "{err}");
    }
}
