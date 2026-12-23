//! Anemone-style loops inside an acyclic graph.
//!
//! A loop is a `loop_start` / `loop_end` pair joined by a wire from `loop_start.loop` to
//! `loop_end.loop`. The graph itself stays a DAG: the evaluator carries `loop_end`'s data back
//! to `loop_start` and re-runs the nodes between them (the loop's *body*) once per pass.
//!
//! The body of a loop is every node that can be reached from its `loop_start` without passing
//! through its `loop_end`. Each of those nodes must feed the `loop_end`, so that it is clear which
//! pass a value belongs to. That rule also forces loops to nest cleanly. A loop whose `loop_end` is
//! in another loop's body runs whole on every pass of that loop, so all of it is in that body too.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use algo_core::{DataPath, DataTree, Value};

use crate::error::{GraphError, Result, ValidationIssue};
use crate::eval::Evaluator;
use crate::schema::{Endpoint, GraphView};

pub const LOOP_START_OP: &str = "loop_start";
pub const LOOP_END_OP: &str = "loop_end";
/// Port joining a `loop_start` to its `loop_end`.
pub const LOOP_TOKEN_PORT: &str = "loop";
/// Number of state slots (`data_0` .. `data_3`) a loop carries from pass to pass.
pub const LOOP_SLOTS: usize = 4;
/// Largest `iterations` a single `loop_start` accepts.
pub const MAX_LOOP_ITERATIONS: i64 = 10_000;
/// Largest number of loop passes one evaluation may run, counting every pass of nested loops.
pub const MAX_TOTAL_LOOP_PASSES: u64 = 100_000;
/// Largest size a `loop_end` may record across its `history_*` outputs, counted by
/// [`history_weight`]: 1 per number, point or similar item, a curve's point count, a mesh's
/// vertex plus face count, a solid's face, edge and vertex count.
pub const MAX_LOOP_HISTORY_SIZE: usize = 5_000_000;
/// Largest size the state a loop carries into its next pass may have, counted like
/// [`MAX_LOOP_HISTORY_SIZE`], so a body that grows its data every pass stops with an error
/// before it runs out of memory.
pub const MAX_LOOP_STATE_SIZE: usize = 5_000_000;

pub fn data_port(slot: usize) -> String {
    format!("data_{slot}")
}

pub fn history_port(slot: usize) -> String {
    format!("history_{slot}")
}

/// One `loop_start` / `loop_end` pair and the nodes it repeats.
#[derive(Debug, Clone)]
pub(crate) struct LoopInfo {
    pub start: String,
    pub end: String,
    pub body: BTreeSet<String>,
}

/// All loops of a graph, keyed by the id of their `loop_end`.
#[derive(Debug, Clone, Default)]
pub(crate) struct LoopPlan {
    pub loops: BTreeMap<String, LoopInfo>,
    /// For each node inside a loop body, the `loop_end` id of the innermost loop that runs it.
    pub owner: BTreeMap<String, String>,
}

fn issue(
    code: &'static str,
    node_id: &str,
    port: Option<&str>,
    message: String,
    suggestion: Option<String>,
) -> ValidationIssue {
    ValidationIssue {
        code,
        node_id: Some(node_id.to_string()),
        port: port.map(str::to_string),
        message,
        suggestion,
    }
}

/// Find the loops of an acyclic graph and check that they are well formed.
pub(crate) fn analyze(doc: &GraphView<'_>) -> (LoopPlan, Vec<ValidationIssue>) {
    let mut issues = Vec::new();
    let op_of: BTreeMap<&str, &str> = doc
        .nodes
        .iter()
        .map(|n| (n.id.as_str(), n.op.as_str()))
        .collect();
    let is_start = |id: &str| op_of.get(id) == Some(&LOOP_START_OP);
    let is_end = |id: &str| op_of.get(id) == Some(&LOOP_END_OP);

    let mut forward: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut backward: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let mut ends_of_start: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut start_of_end: BTreeMap<String, String> = BTreeMap::new();

    for wire in doc.wires {
        let (Some(src), Some(dst)) = (Endpoint::parse(&wire.from), Endpoint::parse(&wire.to))
        else {
            continue;
        };
        forward
            .entry(src.node_id.clone())
            .or_default()
            .insert(dst.node_id.clone());
        backward
            .entry(dst.node_id.clone())
            .or_default()
            .insert(src.node_id.clone());

        let from_token = is_start(&src.node_id) && src.port == LOOP_TOKEN_PORT;
        let to_token = is_end(&dst.node_id) && dst.port == LOOP_TOKEN_PORT;
        match (from_token, to_token) {
            (true, true) => {
                ends_of_start.entry(src.node_id.clone()).or_default().push(dst.node_id.clone());
                start_of_end.insert(dst.node_id.clone(), src.node_id.clone());
            }
            (true, false) => issues.push(issue(
                "LOOP_TOKEN_MISWIRED",
                &dst.node_id,
                Some(&dst.port),
                format!(
                    "'{}' joins a loop_start to its loop_end and can only be wired to a loop_end's 'loop' input, not to '{}'",
                    wire.from, wire.to
                ),
                Some("wire data through the 'data_*' ports instead".into()),
            )),
            (false, true) => issues.push(issue(
                "LOOP_TOKEN_MISWIRED",
                &dst.node_id,
                Some(&dst.port),
                format!(
                    "'{}' must be wired from a loop_start's 'loop' output, not from '{}'",
                    wire.to, wire.from
                ),
                None,
            )),
            (false, false) => {}
        }
    }

    for node in doc.nodes {
        if node.op == LOOP_END_OP {
            if node.inputs.contains_key(LOOP_TOKEN_PORT) {
                issues.push(issue(
                    "LOOP_TOKEN_MISWIRED",
                    &node.id,
                    Some(LOOP_TOKEN_PORT),
                    format!(
                        "'{}.loop' cannot be a literal; wire it from a loop_start's 'loop' output",
                        node.id
                    ),
                    None,
                ));
            }
        } else if node.op == LOOP_START_OP {
            match ends_of_start.get(&node.id).map_or(0, Vec::len) {
                0 => issues.push(issue(
                    "LOOP_START_UNPAIRED",
                    &node.id,
                    Some(LOOP_TOKEN_PORT),
                    format!("loop_start '{}' has no loop_end", node.id),
                    Some(format!(
                        "add a loop_end node and wire '{}.loop' to its 'loop' input",
                        node.id
                    )),
                )),
                1 => {}
                _ => issues.push(issue(
                    "LOOP_START_MULTIPLE_ENDS",
                    &node.id,
                    Some(LOOP_TOKEN_PORT),
                    format!(
                        "loop_start '{}' is wired to {} loop_end nodes; a loop has exactly one",
                        node.id,
                        ends_of_start[&node.id].len()
                    ),
                    None,
                )),
            }
        }
    }

    let mut plan = LoopPlan::default();
    for (end, start) in &start_of_end {
        if ends_of_start.get(start).map_or(0, Vec::len) != 1 {
            continue;
        }
        let ancestors = reach(&backward, end, None);
        let downstream = reach(&forward, start, Some(end));
        let (body, leaks): (BTreeSet<String>, BTreeSet<String>) = downstream
            .into_iter()
            .filter(|id| id != end && op_of.contains_key(id.as_str()))
            .partition(|id| ancestors.contains(id));
        // Report only where the leak begins: nodes fed straight from the loop_start or the body.
        // Nodes further downstream are fixed by the same rewiring.
        for id in &leaks {
            let fed_from_loop = backward
                .get(id)
                .is_some_and(|srcs| srcs.iter().any(|s| s == start || body.contains(s)));
            if fed_from_loop {
                issues.push(issue(
                    "LOOP_BODY_LEAK",
                    id,
                    None,
                    format!(
                        "node '{id}' uses data from loop_start '{start}' but does not feed its loop_end '{end}', so it is unclear which pass it belongs to"
                    ),
                    Some(format!(
                        "wire it into '{end}' so it runs inside the loop, or take the loop's result from '{end}' outputs"
                    )),
                ));
            }
        }
        plan.loops.insert(
            end.clone(),
            LoopInfo {
                start: start.clone(),
                end: end.clone(),
                body,
            },
        );
    }

    include_nested_loops(&mut plan.loops);

    // Each body node belongs to the innermost loop around it. Loops that share nodes must nest:
    // one loop's end sits in the other's body. The leak rule above already guarantees this; the
    // check below keeps the evaluator safe if that ever changes.
    let mut containing: BTreeMap<&str, Vec<&LoopInfo>> = BTreeMap::new();
    for info in plan.loops.values() {
        for id in &info.body {
            containing.entry(id.as_str()).or_default().push(info);
        }
    }
    let mut owner = BTreeMap::new();
    for (id, loops) in containing {
        let innermost = loops.iter().find(|l| {
            loops
                .iter()
                .all(|other| other.end == l.end || other.body.contains(&l.end))
        });
        match innermost {
            Some(l) => {
                owner.insert(id.to_string(), l.end.clone());
            }
            None => issues.push(issue(
                "LOOP_CROSSING",
                id,
                None,
                format!(
                    "node '{id}' sits inside loops that cross each other ({}); loops must nest",
                    loops
                        .iter()
                        .map(|l| format!("'{}'", l.end))
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
                None,
            )),
        }
    }
    plan.owner = owner;
    (plan, issues)
}

/// Add to each loop's body the whole of every loop that ends in it. The search from the outer
/// `loop_start` misses the parts of an inner loop that read no outer data: a `loop_start` with
/// literal inputs only, and the nodes fed from it alone. Repeats until nothing is added, so that
/// loops nested deeper come along.
fn include_nested_loops(loops: &mut BTreeMap<String, LoopInfo>) {
    loop {
        let mut missing: Vec<(String, BTreeSet<String>)> = Vec::new();
        for (end, info) in loops.iter() {
            let nested: BTreeSet<String> = info
                .body
                .iter()
                .filter_map(|id| loops.get(id))
                .flat_map(|inner| std::iter::once(&inner.start).chain(&inner.body))
                .filter(|id| !info.body.contains(*id))
                .cloned()
                .collect();
            if !nested.is_empty() {
                missing.push((end.clone(), nested));
            }
        }
        if missing.is_empty() {
            return;
        }
        for (end, nested) in missing {
            loops.get_mut(&end).expect("key of this map").body.extend(nested);
        }
    }
}

/// Nodes reachable from `from` along `edges`, not counting `from` and not going past `stop`.
fn reach(
    edges: &BTreeMap<String, BTreeSet<String>>,
    from: &str,
    stop: Option<&str>,
) -> BTreeSet<String> {
    let mut seen = BTreeSet::new();
    let mut queue = VecDeque::from([from.to_string()]);
    while let Some(id) = queue.pop_front() {
        if Some(id.as_str()) == stop && id != from {
            continue;
        }
        for next in edges.get(&id).into_iter().flatten() {
            if seen.insert(next.clone()) {
                queue.push_back(next.clone());
            }
        }
    }
    seen
}

fn loop_error(node_id: &str, message: String) -> GraphError {
    GraphError::Eval {
        node_id: node_id.to_string(),
        op: LOOP_END_OP.to_string(),
        message,
    }
}

/// Read the pass count from a `loop_start`'s `iterations` input: one whole number, which may
/// arrive as an int or as a number (math nodes output numbers).
pub fn iteration_count(tree: Option<&DataTree<Value>>) -> std::result::Result<i64, String> {
    let items: Vec<&Value> = tree.map(|t| t.iter_items().collect()).unwrap_or_default();
    let value = match items.as_slice() {
        [] => return Err("'iterations' is empty".to_string()),
        [v] => *v,
        many => {
            return Err(format!(
                "'iterations' must be a single whole number, got {} items",
                many.len()
            ));
        }
    };
    let n = value
        .as_number()
        .map_err(|e| format!("'iterations': {e}"))?;
    if !n.is_finite() || n.fract() != 0.0 || !(0.0..=MAX_LOOP_ITERATIONS as f64).contains(&n) {
        return Err(format!(
            "'iterations' must be a whole number from 0 to {MAX_LOOP_ITERATIONS}, got {n}"
        ));
    }
    Ok(n as i64)
}

/// Read a boolean flag port. `any` reads the whole tree (true when any item is true); otherwise
/// the port takes one item. Items that are not booleans are an error, not false.
fn flag(
    inputs: &BTreeMap<String, DataTree<Value>>,
    port: &str,
    any: bool,
) -> std::result::Result<bool, String> {
    let Some(tree) = inputs.get(port) else {
        return Ok(false);
    };
    if !any && tree.item_count() > 1 {
        return Err(format!(
            "'{port}' takes a single boolean, got {} items",
            tree.item_count()
        ));
    }
    let mut result = false;
    for v in tree.iter_items() {
        result |= v.as_bool().map_err(|e| format!("'{port}': {e}"))?;
    }
    Ok(result)
}

/// Size of one recorded item for [`MAX_LOOP_HISTORY_SIZE`].
pub fn history_weight(v: &Value) -> usize {
    match v {
        Value::Curve(c) => c.points().len().max(1),
        Value::Mesh(m) => (m.vertices().len() + m.faces().len()).max(1),
        Value::Drawing(d) => d.entities.len().max(1),
        Value::Building(b) => b.part_count().max(1),
        Value::LoadCase(c) => (c.point_loads.len() + c.line_loads_kn_m.len()).max(1),
        Value::Brep(b) => {
            let s = b.stats();
            (s.face_count + s.edge_count + s.vertex_count).max(1)
        }
        _ => 1,
    }
}

/// Run the loop that ends at `end_id`: every pass sets the `loop_start` outputs to the current
/// state, evaluates the body and reads the next state from the `loop_end` inputs.
pub(crate) fn run_loop(
    ev: &mut Evaluator<'_>,
    end_id: &str,
    values: &mut BTreeMap<(String, String), DataTree<Value>>,
) -> Result<()> {
    let info = ev.plan.loops.get(end_id).expect("validated loop").clone();
    let start_inputs = ev.gather_inputs(&info.start, values)?;
    let iterations =
        iteration_count(start_inputs.get("iterations")).map_err(|msg| GraphError::Eval {
            node_id: info.start.clone(),
            op: LOOP_START_OP.to_string(),
            message: msg,
        })?;
    // A slot changes when its loop_end input is wired or set by a literal; otherwise it keeps its value.
    let end_node = ev.node_lookup[end_id];
    let fed: Vec<bool> = (0..LOOP_SLOTS)
        .map(|k| {
            let port = data_port(k);
            ev.is_wired(end_id, &port) || end_node.inputs.contains_key(&port)
        })
        .collect();

    let mut state: Vec<DataTree<Value>> = (0..LOOP_SLOTS)
        .map(|k| start_inputs.get(&data_port(k)).cloned().unwrap_or_default())
        .collect();
    let mut history: Vec<DataTree<Value>> = vec![DataTree::new(); LOOP_SLOTS];
    let mut history_size = 0usize;
    let body: Vec<String> = ev
        .order
        .iter()
        .filter(|id| ev.plan.owner.get(*id).map(String::as_str) == Some(end_id))
        .cloned()
        .collect();

    let mut passes = 0i64;
    while passes < iterations {
        ev.passes += 1;
        if ev.passes > MAX_TOTAL_LOOP_PASSES {
            return Err(loop_error(
                end_id,
                format!(
                    "loops ran more than {MAX_TOTAL_LOOP_PASSES} passes in total; lower 'iterations' or add a 'stop' condition"
                ),
            ));
        }
        for (k, tree) in state.iter().enumerate() {
            values.insert((info.start.clone(), data_port(k)), tree.clone());
        }
        values.insert(
            (info.start.clone(), "iteration".into()),
            DataTree::singleton(Value::Int(passes)),
        );

        let pass_result = (|| -> Result<BTreeMap<String, DataTree<Value>>> {
            for id in &body {
                ev.eval_node(id, values)?;
            }
            ev.gather_inputs(end_id, values)
        })();
        let mut end_inputs = pass_result.map_err(|err| match err {
            GraphError::Eval {
                node_id,
                op,
                message,
            } => GraphError::Eval {
                node_id,
                op,
                message: format!("{message} (pass {passes} of loop '{end_id}')"),
            },
            other => other,
        })?;

        for (k, slot) in state.iter_mut().enumerate() {
            if fed[k] {
                *slot = end_inputs.remove(&data_port(k)).unwrap_or_default();
            }
        }
        let pass = passes as usize;
        passes += 1;

        let flag_error =
            |msg: String| loop_error(end_id, format!("{msg} (pass {pass} of loop '{end_id}')"));
        let record = flag(&end_inputs, "record", false).map_err(flag_error)?;
        let stop = flag(&end_inputs, "stop", true).map_err(flag_error)?;

        if record {
            for (k, tree) in state.iter().enumerate() {
                history_size += tree.iter_items().map(history_weight).sum::<usize>();
                if history_size > MAX_LOOP_HISTORY_SIZE {
                    return Err(loop_error(
                        end_id,
                        format!(
                            "'record' would keep more than {MAX_LOOP_HISTORY_SIZE} items (curves count their points, meshes their vertices and faces); record fewer passes or less data"
                        ),
                    ));
                }
                if tree.branch_count() == 0 {
                    // Keep pass numbers aligned across slots even when a slot is empty.
                    history[k].insert_branch(DataPath::new(vec![pass]), Vec::new());
                }
                for (path, items) in tree.branches() {
                    let mut indices = Vec::with_capacity(path.0.len() + 1);
                    indices.push(pass);
                    indices.extend_from_slice(&path.0);
                    history[k].insert_branch(DataPath::new(indices), items.clone());
                }
            }
        }

        if stop {
            break;
        }

        let state_size: usize = state
            .iter()
            .map(|tree| tree.iter_items().map(history_weight).sum::<usize>())
            .sum();
        if state_size > MAX_LOOP_STATE_SIZE && passes < iterations {
            return Err(loop_error(
                end_id,
                format!(
                    "the loop's data grew past {MAX_LOOP_STATE_SIZE} items after pass {pass} (curves count their points, meshes their vertices and faces); the body adds data every pass, so lower 'iterations' or keep the data from growing"
                ),
            ));
        }
    }

    for (k, tree) in state.into_iter().enumerate() {
        values.insert((end_id.to_string(), data_port(k)), tree);
    }
    for (k, tree) in history.into_iter().enumerate() {
        values.insert((end_id.to_string(), history_port(k)), tree);
    }
    values.insert(
        (end_id.to_string(), "iterations".into()),
        DataTree::singleton(Value::Int(passes)),
    );
    Ok(())
}
