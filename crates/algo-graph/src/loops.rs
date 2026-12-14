//! Anemone-style loops inside an acyclic graph.
//!
//! A loop is a `loop_start` / `loop_end` pair joined by a wire from `loop_start.loop` to
//! `loop_end.loop`. The graph itself stays a DAG: the evaluator carries `loop_end`'s data back
//! to `loop_start` and re-runs the nodes between them (the loop's *body*) once per pass.
//!
//! The body of a loop is every node that can be reached from its `loop_start` without passing
//! through its `loop_end`. Each of those nodes must feed the `loop_end`, so that it is clear which
//! pass a value belongs to. That rule also forces loops to nest cleanly.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use algo_core::{DataPath, DataTree, Value};

use crate::error::{GraphError, Result, ValidationIssue};
use crate::eval::Evaluator;
use crate::schema::{Endpoint, GraphDoc};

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
/// Largest number of items a `loop_end` may record across its `history_*` outputs.
pub const MAX_LOOP_HISTORY_ITEMS: usize = 1_000_000;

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

/// Find the loops of a structurally valid, acyclic graph and check that they are well formed.
pub(crate) fn analyze(doc: &GraphDoc) -> (LoopPlan, Vec<ValidationIssue>) {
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

    for wire in &doc.wires {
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

    for node in &doc.nodes {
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
        let mut body = BTreeSet::new();
        for id in downstream {
            if id == *end {
                continue;
            }
            if ancestors.contains(&id) {
                body.insert(id);
            } else {
                issues.push(issue(
                    "LOOP_BODY_LEAK",
                    &id,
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

/// Read the pass count from a `loop_start`'s `iterations` input.
pub fn iteration_count(tree: Option<&DataTree<Value>>) -> std::result::Result<i64, String> {
    let value = tree
        .and_then(|t| t.iter_items().next())
        .ok_or_else(|| "'iterations' is empty".to_string())?;
    let n = value.as_int().map_err(|e| format!("'iterations': {e}"))?;
    if !(0..=MAX_LOOP_ITERATIONS).contains(&n) {
        return Err(format!(
            "'iterations' must be between 0 and {MAX_LOOP_ITERATIONS}, got {n}"
        ));
    }
    Ok(n)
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
    let wired: Vec<bool> = (0..LOOP_SLOTS)
        .map(|k| ev.is_wired(end_id, &data_port(k)))
        .collect();

    let mut state: Vec<DataTree<Value>> = (0..LOOP_SLOTS)
        .map(|k| start_inputs.get(&data_port(k)).cloned().unwrap_or_default())
        .collect();
    let mut history: Vec<DataTree<Value>> = vec![DataTree::new(); LOOP_SLOTS];
    let mut history_items = 0usize;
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
        let end_inputs = pass_result.map_err(|err| match err {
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
            if wired[k] {
                *slot = end_inputs.get(&data_port(k)).cloned().unwrap_or_default();
            }
        }
        passes += 1;

        let record = end_inputs
            .get("record")
            .is_some_and(|t| t.iter_items().any(|v| matches!(v, Value::Bool(true))));
        if record {
            for (k, tree) in state.iter().enumerate() {
                history_items += tree.item_count();
                if history_items > MAX_LOOP_HISTORY_ITEMS {
                    return Err(loop_error(
                        end_id,
                        format!(
                            "'record' would keep more than {MAX_LOOP_HISTORY_ITEMS} items; record fewer passes or less data"
                        ),
                    ));
                }
                for (path, items) in tree.branches() {
                    let mut indices = Vec::with_capacity(path.0.len() + 1);
                    indices.push((passes - 1) as usize);
                    indices.extend_from_slice(&path.0);
                    history[k].insert_branch(DataPath::new(indices), items.clone());
                }
            }
        }

        let stop = end_inputs
            .get("stop")
            .is_some_and(|t| t.iter_items().any(|v| matches!(v, Value::Bool(true))));
        if stop {
            break;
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
