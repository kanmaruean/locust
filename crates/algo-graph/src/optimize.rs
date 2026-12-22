//! Galapagos-style optimizer over a graph's literal inputs, with a Wallacei/Octopus-style
//! multi-objective mode.
//!
//! An [`OptimizeSpec`] names *genes* (numeric literal inputs, like Grasshopper number sliders),
//! an *objective* (a numeric output to minimize or maximize) and optional *constraints*
//! (numeric outputs that must stay within bounds). The solver re-evaluates the graph with
//! different gene values and returns the best one found, together with the graph rewritten to
//! those values. Two methods are offered: an evolutionary solver (differential evolution,
//! default) and simulated annealing. Everything is deterministic for a given `seed`, also when candidates
//! are evaluated on several threads.
//!
//! With `objectives` (two or more) instead of `objective`, [`optimize_pareto`] looks for the
//! trade-off between them (e.g. truss mass against deflection) and returns the Pareto front: the
//! feasible designs that no other design beats on every objective at once. See [`pareto`].
//!
//! Constraints are handled feasibility-first: a candidate that meets every constraint beats one
//! that does not; two feasible candidates compare by objective; two infeasible ones by total
//! constraint violation. A candidate whose evaluation fails (e.g. a truss that becomes a
//! mechanism) counts as infeasible with infinite violation.

use std::collections::{BTreeMap, HashMap};

use algo_core::{DataTree, Value, ValueType};
use serde::{Deserialize, Serialize};
use serde_json::Value as JsonValue;

use crate::error::{GraphError, Result, ValidationIssue, ValidationReport};
use crate::eval::{evaluate, validate};
use crate::registry::NodeRegistry;
use crate::schema::{Endpoint, GraphDoc};

pub mod pareto;
pub use pareto::{ObjectiveInfo, ParetoHistoryEntry, ParetoOutcome, ParetoReport, optimize_pareto};

/// What to optimize: genes, objective, constraints and solver settings.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct OptimizeSpec {
    /// Variables the solver may change (at least one).
    pub genes: Vec<GeneSpec>,
    /// The one output to minimize or maximize. Give this or `objectives`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub objective: Option<ObjectiveSpec>,
    /// Two or more outputs to trade off against each other (multi-objective, see
    /// [`optimize_pareto`]). Give this or `objective`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub objectives: Vec<ObjectiveSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub constraints: Vec<ConstraintSpec>,
    #[serde(default)]
    pub solver: SolverSpec,
}

/// One gene, or with `count` a list of genes, written into literal node inputs.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct GeneSpec {
    /// Label used in reports; defaults to the first target.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// Shorthand for a single target: `"node_id.port"`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub input: Option<String>,
    /// With `input`: JSON pointer (RFC 6901) inside that literal, e.g. `"/2/1"` for the y of the
    /// third point of a point list. Empty or omitted means the whole literal.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pointer: Option<String>,
    /// Several places that always take the same value (e.g. a shared node coordinate).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub targets: Vec<GeneTarget>,
    pub min: f64,
    pub max: f64,
    /// Discrete step from `min` (like a slider's precision). An integer `step` and `min` give
    /// integer values, written as JSON integers.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step: Option<f64>,
    /// Make this a list of `count` independent genes; the target becomes a list of that length.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub count: Option<usize>,
    /// Start value (a number, or a list of `count` numbers). Defaults to the value already in the
    /// graph when it is a number within range, otherwise the middle of the range.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub initial: Option<JsonValue>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct GeneTarget {
    /// `"node_id.port"` of a literal (unwired) input.
    pub input: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pointer: Option<String>,
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Goal {
    #[default]
    Minimize,
    Maximize,
}

/// How a list output becomes one number.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Reduce {
    Sum,
    Mean,
    Min,
    Max,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ObjectiveSpec {
    /// `"node_id.port"` of a numeric output.
    pub output: String,
    #[serde(default)]
    pub goal: Goal,
    /// Needed when the output has more than one number.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reduce: Option<Reduce>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ConstraintSpec {
    /// `"node_id.port"` of a numeric output.
    pub output: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    /// Check one reduced number. Without it every number of the output must be within bounds.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reduce: Option<Reduce>,
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Method {
    #[default]
    Evolutionary,
    Annealing,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields, default)]
pub struct SolverSpec {
    pub method: Method,
    /// Individuals per generation (evolutionary, from 4 to 10000); block size for annealing.
    pub population: usize,
    /// Generations (evolutionary). Annealing uses `population * generations` evaluations.
    pub generations: usize,
    /// Hard cap on distinct graph evaluations; defaults to `population * generations`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_evaluations: Option<usize>,
    /// Stop after this many generations (evolutionary) or `population`-sized blocks of steps
    /// (annealing) without improvement; 0 never stops early.
    pub max_stagnant: usize,
    /// Random seed; the same seed gives the same result.
    pub seed: u64,
    /// Worker threads for evaluating a generation; 0 picks the number of CPUs (at most 8).
    pub threads: usize,
    /// Multi-objective runs: most designs to report on the Pareto front; defaults to
    /// `population`, and must be at least the number of objectives and at most
    /// 10000. Crowded designs are dropped first; the best design on each objective is always
    /// kept (with two objectives that keeps both ends of the trade-off).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub front_size: Option<usize>,
}

impl Default for SolverSpec {
    fn default() -> Self {
        Self {
            method: Method::Evolutionary,
            population: 40,
            generations: 50,
            max_evaluations: None,
            max_stagnant: 20,
            seed: 1,
            threads: 0,
            front_size: None,
        }
    }
}

/// One gene with its final value.
#[derive(Debug, Clone, Serialize)]
pub struct GeneValue {
    pub name: String,
    pub value: f64,
}

/// A constraint's value at a solution.
#[derive(Debug, Clone, Serialize)]
pub struct ConstraintValue {
    pub output: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    /// `[lowest, highest]` of the checked numbers (the reduced number twice with `reduce`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub range: Option<[f64; 2]>,
    pub satisfied: bool,
}

/// A candidate solution as reported.
#[derive(Debug, Clone, Serialize)]
pub struct SolutionSummary {
    pub genes: Vec<GeneValue>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub objective: Option<f64>,
    /// Multi-objective runs: one value per objective, in the order of the spec.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub objectives: Vec<f64>,
    pub feasible: bool,
    /// Sum of constraint excesses (0 when feasible); absent when the evaluation failed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub violation: Option<f64>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub constraints: Vec<ConstraintValue>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// Best-so-far after each generation (or block of annealing steps).
#[derive(Debug, Clone, Serialize)]
pub struct HistoryEntry {
    pub generation: usize,
    pub evaluations: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best_objective: Option<f64>,
    pub best_feasible: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct OptimizeReport {
    pub method: Method,
    pub seed: u64,
    pub goal: Goal,
    pub objective_output: String,
    /// Distinct graph evaluations (repeated candidates are looked up, not re-evaluated).
    pub evaluations: usize,
    /// Evaluations that failed with an error.
    pub failed_evaluations: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub first_error: Option<String>,
    pub generations: usize,
    pub stop_reason: String,
    /// The graph as given (genes at their start values).
    pub initial: SolutionSummary,
    pub best: SolutionSummary,
    pub history: Vec<HistoryEntry>,
    /// Things to know about the run, e.g. start values moved into range or onto the step grid.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
}

/// Result of [`optimize`]: the report and the graph rewritten to the best genes.
#[derive(Debug, Clone)]
pub struct OptimizeOutcome {
    pub report: OptimizeReport,
    pub best_graph: GraphDoc,
}

// ---------------------------------------------------------------------------------------------
// Spec compilation
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct Target {
    node_index: usize,
    port: String,
    pointer: String,
}

#[derive(Debug, Clone)]
struct GeneGroup {
    targets: Vec<Target>,
    /// `Some(n)`: the targets take a list of `n` numbers (dims `first_dim..first_dim + n`).
    count: Option<usize>,
    first_dim: usize,
}

#[derive(Debug, Clone)]
struct Dim {
    name: String,
    min: f64,
    max: f64,
    step: Option<f64>,
    integer: bool,
    initial: f64,
}

impl Dim {
    fn snap(&self, v: f64) -> f64 {
        let v = v.clamp(self.min, self.max);
        match self.step {
            Some(step) => {
                let k = ((v - self.min) / step).round();
                let mut snapped = self.min + k * step;
                if snapped > self.max + 1e-9 * step {
                    snapped -= step;
                }
                // Drop float noise such as 26.900000000000002 so written literals stay tidy.
                let tidy = (snapped * 1e9).round() / 1e9;
                if (tidy - snapped).abs() <= 1e-6 * step { tidy } else { snapped }
            }
            None => v,
        }
    }

    fn to_json(&self, v: f64) -> JsonValue {
        if self.integer {
            JsonValue::from(v.round() as i64)
        } else {
            JsonValue::from(v)
        }
    }

    fn span(&self) -> f64 {
        self.max - self.min
    }
}

struct Problem<'a> {
    doc: GraphDoc,
    registry: &'a NodeRegistry,
    groups: Vec<GeneGroup>,
    dims: Vec<Dim>,
    /// At least one; a single-objective run uses the first.
    objectives: Vec<ObjectiveSpec>,
    constraints: Vec<ConstraintSpec>,
    /// Start values that had to be moved into range or onto the step grid, and the like.
    notes: Vec<String>,
}

/// More objectives make the Pareto front too large to be useful (and slow to measure).
const MAX_OBJECTIVES: usize = 4;
/// Largest `solver.front_size` accepted.
const MAX_FRONT_SIZE: usize = 10_000;
/// Largest `solver.population` accepted: every individual is kept in memory each generation.
const MAX_POPULATION: usize = 10_000;
/// Largest number of genes (counting each item of a `count` gene) one run may optimize.
const MAX_GENE_DIMENSIONS: usize = 10_000;

fn issue(code: &'static str, message: String, suggestion: Option<String>) -> ValidationIssue {
    ValidationIssue {
        code,
        node_id: None,
        port: None,
        message,
        suggestion,
    }
}

fn spec_error(issues: Vec<ValidationIssue>) -> GraphError {
    GraphError::Validation(ValidationReport {
        valid: false,
        issues,
    })
}

fn pointer_of(raw: &Option<String>) -> String {
    raw.clone().unwrap_or_default()
}

/// What the graph currently feeds a target: its literal, or with no literal the port's default.
fn current_value(doc: &GraphDoc, registry: &NodeRegistry, t: &Target) -> Option<JsonValue> {
    let node = &doc.nodes[t.node_index];
    match node.inputs.get(&t.port) {
        Some(lit) => lit.pointer(&t.pointer).cloned(),
        None if t.pointer.is_empty() => registry
            .get(&node.op)?
            .meta()
            .inputs
            .into_iter()
            .find(|p| p.name == t.port)?
            .default,
        None => None,
    }
}

/// Item `index` of a list (a single number counts for every item), or the number itself.
fn number_at(value: &JsonValue, index: Option<usize>) -> Option<f64> {
    match (index, value) {
        (Some(i), JsonValue::Array(xs)) => xs.get(i)?.as_f64(),
        (None, JsonValue::Array(xs)) if xs.len() == 1 => xs[0].as_f64(),
        _ => value.as_f64(),
    }
}

impl<'a> Problem<'a> {
    fn compile(doc: &GraphDoc, spec: &OptimizeSpec, registry: &'a NodeRegistry) -> Result<Self> {
        let (report, _) = validate(doc, registry);
        if !report.valid {
            return Err(GraphError::Validation(report));
        }
        // With the graph's own groups, whose inputs can be genes and outputs objectives too.
        let scoped = crate::groups::scoped_registry(doc, registry);

        let mut issues = Vec::new();
        let node_index: BTreeMap<&str, usize> = doc
            .nodes
            .iter()
            .enumerate()
            .map(|(i, n)| (n.id.as_str(), i))
            .collect();
        let wired: std::collections::BTreeSet<(String, String)> = doc
            .wires
            .iter()
            .filter_map(|w| Endpoint::parse(&w.to).map(|e| (e.node_id, e.port)))
            .collect();

        if spec.genes.is_empty() {
            issues.push(issue(
                "optimize_no_genes",
                "optimize.genes is empty; add at least one gene".into(),
                Some(r#"e.g. {"input": "radius_node.radius", "min": 1, "max": 10}"#.into()),
            ));
        }

        let mut groups = Vec::new();
        let mut dims = Vec::new();
        let mut notes = Vec::new();
        let mut doc = doc.clone();
        for (gi, gene) in spec.genes.iter().enumerate() {
            let label = format!("optimize.genes[{gi}]");
            let raw_targets: Vec<GeneTarget> = match (&gene.input, gene.targets.is_empty()) {
                (Some(input), true) => vec![GeneTarget {
                    input: input.clone(),
                    pointer: gene.pointer.clone(),
                }],
                (None, false) if gene.pointer.is_none() => gene.targets.clone(),
                _ => {
                    issues.push(issue(
                        "optimize_bad_gene",
                        format!("{label}: give either `input` (with optional `pointer`) or `targets`"),
                        None,
                    ));
                    continue;
                }
            };
            // The span must be finite too: the solvers sample `min + t * (max - min)`.
            if !(gene.min.is_finite() && gene.max.is_finite() && gene.min < gene.max && (gene.max - gene.min).is_finite())
            {
                issues.push(issue(
                    "optimize_bad_range",
                    format!(
                        "{label}: needs finite min < max with a finite max - min, got {} and {}",
                        gene.min, gene.max
                    ),
                    None,
                ));
                continue;
            }
            if let Some(step) = gene.step
                && !(step.is_finite() && step > 0.0 && step <= gene.max - gene.min)
            {
                issues.push(issue(
                    "optimize_bad_step",
                    format!("{label}: step must be > 0 and no larger than max - min, got {step}"),
                    None,
                ));
                continue;
            }
            if gene.count == Some(0) {
                issues.push(issue("optimize_bad_count", format!("{label}: count must be >= 1"), None));
                continue;
            }
            if gene.count.unwrap_or(1) > MAX_GENE_DIMENSIONS.saturating_sub(dims.len()) {
                issues.push(issue(
                    "optimize_bad_count",
                    format!(
                        "{label}: count {} would make more than {MAX_GENE_DIMENSIONS} genes in total",
                        gene.count.unwrap_or(1)
                    ),
                    None,
                ));
                continue;
            }

            let mut targets = Vec::new();
            let mut ok = true;
            for t in &raw_targets {
                let Some(ep) = Endpoint::parse(&t.input) else {
                    issues.push(issue(
                        "optimize_bad_endpoint",
                        format!("{label}: '{}' is not 'node_id.port'", t.input),
                        None,
                    ));
                    ok = false;
                    continue;
                };
                let Some(&ni) = node_index.get(ep.node_id.as_str()) else {
                    issues.push(issue(
                        "optimize_unknown_node",
                        format!("{label}: no node '{}'", ep.node_id),
                        None,
                    ));
                    ok = false;
                    continue;
                };
                let node = &doc.nodes[ni];
                let meta = scoped.get(&node.op).expect("validated").meta();
                let Some(port) = meta.inputs.iter().find(|p| p.name == ep.port) else {
                    let names: Vec<&str> = meta.inputs.iter().map(|p| p.name.as_str()).collect();
                    issues.push(issue(
                        "optimize_unknown_port",
                        format!("{label}: op '{}' has no input '{}'", node.op, ep.port),
                        Some(format!("inputs: {}", names.join(", "))),
                    ));
                    ok = false;
                    continue;
                };
                if wired.contains(&(ep.node_id.clone(), ep.port.clone())) {
                    issues.push(issue(
                        "optimize_wired_input",
                        format!("{label}: '{}' is wired, so a literal there would be ignored", t.input),
                        Some("point the gene at the literal input of the upstream node instead".into()),
                    ));
                    ok = false;
                    continue;
                }
                let pointer = pointer_of(&t.pointer);
                if pointer.is_empty() {
                    let numeric = matches!(port.value_type, ValueType::Number | ValueType::Int);
                    if !numeric {
                        issues.push(issue(
                            "optimize_not_numeric",
                            format!(
                                "{label}: '{}' takes {}, not numbers",
                                t.input, port.value_type
                            ),
                            Some("use `pointer` to reach one coordinate, e.g. \"/0/2\" for the z of the first point".into()),
                        ));
                        ok = false;
                        continue;
                    }
                    if port.value_type == ValueType::Int
                        && !(gene.step.is_some_and(|s| s.fract() == 0.0) && gene.min.fract() == 0.0)
                    {
                        issues.push(issue(
                            "optimize_int_port",
                            format!("{label}: '{}' takes integers; give an integer min and step", t.input),
                            None,
                        ));
                        ok = false;
                        continue;
                    }
                } else {
                    let found = doc.nodes[ni]
                        .inputs
                        .get(&ep.port)
                        .and_then(|lit| lit.pointer(&pointer));
                    // With `count` the gene writes a list, so the pointer must reach a list
                    // (e.g. "/2" for all coordinates of the third point), never a single number.
                    let (fits, wanted) = match (found, gene.count) {
                        (Some(v), Some(_)) => (v.is_array(), "a list"),
                        (Some(v), None) => (v.is_number(), "a number"),
                        (None, Some(_)) => (false, "a list"),
                        (None, None) => (false, "a number"),
                    };
                    if !fits {
                        issues.push(issue(
                            "optimize_bad_pointer",
                            format!(
                                "{label}: pointer '{pointer}' does not reach {wanted} in the literal of '{}'",
                                t.input
                            ),
                            Some("pointers index the literal JSON as written, e.g. \"/3/0\" = x of the 4th point, \"/3\" = the whole 4th point (with `count`)".into()),
                        ));
                        ok = false;
                        continue;
                    }
                }
                targets.push(Target {
                    node_index: ni,
                    port: ep.port,
                    pointer,
                });
            }
            if !ok || targets.is_empty() {
                continue;
            }

            let step = gene.step;
            let integer = step.is_some_and(|s| s.fract() == 0.0) && gene.min.fract() == 0.0;
            let base_name = gene.name.clone().unwrap_or_else(|| {
                let t = &raw_targets[0];
                match &t.pointer {
                    Some(p) if !p.is_empty() => format!("{}{}", t.input, p),
                    _ => t.input.clone(),
                }
            });
            let n = gene.count.unwrap_or(1);
            let current = current_value(&doc, &scoped, &targets[0]);
            let initials: Vec<Option<f64>> = match &gene.initial {
                None => (0..n)
                    .map(|i| current.as_ref().and_then(|v| number_at(v, gene.count.map(|_| i))))
                    .collect(),
                Some(JsonValue::Number(x)) => vec![x.as_f64(); n],
                Some(JsonValue::Array(xs)) if xs.len() == n => xs.iter().map(JsonValue::as_f64).collect(),
                Some(_) => {
                    issues.push(issue(
                        "optimize_bad_initial",
                        format!("{label}: initial must be a number or a list of {n} numbers"),
                        None,
                    ));
                    continue;
                }
            };
            let first_dim = dims.len();
            let source = if gene.initial.is_some() { "`initial`" } else { "the graph" };
            let mut gene_notes = Vec::new();
            for (i, init) in initials.into_iter().enumerate() {
                let mut dim = Dim {
                    name: if gene.count.is_some() {
                        format!("{base_name}[{i}]")
                    } else {
                        base_name.clone()
                    },
                    min: gene.min,
                    max: gene.max,
                    step,
                    integer,
                    initial: 0.5 * (gene.min + gene.max),
                };
                // Start from the current design, moved to the nearest allowed value if needed, so
                // the report's `initial` is as close to it as the gene range allows.
                match init.filter(|v| v.is_finite()) {
                    Some(v) => {
                        dim.initial = dim.snap(v);
                        let tol = 1e-9 * (1.0 + v.abs()) + step.map_or(0.0, |s| 1e-6 * s);
                        if v < gene.min || v > gene.max {
                            gene_notes.push(format!(
                                "{}: {source} has {v}, outside [{}, {}]; starting from {}",
                                dim.name, gene.min, gene.max, dim.initial
                            ));
                        } else if (dim.initial - v).abs() > tol {
                            gene_notes.push(format!(
                                "{}: {source} has {v}, off the step {} grid from {}; starting from {}",
                                dim.name,
                                step.unwrap_or_default(),
                                gene.min,
                                dim.initial
                            ));
                        }
                    }
                    None => {
                        dim.initial = dim.snap(dim.initial);
                        gene_notes.push(format!(
                            "{}: no number in {source}; starting from the middle of the range, {}",
                            dim.name, dim.initial
                        ));
                    }
                }
                dims.push(dim);
            }
            const MAX_NOTES_PER_GENE: usize = 3;
            if gene_notes.len() > MAX_NOTES_PER_GENE {
                let more = gene_notes.len() - MAX_NOTES_PER_GENE;
                gene_notes.truncate(MAX_NOTES_PER_GENE);
                gene_notes.push(format!("{base_name}: {more} more start values were changed"));
            }
            notes.extend(gene_notes);
            groups.push(GeneGroup {
                targets,
                count: gene.count,
                first_dim,
            });
        }

        let check_output = |raw: &str, what: &str, issues: &mut Vec<ValidationIssue>| {
            let Some(ep) = Endpoint::parse(raw) else {
                issues.push(issue(
                    "optimize_bad_endpoint",
                    format!("{what}: '{raw}' is not 'node_id.port'"),
                    None,
                ));
                return;
            };
            let Some(&ni) = node_index.get(ep.node_id.as_str()) else {
                issues.push(issue("optimize_unknown_node", format!("{what}: no node '{}'", ep.node_id), None));
                return;
            };
            let node = &doc.nodes[ni];
            let meta = scoped.get(&node.op).expect("validated").meta();
            let numeric = |t: ValueType| matches!(t, ValueType::Number | ValueType::Int | ValueType::Any);
            let Some(port) = meta.outputs.iter().find(|p| p.name == ep.port) else {
                let names: Vec<&str> = meta.outputs.iter().map(|p| p.name.as_str()).collect();
                issues.push(issue(
                    "optimize_unknown_port",
                    format!("{what}: op '{}' has no output '{}'", node.op, ep.port),
                    Some(format!("outputs: {}", names.join(", "))),
                ));
                return;
            };
            if !numeric(port.value_type) {
                let names: Vec<&str> = meta
                    .outputs
                    .iter()
                    .filter(|p| numeric(p.value_type))
                    .map(|p| p.name.as_str())
                    .collect();
                issues.push(issue(
                    "optimize_not_numeric",
                    format!("{what}: '{raw}' gives {}, not numbers", port.value_type),
                    Some(if names.is_empty() {
                        format!("op '{}' has no number outputs; measure it with another node", node.op)
                    } else {
                        format!("number outputs of op '{}': {}", node.op, names.join(", "))
                    }),
                ));
            }
        };
        let objectives: Vec<ObjectiveSpec> = match (&spec.objective, spec.objectives.is_empty()) {
            (Some(o), true) => vec![o.clone()],
            (None, false) => spec.objectives.clone(),
            (None, true) => {
                issues.push(issue(
                    "optimize_no_objective",
                    "optimize needs `objective` (one output) or `objectives` (two or more)".into(),
                    Some(r#"e.g. "objective": {"output": "fe.mass_kg", "goal": "minimize"}"#.into()),
                ));
                Vec::new()
            }
            (Some(_), false) => {
                issues.push(issue(
                    "optimize_both_objectives",
                    "optimize has both `objective` and `objectives`; keep one".into(),
                    Some("use `objectives` with two or more entries for a trade-off (Pareto front)".into()),
                ));
                Vec::new()
            }
        };
        match objectives.len() {
            1 => {
                let field = if spec.objective.is_some() { "optimize.objective" } else { "optimize.objectives[0]" };
                check_output(&objectives[0].output, field, &mut issues)
            }
            _ => {
                for (oi, o) in objectives.iter().enumerate() {
                    check_output(&o.output, &format!("optimize.objectives[{oi}]"), &mut issues);
                }
            }
        }
        if objectives.len() > MAX_OBJECTIVES {
            issues.push(issue(
                "optimize_too_many_objectives",
                format!("optimize.objectives has {}; at most {MAX_OBJECTIVES} are supported", objectives.len()),
                Some("turn the less important ones into constraints".into()),
            ));
        }
        if objectives.len() > 1 && spec.solver.method == Method::Annealing {
            issues.push(issue(
                "optimize_bad_solver",
                "optimize.solver.method 'annealing' handles one objective; several objectives use the evolutionary (Pareto) solver".into(),
                Some("remove `method` or set it to \"evolutionary\"".into()),
            ));
        }
        for (ci, c) in spec.constraints.iter().enumerate() {
            let what = format!("optimize.constraints[{ci}]");
            check_output(&c.output, &what, &mut issues);
            let finite = |b: Option<f64>| b.is_none_or(f64::is_finite);
            if (c.min.is_none() && c.max.is_none()) || !finite(c.min) || !finite(c.max) {
                issues.push(issue(
                    "optimize_bad_constraint",
                    format!("{what}: give a finite `min`, `max`, or both"),
                    None,
                ));
            } else if let (Some(lo), Some(hi)) = (c.min, c.max)
                && lo > hi
            {
                issues.push(issue(
                    "optimize_bad_constraint",
                    format!("{what}: min {lo} is above max {hi}"),
                    None,
                ));
            }
        }
        let s = &spec.solver;
        if s.population < 4 || s.population > MAX_POPULATION || s.generations < 1 {
            issues.push(issue(
                "optimize_bad_solver",
                format!(
                    "optimize.solver: population must be from 4 to {MAX_POPULATION} and generations >= 1, got {} and {}",
                    s.population, s.generations
                ),
                None,
            ));
        }
        if let Some(fs) = s.front_size {
            let least = objectives.len().max(1);
            if fs < least || fs > MAX_FRONT_SIZE {
                issues.push(issue(
                    "optimize_bad_solver",
                    format!(
                        "optimize.solver.front_size must be between {least} (one per objective) and {MAX_FRONT_SIZE}, got {fs}"
                    ),
                    None,
                ));
            }
        }
        if s.max_evaluations == Some(0) {
            issues.push(issue("optimize_bad_solver", "optimize.solver.max_evaluations must be >= 1".into(), None));
        }

        if !issues.is_empty() {
            return Err(spec_error(issues));
        }

        // Evaluate only what the objectives and constraints need.
        doc.outputs.clear();
        for raw in objectives.iter().map(|o| &o.output).chain(spec.constraints.iter().map(|c| &c.output)) {
            if !doc.outputs.contains(raw) {
                doc.outputs.push(raw.clone());
            }
        }

        Ok(Self {
            doc,
            registry,
            groups,
            dims,
            objectives,
            constraints: spec.constraints.clone(),
            notes,
        })
    }

    /// Write gene values into a copy of `base`.
    fn apply(&self, base: &GraphDoc, genes: &[f64]) -> GraphDoc {
        let mut doc = base.clone();
        for g in &self.groups {
            let value = match g.count {
                Some(n) => JsonValue::Array(
                    (0..n)
                        .map(|i| self.dims[g.first_dim + i].to_json(genes[g.first_dim + i]))
                        .collect(),
                ),
                None => self.dims[g.first_dim].to_json(genes[g.first_dim]),
            };
            for t in &g.targets {
                let inputs = &mut doc.nodes[t.node_index].inputs;
                if t.pointer.is_empty() {
                    inputs.insert(t.port.clone(), value.clone());
                } else if let Some(slot) = inputs
                    .get_mut(&t.port)
                    .and_then(|lit| lit.pointer_mut(&t.pointer))
                {
                    *slot = value.clone();
                }
            }
        }
        doc
    }

    fn evaluate(&self, genes: &[f64]) -> Evaluation {
        let doc = self.apply(&self.doc, genes);
        let out = match evaluate(&doc, self.registry) {
            Ok(out) => out,
            Err(err) => return Evaluation::failed(err.to_string()),
        };
        let tree = |raw: &str| -> &DataTree<Value> {
            let ep = Endpoint::parse(raw).expect("checked");
            out.values.get(&(ep.node_id, ep.port)).expect("declared output was evaluated")
        };

        let mut objectives = Vec::with_capacity(self.objectives.len());
        for o in &self.objectives {
            match reduce_numbers(tree(&o.output), o.reduce, &o.output) {
                Ok(v) if v.is_finite() => objectives.push(v),
                Ok(_) => return Evaluation::failed(format!("objective '{}' is not finite", o.output)),
                Err(msg) => return Evaluation::failed(msg),
            }
        }
        let mut violation = 0.0;
        let mut ranges = Vec::with_capacity(self.constraints.len());
        for c in &self.constraints {
            let checked: Vec<f64> = match c.reduce {
                Some(_) => match reduce_numbers(tree(&c.output), c.reduce, &c.output) {
                    Ok(v) => vec![v],
                    Err(msg) => return Evaluation::failed(msg),
                },
                None => match numbers_of(tree(&c.output), &c.output) {
                    Ok(v) => v,
                    Err(msg) => return Evaluation::failed(msg),
                },
            };
            if checked.iter().any(|v| !v.is_finite()) {
                return Evaluation::failed(format!("constraint output '{}' is not finite", c.output));
            }
            let mut v_c = 0.0;
            for &v in &checked {
                if let Some(hi) = c.max {
                    v_c += (v - hi).max(0.0);
                }
                if let Some(lo) = c.min {
                    v_c += (lo - v).max(0.0);
                }
            }
            violation += v_c;
            let lo = checked.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = checked.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            ranges.push(Some([lo, hi]));
        }
        Evaluation {
            objectives,
            violation,
            constraint_ranges: ranges,
            error: None,
        }
    }

    /// Lower is better; feasibility first.
    fn rank_key(&self, e: &Evaluation) -> (u8, f64) {
        match (e.error.is_some(), e.violation > 0.0) {
            (true, _) => (2, 0.0),
            (false, true) => (1, e.violation),
            (false, false) => {
                (0, self.signed(e, 0))
            }
        }
    }

    /// Objective `i` of a successful evaluation, negated for `maximize` so lower is better.
    fn signed(&self, e: &Evaluation, i: usize) -> f64 {
        let v = e.objectives[i];
        if self.objectives[i].goal == Goal::Minimize { v } else { -v }
    }

    fn better(&self, a: &Evaluation, b: &Evaluation) -> bool {
        let (ka, kb) = (self.rank_key(a), self.rank_key(b));
        ka.0 < kb.0 || (ka.0 == kb.0 && ka.1 < kb.1)
    }

    fn summary(&self, genes: &[f64], e: &Evaluation) -> SolutionSummary {
        self.summary_with(genes, e, self.objectives.len() > 1)
    }

    /// Like `summary`, with `objectives` filled whenever `listed` is set (the Pareto solver
    /// always lists them, even for a single objective).
    fn summary_with(&self, genes: &[f64], e: &Evaluation, listed: bool) -> SolutionSummary {
        SolutionSummary {
            genes: self
                .dims
                .iter()
                .zip(genes)
                .map(|(d, v)| GeneValue {
                    name: d.name.clone(),
                    value: if d.integer { v.round() } else { *v },
                })
                .collect(),
            objective: if self.objectives.len() == 1 { e.objectives.first().copied() } else { None },
            objectives: if listed { e.objectives.clone() } else { Vec::new() },
            feasible: e.error.is_none() && e.violation == 0.0,
            violation: e.error.is_none().then_some(e.violation),
            constraints: if e.error.is_some() {
                Vec::new()
            } else {
                self.constraints
                    .iter()
                    .zip(&e.constraint_ranges)
                    .map(|(c, r)| ConstraintValue {
                        output: c.output.clone(),
                        min: c.min,
                        max: c.max,
                        range: *r,
                        satisfied: r.is_some_and(|[lo, hi]| {
                            c.max.is_none_or(|m| hi <= m) && c.min.is_none_or(|m| lo >= m)
                        }),
                    })
                    .collect()
            },
            error: e.error.clone(),
        }
    }
}

fn numbers_of(tree: &DataTree<Value>, label: &str) -> std::result::Result<Vec<f64>, String> {
    let nums: Vec<f64> = tree
        .iter_items()
        .filter_map(|v| match v {
            Value::Number(n) => Some(*n),
            Value::Int(i) => Some(*i as f64),
            _ => None,
        })
        .collect();
    if nums.is_empty() {
        return Err(format!("output '{label}' has no numbers"));
    }
    Ok(nums)
}

fn reduce_numbers(tree: &DataTree<Value>, reduce: Option<Reduce>, label: &str) -> std::result::Result<f64, String> {
    let nums = numbers_of(tree, label)?;
    Ok(match reduce {
        None if nums.len() == 1 => nums[0],
        None => {
            return Err(format!(
                "output '{label}' has {} numbers; set `reduce` to sum, mean, min or max",
                nums.len()
            ));
        }
        Some(Reduce::Sum) => nums.iter().sum(),
        Some(Reduce::Mean) => nums.iter().sum::<f64>() / nums.len() as f64,
        Some(Reduce::Min) => nums.iter().copied().fold(f64::INFINITY, f64::min),
        Some(Reduce::Max) => nums.iter().copied().fold(f64::NEG_INFINITY, f64::max),
    })
}

#[derive(Debug, Clone)]
struct Evaluation {
    /// One value per objective; empty when the evaluation failed.
    objectives: Vec<f64>,
    violation: f64,
    constraint_ranges: Vec<Option<[f64; 2]>>,
    error: Option<String>,
}

impl Evaluation {
    fn failed(msg: String) -> Self {
        Self {
            objectives: Vec::new(),
            violation: f64::INFINITY,
            constraint_ranges: Vec::new(),
            error: Some(msg),
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Deterministic RNG (SplitMix64): no dependency, same stream on every platform.
// ---------------------------------------------------------------------------------------------

struct Rng(u64);

impl Rng {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in `[0, 1)`.
    fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    fn below(&mut self, n: usize) -> usize {
        (self.unit() * n as f64) as usize % n.max(1)
    }

    fn normal(&mut self) -> f64 {
        let u1 = self.unit().max(1e-300);
        let u2 = self.unit();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }
}

// ---------------------------------------------------------------------------------------------
// Evaluation with caching and threads
// ---------------------------------------------------------------------------------------------

struct Evaluator<'p, 'r> {
    problem: &'p Problem<'r>,
    cache: HashMap<Vec<u64>, Evaluation>,
    threads: usize,
    evaluations: usize,
    failed: usize,
    first_error: Option<String>,
    budget: usize,
}

impl<'p, 'r> Evaluator<'p, 'r> {
    fn new(problem: &'p Problem<'r>, s: &SolverSpec) -> Self {
        let budget = s.max_evaluations.unwrap_or(s.population.saturating_mul(s.generations)).max(1);
        let threads = if s.threads == 0 {
            std::thread::available_parallelism().map_or(1, |n| n.get()).min(8)
        } else {
            s.threads
        };
        Self {
            problem,
            cache: HashMap::new(),
            threads,
            evaluations: 0,
            failed: 0,
            first_error: None,
            budget,
        }
    }

    fn key(genes: &[f64]) -> Vec<u64> {
        genes.iter().map(|v| v.to_bits()).collect()
    }

    fn is_known(&self, genes: &[f64]) -> bool {
        self.cache.contains_key(&Self::key(genes))
    }

    fn remaining(&self) -> usize {
        self.budget.saturating_sub(self.evaluations)
    }

    /// Evaluate candidates (new ones in parallel) and return their results in order.
    /// Candidates past the budget come back as `None`.
    fn run(&mut self, candidates: &[Vec<f64>]) -> Vec<Option<Evaluation>> {
        let mut fresh: Vec<Vec<f64>> = Vec::new();
        let mut seen = std::collections::HashSet::new();
        for c in candidates {
            let k = Self::key(c);
            if !self.cache.contains_key(&k) && fresh.len() < self.remaining() && seen.insert(k) {
                fresh.push(c.clone());
            }
        }
        let results = self.eval_parallel(&fresh);
        for (genes, e) in fresh.iter().zip(results) {
            self.evaluations += 1;
            if let Some(msg) = &e.error {
                self.failed += 1;
                if self.first_error.is_none() {
                    self.first_error = Some(msg.clone());
                }
            }
            self.cache.insert(Self::key(genes), e);
        }
        candidates
            .iter()
            .map(|c| self.cache.get(&Self::key(c)).cloned())
            .collect()
    }

    fn eval_parallel(&self, fresh: &[Vec<f64>]) -> Vec<Evaluation> {
        let threads = self.threads.min(fresh.len()).max(1);
        if threads == 1 {
            return fresh.iter().map(|g| self.problem.evaluate(g)).collect();
        }
        let chunk = fresh.len().div_ceil(threads);
        let problem = self.problem;
        std::thread::scope(|scope| {
            let handles: Vec<_> = fresh
                .chunks(chunk)
                .map(|part| scope.spawn(move || part.iter().map(|g| problem.evaluate(g)).collect::<Vec<_>>()))
                .collect();
            handles
                .into_iter()
                .flat_map(|h| h.join().expect("evaluation thread panicked"))
                .collect()
        })
    }
}

// ---------------------------------------------------------------------------------------------
// Solvers
// ---------------------------------------------------------------------------------------------

/// Optimize `doc` with `spec`. Returns the report and the graph with the best genes written in.
///
/// For a spec with several `objectives`, use [`optimize_pareto`]; this function refuses it.
pub fn optimize(doc: &GraphDoc, spec: &OptimizeSpec, registry: &NodeRegistry) -> Result<OptimizeOutcome> {
    let problem = Problem::compile(doc, spec, registry)?;
    if problem.objectives.len() > 1 {
        return Err(spec_error(vec![issue(
            "optimize_multi_objective",
            format!("this spec has {} objectives; run it with the Pareto solver", problem.objectives.len()),
            Some("`locust optimize` and the optimize_graph MCP tool pick it by themselves; in Rust call optimize_pareto".into()),
        )]));
    }
    let s = &spec.solver;
    let mut ev = Evaluator::new(&problem, s);
    let mut rng = Rng(s.seed ^ 0x6C6F_6375_7374); // "locust"

    let initial_genes: Vec<f64> = problem.dims.iter().map(|d| d.initial).collect();
    let initial_eval = ev.run(std::slice::from_ref(&initial_genes))[0]
        .clone()
        .expect("budget is at least one evaluation");

    let run = match s.method {
        Method::Evolutionary => evolutionary(&problem, s, &mut ev, &mut rng, &initial_genes, &initial_eval),
        Method::Annealing => annealing(&problem, s, &mut ev, &mut rng, &initial_genes, &initial_eval),
    };

    // `apply` copies `doc`, so the best graph keeps its `optimize` block.
    let best_graph = problem.apply(doc, &run.best_genes);
    let report = OptimizeReport {
        method: s.method,
        seed: s.seed,
        goal: problem.objectives[0].goal,
        objective_output: problem.objectives[0].output.clone(),
        evaluations: ev.evaluations,
        failed_evaluations: ev.failed,
        first_error: ev.first_error.clone(),
        generations: run.history.len(),
        stop_reason: run.stop_reason,
        initial: problem.summary(&initial_genes, &initial_eval),
        best: problem.summary(&run.best_genes, &run.best_eval),
        history: run.history,
        notes: problem.notes.clone(),
    };
    Ok(OptimizeOutcome { report, best_graph })
}

struct RunResult {
    best_genes: Vec<f64>,
    best_eval: Evaluation,
    history: Vec<HistoryEntry>,
    stop_reason: String,
}

fn history_entry(problem: &Problem, generation: usize, evaluations: usize, best: &Evaluation) -> HistoryEntry {
    HistoryEntry {
        generation,
        evaluations,
        best_objective: best.objectives.first().copied(),
        best_feasible: problem.rank_key(best).0 == 0,
    }
}

/// Differential evolution (DE/current-to-best/1/bin with dithered F) under feasibility-first selection:
/// each individual competes only against its own trial vector, so the population stays diverse
/// and follows ridges between correlated genes (e.g. tube diameter against wall thickness).
fn evolutionary(
    problem: &Problem,
    s: &SolverSpec,
    ev: &mut Evaluator,
    rng: &mut Rng,
    initial: &[f64],
    initial_eval: &Evaluation,
) -> RunResult {
    let n = problem.dims.len();
    let pop_size = s.population;

    // First generation: the start point plus uniform random individuals.
    let mut pop: Vec<Vec<f64>> = vec![initial.to_vec()];
    while pop.len() < pop_size {
        pop.push(problem.dims.iter().map(|d| d.snap(d.min + rng.unit() * d.span())).collect());
    }
    let mut scores: Vec<Option<Evaluation>> = ev.run(&pop);

    let mut best_genes = initial.to_vec();
    let mut best_eval = initial_eval.clone();
    let update_best = |pop: &[Vec<f64>], scores: &[Option<Evaluation>], best_genes: &mut Vec<f64>, best_eval: &mut Evaluation| {
        let mut improved = false;
        for (g, e) in pop.iter().zip(scores) {
            if let Some(e) = e
                && problem.better(e, best_eval)
            {
                *best_genes = g.clone();
                *best_eval = e.clone();
                improved = true;
            }
        }
        improved
    };
    update_best(&pop, &scores, &mut best_genes, &mut best_eval);
    let mut history = vec![history_entry(problem, 0, ev.evaluations, &best_eval)];
    let mut stagnant = 0;
    let mut stop_reason = format!("finished {} generations", s.generations);

    for generation in 1..s.generations {
        if ev.remaining() == 0 {
            stop_reason = "reached max_evaluations".into();
            break;
        }
        let mut trials: Vec<Vec<f64>> = Vec::with_capacity(pop_size);
        for i in 0..pop_size {
            let pick = |rng: &mut Rng, avoid: &[usize]| loop {
                let r = rng.below(pop_size);
                if !avoid.contains(&r) {
                    break r;
                }
            };
            let r2 = pick(rng, &[i]);
            let r3 = pick(rng, &[i, r2]);
            let f = 0.5 + 0.5 * rng.unit();
            let forced = rng.below(n);
            let mut trial: Vec<f64> = (0..n)
                .map(|k| {
                    if k == forced || rng.unit() < 0.9 {
                        let d = &problem.dims[k];
                        // DE/current-to-best/1: pull toward the best so far, plus a random
                        // difference that keeps the population exploring.
                        let mut v = pop[i][k]
                            + f * (best_genes[k] - pop[i][k])
                            + f * (pop[r2][k] - pop[r3][k]);
                        // Bounce back inside the range instead of piling up on a bound.
                        if v < d.min {
                            v = d.min + rng.unit() * (pop[i][k] - d.min);
                        } else if v > d.max {
                            v = d.max - rng.unit() * (d.max - pop[i][k]);
                        }
                        d.snap(v)
                    } else {
                        pop[i][k]
                    }
                })
                .collect();
            // On a coarse grid a trial often lands on a known point; nudge it a few times so
            // the generation keeps exploring instead of re-reading the cache.
            let mut nudges = 0;
            while nudges < 4 && (ev.is_known(&trial) || trials.contains(&trial)) {
                let k = rng.below(n);
                let d = &problem.dims[k];
                let jump = match d.step {
                    Some(st) => st * (1.0 + rng.below(3) as f64) * if rng.unit() < 0.5 { -1.0 } else { 1.0 },
                    None => rng.normal() * 0.05 * d.span(),
                };
                trial[k] = d.snap(trial[k] + jump);
                nudges += 1;
            }
            trials.push(trial);
        }

        let trial_scores = ev.run(&trials);
        for i in 0..pop_size {
            let Some(te) = &trial_scores[i] else { continue };
            let keep_trial = match &scores[i] {
                None => true,
                // Ties go to the trial so the population can drift along flat regions.
                Some(pe) => !problem.better(pe, te),
            };
            if keep_trial {
                pop[i] = trials[i].clone();
                scores[i] = Some(te.clone());
            }
        }
        if update_best(&pop, &scores, &mut best_genes, &mut best_eval) {
            stagnant = 0;
        } else {
            stagnant += 1;
        }
        history.push(history_entry(problem, generation, ev.evaluations, &best_eval));

        if s.max_stagnant > 0 && stagnant >= s.max_stagnant {
            stop_reason = format!("no improvement for {} generations", s.max_stagnant);
            break;
        }
        if ev.remaining() == 0 {
            stop_reason = "reached max_evaluations".into();
            break;
        }
    }

    RunResult {
        best_genes,
        best_eval,
        history,
        stop_reason,
    }
}

fn annealing(
    problem: &Problem,
    s: &SolverSpec,
    ev: &mut Evaluator,
    rng: &mut Rng,
    initial: &[f64],
    initial_eval: &Evaluation,
) -> RunResult {
    let n = problem.dims.len();
    let steps = ev.budget.saturating_sub(1).max(1);
    let block = s.population.max(1);
    let mut current = initial.to_vec();
    let mut current_eval = initial_eval.clone();
    let mut best_genes = current.clone();
    let mut best_eval = current_eval.clone();
    let mut history = Vec::new();
    let mut stagnant_blocks = 0;
    let mut improved_in_block = false;
    let mut stop_reason = "used the evaluation budget".to_string();
    // Running mean size of worsening moves, so temperature is independent of objective units.
    let mut delta_scale = 0.0;
    let mut delta_count = 0.0;

    let t_start: f64 = 1.0;
    let t_end: f64 = 1e-3;
    let mut step = 0;
    let mut tries = 0;
    let max_tries = steps.saturating_mul(20);
    while step < steps && ev.remaining() > 0 && tries < max_tries {
        tries += 1;
        let frac = step as f64 / steps as f64;
        let temp = t_start * (t_end / t_start).powf(frac);
        let sigma = (0.3 * temp.sqrt()).max(0.01);

        let mut cand = current.clone();
        let mut moved = false;
        for (i, d) in problem.dims.iter().enumerate() {
            if rng.unit() < (1.0 / n as f64).max(0.3) {
                cand[i] = d.snap(cand[i] + rng.normal() * sigma * d.span());
                moved |= cand[i] != current[i];
            }
        }
        if !moved {
            let i = rng.below(n);
            let d = &problem.dims[i];
            cand[i] = d.snap(cand[i] + rng.normal() * sigma * d.span());
            if cand[i] == current[i] {
                if let Some(st) = d.step {
                    cand[i] = d.snap(cand[i] + if rng.unit() < 0.5 { -st } else { st });
                }
                if cand[i] == current[i] {
                    continue;
                }
            }
        }
        let before = ev.evaluations;
        let Some(cand_eval) = ev.run(std::slice::from_ref(&cand)).pop().flatten() else {
            break;
        };
        if ev.evaluations > before {
            step += 1;
        }

        let (kc, kn) = (problem.rank_key(&current_eval), problem.rank_key(&cand_eval));
        let accept = if kn.0 < kc.0 || (kn.0 == kc.0 && kn.1 <= kc.1) {
            true
        } else if kn.0 == kc.0 && kn.0 < 2 {
            let delta = kn.1 - kc.1;
            delta_count += 1.0;
            delta_scale += (delta - delta_scale) / delta_count;
            rng.unit() < (-delta / (delta_scale.max(1e-300) * temp)).exp()
        } else {
            false
        };
        if accept {
            current = cand;
            current_eval = cand_eval;
            if problem.better(&current_eval, &best_eval) {
                best_genes = current.clone();
                best_eval = current_eval.clone();
                improved_in_block = true;
            }
        }

        if ev.evaluations > before && step % block == 0 {
            history.push(history_entry(problem, history.len(), ev.evaluations, &best_eval));
            if improved_in_block {
                stagnant_blocks = 0;
            } else {
                stagnant_blocks += 1;
            }
            improved_in_block = false;
            if s.max_stagnant > 0 && stagnant_blocks >= s.max_stagnant {
                stop_reason = format!("no improvement for {} blocks of {block} steps", s.max_stagnant);
                break;
            }
        }
    }
    if history.last().is_none_or(|h| h.evaluations != ev.evaluations) {
        history.push(history_entry(problem, history.len(), ev.evaluations, &best_eval));
    }
    if tries >= max_tries && step < steps {
        stop_reason = "could not find new candidates (the gene grid is exhausted)".into();
    }

    RunResult {
        best_genes,
        best_eval,
        history,
        stop_reason,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::default_registry;

    /// f(x, y) = (x - 3)^2 + (y + 1)^2 built from math nodes.
    fn bowl() -> GraphDoc {
        serde_json::from_value(serde_json::json!({
            "nodes": [
                { "id": "dx", "op": "math_sub", "inputs": { "a": 0.0, "b": 3.0 } },
                { "id": "dy", "op": "math_add", "inputs": { "a": 0.0, "b": 1.0 } },
                { "id": "x2", "op": "math_pow", "inputs": { "exponent": 2.0 } },
                { "id": "y2", "op": "math_pow", "inputs": { "exponent": 2.0 } },
                { "id": "f", "op": "math_add" }
            ],
            "wires": [
                { "from": "dx.result", "to": "x2.base" },
                { "from": "dy.result", "to": "y2.base" },
                { "from": "x2.result", "to": "f.a" },
                { "from": "y2.result", "to": "f.b" }
            ],
            "outputs": ["f.result"]
        }))
        .unwrap()
    }

    fn bowl_spec(method: Method) -> OptimizeSpec {
        serde_json::from_value(serde_json::json!({
            "genes": [
                { "name": "x", "input": "dx.a", "min": -10, "max": 10 },
                { "name": "y", "input": "dy.a", "min": -10, "max": 10 }
            ],
            "objective": { "output": "f.result" },
            "solver": { "method": method, "population": 30, "generations": 60, "seed": 7, "max_stagnant": 0 }
        }))
        .unwrap()
    }

    #[test]
    fn bowl_output_port_name() {
        // Guard: the tests below assume math nodes output `result`.
        let reg = default_registry();
        let out = evaluate(&bowl(), &reg).unwrap();
        assert_eq!(out.outputs[0].0, "f.result");
    }

    #[test]
    fn evolutionary_finds_bowl_minimum_deterministically() {
        let reg = default_registry();
        let spec = bowl_spec(Method::Evolutionary);
        let a = optimize(&bowl(), &spec, &reg).unwrap();
        let best = &a.report.best;
        assert!(best.objective.unwrap() < 1e-2, "{best:?}");
        assert!((best.genes[0].value - 3.0).abs() < 0.1);
        assert!((best.genes[1].value + 1.0).abs() < 0.1);
        // Initial point is x = y = 0 from the literals: f = 9 + 1.
        assert!((a.report.initial.objective.unwrap() - 10.0).abs() < 1e-12);
        assert!(a.report.evaluations <= 30 * 60);

        // Same seed, other thread count: identical result.
        let mut spec1 = spec.clone();
        spec1.solver.threads = 1;
        let b = optimize(&bowl(), &spec1, &reg).unwrap();
        assert_eq!(a.report.best.objective, b.report.best.objective);
        assert_eq!(a.report.evaluations, b.report.evaluations);

        // The best graph carries the genes.
        let dx = a.best_graph.nodes.iter().find(|n| n.id == "dx").unwrap();
        assert!((dx.inputs["a"].as_f64().unwrap() - best.genes[0].value).abs() < 1e-12);
    }

    #[test]
    fn annealing_finds_bowl_minimum() {
        let reg = default_registry();
        let out = optimize(&bowl(), &bowl_spec(Method::Annealing), &reg).unwrap();
        let obj = out.report.best.objective.unwrap();
        assert!(obj < 0.05, "annealing best {obj}");
    }

    #[test]
    fn maximize_with_constraint_and_steps() {
        // Maximize x + y subject to (x - 3)^2 + (y + 1)^2 <= 4 on a 0.5 grid: optimum is on the
        // circle, x + y = 2 + 2*sqrt(2) ~ 4.83, so the best grid point gives 4.5.
        let mut doc = bowl();
        doc.nodes.push(serde_json::from_value(serde_json::json!(
            { "id": "sum", "op": "math_add", "inputs": { "a": 0.0, "b": 0.0 } }
        )).unwrap());
        let spec: OptimizeSpec = serde_json::from_value(serde_json::json!({
            "genes": [
                { "name": "x", "targets": [{ "input": "dx.a" }, { "input": "sum.a" }], "min": -10, "max": 10, "step": 0.5 },
                { "name": "y", "targets": [{ "input": "dy.a" }, { "input": "sum.b" }], "min": -10, "max": 10, "step": 0.5 }
            ],
            "objective": { "output": "sum.result", "goal": "maximize" },
            "constraints": [{ "output": "f.result", "max": 4.0 }],
            "solver": { "population": 40, "generations": 80, "seed": 3, "max_stagnant": 0 }
        })).unwrap();
        let reg = default_registry();
        let out = optimize(&doc, &spec, &reg).unwrap();
        let best = &out.report.best;
        assert!(best.feasible);
        assert!((best.objective.unwrap() - 4.5).abs() < 1e-9, "{best:?}");
        for g in &best.genes {
            assert_eq!((g.value * 2.0).fract(), 0.0);
        }
        assert!(best.constraints[0].satisfied);
    }

    #[test]
    fn count_gene_and_pointer_gene_write_literals() {
        let reg = default_registry();
        let doc: GraphDoc = serde_json::from_value(serde_json::json!({
            "nodes": [
                { "id": "pts", "op": "polyline", "inputs": { "points": [[0, 0, 0], [5, 0, 0], [5, 5, 0]] } },
                { "id": "len", "op": "curve_length" },
                { "id": "m", "op": "math_mul", "inputs": { "a": [1, 1, 1], "b": 1.0 } }
            ],
            "wires": [{ "from": "pts.curve", "to": "len.curve" }],
            "outputs": ["len.length", "m.result"]
        }))
        .unwrap();
        let spec: OptimizeSpec = serde_json::from_value(serde_json::json!({
            "genes": [
                { "name": "corner_y", "input": "pts.points", "pointer": "/2/1", "min": 0, "max": 5 },
                { "input": "m.a", "count": 3, "min": 1, "max": 4, "step": 1 }
            ],
            "objective": { "output": "len.length" },
            "constraints": [{ "output": "m.result", "reduce": "sum", "min": 9 }],
            "solver": { "population": 20, "generations": 40, "seed": 1, "max_stagnant": 0 }
        }))
        .unwrap();
        let out = optimize(&doc, &spec, &reg).unwrap();
        let r = &out.report;
        assert_eq!(r.best.genes.len(), 4);
        assert_eq!(r.best.genes[1].name, "m.a[0]");
        assert!(r.best.feasible);
        // Shortest path: corner y -> 0 folds the last segment onto the second point (length 5).
        assert!((r.best.objective.unwrap() - 5.0).abs() < 0.05, "{r:?}");
        let m = out.best_graph.nodes.iter().find(|n| n.id == "m").unwrap();
        let a = m.inputs["a"].as_array().unwrap();
        assert!(a.iter().all(|v| v.is_i64()));
        assert!(a.iter().map(|v| v.as_i64().unwrap()).sum::<i64>() >= 9);
        let pts = out.best_graph.nodes.iter().find(|n| n.id == "pts").unwrap();
        assert!(pts.inputs["points"][2][1].as_f64().unwrap() < 0.05);
    }

    #[test]
    fn spec_errors_are_reported_with_hints() {
        let reg = default_registry();
        let spec: OptimizeSpec = serde_json::from_value(serde_json::json!({
            "genes": [
                { "input": "x2.base", "min": 0, "max": 1 },
                { "input": "dx.aa", "min": 0, "max": 1 },
                { "input": "dx.a", "min": 2, "max": 1 }
            ],
            "objective": { "output": "f.res" }
        }))
        .unwrap();
        let Err(GraphError::Validation(report)) = optimize(&bowl(), &spec, &reg) else {
            panic!("expected validation error");
        };
        let codes: Vec<&str> = report.issues.iter().map(|i| i.code).collect();
        assert_eq!(
            codes,
            ["optimize_wired_input", "optimize_unknown_port", "optimize_bad_range", "optimize_unknown_port"]
        );
    }

    #[test]
    fn oversized_or_unbounded_setups_are_refused_up_front() {
        let reg = default_registry();
        let codes = |spec: serde_json::Value| -> Vec<&'static str> {
            let spec: OptimizeSpec = serde_json::from_value(spec).unwrap();
            match optimize(&bowl(), &spec, &reg) {
                Err(GraphError::Validation(report)) => {
                    report.issues.iter().map(|i| i.code).collect()
                }
                other => panic!(
                    "expected a validation error, got {:?}",
                    other.map(|o| o.report.evaluations)
                ),
            }
        };
        // A range whose width overflows gave NaN genes (written as null) on every candidate.
        assert_eq!(
            codes(serde_json::json!({
                "genes": [{ "input": "dx.a", "min": -1.7e308, "max": 1.7e308 }],
                "objective": { "output": "f.result" },
                "solver": { "population": 4, "generations": 2 }
            })),
            ["optimize_bad_range"]
        );
        // A huge population or gene count tried to allocate it all and aborted the process.
        assert_eq!(
            codes(serde_json::json!({
                "genes": [{ "input": "dx.a", "min": 0, "max": 1 }],
                "objective": { "output": "f.result" },
                "solver": { "population": 100_000_000_000u64, "generations": 1, "max_evaluations": 10 }
            })),
            ["optimize_bad_solver"]
        );
        assert_eq!(
            codes(serde_json::json!({
                "genes": [{ "input": "dx.a", "count": 10_000_000_000u64, "min": 0, "max": 1 }],
                "objective": { "output": "f.result" },
                "solver": { "population": 4, "generations": 1 }
            })),
            ["optimize_bad_count"]
        );
    }

    #[test]
    fn failing_candidates_count_as_infeasible() {
        // math_div fails when the gene makes the divisor 0.
        let reg = default_registry();
        let doc: GraphDoc = serde_json::from_value(serde_json::json!({
            "nodes": [{ "id": "d", "op": "math_div", "inputs": { "a": 1.0, "b": 0.0 } }],
            "outputs": ["d.result"]
        }))
        .unwrap();
        let spec: OptimizeSpec = serde_json::from_value(serde_json::json!({
            "genes": [{ "input": "d.b", "min": 0, "max": 4, "step": 1 }],
            "objective": { "output": "d.result" },
            "solver": { "population": 6, "generations": 5, "seed": 2 }
        }))
        .unwrap();
        let out = optimize(&doc, &spec, &reg).unwrap();
        assert!(out.report.initial.error.is_some());
        assert!(!out.report.initial.feasible);
        assert!(out.report.failed_evaluations >= 1);
        assert!(out.report.best.feasible);
        assert!((out.report.best.objective.unwrap() - 0.25).abs() < 1e-12);
        // Only 5 distinct values exist; the cache stops repeats from counting.
        assert!(out.report.evaluations <= 5);
    }

    #[test]
    fn truss_sizing_example_gets_lighter_and_stays_safe() {
        let reg = default_registry();
        let doc: GraphDoc =
            serde_json::from_str(include_str!("../../../examples/truss_tower_sizing.json")).unwrap();
        let mut spec = doc.optimize.clone().expect("example carries an optimize block");
        spec.solver.population = 16;
        spec.solver.generations = 20;
        let out = optimize(&doc, &spec, &reg).unwrap();
        let r = &out.report;
        assert!(r.initial.feasible, "starting design should already be safe: {:?}", r.initial);
        assert!(r.best.feasible);
        assert!(r.best.objective.unwrap() < 0.95 * r.initial.objective.unwrap(), "{r:?}");
        assert_eq!(r.failed_evaluations, 0);
        // Re-evaluating the written graph reproduces the reported mass.
        let check = evaluate(&out.best_graph, &reg).unwrap();
        let mass = check.outputs.iter().find(|(e, _)| e == "fe.mass_kg").unwrap().1.iter_items().next().unwrap();
        assert!((mass.as_number().unwrap() - r.best.objective.unwrap()).abs() < 1e-12);
    }

    #[test]
    fn start_values_move_into_range_and_onto_the_grid_with_notes() {
        let reg = default_registry();
        // dx.a = 0 lies below the range [2, 10]; dy.a = 0.3 lies between 0.5 steps.
        let mut doc = bowl();
        doc.nodes[1].inputs.insert("a".into(), serde_json::json!(0.3));
        let spec: OptimizeSpec = serde_json::from_value(serde_json::json!({
            "genes": [
                { "name": "x", "input": "dx.a", "min": 2, "max": 10 },
                { "name": "y", "input": "dy.a", "min": -10, "max": 10, "step": 0.5 }
            ],
            "objective": { "output": "f.result" },
            "solver": { "population": 4, "generations": 1 }
        }))
        .unwrap();
        let r = optimize(&doc, &spec, &reg).unwrap().report;
        assert_eq!(r.initial.genes[0].value, 2.0);
        assert_eq!(r.initial.genes[1].value, 0.5);
        assert_eq!(r.notes.len(), 2, "{:?}", r.notes);
        assert!(r.notes[0].contains("has 0, outside [2, 10]; starting from 2"), "{}", r.notes[0]);
        assert!(r.notes[1].contains("has 0.3, off the step 0.5 grid"), "{}", r.notes[1]);

        // A start value in range and on the grid leaves no note.
        let mut spec = bowl_spec(Method::Evolutionary);
        spec.solver.generations = 1;
        assert!(optimize(&bowl(), &spec, &reg).unwrap().report.notes.is_empty());
    }

    #[test]
    fn integer_port_gene_starts_from_the_port_default_and_writes_integers() {
        // Maximize 1 + 2 + ... + n under a sum of at most 20: n = 5 (sum 15). `count` has no
        // literal, so the gene starts from the port default, 10 (sum 55, infeasible).
        let reg = default_registry();
        let doc: GraphDoc = serde_json::from_value(serde_json::json!({
            "nodes": [{ "id": "s", "op": "series", "inputs": { "start": 1, "step": 1 } }],
            "outputs": ["s.values"]
        }))
        .unwrap();
        let spec = |gene: JsonValue| -> OptimizeSpec {
            serde_json::from_value(serde_json::json!({
                "genes": [gene],
                "objective": { "output": "s.values", "reduce": "sum", "goal": "maximize" },
                "constraints": [{ "output": "s.values", "reduce": "sum", "max": 20 }],
                "solver": { "population": 6, "generations": 10, "seed": 1, "max_stagnant": 0 }
            }))
            .unwrap()
        };
        let out = optimize(&doc, &spec(serde_json::json!({ "input": "s.count", "min": 1, "max": 10, "step": 1 })), &reg)
            .unwrap();
        let r = &out.report;
        assert_eq!(r.initial.genes[0].value, 10.0);
        assert!(r.notes.is_empty(), "{:?}", r.notes);
        assert!(!r.initial.feasible);
        assert!(r.best.feasible);
        assert_eq!(r.best.objective, Some(15.0));
        assert_eq!(out.best_graph.nodes[0].inputs["count"], serde_json::json!(5));

        // Without an integer step the int port is refused before any evaluation.
        let Err(GraphError::Validation(report)) =
            optimize(&doc, &spec(serde_json::json!({ "input": "s.count", "min": 1, "max": 10 })), &reg)
        else {
            panic!("expected validation error");
        };
        assert_eq!(report.issues[0].code, "optimize_int_port");
    }

    #[test]
    fn count_pointer_to_a_number_and_non_numeric_outputs_are_rejected_up_front() {
        let reg = default_registry();
        let doc: GraphDoc = serde_json::from_value(serde_json::json!({
            "nodes": [
                { "id": "pts", "op": "polyline", "inputs": { "points": [[0, 0, 0], [5, 0, 0], [5, 5, 0]] } },
                { "id": "len", "op": "curve_length" }
            ],
            "wires": [{ "from": "pts.curve", "to": "len.curve" }],
            "outputs": ["len.length"]
        }))
        .unwrap();
        let spec: OptimizeSpec = serde_json::from_value(serde_json::json!({
            "genes": [{ "input": "pts.points", "pointer": "/2/1", "count": 3, "min": 0, "max": 5 }],
            "objective": { "output": "pts.curve" },
            "constraints": [{ "output": "len.length", "max": 100 }]
        }))
        .unwrap();
        let Err(GraphError::Validation(report)) = optimize(&doc, &spec, &reg) else {
            panic!("expected validation error");
        };
        let codes: Vec<&str> = report.issues.iter().map(|i| i.code).collect();
        assert_eq!(codes, ["optimize_bad_pointer", "optimize_not_numeric"]);

        // A pointer to the whole point with `count: 3` is the way to move all its coordinates.
        let spec: OptimizeSpec = serde_json::from_value(serde_json::json!({
            "genes": [{ "input": "pts.points", "pointer": "/2", "count": 3, "min": -5, "max": 5 }],
            "objective": { "output": "len.length" },
            "solver": { "population": 10, "generations": 20, "seed": 1 }
        }))
        .unwrap();
        let out = optimize(&doc, &spec, &reg).unwrap();
        assert!(out.report.best.objective.unwrap() < out.report.initial.objective.unwrap());
        let pts = &out.best_graph.nodes[0].inputs["points"];
        assert_eq!(pts[2].as_array().unwrap().len(), 3);
        assert!(pts[2].as_array().unwrap().iter().all(JsonValue::is_number));
    }

    #[test]
    fn budget_smaller_than_one_population_stops_cleanly() {
        let reg = default_registry();
        for method in [Method::Evolutionary, Method::Annealing] {
            let mut spec = bowl_spec(method);
            spec.solver.max_evaluations = Some(10);
            let r = optimize(&bowl(), &spec, &reg).unwrap().report;
            assert_eq!(r.evaluations, 10, "{method:?}");
            assert!(r.best.feasible);
        }
    }

    #[test]
    fn huge_budgets_do_not_overflow() {
        // `population * generations` and the annealing try limit would overflow `usize`; the run
        // must instead stop on stagnation.
        let reg = default_registry();
        for method in [Method::Evolutionary, Method::Annealing] {
            let mut spec = bowl_spec(method);
            spec.genes.iter_mut().for_each(|g| g.step = Some(1.0));
            spec.solver.population = 4;
            spec.solver.generations = usize::MAX;
            spec.solver.max_stagnant = 3;
            if method == Method::Annealing {
                spec.solver.max_evaluations = Some(usize::MAX);
            }
            let r = optimize(&bowl(), &spec, &reg).unwrap().report;
            assert!(r.stop_reason.starts_with("no improvement"), "{method:?}: {}", r.stop_reason);
        }
    }
}
