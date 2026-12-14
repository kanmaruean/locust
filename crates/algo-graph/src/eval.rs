use std::collections::{BTreeMap, BTreeSet, VecDeque};

use algo_core::{Brep, BrepStats, DataTree, Mesh, MeshStats, Value};
use serde::Serialize;

use crate::error::{GraphError, Result, ValidationIssue, ValidationReport};
use crate::registry::{NodeMeta, NodeRegistry, json_to_tree};
use crate::schema::{Endpoint, GraphDoc, NodeSpecDoc};

/// Result of evaluating a validated graph.
#[derive(Debug, Clone)]
pub struct EvalOutput {
    /// All evaluated node output trees indexed by `(node_id, port_name)`.
    pub values: BTreeMap<(String, String), DataTree<Value>>,
    /// Requested output endpoints in the order declared in `GraphDoc::outputs`.
    pub outputs: Vec<(String, DataTree<Value>)>,
    /// Execution order (topologically sorted IDs of the nodes that ran).
    pub eval_order: Vec<String>,
    /// Nodes that did not run because no declared output depends on them, in topological
    /// order. Empty when `GraphDoc::outputs` is omitted (then every node runs).
    pub skipped_nodes: Vec<String>,
}

/// Structured, AI-readable inspection report for an evaluated graph.
#[derive(Debug, Clone, Serialize)]
pub struct InspectionReport {
    pub graph_name: Option<String>,
    pub node_count: usize,
    pub wire_count: usize,
    pub eval_order: Vec<String>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub skipped_nodes: Vec<String>,
    pub outputs: Vec<OutputSummary>,
}

#[derive(Debug, Clone, Serialize)]
pub struct OutputSummary {
    pub endpoint: String,
    pub branches: usize,
    pub items: usize,
    pub value_types: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub combined_mesh_stats: Option<MeshStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub brep_stats: Option<BrepStats>,
}

/// Default chord-error tolerance when auto-tessellating B-Rep solids for export, preview, or metrics.
pub const DEFAULT_BREP_TESSELLATION_TOL: f64 = 0.02;

impl EvalOutput {
    /// Collect all exact NURBS `Brep` solids from resolved outputs (declared `outputs` or sink nodes).
    pub fn collect_breps(&self) -> std::result::Result<Vec<&Brep>, String> {
        let mut breps: Vec<&Brep> = Vec::new();
        for (_, tree) in &self.outputs {
            for v in tree.iter_items() {
                if let Value::Brep(b) = v {
                    breps.push(b);
                }
            }
        }

        if breps.is_empty() {
            return Err(
                "graph evaluation produced no B-Rep solids; NURBS STEP export requires 'brep' outputs"
                    .into(),
            );
        }
        Ok(breps)
    }

    /// Collect all `Mesh` values (and auto-tessellate any `Brep` values) from resolved outputs
    /// and merge them into a single exportable mesh.
    pub fn collect_merged_mesh(&self) -> std::result::Result<Mesh, String> {
        let mut owned_meshes: Vec<Mesh> = Vec::new();
        for (_, tree) in &self.outputs {
            for v in tree.iter_items() {
                match v {
                    Value::Mesh(m) => owned_meshes.push(m.clone()),
                    Value::Brep(b) => {
                        owned_meshes.push(
                            b.to_mesh(DEFAULT_BREP_TESSELLATION_TOL)
                                .map_err(|e| e.to_string())?,
                        );
                    }
                    _ => {}
                }
            }
        }

        if owned_meshes.is_empty() {
            return Err("graph evaluation produced no mesh or B-Rep geometry".into());
        }
        let refs: Vec<&Mesh> = owned_meshes.iter().collect();
        Mesh::merge(&refs).map_err(|e| e.to_string())
    }

    pub fn inspection_report(&self, doc: &GraphDoc) -> InspectionReport {
        let outputs = self
            .outputs
            .iter()
            .map(|(endpoint, tree)| {
                let mut types = BTreeSet::new();
                let mut meshes = Vec::new();
                let mut brep_agg: Option<BrepStats> = None;
                for v in tree.iter_items() {
                    types.insert(v.value_type().to_string());
                    match v {
                        Value::Mesh(m) => meshes.push(m.clone()),
                        Value::Brep(b) => {
                            let s = b.stats();
                            let entry = brep_agg.get_or_insert(BrepStats {
                                shell_count: 0,
                                face_count: 0,
                                edge_count: 0,
                                vertex_count: 0,
                            });
                            entry.shell_count += s.shell_count;
                            entry.face_count += s.face_count;
                            entry.edge_count += s.edge_count;
                            entry.vertex_count += s.vertex_count;
                            if let Ok(m) = b.to_mesh(DEFAULT_BREP_TESSELLATION_TOL) {
                                meshes.push(m);
                            }
                        }
                        _ => {}
                    }
                }
                let combined_mesh_stats = if meshes.is_empty() {
                    None
                } else {
                    let refs: Vec<&Mesh> = meshes.iter().collect();
                    Mesh::merge(&refs).ok().map(|m| m.stats())
                };
                OutputSummary {
                    endpoint: endpoint.clone(),
                    branches: tree.branch_count(),
                    items: tree.item_count(),
                    value_types: types.into_iter().collect(),
                    combined_mesh_stats,
                    brep_stats: brep_agg,
                }
            })
            .collect();

        InspectionReport {
            graph_name: doc.name.clone(),
            node_count: doc.nodes.len(),
            wire_count: doc.wires.len(),
            eval_order: self.eval_order.clone(),
            skipped_nodes: self.skipped_nodes.clone(),
            outputs,
        }
    }
}

/// Statically validate a graph against the node registry and compute a deterministic topological order.
pub fn validate(doc: &GraphDoc, registry: &NodeRegistry) -> (ValidationReport, Vec<String>) {
    let mut issues = Vec::new();
    let mut node_map: BTreeMap<&str, (&NodeSpecDoc, Option<NodeMeta>)> = BTreeMap::new();

    // 1. Validate unique node IDs and known ops.
    for node in &doc.nodes {
        if node.id.is_empty() || node.id.contains('.') {
            issues.push(ValidationIssue {
                code: "INVALID_NODE_ID",
                node_id: Some(node.id.clone()),
                port: None,
                message: format!("node id '{}' must be non-empty and cannot contain '.'", node.id),
                suggestion: None,
            });
            continue;
        }
        if node_map.contains_key(node.id.as_str()) {
            issues.push(ValidationIssue {
                code: "DUPLICATE_NODE_ID",
                node_id: Some(node.id.clone()),
                port: None,
                message: format!("duplicate node id '{}'", node.id),
                suggestion: None,
            });
            continue;
        }
        match registry.get(&node.op) {
            Some(op) => {
                node_map.insert(node.id.as_str(), (node, Some(op.meta())));
            }
            None => {
                let suggestion = closest_match(&node.op, &registry.op_names());
                issues.push(ValidationIssue {
                    code: "UNKNOWN_OP",
                    node_id: Some(node.id.clone()),
                    port: None,
                    message: format!("unknown operator '{}' on node '{}'", node.op, node.id),
                    suggestion: suggestion.map(|s| format!("did you mean '{s}'?")),
                });
                node_map.insert(node.id.as_str(), (node, None));
            }
        }
    }

    // 2. Validate inline literal inputs against port specs.
    for (node_id, (node, meta_opt)) in &node_map {
        let Some(meta) = meta_opt else { continue };
        let valid_ports: Vec<&str> = meta.inputs.iter().map(|p| p.name.as_str()).collect();
        for (port_name, json_val) in &node.inputs {
            match meta.inputs.iter().find(|p| p.name == *port_name) {
                None => {
                    issues.push(ValidationIssue {
                        code: "UNKNOWN_INPUT_PORT",
                        node_id: Some((*node_id).to_string()),
                        port: Some(port_name.clone()),
                        message: format!(
                            "node '{}' (op '{}') has no input port '{}'",
                            node_id, node.op, port_name
                        ),
                        suggestion: Some(format!("valid input ports: {}", valid_ports.join(", "))),
                    });
                }
                Some(port_spec) => {
                    if let Err(err) = json_to_tree(json_val, port_spec.value_type) {
                        issues.push(ValidationIssue {
                            code: "INVALID_LITERAL_TYPE",
                            node_id: Some((*node_id).to_string()),
                            port: Some(port_name.clone()),
                            message: format!(
                                "invalid literal for '{node_id}.{port_name}': {err}"
                            ),
                            suggestion: None,
                        });
                    }
                }
            }
        }
    }

    // 3. Validate wires, port existence, type compatibility, and single-driver invariant.
    let mut wired_inputs: BTreeMap<(String, String), &str> = BTreeMap::new();
    let mut adj: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    let mut in_degree: BTreeMap<&str, usize> = BTreeMap::new();
    for &id in node_map.keys() {
        adj.insert(id, BTreeSet::new());
        in_degree.insert(id, 0);
    }

    for wire in &doc.wires {
        let Some(src) = Endpoint::parse(&wire.from) else {
            issues.push(ValidationIssue {
                code: "INVALID_ENDPOINT",
                node_id: None,
                port: None,
                message: format!("invalid wire source '{}'; expected 'node_id.port'", wire.from),
                suggestion: None,
            });
            continue;
        };
        let Some(dst) = Endpoint::parse(&wire.to) else {
            issues.push(ValidationIssue {
                code: "INVALID_ENDPOINT",
                node_id: None,
                port: None,
                message: format!("invalid wire target '{}'; expected 'node_id.port'", wire.to),
                suggestion: None,
            });
            continue;
        };

        let src_entry = node_map.get(src.node_id.as_str());
        if src_entry.is_none() {
            issues.push(ValidationIssue {
                code: "UNKNOWN_NODE",
                node_id: Some(src.node_id.clone()),
                port: Some(src.port.clone()),
                message: format!("wire source references unknown node '{}'", src.node_id),
                suggestion: None,
            });
        }
        let dst_entry = node_map.get(dst.node_id.as_str());
        if dst_entry.is_none() {
            issues.push(ValidationIssue {
                code: "UNKNOWN_NODE",
                node_id: Some(dst.node_id.clone()),
                port: Some(dst.port.clone()),
                message: format!("wire target references unknown node '{}'", dst.node_id),
                suggestion: None,
            });
        }

        let (Some((src_node, src_meta_opt)), Some((dst_node, dst_meta_opt))) = (src_entry, dst_entry)
        else {
            continue;
        };

        // Check duplicate driver on destination port.
        let dst_key = (dst_node.id.clone(), dst.port.clone());
        if let Some(prev) = wired_inputs.insert(dst_key, wire.from.as_str()) {
            issues.push(ValidationIssue {
                code: "DUPLICATE_WIRE_TARGET",
                node_id: Some(dst_node.id.clone()),
                port: Some(dst.port.clone()),
                message: format!(
                    "input '{}.{}' is already wired from '{}' and cannot also be wired from '{}'",
                    dst_node.id, dst.port, prev, wire.from
                ),
                suggestion: None,
            });
        }

        if dst_node.inputs.contains_key(&dst.port) {
            issues.push(ValidationIssue {
                code: "CONFLICTING_WIRE_AND_LITERAL",
                node_id: Some(dst_node.id.clone()),
                port: Some(dst.port.clone()),
                message: format!(
                    "input '{}.{}' has both an inline literal and an incoming wire from '{}'",
                    dst_node.id, dst.port, wire.from
                ),
                suggestion: Some("remove either the inline literal or the wire".into()),
            });
        }

        if let (Some(src_meta), Some(dst_meta)) = (src_meta_opt, dst_meta_opt) {
            let src_port = src_meta.outputs.iter().find(|p| p.name == src.port);
            if src_port.is_none() {
                let valid: Vec<&str> = src_meta.outputs.iter().map(|p| p.name.as_str()).collect();
                issues.push(ValidationIssue {
                    code: "UNKNOWN_OUTPUT_PORT",
                    node_id: Some(src_node.id.clone()),
                    port: Some(src.port.clone()),
                    message: format!(
                        "node '{}' (op '{}') has no output port '{}'",
                        src_node.id, src_node.op, src.port
                    ),
                    suggestion: Some(format!("valid output ports: {}", valid.join(", "))),
                });
            }

            let dst_port = dst_meta.inputs.iter().find(|p| p.name == dst.port);
            if dst_port.is_none() {
                let valid: Vec<&str> = dst_meta.inputs.iter().map(|p| p.name.as_str()).collect();
                issues.push(ValidationIssue {
                    code: "UNKNOWN_INPUT_PORT",
                    node_id: Some(dst_node.id.clone()),
                    port: Some(dst.port.clone()),
                    message: format!(
                        "node '{}' (op '{}') has no input port '{}'",
                        dst_node.id, dst_node.op, dst.port
                    ),
                    suggestion: Some(format!("valid input ports: {}", valid.join(", "))),
                });
            }

            if let (Some(sp), Some(dp)) = (src_port, dst_port)
                && !sp.value_type.is_compatible_with(dp.value_type)
            {
                issues.push(ValidationIssue {
                    code: "TYPE_MISMATCH",
                    node_id: Some(dst_node.id.clone()),
                    port: Some(dst.port.clone()),
                    message: format!(
                        "cannot connect '{}.{}' ({}) to '{}.{}' ({})",
                        src_node.id, sp.name, sp.value_type, dst_node.id, dp.name, dp.value_type
                    ),
                    suggestion: None,
                });
            }
        }

        if adj
            .get_mut(src_node.id.as_str())
            .expect("src exists")
            .insert(dst_node.id.as_str())
        {
            *in_degree.get_mut(dst_node.id.as_str()).expect("dst exists") += 1;
        }
    }

    // 4. Verify all required input ports are provided (via wire, inline literal, or default).
    for (node_id, (node, meta_opt)) in &node_map {
        let Some(meta) = meta_opt else { continue };
        for port_spec in &meta.inputs {
            let is_wired = wired_inputs.contains_key(&((*node_id).to_string(), port_spec.name.clone()));
            let has_literal = node.inputs.contains_key(&port_spec.name);
            if port_spec.required && !is_wired && !has_literal {
                issues.push(ValidationIssue {
                    code: "MISSING_REQUIRED_INPUT",
                    node_id: Some((*node_id).to_string()),
                    port: Some(port_spec.name.clone()),
                    message: format!(
                        "node '{}' (op '{}') is missing required input '{}' ({})",
                        node_id, node.op, port_spec.name, port_spec.value_type
                    ),
                    suggestion: None,
                });
            }
        }
    }

    // 5. Validate declared graph outputs.
    for raw_out in &doc.outputs {
        let Some(ep) = Endpoint::parse(raw_out) else {
            issues.push(ValidationIssue {
                code: "INVALID_OUTPUT_ENDPOINT",
                node_id: None,
                port: None,
                message: format!("invalid output endpoint '{raw_out}'; expected 'node_id.port'"),
                suggestion: None,
            });
            continue;
        };
        match node_map.get(ep.node_id.as_str()) {
            None => issues.push(ValidationIssue {
                code: "UNKNOWN_OUTPUT_NODE",
                node_id: Some(ep.node_id),
                port: Some(ep.port),
                message: format!("output '{raw_out}' references unknown node"),
                suggestion: None,
            }),
            Some((node, Some(meta))) => {
                if !meta.outputs.iter().any(|p| p.name == ep.port) {
                    let valid: Vec<&str> = meta.outputs.iter().map(|p| p.name.as_str()).collect();
                    issues.push(ValidationIssue {
                        code: "UNKNOWN_OUTPUT_PORT",
                        node_id: Some(node.id.clone()),
                        port: Some(ep.port),
                        message: format!(
                            "output '{raw_out}' references unknown port on op '{}'",
                            node.op
                        ),
                        suggestion: Some(format!("valid output ports: {}", valid.join(", "))),
                    });
                }
            }
            Some((_, None)) => {}
        }
    }

    // 6. Deterministic Kahn topological sort to detect cycles.
    let mut ready: VecDeque<&str> = in_degree
        .iter()
        .filter(|&(_, &deg)| deg == 0)
        .map(|(&id, _)| id)
        .collect();
    let mut order = Vec::with_capacity(node_map.len());
    while let Some(curr) = ready.pop_front() {
        order.push(curr.to_string());
        for &next in &adj[curr] {
            let deg = in_degree.get_mut(next).expect("next exists");
            *deg -= 1;
            if *deg == 0 {
                ready.push_back(next);
            }
        }
    }

    if order.len() != node_map.len() {
        let cycle_nodes: Vec<&str> = in_degree
            .iter()
            .filter(|&(_, &deg)| deg > 0)
            .map(|(&id, _)| id)
            .collect();
        issues.push(ValidationIssue {
            code: "GRAPH_CYCLE",
            node_id: None,
            port: None,
            message: format!("cycle detected involving nodes: {}", cycle_nodes.join(", ")),
            suggestion: Some("break the circular wire dependency to form a DAG".into()),
        });
    }

    let report = ValidationReport {
        valid: issues.is_empty(),
        issues,
    };
    (report, order)
}

/// Split a topological order into the nodes the declared outputs depend on (kept in order)
/// and the rest. With no declared outputs every node is needed.
fn split_needed(doc: &GraphDoc, order: Vec<String>) -> (Vec<String>, Vec<String>) {
    if doc.outputs.is_empty() {
        return (order, Vec::new());
    }
    let mut sources: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for wire in &doc.wires {
        let src = Endpoint::parse(&wire.from).expect("validated");
        let dst = Endpoint::parse(&wire.to).expect("validated");
        sources.entry(dst.node_id).or_default().push(src.node_id);
    }
    let mut needed: BTreeSet<String> = BTreeSet::new();
    let mut stack: Vec<String> = doc
        .outputs
        .iter()
        .map(|raw| Endpoint::parse(raw).expect("validated").node_id)
        .collect();
    while let Some(id) = stack.pop() {
        if needed.insert(id.clone())
            && let Some(srcs) = sources.get(&id)
        {
            stack.extend(srcs.iter().cloned());
        }
    }
    order.into_iter().partition(|id| needed.contains(id))
}

/// Validate and deterministically evaluate a graph document.
///
/// With declared `outputs`, only the nodes those outputs depend on run (the others are listed in
/// `EvalOutput::skipped_nodes`); validation still covers every node.
pub fn evaluate(doc: &GraphDoc, registry: &NodeRegistry) -> Result<EvalOutput> {
    let (report, order) = validate(doc, registry);
    if !report.valid {
        return Err(GraphError::Validation(report));
    }
    let (eval_order, skipped_nodes) = split_needed(doc, order);

    let node_lookup: BTreeMap<&str, &NodeSpecDoc> =
        doc.nodes.iter().map(|n| (n.id.as_str(), n)).collect();
    let mut incoming: BTreeMap<(String, String), Endpoint> = BTreeMap::new();
    for wire in &doc.wires {
        let src = Endpoint::parse(&wire.from).expect("validated");
        let dst = Endpoint::parse(&wire.to).expect("validated");
        incoming.insert((dst.node_id, dst.port), src);
    }

    let mut values: BTreeMap<(String, String), DataTree<Value>> = BTreeMap::new();

    for node_id in &eval_order {
        let node = node_lookup[node_id.as_str()];
        let op = registry.get(&node.op).expect("validated op");
        let meta = op.meta();

        let mut node_inputs = BTreeMap::new();
        for port_spec in &meta.inputs {
            let tree = if let Some(src) = incoming.get(&(node.id.clone(), port_spec.name.clone())) {
                values
                    .get(&(src.node_id.clone(), src.port.clone()))
                    .cloned()
                    .ok_or_else(|| GraphError::Eval {
                        node_id: node.id.clone(),
                        op: node.op.clone(),
                        message: format!(
                            "upstream output '{}.{}' was not produced",
                            src.node_id, src.port
                        ),
                    })?
            } else if let Some(literal) = node.inputs.get(&port_spec.name) {
                json_to_tree(literal, port_spec.value_type).map_err(|msg| GraphError::Eval {
                    node_id: node.id.clone(),
                    op: node.op.clone(),
                    message: msg,
                })?
            } else if let Some(default_val) = &port_spec.default {
                json_to_tree(default_val, port_spec.value_type).map_err(|msg| GraphError::Eval {
                    node_id: node.id.clone(),
                    op: node.op.clone(),
                    message: msg,
                })?
            } else {
                unreachable!("validation guarantees required inputs are present");
            };
            node_inputs.insert(port_spec.name.clone(), tree);
        }

        let produced = op.eval(&node_inputs).map_err(|err| GraphError::Eval {
            node_id: node.id.clone(),
            op: node.op.clone(),
            message: err.to_string(),
        })?;

        for (out_name, out_tree) in produced {
            values.insert((node.id.clone(), out_name), out_tree);
        }
    }

    // Resolve declared outputs, or fall back deterministically to all sink-node outputs
    // when `doc.outputs` is omitted so inspection, mesh collection, and STEP export stay consistent.
    let mut outputs = Vec::new();
    if !doc.outputs.is_empty() {
        for raw_ep in &doc.outputs {
            let ep = Endpoint::parse(raw_ep).expect("validated");
            let tree = values
                .get(&(ep.node_id, ep.port))
                .cloned()
                .unwrap_or_default();
            outputs.push((raw_ep.clone(), tree));
        }
    } else {
        let mut has_outgoing = BTreeSet::new();
        for wire in &doc.wires {
            let src = Endpoint::parse(&wire.from).expect("validated");
            has_outgoing.insert(src.node_id);
        }
        for ((node_id, port_name), tree) in &values {
            if !has_outgoing.contains(node_id) {
                outputs.push((format!("{node_id}.{port_name}"), tree.clone()));
            }
        }
    }

    Ok(EvalOutput {
        values,
        outputs,
        eval_order,
        skipped_nodes,
    })
}

/// Simple Levenshtein distance helper to provide "did you mean?" hints for AI self-correction.
fn closest_match<'a>(needle: &str, candidates: &[&'a str]) -> Option<&'a str> {
    candidates
        .iter()
        .copied()
        .map(|cand| (cand, levenshtein(needle, cand)))
        .filter(|(_, dist)| *dist <= 3)
        .min_by_key(|(_, dist)| *dist)
        .map(|(cand, _)| cand)
}

fn levenshtein(a: &str, b: &str) -> usize {
    let a: Vec<char> = a.chars().collect();
    let b: Vec<char> = b.chars().collect();
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    let mut curr = vec![0; b.len() + 1];
    for (i, &ca) in a.iter().enumerate() {
        curr[0] = i + 1;
        for (j, &cb) in b.iter().enumerate() {
            let cost = usize::from(ca != cb);
            curr[j + 1] = (prev[j + 1] + 1).min(curr[j] + 1).min(prev[j] + cost);
        }
        std::mem::swap(&mut prev, &mut curr);
    }
    prev[b.len()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nodes::default_registry;

    #[test]
    fn catches_type_mismatch_and_unknown_op_statically() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "p", "op": "point", "inputs": { "x": 1.0 } },
                    { "id": "b", "op": "boxx" },
                    { "id": "s", "op": "series" }
                ],
                "wires": [
                    { "from": "p.point", "to": "s.start" }
                ]
            }"#,
        )
        .unwrap();

        let (report, _) = validate(&doc, &default_registry());
        assert!(!report.valid);
        assert!(report.issues.iter().any(|i| i.code == "UNKNOWN_OP" && i.suggestion.as_deref() == Some("did you mean 'box'?")));
        assert!(report.issues.iter().any(|i| i.code == "TYPE_MISMATCH"));
    }

    #[test]
    fn catches_cycles() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "a", "op": "math_add" },
                    { "id": "b", "op": "math_add" }
                ],
                "wires": [
                    { "from": "a.result", "to": "b.a" },
                    { "from": "b.result", "to": "a.a" }
                ]
            }"#,
        )
        .unwrap();

        let (report, _) = validate(&doc, &default_registry());
        assert!(!report.valid);
        assert!(report.issues.iter().any(|i| i.code == "GRAPH_CYCLE"));
    }

    #[test]
    fn evaluates_twisted_loft_tower() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "name": "test_tower",
                "nodes": [
                    { "id": "z", "op": "series", "inputs": { "start": 0.0, "step": 2.0, "count": 5 } },
                    { "id": "angles", "op": "series", "inputs": { "start": 0.0, "step": 15.0, "count": 5 } },
                    { "id": "centers", "op": "point" },
                    { "id": "polys", "op": "polygon", "inputs": { "radius": 3.0, "sides": 6 } },
                    { "id": "twisted", "op": "rotate_curve" },
                    { "id": "tower", "op": "loft", "inputs": { "cap": true } }
                ],
                "wires": [
                    { "from": "z.values", "to": "centers.z" },
                    { "from": "centers.point", "to": "polys.center" },
                    { "from": "polys.curve", "to": "twisted.curve" },
                    { "from": "centers.point", "to": "twisted.origin" },
                    { "from": "angles.values", "to": "twisted.angle_deg" },
                    { "from": "twisted.curve", "to": "tower.curves" }
                ],
                "outputs": ["tower.mesh"]
            }"#,
        )
        .unwrap();

        let out = evaluate(&doc, &default_registry()).unwrap();
        let mesh = out.collect_merged_mesh().unwrap();
        let stats = mesh.stats();
        assert!(stats.is_watertight);
        assert_eq!(stats.bbox.unwrap().max[2], 8.0);
    }

    #[test]
    fn omitted_outputs_falls_back_to_sink_nodes_consistently() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "name": "implicit_sink",
                "nodes": [
                    { "id": "b", "op": "box", "inputs": { "size_x": 2.0, "size_y": 2.0, "size_z": 2.0 } },
                    { "id": "moved", "op": "move_mesh", "inputs": { "vector": [1.0, 0.0, 0.0] } }
                ],
                "wires": [
                    { "from": "b.mesh", "to": "moved.mesh" }
                ]
            }"#,
        )
        .unwrap();

        let out = evaluate(&doc, &default_registry()).unwrap();
        let report = out.inspection_report(&doc);
        assert_eq!(report.outputs.len(), 1);
        assert_eq!(report.outputs[0].endpoint, "moved.mesh");
        let mesh = out.collect_merged_mesh().unwrap();
        assert_eq!(mesh.faces().len(), 12);
        assert!((mesh.bbox().unwrap().center()[0] - 1.0).abs() < 1e-9);
    }

    #[test]
    fn evaluates_only_the_nodes_declared_outputs_need() {
        // `boom` overflows when it runs, and nothing in `outputs` depends on it.
        let graph = |outputs: &str| {
            serde_json::from_str::<GraphDoc>(&format!(
                r#"{{
                    "nodes": [
                        {{ "id": "b", "op": "box", "inputs": {{ "size_x": 2.0, "size_y": 2.0, "size_z": 2.0 }} }},
                        {{ "id": "moved", "op": "move_mesh", "inputs": {{ "vector": [1.0, 0.0, 0.0] }} }},
                        {{ "id": "boom", "op": "math_mul", "inputs": {{ "a": 1e308, "b": 10.0 }} }}
                    ],
                    "wires": [{{ "from": "b.mesh", "to": "moved.mesh" }}],
                    "outputs": {outputs}
                }}"#
            ))
            .unwrap()
        };
        let reg = default_registry();

        let doc = graph(r#"["moved.mesh"]"#);
        let out = evaluate(&doc, &reg).unwrap();
        assert_eq!(out.eval_order, ["b", "moved"]);
        assert_eq!(out.skipped_nodes, ["boom"]);
        assert!(!out.values.contains_key(&("boom".to_string(), "result".to_string())));
        let report = serde_json::to_value(out.inspection_report(&doc)).unwrap();
        assert_eq!(report["skipped_nodes"], serde_json::json!(["boom"]));

        // Asking for its output (or omitting `outputs`) runs it, and the overflow is reported.
        assert!(evaluate(&graph(r#"["moved.mesh", "boom.result"]"#), &reg).is_err());
        assert!(evaluate(&graph("[]"), &reg).is_err());
    }

    #[test]
    fn line_struts_feed_multipipe_with_one_radius_per_curve() {
        let graph = |radius: &str| {
            serde_json::from_str::<GraphDoc>(&format!(
                r#"{{
                    "nodes": [
                        {{ "id": "struts", "op": "line", "inputs": {{
                            "start": [[0, 0, 0], [0, 0, 0], [0, 0, 0]],
                            "end": [[4, 0, 0], [0, 4, 0], [0, 0, 4]] }} }},
                        {{ "id": "pipes", "op": "multipipe", "inputs": {{
                            "radius": {radius}, "blend": 0.2, "voxel_size": 0.05, "smooth_iters": 0 }} }}
                    ],
                    "wires": [{{ "from": "struts.curve", "to": "pipes.curves" }}],
                    "outputs": ["pipes.mesh"]
                }}"#
            ))
            .unwrap()
        };
        let reg = default_registry();

        let out = evaluate(&graph("[0.3, 0.6, 0.9]"), &reg).unwrap();
        let mesh = out.collect_merged_mesh().unwrap();
        assert!(mesh.stats().is_watertight);
        let bbox = mesh.bbox().unwrap();
        // Each strut keeps its own radius: x strut 0.3, y strut 0.6, z strut 0.9.
        let near = |got: f64, want: f64| (got - want).abs() < 0.06;
        assert!(near(bbox.max[0], 4.3), "x strut ends at {}", bbox.max[0]);
        assert!(near(bbox.max[1], 4.6), "y strut ends at {}", bbox.max[1]);
        assert!(near(bbox.max[2], 4.9), "z strut ends at {}", bbox.max[2]);

        // One radius still thickens every curve; a list of the wrong length is an error.
        assert!(evaluate(&graph("0.3"), &reg).is_ok());
        let err = evaluate(&graph("[0.3, 0.6]"), &reg).unwrap_err().to_string();
        assert!(err.contains("2 values for 3 curves"), "{err}");

        // A zero-length line is reported instead of silently vanishing from the truss.
        let zero: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "l", "op": "line", "inputs": { "start": [1, 2, 3], "end": [1, 2, 3] } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&zero, &reg).is_err());
    }

    #[test]
    fn guards_against_huge_series_and_float_overflow() {
        let reg = default_registry();
        let huge: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "s", "op": "series", "inputs": { "count": 50000000 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&huge, &reg).is_err());

        let overflow: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "m", "op": "math_mul", "inputs": { "a": 1e308, "b": 10.0 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&overflow, &reg).is_err());
    }

    #[test]
    fn remap_rejects_non_finite_results() {
        let reg = default_registry();
        // The target range overflows to infinity, so the first value would be NaN.
        let wide_target: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "r", "op": "remap", "inputs": { "values": [0, 1, 2], "target_min": -1e308, "target_max": 1e308 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&wide_target, &reg).is_err());

        // The source range overflows to infinity, so the values would come out 0, 0, NaN.
        let wide_source: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "r", "op": "remap", "inputs": { "values": [-1e308, 0, 1e308] } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&wide_source, &reg).is_err());

        let ok: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "r", "op": "remap", "inputs": { "values": [0, 5, 10], "target_min": 0, "target_max": 1 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&ok, &reg).is_ok());
    }

    #[test]
    fn point_nodes_reject_non_finite_results() {
        let reg = default_registry();
        let offset: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "o", "op": "point_offset", "inputs": { "point": [1e308, 0, 0], "vector": [1e308, 0, 0] } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&offset, &reg).is_err());

        let distance: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "d", "op": "distance", "inputs": { "a": [1e308, 0, 0], "b": [-1e308, 0, 0] } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&distance, &reg).is_err());

        let ok: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "d", "op": "distance", "inputs": { "a": [3, 4, 0] } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&ok, &reg).is_ok());
    }

    #[test]
    fn grid_2d_rejects_non_finite_points() {
        let reg = default_registry();
        // Finite origin and spacing, but origin + ix * spacing overflows to infinity.
        let overflow_x: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "g", "op": "grid_2d", "inputs": { "origin": [1e308, 0, 0], "count_x": 2, "count_y": 1, "spacing_x": 1e308 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&overflow_x, &reg).is_err());

        let overflow_y: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "g", "op": "grid_2d", "inputs": { "origin": [0, -1e308, 0], "count_x": 1, "count_y": 3, "spacing_y": -1e308 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&overflow_y, &reg).is_err());

        let ok: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "g", "op": "grid_2d", "inputs": { "count_x": 3, "count_y": 2 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&ok, &reg).is_ok());
    }

    #[test]
    fn huge_counts_return_errors_instead_of_aborting() {
        let reg = default_registry();
        // Each of these used to request terabytes of memory and abort the process.
        let too_big = [
            r#"{ "nodes": [{ "id": "n", "op": "polygon", "inputs": { "sides": 1000000000000 } }] }"#,
            r#"{ "nodes": [{ "id": "n", "op": "cylinder", "inputs": { "segments": 1000000000000 } }] }"#,
            r#"{ "nodes": [{ "id": "n", "op": "sphere", "inputs": { "u_segments": 100000, "v_segments": 100000 } }] }"#,
            r#"{ "nodes": [{ "id": "n", "op": "sphere", "inputs": { "u_segments": 1000000000000, "v_segments": 2 } }] }"#,
            r#"{ "nodes": [{ "id": "n", "op": "space_truss_dish", "inputs": { "bays_x": 100000, "bays_y": 100000 } }] }"#,
            r#"{ "nodes": [
                { "id": "p", "op": "series", "inputs": { "count": 4 } },
                { "id": "pts", "op": "point" },
                { "id": "c", "op": "bezier_curve", "inputs": { "segments": 1000000000000 } }
            ], "wires": [
                { "from": "p.values", "to": "pts.x" },
                { "from": "pts.point", "to": "c.points" }
            ] }"#,
            r#"{ "nodes": [
                { "id": "p", "op": "series", "inputs": { "count": 4 } },
                { "id": "pts", "op": "point" },
                { "id": "c", "op": "bspline_curve", "inputs": { "segments": 1000000000000 } }
            ], "wires": [
                { "from": "p.values", "to": "pts.x" },
                { "from": "pts.point", "to": "c.points" }
            ] }"#,
        ];
        for json in too_big {
            let doc: GraphDoc = serde_json::from_str(json).unwrap();
            let err = evaluate(&doc, &reg).err().unwrap_or_else(|| panic!("expected error for {json}"));
            assert!(err.to_string().contains("safety limit") || err.to_string().contains("overflowed"), "{err}");
        }

        let ok: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "n", "op": "sphere", "inputs": { "u_segments": 24, "v_segments": 16 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&ok, &reg).is_ok());
    }

    #[test]
    fn merge_lists_keeps_other_list_when_one_side_has_no_branches() {
        let reg = default_registry();
        // `graft` of an empty series has no branches at all.
        for (a_port, b_port) in [("m.a", "m.b"), ("m.b", "m.a")] {
            let json = format!(
                r#"{{
                    "nodes": [
                        {{ "id": "empty", "op": "series", "inputs": {{ "count": 0 }} }},
                        {{ "id": "g", "op": "graft" }},
                        {{ "id": "full", "op": "series", "inputs": {{ "start": 0.0, "step": 1.0, "count": 3 }} }},
                        {{ "id": "m", "op": "merge_lists" }}
                    ],
                    "wires": [
                        {{ "from": "empty.values", "to": "g.data" }},
                        {{ "from": "g.data", "to": "{a_port}" }},
                        {{ "from": "full.values", "to": "{b_port}" }}
                    ],
                    "outputs": ["m.list"]
                }}"#
            );
            let doc: GraphDoc = serde_json::from_str(&json).unwrap();
            let out = evaluate(&doc, &reg).unwrap();
            assert_eq!(out.outputs.len(), 1);
            assert_eq!(out.outputs[0].1.item_count(), 3, "empty side wired to {a_port}");
        }
    }
}
