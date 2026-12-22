//! Node groups: a set of nodes saved under a name in the graph's `groups` and used as one node,
//! `"op": "group:NAME"`, as often as needed.
//!
//! A group's ports are typed from the inner ports they stand for, so the validator checks a group
//! node like any other. A run evaluates the nodes inside a group node as a level of their own (see
//! `Evaluator::eval_group`), so grouping nodes gives the same values as leaving them loose. Groups
//! can hold other groups and whole loops; a loop's body can hold groups.

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::hash::{DefaultHasher, Hash, Hasher};

use algo_core::{CoreError, DataTree, Value, ValueType};
use serde::{Deserialize, Serialize};
use serde_json::Value as JsonValue;

use crate::error::ValidationIssue;
use crate::eval::LevelPlan;
use crate::loops::{LOOP_END_OP, LOOP_START_OP, LOOP_TOKEN_PORT};
use crate::registry::{NodeMeta, NodeOp, NodeRegistry, OutputPortSpec, ParamAccess, PortSpec};
use crate::schema::{Endpoint, GraphDoc, GraphView, GroupDef};

/// What the `op` of a group node starts with.
pub const GROUP_PREFIX: &str = "group:";
/// Category of group nodes in the catalog.
pub const GROUP_CATEGORY: &str = "group";
/// Deepest that groups may hold other groups.
pub const MAX_GROUP_DEPTH: usize = 32;
/// Most nodes a graph may have with every group node counted as the nodes inside it. A few groups
/// that each use the last one twice would otherwise ask for billions of runs.
pub const MAX_EXPANDED_NODES: u64 = 100_000;
/// Longest group name, in characters.
pub const MAX_GROUP_NAME: usize = 64;

/// The group a node's `op` names, if it is a group node.
pub fn group_name(op: &str) -> Option<&str> {
    op.strip_prefix(GROUP_PREFIX)
}

/// Whether `name` can name a group: letters, digits, `_` and `-` (in any script, marks included), so
/// it also works as a file name.
pub fn is_valid_group_name(name: &str) -> bool {
    !name.is_empty()
        && name.chars().count() <= MAX_GROUP_NAME
        && name.chars().all(|c| {
            c.is_ascii_alphanumeric() || matches!(c, '_' | '-') || !(c.is_ascii() || c.is_whitespace() || c.is_control())
        })
}

/// A group's place in the registry: its ports. The evaluator runs the nodes inside itself.
struct GroupOp(NodeMeta);

impl NodeOp for GroupOp {
    fn meta(&self) -> NodeMeta {
        self.0.clone()
    }

    fn eval(
        &self,
        _inputs: &BTreeMap<String, DataTree<Value>>,
    ) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        Err(CoreError::InvalidParameter(
            "a group runs as part of the graph that defines it".into(),
        ))
    }
}

/// One input of a group, ready to run.
pub(crate) struct PlannedInput<'a> {
    pub name: &'a str,
    pub value_type: ValueType,
    pub to: Vec<Endpoint>,
}

/// A validated group, ready to run any number of times.
pub(crate) struct GroupPlan<'a> {
    pub level: LevelPlan<'a>,
    pub inputs: Vec<PlannedInput<'a>>,
    pub outputs: Vec<(&'a str, Endpoint)>,
    /// Hash of everything that affects the group's results, groups inside it included.
    pub hash: u64,
}

/// A graph's groups: the registry with their nodes added, the problems found in how they are
/// declared, and, once the graph is valid, how to run the ones it uses.
pub(crate) struct GroupScope<'a> {
    pub registry: Cow<'a, NodeRegistry>,
    pub issues: Vec<ValidationIssue>,
    pub plans: BTreeMap<&'a str, GroupPlan<'a>>,
    /// Group names, each after the groups it uses.
    order: Vec<&'a str>,
}

/// `registry` with the graph's groups added to it, so their nodes can be looked up like others.
pub fn scoped_registry<'a>(doc: &'a GraphDoc, registry: &'a NodeRegistry) -> Cow<'a, NodeRegistry> {
    GroupScope::new(doc, registry).registry
}

impl<'a> GroupScope<'a> {
    pub fn new(doc: &'a GraphDoc, registry: &'a NodeRegistry) -> Self {
        let mut scope = Self {
            registry: Cow::Borrowed(registry),
            issues: Vec::new(),
            plans: BTreeMap::new(),
            order: Vec::new(),
        };
        if doc.groups.is_empty() {
            return scope;
        }
        let mut walk = Walk {
            groups: &doc.groups,
            done: BTreeMap::new(),
            open: Vec::new(),
            order: Vec::new(),
            issues: Vec::new(),
        };
        for name in doc.groups.keys() {
            walk.visit(name);
        }
        let total = doc.nodes.iter().fold(0u64, |n, node| {
            let inside = group_name(&node.op).and_then(|g| walk.done.get(g)).map_or(0, |s| s.nodes);
            n.saturating_add(1).saturating_add(inside)
        });
        if total > MAX_EXPANDED_NODES {
            walk.issues.push(ValidationIssue {
                code: "GROUP_TOO_LARGE",
                node_id: None,
                port: None,
                message: format!(
                    "with the nodes inside its groups counted for every use, the graph has more than {MAX_EXPANDED_NODES} nodes"
                ),
                suggestion: Some("use fewer copies, or feed lists into one group node".into()),
            });
        }
        scope.order = walk.order;
        scope.issues = walk.issues;
        let mut registry = registry.clone();
        for name in &scope.order {
            let meta = group_meta(name, &doc.groups[*name], &registry, &mut scope.issues);
            registry.register(GroupOp(meta));
        }
        scope.registry = Cow::Owned(registry);
        scope
    }

    /// Make the groups the graph uses ready to run, from each group's topological order.
    pub fn plan(&mut self, doc: &'a GraphDoc, mut orders: BTreeMap<&'a str, Vec<String>>) {
        let mut used: BTreeSet<&str> = doc.nodes.iter().filter_map(|n| group_name(&n.op)).collect();
        for name in self.order.iter().rev() {
            if used.contains(name) {
                used.extend(doc.groups[*name].nodes.iter().filter_map(|n| group_name(&n.op)));
            }
        }
        for name in self.order.iter().filter(|n| used.contains(*n)) {
            let def = &doc.groups[*name];
            let meta = self.registry.get(&format!("{GROUP_PREFIX}{name}")).expect("registered").meta();
            let parse = |ep: &String| Endpoint::parse(ep).expect("validated");
            let (level, _) = LevelPlan::new(&GraphView::of_group(def), orders.remove(name).unwrap_or_default());
            let plan = GroupPlan {
                level,
                inputs: def
                    .inputs
                    .iter()
                    .zip(&meta.inputs)
                    .map(|(input, port)| PlannedInput {
                        name: &input.name,
                        value_type: port.value_type,
                        to: input.to.iter().map(parse).collect(),
                    })
                    .collect(),
                outputs: def.outputs.iter().map(|o| (o.name.as_str(), parse(&o.from))).collect(),
                hash: self.hash_of(def),
            };
            self.plans.insert(name, plan);
        }
    }

    /// Hash of what a group does. Positions and descriptions are left out, so moving a node inside
    /// a group reruns nothing.
    fn hash_of(&self, def: &GroupDef) -> u64 {
        let mut h = DefaultHasher::new();
        for node in &def.nodes {
            node.id.hash(&mut h);
            node.op.hash(&mut h);
            serde_json::to_string(&node.inputs).unwrap_or_default().hash(&mut h);
            group_name(&node.op).and_then(|g| self.plans.get(g)).map(|p| p.hash).hash(&mut h);
        }
        for wire in &def.wires {
            (&wire.from, &wire.to).hash(&mut h);
        }
        for input in &def.inputs {
            (&input.name, &input.to).hash(&mut h);
        }
        for output in &def.outputs {
            (&output.name, &output.from).hash(&mut h);
        }
        h.finish()
    }
}

/// Size of a group with the groups inside it.
#[derive(Clone, Copy, Default)]
struct Size {
    depth: usize,
    nodes: u64,
}

/// Depth-first walk over which groups use which.
struct Walk<'a> {
    groups: &'a BTreeMap<String, GroupDef>,
    done: BTreeMap<&'a str, Size>,
    /// Groups being visited, outermost first.
    open: Vec<&'a str>,
    order: Vec<&'a str>,
    issues: Vec<ValidationIssue>,
}

impl<'a> Walk<'a> {
    fn visit(&mut self, name: &'a str) -> Size {
        if let Some(size) = self.done.get(name) {
            return *size;
        }
        if let Some(at) = self.open.iter().position(|n| *n == name) {
            let mut ring: Vec<&str> = self.open[at..].to_vec();
            ring.push(name);
            self.issues.push(group_issue(
                "GROUP_RECURSION",
                name,
                None,
                format!("group '{name}' contains itself: {}", ring.join(" -> ")),
                Some("take the group node out of its own group; use a loop_start / loop_end pair to repeat steps".into()),
            ));
            return Size::default();
        }
        let too_deep = |walk: &mut Self| {
            // One report is enough: every group further out is too deep as well.
            if !walk.issues.iter().any(|i| i.code == "GROUP_TOO_DEEP") {
                walk.issues.push(group_issue(
                    "GROUP_TOO_DEEP",
                    name,
                    None,
                    format!("groups hold groups more than {MAX_GROUP_DEPTH} deep"),
                    None,
                ));
            }
        };
        if self.open.len() >= MAX_GROUP_DEPTH {
            // Not visited further, which also keeps this walk's own recursion short.
            too_deep(self);
            return Size::default();
        }
        self.open.push(name);
        let mut size = Size { depth: 1, nodes: 0 };
        for node in &self.groups[name].nodes {
            size.nodes = size.nodes.saturating_add(1);
            if let Some((inner, _)) = group_name(&node.op).and_then(|g| self.groups.get_key_value(g)) {
                let s = self.visit(inner);
                size.depth = size.depth.max(s.depth + 1);
                size.nodes = size.nodes.saturating_add(s.nodes);
            }
        }
        self.open.pop();
        if size.depth > MAX_GROUP_DEPTH {
            too_deep(self);
        }
        self.done.insert(name, size);
        self.order.push(name);
        size
    }
}

fn group_issue(
    code: &'static str,
    group: &str,
    port: Option<&str>,
    message: String,
    suggestion: Option<String>,
) -> ValidationIssue {
    ValidationIssue {
        code,
        node_id: Some(format!("{GROUP_PREFIX}{group}")),
        port: port.map(str::to_string),
        message,
        suggestion,
    }
}

/// An issue found among the nodes inside a group, named so that it can be found from outside.
pub(crate) fn issue_in_group(group: &str, issue: ValidationIssue) -> ValidationIssue {
    ValidationIssue {
        node_id: Some(match issue.node_id {
            Some(id) => format!("{GROUP_PREFIX}{group}/{id}"),
            None => format!("{GROUP_PREFIX}{group}"),
        }),
        message: format!("in group '{group}': {}", issue.message),
        ..issue
    }
}

/// The inner inputs a group's own inputs feed, as `(node_id, port)`.
pub(crate) fn driven_ports(def: &GroupDef) -> BTreeSet<(String, String)> {
    def.inputs
        .iter()
        .flat_map(|i| &i.to)
        .filter_map(|ep| Endpoint::parse(ep))
        .map(|ep| (ep.node_id, ep.port))
        .collect()
}

/// A hint for an unknown `op` that has to do with groups.
pub(crate) fn unknown_op_hint(op: &str, registry: &NodeRegistry) -> Option<String> {
    let grouped = format!("{GROUP_PREFIX}{op}");
    if registry.get(&grouped).is_some() {
        return Some(format!("did you mean '{grouped}'?"));
    }
    let name = group_name(op)?;
    let known: Vec<&str> = registry.op_names().into_iter().filter_map(group_name).collect();
    Some(if known.is_empty() {
        format!(
            "the graph has no `groups`; define '{name}' there, or copy it from your saved groups with `locust group add {name} --to GRAPH`"
        )
    } else {
        format!("groups in this graph: {}", known.join(", "))
    })
}

fn join_access(a: ParamAccess, b: ParamAccess) -> ParamAccess {
    match (a, b) {
        (ParamAccess::Tree, _) | (_, ParamAccess::Tree) => ParamAccess::Tree,
        (ParamAccess::List, _) | (_, ParamAccess::List) => ParamAccess::List,
        _ => ParamAccess::Item,
    }
}

/// The type of a port that feeds inputs of all of `types`: one of them that fits them all.
fn common_type(types: &[ValueType]) -> Option<ValueType> {
    let specific = types.iter().copied().filter(|t| *t != ValueType::Any);
    let mut candidates = specific.clone().chain(types.first().copied());
    candidates.find(|t| types.iter().all(|to| t.is_compatible_with(*to)) && (*t != ValueType::Any || specific.clone().next().is_none()))
}

/// The ports of a group node, from the inner ports they stand for. Problems go to `issues`; a
/// port with one is still listed (as `any`), so it is reported once and not at every use.
fn group_meta(name: &str, def: &GroupDef, registry: &NodeRegistry, issues: &mut Vec<ValidationIssue>) -> NodeMeta {
    let mut problem = |code, port: Option<&str>, message: String, hint: Option<String>| {
        issues.push(group_issue(code, name, port, format!("in group '{name}': {message}"), hint));
    };
    if !is_valid_group_name(name) {
        problem(
            "INVALID_GROUP_NAME",
            None,
            format!("a group's name has 1 to {MAX_GROUP_NAME} letters, digits, '_' or '-'"),
            None,
        );
    }
    let mut metas: BTreeMap<&str, NodeMeta> = BTreeMap::new();
    let mut nodes = BTreeMap::new();
    for node in &def.nodes {
        nodes.insert(node.id.as_str(), node);
        if let Some(op) = registry.get(&node.op) {
            metas.entry(node.op.as_str()).or_insert_with(|| op.meta());
        }
    }
    let wired: BTreeMap<&str, &str> = def.wires.iter().map(|w| (w.to.as_str(), w.from.as_str())).collect();
    let bad_name = |port: &str| port.is_empty() || port.contains('.');

    let mut inputs = Vec::new();
    let mut names = BTreeSet::new();
    let mut fed: BTreeMap<&str, &str> = BTreeMap::new();
    for input in &def.inputs {
        let port = input.name.as_str();
        if bad_name(port) {
            problem("INVALID_GROUP_PORT", Some(port), format!("input name '{port}' must be non-empty and cannot contain '.'"), None);
        }
        if !names.insert(port) {
            problem("DUPLICATE_GROUP_PORT", Some(port), format!("two inputs are named '{port}'"), None);
        }
        if input.to.is_empty() {
            problem(
                "GROUP_INPUT_UNUSED",
                Some(port),
                format!("input '{port}' feeds nothing"),
                Some("list the inner inputs it feeds in `to`, as 'node_id.port', or remove it".into()),
            );
        }
        let mut specs: Vec<(&PortSpec, Option<&JsonValue>)> = Vec::new();
        for raw in &input.to {
            if let Some(other) = fed.insert(raw, port) {
                problem("DUPLICATE_GROUP_TARGET", Some(port), format!("'{raw}' is fed by two inputs, '{other}' and '{port}'"), None);
            }
            if let Some(from) = wired.get(raw.as_str()) {
                problem(
                    "GROUP_INPUT_WIRED",
                    Some(port),
                    format!("input '{port}' feeds '{raw}', which is already wired from '{from}'"),
                    Some("remove the wire or the target".into()),
                );
            }
            let Some(ep) = Endpoint::parse(raw) else {
                problem("INVALID_ENDPOINT", Some(port), format!("input '{port}' feeds '{raw}'; expected 'node_id.port'"), None);
                continue;
            };
            let Some(node) = nodes.get(ep.node_id.as_str()) else {
                problem("UNKNOWN_NODE", Some(port), format!("input '{port}' feeds unknown node '{}'", ep.node_id), None);
                continue;
            };
            // An unknown operator is reported on its node.
            let Some(meta) = metas.get(node.op.as_str()) else { continue };
            if node.op == LOOP_END_OP && ep.port == LOOP_TOKEN_PORT {
                problem(
                    "LOOP_TOKEN_MISWIRED",
                    Some(port),
                    format!("'{raw}' joins a loop and cannot come from outside; a group holds a loop whole"),
                    Some("keep the loop_start and its loop_end in the same group".into()),
                );
                continue;
            }
            match meta.inputs.iter().find(|p| p.name == ep.port) {
                Some(spec) => specs.push((spec, node.inputs.get(&ep.port))),
                None => {
                    let valid: Vec<&str> = meta.inputs.iter().map(|p| p.name.as_str()).collect();
                    problem(
                        "UNKNOWN_INPUT_PORT",
                        Some(port),
                        format!("input '{port}' feeds '{raw}', but op '{}' has no such input", node.op),
                        Some(format!("valid input ports: {}", valid.join(", "))),
                    );
                }
            }
        }
        let types: Vec<ValueType> = specs.iter().map(|(p, _)| p.value_type).collect();
        let value_type = common_type(&types).unwrap_or(ValueType::Any);
        if common_type(&types).is_none() && !types.is_empty() {
            let kinds: Vec<String> = types.iter().map(ToString::to_string).collect();
            problem(
                "GROUP_INPUT_TYPE",
                Some(port),
                format!("input '{port}' feeds inputs of types that no value fits: {}", kinds.join(", ")),
                Some("make a separate input for each type".into()),
            );
        }
        // What each inner input falls back to when the group's input is left alone.
        let fallbacks: Vec<Option<&JsonValue>> = specs.iter().map(|(p, lit)| lit.or(p.default.as_ref())).collect();
        inputs.push(PortSpec {
            name: input.name.clone(),
            value_type,
            access: specs.iter().map(|(p, _)| p.access).reduce(join_access).unwrap_or(ParamAccess::Tree),
            required: specs.iter().any(|(p, lit)| p.required && lit.is_none()),
            default: match fallbacks.split_first() {
                Some((Some(first), rest)) if rest.iter().all(|f| *f == Some(*first)) => Some((*first).clone()),
                _ => None,
            },
            description: input
                .description
                .clone()
                .or_else(|| specs.first().map(|(p, _)| p.description.clone()))
                .unwrap_or_default(),
        });
    }

    let mut outputs = Vec::new();
    let mut names = BTreeSet::new();
    if def.outputs.is_empty() {
        problem(
            "GROUP_NO_OUTPUTS",
            None,
            "it has no outputs, so nothing can use it".into(),
            Some("add one to `outputs`, e.g. {\"name\": \"mesh\", \"from\": \"loft.mesh\"}".into()),
        );
    }
    for output in &def.outputs {
        let port = output.name.as_str();
        if bad_name(port) {
            problem("INVALID_GROUP_PORT", Some(port), format!("output name '{port}' must be non-empty and cannot contain '.'"), None);
        }
        if !names.insert(port) {
            problem("DUPLICATE_GROUP_PORT", Some(port), format!("two outputs are named '{port}'"), None);
        }
        // The endpoint itself is checked with the group's nodes, where it counts as an output.
        let inner = Endpoint::parse(&output.from);
        let node = inner.as_ref().and_then(|ep| nodes.get(ep.node_id.as_str()));
        if let (Some(ep), Some(node)) = (&inner, node)
            && node.op == LOOP_START_OP
            && ep.port == LOOP_TOKEN_PORT
        {
            problem(
                "LOOP_TOKEN_MISWIRED",
                Some(port),
                format!("'{}' joins a loop and cannot leave the group; a group holds a loop whole", output.from),
                Some("keep the loop_start and its loop_end in the same group".into()),
            );
        }
        let spec = inner
            .as_ref()
            .zip(node)
            .and_then(|(ep, n)| metas.get(n.op.as_str())?.outputs.iter().find(|p| p.name == ep.port));
        outputs.push(OutputPortSpec {
            name: output.name.clone(),
            value_type: spec.map_or(ValueType::Any, |s| s.value_type),
            description: output
                .description
                .clone()
                .or_else(|| spec.map(|s| s.description.clone()))
                .unwrap_or_default(),
        });
    }

    NodeMeta {
        op: format!("{GROUP_PREFIX}{name}"),
        category: GROUP_CATEGORY.into(),
        description: def
            .description
            .clone()
            .unwrap_or_else(|| match def.nodes.len() {
                1 => "A group of 1 node.".into(),
                n => format!("A group of {n} nodes."),
            }),
        inputs,
        outputs,
    }
}

/// A group on its own, as saved for use in other graphs: its definition and those of the groups it
/// uses.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GroupFile {
    #[serde(default = "group_file_version")]
    pub version: String,
    /// The group this file is for.
    pub group: String,
    /// Its definition, and those of the groups inside it.
    pub groups: BTreeMap<String, GroupDef>,
}

fn group_file_version() -> String {
    "0.1".into()
}

impl GroupFile {
    /// Take a group out of a graph, with the groups it uses.
    pub fn from_groups(groups: &BTreeMap<String, GroupDef>, name: &str) -> Result<Self, String> {
        let mut taken = BTreeMap::new();
        let mut stack = vec![name.to_string()];
        while let Some(next) = stack.pop() {
            if taken.contains_key(&next) {
                continue;
            }
            let def = groups.get(&next).ok_or_else(|| {
                let known: Vec<&str> = groups.keys().map(String::as_str).collect();
                if known.is_empty() {
                    format!("no group '{next}': the graph has no groups")
                } else {
                    format!("no group '{next}'; there is {}", known.join(", "))
                }
            })?;
            stack.extend(def.nodes.iter().filter_map(|n| group_name(&n.op)).map(str::to_string));
            taken.insert(next, def.clone());
        }
        Ok(Self {
            version: group_file_version(),
            group: name.to_string(),
            groups: taken,
        })
    }

    /// Check the definitions as a graph would, and give the group's ports.
    pub fn check(&self, registry: &NodeRegistry) -> crate::Result<NodeMeta> {
        let doc = GraphDoc {
            version: self.version.clone(),
            name: None,
            description: None,
            nodes: Vec::new(),
            wires: Vec::new(),
            outputs: Vec::new(),
            optimize: None,
            groups: self.groups.clone(),
        };
        let (report, _) = crate::eval::validate(&doc, registry);
        if !report.valid {
            return Err(crate::GraphError::Validation(report));
        }
        let scoped = scoped_registry(&doc, registry);
        scoped
            .get(&format!("{GROUP_PREFIX}{}", self.group))
            .map(|op| op.meta())
            .ok_or_else(|| {
                crate::GraphError::Validation(crate::ValidationReport {
                    valid: false,
                    issues: vec![group_issue(
                        "UNKNOWN_GROUP",
                        &self.group,
                        None,
                        format!("the file is for group '{}' but does not define it", self.group),
                        None,
                    )],
                })
            })
    }
}

/// Whether two definitions do the same and look the same (JSON equality).
pub fn same_group(a: &GroupDef, b: &GroupDef) -> bool {
    serde_json::to_value(a).ok() == serde_json::to_value(b).ok()
}

#[cfg(test)]
mod tests;
