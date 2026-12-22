use std::borrow::Cow;
use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use serde_json::Value as JsonValue;

/// Top-level declarative parametric graph document.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GraphDoc {
    #[serde(default = "default_version")]
    pub version: String,
    #[serde(default)]
    pub name: Option<String>,
    #[serde(default)]
    pub description: Option<String>,
    pub nodes: Vec<NodeSpecDoc>,
    #[serde(default)]
    pub wires: Vec<WireDoc>,
    /// Output endpoints formatted as `"node_id.port_name"`.
    #[serde(default)]
    pub outputs: Vec<String>,
    /// Optional optimization setup used by `locust optimize` (genes, objective, constraints,
    /// solver). Plain evaluation does not run it, but it is parsed with the graph, so a malformed
    /// block or an unknown key in it is a parse error for every command.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optimize: Option<crate::optimize::OptimizeSpec>,
    /// Node groups by name. A node with `"op": "group:NAME"` runs the group's own nodes, with the
    /// group's inputs and outputs as its ports. Groups can use other groups of the same graph.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub groups: BTreeMap<String, GroupDef>,
}

fn default_version() -> String {
    "0.1".to_string()
}

/// A node instance inside a declarative graph.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NodeSpecDoc {
    pub id: String,
    pub op: String,
    #[serde(default)]
    pub inputs: BTreeMap<String, JsonValue>,
    /// Where the node sits in `locust preview`'s graph editor, as `[x, y]` canvas units. Layout
    /// only: evaluation ignores it, and a node without one is placed automatically.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pos: Option<[f64; 2]>,
}

/// A set of nodes saved under a name, to use as one node any number of times.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GroupDef {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    /// The input ports, in the order they show on the node.
    #[serde(default)]
    pub inputs: Vec<GroupInput>,
    /// The output ports, in the order they show on the node.
    pub outputs: Vec<GroupOutput>,
    pub nodes: Vec<NodeSpecDoc>,
    #[serde(default)]
    pub wires: Vec<WireDoc>,
}

/// One input port of a group. Its type comes from the inner inputs it feeds, and a literal on
/// those is its default.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GroupInput {
    pub name: String,
    /// The inner inputs it feeds, as `"node_id.port_name"`.
    pub to: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
}

/// One output port of a group.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GroupOutput {
    pub name: String,
    /// The inner output it takes, as `"node_id.port_name"`.
    pub from: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
}

/// What the validator and evaluator read of one level: the graph itself, or a group's inside.
pub(crate) struct GraphView<'a> {
    pub nodes: &'a [NodeSpecDoc],
    pub wires: &'a [WireDoc],
    pub outputs: Cow<'a, [String]>,
}

impl<'a> GraphView<'a> {
    pub fn of_doc(doc: &'a GraphDoc) -> Self {
        Self {
            nodes: &doc.nodes,
            wires: &doc.wires,
            outputs: Cow::Borrowed(&doc.outputs),
        }
    }

    pub fn of_group(def: &'a GroupDef) -> Self {
        Self {
            nodes: &def.nodes,
            wires: &def.wires,
            outputs: Cow::Owned(def.outputs.iter().map(|o| o.from.clone()).collect()),
        }
    }
}

/// A directed connection from one node's output port to another node's input port.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WireDoc {
    /// Source endpoint formatted as `"node_id.port_name"`.
    pub from: String,
    /// Destination endpoint formatted as `"node_id.port_name"`.
    pub to: String,
}

/// Parsed endpoint reference `"node_id.port_name"`.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Endpoint {
    pub node_id: String,
    pub port: String,
}

impl Endpoint {
    pub fn parse(raw: &str) -> Option<Self> {
        let (node_id, port) = raw.split_once('.')?;
        if node_id.is_empty() || port.is_empty() || port.contains('.') {
            return None;
        }
        Some(Self {
            node_id: node_id.to_string(),
            port: port.to_string(),
        })
    }
}
