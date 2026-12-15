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
