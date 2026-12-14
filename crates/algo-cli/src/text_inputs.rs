//! Text files passed into a graph's text inputs from outside (`--text NODE.PORT=FILE` on the CLI,
//! `text_files` in MCP tools), e.g. an EPW weather file for `weather_data`. The text is set as
//! that input's literal value for this run only; graphs written back out (by `optimize`) get the
//! input's original value again, so they do not carry the whole file.

use std::fs;
use std::path::{Path, PathBuf};

use algo_graph::{Endpoint, GraphDoc};
use serde_json::Value as JsonValue;

/// Largest text file accepted, in bytes.
const MAX_TEXT_BYTES: u64 = 64 * 1024 * 1024;

/// Original values of the inputs that were replaced, to put back into written graphs.
#[derive(Debug, Default, Clone)]
pub struct Injected {
    originals: Vec<(String, String, Option<JsonValue>)>,
}

impl Injected {
    /// Put the original values back into a graph derived from the injected one.
    pub fn restore(&self, graph: &mut GraphDoc) {
        for (node_id, port, original) in &self.originals {
            if let Some(node) = graph.nodes.iter_mut().find(|n| &n.id == node_id) {
                match original {
                    Some(v) => {
                        node.inputs.insert(port.clone(), v.clone());
                    }
                    None => {
                        node.inputs.remove(port);
                    }
                }
            }
        }
    }

    pub fn restored(&self, graph: &GraphDoc) -> GraphDoc {
        let mut g = graph.clone();
        self.restore(&mut g);
        g
    }
}

/// Parse `NODE.PORT=FILE`.
pub fn parse_spec(raw: &str) -> Result<(String, PathBuf), String> {
    let (endpoint, path) = raw
        .split_once('=')
        .ok_or_else(|| format!("--text expects NODE.PORT=FILE, got '{raw}'"))?;
    if path.is_empty() {
        return Err(format!("--text '{raw}' has no file after '='"));
    }
    Ok((endpoint.to_string(), PathBuf::from(path)))
}

/// Read each file and set it as the literal value of its `node.port` input.
pub fn inject(doc: &mut GraphDoc, specs: &[(String, PathBuf)]) -> Result<Injected, String> {
    let mut injected = Injected::default();
    for (endpoint, path) in specs {
        let ep = Endpoint::parse(endpoint)
            .ok_or_else(|| format!("'{endpoint}' is not a NODE.PORT endpoint"))?;
        let text = read_text(path)?;
        let node = doc
            .nodes
            .iter_mut()
            .find(|n| n.id == ep.node_id)
            .ok_or_else(|| format!("no node '{}' for text input '{endpoint}'", ep.node_id))?;
        let original = node.inputs.insert(ep.port.clone(), JsonValue::String(text));
        // Keep the very first original when the same input is set twice.
        if !injected.originals.iter().any(|(n, p, _)| *n == ep.node_id && *p == ep.port) {
            injected.originals.push((ep.node_id, ep.port, original));
        }
    }
    Ok(injected)
}

fn read_text(path: &Path) -> Result<String, String> {
    let meta = fs::metadata(path).map_err(|e| format!("failed to read '{}': {e}", path.display()))?;
    if meta.len() > MAX_TEXT_BYTES {
        return Err(format!("'{}' is larger than {} MB", path.display(), MAX_TEXT_BYTES / (1024 * 1024)));
    }
    let bytes = fs::read(path).map_err(|e| format!("failed to read '{}': {e}", path.display()))?;
    // Weather files are often Latin-1 (accented site names): keep going with replacement characters.
    Ok(String::from_utf8_lossy(&bytes).into_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inject_and_restore() {
        let mut doc: GraphDoc = serde_json::from_value(serde_json::json!({
            "nodes": [{"id": "d", "op": "weather_data", "inputs": {"weather": "placeholder"}}, {"id": "x", "op": "point"}]
        }))
        .unwrap();
        let dir = std::env::temp_dir().join(format!("locust_text_inputs_{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let file = dir.join("w.epw");
        fs::write(&file, b"LOCATION,Z\xfcrich\n").unwrap();
        let specs = vec![
            parse_spec(&format!("d.weather={}", file.display())).unwrap(),
            parse_spec(&format!("x.label={}", file.display())).unwrap(),
        ];
        let inj = inject(&mut doc, &specs).unwrap();
        assert!(doc.nodes[0].inputs["weather"].as_str().unwrap().starts_with("LOCATION,Z"));
        let back = inj.restored(&doc);
        assert_eq!(back.nodes[0].inputs["weather"], "placeholder");
        assert!(!back.nodes[1].inputs.contains_key("label"));

        assert!(parse_spec("d.weather").is_err());
        assert!(inject(&mut doc, &[("nope.weather".into(), file.clone())]).is_err());
        assert!(inject(&mut doc, &[("d.weather".into(), dir.join("missing.epw"))]).is_err());
        fs::remove_dir_all(&dir).unwrap();
    }
}
