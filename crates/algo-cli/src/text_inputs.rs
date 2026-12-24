//! Files passed into a graph's inputs from the command line: `--text NODE.PORT=FILE` for text such
//! as an EPW weather file for `weather_data`, `--file NODE.PORT=FILE` for any file, such as a mesh
//! or part for `import_mesh`, `import_step`, `import_ifc` or `import_revit` or a drawing for
//! `import_dxf` (a binary file goes in as a base64 `data:` URL),
//! and the MCP tools' `files` argument, which works like `--file`. The text is set as that input's
//! literal value for this run only, replacing a wire into the input if there is one; graphs written
//! back out (by `optimize`) get the input's original value and wire again, so they do not carry the
//! whole file.

use std::fs;

use base64::Engine;
use std::path::{Path, PathBuf};

use algo_graph::{Endpoint, GraphDoc, WireDoc};
use serde_json::Value as JsonValue;

/// Largest text file accepted, in bytes.
const MAX_TEXT_BYTES: u64 = 64 * 1024 * 1024;
/// Largest file for an import node accepted, in bytes: DXF files of whole equipment libraries run to
/// a hundred megabytes and more.
pub const MAX_FILE_BYTES: u64 = 256 * 1024 * 1024;

/// A file's bytes, unless it is bigger than `most`.
fn read_up_to(path: &Path, most: u64) -> Result<Vec<u8>, String> {
    let meta = fs::metadata(path).map_err(|e| format!("failed to read '{}': {e}", path.display()))?;
    if meta.len() > most {
        return Err(format!("'{}' is larger than {} MB", path.display(), most / (1024 * 1024)));
    }
    fs::read(path).map_err(|e| format!("failed to read '{}': {e}", path.display()))
}

/// Original values of the inputs that were replaced, to put back into written graphs.
#[derive(Debug, Default, Clone)]
pub struct Injected {
    originals: Vec<(String, String, Option<JsonValue>)>,
    /// Wires taken out because a file replaced the input they fed, with their index at removal.
    removed_wires: Vec<(usize, WireDoc)>,
}

impl Injected {
    /// Put the original values back into a graph derived from the injected one.
    pub fn restore(&self, graph: &mut GraphDoc) {
        // Put wires back in reverse order of removal, so each lands at its original index.
        for (index, wire) in self.removed_wires.iter().rev() {
            if !graph.wires.iter().any(|w| w.from == wire.from && w.to == wire.to) {
                let at = (*index).min(graph.wires.len());
                graph.wires.insert(at, wire.clone());
            }
        }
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

/// Read each file and set it as the literal value of its `node.port` input, taking out any wire
/// into that input for the run.
#[cfg(test)]
pub fn inject(doc: &mut GraphDoc, specs: &[(String, PathBuf)]) -> Result<Injected, String> {
    let loaded = load_texts(specs)?;
    inject_loaded(doc, &loaded)
}

/// Read every `NODE.PORT=FILE` file once, for graphs that are evaluated many times (the preview
/// window). Returns `(endpoint, text)` pairs for [`inject_loaded`].
pub fn load_texts(specs: &[(String, PathBuf)]) -> Result<Vec<(String, String)>, String> {
    specs
        .iter()
        .map(|(endpoint, path)| Ok((endpoint.clone(), read_text(path)?)))
        .collect()
}

/// Read the files of `--text` (as text) and `--file` (as file text) specs, in that order.
pub fn load_specs(text: &[String], file: &[String]) -> Result<Vec<(String, String)>, String> {
    let parse = |raws: &[String]| raws.iter().map(|raw| parse_spec(raw)).collect::<Result<Vec<_>, _>>();
    let mut loaded = load_texts(&parse(text)?)?;
    loaded.extend(load_files(&parse(file)?)?);
    Ok(loaded)
}

/// Read each `NODE.PORT=FILE` file as an import node's file text: a UTF-8 file as its text, any
/// other file (a binary STL) as a `data:application/octet-stream;base64,` URL.
pub fn load_files(specs: &[(String, PathBuf)]) -> Result<Vec<(String, String)>, String> {
    specs
        .iter()
        .map(|(endpoint, path)| Ok((endpoint.clone(), read_file_text(path)?)))
        .collect()
}

pub fn read_file_text(path: &Path) -> Result<String, String> {
    Ok(file_text_of(read_up_to(path, MAX_FILE_BYTES)?))
}

/// A file's bytes as an import node's file text.
pub fn file_text_of(bytes: Vec<u8>) -> String {
    match String::from_utf8(bytes) {
        Ok(text) => text,
        Err(e) => format!(
            "data:application/octet-stream;base64,{}",
            base64::engine::general_purpose::STANDARD.encode(e.into_bytes())
        ),
    }
}

/// Set already-read texts as the literal values of their `node.port` inputs, taking out any wire
/// into those inputs for the run.
pub fn inject_loaded(doc: &mut GraphDoc, texts: &[(String, String)]) -> Result<Injected, String> {
    let mut injected = Injected::default();
    for (endpoint, text) in texts {
        let ep = Endpoint::parse(endpoint)
            .ok_or_else(|| format!("'{endpoint}' is not a NODE.PORT endpoint"))?;
        let node = doc
            .nodes
            .iter_mut()
            .find(|n| n.id == ep.node_id)
            .ok_or_else(|| format!("no node '{}' for text input '{endpoint}'", ep.node_id))?;
        let original = node.inputs.insert(ep.port.clone(), JsonValue::String(text.clone()));
        while let Some(i) = doc.wires.iter().position(|w| {
            Endpoint::parse(&w.to).is_some_and(|to| to.node_id == ep.node_id && to.port == ep.port)
        }) {
            let wire = doc.wires.remove(i);
            injected.removed_wires.push((i, wire));
        }
        // Keep the very first original when the same input is set twice.
        if !injected.originals.iter().any(|(n, p, _)| *n == ep.node_id && *p == ep.port) {
            injected.originals.push((ep.node_id, ep.port, original));
        }
    }
    Ok(injected)
}

fn read_text(path: &Path) -> Result<String, String> {
    let bytes = read_up_to(path, MAX_TEXT_BYTES)?;
    // Weather files are often Latin-1 (accented site names): keep going with replacement characters.
    Ok(String::from_utf8_lossy(&bytes).into_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inject_and_restore() {
        let mut doc: GraphDoc = serde_json::from_value(serde_json::json!({
            "nodes": [
                {"id": "sky", "op": "weather_clear_sky"},
                {"id": "d", "op": "weather_data", "inputs": {"weather": "placeholder"}},
                {"id": "e", "op": "weather_data"},
                {"id": "x", "op": "point"}
            ],
            "wires": [
                {"from": "x.point", "to": "y.a"},
                {"from": "sky.weather", "to": "e.weather"},
                {"from": "x.point", "to": "y.b"}
            ]
        }))
        .unwrap();
        let dir = std::env::temp_dir().join(format!("locust_text_inputs_{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let file = dir.join("w.epw");
        fs::write(&file, b"LOCATION,Z\xfcrich\n").unwrap();
        let specs = vec![
            parse_spec(&format!("d.weather={}", file.display())).unwrap(),
            parse_spec(&format!("x.label={}", file.display())).unwrap(),
            parse_spec(&format!("e.weather={}", file.display())).unwrap(),
        ];
        let original_wires: Vec<String> = doc.wires.iter().map(|w| format!("{}>{}", w.from, w.to)).collect();
        let inj = inject(&mut doc, &specs).unwrap();
        assert!(doc.nodes[1].inputs["weather"].as_str().unwrap().starts_with("LOCATION,Z"));
        assert!(doc.nodes[2].inputs["weather"].as_str().unwrap().starts_with("LOCATION,Z"));
        assert_eq!(doc.wires.len(), 2, "the wire into e.weather is replaced by the file");
        let back = inj.restored(&doc);
        assert_eq!(back.nodes[1].inputs["weather"], "placeholder");
        assert!(!back.nodes[2].inputs.contains_key("weather"));
        assert!(!back.nodes[3].inputs.contains_key("label"));
        let wires: Vec<String> = back.wires.iter().map(|w| format!("{}>{}", w.from, w.to)).collect();
        assert_eq!(wires, original_wires);

        assert!(parse_spec("d.weather").is_err());
        assert!(inject(&mut doc, &[("nope.weather".into(), file.clone())]).is_err());
        assert!(inject(&mut doc, &[("d.weather".into(), dir.join("missing.epw"))]).is_err());
        fs::remove_dir_all(&dir).unwrap();
    }
}
