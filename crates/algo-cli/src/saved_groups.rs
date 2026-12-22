//! Groups saved for use in other graphs: one JSON file per group in `~/.locust/groups` (or the
//! folder in `LOCUST_GROUPS_DIR`, e.g. one a team shares). A graph that uses a saved group gets its
//! own copy of the definition, so graphs stay complete on their own and do not change when a saved
//! group does.

use std::fs;
use std::path::{Path, PathBuf};

use algo_graph::groups::{GroupFile, is_valid_group_name, same_group};
use algo_graph::{GraphDoc, NodeMeta, NodeRegistry};
use serde_json::{Value, json};

use crate::preview::write_atomic;

pub const ENV_DIR: &str = "LOCUST_GROUPS_DIR";
/// Largest group file read.
const MAX_FILE_BYTES: u64 = 64 * 1024 * 1024;

/// The folder of saved groups.
pub fn default_dir() -> Option<PathBuf> {
    if let Some(dir) = std::env::var_os(ENV_DIR).filter(|d| !d.is_empty()) {
        return Some(PathBuf::from(dir));
    }
    let home = std::env::var_os("HOME")
        .or_else(|| std::env::var_os("USERPROFILE"))
        .filter(|h| !h.is_empty())?;
    Some(PathBuf::from(home).join(".locust").join("groups"))
}

/// [`default_dir`], or why there is none.
pub fn dir() -> Result<PathBuf, String> {
    default_dir().ok_or_else(|| format!("no home folder found; set {ENV_DIR} to a folder for saved groups"))
}

/// One saved group.
#[derive(Debug, Clone)]
pub struct Saved {
    pub path: PathBuf,
    pub file: GroupFile,
    pub meta: NodeMeta,
}

impl Saved {
    pub fn to_json(&self, with_definition: bool) -> Value {
        let mut v = json!({
            "name": self.file.group,
            "path": self.path.display().to_string(),
            "description": self.meta.description,
            "inputs": self.meta.inputs,
            "outputs": self.meta.outputs,
        });
        if with_definition {
            v["groups"] = json!(self.file.groups);
        }
        v
    }
}

/// Every saved group by name, and a note for each file that could not be used.
pub fn list(dir: &Path, registry: &NodeRegistry) -> (Vec<Saved>, Vec<String>) {
    let mut paths: Vec<PathBuf> = fs::read_dir(dir)
        .into_iter()
        .flatten()
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "json"))
        .collect();
    paths.sort();
    let mut saved = Vec::new();
    let mut notes = Vec::new();
    for path in paths {
        match read(&path, registry) {
            Ok(s) => saved.push(s),
            Err(e) => notes.push(e),
        }
    }
    (saved, notes)
}

fn read(path: &Path, registry: &NodeRegistry) -> Result<Saved, String> {
    let shown = path.display();
    let size = fs::metadata(path).map_err(|e| format!("could not read '{shown}': {e}"))?.len();
    if size > MAX_FILE_BYTES {
        return Err(format!("'{shown}' is larger than {} MB", MAX_FILE_BYTES / (1024 * 1024)));
    }
    let text = fs::read_to_string(path).map_err(|e| format!("could not read '{shown}': {e}"))?;
    let file: GroupFile = serde_json::from_str(&text).map_err(|e| format!("'{shown}' is not a saved group: {e}"))?;
    let meta = file.check(registry).map_err(|e| format!("'{shown}' has problems: {e}"))?;
    Ok(Saved { path: path.to_path_buf(), file, meta })
}

fn path_of(dir: &Path, name: &str) -> Result<PathBuf, String> {
    if !is_valid_group_name(name) {
        return Err(format!("'{name}' cannot name a group: use letters, digits, '_' and '-'"));
    }
    Ok(dir.join(format!("{name}.json")))
}

/// Read one saved group.
pub fn load(dir: &Path, name: &str, registry: &NodeRegistry) -> Result<Saved, String> {
    let path = path_of(dir, name)?;
    if !path.is_file() {
        let (saved, _) = list(dir, registry);
        let names: Vec<&str> = saved.iter().map(|s| s.file.group.as_str()).collect();
        return Err(if names.is_empty() {
            format!("no saved group '{name}': '{}' holds none", dir.display())
        } else {
            format!("no saved group '{name}'; there is {}", names.join(", "))
        });
    }
    read(&path, registry)
}

/// What [`save`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kept {
    New,
    Replaced,
    /// The same group was saved already.
    Same,
    /// Another version is saved under this name, and it was not to be replaced.
    Taken,
}

/// Save a group. One already there under the same name is only replaced when `replace` is set.
pub fn save(dir: &Path, file: &GroupFile, replace: bool, registry: &NodeRegistry) -> Result<(Kept, PathBuf), String> {
    let path = path_of(dir, &file.group)?;
    file.check(registry).map_err(|e| format!("group '{}' has problems to fix before it can be saved: {e}", file.group))?;
    let there = path.exists();
    if there {
        let same = fs::read_to_string(&path)
            .ok()
            .and_then(|t| serde_json::from_str::<GroupFile>(&t).ok())
            .is_some_and(|old| {
                old.group == file.group
                    && old.groups.len() == file.groups.len()
                    && old.groups.iter().all(|(n, def)| file.groups.get(n).is_some_and(|d| same_group(d, def)))
            });
        if same {
            return Ok((Kept::Same, path));
        }
        if !replace {
            return Ok((Kept::Taken, path));
        }
    }
    let mut text = serde_json::to_string_pretty(file).map_err(|e| e.to_string())?;
    text.push('\n');
    fs::create_dir_all(dir).map_err(|e| format!("could not make the folder '{}': {e}", dir.display()))?;
    write_atomic(&path, text.as_bytes()).map_err(|e| format!("could not write '{}': {e}", path.display()))?;
    Ok((if there { Kept::Replaced } else { Kept::New }, path))
}

/// Copy a group (with the groups inside it) into a graph's JSON text. Only the `groups` value is
/// written anew: the rest of the text stays as it is. Definitions the graph already has are kept
/// when they are the same, and replaced only with `replace`. Returns the new text and the names of
/// the definitions that were added or changed.
pub fn add_to_text(text: &str, file: &GroupFile, replace: bool) -> Result<(String, Vec<String>), String> {
    let doc: GraphDoc = serde_json::from_str(text).map_err(|e| format!("failed to parse graph JSON: {e}"))?;
    let mut groups = doc.groups;
    let mut changed = Vec::new();
    for (name, def) in &file.groups {
        match groups.get(name) {
            Some(old) if same_group(old, def) => continue,
            Some(_) if !replace => {
                return Err(format!(
                    "the graph already has another group named '{name}'; pass --replace to change every node that uses it to this version"
                ));
            }
            _ => {}
        }
        groups.insert(name.clone(), def.clone());
        changed.push(name.clone());
    }
    if changed.is_empty() {
        return Ok((text.to_string(), changed));
    }
    let pretty = serde_json::to_string_pretty(&groups).map_err(|e| e.to_string())?.replace('\n', "\n  ");
    Ok((set_top_level(text, "groups", &pretty)?, changed))
}

/// Set one key of the object a JSON text holds, keeping every other byte. `text` must be valid
/// JSON.
fn set_top_level(text: &str, key: &str, value: &str) -> Result<String, String> {
    let bytes = text.as_bytes();
    let quoted = serde_json::to_string(key).expect("a string");
    let mut depth = 0usize;
    let mut i = 0;
    // Start of the member being read at the top level, and where its value starts.
    let mut member_key: Option<(usize, usize)> = None;
    let mut value_start: Option<usize> = None;
    let mut last_value_end = None;
    let mut span = None;
    while i < bytes.len() {
        match bytes[i] {
            b'"' => {
                let start = i;
                i += 1;
                while i < bytes.len() && bytes[i] != b'"' {
                    i += if bytes[i] == b'\\' { 2 } else { 1 };
                }
                if depth == 1 && value_start.is_none() {
                    member_key = Some((start, i + 1));
                }
            }
            b':' if depth == 1 && value_start.is_none() => value_start = Some(i + 1),
            b'{' | b'[' => depth += 1,
            c @ (b',' | b'}' | b']') => {
                let closes = c != b',';
                if depth == 1 {
                    if let (Some((a, b)), Some(v)) = (member_key.take(), value_start.take()) {
                        let end = v + text[v..i].trim_end().len();
                        last_value_end = Some(end);
                        // A key may be written with escapes; compare what it means.
                        let same = serde_json::from_str::<String>(&text[a..b]).is_ok_and(|k| k == key);
                        if same {
                            let start = v + (text[v..end].len() - text[v..end].trim_start().len());
                            span = Some((start, end));
                        }
                    }
                    if closes {
                        return Ok(match (span, last_value_end) {
                            (Some((a, b)), _) => format!("{}{value}{}", &text[..a], &text[b..]),
                            (None, Some(end)) => format!("{},\n  {quoted}: {value}{}", &text[..end], &text[end..]),
                            (None, None) => format!("{}\n  {quoted}: {value}\n{}", &text[..i], &text[i..]),
                        });
                    }
                }
                if closes {
                    depth = depth.saturating_sub(1);
                }
            }
            _ => {}
        }
        i += 1;
    }
    Err("the graph is not a JSON object".into())
}

#[cfg(test)]
mod tests {
    use super::*;
    use algo_graph::{default_registry, validate};

    struct TempDir(PathBuf);
    impl TempDir {
        fn new(tag: &str) -> Self {
            let dir = std::env::temp_dir().join(format!("locust_groups_{tag}_{}", std::process::id()));
            let _ = fs::remove_dir_all(&dir);
            Self(dir)
        }
    }
    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn double(by: f64) -> GroupFile {
        serde_json::from_value(json!({
            "group": "double",
            "groups": { "double": {
                "description": "Twice a number.",
                "inputs": [{ "name": "x", "to": ["m.a"] }],
                "outputs": [{ "name": "out", "from": "m.result" }],
                "nodes": [{ "id": "m", "op": "math_mul", "inputs": { "b": by } }]
            } }
        }))
        .unwrap()
    }

    #[test]
    fn saves_lists_and_guards_a_group() {
        let dir = TempDir::new("save");
        let reg = default_registry();
        assert!(list(&dir.0, &reg).0.is_empty());
        assert!(load(&dir.0, "double", &reg).unwrap_err().contains("holds none"));
        assert_eq!(save(&dir.0, &double(2.0), false, &reg).unwrap().0, Kept::New);
        assert_eq!(save(&dir.0, &double(2.0), false, &reg).unwrap().0, Kept::Same);
        assert_eq!(save(&dir.0, &double(3.0), false, &reg).unwrap().0, Kept::Taken);
        assert_eq!(load(&dir.0, "double", &reg).unwrap().file.groups["double"].nodes[0].inputs["b"], json!(2.0));
        assert_eq!(save(&dir.0, &double(3.0), true, &reg).unwrap().0, Kept::Replaced);
        let (saved, notes) = list(&dir.0, &reg);
        assert_eq!((saved.len(), notes.len()), (1, 0));
        assert_eq!(saved[0].meta.inputs[0].name, "x");
        assert_eq!(saved[0].file.groups["double"].nodes[0].inputs["b"], json!(3.0));

        // Files that are not usable groups are named, not fatal; names cannot leave the folder.
        fs::write(dir.0.join("bad.json"), "{}").unwrap();
        assert_eq!(list(&dir.0, &reg).1.len(), 1);
        assert!(load(&dir.0, "../double", &reg).is_err());
        let mut up = double(2.0);
        up.group = "../up".into();
        assert!(save(&dir.0, &up, true, &reg).is_err());
        let mut broken = double(2.0);
        broken.groups.get_mut("double").unwrap().nodes[0].op = "gone".into();
        broken.group = "double".into();
        assert!(save(&dir.0, &broken, true, &reg).unwrap_err().contains("unknown operator"));
    }

    #[test]
    fn adds_a_group_to_a_graph_and_keeps_the_rest_of_the_text() {
        let text = "{\n  \"nodes\": [ {\"id\":\"n\", \"op\":\"group:double\"} ],\n  \"description\": \"odd } , \\\" text\",\n  \"outputs\": []\n}\n";
        let (new, changed) = add_to_text(text, &double(2.0), false).unwrap();
        assert_eq!(changed, ["double"]);
        let at = text.len() - "\n}\n".len();
        assert_eq!(&new[..at], &text[..at]);
        assert!(new.ends_with("\n}\n"));
        let doc: GraphDoc = serde_json::from_str(&new).unwrap();
        assert!(validate(&doc, &default_registry()).0.valid);

        // The same again changes nothing; another version needs to be asked for.
        assert_eq!(add_to_text(&new, &double(2.0), false).unwrap(), (new.clone(), vec![]));
        assert!(add_to_text(&new, &double(4.0), false).unwrap_err().contains("--replace"));
        let (newer, _) = add_to_text(&new, &double(4.0), true).unwrap();
        let doc: GraphDoc = serde_json::from_str(&newer).unwrap();
        assert_eq!(doc.groups["double"].nodes[0].inputs["b"], json!(4.0));
        assert_eq!(newer.matches("\"groups\"").count(), 1);
        assert_eq!(newer.replace("4.0", "2.0"), new);

        let (tiny, _) = add_to_text("{\"nodes\":[]}", &double(2.0), false).unwrap();
        assert_eq!(serde_json::from_str::<GraphDoc>(&tiny).unwrap().groups.len(), 1);
        // `groups` first, last, and a key of the same name deeper down.
        let mixed = r#"{"groups" : {} , "nodes":[{"id":"t","op":"math_add","inputs":{"groups":1}}]}"#;
        let (new, _) = add_to_text(mixed, &double(2.0), false).unwrap();
        assert!(new.ends_with(r#" , "nodes":[{"id":"t","op":"math_add","inputs":{"groups":1}}]}"#), "{new}");
    }
}
