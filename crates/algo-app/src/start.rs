//! The start window's page: new graph, open a graph, and the ones opened lately.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use crate::icon::INVADER;

const PAGE: &str = include_str!("start.html");

/// The page, listing `recent` in the order given: a click answers with the index.
pub fn page(recent: &[PathBuf]) -> String {
    let mut list = String::new();
    for (i, path) in recent.iter().enumerate() {
        let name = path.file_name().unwrap_or_default().to_string_lossy();
        let folder = short(
            path.parent().unwrap_or(path),
            std::env::home_dir().as_deref(),
        );
        let _ = write!(
            list,
            r#"<li><button type="button" data-recent="{i}"><b>{}</b><span>{}</span></button></li>"#,
            escape(&name),
            escape(&folder)
        );
    }
    let recent = if list.is_empty() {
        list
    } else {
        format!("<h2>Recent</h2><ul>{list}</ul>")
    };
    PAGE.replace("{{invader}}", &INVADER.svg(false))
        .replace("{{recent}}", &recent)
}

/// A folder as people write it, with `~` for the home folder.
fn short(folder: &Path, home: Option<&Path>) -> String {
    match home.and_then(|h| folder.strip_prefix(h).ok()) {
        Some(rest) => Path::new("~").join(rest).display().to_string(),
        None => folder.display().to_string(),
    }
}

fn escape(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// A graph with nothing in it yet.
pub fn empty_graph(name: &str) -> String {
    let doc = serde_json::json!({ "version": "0.1", "name": name, "nodes": [], "wires": [], "outputs": [] });
    serde_json::to_string_pretty(&doc).unwrap_or_default() + "\n"
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lists_recent_graphs_with_their_names_escaped() {
        let page = page(&[
            PathBuf::from("/a & b/<script>.json"),
            PathBuf::from("/c/tower.json"),
        ]);
        assert!(
            page.contains(r#"data-recent="0"><b>&lt;script&gt;.json</b><span>/a &amp; b</span>"#)
        );
        assert!(page.contains(r#"data-recent="1"><b>tower.json</b><span>/c</span>"#));
        assert!(!page.contains("{{"));
        assert!(!super::page(&[]).contains("<h2>"));
    }

    #[test]
    fn folders_in_the_home_folder_are_short() {
        let home = Some(Path::new("/Users/me"));
        let there = Path::new("~").join("graphs").display().to_string();
        assert_eq!(short(Path::new("/Users/me/graphs"), home), there);
        assert_eq!(
            short(Path::new("/Users/meg/graphs"), home),
            "/Users/meg/graphs"
        );
        assert_eq!(short(Path::new("/tmp"), None), "/tmp");
    }

    #[test]
    fn an_empty_graph_is_a_graph() {
        let doc: algo_graph::GraphDoc = serde_json::from_str(&empty_graph("A \"tower\"")).unwrap();
        assert_eq!(doc.name.as_deref(), Some("A \"tower\""));
        assert!(doc.nodes.is_empty());
    }
}
