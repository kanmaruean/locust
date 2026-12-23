//! The graphs opened lately, for the start window and the Open Recent menu.

use std::fs;
use std::path::{Path, PathBuf};

use algo_cli::preview::{link, write_atomic};

/// Most graphs remembered.
const KEEP: usize = 10;

pub struct Recent {
    /// Where the list is kept, or `None` when there is no home folder: then it lasts as long as
    /// the app runs.
    file: Option<PathBuf>,
    /// Newest first.
    paths: Vec<PathBuf>,
}

impl Recent {
    /// The user's list, in `~/.locust/recent.json`.
    pub fn of_user() -> Self {
        Self::load(link::sessions_dir().and_then(|dir| Some(dir.parent()?.join("recent.json"))))
    }

    /// Read a list. One that is missing or broken counts as empty: it only saves a few clicks.
    pub fn load(file: Option<PathBuf>) -> Self {
        let paths = file
            .as_ref()
            .and_then(|f| fs::read(f).ok())
            .and_then(|bytes| serde_json::from_slice(&bytes).ok())
            .unwrap_or_default();
        Self { file, paths }
    }

    /// The graphs that are still there, newest first.
    pub fn existing(&self) -> Vec<PathBuf> {
        self.paths.iter().filter(|p| p.is_file()).cloned().collect()
    }

    /// Put a graph first.
    pub fn add(&mut self, path: &Path) {
        self.paths.retain(|p| p != path);
        self.paths.insert(0, path.to_path_buf());
        self.paths.truncate(KEEP);
        self.store();
    }

    pub fn clear(&mut self) {
        self.paths.clear();
        self.store();
    }

    fn store(&self) {
        let Some(file) = &self.file else { return };
        let json = serde_json::to_vec_pretty(&self.paths).unwrap_or_default();
        let stored = file
            .parent()
            .map_or(Ok(()), fs::create_dir_all)
            .and_then(|()| write_atomic(file, &json));
        if let Err(e) = stored {
            eprintln!(
                "could not remember recent graphs in '{}': {e}",
                file.display()
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_the_newest_first_once_each_and_only_what_exists() {
        let dir = std::env::temp_dir().join(format!("locust-recent-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let file = dir.join("lists").join("recent.json");
        let graph = |i: usize| dir.join(format!("{i}.json"));
        for i in 0..KEEP + 3 {
            fs::write(graph(i), "{}").unwrap();
        }
        let mut recent = Recent::load(Some(file.clone()));
        assert!(recent.existing().is_empty());
        for i in 0..KEEP + 3 {
            recent.add(&graph(i));
        }
        recent.add(&graph(KEEP));
        fs::remove_file(graph(KEEP + 1)).unwrap();

        let read = Recent::load(Some(file.clone()));
        assert_eq!(read.paths.len(), KEEP);
        assert_eq!(read.existing()[..2], [graph(KEEP), graph(KEEP + 2)]);
        assert_eq!(read.existing().len(), KEEP - 1);

        recent.clear();
        assert!(Recent::load(Some(file.clone())).paths.is_empty());
        fs::write(&file, "not json").unwrap();
        assert!(Recent::load(Some(file)).paths.is_empty());
        fs::remove_dir_all(&dir).unwrap();
    }
}
