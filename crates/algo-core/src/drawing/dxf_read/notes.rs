//! What happened to the parts of a file that didn't come in as they are.

use std::collections::BTreeMap;

/// Things counted while reading, told in a line each.
#[derive(Debug, Default)]
pub(super) struct Notes {
    /// Entities left out, by the name of their kind.
    left_out: BTreeMap<String, usize>,
    /// Whatever else happened, by how it is told: `#` stands for the count.
    counted: BTreeMap<&'static str, usize>,
    /// Names that belong to a line, each once.
    named: BTreeMap<&'static str, Vec<String>>,
    said: Vec<String>,
}

/// Names a note lists before it only counts the rest.
const MOST_NAMES: usize = 8;

impl Notes {
    pub fn left_out(&mut self, kind: &str) {
        let kind: String = kind.chars().take(40).collect();
        // A damaged file can hold any number of made-up kinds.
        let kind = if self.left_out.len() < 40 || self.left_out.contains_key(&kind) { kind } else { "others".into() };
        *self.left_out.entry(kind).or_insert(0) += 1;
    }

    /// Count something: `what` has `#` where the count goes.
    pub fn count(&mut self, what: &'static str) {
        *self.counted.entry(what).or_insert(0) += 1;
    }

    /// Something that happened to a thing with a name: `what` has `#` where the names go.
    pub fn name(&mut self, what: &'static str, name: &str) {
        let names = self.named.entry(what).or_default();
        if !names.iter().any(|n| n == name) {
            names.push(name.to_string());
        }
    }

    pub fn say(&mut self, line: String) {
        self.said.push(line);
    }

    pub fn lines(&self) -> Vec<String> {
        let mut out = self.said.clone();
        for (what, names) in &self.named {
            let mut list = names[..names.len().min(MOST_NAMES)].join(", ");
            if names.len() > MOST_NAMES {
                list += &format!(" and {} more", names.len() - MOST_NAMES);
            }
            out.push(what.replacen('#', &list, 1));
        }
        out.extend(self.counted.iter().map(|(what, n)| what.replacen('#', &n.to_string(), 1)));
        if !self.left_out.is_empty() {
            let kinds: Vec<String> = self.left_out.iter().map(|(kind, n)| format!("{kind} {n}")).collect();
            out.push(format!("left out, as Locust has no shape for them: {}", kinds.join(", ")));
        }
        out
    }
}
