use std::collections::BTreeMap;
use std::fmt;

use serde::{Deserialize, Serialize};

/// A Grasshopper-style branch address such as `{0}` or `{0;2;1}`.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct DataPath(pub Vec<usize>);

impl DataPath {
    pub fn root() -> Self {
        Self(vec![0])
    }

    pub fn new(indices: Vec<usize>) -> Self {
        if indices.is_empty() {
            Self::root()
        } else {
            Self(indices)
        }
    }

    pub fn child(&self, index: usize) -> Self {
        let mut next = self.0.clone();
        next.push(index);
        Self(next)
    }
}

impl fmt::Display for DataPath {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{{")?;
        for (i, idx) in self.0.iter().enumerate() {
            if i > 0 {
                write!(f, ";")?;
            }
            write!(f, "{idx}")?;
        }
        write!(f, "}}")
    }
}

/// Deterministic ordered map of branch paths to item lists, mirroring Grasshopper's DataTree.
#[derive(Debug, Clone, PartialEq)]
pub struct DataTree<T> {
    branches: BTreeMap<DataPath, Vec<T>>,
}

impl<T> Default for DataTree<T> {
    fn default() -> Self {
        Self {
            branches: BTreeMap::new(),
        }
    }
}

impl<T> DataTree<T> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn singleton(value: T) -> Self {
        let mut branches = BTreeMap::new();
        branches.insert(DataPath::root(), vec![value]);
        Self { branches }
    }

    pub fn from_list(items: Vec<T>) -> Self {
        let mut branches = BTreeMap::new();
        branches.insert(DataPath::root(), items);
        Self { branches }
    }

    pub fn insert_branch(&mut self, path: DataPath, items: Vec<T>) {
        self.branches.insert(path, items);
    }

    pub fn branches(&self) -> &BTreeMap<DataPath, Vec<T>> {
        &self.branches
    }

    pub fn branch_count(&self) -> usize {
        self.branches.len()
    }

    pub fn item_count(&self) -> usize {
        self.branches.values().map(Vec::len).sum()
    }

    pub fn is_empty(&self) -> bool {
        self.item_count() == 0
    }

    pub fn iter_items(&self) -> impl Iterator<Item = &T> {
        self.branches.values().flat_map(|items| items.iter())
    }
}

impl<T: Clone> DataTree<T> {
    /// Collapse all branches into a single root list `{0}` in deterministic path order.
    pub fn flatten(&self) -> Self {
        let items: Vec<T> = self.iter_items().cloned().collect();
        Self::from_list(items)
    }

    /// Place every item into its own child branch `{path;item_index}`.
    pub fn graft(&self) -> Self {
        let mut out = Self::new();
        for (path, items) in &self.branches {
            for (idx, item) in items.iter().enumerate() {
                out.insert_branch(path.child(idx), vec![item.clone()]);
            }
        }
        out
    }

    /// Extract branch slices aligned across multiple trees using Grasshopper's longest-branch rule.
    /// Returns `(output_path, Vec<&[T]>)` with one slice per input tree.
    pub fn match_branches<'a>(trees: &[&'a DataTree<T>]) -> Vec<(DataPath, Vec<&'a [T]>)> {
        if trees.is_empty() {
            return vec![(DataPath::root(), Vec::new())];
        }

        let branch_lists: Vec<Vec<(&DataPath, &[T])>> = trees
            .iter()
            .map(|t| {
                t.branches
                    .iter()
                    .map(|(p, items)| (p, items.as_slice()))
                    .collect()
            })
            .collect();

        if branch_lists.iter().any(Vec::is_empty) {
            return Vec::new();
        }

        let max_branches = branch_lists.iter().map(Vec::len).max().unwrap_or(0);
        // Pick the tree with the most branches (tie-break: deepest first path) for output paths.
        let path_owner = branch_lists
            .iter()
            .enumerate()
            .max_by_key(|(_, b)| (b.len(), b.first().map(|(p, _)| p.0.len()).unwrap_or(0)))
            .map(|(idx, _)| idx)
            .unwrap_or(0);

        let mut matched = Vec::with_capacity(max_branches);
        for b_idx in 0..max_branches {
            let owner_branches = &branch_lists[path_owner];
            let out_path = owner_branches[b_idx.min(owner_branches.len() - 1)]
                .0
                .clone();

            let slices = branch_lists
                .iter()
                .map(|branches| branches[b_idx.min(branches.len() - 1)].1)
                .collect();

            matched.push((out_path, slices));
        }

        matched
    }
}

/// Grasshopper-style longest-list matching across item slices within a single branch.
/// If any slice is empty, returns an empty Vec.
pub fn zip_longest<'a, T>(lists: &[&'a [T]]) -> Vec<Vec<&'a T>> {
    if lists.is_empty() {
        return vec![Vec::new()];
    }
    if lists.iter().any(|l| l.is_empty()) {
        return Vec::new();
    }

    let max_len = lists.iter().map(|l| l.len()).max().unwrap_or(0);
    let mut rows = Vec::with_capacity(max_len);
    for i in 0..max_len {
        let row = lists
            .iter()
            .map(|list| &list[i.min(list.len() - 1)])
            .collect();
        rows.push(row);
    }
    rows
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn longest_list_broadcasts_singleton() {
        let a = [1, 2, 3];
        let b = [10];
        let zipped = zip_longest(&[&a, &b]);
        assert_eq!(zipped, vec![vec![&1, &10], vec![&2, &10], vec![&3, &10]]);
    }

    #[test]
    fn longest_list_empty_short_circuits() {
        let a = [1, 2, 3];
        let empty: [i32; 0] = [];
        assert!(zip_longest(&[&a, &empty]).is_empty());
    }

    #[test]
    fn graft_and_flatten_roundtrip() {
        let tree = DataTree::from_list(vec![10, 20, 30]);
        let grafted = tree.graft();
        assert_eq!(grafted.branch_count(), 3);
        assert_eq!(grafted.item_count(), 3);
        assert_eq!(grafted.flatten(), tree);
    }

    #[test]
    fn branch_matching_broadcasts_single_branch() {
        let mut multi = DataTree::new();
        multi.insert_branch(DataPath::new(vec![0, 0]), vec![1, 2]);
        multi.insert_branch(DataPath::new(vec![0, 1]), vec![3, 4]);
        let single = DataTree::singleton(100);

        let matched = DataTree::match_branches(&[&multi, &single]);
        assert_eq!(matched.len(), 2);
        assert_eq!(matched[0].0, DataPath::new(vec![0, 0]));
        assert_eq!(matched[0].1, vec![&[1, 2][..], &[100][..]]);
        assert_eq!(matched[1].0, DataPath::new(vec![0, 1]));
        assert_eq!(matched[1].1, vec![&[3, 4][..], &[100][..]]);
    }
}
