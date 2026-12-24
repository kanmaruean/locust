//! List and tree operators: count, reverse, sort, shift, slice, split, cull, repeat, partition,
//! cross-reference, de-duplicate and shuffle lists, and flip, simplify and trim trees.
//!
//! Every list operator works branch by branch: each branch of the `list` input is one list, and
//! its parameters come from the matching branch of each parameter input (longest-branch
//! matching, as everywhere else). A parameter takes one value per branch; the result keeps the
//! branch's path. Index and count inputs are `int` ports, so a `number` output (a math node's, say)
//! can't be wired into them directly; a `3.0` that arrives through an `any` output, such as
//! `list_item`'s, is accepted.

use std::collections::{BTreeMap, HashMap};

use algo_core::{CoreError, DataPath, DataTree, Rng, Value, ValueType};
use glam::DVec3;
use serde_json::json;

use crate::nodes::{MAX_GENERATED_ITEMS, require_bounded_count, require_finite, require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

/// A whole number from an `int` value, or from a `number` with no fraction (`3.0`).
pub(crate) fn whole(v: &Value, label: &str) -> Result<i64, CoreError> {
    match v {
        Value::Int(i) => Ok(*i),
        Value::Number(n) if n.is_finite() && n.fract() == 0.0 && n.abs() <= 9.007_199_254_740_992e15 => Ok(*n as i64),
        Value::Number(n) => Err(CoreError::InvalidParameter(format!("{label} must be a whole number, got {n}"))),
        other => Err(CoreError::TypeMismatch { expected: "int".into(), actual: other.value_type().to_string() }),
    }
}

fn param_int(slice: &[Value], label: &str) -> Result<i64, CoreError> {
    whole(single_item(slice, label)?, label)
}

fn param_bool(slice: &[Value], label: &str) -> Result<bool, CoreError> {
    single_item(slice, label)?.as_bool()
}

/// Run `f` once per matched branch of `ports` (one slice per port); it returns one list per
/// output in `outs`, placed at the branch's path.
pub(crate) fn per_branch(
    inputs: &Outputs,
    ports: &[&str],
    outs: &[&str],
    mut f: impl FnMut(&[&[Value]]) -> Result<Vec<Vec<Value>>, CoreError>,
) -> Result<Outputs, CoreError> {
    let trees: Vec<&DataTree<Value>> = ports.iter().map(|n| require_input(inputs, n)).collect::<Result<_, _>>()?;
    let mut out: Vec<DataTree<Value>> = outs.iter().map(|_| DataTree::new()).collect();
    for (path, slices) in DataTree::match_branches(&trees) {
        let lists = f(&slices)?;
        debug_assert_eq!(lists.len(), outs.len());
        for (tree, list) in out.iter_mut().zip(lists) {
            tree.insert_branch(path.clone(), list);
        }
    }
    Ok(outs.iter().map(|s| s.to_string()).zip(out).collect())
}

fn one(name: &str, tree: DataTree<Value>) -> Outputs {
    let mut out = BTreeMap::new();
    out.insert(name.to_string(), tree);
    out
}

/// `index` counted from the start, or from the end when negative, as a position in `0..len`
/// (or `None` when it falls outside without `wrap`).
fn resolve_index(index: i64, len: usize, wrap: bool) -> Option<usize> {
    let n = len as i64;
    if n == 0 {
        return None;
    }
    if wrap {
        Some(index.rem_euclid(n) as usize)
    } else if (0..n).contains(&index) {
        Some(index as usize)
    } else if (-n..0).contains(&index) {
        Some((index + n) as usize)
    } else {
        None
    }
}

const LIST_DESC: &str = "The list (each branch is one list)";

// ============================================================================
// Counting, reversing, sorting
// ============================================================================

pub(crate) struct ListLengthNode;
impl NodeOp for ListLengthNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "list_length".into(),
            category: "list".into(),
            description: "Count the items in each list branch (an empty branch counts 0).".into(),
            inputs: vec![port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC)],
            outputs: vec![out_port("length", ValueType::Int, "Number of items, one per branch")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["list"], &["length"], |s| Ok(vec![vec![Value::Int(s[0].len() as i64)]]))
    }
}

pub(crate) struct ReverseListNode;
impl NodeOp for ReverseListNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "reverse_list".into(),
            category: "list".into(),
            description: "Reverse the order of the items in each list branch.".into(),
            inputs: vec![port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC)],
            outputs: vec![out_port("list", ValueType::Any, "Reversed list")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["list"], &["list"], |s| Ok(vec![s[0].iter().rev().cloned().collect()]))
    }
}

/// What a list is sorted (or compared) by.
#[derive(Debug, Clone, PartialEq, PartialOrd)]
enum SortKey {
    Num(f64),
    Bool(bool),
    Text(String),
}

fn sort_key(v: &Value) -> Result<SortKey, CoreError> {
    Ok(match v {
        Value::Number(n) => SortKey::Num(require_finite(*n, "sort_list key")?),
        Value::Int(i) => SortKey::Num(*i as f64),
        Value::Bool(b) => SortKey::Bool(*b),
        Value::Text(t) => SortKey::Text(t.clone()),
        other => {
            return Err(CoreError::InvalidParameter(format!(
                "sort_list can sort numbers, whole numbers, true/false and text, not {}; wire numbers to sort them by into `keys` (e.g. `distance` to sort points by how far they are from a point)",
                other.value_type()
            )));
        }
    })
}

pub(crate) struct SortListNode;
impl NodeOp for SortListNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "sort_list".into(),
            category: "list".into(),
            description: "Sort each list branch from smallest to largest. Without `keys`, the items themselves are compared (numbers, whole numbers, true/false or text, all of one kind). With `keys` (one number per item), the items follow their keys, so points, curves or meshes can be sorted by a length, a distance or any other measure. Equal keys keep their order. `indices` says where each sorted item came from.".into(),
            inputs: vec![
                port("values", ValueType::Any, ParamAccess::List, None, "Items to sort"),
                optional_port("keys", ValueType::Number, ParamAccess::List, "Optional numbers to sort by, one per item (same order as `values`)"),
            ],
            outputs: vec![
                out_port("values", ValueType::Any, "Items in sorted order"),
                out_port("keys", ValueType::Any, "Sorted keys (the items themselves when no keys are given)"),
                out_port("indices", ValueType::Int, "Original position of each sorted item"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let has_keys = inputs.contains_key("keys");
        let ports: &[&str] = if has_keys { &["values", "keys"] } else { &["values"] };
        per_branch(inputs, ports, &["values", "keys", "indices"], |s| {
            let values = s[0];
            let key_values = if has_keys { s[1] } else { values };
            if key_values.len() != values.len() {
                return Err(CoreError::InvalidParameter(format!(
                    "sort_list has {} keys for {} values; give one key per value",
                    key_values.len(),
                    values.len()
                )));
            }
            let keys: Vec<SortKey> = key_values.iter().map(sort_key).collect::<Result<_, _>>()?;
            if let Some(first) = keys.first() {
                let same_kind = keys.iter().all(|k| std::mem::discriminant(k) == std::mem::discriminant(first));
                if !same_kind {
                    return Err(CoreError::InvalidParameter(
                        "sort_list can't compare items of different kinds (numbers with text or true/false); give `keys`".into(),
                    ));
                }
            }
            let mut order: Vec<usize> = (0..values.len()).collect();
            // Keys are finite and of one kind, so the order is total.
            order.sort_by(|&a, &b| keys[a].partial_cmp(&keys[b]).unwrap_or(std::cmp::Ordering::Equal));
            Ok(vec![
                order.iter().map(|&i| values[i].clone()).collect(),
                order.iter().map(|&i| key_values[i].clone()).collect(),
                order.iter().map(|&i| Value::Int(i as i64)).collect(),
            ])
        })
    }
}

// ============================================================================
// Shifting, slicing, splitting
// ============================================================================

pub(crate) struct ShiftListNode;
impl NodeOp for ShiftListNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "shift_list".into(),
            category: "list".into(),
            description: "Shift the items of each list branch by `offset` places: item `i` of the result is item `i + offset` of the list. With `wrap` the items that fall off one end come back at the other (a rotation, handy to pair each point with the next one round a closed outline); without it they are dropped and the list gets shorter.".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC),
                port("offset", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Places to shift (negative shifts the other way)"),
                port("wrap", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Bring items that fall off one end back at the other"),
            ],
            outputs: vec![out_port("list", ValueType::Any, "Shifted list")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["list", "offset", "wrap"], &["list"], |s| {
            let list = s[0];
            let offset = param_int(s[1], "shift_list offset")?;
            let wrap = param_bool(s[2], "shift_list wrap")?;
            let n = list.len() as i64;
            if n == 0 {
                return Ok(vec![Vec::new()]);
            }
            let out: Vec<Value> = if wrap {
                let k = offset.rem_euclid(n) as usize;
                list[k..].iter().chain(&list[..k]).cloned().collect()
            } else if offset >= 0 {
                list[(offset.min(n) as usize)..].to_vec()
            } else {
                list[..((n + offset).max(0) as usize)].to_vec()
            };
            Ok(vec![out])
        })
    }
}

pub(crate) struct SublistNode;
impl NodeOp for SublistNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "sublist".into(),
            category: "list".into(),
            description: "Take `count` items of each list branch from `start` on. A negative `start` counts from the end (-1 is the last item); a negative `count` takes everything to the end. A range past the end of the list is cut short.".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC),
                port("start", ValueType::Int, ParamAccess::Item, Some(json!(0)), "Index of the first item (negative counts from the end)"),
                port("count", ValueType::Int, ParamAccess::Item, Some(json!(-1)), "Number of items to take (negative: all to the end)"),
            ],
            outputs: vec![out_port("list", ValueType::Any, "Items taken")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["list", "start", "count"], &["list"], |s| {
            let list = s[0];
            let n = list.len() as i64;
            let start = param_int(s[1], "sublist start")?;
            let count = param_int(s[2], "sublist count")?;
            let from = if start < 0 { (n + start).max(0) } else { start.min(n) };
            let to = if count < 0 { n } else { from.saturating_add(count).min(n) };
            Ok(vec![list[from as usize..to as usize].to_vec()])
        })
    }
}

pub(crate) struct SplitListNode;
impl NodeOp for SplitListNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "split_list".into(),
            category: "list".into(),
            description: "Split each list branch in two at `index`: `a` holds the items before it, `b` the item at `index` and everything after. A negative `index` counts from the end (-1 puts only the last item in `b`).".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC),
                port("index", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Where `b` starts (negative counts from the end)"),
            ],
            outputs: vec![
                out_port("a", ValueType::Any, "Items before `index`"),
                out_port("b", ValueType::Any, "Items from `index` on"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["list", "index"], &["a", "b"], |s| {
            let list = s[0];
            let n = list.len() as i64;
            let index = param_int(s[1], "split_list index")?;
            let at = if index < 0 { (n + index).max(0) } else { index.min(n) } as usize;
            Ok(vec![list[..at].to_vec(), list[at..].to_vec()])
        })
    }
}

// ============================================================================
// Culling, repeating, partitioning
// ============================================================================

pub(crate) struct CullIndexNode;
impl NodeOp for CullIndexNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "cull_index".into(),
            category: "list".into(),
            description: "Remove the items at `indices` from each list branch. Negative indices count from the end. With `wrap`, indices past the end wrap round; without it they are an error.".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC),
                port("indices", ValueType::Int, ParamAccess::List, Some(json!([0])), "Positions of the items to remove"),
                port("wrap", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Wrap indices past the end round to the start"),
            ],
            outputs: vec![out_port("list", ValueType::Any, "Remaining items")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["list", "indices", "wrap"], &["list"], |s| {
            let list = s[0];
            let wrap = param_bool(s[2], "cull_index wrap")?;
            let mut drop = vec![false; list.len()];
            for v in s[1] {
                let i = whole(v, "cull_index index")?;
                if list.is_empty() {
                    continue;
                }
                let k = resolve_index(i, list.len(), wrap).ok_or_else(|| {
                    CoreError::InvalidParameter(format!(
                        "cull_index index {i} is out of bounds for a list of {} with wrap=false",
                        list.len()
                    ))
                })?;
                drop[k] = true;
            }
            Ok(vec![list.iter().zip(&drop).filter(|(_, d)| !**d).map(|(v, _)| v.clone()).collect()])
        })
    }
}

pub(crate) struct CullPatternNode;
impl NodeOp for CullPatternNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "cull_pattern".into(),
            category: "list".into(),
            description: "Keep the items of each list branch where `pattern` is true and remove the rest. A shorter pattern repeats, so the default `[true, false]` keeps every other item. Wire a comparison's `result` to keep the items that pass a test (`dispatch` gives both halves).".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC),
                port("pattern", ValueType::Bool, ParamAccess::List, Some(json!([true, false])), "True to keep, false to remove; repeated if shorter than the list"),
            ],
            outputs: vec![out_port("list", ValueType::Any, "Kept items")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["list", "pattern"], &["list"], |s| {
            let (list, pattern) = (s[0], s[1]);
            if pattern.is_empty() && !list.is_empty() {
                return Err(CoreError::InvalidParameter("cull_pattern pattern is empty".into()));
            }
            let mut out = Vec::new();
            for (i, v) in list.iter().enumerate() {
                if pattern[i % pattern.len()].as_bool()? {
                    out.push(v.clone());
                }
            }
            Ok(vec![out])
        })
    }
}

pub(crate) struct CullNthNode;
impl NodeOp for CullNthNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "cull_nth".into(),
            category: "list".into(),
            description: "Remove every `n`th item of each list branch (items n-1, 2n-1, ...): `n` = 3 keeps two items out of three.".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC),
                port("n", ValueType::Int, ParamAccess::Item, Some(json!(2)), "Remove one item in every `n` (>= 1; 1 removes them all)"),
            ],
            outputs: vec![out_port("list", ValueType::Any, "Remaining items")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["list", "n"], &["list"], |s| {
            let n = param_int(s[1], "cull_nth n")?;
            if n < 1 {
                return Err(CoreError::InvalidParameter(format!("cull_nth n must be >= 1, got {n}")));
            }
            let n = n as u64;
            Ok(vec![s[0].iter().enumerate().filter(|(i, _)| !(*i as u64 + 1).is_multiple_of(n)).map(|(_, v)| v.clone()).collect()])
        })
    }
}

pub(crate) struct RepeatListNode;
impl NodeOp for RepeatListNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "repeat_list".into(),
            category: "list".into(),
            description: "Repeat the items of each list branch, in order, until the list has `length` items (a longer list is cut to `length`).".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC),
                port("length", ValueType::Int, ParamAccess::Item, Some(json!(10)), "Length of the result (>= 0)"),
            ],
            outputs: vec![out_port("list", ValueType::Any, "Repeated list")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["list", "length"], &["list"], |s| {
            let list = s[0];
            let length = param_int(s[1], "repeat_list length")?;
            let length = usize::try_from(length)
                .map_err(|_| CoreError::InvalidParameter(format!("repeat_list length must be >= 0, got {length}")))?;
            let length = require_bounded_count(length, "repeat_list length")?;
            if list.is_empty() {
                if length > 0 {
                    return Err(CoreError::InvalidParameter("repeat_list has no items to repeat".into()));
                }
                return Ok(vec![Vec::new()]);
            }
            Ok(vec![(0..length).map(|i| list[i % list.len()].clone()).collect()])
        })
    }
}

pub(crate) struct PartitionListNode;
impl NodeOp for PartitionListNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "partition_list".into(),
            category: "list".into(),
            description: "Cut each list branch into consecutive pieces of `size` items, each in its own child branch `{path;i}`. Several sizes are used in turn and repeat (`[2, 3]` makes pieces of 2, 3, 2, 3, ...); the last piece may be shorter. Handy to turn a flat list of grid points back into rows.".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC),
                port("size", ValueType::Int, ParamAccess::List, Some(json!([2])), "Items per piece (each >= 1), used in turn"),
            ],
            outputs: vec![out_port("pieces", ValueType::Any, "One branch per piece")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let trees = [require_input(inputs, "list")?, require_input(inputs, "size")?];
        let mut out = DataTree::new();
        for (path, slices) in DataTree::match_branches(&trees) {
            let (list, sizes) = (slices[0], slices[1]);
            let sizes: Vec<usize> = sizes
                .iter()
                .map(|v| {
                    let n = whole(v, "partition_list size")?;
                    if n < 1 {
                        return Err(CoreError::InvalidParameter(format!("partition_list size must be >= 1, got {n}")));
                    }
                    Ok(n.min(MAX_GENERATED_ITEMS as i64) as usize)
                })
                .collect::<Result<_, _>>()?;
            if sizes.is_empty() {
                return Err(CoreError::InvalidParameter("partition_list size is empty".into()));
            }
            let (mut at, mut k) = (0, 0);
            while at < list.len() {
                let end = (at + sizes[k % sizes.len()]).min(list.len());
                out.insert_branch(path.child(k), list[at..end].to_vec());
                at = end;
                k += 1;
            }
        }
        Ok(one("pieces", out))
    }
}

pub(crate) struct CrossReferenceNode;
impl NodeOp for CrossReferenceNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "cross_reference".into(),
            category: "list".into(),
            description: "Pair every item of `a` with every item of `b`, branch by branch: for lists of n and m items, both outputs have n x m items, `a` repeating each item m times and `b` cycling through its list (a0 b0, a0 b1, ..., a1 b0, ...). Feed the two outputs into any item node to get all combinations, e.g. `line` between every pair of points.".into(),
            inputs: vec![
                port("a", ValueType::Any, ParamAccess::List, None, "First list"),
                port("b", ValueType::Any, ParamAccess::List, None, "Second list"),
            ],
            outputs: vec![
                out_port("a", ValueType::Any, "Items of `a`, each repeated once per item of `b`"),
                out_port("b", ValueType::Any, "Items of `b`, cycled once per item of `a`"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["a", "b"], &["a", "b"], |s| {
            let (a, b) = (s[0], s[1]);
            let total = a.len().saturating_mul(b.len());
            require_bounded_count(total, "cross_reference pairs")?;
            let mut out_a = Vec::with_capacity(total);
            let mut out_b = Vec::with_capacity(total);
            for x in a {
                for y in b {
                    out_a.push(x.clone());
                    out_b.push(y.clone());
                }
            }
            Ok(vec![out_a, out_b])
        })
    }
}

// ============================================================================
// Duplicates and shuffling
// ============================================================================

/// How `unique_list` compares an item.
enum UniqueKey {
    Num(f64),
    Point(DVec3),
    Vector(DVec3),
    Exact(Box<Value>),
}

fn unique_key(v: &Value) -> Result<UniqueKey, CoreError> {
    Ok(match v {
        Value::Number(n) => UniqueKey::Num(require_finite(*n, "unique_list value")?),
        Value::Int(i) => UniqueKey::Num(*i as f64),
        Value::Point(p) => UniqueKey::Point(*p),
        Value::Vector(p) => UniqueKey::Vector(*p),
        Value::Bool(_) | Value::Text(_) => UniqueKey::Exact(Box::new(v.clone())),
        other => {
            return Err(CoreError::InvalidParameter(format!(
                "unique_list compares numbers, whole numbers, points, vectors, true/false and text, not {}",
                other.value_type()
            )));
        }
    })
}

/// Grid cell of a coordinate for a search radius `tol` (> 0), clamped so huge values stay valid.
fn cell(x: f64, tol: f64) -> i64 {
    (x / tol).floor().clamp(-9.0e18, 9.0e18) as i64
}

pub(crate) struct UniqueListNode;
impl NodeOp for UniqueListNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "unique_list".into(),
            category: "list".into(),
            description: "Remove repeated items from each list branch, keeping the first of each. Numbers (and whole numbers) count as the same when they differ by at most `tolerance`, points and vectors when they are at most `tolerance` apart; true/false and text must match exactly. `map` gives, for every original item, the position of its kept copy in `values`, so other lists can follow.".into(),
            inputs: vec![
                port("values", ValueType::Any, ParamAccess::List, None, "Items to de-duplicate"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Largest difference (or distance) still counted as the same item (>= 0; 0 = exactly equal)"),
            ],
            outputs: vec![
                out_port("values", ValueType::Any, "Distinct items, in the order they first appear"),
                out_port("indices", ValueType::Int, "Original position of each kept item"),
                out_port("map", ValueType::Int, "For each original item, the position of its kept copy in `values`"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["values", "tolerance"], &["values", "indices", "map"], |s| {
            let values = s[0];
            let tol = require_finite(single_item(s[1], "unique_list tolerance")?.as_number()?, "unique_list tolerance")?;
            if tol < 0.0 {
                return Err(CoreError::InvalidParameter(format!("unique_list tolerance must be >= 0, got {tol}")));
            }
            let keys: Vec<UniqueKey> = values.iter().map(unique_key).collect::<Result<_, _>>()?;
            // Coordinates of numbers, points and vectors (kind 0, 1, 2), bucketed on a grid of
            // `tol` (or exact bits when tol = 0) so each item is checked against near ones only.
            let coords = |k: &UniqueKey| -> Option<(u8, DVec3)> {
                match k {
                    UniqueKey::Num(n) => Some((0, DVec3::new(*n, 0.0, 0.0))),
                    UniqueKey::Point(p) => Some((1, *p)),
                    UniqueKey::Vector(p) => Some((2, *p)),
                    UniqueKey::Exact(_) => None,
                }
            };
            let mut grid: HashMap<(u8, [i64; 3]), Vec<usize>> = HashMap::new();
            let mut exact: Vec<usize> = Vec::new();
            let mut kept: Vec<usize> = Vec::new();
            let mut map = Vec::with_capacity(values.len());
            for (i, key) in keys.iter().enumerate() {
                let found = match coords(key) {
                    Some((kind, p)) => {
                        if tol == 0.0 {
                            let bits = |x: f64| (x + 0.0).to_bits() as i64; // -0.0 == 0.0
                            let c = [bits(p.x), bits(p.y), bits(p.z)];
                            match grid.get(&(kind, c)) {
                                Some(list) => Some(list[0]),
                                None => {
                                    grid.insert((kind, c), vec![kept.len()]);
                                    None
                                }
                            }
                        } else {
                            let c = [cell(p.x, tol), cell(p.y, tol), cell(p.z, tol)];
                            let span = |a: i64| a.saturating_sub(1)..=a.saturating_add(1);
                            let zs = if kind == 0 { 0..=0 } else { span(c[2]) };
                            let ys = if kind == 0 { 0..=0 } else { span(c[1]) };
                            let mut best: Option<usize> = None;
                            for x in span(c[0]) {
                                for y in ys.clone() {
                                    for z in zs.clone() {
                                        for &u in grid.get(&(kind, [x, y, z])).into_iter().flatten() {
                                            let q = coords(&keys[kept[u]]).unwrap().1;
                                            if q.distance(p) <= tol && best.is_none_or(|b| u < b) {
                                                best = Some(u);
                                            }
                                        }
                                    }
                                }
                            }
                            if best.is_none() {
                                grid.entry((kind, c)).or_default().push(kept.len());
                            }
                            best
                        }
                    }
                    None => {
                        let UniqueKey::Exact(v) = key else { unreachable!() };
                        let hit = exact.iter().copied().find(|&u| {
                            let UniqueKey::Exact(w) = &keys[kept[u]] else { return false };
                            w == v
                        });
                        if hit.is_none() {
                            exact.push(kept.len());
                        }
                        hit
                    }
                };
                match found {
                    Some(u) => map.push(Value::Int(u as i64)),
                    None => {
                        map.push(Value::Int(kept.len() as i64));
                        kept.push(i);
                    }
                }
            }
            Ok(vec![
                kept.iter().map(|&i| values[i].clone()).collect(),
                kept.iter().map(|&i| Value::Int(i as i64)).collect(),
                map,
            ])
        })
    }
}

pub(crate) struct ShuffleListNode;
impl NodeOp for ShuffleListNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "shuffle_list".into(),
            category: "list".into(),
            description: "Put the items of each list branch in a random order. The same `seed` always gives the same order, on every run and computer; branches of the same length get the same order unless their seeds differ.".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, LIST_DESC),
                port("seed", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Random seed"),
            ],
            outputs: vec![
                out_port("list", ValueType::Any, "Shuffled list"),
                out_port("indices", ValueType::Int, "Original position of each item"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &["list", "seed"], &["list", "indices"], |s| {
            let seed = param_int(s[1], "shuffle_list seed")?;
            let mut order: Vec<usize> = (0..s[0].len()).collect();
            Rng::seeded(seed, "shuffle_list").shuffle(&mut order);
            Ok(vec![
                order.iter().map(|&i| s[0][i].clone()).collect(),
                order.iter().map(|&i| Value::Int(i as i64)).collect(),
            ])
        })
    }
}

// ============================================================================
// Trees
// ============================================================================

pub(crate) struct FlipTreeNode;
impl NodeOp for FlipTreeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "flip_tree".into(),
            category: "tree".into(),
            description: "Swap rows and columns of a tree: branch `i` of the result holds item `i` of every input branch, in branch order (rows of grid points become columns). Branches of different lengths give shorter columns where items are missing. When all input paths differ only in their last index (`{0;0}`, `{0;1}`, ...), the result keeps the shared start (`{0;i}`); otherwise it is `{i}`.".into(),
            inputs: vec![port("data", ValueType::Any, ParamAccess::Tree, None, "Input tree (each branch is a row)")],
            outputs: vec![out_port("data", ValueType::Any, "Flipped tree")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let tree = require_input(inputs, "data")?;
        let branches = tree.branches();
        let prefix = {
            let mut paths = branches.keys();
            let first = paths.next().map(|p| &p.0[..p.0.len() - 1]);
            first.filter(|f| !f.is_empty() && paths.all(|p| p.0.len() == f.len() + 1 && p.0.starts_with(f)))
        };
        let longest = branches.values().map(Vec::len).max().unwrap_or(0);
        let mut out = DataTree::new();
        for i in 0..longest {
            let column: Vec<Value> = branches.values().filter_map(|b| b.get(i).cloned()).collect();
            let path = match prefix {
                Some(p) => DataPath::new(p.to_vec()).child(i),
                None => DataPath::new(vec![i]),
            };
            out.insert_branch(path, column);
        }
        Ok(one("data", out))
    }
}

pub(crate) struct SimplifyTreeNode;
impl NodeOp for SimplifyTreeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "simplify_tree".into(),
            category: "tree".into(),
            description: "Shorten branch paths by dropping the indices every branch shares (generators and `graft` add levels such as `{0;0;3}`): when all paths have the same length, every position where all branches have the same index is removed; otherwise only the shared start is. Items and branch order stay the same; a single branch becomes `{0}`.".into(),
            inputs: vec![port("data", ValueType::Any, ParamAccess::Tree, None, "Input tree")],
            outputs: vec![out_port("data", ValueType::Any, "Tree with shorter paths")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let tree = require_input(inputs, "data")?;
        let paths: Vec<&DataPath> = tree.branches().keys().collect();
        let Some(first) = paths.first() else {
            return Ok(one("data", tree.clone()));
        };
        let depth = first.0.len();
        let new_path: Box<dyn Fn(&DataPath) -> DataPath> = if paths.iter().all(|p| p.0.len() == depth) {
            let keep: Vec<bool> = (0..depth).map(|k| paths.iter().any(|p| p.0[k] != first.0[k])).collect();
            Box::new(move |p: &DataPath| {
                DataPath::new(p.0.iter().zip(&keep).filter(|(_, k)| **k).map(|(i, _)| *i).collect())
            })
        } else {
            let min = paths.iter().map(|p| p.0.len()).min().unwrap_or(0);
            let shared = (0..min).take_while(|&k| paths.iter().all(|p| p.0[k] == first.0[k])).count();
            // Every path keeps at least one index.
            let shared = shared.min(min.saturating_sub(1));
            Box::new(move |p: &DataPath| DataPath::new(p.0[shared..].to_vec()))
        };
        let mut out = DataTree::new();
        for (path, items) in tree.branches() {
            out.insert_branch(new_path(path), items.clone());
        }
        // Distinct paths stay distinct (they differed somewhere that is kept), so no branch is lost.
        debug_assert_eq!(out.branch_count(), tree.branch_count());
        Ok(one("data", out))
    }
}

pub(crate) struct TrimTreeNode;
impl NodeOp for TrimTreeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "trim_tree".into(),
            category: "tree".into(),
            description: "Remove the last `depth` indices from every branch path, joining branches that end up with the same path (in branch order): `{0;0}`, `{0;1}`, `{1;0}` trimmed by 1 become `{0}` and `{1}`. Trimming everything gives one list, like `flatten`.".into(),
            inputs: vec![
                port("data", ValueType::Any, ParamAccess::Tree, None, "Input tree"),
                port("depth", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Path levels to remove from the end (>= 0)"),
            ],
            outputs: vec![out_port("data", ValueType::Any, "Trimmed tree")],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let tree = require_input(inputs, "data")?;
        let depth_tree = require_input(inputs, "depth")?;
        let depth_items: Vec<&Value> = depth_tree.iter_items().collect();
        let depth = match depth_items.as_slice() {
            [v] => whole(v, "trim_tree depth")?,
            _ => {
                return Err(CoreError::InvalidParameter(format!(
                    "trim_tree depth takes one value, got {}",
                    depth_items.len()
                )));
            }
        };
        if depth < 0 {
            return Err(CoreError::InvalidParameter(format!("trim_tree depth must be >= 0, got {depth}")));
        }
        let mut merged: BTreeMap<DataPath, Vec<Value>> = BTreeMap::new();
        for (path, items) in tree.branches() {
            let keep = path.0.len().saturating_sub(depth as usize);
            merged.entry(DataPath::new(path.0[..keep].to_vec())).or_default().extend(items.iter().cloned());
        }
        let mut out = DataTree::new();
        for (path, items) in merged {
            out.insert_branch(path, items);
        }
        Ok(one("data", out))
    }
}

#[cfg(test)]
mod tests {
    use crate::{GraphDoc, default_registry, evaluate};
    use algo_core::{DataPath, Value};

    fn run(json: &str) -> crate::EvalOutput {
        let doc: GraphDoc = serde_json::from_str(json).unwrap();
        evaluate(&doc, &default_registry()).unwrap()
    }

    fn run_err(json: &str) -> String {
        let doc: GraphDoc = serde_json::from_str(json).unwrap();
        match evaluate(&doc, &default_registry()) {
            Ok(_) => panic!("expected an error"),
            Err(e) => e.to_string(),
        }
    }

    fn tree(out: &crate::EvalOutput, ep: &str) -> algo_core::DataTree<Value> {
        out.outputs.iter().find(|(e, _)| e == ep).unwrap().1.clone()
    }

    fn nums(out: &crate::EvalOutput, ep: &str) -> Vec<f64> {
        tree(out, ep).iter_items().map(|v| v.as_number().unwrap()).collect()
    }

    /// A one-node graph on `series` 0..count (step 1), with extra literal inputs.
    fn on_series(op: &str, count: i64, inputs: &str, outs: &[&str]) -> crate::EvalOutput {
        let outputs: Vec<String> = outs.iter().map(|o| format!("\"n.{o}\"")).collect();
        run(&format!(
            r#"{{ "nodes": [
                {{ "id": "s", "op": "series", "inputs": {{ "count": {count} }} }},
                {{ "id": "n", "op": "{op}", "inputs": {{ {inputs} }} }}
            ],
            "wires": [ {{ "from": "s.values", "to": "n.{port}" }} ],
            "outputs": [{}] }}"#,
            outputs.join(","),
            port = if ["sort_list", "unique_list"].contains(&op) { "values" } else if op == "cross_reference" { "a" } else { "list" },
        ))
    }

    #[test]
    fn length_reverse_shift_sublist_split() {
        assert_eq!(nums(&on_series("list_length", 7, "", &["length"]), "n.length"), [7.0]);
        assert_eq!(nums(&on_series("reverse_list", 4, "", &["list"]), "n.list"), [3.0, 2.0, 1.0, 0.0]);
        assert_eq!(nums(&on_series("shift_list", 5, "", &["list"]), "n.list"), [1.0, 2.0, 3.0, 4.0, 0.0]);
        assert_eq!(nums(&on_series("shift_list", 5, r#""offset": -2"#, &["list"]), "n.list"), [3.0, 4.0, 0.0, 1.0, 2.0]);
        assert_eq!(nums(&on_series("shift_list", 5, r#""offset": 2, "wrap": false"#, &["list"]), "n.list"), [2.0, 3.0, 4.0]);
        assert_eq!(nums(&on_series("shift_list", 5, r#""offset": -2, "wrap": false"#, &["list"]), "n.list"), [0.0, 1.0, 2.0]);
        assert_eq!(nums(&on_series("shift_list", 3, r#""offset": 9, "wrap": false"#, &["list"]), "n.list"), Vec::<f64>::new());
        assert_eq!(nums(&on_series("sublist", 6, r#""start": 2, "count": 3"#, &["list"]), "n.list"), [2.0, 3.0, 4.0]);
        assert_eq!(nums(&on_series("sublist", 6, r#""start": -2"#, &["list"]), "n.list"), [4.0, 5.0]);
        assert_eq!(nums(&on_series("sublist", 6, r#""start": 4, "count": 10"#, &["list"]), "n.list"), [4.0, 5.0]);
        let out = on_series("split_list", 5, r#""index": -2"#, &["a", "b"]);
        assert_eq!(nums(&out, "n.a"), [0.0, 1.0, 2.0]);
        assert_eq!(nums(&out, "n.b"), [3.0, 4.0]);
        // A whole number that arrives as a decimal (here through an `any` wire) is fine as an
        // index; a fraction is not.
        let graph = |start: f64| {
            format!(r#"{{ "nodes": [
                {{ "id": "s", "op": "series", "inputs": {{ "count": 6 }} }},
                {{ "id": "i", "op": "list_item", "inputs": {{ "list": [{start:?}] }} }},
                {{ "id": "n", "op": "sublist", "inputs": {{ "count": 2 }} }}
            ], "wires": [ {{ "from": "s.values", "to": "n.list" }}, {{ "from": "i.item", "to": "n.start" }} ],
            "outputs": ["n.list"] }}"#)
        };
        assert_eq!(nums(&run(&graph(1.0)), "n.list"), [1.0, 2.0]);
        assert!(run_err(&graph(1.5)).contains("whole number"));
    }

    #[test]
    fn sort_by_values_and_keys() {
        let out = run(r#"{ "nodes": [
            { "id": "s", "op": "sort_list", "inputs": { "values": [3, 1.5, -2, 1.5] } },
            { "id": "k", "op": "sort_list", "inputs": { "values": [[0,0,0],[1,0,0],[2,0,0]], "keys": [5, -1, 2] } }
        ], "wires": [], "outputs": ["s.values", "s.indices", "k.values", "k.keys"] }"#);
        assert_eq!(nums(&out, "s.values"), [-2.0, 1.5, 1.5, 3.0]);
        let idx: Vec<i64> = tree(&out, "s.indices").iter_items().map(|v| v.as_int().unwrap()).collect();
        assert_eq!(idx, [2, 1, 3, 0]);
        let xs: Vec<f64> = tree(&out, "k.values").iter_items().map(|v| v.as_point().unwrap().x).collect();
        assert_eq!(xs, [1.0, 2.0, 0.0]);
        assert_eq!(nums(&out, "k.keys"), [-1.0, 2.0, 5.0]);
        let err = run_err(r#"{ "nodes": [ { "id": "s", "op": "sort_list", "inputs": { "values": [[0,0,0],[1,0,0]] } } ], "wires": [] }"#);
        assert!(err.contains("keys"), "{err}");
        let err = run_err(r#"{ "nodes": [ { "id": "s", "op": "sort_list", "inputs": { "values": [1, 2], "keys": [1] } } ], "wires": [] }"#);
        assert!(err.contains("one key per value"), "{err}");
    }

    #[test]
    fn culling_repeating_partitioning() {
        assert_eq!(nums(&on_series("cull_index", 5, r#""indices": [0, -1, 7]"#, &["list"]), "n.list"), [1.0, 3.0]);
        let err = run_err(r#"{ "nodes": [
            { "id": "s", "op": "series", "inputs": { "count": 3 } },
            { "id": "n", "op": "cull_index", "inputs": { "indices": [5], "wrap": false } }
        ], "wires": [ { "from": "s.values", "to": "n.list" } ] }"#);
        assert!(err.contains("out of bounds"), "{err}");
        assert_eq!(nums(&on_series("cull_pattern", 5, "", &["list"]), "n.list"), [0.0, 2.0, 4.0]);
        assert_eq!(nums(&on_series("cull_pattern", 5, r#""pattern": [false, true, true]"#, &["list"]), "n.list"), [1.0, 2.0, 4.0]);
        assert_eq!(nums(&on_series("cull_nth", 7, r#""n": 3"#, &["list"]), "n.list"), [0.0, 1.0, 3.0, 4.0, 6.0]);
        assert_eq!(nums(&on_series("repeat_list", 3, r#""length": 7"#, &["list"]), "n.list"), [0.0, 1.0, 2.0, 0.0, 1.0, 2.0, 0.0]);
        assert_eq!(nums(&on_series("repeat_list", 3, r#""length": 2"#, &["list"]), "n.list"), [0.0, 1.0]);
        let out = on_series("partition_list", 7, r#""size": [2, 3]"#, &["pieces"]);
        let t = tree(&out, "n.pieces");
        let sizes: Vec<(Vec<usize>, usize)> = t.branches().iter().map(|(p, v)| (p.0.clone(), v.len())).collect();
        assert_eq!(sizes, [(vec![0, 0], 2), (vec![0, 1], 3), (vec![0, 2], 2)]);
    }

    #[test]
    fn cross_reference_pairs_everything() {
        let out = run(r#"{ "nodes": [
            { "id": "c", "op": "cross_reference", "inputs": { "a": [1, 2], "b": [10, 20, 30] } }
        ], "wires": [], "outputs": ["c.a", "c.b"] }"#);
        assert_eq!(nums(&out, "c.a"), [1.0, 1.0, 1.0, 2.0, 2.0, 2.0]);
        assert_eq!(nums(&out, "c.b"), [10.0, 20.0, 30.0, 10.0, 20.0, 30.0]);
    }

    #[test]
    fn unique_with_and_without_tolerance() {
        let out = run(r#"{ "nodes": [
            { "id": "u", "op": "unique_list", "inputs": { "values": [1, 2, 1, 3, 2.0] } },
            { "id": "t", "op": "unique_list", "inputs": { "values": [[0,0,0], [0.05,0,0], [1,0,0], [0,0,0.09], [2, 0, 0]], "tolerance": 0.1 } },
            { "id": "z", "op": "unique_list", "inputs": { "values": [0.0, -0.0] } }
        ], "wires": [], "outputs": ["u.values", "u.indices", "u.map", "t.values", "t.map", "z.values"] }"#);
        assert_eq!(nums(&out, "u.values"), [1.0, 2.0, 3.0]);
        let ints = |ep: &str| -> Vec<i64> { tree(&out, ep).iter_items().map(|v| v.as_int().unwrap()).collect() };
        assert_eq!(ints("u.indices"), [0, 1, 3]);
        assert_eq!(ints("u.map"), [0, 1, 0, 2, 1]);
        assert_eq!(tree(&out, "t.values").item_count(), 3);
        assert_eq!(ints("t.map"), [0, 0, 1, 0, 2]);
        assert_eq!(tree(&out, "z.values").item_count(), 1);
    }

    #[test]
    fn unique_handles_many_points_quickly() {
        // 40,000 points on a grid, each repeated: the grid search keeps this linear.
        let out = run(r#"{ "nodes": [
            { "id": "g", "op": "grid_2d", "inputs": { "count_x": 200, "count_y": 200 } },
            { "id": "f", "op": "flatten" },
            { "id": "r", "op": "repeat_list", "inputs": { "length": 80000 } },
            { "id": "u", "op": "unique_list", "inputs": { "tolerance": 0.001 } }
        ], "wires": [
            { "from": "g.points", "to": "f.data" }, { "from": "f.data", "to": "r.list" }, { "from": "r.list", "to": "u.values" }
        ], "outputs": ["u.values"] }"#);
        assert_eq!(tree(&out, "u.values").item_count(), 40_000);
    }

    #[test]
    fn shuffle_is_seeded() {
        let a = on_series("shuffle_list", 20, r#""seed": 4"#, &["list"]);
        let b = on_series("shuffle_list", 20, r#""seed": 4"#, &["list"]);
        let c = on_series("shuffle_list", 20, r#""seed": 5"#, &["list"]);
        assert_eq!(nums(&a, "n.list"), nums(&b, "n.list"));
        assert_ne!(nums(&a, "n.list"), nums(&c, "n.list"));
        let mut sorted = nums(&a, "n.list");
        sorted.sort_by(f64::total_cmp);
        assert_eq!(sorted, (0..20).map(f64::from).collect::<Vec<_>>());
    }

    #[test]
    fn flip_simplify_trim() {
        // grid_2d gives one branch per column; flip gives rows.
        let out = run(r#"{ "nodes": [
            { "id": "g", "op": "grid_2d", "inputs": { "count_x": 3, "count_y": 2 } },
            { "id": "f", "op": "flip_tree" },
            { "id": "gr", "op": "graft" },
            { "id": "s", "op": "simplify_tree" },
            { "id": "t", "op": "trim_tree" }
        ], "wires": [
            { "from": "g.points", "to": "f.data" },
            { "from": "g.points", "to": "gr.data" },
            { "from": "gr.data", "to": "s.data" },
            { "from": "gr.data", "to": "t.data" }
        ], "outputs": ["g.points", "f.data", "gr.data", "s.data", "t.data"] }"#);
        let g = tree(&out, "g.points");
        let f = tree(&out, "f.data");
        let g_branches: Vec<&Vec<Value>> = g.branches().values().collect();
        let f_branches: Vec<&Vec<Value>> = f.branches().values().collect();
        assert_eq!(f_branches.len(), g_branches[0].len());
        for (i, row) in f_branches.iter().enumerate() {
            for (j, item) in row.iter().enumerate() {
                assert_eq!(item, &g_branches[j][i]);
            }
        }
        let gr = tree(&out, "gr.data");
        let s = tree(&out, "s.data");
        assert_eq!(s.branch_count(), gr.branch_count());
        assert!(s.branches().keys().all(|p| p.0.len() < gr.branches().keys().next().unwrap().0.len()));
        assert_eq!(s.iter_items().collect::<Vec<_>>(), gr.iter_items().collect::<Vec<_>>());
        // Trimming the graft's level puts the points back as they were.
        assert_eq!(tree(&out, "t.data"), g);
    }

    #[test]
    fn list_and_random_examples() {
        let out = run(include_str!("../../../examples/random_column_grove.json"));
        let grove = tree(&out, "grove.mesh");
        let mesh = grove.iter_items().next().unwrap().as_mesh().unwrap();
        assert_eq!(mesh.faces().len(), 40 * 12);
        let out = run(include_str!("../../../examples/twisted_ring_truss.json"));
        assert_eq!(tree(&out, "members.list").item_count(), 48);
        let truss = tree(&out, "truss.mesh");
        assert!(truss.iter_items().next().unwrap().as_mesh().unwrap().stats().is_watertight);
    }

    #[test]
    fn simplify_mixed_depths_keeps_one_index() {
        let mut t = algo_core::DataTree::new();
        t.insert_branch(DataPath::new(vec![0, 0, 1]), vec![Value::Int(1)]);
        t.insert_branch(DataPath::new(vec![0, 0, 2, 5]), vec![Value::Int(2)]);
        let mut inputs = std::collections::BTreeMap::new();
        inputs.insert("data".to_string(), t);
        let out = crate::registry::NodeOp::eval(&super::SimplifyTreeNode, &inputs).unwrap();
        let paths: Vec<Vec<usize>> = out["data"].branches().keys().map(|p| p.0.clone()).collect();
        assert_eq!(paths, [vec![1], vec![2, 5]]);
    }
}
