use serde_json::json;

use super::*;
use crate::{EvalCache, EvalOutput, GraphError, default_registry, evaluate, evaluate_cached, validate};

fn doc(v: JsonValue) -> GraphDoc {
    serde_json::from_value(v).unwrap()
}

fn codes(d: &GraphDoc) -> Vec<&'static str> {
    validate(d, &default_registry()).0.issues.iter().map(|i| i.code).collect()
}

fn numbers(out: &EvalOutput, ep: &str) -> Vec<f64> {
    let tree = out.outputs.iter().find(|(e, _)| e == ep).unwrap_or_else(|| panic!("no output {ep}"));
    tree.1.iter_items().map(|v| v.as_number().unwrap()).collect()
}

/// Outputs and every node value of a cached run are the same as those of a fresh one.
fn run_both(d: &GraphDoc, cache: &mut EvalCache) -> EvalOutput {
    let reg = default_registry();
    let fresh = evaluate(d, &reg).unwrap();
    let cached = evaluate_cached(d, &reg, cache).unwrap();
    assert!(fresh.outputs == cached.outputs, "cached outputs differ");
    assert!(fresh.values == cached.values, "cached node values differ");
    fresh
}

/// `x * factor + shift`, with the factor 2 inside.
fn scale_group() -> JsonValue {
    json!({
        "description": "Scale and shift numbers.",
        "inputs": [
            { "name": "x", "to": ["times.a"] },
            { "name": "factor", "to": ["times.b"], "description": "What to multiply by." },
            { "name": "shift", "to": ["plus.b"] }
        ],
        "outputs": [{ "name": "result", "from": "plus.result" }],
        "nodes": [
            { "id": "times", "op": "math_mul", "inputs": { "b": 2.0 } },
            { "id": "plus", "op": "math_add", "inputs": { "b": 0.0 } }
        ],
        "wires": [{ "from": "times.result", "to": "plus.a" }]
    })
}

fn scale_doc() -> GraphDoc {
    doc(json!({
        "groups": { "scale": scale_group() },
        "nodes": [
            { "id": "src", "op": "series", "inputs": { "start": 1.0, "step": 1.0, "count": 3 } },
            { "id": "one", "op": "group:scale", "inputs": { "shift": 10.0 } },
            { "id": "two", "op": "group:scale", "inputs": { "factor": 3.0 } }
        ],
        "wires": [
            { "from": "src.values", "to": "one.x" },
            { "from": "one.result", "to": "two.x" }
        ],
        "outputs": ["one.result", "two.result"]
    }))
}

#[test]
fn a_group_runs_once_per_node_with_its_own_inputs() {
    let out = evaluate(&scale_doc(), &default_registry()).unwrap();
    assert_eq!(numbers(&out, "one.result"), [12.0, 14.0, 16.0]);
    assert_eq!(numbers(&out, "two.result"), [36.0, 42.0, 48.0]);
    assert_eq!(out.eval_order, ["src", "one", "two"]);
}

#[test]
fn ports_take_their_type_default_and_description_from_the_nodes_inside() {
    let d = doc(json!({
        "groups": { "g": {
            "inputs": [
                { "name": "radius", "to": ["c.radius", "d.radius"], "description": "How wide." },
                { "name": "radius2", "to": ["e.radius"] },
                { "name": "n", "to": ["s.count", "times.a"] },
                { "name": "curves", "to": ["l.curves"] }
            ],
            "outputs": [{ "name": "mesh", "from": "l.mesh" }, { "name": "out", "from": "times.result" }],
            "nodes": [
                { "id": "c", "op": "polygon", "inputs": { "radius": 4.0 } },
                { "id": "d", "op": "polygon", "inputs": { "radius": 5.0 } },
                { "id": "e", "op": "polygon", "inputs": { "radius": 6.0 } },
                { "id": "s", "op": "series" },
                { "id": "times", "op": "math_mul", "inputs": { "b": 2.0 } },
                { "id": "l", "op": "loft" }
            ]
        } },
        "nodes": []
    }));
    let reg = default_registry();
    let (report, _) = validate(&d, &reg);
    assert!(report.valid, "{report}");
    let scoped = scoped_registry(&d, &reg);
    let meta = scoped.get("group:g").unwrap().meta();
    assert_eq!(meta.category, GROUP_CATEGORY);
    let port = |name: &str| meta.inputs.iter().find(|p| p.name == name).unwrap();
    // Two different values inside: optional, but there is no one default to show.
    assert_eq!((port("radius").required, port("radius").default.clone()), (false, None));
    assert_eq!(port("radius").description, "How wide.");
    assert_eq!(port("radius2").default, Some(json!(6.0)));
    assert!(!port("radius2").description.is_empty());
    // An int fits both an int and a number input; a number would not.
    assert_eq!(port("n").value_type, ValueType::Int);
    assert_eq!((port("curves").value_type, port("curves").required), (ValueType::Curve, true));
    assert_eq!(meta.outputs[0].value_type, ValueType::Mesh);
}

#[test]
fn an_input_left_alone_keeps_each_inner_value() {
    let mut d = doc(json!({
        "groups": { "g": {
            "inputs": [{ "name": "b", "to": ["p.b", "q.b"] }],
            "outputs": [{ "name": "p", "from": "p.result" }, { "name": "q", "from": "q.result" }],
            "nodes": [
                { "id": "p", "op": "math_add", "inputs": { "a": 1.0, "b": 10.0 } },
                { "id": "q", "op": "math_add", "inputs": { "a": 1.0, "b": 20.0 } }
            ]
        } },
        "nodes": [{ "id": "n", "op": "group:g" }]
    }));
    let mut cache = EvalCache::new();
    let out = run_both(&d, &mut cache);
    assert_eq!((numbers(&out, "n.p"), numbers(&out, "n.q")), (vec![11.0], vec![21.0]));
    d.nodes[0].inputs.insert("b".into(), json!(5.0));
    let out = run_both(&d, &mut cache);
    assert_eq!((numbers(&out, "n.p"), numbers(&out, "n.q")), (vec![6.0], vec![6.0]));
}

/// A group that sums 0..n with a loop inside, and uses `scale` on the total.
fn loop_doc() -> GraphDoc {
    doc(json!({
        "groups": {
            "scale": scale_group(),
            "sum_to": {
                "inputs": [{ "name": "n", "to": ["start.iterations"] }, { "name": "factor", "to": ["s.factor"] }],
                "outputs": [{ "name": "total", "from": "s.result" }],
                "nodes": [
                    { "id": "start", "op": "loop_start", "inputs": { "data_0": 0.0 } },
                    { "id": "add", "op": "math_add" },
                    { "id": "end", "op": "loop_end" },
                    { "id": "s", "op": "group:scale" }
                ],
                "wires": [
                    { "from": "start.loop", "to": "end.loop" },
                    { "from": "start.data_0", "to": "add.a" },
                    { "from": "start.iteration", "to": "add.b" },
                    { "from": "add.result", "to": "end.data_0" },
                    { "from": "end.data_0", "to": "s.x" }
                ]
            }
        },
        "nodes": [
            // The outer loop's body is a group with a loop of its own.
            { "id": "o_start", "op": "loop_start", "inputs": { "iterations": 3, "data_0": 4 } },
            { "id": "inner", "op": "group:sum_to", "inputs": { "factor": 1.0 } },
            { "id": "o_end", "op": "loop_end" },
            { "id": "after", "op": "group:sum_to", "inputs": { "n": 5 } }
        ],
        "wires": [
            { "from": "o_start.loop", "to": "o_end.loop" },
            { "from": "o_start.data_0", "to": "inner.n" },
            { "from": "inner.total", "to": "o_end.data_0" }
        ],
        "outputs": ["o_end.data_0", "after.total"]
    }))
}

#[test]
fn groups_nest_and_mix_with_loops() {
    let mut d = loop_doc();
    let mut cache = EvalCache::new();
    let out = run_both(&d, &mut cache);
    // 4 -> 0+1+2+3 = 6 -> 15 -> 105.
    assert_eq!(numbers(&out, "o_end.data_0"), [105.0]);
    assert_eq!(numbers(&out, "after.total"), [20.0]);

    // An edit two groups down reaches both uses, and only those whose input is left alone.
    let g = d.groups.get_mut("scale").unwrap();
    g.nodes[0].inputs.insert("b".into(), json!(3.0));
    let out = run_both(&d, &mut cache);
    assert_eq!(numbers(&out, "after.total"), [30.0]);
    assert_eq!(numbers(&out, "o_end.data_0"), [105.0]);
}

#[test]
fn loop_passes_inside_groups_count_towards_the_limit() {
    let mut d = loop_doc();
    d.nodes[0].inputs.insert("iterations".into(), json!(20));
    d.nodes[1].inputs.insert("n".into(), json!(9999));
    d.wires.retain(|w| w.to != "inner.n");
    // Feed the outer loop's data in elsewhere so `inner` stays in its body.
    d.nodes[1].inputs.remove("factor");
    d.wires.push(crate::WireDoc { from: "o_start.data_0".into(), to: "inner.factor".into() });
    d.nodes[0].inputs.insert("data_0".into(), json!(0.0));
    let err = evaluate(&d, &default_registry()).unwrap_err().to_string();
    assert!(err.contains("passes in total"), "{err}");
}

#[test]
fn the_cache_reruns_only_what_an_edit_changes_inside_a_group() {
    let mut d = scale_doc();
    let mut cache = EvalCache::new();
    run_both(&d, &mut cache);
    run_both(&d, &mut cache);
    assert!(cache.ran().is_empty());

    // Another shift leaves the multiplication inside alone.
    d.nodes[2].inputs.insert("shift".into(), json!(1.0));
    run_both(&d, &mut cache);
    assert_eq!(cache.ran(), ["two"]);
    assert_eq!(cache.inside["two"].ran(), ["plus"]);
    assert_eq!(cache.inside["two"].reused(), ["times"]);

    // Layout and descriptions rerun nothing.
    let g = d.groups.get_mut("scale").unwrap();
    g.nodes[0].pos = Some([5.0, 5.0]);
    g.description = Some("Other words.".into());
    run_both(&d, &mut cache);
    assert!(cache.ran().is_empty());

    // An edit inside the group reruns every node that uses it.
    d.groups.get_mut("scale").unwrap().nodes[1].op = "math_sub".into();
    let out = run_both(&d, &mut cache);
    assert_eq!(cache.ran(), ["one", "two"]);
    assert_eq!(numbers(&out, "one.result"), [-8.0, -6.0, -4.0]);

    // Values inside can be read, by path, for the preview.
    let (tree, sig) = cache.output_inside("one/times", "result").unwrap();
    assert_eq!(tree.iter_items().map(|v| v.as_number().unwrap()).collect::<Vec<_>>(), [2.0, 4.0, 6.0]);
    let (_, other) = cache.output_inside("two/times", "result").unwrap();
    assert_ne!(sig, other);
    assert!(cache.output_inside("one/nothing", "result").is_none());
    assert!(cache.output_inside("one", "result").is_none());

    // The same id now runs another group, then no group at all.
    d.groups.insert("other".into(), serde_json::from_value(json!({
        "inputs": [{ "name": "x", "to": ["times.b"] }],
        "outputs": [{ "name": "result", "from": "times.result" }],
        "nodes": [{ "id": "times", "op": "math_sub", "inputs": { "a": 100.0 } }]
    })).unwrap());
    d.nodes[1] = serde_json::from_value(json!({ "id": "one", "op": "group:other" })).unwrap();
    let out = run_both(&d, &mut cache);
    assert_eq!(numbers(&out, "one.result"), [99.0, 98.0, 97.0]);
    d.nodes[1] = serde_json::from_value(json!({ "id": "one", "op": "math_abs" })).unwrap();
    d.wires[0].to = "one.value".into();
    run_both(&d, &mut cache);
    assert!(!cache.inside.contains_key("one"));
}

#[test]
fn a_type_change_inside_reruns_with_the_new_type() {
    // The same JSON literal, 2, is an int for an `any` input and a number once the group's input
    // feeds a number input too.
    let mut d = doc(json!({
        "groups": { "g": {
            "inputs": [{ "name": "n", "to": ["r.list"] }],
            "outputs": [{ "name": "out", "from": "r.list" }],
            "nodes": [{ "id": "r", "op": "reverse_list" }, { "id": "m", "op": "math_add" }]
        } },
        "nodes": [{ "id": "n", "op": "group:g", "inputs": { "n": 2 } }]
    }));
    let mut cache = EvalCache::new();
    let kind = |out: &EvalOutput| out.outputs[0].1.iter_items().next().unwrap().value_type();
    assert_eq!(kind(&run_both(&d, &mut cache)), ValueType::Int);
    d.groups.get_mut("g").unwrap().inputs[0].to.push("m.a".into());
    assert_eq!(kind(&run_both(&d, &mut cache)), ValueType::Number);
}

#[test]
fn errors_name_the_node_inside() {
    let mut d = scale_doc();
    d.groups.get_mut("scale").unwrap().nodes[0].op = "math_div".into();
    d.nodes[2].inputs.insert("factor".into(), json!(0.0));
    match evaluate(&d, &default_registry()).unwrap_err() {
        GraphError::Eval { node_id, op, .. } => assert_eq!((node_id.as_str(), op.as_str()), ("two/times", "math_div")),
        other => panic!("{other}"),
    }
    // A failed run leaves the cache usable.
    let mut cache = EvalCache::new();
    assert!(evaluate_cached(&d, &default_registry(), &mut cache).is_err());
    d.nodes[2].inputs.insert("factor".into(), json!(2.0));
    run_both(&d, &mut cache);
}

#[test]
fn mistakes_in_groups_are_validation_errors() {
    let broken = |edit: &dyn Fn(&mut GraphDoc)| {
        let mut d = scale_doc();
        edit(&mut d);
        codes(&d)
    };
    let input = |name: &str, to: &[&str]| crate::GroupInput {
        name: name.into(),
        to: to.iter().map(|t| t.to_string()).collect(),
        description: None,
    };
    let scale = |d: &mut GraphDoc, f: &dyn Fn(&mut GroupDef)| f(d.groups.get_mut("scale").unwrap());
    type Edit<'e> = &'e dyn Fn(&mut GraphDoc);
    let cases: [(&str, Edit); 14] = [
        ("GROUP_INPUT_WIRED", &|d| scale(d, &|g| g.inputs.push(input("y", &["plus.a"])))),
        ("DUPLICATE_GROUP_TARGET", &|d| scale(d, &|g| g.inputs.push(input("y", &["times.a"])))),
        ("DUPLICATE_GROUP_PORT", &|d| scale(d, &|g| g.inputs[2].name = "x".into())),
        ("INVALID_GROUP_PORT", &|d| scale(d, &|g| g.inputs[2].name = "a.b".into())),
        ("GROUP_INPUT_UNUSED", &|d| scale(d, &|g| g.inputs[2].to.clear())),
        ("UNKNOWN_NODE", &|d| scale(d, &|g| g.inputs[2].to = vec!["gone.b".into()])),
        ("INVALID_ENDPOINT", &|d| scale(d, &|g| g.inputs[2].to = vec!["plus".into()])),
        ("GROUP_NO_OUTPUTS", &|d| scale(d, &|g| g.outputs.clear())),
        ("UNKNOWN_OUTPUT_NODE", &|d| scale(d, &|g| g.outputs[0].from = "gone.result".into())),
        ("UNKNOWN_OP", &|d| scale(d, &|g| g.nodes[0].op = "math_mull".into())),
        ("GROUP_RECURSION", &|d| scale(d, &|g| g.nodes[0].op = "group:scale".into())),
        ("UNKNOWN_INPUT_PORT", &|d| {
            d.nodes[1].inputs.insert("speed".into(), json!(1));
        }),
        ("MISSING_REQUIRED_INPUT", &|d| scale(d, &|g| {
            g.nodes.push(serde_json::from_value(json!({ "id": "abs", "op": "math_abs" })).unwrap());
            g.inputs.push(input("size", &["abs.value"]));
        })),
        ("INVALID_GROUP_NAME", &|d| {
            let g = d.groups["scale"].clone();
            d.groups.insert("../up".into(), g);
        }),
    ];
    for (code, edit) in cases {
        let found = broken(edit);
        assert!(found.contains(&code), "expected {code}, got {found:?}");
    }

    // Issues say which group, in a form the preview can follow, and op names get hints.
    let mut d = scale_doc();
    d.groups.get_mut("scale").unwrap().nodes[0].op = "math_mull".into();
    d.nodes[1].op = "scale".into();
    d.nodes[2].op = "group:scala".into();
    let issues = validate(&d, &default_registry()).0.issues;
    let hint = |id: &str| {
        let i = issues.iter().find(|i| i.code == "UNKNOWN_OP" && i.node_id.as_deref() == Some(id));
        i.and_then(|i| i.suggestion.clone()).unwrap_or_else(|| panic!("no issue for {id}: {issues:?}"))
    };
    assert_eq!(hint("group:scale/times"), "did you mean 'math_mul'?");
    assert_eq!(hint("one"), "did you mean 'group:scale'?");
    assert_eq!(hint("two"), "groups in this graph: scale");
}

#[test]
fn a_loop_cannot_be_split_by_a_group() {
    let d = doc(json!({
        "groups": { "half": {
            "inputs": [{ "name": "loop", "to": ["end.loop"] }],
            "outputs": [{ "name": "data", "from": "end.data_0" }],
            "nodes": [{ "id": "end", "op": "loop_end" }]
        }, "first": {
            "outputs": [{ "name": "loop", "from": "start.loop" }],
            "nodes": [{ "id": "start", "op": "loop_start", "inputs": { "iterations": 2 } }]
        } },
        "nodes": [{ "id": "a", "op": "group:first" }, { "id": "b", "op": "group:half" }],
        "wires": [{ "from": "a.loop", "to": "b.loop" }]
    }));
    let found = codes(&d);
    assert!(found.iter().filter(|c| **c == "LOOP_TOKEN_MISWIRED").count() >= 2, "{found:?}");
}

#[test]
fn deep_and_exploding_groups_are_refused_quickly() {
    // Each group uses the one before it twice: 2^40 nodes.
    let chain = |n: usize, uses: usize| {
        let mut groups = serde_json::Map::new();
        groups.insert("g000".into(), json!({
            "outputs": [{ "name": "out", "from": "n.result" }],
            "nodes": [{ "id": "n", "op": "math_add", "inputs": { "a": 1.0, "b": 1.0 } }]
        }));
        for k in 1..n {
            let nodes: Vec<_> = (0..uses).map(|u| json!({ "id": format!("n{u}"), "op": format!("group:g{:03}", k - 1) })).collect();
            groups.insert(format!("g{k:03}"), json!({ "outputs": [{ "name": "out", "from": "n0.out" }], "nodes": nodes }));
        }
        doc(json!({ "groups": groups, "nodes": [{ "id": "top", "op": format!("group:g{:03}", n - 1) }] }))
    };
    assert_eq!(codes(&chain(30, 2)), ["GROUP_TOO_LARGE"]);
    assert_eq!(codes(&chain(400, 1)), ["GROUP_TOO_DEEP"]);
    assert!(codes(&chain(MAX_GROUP_DEPTH, 1)).is_empty());
    assert_eq!(numbers(&evaluate(&chain(MAX_GROUP_DEPTH, 1), &default_registry()).unwrap(), "top.out"), [2.0]);
}

#[test]
fn group_inputs_and_outputs_can_be_optimized() {
    let mut d = scale_doc();
    d.outputs.clear();
    let spec = serde_json::from_value(json!({
        "genes": [{ "input": "two.factor", "min": 0.0, "max": 5.0 }],
        "objective": { "output": "two.result", "reduce": "max", "goal": "maximize" },
        "solver": { "population": 8, "generations": 12 }
    }))
    .unwrap();
    // The start value comes from inside the group when the node does not set its own.
    d.nodes[2].inputs.clear();
    let out = crate::optimize(&d, &spec, &default_registry()).unwrap();
    assert!((out.report.initial.genes[0].value - 2.0).abs() < 1e-12);
    assert!(out.best_graph.nodes[2].inputs["factor"].as_f64().unwrap() > 4.9);
    assert!(out.best_graph.groups.contains_key("scale"));
}

#[test]
fn graphs_without_groups_read_and_write_as_before() {
    let d: GraphDoc = serde_json::from_str(include_str!("../../../../examples/twisted_tower.json")).unwrap();
    assert!(!serde_json::to_string(&d).unwrap().contains("\"groups\""));
    assert!(matches!(scoped_registry(&d, &default_registry()), Cow::Borrowed(_)));
}

#[test]
fn a_group_file_holds_the_groups_inside_it() {
    let d = loop_doc();
    let file = GroupFile::from_groups(&d.groups, "sum_to").unwrap();
    assert_eq!(file.groups.keys().collect::<Vec<_>>(), ["scale", "sum_to"]);
    assert_eq!(GroupFile::from_groups(&d.groups, "scale").unwrap().groups.len(), 1);
    let meta = file.check(&default_registry()).unwrap();
    assert_eq!(meta.op, "group:sum_to");
    assert!(GroupFile::from_groups(&d.groups, "gone").unwrap_err().contains("scale, sum_to"));
    let mut lost = file.clone();
    lost.groups.remove("scale");
    assert!(lost.check(&default_registry()).is_err());
}

#[test]
fn group_names_work_as_file_names() {
    for ok in ["column", "Column_2-b", "เสาเข็ม", "Stütze"] {
        assert!(is_valid_group_name(ok), "{ok}");
    }
    for bad in ["", "a b", "a.b", "a/b", "..", "a\\b", "a:b", "a\u{a0}b", &"x".repeat(65)] {
        assert!(!is_valid_group_name(bad), "{bad}");
    }
}

/// Values of every node inside groups that ran, by path.
fn insides(cache: &EvalCache, d: &GraphDoc) -> Vec<Vec<Value>> {
    let mut out = Vec::new();
    for top in &d.nodes {
        let Some(g) = group_name(&top.op).and_then(|g| d.groups.get(g)) else { continue };
        for node in &g.nodes {
            for port in ["result", "data_0", "mesh", "curve", "point"] {
                if let Some((tree, _)) = cache.output_inside(&format!("{}/{}", top.id, node.id), port) {
                    out.push(tree.iter_items().cloned().collect());
                }
            }
        }
    }
    out
}

#[test]
fn cached_runs_match_fresh_ones_through_random_edits() {
    use algo_core::random::Rng;
    let pavilion: GraphDoc = serde_json::from_str(include_str!("../../../../examples/grouped_pavilion.json")).unwrap();
    for (seed, start) in [loop_doc(), pavilion].into_iter().enumerate() {
        let mut rng = Rng::seeded(seed as i64, "group edits");
        let mut d = start;
        let mut cache = EvalCache::new();
        for _ in 0..60 {
            // Change, set or clear a number anywhere: on a node of the graph or inside a group.
            let names: Vec<String> = d.groups.keys().cloned().collect();
            let level = rng.below(names.len() as u64 + 1) as usize;
            let nodes = match names.get(level) {
                Some(name) => &mut d.groups.get_mut(name).unwrap().nodes,
                None => &mut d.nodes,
            };
            let at = rng.below(nodes.len() as u64) as usize;
            let numbers: Vec<String> =
                nodes[at].inputs.iter().filter(|(_, v)| v.is_f64()).map(|(k, _)| k.clone()).collect();
            if numbers.is_empty() {
                continue;
            }
            let port = &numbers[rng.below(numbers.len() as u64) as usize];
            nodes[at].inputs.insert(port.clone(), json!(1.0 + rng.below(4) as f64));
            let mut fresh = EvalCache::new();
            let a = evaluate_cached(&d, &default_registry(), &mut cache);
            let b = evaluate_cached(&d, &default_registry(), &mut fresh);
            match (a, b) {
                (Ok(a), Ok(b)) => {
                    assert!(a.values == b.values);
                    assert!(insides(&cache, &d) == insides(&fresh, &d), "a value inside a group is stale");
                }
                (Err(a), Err(b)) => assert_eq!(a.to_string(), b.to_string()),
                (a, b) => panic!("cached {:?}, fresh {:?}", a.err(), b.err()),
            }
        }
    }
}
