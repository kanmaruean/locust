//! Graph-level tests of the plane, transform, vector, arc and offset nodes.

use algo_core::{DataTree, Value};
use glam::DVec3;
use serde_json::{Value as Json, json};

use crate::{EvalOutput, GraphDoc, GraphError, default_registry, evaluate, validate};

fn run(doc: Json) -> crate::Result<EvalOutput> {
    evaluate(&serde_json::from_value::<GraphDoc>(doc).expect("graph json"), &default_registry())
}

/// One node with typed-in inputs.
fn node(op: &str, inputs: Json) -> crate::Result<EvalOutput> {
    run(json!({"nodes": [{"id": "n", "op": op, "inputs": inputs}]}))
}

fn tree(out: &EvalOutput, id: &str, port: &str) -> DataTree<Value> {
    out.values.get(&(id.to_string(), port.to_string())).cloned().unwrap_or_default()
}

fn items(out: &EvalOutput, id: &str, port: &str) -> Vec<Value> {
    tree(out, id, port).iter_items().cloned().collect()
}

fn number(op: &str, port: &str, inputs: Json) -> f64 {
    items(&node(op, inputs).unwrap(), "n", port)[0].as_number().unwrap()
}

fn vector(op: &str, inputs: Json) -> [f64; 3] {
    items(&node(op, inputs).unwrap(), "n", "vector")[0].as_vector().unwrap().to_array()
}

fn error(result: crate::Result<EvalOutput>) -> String {
    match result {
        Ok(_) => panic!("expected an error"),
        Err(GraphError::Eval { message, .. }) => message,
        Err(e) => e.to_string(),
    }
}

fn close(a: DVec3, b: [f64; 3]) {
    assert!(a.distance(DVec3::from_array(b)) < 1e-9, "{a} is not {b:?}");
}

#[test]
fn vector_maths_matches_hand_calculation() {
    assert_eq!(vector("vector_add", json!({"a": [1, 2, 3], "b": [4, 5, 6]})), [5.0, 7.0, 9.0]);
    assert_eq!(vector("vector_sub", json!({"a": [1, 2, 3], "b": [4, 4, 4]})), [-3.0, -2.0, -1.0]);
    assert_eq!(vector("vector_scale", json!({"vector": [1, 2, 3], "factor": -2})), [-2.0, -4.0, -6.0]);
    assert_eq!(vector("vector_between", json!({"from": [1, 1, 1], "to": [4, 5, 1]})), [3.0, 4.0, 0.0]);
    assert_eq!(vector("vector_unit", json!({"vector": [0, 3, 4], "length": 10})), [0.0, 6.0, 8.0]);
    assert_eq!(vector("vector_cross", json!({"a": [2, 0, 0], "b": [0, 3, 0]})), [0.0, 0.0, 6.0]);
    assert_eq!(vector("vector_rotate", json!({"vector": [2, 0, 5]})), [0.0, 2.0, 5.0]);
    assert_eq!(number("vector_length", "length", json!({"vector": [2, 3, 6]})), 7.0);
    assert_eq!(number("vector_dot", "result", json!({"a": [1, 2, 3], "b": [4, 5, 6]})), 32.0);
    assert!(error(node("vector_unit", json!({"vector": [0, 0, 0]}))).contains("zero length"));
}

#[test]
fn angles_are_plain_or_measured_around_a_normal() {
    let angle = |v: Json| number("vector_angle", "angle_deg", v);
    assert!((angle(json!({"a": [1, 0, 0], "b": [0, -5, 0]})) - 90.0).abs() < 1e-12);
    assert!((angle(json!({"a": [1, 0, 0], "b": [0, -5, 0], "normal": [0, 0, 1]})) - 270.0).abs() < 1e-12);
    assert!((angle(json!({"a": [1, 0, 0], "b": [-1, 0, 0]})) - 180.0).abs() < 1e-12);
    // The rise of b does not count around the vertical.
    assert!((angle(json!({"a": [1, 0, 0], "b": [1, 1, 9], "normal": [0, 0, 2]})) - 45.0).abs() < 1e-12);
    let same = angle(json!({"a": [1, 0, 0], "b": [1, -1e-18, 0], "normal": [0, 0, 1]}));
    assert!((0.0..360.0).contains(&same), "{same}");
    assert!(error(node("vector_angle", json!({"a": [0, 0, 1], "b": [1, 0, 0], "normal": [0, 0, 1]}))).contains("`a` is parallel"));
}

#[test]
fn coordinates_take_points_and_vectors_apart() {
    let out = node("coordinates", json!({"value": [[1, 2, 3], [4, 5, 6]]})).unwrap();
    assert_eq!(items(&out, "n", "z"), vec![Value::Number(3.0), Value::Number(6.0)]);
    assert!(error(node("coordinates", json!({"value": [1, 2, 3]}))).contains("[[x, y, z]]"));
}

#[test]
fn planes_can_be_typed_in_wired_and_read_back() {
    let out = run(json!({
        "nodes": [
            {"id": "p", "op": "plane", "inputs": {"origin": [1, 2, 3], "normal": [0, -2, 0]}},
            {"id": "wired", "op": "plane_parts"},
            {"id": "typed", "op": "plane_parts", "inputs": {"plane": {"origin": [1, 2, 3], "normal": [0, -1, 0]}}},
            {"id": "list", "op": "plane_parts", "inputs": {"plane": ["XY", "yz", {"x_axis": [0, 5, 0]}]}}
        ],
        "wires": [{"from": "p.plane", "to": "wired.plane"}],
        "outputs": ["p.plane", "wired.normal", "typed.y_axis", "list.x_axis"]
    }))
    .unwrap();
    for port in ["origin", "x_axis", "y_axis", "normal"] {
        assert_eq!(items(&out, "wired", port), items(&out, "typed", port));
    }
    close(items(&out, "typed", "y_axis")[0].as_vector().unwrap(), [0.0, 0.0, 1.0]);
    let x: Vec<DVec3> = items(&out, "list", "x_axis").iter().map(|v| v.as_vector().unwrap()).collect();
    assert_eq!(x, vec![DVec3::X, DVec3::Y, DVec3::Y]);
    // What a summary lists for a plane can be typed straight back in.
    let listed = crate::OutputSummary::of("p.plane", &tree(&out, "p", "plane"), true).values.unwrap();
    let again = node("plane_parts", json!({"plane": listed[0]})).unwrap();
    assert_eq!(items(&again, "n", "x_axis"), items(&out, "wired", "x_axis"));

    for (plane, what) in [
        (json!("XYZ"), "unknown plane"),
        (json!([0, 0, 1]), "expected a plane"),
        (json!({"orgin": [0, 0, 0]}), "no \"orgin\""),
        (json!({"normal": [0, 0, 0]}), "zero length"),
    ] {
        let doc = json!({"nodes": [{"id": "n", "op": "plane_parts", "inputs": {"plane": plane}}]});
        let (report, _) = validate(&serde_json::from_value(doc).unwrap(), &default_registry());
        assert!(!report.valid && format!("{report:?}").contains(&what.replace('"', "\\\"")), "{what}: {report:?}");
    }
}

#[test]
fn mirror_and_orient_take_every_kind_of_geometry() {
    let out = run(json!({
        "nodes": [
            {"id": "pt", "op": "point", "inputs": {"x": 3, "y": 1, "z": 2}},
            {"id": "v", "op": "vector", "inputs": {"x": 3, "y": 1, "z": 2}},
            {"id": "pl", "op": "plane", "inputs": {"origin": [3, 1, 2], "normal": [1, 0, 0]}},
            {"id": "c", "op": "polyline", "inputs": {"points": [[3, 1, 2], [4, 1, 2]]}},
            {"id": "m", "op": "box", "inputs": {"center": [3, 1, 2]}},
            {"id": "b", "op": "brep_box", "inputs": {"center": [3, 1, 2]}},
            {"id": "m1", "op": "mirror"}, {"id": "m2", "op": "mirror"}, {"id": "m3", "op": "mirror"},
            {"id": "m4", "op": "mirror"}, {"id": "m5", "op": "mirror"}, {"id": "m6", "op": "mirror"},
            {"id": "o", "op": "orient", "inputs": {"to": ["XZ", {"origin": [10, 0, 0], "normal": [1, 0, 0]}]}},
            {"id": "g", "op": "graft"}, {"id": "size", "op": "brep_measure"}
        ],
        "wires": [
            {"from": "pt.point", "to": "m1.geometry"}, {"from": "v.vector", "to": "m2.geometry"},
            {"from": "pl.plane", "to": "m3.geometry"}, {"from": "c.curve", "to": "m4.geometry"},
            {"from": "m.mesh", "to": "m5.geometry"}, {"from": "b.brep", "to": "m6.geometry"},
            {"from": "b.brep", "to": "o.geometry"}, {"from": "o.geometry", "to": "g.data"}, {"from": "g.data", "to": "size.brep"}
        ]
    }))
    .unwrap();
    let first = |id: &str| items(&out, id, "geometry").remove(0);
    close(first("m1").as_point().unwrap(), [-3.0, 1.0, 2.0]);
    close(first("m2").as_vector().unwrap(), [-3.0, 1.0, 2.0]);
    let plane = *first("m3").as_plane().unwrap();
    close(plane.origin(), [-3.0, 1.0, 2.0]);
    close(plane.normal(), [-1.0, 0.0, 0.0]);
    close(first("m4").as_curve().unwrap().points()[1], [-4.0, 1.0, 2.0]);
    assert_eq!(first("m5").as_mesh().unwrap().bbox().unwrap().center(), [-3.0, 1.0, 2.0]);
    assert!(first("m6").as_brep().is_ok());
    // Placed on a wall seen from the front and one seen from the right at x = 10.
    let centers = items(&out, "size", "centroid");
    close(centers[0].as_point().unwrap(), [3.0, -2.0, 1.0]);
    close(centers[1].as_point().unwrap(), [12.0, 3.0, 1.0]);
    assert!(error(node("mirror", json!({"geometry": 5}))).contains("cannot move a int"));
}

#[test]
fn a_polar_array_fills_a_circle_or_an_angle() {
    let copies = |inputs: Json| -> Vec<DVec3> {
        items(&node("polar_array", inputs).unwrap(), "n", "geometry").iter().map(|v| v.as_point().unwrap()).collect()
    };
    let round = copies(json!({"geometry": [[2, 0, 1]], "count": 4}));
    assert_eq!(round, [[2., 0., 1.], [0., 2., 1.], [-2., 0., 1.], [0., -2., 1.]].map(DVec3::from_array));
    let part = copies(json!({"geometry": [[2, 0, 1]], "count": 3, "angle_deg": -90}));
    close(part[1], [2f64.sqrt(), -(2f64.sqrt()), 1.0]);
    close(part[2], [0.0, -2.0, 1.0]);
    let moved = copies(json!({"geometry": [[2, 0, 1]], "count": 2, "center": [1, 0, 0], "axis": [0, 5, 0], "angle_deg": 180}));
    close(moved[1], [0.0, 0.0, -1.0]);
    assert_eq!(copies(json!({"geometry": [[2, 0, 1]], "count": 1, "angle_deg": 45})).len(), 1);
    assert!(copies(json!({"geometry": [[2, 0, 1]], "count": 0})).is_empty());

    // Two parts: a branch of copies each.
    let two = node("polar_array", json!({"geometry": [[1, 0, 0], [2, 0, 0]], "count": 5})).unwrap();
    let t = tree(&two, "n", "geometry");
    assert_eq!((t.branch_count(), t.item_count()), (2, 10));
    assert!(error(node("polar_array", json!({"geometry": [[1, 0, 0]], "angle_deg": 720}))).contains("-360 to 360"));
    assert!(error(node("polar_array", json!({"geometry": true}))).contains("cannot move"));
    let heavy = run(json!({
        "nodes": [{"id": "m", "op": "mesh_plane", "inputs": {"u_count": 100, "v_count": 100}},
                  {"id": "n", "op": "polar_array", "inputs": {"count": 1000000}}],
        "wires": [{"from": "m.mesh", "to": "n.geometry"}]
    }));
    assert!(error(heavy).contains("fewer copies"));
}

#[test]
fn arcs_report_their_circle() {
    let out = node("arc_3pt", json!({"start": [0, 0, 0], "through": [4, 2, 0], "end": [8, 0, 0], "segments": 10})).unwrap();
    assert!((items(&out, "n", "radius")[0].as_number().unwrap() - 5.0).abs() < 1e-12);
    close(items(&out, "n", "center")[0].as_point().unwrap(), [4.0, -3.0, 0.0]);
    assert_eq!(items(&out, "n", "curve")[0].as_curve().unwrap().points().len(), 11);
    let out = node("arc_tangent", json!({"start": [0, 0, 0], "direction": [0, 1, 0], "end": [4, 0, 0]})).unwrap();
    close(items(&out, "n", "center")[0].as_point().unwrap(), [2.0, 0.0, 0.0]);
    let out = node("arc", json!({"plane": {"origin": [0, 0, 5]}, "radius": [1, 2], "sweep_angle_deg": 360})).unwrap();
    let rings = items(&out, "n", "curve");
    assert_eq!(rings.len(), 2);
    assert!(rings.iter().all(|c| c.as_curve().unwrap().is_closed() && c.as_curve().unwrap().points()[0].z == 5.0));
    assert!(error(node("arc", json!({"segments": 0}))).contains("at least 1"));
}

#[test]
fn offset_curve_gives_a_branch_per_distance_and_follows_its_plane() {
    let graph = |inputs: Json| {
        run(json!({
            "nodes": [{"id": "r", "op": "rectangle", "inputs": {"width": 10, "depth": 6}}, {"id": "n", "op": "offset_curve", "inputs": inputs}],
            "wires": [{"from": "r.curve", "to": "n.curve"}]
        }))
    };
    let out = graph(json!({"distance": [1, -1, -2]})).unwrap();
    let t = tree(&out, "n", "curves");
    assert_eq!((t.branch_count(), t.item_count()), (3, 3));
    let width = |v: &Value| v.as_curve().unwrap().bbox().unwrap().size()[0];
    assert_eq!(t.iter_items().map(width).collect::<Vec<_>>(), vec![12.0, 8.0, 6.0]);
    let round = graph(json!({"corners": "round"})).unwrap();
    assert_eq!(items(&round, "n", "curves")[0].as_curve().unwrap().points().len(), 36);
    assert!(error(graph(json!({"corners": "chamfer"}))).contains("`sharp` or `round`"));
    assert!(error(graph(json!({"plane": "XZ"}))).contains("parallel to `plane`"));
    assert!(error(graph(json!({"distance": -3}))).contains("leaves nothing"));
}

#[test]
fn scripts_read_and_make_planes() {
    let out = run(json!({
        "nodes": [
            {"id": "p", "op": "plane", "inputs": {"origin": [1, 0, 0]}},
            {"id": "s", "op": "script", "inputs": {"code": "b = x.normal; c = x.point_at(2, 3.0); plane(x.origin + vector(0, 0, 4), vector(1, 0, 0))"}}
        ],
        "wires": [{"from": "p.plane", "to": "s.x"}]
    }))
    .unwrap();
    let made = *items(&out, "s", "a")[0].as_plane().unwrap();
    close(made.origin(), [1.0, 0.0, 4.0]);
    close(made.normal(), [1.0, 0.0, 0.0]);
    close(items(&out, "s", "b")[0].as_vector().unwrap(), [0.0, 0.0, 1.0]);
    close(items(&out, "s", "c")[0].as_point().unwrap(), [3.0, 3.0, 0.0]);
}

#[test]
fn a_group_takes_planes_typed_in_or_wired() {
    // The group's plane input feeds a plane port and one of any type, so it is a plane itself.
    let doc = |wired_from: &str| -> GraphDoc {
        serde_json::from_value(json!({
            "groups": {"flip": {
                "inputs": [
                    {"name": "point", "to": ["m.geometry"]},
                    {"name": "plane", "to": ["raised.geometry", "m.plane"]}
                ],
                "outputs": [{"name": "point", "from": "m.geometry"}, {"name": "plane", "from": "raised.geometry"}],
                "nodes": [
                    {"id": "m", "op": "mirror", "inputs": {"geometry": [0, 0, 0]}},
                    {"id": "raised", "op": "orient", "inputs": {"geometry": 0, "to": {"origin": [0, 0, 5]}}}
                ]
            }},
            "nodes": [
                {"id": "pt", "op": "point", "inputs": {"x": 1, "y": 2, "z": 3}},
                {"id": "pl", "op": "plane", "inputs": {"origin": [[0, 0, 0], [0, 4, 0]], "normal": [0, 1, 0]}},
                {"id": "typed", "op": "group:flip", "inputs": {"plane": "YZ"}},
                {"id": "wired", "op": "group:flip"},
                {"id": "parts", "op": "plane_parts"}
            ],
            "wires": [
                {"from": "pt.point", "to": "typed.point"}, {"from": "pt.point", "to": "wired.point"},
                {"from": wired_from, "to": "wired.plane"}, {"from": "wired.plane", "to": "parts.plane"}
            ]
        }))
        .unwrap()
    };
    let out = evaluate(&doc("pl.plane"), &default_registry()).unwrap();
    let points = |id: &str, port: &str| -> Vec<[f64; 3]> {
        items(&out, id, port).iter().map(|v| v.as_point().unwrap().to_array()).collect()
    };
    assert_eq!(points("typed", "point"), [[-1.0, 2.0, 3.0]]);
    assert_eq!(points("wired", "point"), [[1.0, -2.0, 3.0], [1.0, 6.0, 3.0]]);
    assert_eq!(points("parts", "origin"), [[0.0, 0.0, 5.0], [0.0, 4.0, 5.0]]);

    let (report, _) = validate(&doc("pt.point"), &default_registry());
    assert!(!report.valid && format!("{report:?}").contains("plane"), "{report:?}");
}
