//! End-to-end checks of `locust optimize` through the built binary: exit codes, `--out`, and the
//! `--method` / `--seed` / `--max-evaluations` / `--spec` overrides.

use std::fs;
use std::path::PathBuf;
use std::process::{Command, Output};

use serde_json::{Value, json};

fn example(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name)
}

fn tmp(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name)
}

fn locust(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_locust"))
        .args(args)
        .output()
        .expect("run locust")
}

fn stdout_json(out: &Output) -> Value {
    serde_json::from_slice(&out.stdout).unwrap_or_else(|e| {
        panic!(
            "stdout is not JSON ({e}):\n{}\nstderr:\n{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        )
    })
}

#[test]
fn optimize_writes_the_best_graph_and_applies_overrides() {
    let best_path = tmp("optimize_cli_best.json");
    let _ = fs::remove_file(&best_path);
    let graph = example("truss_tower_sizing.json");
    let out = locust(&[
        "optimize",
        graph.to_str().unwrap(),
        "--method",
        "annealing",
        "--seed",
        "3",
        "--max-evaluations",
        "150",
        "--json",
        "--out",
        best_path.to_str().unwrap(),
    ]);
    assert!(out.status.success(), "stderr: {}", String::from_utf8_lossy(&out.stderr));
    let payload = stdout_json(&out);
    assert_eq!(payload["ok"], true);
    let report = &payload["report"];
    assert_eq!(report["method"], "annealing");
    assert_eq!(report["seed"], 3);
    assert!(report["evaluations"].as_u64().unwrap() <= 150);

    // The written graph carries the best genes and keeps its own `optimize` block (the CLI
    // overrides apply to this run only).
    let best: Value = serde_json::from_str(&fs::read_to_string(&best_path).unwrap()).unwrap();
    let leg_d = best["nodes"].as_array().unwrap().iter().find(|n| n["id"] == "leg_d").unwrap();
    let best_gene = report["best"]["genes"][0]["value"].as_f64().unwrap();
    assert!((leg_d["inputs"]["start"].as_f64().unwrap() - best_gene).abs() < 1e-9);
    assert_eq!(best["optimize"]["solver"]["method"], "evolutionary");
    assert_eq!(best["optimize"]["solver"]["seed"], 1);
}

#[test]
fn optimize_sizes_the_portal_frame() {
    let graph = example("portal_frame_sizing.json");
    let out = locust(&["optimize", graph.to_str().unwrap(), "--max-evaluations", "300", "--json"]);
    assert!(out.status.success(), "stderr: {}", String::from_utf8_lossy(&out.stderr));
    let report = &stdout_json(&out)["report"];
    assert_eq!(report["best"]["feasible"], true);
    let best = report["best"]["objective"].as_f64().unwrap();
    let initial = report["initial"]["objective"].as_f64().unwrap();
    assert!(best < initial, "best {best} vs initial {initial}");
}

#[test]
fn optimize_sizes_a_frame_for_every_load_combination() {
    let graph = example("frame_load_combinations.json");
    // One size for all six columns; the starting 150 mm is well under the limit.
    let targets: Vec<Value> = ["width_mm", "height_mm"]
        .iter()
        .flat_map(|port| (0..6).map(move |i| json!({ "input": format!("sections.{port}"), "pointer": format!("/{i}") })))
        .collect();
    let spec = json!({
        "genes": [{ "name": "column_mm", "targets": targets, "min": 100, "max": 250, "step": 10 }],
        "objective": { "output": "fe.mass_kg", "goal": "minimize" },
        "constraints": [{ "output": "fe.max_utilization", "max": 1.0 }],
        "solver": { "population": 8, "generations": 8, "seed": 1 }
    });
    let spec_path = tmp("optimize_cli_combinations_spec.json");
    fs::write(&spec_path, spec.to_string()).unwrap();
    let out = locust(&["optimize", graph.to_str().unwrap(), "--spec", spec_path.to_str().unwrap(), "--json"]);
    assert!(out.status.success(), "stderr: {}", String::from_utf8_lossy(&out.stderr));
    let report = &stdout_json(&out)["report"];
    let best = report["best"]["genes"][0]["value"].as_f64().unwrap();
    assert!((100.0..=150.0).contains(&best), "{best}");
    // The next size down fails under some combination.
    let mut doc: Value = serde_json::from_str(&fs::read_to_string(&graph).unwrap()).unwrap();
    let utilization = |doc: &mut Value, size: f64| {
        let sections = doc["nodes"].as_array_mut().unwrap().iter_mut().find(|n| n["id"] == "sections").unwrap();
        for i in 0..6 {
            sections["inputs"]["width_mm"][i] = json!(size);
            sections["inputs"]["height_mm"][i] = json!(size);
        }
        let path = tmp("optimize_cli_combinations.json");
        fs::write(&path, doc.to_string()).unwrap();
        let out = stdout_json(&locust(&["eval", path.to_str().unwrap(), "--json"]));
        let outputs = out["report"]["outputs"].as_array().unwrap();
        outputs.iter().find(|o| o["endpoint"] == "fe.max_utilization").unwrap()["values"][0].as_f64().unwrap()
    };
    assert!(utilization(&mut doc, best) <= 1.0);
    assert!(utilization(&mut doc, best - 10.0) > 1.0);
}

#[test]
fn optimize_exits_with_failure_when_no_design_is_feasible() {
    let graph = example("truss_tower_sizing.json");
    let doc: Value = serde_json::from_str(&fs::read_to_string(&graph).unwrap()).unwrap();
    let mut spec = doc["optimize"].clone();
    // No tube in range keeps the top displacement under a micrometre.
    spec["constraints"][1]["max"] = Value::from(1e-6);
    let spec_path = tmp("optimize_cli_infeasible_spec.json");
    fs::write(&spec_path, spec.to_string()).unwrap();

    let out = locust(&[
        "optimize",
        graph.to_str().unwrap(),
        "--spec",
        spec_path.to_str().unwrap(),
        "--max-evaluations",
        "80",
        "--json",
    ]);
    assert_eq!(out.status.code(), Some(1));
    let payload = stdout_json(&out);
    assert_eq!(payload["ok"], false);
    assert_eq!(payload["report"]["best"]["feasible"], false);
}

#[test]
fn optimize_without_a_setup_fails_with_a_hint() {
    let graph = example("pipe_truss_tower.json");
    let out = locust(&["optimize", graph.to_str().unwrap()]);
    assert_eq!(out.status.code(), Some(1));
    let text = format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
    assert!(text.contains("no `optimize` block"), "{text}");
}

#[test]
fn optimize_with_several_objectives_writes_the_pareto_front() {
    let dir = tmp("optimize_cli_front");
    let _ = fs::remove_dir_all(&dir);
    // Leftovers of an earlier run are removed; other files stay.
    fs::create_dir_all(&dir).unwrap();
    fs::write(dir.join("front_99.json"), "{}").unwrap();
    fs::write(dir.join("front_001.json"), "{}").unwrap();
    fs::write(dir.join("notes.txt"), "keep").unwrap();
    let csv = tmp("optimize_cli_front.csv");
    let balanced = tmp("optimize_cli_balanced.json");
    let graph = example("truss_tower_tradeoff.json");
    let out = locust(&[
        "optimize",
        graph.to_str().unwrap(),
        "--max-evaluations",
        "300",
        "--json",
        "--front-dir",
        dir.to_str().unwrap(),
        "--front-csv",
        csv.to_str().unwrap(),
        "--out",
        balanced.to_str().unwrap(),
    ]);
    assert!(out.status.success(), "stderr: {}", String::from_utf8_lossy(&out.stderr));
    let payload = stdout_json(&out);
    assert_eq!(payload["ok"], true);
    let report = &payload["report"];
    assert!(report["evaluations"].as_u64().unwrap() <= 300);
    let front = report["front"].as_array().unwrap();
    assert!(front.len() >= 2);
    assert_eq!(payload["front_graphs_written_to"].as_array().unwrap().len(), front.len());
    let mut names: Vec<String> = fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name().into_string().unwrap()).collect();
    names.sort();
    assert_eq!(names.len(), front.len() + 1, "{names:?}");
    assert!(names.contains(&"notes.txt".to_string()) && !names.contains(&"front_99.json".to_string()));

    // One graph per design, in front order, each with its genes written in.
    let first: Value = serde_json::from_str(&fs::read_to_string(dir.join("front_01.json")).unwrap()).unwrap();
    let leg_d = first["nodes"].as_array().unwrap().iter().find(|n| n["id"] == "leg_d").unwrap();
    assert_eq!(leg_d["inputs"]["start"], front[0]["genes"][0]["value"]);

    // The CSV has a header and one row per design, with the balanced one marked.
    let table = fs::read_to_string(&csv).unwrap();
    let lines: Vec<&str> = table.lines().collect();
    assert!(lines[0].starts_with("design,balanced,feasible,fe.mass_kg,fe.max_displacement_mm,leg_diameter_mm"));
    assert_eq!(lines.len(), front.len() + 1);
    let b = report["balanced"].as_u64().unwrap() as usize;
    assert!(lines[b + 1].starts_with(&format!("{},true,true,", b + 1)));

    let bal: Value = serde_json::from_str(&fs::read_to_string(&balanced).unwrap()).unwrap();
    let leg_d = bal["nodes"].as_array().unwrap().iter().find(|n| n["id"] == "leg_d").unwrap();
    assert_eq!(leg_d["inputs"]["start"], front[b]["genes"][0]["value"]);

    // Annealing handles one objective only, and the front options need several.
    let out = locust(&["optimize", graph.to_str().unwrap(), "--method", "annealing"]);
    assert_eq!(out.status.code(), Some(1));
    let out = locust(&["optimize", example("truss_tower_sizing.json").to_str().unwrap(), "--front-csv", csv.to_str().unwrap()]);
    assert_eq!(out.status.code(), Some(1));
    let text = String::from_utf8_lossy(&out.stderr).to_string() + &String::from_utf8_lossy(&out.stdout);
    assert!(text.contains("two or more `objectives`"), "{text}");
}

#[test]
fn several_objectives_with_nothing_feasible_name_the_least_violating_design() {
    // The trade-off tower with an impossible utilization limit.
    let mut doc: Value = serde_json::from_str(&fs::read_to_string(example("truss_tower_tradeoff.json")).unwrap()).unwrap();
    doc["optimize"]["constraints"][0]["max"] = serde_json::json!(1e-9);
    let graph = tmp("optimize_cli_infeasible_tradeoff.json");
    fs::write(&graph, serde_json::to_string(&doc).unwrap()).unwrap();
    let dir = tmp("optimize_cli_infeasible_front");
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    fs::write(dir.join("front_01.json"), "{}").unwrap();
    let csv = tmp("optimize_cli_infeasible_front.csv");
    let least = tmp("optimize_cli_least_violating.json");
    let out = locust(&[
        "optimize",
        graph.to_str().unwrap(),
        "--max-evaluations",
        "120",
        "--json",
        "--front-dir",
        dir.to_str().unwrap(),
        "--front-csv",
        csv.to_str().unwrap(),
        "--out",
        least.to_str().unwrap(),
    ]);
    assert_eq!(out.status.code(), Some(1));
    let payload = stdout_json(&out);
    assert_eq!(payload["ok"], false);
    assert!(payload["balanced_graph_written_to"].is_null());
    assert_eq!(payload["least_violating_graph_written_to"], least.to_str().unwrap());
    assert!(least.exists());
    // No front designs, and the stale one is gone.
    assert!(payload["front_graphs_written_to"].as_array().unwrap().is_empty());
    assert_eq!(fs::read_dir(&dir).unwrap().count(), 0);
    let table = fs::read_to_string(&csv).unwrap();
    assert!(table.lines().nth(1).unwrap().starts_with("1,false,false,"), "{table}");

    // The text report shows the binding constraint of the least-violating design.
    let out = locust(&["optimize", graph.to_str().unwrap(), "--max-evaluations", "120"]);
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(text.contains("constraints at the least-violating design"), "{text}");
    assert!(text.contains("VIOLATED"), "{text}");
}
