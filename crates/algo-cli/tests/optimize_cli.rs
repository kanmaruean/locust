//! End-to-end checks of `locust optimize` through the built binary: exit codes, `--out`, and the
//! `--method` / `--seed` / `--max-evaluations` / `--spec` overrides.

use std::fs;
use std::path::PathBuf;
use std::process::{Command, Output};

use serde_json::Value;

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
