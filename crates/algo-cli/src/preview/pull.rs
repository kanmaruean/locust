//! Pulling points of a form-found shape in the window.
//!
//! A full run of `form_find` can take a second, too long to follow the pointer. So while a point
//! is dragged each frame is an evaluation of the server's own copy of the graph, in which the
//! pulled node begins from the shape it had last and stops after as many iterations as a frame
//! has time for. The nodes after it run as always, and the kept results stay right because the
//! inputs differ. The page never sees the copy: what it shows after the drag, saves and exports is
//! the graph as sent, run in full.

use std::time::Duration;

use algo_core::physics::{CALM_ITERATIONS, MAX_ITERATIONS};
use algo_core::{DataTree, Value};
use algo_graph::{EvalCache, EvalOutput, GraphDoc};
use serde_json::json;

use super::scene::Particles;

/// Time for one frame's evaluation: about 30 a second with the drawing.
const FRAME: Duration = Duration::from_millis(25);
/// Fewest iterations of a frame. A shape counts as settled after [`CALM_ITERATIONS`] in a row
/// without movement, so with fewer it never would.
const MIN_ITERATIONS: usize = 2 * CALM_ITERATIONS;

/// The graph for one frame of a drag that pulls points of `node`, or `None` when the node has no
/// shape to go on from. It fails to run when that shape no longer fits the model, or when one of
/// the two inputs is wired.
pub fn frame(doc: &GraphDoc, node: &str, last: &EvalCache) -> Option<GraphDoc> {
    let points = coordinates(last.output(node, "points")?);
    let iterations = last.output(node, "iterations")?.iter_items().next()?.as_int().ok()?;
    let others = last.ran().iter().filter(|id| *id != node).filter_map(|id| last.run_time(id)).sum();
    let mut doc = doc.clone();
    let inputs = &mut doc.nodes.iter_mut().find(|n| n.id == node)?.inputs;
    inputs.insert("start_from".into(), json!(points));
    inputs.insert("max_iterations".into(), json!(iterations_for(iterations as usize, last.run_time(node)?, others)));
    Some(doc)
}

/// Iterations that fit in a frame, from how many the last run did in the time it took. What the
/// other nodes need comes off the frame, up to half of it: a shape that hardly moves is worse than
/// a slower frame.
fn iterations_for(last: usize, took: Duration, others: Duration) -> usize {
    let time = FRAME.saturating_sub(others).max(FRAME / 2);
    let per_second = last as f64 / took.as_secs_f64().max(1e-9);
    ((per_second * time.as_secs_f64()) as usize).clamp(MIN_ITERATIONS, MAX_ITERATIONS)
}

pub fn converged(out: &EvalOutput, node: &str) -> bool {
    let tree = out.values.get(&(node.to_string(), "converged".to_string()));
    tree.is_some_and(|t| t.iter_items().all(|v| v.as_bool().unwrap_or(false)))
}

/// The points of a `form_find` node after a run, for the window; `None` for any other node.
pub fn particles(doc: &GraphDoc, node: &str, out: &EvalOutput, cache: &EvalCache) -> Option<Particles> {
    doc.nodes.iter().find(|n| n.id == node && n.op == "form_find")?;
    Some(Particles { node: node.to_string(), points: points_to_pull(doc, node, out, cache) })
}

fn points_to_pull(doc: &GraphDoc, node: &str, out: &EvalOutput, cache: &EvalCache) -> Result<[Vec<[f64; 3]>; 2], String> {
    for port in ["pull_points", "pull_targets"] {
        if let Some(wire) = doc.wires.iter().find(|w| w.to == format!("{node}.{port}")) {
            return Err(format!("its {port} is wired from {}", wire.from));
        }
    }
    let output = |port: &str| out.values.get(&(node.to_string(), port.to_string()));
    let (Some(start), Some(now)) = (output("start_points"), output("points")) else {
        return Err("no output needs it, so it did not run".into());
    };
    // The nodes inside a loop are counted in its loop_end.
    if !cache.ran().iter().chain(cache.reused()).any(|id| id == node) {
        return Err("it runs in a loop, and a pull would act on every pass".into());
    }
    if start.branch_count() != 1 {
        return Err(format!("it runs on {} branches, and a pull would act on all of them", start.branch_count()));
    }
    Ok([coordinates(start), coordinates(now)])
}

fn coordinates(points: &DataTree<Value>) -> Vec<[f64; 3]> {
    points.iter_items().filter_map(|v| v.as_point().ok()).map(|p| p.to_array()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_frame_gets_the_iterations_it_has_time_for() {
        let ms = Duration::from_millis;
        // 1000 iterations in 100 ms are 250 in 25 ms.
        assert_eq!(iterations_for(1000, ms(100), ms(0)), 250);
        assert_eq!(iterations_for(1000, ms(100), ms(5)), 200);
        // Slow nodes after it take at most half of the frame away.
        assert_eq!(iterations_for(1000, ms(100), ms(400)), 125);
        // Even on a huge model a frame can find that the shape has settled.
        assert!(iterations_for(3, ms(9000), ms(0)) >= CALM_ITERATIONS);
    }
}
