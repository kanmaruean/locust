//! Multi-objective (Pareto) optimization, like Wallacei or Octopus in Grasshopper.
//!
//! With two or more `objectives` there is usually no single best design: a lighter truss
//! deflects more, a stiffer one weighs more. The solver looks for the *Pareto front*, the
//! feasible designs that no other design beats on every objective at once, so the trade-off
//! can be seen and one design picked from it.
//!
//! The method is NSGA-II selection (constrained non-dominated sorting and crowding distance)
//! with differential-evolution variation (DE/rand/1/bin, as in NSDE / GDE3), which follows the
//! correlated gene ridges of sizing problems better than SBX crossover. Constraints use Deb's
//! constrained domination: feasible beats infeasible, less violation beats more, and a failed
//! evaluation loses to everything. Every feasible design ever evaluated is offered to an
//! archive of non-dominated designs, so the reported front is drawn from the whole run, not
//! only the last generation. The archive is thinned by crowding when it grows past its cap
//! (20 times `front_size`, at least 200), and a thinned design is forgotten, so in a long run
//! a later design close to one thinned away can enter even though that one was slightly
//! better. Runs are deterministic for a given `seed`.

use std::cmp::Ordering;

use serde::Serialize;

use super::{
    Evaluation, Evaluator, Goal, OptimizeSpec, Problem, Rng, SolutionSummary, SolverSpec,
};
use crate::error::Result;
use crate::registry::NodeRegistry;
use crate::schema::GraphDoc;

/// An objective as reported.
#[derive(Debug, Clone, Serialize)]
pub struct ObjectiveInfo {
    pub output: String,
    pub goal: Goal,
}

/// Progress after each generation.
#[derive(Debug, Clone, Serialize)]
pub struct ParetoHistoryEntry {
    pub generation: usize,
    pub evaluations: usize,
    /// Non-dominated feasible designs found so far.
    pub front_size: usize,
    /// Hypervolume of the front so far, with objectives scaled by the front's spread
    /// (reference point 10% past its worst values). The scale is set from the first feasible
    /// front and reset whenever the front grows past that box (`rescaled`), so values are
    /// comparable only between two rescales. It grows as the front improves and levels off
    /// when it stops improving (thinning a full archive can lower it slightly). Absent until a
    /// feasible design is found.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hypervolume: Option<f64>,
    /// True on the generations where the hypervolume scale was reset because the front grew
    /// past the old reference box.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub rescaled: bool,
    /// Constraint violation of the least-violating design, until a feasible one is found.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub violation: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct ParetoReport {
    pub seed: u64,
    pub objectives: Vec<ObjectiveInfo>,
    /// Distinct graph evaluations (repeated candidates are looked up, not re-evaluated).
    pub evaluations: usize,
    pub failed_evaluations: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub first_error: Option<String>,
    pub generations: usize,
    pub stop_reason: String,
    /// The graph as given (genes at their start values).
    pub initial: SolutionSummary,
    /// True when `front` holds feasible designs. When nothing met the constraints, `front`
    /// holds the single least-violating design instead.
    pub feasible: bool,
    /// The Pareto front, sorted by the first objective (best first).
    pub front: Vec<SolutionSummary>,
    /// Index into `front` of the most balanced design: the one closest to the ideal point
    /// once every objective is scaled to the front's own range.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub balanced: Option<usize>,
    pub history: Vec<ParetoHistoryEntry>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
}

/// Result of [`optimize_pareto`]: the report and one graph per front design (same order).
#[derive(Debug, Clone)]
pub struct ParetoOutcome {
    pub report: ParetoReport,
    pub front_graphs: Vec<GraphDoc>,
}

/// Find the Pareto front of a spec with two or more `objectives` (one also works, but then
/// [`super::optimize`] is the better tool). Every reported design lists its values in
/// `objectives`, in the order of [`ParetoReport::objectives`].
pub fn optimize_pareto(doc: &GraphDoc, spec: &OptimizeSpec, registry: &NodeRegistry) -> Result<ParetoOutcome> {
    let problem = Problem::compile(doc, spec, registry)?;
    let s = &spec.solver;
    let mut ev = Evaluator::new(&problem, s);
    let mut rng = Rng(s.seed ^ 0x7061_7265_746F); // "pareto"

    let initial_genes: Vec<f64> = problem.dims.iter().map(|d| d.initial).collect();
    let initial_eval = ev.run(std::slice::from_ref(&initial_genes))[0]
        .clone()
        .expect("budget is at least one evaluation");

    let run = nsde(&problem, s, &mut ev, &mut rng, &initial_genes, &initial_eval);

    let feasible = !run.front.is_empty();
    let mut chosen: Vec<Member> = if feasible {
        run.front
    } else {
        vec![run.least_violating]
    };
    // Sort by the first objective as reported (best first), then the rest, then genes.
    chosen.sort_by(|a, b| {
        let ka: Vec<f64> = (0..problem.objectives.len()).map(|i| problem.signed(&a.eval, i)).collect();
        let kb: Vec<f64> = (0..problem.objectives.len()).map(|i| problem.signed(&b.eval, i)).collect();
        cmp_f64s(&ka, &kb).then_with(|| cmp_f64s(&a.genes, &b.genes))
    });
    let balanced = feasible.then(|| balanced_index(&problem, &chosen));

    let front_graphs = chosen.iter().map(|m| problem.apply(doc, &m.genes)).collect();
    let report = ParetoReport {
        seed: s.seed,
        objectives: problem
            .objectives
            .iter()
            .map(|o| ObjectiveInfo {
                output: o.output.clone(),
                goal: o.goal,
            })
            .collect(),
        evaluations: ev.evaluations,
        failed_evaluations: ev.failed,
        first_error: ev.first_error.clone(),
        generations: run.history.len(),
        stop_reason: run.stop_reason,
        initial: problem.summary_with(&initial_genes, &initial_eval, true),
        feasible,
        front: chosen.iter().map(|m| problem.summary_with(&m.genes, &m.eval, true)).collect(),
        balanced,
        history: run.history,
        notes: problem.notes.clone(),
    };
    Ok(ParetoOutcome { report, front_graphs })
}

fn cmp_f64s(a: &[f64], b: &[f64]) -> Ordering {
    a.iter()
        .zip(b)
        .map(|(x, y)| x.total_cmp(y))
        .find(|o| o.is_ne())
        .unwrap_or(Ordering::Equal)
}

#[derive(Debug, Clone)]
struct Member {
    genes: Vec<f64>,
    eval: Evaluation,
}

struct ParetoRun {
    front: Vec<Member>,
    least_violating: Member,
    history: Vec<ParetoHistoryEntry>,
    stop_reason: String,
}

/// 0 feasible, 1 infeasible, 2 failed.
fn category(e: &Evaluation) -> u8 {
    match (e.error.is_some(), e.violation > 0.0) {
        (true, _) => 2,
        (false, true) => 1,
        (false, false) => 0,
    }
}

/// Deb's constrained domination.
fn dominates(p: &Problem, a: &Evaluation, b: &Evaluation) -> bool {
    match category(a).cmp(&category(b)) {
        Ordering::Less => true,
        Ordering::Greater => false,
        Ordering::Equal => match category(a) {
            0 => {
                let mut strictly = false;
                for i in 0..p.objectives.len() {
                    let (x, y) = (p.signed(a, i), p.signed(b, i));
                    if x > y {
                        return false;
                    }
                    strictly |= x < y;
                }
                strictly
            }
            1 => a.violation < b.violation,
            _ => false,
        },
    }
}

/// Fronts of indices, best first (fast non-dominated sort).
fn non_dominated_sort(p: &Problem, members: &[Member]) -> Vec<Vec<usize>> {
    let n = members.len();
    let mut dominated_by_count = vec![0usize; n];
    let mut dominates_list: Vec<Vec<usize>> = vec![Vec::new(); n];
    for i in 0..n {
        for j in (i + 1)..n {
            if dominates(p, &members[i].eval, &members[j].eval) {
                dominates_list[i].push(j);
                dominated_by_count[j] += 1;
            } else if dominates(p, &members[j].eval, &members[i].eval) {
                dominates_list[j].push(i);
                dominated_by_count[i] += 1;
            }
        }
    }
    let mut fronts = Vec::new();
    let mut current: Vec<usize> = (0..n).filter(|&i| dominated_by_count[i] == 0).collect();
    while !current.is_empty() {
        let mut next = Vec::new();
        for &i in &current {
            for &j in &dominates_list[i] {
                dominated_by_count[j] -= 1;
                if dominated_by_count[j] == 0 {
                    next.push(j);
                }
            }
        }
        next.sort_unstable();
        fronts.push(current);
        current = next;
    }
    fronts
}

/// Crowding distance of each member of `front` (indices into `members`), same order.
/// Feasible fronts use objectives, others violation. The best design on each objective gets
/// infinity so the ends of the trade-off survive. The worst on each objective counts its
/// one-sided gap twice instead of being protected: with three or more objectives the worst
/// end is often a design that is barely better on another objective and much worse on this
/// one (dominance-resistant), and keeping it crowds out useful designs. With two objectives
/// the worst end of one is the best end of the other, so both ends stay as in NSGA-II.
fn crowding(p: &Problem, members: &[Member], front: &[usize]) -> Vec<f64> {
    let k = front.len();
    let mut dist = vec![0.0; k];
    if k <= 2 {
        return vec![f64::INFINITY; k];
    }
    let feasible = category(&members[front[0]].eval) == 0;
    let n_obj = if feasible { p.objectives.len() } else { 1 };
    for m in 0..n_obj {
        let value = |idx: usize| {
            let e = &members[front[idx]].eval;
            if feasible { p.signed(e, m) } else { e.violation }
        };
        let mut order: Vec<usize> = (0..k).collect();
        order.sort_by(|&a, &b| value(a).total_cmp(&value(b)).then(a.cmp(&b)));
        let (lo, hi) = (value(order[0]), value(order[k - 1]));
        dist[order[0]] = f64::INFINITY;
        let span = hi - lo;
        if !(span.is_finite() && span > 0.0) {
            continue;
        }
        dist[order[k - 1]] += 2.0 * (value(order[k - 1]) - value(order[k - 2])) / span;
        for w in 1..k - 1 {
            dist[order[w]] += (value(order[w + 1]) - value(order[w - 1])) / span;
        }
    }
    dist
}

/// NSGA-II environmental selection: the best `n` of `members`, by front then crowding.
fn select(p: &Problem, members: Vec<Member>, n: usize) -> Vec<Member> {
    let fronts = non_dominated_sort(p, &members);
    let mut keep: Vec<usize> = Vec::with_capacity(n);
    for front in fronts {
        if keep.len() + front.len() <= n {
            keep.extend(&front);
            if keep.len() == n {
                break;
            }
            continue;
        }
        let dist = crowding(p, &members, &front);
        let mut order: Vec<usize> = (0..front.len()).collect();
        order.sort_by(|&a, &b| dist[b].total_cmp(&dist[a]).then(front[a].cmp(&front[b])));
        keep.extend(order.into_iter().take(n - keep.len()).map(|i| front[i]));
        break;
    }
    keep.sort_unstable();
    let mut members: Vec<Option<Member>> = members.into_iter().map(Some).collect();
    keep.into_iter().map(|i| members[i].take().expect("each index kept once")).collect()
}

/// Thin a mutually non-dominated feasible set to `n`, removing the most crowded designs one at
/// a time (extremes have infinite crowding, so they stay).
fn thin(p: &Problem, mut front: Vec<Member>, n: usize) -> Vec<Member> {
    while front.len() > n {
        let all: Vec<usize> = (0..front.len()).collect();
        let dist = crowding(p, &front, &all);
        let worst = (0..front.len())
            .min_by(|&a, &b| dist[a].total_cmp(&dist[b]).then(b.cmp(&a)))
            .expect("front is not empty");
        front.remove(worst);
    }
    front
}

/// The `n` least crowded designs of a non-dominated feasible set, by one crowding pass (a
/// cheaper stand-in for `thin` where only a representative sample is needed).
fn least_crowded(p: &Problem, front: &[Member], n: usize) -> Vec<Member> {
    let all: Vec<usize> = (0..front.len()).collect();
    let dist = crowding(p, front, &all);
    let mut order = all;
    order.sort_by(|&a, &b| dist[b].total_cmp(&dist[a]).then(a.cmp(&b)));
    order.truncate(n);
    order.sort_unstable();
    order.into_iter().map(|i| front[i].clone()).collect()
}

/// Non-dominated feasible designs seen so far.
struct Archive {
    members: Vec<Member>,
    /// Kept below this by thinning, so the bookkeeping stays cheap.
    cap: usize,
}

impl Archive {
    /// Offer a design; returns whether it entered.
    fn offer(&mut self, p: &Problem, cand: &Member) -> bool {
        if category(&cand.eval) != 0 {
            return false;
        }
        let same = |m: &Member| (0..p.objectives.len()).all(|i| p.signed(&m.eval, i) == p.signed(&cand.eval, i));
        if self
            .members
            .iter()
            .any(|m| dominates(p, &m.eval, &cand.eval) || same(m))
        {
            return false;
        }
        self.members.retain(|m| !dominates(p, &cand.eval, &m.eval));
        self.members.push(cand.clone());
        if self.members.len() > self.cap {
            let members = std::mem::take(&mut self.members);
            self.members = thin(p, members, self.cap - self.cap / 4);
        }
        true
    }
}

/// Reference point of the hypervolume trace, in scaled units (10% past the worst values).
const HV_REFERENCE: f64 = 1.1;

/// Scaling for the hypervolume trace, set from the archive when the first feasible design
/// appears and reset whenever the archive grows past the reference box.
struct HvScale {
    ideal: Vec<f64>,
    span: Vec<f64>,
}

impl HvScale {
    fn from_front(p: &Problem, front: &[Member]) -> Self {
        let m = p.objectives.len();
        let mut ideal = vec![f64::INFINITY; m];
        let mut nadir = vec![f64::NEG_INFINITY; m];
        for mem in front {
            for i in 0..m {
                let v = p.signed(&mem.eval, i);
                ideal[i] = ideal[i].min(v);
                nadir[i] = nadir[i].max(v);
            }
        }
        let span = (0..m)
            .map(|i| {
                let s = nadir[i] - ideal[i];
                if s > 1e-12 * (1.0 + ideal[i].abs()) { s } else { 0.1 * (1.0 + ideal[i].abs()) }
            })
            .collect();
        Self { ideal, span }
    }

    /// Whether any design lies at or past the reference point on some objective, so the box
    /// no longer covers the front.
    fn outgrown(&self, p: &Problem, front: &[Member]) -> bool {
        front.iter().any(|mem| {
            (0..p.objectives.len()).any(|i| (p.signed(&mem.eval, i) - self.ideal[i]) / self.span[i] >= HV_REFERENCE)
        })
    }

    fn hypervolume(&self, p: &Problem, front: &[Member]) -> f64 {
        let m = p.objectives.len();
        let reference = HV_REFERENCE;
        let points: Vec<Vec<f64>> = front
            .iter()
            .map(|mem| (0..m).map(|i| (p.signed(&mem.eval, i) - self.ideal[i]) / self.span[i]).collect::<Vec<f64>>())
            .filter(|pt| pt.iter().all(|&v| v < reference))
            .collect();
        hypervolume(points, &vec![reference; m])
    }
}

/// Exact hypervolume dominated by `points` (minimization) up to `reference`, by slicing.
fn hypervolume(mut points: Vec<Vec<f64>>, reference: &[f64]) -> f64 {
    let m = reference.len();
    // Keep only mutually non-dominated points.
    points.sort_by(|a, b| cmp_f64s(a, b));
    points.dedup();
    let mut nd: Vec<Vec<f64>> = Vec::with_capacity(points.len());
    for pt in &points {
        let dominated = nd.iter().any(|q| q.iter().zip(pt).all(|(a, b)| a <= b));
        if !dominated {
            nd.retain(|q| !pt.iter().zip(q).all(|(a, b)| a <= b));
            nd.push(pt.clone());
        }
    }
    if nd.is_empty() {
        return 0.0;
    }
    match m {
        1 => reference[0] - nd.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min),
        2 => {
            nd.sort_by(|a, b| a[0].total_cmp(&b[0]));
            let mut area = 0.0;
            let mut prev_y = reference[1];
            for pt in &nd {
                area += (reference[0] - pt[0]) * (prev_y - pt[1]).max(0.0);
                prev_y = prev_y.min(pt[1]);
            }
            area
        }
        _ => {
            // Slice along the last objective.
            nd.sort_by(|a, b| a[m - 1].total_cmp(&b[m - 1]));
            let mut volume = 0.0;
            for i in 0..nd.len() {
                let top = if i + 1 < nd.len() { nd[i + 1][m - 1] } else { reference[m - 1] };
                let depth = top - nd[i][m - 1];
                if depth <= 0.0 {
                    continue;
                }
                let slice: Vec<Vec<f64>> = nd[..=i].iter().map(|p| p[..m - 1].to_vec()).collect();
                volume += depth * hypervolume(slice, &reference[..m - 1]);
            }
            volume
        }
    }
}

/// Most archive designs measured for the hypervolume trace with three or more objectives.
const HV_POINTS: usize = 60;

/// Designs each individual mates with most of the time (at least 3, so DE has three mates).
const NEIGHBOURS: usize = 8;
/// Chance of mating within the neighbourhood rather than the whole population.
const LOCAL_MATING: f64 = 0.9;

/// For each member, the indices of its `k` nearest others in gene space (ranges scaled to 1).
fn gene_neighbours(p: &Problem, pop: &[Member], k: usize) -> Vec<Vec<usize>> {
    let k = k.max(3).min(pop.len() - 1);
    let dist = |a: &Member, b: &Member| -> f64 {
        p.dims
            .iter()
            .enumerate()
            .map(|(d, dim)| ((a.genes[d] - b.genes[d]) / dim.span()).powi(2))
            .sum()
    };
    (0..pop.len())
        .map(|i| {
            let mut others: Vec<(f64, usize)> =
                (0..pop.len()).filter(|&j| j != i).map(|j| (dist(&pop[i], &pop[j]), j)).collect();
            others.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            others.into_iter().take(k).map(|(_, j)| j).collect()
        })
        .collect()
}

/// NSGA-II selection with DE/rand/1/bin trial vectors from neighbourhood mates.
fn nsde(
    problem: &Problem,
    s: &SolverSpec,
    ev: &mut Evaluator,
    rng: &mut Rng,
    initial: &[f64],
    initial_eval: &Evaluation,
) -> ParetoRun {
    let n = problem.dims.len();
    let pop_size = s.population;
    let front_size = s.front_size.unwrap_or(pop_size).max(1);
    let mut archive = Archive {
        members: Vec::new(),
        cap: front_size.saturating_mul(20).max(200),
    };
    let mut least_violating = Member {
        genes: initial.to_vec(),
        eval: initial_eval.clone(),
    };

    let mut genes: Vec<Vec<f64>> = vec![initial.to_vec()];
    while genes.len() < pop_size {
        genes.push(problem.dims.iter().map(|d| d.snap(d.min + rng.unit() * d.span())).collect());
    }
    let scores = ev.run(&genes);
    let mut pop: Vec<Member> = genes
        .into_iter()
        .zip(scores)
        .filter_map(|(g, e)| e.map(|eval| Member { genes: g, eval }))
        .collect();

    let absorb = |members: &[Member], archive: &mut Archive, least: &mut Member| -> bool {
        let mut entered = false;
        for m in members {
            entered |= archive.offer(problem, m);
            if category(&m.eval) == 1
                && category(&least.eval) >= 1
                && (category(&least.eval) == 2 || m.eval.violation < least.eval.violation)
            {
                *least = m.clone();
            }
        }
        entered
    };
    absorb(&pop, &mut archive, &mut least_violating);

    let measure = |sc: &HvScale, archive: &Archive| -> f64 {
        // Exact hypervolume by slicing grows like n^(m-1); measure a thinned copy of a large
        // archive when there are three or more objectives.
        if problem.objectives.len() >= 3 && archive.members.len() > HV_POINTS {
            return sc.hypervolume(problem, &least_crowded(problem, &archive.members, HV_POINTS));
        }
        sc.hypervolume(problem, &archive.members)
    };
    let mut scale: Option<HvScale> = None;
    // Returns the hypervolume and whether the scale was (re)set from the archive. The scale is
    // reset when the front has grown past the reference box, since designs outside the box add
    // nothing and the trace would stay flat while the front is still widening.
    let trace = |archive: &Archive, scale: &mut Option<HvScale>| -> (Option<f64>, bool) {
        if archive.members.is_empty() {
            return (None, false);
        }
        let reset = scale.as_ref().is_none_or(|sc| sc.outgrown(problem, &archive.members));
        if reset {
            *scale = Some(HvScale::from_front(problem, &archive.members));
        }
        let sc = scale.as_ref().expect("scale was just set");
        (Some(measure(sc, archive)), reset)
    };
    let violation_of = |least: &Member, archive: &Archive| -> Option<f64> {
        (archive.members.is_empty() && category(&least.eval) == 1).then_some(least.eval.violation)
    };
    let (mut best_hv, _) = trace(&archive, &mut scale);
    let mut best_violation = violation_of(&least_violating, &archive);
    let mut history = vec![ParetoHistoryEntry {
        generation: 0,
        evaluations: ev.evaluations,
        front_size: archive.members.len(),
        hypervolume: best_hv,
        rescaled: false,
        violation: best_violation,
    }];
    let mut stagnant = 0;
    let mut stop_reason = format!("finished {} generations", s.generations);

    for generation in 1..s.generations {
        if ev.remaining() == 0 {
            stop_reason = "reached max_evaluations".into();
            break;
        }
        let size = pop.len();
        if size < 4 {
            stop_reason = "population too small to continue (evaluation budget)".into();
            break;
        }
        // Mates come mostly from the nearest designs in gene space (as in MOEA/D-DE): the
        // population spreads along the whole front, so differences between far-apart designs
        // are big random jumps, while differences between neighbours refine the front locally.
        let neighbours = gene_neighbours(problem, &pop, NEIGHBOURS.min(size - 1));
        let mut trials: Vec<Vec<f64>> = Vec::with_capacity(size);
        for i in 0..size {
            let local = rng.unit() < LOCAL_MATING;
            let pick = |rng: &mut Rng, avoid: &[usize]| loop {
                let r = if local {
                    neighbours[i][rng.below(neighbours[i].len())]
                } else {
                    rng.below(size)
                };
                if !avoid.contains(&r) {
                    break r;
                }
            };
            let r1 = pick(rng, &[i]);
            let r2 = pick(rng, &[i, r1]);
            let r3 = pick(rng, &[i, r1, r2]);
            let f = 0.5 + 0.5 * rng.unit();
            let forced = rng.below(n);
            let mut trial: Vec<f64> = (0..n)
                .map(|k| {
                    if k == forced || rng.unit() < 0.9 {
                        let d = &problem.dims[k];
                        let mut v = pop[r1].genes[k] + f * (pop[r2].genes[k] - pop[r3].genes[k]);
                        let anchor = pop[i].genes[k];
                        if v < d.min {
                            v = d.min + rng.unit() * (anchor - d.min);
                        } else if v > d.max {
                            v = d.max - rng.unit() * (d.max - anchor);
                        }
                        d.snap(v)
                    } else {
                        pop[i].genes[k]
                    }
                })
                .collect();
            let mut nudges = 0;
            while nudges < 4 && (ev.is_known(&trial) || trials.contains(&trial)) {
                let k = rng.below(n);
                let d = &problem.dims[k];
                let jump = match d.step {
                    Some(st) => st * (1.0 + rng.below(3) as f64) * if rng.unit() < 0.5 { -1.0 } else { 1.0 },
                    None => rng.normal() * 0.05 * d.span(),
                };
                trial[k] = d.snap(trial[k] + jump);
                nudges += 1;
            }
            trials.push(trial);
        }

        let scores = ev.run(&trials);
        let offspring: Vec<Member> = trials
            .into_iter()
            .zip(scores)
            .filter_map(|(g, e)| e.map(|eval| Member { genes: g, eval }))
            .collect();
        absorb(&offspring, &mut archive, &mut least_violating);

        // Parents and offspring compete; duplicates (cache hits) would only crowd the front.
        let mut combined = pop;
        for o in offspring {
            if !combined.iter().any(|m| m.genes == o.genes) {
                combined.push(o);
            }
        }
        pop = select(problem, combined, pop_size);

        let (hv, rescaled) = trace(&archive, &mut scale);
        let violation = violation_of(&least_violating, &archive);
        // Compare with the best so far, so a dip from thinning followed by a recovery does not
        // count as progress. A reset scale means the front grew past the old box, which is
        // progress, and the old best is not comparable any more. Before anything is feasible,
        // progress is a drop in the least violation.
        let improved = match (best_hv, hv) {
            (_, Some(_)) if rescaled => true,
            (Some(a), Some(b)) => b > a + 1e-6 * a.abs().max(1e-12),
            (None, None) => match (best_violation, violation) {
                (Some(a), Some(b)) => b < a - 1e-9 * a.abs().max(1e-12),
                (None, Some(_)) => true,
                _ => false,
            },
            _ => false,
        };
        if improved {
            best_hv = hv;
            best_violation = violation;
        }
        stagnant = if improved { 0 } else { stagnant + 1 };
        history.push(ParetoHistoryEntry {
            generation,
            evaluations: ev.evaluations,
            front_size: archive.members.len(),
            hypervolume: hv,
            rescaled,
            violation,
        });

        if s.max_stagnant > 0 && stagnant >= s.max_stagnant {
            stop_reason = format!("front did not improve for {} generations", s.max_stagnant);
            break;
        }
        if ev.remaining() == 0 {
            stop_reason = "reached max_evaluations".into();
            break;
        }
    }

    let front = thin(problem, archive.members, front_size);
    ParetoRun {
        front,
        least_violating,
        history,
        stop_reason,
    }
}

/// The design closest to the ideal point once each objective is scaled to the front's range.
fn balanced_index(p: &Problem, front: &[Member]) -> usize {
    let m = p.objectives.len();
    let mut lo = vec![f64::INFINITY; m];
    let mut hi = vec![f64::NEG_INFINITY; m];
    for mem in front {
        for i in 0..m {
            let v = p.signed(&mem.eval, i);
            lo[i] = lo[i].min(v);
            hi[i] = hi[i].max(v);
        }
    }
    let dist = |mem: &Member| -> f64 {
        (0..m)
            .map(|i| {
                let span = hi[i] - lo[i];
                if span > 0.0 { ((p.signed(&mem.eval, i) - lo[i]) / span).powi(2) } else { 0.0 }
            })
            .sum()
    };
    (0..front.len())
        .min_by(|&a, &b| dist(&front[a]).total_cmp(&dist(&front[b])).then(a.cmp(&b)))
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::default_registry;
    use crate::eval::evaluate;
    use crate::optimize::optimize;
    use crate::error::GraphError;

    /// Schaffer's problem: f1 = x^2, f2 = (x - 2)^2. The Pareto set is x in [0, 2].
    fn schaffer() -> GraphDoc {
        serde_json::from_value(serde_json::json!({
            "nodes": [
                { "id": "x", "op": "math_add", "inputs": { "a": 5.0, "b": 0.0 } },
                { "id": "xm2", "op": "math_sub", "inputs": { "b": 2.0 } },
                { "id": "f1", "op": "math_pow", "inputs": { "exponent": 2.0 } },
                { "id": "f2", "op": "math_pow", "inputs": { "exponent": 2.0 } }
            ],
            "wires": [
                { "from": "x.result", "to": "f1.base" },
                { "from": "x.result", "to": "xm2.a" },
                { "from": "xm2.result", "to": "f2.base" }
            ],
            "outputs": ["f1.result", "f2.result"]
        }))
        .unwrap()
    }

    fn schaffer_spec() -> OptimizeSpec {
        serde_json::from_value(serde_json::json!({
            "genes": [{ "name": "x", "input": "x.a", "min": -10, "max": 10 }],
            "objectives": [{ "output": "f1.result" }, { "output": "f2.result" }],
            "solver": { "population": 20, "generations": 40, "seed": 3, "max_stagnant": 0 }
        }))
        .unwrap()
    }

    #[test]
    fn schaffer_front_spans_the_pareto_set_deterministically() {
        let reg = default_registry();
        let spec = schaffer_spec();
        let out = optimize_pareto(&schaffer(), &spec, &reg).unwrap();
        let r = &out.report;
        assert!(r.feasible);
        assert_eq!(r.front.len(), 20);
        let xs: Vec<f64> = r.front.iter().map(|s| s.genes[0].value).collect();
        assert!(xs.iter().all(|&x| (-0.02..=2.02).contains(&x)), "{xs:?}");
        // Both ends of the trade-off are reached, and the front is spread along it.
        assert!(xs.iter().copied().fold(f64::INFINITY, f64::min) < 0.05);
        assert!(xs.iter().copied().fold(f64::NEG_INFINITY, f64::max) > 1.95);
        // Sorted by the first objective; the second then gets worse.
        for w in r.front.windows(2) {
            assert!(w[0].objectives[0] <= w[1].objectives[0]);
            assert!(w[0].objectives[1] >= w[1].objectives[1]);
        }
        // The balanced design sits near the middle, x = 1.
        let b = r.balanced.unwrap();
        assert!((r.front[b].genes[0].value - 1.0).abs() < 0.2, "{:?}", r.front[b]);
        // Hypervolume grows and settles; thinning a full archive may cost a little of it.
        let hv: Vec<f64> = r.history.iter().filter_map(|h| h.hypervolume).collect();
        let peak = hv.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        assert!(hv[hv.len() - 1] > 0.99 * peak && hv[hv.len() - 1] > hv[0], "{hv:?}");
        // Each written graph carries its design.
        for (g, sum) in out.front_graphs.iter().zip(&r.front) {
            let x = g.nodes.iter().find(|n| n.id == "x").unwrap();
            assert_eq!(x.inputs["a"].as_f64().unwrap(), sum.genes[0].value);
        }

        let mut spec1 = spec.clone();
        spec1.solver.threads = 1;
        let again = optimize_pareto(&schaffer(), &spec1, &reg).unwrap().report;
        let objs = |r: &ParetoReport| r.front.iter().map(|s| s.objectives.clone()).collect::<Vec<_>>();
        assert_eq!(objs(r), objs(&again));
        assert_eq!(r.evaluations, again.evaluations);
    }

    #[test]
    fn constraints_cut_the_front_and_maximize_flips_the_order() {
        // Maximize g = -f1 (same as minimizing f1) and minimize f2 with x <= 1.5.
        let reg = default_registry();
        let mut doc = schaffer();
        doc.nodes.push(
            serde_json::from_value(serde_json::json!({ "id": "neg", "op": "math_mul", "inputs": { "b": -1.0 } }))
                .unwrap(),
        );
        doc.wires.push(serde_json::from_value(serde_json::json!({ "from": "f1.result", "to": "neg.a" })).unwrap());
        let spec: OptimizeSpec = serde_json::from_value(serde_json::json!({
            "genes": [{ "name": "x", "input": "x.a", "min": -10, "max": 10, "step": 0.05 }],
            "objectives": [{ "output": "neg.result", "goal": "maximize" }, { "output": "f2.result" }],
            "constraints": [{ "output": "x.result", "max": 1.5 }],
            "solver": { "population": 16, "generations": 40, "seed": 5, "max_stagnant": 0, "front_size": 8 }
        }))
        .unwrap();
        let r = optimize_pareto(&doc, &spec, &reg).unwrap().report;
        assert!(r.feasible);
        assert_eq!(r.front.len(), 8);
        let xs: Vec<f64> = r.front.iter().map(|s| s.genes[0].value).collect();
        assert!(xs.iter().all(|&x| (-1e-9..=1.5 + 1e-9).contains(&x)), "{xs:?}");
        // Best first on objective 0 (maximize): x = 0 gives -0 at the top.
        assert!(r.front[0].objectives[0] >= r.front[7].objectives[0]);
        assert!(xs[0].abs() < 1e-9 && (xs[7] - 1.5).abs() < 1e-9, "{xs:?}");
        assert!(r.front.iter().all(|s| s.feasible && s.constraints[0].satisfied));
    }

    #[test]
    fn nothing_feasible_reports_the_least_violating_design() {
        let reg = default_registry();
        let mut spec = schaffer_spec();
        spec.constraints = serde_json::from_value(serde_json::json!([{ "output": "f1.result", "min": 1000 }])).unwrap();
        spec.solver.generations = 10;
        let r = optimize_pareto(&schaffer(), &spec, &reg).unwrap().report;
        assert!(!r.feasible);
        assert!(r.balanced.is_none());
        assert_eq!(r.front.len(), 1);
        // |x| = 10 gives f1 = 100, the closest to 1000.
        assert!((r.front[0].genes[0].value.abs() - 10.0).abs() < 0.5, "{:?}", r.front[0]);
    }

    #[test]
    fn single_objective_solver_refuses_several_objectives_and_specs_are_checked() {
        let reg = default_registry();
        let Err(GraphError::Validation(report)) = optimize(&schaffer(), &schaffer_spec(), &reg) else {
            panic!("expected validation error");
        };
        assert_eq!(report.issues[0].code, "optimize_multi_objective");

        let mut both = schaffer_spec();
        both.objective = Some(both.objectives[0].clone());
        both.solver.method = super::super::Method::Annealing;
        let Err(GraphError::Validation(report)) = optimize_pareto(&schaffer(), &both, &reg) else {
            panic!("expected validation error");
        };
        let codes: Vec<&str> = report.issues.iter().map(|i| i.code).collect();
        assert_eq!(codes, ["optimize_both_objectives"]);

        let mut none = schaffer_spec();
        none.objectives.clear();
        let Err(GraphError::Validation(report)) = optimize_pareto(&schaffer(), &none, &reg) else {
            panic!("expected validation error");
        };
        assert_eq!(report.issues[0].code, "optimize_no_objective");

        let mut annealing = schaffer_spec();
        annealing.solver.method = super::super::Method::Annealing;
        let Err(GraphError::Validation(report)) = optimize_pareto(&schaffer(), &annealing, &reg) else {
            panic!("expected validation error");
        };
        assert_eq!(report.issues[0].code, "optimize_bad_solver");

        // front_size must leave room for one design per objective and stay bounded.
        for fs in [1usize, 10_001] {
            let mut sized = schaffer_spec();
            sized.solver.front_size = Some(fs);
            let Err(GraphError::Validation(report)) = optimize_pareto(&schaffer(), &sized, &reg) else {
                panic!("expected validation error for front_size {fs}");
            };
            assert_eq!(report.issues[0].code, "optimize_bad_solver", "{fs}");
        }

        // A single entry in `objectives` is checked under the name the spec uses.
        let mut typo = schaffer_spec();
        typo.objectives.truncate(1);
        typo.objectives[0].output = "f1.nope".into();
        let Err(GraphError::Validation(report)) = optimize_pareto(&schaffer(), &typo, &reg) else {
            panic!("expected validation error");
        };
        assert!(report.issues[0].message.contains("optimize.objectives[0]"), "{:?}", report.issues[0]);
    }

    #[test]
    fn a_single_objective_still_lists_objective_values() {
        let reg = default_registry();
        let mut spec = schaffer_spec();
        spec.objectives.truncate(1);
        let r = optimize_pareto(&schaffer(), &spec, &reg).unwrap().report;
        assert!(r.feasible);
        assert_eq!(r.objectives.len(), 1);
        assert!(r.front.iter().all(|s| s.objectives.len() == 1));
        assert_eq!(r.initial.objectives.len(), 1);
    }

    #[test]
    fn search_for_feasibility_is_not_cut_short_while_violation_drops() {
        // Feasible only for x in [0.9, 1.1] of [-1000, 1000]: random designs all violate, but
        // the violation keeps falling. A short max_stagnant must not stop that search.
        let reg = default_registry();
        let mut spec = schaffer_spec();
        spec.genes[0].min = -1000.0;
        spec.genes[0].max = 1000.0;
        spec.constraints =
            serde_json::from_value(serde_json::json!([{ "output": "x.result", "min": 0.9, "max": 1.1 }])).unwrap();
        spec.solver.population = 10;
        spec.solver.generations = 300;
        spec.solver.max_stagnant = 8;
        let mut doc = schaffer();
        doc.nodes[0].inputs.insert("a".into(), serde_json::json!(900.0));
        let r = optimize_pareto(&doc, &spec, &reg).unwrap().report;
        let trail: Vec<Option<f64>> = r.history.iter().map(|h| h.violation).collect();
        assert!(r.feasible, "stopped: {} after {} generations: {trail:?}", r.stop_reason, r.generations);
        let first = r.history.iter().find_map(|h| h.violation).expect("starts infeasible");
        assert!(first > 1.0);
        // Reaching the feasible region took longer than max_stagnant generations, so counting
        // only hypervolume growth would have stopped the run before it got there.
        let found = r.history.iter().position(|h| h.hypervolume.is_some()).unwrap();
        assert!(found > spec.solver.max_stagnant, "feasible at generation {found}");
        assert!(r.front.iter().all(|s| (0.9..=1.1).contains(&s.genes[0].value)));
    }

    #[test]
    fn the_hypervolume_box_is_reset_when_the_front_outgrows_it() {
        let reg = default_registry();
        let p = Problem::compile(&schaffer(), &schaffer_spec(), &reg).unwrap();
        let member = |f1: f64, f2: f64| Member {
            genes: vec![0.0],
            eval: Evaluation {
                objectives: vec![f1, f2],
                violation: 0.0,
                constraint_ranges: Vec::new(),
                error: None,
            },
        };
        // From a single design the box is small; a much heavier but stiffer design lies past
        // it, so the trace must rescale rather than ignore it.
        let first = [member(1.0, 1.0)];
        let sc = HvScale::from_front(&p, &first);
        assert!(!sc.outgrown(&p, &first));
        let wider = [member(1.0, 1.0), member(3.0, 0.5)];
        assert!(sc.outgrown(&p, &wider));
        let rescaled = HvScale::from_front(&p, &wider);
        assert!(!rescaled.outgrown(&p, &wider));
        assert!(rescaled.hypervolume(&p, &wider) > rescaled.hypervolume(&p, &first));
    }

    #[test]
    fn three_objectives_cover_a_surface_front() {
        // f1 = x, f2 = y, f3 = (x - 1)^2 + (y - 1)^2 on [0, 1]^2: every design in the square is
        // Pareto-optimal (lowering x or y raises f3), so the front is a surface.
        let reg = default_registry();
        let doc: GraphDoc = serde_json::from_value(serde_json::json!({
            "nodes": [
                { "id": "x", "op": "math_add", "inputs": { "a": 0.5, "b": 0.0 } },
                { "id": "y", "op": "math_add", "inputs": { "a": 0.5, "b": 0.0 } },
                { "id": "dx", "op": "math_sub", "inputs": { "b": 1.0 } },
                { "id": "dy", "op": "math_sub", "inputs": { "b": 1.0 } },
                { "id": "dx2", "op": "math_pow", "inputs": { "exponent": 2.0 } },
                { "id": "dy2", "op": "math_pow", "inputs": { "exponent": 2.0 } },
                { "id": "f3", "op": "math_add" }
            ],
            "wires": [
                { "from": "x.result", "to": "dx.a" },
                { "from": "y.result", "to": "dy.a" },
                { "from": "dx.result", "to": "dx2.base" },
                { "from": "dy.result", "to": "dy2.base" },
                { "from": "dx2.result", "to": "f3.a" },
                { "from": "dy2.result", "to": "f3.b" }
            ],
            "outputs": ["f3.result"]
        }))
        .unwrap();
        let spec: OptimizeSpec = serde_json::from_value(serde_json::json!({
            "genes": [
                { "name": "x", "input": "x.a", "min": -1, "max": 2 },
                { "name": "y", "input": "y.a", "min": -1, "max": 2 }
            ],
            "objectives": [{ "output": "x.result" }, { "output": "y.result" }, { "output": "f3.result" }],
            "constraints": [{ "output": "x.result", "min": 0 }, { "output": "y.result", "min": 0 }],
            "solver": { "population": 30, "generations": 60, "seed": 2, "max_stagnant": 0, "front_size": 12 }
        }))
        .unwrap();
        let r = optimize_pareto(&doc, &spec, &reg).unwrap().report;
        assert!(r.feasible);
        assert_eq!(r.front.len(), 12);
        // A finite run approximates a surface front, so a few designs may sit just outside the
        // true Pareto set (no evaluated design happens to beat them); most must be inside.
        let inside = r
            .front
            .iter()
            .filter(|s| s.genes.iter().all(|g| (0.0..=1.05).contains(&g.value)))
            .count();
        assert!(inside >= 9, "{:?}", r.front);
        // The best end of each objective is kept.
        for i in 0..3 {
            let best = r.front.iter().map(|s| s.objectives[i]).fold(f64::INFINITY, f64::min);
            assert!(best < 0.02, "objective {i}: {best}");
        }
        assert!(r.history.last().unwrap().hypervolume.is_some());
    }

    #[test]
    fn hypervolume_matches_hand_values() {
        // 2D: points (0, 1) and (1, 0) with reference (2, 2): 2*1 + 1*1 = 3.
        assert!((hypervolume(vec![vec![0.0, 1.0], vec![1.0, 0.0]], &[2.0, 2.0]) - 3.0).abs() < 1e-12);
        // 3D: a single point at the origin with reference (1, 2, 3) is the box 6.
        assert!((hypervolume(vec![vec![0.0, 0.0, 0.0]], &[1.0, 2.0, 3.0]) - 6.0).abs() < 1e-12);
        // 3D: two boxes [0,1]^3 + shifted, union by inclusion-exclusion.
        let v = hypervolume(vec![vec![0.0, 0.0, 1.0], vec![1.0, 1.0, 0.0]], &[2.0, 2.0, 2.0]);
        // Box A: 2*2*1 = 4, box B: 1*1*2 = 2, overlap 1*1*1 = 1.
        assert!((v - 5.0).abs() < 1e-12, "{v}");
        // Dominated points add nothing.
        assert!((hypervolume(vec![vec![0.0, 0.0], vec![1.0, 1.0]], &[2.0, 2.0]) - 4.0).abs() < 1e-12);
    }

    #[test]
    fn truss_tradeoff_example_gives_a_front_of_safe_designs() {
        let reg = default_registry();
        let doc: GraphDoc =
            serde_json::from_str(include_str!("../../../../examples/truss_tower_tradeoff.json")).unwrap();
        let mut spec = doc.optimize.clone().expect("example carries an optimize block");
        spec.solver.population = 16;
        spec.solver.generations = 15;
        spec.solver.front_size = Some(8);
        let out = optimize_pareto(&doc, &spec, &reg).unwrap();
        let r = &out.report;
        assert!(r.feasible, "{r:?}");
        assert!(r.front.len() >= 4, "{}", r.front.len());
        assert_eq!(r.failed_evaluations, 0);
        // Lighter designs deflect more.
        for w in r.front.windows(2) {
            assert!(w[0].objectives[0] <= w[1].objectives[0]);
            assert!(w[0].objectives[1] >= w[1].objectives[1]);
        }
        assert!(r.front.iter().all(|s| s.feasible));
        // Re-evaluating a written graph reproduces its reported values.
        let b = r.balanced.unwrap();
        let check = evaluate(&out.front_graphs[b], &reg).unwrap();
        let num = |name: &str| {
            check.outputs.iter().find(|(e, _)| e == name).unwrap().1.iter_items().next().unwrap().as_number().unwrap()
        };
        assert!((num("fe.mass_kg") - r.front[b].objectives[0]).abs() < 1e-12);
        assert!((num("fe.max_displacement_mm") - r.front[b].objectives[1]).abs() < 1e-12);
    }
}
