# AI Guide: Designing Parametric 3D Models

This guide is written for AI agents generating 3D geometry via CLI or MCP.

## 1. Recommended Agent Loop

Always follow this closed-loop workflow so you catch errors and verify geometry visually before finishing:

1. **Discover operators** (once per session):
   - CLI: `locust catalog --json`
   - MCP: `catalog` (optional `category`: `list`, `tree`, `math`, `logic`, `point`, `vector`, `curve`, `transform`, `mesh`, `boolean`, `brep`, `structure`)
2. **Validate statically** before expensive ops (`multipipe`, `brep_*`):
   - CLI: `locust validate graph.json --json` (or pipe via stdin: `locust validate - --json`)
   - MCP: `validate_graph`
3. **Render & visually inspect** (multimodal check):
   - CLI: `locust render graph.json --out preview.png --view quad`
   - MCP: `render_graph` (returns both `InspectionReport` JSON and an inline base64 `image/png` block)
   - Check proportions, orientation, unintended overlaps, and `combined_mesh_stats.bbox` / `size` / `is_watertight`.
4. **Optimize (optional)**: tune numeric inputs for an objective under constraints:
   - CLI: `locust optimize graph.json --out best.json --json`
   - MCP: `optimize_graph`
   - With two or more `objectives` the same command returns the trade-off (Pareto front) instead of one best design.
5. **Export final CAD/3D artifact**:
   - CLI: `locust eval graph.json --out model.step --json` (also `.glb`, `.stl`, `.obj`)
   - MCP: `eval_graph`

## 2. Graph JSON Schema

```json
{
  "version": "0.1",
  "name": "my_design",
  "description": "Short summary",
  "nodes": [
    {
      "id": "unique_node_id",
      "op": "operator_name",
      "inputs": {
        "port_name": 10.0,
        "point_port": [0.0, 0.0, 5.0]
      }
    }
  ],
  "wires": [
    { "from": "source_node.output_port", "to": "target_node.input_port" }
  ],
  "outputs": ["final_node.output_port"]
}
```

**`outputs` decides what runs**: only the nodes the listed endpoints depend on are evaluated; the others are listed under `skipped_nodes` in the report (validation still checks every node). Omit `outputs` to evaluate every node and get all sink-node outputs.

### Static Validation Rules (Violations Fail Before Eval)
- Every `node.id` must be unique, non-empty, and contain no `.` character.
- Endpoints use `"node_id.port_name"`.
- A port **cannot** have both an inline literal in `inputs` AND an incoming wire in `wires`.
- A port **cannot** receive two incoming wires (use `merge_lists` or `merge_mesh` to combine).
- The graph must be a DAG (no cycles).
- Inline literal types:
  - `number`: JSON float/int (ints coerce to `number`)
  - `int`: JSON integer
  - `bool`: `true` / `false`
  - `point` / `vector`: `[x, y, z]` (or `[[x, y, z], ...]` for a list)
  - `curve`, `mesh`, `brep`: cannot be written inline; wire from a node.

## 3. DataTrees & List Matching (Grasshopper Semantics)

Every wire carries a `DataTree<Value>` mapping branch paths (`{0}`, `{0;1}`, …) to ordered lists:

- **Longest-List matching**: Combining a 25-item list with a 1-item scalar automatically repeats the scalar 25 times.
- **Branch matching**: A single-branch tree `{0}` broadcasts across every branch of a multi-branch tree (e.g. `grid_2d` columns `{0;0}..{0;N}`).
- **Access modes** (shown in `catalog --json`):
  - `item`: runs per matched item across branches (e.g. `distance`, `rotate_curve`, `box`).
  - `list`: consumes an entire branch at once (e.g. `loft`, `remap`, `merge_mesh`, `multipipe`, `brep_pipe`, `dispatch`).
  - `tree`: transforms branch topology (`flatten`, `graft`).

### Common Pitfalls & Best Practices
- **`grid_2d` is grouped by column** (`{0;ix}`). Insert a `flatten` node before `remap` or `merge_mesh` if you want global remapping or a single merged mesh.
- **Units are explicit in port names**: `math_sin` / `math_cos` take `radians`; `rotate_curve` / `rotate_mesh` / `rotate_brep` / `brep_revolve` take `angle_deg`.
- **Per-floor scaling/rotation**: When scaling or rotating a stack of curves at different Z heights, wire each curve's center point into `origin` — otherwise scaling around `[0, 0, 0]` scales Z heights too.
- **B-Rep booleans (`brep_union`, `brep_difference`, `brep_intersection`)**: Avoid exact coplanar overlapping faces between solids. Extend cutters slightly past the base solid (e.g. bore `z = -0.5` through a plate at `z = 0..2`) and extend unioned bosses slightly inside the base.
- **`loft` / `brep_loft`**: All input curves must have identical vertex counts and matching `closed` state.
- **Curve parameters are normalized by length**: `t` on `divide_curve`, `point_on_curve` and `curve_closest_point` runs from 0 (start) to 1 (end) along the curve's length, not a raw spline parameter. `divide_curve` gives `count + 1` points on an open curve but `count` on a closed one (no repeated start).
- **True/false logic**: `greater_than`, `less_than` and `equals` output `bool`, which wires into `logic_and` / `logic_or` / `logic_not`, `if_else.condition` or `dispatch.pattern`. A `number` cannot be wired into a `bool` port. Use `equals` (with its `tolerance`) instead of exact float comparison. `math_div` and `math_mod` reject a zero divisor.
- **Filtering a list by a test**: wire the list into `dispatch.values` and a comparison of the same list into `dispatch.pattern`; `a` holds the items that passed, `b` the rest.
- **Trusses (many separate struts)**: wire a list of start points and a list of end points into `line` (one strut per pair), then into `multipipe`. `multipipe.radius` takes one value for every curve, or one per curve in the same order (e.g. legs thicker than braces); any other count is an error.

## 4. Choosing Mesh vs. B-Rep & Export Formats

| Goal | Operators to Use | Best Export Formats |
| --- | --- | --- |
| CNC / Mechanical CAD (exact cylinders, planes, spheres, NURBS) | `brep_box`, `brep_cylinder`, `brep_sphere`, `brep_extrude`, `brep_revolve`, `brep_loft`, `brep_pipe`, `brep_union`/`difference`/`intersection` | `.step` (`advanced_nurbs_brep`), `.glb`, `.stl`, `.obj` |
| Organic lattices / MultiPipe / Voronoi frames | `space_truss_dish`, `multipipe`, `color_by_curves`, `subdivide_mesh`, `smooth_mesh` | `.glb` (preserves per-face colors), `.stl`, `.obj`, `.step` (`faceted_brep`) |
| Generative architecture / attractors / mesh CSG | `series`, `range`, `grid_2d`, `polygon`, `bspline_curve`, `loft`, `csg_*` | `.glb`, `.stl`, `.obj`, `.step` (`faceted_brep`) |

**STEP export behavior**:
- If the graph outputs `brep` solids → exports exact NURBS ISO 10303-21 (`step_mode: "advanced_nurbs_brep"`).
- If the graph outputs only `mesh` → automatically falls back to ISO 10303-21 AP214 `FACETED_BREP` (`step_mode: "faceted_brep"`).
- For `render` or `.glb`/`.stl`/`.obj` on B-Rep graphs, solids are automatically tessellated.

## 5. Operator Quick Reference (76 Operators)

- **List & Tree**: `series`, `range`, `flatten`, `graft`, `list_item`, `merge_lists`
- **Math**: `math_add`, `math_sub`, `math_mul`, `math_div`, `math_mod`, `math_pow`, `math_abs`, `math_min`, `math_max`, `math_sin`, `math_cos`, `remap`
- **Logic**: `greater_than`, `less_than`, `equals`, `logic_and`, `logic_or`, `logic_not`, `if_else`, `dispatch`
- **Point & Vector**: `point`, `vector`, `grid_2d`, `distance`, `point_offset`
- **Curve**: `polygon`, `rectangle`, `polyline`, `line`, `bezier_curve`, `bspline_curve`, `space_truss_dish`, `curve_length`, `divide_curve`, `point_on_curve`, `curve_closest_point`
- **Transform**: `move_curve`, `rotate_curve`, `scale_curve`, `move_mesh`, `rotate_mesh`, `scale_mesh`, `move_brep`, `rotate_brep`, `scale_brep`
- **Mesh**: `box`, `cylinder`, `sphere`, `extrude`, `loft`, `merge_mesh`, `subdivide_mesh`, `smooth_mesh`, `multipipe`, `color_by_curves`
- **Mesh CSG Boolean**: `csg_union`, `csg_difference`, `csg_intersection`
- **Exact NURBS B-Rep**: `brep_box`, `brep_cylinder`, `brep_sphere`, `brep_extrude`, `brep_revolve`, `brep_loft`, `brep_pipe`, `brep_union`, `brep_difference`, `brep_intersection`, `brep_to_mesh`
- **Structure**: `truss_analysis`

Run `locust catalog --json` for exact port names, types, access modes, and defaults.

### Structural Analysis (`truss_analysis`)

`truss_analysis` is a Karamba-style linear-elastic check of a pin-jointed 3D truss (direct stiffness method, pure Rust):

- **Inputs**: `elements` (curves, usually from `line`; every segment is a bar), `supports` + `support_fixity` (`[x, y, z]`, 1 = fixed), `load_points` + `loads_kn`, and per-curve sections `area_mm2`, `e_modulus_mpa` (default steel 210000), `yield_mpa` (default 235), `inertia_mm4` (0 skips the Euler buckling check), `density_kg_m3` with `self_weight`.
- **Units**: geometry stays in model units; set `model_unit_m` (`0.001` for a model drawn in mm). Loads are kN, sections mm, stresses MPa, displacements mm.
- **Outputs**: `members` (after splitting), `axial_force_kn` (tension +), `stress_mpa`, `utilization` (per member, above 1 is overloaded), `nodes`, `displacement_mm`, `reactions_kn` (in `supports` order), `max_displacement_mm`, `max_utilization`, `mass_kg` (total member mass), `deformed` curves and a `mesh` coloured by utilization (blue 0 → green → yellow → red at 1, magenta above 1) to `render` or export as `.glb`.
- **Reading results**: `eval --json` lists number, point and vector outputs inline under each output's `values` (up to 200 items) with a `number_range`.
- **Stability**: a pin-jointed node whose members all lie in one plane can move out of that plane. That direction is restrained automatically when it carries no load, in any orientation (e.g. out of plane for a flat or tilted truss). A load along it fails the evaluation, naming the node and direction. Add a member out of that plane or a support.
- Supports and loads must sit on member end points (within `tolerance`). Members are split where another node lies on them (`split_at_nodes`), so braces that end mid-span connect.

### Optimization (`locust optimize`, Galapagos-style)

`locust optimize` changes numeric literal inputs (*genes*, like Grasshopper number sliders) to minimize or maximize one numeric output (the *objective*) while keeping other outputs within bounds (*constraints*). Put the setup in an `optimize` block of the graph or pass `--spec setup.json`. `eval`, `validate` and `render` do not run the block, but they parse it with the graph, so a malformed block or an unknown key in it (even a note) fails every command:

```json
"optimize": {
  "genes": [
    { "name": "leg_diameter_mm", "input": "leg_d.start", "min": 10, "max": 60, "step": 0.1 },
    { "input": "pts.points", "pointer": "/2/1", "min": 0, "max": 5 },
    { "input": "sizes.a", "count": 22, "min": 50, "max": 400, "step": 1 },
    { "name": "apex_z", "targets": [{ "input": "bars.end", "pointer": "/0/2" }, { "input": "bars.end", "pointer": "/1/2" }], "min": 500, "max": 2000 }
  ],
  "objective": { "output": "fe.mass_kg", "goal": "minimize" },
  "constraints": [
    { "output": "fe.max_utilization", "max": 1.0 },
    { "output": "fe.max_displacement_mm", "max": 5.0 },
    { "output": "fe.utilization", "reduce": "mean", "min": 0.3 }
  ],
  "solver": { "method": "evolutionary", "population": 40, "generations": 50, "seed": 1, "max_stagnant": 20 }
}
```

- **Genes** point at a literal (unwired) input `"node.port"`. A number or int port takes the value directly; for anything else use `pointer` (RFC 6901 into the literal as written, e.g. `"/2/1"` = y of the third point). `count: n` makes `n` independent genes written as a list (with `pointer`, the pointer must reach a list, e.g. `"/2"` for all three coordinates of the third point). `targets` ties several places to one value (e.g. a node shared by two members). `step` makes the gene discrete; an integer `min` and `step` give JSON integers. Genes start at the value already in the graph (its literal, else the port default; or `initial`), so the report compares against the current design. A start value outside `[min, max]` or off the `step` grid is moved to the nearest allowed value, and the report's `notes` say so.
- **Objective / constraints** name any numeric output (number or int ports; a mesh, curve or point output is rejected up front). One with several numbers needs `reduce` (`sum`, `mean`, `min`, `max`) for the objective; a constraint without `reduce` applies to every number. Drive geometry from genes through math nodes (e.g. tube `D`, `t` → `area_mm2`, `inertia_mm4`) so derived inputs stay consistent; `truss_analysis.mass_kg` is the usual weight objective.
- **Solver**: `evolutionary` (differential evolution, default) or `annealing`. Feasible candidates beat infeasible ones; infeasible ones compare by total constraint excess; a candidate whose evaluation fails (e.g. a mechanism) counts as infeasible. Runs are deterministic per `seed` (threads change speed, not results). The budget is `population × generations` evaluations unless `max_evaluations` is set; `max_stagnant` stops early (0 = never).
- **Output**: initial vs best objective, genes and constraints, a per-generation `history`, and with `--out best.json` the graph with the best genes written in (keeps the `optimize` block, so a rerun continues from there). `--seed`, `--method`, `--max-evaluations` override the block. The command exits with failure when no candidate meets every constraint.

#### Multi-objective trade-offs (Wallacei/Octopus-style)

Replace `objective` with `objectives`, a list of two to four outputs that pull against each other, and `locust optimize` returns the **Pareto front**: the feasible designs where no other design is better on every objective at once (e.g. no other truss is both lighter and stiffer). Genes and constraints work as above.

```json
"optimize": {
  "genes": [ ... ],
  "objectives": [
    { "output": "fe.mass_kg", "goal": "minimize" },
    { "output": "fe.max_displacement_mm", "goal": "minimize" }
  ],
  "constraints": [{ "output": "fe.max_utilization", "max": 1.0 }],
  "solver": { "population": 40, "generations": 60, "seed": 1, "front_size": 20 }
}
```

- **Solver**: NSGA-II selection (non-dominated sorting and crowding distance) with differential-evolution variation between neighbouring designs. Constraints dominate as before (feasible beats infeasible, less excess beats more, failed evaluations lose). Every feasible design evaluated is offered to an archive of non-dominated designs, so the front is drawn from the whole run (the archive is thinned by crowding when it grows large). `method: annealing` is refused here. `front_size` (default `population`, at least the number of objectives, at most 10000) caps the reported front; crowded designs go first and the best design on each objective stays, so with two objectives both ends of the trade-off stay (with three or more, the worst end of an objective can be thinned). `max_stagnant` stops when the front's hypervolume has not grown for that many generations, or, before any design is feasible, when the least violation has not dropped; a front that widens past the hypervolume's reference box counts as growth.
- **Report**: `front` (sorted by the first objective, best first; each design has `objectives` in spec order, `genes` and `constraints`), `balanced` (index of the design closest to the ideal point once each objective is scaled to the front's range: a sensible default pick), and a `history` per generation of `front_size`, `hypervolume` (comparable only between generations marked `rescaled`, where its scale resets as the front widens) and, before anything is feasible, `violation`. When nothing meets the constraints, `feasible` is false, `front` holds the least-violating design and `balanced` is absent.
- **Files**: `--out balanced.json` writes the balanced design, `--front-dir front/` writes every design (`front_01.json`, ... in front order, after removing `front_*.json` files left by an earlier run), `--front-csv front.csv` writes a table (design, balanced, feasible, objectives, then genes) to chart or sort. With no feasible design, `--out` writes the least-violating design (reported as `least_violating_graph_written_to`) and `--front-dir` writes nothing. Pick a design, then `render` or `eval` its graph.
- **Tips**: keep objectives that genuinely conflict (two that improve together give a one-point front); turn hard limits into constraints rather than objectives; more objectives need a larger `population` and `front_size`.

## 6. MCP Tool Reference (`locust mcp`)

Runs newline-delimited JSON-RPC 2.0 over stdio with 5 tools:

- `catalog`: `{ "category": "brep" }` (optional filter)
- `validate_graph`: `{ "graph": { ... } }`
- `render_graph`: `{ "graph": { ... }, "view": "quad" | "hero" | "iso" | "front" | "back" | "right" | "left" | "top", "width": 800, "height": 800, "wireframe": true, "out_path": "optional.png" }`
- `eval_graph`: `{ "graph": { ... }, "out_path": "out/part.step", "format": "step" | "glb" | "stl" | "obj" }`
- `optimize_graph`: `{ "graph": { ... }, "spec": { ... } (optional if the graph has `optimize`), "method": "evolutionary" | "annealing", "seed": 1, "max_evaluations": 2000, "out_path": "optional/best.json" }`; returns the report and `best_graph`. With several `objectives` it returns the Pareto front report and `balanced_graph` (`out_path` writes that one); add `"out_dir": "front/"` to write every front design or `"include_front_graphs": true` to return them as `front_graphs` (both refused for a single objective). With no feasible design it returns `least_violating_graph` instead and writes no front files

## 7. Starter Examples

See `examples/` for complete working graphs:
- `examples/cad_flange.json` — Exact NURBS B-Rep flange (`brep_union` + `brep_difference` → `.step`)
- `examples/space_frame_basket_cad.json` — Exact NURBS space-truss basket (`brep_pipe` → `.step`)
- `examples/space_frame_basket.json` — Organic MultiPipe space-truss basket with two-tone colors (`multipipe` + `color_by_curves` → `.glb` / `.png`)
- `examples/pipe_truss_tower.json` — Four-leg pipe truss: 16 struts from `line`, one `multipipe` radius per strut
- `examples/pipe_truss_tower_analysis.json` — The same tower with top bracing, checked by `truss_analysis` (forces, utilization-coloured mesh)
- `examples/truss_tower_sizing.json` — The braced tower with tube diameter and wall thickness as genes: `locust optimize` finds the lightest tubes that keep utilization ≤ 1 and the top displacement ≤ 0.3 mm
- `examples/truss_tower_tradeoff.json` — The same tower with two objectives, mass and top displacement: `locust optimize` returns the weight-against-stiffness Pareto front of safe designs
- `examples/twisted_tower.json` — Parametric lofted undulating tower
- `examples/attractor_grid.json` — DataTree `grid_2d` + `flatten` + `distance` + `remap` facade
- `examples/boolean_bracket.json` — Mesh CSG union & difference bracket
- `examples/spline_vase.json` — Periodic cubic B-Spline loft + Loop subdivision
