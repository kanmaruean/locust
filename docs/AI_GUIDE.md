# AI Guide: Designing Parametric 3D Models

This guide is written for AI agents generating 3D geometry via CLI or MCP.

## 1. Recommended Agent Loop

Always follow this closed-loop workflow so you catch errors and verify geometry visually before finishing:

1. **Discover operators** (once per session):
   - CLI: `locust catalog --json`
   - MCP: `catalog` (optional `category`: `list`, `tree`, `math`, `logic`, `point`, `vector`, `curve`, `transform`, `mesh`, `boolean`, `brep`)
2. **Validate statically** before expensive ops (`multipipe`, `brep_*`):
   - CLI: `locust validate graph.json --json` (or pipe via stdin: `locust validate - --json`)
   - MCP: `validate_graph`
3. **Render & visually inspect** (multimodal check):
   - CLI: `locust render graph.json --out preview.png --view quad`
   - MCP: `render_graph` (returns both `InspectionReport` JSON and an inline base64 `image/png` block)
   - Check proportions, orientation, unintended overlaps, and `combined_mesh_stats.bbox` / `size` / `is_watertight`.
4. **Export final CAD/3D artifact**:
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

## 5. Operator Quick Reference (75 Operators)

- **List & Tree**: `series`, `range`, `flatten`, `graft`, `list_item`, `merge_lists`
- **Math**: `math_add`, `math_sub`, `math_mul`, `math_div`, `math_mod`, `math_pow`, `math_abs`, `math_min`, `math_max`, `math_sin`, `math_cos`, `remap`
- **Logic**: `greater_than`, `less_than`, `equals`, `logic_and`, `logic_or`, `logic_not`, `if_else`, `dispatch`
- **Point & Vector**: `point`, `vector`, `grid_2d`, `distance`, `point_offset`
- **Curve**: `polygon`, `rectangle`, `polyline`, `line`, `bezier_curve`, `bspline_curve`, `space_truss_dish`, `curve_length`, `divide_curve`, `point_on_curve`, `curve_closest_point`
- **Transform**: `move_curve`, `rotate_curve`, `scale_curve`, `move_mesh`, `rotate_mesh`, `scale_mesh`, `move_brep`, `rotate_brep`, `scale_brep`
- **Mesh**: `box`, `cylinder`, `sphere`, `extrude`, `loft`, `merge_mesh`, `subdivide_mesh`, `smooth_mesh`, `multipipe`, `color_by_curves`
- **Mesh CSG Boolean**: `csg_union`, `csg_difference`, `csg_intersection`
- **Exact NURBS B-Rep**: `brep_box`, `brep_cylinder`, `brep_sphere`, `brep_extrude`, `brep_revolve`, `brep_loft`, `brep_pipe`, `brep_union`, `brep_difference`, `brep_intersection`, `brep_to_mesh`

Run `locust catalog --json` for exact port names, types, access modes, and defaults.

## 6. MCP Tool Reference (`locust mcp`)

Runs newline-delimited JSON-RPC 2.0 over stdio with 4 tools:

- `catalog`: `{ "category": "brep" }` (optional filter)
- `validate_graph`: `{ "graph": { ... } }`
- `render_graph`: `{ "graph": { ... }, "view": "quad" | "hero" | "iso" | "front" | "back" | "right" | "left" | "top", "width": 800, "height": 800, "wireframe": true, "out_path": "optional.png" }`
- `eval_graph`: `{ "graph": { ... }, "out_path": "out/part.step", "format": "step" | "glb" | "stl" | "obj" }`

## 7. Starter Examples

See `examples/` for complete working graphs:
- `examples/cad_flange.json` — Exact NURBS B-Rep flange (`brep_union` + `brep_difference` → `.step`)
- `examples/space_frame_basket_cad.json` — Exact NURBS space-truss basket (`brep_pipe` → `.step`)
- `examples/space_frame_basket.json` — Organic MultiPipe space-truss basket with two-tone colors (`multipipe` + `color_by_curves` → `.glb` / `.png`)
- `examples/pipe_truss_tower.json` — Four-leg pipe truss: 16 struts from `line`, one `multipipe` radius per strut
- `examples/twisted_tower.json` — Parametric lofted undulating tower
- `examples/attractor_grid.json` — DataTree `grid_2d` + `flatten` + `distance` + `remap` facade
- `examples/boolean_bracket.json` — Mesh CSG union & difference bracket
- `examples/spline_vase.json` — Periodic cubic B-Spline loft + Loop subdivision
