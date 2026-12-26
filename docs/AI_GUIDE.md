# AI Guide: Designing Parametric 3D Models

This guide is written for AI agents generating 3D geometry via CLI or MCP.

## 1. Recommended Agent Loop

Always follow this closed-loop workflow so you catch errors and verify geometry visually before finishing:

1. **Discover operators** (once per session):
   - CLI: `locust catalog --json`
   - MCP: `catalog` (optional `category`: `list`, `tree`, `math`, `logic`, `point`, `vector`, `plane`, `curve`, `transform`, `mesh`, `boolean`, `brep`, `structure`, `script`, `random`)
2. **Validate statically** before expensive ops (`multipipe`, `brep_*`):
   - CLI: `locust validate graph.json --json` (or pipe via stdin: `locust validate - --json`)
   - MCP: `validate_graph`
3. **Render & visually inspect** (multimodal check):
   - CLI: `locust render graph.json --out preview.png --view quad`
   - MCP: `render_graph` (returns both `InspectionReport` JSON and an inline base64 `image/png` block)
   - Check proportions, orientation, unintended overlaps, and `combined_mesh_stats.bbox` / `size` / `is_watertight`.
   - For a person to review: `locust preview graph.json` opens a local browser page with a 3D view, a node graph they can add, wire and rename nodes in, and editors for every input, and lets them pull the points of a `form_find` shape with the mouse; their edits reach the file only when they press Save, so re-read the graph afterwards.
   - While a preview window is open, `eval_graph` and `render_graph` also show each graph that runs without error in that window (pass `show_in_preview: false` for scratch graphs; the response's `preview` key says whether it was shown). `preview_show_graph` sends a graph there without running it here (it appears as an unsaved edit the person can undo), and `preview_get_graph` returns the graph on their screen, unsaved edits included; start from it when they ask you to change "what I'm looking at". Neither writes the file.
4. **Optimize (optional)**: tune numeric inputs for an objective under constraints:
   - CLI: `locust optimize graph.json --out best.json --json`
   - MCP: `optimize_graph`
   - With two or more `objectives` the same command returns the trade-off (Pareto front) instead of one best design.
5. **Export final CAD/3D artifact**:
   - CLI: `locust eval graph.json --out model.step --json` (also `.glb`, `.stl`, `.obj`, `.dxf`, `.svg` or `.pdf` for drawings, `.ifc` for buildings, and `.csv` for parts lists)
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
- The graph must be a DAG (no cycles). To repeat part of a graph, use a `loop_start` / `loop_end` pair (see **Loops** below) instead of a wire back.
- A node may carry `"pos": [x, y]`: where it sits in `locust preview`'s graph editor. It is layout only and never changes a result. When you edit a graph that has positions, keep each node's `pos` as it is; give a new node none (the editor places it) or one near the nodes it connects to.
- A set of nodes used more than once can be a group: define it once under `groups` and use it with `"op": "group:NAME"` (see **Node Groups** below).
- Inline literal types:
  - `number`: JSON float/int (ints coerce to `number`)
  - `int`: JSON integer
  - `bool`: `true` / `false`
  - `point` / `vector`: `[x, y, z]` (or `[[x, y, z], ...]` for a list)
  - `plane`: `"XY"`, `"XZ"` or `"YZ"`, or `{"origin": [x, y, z], "normal": [x, y, z], "x_axis": [x, y, z]}` with any part left out (a list of them for several planes)
  - `text`: JSON string (e.g. a script's `code`). Only text and plane ports take strings: write numbers without quotes everywhere else.
  - `curve`, `mesh`, `brep`: cannot be written inline; wire from a node.

## 3. DataTrees & List Matching

These rules work like Grasshopper's data trees, if you know them. Every wire carries a `DataTree<Value>` mapping branch paths (`{0}`, `{0;1}`, …) to ordered lists:

- **Longest-List matching**: Combining a 25-item list with a 1-item scalar automatically repeats the scalar 25 times.
- **Branch matching**: A single-branch tree `{0}` broadcasts across every branch of a multi-branch tree (e.g. `grid_2d` columns `{0;0}..{0;N}`).
- **Access modes** (shown in `catalog --json`):
  - `item`: runs per matched item across branches (e.g. `distance`, `rotate_curve`, `box`).
  - `list`: consumes an entire branch at once (e.g. `loft`, `remap`, `merge_mesh`, `multipipe`, `brep_pipe`, `brep_union_all`, `dispatch`).
  - `tree`: transforms branch topology (`flatten`, `graft`, `flip_tree`, `simplify_tree`, `trim_tree`).

### Common Pitfalls & Best Practices
- **`grid_2d` is grouped by column** (`{0;ix}`). Insert a `flatten` node before `remap` or `merge_mesh` if you want global remapping or a single merged mesh.
- **Units are explicit in port names**: `math_sin` / `math_cos` take `radians`; `rotate_curve` / `rotate_mesh` / `rotate_brep` / `brep_revolve` take `angle_deg`.
- **Per-floor scaling/rotation**: When scaling or rotating a stack of curves at different Z heights, wire each curve's center point into `origin` — otherwise scaling around `[0, 0, 0]` scales Z heights too.
- **B-Rep booleans (`brep_union`, `brep_union_all`, `brep_difference`, `brep_intersection`)**: Coplanar planar faces (flush boxes, stacked extrusions, flush through-hole cutters, stacked stepped cylinders) and analytic pairs (plane, cylinder, sphere producing exact lines and rational NURBS circles or ellipses) are handled directly. Avoid pure curved-surface grazing tangency. For merged strut networks, set `merge: true` on `brep_pipe` with `node_radius > radius` to build one closed exact NURBS solid per connected component directly instead of passing separate pipes into `brep_union_all`. Use `brep_union_all` to merge general lists of solids into one solid per overlapping cluster while disjoint solids stay separate.
- **Plates with many windows or holes**: use `brep_extrude_holes` (outline on `curve`, every hole on `holes`) instead of chaining `brep_difference` once per hole. It builds one face with inner loops and sweeps it once: a 185 mm plate with 74 holes takes 0.08 s instead of 17 s of chained booleans, its preview mesh is watertight, and every edge stays a straight line. All the holes for one outline must arrive in the same branch: `flatten` (or `merge_lists`) them first, and `flatten` each side before `merge_lists` when one side comes from `grid_2d`, or the other side is repeated per branch.
- **`loft` / `brep_loft`**: All input curves must have identical vertex counts and matching `closed` state.
- **B-Rep size range**: a `brep_*` solid may reach at most 1e6 model units from its own center, and every length given to a `brep_*` operation (radius, height, extrude vector, the distance from a revolve profile to its axis) must stay within 1e6 (the CAD kernel works to a fixed 1e-6 tolerance, so a bigger solid loses precision and can stall). Where the solid sits does not matter: solids far from the origin, such as site or survey coordinates, are built around their own center and come out where you placed them, up to 1e15 from the origin. Model in metres rather than millimetres for a single solid over a kilometre across. Mesh `csg_*` booleans have no size limit: meshes far from the origin are cut in their own local coordinates.
- **Curve parameters are normalized by length**: `t` on `divide_curve`, `point_on_curve` and `curve_closest_point` runs from 0 (start) to 1 (end) along the curve's length, not a raw spline parameter. `divide_curve` gives `count + 1` points on an open curve but `count` on a closed one (no repeated start).
- **True/false logic**: `greater_than`, `less_than` and `equals` output `bool`, which wires into `logic_and` / `logic_or` / `logic_not`, `if_else.condition` or `dispatch.pattern`. A `number` cannot be wired into a `bool` port. Use `equals` (with its `tolerance`) instead of exact float comparison. `math_div` and `math_mod` reject a zero divisor.
- **Filtering a list by a test**: wire the list into `dispatch.values` and a comparison of the same list into `dispatch.pattern`; `a` holds the items that passed, `b` the rest. `cull_pattern` keeps only the passing items.
- **Trusses (many separate struts)**: wire a list of start points and a list of end points into `line` (one strut per pair), then into `multipipe`. `multipipe.radius` takes one value for every curve, or one per curve in the same order (e.g. legs thicker than braces); any other count is an error.

## 4. Choosing Mesh vs. B-Rep & Export Formats

| Goal | Operators to Use | Best Export Formats |
| --- | --- | --- |
| CNC / Mechanical CAD (exact cylinders, planes, spheres, NURBS) | `brep_box`, `brep_cylinder`, `brep_sphere`, `brep_extrude`, `brep_extrude_holes`, `brep_revolve`, `brep_loft`, `brep_pipe`, `brep_union`, `brep_union_all`, `brep_difference`, `brep_intersection`; finish with `brep_fillet`, `brep_chamfer`, `brep_shell`, `brep_offset`, `brep_measure` | `.step` (`advanced_nurbs_brep`), `.glb`, `.stl`, `.obj` |
| Space frames / MultiPipe strut networks | `space_truss_dish`, `multipipe`, `color_by_curves`, `subdivide_mesh`, `smooth_mesh` | `.glb` (preserves per-face colors), `.stl`, `.obj`, `.step` (`faceted_brep`) |
| Lattice-filled parts (unit cells, Voronoi foam, gyroid infill) | `unit_cell_lattice`, `populate_solid` + `voronoi_lattice`, `lattice_mesh`, `tpms_lattice`; `brep_pipe` for exact struts | `.stl`, `.glb`, `.obj`; `.step` via `brep_pipe` (exact) or `faceted_brep` |
| Structural checks and sizing (trusses, portal and building frames, beams) | `truss_analysis` (pin joints), `frame_analysis` + `frame_section` (rigid joints), `load_case` for load combinations, `locust optimize` | `.glb` (utilization colours), `.png` via `render` |
| Buildings for BIM programs: steel, timber or concrete frames, walls with doors and windows, floors and roofs | `building_frame` with `frame_section`, next to `frame_analysis` or `truss_analysis`; `building_walls`, `building_slabs`, `building_join` | `.ifc` (columns, beams, braces, walls, slabs, openings, doors, windows), `.glb` |
| Form-finding / funicular shells / cable nets / flat-panel vaults / cushions / draped cloth | `mesh_plane`, `mesh_boundary_points`, `form_find`, then `truss_analysis` | `.glb`, `.stl`, `.obj` |
| Working on an existing part (from another CAD program, a scan, a download) | `import_step` (exact solids), `import_mesh` (OBJ/STL), `import_ifc` (makers' products and buildings) or `import_revit` (Revit families), then `brep_*` booleans, lattices, `truss_analysis`, `form_find` | `.step` from `import_step` solids; `.stl`, `.glb`, `.obj` |
| 2D drawings for CAD (plans, sections, elevations, contours) | `drawing_section`, `drawing_view`, `drawing_curves` on `brep_*` solids or meshes; `drawing_dimensions`, `drawing_radius_dimensions`, `drawing_notes`; `drawing_sheet` with a `title_block` | `.dxf`, `.svg`, `.pdf`, `.png` via `render` |
| A set of sheets that show one model at several scales, with a key plan | `drawing_model`, then one `drawing_layout` per sheet | `.dxf` with layout tabs, `.pdf` with a page per sheet, `.svg`, `.png` |
| Equipment as CAD blocks with IDs on plans and elevations, shop drawing notes and symbols | `equipment_blocks` or `dxf_block`, `insert_blocks`; `drawing_notes` with `column`; `title_symbol`, `elevation_symbol` | `.dxf`, `.svg`, `.pdf` |
| A drawing sheet with a title block down its right side, logos, legend, revisions, watermark | `title_block_side` with `drawing_image`, `drawing_legend`, `drawing_table`, then `drawing_layout` for the viewports | `.dxf`, `.svg`, `.pdf` |
| Equipment lists and legends counted from the sheets | `insert_blocks` on plans and elevations, `drawing_layout`, then `equipment_list` into `drawing_legend` and `drawing_on_sheets` | `.csv` (the list), `.dxf`, `.pdf`, `.svg` (the sheets) |
| Shop drawings on an office's own template, over an architect's plan | `dxf_sheet` for the template, `import_dxf` with `drawing_xref` for the plan, `drawing_layers`, then `drawing_layout` | `.dxf`, `.svg`, `.pdf` |
| Sunlight, shading and energy studies | `weather_data` or `weather_clear_sky`, `solar_radiation`, `sun_hours`, `sun_path`, `energy_balance` | `.glb` (legend colours), `.png` via `render` |
| Generative architecture / attractors / mesh CSG | `series`, `range`, `grid_2d`, `polygon`, `bspline_curve`, `loft`, `csg_*` | `.glb`, `.stl`, `.obj`, `.step` (`faceted_brep`) |
| Panelled facades, roofs and canopies; a part repeated over a surface | `surface_grid`, then `surface_panels` or `place_in_cells` | `.glb`, `.stl`, `.obj`; `.step` with exact solids placed `rigid` or `fit` |
| Lists and cutting files for the workshop | `parts_list` on a `building_frame`; `cutting_sheets` on `surface_panels` outlines | `.csv` (tables), `.dxf` or `.svg` (sheets) |

**STEP export behavior**:
- If the graph outputs `brep` solids → exports exact NURBS ISO 10303-21 (`step_mode: "advanced_nurbs_brep"`).
- If the graph outputs only `mesh` → automatically falls back to ISO 10303-21 AP214 `FACETED_BREP` (`step_mode: "faceted_brep"`). Every triangle becomes one flat face: CAD tools import it as a solid they cannot edit, and many refuse shells with hundreds of thousands of faces (a fine `lattice_mesh` easily has 500k triangles).
- When the user needs an editable CAD part, require exact STEP: `locust eval ... --step exact` or `eval_graph` with `"step": "exact"` fails instead of writing a faceted file. Then build the part from B-Rep nodes (`brep_pipe` for lattices and trusses).
- Solids stretched unevenly by `scale_brep` (a ball into an egg, say) stay exact in STEP: round faces are written as rational B-spline surfaces.
- Every STEP export reports `step_mode` and `step_faces` (the number of faces written).
- If the graph outputs both `brep` solids and `mesh` values → STEP export stops with an error (an exact STEP file can hold only the solids). Export the solids alone to STEP, or everything to `.glb`/`.stl`/`.obj`.
- For `render` or `.glb`/`.stl`/`.obj` on B-Rep graphs, solids are automatically tessellated.

**Far from the origin** (site or survey coordinates): `.glb` writes positions relative to the model's center and keeps the offset in the node's translation, so detail survives. `.stl` stores plain 32-bit coordinates, so it stops with an error when the rounding there would distort the model; use `.glb`, `.obj` or `.step` instead, or move the model nearer the origin. The `locust preview` window also draws such a model relative to its own center, with the grid on world coordinates around it.

## 5. Operator Quick Reference (194 Operators)

- **List**: `series`, `range`, `list_item`, `merge_lists`, `list_length`, `reverse_list`, `sort_list`, `shift_list`, `sublist`, `split_list`, `cull_index`, `cull_pattern`, `cull_nth`, `repeat_list`, `partition_list`, `cross_reference`, `unique_list`, `shuffle_list`
- **Tree**: `flatten`, `graft`, `flip_tree`, `simplify_tree`, `trim_tree`
- **Random** (seeded): `random_numbers`, `random_points`, `random_vectors`, `jitter_points`, `populate_mesh` (and `populate_solid` under Lattice)
- **Math**: `math_add`, `math_sub`, `math_mul`, `math_div`, `math_mod`, `math_pow`, `math_abs`, `math_min`, `math_max`, `math_sin`, `math_cos`, `remap`
- **Loop**: `loop_start`, `loop_end`
- **Logic**: `greater_than`, `less_than`, `equals`, `logic_and`, `logic_or`, `logic_not`, `if_else`, `dispatch`
- **Point & Vector**: `point`, `vector`, `grid_2d`, `distance`, `point_offset`, `coordinates`
- **Vector maths**: `vector_add`, `vector_sub`, `vector_scale`, `vector_between`, `vector_unit`, `vector_length`, `vector_dot`, `vector_cross`, `vector_angle`, `vector_rotate`
- **Plane**: `plane`, `plane_3pt`, `plane_parts`
- **Curve**: `polygon`, `rectangle`, `polyline`, `line`, `bezier_curve`, `bspline_curve`, `arc`, `arc_3pt`, `arc_tangent`, `offset_curve`, `space_truss_dish`, `curve_length`, `divide_curve`, `point_on_curve`, `curve_closest_point`
- **Transform**: `mirror`, `orient`, `polar_array` (any geometry), `move_curve`, `rotate_curve`, `scale_curve`, `move_mesh`, `rotate_mesh`, `scale_mesh`, `move_brep`, `rotate_brep`, `scale_brep`
- **Mesh**: `box`, `mesh_plane`, `mesh_boundary_points`, `cylinder`, `sphere`, `extrude`, `loft`, `merge_mesh`, `subdivide_mesh`, `smooth_mesh`, `multipipe`, `color_by_curves`
- **Mesh CSG Boolean**: `csg_union`, `csg_difference`, `csg_intersection`
- **Exact NURBS B-Rep**: `brep_box`, `brep_cylinder`, `brep_sphere`, `brep_extrude`, `brep_extrude_holes`, `brep_revolve`, `brep_loft`, `brep_pipe`, `brep_union`, `brep_union_all`, `brep_difference`, `brep_intersection`, `brep_to_mesh`
- **Finishing solids**: `brep_fillet`, `brep_chamfer`, `brep_offset`, `brep_shell`, `brep_measure`, and `brep_edges` / `brep_faces` to list and pick edges and faces
- **Structure**: `truss_analysis`, `frame_analysis`, `frame_section`, `load_case` (named loads for combinations), `building_frame` (beams, columns and braces for IFC), `building_walls`, `building_slabs`, `building_join`
- **Lattice**: `unit_cell_lattice`, `voronoi_lattice`, `populate_solid`, `lattice_mesh`, `tpms_lattice`
- **Panel**: `surface_grid`, `surface_panels`, `place_in_cells`
- **Fabrication**: `parts_list` (members with lengths and weights as CSV), `cutting_sheets` (panels laid flat, labelled and packed on sheets)
- **Physics**: `form_find`
- **Script**: `script`, `script_list`
- **Drawing**: `drawing_view`, `drawing_section`, `drawing_curves`, `drawing_sheet` (2D drawings for DXF, SVG and PDF), `drawing_dimensions`, `drawing_radius_dimensions`, `drawing_angle_dimensions`, `drawing_notes`, `title_block` (sizes, notes and the title block), `drawing_model`, `drawing_layout` (sheets with viewports), `title_block_side`, `drawing_table`, `drawing_legend`, `drawing_image` (sheet templates, tables, logos and watermarks), `equipment_blocks`, `drawing_block`, `dxf_block`, `insert_blocks` (CAD blocks with attributes), `equipment_list` (devices counted for a CSV and legends), `drawing_on_sheets` (legends and tables on finished sheets), `title_symbol`, `elevation_symbol`, `section_symbol`, `drawing_layers` (an office's layers), `drawing_font` (one font for all texts that have none of their own), `import_dxf`, `drawing_xref` (plans from DXF files, references to DWG files), `dxf_sheet` (a sheet of an office's own template), `section_curves`, `contour_curves` (cuts as curves in space)
- **Import**: `import_step` (STEP → exact B-Rep solids), `import_mesh` (OBJ, STL → meshes), `import_ifc` (IFC → coloured meshes with names, types, materials and properties), `import_revit` (Revit families → coloured meshes)
- **Climate**: `weather_clear_sky`, `weather_data`, `sun_position`, `sun_path`, `solar_radiation`, `sun_hours`
- **Energy**: `energy_balance`

Run `locust catalog --json` for exact port names, types, access modes, and defaults.

### Lists, Trees and Random Values

These replace most small `script_list` nodes. Every list operator works branch by branch: each branch of its list input is one list, and each parameter (an index, a count, a seed) takes one value per branch from the matching branch.

- **Counting and order**: `list_length` (one count per branch, 0 for an empty branch), `reverse_list`, `sort_list` (numbers, whole numbers, true/false or text; or any items by `keys`, one number per item, e.g. `distance` to sort points by how far they are from a point; `indices` says where each sorted item came from, and equal keys keep their order).
- **Picking items**: `sublist` (`start`, negative from the end; `count`, negative = to the end), `split_list` (`a` before `index`, `b` from it), `cull_index` (remove positions; negative from the end; `wrap` for indices past the end), `cull_pattern` (keep where a repeating true/false pattern is true; the default keeps every other item), `cull_nth` (drop every n-th item).
- **Rearranging**: `shift_list` (item i becomes item i + `offset`; with `wrap` it is a rotation, which pairs each point with the next round a closed outline: wire the points and the shifted points into `line` for the edges), `repeat_list` (repeat to a `length`), `partition_list` (pieces of `size` items in child branches `{path;i}`, sizes repeat, e.g. rows of a flat grid), `cross_reference` (every item of `a` with every item of `b`: n x m pairs for any item node, e.g. `line` between every pair), `unique_list` (drop repeats, numbers and points within `tolerance`; `map` gives each original item's position in the result so other lists can follow).
- **Trees**: `flip_tree` swaps rows and columns (`grid_2d` columns become rows); `simplify_tree` drops path indices every branch shares (`{0;0;3}` → `{3}`); `trim_tree` removes the last `depth` path indices and joins the branches that then share a path (undoes a `graft`).
- **Whole numbers**: index, count and seed inputs are `int` ports; a decimal with no fraction (`3.0`) that reaches them through an `any` wire, such as `list_item`'s output, is accepted, `3.5` is an error.
- **Random values are seeded**: `random_numbers` (`min` to `max`; `integers` for whole numbers, both ends included), `random_points` (in the box between two corners), `random_vectors` (even over all directions or, with `flat`, the XY plane; lengths between `min_length` and `max_length`), `jitter_points` (move each point up to `distance`, in a ball or with `flat` a disc; `moves` gives the vectors), `populate_mesh` (points over a mesh's surface, even by area, with face normals), `shuffle_list` and `populate_solid`. The same `seed` gives the same values on every run and every computer (the generator uses no platform maths functions), so designs stay reproducible and `locust optimize` can treat a seed as an integer gene. Every operator draws its own sequence, so the same seed on two operators gives unrelated values. Branches that run with the same seed and count get the same values; give them different seeds for different ones. For the nodes that generate values, write a list such as `"seed": [1, 2, 3]` (one branch of results per seed). For `jitter_points` and `shuffle_list`, which take one seed per branch, wire `series` through `graft` into `seed`; `series` can't be wired in directly, because it outputs `number` and `seed` is an `int` port. The `graft` route works for the other nodes too, except `populate_solid`, whose `seed` takes `int` values only.

### Planes, Mirror, Orient, Polar Array, Arcs and Offsets

- **Planes** are an origin with three square axes: x and y in the plane, and the normal (x × y). `plane` makes one from an origin and a normal; without an `x_axis`, x runs level and y points up the slope. `plane_3pt` makes one through three points and `plane_parts` takes one apart. The named planes have x and y as you would draw them: `"XY"` is the ground (normal up), `"XZ"` is upright seen from the front (normal -Y, y up), `"YZ"` is upright seen from the right (normal +X, y up).
- **`mirror`, `orient` and `polar_array` take any geometry** (points, vectors, planes, curves, meshes, B-Rep solids) and give the same kind back. Solids stay exact and keep facing outward, so booleans, finishing and STEP export work on the copies. Their output port is `any`, which wires into every geometry input.
- **Symmetric parts**: model one half, `mirror` it across the cut face, and join the two with `brep_union` (or keep both with `merge_lists`).
- **Placing parts**: draw the part once at the origin on `"XY"`, make a list of planes (e.g. `divide_curve` points into `plane.origin`, `vector_between` into `plane.normal`) and wire them into `orient.to`: one copy per plane.
- **`polar_array`**: over 360 degrees the copies are 360 / count apart. Over a smaller angle the last copy sits exactly at `angle_deg`, so 7 copies over 90 degrees are 15 apart. Several items each get a branch of copies; `flatten` gives one list.
- **Arcs** are polylines whose points lie on the true circle: `arc` (plane, radius, start and sweep angle; a sweep of 360 is a closed circle), `arc_3pt`, and `arc_tangent` (start, direction, end). The last two also give `center` and `radius`. Extruding an arc gives flat strips, not a true cylinder: use `brep_cylinder`, `brep_revolve` or `brep_fillet` where the STEP file needs one.
- **`offset_curve`** draws a parallel copy of a flat curve. Closed curves grow with a positive `distance` and shrink with a negative one, whichever way they were drawn. Open curves move to the right of their direction (seen from above) when positive, to the left when negative. `corners` is `sharp` or `round`. The result is trimmed where it would cross itself, so it can be several curves (a dumbbell shrinks into two, a C that closes up grows into an outline and a hole), and an inward distance past the middle is an error, not an empty list. Uses: wall thickness (`offset_curve` into the `holes` of `brep_extrude_holes`), setbacks, frames, tool paths. A simple shape keeps its number of points and its start, so it can be lofted with the original.
- **Vector maths**: `vector_between` (point to point), `vector_unit` (set the length), `vector_scale` (-1 turns around; a `series` of factors into `move_*` makes a row of copies), `vector_cross` (square to two vectors, e.g. a face normal from two edges), `vector_angle` (0 to 180, or 0 to 360 around a `normal`), `vector_rotate`, `vector_dot`, `vector_add`, `vector_sub`, `vector_length`. `coordinates` splits points and vectors into x, y and z numbers.

### Structural Analysis (`truss_analysis`)

`truss_analysis` is a linear-elastic check of a pin-jointed 3D truss (direct stiffness method, pure Rust):

- **Inputs**: `elements` (curves, usually from `line`; every segment is a bar), `supports` + `support_fixity` (`[x, y, z]`, 1 = fixed), `load_points` + `loads_kn`, and per-curve sections `area_mm2`, `e_modulus_mpa` (default steel 210000), `yield_mpa` (default 235), `inertia_mm4` (0 skips the Euler buckling check), `density_kg_m3` with `self_weight`.
- **Units**: geometry stays in model units; set `model_unit_m` (`0.001` for a model drawn in mm). Loads are kN, sections mm, stresses MPa, displacements mm.
- **Outputs**: `members` (after splitting), `axial_force_kn` (tension +), `stress_mpa`, `utilization` (per member, above 1 is overloaded), `nodes`, `displacement_mm`, `reactions_kn` (in `supports` order), `max_displacement_mm`, `max_utilization`, `mass_kg` (total member mass), `deformed` curves and a `mesh` coloured by utilization (blue 0 → green → yellow → red at 1, magenta above 1) to `render` or export as `.glb`.
- **Reading results**: `eval --json` lists number, point and vector outputs inline under each output's `values` (up to 200 items) with a `number_range`.
- **Stability**: a pin-jointed node whose members all lie in one plane can move out of that plane. That direction is restrained automatically when it carries no load, in any orientation (e.g. out of plane for a flat or tilted truss). A load along it fails the evaluation, naming the node and direction. Add a member out of that plane or a support.
- Supports and loads must sit on member end points (within `tolerance`). Members are split where another node lies on them (`split_at_nodes`), so braces that end mid-span connect.

### Frame Analysis (`frame_analysis`, `frame_section`)

`frame_analysis` checks frames whose joints are rigid: every curve segment is a 3D beam (Euler-Bernoulli, six degrees of freedom per node) that carries axial force, shear in two directions, torsion and bending about both axes. Use it for portal frames, building frames, beams and grillages, canopies and anything that relies on bending; use `truss_analysis` when every joint is a pin.

- **Inputs**: `elements` (curves; every segment is a beam), `supports` + `support_fixity` (translations `[x, y, z]`) and `support_rotation_fixity` (rotations about x, y, z; default `[1, 1, 1]` = fixed, `[0, 0, 0]` = pin), `load_points` with `loads_kn` (forces) and `moments_knm` (moments, right-hand rule), `line_loads_kn_m` (uniform load along each curve, per metre of member, in global directions; empty = none), `self_weight` (a line load of each member's weight). Supports and load points may sit inside a member: it is split there.
- **Sections** (one for all curves or one per curve, in mm): `area_mm2`, `iy_mm4` (bending about local y), `iz_mm4` (0 = same as Iy), `j_mm4` (torsion; 0 = Iy + Iz, right for tubes and round bars only), `wy_mm3`, `wz_mm3` (section moduli for stress; 0 = same as Wy), `e_modulus_mpa`, `shear_modulus_mpa` (0 = E / 2.6), `yield_mpa`, `density_kg_m3`. Wire them from **`frame_section`**: `circle` (diameter `width_mm`), `tube` (`width_mm`, `thickness_mm`), `rectangle` (`width_mm` x `height_mm`), `box` (hollow, wall `thickness_mm`) or `i_beam` (`width_mm` flange, `height_mm` depth, `thickness_mm` web, `flange_mm` flanges). Its inputs take lists, so one `frame_section` with literal lists (one item per curve) gives each curve its own section, and its sizes make good optimizer genes. `wall_ratio` (D/t, b/t) is there for a local-buckling constraint, and `mass_kg_m` gives weight per metre.
- **Member axes**: local x runs along the member; local z leans toward `up_vector` (default `[0, 0, 1]`); local y = z × x. So a horizontal beam's depth is along z and gravity bends it about y: put the strong axis in `iy_mm4` / `wy_mm3` (`frame_section` already does: its height is along z). A member parallel to its up vector (a column, with the default) uses global +X as z instead, so columns bend in the x-z plane about their y axis. Give columns their own `up_vector` (e.g. `[0, 1, 0]`) to turn them. The `local_z` output shows each member's z axis.
- **Hinges**: `release_start` / `release_end` (per curve) put a bending hinge at the curve's first / last point, e.g. a simply supported beam bolted to columns. A member hinged at both ends is a pin-ended bar (axial force only). A hinge where nothing else holds the node's rotation, e.g. a cantilever with a hinge in it, is a mechanism and fails.
- **Units**: geometry in model units with `model_unit_m` (0.001 for mm). Loads kN, kN·m and kN/m; sections mm; stresses MPa; displacements mm; rotations degrees.
- **Outputs per member** (after splitting, in `members` order): `axial_force_kn` (tension +), `shear_y_kn`, `shear_z_kn`, `torsion_knm`, `moment_y_knm`, `moment_z_knm` (each the value of largest magnitude along the member, with its sign; positive `moment_y_knm` puts the +z side in tension, so a sagging beam has a negative `moment_y_knm`), `stress_mpa` (|N|/A + |My|/Wy + |Mz|/Wz at the worst point) and `utilization` (stress / yield, or compression over the Euler load using the smaller I and the length of the straight run the member is part of, whichever is larger; supports, corners and nodes where other members meet the run end that length, but load points don't, nor do vertices or line ends where one member just carries on straight, so a column can be drawn in pieces; a curved member drawn as short segments is still checked segment by segment, so check its buckling separately; an unbraced frame that can sway buckles over a longer length than this, so keep a margin; shear and torsion stresses are not included). Per node: `nodes`, `displacement_mm`, `rotation_deg`. Per support: `reactions_kn`, `reaction_moments_knm`. Totals: `max_displacement_mm` (anywhere along the members, including mid-span sag), `max_utilization`, `max_moment_knm`, `mass_kg`. Geometry: `deformed` (each member's bent shape), `moment_diagram` (closed outlines drawn on the tension side) and the utilization-coloured `mesh`.
- **Planar frames**: a frame drawn in one plane (e.g. x-z) still lives in 3D. If its supports are pins about every axis, the whole frame can fall over sideways out of its plane, and the analysis fails as a mechanism. Pin it only in the frame's plane, e.g. `support_rotation_fixity: [1, 0, 1]` for a frame in the x-z plane, or hold it sideways with supports or bracing.
- **Results to check**: moments in kN·m are easy to compare with hand formulas (cantilever PL, simply supported wL²/8, fixed-ended wL²/12, pinned portal under a side load Hh/2). `locust optimize` with `fe.mass_kg` as the objective and `fe.max_utilization` ≤ 1 and a deflection limit as constraints sizes the sections (`examples/portal_frame_sizing.json`).

### Load Combinations (`load_case`, `frame_analysis`)

To check a frame under dead, live and wind loads together, use one `frame_analysis` with load cases instead of one graph per case. Every result is then the worst over all combinations, and each member names the one that governs it.

- **Cases**: one `load_case` node per kind of load, with a `name` and the loads without factors: `load_points` + `loads_kn` / `moments_knm`, `line_loads_kn_m` (one for all curves of the analysis or one per curve), `self_weight` (in one case only, usually dead). Chain them: `dead.cases` → `live.cases`, `live.cases` → `wind.cases`, `wind.cases` → `fe.load_cases`. The load inputs of `frame_analysis` itself stay empty.
- **`combinations`** on `frame_analysis` are texts: a factor and a case name per term, with an optional name in front, e.g. `["1.4 dead", "ULS 2: 1.2 dead + 1.6 live", "0.9 dead - 1.0 wind"]`. A minus turns a load around, which gives wind from the other side. Case names start with a letter and don't contain `+ - * :` or brackets. A case that is in none of the combinations is an error, so no load is forgotten; `+ 0 wind` leaves it out on purpose.
- **`service_combinations`**, e.g. `["dead + live"]`, are for displacements only: `max_displacement_mm`, `displacement_mm`, `rotation_deg` and `deformed` come from them, everything else from `combinations`. Leave them out and displacements use `combinations` too.
- **Worst results**: `axial_force_kn`, the shears, moments, `stress_mpa`, `utilization` and the reactions are each the largest in magnitude over the combinations, on their own: a member's largest axial force and largest moment can come from different combinations, and reactions no longer add up to one load. `governing_combination` names the combination behind each member's `utilization` (and its `moment_diagram`), `displacement_combination` the one behind `max_displacement_mm` (and `deformed`).
- **One combination at a time**: `combination_names`, `combination_utilization` and `combination_displacement_mm` list them all, `combination_reactions_kn` and `combination_reaction_moments_knm` have a branch per combination (look there for uplift and for the forces on foundations). Set `show_combination` to a name to get every output for that one alone.
- **Factors are yours**: Locust adds up what you write. It has no design code built in, makes no combinations of its own and applies no resistance factors, buckling curves or shear and torsion checks, so `utilization` is not a code check. Take factors from the code that applies, and ask the user which one if they haven't said.
- **Trusses**: `truss_analysis` takes one set of loads. For combinations on a truss, use `frame_analysis` with `release_start` and `release_end` true, which makes every curve a pin-ended bar with the same axial forces.
- **Sizing**: `fe.max_utilization` and `fe.max_displacement_mm` as `locust optimize` constraints cover every combination at once. All combinations share one solve of the stiffness matrix, so thirty take about twice as long as one on a large frame. Example: `examples/frame_load_combinations.json`.

### Building Frames for BIM (`building_frame`, `.ifc`)

`building_frame` turns centre lines into the beams, columns and braces of a building. Output its `building` and export with `--out frame.ifc`: an IFC4 file in millimetres, z up, that BIM programs read as members with sections and materials instead of loose surfaces.

- **From an analysis**: wire the curves of `frame_analysis` or `truss_analysis` into `elements`, and `section` of `frame_section` into `section`, so the frame in the file is the frame that was checked. Set the same `model_unit_m` and `up_vector`. Sections can also be typed: `circle D`, `tube DxT`, `rectangle WxH`, `box WxHxT`, `i_beam WxHxWEBxFLANGE` in mm.
- **Members**: each straight run of a curve is one member, even with points along it (a column drawn through two floors stays whole; draw two lines for two pieces). Slope decides the kind: 75 degrees or more is a column, 20 or less a beam, anything between a brace. Set `kind` where that is wrong, e.g. `beam` for a steep rafter. `names` gives members the names shown in the BIM program.
- **Materials**: `material` is the grade shown (`S355`), `material_kind` its family (steel, aluminium, wood, concrete, brick, glass, other). `density_kg_m3`, `e_modulus_mpa` and `yield_mpa` are recorded when given; only the density has a usual value.
- **Storeys**: given as `storey_levels` (with `storey_names`), or found: the tops of level slabs at least 2 m apart, then the lowest point and every height of level beams at least 2 m from those. A column or brace belongs to the storey at its foot, a beam to the one at its height, a wall to the one at its foot, a slab to the one at its top; parts up to 0.5 m under a level still belong to it.
- **What the file holds**: project, site, building and storeys; each member with its type, profile, material, centre line, extruded solid, slope, length, cross-section and painted area, volume and weight. All `building` outputs go into one file. Meshes and solids of other nodes are left out, and the export says which (`export_note`).
- **Ids**: a member's id comes from the project and building name, the node and output it came through, and its place in the list. Changing sizes, sections or positions keeps it; renaming the project or node, or adding a curve before it, does not. `project_name` is the graph's name unless set: give different projects different names.
- **Limits**: members run from point to point, so beams reach the column's centre line and nothing is trimmed at joints. Sections have sharp corners (no root radius), so an I-beam weighs a little less than the rolled one. Loads, supports, hinges, results and map coordinates are not written.
- **Other formats**: `mesh` gives the same members with their real sections for `.glb`, `.stl` or drawings (`drawing_view`).

### Walls and Slabs for BIM (`building_walls`, `building_slabs`, `building_join`)

These add the rest of the building to the same `.ifc` file. Output each node's `building` next to the frame's, or put them together with `building_join`; see `examples/small_building_ifc.json`.

- **Walls**: `building_walls` stands a wall on each straight run of a level line, `height` high (model units) and `thickness_mm` thick. `side` puts it on the line or beside it: draw the room's outline counter-clockwise and use `right` for walls outside it. A wall per storey is better than one through all of them, since storeys are how BIM programs sort walls.
- **Corners**: two walls that end at the same point with the same foot and height are mitred; a wall that ends on another one, or within its thickness, stops at its face. This also works between nodes, so outer walls and thinner partitions can come from two of them. The joined shape shows in `building_join`'s `mesh` and in the file; a node's own `mesh` and `mass_kg` know only its own walls. Walls that cross without ending there are not cut: draw them as pieces. Where three or more walls meet and none runs straight on, their ends overlap.
- **Doors and windows**: `opening_points` are the middle of each opening's bottom edge, on the wall: z is the floor for a door, the sill for a window. Each finds its wall by itself; `opening_width_mm` and `opening_height_mm` give its size. An opening must fit between the wall's corners and not overlap another. `opening_kind` says what stands in it, one word for all or one per point: `opening` (the default) leaves a hole; `door` or `door_left` has its hinges on the left, `door_right` on the right, `door_double` two leaves; `window`, `window_2_panes` and `window_3_panes` have panes side by side; `auto` puts a door where the opening starts at the wall's foot and a window elsewhere.
- **Which way a door opens**: `door_opens_to` is the side of the line it swings to, looking along the line: `left` is inside a counter-clockwise outline. Hinges are left or right as seen by someone who pushes the door open, the way IFC counts them; some countries name the sides the other way round.
- **How they are drawn**: from the opening's size and the wall's thickness; the frame fills the opening. Doors are closed, with a frame 100 mm deep, flush with the face they open to, and the leaf 20 mm back in it; windows are 70 mm deep in the middle of the wall. Frames are never deeper than the wall, and openings under 300 mm per leaf or pane get thinner frames. `frame_material` is for frames and door leaves (`other` for plastic).
- **Slabs**: `building_slabs` takes closed flat outlines of any shape, as the top face (`outline_at`). A sloping outline makes a pitched roof plane with its thickness square to it. `openings` are closed outlines of stairs and shafts: each cuts one slab, the one it lies in at its height, so copy a shaft to every floor. A notch at the edge belongs in the outline.
- **Heights that fit**: a wall from floor to floor stands on `z` of its floor with the storey height less the slab's thickness, or runs past the slab's edge outside it. Nothing is cut where a slab, a wall and a column share space, and then all of them count in `mass_kg`.
- **Joining**: `building_join` names the project and the building, sets `storey_levels` and `storey_names` for all parts, and gives one mesh and mass. Without it the export joins the graph's building outputs by itself, with the levels and names given in any of them.
- **What the file holds**: `IfcWall` and `IfcSlab` with type, material layer, thickness, areas, volumes and weights with and without openings, whether they are external and load-bearing; each opening as an `IfcOpeningElement` that the program cuts out; an `IfcDoor` or `IfcWindow` filling it, with type, swing or panes, materials, whether it is external, width, height, perimeter and area; and which walls are joined. An opening's name is its door's or window's name too, and a door that is moved or resized keeps its id.
- **Limits**: one material layer per wall or slab. Walls are upright, of one height (no gable tops), with rectangular openings; a curved wall becomes short straight ones. `mass_kg`, areas and volumes leave doors and windows out, since their weight depends on the make. Doors only swing (no sliding or revolving ones) and have no handles, plans show no swing arcs, and openings in slabs stay empty. Roofs are single slabs, and stairs, railings and rooms are not made.

### Lattices (`unit_cell_lattice`, `voronoi_lattice`, `lattice_mesh`, `tpms_lattice`)

Fill a closed shape with a lattice and get printable or CAD-ready geometry. The `shape` port of every lattice operator takes a watertight mesh (`box`, `sphere`, `cylinder`, `extrude`, …) or a B-Rep solid (`brep_box`, `brep_difference`, …; tessellated automatically). An open mesh is refused, because it has no inside.

- **Strut lattices**: `unit_cell_lattice` repeats a unit cell through the shape: `cubic`, `bcc` (centre to corners), `bccz` (bcc plus vertical edges), `fcc` (an X on every face), `octet` (fcc plus an inner octahedron, stiff and stretch-dominated), `diamond` (4 struts per node, very open) or `kelvin` (truncated octahedron foam). `cell_x`/`cell_y`/`cell_z` set the cell size and `origin` shifts the pattern. Shared struts appear once and crossing struts are split where they meet, so the network is connected.
- **Voronoi lattices**: `populate_solid` scatters seeded points in the shape (`even` keeps them apart); `voronoi_lattice` turns them into the edges of 3D Voronoi cells, an irregular foam. More points make smaller cells; a new `seed` gives a new pattern.
- **Trimming**: `trim` is `clip` (cut struts at the surface, default), `inside` (keep only whole struts inside) or `none` (whole cells over the bounding box). Pieces shorter than `min_length` are dropped (0 picks a sensible length). `surface_nodes` lists the strut ends that touch the surface, handy as supports.
- **Solid parts**: `lattice_mesh` thickens struts (one `radius` or one per curve, for graded lattices) into one watertight mesh with smooth joints (`blend`). With `shape` wired it cuts the lattice exactly at the surface, and `skin` > 0 adds a closed outer wall of that thickness joined to the struts. Keep `voxel_size` well under the strut radius; finer is smoother but slower. For an exact STEP solid, wire the struts into `brep_pipe` with `merge: true` and `node_radius > radius` to build one closed NURBS solid per connected component.
- **Surface lattices**: `tpms_lattice` fills the shape with a triply periodic minimal surface (`gyroid`, `schwarz_p`, `diamond`, `neovius`). `mode: sheet` makes walls of `thickness` (at least 1.5 × `voxel_size`); `mode: network` fills one side of the surface, with `offset` making it thicker or thinner. `skin` and `blend` work as in `lattice_mesh`.
- **Analysis and optimization**: strut outputs wire straight into `truss_analysis.elements` (and `surface_nodes`, filtered with `script_list` if needed, into `supports`). Stretch-dominated cells (`octet`, `fcc`, `bccz`) suit a pin-jointed check best; `cubic` and `bcc` are bending-dominated and may report mechanisms. Cell size, strut radius and wall thickness are numbers, so `locust optimize` can tune them.

### Surface Panelling (`surface_grid`, `surface_panels`, `place_in_cells`)

Clad a surface: divide it into a grid, then cut the grid into panels or put a part in every cell. See `panelled_facade.json`, `hexagon_canopy.json` and `tower_shading_parts.json`.

- **What can be divided**: an open mesh (`mesh_plane`, `loft` with `cap: false`, `form_find.meshes`); faces of a B-Rep solid picked with `faces` as in `brep_faces` (`normal:+z`, `curved`, a number), with points and normals on the exact surface; or two or more curves in order, for the surface through them (`smooth` bends it through all of them). Faces that share an edge are divided as one surface unless `separate_faces` is set. Closed shapes are refused: pick faces, or leave the caps off.
- **How it is divided**: a sheet runs between its four corners, found where its edge turns most (name them with `corners` when it has more or fewer); an open tube runs all the way round. Grid lines start evenly spaced along the edges. On standing surfaces v runs up; on flat ones u runs along +x. Set `u_count` / `v_count`, or `max_width` / `max_height` for the largest mean cell size. For a twisting tower, wire the curves themselves instead of a loft: the grid then follows them.
- **The grid**: `points` and `normals` have one branch per row (`{...;row}`), and a row around a tube ends on its first point again. Keep the branches when you move points on the way (no `flatten`). `cells`, `centers` and `cell_normals` are one flat list per surface, row by row: use `centers` for attractors and other per-cell values.
- **Holes**: `fill_holes` divides a sheet as if its windows were not there, and `on_surface` is false for cells over one, ready for `cull_pattern` on `cells`, `centers` or quad panels. Without it, a sheet with one hole is divided in rings around the hole. A tube with holes in its side is not supported.
- **Panels**: `surface_panels.pattern` is `quad`, `triangle`, `diamond`, `hexagon` or `brick`; `turn` runs it along v. Patterns wider than one cell are trimmed at the edges, and around a closed surface need a matching `u_count` (even; a multiple of 6 for `hexagon`). `gap` is the joint width, `thickness` makes solid panels in front of the surface (negative: behind it), `opening` cuts out a share of each panel's area (one value, or one per panel in the order of `centers`).
- **Flatness**: `warp` is how far each panel's corners are from one plane; compare it with what the material can take (cold-bent glass, sheet metal). `flat: true` flattens each panel by that much, so neighbours no longer meet exactly. `triangle` panels are always flat. To make quads nearly flat without steps, form-find with `mesh_planar_quads` first.
- **Parts**: draw the part once in the xy plane with z pointing out of the surface. `place_in_cells.mode` `morph` stretches the part's rectangle over each cell and its height along the normals (wire `surface_grid.normals`), so parts drawn to the rectangle's edges join up; long straight edges stay straight, so subdivide a part that should curve inside a cell. `fit` scales a rigid part into the cell and `rigid` only moves and turns it, with the part's origin at the cell's middle; both keep exact solids exact. `part_index` picks a part per cell (-1 leaves it empty) and `scale` varies the height (`morph`) or size per cell.

### Parts Lists and Cutting Sheets (`parts_list`, `cutting_sheets`, `.csv`)

Take a design to the workshop: members as a list, panels flat on sheets. See `shelter_for_workshop.json`.

- **Members**: wire `building_frame.building` (or `building_join.building`) into `parts_list`. Members of one kind, section, material and length (within 0.5 mm, cut to the longest) are one part, `M1`, `M2`, ..., with a quantity, weights and the names of its members as the IFC file has them. Lengths run along the centre lines, joint to joint, so they are usually longer than the real pieces: give `end_trim_mm` once the joints are known (one value, or one per member in the order of `kinds`), and `cut_length_mm` is filled in. Sections have sharp corners, so rolled ones weigh a little differently from the catalogue. Walls and slabs are not listed.
- **Panels**: wire `surface_panels.outlines` into `cutting_sheets.outlines` and `openings` into `holes`; any flat closed curves work too. Set `model_unit_m` (1 for metres, the default; 0.001 for millimetres), `sheet_width_mm` and `sheet_height_mm`, and `material`, `thickness_mm` and `density_kg_m3` for weights. All panels wired in are one job with labels that never repeat; material and thickness can differ per panel, and each sheet holds one kind.
- **Panels that aren't flat** have no true size on a sheet. One with a corner more than `flat_tolerance_mm` (1 mm) from a plane is left out, and `left_out`, the table and a note on the drawing name it. Check that `left_out` is empty before handing files over. To fix it use the `triangle` pattern, or `flat: true` on `surface_panels`.
- **On the sheet** a part shows the side its normal points to and is never turned over. The arrow before its label points to its top in the design (+z, or +y for level panels). Parts are packed by their outline, hollow ones by the convex outline around them, and nothing is put inside openings. `turning: "grain"` keeps each part's up direction along the sheet's width, `quarter` allows quarter turns only. The width of the cut is not taken off: the machine does that, and `spacing_mm` has to leave room for it.
- **Layers**: `CUT` outlines, `CUT-HOLES` openings, `LABELS` marks as single lines that can be engraved, `SHEET` and `NOTES` for reading only. `key` is a drawing of the panels in place with their labels, on `KEY` layers of its own, `KEY-LEFT-OUT` for ones left out; leave it out of the outputs if the cutter should not see it.
- **CSV**: `--out list.csv` writes every table the graph outputs (each text of more than one line), one after the other with an empty line between; for a file per table, output one `table` at a time.

### Form-Finding (`form_find`)

`form_find` is a particle solver (projection goals with momentum, pure Rust) that relaxes curves and meshes into equilibrium shapes:

- **Particles**: curve points and mesh vertices within `tolerance` merge, so curves and meshes that share points act as one network. Two different points of one segment or face must be farther apart than `tolerance` (otherwise it is an error: lower `tolerance`); repeated points in a curve, such as a closing point equal to the first, are simply dropped.
- **Goals**: every curve segment and mesh edge is a spring toward `rest_length_factor` x its starting length (`strength`, or `mesh_*` for meshes; 0 pulls toward zero length for a minimal net). `tension_only` makes cables that go slack. `bending_strength` pulls consecutive curve points into line (bending-active rods, elastic gridshells). `angle_strength` turns every curve joint toward `angle_deg` degrees (180 = straight, 90 = square corner), or with `angle_deg` below 0 keeps each joint's starting angle (a pre-bent rod that springs back). `load` acts on every particle, `load_points` + `loads` add point loads. `anchors` + `anchor_fixity` fix particles (e.g. `[0, 0, 1]` to slide on a floor). Springs on the same pair of particles (a curve along a mesh edge, two meshes sharing a seam) merge into one: strengths add, rest lengths average by strength.
- **Pulls**: `pull_points` + `pull_targets` (one target for each point) hold the particle that starts at a point somewhere else, anchored or not, and the rest of the shape follows: lift a corner, or a crown to a given height. Rest lengths, angles and volumes still come from the model. An anchor can't do this, since it has to sit on a particle. In `locust preview` the user makes pulls by dragging: "Pull points" (or P) shows the particles, a double-click on a pulled one removes its pull. The two are ordinary inputs, so `optimize` can vary their coordinates.
- **Starting shape**: `start_points` gives where each particle starts, in the order of `points`: the places `anchors`, `load_points` and `pull_points` refer to. `start_from` begins from the `points` of another run of the same model instead, which gets there sooner after a small change. A shape with folds can settle in others when it begins elsewhere, so the shape seen while dragging can differ a little from the one after letting go, which is always a full run from the model.
- **Scale**: a load of size f balances a spring of strength k stretched by 2 f / k **model units**, so a lower strength (or a bigger load) gives a deeper sag or a higher rise. Because the stretch is a length, the shape depends on the model's scale: the same settings on a model drawn in mm instead of m give a shape 1000 times flatter, relative to its size. Scale loads by 1000 (or strengths by 1/1000) when you work in mm. The default `converge_tolerance` (1e-7 x the model size) already follows the scale.
- **Funicular shells**: anchor a flat `mesh_plane` (e.g. at `mesh_boundary_points`, which welds vertices within its own `tolerance` across the meshes of a branch and lists each boundary point once; or at its corners) and use `load` `[0, 0, 1]` to push it up into the compression form (the inverted hanging net); `[0, 0, -1]` gives the hanging tension form.
- **Flat panels**: wire closed outlines (e.g. `polyline` with `closed` true, at least 4 points that sit on curve points or mesh vertices) into `planar_faces`, or set `mesh_planar_quads` to keep the quads of every mesh flat (a triangulated grid's triangle pairs are read back as quads). `planar_strength` (default 1000) sets how hard; higher is flatter but needs more iterations. `planarity` reports, per panel (`planar_faces` first, then mesh quads), how far its corners are from one best-fit plane. Panels with three anchored corners must stay in the anchors' plane, so anchor at corners rather than along a whole edge when panels must be flat.
- **Pressure and volume**: `mesh_pressure` is a force per unit area along each face's normal. On a closed mesh it inflates outward (negative deflates); on an open, anchored sheet it pushes along the faces' winding (a cushion; flip the sign for the other side). `mesh_volume_factor` holds each closed mesh at that share of its starting volume (1.5 inflates by half, 0.7 deflates) with `mesh_volume_strength`; it is an error on an open mesh. `volumes` reports each mesh's volume (0 for open meshes). A closed mesh under pressure or a volume goal needs no anchors.
- **Collisions**: `collision_radius` keeps particles at least twice that distance apart, except pairs joined by a segment or edge (self-collision of nets and cloth). `obstacles` takes closed meshes (`sphere`, `box`, `brep_to_mesh`, ...) that particles stay outside of, by `obstacle_clearance`; contact is frictionless, so a part resting on a round obstacle may need an anchor in x/y to stop it sliding off. `collision_strength` weighs both. Particles that move more than about the radius per iteration can pass through each other or a thin obstacle: use a smaller `load` or more, smaller steps. With obstacles, unanchored loads are not checked, since an obstacle can carry the part.
- **Outputs**: relaxed `curves` and `meshes` (same order and faces), `edges` (each joined pair of particles once, as a line, ready for `truss_analysis`), `edge_lengths`, `points`, `start_points`, `planarity`, `volumes`, and `converged` / `iterations` / `max_move`. The run stops once no particle has moved more than `converge_tolerance` for 10 iterations in a row. Check `converged`; raise `max_iterations` or lower `momentum` if it is false. All branches of one `form_find` share a work budget of about 500 million iterations x (goals + particles), checked before each branch runs, so very fine meshes need a lower `max_iterations` or a coarser grid.
- Every connected part of the network must be anchored along each axis its loads act on, or it is an error (the loads would carry that part away); the message names a point of the part. Points that no segment or edge uses take no load. Anchors, load points and pull points must sit on a particle.

### Finishing Solids (`brep_fillet`, `brep_chamfer`, `brep_offset`, `brep_shell`, `brep_measure`)

- **Picking edges and faces**: `edges` (and `open` on `brep_shell`) is a selector. Words: `all`; numbers (`0 4 7`, as `brep_edges` / `brep_faces` list them); `parallel:x|y|z` (straight edges along an axis); `at:+z` (also `-z`, `+x`, `-x`, `+y`, `-y`: edges or faces lying in the solid's highest or lowest plane on that axis, such as a box's top edges); `normal:+z` (flat faces facing that way; `normal:z` either way); `convex` / `concave` (edges where the solid turns outward / inward); `flat` / `curved`. Terms separated by commas add up; words joined by `&` must all hold: `parallel:x & at:+z, parallel:z` is the two top edges along x plus the four vertical ones. The optional `near` points add the edge (face) nearest each point, which keeps working when numbers change. A selector that picks nothing is an error. Edge and face numbers follow the solid's own order: they are stable for the same graph, but any operation that rebuilds the solid renumbers them, so prefer rules or `near` points over numbers when chaining. Wire `brep_edges` / `brep_faces` with the same selector to see (in the preview or `eval`) exactly which ones an operation takes; `brep_fillet`/`brep_chamfer` also output the edges they took and `brep_shell` the outlines it opened.
- **`brep_fillet` / `brep_chamfer`**: straight edges between two flat faces, whose two ends are corners where exactly three flat faces meet (boxes, extrusions of polylines, plates from `brep_extrude_holes`, `brep_shell` results, imported prismatic parts). Convex edges lose material, concave (inside) edges gain it. At each corner: one finished edge runs into the third face (exact ellipse cut); two make a mitre, which needs a mirror-symmetric corner (true for boxes and straight extrusions, not for a leaning extrusion); three meet in a ball (fillet) or a triangle (chamfer). With `edges: "all"` every edge that qualifies is taken and the rest are skipped (`report` says how many); any other selector that picks an edge it cannot take is an error. Refused with an error: edges on curved faces (a rim where a flat face meets a cylinder), corners of four or more faces, two finished edges at a non-symmetric corner, convex and concave edges finished together at one corner (with `all`, the concave edges at such a corner are skipped and `report` says how many), and sizes that use up an edge or make faces cross. Flat faces that come split in pieces (STEP files and booleans often leave them so) are joined first, so a split face acts as one. Fillets are exact NURBS cylinders and sphere patches, so the solid stays an exact STEP part; volumes match OpenCascade to 1e-7.
- **`brep_offset`**: moves every face by `distance` (positive grows): planes stay planes, cylinders and spheres keep their axis or centre with a new radius; sharp corners stay sharp and tangent edges stay tangent, so a filleted box offset by -1 is the smaller box with radius r-1. Works on solids whose faces are flat, cylindrical or spherical patches (no cones, tori or freeform faces, and not a whole `brep_sphere`). Refused: a shrink bigger than a fillet radius (the face would vanish) or than half a wall (faces would cross or turn inside out).
- **`brep_shell`**: walls `thickness` thick, measured inward; `open` picks faces to remove (empty: a closed hollow, as a second inner shell). Open faces must be flat and meet their neighbours at an angle: shell first, then fillet the shelled solid's edges (as `rounded_tray.json` does: convex outer corners at r, concave inner corners at r - thickness to keep the wall even).
- **`brep_measure`**: `area`, `volume`, `centroid` (centre of mass at uniform density) from the exact surfaces: exact for flat faces, about 1e-7 relative for curved ones at `tolerance: 0` (automatic); a smaller tolerance is closer and slower. Mass = volume × density (mind the units: mm³).

### File Import (`import_step`, `import_mesh`, `import_ifc`, `import_revit`)

- **Getting the file in**: import nodes take a file's contents in their `file` input (text, or a `data:...;base64,` URL for binary files such as most STL). Give it with `--file NODE.file=PATH` on `locust eval`, `validate`, `render`, `optimize` or `preview` (any file; binary goes in as base64), with `files: {"NODE.file": "/abs/path/part.step"}` on the MCP tools `validate_graph`, `eval_graph`, `render_graph` and `optimize_graph`, or with the Open file button on the node in `locust preview`. The file is set for that run only: saved and optimized graphs keep the input as it was, not the file. Without a file the node stops with an error that says how to give one. `preview_show_graph` sends no files, so a graph shown that way needs its file opened in the window.
- **`import_step`**: STEP (AP203, AP214, AP242) to exact B-Rep `breps`, one per solid and per placed copy in an assembly, converted to millimetres from the file's unit (`unit` says which; `scale` multiplies after that). Planes, cylinders, cones, spheres, tori, B-spline/NURBS surfaces, linear extrusions and revolutions come in exact; circles and ellipses become exact rational curves, other curves are fitted within 1e-6. A face that goes all the way round (a shaft, a ball, a ring, the side of a loft or a pipe) comes in as several faces side by side, each at most 150° wide. Imported solids work with every `brep_*` node, lattices (`shape`), `brep_to_mesh`, and STEP export. What can't be rebuilt exactly comes out in `meshes`, tessellated from the file's own surfaces: solids with odd geometry (such as a surface that folds over itself), open surface bodies, faceted shells (`FACETED_BREP`, as Locust's mesh STEP export writes), and solids bigger than B-Reps support (1e6 mm across). `report` lists each fallback and why; read it, and say so to the user, when `meshes` is not empty. It also says when the file's own edges lie off its surfaces, and how far: the faces then meet only that closely. A STEP file also carries colours, names and PMI that are not read.
- **`import_mesh`**: OBJ or STL (`format`: `auto`, `obj`, `stl`) to `meshes` (one per OBJ `o`/`g` part or STL solid, with `names`) and `mesh` (all merged). OBJ polygons are triangulated (concave ones too); texture coordinates, normals, materials, lines and curves are ignored. STL corners at the same position are joined, so a closed STL comes in watertight; `report` says whether each part is closed (lattices and `form_find` obstacles need closed meshes). These formats store no units: coordinates are taken as mm, so set `scale` (1000 for metres, 25.4 for inches).
- **`import_ifc`**: an IFC file (`.ifc`; IFC2x3, IFC4, IFC4x3) from a product library or a building program to one coloured mesh per object, in mm (the file's unit is converted) and where the object stands. `meshes`, `names`, `kinds` (`IfcDoor`), `types` (often the maker's product name), `materials`, `sizes` (width, depth, height along the object's own axes) and `planes` (those axes) go together item by item; `properties` has a branch of `Set.Name: value` lines per object; `mesh` is all of it merged. `only: "IfcDoor, IfcWindow"` reads just those kinds. To draw one product, bring it from its own axes to the origin with `orient` (`planes` to `from`, `to: "XY"`), then `drawing_view` it. Curves come as straight pieces within `tolerance_mm`; `exact: true` also gives solids with curved faces as `breps` (slow for whole buildings). Openings are cut out of what they are in. Left out unless `only` names them: rooms, zones and the openings themselves; always: lines, 2D symbols and texts. Not read: rail and road alignments (`IfcSectionedSolid`, `IfcCurveSegment`), `.ifcXML`, `.ifczip`. Slopes on the flanges of rolled sections are drawn level. Read `report`: it names each object or cut that could not be read, and says when meshes have gaps, as many makers' files do (fine to draw, not to cut).
- **`import_revit`**: a Revit family (`.rfa`, saved by Revit 2015 to 2027; no Revit needed) to coloured `meshes` in mm, one per body, with `names`, the merged `mesh`, the `type` and its `parameters` (`name: value`). The shapes are those Revit saved for the type the file was last saved with: other types are named in `report`, but their shapes are not in the file. Left out: the ceiling, wall or face block a hosted family is modelled on, hidden forms, simplified forms for coarse views, and bodies whose subcategory or material has a word of `leave_out` in its name (default `coverage, clearance`: a speaker's sound cone can be 50 m wide). Everything is a mesh (curves within 0.3 mm), so use mesh nodes, `drawing_view` for plans and elevations of it, and `.glb`, `.stl`, `.obj` or faceted `.step`. Lines of `report` that start with `INCOMPLETE` or `MISSING` name shapes that could not be read (some spline surfaces of imported CAD): tell the user, as nothing stands in for them. Projects (`.rvt`) are not read.
- **Large and far-off files**: files up to 64 MB. Parts far from the origin keep their position (solids are kept in a local frame, as built ones are).

### 2D Drawings (`drawing_view`, `drawing_section`, `drawing_curves`, `drawing_sheet`, `section_curves`, `contour_curves`)

Plans, elevations, sections and isometrics as flat line work at real size (1 unit = 1 mm) on CAD layers, exported with `--out sheet.dxf` (AutoCAD 2000 format), `.svg` or `.pdf`. A drawing travels on its own `drawing` wires.

- **`drawing_view`**: `geometry` (solids, meshes and curves in one list) seen from a named `view` or along `direction`. Visible lines go on layer `VISIBLE`, hidden ones dashed on `HIDDEN` (off with `hidden_lines: false`). Overlapping lines are drawn once, so there is nothing to clean up in CAD.
- **`drawing_section`**: cut by the plane through `origin`, square to `direction`, which is the way you look: `[0, 0, -1]` for a floor plan (origin 1200 above the floor), `[0, 1, 0]` for a section seen from the front, `[1, 0, 0]` from the left. Cut outlines go on `CUT` (closed polylines and circles), hatching on `HATCH`, and what lies behind on `VISIBLE`; `depth` limits how far behind, `beyond: false` leaves only the cut. Each item is cut and hatched on its own. A plane exactly on a flat face takes the material behind it; if a section comes out empty, move the plane a little or turn `direction` round.
- **`drawing_curves`**: grid lines, centre lines or contours on a layer of their own, with `color`, `linetype` and `lineweight_mm`. `fill` fills closed curves in the layer's colour: `solid` (a room on a key plan, with a pale `color` such as 11), `lines` or `cross` (trunking, walls) with `fill_spacing` between the lines in mm at real size.
- **`drawing_sheet`**: drawings in a `row` or `column` with `titles` and the scale under each, or on top of each other (`overlay`, for a grid over a plan). It takes one list: join wires with `merge_lists`. `plot_scale` (50 for 1:50; 0 picks one that fits the paper) sizes text, hatching, dashes and line widths, never the geometry. See below for `paper`, `title_block` and `notes`.
- **Layers per part**: `layer_prefix` takes one name per item (the last repeats): `["WALL", "SLAB"]` gives `WALL-CUT`, `SLAB-CUT`, ...
- **What is exact**: on B-Reps, straight edges, circles and the outlines of cylinders, cones and spheres are true lines, arcs, circles and ellipses, and cut outlines have true arcs. Freeform faces, and slanted cuts through round ones, give polylines whose points lie on the surface. Meshes are drawn as they are: a 32-sided mesh cylinder gives 32 sides, so build round parts from `brep_*` nodes when they go to CAD. On organic meshes (`multipipe`, `lattice_mesh`, `tpms_lattice`) set `crease_angle_deg: 180` and `hidden_lines: false`, or every small facet is drawn.
- **`section_curves` / `contour_curves`**: the same cuts as closed curves in space, to loft, analyse or lay out as slices; `contour_curves` gives one branch per level.
- **Curves without a drawing**: a graph that outputs only curves also exports to `.dxf`, as they lie in space, on a layer per node. A graph that outputs drawings and curves is refused: put the curves on a drawing with `drawing_curves`.
- **Check it**: `locust render` (and `render_graph`) draws a graph whose only geometry is drawings, and `eval` reports each drawing's size, scale and entities per layer. `.dwg` files are left to the CAD program: open the DXF there and save it.

#### Dimensions, notes and title blocks (`drawing_dimensions`, `drawing_radius_dimensions`, `drawing_angle_dimensions`, `drawing_notes`, `title_block`)

Each of the first four takes a `drawing` and gives it back with something added, so chain them: `drawing_view` → `drawing_dimensions` (across) → `drawing_dimensions` (`along: "vertical"`) → `drawing_radius_dimensions` → `drawing_sheet`. **Dimension each view before it goes on a sheet.** Points are given in the model's own coordinates, for elevations and sections too; the drawing knows its view. Distances named `_mm` are paper millimetres, so they look the same at any plot scale; the sizes written are always the model's.

- **`drawing_dimensions`**: without `points`, the overall size. With `points`, a `chain` between neighbours, the `total`, or `both`; `along` is `horizontal`, `vertical` or `aligned`. The line stands 10 mm outside the drawing (`side` picks where), and the next one on that side goes outside it. Extension lines start at your points, so give points on the edge of the part nearest that side. `line_at` puts the line through a point instead. `ends: "tick"` for buildings, `texts` such as `<> TYP.` to add words round the size.
- **`drawing_radius_dimensions`**: reads circles and arcs from the drawing. Without `points`, every size once with its count (`4x Ø12`); with `points`, the circle nearest each. `texts: ["<> H7"]` adds a fit. If texts run into each other, set `angle_deg` and `offset_mm` per circle. Needs `brep_*` solids seen along the axis.
- **`drawing_angle_dimensions`**: at `vertex`, counterclockwise on the drawing from `from` to `to`; swap them for the other angle.
- **`drawing_notes`**: text on an arrow to each point, or centred on it with `arrow: false` (room names). `\n` in a text starts a new line.
- **Sheets**: `drawing_sheet` with `paper` (`A3`, `A4 portrait`, `594x420`) draws the paper's edge and a border, puts the `title_block` in the lower right corner and numbered `notes` beside it, and picks the largest usual scale that fits. A `plot_scale` that does not fit is refused, naming one that does. `title_block` fills in the scale and paper size itself; `more: ["Client: ACME"]` adds boxes.
- **In CAD**: DXF gets true `DIMENSION` entities (linear, radius, diameter, angular) with dimension styles named `LOCUST-...`, and `LEADER`s. Moving or stretching them measures again. The frame is in model space at real size: plot the border's window at the sheet's scale. A framed SVG or PDF is the size of the paper and prints at scale.
- **Slanted views** (isometrics, and any `direction` not along an axis) show most lengths shorter than they are. `along: "aligned"` writes the true length from the first point to the last all the same: a 100 mm edge on an isometric reads 100. In DXF its dimension style carries the factor (`DIMLFAC`), so CAD programs measure the true length too. `horizontal` and `vertical` sizes, overall sizes and angles are written where the view shows them as they are, such as heights on an elevation or the front of a building turned in plan that you look at square on, and refused elsewhere.
- **Limits**: text is not moved off lines of the drawing it lands on: look at a render and adjust.

#### Sheets with viewports (`drawing_model`, `drawing_layout`)

For a set of sheets that show one model at several scales, as CAD programs do with layouts. For one framed sheet at one scale, `drawing_sheet` is enough.

1. Draw each view at real size and give it the scale it will be shown at: `drawing_sheet` with `arrange: "overlay"` and `plot_scale`, no `paper`. Then dimension and note it. Do this before step 2: in the model the views no longer lie at the solids' coordinates.
2. `drawing_model` puts the views side by side in one model. Each keeps its own scale (or give `plot_scales`, one per drawing), so its text, dimensions and hatching have their size on paper in a viewport of that scale. Its `centers` are the points for the viewports to look at.
3. `drawing_layout` adds one sheet. Chain it for more: `drawing` of one goes into `drawing` of the next. Output the last one.

```json
{ "id": "sheet_1", "op": "drawing_layout", "inputs": {
    "name": "AV-01", "paper": "A3",
    "corners": [[22, 120, 0], [22, 21, 0], [118, 21, 0], [323, 220, 0]],
    "widths_mm": [296, 92, 124, 84], "heights_mm": [165, 86, 86, 64],
    "scales": [200, 60, 50, 1000],
    "frozen_layers": ["", "", "", "GRID, DIMENSIONS, NOTES, *-HATCH"],
    "borders": [false, false, false, true] } }
```

- Lists have one value per viewport; a shorter list repeats its last value. `corners` decides how many viewports there are. Without it the sheet has none (a cover).
- `scales` 0 picks the first usual scale at which everything shown fits. `widths_mm` and `heights_mm` 0 reach to 10 mm from the paper's edge. `look_at` unwired is the middle of everything the viewport shows. So one corner alone gives a sheet with the whole model on it.
- `look_at` takes `centers` from `drawing_model`. For a key plan, give the plan's center a second time (`list_item`, then `merge_lists`).
- `frozen_layers` hides layers in one viewport only: names with commas between them, `*` for any letters, `PLAN|*` for everything of the external reference PLAN. Hiding the layer a block is put on hides the whole block. A name that matches no layer is an error that lists the layers there are.
- `turns_deg` turns what a viewport shows, counterclockwise, its text and dimensions with it.
- What is on the paper itself goes in `sheet`, in millimetres from the paper's lower left corner at `plot_scale` 1: `drawing_curves` for borders and rules, `drawing_notes` with `arrow: false` for titles. Several drawings are laid over each other (`merge_lists`). `title_block` takes a `title_block` node and draws the border too. `<SCALE>`, `<PAPER>` and `<SHEET>` in the texts are filled in; viewports of different scales give `AS SHOWN`.
- `examples/drawing_layouts.json` has two sheets with a plan at 1:200, details at 1:60, 1:50 and 1:40, and a key plan at 1:1000.

**Output.** `--out set.dxf` holds the model and every sheet as a layout tab, opens on the first one, and plots 1:1 in mm. `--out set.svg`, `locust render` and the preview show the sheets, not the model, side by side. `--sheet AV-01` (MCP: `sheet`) picks one; its SVG is exactly as big as the paper. `--out set.pdf` has every sheet as a page of its own, ready to print; see below. Render one sheet at a time to check it: side by side they are too small to read. Several drawing outputs with sheets go into one file with all sheets; a model they share is there once.

**PDF.** `--out set.pdf` (MCP: `out_path`, or Export in the preview) needs no CAD program.
- One page per sheet, in the order they were added, each as big as its own paper, so A3 and A1 can be in one file. Bookmarks have the sheets' names. `--sheet AV-01` writes that page alone.
- Print at 100% ("Actual size") for true scale: Acrobat starts out with that, other programs may fit the page to the printer's margins.
- It shows what `locust render --sheet` shows, but as lines, fills and letters, sharp at any size: line weights, dashes, hatches, plotted colours, cut and turned viewports, frozen layers, faded and clear pictures. Black and greys are written as greys, which most printers make of black ink alone.
- Letters are text to search and copy, Thai too, in Locust's own fonts, which come with the file: see "Text in pictures". Its colours are those of a colour plot style; an office's `.ctb` is only for the CAD program.
- A picture of a `dxf_sheet` template that was not wired to `pictures` is missing in the PDF; the export says which.
- A drawing without sheets gives one page: the paper of its `title_block`, or the drawing at its plot scale with 10 mm around it.
- The same graph gives the same file: there is no date in it.

**Limits.**
- Viewports are rectangles that look straight down on the drawing.
- In SVG, PDF and PNG a text that crosses a viewport's edge keeps only the letters that are whole inside; CAD programs cut through the letter.
- On the Model tab dashed lines can look solid: dashes are sized for the sheets (PSLTSCALE 1, LTSCALE 1), where they look the same at every scale.
- To plot from a CAD program instead, sheets are set up for `DWG To PDF.pc3`. It has A0 to A4 without margins; for another size, choose the paper when plotting.
- LibreDWG up to 0.15 loses the frozen layers of viewports in `dxf2dwg`. Save as DWG from a CAD program instead.

#### Sheet templates, tables, legends and pictures (`title_block_side`, `drawing_table`, `drawing_legend`, `drawing_image`)

A shop drawing sheet is a template on paper with viewports in the room it leaves. Everything here is in millimetres **on paper**.

- **`title_block_side`** draws the whole template for a `paper` size: a frame (`margin_mm`, `left_margin_mm`, `frame`: `single` or `double`) and a column `width_mm` wide down the right side.
  - `sections` says what the column holds, from top to bottom: `logo`, `company`, `client`, `project`, `fields`, `notes`, `legend`, `key_plan`, `revisions`, `status`, `title`, `people`, `scale`, `number`. Logos, company, fields, notes, legend, key plan and status take no room when they have no content; the other boxes stay, empty, to fill in later: leave them out of `sections` if they aren't wanted. `space` is empty paper. A row of your own goes between them as text: `PHASE=2 | ZONE=B` puts labels over the values, `CHECKED: J. DOE` beside them. `free_room` names the section that takes the height left over. `status` is a stamp such as `FOR APPROVAL` in `status_color` (1 red, 7 black).
  - Text too long for its box is wrapped, then written smaller, then refused with the box's name. A column that is too full is refused with a list of what height each section needs: leave one out, make `width_mm` bigger or `notes_text_height_mm` smaller.
  - Wire `drawing` to `title_block` **or** `sheet` of `drawing_layout`, not both: it brings the border. It does not go into `drawing_sheet`. Place the main viewport by `area_corner`, `area_width_mm`, `area_height_mm`, and the key plan's by `key_plan_corner`, `key_plan_width_mm`, `key_plan_height_mm` (`key_plan_at`: in the `column` or a corner of the drawing area such as `top_right`; the area outputs do not leave that corner out, so keep the main view clear of it). `merge_lists` joins the two corners and the two widths.
  - `<SCALE>` (the default of `scale`) becomes the sheet's scale, or `AS SHOWN` when viewports differ; `<SHEET>` becomes the sheet's name and `<PAPER>` the paper's.
  - In a CAD program the frame and boxes are one block, `TITLE-BLOCK-A3`: double-click it to edit the texts. An attribute is one line, so a long title has several (`TITLE`, `TITLE_2`). Notes, legend and revision table are plain text and lines.
- **`drawing_table`**: `rows` as text, cells apart by `separator` (`|`), with `headings` or `heading_row`. Columns share `width_mm` by what they hold unless `column_widths_mm` says otherwise; text wraps and rows grow. `<1>` in a cell puts the first of `drawings` there, scaled to fit. Stack tables by wiring `bottom_left` to the next one's `top_left`. A revision table is `heading_at: "bottom"` with `empty_rows` to fill in by hand; `title_block_side` makes its own from `revisions` (`A | 2026-03-02 | FOR APPROVAL | KM`, oldest first).
- **`drawing_legend`**: `symbols` with `descriptions` and optional `quantities`; or `layers_of` a drawing, whose layers are shown by their colour and line type. `layer_descriptions` (`AV-CABLE: Speaker cable`) picks and names them, `layer_bars_mm` draws a filled bar of true width instead of a line, as for trunking. Wire one or more to `legend` of `title_block_side`, with `width_mm` as wide as the column.
- **`drawing_image`**: a PNG or JPEG by `--file NODE.file=logo.png` (or the MCP `files` argument). Give `width_mm` or `height_mm`; it is never stretched. For a watermark set `fade` to 80 or so and `angle_deg`, and wire it to `watermark`. Pictures lie under all lines and text, and a watermark on a sheet lies under the viewports.
  - SVG, PDF and PNG hold the pictures. **A DXF holds only their `path`**: `locust eval --out sheet.dxf` and the MCP export write the files next to the DXF and say so. They never overwrite a different file, and write nothing outside the DXF's folder: for a `path` such as `..\..\logo.png` put the picture there yourself. Send the pictures along with the DXF.
- **Thai**: DXF files with Thai text use Microsoft Sans Serif (Tahoma for bold), which Windows has and which hold both Latin and Thai letters; other files keep Arial. Thai has no spaces to wrap at, so mark places to break with U+200B (or `\n`).
- `letter_width: 0.85` writes narrow lettering.

#### Equipment and other blocks (`equipment_blocks`, `drawing_block`, `dxf_block`, `insert_blocks`)

A block is something drawn once and put on drawings many times: a loudspeaker, a rack, a symbol. In DXF each is written once, however often it is used, and its attributes (named texts such as `ID`) can be edited and listed in CAD. Blocks travel on a wire as a drawing that holds one block.

1. Make the block:
   - `equipment_blocks` from one 3D model: a separate block for each side, named after the equipment. Model it facing -y with z up. `views` picks the sides: `top`, `front`, `side`, and `back`, `left`, `right`, `bottom`. **`side` is what is seen from its right, from +x**, with the front pointing left. `base` is a point of the model, and it is the insertion point of every block, so all sides line up on it. Names are `SPEAKER-TOP`, `SPEAKER-FRONT`, ...; `suffixes` gives others: `["_PV", "_FV"]`.
   - `drawing_block` from any drawing, with everything in it on the layers it has.
   - `dxf_block` from a library: wire the `blocks` of an `import_dxf` node, or any drawing with blocks on it, and name one in `block` (`*` stands for any letters). What it shows stays exactly as it was. `name`, `base` (`keep`, `center`, `bottom`, `lower_left`, or a point in `base_point`), `angle_deg`, `scale` (25.4 for a file in inches) and `layer` change how it is used.
2. Put it in place with `insert_blocks`: `points`, and per point `angles_deg`, `scales`, `mirror` and `values`. `layer` with `color` gives a library block a layer and colour of your own drawing. Without a `drawing` the blocks make one of their own.

```json
{ "id": "speaker", "op": "equipment_blocks", "inputs": { "name": "SPEAKER", "layer": "AV-SPEAKERS", "plot_scale": 50, "tags": ["ID", "MODEL"], "values": ["SP-?", "LS-12"], "hidden_tags": ["MODEL"] } },
{ "id": "speaker_at", "op": "point", "inputs": { "x": [1100, 7900], "y": 7000, "z": 2300 } },
{ "id": "on_plan", "op": "insert_blocks", "inputs": { "values": ["SP-01", "ID=SP-02; MODEL=LS-15"] } }
```

- The same 3D points place blocks on the plan and on the elevations. On a drawing made by `drawing_view`, `drawing_section` or `drawing_curves` with a `view` they land where that view sees them. For an elevation made of blocks alone set `view` (`front`, `right`, ...).
- `values` is a line per point: `ID=SP-01; MODEL=LS-15`, or just `SP-01` for the first attribute. One line serves all points.
- Attributes stand on the `tag_side` of the block, clear of its lines, and stay readable however a block is turned or mirrored. They lie on the layer with `-TAGS` after its name, so they can be frozen in a viewport.
- Their size on paper is fixed when the block is made: set `plot_scale` to the scale of the view or viewport they are for. For two scales make the blocks twice, under two names.
- Lines of `equipment_blocks` take the colour and weight of the layer they are put on (`layer` of either node).
- One block shows one side. There is no block with a dropdown for its views, as AutoCAD's dynamic blocks have.
- For a legend put blocks on the sheet itself, scaled: `insert_blocks` with `scales` 0.03, wired to `sheet` of `drawing_layout`.

#### Equipment lists and legends that count themselves (`equipment_list`, `drawing_on_sheets`)

`equipment_list` counts the blocks the sheets show. Change the layout and the list and the legends follow; no quantity is typed.

1. Put the devices on plans and elevations with `insert_blocks`, best with an `ID` for each (`values`: `ID=SP-01`), and make the sheets with `drawing_layout`. For a legend in the column of `title_block_side` set its `legend_height_mm`: it keeps that much room free.
2. Wire the last `drawing_layout` into `equipment_list.drawing`. Output its `table` for `--out equipment.csv`.
3. For a legend on every sheet, wire `sheet_symbols`, `sheet_descriptions` and `sheet_quantities` into **one** `drawing_legend` (they have a branch per sheet, so it makes a legend for each), with `legend_corner` and `legend_width_mm` of the template as `top_left` and `width_mm`, and `lines` on.
4. Wire that legend into `drawing_on_sheets.put`, `sheet_names` into `sheets`, the finished drawing into `drawing`, and the template's `legend_height_mm` into `room_height_mm`: a legend that has grown too high is refused instead of running over the next box. Export its `drawing`.

For one legend with the numbers of the whole set, wire `symbols`, `descriptions` and `quantities` instead, and leave `sheets` unwired.

How devices are counted:

- **One block in the model is one device**, however many viewports and sheets show it. A sheet shows a device when the middle of its block is inside one of its viewports and its layer is not frozen there, off or not plotted. `quantity` is what the whole set shows, so it can be less than the sum of the sheets' columns.
- **Views of one device**: `SPEAKER-TOP` and `SPEAKER-FRONT` are one kind of device, told by `equipment_blocks` (whatever its `suffixes`) or, for blocks from files, by `view_suffixes`. `-LEFT` and `-RIGHT` are not among those, as they are as often a handed pair: `SPEAKER-LEFT` is a view when the drawing also has `SPEAKER-TOP` or another side, which `notes` says, and a device of its own when not. For other names say it in `same_device`: `DISPLAY: TV55_PLAN, TV55_ELEV`.
- **With IDs**, blocks with the same ID are the same device, on whatever view. **Without IDs**, only the plan counts (or the first view there is), so elevations add nothing. A plan drawn a second time, as an enlarged detail, does count again: give those devices IDs.
- An ID that is left as the block has it (`SP-?`, or the same default on several) is none. The same ID twice on plans counts once and is noted, as it can be a slip.
- `kind_tags` (`MODEL`) give a line for each model. `descriptions` name and order the lines: `SPEAKER: Wall loudspeaker <MODEL>`.
- What is on the paper itself (legends, title blocks), symbols, and lines that are no blocks never count. External references count only with `in_references`; one put in several places is still one plan. An imported plan's doors and chairs are blocks too: name the devices in `blocks` (`AV-*`) or leave the others out with `skip_blocks`.
- Devices inside another block, such as a typical room, are found when `blocks` names them; otherwise the room is counted as one thing.

**Read `notes`.** It lists devices in the model that no sheet shows, views that show more than was counted, IDs given twice, variants of dynamic blocks (counted together), and references left out.

#### Plans and blocks from DXF files (`import_dxf`, `drawing_xref`)

**`import_dxf`** reads a DXF file (text or binary, release 12 to 2018) in mm: `drawing` (the model), `blocks` and `block_names` (wire `blocks` to `dxf_block`), `layers`, `base` (INSBASE), `report`. Give the file with `--file plan.file=plan.dxf` (up to 256 MB), the MCP `files` argument, or the Open file button.

- **DWG can't be read.** Save a DXF copy in the CAD program (`SAVEAS` or `DXFOUT`), or run LibreDWG's free `dwg2dxf plan.dwg` (it loses some hatches and dimensions).
- **Read `report` first.** It gives the unit, the size, frozen layers and what was left out. A file without a unit is taken as mm; if the size is wrong, set `unit` (`m`, `cm`, `inch`, `foot`).
- **More text than the plot from CAD shows?** Try `annotative: false`. AutoCAD shows annotative texts, dimensions and blocks only in views of the scales they were made for; Locust shows them all. `report` counts them.
- `layers` and `skip_layers` pick layers (`*FURNITURE*`), which also makes big files quicker.
- Thai stored in Thai SHX fonts (`thai*.shx`, as keys of a Thai keyboard) or as Western letters is read as Thai.
- Dimensions and tables come in as the lines and text they show, multileaders as notes with leaders. 3D solids, regions and pictures are left out and counted; paper sheets come with `dxf_sheet`. True colours take the nearest of the 255 indices, white stays white on paper, and a colour gradient is one colour between its two.
- Texts and attributes of the model and of blocks keep the file's style, font, bold words, width and column, also through `dxf_block`; attributes stand as the file has them, mirrored ones too.
- Dashes have the file's own pattern. On a sheet from `dxf_sheet` they are as long as in the CAD program (pattern x the line's own scale x the sheet's `LTSCALE`); on Locust's own sheets they are sized for the paper.
- Clipped blocks and references (`XCLIP`) come in clipped. An outline that bends inwards is only kept in the DXF: pictures show the whole block.

**`drawing_xref`** references a DWG that stays in its own file, as an architect's plan under a layout. The DXF holds only the path; CAD programs load the plan themselves.

```json
{ "id": "plan", "op": "import_dxf" },
{ "id": "ref", "op": "drawing_xref", "inputs": { "path": "../plans/level-1.dwg", "name": "PLAN", "color": 8, "points": [[0,0,0],[30000,0,0]] } }
```
Wires: `plan.drawing` to `ref.drawing` (only to show it and to know its layers), `plan.base` to `ref.base`. Lay it under your own work with `merge_lists` and `drawing_model` with `apart: false`. See `examples/drawing_referenced_plan.json`.

- `path` names the **DWG**, seen from the folder the DXF is saved in.
- Several `points` place one reference several times.
- Its layers are called `PLAN|WALLS` here. Freeze them in single viewports with `frozen_layers` of `drawing_layout`: `PLAN|A-SEATS`, `PLAN|*`; freezing the layer it lies on (`XREF-PLAN`) hides all of it.
- `clip` shows only a part of the file, as XCLIP does: two opposite corners of a rectangle, or the corners of an outline, in the file's own coordinates (`report` gives its extents). For another part at another point use a second `drawing_xref` with the same `path` and `name`.
- `color` and `lineweight_mm` set the reference back in one grey. In AutoCAD this goes by layer, so objects with a colour of their own in the plan keep it; `XREFOVERRIDE` set to 1 makes them follow.
- In mm or without a unit the plan lands at its own size. For a DWG in another unit, check its size in CAD after loading.

Attributes that share a tag (two lines of a room's name) are filled in turn: `values: "ROOM=Green; ROOM=room"`.

#### Symbols (`title_symbol`, `elevation_symbol`, `section_symbol`)

Blocks in paper millimetres, whose texts are attributes. They keep their size at every plot scale, on a view (points of the model) and on the paper of a sheet (millimetres from its corner).

- **`title_symbol`**: the title under a view: a circle with the view's number over the sheet's, a line as long as the title needs, the title over it and the scale under it. `scales` `1:50` reads `SCALE 1:50`; write `SCALE: 1:50` or `NTS` for other words. One title without `points` goes under the middle of `drawing`.
- **`elevation_symbol`**: a circle on a filled triangle that points the way an elevation looks (`angles_deg`: 0 right, 90 up), its number over the sheet's, always upright. `elevations_per_mark` `[2, 1]` makes one mark for the first two elevations and one for the third.
- **`section_symbol`**: the cutting line `from` one point `to` another with a mark at both ends. Give it the `direction` of the `drawing_section` it stands for.
- Long numbers get smaller letters so that they stay in the circle.

#### Notes of a shop drawing (`drawing_notes`)

With only `points`, `texts`, `offset_mm` and `text_height_mm` notes are as before. For lists of equipment round a plan:

```json
{ "id": "notes", "op": "drawing_notes", "inputs": {
    "points": [[920, 6800, 0], [8080, 6800, 0]],
    "texts": ["LEFT SPEAKER:\n\n(1X) LOUDSPEAKER SP-01\n(1X) WALL BRACKET", "RIGHT SPEAKER:\n\n(1X) LOUDSPEAKER SP-02"],
    "column": true, "side": "both", "elbow_angle_deg": 90,
    "text_height_mm": 2, "arrow_mm": 4, "leader_color": 1 } }
```

- `column` lines the texts up beside the drawing, each as level with its point as room allows, in the order in which no two leaders cross. `side`: `left`, `right`, or `both`. Add dimensions first; the column stands clear of them. `column_x` puts it at an x of your own. `text_at` places every text yourself instead.
- `elbow_angle_deg` 90: the leader runs level from the first line of the text, then straight down or up to the point. 45 or 60 for slanted ones, 0 for straight ones. `elbow_at` gives the bends yourself. An arrow gets a piece at least twice its length, so a leader that is almost level ends a little slanted. In a column with points right above each other, too close for the angle, all leaders run straight.
- `leader_meets`: `first_line`; `underline`, a line under the text; `between`, a line between the first line and the rest, both centred on it.
- `tips_per_note` `[3, 1]`: the first note is about the first three points. `bare_leaders` draws leaders for empty texts.
- Texts left of their points end below each other; `align` `left` makes them begin so. `width_mm` wraps long lines.
- `ends`: `arrow`, `dot` for a point on a surface, or `none`. `leader_color` 1 gives red leaders with the text in the colour of layer `NOTES`.
- Make notes for the scale they will be shown at, before the view goes into `drawing_model`.
- In DXF each note is an `MTEXT` with its leaders tied to it.

#### An office's own template (`dxf_sheet`, `drawing_layers`)

The whole way from a 3D model to a sheet on an office's template is in `examples/drawing_shop_drawing.json`.

**`dxf_sheet`** takes one paper sheet (a layout) out of a DXF file and puts it on a new sheet unchanged: border, title block, logos, notes and symbols keep their fonts, sizes, colours, line weights, places and blocks. Use it whenever the user has a template of their own; `title_block_side` only draws one in Locust's style.

```json
{ "id": "tpl", "op": "dxf_sheet", "inputs": { "sheet": "A-01" } },
{ "id": "page", "op": "drawing_layout", "inputs": { "name": "A-07", "scales": 50.0, "corners": [[10,15,0]], "widths_mm": 320.0, "heights_mm": 260.0 } }
```
Wires: `tpl.drawing` to `page.sheet`, `tpl.paper` to `page.paper`, the model to `page.drawing`. Leave `title_block` empty: the sheet brings its own. Give the file with `--file tpl.file=template.dxf`.

- **Read `report` first.** It lists the sheets, the blocks with their places on the paper, pictures to give, and what was left out.
- **The same viewports as in the file:** wire `corners`, `widths_mm`, `heights_mm`, `scales`, `look_at`, `turns_deg`, `frozen_layers` and `border_layers` to the ports of the same names. A `?` after a frozen layer's name lets a model without that layer pass.
- **Keep the template, drop that one sheet's content:** `clear` takes pairs of opposite corners in mm on the paper, and what lies wholly inside goes (pictures stay, as watermarks do). Of a block that only reaches into the part, such as a title block, the texts inside go and the lines stay: that empties a row of its revision table. `skip_blocks` (`Elevation*`) and `skip_layers` leave out by name.
- **Pictures** are named in the DXF by the path the file has for them. To see them in Locust too, wire `drawing_image` nodes with the picture files to `pictures`; they are found by file name.
- The new DXF keeps the file's plot style table, plotter, `LTSCALE` and the place of the sheet on the paper, so it plots with the same pens.
- **The template's layers win:** a layer of the same name in the model looks as the template has it.
- Not carried: dimensions as such (they come in as lines and text; for new ones wire `drawing` to `style_from` of the dimension nodes), true colours (nearest index), backgrounds of texts, and the transparency of lines and fills. Transparent pictures are faded instead.

**`drawing_layers`** puts a drawing on the office's layers. `like` is a drawing whose layers to follow, such as `drawing` of an `import_dxf` of any file from that office: layers of the same name take its colour, line type and line weight.

```json
{ "id": "ours", "op": "drawing_layers", "inputs": { "move": ["VISIBLE=AV-EQUIPMENT", "*-HATCH=AV-HATCH"], "keep_look": false } }
```

- `move` renames layers, `OLD=NEW` with `*` for any letters; two can go to one. With `like`, a new name it doesn't have is an error that lists its layers.
- `keep_look` leaves things their own colour, line type and weight where the new layer would change them, as red devices on a blue layer.
- `lineweight_mm` sets the weight of layers `like` doesn't have; `add_all` adds the layers of `like` that nothing lies on, so the file starts with the office's whole set.
- It works on blocks and sheets too, and what a viewport hides stays hidden. The layers of a referenced file stay the file's.
- `fill_from` of `drawing_curves` takes such a drawing as well: `fill` can then name one of its hatch patterns, with `fill_spacing` 0 to keep its size.

#### An office's own look: fonts, exact sizes and dimension styles (`drawing_font`, `style_from`)

- **Fonts.** `font` on `drawing_notes`, the dimension nodes, `title_symbol`, `elevation_symbol`, `section_symbol`, `drawing_table`, `drawing_legend` and `title_block_side` takes a font as Windows names it (`Arial`, `Arial Narrow Bold`) or an `.shx` file (`romans.shx`). `heading_font` is for headings and the words over boxes. `drawing_font` gives every text of a finished drawing that has no font of its own one, blocks and sheets included. DXF gets a text style per font, SVG its name; whoever opens the file needs the font. Text height is always the height of capitals, as in CAD.
- **Exact sizes.** A text height given is the one written, to any number of decimals. Where text would be made smaller to fit, `shrink_to_fit: false` (`drawing_table`, `drawing_legend`, `title_block_side`) stops that and names the text that doesn't fit.
  - `title_symbol`: `text_height_mm` for the title, `scale_height_mm`, `number_height_mm`, `sheet_height_mm`, `circle_mm`; 0 keeps a size in proportion. `elevation_symbol` and `section_symbol` have the last three. All three take `circle_lineweight_mm` for a circle thicker than the other lines.
  - `drawing_notes`: `letter_width` for narrow letters (0.85 is common) and `color` for the text, both apart from the leaders' `leader_color`.
  - `title_block_side`: `text_heights`, a list such as `["labels: 1.835", "project: 2.5", "number: 3.5"]`; a wrong name lists all of them.
  - `drawing_notes`: `arrow_mm`, `gap_mm` (between leader and text, 0 allowed), `dogleg_mm` (the level piece before the text; with `elbow_angle_deg` the least), `leader_color`, `leader_lineweight_mm` (0.05 is the thinnest usual one).
- **Dimension styles.** Read any DXF saved from the office's program with `import_dxf`; `dimension_styles` lists its styles. Wire its `drawing`, **straight from that node**, to `style_from` of `drawing_dimensions`, `drawing_radius_dimensions` or `drawing_angle_dimensions` and give the name in `style`. Text height and font, arrows or ticks, offsets, gaps, where the text stands, rounding, what stands before and after the size (`7200MM`), colours and line weights then come from the style, and the DXF has that style, its text style and its arrow block under their own names.
  - The style decides, so leave `ends`, `decimals`, `text_height_mm` and `font` alone.
  - `style_scale: "own"` keeps the style's overall scale as CAD does: at DIMSCALE 30, text of 2.5 is 75 mm high in the model, which is 2.5 mm on a 1:30 sheet and 1.25 mm on a 1:60 one. `"plot"` sizes it for the drawing's plot scale instead.
  - Styles with feet and inches, tolerances or alternate units are refused with what to change.
  - `drawing_notes` has no `style`: set its sizes with the ports above.

#### How pictures of drawings look

- **Text in pictures**: `locust render`, PDF files and the preview draw text in letters like those of the font it is set in: Arial and most others as Liberation Sans (the same widths), Arial Narrow as the same letters at 0.82 of the width, Thai as Noto Sans Thai Looped. Bold, width, height and place are right; the letter shapes of other fonts, such as Times New Roman or SHX fonts, are not. DXF and SVG files name the real font, and the program that opens them needs to have it. A sign that Locust's fonts lack shows as a box in pictures and PDF files only.
- **Line widths in pictures**: in a PNG of a sheet, lines are as wide as they are on paper. A 0.05 mm line on A3 is under half a pixel wide at 3640 pixels, so it looks light grey. To judge thin lines, render at 3640 x 2574 or more (about 220 dpi) and look at it at full size.
- **Colours**: a sheet with viewports is shown as a plotter with a colour plot style prints it: the pure colours of the index, 7 black, 255 white and covering what lies under it, and the picture is exactly the paper. Other drawings have slightly darker colours that read well on a screen. DXF files hold only the index.

### Climate & Energy Analysis

All pure Rust and deterministic; no EnergyPlus or Radiance is needed.

- **Weather**: weather travels between nodes as EPW text on a `text` wire. `weather_data` reads an EnergyPlus `.epw` file and outputs the site (`latitude_deg`, `longitude_deg`, `time_zone_h`, `elevation_m`, `name`) and 8760 hourly lists (non-leap year from 1 January 00:00-01:00; leap-year files drop 29 February; missing values are filled and counted in `missing_values`). Load the file with `--text NODE.PORT=FILE` on `locust validate`, `eval`, `render` or `optimize`, e.g. `locust eval site.json --text site.weather=bangkok.epw`; a wire into that input is set aside for the run, so a graph can keep a `weather_clear_sky` fallback wired in. Graphs that `optimize` writes keep the input's original value and wire, not the whole file. Declare `outputs` so a set-aside source node does not still run. Over MCP, pass `files: {"site.weather": "/path/site.epw"}`, or put the file's text in the input as a string. `weather_clear_sky` makes a synthetic year (cloudless Ineichen-Perez sky, temperatures from twelve `monthly_mean_c` with a `daily_range_c` swing) for quick studies; it overstates sunlight, so use a real EPW file for decisions.
- **Orientation**: +Y is north and +X east; `north_deg` turns north counter-clockwise. Azimuths are clockwise from north. Times are local standard time (no daylight saving).
- **Sun**: `sun_position` (item-wise over `month`, `day`, `hour`) gives `altitude_deg`, `azimuth_deg`, a unit `to_sun` vector and `is_up`. `sun_path` gives curves for a dome diagram: `day_arcs` on the 21st of each month, `hour_curves` (analemmas), `compass` and `north` (pipe them with `multipipe` to render).
- **Analysis periods**: `start_month/day/hour` to `end_month/day/hour`, hours 0-23 with hour 9 meaning 9:00-10:00. An end month before the start wraps past New Year (Dec-Feb); an end hour below the start hour wraps past midnight.
- **`solar_radiation`**: incident sunlight in kWh/m² per triangle of `meshes` over the period, from a cumulative sky (`sky_density` 1 = 145 Tregenza patches, 2 = 577 Reinhart patches) with exact hourly sun directions for the direct part and a uniform diffuse sky, plus unshaded ground reflection (`ground_reflectance`). Faces shade each other and are shaded by `context`. Outputs `radiation_kwh_m2` (one per triangle, in face order), a legend-coloured `mesh`, `face_centers`, `total_kwh`, `mean_kwh_m2` (area-weighted) and the `legend_min`/`legend_max` used. Mesh resolution is the analysis grid: subdivide or use `mesh_plane` with more cells for finer results. Good as an `optimize` objective (e.g. maximize roof PV sunlight or minimize facade gains).
- **`sun_hours`**: hours per triangle when the sun is up, in front of the face and unblocked, over the period (geometry only, no weather or clouds; `timestep` sun positions per hour). Also outputs `possible_hours` (sun above the horizon) and `mean_hours`.
- **Legends**: colours run dark blue → cyan → green → yellow → red. With `legend_max <= legend_min` (the default) the result's own range is used; set both to compare several runs on one scale.
- **Units**: geometry in model units; set `model_unit_m` (`0.001` for mm) so areas come out in m². `offset` lifts test points off their faces (0 = 0.1% of the analysed meshes' size).
- **`energy_balance`**: hourly heating and cooling loads of one thermal zone over the weather year (ISO 13790 simple hourly method, 5R1C network, after a warm-up year, ideal loads). The `zone` must be a closed mesh: faces turned up more than 45° are roof, down more than 45° ground floor (to the ground at the year's mean air temperature), the rest walls with `window_to_wall` glazing each. Window solar gains use the window U-value and `window_shgc`, with the direct sun shaded by the zone itself and `context`. `floors` multiplies the ground floor area into floor area; internal gains (W/m² of floor) and `air_changes_per_hour` are constant at all hours (no schedules yet), and `thermal_mass` is an ISO 13790 class (`very_light` to `very_heavy`). Outputs `heating_kwh`, `cooling_kwh`, `eui_kwh_m2` (both per m² floor), monthly lists, peaks in kW, `floor_area_m2`, `window_area_m2`, `solar_gains_kwh`, `heat_loss_w_k`, hourly `air_temp_c` and `operative_temp_c`. Loads are sensible heat delivered to the air, not fuel or electricity (divide by efficiency or COP), and it is an early-design comparison tool, not a compliance simulation. Branches of `zone` give one model each.

### Loops (`loop_start` / `loop_end`)

A loop repeats the nodes between a `loop_start` and its `loop_end` while the graph stays a DAG:

- **Pairing**: wire `loop_start.loop` to `loop_end.loop`. That wire only pairs the two; data goes through the slots.
- **State slots**: `data_0` … `data_3` (any type, whole trees). `loop_start.data_k` gives the slot's value as a pass begins (the literal or wired value on the first pass); `loop_end.data_k` is its value for the next pass. A `loop_end.data_k` with neither a wire nor a literal keeps the slot unchanged; a literal there sets the slot to that value after every pass. Write a literal point as `[[x,y,z]]`: a bare `[x,y,z]` is a list of three numbers.
- **Passes**: `loop_start.iterations` (a single whole number, default 10, at most 10000; `3.0` from a math node is fine) sets how many passes run; `loop_start.iteration` is the current pass, from 0. `loop_end.stop` ends the loop after a pass in which any of its items is true (its items must be booleans). `loop_end.iterations` reports how many passes ran. With 0 passes, nodes inside the loop never run and their outputs are empty.
- **Results**: `loop_end.data_k` holds each slot after the last pass. With `record: true` (one boolean), `loop_end.history_k` keeps every pass's value, pass `i` in branches `{i;...}`, with an empty `{i}` branch when the slot was empty (`flatten` it for a list, e.g. to `loft` the rings of each pass). Recording stops with an error past 5,000,000 items, where a curve counts its points and a mesh its vertices plus faces. When a graph declares no `outputs`, the `history_k` ports are left out of the default sink outputs; list them to get them.
- **Body rule**: every node that uses a `loop_start` output must feed its `loop_end` (`LOOP_BODY_LEAK` otherwise). To use a loop's result, read it from `loop_end`. A `loop_start` or body node listed in `outputs` shows its value from the last pass.
- **Nesting**: put a whole inner pair inside an outer loop's body; the inner loop restarts from its own `loop_start` values on every outer pass. All loops in one evaluation share a limit of 100000 passes.
- Errors inside a loop name the pass, e.g. `(pass 2 of loop 'grow_end')`.

### Node Groups (`groups`, `group:NAME`)

A group is a set of nodes used as one node, any number of times. Define it once under the graph's `groups`:

```json
{
  "groups": {
    "post": {
      "description": "A round post on each point.",
      "inputs": [
        { "name": "points", "to": ["ring.center"] },
        { "name": "radius", "to": ["ring.radius"], "description": "Radius of the post" }
      ],
      "outputs": [{ "name": "mesh", "from": "solid.mesh" }],
      "nodes": [
        { "id": "ring", "op": "polygon", "inputs": { "radius": 0.3, "sides": 24 } },
        { "id": "solid", "op": "extrude", "inputs": { "vector": [0.0, 0.0, 3.0] } }
      ],
      "wires": [{ "from": "ring.curve", "to": "solid.curve" }]
    }
  },
  "nodes": [
    { "id": "grid", "op": "grid_2d" },
    { "id": "thin", "op": "group:post" },
    { "id": "thick", "op": "group:post", "inputs": { "points": [20.0, 0.0, 0.0], "radius": 0.8 } }
  ],
  "wires": [{ "from": "grid.points", "to": "thin.points" }],
  "outputs": ["thin.mesh", "thick.mesh"]
}
```

- **Inputs**: `to` lists the inner inputs that one group input feeds (`["a.width", "b.width"]` for several). Its type comes from them. A literal on an inner input is the default: it is used by every node that leaves that input alone. An inner input cannot be both fed by a group input and wired.
- **Outputs**: `from` names one inner output. A group needs at least one output.
- **Same results as loose nodes**: a group node gets whole trees and runs its nodes once on them, so grouping changes no value. It does not run once per item.
- **Names**: letters, digits, `_` and `-` for groups. Node ids inside a group are its own, so they may repeat ids outside.
- **Nesting**: a group's nodes may use other groups of the same graph (all are defined at the top level under `groups`), but not itself. A `loop_start` / `loop_end` pair must be inside one group whole; a group node may sit in a loop's body.
- **Optimization**: a gene can write a group node's input (`"thick.radius"`) and an objective can read its output, but neither can reach a node inside; add a group input or output for that.
- **Errors**: problems in a definition name the node as `group:post/ring`; a run that fails inside a group node names it as `thick/ring`.
- **Saved groups**: `list_groups` gives the groups the user saved for any graph. Copy the `groups` it returns into yours. Use `save_group` only when the user wants to keep one.

### Scripting (`script`, `script_list`)

When no operator does what you need, write a few lines of [Rhai](https://rhai.rs) (a small Rust-like language) in a `script` node:

- **Ports**: `code` (text), data inputs `x`, `y`, `z` (any type, all optional), data outputs `a`, `b`, `c` (any type), and `out` (text) with every line the script printed.
- **`script`** runs once per matched `(x, y, z)` item (longest-list matching). **`script_list`** runs once per branch with `x`, `y`, `z` as arrays. An unwired input is `()`; an input that is wired (or given a literal) but holds no items makes every output empty without running the script.
- **Results**: assign `a`, `b`, `c`. If `a` is never assigned, the value of the last expression goes to `a`, so `"code": "x * 2"` is a whole script; `a = ()` leaves it empty. An array gives several items; in `script`, when any output gives an array and the node runs more than once, every output puts each run in its own child branch `{path;run}`, so `a` and `b` stay paired. `()` gives none; nested arrays and maps are errors.
- **Geometry in scripts**: `point(x, y, z)`, `vector(x, y, z)` with `.x/.y/.z`; `point ± vector`, `point - point`, `vector * number`, `dot`, `cross`, `length`, `unit`, `angle_deg`, `distance`, `to_vector`, `to_point`; `plane(origin, normal)` or `plane(origin, normal, x_axis)` with `.origin`, `.x_axis`, `.y_axis`, `.normal` and `point_at(x, y)`; curves from `polyline(points)`, `polyline(points, closed)`, `line(p, q)` with `length`, `points`, `point_at(t)` (t from 0 to 1 along the length), `closest_point(p)`, `is_closed`; meshes have `vertices`, `vertex_count`, `face_count`; B-Reps pass through. Rhai's own `sin`, `cos`, `sqrt`, `PI()`, `to_float()`, arrays (`push`, `len`, `filter`, `map`) and `for i in 0..n` loops all work.
- **Integers and floats**: `x / 2` on an int input is integer division; use `x.to_float()` or `2.0` for real division.
- **Errors and limits**: syntax errors and unknown variables fail before anything runs, with line and position. Each run has an operation budget (`max_operations`, default 1,000,000), and all runs of one node together are capped at 100,000,000 operations and at `time_limit_s` seconds of wall-clock time (default 30, at most 600), so an endless loop or a huge batch fails instead of hanging. Raise `time_limit_s` for heavy scripts; lower it to fail fast. Long text outputs are cut in evaluation summaries (16,000 bytes per output). Scripts cannot read files, use the network or the clock, call `eval` or import modules, and results must be finite.
- **Output types**: `a`, `b`, `c` are typed `any`, so they wire into any port; a wrong type (e.g. a number into `loft.curves`) fails at evaluation with the port named.

```json
{ "id": "sections", "op": "script_list", "inputs": { "x": [24, 30.0, 18.0], "code": "let curves = []; for r in 0..x[0] { /* ... */ } a = curves;" } }
```

### Optimization (`locust optimize`)

`locust optimize` changes numeric literal inputs (*genes*, like number sliders) to minimize or maximize one numeric output (the *objective*) while keeping other outputs within bounds (*constraints*). Put the setup in an `optimize` block of the graph or pass `--spec setup.json`. `eval`, `validate` and `render` do not run the block, but they parse it with the graph, so a malformed block or an unknown key in it (even a note) fails every command:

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
- **Objective / constraints** name any numeric output (number or int ports; a mesh, curve or point output is rejected up front). One with several numbers needs `reduce` (`sum`, `mean`, `min`, `max`) for the objective; a constraint without `reduce` applies to every number. Drive geometry from genes through math nodes (e.g. tube `D`, `t` → `area_mm2`, `inertia_mm4`) so derived inputs stay consistent; `truss_analysis.mass_kg` and `frame_analysis.mass_kg` are the usual weight objectives; for frames, `frame_section` turns sizes (diameter, wall, depth) straight into section properties.
- **Solver**: `evolutionary` (differential evolution, default) or `annealing`. Feasible candidates beat infeasible ones; infeasible ones compare by total constraint excess; a candidate whose evaluation fails (e.g. a mechanism) counts as infeasible. Runs are deterministic per `seed` (threads change speed, not results). The budget is `population × generations` evaluations unless `max_evaluations` is set; `max_stagnant` stops early (0 = never). `population` runs from 4 to 10000, and a run takes at most 10000 genes in total (each item of a `count` gene counts).
- **Output**: initial vs best objective, genes and constraints, a per-generation `history`, and with `--out best.json` the graph with the best genes written in (keeps the `optimize` block, so a rerun continues from there). `--seed`, `--method`, `--max-evaluations` override the block. The command exits with failure when no candidate meets every constraint.

#### Multi-objective trade-offs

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

Runs newline-delimited JSON-RPC 2.0 over stdio:

- `catalog`: `{ "category": "brep" }` (optional filter)
- `validate_graph`: `{ "graph": { ... } }`
- `render_graph`: `{ "graph": { ... }, "view": "quad" | "hero" | "iso" | "front" | "back" | "right" | "left" | "top", "width": 800, "height": 800, "wireframe": true, "out_path": "optional.png" }`
- `eval_graph`: `{ "graph": { ... }, "out_path": "out/part.step", "format": "step" | "glb" | "stl" | "obj" | "dxf" | "svg" | "pdf" | "ifc" | "csv", "step": "auto" | "exact" }`
- `validate_graph`, `eval_graph`, `render_graph` and `optimize_graph` also take `"files": { "NODE.PORT": "/abs/path/file" }`: each file is loaded into that input for the run, like `--file` (STEP, STL, OBJ for the import nodes; EPW text for `weather_data`).
- `optimize_graph`: `{ "graph": { ... }, "spec": { ... } (optional if the graph has `optimize`), "method": "evolutionary" | "annealing", "seed": 1, "max_evaluations": 2000, "out_path": "optional/best.json" }`; returns the report and `best_graph`. With several `objectives` it returns the Pareto front report and `balanced_graph` (`out_path` writes that one); add `"out_dir": "front/"` to write every front design or `"include_front_graphs": true` to return them as `front_graphs` (both refused for a single objective). With no feasible design it returns `least_violating_graph` instead and writes no front files
- `list_groups`: `{ "name": "column" }` (optional): the user's saved node groups with their inputs and outputs; with `name`, also the definition to copy into a graph's `groups`
- `save_group`: `{ "graph": { ... }, "name": "column", "replace": false }`: save a group of that graph for use in others

## 7. Starter Examples

See `examples/` for complete working graphs:
- `examples/cad_flange.json` — Exact NURBS B-Rep flange (`brep_union` + `brep_difference` → `.step`)
- `examples/cad_perforated_plate.json` — Exact NURBS B-Rep round plate with 8 windows and 4 bolt holes (`brep_extrude_holes` → `.step`, no booleans)
- `examples/space_frame_basket_cad.json` — Exact NURBS space-truss basket (`brep_pipe` → `.step`)
- `examples/space_frame_basket.json` — Organic MultiPipe space-truss basket with two-tone colors (`multipipe` + `color_by_curves` → `.glb` / `.png`)
- `examples/pipe_truss_tower.json` — Four-leg pipe truss: 16 struts from `line`, one `multipipe` radius per strut
- `examples/pipe_truss_tower_analysis.json` — The same tower with top bracing, checked by `truss_analysis` (forces, utilization-coloured mesh)
- `examples/form_found_vault.json` — Corner-supported vault form-found from a flat grid mesh (`mesh_plane` + `form_find`)
- `examples/form_found_shell.json` — Edge-supported shell form-found, then checked as a steel grid shell with `truss_analysis`
- `examples/planar_panel_vault.json` — Vault of flat quad panels (`mesh_planar_quads`, `planarity`)
- `examples/form_found_cushion.json` — Edge-clamped membrane bulged into an air cushion with `mesh_pressure`
- `examples/inflated_pillow.json` — Closed mesh inflated to a target volume (`mesh_volume_factor`, `volumes`)
- `examples/cloth_drape.json` — Cloth falling onto a ball it cannot pass through (`obstacles`)
- `examples/steel_frame_building.json` — Unbraced two-storey steel building frame (box columns, I-beams from `frame_section`) with floor line loads and wind, checked by `frame_analysis` (moments, bent shape, moment diagrams, utilization-coloured mesh)
- `examples/portal_frame_sizing.json` — Portal frame with in-plane pinned bases: `locust optimize` finds the lightest tube columns and box beam that keep utilization ≤ 1, deflection ≤ span/250 and walls no thinner than 1/40 of the section
- `examples/braced_frame_ifc.json` — Braced two-storey steel frame (box columns, I-beams, tube braces) checked by `frame_analysis` and written as columns, beams and braces on named storeys with `building_frame` (→ `.ifc`)
- `examples/small_building_ifc.json` — Two-storey building with a steel frame, slabs with a stair opening, mitred brick walls with doors and windows (`opening_kind`), and partitions, put together with `building_join` (→ `.ifc`)
- `examples/frame_load_combinations.json` — The steel building frame under dead, live, roof and wind load cases: seven strength and three service combinations in one `frame_analysis`, with the governing combination per member
- `examples/truss_tower_sizing.json` — The braced tower with tube diameter and wall thickness as genes: `locust optimize` finds the lightest tubes that keep utilization ≤ 1 and the top displacement ≤ 0.3 mm
- `examples/truss_tower_tradeoff.json` — The same tower with two objectives, mass and top displacement: `locust optimize` returns the weight-against-stiffness Pareto front of safe designs
- `examples/climate_courtyard_radiation.json` — Yearly sunlight and December sun hours on a Bangkok courtyard floor shaded by four blocks, with a sun path (`weather_clear_sky` → `weather_data` → `solar_radiation`, `sun_hours`, `sun_path`)
- `examples/climate_office_energy.json` — Heating and cooling loads of a three-storey office block shaded by a neighbour (`energy_balance`)
- `examples/rounded_tray.json` — A box hollowed into a 3 mm walled tray with the top open (`brep_shell`), outer corners filleted at 10 and inner at 7 (`brep_fillet` with `parallel:z & convex` / `concave`), then measured (`brep_measure`)
- `examples/chamfered_bracket.json` — Extruded angle bracket: inside corner filleted (`concave`), outer edges chamfered (`brep_chamfer`), with `brep_edges` showing the chamfered edges
- `examples/mould_cavity.json` — A part with every edge filleted, grown by a 0.5 mm clearance (`brep_offset`) and cut out of a mould block
- `examples/drawing_bearing_block.json` — A bearing block on one sheet: plan, hatched section through the bore, side view with hidden lines and isometric (`drawing_view` + `drawing_section` + `drawing_sheet` → `.dxf` / `.svg`)
- `examples/drawing_house.json` — A small house on A3: floor plan cut 1200 above the floor with grid lines, dimensions and room names, section with heights, front elevation, general notes and a title block; walls and slabs on layers of their own
- `examples/drawing_gusset_plate.json` — A bolted plate for the workshop: hole pitches, `4x Ø22`, `5x R10`, an aligned size and an angle as real CAD dimensions, notes on arrows and a title block (→ `.dxf` / `.svg`)
- `examples/drawing_layouts.json` — Two A3 sheets of a made-up hall from one model: a plan at 1:200, details at 1:60, 1:50 and 1:40, and a 1:1000 key plan with layers frozen (`drawing_model` + `drawing_layout` → `.dxf` with layout tabs)
- `examples/drawing_equipment_blocks.json` — A made-up loudspeaker and projector, modelled in 3D, as blocks for their sides, put on the plan and the front elevation of a small hall by the same points, with IDs, elevation and section marks, view titles, and equipment lists on right-angled leaders in columns left and right of the plan.
- `examples/drawing_sheet_template.json` — An A3 shop drawing of a made-up audio-visual contractor: a plan at 1:50 and as a 1:200 key plan, in a template with logo, notes, legends, revisions and a watermark (`title_block_side` + `drawing_legend` + `drawing_image` + `drawing_layout` → `.dxf` / `.svg`); run with `--file logo.file=examples/files/heron_reed_logo.png --file mark.file=examples/files/heron_reed_logo.png`
- `examples/drawing_equipment_list.json` — Two A3 sheets of a made-up training suite, each with a plan, an elevation and a key plan, whose legends and equipment list are counted from the drawing (`equipment_list` + `drawing_legend` + `drawing_on_sheets` → `.dxf` / `.pdf`, `.csv`)
- `examples/drawing_referenced_plan.json` — Loudspeakers over a made-up architect's plan that stays in its own DWG (`import_dxf` + `drawing_xref` + `equipment_blocks` + `drawing_layout` → `.dxf`); run with `--file plan.file=examples/files/hall_plan.dxf`
- `examples/drawing_shop_drawing.json` — From a 3D model to a shop drawing: a made-up hall with speakers as solids, cut and looked at, on the paper, layers and dimension style of an office's own DXF template (`drawing_section` + `equipment_blocks` + `dxf_sheet` + `drawing_layers` + `drawing_layout` → `.dxf` / `.svg`); run with `--file template.file=examples/files/heron_template.dxf --file office.file=examples/files/heron_template.dxf`
- `examples/drawing_office_style.json` — The front wall of a made-up lecture hall in an office's dimension style, with exact text heights and fonts (`import_dxf` → `drawing_dimensions` + `title_symbol` + `drawing_notes` + `title_block_side` → `.dxf` / `.svg`); run with `--file office.file=examples/files/heron_office.dxf`
- `examples/import_step_bracket.json` — An angle bracket read from `examples/files/angle_bracket.step` as an exact solid (`import_step`) with a cable hole cut through it; run with `--file part.file=examples/files/angle_bracket.step`
- `examples/import_stl_lattice.json` — The same bracket read from `examples/files/angle_bracket.stl` (`import_mesh`) and filled with an octet lattice inside a skin; run with `--file part.file=examples/files/angle_bracket.stl`
- `examples/import_ifc_speaker.json` — A wall speaker read from `examples/files/wall_speaker.ifc` (`import_ifc`), brought to the origin (`orient`) and drawn from the top, front and side; run with `--file part.file=examples/files/wall_speaker.ifc`
- `examples/grouped_pavilion.json` — Pavilion from two reusable groups: a slab, and a column that holds two slabs (`groups`, `group:NAME`)
- `examples/twisted_tower.json` — Parametric lofted undulating tower
- `examples/loop_shrinking_spiral.json` — Loop that twists and shrinks a ring until it is small enough, then lofts the recorded rings (`loop_start` / `loop_end` with `stop` and `record`)
- `examples/script_wave_canopy.json` — A `script_list` node writes wave-shaped section curves from a formula, then `loft` makes the canopy
- `examples/arched_pavilion.json` — Arch ribs from an `arc` and its `offset_curve`, turned around the centre by `polar_array`, with lamps placed by `orient`
- `examples/mirrored_bracket.json` — Half a bracket with a bolt circle and a bored boss, joined with its `mirror` image and placed on a slope by `orient` (→ `.step`)
- `examples/random_column_grove.json` — Columns of seeded random heights on a jittered grid, the 40 nearest a clearing kept with `sort_list` (by distance) and `sublist`
- `examples/twisted_ring_truss.json` — Ring truss between two polygons; `shift_list` pairs each point with the next round the ring for the ring edges and twisting diagonals
- `examples/attractor_grid.json` — DataTree `grid_2d` + `flatten` + `distance` + `remap` facade
- `examples/panelled_facade.json` — Curved facade through three plan curves in brick-bond panels, openings growing toward a point (`surface_grid` + `surface_panels`)
- `examples/hexagon_canopy.json` — Form-found canopy clad in flat hexagonal panels (`flat`, `warp`)
- `examples/shelter_for_workshop.json` — Steel shelter with a twisted plywood roof in triangles: parts list, panels nested on sheets, and keys that show where each part goes (`parts_list`, `cutting_sheets` → `.dxf`, `.csv`)
- `examples/tower_shading_parts.json` — Twisting tower with one of two shading frames bent into every cell (`place_in_cells` with `part_index`)
- `examples/boolean_bracket.json` — Mesh CSG union & difference bracket
- `examples/spline_vase.json` — Periodic cubic B-Spline loft + Loop subdivision
- `examples/lattice_bracket.json` — B-Rep block with a bolt hole filled with an octet lattice and closed with a skin (`unit_cell_lattice` + `lattice_mesh` → `.stl`)
- `examples/voronoi_lattice_ball.json` — Open Voronoi foam ball (`populate_solid` + `voronoi_lattice` + `lattice_mesh`)
- `examples/voronoi_lattice_ball_brep.json` — The same Voronoi struts merged into one exact NURBS solid (`brep_pipe` with `merge: true`, editable `.step`)
- `examples/gyroid_cylinder.json` — Cylinder filled with gyroid walls (`tpms_lattice`)
- `examples/lattice_column_analysis.json` — Octet lattice column checked with `truss_analysis`, supports and loads picked from `surface_nodes` by `script_list`
