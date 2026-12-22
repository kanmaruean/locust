# AGENTS.md

Guidance for AI coding agents working on or using this repository.

## Project Summary

Pure-Rust, Grasshopper-inspired algorithmic 3D design engine, CLI, and MCP server (`algo-core`, `algo-graph`, `algo-cli`).
Generates parametric meshes and exact NURBS B-Rep CAD solids from declarative JSON DAGs, renders headless PNG previews for multimodal verification, and exports **STEP (`.step`/`.stp`)**, **GLB (`.glb`)**, **STL (`.stl`)**, and **OBJ (`.obj`)**.

- **For AI agents *designing 3D models* with this tool**: read [docs/AI_GUIDE.md](docs/AI_GUIDE.md) (or run `locust catalog --json`).
- **For AI agents *developing* this codebase**: follow the layout and conventions below.

## Workspace Layout

- `crates/algo-core`: Pure geometry & data structures (no CLI/graph concerns).
  - `tree.rs`: `DataTree<T>`, `DataPath`, `flatten`, `graft`, branch & longest-list matching.
  - `geometry.rs`: Double-precision (`f64`) `Polyline` (polygon, rectangle, Bezier, B-Spline, arc-length `length` / `divide` / `point_at` / `closest_point`) and `Mesh` (primitives, grid `plane`, boundary vertices, loft, extrude, Loop subdivision, Taubin smoothing, `MeshStats` watertightness diagnostics).
  - `csg.rs`: Double-precision BSP-tree mesh CSG booleans (`Union`, `Difference`, `Intersection`) with vertex welding & T-junction stitching.
  - `multipipe.rs`: Sparse smooth-min (`smin`) capsule SDF + Naive Surface Nets + Taubin smoothing (`multipipe`, per-curve radii via `multipipe_radii`), `space_truss_dish`, `color_mesh_by_curves`.
  - `brep.rs`: Exact NURBS B-Rep CAD solids via `truck` (`box`, `cylinder`, `sphere`, `extrude`, `extrude_curve_with_holes`, `revolve`, `loft`, `pipe_network`, `pipe_network_merged`, booleans, welded tessellation, `write_step`).
  - `thin_face.rs`: Meshing B-Rep faces narrower than the chord tolerance as strips, where truck would mesh the whole surface around them.
  - `brep_bool/`: Exact NURBS B-Rep booleans (`union`, `difference`, `intersection`, and `union_all` with relative-frame AABB clustering and hub-first or balanced binary-tree merging), single-solid pipe-network merging (`pipe.rs`, `pipe_network_merged`), analytic surface recognition and exact conic/line SSI (`analytic.rs`), coplanar plane-plane overlay (`coplanar.rs`), loop reconstruction, and face division.
  - `export.rs`: Wavefront OBJ, binary STL, binary glTF 2.0 (`.glb` with `COLOR_0`), and ISO 10303-21 AP214 `FACETED_BREP` STEP.
  - `finish/`: Finishing exact solids, built face by face (no booleans) from an indexed copy of the solid's topology with split coplanar faces and split straight edges joined (`model.rs`): fillets and chamfers on straight edges between flat faces with exact NURBS cylinders, conic end curves, mitres and ball/triangle corners (`blend.rs`); offsets and shells of solids with flat, cylindrical and spherical faces, faces recognized by fitting, corners placed by shortest Newton steps, edges rebuilt as exact lines and conics (`offset.rs`); area, volume and centre of mass by Gauss quadrature over each face's parameter mesh with exact trimming-curve slivers (`measure.rs`); edge and face numbering and selectors (`select.rs`); and a triangle-mesh self-crossing check for results (`intersect.rs`). Reference values in `finish/tests.rs` come from OpenCascade.
  - `import.rs`: Reading OBJ (objects/groups, polygons ear-clipped) and binary/ASCII STL (corners welded), format detection, and decoding import nodes' file text (plain or `data:;base64,`).
  - `step_import.rs`: Reading STEP files into exact `Brep`s: parse with `ruststep`, read shells with `truck-stepio`, rebuild curves and surfaces as the kernel's kinds (rational NURBS conics, revolved lines/arcs for cylinders, cones, spheres and tori, NURBS for extrusions), split full-turn seam faces into three 120° faces and wide faces in two (as truck builds revolutions), convert units to mm, place assembly instances (`ITEM_DEFINED_TRANSFORMATION`, `MAPPED_ITEM`), and fall back to a face-by-face mesh of the file's own surfaces (with a note) when a shell can't be rebuilt; faceted shells (`POLY_LOOP`) become meshes.
  - `random.rs`: Seeded SplitMix64 generator (`Rng`, one stream per operator via `Rng::seeded`), unbiased whole numbers, uniform ball and directions by rejection (no trig, so values are identical on every platform), Fisher-Yates shuffle, and `populate_mesh` (area-weighted points on a mesh). Used by the random nodes, `shuffle_list` and `populate_solid`.
  - `fea.rs`: Linear-elastic 3D truss analysis (direct stiffness, dense Cholesky): node merging, member splitting, supports, loads, self-weight, axial forces, Euler buckling utilization, reactions, mechanism diagnostics, utilization-coloured member mesh.
  - `frame.rs`: Linear-elastic 3D frame analysis (rigid-jointed Euler-Bernoulli beams, 6 DOF per node, direct stiffness): member axes from an up vector, bending releases condensed out of the member matrix, uniform line loads and self-weight with exact deflection between nodes, support and load points splitting members, automatic restraint of unloaded zero-stiffness node directions (6 x 6 node blocks, rotations scaled to lengths), profile (skyline) Cholesky on a reverse Cuthill-McKee order, internal forces along members, utilization, reactions with moments. Hand-calculation checks in `frame/tests.rs`.
  - `physics.rs`: Form-finding (`form_find`): particles merged from curves and mesh vertices, spring / cable / bending / joint-angle goals (coincident springs merged), flat-panel goals (outlines and mesh quads, best-fit planes), pressure and target-volume goals for meshes, particle collisions (spatial hash) and closed-mesh obstacles, uniform and point loads, per-axis anchors checked per connected part, projection solver with momentum, a calm-iterations convergence check and a work budget; also `mesh_boundary_points` (welded boundary points).
  - `collision.rs`: Closed-mesh obstacles for `form_find`: weld and orientation check, BVH, closest point on a triangle, inside test by angle-weighted pseudonormals, push-out to a clearance.
  - `climate.rs`: Climate analysis: EPW weather reading and writing, Ineichen-Perez clear-sky weather, NOAA sun position, Tregenza / Reinhart sky domes, cumulative sky (exact direct vectors plus isotropic diffuse), BVH shadow rays, incident radiation and direct sun hours per face, legend colours.
  - `energy.rs`: Single-zone hourly energy balance (ISO 13790 5R1C network, warm-up year, ideal heating and cooling), with wall/roof/floor classification and window solar gains shaded by context.
  - `lattice.rs`: Lattices in closed shapes: `Solid` (BVH inside test, segment crossings, signed distance), unit-cell and 3D Voronoi strut lattices trimmed to the shape, seeded point scattering, strut and TPMS (gyroid, Schwarz P/D, Neovius) solids cut to the shape with an optional skin, extracted watertight by marching tetrahedra.
  - `render.rs`: Pure-Rust Z-buffer software rasterizer (`quad`, `hero`, `iso`, `front`, `back`, `right`, `left`, `top`) outputting RGB PNGs.
- `crates/algo-graph`: Declarative JSON DAG (`schema.rs`), `NodeRegistry` & access combinators (`registry.rs`), 130 operators (`nodes.rs`, plus the `frame_analysis` and `frame_section` nodes in `frame.rs`, the list and tree nodes in `lists.rs` (sort, shift, sublist, cull, partition, cross-reference, unique, flip/simplify/trim tree), the seeded random nodes in `random.rs` (numbers, points, vectors, jitter, points on a mesh), the Rhai `script` / `script_list` nodes in `script.rs`, the climate and energy nodes in `climate.rs`, the lattice nodes in `lattice.rs`, the `import_mesh` / `import_step` nodes in `import.rs` and the finishing nodes `brep_edges`, `brep_faces`, `brep_fillet`, `brep_chamfer`, `brep_offset`, `brep_shell`, `brep_measure` in `finish.rs`), static validator & deterministic evaluator that runs only what the declared outputs need (`eval.rs`), `loop_start` / `loop_end` checks and pass runner (`loops.rs`), single-objective optimizer over literal inputs with differential evolution and simulated annealing (`optimize.rs`), and a multi-objective Pareto solver, NSGA-II selection with DE variation (`optimize/pareto.rs`).
- `crates/algo-cli`: `clap` CLI (`main.rs`, incl. `optimize`; `text_inputs.rs` loads `--text NODE.PORT=FILE` text files such as EPW weather, and `--file NODE.PORT=FILE` files of any kind such as STEP or STL parts (binary as a base64 `data:` URL), into inputs; the MCP tools' `files` argument and the preview's `POST /api/file` (the Open file button on import nodes) do the same), stdio JSON-RPC 2.0 MCP server (`mcp.rs`, incl. `optimize_graph`), and `preview/` (`locust preview`: std-only loopback HTTP server in `http.rs`, geometry to viewer layers in `scene.rs`, routes in `mod.rs`, terminals over `portable-pty` in `terminal.rs`, graphs pushed by MCP in `live.rs`, MCP's side of that link and the `~/.locust/previews/` session files in `link.rs`, and the embedded browser UI in `ui/` with a hand-written WebGL2 viewer, the node graph editor in `ui/graph.js` (node positions live in the optional `pos` of `NodeSpecDoc`) and a vendored xterm.js in `ui/vendor/`; no npm build, files are `include_str!`ed). Every `/api/` request needs the per-run token in the `X-Locust-Token` header.
- `examples/`: Reference parametric graphs covering lofts, attractors, CSG, splines, MultiPipe space frames and pipe trusses, truss and rigid frame analysis and sizing, NURBS STEP CAD, and finished solids (fillets, chamfers, shells, offsets).

## Development Rules & Commands

- Keep everything pure Rust (zero C++ FFI) and deterministic (`BTreeMap` ordering, finite-coordinate checks, validated mesh indices).
- Encode units in port names (`angle_deg`, `radians`) to prevent AI ambiguity.
- When adding an operator: implement `NodeOp` in `crates/algo-graph/src/nodes.rs` (or, for a family of operators with its own helpers such as the Rhai `script` nodes, in a module next to it like `script.rs`), register it in `default_registry()`, and add a unit test in `algo-core` or `algo-graph`.
- Verify before committing:

```bash
cargo clippy --all-targets -- -D warnings
cargo test
cargo build --release
```
