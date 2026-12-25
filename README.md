<img src="docs/logo.svg" alt="" width="96" align="right">

# locust

An AI-first, Grasshopper-inspired algorithmic 3D design engine, CLI, and MCP server written in pure Rust.

> **AI Agents**: Read [docs/AI_GUIDE.md](docs/AI_GUIDE.md) (or [llms.txt](llms.txt) / [AGENTS.md](AGENTS.md)) for the full JSON graph spec, DataTree semantics, 174-operator reference, and MCP workflow.

## Highlights

- **Bug resistance by construction**: Double-precision (`f64`) geometry, validated mesh indices, finite-coordinate checks, outward-normal verification, deterministic evaluation, and static type/port/cycle validation before evaluation.
- **DataTrees**: Every wire carries a deterministic `DataTree<Value>` (`{0}`, `{0;1}`, …) with longest-list matching, `flatten`, `graft`, and `Item` / `List` / `Tree` port access modes.
- **Lists, trees and random values**: count, reverse, sort (by value or by keys such as distances), shift, slice, split, cull (by index, pattern or every n-th), repeat, partition, cross-reference, de-duplicate (with a tolerance) and shuffle lists; flip, simplify and trim trees; and seeded random numbers, points in a box, vectors, jittered points and points on a mesh. The same seed gives the same result on every run and computer.
- **Math, logic and curve basics**: arithmetic (`math_sub`, `math_div`, `math_mod`, `math_pow`, …), comparisons and true/false logic (`greater_than`, `equals`, `logic_and`, `if_else`, `dispatch`), and curve queries (`divide_curve`, `point_on_curve`, `curve_closest_point`, `curve_length`).
- **Pure-Rust Geometry & CAD (Zero C++ FFI)**:
  - Primitives, lofting, extrusions, transforms
  - Bezier (`bezier_curve`) and clamped/periodic B-Spline (`bspline_curve`) curves
  - Loop subdivision (`subdivide_mesh`) and non-shrinking Taubin smoothing (`smooth_mesh`)
  - Organic MultiPipe space-frame thickening (`line`, `multipipe` with per-curve radii, `space_truss_dish`, `color_by_curves`)
  - Double-precision BSP-tree mesh CSG booleans (`csg_union`, `csg_difference`, `csg_intersection`)
  - Exact NURBS **B-Rep CAD solids** (`brep_box`, `brep_cylinder`, `brep_sphere`, `brep_extrude`, `brep_extrude_holes`, `brep_revolve`, `brep_loft`, `brep_pipe`, `brep_union`, `brep_union_all`, `brep_difference`, `brep_intersection`) backed by [`truck`](https://github.com/ricosjp/truck)
  - **Finishing solids**: round edges (`brep_fillet`) and bevel them (`brep_chamfer`) with exact cylinders, ball corners and mitres; grow or shrink a solid (`brep_offset`) and hollow it into walls with chosen faces left open (`brep_shell`); measure area, volume and centre of mass (`brep_measure`). `brep_edges` and `brep_faces` list and number a solid's edges and faces, and pick them by number, by rule (`at:+z`, `parallel:z`, `concave`, `normal:+z`) or by a nearby point, so the preview shows which ones an operation takes. Fillets and chamfers work on straight edges between flat faces (boxes, extrusions, plates with holes, shells); offsets and shells on solids made of flat, cylindrical and spherical faces, filleted ones included. What these cannot build exactly they refuse with an error naming the edge, face or corner, rather than build it wrong.
  - Export to **STEP (`.step`/`.stp`, ISO 10303-21)** (exact `ADVANCED_BREP` for B-Rep graphs, automatic `FACETED_BREP` fallback for meshes, which `--step exact` refuses; the same graph writes the same file every time, apart from the `FILE_NAME` timestamp, so STEP files diff cleanly in git), **GLB (`.glb` with `COLOR_0`)**, binary **STL**, and **OBJ**.
- **2D Drawings**: plans, elevations, isometrics and hatched sections of solids and meshes, with hidden lines removed exactly (`drawing_view`, `drawing_section`), grid and centre lines (`drawing_curves`), and sheets with titles and a plot scale (`drawing_sheet`), framed on A0 to A4 paper with a title block (`title_block`) and general notes. **Dimensions and notes** are added by nodes too: chains and overall sizes (`drawing_dimensions`), hole diameters and corner radii read from the drawing (`drawing_radius_dimensions`), angles (`drawing_angle_dimensions`), arrows with text and room names (`drawing_notes`). In DXF they are real dimensions and leaders that CAD programs measure and edit as their own. Drawings export to **DXF** (AutoCAD 2000 format, millimetres at real size) and **SVG** on clean layers (`CUT`, `HATCH`, `VISIBLE`, `HIDDEN`, with a prefix per part), with circles and arcs of B-Rep solids as true circles and arcs, and to **PDF** ready to print. `section_curves` and `contour_curves` give the same cuts as curves in space.
- **Drawing Sets**: one model on many sheets, as real layouts with viewports, each with its own scale and frozen layers (`drawing_model`, `drawing_layout`). Equipment becomes named CAD blocks with attributes, one for each side of its 3D model or picked from a DXF library (`equipment_blocks`, `dxf_block`, `insert_blocks`), with title, elevation and section marks (`title_symbol`, `elevation_symbol`, `section_symbol`) and lists of notes on bent leaders. Sheet templates have a title block down the side, legends, revision tables, logos and watermarks (`title_block_side`, `drawing_legend`, `drawing_table`, `drawing_image`).
- **Equipment Lists**: the devices on a drawing set count themselves. `equipment_list` counts the blocks each sheet shows, a device once however many plans, elevations and viewports it is on, writes the list as **CSV** with a column per sheet, and fills in the legend of every sheet (`drawing_on_sheets`). Move or add a device and list and legends follow.
- **Your Office's Template**: read a sheet out of a DXF file of your own and put new drawings on it, with border, title block, logos, fonts, line weights and dimension styles as they are there (`dxf_sheet`, `drawing_layers`, `style_from`). An architect's plan can stay in its own DWG and be referenced, whole or clipped (`import_dxf`, `drawing_xref`).
- **File Import**: bring in parts you already have. `import_step` reads STEP files (AP203/AP214/AP242) as exact B-Rep solids: planes, cylinders, cones, spheres, tori, B-spline and NURBS surfaces, extrusions and revolutions come in exact, units are converted to millimetres and assembly parts are placed where the file puts them, so an imported part can be cut, joined, latticed and exported to STEP again. `import_mesh` reads OBJ (objects and groups, polygons triangulated) and binary or ASCII STL. `import_ifc` reads the IFC files product makers and building programs export (IFC2x3, IFC4, IFC4x3): every object as a coloured mesh in mm with its name, type, materials, size and properties, ready for `orient` and `drawing_view`. `import_revit` reads Revit families (`.rfa`, Revit 2015 to 2027) without Revit, as coloured meshes with the type and its parameters. Pass a file with `--file NODE.file=part.step`, the MCP tools' `files` argument, or the Open file button in `locust preview`.
- **Loops**: a `loop_start` / `loop_end` pair repeats the nodes between them, carrying up to four data slots from pass to pass, with a pass count, an early `stop` condition, optional history of every pass, and nesting. The graph stays a validated DAG.
- **Everyday Geometry**: `mirror`, `orient` (from plane to plane) and `polar_array` for points, curves, meshes and exact solids alike; planes as their own wire type (`plane`, `plane_3pt`, or typed as `"XY"`); circular arcs by angle, three points or start direction (`arc`, `arc_3pt`, `arc_tangent`); `offset_curve` with sharp or round corners, trimmed where it would cross itself; and vector maths (`vector_between`, `vector_unit`, `vector_cross`, `vector_angle`, ...).
- **Reusable Groups**: save a set of nodes as one node and use it as often as you like. Select nodes in `locust preview` and press Ctrl+G; open a group to edit the nodes inside, and every use of it follows. Groups can hold loops and other groups, their inputs work as sliders and optimizer genes, and saved ones can be added to any graph. The definitions travel in the graph file, so a graph never depends on anything outside it.
- **Structural Analysis**: `truss_analysis` runs a linear-elastic direct-stiffness analysis of pin-jointed 3D trusses: supports, point loads and self-weight, per-member sections and materials, Euler buckling check, and outputs of axial forces, stresses, utilization, displacements, reactions, the deformed shape and a utilization-coloured mesh. `frame_analysis` does the same for frames with rigid joints: every member is a 3D beam (six degrees of freedom per node) carrying axial force, shear, torsion and bending about both axes, with fixed or pinned supports, hinges at member ends, point forces and moments, line loads along members and self-weight; it outputs moments, shears and torsion per member, displacements and rotations, reactions and their moments, the bent shape, moment diagrams and the utilization-coloured mesh. `frame_section` gives the area, bending and torsion properties of tubes, round bars, rectangles, box sections and I-beams to wire into it.
- **Load Combinations**: give a frame its dead, live, wind and other loads as named `load_case` nodes, write combinations as text (`1.2 dead + 1.6 live`), and one `frame_analysis` returns the worst result for each member and the name of the combination that caused it, with separate service combinations for deflection and the reactions of every combination. The factors are yours to take from your design code; Locust has none built in.
- **BIM Export**: `building_frame` turns the same centre lines and sections into columns, beams and braces on storeys, `building_walls` turns lines into walls with doors and windows, and `building_slabs` turns outlines into floors and roofs with stair openings; `--out building.ifc` writes them together as **IFC4**, the format BIM programs share. Walls join at corners and stop at the walls they meet, and openings stay openings that the BIM program cuts and can move, with real door and window objects in them that it can list and count (left, right or double doors, one to three panes, with frame and glass). Each member keeps its section as a real profile (not a mesh), its material, length, area, volume and weight, and an id that stays the same when the design changes, so a frame checked with `frame_analysis` or sized with `locust optimize` goes on to BIM as the same frame.
- **Form-Finding**: `form_find` relaxes curves and meshes with springs, cables, bending, joint angles, flat panels, pressure, target volumes, collisions, obstacles, anchors, loads and points pulled to a new place into funicular shells, hanging nets, bending-active forms, flat-panel glass vaults, air cushions and draped cloth; `mesh_plane` and `mesh_boundary_points` set up a starting grid and its anchors, and the relaxed `edges` wire straight into `truss_analysis`.
- **Climate & Energy Analysis**: read EPW weather files (`weather_data`) or make a clear-sky weather year for any site (`weather_clear_sky`); `sun_position` and `sun_path` diagrams; `solar_radiation` (yearly or seasonal kWh/m² on every face from a cumulative sky, with shadows from context) and `sun_hours` (direct sun hours per face) with legend-coloured meshes; and `energy_balance`, a quick hourly heating and cooling model of a zone (ISO 13790 5R1C) with window solar gains shaded by context. All pure Rust, no EnergyPlus needed; pass a weather file in with `--text NODE.PORT=site.epw`.
- **Scripting**: `script` and `script_list` run a sandboxed [Rhai](https://rhai.rs) script (pure Rust) with inputs `x`, `y`, `z` and outputs `a`, `b`, `c`, for logic no built-in operator covers: custom formulas, filters and generated points, curves and vectors. Printed lines come back on `out`; an operation budget stops runaway loops.
- **Optimization**: `locust optimize` tunes numeric inputs (genes, like sliders) to minimize or maximize any numeric output under bound constraints, with differential evolution or simulated annealing, deterministic per seed and evaluated on several threads. Pair it with `truss_analysis.mass_kg` or `frame_analysis.mass_kg` to find the lightest sections that stay within utilization and deflection limits.
- **Multi-objective Optimization**: give two or more `objectives` and `locust optimize` returns the Pareto front (NSGA-II selection with differential evolution), e.g. truss weight against stiffness, with the most balanced design marked and every front design written out as a graph or a CSV row.
- **Lattices**: fill any closed mesh or B-Rep solid with a strut lattice of unit cells (`unit_cell_lattice`: cubic, bcc, bccz, fcc, octet, diamond, kelvin) or of 3D Voronoi cells (`populate_solid` + `voronoi_lattice`), cut at the surface; thicken it into one watertight printable mesh with smooth joints and an optional outer skin (`lattice_mesh`), or fill the shape with gyroid and other minimal-surface walls (`tpms_lattice`). Strut lattices wire straight into `truss_analysis`, `brep_pipe` for STEP, and `locust optimize`.
- **Surface Panelling**: divide a surface into a grid of points with normals (`surface_grid`): an open mesh, faces of a B-Rep solid (on the exact surface), or the surface through a set of curves. Then cut it into panels (`surface_panels`: quads, triangles, diamonds, hexagons or brick bond, with joints, thickness, openings that can vary from panel to panel, a flatness check and a flat option for glass and sheet material), or place a part in every cell (`place_in_cells`), bent to follow the surface or kept rigid, with a different part per cell if you like.
- **Parts Lists & Cutting Sheets**: `parts_list` lists the members of a building frame as parts with marks, quantities, lengths and weights, and `cutting_sheets` lays panels flat at true size, labels them and packs them on sheets of material by their outlines. Export the sheets as DXF for the cutter and the tables as CSV for a spreadsheet; a key drawing shows where each labelled part goes. Panels that aren't flat are left out and named, never cut to a wrong shape.
- **Multimodal Visual Feedback**: Built-in headless software rasterizer (`render`) outputs shaded + crease-edge wireframe PNG previews (`quad`, `hero`, `iso`, `front`, `back`, `right`, `left`, `top`) with zero GPU or display-server dependencies.
- **Interactive Preview & Editing (`locust preview`)**: opens the graph in your browser on a local-only page: an orbit/pan/zoom 3D view of the outputs, a node graph editor to add, move, wire, rename, duplicate and delete nodes (with an add-node search, and node positions saved in the graph as `pos`), every input edited right on its node (sliders with optimizer gene ranges, checkboxes, point and list editors, and a JSON editor from the right-click menu), with a small Inputs card over the 3D view when the graph is hidden, live re-evaluation as you edit, any node's geometry shown on demand, points of a form-found shape pulled with the mouse while the shape follows, undo and redo, export to GLB/STEP/STL/OBJ, and Save to write the reviewed design back to the graph file. Nothing is written until you press Save. The page also has terminals (Ctrl+`) for AI command-line tools such as Claude Code or Codex CLI, and graphs an AI sends through `locust mcp` show up in the window as they arrive, as an unsaved edit you can undo. The page is served on 127.0.0.1 only and needs the access token in the printed address; `--no-terminal` leaves the terminals out.
- **Native MCP Server**: `locust mcp` exposes `catalog`, `validate_graph`, `eval_graph`, `render_graph` (returning inline base64 PNG image blocks directly to multimodal AI agents), `optimize_graph`, and `preview_get_graph` / `preview_show_graph` for working live in an open `locust preview` window. `validate_graph`, `eval_graph`, `render_graph` and `optimize_graph` take `files: {"NODE.PORT": "/path/to/file"}` to load files (STEP, STL, OBJ, EPW) into inputs.

## Coming from Grasshopper

If you know Grasshopper and its plugins, this table shows which Locust features do similar jobs. Locust is its own engine with its own JSON graph format, so it doesn't open Grasshopper files, and each feature covers the scope described under Highlights.

| Locust | Similar to |
| --- | --- |
| `DataTree` wires with `Item` / `List` / `Tree` access | Grasshopper data trees and access modes |
| Math, logic and curve basics | Grasshopper's built-in math, logic and curve components |
| `mirror`, `orient`, `polar_array`, `arc`, `offset_curve`, planes and vector maths | Grasshopper's built-in transform, curve, plane and vector components |
| List and tree tools (`sort_list`, `shift_list`, `cull_pattern`, `partition_list`, `cross_reference`, `flip_tree`, ...) | Grasshopper's built-in list and tree components |
| Seeded random tools (`random_numbers`, `random_points`, `jitter_points`, `populate_mesh`, `shuffle_list`) | Grasshopper's built-in random and populate components |
| `loop_start` / `loop_end` | Anemone loops |
| Node groups (`group:NAME`) and saved groups | Clusters and user objects |
| `truss_analysis` (pin-jointed trusses), `frame_analysis` (beams with rigid joints), `load_case`, `frame_section` | Karamba3D |
| `form_find` | Kangaroo |
| `surface_grid`, `surface_panels`, `place_in_cells` | Divide Surface, LunchBox panels and Surface Morph |
| `weather_data`, `sun_path`, `solar_radiation`, `sun_hours`, `energy_balance` | Ladybug and Honeybee |
| `drawing_view`, `drawing_section`, `section_curves`, `contour_curves` | Make2D, Section and Contour |
| `drawing_dimensions`, `drawing_radius_dimensions`, `drawing_angle_dimensions`, `drawing_notes` | Dimension components and Text Tag |
| `drawing_layout`, `equipment_blocks`, `insert_blocks`, `title_block_side` | Layouts, blocks and title blocks of the CAD program |
| `script`, `script_list` (Rhai) | GhPython and other script components |
| `locust optimize` (one objective) | Galapagos |
| `locust optimize` with `objectives` (Pareto front) | Wallacei, Octopus |

Grasshopper and Rhino are trademarks of Robert McNeel & Associates. The other product names above belong to their respective owners. Locust is an independent project and is not affiliated with, endorsed by or sponsored by McNeel or any of those owners; the names are used only to describe comparable features.

## Installation

Requires Rust (Edition 2024 / `rustc >= 1.85`):

```bash
# Install the `locust` CLI directly from GitHub
cargo install --git https://github.com/kanmaruean/locust algo-cli

# Or clone and build locally
git clone https://github.com/kanmaruean/locust.git
cd locust
cargo build --release
# Binary is at ./target/release/locust
```

### Desktop app

The app opens graphs in windows of their own instead of a browser tab: the same 3D view, node graph and terminal as `locust preview`, plus menus, file dialogs, recent graphs, and a question before unsaved edits are lost. Build it from a clone of the repository:

```bash
# macOS: Locust.app, to drag into Applications
crates/algo-app/macos/bundle.sh

# Windows: a .zip with Locust.exe, which runs from any folder
powershell -ExecutionPolicy Bypass -File crates\algo-app\windows\bundle.ps1

# Linux: a .tar.gz with an installer for your user (./install.sh, and ./install.sh --uninstall)
crates/algo-app/linux/bundle.sh

# Or just build it and open a graph
cargo run --release -p algo-app -- examples/twisted_tower.json
```

The packages land in `target/release/bundle`. They are not signed for others: on another Mac or PC the system warns about them or refuses to open them.

- **Windows** needs the Microsoft Edge WebView2 Runtime. Windows 11 has it; the app says where to get it if it is missing.
- **Linux** needs GTK 3 and WebKitGTK 4.1. To build on Debian or Ubuntu: `sudo apt install build-essential pkg-config libgtk-3-dev libwebkit2gtk-4.1-dev`. A package runs on systems with a C library at least as new as the one it was built on. If the window stays blank with an NVIDIA card, try starting it with `WEBKIT_DISABLE_DMABUF_RENDERER=1`.
- On Windows and Linux, starting the app again opens a second one, which can have the same graph open. Saving asks before it overwrites a file that changed in the meantime.

The app is a program of its own, `locust-app`. AI tools reach its windows through `locust mcp`, so install the `locust` CLI as well to work with them.

## Quick Start

```bash
# Discover all 194 operators as JSON
locust catalog --json

# Validate a parametric graph (supports '-' for stdin)
locust validate examples/cad_flange.json

# Evaluate, inspect diagnostics, and export to STEP, GLB, STL, or OBJ (DXF, SVG or PDF for drawings, IFC for buildings, CSV for parts lists)
locust eval examples/cad_flange.json --out out/cad_flange.step --json
locust eval examples/space_frame_basket_cad.json --out out/basket_nurbs.step --json
locust eval examples/voronoi_lattice_ball_brep.json --out out/lattice.step --step exact   # fail rather than write faceted STEP
locust eval examples/space_frame_basket.json --out out/basket.glb --json
locust eval examples/boolean_bracket.json --out out/bracket.stl --json

# Check a truss: member forces and utilization, plus a utilization-coloured preview
locust eval examples/pipe_truss_tower_analysis.json --json
locust render examples/pipe_truss_tower_analysis.json --out out/tower_utilization.png --view hero

# Size the tower's tubes for minimum weight (utilization <= 1, top deflection <= 0.3 mm)
locust optimize examples/truss_tower_sizing.json --out out/tower_sized.json
locust render out/tower_sized.json --out out/tower_sized.png --view hero

# Weight against stiffness: the Pareto front of safe tube sizes, as graphs and a CSV table
locust optimize examples/truss_tower_tradeoff.json --front-dir out/front --front-csv out/front.csv --out out/tower_balanced.json

# Yearly sunlight and December sun hours in a Bangkok courtyard (clear-sky weather), and a quick office energy model
locust render examples/climate_courtyard_radiation.json --out out/courtyard.png --view hero
locust eval examples/climate_office_energy.json
# With a real weather file (EPW) instead of the clear-sky year (the file replaces the wire into site.weather)
locust eval examples/climate_office_energy.json --text site.weather=bangkok.epw

# 2D drawings: a house's dimensioned plan, section and elevation on an A3 sheet with a title block, for CAD programs
locust eval examples/drawing_house.json --out out/house.dxf
locust render examples/drawing_bearing_block.json --out out/block_drawing.png --width 2400 --height 900

# A set of sheets with viewports at several scales; one sheet of it as a picture
locust eval examples/drawing_layouts.json --out out/set.dxf
locust render examples/drawing_layouts.json --sheet AV-01 --out out/av-01.png --width 2400 --height 1700

# Two sheets with legends counted from them, and the equipment list for a spreadsheet
locust eval examples/drawing_equipment_list.json --out out/equipment.pdf
locust eval examples/drawing_equipment_list.json --out out/equipment.csv

# A steel frame as real columns, beams and braces for BIM programs
locust eval examples/braced_frame_ifc.json --out out/frame.ifc
# A whole small building: frame, slabs, walls, doors and windows
locust eval examples/small_building_ifc.json --out out/building.ifc

# To the workshop: roof panels laid flat on plywood sheets, and the lists of members and panels
locust eval examples/shelter_for_workshop.json --out out/shelter.dxf
locust eval examples/shelter_for_workshop.json --out out/shelter.csv

# Node groups: save one from a graph, see what is saved, and copy one into another graph
locust group save column --from examples/grouped_pavilion.json
locust group list
locust group add column --to my_graph.json

# Bring in a part from another CAD program: cut a hole in a STEP bracket, or lattice an STL
locust eval examples/import_step_bracket.json --file part.file=examples/files/angle_bracket.step --out out/bracket.step
locust eval examples/import_stl_lattice.json --file part.file=examples/files/angle_bracket.stl --out out/bracket_lattice.stl
locust eval examples/import_ifc_speaker.json --file part.file=examples/files/wall_speaker.ifc --out out/speaker.dxf

# Look over and edit a graph in your browser (live 3D view, sliders, Save writes the file back)
locust preview examples/twisted_tower.json

# Render a 2x2 quad-view or perspective hero PNG preview
locust render examples/spline_vase.json --out out/spline_vase.png --view quad
locust render examples/space_frame_basket.json --out out/basket_hero.png --view hero --no-wireframe
```

## MCP Configuration

Register `locust` with argument `mcp` in any MCP-compatible client (Claude Desktop, Cursor, Claude Code, etc.):

```json
{
  "mcpServers": {
    "locust": {
      "command": "locust",
      "args": ["mcp"]
    }
  }
}
```

For Claude Code: `claude mcp add locust -- locust mcp`.

### Live preview while an AI works

Run `locust preview graph.json`, or open the graph in the [desktop app](#desktop-app), and start the AI tool in the window's terminal (or anywhere on the same machine). Its `locust mcp` server finds the open window by itself: every graph it evaluates or renders without error appears in the window as it arrives, and `preview_get_graph` lets it read what you have on screen, unsaved edits included. Nothing reaches the graph file until you press Save.

- Pass `show_in_preview: false` to `eval_graph` / `render_graph` for scratch graphs you don't want shown.
- `LOCUST_PREVIEW=off` or `locust mcp --no-preview` turns the link off.
- An open window writes its address and token to `~/.locust/previews/` (readable only by you) and removes it when it closes; terminals in the window also get `LOCUST_PREVIEW_URL` and `LOCUST_PREVIEW_TOKEN`.

### Groups in the preview

- **Make one**: select nodes (Shift-drag) and press Ctrl+G, then type a name. What fed the nodes becomes the group's inputs, and what was used elsewhere its outputs, so the model stays the same.
- **Edit it**: press Open on the node, double-click it or press Enter. The path at the top left leads back out, as does Esc. The card at the top right names the group and its ports; right-click an input or output on a node inside to add one. A value typed on an inner input that is also a group input is that input's default.
- **Reuse it**: add it again from the node list, or duplicate its node. *Make this one a separate group* gives one node its own copy to change. *Save the group for other graphs* writes it to `~/.locust/groups` (or the folder in `LOCUST_GROUPS_DIR`, e.g. a shared one), and the node list then offers it in every graph. Graphs keep their own copy, so they do not change when a saved group does.
- **Take it apart**: Ctrl+Shift+G puts the nodes back.

## Workspace Layout

- `crates/algo-core`: Pure geometry (`Polyline`, `Mesh`, `Brep`, `BBox`, `MeshStats`), `DataTree<T>`, BSP-tree CSG, MultiPipe SDF Surface Nets, OBJ/STL/GLB/STEP exporters, 2D drawings (sheets with viewports, blocks, title blocks) with DXF/SVG/PDF writers, buildings (frames, walls, slabs) with an IFC writer, parts lists and nested cutting sheets, OBJ/STL/STEP/IFC/Revit family/DXF readers, and headless PNG renderer.
- `crates/algo-graph`: Declarative JSON DAG schema, static validator, 194 built-in operators, deterministic topological evaluator with `loop_start` / `loop_end` loops (`loops.rs`), node groups (`groups.rs`), Rhai scripting nodes (`script.rs`), surface panelling (`panel.rs`), parts lists and cutting sheets (`fabrication.rs`), and the optimizer (`optimize.rs`, with the Pareto solver in `optimize/pareto.rs`).
- `crates/algo-cli`: Command-line interface (`locust`) and stdio MCP server, and the preview server as a library.
- `crates/algo-app`: Desktop app (`locust-app`) around the preview, with its icon and the packaging for each system.
- `docs/AI_GUIDE.md`: Complete parametric design manual for AI agents.
- `examples/`:
  - `cad_flange.json` — Exact NURBS B-Rep mechanical flange (→ `.step`)
  - `cad_perforated_plate.json` — Exact NURBS B-Rep round plate with windows and bolt holes from `brep_extrude_holes`, no booleans (→ `.step`)
  - `space_frame_basket_cad.json` — Exact NURBS space-truss basket (`brep_pipe`, 261 solids → `.step`)
  - `space_frame_basket.json` — Organic MultiPipe space-truss basket with two-tone shading (→ `.glb` / `.png` / faceted `.step`)
  - `pipe_truss_tower.json` — Four-leg pipe truss from `line` struts, legs thicker than braces (per-curve `multipipe` radius)
  - `pipe_truss_tower_analysis.json` — The same tower with top bracing, checked by `truss_analysis` (axial forces, utilization-coloured mesh)
  - `form_found_vault.json` — Corner-supported vault form-found from a flat grid mesh (`form_find`)
  - `form_found_shell.json` — Edge-supported shell form-found, then checked with `truss_analysis`
  - `planar_panel_vault.json` — Vault of flat quad panels (`mesh_planar_quads`)
  - `form_found_cushion.json` — Membrane bulged into an air cushion (`mesh_pressure`)
  - `inflated_pillow.json` — Closed mesh inflated to a target volume (`mesh_volume_factor`)
  - `cloth_drape.json` — Cloth draped over a ball (`obstacles`)
  - `drawing_bearing_block.json` — Plan, section, side view and isometric of a bearing block on one sheet (→ `.dxf` / `.svg`)
  - `drawing_house.json` — Dimensioned floor plan with grid lines and room names, section and elevation of a small house on A3 with a title block, walls and slabs on their own layers (→ `.dxf`)
  - `drawing_gusset_plate.json` — Workshop drawing of a bolted plate: hole pitches, diameters, radii and an angle, with notes and a title block (→ `.dxf` / `.svg`)
  - `drawing_layouts.json` — Two A3 sheets of one model, with viewports at 1:200 to 1:40 and a 1:1000 key plan (→ `.dxf` with layout tabs, `.pdf` with a page for each)
  - `drawing_equipment_blocks.json` — A loudspeaker and a projector modelled in 3D as CAD blocks on a plan and an elevation, with symbols and notes in columns (→ `.dxf`)
  - `drawing_equipment_list.json` — Two A3 sheets whose legends and equipment list are counted from the drawing (→ `.dxf` / `.pdf`, and `.csv` for the list)
  - `drawing_sheet_template.json` — An A3 shop drawing with a side title block, logo, watermark, legends and revisions (→ `.dxf` / `.svg` / `.pdf`; needs `--file`, see its description)
  - `drawing_referenced_plan.json` — Loudspeakers over an architect's plan that stays in its own DWG (→ `.dxf`)
  - `drawing_shop_drawing.json` — From a 3D model to a shop drawing on an office's own DXF template (→ `.dxf` / `.svg`; needs `--file`, see its description)
  - `drawing_office_style.json` — A front wall in an office's own dimension style, text heights and fonts (→ `.dxf` / `.svg`)
  - `script_wave_canopy.json` — Section curves written by a Rhai `script_list` node, lofted into a wave canopy
  - `arched_pavilion.json` — Arch ribs from an arc and its offset, turned around the centre by `polar_array`, with lamps placed by `orient`
  - `mirrored_bracket.json` — Half a bracket joined with its mirror image and placed on a slope (→ `.step`)
  - `grouped_pavilion.json` — Pavilion from two reusable groups, a slab and a column that holds two slabs
  - `random_column_grove.json` — Seeded random column heights on a jittered grid, the nearest 40 to a clearing kept by sorting on distance
  - `twisted_ring_truss.json` — Ring truss whose ring edges and diagonals come from `shift_list`
  - `steel_frame_building.json` — Unbraced two-storey steel building frame with rigid joints, box columns and I-beams, floor line loads and wind, checked by `frame_analysis` (moments, bent shape, utilization-coloured mesh)
  - `portal_frame_sizing.json` — Portal frame with pinned bases sized for minimum weight with `locust optimize` (`frame_section` tube and box sizes as genes, utilization, span/250 deflection and wall slenderness limits)
  - `braced_frame_ifc.json` — Braced two-storey steel frame checked by `frame_analysis` and written as columns, beams and braces with `building_frame` (→ `.ifc`)
  - `small_building_ifc.json` — Two-storey building with a steel frame, slabs with a stair opening, mitred brick walls with doors and windows (`opening_kind`), and partitions, put together with `building_join` (→ `.ifc`)
  - `frame_load_combinations.json` — The steel building frame under dead, live, roof and wind load cases, combined with factors in one `frame_analysis` (worst result and governing combination per member)
  - `truss_tower_sizing.json` — The braced tower sized for minimum weight with `locust optimize` (tube diameter and wall as genes)
  - `truss_tower_tradeoff.json` — The same tower with mass and top displacement as two objectives: the Pareto front of safe designs
  - `climate_courtyard_radiation.json` — Yearly sunlight and December sun hours on a Bangkok courtyard floor, shaded by four blocks, with a sun path (`solar_radiation`, `sun_hours`, `sun_path`)
  - `climate_office_energy.json` — Quick heating and cooling loads of a three-storey Bangkok office block shaded by a neighbour (`energy_balance`)
  - `twisted_tower.json` — Lofted undulating twisted octagonal tower
  - `attractor_grid.json` — Point-attractor DataTree facade
  - `panelled_facade.json` — Curved facade through three plan curves in brick-bond panels, their openings growing toward a point (`surface_grid` + `surface_panels`)
  - `hexagon_canopy.json` — Form-found canopy clad in flat hexagonal glass panels with joints (`flat`, `warp`)
  - `shelter_for_workshop.json` — Steel shelter with a twisted plywood roof in triangles: a parts list of its members and the panels nested on sheets, with keys (`parts_list` + `cutting_sheets` → `.dxf`, `.csv`)
  - `tower_shading_parts.json` — Twisting tower with one of two shading frames bent into every facade cell (`place_in_cells`)
  - `boolean_bracket.json` — Mesh CSG union boss & cylindrical bore
  - `spline_vase.json` — Closed cubic B-Spline lofted vessel with Loop subdivision
  - `lattice_bracket.json` — B-Rep block with a bolt hole, filled with an octet lattice and closed with a skin (→ `.stl`)
  - `voronoi_lattice_ball.json` — Open Voronoi foam ball from seeded points
  - `voronoi_lattice_ball_brep.json` — The same Voronoi struts merged into one exact NURBS solid (`brep_pipe` with `merge: true`, editable `.step`)
  - `gyroid_cylinder.json` — Cylinder filled with gyroid walls
  - `lattice_column_analysis.json` — Octet lattice column checked with `truss_analysis`
  - `import_step_bracket.json` — An angle bracket read from a STEP file (`examples/files/angle_bracket.step`) as an exact solid, with a cable hole cut through it (→ `.step`)
  - `import_stl_lattice.json` — The same bracket read from an STL file (`examples/files/angle_bracket.stl`) and filled with an octet lattice inside a skin (→ `.stl`)
  - `import_ifc_speaker.json` — A wall speaker read from an IFC file (`examples/files/wall_speaker.ifc`) and drawn from the top, front and side (→ `.dxf`)
  - `rounded_tray.json` — A box hollowed into 3 mm walls with the top open, outer and inner corners rounded so the wall keeps its thickness, then measured (`brep_shell`, `brep_fillet`, `brep_measure` → `.step`)
  - `chamfered_bracket.json` — An extruded angle bracket with its inside corner filleted and its outer edges chamfered (`brep_fillet`, `brep_chamfer`, `brep_edges` → `.step`)
  - `mould_cavity.json` — A part with every edge rounded, grown by a 0.5 mm clearance and cut out of a mould block (`brep_fillet`, `brep_offset`, `brep_difference` → `.step`)

## Contributing

Contributions and new operators are welcome! See [AGENTS.md](AGENTS.md) for architecture notes and verification commands:

```bash
cargo clippy --all-targets -- -D warnings
cargo test
```

## License

[MIT](LICENSE)

The preview's terminal uses [xterm.js](https://github.com/xtermjs/xterm.js) and its fit addon (MIT), vendored in `crates/algo-cli/src/preview/ui/vendor/` with their licenses.

The letters of drawings in pictures and the preview are those of Liberation Sans, and Noto Sans Thai Looped for Thai. The fonts are in `crates/algo-core/fonts/`, unchanged, with their licenses (SIL Open Font License 1.1).
