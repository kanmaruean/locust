# locust

An AI-first, Grasshopper-inspired algorithmic design engine, CLI, and MCP server written in pure Rust.

> **AI Agents**: Read [docs/AI_GUIDE.md](docs/AI_GUIDE.md) (or [llms.txt](llms.txt) / [AGENTS.md](AGENTS.md)) for the full JSON graph spec, DataTree semantics, 55-operator reference, and MCP workflow.

## Why Rust + Declarative DAG for AI?

- **Bug resistance by construction**: Double-precision (`f64`) geometry, validated mesh indices, finite-coordinate checks, outward-normal verification, and static type/port/cycle validation before evaluation.
- **Grasshopper-style DataTrees**: Every wire carries a deterministic `DataTree<Value>` (`{0}`, `{0;1}`, …) with longest-list matching, `flatten`, `graft`, and `Item` / `List` / `Tree` port access modes.
- **Richer Geometry (Pure Rust, Zero C++ FFI)**:
  - Primitives, lofting, extrusions, transforms
  - Bezier (`bezier_curve`) and clamped/periodic B-Spline (`bspline_curve`) curves
  - Loop subdivision (`subdivide_mesh`) and non-shrinking Taubin smoothing (`smooth_mesh`)
  - Double-precision BSP-tree CSG booleans (`csg_union`, `csg_difference`, `csg_intersection`)
  - Exact NURBS **B-Rep CAD solids** (`brep_box`, `brep_cylinder`, `brep_sphere`, `brep_extrude`, `brep_revolve`, `brep_loft`, `brep_union`/`difference`/`intersection`) backed by `truck`
  - Export to **STEP (`.step`/`.stp`, ISO 10303-21)**, **OBJ**, binary **STL**, and binary **glTF 2.0 (`.glb`)**
- **Multimodal Visual Feedback**: Built-in headless software rasterizer (`render`) outputs shaded + wireframe PNG previews (single camera or 2×2 `quad` sheet: `ISO`, `FRONT`, `RIGHT`, `TOP`) with zero GPU or display-server dependencies.
- **Native MCP Server**: `locust mcp` exposes `catalog`, `validate_graph`, `eval_graph`, and `render_graph` (returning inline base64 PNG image blocks directly to multimodal AI agents).

## Workspace Layout

- `crates/algo-core`: Pure geometry (`Polyline`, `Mesh`, `BBox`, `MeshStats`), `DataTree<T>`, BSP-tree CSG, OBJ/STL/GLB exporters, and headless PNG renderer.
- `crates/algo-graph`: Declarative JSON DAG schema, static validator, 55 built-in operators, and deterministic topological evaluator.
- `crates/algo-cli`: Command-line interface (`locust`) and stdio MCP server.
- `examples/`: Starter parametric designs:
  - `cad_flange.json` — Exact NURBS B-Rep mechanical flange exportable to ISO 10303-21 `.step`
  - `space_frame_basket_cad.json` — Exact NURBS space-truss basket (`brep_pipe`, 261 NURBS solids) exportable to compact `.step`
  - `space_frame_basket.json` — Double-layer flared space-truss lattice basket with MultiPipe organic junctions & two-tone shading (exports `.glb`, `.stl`, `.obj`, or faceted `.step`)
  - `twisted_tower.json` — Lofted undulating twisted octagonal tower
  - `attractor_grid.json` — Point-attractor box facade
  - `boolean_bracket.json` — Mechanical block with mesh CSG union boss & cylindrical bore
  - `spline_vase.json` — Closed cubic B-Spline lofted vessel with Loop subdivision

## Quick Start

```bash
# Discover all 37 operators as JSON
cargo run -- catalog --json

# Validate a parametric graph
cargo run -- validate examples/boolean_bracket.json

# Evaluate, inspect diagnostics, and export to STEP, OBJ, STL, or GLB
cargo run -- eval examples/cad_flange.json --out out/cad_flange.step --json
cargo run -- eval examples/twisted_tower.json --out out/twisted_tower.glb --json
cargo run -- eval examples/boolean_bracket.json --out out/bracket.stl --json

# Render a 2x2 quad-view shaded+wireframe PNG preview
cargo run -- render examples/spline_vase.json --out out/spline_vase.png --view quad
```

## MCP Configuration

Build the release binary (`cargo build --release`) and register `target/release/locust` with argument `mcp` in any MCP client:

```json
{
  "mcpServers": {
    "locust": {
      "command": "/path/to/locust/target/release/locust",
      "args": ["mcp"]
    }
  }
}
```
