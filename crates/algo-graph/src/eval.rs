use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::time::{Duration, Instant};

use algo_core::drawing::{Arrange, Drawing, Layer, Linetype, Shape, join_sheets, layer_name, sheet};
use algo_core::{Brep, BrepStats, Building, DataTree, MemberKind, Mesh, MeshStats, Value};
use serde::Serialize;

use crate::error::{GraphError, Result, ValidationIssue, ValidationReport};
use crate::groups::{self, GroupPlan, GroupScope};
use crate::loops::{self, LOOP_END_OP, LoopPlan};
use crate::registry::{NodeMeta, NodeRegistry, json_to_tree};
use crate::schema::{Endpoint, GraphDoc, GraphView, NodeSpecDoc};

/// Result of evaluating a validated graph.
#[derive(Debug, Clone)]
pub struct EvalOutput {
    /// The graph's own name, if it has one.
    pub graph_name: Option<String>,
    /// All evaluated node output trees indexed by `(node_id, port_name)`.
    pub values: BTreeMap<(String, String), DataTree<Value>>,
    /// Requested output endpoints in the order declared in `GraphDoc::outputs`.
    pub outputs: Vec<(String, DataTree<Value>)>,
    /// Execution order (topologically sorted IDs of the nodes that ran).
    pub eval_order: Vec<String>,
    /// Nodes that did not run because no declared output depends on them, in topological
    /// order. Empty when `GraphDoc::outputs` is omitted (then every node runs).
    pub skipped_nodes: Vec<String>,
}

/// Structured, AI-readable inspection report for an evaluated graph.
#[derive(Debug, Clone, Serialize)]
pub struct InspectionReport {
    pub graph_name: Option<String>,
    pub node_count: usize,
    pub wire_count: usize,
    pub eval_order: Vec<String>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub skipped_nodes: Vec<String>,
    pub outputs: Vec<OutputSummary>,
}

#[derive(Debug, Clone, Serialize)]
pub struct OutputSummary {
    pub endpoint: String,
    pub branches: usize,
    pub items: usize,
    pub value_types: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub combined_mesh_stats: Option<MeshStats>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub brep_stats: Option<BrepStats>,
    /// Size, scale and layers of the output's drawings.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub drawing_stats: Option<Vec<DrawingStats>>,
    /// Members, walls, slabs and storeys of the output's buildings, taken together.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub building_stats: Option<BuildingStats>,
    /// `[min, max]` over the output's numbers, when it has any (e.g. member forces).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub number_range: Option<[f64; 2]>,
    /// The output's items in tree order, when all are numbers, ints, bools, points, vectors or text
    /// and there are at most [`MAX_INLINE_VALUES`] of them. Points and vectors are `[x, y, z]`.
    /// Text shares a budget of [`MAX_INLINE_TEXT_BYTES`]: longer strings are cut, with a note
    /// giving their full length.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub values: Option<Vec<serde_json::Value>>,
}

/// What one drawing holds.
#[derive(Debug, Clone, Serialize)]
pub struct DrawingStats {
    /// Lower left and upper right corners.
    pub corners: Option<[[f64; 2]; 2]>,
    /// Real millimetres per millimetre on paper (50 for 1:50).
    pub plot_scale: f64,
    /// Entities by layer name.
    pub layers: BTreeMap<String, usize>,
    /// How often each block is put on the drawing itself.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub blocks: BTreeMap<String, usize>,
    /// Its sheets, with the scale of each viewport.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub sheets: Vec<SheetStats>,
}

/// One sheet of a drawing.
#[derive(Debug, Clone, Serialize)]
pub struct SheetStats {
    pub name: String,
    pub paper: String,
    pub viewport_scales: Vec<f64>,
}

impl DrawingStats {
    fn of(d: &Drawing) -> Self {
        let mut layers = BTreeMap::new();
        let mut blocks = BTreeMap::new();
        for e in &d.entities {
            *layers.entry(d.layers[e.layer].name.clone()).or_insert(0) += 1;
            if let Shape::Insert(i) = &e.shape {
                *blocks.entry(i.block.name.clone()).or_insert(0) += 1;
            }
        }
        let sheets = d.layouts.iter().map(|l| SheetStats {
            name: l.name.clone(),
            paper: l.paper.name.clone(),
            viewport_scales: l.viewports.iter().map(|v| v.scale).collect(),
        });
        Self {
            corners: d.bounds().map(|(lo, hi)| [lo.to_array(), hi.to_array()]),
            plot_scale: d.resolved_scale(),
            layers,
            blocks,
            sheets: sheets.collect(),
        }
    }
}

/// What the buildings of one output hold.
#[derive(Debug, Clone, Serialize)]
pub struct BuildingStats {
    /// Members by kind: `column`, `beam`, `brace`.
    pub members: BTreeMap<&'static str, usize>,
    /// Each section with its number of members, by the name an IFC file gives it.
    pub sections: BTreeMap<String, usize>,
    pub walls: usize,
    pub slabs: usize,
    /// Holes in the walls and slabs, those with a door or window in them included.
    pub openings: usize,
    pub doors: usize,
    pub windows: usize,
    pub storeys: Vec<StoreyStats>,
    /// Doors and windows left out. Missing when the parts don't go together (an opening in a
    /// corner two nodes' walls make).
    pub mass_kg: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct StoreyStats {
    pub name: String,
    pub elevation_m: f64,
    pub members: usize,
    pub walls: usize,
    pub slabs: usize,
}

impl BuildingStats {
    fn of(b: &Building) -> Self {
        let mut members: BTreeMap<_, _> = MemberKind::ALL.iter().map(|k| (k.as_str(), 0)).collect();
        let mut sections = BTreeMap::new();
        for m in &b.members {
            *members.entry(m.kind.as_str()).or_insert(0) += 1;
            *sections.entry(m.shape.designation()).or_insert(0) += 1;
        }
        let levels = b.levels();
        let on = b.on_storey(&levels);
        let count = |parts: &[usize], i: usize| parts.iter().filter(|&&p| p == i).count();
        let storeys = levels
            .into_iter()
            .enumerate()
            .map(|(i, l)| StoreyStats {
                name: l.name,
                elevation_m: l.elevation * b.unit_m,
                members: count(&on.members, i),
                walls: count(&on.walls, i),
                slabs: count(&on.slabs, i),
            })
            .collect();
        let parts = b.members.len() + b.walls.len() + b.slabs.len();
        let fillings = b.walls.iter().flat_map(|w| &w.openings).filter_map(|o| o.filling);
        let (doors, windows): (Vec<_>, Vec<_>) = fillings.partition(|f| f.is_door());
        Self {
            members,
            sections,
            walls: b.walls.len(),
            slabs: b.slabs.len(),
            openings: b.part_count() - parts,
            doors: doors.len(),
            windows: windows.len(),
            storeys,
            mass_kg: b.mass_kg().ok(),
        }
    }
}

impl OutputSummary {
    /// Summarize one output's tree. With `geometry` false the mesh and solid statistics are left
    /// out, which skips tessellating solids and checking meshes (a quick summary).
    pub fn of(endpoint: &str, tree: &DataTree<Value>, geometry: bool) -> OutputSummary {
        let mut types = BTreeSet::new();
        let mut meshes = Vec::new();
        let mut brep_agg: Option<BrepStats> = None;
        let mut drawings = Vec::new();
        let mut buildings = Vec::new();
        for v in tree.iter_items() {
            types.insert(v.value_type().to_string());
            match v {
                Value::Drawing(d) => drawings.push(DrawingStats::of(d)),
                Value::Building(b) => buildings.push(b.clone()),
                Value::Mesh(m) if geometry => meshes.push(m.clone()),
                Value::Brep(b) if geometry => {
                    let s = b.stats();
                    let entry = brep_agg.get_or_insert(BrepStats {
                        shell_count: 0,
                        face_count: 0,
                        edge_count: 0,
                        vertex_count: 0,
                    });
                    entry.shell_count += s.shell_count;
                    entry.face_count += s.face_count;
                    entry.edge_count += s.edge_count;
                    entry.vertex_count += s.vertex_count;
                    if let Ok(m) = b.to_mesh(DEFAULT_BREP_TESSELLATION_TOL) {
                        meshes.push(m);
                    }
                }
                _ => {}
            }
        }
        let combined_mesh_stats = if meshes.is_empty() {
            None
        } else {
            let refs: Vec<&Mesh> = meshes.iter().collect();
            Mesh::merge(&refs).ok().map(|m| m.stats())
        };
        let number_range = tree
            .iter_items()
            .filter_map(|v| match v {
                Value::Number(n) => Some(*n),
                Value::Int(i) => Some(*i as f64),
                _ => None,
            })
            .fold(None, |acc: Option<[f64; 2]>, n| {
                Some(acc.map_or([n, n], |[lo, hi]| [lo.min(n), hi.max(n)]))
            });
        let values = if tree.item_count() <= MAX_INLINE_VALUES {
            let mut text_budget = MAX_INLINE_TEXT_BYTES;
            tree.iter_items()
                .map(|v| inline_value(v, &mut text_budget))
                .collect::<Option<Vec<_>>>()
        } else {
            None
        };
        OutputSummary {
            endpoint: endpoint.to_string(),
            branches: tree.branch_count(),
            items: tree.item_count(),
            value_types: types.into_iter().collect(),
            combined_mesh_stats,
            brep_stats: brep_agg,
            drawing_stats: Some(drawings).filter(|d| !d.is_empty()),
            building_stats: Some(buildings)
                .filter(|b| !b.is_empty())
                .and_then(|b| Building::merge(b, 1.0).ok())
                .map(|b| BuildingStats::of(&b)),
            number_range,
            values: values.filter(|v| !v.is_empty()),
        }
    }
}

/// Largest number of scalar, vector or text items an [`OutputSummary`] lists inline.
pub const MAX_INLINE_VALUES: usize = 200;

/// Total bytes of text one [`OutputSummary`] lists inline, across all its text items.
pub const MAX_INLINE_TEXT_BYTES: usize = 16_000;

/// Inline form of one item; `text_budget` is the text bytes still allowed for this output.
fn inline_value(v: &Value, text_budget: &mut usize) -> Option<serde_json::Value> {
    match v {
        Value::Number(n) => Some(serde_json::json!(n)),
        Value::Int(i) => Some(serde_json::json!(i)),
        Value::Bool(b) => Some(serde_json::json!(b)),
        Value::Point(p) | Value::Vector(p) => Some(serde_json::json!([p.x, p.y, p.z])),
        Value::Plane(p) => Some(serde_json::json!({
            "origin": p.origin().to_array(),
            "normal": p.normal().to_array(),
            "x_axis": p.x_axis().to_array(),
        })),
        Value::Text(t) => Some(serde_json::json!(clip_text(t, text_budget))),
        _ => None,
    }
}

/// Cut `text` to the bytes left in `budget` (at a char boundary), noting the full length.
fn clip_text(text: &str, budget: &mut usize) -> String {
    if text.len() <= *budget {
        *budget -= text.len();
        return text.to_string();
    }
    let mut end = *budget;
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    *budget = 0;
    format!("{}... [cut: {} bytes in all]", &text[..end], text.len())
}

/// Default chord-error tolerance when auto-tessellating B-Rep solids for export, preview, or metrics.
pub const DEFAULT_BREP_TESSELLATION_TOL: f64 = 0.02;

impl EvalOutput {
    /// Collect all exact NURBS `Brep` solids from resolved outputs (declared `outputs` or sink nodes).
    pub fn collect_breps(&self) -> std::result::Result<Vec<&Brep>, String> {
        let mut breps: Vec<&Brep> = Vec::new();
        for (_, tree) in &self.outputs {
            for v in tree.iter_items() {
                if let Value::Brep(b) = v {
                    breps.push(b);
                }
            }
        }

        if breps.is_empty() {
            return Err(
                "graph evaluation produced no B-Rep solids; NURBS STEP export requires 'brep' outputs"
                    .into(),
            );
        }
        Ok(breps)
    }

    /// One drawing of everything flat the outputs hold: their drawings (several are set side by
    /// side, and those with sheets keep them all), or, when there are none, their curves as they
    /// lie in space, a layer per node.
    pub fn collect_drawing(&self) -> std::result::Result<Drawing, String> {
        let items = || self.outputs.iter().flat_map(|(end, tree)| tree.iter_items().map(move |v| (end, v)));
        let drawings: Vec<&Drawing> = items().filter_map(|(_, v)| v.as_drawing().ok()).collect();
        let curves = items().filter(|(_, v)| matches!(v, Value::Curve(_))).count();
        if !drawings.is_empty() && curves > 0 {
            return Err(format!(
                "the graph outputs {} drawing(s) and {curves} curve(s); a file of drawings can't also hold curves in space. \
                 Put the curves on a drawing layer with drawing_curves and join them with drawing_sheet, or remove the curve outputs",
                drawings.len()
            ));
        }
        match drawings[..] {
            [] => {}
            [one] => return Ok(one.clone()),
            _ if drawings.iter().any(|d| !d.layouts.is_empty()) => return join_sheets(&drawings).map_err(|e| e.to_string()),
            _ => return sheet(&drawings, Arrange::Row, 0.0, &[], 0.0, None).map_err(|e| e.to_string()),
        }
        if curves == 0 {
            return Err("graph evaluation produced no drawing or curves; add a drawing_view or drawing_section node and output its drawing".into());
        }
        let mut out = Drawing::default();
        for (end, v) in items() {
            if let Value::Curve(c) = v {
                let node = end.split('.').next().unwrap_or(end);
                let layer = out.layer(Layer::new(layer_name(node), 7, Linetype::Continuous, 25));
                out.push(layer, Shape::Curve(c.clone()));
            }
        }
        Ok(out)
    }

    /// One building of every part the outputs hold, for an IFC file. A part's key becomes the
    /// output it came through, the branch and place there, and its place in the node's list, so
    /// it stays the same while the graph's numbers change.
    pub fn collect_building(&self) -> std::result::Result<Building, String> {
        let mut parts = Vec::new();
        for (end, tree) in &self.outputs {
            for (path, items) in tree.branches() {
                for (i, v) in items.iter().enumerate() {
                    if let Value::Building(b) = v {
                        let mut part = b.clone();
                        part.prefix_keys(&format!("{end}/{path}/{i}/"));
                        parts.push(part);
                    }
                }
            }
        }
        if parts.is_empty() {
            return Err("the graph outputs no building; make its parts with building_frame, building_walls or building_slabs and output their building".into());
        }
        Building::merge(parts, 1.0).map_err(|e| e.to_string())
    }

    /// The tables among the outputs, for a CSV file: every text of more than one line, such as
    /// `parts_list.table`. Several follow each other with an empty line between.
    pub fn collect_table(&self) -> std::result::Result<String, String> {
        let texts = self.outputs.iter().flat_map(|(_, tree)| tree.iter_items()).filter_map(|v| v.as_text().ok());
        let tables: Vec<String> =
            texts.map(str::trim_end).filter(|t| t.contains('\n')).map(|t| format!("{t}\n")).collect();
        if tables.is_empty() {
            return Err("the graph outputs no table; output the `table` of a parts_list or cutting_sheets node, or of an equipment_list".into());
        }
        Ok(tables.join("\n"))
    }

    /// Collect all `Mesh` values (and auto-tessellate any `Brep` values) from resolved outputs
    /// and merge them into a single exportable mesh. Buildings show only when there is nothing
    /// else, since their node gives its mesh separately.
    pub fn collect_merged_mesh(&self) -> std::result::Result<Mesh, String> {
        let mut owned_meshes: Vec<Mesh> = Vec::new();
        for (_, tree) in &self.outputs {
            for v in tree.iter_items() {
                match v {
                    Value::Mesh(m) => owned_meshes.push(m.clone()),
                    Value::Brep(b) => {
                        owned_meshes.push(
                            b.to_mesh(DEFAULT_BREP_TESSELLATION_TOL)
                                .map_err(|e| e.to_string())?,
                        );
                    }
                    _ => {}
                }
            }
        }

        if owned_meshes.is_empty() {
            for v in self.outputs.iter().flat_map(|(_, tree)| tree.iter_items()) {
                if let Value::Building(b) = v {
                    owned_meshes.push(b.to_mesh().map_err(|e| e.to_string())?);
                }
            }
        }
        if owned_meshes.is_empty() {
            return Err("graph evaluation produced no mesh or B-Rep geometry".into());
        }
        let refs: Vec<&Mesh> = owned_meshes.iter().collect();
        Mesh::merge(&refs).map_err(|e| e.to_string())
    }

    pub fn inspection_report(&self, doc: &GraphDoc) -> InspectionReport {
        let outputs = self.outputs.iter().map(|(endpoint, tree)| OutputSummary::of(endpoint, tree, true)).collect();

        InspectionReport {
            graph_name: doc.name.clone(),
            node_count: doc.nodes.len(),
            wire_count: doc.wires.len(),
            eval_order: self.eval_order.clone(),
            skipped_nodes: self.skipped_nodes.clone(),
            outputs,
        }
    }
}

/// Statically validate a graph against the node registry and compute a deterministic topological order.
///
/// Groups are checked too, used or not: an issue inside one names its node as `group:NAME/node`.
pub fn validate(doc: &GraphDoc, registry: &NodeRegistry) -> (ValidationReport, Vec<String>) {
    let (report, order, _) = validate_scoped(doc, registry);
    (report, order)
}

/// [`validate`], also giving the graph's groups as ready to run.
fn validate_scoped<'a>(
    doc: &'a GraphDoc,
    registry: &'a NodeRegistry,
) -> (ValidationReport, Vec<String>, GroupScope<'a>) {
    let mut scope = GroupScope::new(doc, registry);
    let mut issues = std::mem::take(&mut scope.issues);
    let mut orders = BTreeMap::new();
    for (name, def) in &doc.groups {
        let driven = groups::driven_ports(def);
        let (found, order) = validate_level(&GraphView::of_group(def), &scope.registry, &driven);
        issues.extend(found.into_iter().map(|i| groups::issue_in_group(name, i)));
        orders.insert(name.as_str(), order);
    }
    let (found, order) = validate_level(&GraphView::of_doc(doc), &scope.registry, &BTreeSet::new());
    issues.extend(found);
    if issues.is_empty() {
        scope.plan(doc, orders);
    }
    let report = ValidationReport {
        valid: issues.is_empty(),
        issues,
    };
    (report, order, scope)
}

/// Check one level: the graph, or the inside of a group, where the inputs in `driven` get their
/// value from the group's own inputs.
fn validate_level(
    doc: &GraphView<'_>,
    registry: &NodeRegistry,
    driven: &BTreeSet<(String, String)>,
) -> (Vec<ValidationIssue>, Vec<String>) {
    let mut issues = Vec::new();
    let mut node_map: BTreeMap<&str, (&NodeSpecDoc, Option<NodeMeta>)> = BTreeMap::new();

    // 1. Validate unique node IDs and known ops.
    for node in doc.nodes {
        if node.id.is_empty() || node.id.contains('.') {
            issues.push(ValidationIssue {
                code: "INVALID_NODE_ID",
                node_id: Some(node.id.clone()),
                port: None,
                message: format!("node id '{}' must be non-empty and cannot contain '.'", node.id),
                suggestion: None,
            });
            continue;
        }
        if node_map.contains_key(node.id.as_str()) {
            issues.push(ValidationIssue {
                code: "DUPLICATE_NODE_ID",
                node_id: Some(node.id.clone()),
                port: None,
                message: format!("duplicate node id '{}'", node.id),
                suggestion: None,
            });
            continue;
        }
        match registry.get(&node.op) {
            Some(op) => {
                node_map.insert(node.id.as_str(), (node, Some(op.meta())));
            }
            None => {
                let suggestion = groups::unknown_op_hint(&node.op, registry).or_else(|| {
                    closest_match(&node.op, &registry.op_names()).map(|s| format!("did you mean '{s}'?"))
                });
                issues.push(ValidationIssue {
                    code: "UNKNOWN_OP",
                    node_id: Some(node.id.clone()),
                    port: None,
                    message: format!("unknown operator '{}' on node '{}'", node.op, node.id),
                    suggestion,
                });
                node_map.insert(node.id.as_str(), (node, None));
            }
        }
    }

    // 2. Validate inline literal inputs against port specs.
    for (node_id, (node, meta_opt)) in &node_map {
        let Some(meta) = meta_opt else { continue };
        let valid_ports: Vec<&str> = meta.inputs.iter().map(|p| p.name.as_str()).collect();
        for (port_name, json_val) in &node.inputs {
            match meta.inputs.iter().find(|p| p.name == *port_name) {
                None => {
                    issues.push(ValidationIssue {
                        code: "UNKNOWN_INPUT_PORT",
                        node_id: Some((*node_id).to_string()),
                        port: Some(port_name.clone()),
                        message: format!(
                            "node '{}' (op '{}') has no input port '{}'",
                            node_id, node.op, port_name
                        ),
                        suggestion: Some(format!("valid input ports: {}", valid_ports.join(", "))),
                    });
                }
                Some(port_spec) => {
                    if let Err(err) = json_to_tree(json_val, port_spec.value_type) {
                        issues.push(ValidationIssue {
                            code: "INVALID_LITERAL_TYPE",
                            node_id: Some((*node_id).to_string()),
                            port: Some(port_name.clone()),
                            message: format!(
                                "invalid literal for '{node_id}.{port_name}': {err}"
                            ),
                            suggestion: None,
                        });
                    }
                }
            }
        }
    }

    // 3. Validate wires, port existence, type compatibility, and single-driver invariant.
    let mut wired_inputs: BTreeMap<(String, String), &str> = BTreeMap::new();
    let mut adj: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    let mut in_degree: BTreeMap<&str, usize> = BTreeMap::new();
    for &id in node_map.keys() {
        adj.insert(id, BTreeSet::new());
        in_degree.insert(id, 0);
    }

    for wire in doc.wires {
        let Some(src) = Endpoint::parse(&wire.from) else {
            issues.push(ValidationIssue {
                code: "INVALID_ENDPOINT",
                node_id: None,
                port: None,
                message: format!("invalid wire source '{}'; expected 'node_id.port'", wire.from),
                suggestion: None,
            });
            continue;
        };
        let Some(dst) = Endpoint::parse(&wire.to) else {
            issues.push(ValidationIssue {
                code: "INVALID_ENDPOINT",
                node_id: None,
                port: None,
                message: format!("invalid wire target '{}'; expected 'node_id.port'", wire.to),
                suggestion: None,
            });
            continue;
        };

        let src_entry = node_map.get(src.node_id.as_str());
        if src_entry.is_none() {
            issues.push(ValidationIssue {
                code: "UNKNOWN_NODE",
                node_id: Some(src.node_id.clone()),
                port: Some(src.port.clone()),
                message: format!("wire source references unknown node '{}'", src.node_id),
                suggestion: None,
            });
        }
        let dst_entry = node_map.get(dst.node_id.as_str());
        if dst_entry.is_none() {
            issues.push(ValidationIssue {
                code: "UNKNOWN_NODE",
                node_id: Some(dst.node_id.clone()),
                port: Some(dst.port.clone()),
                message: format!("wire target references unknown node '{}'", dst.node_id),
                suggestion: None,
            });
        }

        let (Some((src_node, src_meta_opt)), Some((dst_node, dst_meta_opt))) = (src_entry, dst_entry)
        else {
            continue;
        };

        // Check duplicate driver on destination port.
        let dst_key = (dst_node.id.clone(), dst.port.clone());
        if let Some(prev) = wired_inputs.insert(dst_key, wire.from.as_str()) {
            issues.push(ValidationIssue {
                code: "DUPLICATE_WIRE_TARGET",
                node_id: Some(dst_node.id.clone()),
                port: Some(dst.port.clone()),
                message: format!(
                    "input '{}.{}' is already wired from '{}' and cannot also be wired from '{}'",
                    dst_node.id, dst.port, prev, wire.from
                ),
                suggestion: None,
            });
        }

        if dst_node.inputs.contains_key(&dst.port) {
            issues.push(ValidationIssue {
                code: "CONFLICTING_WIRE_AND_LITERAL",
                node_id: Some(dst_node.id.clone()),
                port: Some(dst.port.clone()),
                message: format!(
                    "input '{}.{}' has both an inline literal and an incoming wire from '{}'",
                    dst_node.id, dst.port, wire.from
                ),
                suggestion: Some("remove either the inline literal or the wire".into()),
            });
        }

        if let (Some(src_meta), Some(dst_meta)) = (src_meta_opt, dst_meta_opt) {
            let src_port = src_meta.outputs.iter().find(|p| p.name == src.port);
            if src_port.is_none() {
                let valid: Vec<&str> = src_meta.outputs.iter().map(|p| p.name.as_str()).collect();
                issues.push(ValidationIssue {
                    code: "UNKNOWN_OUTPUT_PORT",
                    node_id: Some(src_node.id.clone()),
                    port: Some(src.port.clone()),
                    message: format!(
                        "node '{}' (op '{}') has no output port '{}'",
                        src_node.id, src_node.op, src.port
                    ),
                    suggestion: Some(format!("valid output ports: {}", valid.join(", "))),
                });
            }

            let dst_port = dst_meta.inputs.iter().find(|p| p.name == dst.port);
            if dst_port.is_none() {
                let valid: Vec<&str> = dst_meta.inputs.iter().map(|p| p.name.as_str()).collect();
                issues.push(ValidationIssue {
                    code: "UNKNOWN_INPUT_PORT",
                    node_id: Some(dst_node.id.clone()),
                    port: Some(dst.port.clone()),
                    message: format!(
                        "node '{}' (op '{}') has no input port '{}'",
                        dst_node.id, dst_node.op, dst.port
                    ),
                    suggestion: Some(format!("valid input ports: {}", valid.join(", "))),
                });
            }

            if let (Some(sp), Some(dp)) = (src_port, dst_port)
                && !sp.value_type.is_compatible_with(dp.value_type)
            {
                issues.push(ValidationIssue {
                    code: "TYPE_MISMATCH",
                    node_id: Some(dst_node.id.clone()),
                    port: Some(dst.port.clone()),
                    message: format!(
                        "cannot connect '{}.{}' ({}) to '{}.{}' ({})",
                        src_node.id, sp.name, sp.value_type, dst_node.id, dp.name, dp.value_type
                    ),
                    suggestion: None,
                });
            }
        }

        if adj
            .get_mut(src_node.id.as_str())
            .expect("src exists")
            .insert(dst_node.id.as_str())
        {
            *in_degree.get_mut(dst_node.id.as_str()).expect("dst exists") += 1;
        }
    }

    // 4. Verify all required input ports are provided (via wire, inline literal, or default).
    for (node_id, (node, meta_opt)) in &node_map {
        let Some(meta) = meta_opt else { continue };
        for port_spec in &meta.inputs {
            let is_wired = wired_inputs.contains_key(&((*node_id).to_string(), port_spec.name.clone()));
            let has_literal = node.inputs.contains_key(&port_spec.name);
            let is_driven = driven.contains(&((*node_id).to_string(), port_spec.name.clone()));
            if port_spec.required && !is_wired && !has_literal && !is_driven {
                issues.push(ValidationIssue {
                    code: "MISSING_REQUIRED_INPUT",
                    node_id: Some((*node_id).to_string()),
                    port: Some(port_spec.name.clone()),
                    message: format!(
                        "node '{}' (op '{}') is missing required input '{}' ({})",
                        node_id, node.op, port_spec.name, port_spec.value_type
                    ),
                    suggestion: None,
                });
            }
        }
    }

    // 5. Validate declared graph outputs.
    for raw_out in doc.outputs.iter() {
        let Some(ep) = Endpoint::parse(raw_out) else {
            issues.push(ValidationIssue {
                code: "INVALID_OUTPUT_ENDPOINT",
                node_id: None,
                port: None,
                message: format!("invalid output endpoint '{raw_out}'; expected 'node_id.port'"),
                suggestion: None,
            });
            continue;
        };
        match node_map.get(ep.node_id.as_str()) {
            None => issues.push(ValidationIssue {
                code: "UNKNOWN_OUTPUT_NODE",
                node_id: Some(ep.node_id),
                port: Some(ep.port),
                message: format!("output '{raw_out}' references unknown node"),
                suggestion: None,
            }),
            Some((node, Some(meta))) => {
                if !meta.outputs.iter().any(|p| p.name == ep.port) {
                    let valid: Vec<&str> = meta.outputs.iter().map(|p| p.name.as_str()).collect();
                    issues.push(ValidationIssue {
                        code: "UNKNOWN_OUTPUT_PORT",
                        node_id: Some(node.id.clone()),
                        port: Some(ep.port),
                        message: format!(
                            "output '{raw_out}' references unknown port on op '{}'",
                            node.op
                        ),
                        suggestion: Some(format!("valid output ports: {}", valid.join(", "))),
                    });
                }
            }
            Some((_, None)) => {}
        }
    }

    // 6. Deterministic Kahn topological sort to detect cycles.
    let mut ready: VecDeque<&str> = in_degree
        .iter()
        .filter(|&(_, &deg)| deg == 0)
        .map(|(&id, _)| id)
        .collect();
    let mut order = Vec::with_capacity(node_map.len());
    while let Some(curr) = ready.pop_front() {
        order.push(curr.to_string());
        for &next in &adj[curr] {
            let deg = in_degree.get_mut(next).expect("next exists");
            *deg -= 1;
            if *deg == 0 {
                ready.push_back(next);
            }
        }
    }

    if order.len() != node_map.len() {
        issues.push(ValidationIssue {
            code: "GRAPH_CYCLE",
            node_id: None,
            port: None,
            message: format!("cycle detected involving nodes: {}", nodes_on_cycles(&adj).join(", ")),
            suggestion: Some("break the circular wire dependency to form a DAG".into()),
        });
    }

    // 7. Loops: checked whenever the graph is acyclic, since their analysis walks its wiring.
    if !issues.iter().any(|i| i.code == "GRAPH_CYCLE") {
        let (_, loop_issues) = loops::analyze(doc);
        issues.extend(loop_issues);
    }

    (issues, order)
}

/// The nodes that lie on a cycle, in id order: those that can be reached from themselves along
/// wires. Nodes that only come before, after or between cycles are left out.
/// These are the strongly connected components with a wire inside them (Kosaraju's algorithm, with
/// no recursion, so a long chain of nodes can't overflow the stack).
fn nodes_on_cycles<'a>(adj: &BTreeMap<&'a str, BTreeSet<&'a str>>) -> Vec<&'a str> {
    let mut finished = Vec::with_capacity(adj.len());
    let mut seen: BTreeSet<&str> = BTreeSet::new();
    for (&root, targets) in adj {
        if !seen.insert(root) {
            continue;
        }
        let mut path = vec![(root, targets.iter())];
        while let Some((id, targets)) = path.last_mut() {
            match targets.next() {
                Some(&next) => {
                    if seen.insert(next) {
                        path.push((next, adj[next].iter()));
                    }
                }
                None => {
                    finished.push(*id);
                    path.pop();
                }
            }
        }
    }

    let mut sources: BTreeMap<&str, Vec<&'a str>> = BTreeMap::new();
    for (&src, targets) in adj {
        for &dst in targets {
            sources.entry(dst).or_default().push(src);
        }
    }
    let mut on_cycle: BTreeSet<&'a str> = BTreeSet::new();
    let mut placed: BTreeSet<&str> = BTreeSet::new();
    for &root in finished.iter().rev() {
        if !placed.insert(root) {
            continue;
        }
        let mut component = vec![root];
        let mut done = 0;
        while let Some(&id) = component.get(done) {
            done += 1;
            for &src in sources.get(id).into_iter().flatten() {
                if placed.insert(src) {
                    component.push(src);
                }
            }
        }
        if component.len() > 1 || adj[root].contains(root) {
            on_cycle.extend(component);
        }
    }
    on_cycle.into_iter().collect()
}

/// Split a topological order into the nodes the declared outputs depend on (kept in order)
/// and the rest. With no declared outputs every node is needed.
/// A node inside a loop body only runs as part of its loop, so it also needs that loop's end. So
/// does a loop_start: its outputs are its last pass's values, which take a run of the loop.
pub(crate) fn split_needed(doc: &GraphView<'_>, plan: &LoopPlan, order: Vec<String>) -> (Vec<String>, Vec<String>) {
    if doc.outputs.is_empty() {
        return (order, Vec::new());
    }
    let mut sources: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for wire in doc.wires {
        let src = Endpoint::parse(&wire.from).expect("validated");
        let dst = Endpoint::parse(&wire.to).expect("validated");
        sources.entry(dst.node_id).or_default().push(src.node_id);
    }
    for (node_id, end_id) in &plan.owner {
        sources.entry(node_id.clone()).or_default().push(end_id.clone());
    }
    for (end_id, info) in &plan.loops {
        sources.entry(info.start.clone()).or_default().push(end_id.clone());
    }
    let mut needed: BTreeSet<String> = BTreeSet::new();
    let mut stack: Vec<String> = doc
        .outputs
        .iter()
        .map(|raw| Endpoint::parse(raw).expect("validated").node_id)
        .collect();
    while let Some(id) = stack.pop() {
        if needed.insert(id.clone())
            && let Some(srcs) = sources.get(&id)
        {
            stack.extend(srcs.iter().cloned());
        }
    }
    order.into_iter().partition(|id| needed.contains(id))
}

/// Node results kept from one evaluation of a graph to the next, for a graph that is edited and
/// run again (`locust preview` runs it on every slider move).
///
/// Each node gets a signature: a hash of its op, its literal inputs and the signatures of the
/// nodes wired into it. A node whose signature is the same as last time is not run again; its
/// outputs are taken from the cache. Operators are deterministic, so this gives the same values a
/// full run would. A `loop_end` is reused with its whole loop: its signature covers the body,
/// which feeds it through wires. A group node's signature also covers what its group holds, and it
/// keeps a cache of its own for the nodes inside, so an edit there reruns only what it changes.
#[derive(Debug, Default)]
pub struct EvalCache {
    nodes: BTreeMap<String, CachedNode>,
    /// The caches of group nodes, by node id. Groups that run inside a loop have none.
    pub(crate) inside: BTreeMap<String, EvalCache>,
    signatures: BTreeMap<String, u64>,
    ran: Vec<String>,
    reused: Vec<String>,
}

#[derive(Debug)]
struct CachedNode {
    signature: u64,
    /// Everything the node put in the values map: its outputs, and for a `loop_end`, its body's.
    values: Vec<((String, String), DataTree<Value>)>,
    /// How long the run that gave them took.
    took: Duration,
}

impl EvalCache {
    pub fn new() -> Self {
        Self::default()
    }

    /// The signature a node had in the last evaluation, if it was needed then. Equal signatures
    /// mean equal outputs, so callers can key their own derived data (tessellations) on it.
    pub fn signature(&self, node_id: &str) -> Option<u64> {
        self.signatures.get(node_id).copied()
    }

    /// Nodes that ran in the last evaluation (loop bodies are counted in their `loop_end`).
    pub fn ran(&self) -> &[String] {
        &self.ran
    }

    /// Nodes whose outputs the last evaluation took from the cache.
    pub fn reused(&self) -> &[String] {
        &self.reused
    }

    /// What a node gave on one of its outputs when it last ran. Nodes that run inside a loop are
    /// kept with their `loop_end` and have nothing of their own here.
    pub fn output(&self, node_id: &str, port: &str) -> Option<&DataTree<Value>> {
        let node = self.nodes.get(node_id)?;
        node.values.iter().find(|((id, p), _)| id == node_id && p == port).map(|(_, tree)| tree)
    }

    /// How long a node took when it last ran.
    pub fn run_time(&self, node_id: &str) -> Option<Duration> {
        self.nodes.get(node_id).map(|n| n.took)
    }

    /// The values and signature of an output inside a group node, by the path to its node
    /// (`"group_node/inner_node"`, deeper for groups in groups), if it ran in the last evaluation.
    pub fn output_inside(&self, path: &str, port: &str) -> Option<(&DataTree<Value>, u64)> {
        for (id, inner) in &self.inside {
            let Some(rest) = path.strip_prefix(id.as_str()).and_then(|r| r.strip_prefix('/')) else {
                continue;
            };
            if !self.signatures.contains_key(id) {
                continue;
            }
            if let Some(&sig) = inner.signatures.get(rest) {
                let found = inner
                    .nodes
                    .values()
                    .flat_map(|n| &n.values)
                    .find(|((node, p), _)| node == rest && p == port);
                if let Some((_, tree)) = found {
                    return Some((tree, sig));
                }
            }
            if let Some(found) = inner.output_inside(rest, port) {
                return Some(found);
            }
        }
        None
    }

    /// Number of nodes with results kept.
    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }
}

/// Signatures of what a group's inputs put into the nodes inside it, by `(node_id, port)`.
type GivenSignatures = BTreeMap<(String, String), u64>;

/// Signatures for the nodes in `order` (topological), see [`EvalCache`]. `given` holds the
/// signatures of what a group's inputs put into the nodes inside it.
fn node_signatures(ev: &Evaluator<'_>, given: &GivenSignatures) -> BTreeMap<String, u64> {
    let (nodes, plan, order) = (ev.node_lookup, ev.plan, ev.order);
    use std::hash::{DefaultHasher, Hash, Hasher};
    let mut wired: BTreeMap<&str, Vec<(&str, &Endpoint)>> = BTreeMap::new();
    for ((dst, port), src) in ev.incoming {
        wired
            .entry(dst.as_str())
            .or_default()
            .push((port.as_str(), src));
    }
    let mut sigs: BTreeMap<String, u64> = BTreeMap::new();
    for id in order {
        let Some(node) = nodes.get(id.as_str()) else {
            continue;
        };
        // DefaultHasher::new() always starts from the same keys, so signatures compare across runs.
        let mut h = DefaultHasher::new();
        node.op.hash(&mut h);
        // The literal inputs as JSON text: BTreeMap order, and the same number always prints the same.
        serde_json::to_string(&node.inputs)
            .unwrap_or_default()
            .hash(&mut h);
        for (port, src) in wired
            .get(id.as_str())
            .map(Vec::as_slice)
            .unwrap_or_default()
        {
            port.hash(&mut h);
            src.port.hash(&mut h);
            sigs.get(&src.node_id).copied().unwrap_or(0).hash(&mut h);
        }
        if let Some(group) = ev.group_of(node) {
            group.hash.hash(&mut h);
        }
        if !given.is_empty() {
            for ((_, port), sig) in given.iter().filter(|((n, _), _)| n == id) {
                (port, sig).hash(&mut h);
            }
        }
        sigs.insert(id.clone(), h.finish());
    }
    // A loop_start and its body hold their last pass's values, which depend on everything the
    // loop_end carries back and on when it stops, not only on their own inputs. So they take
    // their loop_end's signature too, and change whenever the loop reruns. Nothing outside a
    // loop reads these nodes (the leak rule), so the signatures of later nodes stay as they are.
    let loop_ends: Vec<(String, u64)> = plan
        .loops
        .keys()
        .filter_map(|end| sigs.get(end).map(|&sig| (end.clone(), sig)))
        .collect();
    for (end, end_sig) in loop_ends {
        let info = &plan.loops[&end];
        for id in std::iter::once(&info.start).chain(&info.body) {
            if let Some(sig) = sigs.get_mut(id) {
                let mut h = DefaultHasher::new();
                (*sig, end_sig).hash(&mut h);
                *sig = h.finish();
            }
        }
    }
    sigs
}

/// Validate and deterministically evaluate a graph document.
///
/// With declared `outputs`, only the nodes those outputs depend on run (the others are listed in
/// `EvalOutput::skipped_nodes`); validation still covers every node.
pub fn evaluate(doc: &GraphDoc, registry: &NodeRegistry) -> Result<EvalOutput> {
    evaluate_inner(doc, registry, None)
}

/// [`evaluate`], reusing the results of nodes that did not change since the last evaluation with
/// the same `cache`, and keeping this run's results in it for the next. The output is the same
/// as [`evaluate`]'s.
pub fn evaluate_cached(
    doc: &GraphDoc,
    registry: &NodeRegistry,
    cache: &mut EvalCache,
) -> Result<EvalOutput> {
    evaluate_inner(doc, registry, Some(cache))
}

fn evaluate_inner(
    doc: &GraphDoc,
    registry: &NodeRegistry,
    cache: Option<&mut EvalCache>,
) -> Result<EvalOutput> {
    let (report, order, scope) = validate_scoped(doc, registry);
    if !report.valid {
        return Err(GraphError::Validation(report));
    }
    let view = GraphView::of_doc(doc);
    let (level, skipped_nodes) = LevelPlan::new(&view, order);
    let mut ev = Evaluator {
        registry: &scope.registry,
        groups: &scope.plans,
        node_lookup: &level.node_lookup,
        incoming: &level.incoming,
        plan: &level.loops,
        order: &level.order,
        given: BTreeMap::new(),
        passes: 0,
    };
    let mut values: BTreeMap<(String, String), DataTree<Value>> = BTreeMap::new();
    ev.run_level(cache, &BTreeMap::new(), &mut values)?;

    // Resolve declared outputs, or fall back deterministically to all sink-node outputs
    // when `doc.outputs` is omitted so inspection, mesh collection, and STEP export stay consistent.
    let mut outputs = Vec::new();
    if !doc.outputs.is_empty() {
        for raw_ep in &doc.outputs {
            let ep = Endpoint::parse(raw_ep).expect("validated");
            let tree = values
                .get(&(ep.node_id, ep.port))
                .cloned()
                .unwrap_or_default();
            outputs.push((raw_ep.clone(), tree));
        }
    } else {
        let mut has_outgoing = BTreeSet::new();
        for wire in &doc.wires {
            let src = Endpoint::parse(&wire.from).expect("validated");
            has_outgoing.insert(src.node_id);
        }
        for ((node_id, port_name), tree) in &values {
            // A loop_end's history outputs are opt-in (they repeat its data outputs per pass),
            // so they only appear when a graph declares them.
            let is_history = port_name.starts_with("history_")
                && level.node_lookup.get(node_id.as_str()).is_some_and(|n| n.op == LOOP_END_OP);
            if !has_outgoing.contains(node_id) && !is_history {
                outputs.push((format!("{node_id}.{port_name}"), tree.clone()));
            }
        }
    }

    Ok(EvalOutput {
        graph_name: doc.name.clone(),
        values,
        outputs,
        eval_order: level.order,
        skipped_nodes,
    })
}

/// One level made ready to run: the graph's own nodes, or those inside a group.
pub(crate) struct LevelPlan<'a> {
    pub node_lookup: BTreeMap<&'a str, &'a NodeSpecDoc>,
    pub incoming: BTreeMap<(String, String), Endpoint>,
    pub loops: LoopPlan,
    /// Topological order of the nodes that run.
    pub order: Vec<String>,
}

impl<'a> LevelPlan<'a> {
    /// Plan a validated level; also gives the nodes left out because no output needs them.
    pub fn new(view: &GraphView<'a>, order: Vec<String>) -> (Self, Vec<String>) {
        let (loops, _) = loops::analyze(view);
        let (order, skipped) = split_needed(view, &loops, order);
        let mut incoming = BTreeMap::new();
        for wire in view.wires {
            let src = Endpoint::parse(&wire.from).expect("validated");
            let dst = Endpoint::parse(&wire.to).expect("validated");
            incoming.insert((dst.node_id, dst.port), src);
        }
        let plan = Self {
            node_lookup: view.nodes.iter().map(|n| (n.id.as_str(), n)).collect(),
            incoming,
            loops,
            order,
        };
        (plan, skipped)
    }
}

/// Runs one level's nodes for [`evaluate`], including the repeated passes of loops.
pub(crate) struct Evaluator<'a> {
    pub registry: &'a NodeRegistry,
    pub groups: &'a BTreeMap<&'a str, GroupPlan<'a>>,
    pub node_lookup: &'a BTreeMap<&'a str, &'a NodeSpecDoc>,
    pub incoming: &'a BTreeMap<(String, String), Endpoint>,
    pub plan: &'a LoopPlan,
    /// Topological order of the nodes that run.
    pub order: &'a [String],
    /// Inside a group: the values its inputs put into inner ports, by `(node_id, port)`.
    pub given: BTreeMap<(String, String), DataTree<Value>>,
    /// Loop passes run so far, over all loops, in groups and out.
    pub passes: u64,
}

impl<'a> Evaluator<'a> {
    /// Run every node of the level that is needed, taking unchanged ones from `cache`.
    fn run_level(
        &mut self,
        mut cache: Option<&mut EvalCache>,
        given: &GivenSignatures,
        values: &mut BTreeMap<(String, String), DataTree<Value>>,
    ) -> Result<()> {
        let (plan, order) = (self.plan, self.order);
        let signatures = match cache.as_deref_mut() {
            Some(cache) => {
                let sigs = node_signatures(self, given);
                cache.ran.clear();
                cache.reused.clear();
                // Results of nodes no longer in the graph are dropped; nodes not needed this time
                // keep theirs for when they are needed again.
                cache.nodes.retain(|id, _| self.node_lookup.contains_key(id.as_str()));
                cache.inside.retain(|id, _| {
                    self.node_lookup.get(id.as_str()).is_some_and(|n| self.group_of(n).is_some())
                });
                cache.signatures = sigs.clone();
                sigs
            }
            None => BTreeMap::new(),
        };

        for node_id in order {
            // Nodes inside a loop body run when their loop reaches its `loop_end`.
            if plan.owner.contains_key(node_id) {
                continue;
            }
            let Some(cache) = cache.as_deref_mut() else {
                self.eval_node(node_id, values)?;
                continue;
            };
            let signature = signatures[node_id];
            if let Some(hit) = cache.nodes.get(node_id)
                && hit.signature == signature
            {
                for (key, tree) in &hit.values {
                    values.insert(key.clone(), tree.clone());
                }
                cache.reused.push(node_id.clone());
                continue;
            }
            cache.nodes.remove(node_id);
            let started = Instant::now();
            if let Some(group) = self.group_of(self.node_lookup[node_id.as_str()]) {
                let given = self.given_signatures(node_id, group, &signatures, given);
                let inner = cache.inside.entry(node_id.clone()).or_default();
                self.eval_group(node_id, group, values, Some((inner, given)))?;
            } else {
                self.eval_node(node_id, values)?;
            }
            let took = started.elapsed();
            // A plain node sets only its own outputs; a loop_end also sets its loop_start's and its
            // body's, as they stand after the last pass.
            let touched = |id: &str| {
                id == node_id
                    || plan
                        .loops
                        .get(node_id)
                        .is_some_and(|l| l.start == id || l.body.contains(id))
            };
            let added = values
                .iter()
                .filter(|(key, _)| touched(&key.0))
                .map(|(key, tree)| (key.clone(), tree.clone()))
                .collect();
            cache.nodes.insert(
                node_id.clone(),
                CachedNode {
                    signature,
                    values: added,
                    took,
                },
            );
            cache.ran.push(node_id.clone());
        }
        Ok(())
    }

    fn group_of(&self, node: &NodeSpecDoc) -> Option<&'a GroupPlan<'a>> {
        self.groups.get(groups::group_name(&node.op)?)
    }

    /// Signatures of what a group node's inputs put into the nodes inside it. Inputs left alone
    /// have none: the nodes inside then use their own literals and defaults.
    fn given_signatures(
        &self,
        node_id: &str,
        group: &GroupPlan<'_>,
        signatures: &BTreeMap<String, u64>,
        given: &GivenSignatures,
    ) -> GivenSignatures {
        use std::hash::{DefaultHasher, Hash, Hasher};
        let node = self.node_lookup[node_id];
        let mut out = BTreeMap::new();
        for input in &group.inputs {
            let key = (node_id.to_string(), input.name.to_string());
            let mut h = DefaultHasher::new();
            if let Some(sig) = given.get(&key) {
                (0u8, sig).hash(&mut h);
            } else if let Some(src) = self.incoming.get(&key) {
                (1u8, &src.port, signatures.get(&src.node_id)).hash(&mut h);
            } else if let Some(literal) = node.inputs.get(input.name) {
                // The same JSON makes another value for another type (2 as an int or a number).
                (2u8, input.value_type, literal.to_string()).hash(&mut h);
            } else {
                continue;
            }
            let sig = h.finish();
            for ep in &input.to {
                out.insert((ep.node_id.clone(), ep.port.clone()), sig);
            }
        }
        out
    }

    /// Run the nodes inside a group node and store the group's outputs as the node's own.
    fn eval_group(
        &mut self,
        node_id: &str,
        group: &'a GroupPlan<'a>,
        values: &mut BTreeMap<(String, String), DataTree<Value>>,
        cache: Option<(&mut EvalCache, GivenSignatures)>,
    ) -> Result<()> {
        let node = self.node_lookup[node_id];
        let mut trees = self.gather_inputs(node_id, values)?;
        // An input left alone is not passed in, so each inner port keeps its own literal or default.
        trees.retain(|port, _| self.is_wired(node_id, port) || node.inputs.contains_key(port));
        let mut given = BTreeMap::new();
        for input in &group.inputs {
            let Some(tree) = trees.remove(input.name) else {
                continue;
            };
            for ep in &input.to {
                given.insert((ep.node_id.clone(), ep.port.clone()), tree.clone());
            }
        }
        let mut inner = Evaluator {
            registry: self.registry,
            groups: self.groups,
            node_lookup: &group.level.node_lookup,
            incoming: &group.level.incoming,
            plan: &group.level.loops,
            order: &group.level.order,
            given,
            passes: self.passes,
        };
        let mut inner_values = BTreeMap::new();
        let result = match cache {
            Some((cache, sigs)) => inner.run_level(Some(cache), &sigs, &mut inner_values),
            None => inner.run_level(None, &BTreeMap::new(), &mut inner_values),
        };
        self.passes = inner.passes;
        result.map_err(|err| match err {
            GraphError::Eval { node_id: at, op, message } => GraphError::Eval {
                node_id: format!("{node_id}/{at}"),
                op,
                message,
            },
            other => other,
        })?;
        for (name, ep) in &group.outputs {
            let tree = inner_values
                .get(&(ep.node_id.clone(), ep.port.clone()))
                .cloned()
                .unwrap_or_default();
            values.insert((node_id.to_string(), (*name).to_string()), tree);
        }
        Ok(())
    }

    fn eval_error(&self, node_id: &str, message: String) -> GraphError {
        GraphError::Eval {
            node_id: node_id.to_string(),
            op: self.node_lookup[node_id].op.clone(),
            message,
        }
    }

    /// Collect a node's input trees from wires, inline literals and port defaults.
    /// Unwired optional ports without a default are left out, so an operator can tell an
    /// unwired port apart from one wired to an empty list.
    pub fn gather_inputs(
        &self,
        node_id: &str,
        values: &BTreeMap<(String, String), DataTree<Value>>,
    ) -> Result<BTreeMap<String, DataTree<Value>>> {
        let node = self.node_lookup[node_id];
        let op = self.registry.get(&node.op).expect("validated op");
        let mut node_inputs = BTreeMap::new();
        for port_spec in &op.meta().inputs {
            let key = (node.id.clone(), port_spec.name.clone());
            let tree = if let Some(tree) = self.given.get(&key) {
                tree.clone()
            } else if let Some(src) = self.incoming.get(&key) {
                values
                    .get(&(src.node_id.clone(), src.port.clone()))
                    .cloned()
                    .ok_or_else(|| {
                        self.eval_error(
                            node_id,
                            format!("upstream output '{}.{}' was not produced", src.node_id, src.port),
                        )
                    })?
            } else if let Some(literal) = node.inputs.get(&port_spec.name) {
                json_to_tree(literal, port_spec.value_type).map_err(|msg| self.eval_error(node_id, msg))?
            } else if let Some(default_val) = &port_spec.default {
                json_to_tree(default_val, port_spec.value_type).map_err(|msg| self.eval_error(node_id, msg))?
            } else if !port_spec.required {
                continue;
            } else {
                // Validation rejects this before evaluation starts.
                return Err(self.eval_error(node_id, format!("missing required input '{}'", port_spec.name)));
            };
            node_inputs.insert(port_spec.name.clone(), tree);
        }
        Ok(node_inputs)
    }

    /// Whether an input gets its value from elsewhere: a wire, or an input of the group around it.
    pub fn is_wired(&self, node_id: &str, port: &str) -> bool {
        let key = (node_id.to_string(), port.to_string());
        self.incoming.contains_key(&key) || self.given.contains_key(&key)
    }

    /// Evaluate one node and store its outputs. A `loop_end` runs its whole loop, a group node the
    /// nodes inside it.
    pub fn eval_node(&mut self, node_id: &str, values: &mut BTreeMap<(String, String), DataTree<Value>>) -> Result<()> {
        let node = self.node_lookup[node_id];
        if node.op == LOOP_END_OP {
            return loops::run_loop(self, node_id, values);
        }
        if let Some(group) = self.group_of(node) {
            return self.eval_group(node_id, group, values, None);
        }
        let node_inputs = self.gather_inputs(node_id, values)?;
        let op = self.registry.get(&node.op).expect("validated op");
        // A bug or an extreme input inside an operation must not take the whole process down
        // (the MCP server, the preview window or an optimizer run): report it on the node.
        let produced = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| op.eval(&node_inputs))) {
            Ok(result) => result.map_err(|err| self.eval_error(node_id, err.to_string()))?,
            Err(payload) => {
                return Err(self.eval_error(
                    node_id,
                    format!(
                        "the operation failed unexpectedly ({}); check its inputs for extreme or degenerate values",
                        panic_message(payload.as_ref())
                    ),
                ));
            }
        };
        // Every input is checked to be finite, so a NaN or infinity here means the operation
        // overflowed. Passing it on would show up as `null` or as a silently wrong result.
        for (out_name, out_tree) in &produced {
            if let Some(what) = out_tree.iter_items().find_map(non_finite_part) {
                return Err(self.eval_error(
                    node_id,
                    format!(
                        "output '{out_name}' holds a {what} that is NaN or infinite; an input is probably too large or too small for this operation"
                    ),
                ));
            }
        }
        for (out_name, out_tree) in produced {
            values.insert((node.id.clone(), out_name), out_tree);
        }
        Ok(())
    }
}

/// The text of a caught panic, for an error message.
fn panic_message(payload: &(dyn std::any::Any + Send)) -> String {
    if let Some(s) = payload.downcast_ref::<&str>() {
        (*s).to_string()
    } else if let Some(s) = payload.downcast_ref::<String>() {
        s.clone()
    } else {
        "internal error".to_string()
    }
}

/// Names the part of a value that is NaN or infinite, if any.
fn non_finite_part(value: &Value) -> Option<&'static str> {
    match value {
        Value::Number(n) if !n.is_finite() => Some("number"),
        Value::Point(p) if !p.is_finite() => Some("point"),
        Value::Vector(v) if !v.is_finite() => Some("vector"),
        Value::Curve(c) if !c.points().iter().all(|p| p.is_finite()) => Some("curve point"),
        Value::Mesh(m) if !m.vertices().iter().all(|p| p.is_finite()) => Some("mesh vertex"),
        _ => None,
    }
}

/// Simple Levenshtein distance helper to provide "did you mean?" hints for AI self-correction.
fn closest_match<'a>(needle: &str, candidates: &[&'a str]) -> Option<&'a str> {
    candidates
        .iter()
        .copied()
        .map(|cand| (cand, levenshtein(needle, cand)))
        .filter(|(_, dist)| *dist <= 3)
        .min_by_key(|(_, dist)| *dist)
        .map(|(cand, _)| cand)
}

pub(crate) fn levenshtein(a: &str, b: &str) -> usize {
    let a: Vec<char> = a.chars().collect();
    let b: Vec<char> = b.chars().collect();
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    let mut curr = vec![0; b.len() + 1];
    for (i, &ca) in a.iter().enumerate() {
        curr[0] = i + 1;
        for (j, &cb) in b.iter().enumerate() {
            let cost = usize::from(ca != cb);
            curr[j + 1] = (prev[j + 1] + 1).min(curr[j] + 1).min(prev[j] + cost);
        }
        std::mem::swap(&mut prev, &mut curr);
    }
    prev[b.len()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nodes::default_registry;

    fn set_input(doc: &mut GraphDoc, node: &str, port: &str, value: serde_json::Value) {
        let n = doc.nodes.iter_mut().find(|n| n.id == node).unwrap();
        n.inputs.insert(port.to_string(), value);
    }

    fn assert_same(a: &EvalOutput, b: &EvalOutput) {
        assert!(a.outputs == b.outputs, "the outputs differ");
        let ka: Vec<_> = a.values.keys().collect();
        let kb: Vec<_> = b.values.keys().collect();
        assert_eq!(ka, kb);
        for (k, v) in &a.values {
            assert!(*v == b.values[k], "the values of {k:?} differ");
        }
        assert_eq!(a.eval_order, b.eval_order);
        assert_eq!(a.skipped_nodes, b.skipped_nodes);
    }

    #[test]
    fn cached_evaluation_reruns_only_what_changed() {
        let reg = default_registry();
        let mut doc: GraphDoc =
            serde_json::from_str(include_str!("../../../examples/twisted_tower.json")).unwrap();
        let mut cache = EvalCache::new();
        let first = evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_same(&first, &evaluate(&doc, &reg).unwrap());
        assert_eq!(cache.ran().len(), first.eval_order.len());
        assert!(cache.reused().is_empty());

        // Nothing changed: nothing runs, and the values are the same.
        let again = evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_same(&again, &first);
        assert!(cache.ran().is_empty());
        assert_eq!(cache.reused().len(), first.eval_order.len());

        // A node's position is layout only.
        doc.nodes[0].pos = Some([10.0, 20.0]);
        evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert!(cache.ran().is_empty());

        // An input of the loft runs the loft alone.
        set_input(&mut doc, "tower_mesh", "cap", serde_json::json!(false));
        let edited = evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_same(&edited, &evaluate(&doc, &reg).unwrap());
        assert_eq!(cache.ran(), ["tower_mesh"]);

        // The floor radius runs the floors and everything after them, and nothing before.
        let before = cache.signature("scaled_floors").unwrap();
        set_input(&mut doc, "base_floors", "radius", serde_json::json!(12.5));
        let edited = evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_same(&edited, &evaluate(&doc, &reg).unwrap());
        assert_eq!(
            cache.ran(),
            [
                "base_floors",
                "scaled_floors",
                "twisted_floors",
                "tower_mesh"
            ]
        );
        assert_ne!(cache.signature("scaled_floors").unwrap(), before);
        assert!(cache.reused().contains(&"floor_z".to_string()));

        // Values set back to the old ones give the old model again.
        set_input(&mut doc, "base_floors", "radius", serde_json::json!(10.0));
        set_input(&mut doc, "tower_mesh", "cap", serde_json::json!(true));
        let back = evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_same(&back, &first);
    }

    #[test]
    fn cached_evaluation_handles_loops_errors_and_removed_nodes() {
        let reg = default_registry();
        let mut doc: GraphDoc =
            serde_json::from_str(include_str!("../../../examples/loop_shrinking_spiral.json"))
                .unwrap();
        let mut cache = EvalCache::new();
        let first = evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_same(&first, &evaluate(&doc, &reg).unwrap());
        let base_ring = cache.signature("base_ring").unwrap();

        // The loft after the loop runs alone; the loop and its body are reused, body values too.
        set_input(&mut doc, "spiral", "cap", serde_json::json!(false));
        let edited = evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_same(&edited, &evaluate(&doc, &reg).unwrap());
        assert_eq!(cache.ran(), ["spiral"]);

        // A node inside the body reruns the loop.
        set_input(&mut doc, "shrink", "factor", serde_json::json!(0.9));
        let edited = evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_same(&edited, &evaluate(&doc, &reg).unwrap());
        assert!(cache.ran().contains(&"grow_end".to_string()));
        assert!(cache.ran().contains(&"spiral".to_string()));
        assert!(cache.reused().contains(&"base_ring".to_string()));

        // The stop condition reruns the loop without touching the body's own inputs. The
        // loop_start and every body node still get a new signature: they hold the last pass's
        // values, and the preview keys its layers and summaries on these signatures.
        let body = ["grow", "twist", "shrink", "level_height", "stacked_ring", "perimeter"];
        let before: Vec<u64> = body.iter().map(|id| cache.signature(id).unwrap()).collect();
        set_input(&mut doc, "small_enough", "b", serde_json::json!(10.0));
        let edited = evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_same(&edited, &evaluate(&doc, &reg).unwrap());
        for (id, old) in body.iter().zip(&before) {
            assert_ne!(cache.signature(id).unwrap(), *old, "{id} kept its signature");
        }
        assert_eq!(cache.signature("base_ring"), Some(base_ring));

        // A failing node is an error as before, and the next good run still reuses the rest.
        set_input(&mut doc, "spiral", "cap", serde_json::json!("not a bool"));
        assert!(evaluate_cached(&doc, &reg, &mut cache).is_err());
        set_input(&mut doc, "spiral", "cap", serde_json::json!(true));
        let fixed = evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_same(&fixed, &evaluate(&doc, &reg).unwrap());
        assert_eq!(cache.ran(), ["spiral"]);

        // Results of removed nodes are dropped.
        let kept = cache.len();
        doc.nodes.retain(|n| n.id != "spiral");
        doc.wires
            .retain(|w| !w.to.starts_with("spiral.") && !w.from.starts_with("spiral."));
        doc.outputs = vec!["grow_end.iterations".into()];
        evaluate_cached(&doc, &reg, &mut cache).unwrap();
        assert_eq!(cache.len(), kept - 1);
        assert!(cache.ran().is_empty());
    }

    /// Two or three loops inside each other (`start0` the outermost), of which only `add` reads the
    /// outermost loop's data. The inner loop_starts have literal inputs only, and `half` and
    /// `sum` read no more than those, yet all of them run again on every outermost pass.
    fn nested_loops_doc(depth: usize) -> GraphDoc {
        use serde_json::json;
        let mut nodes = vec![
            json!({ "id": "start0", "op": "loop_start", "inputs": { "data_0": 1.0, "iterations": 20 } }),
            json!({ "id": "start1", "op": "loop_start", "inputs": { "data_0": 0.0, "iterations": 2 } }),
            json!({ "id": "half", "op": "math_mul", "inputs": { "b": 0.5 } }),
            json!({ "id": "add", "op": "math_add" }),
            json!({ "id": "end1", "op": "loop_end" }),
            json!({ "id": "big", "op": "greater_than", "inputs": { "b": 5.0 } }),
            json!({ "id": "end0", "op": "loop_end" }),
            json!({ "id": "after", "op": "math_add", "inputs": { "b": 0.0 } }),
        ];
        let mut wires = vec![
            ("start0.loop", "end0.loop"),
            ("start1.loop", "end1.loop"),
            ("half.result", "add.a"),
            ("start0.data_0", "add.b"),
            ("add.result", "end1.data_0"),
            ("end1.data_0", "end0.data_0"),
            ("end1.data_0", "big.a"),
            ("big.result", "end0.stop"),
            ("end0.data_0", "after.a"),
        ];
        if depth == 2 {
            wires.push(("start1.data_0", "half.a"));
        } else {
            // The third loop reads the second one's data, and nothing of the outermost's.
            nodes.push(json!({ "id": "start2", "op": "loop_start", "inputs": { "data_0": 0.0, "iterations": 2 } }));
            nodes.push(json!({ "id": "sum", "op": "math_add" }));
            nodes.push(json!({ "id": "end2", "op": "loop_end" }));
            wires.extend([
                ("start2.loop", "end2.loop"),
                ("start2.data_0", "sum.a"),
                ("start1.data_0", "sum.b"),
                ("sum.result", "end2.data_0"),
                ("end2.data_0", "half.a"),
            ]);
        }
        let wires: Vec<_> = wires.into_iter().map(|(from, to)| json!({ "from": from, "to": to })).collect();
        serde_json::from_value(json!({ "nodes": nodes, "wires": wires, "outputs": ["after.result"] })).unwrap()
    }

    #[test]
    fn cached_evaluation_keeps_the_whole_of_a_nested_loop() {
        let reg = default_registry();
        for depth in [2, 3] {
            let mut doc = nested_loops_doc(depth);
            let mut cache = EvalCache::new();
            let first = evaluate_cached(&doc, &reg, &mut cache).unwrap();
            assert_same(&first, &evaluate(&doc, &reg).unwrap());

            // Reusing the outer loop brings back the last pass's values of everything inside it.
            set_input(&mut doc, "after", "b", serde_json::json!(1.0));
            let edited = evaluate_cached(&doc, &reg, &mut cache).unwrap();
            assert_same(&edited, &evaluate(&doc, &reg).unwrap());
            assert_eq!(cache.ran(), ["after"]);

            // Rerunning the outer loop gives everything inside it a new signature.
            let inside: Vec<String> = doc.nodes.iter().map(|n| n.id.clone()).filter(|id| id != "after").collect();
            let before: Vec<u64> = inside.iter().map(|id| cache.signature(id).unwrap()).collect();
            set_input(&mut doc, "big", "b", serde_json::json!(50.0));
            let edited = evaluate_cached(&doc, &reg, &mut cache).unwrap();
            assert_same(&edited, &evaluate(&doc, &reg).unwrap());
            for (id, old) in inside.iter().zip(before) {
                assert_ne!(cache.signature(id).unwrap(), old, "depth {depth}: {id} kept its signature");
            }
        }
    }

    #[test]
    fn a_loop_start_shows_its_last_pass_when_it_is_the_only_output() {
        let reg = default_registry();
        for depth in [2, 3] {
            let mut doc = nested_loops_doc(depth);
            let full = evaluate(&doc, &reg).unwrap();
            for k in 0..depth {
                let port = format!("start{k}.data_0");
                doc.outputs = vec![port.clone()];
                let alone = evaluate(&doc, &reg).unwrap();
                let expected = &full.values[&(format!("start{k}"), "data_0".to_string())];
                assert!(alone.outputs[0].1 == *expected, "depth {depth}: {port} is not its last pass's value");
            }
        }
    }

    #[test]
    fn node_positions_are_layout_only_and_round_trip() {
        let text = r#"{
            "nodes": [
                { "id": "p", "op": "point", "inputs": { "x": 1.0 }, "pos": [120.0, -40.5] },
                { "id": "q", "op": "point", "inputs": { "y": 2.0 } }
            ],
            "outputs": ["p.point", "q.point"]
        }"#;
        let doc: GraphDoc = serde_json::from_str(text).unwrap();
        assert_eq!(doc.nodes[0].pos, Some([120.0, -40.5]));
        assert_eq!(doc.nodes[1].pos, None);
        let (report, _) = validate(&doc, &default_registry());
        assert!(report.valid, "{:?}", report.issues);
        let out = evaluate(&doc, &default_registry()).unwrap();
        assert_eq!(out.outputs.len(), 2);
        // Written back only where it was given.
        let back = serde_json::to_value(&doc).unwrap();
        assert_eq!(back["nodes"][0]["pos"], serde_json::json!([120.0, -40.5]));
        assert!(back["nodes"][1].get("pos").is_none());
        // A position that is not two numbers is a parse error, like any other malformed field.
        let bad = text.replace("[120.0, -40.5]", "[1.0]");
        assert!(serde_json::from_str::<GraphDoc>(&bad).is_err());
    }

    #[test]
    fn catches_type_mismatch_and_unknown_op_statically() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "p", "op": "point", "inputs": { "x": 1.0 } },
                    { "id": "b", "op": "boxx" },
                    { "id": "s", "op": "series" }
                ],
                "wires": [
                    { "from": "p.point", "to": "s.start" }
                ]
            }"#,
        )
        .unwrap();

        let (report, _) = validate(&doc, &default_registry());
        assert!(!report.valid);
        assert!(report.issues.iter().any(|i| i.code == "UNKNOWN_OP" && i.suggestion.as_deref() == Some("did you mean 'box'?")));
        assert!(report.issues.iter().any(|i| i.code == "TYPE_MISMATCH"));
    }

    #[test]
    fn catches_cycles() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "a", "op": "math_add" },
                    { "id": "b", "op": "math_add" }
                ],
                "wires": [
                    { "from": "a.result", "to": "b.a" },
                    { "from": "b.result", "to": "a.a" }
                ]
            }"#,
        )
        .unwrap();

        let (report, _) = validate(&doc, &default_registry());
        assert!(!report.valid);
        assert!(report.issues.iter().any(|i| i.code == "GRAPH_CYCLE"));
    }

    /// The messages of the GRAPH_CYCLE issues for a graph of `math_add` nodes with these wires.
    fn cycle_messages(ids: &[&str], wires: &[(&str, &str)]) -> Vec<String> {
        let nodes: Vec<_> = ids
            .iter()
            .map(|id| serde_json::json!({ "id": id, "op": "math_add" }))
            .collect();
        let wires: Vec<_> = wires
            .iter()
            .map(|(from, to)| serde_json::json!({ "from": format!("{from}.result"), "to": to }))
            .collect();
        let doc: GraphDoc =
            serde_json::from_value(serde_json::json!({ "nodes": nodes, "wires": wires })).unwrap();
        let (report, _) = validate(&doc, &default_registry());
        report
            .issues
            .into_iter()
            .filter(|i| i.code == "GRAPH_CYCLE")
            .map(|i| i.message)
            .collect()
    }

    #[test]
    fn cycle_message_names_only_nodes_on_a_cycle() {
        // `first` feeds the cycle a <-> b, which feeds `last`.
        let ids = ["last", "b", "a", "first"];
        let wires = [
            ("first", "a.a"),
            ("a", "b.a"),
            ("b", "a.b"),
            ("b", "last.a"),
        ];
        assert_eq!(
            cycle_messages(&ids, &wires),
            ["cycle detected involving nodes: a, b"]
        );

        // `between` is fed by one cycle and feeds another, c <-> d, but is on neither.
        let ids = ["a", "b", "between", "c", "d"];
        let wires = [
            ("a", "b.a"),
            ("b", "a.a"),
            ("b", "between.a"),
            ("between", "c.a"),
            ("c", "d.a"),
            ("d", "c.b"),
        ];
        assert_eq!(
            cycle_messages(&ids, &wires),
            ["cycle detected involving nodes: a, b, c, d"]
        );

        // A node wired to itself, and one after it.
        assert_eq!(
            cycle_messages(&["a", "b"], &[("a", "a.a"), ("a", "b.a")]),
            ["cycle detected involving nodes: a"]
        );
        assert!(cycle_messages(&["a", "b"], &[("a", "b.a"), ("a", "b.b")]).is_empty());
    }

    #[test]
    fn cycle_message_inside_a_group_names_only_nodes_on_the_cycle() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [{ "id": "g", "op": "group:ring" }],
                "groups": {
                    "ring": {
                        "nodes": [
                            { "id": "a", "op": "math_add" },
                            { "id": "b", "op": "math_add" },
                            { "id": "after", "op": "math_add" }
                        ],
                        "wires": [
                            { "from": "a.result", "to": "b.a" },
                            { "from": "b.result", "to": "a.a" },
                            { "from": "b.result", "to": "after.a" }
                        ],
                        "outputs": [{ "name": "out", "from": "after.result" }]
                    }
                }
            }"#,
        )
        .unwrap();
        let (report, _) = validate(&doc, &default_registry());
        let messages: Vec<&str> = report
            .issues
            .iter()
            .filter(|i| i.code == "GRAPH_CYCLE")
            .map(|i| i.message.as_str())
            .collect();
        assert_eq!(messages.len(), 1, "{messages:?}");
        assert!(
            messages[0].ends_with("cycle detected involving nodes: a, b"),
            "{messages:?}"
        );
    }

    #[test]
    fn nodes_on_cycles_matches_reachability_on_random_graphs() {
        use algo_core::random::Rng;
        let ids: Vec<String> = (0..12).map(|i| format!("n{i:02}")).collect();
        let mut rng = Rng::seeded(2026, "cycles");
        let mut with_cycle = 0;
        for _ in 0..5000 {
            let n = 1 + rng.below(ids.len() as u64) as usize;
            let mut adj: BTreeMap<&str, BTreeSet<&str>> = ids[..n]
                .iter()
                .map(|id| (id.as_str(), BTreeSet::new()))
                .collect();
            for _ in 0..rng.below(2 * n as u64 + 1) {
                let (src, dst) = (rng.below(n as u64) as usize, rng.below(n as u64) as usize);
                adj.get_mut(ids[src].as_str()).unwrap().insert(&ids[dst]);
            }
            let reaches_itself = |start: &str| {
                let mut seen: BTreeSet<&str> = BTreeSet::new();
                let mut stack: Vec<&str> = adj[start].iter().copied().collect();
                while let Some(id) = stack.pop() {
                    if seen.insert(id) {
                        stack.extend(&adj[id]);
                    }
                }
                seen.contains(start)
            };
            let expected: Vec<&str> = adj
                .keys()
                .copied()
                .filter(|id| reaches_itself(id))
                .collect();
            assert_eq!(nodes_on_cycles(&adj), expected, "{adj:?}");
            with_cycle += usize::from(!expected.is_empty());
        }
        assert!(
            (1000..4900).contains(&with_cycle),
            "{with_cycle} graphs with a cycle"
        );
    }

    #[test]
    fn evaluates_twisted_loft_tower() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "name": "test_tower",
                "nodes": [
                    { "id": "z", "op": "series", "inputs": { "start": 0.0, "step": 2.0, "count": 5 } },
                    { "id": "angles", "op": "series", "inputs": { "start": 0.0, "step": 15.0, "count": 5 } },
                    { "id": "centers", "op": "point" },
                    { "id": "polys", "op": "polygon", "inputs": { "radius": 3.0, "sides": 6 } },
                    { "id": "twisted", "op": "rotate_curve" },
                    { "id": "tower", "op": "loft", "inputs": { "cap": true } }
                ],
                "wires": [
                    { "from": "z.values", "to": "centers.z" },
                    { "from": "centers.point", "to": "polys.center" },
                    { "from": "polys.curve", "to": "twisted.curve" },
                    { "from": "centers.point", "to": "twisted.origin" },
                    { "from": "angles.values", "to": "twisted.angle_deg" },
                    { "from": "twisted.curve", "to": "tower.curves" }
                ],
                "outputs": ["tower.mesh"]
            }"#,
        )
        .unwrap();

        let out = evaluate(&doc, &default_registry()).unwrap();
        let mesh = out.collect_merged_mesh().unwrap();
        let stats = mesh.stats();
        assert!(stats.is_watertight);
        assert_eq!(stats.bbox.unwrap().max[2], 8.0);
    }

    #[test]
    fn extrudes_an_outline_with_a_list_of_holes_into_one_plate() {
        // grid_2d gives each point its own branch, so the windows are flattened into one list:
        // every outline gets all the holes in its branch.
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "outline", "op": "rectangle", "inputs": { "width": 10.0, "depth": 10.0 } },
                    { "id": "centers", "op": "grid_2d", "inputs": { "origin": [-2.5, 0.0, 0.0], "count_x": 2, "count_y": 1, "spacing_x": 5.0 } },
                    { "id": "windows", "op": "rectangle", "inputs": { "width": 2.0, "depth": 2.0 } },
                    { "id": "one_list", "op": "flatten" },
                    { "id": "plate", "op": "brep_extrude_holes", "inputs": { "vector": [0.0, 0.0, 3.0] } }
                ],
                "wires": [
                    { "from": "centers.points", "to": "windows.center" },
                    { "from": "windows.curve", "to": "one_list.data" },
                    { "from": "outline.curve", "to": "plate.curve" },
                    { "from": "one_list.data", "to": "plate.holes" }
                ],
                "outputs": ["plate.brep"]
            }"#,
        )
        .unwrap();

        let out = evaluate(&doc, &default_registry()).unwrap();
        let breps = out.collect_breps().unwrap();
        assert_eq!(breps.len(), 1);
        assert_eq!(breps[0].stats().face_count, 2 + 4 + 4 + 4);
        let mesh = out.collect_merged_mesh().unwrap();
        assert!(mesh.stats().is_watertight);
        let v = mesh.vertices();
        let volume: f64 = mesh
            .faces()
            .iter()
            .map(|&[a, b, c]| v[a as usize].dot(v[b as usize].cross(v[c as usize])) / 6.0)
            .sum();
        assert!((volume - (100.0 - 8.0) * 3.0).abs() < 1e-9, "volume {volume}");
    }

    #[test]
    fn brep_union_all_merges_overlapping_clusters_and_keeps_disjoint_separate() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    {
                        "id": "boxes",
                        "op": "brep_box",
                        "inputs": {
                            "center": [[0.0, 0.0, 1.0], [1.2, 0.1, 1.05], [0.0, 10.0, 1.0]],
                            "size_x": [2.0, 2.0, 2.0],
                            "size_y": [2.0, 1.6, 2.0],
                            "size_z": [2.0, 1.7, 2.0]
                        }
                    },
                    { "id": "merged", "op": "brep_union_all" }
                ],
                "wires": [
                    { "from": "boxes.brep", "to": "merged.breps" }
                ],
                "outputs": ["merged.breps"]
            }"#,
        )
        .unwrap();

        let (report, _) = validate(&doc, &default_registry());
        assert!(report.valid, "{:?}", report.issues);

        let out = evaluate(&doc, &default_registry()).unwrap();
        let breps = out.collect_breps().unwrap();
        assert_eq!(breps.len(), 2);
        for (i, b) in breps.iter().enumerate() {
            assert_eq!(b.stats().shell_count, 1, "solid {i} shell count");
            assert!(
                b.to_mesh(0.05).unwrap().stats().is_watertight,
                "solid {i} should tessellate watertight"
            );
        }

        let mesh = out.collect_merged_mesh().unwrap();
        assert!(mesh.stats().is_watertight);
        let v = mesh.vertices();
        let volume: f64 = mesh
            .faces()
            .iter()
            .map(|&[a, b, c]| v[a as usize].dot(v[b as usize].cross(v[c as usize])) / 6.0)
            .sum();
        let expected = (8.0 + 2.0 * 1.6 * 1.7 - 0.8 * 1.6 * 1.7) + 8.0;
        assert!((volume - expected).abs() < 1e-6, "got {volume}, expected {expected}");
    }

    #[test]
    fn brep_union_all_merges_three_strut_pipe_joint_into_one_solid() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    {
                        "id": "struts",
                        "op": "line",
                        "inputs": {
                            "start": [0.0, 0.0, 0.0],
                            "end": [[4.0, 0.0, 0.0], [0.0, 4.0, 0.0], [0.0, 0.0, 4.0]]
                        }
                    },
                    {
                        "id": "pipes",
                        "op": "brep_pipe",
                        "inputs": { "radius": 1.2, "node_radius": 1.6 }
                    },
                    { "id": "joint", "op": "brep_union_all" }
                ],
                "wires": [
                    { "from": "struts.curve", "to": "pipes.curves" },
                    { "from": "pipes.breps", "to": "joint.breps" }
                ],
                "outputs": ["joint.breps"]
            }"#,
        )
        .unwrap();

        let (report, _) = validate(&doc, &default_registry());
        assert!(report.valid, "{:?}", report.issues);

        let out = evaluate(&doc, &default_registry()).unwrap();
        let breps = out.collect_breps().unwrap();
        assert_eq!(breps.len(), 1);
        assert_eq!(breps[0].stats().shell_count, 1);
        let mesh = breps[0].to_mesh(0.05).unwrap();
        assert!(mesh.stats().is_watertight);
        let v = mesh.vertices();
        let volume: f64 = mesh
            .faces()
            .iter()
            .map(|&[a, b, c]| v[a as usize].dot(v[b as usize].cross(v[c as usize])) / 6.0)
            .sum();
        assert!(volume > 50.0 && volume < 130.0, "unexpected pipe joint volume {volume}");
    }

    #[test]
    fn brep_pipe_merge_builds_single_watertight_solid_for_tripod_and_triangle() {
        let make_doc = |merge: bool| -> GraphDoc {
            serde_json::from_str(&format!(
                r#"{{
                    "nodes": [
                        {{
                            "id": "struts",
                            "op": "line",
                            "inputs": {{
                                "start": [
                                    [0.0, 0.0, 4.0],
                                    [0.0, 0.0, 4.0],
                                    [0.0, 0.0, 4.0],
                                    [4.0, 0.0, 0.0],
                                    [-2.0, 3.5, 0.0],
                                    [-2.0, -3.5, 0.0]
                                ],
                                "end": [
                                    [4.0, 0.0, 0.0],
                                    [-2.0, 3.5, 0.0],
                                    [-2.0, -3.5, 0.0],
                                    [-2.0, 3.5, 0.0],
                                    [-2.0, -3.5, 0.0],
                                    [4.0, 0.0, 0.0]
                                ]
                            }}
                        }},
                        {{
                            "id": "pipes",
                            "op": "brep_pipe",
                            "inputs": {{
                                "radius": 0.4,
                                "node_radius": 0.6,
                                "merge": {merge}
                            }}
                        }}
                    ],
                    "wires": [
                        {{ "from": "struts.curve", "to": "pipes.curves" }}
                    ],
                    "outputs": ["pipes.breps"]
                }}"#
            ))
            .unwrap()
        };

        let unmerged_doc = make_doc(false);
        let (unmerged_report, _) = validate(&unmerged_doc, &default_registry());
        assert!(unmerged_report.valid, "{:?}", unmerged_report.issues);
        let unmerged_out = evaluate(&unmerged_doc, &default_registry()).unwrap();
        let unmerged_breps = unmerged_out.collect_breps().unwrap();
        assert_eq!(unmerged_breps.len(), 10, "expected 6 struts + 4 node spheres");

        let merged_doc = make_doc(true);
        let (merged_report, _) = validate(&merged_doc, &default_registry());
        assert!(merged_report.valid, "{:?}", merged_report.issues);
        let merged_out = evaluate(&merged_doc, &default_registry()).unwrap();
        let merged_breps = merged_out.collect_breps().unwrap();
        assert_eq!(merged_breps.len(), 1);
        assert_eq!(merged_breps[0].stats().shell_count, 1);
        let mesh = merged_breps[0].to_mesh(0.05).unwrap();
        assert!(mesh.stats().is_watertight);
    }

    #[test]
    fn brep_pipe_merge_rejects_equal_node_and_strut_radius_without_panic() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    {
                        "id": "struts",
                        "op": "line",
                        "inputs": {
                            "start": [0.0, 0.0, 0.0],
                            "end": [4.0, 0.0, 0.0]
                        }
                    },
                    {
                        "id": "pipes",
                        "op": "brep_pipe",
                        "inputs": {
                            "radius": 0.5,
                            "node_radius": 0.5,
                            "merge": true
                        }
                    }
                ],
                "wires": [
                    { "from": "struts.curve", "to": "pipes.curves" }
                ],
                "outputs": ["pipes.breps"]
            }"#,
        )
        .unwrap();

        let (report, _) = validate(&doc, &default_registry());
        assert!(report.valid, "{:?}", report.issues);
        let err = evaluate(&doc, &default_registry()).unwrap_err().to_string();
        assert!(err.contains("node_radius > radius"), "{err}");
    }

    #[test]
    fn omitted_outputs_falls_back_to_sink_nodes_consistently() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "name": "implicit_sink",
                "nodes": [
                    { "id": "b", "op": "box", "inputs": { "size_x": 2.0, "size_y": 2.0, "size_z": 2.0 } },
                    { "id": "moved", "op": "move_mesh", "inputs": { "vector": [1.0, 0.0, 0.0] } }
                ],
                "wires": [
                    { "from": "b.mesh", "to": "moved.mesh" }
                ]
            }"#,
        )
        .unwrap();

        let out = evaluate(&doc, &default_registry()).unwrap();
        let report = out.inspection_report(&doc);
        assert_eq!(report.outputs.len(), 1);
        assert_eq!(report.outputs[0].endpoint, "moved.mesh");
        let mesh = out.collect_merged_mesh().unwrap();
        assert_eq!(mesh.faces().len(), 12);
        assert!((mesh.bbox().unwrap().center()[0] - 1.0).abs() < 1e-9);
    }

    #[test]
    fn evaluates_only_the_nodes_declared_outputs_need() {
        // `boom` overflows when it runs, and nothing in `outputs` depends on it.
        let graph = |outputs: &str| {
            serde_json::from_str::<GraphDoc>(&format!(
                r#"{{
                    "nodes": [
                        {{ "id": "b", "op": "box", "inputs": {{ "size_x": 2.0, "size_y": 2.0, "size_z": 2.0 }} }},
                        {{ "id": "moved", "op": "move_mesh", "inputs": {{ "vector": [1.0, 0.0, 0.0] }} }},
                        {{ "id": "boom", "op": "math_mul", "inputs": {{ "a": 1e308, "b": 10.0 }} }}
                    ],
                    "wires": [{{ "from": "b.mesh", "to": "moved.mesh" }}],
                    "outputs": {outputs}
                }}"#
            ))
            .unwrap()
        };
        let reg = default_registry();

        let doc = graph(r#"["moved.mesh"]"#);
        let out = evaluate(&doc, &reg).unwrap();
        assert_eq!(out.eval_order, ["b", "moved"]);
        assert_eq!(out.skipped_nodes, ["boom"]);
        assert!(!out.values.contains_key(&("boom".to_string(), "result".to_string())));
        let report = serde_json::to_value(out.inspection_report(&doc)).unwrap();
        assert_eq!(report["skipped_nodes"], serde_json::json!(["boom"]));

        // Asking for its output (or omitting `outputs`) runs it, and the overflow is reported.
        assert!(evaluate(&graph(r#"["moved.mesh", "boom.result"]"#), &reg).is_err());
        assert!(evaluate(&graph("[]"), &reg).is_err());
    }

    #[test]
    fn line_struts_feed_multipipe_with_one_radius_per_curve() {
        let graph = |radius: &str| {
            serde_json::from_str::<GraphDoc>(&format!(
                r#"{{
                    "nodes": [
                        {{ "id": "struts", "op": "line", "inputs": {{
                            "start": [[0, 0, 0], [0, 0, 0], [0, 0, 0]],
                            "end": [[4, 0, 0], [0, 4, 0], [0, 0, 4]] }} }},
                        {{ "id": "pipes", "op": "multipipe", "inputs": {{
                            "radius": {radius}, "blend": 0.2, "voxel_size": 0.05, "smooth_iters": 0 }} }}
                    ],
                    "wires": [{{ "from": "struts.curve", "to": "pipes.curves" }}],
                    "outputs": ["pipes.mesh"]
                }}"#
            ))
            .unwrap()
        };
        let reg = default_registry();

        let out = evaluate(&graph("[0.3, 0.6, 0.9]"), &reg).unwrap();
        let mesh = out.collect_merged_mesh().unwrap();
        assert!(mesh.stats().is_watertight);
        let bbox = mesh.bbox().unwrap();
        // Each strut keeps its own radius: x strut 0.3, y strut 0.6, z strut 0.9.
        let near = |got: f64, want: f64| (got - want).abs() < 0.06;
        assert!(near(bbox.max[0], 4.3), "x strut ends at {}", bbox.max[0]);
        assert!(near(bbox.max[1], 4.6), "y strut ends at {}", bbox.max[1]);
        assert!(near(bbox.max[2], 4.9), "z strut ends at {}", bbox.max[2]);

        // One radius still thickens every curve; a list of the wrong length is an error.
        assert!(evaluate(&graph("0.3"), &reg).is_ok());
        let err = evaluate(&graph("[0.3, 0.6]"), &reg).unwrap_err().to_string();
        assert!(err.contains("2 values for 3 curves"), "{err}");

        // A zero-length line is reported instead of silently vanishing from the truss.
        let zero: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "l", "op": "line", "inputs": { "start": [1, 2, 3], "end": [1, 2, 3] } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&zero, &reg).is_err());
    }

    #[test]
    fn guards_against_huge_series_and_float_overflow() {
        let reg = default_registry();
        let huge: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "s", "op": "series", "inputs": { "count": 50000000 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&huge, &reg).is_err());

        let overflow: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "m", "op": "math_mul", "inputs": { "a": 1e308, "b": 10.0 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&overflow, &reg).is_err());
    }

    #[test]
    fn remap_rejects_non_finite_results() {
        let reg = default_registry();
        // The target range overflows to infinity, so the first value would be NaN.
        let wide_target: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "r", "op": "remap", "inputs": { "values": [0, 1, 2], "target_min": -1e308, "target_max": 1e308 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&wide_target, &reg).is_err());

        // The source range overflows to infinity, so the values would come out 0, 0, NaN.
        let wide_source: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "r", "op": "remap", "inputs": { "values": [-1e308, 0, 1e308] } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&wide_source, &reg).is_err());

        let ok: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "r", "op": "remap", "inputs": { "values": [0, 5, 10], "target_min": 0, "target_max": 1 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&ok, &reg).is_ok());
    }

    #[test]
    fn point_nodes_reject_non_finite_results() {
        let reg = default_registry();
        let offset: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "o", "op": "point_offset", "inputs": { "point": [1e308, 0, 0], "vector": [1e308, 0, 0] } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&offset, &reg).is_err());

        let distance: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "d", "op": "distance", "inputs": { "a": [1e308, 0, 0], "b": [-1e308, 0, 0] } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&distance, &reg).is_err());

        let ok: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "d", "op": "distance", "inputs": { "a": [3, 4, 0] } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&ok, &reg).is_ok());
    }

    #[test]
    fn grid_2d_rejects_non_finite_points() {
        let reg = default_registry();
        // Finite origin and spacing, but origin + ix * spacing overflows to infinity.
        let overflow_x: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "g", "op": "grid_2d", "inputs": { "origin": [1e308, 0, 0], "count_x": 2, "count_y": 1, "spacing_x": 1e308 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&overflow_x, &reg).is_err());

        let overflow_y: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "g", "op": "grid_2d", "inputs": { "origin": [0, -1e308, 0], "count_x": 1, "count_y": 3, "spacing_y": -1e308 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&overflow_y, &reg).is_err());

        let ok: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "g", "op": "grid_2d", "inputs": { "count_x": 3, "count_y": 2 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&ok, &reg).is_ok());
    }

    #[test]
    fn huge_counts_return_errors_instead_of_aborting() {
        let reg = default_registry();
        // Each of these used to request terabytes of memory and abort the process.
        let too_big = [
            r#"{ "nodes": [{ "id": "n", "op": "polygon", "inputs": { "sides": 1000000000000 } }] }"#,
            r#"{ "nodes": [{ "id": "n", "op": "cylinder", "inputs": { "segments": 1000000000000 } }] }"#,
            r#"{ "nodes": [{ "id": "n", "op": "sphere", "inputs": { "u_segments": 100000, "v_segments": 100000 } }] }"#,
            r#"{ "nodes": [{ "id": "n", "op": "sphere", "inputs": { "u_segments": 1000000000000, "v_segments": 2 } }] }"#,
            r#"{ "nodes": [{ "id": "n", "op": "space_truss_dish", "inputs": { "bays_x": 100000, "bays_y": 100000 } }] }"#,
            r#"{ "nodes": [
                { "id": "p", "op": "series", "inputs": { "count": 4 } },
                { "id": "pts", "op": "point" },
                { "id": "c", "op": "bezier_curve", "inputs": { "segments": 1000000000000 } }
            ], "wires": [
                { "from": "p.values", "to": "pts.x" },
                { "from": "pts.point", "to": "c.points" }
            ] }"#,
            r#"{ "nodes": [
                { "id": "p", "op": "series", "inputs": { "count": 4 } },
                { "id": "pts", "op": "point" },
                { "id": "c", "op": "bspline_curve", "inputs": { "segments": 1000000000000 } }
            ], "wires": [
                { "from": "p.values", "to": "pts.x" },
                { "from": "pts.point", "to": "c.points" }
            ] }"#,
        ];
        for json in too_big {
            let doc: GraphDoc = serde_json::from_str(json).unwrap();
            let err = evaluate(&doc, &reg).err().unwrap_or_else(|| panic!("expected error for {json}"));
            assert!(err.to_string().contains("safety limit") || err.to_string().contains("overflowed"), "{err}");
        }

        let ok: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "n", "op": "sphere", "inputs": { "u_segments": 24, "v_segments": 16 } }] }"#,
        )
        .unwrap();
        assert!(evaluate(&ok, &reg).is_ok());
    }

    #[test]
    fn space_truss_dish_limit_counts_struts_not_bays() {
        // 354 x 354 is only 125,316 bays, but they build 8 struts each.
        let err = run(
            r#"{ "nodes": [{ "id": "n", "op": "space_truss_dish", "inputs": { "bays_x": 354, "bays_y": 354 } }] }"#,
        )
        .unwrap_err()
        .to_string();
        assert!(err.contains("strut count (1002528) exceeds safety limit"), "{err}");
    }

    #[test]
    fn merge_lists_keeps_other_list_when_one_side_has_no_branches() {
        let reg = default_registry();
        // `graft` of an empty series has no branches at all.
        for (a_port, b_port) in [("m.a", "m.b"), ("m.b", "m.a")] {
            let json = format!(
                r#"{{
                    "nodes": [
                        {{ "id": "empty", "op": "series", "inputs": {{ "count": 0 }} }},
                        {{ "id": "g", "op": "graft" }},
                        {{ "id": "full", "op": "series", "inputs": {{ "start": 0.0, "step": 1.0, "count": 3 }} }},
                        {{ "id": "m", "op": "merge_lists" }}
                    ],
                    "wires": [
                        {{ "from": "empty.values", "to": "g.data" }},
                        {{ "from": "g.data", "to": "{a_port}" }},
                        {{ "from": "full.values", "to": "{b_port}" }}
                    ],
                    "outputs": ["m.list"]
                }}"#
            );
            let doc: GraphDoc = serde_json::from_str(&json).unwrap();
            let out = evaluate(&doc, &reg).unwrap();
            assert_eq!(out.outputs.len(), 1);
            assert_eq!(out.outputs[0].1.item_count(), 3, "empty side wired to {a_port}");
        }
    }

    fn run(json: &str) -> Result<EvalOutput> {
        let doc: GraphDoc = serde_json::from_str(json).unwrap();
        evaluate(&doc, &default_registry())
    }

    fn values(out: &EvalOutput, node: &str, port: &str) -> Vec<Value> {
        out.values[&(node.to_string(), port.to_string())]
            .iter_items()
            .cloned()
            .collect()
    }

    fn numbers(out: &EvalOutput, node: &str, port: &str) -> Vec<f64> {
        values(out, node, port).iter().map(|v| v.as_number().unwrap()).collect()
    }

    #[test]
    fn math_nodes_compute_and_guard_their_domains() {
        let out = run(
            r#"{ "nodes": [
                { "id": "x", "op": "series", "inputs": { "start": -2.0, "count": 5 } },
                { "id": "sub", "op": "math_sub", "inputs": { "b": 10.0 } },
                { "id": "div", "op": "math_div", "inputs": { "b": 4.0 } },
                { "id": "mod", "op": "math_mod", "inputs": { "b": 3.0 } },
                { "id": "pow", "op": "math_pow" },
                { "id": "abs", "op": "math_abs" },
                { "id": "min", "op": "math_min", "inputs": { "b": 0.0 } },
                { "id": "max", "op": "math_max", "inputs": { "b": 0.0 } }
            ], "wires": [
                { "from": "x.values", "to": "sub.a" },
                { "from": "x.values", "to": "div.a" },
                { "from": "x.values", "to": "mod.a" },
                { "from": "x.values", "to": "pow.base" },
                { "from": "x.values", "to": "abs.value" },
                { "from": "x.values", "to": "min.a" },
                { "from": "x.values", "to": "max.a" }
            ] }"#,
        )
        .unwrap();
        assert_eq!(numbers(&out, "sub", "result"), [-12.0, -11.0, -10.0, -9.0, -8.0]);
        assert_eq!(numbers(&out, "div", "result"), [-0.5, -0.25, 0.0, 0.25, 0.5]);
        assert_eq!(numbers(&out, "mod", "result"), [1.0, 2.0, 0.0, 1.0, 2.0]);
        assert_eq!(numbers(&out, "pow", "result"), [4.0, 1.0, 0.0, 1.0, 4.0]);
        assert_eq!(numbers(&out, "abs", "result"), [2.0, 1.0, 0.0, 1.0, 2.0]);
        assert_eq!(numbers(&out, "min", "result"), [-2.0, -1.0, 0.0, 0.0, 0.0]);
        assert_eq!(numbers(&out, "max", "result"), [0.0, 0.0, 0.0, 1.0, 2.0]);

        let div_zero = run(r#"{ "nodes": [{ "id": "d", "op": "math_div", "inputs": { "a": 1.0, "b": 0.0 } }] }"#);
        assert!(div_zero.unwrap_err().to_string().contains("divide"));
        assert!(run(r#"{ "nodes": [{ "id": "m", "op": "math_mod", "inputs": { "a": 1.0, "b": 0.0 } }] }"#).is_err());
        // Square root of a negative number is not finite.
        assert!(run(r#"{ "nodes": [{ "id": "p", "op": "math_pow", "inputs": { "base": -4.0, "exponent": 0.5 } }] }"#).is_err());
        assert!(run(r#"{ "nodes": [{ "id": "p", "op": "math_pow", "inputs": { "base": 1e200, "exponent": 2.0 } }] }"#).is_err());
    }

    #[test]
    fn math_mod_wraps_round_off_below_zero_to_zero() {
        let out = run(
            r#"{ "nodes": [
                { "id": "residue", "op": "math_sub", "inputs": { "a": 0.3, "b": 0.30000000000000004 } },
                { "id": "mod", "op": "math_mod", "inputs": { "b": 4.0 } },
                { "id": "angle", "op": "math_mod", "inputs": { "a": -1e-14, "b": 360.0 } }
            ], "wires": [
                { "from": "residue.result", "to": "mod.a" }
            ] }"#,
        )
        .unwrap();
        assert_eq!(numbers(&out, "mod", "result"), [0.0]);
        assert_eq!(numbers(&out, "angle", "result"), [0.0]);
    }

    #[test]
    fn comparisons_and_gates_produce_booleans() {
        let out = run(r#"{ "nodes": [
                { "id": "x", "op": "series", "inputs": { "count": 5 } },
                { "id": "gt", "op": "greater_than", "inputs": { "b": 2.0 } },
                { "id": "ge", "op": "greater_than", "inputs": { "b": 2.0, "or_equal": true } },
                { "id": "lt", "op": "less_than", "inputs": { "b": 2.0 } },
                { "id": "le", "op": "less_than", "inputs": { "b": 2.0, "or_equal": true } },
                { "id": "eq", "op": "equals", "inputs": { "b": 2.0000000001 } },
                { "id": "and", "op": "logic_and" },
                { "id": "or", "op": "logic_or" },
                { "id": "not", "op": "logic_not" }
            ], "wires": [
                { "from": "x.values", "to": "gt.a" },
                { "from": "x.values", "to": "ge.a" },
                { "from": "x.values", "to": "lt.a" },
                { "from": "x.values", "to": "le.a" },
                { "from": "x.values", "to": "eq.a" },
                { "from": "ge.result", "to": "and.a" },
                { "from": "le.result", "to": "and.b" },
                { "from": "gt.result", "to": "or.a" },
                { "from": "lt.result", "to": "or.b" },
                { "from": "or.result", "to": "not.value" }
            ] }"#)
        .unwrap();
        let bools = |node: &str| -> Vec<bool> {
            values(&out, node, "result").iter().map(|v| v.as_bool().unwrap()).collect()
        };
        // x = [0, 1, 2, 3, 4]
        assert_eq!(bools("gt"), [false, false, false, true, true]);
        assert_eq!(bools("ge"), [false, false, true, true, true]);
        assert_eq!(bools("lt"), [true, true, false, false, false]);
        assert_eq!(bools("le"), [true, true, true, false, false]);
        assert_eq!(bools("eq"), [false, false, true, false, false]);
        assert_eq!(bools("and"), [false, false, true, false, false]);
        assert_eq!(bools("not"), [false, false, true, false, false]);

        let negative_tol = run(r#"{ "nodes": [{ "id": "e", "op": "equals", "inputs": { "a": 1.0, "tolerance": -1.0 } }] }"#);
        assert!(negative_tol.is_err());
    }

    #[test]
    fn if_else_and_dispatch_choose_between_branches() {
        let out = run(
            r#"{ "nodes": [
                { "id": "x", "op": "series", "inputs": { "count": 5 } },
                { "id": "big", "op": "greater_than", "inputs": { "b": 2.0 } },
                { "id": "pick", "op": "if_else", "inputs": { "if_false": -1.0 } },
                { "id": "split", "op": "dispatch" },
                { "id": "alt", "op": "dispatch" }
            ], "wires": [
                { "from": "x.values", "to": "big.a" },
                { "from": "big.result", "to": "pick.condition" },
                { "from": "x.values", "to": "pick.if_true" },
                { "from": "x.values", "to": "split.values" },
                { "from": "big.result", "to": "split.pattern" },
                { "from": "x.values", "to": "alt.values" }
            ] }"#,
        )
        .unwrap();
        assert_eq!(numbers(&out, "pick", "result"), [-1.0, -1.0, -1.0, 3.0, 4.0]);
        assert_eq!(numbers(&out, "split", "a"), [3.0, 4.0]);
        assert_eq!(numbers(&out, "split", "b"), [0.0, 1.0, 2.0]);
        // Default pattern [true, false] repeats: alternate items.
        assert_eq!(numbers(&out, "alt", "a"), [0.0, 2.0, 4.0]);
        assert_eq!(numbers(&out, "alt", "b"), [1.0, 3.0]);

        // A number wired into a true/false port is caught before evaluation.
        let doc: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [
                { "id": "x", "op": "series" },
                { "id": "pick", "op": "if_else", "inputs": { "if_true": 1.0, "if_false": 0.0 } }
            ], "wires": [{ "from": "x.values", "to": "pick.condition" }] }"#,
        )
        .unwrap();
        let (report, _) = validate(&doc, &default_registry());
        assert!(report.issues.iter().any(|i| i.code == "TYPE_MISMATCH"));
    }

    #[test]
    fn curve_nodes_divide_measure_and_find_closest_points() {
        let out = run(
            r#"{ "nodes": [
                { "id": "sq", "op": "rectangle", "inputs": { "center": [0.5, 0.5, 0], "width": 1.0, "depth": 1.0 } },
                { "id": "len", "op": "curve_length" },
                { "id": "div", "op": "divide_curve", "inputs": { "count": 8 } },
                { "id": "mid", "op": "point_on_curve", "inputs": { "t": 0.5 } },
                { "id": "near", "op": "curve_closest_point", "inputs": { "point": [[0.25, -3, 0], [2, 0.5, 0]] } }
            ], "wires": [
                { "from": "sq.curve", "to": "len.curve" },
                { "from": "sq.curve", "to": "div.curve" },
                { "from": "sq.curve", "to": "mid.curve" },
                { "from": "sq.curve", "to": "near.curve" }
            ] }"#,
        )
        .unwrap();
        assert!((numbers(&out, "len", "length")[0] - 4.0).abs() < 1e-12);

        // Closed square, 8 segments: 8 points (start not repeated), t = k / 8.
        let pts = values(&out, "div", "points");
        assert_eq!(pts.len(), 8);
        assert_eq!(pts[0].as_point().unwrap(), glam::DVec3::new(0.0, 0.0, 0.0));
        assert!(pts[1].as_point().unwrap().distance(glam::DVec3::new(0.5, 0.0, 0.0)) < 1e-12);
        let ts = numbers(&out, "div", "t");
        assert_eq!(ts.len(), 8);
        assert!((ts[3] - 0.375).abs() < 1e-12);

        let mid = values(&out, "mid", "point")[0].as_point().unwrap();
        assert!(mid.distance(glam::DVec3::new(1.0, 1.0, 0.0)) < 1e-12);

        let near_pts = values(&out, "near", "point");
        assert!(near_pts[0].as_point().unwrap().distance(glam::DVec3::new(0.25, 0.0, 0.0)) < 1e-12);
        assert!(near_pts[1].as_point().unwrap().distance(glam::DVec3::new(1.0, 0.5, 0.0)) < 1e-12);
        assert_eq!(numbers(&out, "near", "distance"), [3.0, 1.0]);
        let near_t = numbers(&out, "near", "t");
        assert!((near_t[0] - 0.0625).abs() < 1e-12);
        assert!((near_t[1] - 0.375).abs() < 1e-12);

        let bad_t = r#"{ "nodes": [
            { "id": "l", "op": "line", "inputs": { "start": [0, 0, 0], "end": [1, 0, 0] } },
            { "id": "p", "op": "point_on_curve", "inputs": { "t": 1.5 } }
        ], "wires": [{ "from": "l.curve", "to": "p.curve" }] }"#;
        assert!(run(bad_t).is_err());
        let zero_count = r#"{ "nodes": [
            { "id": "l", "op": "line", "inputs": { "start": [0, 0, 0], "end": [1, 0, 0] } },
            { "id": "d", "op": "divide_curve", "inputs": { "count": 0 } }
        ], "wires": [{ "from": "l.curve", "to": "d.curve" }] }"#;
        assert!(run(zero_count).is_err());
    }

    #[test]
    fn divide_curve_puts_each_curve_in_its_own_branch() {
        let out = run(
            r#"{ "nodes": [
                { "id": "l", "op": "line", "inputs": { "start": [[0, 0, 0], [0, 1, 0]], "end": [[4, 0, 0], [4, 1, 0]] } },
                { "id": "d", "op": "divide_curve", "inputs": { "count": 4 } }
            ], "wires": [{ "from": "l.curve", "to": "d.curve" }] }"#,
        )
        .unwrap();
        for port in ["points", "t"] {
            let tree = &out.values[&("d".to_string(), port.to_string())];
            assert_eq!(tree.branch_count(), 2, "{port}");
            assert_eq!(tree.item_count(), 10, "{port}");
        }
        assert_eq!(numbers(&out, "d", "t")[..5], [0.0, 0.25, 0.5, 0.75, 1.0]);
    }

    #[test]
    fn overflowing_outputs_are_errors_not_nulls() {
        // A near-zero section makes the displacements overflow to infinity; before, the run
        // reported success with `null` results.
        let err = run(r#"{
            "nodes": [
                { "id": "bars", "op": "line", "inputs": {
                    "start": [[-1000, 0, 0], [1000, 0, 0]],
                    "end": [[0, 0, 1000], [0, 0, 1000]] } },
                { "id": "fe", "op": "truss_analysis", "inputs": {
                    "supports": [[-1000, 0, 0], [1000, 0, 0]],
                    "load_points": [[0, 0, 1000]],
                    "loads_kn": [0, 0, -10],
                    "area_mm2": 1e-300,
                    "model_unit_m": 0.001 } }
            ],
            "wires": [{ "from": "bars.curve", "to": "fe.elements" }],
            "outputs": ["fe.max_displacement_mm"]
        }"#)
        .unwrap_err()
        .to_string();
        assert!(err.contains("node 'fe'") && err.contains("NaN or infinite"), "{err}");
    }

    /// An operation that panics, standing in for a bug in a geometry kernel. (The CAD kernel used
    /// to panic on an extrusion by 1e300; B-Rep inputs that large are now refused up front.)
    struct PanickingOp;

    impl crate::registry::NodeOp for PanickingOp {
        fn meta(&self) -> NodeMeta {
            NodeMeta {
                op: "test_panic".into(),
                category: "test".into(),
                description: "Panics.".into(),
                inputs: Vec::new(),
                outputs: vec![crate::registry::OutputPortSpec {
                    name: "value".into(),
                    value_type: algo_core::ValueType::Number,
                    description: String::new(),
                }],
            }
        }

        fn eval(
            &self,
            _inputs: &BTreeMap<String, DataTree<Value>>,
        ) -> std::result::Result<BTreeMap<String, DataTree<Value>>, algo_core::CoreError> {
            panic!("a geometry kernel bug");
        }
    }

    #[test]
    fn a_panicking_operation_is_an_error_on_its_node() {
        // The evaluator reports a panic instead of crashing the process (the MCP server or the
        // preview window with it).
        let mut registry = default_registry();
        registry.register(PanickingOp);
        let doc: GraphDoc = serde_json::from_str(
            r#"{ "nodes": [{ "id": "b", "op": "test_panic" }], "wires": [], "outputs": ["b.value"] }"#,
        )
        .unwrap();
        let err = evaluate(&doc, &registry).unwrap_err().to_string();
        assert!(err.contains("node 'b'") && err.contains("failed unexpectedly"), "{err}");
    }

    #[test]
    fn truss_analysis_matches_hand_calculation_in_mm() {
        // Two-bar V truss in millimetres: supports 2000 mm apart, apex 1000 mm up (θ = 45°),
        // A = 100 mm², E = 200 GPa, 10 kN down at the apex.
        // Hand calculation: N = -P / (2 sin θ) = -7.071 kN, σ = N / A = -70.71 MPa,
        // apex deflection δ = P L / (2 E A sin² θ) = 0.7071 mm, each support takes 5 kN up.
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "bars", "op": "line", "inputs": {
                        "start": [[-1000, 0, 0], [1000, 0, 0]],
                        "end": [[0, 0, 1000], [0, 0, 1000]] } },
                    { "id": "fe", "op": "truss_analysis", "inputs": {
                        "supports": [[-1000, 0, 0], [1000, 0, 0]],
                        "load_points": [[0, 0, 1000]],
                        "loads_kn": [0, 0, -10],
                        "area_mm2": 100,
                        "e_modulus_mpa": 200000,
                        "model_unit_m": 0.001 } }
                ],
                "wires": [{ "from": "bars.curve", "to": "fe.elements" }],
                "outputs": ["fe.axial_force_kn", "fe.stress_mpa", "fe.max_displacement_mm",
                            "fe.reactions_kn", "fe.utilization", "fe.mass_kg", "fe.mesh"]
            }"#,
        )
        .unwrap();
        let out = evaluate(&doc, &default_registry()).unwrap();
        let get = |ep: &str| -> Vec<Value> {
            out.outputs.iter().find(|(e, _)| e == ep).unwrap().1.iter_items().cloned().collect()
        };
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 * b.abs();
        let n = -10.0 / (2.0 * std::f64::consts::FRAC_1_SQRT_2);
        for v in get("fe.axial_force_kn") {
            assert!(close(v.as_number().unwrap(), n));
        }
        for v in get("fe.stress_mpa") {
            assert!(close(v.as_number().unwrap(), n * 1e3 / 100.0));
        }
        let delta = 10_000.0 * 2f64.sqrt() * 1000.0 / (2.0 * 200_000.0 * 100.0 * 0.5);
        assert!(close(get("fe.max_displacement_mm")[0].as_number().unwrap(), delta));
        for r in get("fe.reactions_kn") {
            assert!(close(r.as_vector().unwrap().z, 5.0));
        }
        assert!(close(get("fe.utilization")[0].as_number().unwrap(), -n * 10.0 / 235.0));
        // Two bars of sqrt(2) m, 100 mm², steel 7850 kg/m³.
        assert!(close(get("fe.mass_kg")[0].as_number().unwrap(), 2.0 * 2f64.sqrt() * 1e-4 * 7850.0));

        let report = out.inspection_report(&doc);
        let forces = report.outputs.iter().find(|o| o.endpoint == "fe.axial_force_kn").unwrap();
        assert_eq!(forces.values.as_ref().unwrap().len(), 2);
        assert!(forces.number_range.is_some());
        let mesh = report.outputs.iter().find(|o| o.endpoint == "fe.mesh").unwrap();
        assert!(mesh.values.is_none() && mesh.combined_mesh_stats.is_some());
    }

    #[test]
    fn truss_analysis_reports_mechanisms() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "frame", "op": "polyline", "inputs": {
                        "points": [[0, 0, 0], [0, 0, 1], [1, 0, 1], [1, 0, 0]] } },
                    { "id": "fe", "op": "truss_analysis", "inputs": {
                        "supports": [[0, 0, 0], [1, 0, 0]],
                        "load_points": [[0, 0, 1]], "loads_kn": [1, 0, 0], "area_mm2": 100 } }
                ],
                "wires": [{ "from": "frame.curve", "to": "fe.elements" }],
                "outputs": ["fe.axial_force_kn"]
            }"#,
        )
        .unwrap();
        let err = evaluate(&doc, &default_registry()).unwrap_err().to_string();
        assert!(err.contains("mechanism"), "{err}");
    }

    #[test]
    fn truss_analysis_rejects_loads_without_load_points() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "bars", "op": "line", "inputs": {
                        "start": [[-1000, 0, 0], [1000, 0, 0]],
                        "end": [[0, 0, 1000], [0, 0, 1000]] } },
                    { "id": "fe", "op": "truss_analysis", "inputs": {
                        "supports": [[-1000, 0, 0], [1000, 0, 0]],
                        "loads_kn": [0, 0, -10], "area_mm2": 100, "model_unit_m": 0.001 } }
                ],
                "wires": [{ "from": "bars.curve", "to": "fe.elements" }],
                "outputs": ["fe.axial_force_kn"]
            }"#,
        )
        .unwrap();
        let err = evaluate(&doc, &default_registry()).unwrap_err().to_string();
        assert!(err.contains("load_points"), "{err}");
    }

    fn endpoint_values(out: &EvalOutput, ep: &str) -> Vec<Value> {
        out.outputs.iter().find(|(e, _)| e == ep).unwrap().1.iter_items().cloned().collect()
    }

    #[test]
    fn form_find_hangs_a_chain_symmetrically() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "chain", "op": "polyline", "inputs": { "points": [
                        [0, 0, 0], [1, 0, 0], [2, 0, 0], [3, 0, 0], [4, 0, 0], [5, 0, 0], [6, 0, 0]] } },
                    { "id": "ff", "op": "form_find", "inputs": {
                        "anchors": [[0, 0, 0], [6, 0, 0]], "load": [0, 0, -1], "strength": 50 } }
                ],
                "wires": [{ "from": "chain.curve", "to": "ff.curves" }],
                "outputs": ["ff.curves", "ff.edges", "ff.edge_lengths", "ff.points", "ff.converged"]
            }"#,
        )
        .unwrap();
        let out = evaluate(&doc, &default_registry()).unwrap();
        assert_eq!(endpoint_values(&out, "ff.converged"), vec![Value::Bool(true)]);
        assert_eq!(endpoint_values(&out, "ff.edges").len(), 6);
        assert_eq!(endpoint_values(&out, "ff.points").len(), 7);
        let curve = endpoint_values(&out, "ff.curves")[0].as_curve().unwrap().clone();
        let z: Vec<f64> = curve.points().iter().map(|p| p.z).collect();
        assert_eq!((z[0], z[6]), (0.0, 0.0));
        assert!(z[3] < -0.5, "{z:?}");
        for i in 0..7 {
            assert!((z[i] - z[6 - i]).abs() < 1e-6, "{z:?}");
        }
        // Springs stretch under load, the middle ones least (the chain's tension is lowest there).
        let lengths: Vec<f64> =
            endpoint_values(&out, "ff.edge_lengths").iter().map(|v| v.as_number().unwrap()).collect();
        assert!(lengths.iter().all(|&l| l > 1.0));
        assert!(lengths[0] > lengths[3]);
    }

    #[test]
    fn form_find_pushes_a_mesh_into_a_shell_that_truss_analysis_reads_as_compression() {
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "grid", "op": "mesh_plane", "inputs": { "width": 6, "depth": 6, "u_count": 6, "v_count": 6 } },
                    { "id": "edge", "op": "mesh_boundary_points", "inputs": {} },
                    { "id": "ff", "op": "form_find", "inputs": { "load": [0, 0, 1], "mesh_strength": 40 } },
                    { "id": "fe", "op": "truss_analysis", "inputs": { "loads_kn": [0, 0, -1], "area_mm2": 500 } }
                ],
                "wires": [
                    { "from": "grid.mesh", "to": "edge.meshes" },
                    { "from": "grid.mesh", "to": "ff.meshes" },
                    { "from": "edge.points", "to": "ff.anchors" },
                    { "from": "ff.edges", "to": "fe.elements" },
                    { "from": "ff.points", "to": "fe.load_points" },
                    { "from": "edge.points", "to": "fe.supports" }
                ],
                "outputs": ["edge.points", "ff.meshes", "ff.converged", "fe.axial_force_kn"]
            }"#,
        )
        .unwrap();
        let out = evaluate(&doc, &default_registry()).unwrap();
        assert_eq!(endpoint_values(&out, "edge.points").len(), 24);
        assert_eq!(endpoint_values(&out, "ff.converged"), vec![Value::Bool(true)]);
        let mesh = endpoint_values(&out, "ff.meshes")[0].as_mesh().unwrap().clone();
        assert_eq!(mesh.faces().len(), 72);
        let top = mesh.vertices().iter().map(|p| p.z).fold(f64::MIN, f64::max);
        assert!(top > 0.5, "the shell should rise, top z {top}");
        for v in mesh.vertices() {
            if v.x.abs() > 2.999 || v.y.abs() > 2.999 {
                assert_eq!(v.z, 0.0, "anchored boundary must not move: {v:?}");
            }
        }
        // The form found under an upward load carries the same load downward in compression.
        let forces: Vec<f64> =
            endpoint_values(&out, "fe.axial_force_kn").iter().map(|v| v.as_number().unwrap()).collect();
        let most_tension = forces.iter().copied().fold(f64::MIN, f64::max);
        let most_compression = forces.iter().copied().fold(f64::MAX, f64::min);
        assert!(most_compression < -1.0 && most_tension < 1e-6, "{most_compression} .. {most_tension}");
    }

    #[test]
    fn form_find_reports_input_mistakes() {
        let run = |inputs: &str| {
            let doc: GraphDoc = serde_json::from_str(&format!(
                r#"{{
                    "nodes": [
                        {{ "id": "bar", "op": "line", "inputs": {{ "start": [0, 0, 0], "end": [1, 0, 0] }} }},
                        {{ "id": "ff", "op": "form_find", "inputs": {inputs} }}
                    ],
                    "wires": [{{ "from": "bar.curve", "to": "ff.curves" }}],
                    "outputs": ["ff.points"]
                }}"#
            ))
            .unwrap();
            evaluate(&doc, &default_registry()).unwrap_err().to_string()
        };
        assert!(run(r#"{ "loads": [0, 0, -1] }"#).contains("load_points"));
        assert!(run(r#"{ "load": [0, 0, -1] }"#).contains("anchor"));
        assert!(run(r#"{ "anchors": [[3, 0, 0]] }"#).contains("anchor 0"));
        assert!(run(r#"{ "strength": [1, 2] }"#).contains("strength"));
        assert!(run(r#"{ "momentum": 1 }"#).contains("momentum"));
        assert!(run(r#"{ "angle_strength": 10, "angle_deg": 200 }"#).contains("180 degrees"));
        assert!(run(r#"{ "collision_radius": 0.1, "collision_strength": 0 }"#).contains("collision_strength"));
        assert!(run(r#"{ "pull_points": [[0, 0, 0], [1, 0, 0]], "pull_targets": [0, 0, 1] }"#)
            .contains("2 pull_points and 1 pull_targets"));
        assert!(run(r#"{ "pull_points": [[3, 0, 0]], "pull_targets": [[3, 0, 1]] }"#).contains("pull point 0"));
        assert!(run(r#"{ "start_from": [[0, 0, 0]] }"#).contains("start_from has 1 points"));
    }

    #[test]
    fn form_find_holds_pulled_points_and_goes_on_from_another_run() {
        use glam::DVec3;
        // Springs that pull to zero length share the line between their ends evenly.
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "net", "op": "polyline", "inputs": { "points": [[0, 0, 0], [1, 0, 0], [2, 0, 0]] } },
                    { "id": "flat", "op": "form_find", "inputs": { "rest_length_factor": 0, "anchors": [[0, 0, 0], [2, 0, 0]] } },
                    { "id": "up", "op": "form_find", "inputs": { "rest_length_factor": 0, "anchors": [[0, 0, 0], [2, 0, 0]],
                        "pull_points": [2, 0, 0], "pull_targets": [2, 0, 6] } }
                ],
                "wires": [
                    { "from": "net.curve", "to": "flat.curves" },
                    { "from": "net.curve", "to": "up.curves" },
                    { "from": "flat.points", "to": "up.start_from" }
                ],
                "outputs": ["up.points", "up.start_points", "flat.points"]
            }"#,
        )
        .unwrap();
        let out = evaluate(&doc, &default_registry()).unwrap();
        let points = |ep: &str| -> Vec<DVec3> { endpoint_values(&out, ep).iter().map(|v| v.as_point().unwrap()).collect() };
        let up = points("up.points");
        assert!(up[1].distance(DVec3::new(1.0, 0.0, 3.0)) < 1e-6, "{up:?}");
        assert_eq!(up[2], DVec3::new(2.0, 0.0, 6.0));
        assert_eq!(points("up.start_points"), [DVec3::ZERO, DVec3::X, DVec3::new(2.0, 0.0, 0.0)]);
    }

    #[test]
    fn form_find_reports_planarity_and_volumes() {
        let eval = |src: &str| {
            let doc: GraphDoc = serde_json::from_str(src).unwrap();
            evaluate(&doc, &default_registry()).unwrap()
        };
        let numbers = |out: &EvalOutput, ep: &str| -> Vec<f64> {
            endpoint_values(out, ep).iter().map(|v| v.as_number().unwrap()).collect()
        };
        // A panel outline must sit on the simulated points.
        let doc: GraphDoc = serde_json::from_str(
            r#"{
                "nodes": [
                    { "id": "bar", "op": "line", "inputs": { "start": [0, 0, 0], "end": [1, 0, 0] } },
                    { "id": "panel", "op": "polyline", "inputs": {
                        "points": [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]], "closed": true } },
                    { "id": "ff", "op": "form_find", "inputs": {} }
                ],
                "wires": [
                    { "from": "bar.curve", "to": "ff.curves" },
                    { "from": "panel.curve", "to": "ff.planar_faces" }
                ],
                "outputs": ["ff.points"]
            }"#,
        )
        .unwrap();
        let err = evaluate(&doc, &default_registry()).unwrap_err().to_string();
        assert!(err.contains("planar face 0"), "{err}");
        // Every panel of the planar vault ends within a millimetre of flat.
        let out = eval(include_str!("../../../examples/planar_panel_vault.json"));
        let planarity = numbers(&out, "relax.planarity");
        assert_eq!(planarity.len(), 64);
        assert!(planarity.iter().all(|&d| d < 1e-3), "{planarity:?}");
        // The pillow reaches its target volume.
        let out = eval(include_str!("../../../examples/inflated_pillow.json"));
        let volumes = numbers(&out, "inflate.volumes");
        assert_eq!(volumes.len(), 1);
        assert!((volumes[0] - 0.8).abs() < 0.02, "{volumes:?}");
        // The draped cloth never enters the ball.
        let out = eval(include_str!("../../../examples/cloth_drape.json"));
        let cloth = endpoint_values(&out, "drape.meshes")[0].as_mesh().unwrap().clone();
        assert!(cloth.vertices().iter().all(|p| p.length() > 0.8), "a cloth vertex is inside the ball");
    }

    #[test]
    fn form_finding_examples_converge() {
        for src in [
            include_str!("../../../examples/form_found_vault.json"),
            include_str!("../../../examples/form_found_shell.json"),
            include_str!("../../../examples/form_found_cushion.json"),
            include_str!("../../../examples/planar_panel_vault.json"),
            include_str!("../../../examples/inflated_pillow.json"),
            include_str!("../../../examples/cloth_drape.json"),
        ] {
            let doc: GraphDoc = serde_json::from_str(src).unwrap();
            let out = evaluate(&doc, &default_registry()).unwrap();
            let ep = format!("{}.converged", doc.nodes.iter().find(|n| n.op == "form_find").unwrap().id);
            assert_eq!(endpoint_values(&out, &ep), vec![Value::Bool(true)], "{:?}", doc.name);
        }
    }

    // ------------------------------------------------------------------------
    // Loops
    // ------------------------------------------------------------------------

    fn validation_codes(json: &str) -> Vec<&'static str> {
        let doc: GraphDoc = serde_json::from_str(json).unwrap();
        let (report, _) = validate(&doc, &default_registry());
        report.issues.iter().map(|i| i.code).collect()
    }

    #[test]
    fn loop_repeats_its_body_and_records_history() {
        let out = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": 1.0, "data_1": [7, 8], "iterations": 5 } },
                { "id": "add", "op": "math_add", "inputs": { "b": 1.0 } },
                { "id": "end", "op": "loop_end", "inputs": { "record": true } }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "add.a" },
                { "from": "add.result", "to": "end.data_0" }
            ],
            "outputs": ["end.data_0", "end.data_1", "end.iterations", "end.history_0", "add.result"]
        }"#)
        .unwrap();
        assert_eq!(numbers(&out, "end", "data_0"), vec![6.0]);
        // An unwired slot keeps its starting value.
        assert_eq!(values(&out, "end", "data_1"), vec![Value::Int(7), Value::Int(8)]);
        assert_eq!(values(&out, "end", "iterations"), vec![Value::Int(5)]);
        let history = &out.values[&("end".to_string(), "history_0".to_string())];
        assert_eq!(history.branch_count(), 5);
        let rows: Vec<(Vec<usize>, f64)> = history
            .branches()
            .iter()
            .map(|(p, items)| (p.0.clone(), items[0].as_number().unwrap()))
            .collect();
        assert_eq!(rows[0], (vec![0, 0], 2.0));
        assert_eq!(rows[4], (vec![4, 0], 6.0));
        // A body node shows its value from the last pass.
        assert_eq!(numbers(&out, "add", "result"), vec![6.0]);
        assert!(out.skipped_nodes.is_empty());
    }

    #[test]
    fn loop_stop_ends_early_and_iteration_counts_passes() {
        let out = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": 1.0, "iterations": 100 } },
                { "id": "double", "op": "math_mul", "inputs": { "b": 2.0 } },
                { "id": "big", "op": "greater_than", "inputs": { "b": 100.0 } },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "double.a" },
                { "from": "double.result", "to": "big.a" },
                { "from": "double.result", "to": "end.data_0" },
                { "from": "big.result", "to": "end.stop" },
                { "from": "start.iteration", "to": "end.data_1" }
            ],
            "outputs": ["end.data_0", "end.data_1", "end.iterations"]
        }"#)
        .unwrap();
        assert_eq!(numbers(&out, "end", "data_0"), vec![128.0]);
        assert_eq!(values(&out, "end", "iterations"), vec![Value::Int(7)]);
        // `iteration` was 6 during the last pass.
        assert_eq!(values(&out, "end", "data_1"), vec![Value::Int(6)]);
    }

    #[test]
    fn loop_with_zero_iterations_returns_its_start_values() {
        let out = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": 3.0, "iterations": 0 } },
                { "id": "add", "op": "math_add", "inputs": { "b": 1.0 } },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "add.a" },
                { "from": "add.result", "to": "end.data_0" }
            ],
            "outputs": ["end.data_0", "end.iterations", "add.result"]
        }"#)
        .unwrap();
        assert_eq!(numbers(&out, "end", "data_0"), vec![3.0]);
        assert_eq!(values(&out, "end", "iterations"), vec![Value::Int(0)]);
        // With no passes, nodes inside the loop never run, so their outputs are empty.
        assert!(!out.values.contains_key(&("add".to_string(), "result".to_string())));
        let add = out.outputs.iter().find(|(name, _)| name == "add.result").unwrap();
        assert_eq!(add.1.item_count(), 0);
    }

    #[test]
    fn nested_loops_run_the_inner_loop_on_every_outer_pass() {
        // Inner loop adds 1 four times, outer loop runs it three times: 0 -> 12.
        let out = run(r#"{
            "nodes": [
                { "id": "outer", "op": "loop_start", "inputs": { "data_0": 0.0, "iterations": 3 } },
                { "id": "inner", "op": "loop_start", "inputs": { "iterations": 4 } },
                { "id": "add", "op": "math_add", "inputs": { "b": 1.0 } },
                { "id": "inner_end", "op": "loop_end" },
                { "id": "outer_end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "outer.loop", "to": "outer_end.loop" },
                { "from": "inner.loop", "to": "inner_end.loop" },
                { "from": "outer.data_0", "to": "inner.data_0" },
                { "from": "inner.data_0", "to": "add.a" },
                { "from": "add.result", "to": "inner_end.data_0" },
                { "from": "inner_end.data_0", "to": "outer_end.data_0" }
            ],
            "outputs": ["outer_end.data_0", "outer_end.iterations", "inner_end.iterations"]
        }"#)
        .unwrap();
        assert_eq!(numbers(&out, "outer_end", "data_0"), vec![12.0]);
        assert_eq!(values(&out, "outer_end", "iterations"), vec![Value::Int(3)]);
        assert_eq!(values(&out, "inner_end", "iterations"), vec![Value::Int(4)]);
    }

    #[test]
    fn inner_loop_restarts_from_its_own_start_values_each_outer_pass() {
        // The inner loop starts at 0 every time and adds the outer value twice, so each outer
        // pass doubles the outer value: 1 -> 2 -> 4 -> 8.
        let out = run(r#"{
            "nodes": [
                { "id": "outer", "op": "loop_start", "inputs": { "data_0": 1.0, "iterations": 3 } },
                { "id": "inner", "op": "loop_start", "inputs": { "data_0": 0.0, "iterations": 2 } },
                { "id": "add", "op": "math_add" },
                { "id": "inner_end", "op": "loop_end" },
                { "id": "outer_end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "outer.loop", "to": "outer_end.loop" },
                { "from": "inner.loop", "to": "inner_end.loop" },
                { "from": "inner.data_0", "to": "add.a" },
                { "from": "outer.data_0", "to": "add.b" },
                { "from": "add.result", "to": "inner_end.data_0" },
                { "from": "inner_end.data_0", "to": "outer_end.data_0" }
            ],
            "outputs": ["outer_end.data_0"]
        }"#)
        .unwrap();
        assert_eq!(numbers(&out, "outer_end", "data_0"), vec![8.0]);
    }

    #[test]
    fn loop_errors_name_the_pass_they_happened_in() {
        // Dividing by (iteration - 2) fails on the third pass.
        let err = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": 1.0, "iterations": 5 } },
                { "id": "d", "op": "math_sub", "inputs": { "b": 2.0 } },
                { "id": "div", "op": "math_div" },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.iteration", "to": "d.a" },
                { "from": "start.data_0", "to": "div.a" },
                { "from": "d.result", "to": "div.b" },
                { "from": "div.result", "to": "end.data_0" }
            ]
        }"#)
        .unwrap_err()
        .to_string();
        assert!(err.contains("'div'") && err.contains("pass 2 of loop 'end'"), "{err}");
    }

    #[test]
    fn loop_limits_return_errors() {
        let too_many = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "iterations": 10001 } },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [{ "from": "start.loop", "to": "end.loop" }]
        }"#)
        .unwrap_err()
        .to_string();
        assert!(too_many.contains("from 0 to 10000"), "{too_many}");

        let nested = run(r#"{
            "nodes": [
                { "id": "outer", "op": "loop_start", "inputs": { "data_0": 0.0, "iterations": 1000 } },
                { "id": "inner", "op": "loop_start", "inputs": { "iterations": 1000 } },
                { "id": "inner_end", "op": "loop_end" },
                { "id": "outer_end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "outer.loop", "to": "outer_end.loop" },
                { "from": "inner.loop", "to": "inner_end.loop" },
                { "from": "outer.data_0", "to": "inner.data_0" },
                { "from": "inner_end.data_0", "to": "outer_end.data_0" }
            ]
        }"#)
        .unwrap_err()
        .to_string();
        assert!(nested.contains("passes in total"), "{nested}");
    }

    #[test]
    fn loop_data_that_doubles_every_pass_stops_with_an_error() {
        // merge_lists(a, a) doubles the list each pass: 2^60 items would run out of memory.
        let err = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": [1, 2], "iterations": 60 } },
                { "id": "grow", "op": "merge_lists" },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "grow.a" },
                { "from": "start.data_0", "to": "grow.b" },
                { "from": "grow.list", "to": "end.data_0" }
            ]
        }"#)
        .unwrap_err()
        .to_string();
        assert!(err.contains("grew past"), "{err}");

        // A few doublings stay well under the limit.
        let out = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": [1, 2], "iterations": 10 } },
                { "id": "grow", "op": "merge_lists" },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "grow.a" },
                { "from": "start.data_0", "to": "grow.b" },
                { "from": "grow.list", "to": "end.data_0" }
            ]
        }"#)
        .unwrap();
        assert_eq!(values(&out, "end", "data_0").len(), 2048);
    }

    #[test]
    fn loop_wiring_mistakes_are_validation_errors() {
        // A node that reads loop data but never feeds the loop_end.
        let leak = validation_codes(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start" },
                { "id": "add", "op": "math_add" },
                { "id": "peek", "op": "math_mul" },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "add.a" },
                { "from": "add.result", "to": "end.data_0" },
                { "from": "add.result", "to": "peek.a" }
            ]
        }"#);
        assert_eq!(leak, vec!["LOOP_BODY_LEAK"]);

        // Reading the loop's result from loop_end is fine.
        let after = validation_codes(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start" },
                { "id": "end", "op": "loop_end" },
                { "id": "after", "op": "math_mul" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "end.data_0", "to": "after.a" }
            ]
        }"#);
        assert!(after.is_empty(), "{after:?}");

        let miswired = validation_codes(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start" },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.loop", "to": "end.data_0" }
            ]
        }"#);
        assert_eq!(miswired, vec!["LOOP_TOKEN_MISWIRED"]);

        let wrong_source = validation_codes(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start" },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [{ "from": "start.data_0", "to": "end.loop" }]
        }"#);
        assert_eq!(wrong_source, vec!["LOOP_TOKEN_MISWIRED", "LOOP_START_UNPAIRED"]);

        let literal_token = validation_codes(r#"{
            "nodes": [{ "id": "end", "op": "loop_end", "inputs": { "loop": 1 } }]
        }"#);
        assert_eq!(literal_token, vec!["LOOP_TOKEN_MISWIRED"]);

        let missing_token = validation_codes(r#"{ "nodes": [{ "id": "end", "op": "loop_end" }] }"#);
        assert_eq!(missing_token, vec!["MISSING_REQUIRED_INPUT"]);

        let two_ends = validation_codes(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start" },
                { "id": "a", "op": "loop_end" },
                { "id": "b", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "a.loop" },
                { "from": "start.loop", "to": "b.loop" }
            ]
        }"#);
        assert_eq!(two_ends, vec!["LOOP_START_MULTIPLE_ENDS"]);
    }

    #[test]
    fn declared_outputs_inside_a_loop_still_run_the_loop() {
        let out = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": 0.0, "iterations": 3 } },
                { "id": "add", "op": "math_add", "inputs": { "b": 2.0 } },
                { "id": "end", "op": "loop_end" },
                { "id": "unused", "op": "series" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "add.a" },
                { "from": "add.result", "to": "end.data_0" }
            ],
            "outputs": ["add.result"]
        }"#)
        .unwrap();
        assert_eq!(numbers(&out, "add", "result"), vec![6.0]);
        assert_eq!(out.skipped_nodes, vec!["unused".to_string()]);
    }

    #[test]
    fn declared_loop_start_outputs_still_run_the_loop() {
        // 0 -> 2 -> 4 -> 6: the third and last pass starts from 4.
        let out = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": 0.0, "iterations": 3 } },
                { "id": "add", "op": "math_add", "inputs": { "b": 2.0 } },
                { "id": "end", "op": "loop_end" },
                { "id": "unused", "op": "series" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "add.a" },
                { "from": "add.result", "to": "end.data_0" }
            ],
            "outputs": ["start.data_0", "start.iteration"]
        }"#)
        .unwrap();
        assert_eq!(numbers(&out, "start", "data_0"), vec![4.0]);
        assert_eq!(values(&out, "start", "iteration"), vec![Value::Int(2)]);
        assert_eq!(out.skipped_nodes, vec!["unused".to_string()]);
    }

    #[test]
    fn loop_example_graph_evaluates() {
        let json = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/loop_shrinking_spiral.json"
        ))
        .unwrap();
        let out = run(&json).unwrap();
        let passes = values(&out, "grow_end", "iterations")[0].as_int().unwrap();
        assert!((10..100).contains(&passes), "{passes}");
        let mesh = out.collect_merged_mesh().unwrap();
        assert!(mesh.faces().len() > 100);
    }

    #[test]
    fn literal_on_loop_end_data_sets_the_slot() {
        let out = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": 1.0, "iterations": 2 } },
                { "id": "end", "op": "loop_end", "inputs": { "data_0": 42.0 } }
            ],
            "wires": [{ "from": "start.loop", "to": "end.loop" }],
            "outputs": ["end.data_0"]
        }"#)
        .unwrap();
        assert_eq!(numbers(&out, "end", "data_0"), vec![42.0]);
    }

    #[test]
    fn iterations_accepts_whole_numbers_only() {
        let graph = |iterations: &str| {
            format!(
                r#"{{
                "nodes": [
                    {{ "id": "start", "op": "loop_start", "inputs": {{ "iterations": {iterations} }} }},
                    {{ "id": "end", "op": "loop_end" }}
                ],
                "wires": [{{ "from": "start.loop", "to": "end.loop" }}],
                "outputs": ["end.iterations"]
            }}"#
            )
        };
        let out = run(&graph("3.0")).unwrap();
        assert_eq!(values(&out, "end", "iterations"), vec![Value::Int(3)]);
        let half = run(&graph("2.5")).unwrap_err().to_string();
        assert!(half.contains("whole number"), "{half}");
        let two = run(&graph("[2, 3]")).unwrap_err().to_string();
        assert!(two.contains("single whole number"), "{two}");
    }

    #[test]
    fn loop_flags_must_be_booleans() {
        let stop = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": 1.0, "iterations": 2 } },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "end.stop" }
            ],
            "outputs": ["end.iterations"]
        }"#)
        .unwrap_err()
        .to_string();
        assert!(stop.contains("'stop'") && stop.contains("pass 0"), "{stop}");

        let record = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": [true, false], "iterations": 2 } },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "end.record" }
            ],
            "outputs": ["end.iterations"]
        }"#)
        .unwrap_err()
        .to_string();
        assert!(record.contains("single boolean"), "{record}");
    }

    #[test]
    fn empty_slots_keep_history_branches_aligned() {
        let out = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": 0.0, "iterations": 3 } },
                { "id": "add", "op": "math_add", "inputs": { "b": 1.0 } },
                { "id": "end", "op": "loop_end", "inputs": { "record": true } }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "add.a" },
                { "from": "add.result", "to": "end.data_0" }
            ],
            "outputs": ["end.history_0", "end.history_1"]
        }"#)
        .unwrap();
        let empty = &out.values[&("end".to_string(), "history_1".to_string())];
        assert_eq!(empty.branch_count(), 3);
        assert_eq!(empty.item_count(), 0);
    }

    #[test]
    fn default_outputs_leave_out_loop_history() {
        let out = run(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start", "inputs": { "data_0": 0.0, "iterations": 2 } },
                { "id": "add", "op": "math_add", "inputs": { "b": 1.0 } },
                { "id": "end", "op": "loop_end", "inputs": { "record": true } }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "add.a" },
                { "from": "add.result", "to": "end.data_0" }
            ]
        }"#)
        .unwrap();
        let names: Vec<&str> = out.outputs.iter().map(|(name, _)| name.as_str()).collect();
        assert!(names.contains(&"end.data_0"), "{names:?}");
        assert!(!names.iter().any(|n| n.contains("history_")), "{names:?}");
    }

    #[test]
    fn loop_checks_run_alongside_other_validation_errors() {
        let codes = validation_codes(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start" },
                { "id": "peek", "op": "math_mul" },
                { "id": "end", "op": "loop_end" },
                { "id": "bad", "op": "no_such_op" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "peek.a" }
            ]
        }"#);
        assert!(codes.contains(&"LOOP_BODY_LEAK"), "{codes:?}");
        assert!(codes.len() >= 2, "{codes:?}");
    }

    #[test]
    fn a_leaking_chain_is_reported_once() {
        let codes = validation_codes(r#"{
            "nodes": [
                { "id": "start", "op": "loop_start" },
                { "id": "peek", "op": "math_mul" },
                { "id": "then", "op": "math_add" },
                { "id": "end", "op": "loop_end" }
            ],
            "wires": [
                { "from": "start.loop", "to": "end.loop" },
                { "from": "start.data_0", "to": "peek.a" },
                { "from": "peek.result", "to": "then.a" }
            ]
        }"#);
        assert_eq!(codes, vec!["LOOP_BODY_LEAK"]);
    }

    #[test]
    fn history_weight_counts_geometry_size() {
        assert_eq!(loops::history_weight(&Value::Number(1.0)), 1);
    }
}
