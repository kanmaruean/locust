use std::collections::BTreeMap;

use algo_core::{
    Brep, CoreError, CsgOp, DataPath, DataTree, EdgeGoals, FormCurve, FormFindInput, FormMesh, MeshGoals,
    Mesh, Polyline, SpaceTrussSpec, TrussInput, TrussSection, Value, ValueType, analyze_truss,
    color_mesh_by_curves, csg, form_find, member_mesh, multipipe_radii, space_truss_dish,
    zip_longest,
};
use glam::DVec3;
use serde_json::json;

use crate::loops::{
    LOOP_END_OP, LOOP_SLOTS, LOOP_START_OP, LOOP_TOKEN_PORT, MAX_LOOP_ITERATIONS, data_port,
    history_port, iteration_count,
};
use crate::registry::{
    NodeMeta, NodeOp, NodeRegistry, ParamAccess, PortSpec, eval_generator_node,
    eval_generator_node_multi, eval_item_node, eval_item_node_multi, eval_list_node, out_port, port,
};
use crate::climate::{
    EnergyBalanceNode, SolarRadiationNode, SunHoursNode, SunPathNode, SunPositionNode, WeatherClearSkyNode,
    WeatherDataNode,
};
use crate::script::{ScriptListNode, ScriptNode};
use crate::lattice::{LatticeMeshNode, PopulateSolidNode, TpmsLatticeNode, UnitCellLatticeNode, VoronoiLatticeNode};

/// Build the default node registry containing all standard Grasshopper-inspired operators.
pub fn default_registry() -> NodeRegistry {
    let mut reg = NodeRegistry::new();

    // Lists & DataTree
    reg.register(SeriesNode);
    reg.register(RangeNode);
    reg.register(FlattenNode);
    reg.register(GraftNode);
    reg.register(ListItemNode);
    reg.register(MergeListsNode);
    reg.register(crate::lists::ListLengthNode);
    reg.register(crate::lists::ReverseListNode);
    reg.register(crate::lists::SortListNode);
    reg.register(crate::lists::ShiftListNode);
    reg.register(crate::lists::SublistNode);
    reg.register(crate::lists::SplitListNode);
    reg.register(crate::lists::CullIndexNode);
    reg.register(crate::lists::CullPatternNode);
    reg.register(crate::lists::CullNthNode);
    reg.register(crate::lists::RepeatListNode);
    reg.register(crate::lists::PartitionListNode);
    reg.register(crate::lists::CrossReferenceNode);
    reg.register(crate::lists::UniqueListNode);
    reg.register(crate::lists::ShuffleListNode);
    reg.register(crate::lists::FlipTreeNode);
    reg.register(crate::lists::SimplifyTreeNode);
    reg.register(crate::lists::TrimTreeNode);

    // Random (seeded: the same seed gives the same result on every run and platform)
    reg.register(crate::random::RandomNumbersNode);
    reg.register(crate::random::RandomPointsNode);
    reg.register(crate::random::RandomVectorsNode);
    reg.register(crate::random::JitterPointsNode);
    reg.register(crate::random::PopulateMeshNode);

    // Loops
    reg.register(LoopStartNode);
    reg.register(LoopEndNode);

    // Math
    reg.register(MathAddNode);
    reg.register(MathMulNode);
    reg.register(MathSinNode);
    reg.register(MathCosNode);
    reg.register(RemapNode);
    reg.register(MathSubNode);
    reg.register(MathDivNode);
    reg.register(MathModNode);
    reg.register(MathPowNode);
    reg.register(MathAbsNode);
    reg.register(MathMinNode);
    reg.register(MathMaxNode);

    // Logic (comparisons, true/false gates, branching)
    reg.register(GreaterThanNode);
    reg.register(LessThanNode);
    reg.register(EqualsNode);
    reg.register(LogicAndNode);
    reg.register(LogicOrNode);
    reg.register(LogicNotNode);
    reg.register(IfElseNode);
    reg.register(DispatchNode);

    // Points & Vectors
    reg.register(PointNode);
    reg.register(VectorNode);
    reg.register(Grid2DNode);
    reg.register(DistanceNode);
    reg.register(PointOffsetNode);
    reg.register(crate::vectors::CoordinatesNode);
    reg.register(crate::vectors::VectorAddNode);
    reg.register(crate::vectors::VectorSubNode);
    reg.register(crate::vectors::VectorScaleNode);
    reg.register(crate::vectors::VectorBetweenNode);
    reg.register(crate::vectors::VectorUnitNode);
    reg.register(crate::vectors::VectorLengthNode);
    reg.register(crate::vectors::VectorDotNode);
    reg.register(crate::vectors::VectorCrossNode);
    reg.register(crate::vectors::VectorAngleNode);
    reg.register(crate::vectors::VectorRotateNode);

    // Planes, and moves of any geometry
    reg.register(crate::planes::PlaneNode);
    reg.register(crate::planes::Plane3PtNode);
    reg.register(crate::planes::PlanePartsNode);
    reg.register(crate::planes::MirrorNode);
    reg.register(crate::planes::OrientNode);
    reg.register(crate::planes::PolarArrayNode);

    // Curves (Polylines & Splines)
    reg.register(PolygonNode);
    reg.register(RectangleNode);
    reg.register(PolylineNode);
    reg.register(LineNode);
    reg.register(BezierCurveNode);
    reg.register(BSplineCurveNode);
    reg.register(crate::curves::ArcNode);
    reg.register(crate::curves::Arc3PtNode);
    reg.register(crate::curves::ArcTangentNode);
    reg.register(crate::curves::OffsetCurveNode);
    reg.register(SpaceTrussDishNode);
    reg.register(MoveCurveNode);
    reg.register(RotateCurveNode);
    reg.register(ScaleCurveNode);
    reg.register(CurveLengthNode);
    reg.register(DivideCurveNode);
    reg.register(PointOnCurveNode);
    reg.register(CurveClosestPointNode);

    // Meshes, Subdivision, MultiPipe & CSG Booleans
    reg.register(BoxNode);
    reg.register(MeshPlaneNode);
    reg.register(MeshBoundaryPointsNode);
    reg.register(CylinderNode);
    reg.register(SphereNode);
    reg.register(ExtrudeNode);
    reg.register(LoftNode);
    reg.register(MultiPipeNode);
    reg.register(ColorByCurvesNode);
    reg.register(MoveMeshNode);
    reg.register(RotateMeshNode);
    reg.register(ScaleMeshNode);
    reg.register(MergeMeshNode);
    reg.register(SubdivideMeshNode);
    reg.register(SmoothMeshNode);
    reg.register(CsgUnionNode);
    reg.register(CsgDifferenceNode);
    reg.register(CsgIntersectionNode);

    // Exact NURBS B-Rep CAD Solids (STEP AP214/AP242 compatible)
    reg.register(BrepBoxNode);
    reg.register(BrepCylinderNode);
    reg.register(BrepSphereNode);
    reg.register(BrepExtrudeNode);
    reg.register(BrepExtrudeHolesNode);
    reg.register(BrepRevolveNode);
    reg.register(BrepLoftNode);
    reg.register(BrepPipeNode);
    reg.register(MoveBrepNode);
    reg.register(RotateBrepNode);
    reg.register(ScaleBrepNode);
    reg.register(BrepUnionNode);
    reg.register(BrepUnionAllNode);
    reg.register(BrepDifferenceNode);
    reg.register(BrepIntersectionNode);
    reg.register(BrepToMeshNode);
    reg.register(crate::drawing::SectionCurvesNode);
    reg.register(crate::drawing::ContourCurvesNode);
    reg.register(crate::drawing::DrawingViewNode);
    reg.register(crate::drawing::DrawingSectionNode);
    reg.register(crate::drawing::DrawingCurvesNode);
    reg.register(crate::drawing::DrawingSheetNode);
    reg.register(crate::dxf::ImportDxfNode);
    reg.register(crate::dxf::DrawingXrefNode);
    reg.register(crate::dxf_sheet::DxfSheetNode);
    reg.register(crate::layouts::DrawingModelNode);
    reg.register(crate::layouts::DrawingLayoutNode);
    reg.register(crate::layers::DrawingLayersNode);
    reg.register(crate::annotate::DrawingDimensionsNode);
    reg.register(crate::annotate::DrawingRadiusDimensionsNode);
    reg.register(crate::annotate::DrawingAngleDimensionsNode);
    reg.register(crate::annotate::DrawingNotesNode);
    reg.register(crate::annotate::TitleBlockNode);
    reg.register(crate::blocks::EquipmentBlocksNode);
    reg.register(crate::blocks::DrawingBlockNode);
    reg.register(crate::blocks::DxfBlockNode);
    reg.register(crate::blocks::InsertBlocksNode);
    reg.register(crate::symbols::TitleSymbolNode);
    reg.register(crate::symbols::ElevationSymbolNode);
    reg.register(crate::symbols::SectionSymbolNode);
    reg.register(crate::template::DrawingImageNode);
    reg.register(crate::template::DrawingTableNode);
    reg.register(crate::template::DrawingLegendNode);
    reg.register(crate::equipment_list::EquipmentListNode);
    reg.register(crate::equipment_list::DrawingOnSheetsNode);
    reg.register(crate::template::TitleBlockSideNode);
    reg.register(crate::fonts::DrawingFontNode);
    reg.register(crate::finish::BrepEdgesNode);
    reg.register(crate::finish::BrepFacesNode);
    reg.register(crate::finish::BrepFilletNode);
    reg.register(crate::finish::BrepChamferNode);
    reg.register(crate::finish::BrepOffsetNode);
    reg.register(crate::finish::BrepShellNode);
    reg.register(crate::finish::BrepMeasureNode);

    // Structural analysis (Karamba-style)
    reg.register(TrussAnalysisNode);
    reg.register(crate::frame::FrameAnalysisNode);
    reg.register(crate::frame::FrameSectionNode);
    reg.register(crate::frame::LoadCaseNode);
    reg.register(crate::building::BuildingFrameNode);
    reg.register(crate::walls_slabs::BuildingWallsNode);
    reg.register(crate::walls_slabs::BuildingSlabsNode);
    reg.register(crate::walls_slabs::BuildingJoinNode);

    // Physics & form-finding (Kangaroo-style)
    reg.register(FormFindNode);

    // Scripting (GhPython-style, Rhai)
    reg.register(ScriptNode);
    reg.register(ScriptListNode);

    // File import (OBJ, STL, STEP, IFC)
    reg.register(crate::import::ImportMeshNode);
    reg.register(crate::import::ImportStepNode);
    reg.register(crate::import_ifc::ImportIfcNode);
    reg.register(crate::import::ImportRevitNode);

    // Climate & energy (Ladybug / Honeybee-style)
    reg.register(WeatherClearSkyNode);
    reg.register(WeatherDataNode);
    reg.register(SunPositionNode);
    reg.register(SunPathNode);
    reg.register(SolarRadiationNode);
    reg.register(SunHoursNode);
    reg.register(EnergyBalanceNode);

    // Lattices
    reg.register(UnitCellLatticeNode);
    reg.register(VoronoiLatticeNode);
    reg.register(PopulateSolidNode);
    reg.register(LatticeMeshNode);
    reg.register(TpmsLatticeNode);

    // Panels
    reg.register(crate::panel::SurfaceGridNode);
    reg.register(crate::panel::SurfacePanelsNode);
    reg.register(crate::panel::PlaceInCellsNode);

    // For the workshop
    reg.register(crate::fabrication::PartsListNode);
    reg.register(crate::fabrication::CuttingSheetsNode);

    reg
}

pub(crate) const MAX_GENERATED_ITEMS: usize = 1_000_000;

fn require_non_negative_usize(val: i64, label: &str) -> Result<usize, CoreError> {
    usize::try_from(val).map_err(|_| {
        CoreError::InvalidParameter(format!("{label} must be >= 0, got {val}"))
    })
}

pub(crate) fn require_bounded_count(count: usize, label: &str) -> Result<usize, CoreError> {
    if count > MAX_GENERATED_ITEMS {
        return Err(CoreError::InvalidParameter(format!(
            "{label} ({count}) exceeds safety limit ({MAX_GENERATED_ITEMS})"
        )));
    }
    Ok(count)
}

/// A non-negative count that is also capped at `MAX_GENERATED_ITEMS`, so a huge input
/// returns an error instead of aborting the process on allocation.
pub(crate) fn require_count(val: i64, label: &str) -> Result<usize, CoreError> {
    require_bounded_count(require_non_negative_usize(val, label)?, label)
}

/// Cap the product of two counts (e.g. a grid of `a * b` cells), rejecting overflow.
fn require_bounded_product(a: usize, b: usize, label: &str) -> Result<usize, CoreError> {
    let total = a
        .checked_mul(b)
        .ok_or_else(|| CoreError::InvalidParameter(format!("{label} overflowed ({a} x {b})")))?;
    require_bounded_count(total, label)
}

pub(crate) fn require_input<'a>(
    inputs: &'a BTreeMap<String, DataTree<Value>>,
    name: &str,
) -> Result<&'a DataTree<Value>, CoreError> {
    inputs
        .get(name)
        .ok_or_else(|| CoreError::InvalidParameter(format!("missing input port '{name}'")))
}

pub(crate) fn require_finite(val: f64, context: &'static str) -> Result<f64, CoreError> {
    if !val.is_finite() {
        return Err(CoreError::NonFiniteCoordinate { context });
    }
    Ok(val)
}

// ============================================================================
// Lists & DataTree
// ============================================================================

struct SeriesNode;
impl NodeOp for SeriesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "series".into(),
            category: "list".into(),
            description: "Generate an arithmetic series of `count` numbers starting at `start` with increment `step`.".into(),
            inputs: vec![
                port("start", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "First number in the series"),
                port("step", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Increment between consecutive values"),
                port("count", ValueType::Int, ParamAccess::Item, Some(json!(10)), "Number of values to generate"),
            ],
            outputs: vec![out_port("values", ValueType::Number, "Generated arithmetic series")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_generator_node(inputs, &["start", "step", "count"], "values", |row| {
            let start = require_finite(row[0].as_number()?, "series start")?;
            let step = require_finite(row[1].as_number()?, "series step")?;
            let count = require_bounded_count(
                require_non_negative_usize(row[2].as_int()?, "series count")?,
                "series count",
            )?;
            let mut out = Vec::with_capacity(count);
            for i in 0..count {
                let v = require_finite(start + step * (i as f64), "series value")?;
                out.push(Value::Number(v));
            }
            Ok(out)
        })
    }
}

struct RangeNode;
impl NodeOp for RangeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "range".into(),
            category: "list".into(),
            description: "Generate `steps + 1` evenly spaced numbers from `start` to `end` inclusive.".into(),
            inputs: vec![
                port("start", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Start of numeric domain"),
                port("end", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "End of numeric domain"),
                port("steps", ValueType::Int, ParamAccess::Item, Some(json!(10)), "Number of subdivisions (>= 1)"),
            ],
            outputs: vec![out_port("values", ValueType::Number, "Generated evenly spaced values")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_generator_node(inputs, &["start", "end", "steps"], "values", |row| {
            let start = require_finite(row[0].as_number()?, "range start")?;
            let end = require_finite(row[1].as_number()?, "range end")?;
            let steps = require_bounded_count(
                require_non_negative_usize(row[2].as_int()?, "range steps")?,
                "range steps",
            )?;
            if steps == 0 {
                return Err(CoreError::InvalidParameter("range steps must be >= 1".into()));
            }
            let mut out = Vec::with_capacity(steps + 1);
            for i in 0..=steps {
                let t = (i as f64) / (steps as f64);
                let v = require_finite(start + (end - start) * t, "range value")?;
                out.push(Value::Number(v));
            }
            Ok(out)
        })
    }
}

struct FlattenNode;
impl NodeOp for FlattenNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "flatten".into(),
            category: "tree".into(),
            description: "Flatten all DataTree branches into a single root list `{0}`.".into(),
            inputs: vec![port("data", ValueType::Any, ParamAccess::Tree, None, "Input DataTree")],
            outputs: vec![out_port("data", ValueType::Any, "Flattened DataTree")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let tree = inputs
            .get("data")
            .ok_or_else(|| CoreError::InvalidParameter("missing input 'data'".into()))?;
        let mut out = BTreeMap::new();
        out.insert("data".into(), tree.flatten());
        Ok(out)
    }
}

struct GraftNode;
impl NodeOp for GraftNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "graft".into(),
            category: "tree".into(),
            description: "Place every item into its own child DataTree branch `{path;index}`.".into(),
            inputs: vec![port("data", ValueType::Any, ParamAccess::Tree, None, "Input DataTree")],
            outputs: vec![out_port("data", ValueType::Any, "Grafted DataTree")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let tree = inputs
            .get("data")
            .ok_or_else(|| CoreError::InvalidParameter("missing input 'data'".into()))?;
        let mut out = BTreeMap::new();
        out.insert("data".into(), tree.graft());
        Ok(out)
    }
}

struct ListItemNode;
impl NodeOp for ListItemNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "list_item".into(),
            category: "list".into(),
            description: "Retrieve an item from each list branch at `index` (optionally wrapping around).".into(),
            inputs: vec![
                port("list", ValueType::Any, ParamAccess::List, None, "List branch to index"),
                port("index", ValueType::Int, ParamAccess::Item, Some(json!(0)), "Zero-based item index"),
                port("wrap", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Wrap out-of-bounds indices modulo list length"),
            ],
            outputs: vec![out_port("item", ValueType::Any, "Selected item(s)")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "list", &["index", "wrap"], "item", |list, row| {
            if list.is_empty() {
                return Ok(Vec::new());
            }
            let raw_idx = row[0].as_int()?;
            let wrap = row[1].as_bool()?;
            let len = list.len() as i64;
            let idx = if wrap {
                raw_idx.rem_euclid(len) as usize
            } else if raw_idx >= 0 && raw_idx < len {
                raw_idx as usize
            } else {
                return Err(CoreError::InvalidParameter(format!(
                    "list index {raw_idx} out of bounds for length {len} with wrap=false"
                )));
            };
            Ok(vec![list[idx].clone()])
        })
    }
}

struct MergeListsNode;
impl NodeOp for MergeListsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "merge_lists".into(),
            category: "list".into(),
            description: "Concatenate two lists (`a` followed by `b`) branch-by-branch.".into(),
            inputs: vec![
                port("a", ValueType::Any, ParamAccess::List, None, "First list"),
                port("b", ValueType::Any, ParamAccess::List, None, "Second list"),
            ],
            outputs: vec![out_port("list", ValueType::Any, "Concatenated list")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let a = require_input(inputs, "a")?;
        let b = require_input(inputs, "b")?;
        // Branch matching yields nothing when either side has no branches at all
        // (e.g. `graft` of an empty list), which would silently drop the other list.
        if a.branch_count() == 0 || b.branch_count() == 0 {
            let other = if a.branch_count() == 0 { b } else { a };
            let mut out = BTreeMap::new();
            out.insert("list".into(), other.clone());
            return Ok(out);
        }
        let mut out_tree = DataTree::new();
        for (path, slices) in DataTree::match_branches(&[a, b]) {
            let mut combined = Vec::with_capacity(slices[0].len() + slices[1].len());
            combined.extend_from_slice(slices[0]);
            combined.extend_from_slice(slices[1]);
            out_tree.insert_branch(path, combined);
        }
        let mut out = BTreeMap::new();
        out.insert("list".into(), out_tree);
        Ok(out)
    }
}

// ============================================================================
// Loops
// ============================================================================

/// Optional tree-access `any` port with no default: unwired, it is an empty tree.
fn optional_tree_port(name: &str, description: &str) -> PortSpec {
    PortSpec {
        name: name.to_string(),
        value_type: ValueType::Any,
        access: ParamAccess::Tree,
        required: false,
        default: None,
        description: description.to_string(),
    }
}

struct LoopStartNode;
impl NodeOp for LoopStartNode {
    fn meta(&self) -> NodeMeta {
        let mut inputs: Vec<PortSpec> = (0..LOOP_SLOTS)
            .map(|k| {
                optional_tree_port(
                    &data_port(k),
                    &format!("Starting value of loop state slot {k} (any data tree; empty when unwired). A literal point is written [[x,y,z]], since a bare [x,y,z] is a list of three numbers"),
                )
            })
            .collect();
        inputs.push(port(
            "iterations",
            ValueType::Number,
            ParamAccess::Item,
            Some(json!(10)),
            &format!("Number of passes to run, a whole number from 0 to {MAX_LOOP_ITERATIONS}; the loop_end 'stop' input can end it sooner. With 0, nodes inside the loop do not run and their outputs are empty"),
        ));
        let mut outputs: Vec<_> = (0..LOOP_SLOTS)
            .map(|k| out_port(&data_port(k), ValueType::Any, &format!("Slot {k} as it enters the current pass")))
            .collect();
        outputs.push(out_port("iteration", ValueType::Int, "Index of the current pass, from 0"));
        outputs.push(out_port(
            LOOP_TOKEN_PORT,
            ValueType::Any,
            "Wire this to the matching loop_end's 'loop' input (carries no data)",
        ));
        NodeMeta {
            op: LOOP_START_OP.into(),
            category: "loop".into(),
            description: "Start of a repeated section. Nodes between this and its loop_end run once per pass; each pass starts from the data the loop_end received in the pass before. Every node that uses this node's outputs must feed the loop_end.".into(),
            inputs,
            outputs,
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        // The evaluator overwrites these outputs on every pass; this is the state before the first.
        iteration_count(inputs.get("iterations")).map_err(CoreError::InvalidParameter)?;
        let mut out = BTreeMap::new();
        for k in 0..LOOP_SLOTS {
            let port = data_port(k);
            out.insert(port.clone(), inputs.get(&port).cloned().unwrap_or_default());
        }
        out.insert("iteration".into(), DataTree::singleton(Value::Int(0)));
        out.insert(LOOP_TOKEN_PORT.into(), DataTree::new());
        Ok(out)
    }
}

struct LoopEndNode;
impl NodeOp for LoopEndNode {
    fn meta(&self) -> NodeMeta {
        let mut inputs = vec![PortSpec {
            name: LOOP_TOKEN_PORT.to_string(),
            value_type: ValueType::Any,
            access: ParamAccess::Tree,
            required: true,
            default: None,
            description: "Wire from the matching loop_start's 'loop' output".into(),
        }];
        inputs.extend((0..LOOP_SLOTS).map(|k| {
            optional_tree_port(
                &data_port(k),
                &format!("New value of slot {k} at the end of a pass (a wire or a literal; with neither, the slot keeps its value). A literal point is written [[x,y,z]]"),
            )
        }));
        inputs.push(port(
            "stop",
            ValueType::Bool,
            ParamAccess::Tree,
            Some(json!(false)),
            "End the loop after this pass when any item is true (items must be booleans)",
        ));
        inputs.push(port(
            "record",
            ValueType::Bool,
            ParamAccess::Item,
            Some(json!(false)),
            "Keep every pass's state in the 'history_*' outputs (one boolean)",
        ));
        let mut outputs: Vec<_> = (0..LOOP_SLOTS)
            .map(|k| out_port(&data_port(k), ValueType::Any, &format!("Slot {k} after the last pass")))
            .collect();
        outputs.push(out_port("iterations", ValueType::Int, "Number of passes that ran"));
        outputs.extend((0..LOOP_SLOTS).map(|k| {
            out_port(
                &history_port(k),
                ValueType::Any,
                &format!("With 'record': slot {k} after each pass, pass i in branches {{i;...}}. Left out of the default outputs when a graph declares none"),
            )
        }));
        NodeMeta {
            op: LOOP_END_OP.into(),
            category: "loop".into(),
            description: "End of a repeated section. Its data inputs become the next pass's loop_start outputs; its outputs give the state after the last pass.".into(),
            inputs,
            outputs,
        }
    }

    fn eval(&self, _inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        // The evaluator runs loop_end itself, since it repeats the nodes before it.
        Err(CoreError::InvalidParameter(
            "loop_end only runs inside a graph evaluation, wired from a loop_start".into(),
        ))
    }
}

// ============================================================================
// Math
// ============================================================================

struct MathAddNode;
impl NodeOp for MathAddNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "math_add".into(),
            category: "math".into(),
            description: "Add two numbers (`a + b`).".into(),
            inputs: vec![
                port("a", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "First operand"),
                port("b", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Second operand"),
            ],
            outputs: vec![out_port("result", ValueType::Number, "Sum `a + b`")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "result", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_number()? + row[1].as_number()?,
                "math_add result",
            )?))
        })
    }
}

struct MathMulNode;
impl NodeOp for MathMulNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "math_mul".into(),
            category: "math".into(),
            description: "Multiply two numbers (`a * b`).".into(),
            inputs: vec![
                port("a", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "First operand"),
                port("b", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Second operand"),
            ],
            outputs: vec![out_port("result", ValueType::Number, "Product `a * b`")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "result", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_number()? * row[1].as_number()?,
                "math_mul result",
            )?))
        })
    }
}

struct MathSinNode;
impl NodeOp for MathSinNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "math_sin".into(),
            category: "math".into(),
            description: "Compute `sin(radians)`.".into(),
            inputs: vec![port("radians", ValueType::Number, ParamAccess::Item, None, "Angle in radians")],
            outputs: vec![out_port("result", ValueType::Number, "Sine value in [-1, 1]")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["radians"], "result", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_number()?.sin(),
                "math_sin result",
            )?))
        })
    }
}

struct MathCosNode;
impl NodeOp for MathCosNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "math_cos".into(),
            category: "math".into(),
            description: "Compute `cos(radians)`.".into(),
            inputs: vec![port("radians", ValueType::Number, ParamAccess::Item, None, "Angle in radians")],
            outputs: vec![out_port("result", ValueType::Number, "Cosine value in [-1, 1]")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["radians"], "result", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_number()?.cos(),
                "math_cos result",
            )?))
        })
    }
}

struct RemapNode;
impl NodeOp for RemapNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "remap".into(),
            category: "math".into(),
            description: "Remap a list of numbers from its own [min, max] bounds into `[target_min, target_max]`.".into(),
            inputs: vec![
                port("values", ValueType::Number, ParamAccess::List, None, "Numbers to remap"),
                port("target_min", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Output value for source minimum"),
                port("target_max", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Output value for source maximum"),
            ],
            outputs: vec![out_port("values", ValueType::Number, "Remapped numbers")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "values", &["target_min", "target_max"], "values", |list, row| {
            if list.is_empty() {
                return Ok(Vec::new());
            }
            let t_min = row[0].as_number()?;
            let t_max = row[1].as_number()?;
            let nums: Vec<f64> = list
                .iter()
                .map(Value::as_number)
                .collect::<Result<_, _>>()?;
            let s_min = nums.iter().copied().fold(f64::INFINITY, f64::min);
            let s_max = nums.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let span = require_finite(s_max - s_min, "remap source range")?;
            let t_span = require_finite(t_max - t_min, "remap target range")?;
            nums.into_iter()
                .map(|v| {
                    let t = if span.abs() <= 1e-12 {
                        0.5
                    } else {
                        (v - s_min) / span
                    };
                    require_finite(t_min + t_span * t, "remap value").map(Value::Number)
                })
                .collect()
        })
    }
}

/// Shared shape for two-operand number nodes (`a`, `b` → `result`).
fn binary_number_meta(op: &str, description: &str, default_a: f64, default_b: f64, out_desc: &str) -> NodeMeta {
    NodeMeta {
        op: op.into(),
        category: "math".into(),
        description: description.into(),
        inputs: vec![
            port("a", ValueType::Number, ParamAccess::Item, Some(json!(default_a)), "First operand"),
            port("b", ValueType::Number, ParamAccess::Item, Some(json!(default_b)), "Second operand"),
        ],
        outputs: vec![out_port("result", ValueType::Number, out_desc)],
    }
}

fn eval_binary_number(
    inputs: &BTreeMap<String, DataTree<Value>>,
    context: &'static str,
    f: impl Fn(f64, f64) -> Result<f64, CoreError>,
) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
    eval_item_node(inputs, &["a", "b"], "result", |row| {
        let v = f(row[0].as_number()?, row[1].as_number()?)?;
        Ok(Value::Number(require_finite(v, context)?))
    })
}

struct MathSubNode;
impl NodeOp for MathSubNode {
    fn meta(&self) -> NodeMeta {
        binary_number_meta("math_sub", "Subtract two numbers (`a - b`).", 0.0, 0.0, "Difference `a - b`")
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_binary_number(inputs, "math_sub result", |a, b| Ok(a - b))
    }
}

struct MathDivNode;
impl NodeOp for MathDivNode {
    fn meta(&self) -> NodeMeta {
        binary_number_meta("math_div", "Divide two numbers (`a / b`). A zero divisor is an error.", 0.0, 1.0, "Quotient `a / b`")
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_binary_number(inputs, "math_div result", |a, b| {
            if b == 0.0 {
                return Err(CoreError::InvalidParameter(format!("math_div: cannot divide {a} by zero")));
            }
            Ok(a / b)
        })
    }
}

struct MathModNode;
impl NodeOp for MathModNode {
    fn meta(&self) -> NodeMeta {
        binary_number_meta(
            "math_mod",
            "Euclidean remainder of `a / b`, always in `[0, |b|)` (so `-1 mod 4 = 3`). A zero divisor is an error.",
            0.0,
            1.0,
            "Remainder in [0, |b|)",
        )
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_binary_number(inputs, "math_mod result", |a, b| {
            if b == 0.0 {
                return Err(CoreError::InvalidParameter(format!("math_mod: cannot take {a} modulo zero")));
            }
            // rem_euclid rounds up to |b| when `a` is a tiny negative number.
            let r = a.rem_euclid(b);
            Ok(if r >= b.abs() { 0.0 } else { r })
        })
    }
}

struct MathPowNode;
impl NodeOp for MathPowNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "math_pow".into(),
            category: "math".into(),
            description: "Raise `base` to `exponent` (`base ^ exponent`). Use exponent 0.5 for a square root. A negative base with a fractional exponent is an error.".into(),
            inputs: vec![
                port("base", ValueType::Number, ParamAccess::Item, None, "Base"),
                port("exponent", ValueType::Number, ParamAccess::Item, Some(json!(2.0)), "Exponent"),
            ],
            outputs: vec![out_port("result", ValueType::Number, "`base ^ exponent`")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["base", "exponent"], "result", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_number()?.powf(row[1].as_number()?),
                "math_pow result",
            )?))
        })
    }
}

struct MathAbsNode;
impl NodeOp for MathAbsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "math_abs".into(),
            category: "math".into(),
            description: "Absolute value `|value|`.".into(),
            inputs: vec![port("value", ValueType::Number, ParamAccess::Item, None, "Input number")],
            outputs: vec![out_port("result", ValueType::Number, "Absolute value")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["value"], "result", |row| Ok(Value::Number(row[0].as_number()?.abs())))
    }
}

struct MathMinNode;
impl NodeOp for MathMinNode {
    fn meta(&self) -> NodeMeta {
        binary_number_meta("math_min", "Smaller of two numbers, item by item (`min(a, b)`).", 0.0, 0.0, "Smaller value")
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_binary_number(inputs, "math_min result", |a, b| Ok(a.min(b)))
    }
}

struct MathMaxNode;
impl NodeOp for MathMaxNode {
    fn meta(&self) -> NodeMeta {
        binary_number_meta("math_max", "Larger of two numbers, item by item (`max(a, b)`).", 0.0, 0.0, "Larger value")
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_binary_number(inputs, "math_max result", |a, b| Ok(a.max(b)))
    }
}

// ============================================================================
// Logic (comparisons, true/false gates, branching)
// ============================================================================

fn comparison_meta(op: &str, description: &str, out_desc: &str) -> NodeMeta {
    NodeMeta {
        op: op.into(),
        category: "logic".into(),
        description: description.into(),
        inputs: vec![
            port("a", ValueType::Number, ParamAccess::Item, None, "Number to test"),
            port("b", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Number to compare against"),
            port("or_equal", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Also true when `a == b`"),
        ],
        outputs: vec![out_port("result", ValueType::Bool, out_desc)],
    }
}

struct GreaterThanNode;
impl NodeOp for GreaterThanNode {
    fn meta(&self) -> NodeMeta {
        comparison_meta("greater_than", "True where `a > b` (or `a >= b` when `or_equal` is true).", "Comparison result")
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b", "or_equal"], "result", |row| {
            let (a, b) = (row[0].as_number()?, row[1].as_number()?);
            Ok(Value::Bool(if row[2].as_bool()? { a >= b } else { a > b }))
        })
    }
}

struct LessThanNode;
impl NodeOp for LessThanNode {
    fn meta(&self) -> NodeMeta {
        comparison_meta("less_than", "True where `a < b` (or `a <= b` when `or_equal` is true).", "Comparison result")
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b", "or_equal"], "result", |row| {
            let (a, b) = (row[0].as_number()?, row[1].as_number()?);
            Ok(Value::Bool(if row[2].as_bool()? { a <= b } else { a < b }))
        })
    }
}

struct EqualsNode;
impl NodeOp for EqualsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "equals".into(),
            category: "logic".into(),
            description: "True where `|a - b| <= tolerance` (floating-point safe equality).".into(),
            inputs: vec![
                port("a", ValueType::Number, ParamAccess::Item, None, "First number"),
                port("b", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Second number"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(1e-9)), "Largest difference still counted as equal (>= 0)"),
            ],
            outputs: vec![out_port("result", ValueType::Bool, "Equality result")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b", "tolerance"], "result", |row| {
            let tol = row[2].as_number()?;
            if tol < 0.0 {
                return Err(CoreError::InvalidParameter(format!("equals tolerance must be >= 0, got {tol}")));
            }
            let diff = (row[0].as_number()? - row[1].as_number()?).abs();
            Ok(Value::Bool(diff <= tol))
        })
    }
}

struct LogicAndNode;
impl NodeOp for LogicAndNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "logic_and".into(),
            category: "logic".into(),
            description: "True only where both `a` and `b` are true.".into(),
            inputs: vec![
                port("a", ValueType::Bool, ParamAccess::Item, None, "First condition"),
                port("b", ValueType::Bool, ParamAccess::Item, None, "Second condition"),
            ],
            outputs: vec![out_port("result", ValueType::Bool, "`a AND b`")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "result", |row| {
            Ok(Value::Bool(row[0].as_bool()? && row[1].as_bool()?))
        })
    }
}

struct LogicOrNode;
impl NodeOp for LogicOrNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "logic_or".into(),
            category: "logic".into(),
            description: "True where `a`, `b`, or both are true.".into(),
            inputs: vec![
                port("a", ValueType::Bool, ParamAccess::Item, None, "First condition"),
                port("b", ValueType::Bool, ParamAccess::Item, None, "Second condition"),
            ],
            outputs: vec![out_port("result", ValueType::Bool, "`a OR b`")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "result", |row| {
            Ok(Value::Bool(row[0].as_bool()? || row[1].as_bool()?))
        })
    }
}

struct LogicNotNode;
impl NodeOp for LogicNotNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "logic_not".into(),
            category: "logic".into(),
            description: "Invert a condition (true becomes false and false becomes true).".into(),
            inputs: vec![port("value", ValueType::Bool, ParamAccess::Item, None, "Condition to invert")],
            outputs: vec![out_port("result", ValueType::Bool, "`NOT value`")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["value"], "result", |row| Ok(Value::Bool(!row[0].as_bool()?)))
    }
}

struct IfElseNode;
impl NodeOp for IfElseNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "if_else".into(),
            category: "logic".into(),
            description: "Pick `if_true` where `condition` is true and `if_false` where it is false, item by item (longest-list matching). Both inputs are always evaluated; use `dispatch` to split one list into two.".into(),
            inputs: vec![
                port("condition", ValueType::Bool, ParamAccess::Item, None, "Which value to pick"),
                port("if_true", ValueType::Any, ParamAccess::Item, None, "Value used where condition is true"),
                port("if_false", ValueType::Any, ParamAccess::Item, None, "Value used where condition is false"),
            ],
            outputs: vec![out_port("result", ValueType::Any, "Chosen values")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["condition", "if_true", "if_false"], "result", |row| {
            Ok(if row[0].as_bool()? { row[1].clone() } else { row[2].clone() })
        })
    }
}

struct DispatchNode;
impl NodeOp for DispatchNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "dispatch".into(),
            category: "logic".into(),
            description: "Split a list in two by a true/false pattern: items where the pattern is true go to `a`, the rest to `b`. A shorter pattern repeats (the default `[true, false]` splits alternate items). Wire a comparison's `result` (flattened like `values`) to filter by a test.".into(),
            inputs: vec![
                port("values", ValueType::Any, ParamAccess::List, None, "Items to split"),
                port("pattern", ValueType::Bool, ParamAccess::List, Some(json!([true, false])), "True/false per item, repeated if shorter"),
            ],
            outputs: vec![
                out_port("a", ValueType::Any, "Items where the pattern is true"),
                out_port("b", ValueType::Any, "Items where the pattern is false"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let trees = [require_input(inputs, "values")?, require_input(inputs, "pattern")?];
        let mut out_a = DataTree::new();
        let mut out_b = DataTree::new();
        for (path, slices) in DataTree::match_branches(&trees) {
            let (values, pattern) = (slices[0], slices[1]);
            if pattern.is_empty() && !values.is_empty() {
                return Err(CoreError::InvalidParameter("dispatch pattern is empty".into()));
            }
            let mut a = Vec::new();
            let mut b = Vec::new();
            for (i, v) in values.iter().enumerate() {
                if pattern[i % pattern.len()].as_bool()? {
                    a.push(v.clone());
                } else {
                    b.push(v.clone());
                }
            }
            out_a.insert_branch(path.clone(), a);
            out_b.insert_branch(path, b);
        }
        let mut out = BTreeMap::new();
        out.insert("a".to_string(), out_a);
        out.insert("b".to_string(), out_b);
        Ok(out)
    }
}

// ============================================================================
// Points & Vectors
// ============================================================================

struct PointNode;
impl NodeOp for PointNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "point".into(),
            category: "point".into(),
            description: "Construct 3D point(s) from `(x, y, z)` coordinates.".into(),
            inputs: vec![
                port("x", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "X coordinate"),
                port("y", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Y coordinate"),
                port("z", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Z coordinate"),
            ],
            outputs: vec![out_port("point", ValueType::Point, "Constructed 3D point")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["x", "y", "z"], "point", |row| {
            Ok(Value::Point(DVec3::new(
                row[0].as_number()?,
                row[1].as_number()?,
                row[2].as_number()?,
            )))
        })
    }
}

struct VectorNode;
impl NodeOp for VectorNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "vector".into(),
            category: "vector".into(),
            description: "Construct 3D vector(s) from `(x, y, z)` components.".into(),
            inputs: vec![
                port("x", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "X component"),
                port("y", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Y component"),
                port("z", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Z component"),
            ],
            outputs: vec![out_port("vector", ValueType::Vector, "Constructed 3D vector")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["x", "y", "z"], "vector", |row| {
            Ok(Value::Vector(DVec3::new(
                row[0].as_number()?,
                row[1].as_number()?,
                row[2].as_number()?,
            )))
        })
    }
}

struct Grid2DNode;
impl NodeOp for Grid2DNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "grid_2d".into(),
            category: "point".into(),
            description: "Create a 2D XY grid of points with one DataTree branch `{0;ix}` per X column.".into(),
            inputs: vec![
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Corner origin of the grid"),
                port("count_x", ValueType::Int, ParamAccess::Item, Some(json!(5)), "Number of columns along X"),
                port("count_y", ValueType::Int, ParamAccess::Item, Some(json!(5)), "Number of rows along Y"),
                port("spacing_x", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Step distance along X"),
                port("spacing_y", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Step distance along Y"),
            ],
            outputs: vec![out_port("points", ValueType::Point, "Grid points grouped by X column")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let first = |k: &str| -> Result<&Value, CoreError> {
            require_input(inputs, k)?
                .iter_items()
                .next()
                .ok_or_else(|| CoreError::InvalidParameter(format!("grid_2d missing '{k}'")))
        };
        let origin = first("origin")?.as_point()?;
        let count_x = require_non_negative_usize(first("count_x")?.as_int()?, "grid_2d count_x")?;
        let count_y = require_non_negative_usize(first("count_y")?.as_int()?, "grid_2d count_y")?;
        let total = count_x
            .checked_mul(count_y)
            .ok_or_else(|| CoreError::InvalidParameter("grid_2d size overflowed".into()))?;
        require_bounded_count(total, "grid_2d point count")?;
        let spacing_x = require_finite(first("spacing_x")?.as_number()?, "grid_2d spacing_x")?;
        let spacing_y = require_finite(first("spacing_y")?.as_number()?, "grid_2d spacing_y")?;
        if !origin.is_finite() {
            return Err(CoreError::NonFiniteCoordinate { context: "grid_2d origin" });
        }

        let mut tree = DataTree::new();
        for ix in 0..count_x {
            let mut col = Vec::with_capacity(count_y);
            for iy in 0..count_y {
                let p = origin + DVec3::new((ix as f64) * spacing_x, (iy as f64) * spacing_y, 0.0);
                if !p.is_finite() {
                    return Err(CoreError::NonFiniteCoordinate { context: "grid_2d point" });
                }
                col.push(Value::Point(p));
            }
            tree.insert_branch(DataPath::new(vec![0, ix]), col);
        }

        let mut out = BTreeMap::new();
        out.insert("points".into(), tree);
        Ok(out)
    }
}

struct DistanceNode;
impl NodeOp for DistanceNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "distance".into(),
            category: "point".into(),
            description: "Euclidean distance between point `a` and point `b`.".into(),
            inputs: vec![
                port("a", ValueType::Point, ParamAccess::Item, None, "First point"),
                port("b", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Second point"),
            ],
            outputs: vec![out_port("distance", ValueType::Number, "Euclidean distance")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "distance", |row| {
            Ok(Value::Number(require_finite(
                row[0].as_point()?.distance(row[1].as_point()?),
                "distance result",
            )?))
        })
    }
}

struct PointOffsetNode;
impl NodeOp for PointOffsetNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "point_offset".into(),
            category: "point".into(),
            description: "Translate a point by a vector (`point + vector`).".into(),
            inputs: vec![
                port("point", ValueType::Point, ParamAccess::Item, None, "Base point"),
                port("vector", ValueType::Vector, ParamAccess::Item, None, "Translation vector"),
            ],
            outputs: vec![out_port("point", ValueType::Point, "Translated point")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["point", "vector"], "point", |row| {
            let p = row[0].as_point()? + row[1].as_vector()?;
            if !p.is_finite() {
                return Err(CoreError::NonFiniteCoordinate { context: "point_offset result" });
            }
            Ok(Value::Point(p))
        })
    }
}

// ============================================================================
// Curves (Polylines)
// ============================================================================

struct PolygonNode;
impl NodeOp for PolygonNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "polygon".into(),
            category: "curve".into(),
            description: "Create a regular closed polygon in the XY plane.".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Polygon center"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Circumradius (> 0)"),
                port("sides", ValueType::Int, ParamAccess::Item, Some(json!(6)), "Number of sides (>= 3)"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Closed polygon polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "radius", "sides"], "curve", |row| {
            let sides = require_count(row[2].as_int()?, "polygon sides")?;
            Ok(Value::Curve(Polyline::polygon(
                row[0].as_point()?,
                row[1].as_number()?,
                sides,
            )?))
        })
    }
}

struct RectangleNode;
impl NodeOp for RectangleNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "rectangle".into(),
            category: "curve".into(),
            description: "Create an axis-aligned closed rectangle in the XY plane.".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Rectangle center"),
                port("width", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Width along X (> 0)"),
                port("depth", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Depth along Y (> 0)"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Closed rectangle polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "width", "depth"], "curve", |row| {
            Ok(Value::Curve(Polyline::rectangle(
                row[0].as_point()?,
                row[1].as_number()?,
                row[2].as_number()?,
            )?))
        })
    }
}

struct PolylineNode;
impl NodeOp for PolylineNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "polyline".into(),
            category: "curve".into(),
            description: "Build a polyline curve from a list of 3D points.".into(),
            inputs: vec![
                port("points", ValueType::Point, ParamAccess::List, None, "Ordered control points"),
                port("closed", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Whether to close the loop"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Constructed polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "points", &["closed"], "curve", |list, row| {
            let pts: Vec<DVec3> = list.iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let closed = row[0].as_bool()?;
            Ok(vec![Value::Curve(Polyline::new(pts, closed)?)])
        })
    }
}

struct LineNode;
impl NodeOp for LineNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "line".into(),
            category: "curve".into(),
            description: "Straight line from `start` to `end` (an open 2-point polyline). Item access: a list of starts and a list of ends make one line per pair, e.g. the struts of a truss for `multipipe`.".into(),
            inputs: vec![
                port("start", ValueType::Point, ParamAccess::Item, None, "Start point"),
                port("end", ValueType::Point, ParamAccess::Item, None, "End point (must differ from start)"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Open 2-point polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["start", "end"], "curve", |row| {
            let (start, end) = (row[0].as_point()?, row[1].as_point()?);
            if start.distance_squared(end) <= 1e-18 {
                return Err(CoreError::InvalidParameter(format!(
                    "line start and end are the same point {start}"
                )));
            }
            Ok(Value::Curve(Polyline::new(vec![start, end], false)?))
        })
    }
}

struct BezierCurveNode;
impl NodeOp for BezierCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "bezier_curve".into(),
            category: "curve".into(),
            description: "Evaluate an arbitrary-degree Bezier curve sampled into `segments` subdivisions.".into(),
            inputs: vec![
                port("points", ValueType::Point, ParamAccess::List, None, "Ordered Bezier control points (>= 2)"),
                port("segments", ValueType::Int, ParamAccess::Item, Some(json!(24)), "Number of curve segments"),
                port("closed", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Close curve back to start control point"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Sampled Bezier polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "points", &["segments", "closed"], "curve", |list, row| {
            let pts: Vec<DVec3> = list.iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let segments = require_count(row[0].as_int()?, "bezier segments")?;
            let closed = row[1].as_bool()?;
            Ok(vec![Value::Curve(Polyline::bezier(&pts, segments, closed)?)])
        })
    }
}

struct BSplineCurveNode;
impl NodeOp for BSplineCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "bspline_curve".into(),
            category: "curve".into(),
            description: "Evaluate a clamped open or periodic closed B-Spline curve (NURBS with uniform weights).".into(),
            inputs: vec![
                port("points", ValueType::Point, ParamAccess::List, None, "Ordered control points (>= degree + 1)"),
                port("degree", ValueType::Int, ParamAccess::Item, Some(json!(3)), "Spline degree (e.g., 2=quadratic, 3=cubic)"),
                port("segments", ValueType::Int, ParamAccess::Item, Some(json!(32)), "Number of sampled curve segments"),
                port("closed", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Periodic closed spline loop"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Sampled B-Spline polyline")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "points", &["degree", "segments", "closed"], "curve", |list, row| {
            let pts: Vec<DVec3> = list.iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let degree = require_non_negative_usize(row[0].as_int()?, "bspline degree")?;
            let segments = require_count(row[1].as_int()?, "bspline segments")?;
            let closed = row[2].as_bool()?;
            Ok(vec![Value::Curve(Polyline::bspline(&pts, degree, segments, closed)?)])
        })
    }
}

struct SpaceTrussDishNode;
impl NodeOp for SpaceTrussDishNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "space_truss_dish".into(),
            category: "curve".into(),
            description: "Generate a double-layer offset square space-truss dish/basket network (chords, diagonal webs, and combined struts).".into(),
            inputs: vec![
                port("bays_x", ValueType::Int, ParamAccess::Item, Some(json!(5)), "Number of bays along upper X rim (>= 2)"),
                port("bays_y", ValueType::Int, ParamAccess::Item, Some(json!(5)), "Number of bays along upper Y rim (>= 2)"),
                port("top_size_x", ValueType::Number, ParamAccess::Item, Some(json!(12.0)), "Outer top rim width along X"),
                port("top_size_y", ValueType::Number, ParamAccess::Item, Some(json!(12.0)), "Outer top rim depth along Y"),
                port("bottom_size_x", ValueType::Number, ParamAccess::Item, Some(json!(8.2)), "Flat bottom base width along X"),
                port("bottom_size_y", ValueType::Number, ParamAccess::Item, Some(json!(8.2)), "Flat bottom base depth along Y"),
                port("height", ValueType::Number, ParamAccess::Item, Some(json!(3.4)), "Rim height above z = 0"),
                port("floor_z", ValueType::Number, ParamAccess::Item, Some(json!(0.75)), "Inner upper floor elevation above z = 0"),
            ],
            outputs: vec![
                out_port("chords", ValueType::Curve, "Upper and lower orthogonal chord struts"),
                out_port("webs", ValueType::Curve, "Diagonal web struts connecting lower and upper layers"),
                out_port("all_struts", ValueType::Curve, "All chords and webs combined"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let first = |k: &str| -> Result<&Value, CoreError> {
            require_input(inputs, k)?
                .iter_items()
                .next()
                .ok_or_else(|| CoreError::InvalidParameter(format!("missing '{k}'")))
        };
        let bays_x = require_count(first("bays_x")?.as_int()?, "bays_x")?;
        let bays_y = require_count(first("bays_y")?.as_int()?, "bays_y")?;
        let bays = require_bounded_product(bays_x, bays_y, "bays_x * bays_y")?;
        // The frame has exactly 8 struts per bay (4 chords and 4 webs).
        require_bounded_product(bays, 8, "space_truss_dish strut count")?;
        let top_x = first("top_size_x")?.as_number()?;
        let top_y = first("top_size_y")?.as_number()?;
        let bot_x = first("bottom_size_x")?.as_number()?;
        let bot_y = first("bottom_size_y")?.as_number()?;
        let height = first("height")?.as_number()?;
        let floor_z = first("floor_z")?.as_number()?;

        let frame = space_truss_dish(SpaceTrussSpec {
            bays_x,
            bays_y,
            top_size_x: top_x,
            top_size_y: top_y,
            bottom_size_x: bot_x,
            bottom_size_y: bot_y,
            height,
            floor_z,
        })?;
        let chord_vals: Vec<Value> = frame.chords.into_iter().map(Value::Curve).collect();
        let web_vals: Vec<Value> = frame.webs.into_iter().map(Value::Curve).collect();
        let mut all_vals = Vec::with_capacity(chord_vals.len() + web_vals.len());
        all_vals.extend(chord_vals.iter().cloned());
        all_vals.extend(web_vals.iter().cloned());

        let mut out = BTreeMap::new();
        out.insert("chords".into(), DataTree::from_list(chord_vals));
        out.insert("webs".into(), DataTree::from_list(web_vals));
        out.insert("all_struts".into(), DataTree::from_list(all_vals));
        Ok(out)
    }
}

struct MoveCurveNode;
impl NodeOp for MoveCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "move_curve".into(),
            category: "transform".into(),
            description: "Translate a curve by a vector.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Input curve"),
                port("vector", ValueType::Vector, ParamAccess::Item, None, "Translation vector"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Translated curve")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "vector"], "curve", |row| {
            Ok(Value::Curve(row[0].as_curve()?.translate(row[1].as_vector()?)?))
        })
    }
}

struct RotateCurveNode;
impl NodeOp for RotateCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "rotate_curve".into(),
            category: "transform".into(),
            description: "Rotate a curve around an axis passing through `origin` by `angle_deg` degrees.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Input curve"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of rotation"),
                port("axis", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Rotation axis vector"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Rotation angle in degrees"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Rotated curve")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "origin", "axis", "angle_deg"], "curve", |row| {
            Ok(Value::Curve(row[0].as_curve()?.rotate_axis(
                row[1].as_point()?,
                row[2].as_vector()?,
                row[3].as_number()?,
            )?))
        })
    }
}

struct ScaleCurveNode;
impl NodeOp for ScaleCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scale_curve".into(),
            category: "transform".into(),
            description: "Uniformly scale a curve around `origin` by `factor`.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Input curve"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of scaling"),
                port("factor", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Uniform scale multiplier"),
            ],
            outputs: vec![out_port("curve", ValueType::Curve, "Scaled curve")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "origin", "factor"], "curve", |row| {
            let factor = row[2].as_number()?;
            Ok(Value::Curve(row[0].as_curve()?.scale_about(
                row[1].as_point()?,
                DVec3::splat(factor),
            )?))
        })
    }
}

struct CurveLengthNode;
impl NodeOp for CurveLengthNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "curve_length".into(),
            category: "curve".into(),
            description: "Total length of a curve (the closing segment of a closed curve included).".into(),
            inputs: vec![port("curve", ValueType::Curve, ParamAccess::Item, None, "Curve to measure")],
            outputs: vec![out_port("length", ValueType::Number, "Arc length")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve"], "length", |row| Ok(Value::Number(row[0].as_curve()?.length()?)))
    }
}

struct DivideCurveNode;
impl NodeOp for DivideCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "divide_curve".into(),
            category: "curve".into(),
            description: "Divide a curve into `count` segments of equal length. An open curve gives `count + 1` points (both ends); a closed curve gives `count` points (its end is its start). Several curves give one branch each.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Curve to divide"),
                port("count", ValueType::Int, ParamAccess::Item, Some(json!(10)), "Number of segments (>= 1)"),
            ],
            outputs: vec![
                out_port("points", ValueType::Point, "Division points in order along the curve"),
                out_port("t", ValueType::Number, "Normalized length parameter of each point (0 = start, 1 = end)"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_generator_node_multi(inputs, &["curve", "count"], &["points", "t"], |row| {
            let curve = row[0].as_curve()?;
            let count = require_non_negative_usize(row[1].as_int()?, "divide_curve count")?;
            let count = require_bounded_count(count, "divide_curve count")?;
            let (points, ts): (Vec<Value>, Vec<Value>) = curve
                .divide(count)?
                .into_iter()
                .map(|(p, t)| (Value::Point(p), Value::Number(t)))
                .unzip();
            Ok(vec![points, ts])
        })
    }
}

struct PointOnCurveNode;
impl NodeOp for PointOnCurveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "point_on_curve".into(),
            category: "curve".into(),
            description: "Point at a fraction `t` of a curve's length (0 = start, 0.5 = halfway, 1 = end).".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Curve to evaluate"),
                port("t", ValueType::Number, ParamAccess::Item, Some(json!(0.5)), "Normalized length parameter in [0, 1]"),
            ],
            outputs: vec![out_port("point", ValueType::Point, "Point on the curve")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "t"], "point", |row| {
            Ok(Value::Point(row[0].as_curve()?.point_at(row[1].as_number()?)?))
        })
    }
}

struct CurveClosestPointNode;
impl NodeOp for CurveClosestPointNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "curve_closest_point".into(),
            category: "curve".into(),
            description: "Closest point on a curve to a test point, with its normalized length parameter and distance (e.g. for attractor curves).".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Curve to search"),
                port("point", ValueType::Point, ParamAccess::Item, None, "Test point"),
            ],
            outputs: vec![
                out_port("point", ValueType::Point, "Closest point on the curve"),
                out_port("t", ValueType::Number, "Normalized length parameter of that point in [0, 1]"),
                out_port("distance", ValueType::Number, "Distance from the test point"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node_multi(inputs, &["curve", "point"], &["point", "t", "distance"], |row| {
            let (p, t, d) = row[0].as_curve()?.closest_point(row[1].as_point()?)?;
            Ok(vec![Value::Point(p), Value::Number(t), Value::Number(d)])
        })
    }
}

// ============================================================================
// Meshes
// ============================================================================

struct BoxNode;
impl NodeOp for BoxNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "box".into(),
            category: "mesh".into(),
            description: "Create a watertight axis-aligned box mesh centered at `center`.".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Box center"),
                port("size_x", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along X (> 0)"),
                port("size_y", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along Y (> 0)"),
                port("size_z", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along Z (> 0)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Watertight box mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "size_x", "size_y", "size_z"], "mesh", |row| {
            let size = DVec3::new(row[1].as_number()?, row[2].as_number()?, row[3].as_number()?);
            Ok(Value::Mesh(Mesh::box_centered(row[0].as_point()?, size)?))
        })
    }
}

struct MeshPlaneNode;
impl NodeOp for MeshPlaneNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "mesh_plane".into(),
            category: "mesh".into(),
            description: "Create a flat rectangular grid mesh in the XY plane centered at `center`, with `u_count` x `v_count` quads split into triangles (diagonals alternate in a checkerboard). A starting surface for `form_find`.".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Plane center"),
                port("width", ValueType::Number, ParamAccess::Item, Some(json!(10.0)), "Size along X (> 0)"),
                port("depth", ValueType::Number, ParamAccess::Item, Some(json!(10.0)), "Size along Y (> 0)"),
                port("u_count", ValueType::Int, ParamAccess::Item, Some(json!(10)), "Number of quads along X (>= 1)"),
                port("v_count", ValueType::Int, ParamAccess::Item, Some(json!(10)), "Number of quads along Y (>= 1)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Flat grid mesh, faces pointing +Z")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "width", "depth", "u_count", "v_count"], "mesh", |row| {
            let u = require_count(row[3].as_int()?, "u_count")?;
            let v = require_count(row[4].as_int()?, "v_count")?;
            require_bounded_product(u + 1, v + 1, "mesh_plane vertices")?;
            Ok(Value::Mesh(Mesh::plane(row[0].as_point()?, row[1].as_number()?, row[2].as_number()?, u, v)?))
        })
    }
}

struct MeshBoundaryPointsNode;
impl NodeOp for MeshBoundaryPointsNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "mesh_boundary_points".into(),
            category: "mesh".into(),
            description: "List the points on the open boundary of the meshes in each branch (naked vertices: on an edge used by only one face). Vertices closer than `tolerance` are welded first, across all meshes in the branch, so a seam shared by two meshes is not boundary and each point is listed once. Useful as anchors for `form_find` or supports for `truss_analysis`.".into(),
            inputs: vec![
                port("meshes", ValueType::Mesh, ParamAccess::List, None, "Meshes whose boundary points to list"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.001)), "Weld distance in model units (> 0); use the same value as `form_find`"),
            ],
            outputs: vec![out_port("points", ValueType::Point, "Boundary points of the welded meshes in the branch, each once, in mesh then vertex order")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "meshes", &["tolerance"], "points", |list, row| {
            let meshes: Vec<&Mesh> = list.iter().map(Value::as_mesh).collect::<Result<_, _>>()?;
            let points = algo_core::mesh_boundary_points(&meshes, row[0].as_number()?)?;
            Ok(points.into_iter().map(Value::Point).collect())
        })
    }
}

struct CylinderNode;
impl NodeOp for CylinderNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "cylinder".into(),
            category: "mesh".into(),
            description: "Create a watertight Z-aligned cylinder mesh starting at `base`.".into(),
            inputs: vec![
                port("base", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of bottom cap"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Cylinder radius (> 0)"),
                port("height", ValueType::Number, ParamAccess::Item, Some(json!(2.0)), "Cylinder height (> 0)"),
                port("segments", ValueType::Int, ParamAccess::Item, Some(json!(24)), "Radial subdivisions (>= 3)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Watertight cylinder mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["base", "radius", "height", "segments"], "mesh", |row| {
            let segs = require_count(row[3].as_int()?, "cylinder segments")?;
            Ok(Value::Mesh(Mesh::cylinder(
                row[0].as_point()?,
                row[1].as_number()?,
                row[2].as_number()?,
                segs,
            )?))
        })
    }
}

struct SphereNode;
impl NodeOp for SphereNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "sphere".into(),
            category: "mesh".into(),
            description: "Create a watertight UV sphere mesh centered at `center`.".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Sphere center"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Sphere radius (> 0)"),
                port("u_segments", ValueType::Int, ParamAccess::Item, Some(json!(24)), "Longitudinal segments (>= 3)"),
                port("v_segments", ValueType::Int, ParamAccess::Item, Some(json!(16)), "Latitudinal segments (>= 2)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Watertight sphere mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "radius", "u_segments", "v_segments"], "mesh", |row| {
            let u = require_count(row[2].as_int()?, "sphere u_segments")?;
            let v = require_count(row[3].as_int()?, "sphere v_segments")?;
            require_bounded_product(u, v, "sphere u_segments * v_segments")?;
            Ok(Value::Mesh(Mesh::sphere(
                row[0].as_point()?,
                row[1].as_number()?,
                u,
                v,
            )?))
        })
    }
}

struct ExtrudeNode;
impl NodeOp for ExtrudeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "extrude".into(),
            category: "mesh".into(),
            description: "Extrude a polyline curve along `vector` into a triangle mesh.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Profile polyline"),
                port("vector", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Extrusion vector"),
                port("cap", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Cap ends when profile is closed"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Extruded mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "vector", "cap"], "mesh", |row| {
            Ok(Value::Mesh(Mesh::extrude(
                row[0].as_curve()?,
                row[1].as_vector()?,
                row[2].as_bool()?,
            )?))
        })
    }
}

struct LoftNode;
impl NodeOp for LoftNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "loft".into(),
            category: "mesh".into(),
            description: "Loft an ordered list of curves (matching vertex count) into a triangle mesh.".into(),
            inputs: vec![
                port("curves", ValueType::Curve, ParamAccess::List, None, "Ordered section curves"),
                port("cap", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Cap both ends when sections are closed"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Lofted mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "curves", &["cap"], "mesh", |list, row| {
            let curves: Vec<Polyline> = list
                .iter()
                .map(|v| v.as_curve().cloned())
                .collect::<Result<_, _>>()?;
            let cap = row[0].as_bool()?;
            Ok(vec![Value::Mesh(Mesh::loft(&curves, cap)?)])
        })
    }
}

struct MultiPipeNode;
impl NodeOp for MultiPipeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "multipipe".into(),
            category: "mesh".into(),
            description: "Thicken a network of 3D curves into a single watertight, organically blended lattice mesh.".into(),
            inputs: vec![
                port("curves", ValueType::Curve, ParamAccess::List, None, "Strut / wireframe curves"),
                port("radius", ValueType::Number, ParamAccess::List, Some(json!(0.14)), "Strut pipe radius (> 0): one value for every curve, or one value per curve in the same order"),
                port("blend", ValueType::Number, ParamAccess::Item, Some(json!(0.09)), "Organic smooth junction blend radius (>= 0)"),
                port("voxel_size", ValueType::Number, ParamAccess::Item, Some(json!(0.075)), "Surface Nets sampling resolution (> 0)"),
                port("smooth_iters", ValueType::Int, ParamAccess::Item, Some(json!(2)), "Post-extraction Taubin smoothing iterations (0..=1000)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Seamless watertight MultiPipe mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let ports = ["curves", "radius", "blend", "voxel_size", "smooth_iters"];
        let trees: Vec<&DataTree<Value>> = ports
            .iter()
            .map(|name| {
                inputs.get(*name).ok_or_else(|| {
                    CoreError::InvalidParameter(format!("missing input port '{name}'"))
                })
            })
            .collect::<Result<_, _>>()?;

        // `curves` and `radius` are both read a whole branch at a time; the other ports are
        // items, and each matched row of them makes one mesh, as with any list node.
        let mut out_tree = DataTree::new();
        for (path, slices) in DataTree::match_branches(&trees) {
            let curves: Vec<Polyline> = slices[0]
                .iter()
                .map(|v| v.as_curve().cloned())
                .collect::<Result<_, _>>()?;
            let radii: Vec<f64> = slices[1].iter().map(Value::as_number).collect::<Result<_, _>>()?;
            let radii = match radii.len() {
                1 => vec![radii[0]; curves.len()],
                n if n == curves.len() => radii,
                n => {
                    return Err(CoreError::InvalidParameter(format!(
                        "multipipe radius has {n} values for {} curves in branch {path}; give one radius for all curves or one per curve",
                        curves.len()
                    )));
                }
            };
            let mut meshes = Vec::new();
            for row in zip_longest(&slices[2..]) {
                let smooth_iters =
                    require_non_negative_usize(row[2].as_int()?, "multipipe smooth_iters")?;
                meshes.push(Value::Mesh(multipipe_radii(
                    &curves,
                    &radii,
                    row[0].as_number()?,
                    row[1].as_number()?,
                    smooth_iters,
                )?));
            }
            out_tree.insert_branch(path, meshes);
        }

        let mut out = BTreeMap::new();
        out.insert("mesh".to_string(), out_tree);
        Ok(out)
    }
}

struct ColorByCurvesNode;
impl NodeOp for ColorByCurvesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "color_by_curves".into(),
            category: "mesh".into(),
            description: "Assign per-face RGB colors (`[r, g, b]` in 0..255) by proximity to `curves_a` vs `curves_b`.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input mesh"),
                port("curves_a", ValueType::Curve, ParamAccess::List, None, "Primary curve group"),
                port("curves_b", ValueType::Curve, ParamAccess::List, None, "Secondary curve group"),
                port("color_a", ValueType::Vector, ParamAccess::Item, Some(json!([242.0, 192.0, 34.0])), "RGB color for primary group (0..255)"),
                port("color_b", ValueType::Vector, ParamAccess::Item, Some(json!([78.0, 82.0, 88.0])), "RGB color for secondary group (0..255)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Colored mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let to_rgb = |v: DVec3| -> [u8; 3] {
            [
                v.x.clamp(0.0, 255.0).round() as u8,
                v.y.clamp(0.0, 255.0).round() as u8,
                v.z.clamp(0.0, 255.0).round() as u8,
            ]
        };
        let curves_a: Vec<Polyline> = require_input(inputs, "curves_a")?
            .iter_items()
            .map(|v| v.as_curve().cloned())
            .collect::<Result<_, _>>()?;
        let curves_b: Vec<Polyline> = require_input(inputs, "curves_b")?
            .iter_items()
            .map(|v| v.as_curve().cloned())
            .collect::<Result<_, _>>()?;

        eval_item_node(inputs, &["mesh", "color_a", "color_b"], "mesh", |row| {
            let mesh = row[0].as_mesh()?;
            let ca = to_rgb(row[1].as_vector()?);
            let cb = to_rgb(row[2].as_vector()?);
            Ok(Value::Mesh(color_mesh_by_curves(
                mesh, &curves_a, &curves_b, ca, cb,
            )?))
        })
    }
}

struct MoveMeshNode;
impl NodeOp for MoveMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "move_mesh".into(),
            category: "transform".into(),
            description: "Translate a mesh by a vector.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input mesh"),
                port("vector", ValueType::Vector, ParamAccess::Item, None, "Translation vector"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Translated mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["mesh", "vector"], "mesh", |row| {
            Ok(Value::Mesh(row[0].as_mesh()?.translate(row[1].as_vector()?)?))
        })
    }
}

struct RotateMeshNode;
impl NodeOp for RotateMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "rotate_mesh".into(),
            category: "transform".into(),
            description: "Rotate a mesh around an axis passing through `origin` by `angle_deg` degrees.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input mesh"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of rotation"),
                port("axis", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Rotation axis vector"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Rotation angle in degrees"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Rotated mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["mesh", "origin", "axis", "angle_deg"], "mesh", |row| {
            Ok(Value::Mesh(row[0].as_mesh()?.rotate_axis(
                row[1].as_point()?,
                row[2].as_vector()?,
                row[3].as_number()?,
            )?))
        })
    }
}

struct ScaleMeshNode;
impl NodeOp for ScaleMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scale_mesh".into(),
            category: "transform".into(),
            description: "Non-uniformly scale a mesh around `origin` by vector `factor`.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input mesh"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of scaling"),
                port("factor", ValueType::Vector, ParamAccess::Item, Some(json!([1.0, 1.0, 1.0])), "Per-axis scale factors [sx, sy, sz]"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Scaled mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["mesh", "origin", "factor"], "mesh", |row| {
            Ok(Value::Mesh(row[0].as_mesh()?.scale_about(
                row[1].as_point()?,
                row[2].as_vector()?,
            )?))
        })
    }
}

struct MergeMeshNode;
impl NodeOp for MergeMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "merge_mesh".into(),
            category: "mesh".into(),
            description: "Combine a list of meshes in each branch into a single triangle mesh.".into(),
            inputs: vec![port("meshes", ValueType::Mesh, ParamAccess::List, None, "Meshes to combine")],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Combined mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "meshes", &[], "mesh", |list, _| {
            let meshes: Vec<&Mesh> = list
                .iter()
                .map(Value::as_mesh)
                .collect::<Result<_, _>>()?;
            Ok(vec![Value::Mesh(Mesh::merge(&meshes)?)])
        })
    }
}

struct SubdivideMeshNode;
impl NodeOp for SubdivideMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "subdivide_mesh".into(),
            category: "mesh".into(),
            description: "Smoothly refine a triangle mesh using Loop subdivision (4x faces per iteration, max 6).".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input triangle mesh"),
                port("iterations", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Subdivision iterations (0..=6)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Subdivided mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["mesh", "iterations"], "mesh", |row| {
            let iters = require_non_negative_usize(row[1].as_int()?, "subdivide_mesh iterations")?;
            Ok(Value::Mesh(row[0].as_mesh()?.subdivide_loop(iters)?))
        })
    }
}

struct SmoothMeshNode;
impl NodeOp for SmoothMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "smooth_mesh".into(),
            category: "mesh".into(),
            description: "Apply non-shrinking Taubin smoothing to a triangle mesh.".into(),
            inputs: vec![
                port("mesh", ValueType::Mesh, ParamAccess::Item, None, "Input triangle mesh"),
                port("iterations", ValueType::Int, ParamAccess::Item, Some(json!(2)), "Smoothing iterations (0..=1000)"),
                port("factor", ValueType::Number, ParamAccess::Item, Some(json!(0.5)), "Smoothing strength lambda in (0, 1)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Smoothed mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["mesh", "iterations", "factor"], "mesh", |row| {
            let iters = require_non_negative_usize(row[1].as_int()?, "smooth_mesh iterations")?;
            let factor = row[2].as_number()?;
            Ok(Value::Mesh(row[0].as_mesh()?.smooth_taubin(iters, factor)?))
        })
    }
}

struct CsgUnionNode;
impl NodeOp for CsgUnionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "csg_union".into(),
            category: "boolean".into(),
            description: "Solid boolean union (`a ∪ b`) of two watertight meshes.".into(),
            inputs: vec![
                port("a", ValueType::Mesh, ParamAccess::Item, None, "First solid mesh"),
                port("b", ValueType::Mesh, ParamAccess::Item, None, "Second solid mesh"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Union solid mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "mesh", |row| {
            Ok(Value::Mesh(csg::boolean(row[0].as_mesh()?, row[1].as_mesh()?, CsgOp::Union)?))
        })
    }
}

struct CsgDifferenceNode;
impl NodeOp for CsgDifferenceNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "csg_difference".into(),
            category: "boolean".into(),
            description: "Solid boolean difference (`a \\ b`), subtracting mesh `b` from mesh `a`.".into(),
            inputs: vec![
                port("a", ValueType::Mesh, ParamAccess::Item, None, "Base solid mesh"),
                port("b", ValueType::Mesh, ParamAccess::Item, None, "Subtracting cutter mesh"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Difference solid mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "mesh", |row| {
            Ok(Value::Mesh(csg::boolean(row[0].as_mesh()?, row[1].as_mesh()?, CsgOp::Difference)?))
        })
    }
}

struct CsgIntersectionNode;
impl NodeOp for CsgIntersectionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "csg_intersection".into(),
            category: "boolean".into(),
            description: "Solid boolean intersection (`a ∩ b`), keeping only overlapping volume.".into(),
            inputs: vec![
                port("a", ValueType::Mesh, ParamAccess::Item, None, "First solid mesh"),
                port("b", ValueType::Mesh, ParamAccess::Item, None, "Second solid mesh"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Intersection solid mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b"], "mesh", |row| {
            Ok(Value::Mesh(csg::boolean(row[0].as_mesh()?, row[1].as_mesh()?, CsgOp::Intersection)?))
        })
    }
}

// ============================================================================
// Exact NURBS B-Rep CAD Solids (STEP exportable)
// ============================================================================

struct BrepBoxNode;
impl NodeOp for BrepBoxNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_box".into(),
            category: "brep".into(),
            description: "Create an exact 6-plane NURBS B-Rep box solid centered at `center` (exports to STEP).".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Box center"),
                port("size_x", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along X (> 0)"),
                port("size_y", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along Y (> 0)"),
                port("size_z", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Dimension along Z (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Exact B-Rep box solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "size_x", "size_y", "size_z"], "brep", |row| {
            let size = DVec3::new(row[1].as_number()?, row[2].as_number()?, row[3].as_number()?);
            Ok(Value::Brep(Brep::box_centered(row[0].as_point()?, size)?))
        })
    }
}

struct BrepCylinderNode;
impl NodeOp for BrepCylinderNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_cylinder".into(),
            category: "brep".into(),
            description: "Create an exact NURBS cylinder B-Rep solid along +Z starting at `base` (exports to STEP).".into(),
            inputs: vec![
                port("base", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of bottom cap"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Cylinder radius (> 0)"),
                port("height", ValueType::Number, ParamAccess::Item, Some(json!(2.0)), "Cylinder height (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Exact NURBS cylinder solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["base", "radius", "height"], "brep", |row| {
            Ok(Value::Brep(Brep::cylinder(
                row[0].as_point()?,
                row[1].as_number()?,
                row[2].as_number()?,
            )?))
        })
    }
}

struct BrepSphereNode;
impl NodeOp for BrepSphereNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_sphere".into(),
            category: "brep".into(),
            description: "Create an exact rational NURBS sphere B-Rep solid centered at `center` (exports to STEP).".into(),
            inputs: vec![
                port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Sphere center"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Sphere radius (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Exact NURBS sphere solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["center", "radius"], "brep", |row| {
            Ok(Value::Brep(Brep::sphere(row[0].as_point()?, row[1].as_number()?)?))
        })
    }
}

struct BrepExtrudeNode;
impl NodeOp for BrepExtrudeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_extrude".into(),
            category: "brep".into(),
            description: "Extrude a closed planar curve along `vector` into an exact B-Rep solid (exports to STEP).".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Closed planar profile curve"),
                port("vector", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Extrusion vector"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Extruded B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "vector"], "brep", |row| {
            Ok(Value::Brep(Brep::extrude_curve(
                row[0].as_curve()?,
                row[1].as_vector()?,
            )?))
        })
    }
}

struct BrepExtrudeHolesNode;
impl NodeOp for BrepExtrudeHolesNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_extrude_holes".into(),
            category: "brep".into(),
            description: "Extrude a closed planar outline with closed hole curves along `vector` into one exact B-Rep solid: a plate with windows or through-holes, built as one face with inner loops and swept once, so no booleans run (exports to STEP). Holes lie in the outline's plane, strictly inside it, not touching the outline, each other or themselves, and not nested; windings do not matter. Every outline in a branch gets all the holes in that branch.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Closed planar outline curve"),
                port("holes", ValueType::Curve, ParamAccess::List, None, "Closed hole curves inside the outline, in its plane"),
                port("vector", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Extrusion vector (not in the outline's plane)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Extruded B-Rep solid with through-holes")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "holes", &["curve", "vector"], "brep", |list, row| {
            let holes: Vec<Polyline> = list.iter().map(|v| v.as_curve().cloned()).collect::<Result<_, _>>()?;
            Ok(vec![Value::Brep(Brep::extrude_curve_with_holes(
                row[0].as_curve()?,
                &holes,
                row[1].as_vector()?,
            )?)])
        })
    }
}

struct BrepRevolveNode;
impl NodeOp for BrepRevolveNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_revolve".into(),
            category: "brep".into(),
            description: "Revolve a planar profile curve around `(origin, axis)` by `angle_deg` into an exact NURBS B-Rep solid.".into(),
            inputs: vec![
                port("curve", ValueType::Curve, ParamAccess::Item, None, "Profile curve (closed planar cross-section, or open axis-to-axis profile for 360°)"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Point on revolution axis"),
                port("axis", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Revolution axis direction"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(360.0)), "Sweep angle in degrees"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Revolved NURBS B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["curve", "origin", "axis", "angle_deg"], "brep", |row| {
            Ok(Value::Brep(Brep::revolve_curve(
                row[0].as_curve()?,
                row[1].as_point()?,
                row[2].as_vector()?,
                row[3].as_number()?,
            )?))
        })
    }
}

struct BrepLoftNode;
impl NodeOp for BrepLoftNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_loft".into(),
            category: "brep".into(),
            description: "Loft closed planar curves (matching point counts) into an exact ruled B-Rep solid (exports to STEP).".into(),
            inputs: vec![port("curves", ValueType::Curve, ParamAccess::List, None, "Ordered closed section curves")],
            outputs: vec![out_port("brep", ValueType::Brep, "Lofted B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "curves", &[], "brep", |list, _| {
            let curves: Vec<Polyline> = list
                .iter()
                .map(|v| v.as_curve().cloned())
                .collect::<Result<_, _>>()?;
            Ok(vec![Value::Brep(Brep::loft_curves(&curves)?)])
        })
    }
}

struct BrepPipeNode;
impl NodeOp for BrepPipeNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_pipe".into(),
            category: "brep".into(),
            description: "Build exact NURBS cylindrical struts along a curve network with optional deduplicated NURBS spheres at nodes, or merge each connected component into one closed exact NURBS solid when `merge` is true (exports compact NURBS STEP).".into(),
            inputs: vec![
                port("curves", ValueType::Curve, ParamAccess::List, None, "Strut / wireframe curves"),
                port("radius", ValueType::Number, ParamAccess::Item, Some(json!(0.11)), "Cylindrical strut radius (> 0)"),
                port("node_radius", ValueType::Number, ParamAccess::Item, Some(json!(0.15)), "Optional sphere radius at unique vertices (0 disables spheres; must be > radius when merge is true)"),
                port("merge", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "When true, merge each connected component into one single closed exact NURBS solid (requires node_radius > radius)"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.01)), "Intersection tolerance (> 0) used when merge is true"),
            ],
            outputs: vec![out_port("breps", ValueType::Brep, "Exact NURBS cylindrical struts and optional node spheres, or one merged solid per connected component when merge is true")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(
            inputs,
            "curves",
            &["radius", "node_radius", "merge", "tolerance"],
            "breps",
            |list, row| {
                let curves: Vec<Polyline> = list
                    .iter()
                    .map(|v| v.as_curve().cloned())
                    .collect::<Result<_, _>>()?;
                let radius = row[0].as_number()?;
                let node_radius = row[1].as_number()?;
                let merge = row[2].as_bool()?;
                let tolerance = row[3].as_number()?;
                let solids = if merge {
                    Brep::pipe_network_merged(&curves, radius, node_radius, tolerance)?
                } else {
                    Brep::pipe_network(&curves, radius, node_radius)?
                };
                Ok(solids.into_iter().map(Value::Brep).collect())
            },
        )
    }
}

struct MoveBrepNode;
impl NodeOp for MoveBrepNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "move_brep".into(),
            category: "transform".into(),
            description: "Translate an exact B-Rep solid by `vector`.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "Input B-Rep solid"),
                port("vector", ValueType::Vector, ParamAccess::Item, None, "Translation vector"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Translated B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["brep", "vector"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.translate(row[1].as_vector()?)?))
        })
    }
}

struct RotateBrepNode;
impl NodeOp for RotateBrepNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "rotate_brep".into(),
            category: "transform".into(),
            description: "Rotate an exact B-Rep solid around `(origin, axis)` by `angle_deg` degrees.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "Input B-Rep solid"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of rotation"),
                port("axis", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 1.0])), "Rotation axis"),
                port("angle_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Rotation angle in degrees"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Rotated B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["brep", "origin", "axis", "angle_deg"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.rotate_axis(
                row[1].as_point()?,
                row[2].as_vector()?,
                row[3].as_number()?,
            )?))
        })
    }
}

struct ScaleBrepNode;
impl NodeOp for ScaleBrepNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "scale_brep".into(),
            category: "transform".into(),
            description: "Scale an exact B-Rep solid around `origin` by positive `[sx, sy, sz]` factors.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "Input B-Rep solid"),
                port("origin", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Center of scaling"),
                port("factor", ValueType::Vector, ParamAccess::Item, Some(json!([1.0, 1.0, 1.0])), "Positive scale factors [sx, sy, sz]"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Scaled B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["brep", "origin", "factor"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.scale_about(
                row[1].as_point()?,
                row[2].as_vector()?,
            )?))
        })
    }
}

struct BrepUnionNode;
impl NodeOp for BrepUnionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_union".into(),
            category: "brep".into(),
            description: "Exact NURBS B-Rep solid boolean union (`a ∪ b`).".into(),
            inputs: vec![
                port("a", ValueType::Brep, ParamAccess::Item, None, "First B-Rep solid"),
                port("b", ValueType::Brep, ParamAccess::Item, None, "Second B-Rep solid"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.01)), "Intersection tolerance (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Union B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b", "tolerance"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.union(row[1].as_brep()?, row[2].as_number()?)?))
        })
    }
}

struct BrepUnionAllNode;
impl NodeOp for BrepUnionAllNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_union_all".into(),
            category: "brep".into(),
            description: "Exact NURBS B-Rep boolean union of a list of solids; overlapping clusters merge into one solid each and disjoint solids stay separate.".into(),
            inputs: vec![
                port("breps", ValueType::Brep, ParamAccess::List, None, "B-Rep solids to union"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.01)), "Intersection tolerance (> 0)"),
            ],
            outputs: vec![out_port(
                "breps",
                ValueType::Brep,
                "Merged B-Rep solids (one per overlapping cluster)",
            )],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_list_node(inputs, "breps", &["tolerance"], "breps", |list, row| {
            let breps: Vec<&Brep> = list
                .iter()
                .map(Value::as_brep)
                .collect::<Result<_, _>>()?;
            let tol = row[0].as_number()?;
            let merged = Brep::union_all(&breps, tol)?;
            Ok(merged.into_iter().map(Value::Brep).collect())
        })
    }
}

struct BrepDifferenceNode;
impl NodeOp for BrepDifferenceNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_difference".into(),
            category: "brep".into(),
            description: "Exact NURBS B-Rep solid boolean difference (`a \\ b`).".into(),
            inputs: vec![
                port("a", ValueType::Brep, ParamAccess::Item, None, "Base B-Rep solid"),
                port("b", ValueType::Brep, ParamAccess::Item, None, "Cutter B-Rep solid"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.01)), "Intersection tolerance (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Difference B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b", "tolerance"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.difference(row[1].as_brep()?, row[2].as_number()?)?))
        })
    }
}

struct BrepIntersectionNode;
impl NodeOp for BrepIntersectionNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_intersection".into(),
            category: "brep".into(),
            description: "Exact NURBS B-Rep solid boolean intersection (`a ∩ b`).".into(),
            inputs: vec![
                port("a", ValueType::Brep, ParamAccess::Item, None, "First B-Rep solid"),
                port("b", ValueType::Brep, ParamAccess::Item, None, "Second B-Rep solid"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.01)), "Intersection tolerance (> 0)"),
            ],
            outputs: vec![out_port("brep", ValueType::Brep, "Intersection B-Rep solid")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["a", "b", "tolerance"], "brep", |row| {
            Ok(Value::Brep(row[0].as_brep()?.intersection(row[1].as_brep()?, row[2].as_number()?)?))
        })
    }
}

struct BrepToMeshNode;
impl NodeOp for BrepToMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "brep_to_mesh".into(),
            category: "brep".into(),
            description: "Tessellate an exact NURBS B-Rep solid into a triangle mesh with chord `tolerance`.".into(),
            inputs: vec![
                port("brep", ValueType::Brep, ParamAccess::Item, None, "Input B-Rep solid"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.02)), "Surface chord error tolerance (> 0)"),
            ],
            outputs: vec![out_port("mesh", ValueType::Mesh, "Tessellated triangle mesh")],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        eval_item_node(inputs, &["brep", "tolerance"], "mesh", |row| {
            Ok(Value::Mesh(row[0].as_brep()?.to_mesh(row[1].as_number()?)?))
        })
    }
}

// ============================================================================
// Structural Analysis
// ============================================================================

/// Expand a branch slice that holds either one value for everything or one value per item.
pub(crate) fn one_or_each<T: Clone>(values: Vec<T>, count: usize, label: &str) -> Result<Vec<T>, CoreError> {
    match values.len() {
        1 => Ok(vec![values[0].clone(); count]),
        n if n == count => Ok(values),
        n => Err(CoreError::InvalidParameter(format!(
            "{label} has {n} values for {count} items; give one value for all or one per item"
        ))),
    }
}

/// Read the single value of an item port within one branch.
pub(crate) fn single_item<'a>(slice: &'a [Value], label: &str) -> Result<&'a Value, CoreError> {
    match slice {
        [v] => Ok(v),
        [] => Err(CoreError::InvalidParameter(format!("{label} has no value"))),
        _ => Err(CoreError::InvalidParameter(format!(
            "{label} takes one value per branch, got {}",
            slice.len()
        ))),
    }
}

pub(crate) fn numbers(slice: &[Value]) -> Result<Vec<f64>, CoreError> {
    slice.iter().map(Value::as_number).collect()
}

struct TrussAnalysisNode;
impl NodeOp for TrussAnalysisNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "truss_analysis".into(),
            category: "structure".into(),
            description: "Linear-elastic 3D truss analysis (direct stiffness method). Every curve segment is a pin-ended bar carrying axial force only. End points within `tolerance` merge into nodes, and members are split where another node lies on them. Supports and loads must sit on nodes. Directions no member stiffens, in any orientation (e.g. out of plane for a planar truss), are restrained automatically when unloaded; a load along one, or any other unstable structure, fails with the node and direction that can move. Each branch is one analysis. Units: geometry in model units (`model_unit_m` metres each), loads in kN, section properties in mm, stresses in MPa, displacements in mm.".into(),
            inputs: vec![
                port("elements", ValueType::Curve, ParamAccess::List, None, "Member centre lines; each segment of each curve becomes a bar (e.g. from `line`)"),
                port("supports", ValueType::Point, ParamAccess::List, None, "Support points, each on a member end"),
                port("support_fixity", ValueType::Vector, ParamAccess::List, Some(json!([1.0, 1.0, 1.0])), "Restrained global directions per support as [x, y, z], 1 = fixed, 0 = free; one for all supports or one per support"),
                port("load_points", ValueType::Point, ParamAccess::List, Some(json!([])), "Points where loads act, each on a member end"),
                port("loads_kn", ValueType::Vector, ParamAccess::List, Some(json!([])), "Point load vectors in kN; one for all load points or one per load point"),
                port("area_mm2", ValueType::Number, ParamAccess::List, None, "Cross-section area in mm²; one for all curves or one per curve"),
                port("e_modulus_mpa", ValueType::Number, ParamAccess::List, Some(json!(210000.0)), "Young's modulus in MPa (N/mm²); steel 210000, aluminium 70000; one for all or one per curve"),
                port("yield_mpa", ValueType::Number, ParamAccess::List, Some(json!(235.0)), "Yield (design) stress in MPa used for utilization; one for all or one per curve"),
                port("inertia_mm4", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "Second moment of area in mm⁴ for an Euler buckling check of members in compression (pin-ended); 0 skips it; one for all or one per curve"),
                port("density_kg_m3", ValueType::Number, ParamAccess::List, Some(json!(7850.0)), "Material density in kg/m³ for self-weight; one for all or one per curve"),
                port("self_weight", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Add member self-weight acting in -Z"),
                port("model_unit_m", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Length of one model unit in metres: 1 for metres, 0.001 for millimetres"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.001)), "Node merge distance in model units (> 0)"),
                port("split_at_nodes", ValueType::Bool, ParamAccess::Item, Some(json!(true)), "Split members where another node lies on them, so braces ending mid-span connect"),
                port("deform_scale", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Scale factor for the `deformed` curves; 0 picks one so the largest displacement shows as 5% of the model size"),
                port("display_radius", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Radius in model units of the members in `mesh`; 0 picks 0.6% of the model size"),
            ],
            outputs: vec![
                out_port("members", ValueType::Curve, "Analysed members as 2-point lines, in result order (after splitting)"),
                out_port("deformed", ValueType::Curve, "Members on the displaced nodes, displacements scaled by `deform_scale`"),
                out_port("axial_force_kn", ValueType::Number, "Axial force per member in kN, tension positive"),
                out_port("stress_mpa", ValueType::Number, "Axial stress per member in MPa, tension positive"),
                out_port("utilization", ValueType::Number, "Per member: max(|stress| / yield, compression / Euler load); above 1 means overloaded"),
                out_port("nodes", ValueType::Point, "Node positions in model units"),
                out_port("displacement_mm", ValueType::Vector, "Displacement per node in mm"),
                out_port("reactions_kn", ValueType::Vector, "Reaction force per support in kN, in the order of `supports`"),
                out_port("max_displacement_mm", ValueType::Number, "Largest node displacement in mm"),
                out_port("max_utilization", ValueType::Number, "Largest member utilization"),
                out_port("mass_kg", ValueType::Number, "Total member mass in kg (length x area x density), e.g. as an objective for `locust optimize`"),
                out_port("mesh", ValueType::Mesh, "Members as prisms coloured by utilization: blue 0, green 0.5, yellow 0.75, red 1, magenta above 1"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        const PORTS: [&str; 16] = [
            "elements", "supports", "support_fixity", "load_points", "loads_kn", "area_mm2",
            "e_modulus_mpa", "yield_mpa", "inertia_mm4", "density_kg_m3", "self_weight",
            "model_unit_m", "tolerance", "split_at_nodes", "deform_scale", "display_radius",
        ];
        const OUTS: [&str; 12] = [
            "members", "deformed", "axial_force_kn", "stress_mpa", "utilization", "nodes",
            "displacement_mm", "reactions_kn", "max_displacement_mm", "max_utilization", "mass_kg",
            "mesh",
        ];
        let trees: Vec<&DataTree<Value>> = PORTS
            .iter()
            .map(|name| require_input(inputs, name))
            .collect::<Result<_, _>>()?;

        let mut out_trees: Vec<DataTree<Value>> = OUTS.iter().map(|_| DataTree::new()).collect();
        for (path, s) in DataTree::match_branches(&trees) {
            let unit = require_finite(single_item(s[11], "model_unit_m")?.as_number()?, "model_unit_m")?;
            if unit <= 0.0 {
                return Err(CoreError::InvalidParameter(format!("model_unit_m must be > 0, got {unit}")));
            }
            let tolerance = single_item(s[12], "tolerance")?.as_number()?;
            if !(tolerance.is_finite() && tolerance > 0.0) {
                return Err(CoreError::InvalidParameter(format!("tolerance must be > 0, got {tolerance}")));
            }

            // Members: every segment of every curve, with that curve's section.
            let curves: Vec<&Polyline> = s[0].iter().map(Value::as_curve).collect::<Result<_, _>>()?;
            let n_curves = curves.len();
            let area = one_or_each(numbers(s[5])?, n_curves, "area_mm2")?;
            let e_mod = one_or_each(numbers(s[6])?, n_curves, "e_modulus_mpa")?;
            let fy = one_or_each(numbers(s[7])?, n_curves, "yield_mpa")?;
            let inertia = one_or_each(numbers(s[8])?, n_curves, "inertia_mm4")?;
            let density = one_or_each(numbers(s[9])?, n_curves, "density_kg_m3")?;
            let mut segments = Vec::new();
            let mut sections = Vec::new();
            for (ci, curve) in curves.iter().enumerate() {
                let pts = curve.points();
                let mut pairs: Vec<[DVec3; 2]> = pts.windows(2).map(|w| [w[0], w[1]]).collect();
                if curve.is_closed() {
                    pairs.push([pts[pts.len() - 1], pts[0]]);
                }
                let section = TrussSection {
                    area_m2: area[ci] * 1e-6,
                    e_modulus_pa: e_mod[ci] * 1e6,
                    yield_pa: fy[ci] * 1e6,
                    inertia_m4: inertia[ci] * 1e-12,
                    density_kg_m3: density[ci],
                };
                for [a, b] in pairs {
                    segments.push([a * unit, b * unit]);
                    sections.push(section);
                }
            }

            let support_pts: Vec<DVec3> = s[1].iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let fixity: Vec<DVec3> = s[2].iter().map(Value::as_vector).collect::<Result<_, _>>()?;
            let fixity = one_or_each(fixity, support_pts.len(), "support_fixity")?;
            let supports = support_pts
                .iter()
                .zip(&fixity)
                .map(|(p, f)| (*p * unit, [f.x != 0.0, f.y != 0.0, f.z != 0.0]))
                .collect();

            let load_pts: Vec<DVec3> = s[3].iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let load_vecs: Vec<DVec3> = s[4].iter().map(Value::as_vector).collect::<Result<_, _>>()?;
            if load_pts.is_empty() && !load_vecs.is_empty() {
                return Err(CoreError::InvalidParameter(
                    "loads_kn is set but load_points is empty; add the points where the loads act".into(),
                ));
            }
            let load_vecs = one_or_each(load_vecs, load_pts.len(), "loads_kn")?;
            let loads = load_pts.iter().zip(&load_vecs).map(|(p, f)| (*p * unit, *f * 1e3)).collect();

            let mass_kg: f64 = segments
                .iter()
                .zip(&sections)
                .map(|([a, b], sec)| a.distance(*b) * sec.area_m2 * sec.density_kg_m3)
                .sum();
            let result = analyze_truss(&TrussInput {
                segments,
                sections,
                supports,
                loads,
                self_weight: single_item(s[10], "self_weight")?.as_bool()?,
                tolerance_m: tolerance * unit,
                split_at_nodes: single_item(s[13], "split_at_nodes")?.as_bool()?,
            })?;

            // Back to model units for geometry.
            let nodes: Vec<DVec3> = result.nodes.iter().map(|p| *p / unit).collect();
            let disp_model: Vec<DVec3> = result.displacements.iter().map(|d| *d / unit).collect();
            let bbox = algo_core::BBox::from_points(&nodes)
                .ok_or_else(|| CoreError::InvalidParameter("truss has no nodes".into()))?;
            let size = DVec3::from_array(bbox.size()).length();
            let max_disp_model = disp_model.iter().map(|d| d.length()).fold(0.0, f64::max);
            let mut scale = require_finite(single_item(s[14], "deform_scale")?.as_number()?, "deform_scale")?;
            if scale == 0.0 && max_disp_model > 0.0 {
                scale = 0.05 * size / max_disp_model;
            }
            let mut radius = require_finite(single_item(s[15], "display_radius")?.as_number()?, "display_radius")?;
            if radius == 0.0 {
                radius = 0.006 * size;
            }

            let member_lines: Vec<[DVec3; 2]> =
                result.members.iter().map(|&[a, b]| [nodes[a], nodes[b]]).collect();
            let mut branch: Vec<Vec<Value>> = vec![Vec::new(); OUTS.len()];
            for &[a, b] in &member_lines {
                branch[0].push(Value::Curve(Polyline::new(vec![a, b], false)?));
            }
            for &[a, b] in &result.members {
                branch[1].push(Value::Curve(Polyline::new(
                    vec![nodes[a] + disp_model[a] * scale, nodes[b] + disp_model[b] * scale],
                    false,
                )?));
            }
            branch[2] = result.axial_forces_n.iter().map(|n| Value::Number(n * 1e-3)).collect();
            branch[3] = result.stresses_pa.iter().map(|p| Value::Number(p * 1e-6)).collect();
            branch[4] = result.utilization.iter().map(|&u| Value::Number(u)).collect();
            branch[5] = nodes.iter().map(|&p| Value::Point(p)).collect();
            branch[6] = result.displacements.iter().map(|&d| Value::Vector(d * 1e3)).collect();
            branch[7] = result.reactions_n.iter().map(|&r| Value::Vector(r * 1e-3)).collect();
            branch[8] = vec![Value::Number(result.max_displacement_m() * 1e3)];
            branch[9] = vec![Value::Number(result.max_utilization())];
            branch[10] = vec![Value::Number(mass_kg)];
            branch[11] = vec![Value::Mesh(member_mesh(&member_lines, &result.utilization, radius)?)];
            for (tree, items) in out_trees.iter_mut().zip(branch) {
                tree.insert_branch(path.clone(), items);
            }
        }

        Ok(OUTS.iter().map(|n| n.to_string()).zip(out_trees).collect())
    }
}

// ============================================================================
// Physics & Form-Finding
// ============================================================================

struct FormFindNode;
impl NodeOp for FormFindNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "form_find".into(),
            category: "physics".into(),
            description: "Form-finding: relax curves and meshes under goals until they settle. Curve points and mesh vertices within `tolerance` merge into shared particles. Every curve segment and unique mesh edge is a spring toward `rest_length_factor` x its starting length; `tension_only` makes it a cable that goes slack when shorter. `bending_strength` pulls consecutive curve points into line (bending-active rods, elastic gridshells); `angle_strength` turns every curve joint toward `angle_deg` degrees, or keeps its starting angle. `planar_faces` and `mesh_planar_quads` keep panels flat (planar glass or sheet panels; see `planarity`). `mesh_pressure` inflates closed meshes or bulges anchored open ones (cushions, pneumatic forms); `mesh_volume_factor` holds closed meshes at a share of their starting volume. `collision_radius` keeps particles apart (except those a segment or edge joins), and `obstacles` keeps them outside closed meshes by `obstacle_clearance` (cloth draped over a shape). `load` acts on every particle, plus optional point loads. Anchors fix particles along chosen axes; `pull_points` hold particles at `pull_targets`, away from where the model has them. A load of size f balances a spring of strength k stretched by 2 f / k model units, so the shape depends on the model's scale: a model drawn in mm instead of m needs loads 1000 times larger (or strengths 1000 times smaller) for the same shape. Hang a net with `load` [0, 0, -1] for a funicular tension form, or push it up with [0, 0, 1] for the matching compression shell (then check it with `truss_analysis` via `edges`). Each branch is one simulation; all branches together share one work budget of iterations x (goals + particles).".into(),
            inputs: vec![
                port("curves", ValueType::Curve, ParamAccess::List, Some(json!([])), "Curves to relax; each segment is a spring (e.g. from `line` or `polyline`)"),
                port("meshes", ValueType::Mesh, ParamAccess::List, Some(json!([])), "Meshes to relax; each unique edge is a spring (e.g. from `mesh_plane`)"),
                port("anchors", ValueType::Point, ParamAccess::List, Some(json!([])), "Anchor points, each on a curve point or mesh vertex"),
                port("anchor_fixity", ValueType::Vector, ParamAccess::List, Some(json!([1.0, 1.0, 1.0])), "Fixed global axes per anchor as [x, y, z], 1 = fixed, 0 = free (e.g. [0, 0, 1] slides on a floor); one for all anchors or one per anchor"),
                port("load", ValueType::Vector, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Force on every particle, e.g. [0, 0, -1] to hang under gravity"),
                port("load_points", ValueType::Point, ParamAccess::List, Some(json!([])), "Points where extra loads act, each on a particle"),
                port("loads", ValueType::Vector, ParamAccess::List, Some(json!([])), "Extra point loads; one for all load points or one per load point"),
                port("rest_length_factor", ValueType::Number, ParamAccess::List, Some(json!(1.0)), "Curve springs: rest length as a factor of the starting length (1 keeps lengths, 0 pulls toward zero length for a minimal net); one for all curves or one per curve"),
                port("strength", ValueType::Number, ParamAccess::List, Some(json!(100.0)), "Curve springs: strength (> 0); higher stretches less under load; one for all curves or one per curve"),
                port("tension_only", ValueType::Bool, ParamAccess::List, Some(json!(false)), "Curve springs act only in tension (cables); one for all curves or one per curve"),
                port("bending_strength", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "Curves: weight pulling consecutive points into line, 0 for none; one for all curves or one per curve"),
                port("mesh_rest_length_factor", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Mesh edges: rest length as a factor of the starting length"),
                port("mesh_strength", ValueType::Number, ParamAccess::Item, Some(json!(100.0)), "Mesh edges: spring strength (> 0)"),
                port("mesh_tension_only", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Mesh edges act only in tension"),
                port("tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.001)), "Particle merge distance in model units (> 0); points of one segment or face must be farther apart"),
                port("converge_tolerance", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Stop once no particle has moved more than this per iteration for 10 iterations in a row, in model units; 0 picks 1e-7 x the model size"),
                port("max_iterations", ValueType::Int, ParamAccess::Item, Some(json!(20000)), "Iteration limit; `converged` is false if it is reached first"),
                port("momentum", ValueType::Number, ParamAccess::Item, Some(json!(0.9)), "Share of the previous move kept each iteration, in [0, 1); lower is slower but steadier"),
                port("angle_strength", ValueType::Number, ParamAccess::List, Some(json!(0.0)), "Curves: weight turning every joint toward `angle_deg`, 0 for none; one for all curves or one per curve"),
                port("angle_deg", ValueType::Number, ParamAccess::List, Some(json!(-1.0)), "Curves: target angle in degrees between the two segments at every joint (180 = straight, 90 = square corner); below 0 keeps each joint's starting angle (a pre-bent rod that springs back); one for all curves or one per curve"),
                port("planar_faces", ValueType::Curve, ParamAccess::List, Some(json!([])), "Panel outlines to keep flat: each curve's points (4 or more distinct, each on a curve point or mesh vertex) are pulled onto one plane"),
                port("planar_strength", ValueType::Number, ParamAccess::Item, Some(json!(1000.0)), "Weight keeping `planar_faces` and mesh quads flat (> 0)"),
                port("mesh_planar_quads", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Keep every quad of the meshes flat: two triangles whose shared edge is the longest edge of both (a quad split along its diagonal, as `mesh_plane` makes)"),
                port("mesh_pressure", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Force per unit area on every mesh face along its normal: outward on a closed mesh (positive inflates), along the face winding on an open one (anchor it; on a `mesh_plane` positive pushes up). Scales like `load`"),
                port("mesh_volume_factor", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Closed meshes: target volume as a factor of the starting volume (e.g. 1.5 inflates, 0.7 deflates); 0 for none"),
                port("mesh_volume_strength", ValueType::Number, ParamAccess::Item, Some(json!(1000.0)), "Weight of the target volume (> 0)"),
                port("collision_radius", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Particles keep at least twice this apart (except two that a segment or edge joins), in model units; 0 turns particle collisions off. Particles that move more than twice this in one iteration can pass through each other, so keep loads gentle"),
                port("obstacles", ValueType::Mesh, ParamAccess::List, Some(json!([])), "Closed meshes the particles stay outside of (e.g. from `sphere`, `box` or `brep_to_mesh`). A part that rests on an obstacle needs no anchor, so with obstacles unanchored loads are not checked"),
                port("obstacle_clearance", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Distance particles keep from the obstacles' surfaces, in model units (e.g. half a cloth's thickness)"),
                port("collision_strength", ValueType::Number, ParamAccess::Item, Some(json!(1000.0)), "Weight of collisions and obstacles (> 0)"),
                port("pull_points", ValueType::Point, ParamAccess::List, Some(json!([])), "Points of the starting model to hold somewhere else, each on a curve point or mesh vertex (see `start_points`), anchored or not; the rest of the shape follows"),
                port("pull_targets", ValueType::Point, ParamAccess::List, Some(json!([])), "Where each of `pull_points` is held, along all axes; one per pull point"),
                port("start_from", ValueType::Point, ParamAccess::List, Some(json!([])), "Positions to begin the simulation from, one per particle in the order of `points` (e.g. another run's `points`), instead of the model's; rest lengths, angles and volumes still come from the model"),
            ],
            outputs: vec![
                out_port("curves", ValueType::Curve, "Relaxed curves, one per input curve"),
                out_port("meshes", ValueType::Mesh, "Relaxed meshes, one per input mesh, same faces"),
                out_port("edges", ValueType::Curve, "Every distinct pair of joined particles once, as a 2-point line (curve segments, then mesh edges; a curve along a mesh edge counts once); ready for `truss_analysis`"),
                out_port("edge_lengths", ValueType::Number, "Final length of each edge in model units, in `edges` order"),
                out_port("points", ValueType::Point, "Final particle positions"),
                out_port("converged", ValueType::Bool, "True if the simulation settled within `max_iterations`"),
                out_port("iterations", ValueType::Int, "Iterations run"),
                out_port("max_move", ValueType::Number, "Largest particle move in the last iteration, in model units"),
                out_port("planarity", ValueType::Number, "Largest distance of a panel's points from their best-fit plane, in model units, per flat panel: `planar_faces` first, then mesh quads"),
                out_port("volumes", ValueType::Number, "Volume enclosed by each relaxed mesh, or 0 for an open mesh"),
                out_port("start_points", ValueType::Point, "Where the model has each particle before the simulation, in `points` order: the points that `anchors`, `load_points` and `pull_points` refer to"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        const PORTS: [&str; 33] = [
            "curves", "meshes", "anchors", "anchor_fixity", "load", "load_points", "loads",
            "rest_length_factor", "strength", "tension_only", "bending_strength",
            "mesh_rest_length_factor", "mesh_strength", "mesh_tension_only", "tolerance",
            "converge_tolerance", "max_iterations", "momentum", "angle_strength", "angle_deg",
            "planar_faces", "planar_strength", "mesh_planar_quads", "mesh_pressure",
            "mesh_volume_factor", "mesh_volume_strength", "collision_radius", "obstacles",
            "collision_strength", "obstacle_clearance", "pull_points", "pull_targets", "start_from",
        ];
        const OUTS: [&str; 11] = [
            "curves", "meshes", "edges", "edge_lengths", "points", "converged", "iterations", "max_move",
            "planarity", "volumes", "start_points",
        ];
        let trees: Vec<&DataTree<Value>> = PORTS
            .iter()
            .map(|name| require_input(inputs, name))
            .collect::<Result<_, _>>()?;

        let mut out_trees: Vec<DataTree<Value>> = OUTS.iter().map(|_| DataTree::new()).collect();
        let mut work_left = algo_core::DEFAULT_WORK_BUDGET;
        for (path, s) in DataTree::match_branches(&trees) {
            let curves: Vec<&Polyline> = s[0].iter().map(Value::as_curve).collect::<Result<_, _>>()?;
            let meshes: Vec<&Mesh> = s[1].iter().map(Value::as_mesh).collect::<Result<_, _>>()?;
            let n_curves = curves.len();
            let rest = one_or_each(numbers(s[7])?, n_curves, "rest_length_factor")?;
            let strength = one_or_each(numbers(s[8])?, n_curves, "strength")?;
            let tension: Vec<bool> = s[9].iter().map(Value::as_bool).collect::<Result<_, _>>()?;
            let tension = one_or_each(tension, n_curves, "tension_only")?;
            let bending = one_or_each(numbers(s[10])?, n_curves, "bending_strength")?;
            let angle_strength = one_or_each(numbers(s[18])?, n_curves, "angle_strength")?;
            let angle_deg = one_or_each(numbers(s[19])?, n_curves, "angle_deg")?;
            for &a in &angle_deg {
                if !a.is_finite() || a > 180.0 {
                    return Err(CoreError::InvalidParameter(format!(
                        "angle_deg must be at most 180 degrees (or below 0 to keep starting angles), got {a}"
                    )));
                }
            }
            let form_curves = curves
                .iter()
                .enumerate()
                .map(|(i, c)| FormCurve {
                    points: c.points().to_vec(),
                    closed: c.is_closed(),
                    goals: EdgeGoals {
                        rest_length_factor: rest[i],
                        strength: strength[i],
                        tension_only: tension[i],
                        bending_strength: bending[i],
                        angle_strength: angle_strength[i],
                        angle: (angle_deg[i] >= 0.0).then(|| angle_deg[i].to_radians()),
                    },
                })
                .collect();
            let mesh_goals = EdgeGoals::springs(
                single_item(s[11], "mesh_rest_length_factor")?.as_number()?,
                single_item(s[12], "mesh_strength")?.as_number()?,
                single_item(s[13], "mesh_tension_only")?.as_bool()?,
            );
            let planar_strength = single_item(s[21], "planar_strength")?.as_number()?;
            let mesh_shape = MeshGoals {
                pressure: single_item(s[23], "mesh_pressure")?.as_number()?,
                volume_factor: single_item(s[24], "mesh_volume_factor")?.as_number()?,
                volume_strength: single_item(s[25], "mesh_volume_strength")?.as_number()?,
                planar_quad_strength: if single_item(s[22], "mesh_planar_quads")?.as_bool()? { planar_strength } else { 0.0 },
            };
            if mesh_shape.planar_quad_strength == 0.0 && single_item(s[22], "mesh_planar_quads")?.as_bool()? {
                return Err(CoreError::InvalidParameter("planar_strength must be > 0 to keep mesh quads flat".into()));
            }
            let form_meshes = meshes
                .iter()
                .map(|m| FormMesh {
                    vertices: m.vertices().to_vec(),
                    faces: m.faces().to_vec(),
                    goals: mesh_goals,
                    shape: mesh_shape,
                })
                .collect();
            let planar_faces: Vec<Vec<DVec3>> =
                s[20].iter().map(|v| v.as_curve().map(|c| c.points().to_vec())).collect::<Result<_, _>>()?;
            let obstacles: Vec<Mesh> = s[27].iter().map(|v| v.as_mesh().cloned()).collect::<Result<_, _>>()?;

            let anchor_pts: Vec<DVec3> = s[2].iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let fixity: Vec<DVec3> = s[3].iter().map(Value::as_vector).collect::<Result<_, _>>()?;
            let fixity = one_or_each(fixity, anchor_pts.len(), "anchor_fixity")?;
            let anchors = anchor_pts
                .iter()
                .zip(&fixity)
                .map(|(p, f)| (*p, [f.x != 0.0, f.y != 0.0, f.z != 0.0]))
                .collect();
            let load_pts: Vec<DVec3> = s[5].iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let load_vecs: Vec<DVec3> = s[6].iter().map(Value::as_vector).collect::<Result<_, _>>()?;
            if load_pts.is_empty() && !load_vecs.is_empty() {
                return Err(CoreError::InvalidParameter(
                    "loads is set but load_points is empty; add the points where the loads act".into(),
                ));
            }
            let load_vecs = one_or_each(load_vecs, load_pts.len(), "loads")?;
            let pull_pts: Vec<DVec3> = s[30].iter().map(Value::as_point).collect::<Result<_, _>>()?;
            let pull_targets: Vec<DVec3> = s[31].iter().map(Value::as_point).collect::<Result<_, _>>()?;
            if pull_pts.len() != pull_targets.len() {
                return Err(CoreError::InvalidParameter(format!(
                    "pull_targets needs one point per pull point: there are {} pull_points and {} pull_targets",
                    pull_pts.len(),
                    pull_targets.len()
                )));
            }
            let start_from: Vec<DVec3> = s[32].iter().map(Value::as_point).collect::<Result<_, _>>()?;

            let all_points: Vec<DVec3> = curves
                .iter()
                .flat_map(|c| c.points().iter().copied())
                .chain(meshes.iter().flat_map(|m| m.vertices().iter().copied()))
                .collect();
            let size = algo_core::BBox::from_points(&all_points)
                .map(|b| DVec3::from_array(b.size()).length())
                .unwrap_or(0.0);
            let mut converge = single_item(s[15], "converge_tolerance")?.as_number()?;
            if converge == 0.0 {
                converge = if size > 0.0 { 1e-7 * size } else { 1e-9 };
            }
            let max_iterations = require_non_negative_usize(single_item(s[16], "max_iterations")?.as_int()?, "max_iterations")?;

            let result = form_find(&FormFindInput {
                curves: form_curves,
                meshes: form_meshes,
                anchors,
                pulls: pull_pts.into_iter().zip(pull_targets).collect(),
                start_from: (!start_from.is_empty()).then_some(start_from),
                uniform_load: single_item(s[4], "load")?.as_vector()?,
                point_loads: load_pts.into_iter().zip(load_vecs).collect(),
                merge_tolerance: single_item(s[14], "tolerance")?.as_number()?,
                converge_tolerance: converge,
                max_iterations,
                momentum: single_item(s[17], "momentum")?.as_number()?,
                planar_faces,
                planar_strength,
                collision_radius: single_item(s[26], "collision_radius")?.as_number()?,
                collision_strength: single_item(s[28], "collision_strength")?.as_number()?,
                obstacles,
                obstacle_clearance: single_item(s[29], "obstacle_clearance")?.as_number()?,
                work_budget: work_left,
            })?;
            work_left = work_left.saturating_sub(result.work);

            let p = &result.particles;
            let mut branch: Vec<Vec<Value>> = vec![Vec::new(); OUTS.len()];
            for (c, ids) in curves.iter().zip(&result.curve_particles) {
                branch[0].push(Value::Curve(Polyline::new(ids.iter().map(|&i| p[i]).collect(), c.is_closed())?));
            }
            for (m, ids) in meshes.iter().zip(&result.mesh_particles) {
                branch[1].push(Value::Mesh(m.with_vertices(ids.iter().map(|&i| p[i]).collect())?));
            }
            for e in &result.edges {
                branch[2].push(Value::Curve(Polyline::new(vec![p[e[0]], p[e[1]]], false)?));
                branch[3].push(Value::Number(result.edge_length(e)));
            }
            branch[4] = p.iter().map(|&q| Value::Point(q)).collect();
            branch[5] = vec![Value::Bool(result.converged)];
            branch[6] = vec![Value::Int(result.iterations as i64)];
            branch[7] = vec![Value::Number(result.max_move)];
            branch[8] = result.planarity.iter().map(|&d| Value::Number(d)).collect();
            branch[9] = result.volumes.iter().map(|&v| Value::Number(v)).collect();
            branch[10] = result.start_points.iter().map(|&q| Value::Point(q)).collect();
            for (tree, items) in out_trees.iter_mut().zip(branch) {
                tree.insert_branch(path.clone(), items);
            }
        }

        Ok(OUTS.iter().map(|n| n.to_string()).zip(out_trees).collect())
    }
}
