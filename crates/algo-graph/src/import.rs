//! File import operators: meshes from OBJ and STL files, exact B-Rep solids from STEP files, the
//! shapes of Revit families.
//!
//! A file reaches a node as the text of its `file` input: `locust eval --file NODE.file=part.step`
//! (and `validate`, `render`, `optimize`, `preview`) puts it there for the run, the MCP tools take
//! `files: {"NODE.file": "/path/part.step"}`, and the preview window has an Open file button.
//! Binary files (most STL) travel as a `data:...;base64,` URL; text files as their text.

use std::collections::BTreeMap;
use std::hash::{Hash, Hasher};
use std::sync::{Arc, Mutex};

use algo_core::ifc_import::is_ifc;
use algo_core::import::{FileFormat, MeshImport, file_bytes, read_obj, read_stl};
use algo_core::revit_import::{RevitFamily, read_rfa};
use algo_core::step_import::{StepImport, read_step};
use algo_core::{CoreError, DataTree, Mesh, Value, ValueType};
use serde_json::json;

use crate::nodes::{require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

const NO_FILE: &str = "no file given: pass one with `--file NODE.file=PATH` on the command line, the `files` argument of the MCP tools, or the Open file button on the node in `locust preview`";

const IS_IFC: &str = "this is an IFC file: use `import_ifc`";

/// The last few files read, with what came of them: a graph that runs again (a preview edit,
/// an optimizer pass) does not read an unchanged file again. Keyed by a hash of the file text
/// and the node's settings, checked against the text itself.
pub(crate) struct Cache<T> {
    entries: Mutex<Vec<CacheEntry<T>>>,
}

/// A key's hash, the settings and the file text it stands for, and what came of them.
type CacheEntry<T> = (u64, String, String, Arc<T>);

impl<T> Cache<T> {
    pub(crate) const fn new() -> Self {
        Self {
            entries: Mutex::new(Vec::new()),
        }
    }

    pub(crate) fn get_or(
        &self,
        text: &str,
        settings: &str,
        read: impl FnOnce() -> Result<T, CoreError>,
    ) -> Result<Arc<T>, CoreError> {
        const KEEP: usize = 4;
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        text.hash(&mut hasher);
        settings.hash(&mut hasher);
        let key = hasher.finish();
        if let Ok(entries) = self.entries.lock()
            && let Some((.., v)) = entries.iter().find(|(k, s, t, _)| *k == key && s == settings && t == text)
        {
            return Ok(Arc::clone(v));
        }
        let value = Arc::new(read()?);
        if let Ok(mut entries) = self.entries.lock() {
            entries.retain(|e| e.0 != key);
            entries.push((key, settings.to_string(), text.to_string(), Arc::clone(&value)));
            if entries.len() > KEEP {
                entries.remove(0);
            }
        }
        Ok(value)
    }
}

static MESH_CACHE: Cache<(FileFormat, MeshImport)> = Cache::new();
static STEP_CACHE: Cache<StepImport> = Cache::new();
static REVIT_CACHE: Cache<RevitFamily> = Cache::new();

/// Evaluate `f` once per matched branch of `ports`; it returns one list per output.
fn per_branch(
    inputs: &BTreeMap<String, DataTree<Value>>,
    ports: &[&str],
    outs: &[&str],
    mut f: impl FnMut(&[&[Value]]) -> Result<Vec<Vec<Value>>, CoreError>,
) -> Result<Outputs, CoreError> {
    let trees: Vec<&DataTree<Value>> = ports
        .iter()
        .map(|n| require_input(inputs, n))
        .collect::<Result<_, _>>()?;
    let mut out_trees: Vec<DataTree<Value>> = outs.iter().map(|_| DataTree::new()).collect();
    for (path, slices) in DataTree::match_branches(&trees) {
        let lists = f(&slices)?;
        for (tree, items) in out_trees.iter_mut().zip(lists) {
            tree.insert_branch(path.clone(), items);
        }
    }
    Ok(outs.iter().map(|n| n.to_string()).zip(out_trees).collect())
}

/// Whether a file is a DXF drawing, by how they start.
fn is_drawing(bytes: &[u8]) -> bool {
    let head = String::from_utf8_lossy(&bytes[..bytes.len().min(200)]);
    let mut words = head.split_whitespace();
    head.starts_with("AutoCAD Binary DXF") || matches!((words.next(), words.next()), (Some("0"), Some("SECTION")) | (Some("999"), _))
}

pub(crate) fn scale_of(v: &Value) -> Result<f64, CoreError> {
    let s = v.as_number()?;
    if !s.is_finite() || s <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "scale must be a finite number > 0, got {s}"
        )));
    }
    Ok(s)
}

pub(crate) fn file_text(v: &Value) -> Result<&str, CoreError> {
    let t = v.as_text()?;
    if t.trim().is_empty() {
        return Err(CoreError::InvalidParameter(NO_FILE.into()));
    }
    Ok(t)
}

pub(crate) struct ImportMeshNode;
impl NodeOp for ImportMeshNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "import_mesh".into(),
            category: "import".into(),
            description: "Read a mesh file: Wavefront OBJ (vertices and faces; polygons are triangulated; split into parts at each `o` object and `g` group) or STL (binary or ASCII; corners at the same position are joined so the mesh is connected). Units are not stored in these files: coordinates are taken as millimetres, so set `scale` (1000 for a file in metres, 25.4 for inches). Give the file with `--file NODE.file=part.stl` on `locust eval`, `validate`, `render`, `optimize` or `preview`, the MCP `files` argument, or the Open file button in the preview; a binary file can also be given as a `data:;base64,` URL.".into(),
            inputs: vec![
                port("file", ValueType::Text, ParamAccess::Item, Some(json!("")), "The file's contents: its text, or a `data:...;base64,` URL for a binary file (as `--file` gives it)"),
                port("format", ValueType::Text, ParamAccess::Item, Some(json!("auto")), "`auto` (tell from the contents), `obj` or `stl`"),
                port("scale", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Multiplies every coordinate (1000: metres to millimetres, 25.4: inches)"),
            ],
            outputs: vec![
                out_port("meshes", ValueType::Mesh, "One mesh per OBJ object or group, or per STL solid"),
                out_port("names", ValueType::Text, "Each part's name in the file (empty when it has none)"),
                out_port("mesh", ValueType::Mesh, "All parts merged into one mesh"),
                out_port("report", ValueType::Text, "What was read: format, parts, triangles, whether each part is closed, and anything skipped"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        per_branch(
            inputs,
            &["file", "format", "scale"],
            &["meshes", "names", "mesh", "report"],
            |b| {
                let text = file_text(single_item(b[0], "file")?)?;
                let format_name = single_item(b[1], "format")?
                    .as_text()?
                    .trim()
                    .to_ascii_lowercase();
                let scale = scale_of(single_item(b[2], "scale")?)?;
                let settings = format!("{format_name}|{scale:e}");
                let read = MESH_CACHE.get_or(text, &settings, || {
                let bytes = file_bytes(text)?;
                let format = match format_name.as_str() {
                    "" | "auto" if is_drawing(&bytes) => {
                        return Err(CoreError::InvalidParameter("this is a DXF drawing: use `import_dxf`".into()));
                    }
                    "" | "auto" => FileFormat::detect(&bytes).ok_or_else(|| {
                        CoreError::InvalidParameter("could not tell the file's format: it is neither OBJ nor STL (set `format`)".into())
                    })?,
                    other => FileFormat::from_name(other).ok_or_else(|| {
                        CoreError::InvalidParameter(format!("format must be auto, obj or stl, got '{other}'"))
                    })?,
                };
                let parts = match format {
                    FileFormat::Obj => read_obj(&bytes, scale)?,
                    FileFormat::Stl => read_stl(&bytes, scale)?,
                    FileFormat::Step if is_ifc(&String::from_utf8_lossy(&bytes)) => {
                        return Err(CoreError::InvalidParameter(IS_IFC.into()));
                    }
                    FileFormat::Step => {
                        return Err(CoreError::InvalidParameter(
                            "this is a STEP file: use `import_step` for exact solids".into(),
                        ));
                    }
                    FileFormat::Revit => {
                        return Err(CoreError::InvalidParameter(
                            "this is a Revit file: use `import_revit` for families (.rfa)".into(),
                        ));
                    }
                };
                Ok((format, parts))
            })?;
                let (format, imported) = &*read;
                let meshes: Vec<&Mesh> = imported.parts.iter().map(|(_, m)| m).collect();
                let merged = Mesh::merge(&meshes)?;
                let mut lines = vec![format!(
                    "{}: {} part{}, {} triangles, {} vertices",
                    format.name(),
                    meshes.len(),
                    if meshes.len() == 1 { "" } else { "s" },
                    merged.faces().len(),
                    merged.vertices().len()
                )];
                for (name, m) in &imported.parts {
                    let st = m.stats();
                    let label = if name.is_empty() {
                        "(unnamed)"
                    } else {
                        name.as_str()
                    };
                    let closed = if st.is_watertight {
                        "closed".to_string()
                    } else {
                        format!(
                            "not closed: {} open and {} non-manifold edges",
                            st.open_boundary_edges, st.non_manifold_edges
                        )
                    };
                    lines.push(format!("{label}: {} triangles, {closed}", m.faces().len()));
                }
                lines.extend(imported.notes.iter().cloned());
                Ok(vec![
                    imported
                        .parts
                        .iter()
                        .map(|(_, m)| Value::Mesh(m.clone()))
                        .collect(),
                    imported
                        .parts
                        .iter()
                        .map(|(n, _)| Value::Text(n.clone()))
                        .collect(),
                    vec![Value::Mesh(merged)],
                    vec![Value::Text(lines.join("\n"))],
                ])
            },
        )
    }
}

pub(crate) struct ImportStepNode;
impl NodeOp for ImportStepNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "import_step".into(),
            category: "import".into(),
            description: "Read a STEP file (.step / .stp; AP203, AP214, AP242) as exact B-Rep solids, converted to millimetres from the file's unit, with parts placed where the file's assembly puts them. Planes, cylinders, cones, spheres, tori, B-spline and NURBS surfaces, extrusions and revolutions come in exact; circles and ellipses as exact rational curves. A solid that can't be rebuilt exactly (odd geometry, such as a surface that folds over itself) comes out in `meshes` instead, tessellated from the file's own surfaces; open surface bodies and faceted shells (FACETED_BREP, as Locust's own mesh STEP export writes) do too. `report` says what happened to each. Give the file with `--file NODE.file=part.step` on `locust eval`, `validate`, `render`, `optimize` or `preview`, the MCP `files` argument, or the Open file button in the preview.".into(),
            inputs: vec![
                port("file", ValueType::Text, ParamAccess::Item, Some(json!("")), "The STEP file's text (as `--file` gives it)"),
                port("scale", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Multiplies every coordinate after the file's unit is converted to millimetres"),
            ],
            outputs: vec![
                out_port("breps", ValueType::Brep, "The solids rebuilt as exact B-Reps, one per solid (and per placed copy in an assembly)"),
                out_port("meshes", ValueType::Mesh, "Shells that came in as meshes: open surfaces, faceted shells, and solids that could not be rebuilt exactly"),
                out_port("unit", ValueType::Text, "The file's length unit (e.g. millimetre, inch, metre)"),
                out_port("report", ValueType::Text, "What was read, and what happened to anything that did not come in as an exact solid"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        per_branch(
            inputs,
            &["file", "scale"],
            &["breps", "meshes", "unit", "report"],
            |b| {
                let text = file_text(single_item(b[0], "file")?)?;
                let scale = scale_of(single_item(b[1], "scale")?)?;
                let bytes = file_bytes(text)?;
                let text = String::from_utf8_lossy(&bytes);
                if FileFormat::detect(&bytes).is_some_and(|f| f != FileFormat::Step) {
                    return Err(CoreError::InvalidParameter(
                        "this is not a STEP file: use `import_mesh` for OBJ and STL".into(),
                    ));
                }
                if is_ifc(&text) {
                    return Err(CoreError::InvalidParameter(IS_IFC.into()));
                }
                let read =
                    STEP_CACHE.get_or(&text, &format!("{scale:e}"), || read_step(&text, scale))?;
                let mut lines = vec![format!(
                    "STEP in {}s ({} mm each): {} exact solid{}, {} mesh{}",
                    read.unit_name,
                    read.mm_per_unit,
                    read.breps.len(),
                    if read.breps.len() == 1 { "" } else { "s" },
                    read.meshes.len(),
                    if read.meshes.len() == 1 { "" } else { "es" },
                )];
                lines.extend(read.notes.iter().cloned());
                Ok(vec![
                    read.breps.iter().cloned().map(Value::Brep).collect(),
                    read.meshes.iter().cloned().map(Value::Mesh).collect(),
                    vec![Value::Text(read.unit_name.clone())],
                    vec![Value::Text(lines.join("\n"))],
                ])
            },
        )
    }
}

pub(crate) struct ImportRevitNode;
impl NodeOp for ImportRevitNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "import_revit".into(),
            category: "import".into(),
            description: "Read a Revit family (.rfa, saved by Revit 2015 to 2027) without Revit: the bodies of the product as coloured meshes in millimetres, in the family's own position, with its type and parameters. The shapes are the ones Revit saved for the type the file was last saved with; other types are listed by name only, as Revit builds their shapes when it needs them. The ceiling, wall or face block a hosted family is modelled on, hidden forms, and simplified forms for coarse views are left out. Curves come as straight pieces within 0.3 mm; there are no exact solids. Read `report`: a line that starts with INCOMPLETE or MISSING names a shape that could not be read (some free-form spline surfaces), and nothing is put in its place. Projects (.rvt) are not read. Give the file with `--file NODE.file=part.rfa` on `locust eval`, `validate`, `render`, `optimize` or `preview`, the MCP `files` argument, or the Open file button in the preview.".into(),
            inputs: vec![
                port("file", ValueType::Text, ParamAccess::Item, Some(json!("")), "The .rfa file as a `data:...;base64,` URL (as `--file` gives it)"),
                port("leave_out", ValueType::Text, ParamAccess::Item, Some(json!("coverage, clearance")), "Bodies to leave out: words, with commas between, looked for in the name of a body's subcategory or material (the sound cone of a speaker, the free space around a unit). Empty keeps everything Revit shows"),
                port("scale", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Multiplies every coordinate after they are converted to millimetres"),
            ],
            outputs: vec![
                out_port("meshes", ValueType::Mesh, "One mesh per body, in its material's colour"),
                out_port("names", ValueType::Text, "Each body's name: its subcategory, else its material, else the nested family or kind of form"),
                out_port("mesh", ValueType::Mesh, "All bodies merged into one mesh"),
                out_port("type", ValueType::Text, "The type the shapes are of"),
                out_port("parameters", ValueType::Text, "The type's parameters, one `name: value` each (lengths in mm)"),
                out_port("report", ValueType::Text, "What was read, what was left out, and anything that could not be read"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        per_branch(
            inputs,
            &["file", "leave_out", "scale"],
            &["meshes", "names", "mesh", "type", "parameters", "report"],
            |b| {
                let text = file_text(single_item(b[0], "file")?)?;
                let words = single_item(b[1], "leave_out")?.as_text()?;
                let scale = scale_of(single_item(b[2], "scale")?)?;
                let leave_out: Vec<String> = words
                    .split(',')
                    .map(|w| w.trim().to_lowercase())
                    .filter(|w| !w.is_empty())
                    .collect();
                let settings = format!("{scale:e}|{}", leave_out.join(","));
                let family = REVIT_CACHE.get_or(text, &settings, || {
                    let bytes = file_bytes(text)?;
                    if FileFormat::detect(&bytes) != Some(FileFormat::Revit) {
                        return Err(CoreError::InvalidParameter(
                            "this is not a Revit file: use `import_step` for STEP, `import_mesh` for OBJ and STL".into(),
                        ));
                    }
                    read_rfa(&bytes, scale, &leave_out)
                })?;
                if family.parts.is_empty() {
                    return Err(CoreError::InvalidParameter(format!(
                        "no shape could be read from the Revit {} family: {}",
                        family.release,
                        family.notes.join("; ")
                    )));
                }
                let meshes: Vec<&Mesh> = family.parts.iter().map(|p| &p.mesh).collect();
                Ok(vec![
                    meshes.iter().map(|&m| Value::Mesh(m.clone())).collect(),
                    family
                        .parts
                        .iter()
                        .map(|p| Value::Text(p.name.clone()))
                        .collect(),
                    vec![Value::Mesh(Mesh::merge(&meshes)?)],
                    vec![Value::Text(family.current_type.clone().unwrap_or_default())],
                    family
                        .parameters
                        .iter()
                        .map(|(name, value)| Value::Text(format!("{name}: {value}")))
                        .collect(),
                    vec![Value::Text(revit_report(&family))],
                ])
            },
        )
    }
}

/// What came of a family: the shapes that could not be read first.
fn revit_report(family: &RevitFamily) -> String {
    let count = family.parts.len();
    let mut lines = vec![format!(
        "Revit {} family{}: {count} bod{}",
        family.release,
        family
            .current_type
            .as_ref()
            .map_or(String::new(), |t| format!(", type '{t}'")),
        if count == 1 { "y" } else { "ies" },
    )];
    let failed = |n: &&String| n.starts_with("MISSING") || n.starts_with("INCOMPLETE");
    lines.extend(family.notes.iter().filter(failed).cloned());
    for part in &family.parts {
        let [x, y, z] = part.mesh.bbox().map_or([0.0; 3], |b| b.size());
        lines.push(format!(
            "{}: {x:.1} x {y:.1} x {z:.1} mm, {} triangles, {}",
            part.name,
            part.mesh.faces().len(),
            if part.complete {
                "closed"
            } else {
                "not closed"
            }
        ));
    }
    lines.extend(family.notes.iter().filter(|n| !failed(n)).cloned());
    let others: Vec<&str> = family
        .types
        .iter()
        .filter(|t| Some(*t) != family.current_type.as_ref())
        .map(String::as_str)
        .collect();
    if !others.is_empty() {
        lines.push(format!(
            "other types, whose shapes are not in the file: {}",
            others.join(", ")
        ));
    }
    lines.join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;
    use algo_core::Brep;
    use algo_core::export::{write_mesh_step_faceted, write_stl_binary};
    use algo_core::tree::DataPath;
    use base64::Engine;
    use glam::DVec3;

    fn input(v: Value) -> DataTree<Value> {
        let mut t = DataTree::new();
        t.insert_branch(DataPath::root(), vec![v]);
        t
    }

    fn run(node: &dyn NodeOp, inputs: Vec<(&str, Value)>) -> Result<Outputs, CoreError> {
        let mut map = BTreeMap::new();
        for p in node.meta().inputs {
            let v = inputs
                .iter()
                .find(|(n, _)| *n == p.name)
                .map(|(_, v)| v.clone())
                .unwrap_or_else(|| match p.default.clone().unwrap() {
                    serde_json::Value::String(s) => Value::Text(s),
                    serde_json::Value::Number(n) => Value::Number(n.as_f64().unwrap()),
                    other => panic!("{other}"),
                });
            map.insert(p.name.clone(), input(v));
        }
        node.eval(&map)
    }

    fn items(out: &Outputs, port: &str) -> Vec<Value> {
        out[port]
            .branches()
            .values()
            .flat_map(|v| v.iter().cloned())
            .collect()
    }

    #[test]
    fn import_mesh_reads_binary_stl_given_as_data_url() {
        let cube = Mesh::box_centered(DVec3::ZERO, DVec3::splat(2.0)).unwrap();
        let mut buf = Vec::new();
        write_stl_binary(&cube, &mut buf).unwrap();
        let url = format!(
            "data:;base64,{}",
            base64::engine::general_purpose::STANDARD.encode(&buf)
        );
        let out = run(
            &ImportMeshNode,
            vec![("file", Value::Text(url)), ("scale", Value::Number(10.0))],
        )
        .unwrap();
        let mesh = items(&out, "mesh")[0].as_mesh().unwrap().clone();
        assert!(mesh.stats().is_watertight);
        assert_eq!(mesh.bbox().unwrap().size(), [20.0, 20.0, 20.0]);
        let report = items(&out, "report")[0].as_text().unwrap().to_string();
        assert!(report.starts_with("STL: 1 part"), "{report}");
        assert!(report.contains("closed"));
    }

    #[test]
    fn import_nodes_refuse_missing_and_wrong_files() {
        let err = run(&ImportMeshNode, vec![]).unwrap_err().to_string();
        assert!(err.contains("--file"), "{err}");
        let err = run(&ImportStepNode, vec![]).unwrap_err().to_string();
        assert!(err.contains("--file"), "{err}");
        let err = run(
            &ImportMeshNode,
            vec![("file", Value::Text("ISO-10303-21;\n".into()))],
        )
        .unwrap_err()
        .to_string();
        assert!(err.contains("import_step"), "{err}");
        let err = run(
            &ImportStepNode,
            vec![("file", Value::Text("v 0 0 0\nf 1 1 1\n".into()))],
        )
        .unwrap_err()
        .to_string();
        assert!(err.contains("import_mesh"), "{err}");
        let err = run(&ImportMeshNode, vec![("file", Value::Text("  0\nSECTION\n  2\nHEADER\n".into()))])
            .unwrap_err()
            .to_string();
        assert!(err.contains("import_dxf"), "{err}");
        let err = run(&ImportMeshNode, vec![("file", Value::Text("hello".into()))])
            .unwrap_err()
            .to_string();
        assert!(err.contains("format"), "{err}");
    }

    #[test]
    fn import_step_round_trips_locust_solids_and_faceted_meshes() {
        let a =
            Brep::box_centered(DVec3::new(0.0, 0.0, 5.0), DVec3::new(40.0, 30.0, 10.0)).unwrap();
        let b = Brep::cylinder(DVec3::new(0.0, 0.0, 4.0), 6.0, 20.0).unwrap();
        let part = a.union(&b, 0.01).unwrap();
        let mut buf = Vec::new();
        algo_core::write_step(&[&part], &mut buf).unwrap();
        let out = run(
            &ImportStepNode,
            vec![("file", Value::Text(String::from_utf8(buf).unwrap()))],
        )
        .unwrap();
        let breps = items(&out, "breps");
        assert_eq!(breps.len(), 1, "{:?}", items(&out, "report"));
        let back = breps[0].as_brep().unwrap();
        let m0 = part.to_mesh(0.01).unwrap().stats();
        let m1 = back.to_mesh(0.01).unwrap().stats();
        assert!(
            (m0.surface_area - m1.surface_area).abs() < 1e-3 * m0.surface_area,
            "{} vs {}",
            m0.surface_area,
            m1.surface_area
        );
        assert_eq!(items(&out, "unit")[0].as_text().unwrap(), "millimetre");

        let mesh = Mesh::sphere(DVec3::ZERO, 5.0, 12, 8).unwrap();
        let mut buf = Vec::new();
        write_mesh_step_faceted(&mesh, &mut buf).unwrap();
        let out = run(
            &ImportStepNode,
            vec![("file", Value::Text(String::from_utf8(buf).unwrap()))],
        )
        .unwrap();
        let meshes = items(&out, "meshes");
        assert_eq!(meshes.len(), 1);
        assert_eq!(
            meshes[0].as_mesh().unwrap().faces().len(),
            mesh.faces().len()
        );
        assert!(items(&out, "breps").is_empty());
    }

    #[test]
    fn an_ifc_file_is_sent_to_its_own_node() {
        let ifc = include_str!("../../../examples/files/wall_speaker.ifc");
        for node in [&ImportStepNode as &dyn NodeOp, &ImportMeshNode] {
            let err = run(node, vec![("file", Value::Text(ifc.into()))])
                .unwrap_err()
                .to_string();
            assert!(err.contains("import_ifc"), "{err}");
        }
    }

    const TORUS: &[u8] = include_bytes!("../../algo-core/tests/revit/arc_a_2020.rfa");

    fn data_url(bytes: &[u8]) -> Value {
        let data = base64::engine::general_purpose::STANDARD.encode(bytes);
        Value::Text(format!("data:application/octet-stream;base64,{data}"))
    }

    #[test]
    fn import_revit_reads_a_family_and_says_what_it_is() {
        let out = run(&ImportRevitNode, vec![("file", data_url(TORUS))]).unwrap();
        assert_eq!(items(&out, "meshes").len(), 1);
        assert_eq!(items(&out, "names").len(), 1);
        let mesh = items(&out, "mesh")[0].as_mesh().unwrap().clone();
        assert!(mesh.stats().is_watertight);
        let report = items(&out, "report")[0].as_text().unwrap().to_string();
        assert!(report.starts_with("Revit 2020 family"), "{report}");
        assert!(report.contains("closed"), "{report}");
        assert!(!report.contains("MISSING"), "{report}");
    }

    #[test]
    fn import_nodes_point_to_the_one_for_the_file() {
        let err = run(&ImportMeshNode, vec![("file", data_url(TORUS))])
            .unwrap_err()
            .to_string();
        assert!(err.contains("import_revit"), "{err}");
        let err = run(
            &ImportRevitNode,
            vec![("file", Value::Text("ISO-10303-21;\n".into()))],
        )
        .unwrap_err()
        .to_string();
        assert!(err.contains("import_step"), "{err}");
        let err = run(&ImportRevitNode, vec![]).unwrap_err().to_string();
        assert!(err.contains("--file"), "{err}");
    }
}
