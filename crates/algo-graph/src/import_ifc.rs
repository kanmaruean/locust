//! `import_ifc`: products and buildings from IFC files, the exchange format of building programs.

use std::collections::BTreeMap;

use algo_core::ifc_import::{IfcImport, IfcOptions, read_ifc};
use algo_core::import::{FileFormat, file_bytes};
use algo_core::{CoreError, DataTree, Mesh, Value, ValueType};
use serde_json::json;

use crate::import::{Cache, file_text, scale_of};
use crate::nodes::{require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, out_port, port};

static CACHE: Cache<IfcImport> = Cache::new();

/// Kinds of object named in the report before the rest are only counted.
const KINDS_NAMED: usize = 12;

pub(crate) struct ImportIfcNode;
impl NodeOp for ImportIfcNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "import_ifc".into(),
            category: "import".into(),
            description: "Read an IFC file (.ifc; IFC2x3, IFC4 and IFC4x3), the format product makers and building programs such as Revit, ArchiCAD and Tekla export: each object as a coloured mesh in millimetres where it stands, with its name, kind, type, materials, size, own axes and properties. The outputs `meshes` to `properties` go together: item i (branch i for `properties` and `breps`) is object i. Openings are cut out of walls and slabs. Rooms, zones and the openings themselves are left out unless `only` names them, and so are lines, texts and 2D symbols. Turn on `exact` to get solids with curved faces (IfcAdvancedBrep) as exact B-Reps too. Read `report`: it names what could not be read, and nothing is put in its place. Not read: .ifcXML, .ifczip (unpack it first) and Revit's own .rvt / .rfa. Give the file with `--file NODE.file=product.ifc` on `locust eval`, `validate`, `render`, `optimize` or `preview`, the MCP `files` argument, or the Open file button in the preview.".into(),
            inputs: vec![
                port("file", ValueType::Text, ParamAccess::Item, Some(json!("")), "The IFC file's text (as `--file` gives it)"),
                port("only", ValueType::Text, ParamAccess::Item, Some(json!("")), "Kinds of object to read, with commas between, such as `IfcDoor, IfcWindow` (`Ifc` and capitals may be left out); empty reads every thing"),
                port("tolerance_mm", ValueType::Number, ParamAccess::Item, Some(json!(0.1)), "How far, in mm, the flat pieces of a mesh may be from the curve they stand for"),
                port("exact", ValueType::Bool, ParamAccess::Item, Some(json!(false)), "Also bring solids with curved faces as exact B-Reps in `breps`; slow for whole buildings"),
                port("scale", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Multiplies every coordinate after the file's unit is converted to millimetres"),
            ],
            outputs: vec![
                out_port("meshes", ValueType::Mesh, "One mesh per object, in the file's colours"),
                out_port("names", ValueType::Text, "Each object's name"),
                out_port("kinds", ValueType::Text, "What each object is, such as `IfcDoor`"),
                out_port("types", ValueType::Text, "The name of each object's type, often the maker's product (empty when it has none)"),
                out_port("materials", ValueType::Text, "Each object's materials, with commas between"),
                out_port("sizes", ValueType::Vector, "Each object's width, depth and height in mm along its own axes"),
                out_port("planes", ValueType::Plane, "Each object's own axes where it stands: give one to `orient` as the source to bring the object to the origin"),
                out_port("properties", ValueType::Text, "Each object's properties as `Set.Name: value`, one branch per object"),
                out_port("breps", ValueType::Brep, "With `exact`: each object's solids with curved faces that could be rebuilt exactly, one branch per object"),
                out_port("mesh", ValueType::Mesh, "All objects merged into one mesh"),
                out_port("report", ValueType::Text, "What was read: IFC version, unit, objects by kind, and everything left out"),
            ],
        }
    }

    fn eval(
        &self,
        inputs: &BTreeMap<String, DataTree<Value>>,
    ) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let ports = ["file", "only", "tolerance_mm", "exact", "scale"];
        let trees = ports
            .iter()
            .map(|n| require_input(inputs, n))
            .collect::<Result<Vec<_>, _>>()?;
        let mut out: BTreeMap<String, DataTree<Value>> = self
            .meta()
            .outputs
            .into_iter()
            .map(|p| (p.name, DataTree::new()))
            .collect();
        for (path, b) in DataTree::match_branches(&trees) {
            let text = file_text(single_item(b[0], "file")?)?;
            let options = IfcOptions {
                only: single_item(b[1], "only")?
                    .as_text()?
                    .split(',')
                    .map(|k| k.trim().to_string())
                    .collect(),
                tolerance: single_item(b[2], "tolerance_mm")?.as_number()?,
                exact: single_item(b[3], "exact")?.as_bool()?,
                scale: scale_of(single_item(b[4], "scale")?)?,
            };
            let read = CACHE.get_or(text, &format!("{options:?}"), || {
                let bytes = file_bytes(text)?;
                match FileFormat::detect(&bytes) {
                    Some(FileFormat::Obj | FileFormat::Stl) => Err(CoreError::InvalidParameter(
                        "this is not an IFC file: use `import_mesh` for OBJ and STL".into(),
                    )),
                    _ => read_ifc(&String::from_utf8_lossy(&bytes), &options),
                }
            })?;
            let mut put = |port: &str, path, values| {
                out.get_mut(port)
                    .expect("a port of this node")
                    .insert_branch(path, values);
            };
            let objects = &read.objects;
            put(
                "meshes",
                path.clone(),
                objects
                    .iter()
                    .map(|o| Value::Mesh(o.mesh.clone()))
                    .collect(),
            );
            put(
                "names",
                path.clone(),
                objects
                    .iter()
                    .map(|o| Value::Text(o.name.clone()))
                    .collect(),
            );
            put(
                "kinds",
                path.clone(),
                objects
                    .iter()
                    .map(|o| Value::Text(o.kind.clone()))
                    .collect(),
            );
            put(
                "types",
                path.clone(),
                objects
                    .iter()
                    .map(|o| Value::Text(o.type_name.clone()))
                    .collect(),
            );
            put(
                "materials",
                path.clone(),
                objects
                    .iter()
                    .map(|o| Value::Text(o.materials.join(", ")))
                    .collect(),
            );
            put(
                "sizes",
                path.clone(),
                objects.iter().map(|o| Value::Vector(o.size)).collect(),
            );
            put(
                "planes",
                path.clone(),
                objects.iter().map(|o| Value::Plane(o.place)).collect(),
            );
            for (i, o) in objects.iter().enumerate() {
                let properties = o
                    .properties
                    .iter()
                    .map(|(name, value)| Value::Text(format!("{name}: {value}")));
                put("properties", path.child(i), properties.collect());
                put(
                    "breps",
                    path.child(i),
                    o.solids.iter().cloned().map(Value::Brep).collect(),
                );
            }
            let all = Mesh::merge(&objects.iter().map(|o| &o.mesh).collect::<Vec<_>>())?;
            put("mesh", path.clone(), vec![Value::Mesh(all)]);
            put(
                "report",
                path.clone(),
                vec![Value::Text(report(&read, options.exact))],
            );
        }
        Ok(out)
    }
}

fn report(read: &IfcImport, exact: bool) -> String {
    let count = |n: usize, what: &str| format!("{n} {what}{}", if n == 1 { "" } else { "s" });
    let mut lines = vec![format!(
        "{} in {}s ({} mm each): {}",
        read.schema,
        read.unit_name,
        read.mm_per_unit,
        count(read.objects.len(), "object")
    )];
    let mut kinds: BTreeMap<&str, usize> = BTreeMap::new();
    for o in &read.objects {
        *kinds.entry(&o.kind).or_default() += 1;
    }
    let mut kinds: Vec<(&str, usize)> = kinds.into_iter().collect();
    kinds.sort_by_key(|&(_, n)| std::cmp::Reverse(n));
    let mut named: Vec<String> = kinds
        .iter()
        .take(KINDS_NAMED)
        .map(|(kind, n)| format!("{n} {kind}"))
        .collect();
    if kinds.len() > KINDS_NAMED {
        named.push(count(kinds.len() - KINDS_NAMED, "other kind"));
    }
    lines.push(named.join(", "));
    if let [one] = &read.objects[..] {
        let [x, y, z] = one.size.to_array();
        lines.push(format!("{}: {x:.1} x {y:.1} x {z:.1} mm", one.name));
    }
    if exact {
        lines.push(count(
            read.objects.iter().map(|o| o.solids.len()).sum(),
            "exact solid",
        ));
    }
    let open = read
        .objects
        .iter()
        .filter(|o| o.mesh.stats().open_boundary_edges > 0)
        .count();
    if open > 0 {
        lines.push(format!(
            "{} with gaps between faces, as many files have them: fine to draw, not to cut",
            count(open, "object")
        ));
    }
    lines.extend(read.notes.iter().cloned());
    lines.join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;
    use algo_core::tree::DataPath;

    const SPEAKER: &str = include_str!("../../../examples/files/wall_speaker.ifc");

    fn run(given: Vec<(&str, Value)>) -> Result<BTreeMap<String, DataTree<Value>>, CoreError> {
        let defaults = [
            ("file", Value::Text(SPEAKER.into())),
            ("only", Value::Text(String::new())),
            ("tolerance_mm", Value::Number(0.1)),
            ("exact", Value::Bool(false)),
            ("scale", Value::Number(1.0)),
        ];
        let mut inputs = BTreeMap::new();
        for (name, value) in defaults.into_iter().chain(given) {
            let mut tree = DataTree::new();
            tree.insert_branch(DataPath::root(), vec![value]);
            inputs.insert(name.to_string(), tree);
        }
        ImportIfcNode.eval(&inputs)
    }

    fn texts(out: &BTreeMap<String, DataTree<Value>>, port: &str) -> Vec<String> {
        out[port]
            .branches()
            .values()
            .flatten()
            .map(|v| v.as_text().unwrap().to_string())
            .collect()
    }

    #[test]
    fn a_product_comes_with_its_details() {
        let out = run(vec![]).unwrap();
        assert_eq!(texts(&out, "names"), ["Speaker, left"]);
        assert_eq!(texts(&out, "kinds"), ["IfcAudioVisualAppliance"]);
        assert_eq!(texts(&out, "types"), ["Example WS-6 wall speaker"]);
        assert_eq!(texts(&out, "materials"), ["ABS, white, Steel"]);
        assert_eq!(out["properties"].branches().len(), 1);
        assert_eq!(
            texts(&out, "properties")[0],
            "Pset_ManufacturerTypeInformation.ModelReference: WS-6"
        );
        let size = out["sizes"].branches().values().next().unwrap()[0]
            .as_vector()
            .unwrap();
        assert!(
            size.abs_diff_eq(glam::DVec3::new(180.0, 150.0, 280.0), 1e-6),
            "{size}"
        );
        let mesh = out["meshes"].branches().values().next().unwrap()[0]
            .as_mesh()
            .unwrap()
            .clone();
        assert!(mesh.stats().is_watertight && mesh.face_colors().is_some());
        let report = &texts(&out, "report")[0];
        assert!(
            report.starts_with(
                "IFC4 in millimetres (1 mm each): 1 object\n1 IfcAudioVisualAppliance"
            ),
            "{report}"
        );
    }

    #[test]
    fn only_the_kinds_asked_for_come_in() {
        assert!(
            run(vec![(
                "only",
                Value::Text("AudioVisualAppliance, door".into())
            )])
            .is_ok()
        );
        let err = run(vec![("only", Value::Text("IfcDoor".into()))])
            .unwrap_err()
            .to_string();
        assert!(err.contains("no objects"), "{err}");
    }

    #[test]
    fn import_nodes_point_to_the_one_for_the_file() {
        let err = run(vec![(
            "file",
            Value::Text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n".into()),
        )])
        .unwrap_err()
        .to_string();
        assert!(err.contains("import_mesh"), "{err}");
        let step = include_str!("../../../examples/files/angle_bracket.step");
        let err = run(vec![("file", Value::Text(step.into()))])
            .unwrap_err()
            .to_string();
        assert!(err.contains("import_step"), "{err}");
        let err = run(vec![("file", Value::Text(String::new()))])
            .unwrap_err()
            .to_string();
        assert!(err.contains("--file"), "{err}");
    }
}
