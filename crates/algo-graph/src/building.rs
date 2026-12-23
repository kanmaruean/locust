//! `building_frame`: centre lines, sections and materials as beams, columns and braces for BIM
//! programs. The model is `algo_core::building`, the file `algo_core::ifc`. Walls, slabs and
//! joining the parts are in `walls_slabs.rs`.

use std::collections::BTreeMap;

use algo_core::building::{slope_deg, straight_runs};
use algo_core::{
    Building, BuildingMember, CoreError, DataTree, Material, MaterialKind, MemberKind, SectionShape, Storey, Value,
    ValueType,
};
use serde_json::json;

use crate::nodes::{numbers, one_or_each, require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

pub(crate) fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

pub(crate) fn texts(slice: &[Value]) -> Result<Vec<String>, CoreError> {
    slice.iter().map(|v| v.as_text().map(|t| t.trim().to_string())).collect()
}

/// The levels given to a node, bottom up, the unnamed ones numbered.
pub(crate) fn storeys(levels: &[Value], names: &[Value]) -> Result<Vec<Storey>, CoreError> {
    let (levels, names) = (numbers(levels)?, texts(names)?);
    if !names.is_empty() && names.len() != levels.len() {
        return Err(bad(format!(
            "storey_names has {} names for {} storey_levels; give one per level",
            names.len(),
            levels.len()
        )));
    }
    let mut storeys: Vec<Storey> = levels
        .iter()
        .enumerate()
        .map(|(i, &elevation)| Storey { name: names.get(i).cloned().unwrap_or_default(), elevation })
        .collect();
    storeys.sort_by(|a, b| a.elevation.total_cmp(&b.elevation));
    for (i, s) in storeys.iter_mut().enumerate().filter(|(_, s)| s.name.is_empty()) {
        s.name = format!("Level {i}");
    }
    Ok(storeys)
}

pub(crate) fn material_kind(name: &str, port: &str) -> Result<MaterialKind, CoreError> {
    MaterialKind::from_name(name).ok_or_else(|| {
        bad(format!("{port} must be steel, aluminium, wood, concrete, brick, glass or other, got '{name}'"))
    })
}

/// A material by its name (empty for its family's), family and density (0 for the usual one).
pub(crate) fn material(name: &str, kind: &str, density: f64) -> Result<Material, CoreError> {
    let kind = material_kind(kind, "material_kind")?;
    let density_kg_m3 = match density {
        0.0 => kind
            .usual_density()
            .ok_or_else(|| bad("material_kind 'other' has no usual density; set density_kg_m3"))?,
        given => given,
    };
    let mut name = name.to_string();
    if name.is_empty() {
        name = kind.title();
    }
    Ok(Material { name, kind, density_kg_m3, e_modulus_pa: None, yield_pa: None })
}

/// Names wired to an optional port: none, or one per item.
pub(crate) fn names_for(slice: &[Value], n: usize, port: &str, items: &str) -> Result<Vec<Option<String>>, CoreError> {
    let names = texts(slice)?;
    if !names.is_empty() && names.len() != n {
        return Err(bad(format!("{port} has {} values for {n} {items}s; give one per {items}", names.len())));
    }
    Ok((0..n).map(|i| names.get(i).filter(|n| !n.is_empty()).cloned()).collect())
}

pub(crate) fn unit_of(slice: &[Value]) -> Result<f64, CoreError> {
    let unit_m = single_item(slice, "model_unit_m")?.as_number()?;
    if unit_m.is_finite() && unit_m > 0.0 { Ok(unit_m) } else { Err(bad(format!("model_unit_m must be > 0, got {unit_m}"))) }
}

/// Numbers of 0 or more, one for all or one each.
pub(crate) fn sizes(slice: &[Value], n: usize, port: &str) -> Result<Vec<f64>, CoreError> {
    let values = one_or_each(numbers(slice)?, n, port)?;
    match values.iter().find(|v| !(v.is_finite() && **v >= 0.0)) {
        Some(v) => Err(bad(format!("{port} must be 0 or more, got {v}"))),
        None => Ok(values),
    }
}

pub(crate) struct BuildingFrameNode;

const PORTS: [&str; 12] = [
    "elements", "section", "kind", "up_vector", "material", "material_kind", "density_kg_m3", "e_modulus_mpa",
    "yield_mpa", "project_name", "building_name", "model_unit_m",
];

const OPTIONAL: [&str; 3] = ["names", "storey_levels", "storey_names"];

const OUTS: [&str; 4] = ["building", "mesh", "kinds", "mass_kg"];

impl NodeOp for BuildingFrameNode {
    fn meta(&self) -> NodeMeta {
        let per_curve = "; one for all curves or one per curve";
        NodeMeta {
            op: "building_frame".into(),
            category: "structure".into(),
            description: "Turn centre lines into the beams, columns and braces of a building, with their sections and materials, for BIM programs: output `building` and export with `--out frame.ifc` (IFC4). Wire in the same curves as `frame_analysis` or `truss_analysis` and `section` from `frame_section`. Each straight run of a curve is one member (points along a straight line don't split it). Steep members (75 degrees or more) become columns, flat ones (20 degrees or less) beams, the rest braces, unless `kind` says otherwise. Sections sit centred on the line, turned by `up_vector` as in `frame_analysis`: depth toward it. Members run from point to point of the lines, so beams reach the column's centre line; nothing is cut at the joints. Floors and walls come from `building_slabs` and `building_walls`; several building outputs in one graph go into one file. Each branch is one building part.".into(),
            inputs: vec![
                port("elements", ValueType::Curve, ParamAccess::List, None, "Member centre lines, e.g. the curves wired to `frame_analysis`"),
                port("section", ValueType::Text, ParamAccess::List, None, &format!("Section with sizes in mm, from `frame_section`'s `section` or typed: `circle D`, `tube DxT`, `rectangle WxH`, `box WxHxT`, `i_beam WxHxWEBxFLANGE`, e.g. \"i_beam 120x240x6.2x9.8\"{per_curve}")),
                port("kind", ValueType::Text, ParamAccess::List, Some(json!("auto")), &format!("`column`, `beam`, `brace`, or `auto` to go by the slope{per_curve}")),
                port("up_vector", ValueType::Vector, ParamAccess::List, Some(json!([0.0, 0.0, 1.0])), &format!("Direction the section's depth leans toward, as in `frame_analysis` (vertical members use +X){per_curve}")),
                optional_port("names", ValueType::Text, ParamAccess::List, "A name per curve, shown in the BIM program; unnamed members are numbered (Column 1, Beam 1, ...). A curve with several members numbers them NAME.1, NAME.2"),
                port("material", ValueType::Text, ParamAccess::List, Some(json!("")), &format!("Material or grade, e.g. \"S355\"; empty uses the name of `material_kind`{per_curve}")),
                port("material_kind", ValueType::Text, ParamAccess::List, Some(json!("steel")), &format!("`steel`, `aluminium`, `wood`, `concrete`, `brick`, `glass` or `other`; sets the colour and the usual density{per_curve}")),
                port("density_kg_m3", ValueType::Number, ParamAccess::List, Some(json!(0.0)), &format!("Density in kg/m³ for the weights; 0 = usual for `material_kind` (steel 7850, aluminium 2700, wood 420, concrete 2400, brick 1800, glass 2500){per_curve}")),
                port("e_modulus_mpa", ValueType::Number, ParamAccess::List, Some(json!(0.0)), &format!("Young's modulus in MPa to record with the material; 0 leaves it out{per_curve}")),
                port("yield_mpa", ValueType::Number, ParamAccess::List, Some(json!(0.0)), &format!("Yield stress in MPa to record with a steel; 0 leaves it out{per_curve}")),
                optional_port("storey_levels", ValueType::Number, ParamAccess::List, "Floor levels as heights in model units, in any order. Left out, they are the lowest point and every height of level beams at least 2 m above the level before. A member belongs to the level at its foot (a beam at its own height), or up to 0.5 m above it"),
                optional_port("storey_names", ValueType::Text, ParamAccess::List, "A name per level, in the order of `storey_levels`; without them Level 0, Level 1, ... from the bottom"),
                port("project_name", ValueType::Text, ParamAccess::Item, Some(json!("")), "Project name in the file; empty uses the graph's name. The ids of members start from it, so give each project its own"),
                port("building_name", ValueType::Text, ParamAccess::Item, Some(json!("")), "Building name in the file; empty for \"Building\""),
                port("model_unit_m", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Length of one model unit in metres: 1 for metres, 0.001 for millimetres"),
            ],
            outputs: vec![
                out_port("building", ValueType::Building, "The members, for `.ifc` export; previews and renders show it with its real sections"),
                out_port("mesh", ValueType::Mesh, "The members as a mesh with their real sections in model units, for `.glb` and other mesh exports, drawings and other nodes"),
                out_port("kinds", ValueType::Text, "`column`, `beam` or `brace` per member"),
                out_port("mass_kg", ValueType::Number, "Total mass in kg, joints not deducted"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let mut trees: Vec<&DataTree<Value>> =
            PORTS.iter().map(|n| require_input(inputs, n)).collect::<Result<_, _>>()?;
        // An optional input left alone counts as an empty list on every branch.
        let none = DataTree::from_list(Vec::new());
        trees.extend(OPTIONAL.iter().map(|n| inputs.get(*n).filter(|t| t.item_count() > 0).unwrap_or(&none)));
        let mut out_trees: Vec<DataTree<Value>> = OUTS.iter().map(|_| DataTree::new()).collect();
        for (path, s) in DataTree::match_branches(&trees) {
            let building = building(&s)?;
            let kinds = building.members.iter().map(|m| Value::Text(m.kind.to_string())).collect();
            let items = [
                vec![Value::Mesh(building.to_mesh()?)],
                kinds,
                vec![Value::Number(building.mass_kg()?)],
            ];
            for (tree, items) in out_trees[1..].iter_mut().zip(items) {
                tree.insert_branch(path.clone(), items);
            }
            out_trees[0].insert_branch(path, vec![Value::Building(building)]);
        }
        Ok(OUTS.iter().map(|n| n.to_string()).zip(out_trees).collect())
    }
}

fn building(s: &[&[Value]]) -> Result<Building, CoreError> {
    let unit_m = unit_of(s[11])?;
    let n = s[0].len();
    let text_each = |i: usize| one_or_each(texts(s[i])?, n, PORTS[i]);
    let number_each = |i: usize| sizes(s[i], n, PORTS[i]);
    let sections: Vec<SectionShape> = text_each(1)?.iter().map(|t| t.parse()).collect::<Result<_, _>>()?;
    let kinds = text_each(2)?;
    let ups = s[3].iter().map(Value::as_vector).collect::<Result<Vec<_>, _>>()?;
    let ups = one_or_each(ups, n, "up_vector")?;
    let (materials, material_kinds) = (text_each(4)?, text_each(5)?);
    let (densities, stiffnesses, yields) = (number_each(6)?, number_each(7)?, number_each(8)?);
    let names = names_for(s[12], n, "names", "curve")?;

    let mut members = Vec::new();
    for (i, curve) in s[0].iter().enumerate() {
        let curve = curve.as_curve()?;
        let kind = match kinds[i].to_ascii_lowercase().as_str() {
            "auto" | "" => None,
            other => Some(
                MemberKind::from_name(other)
                    .ok_or_else(|| bad(format!("kind must be auto, column, beam or brace, got '{other}'")))?,
            ),
        };
        let known = |mpa: f64| (mpa > 0.0).then_some(mpa * 1e6);
        let mut material = material(&materials[i], &material_kinds[i], densities[i])?;
        if yields[i] > 0.0 && material.kind != MaterialKind::Steel {
            return Err(bad(format!("yield_mpa is recorded for steel only; set it to 0 for {}", material.kind.as_str())));
        }
        (material.e_modulus_pa, material.yield_pa) = (known(stiffnesses[i]), known(yields[i]));
        let runs = straight_runs(curve.points(), curve.is_closed(), unit_m);
        let several = runs.len() > 1;
        for (k, ends) in runs.into_iter().enumerate() {
            members.push(BuildingMember {
                ends,
                up: ups[i],
                shape: sections[i],
                material: material.clone(),
                kind: kind.unwrap_or_else(|| MemberKind::from_slope(slope_deg(ends))),
                name: names[i].as_ref().map(|n| if several { format!("{n}.{}", k + 1) } else { n.clone() }),
                key: format!("{i}/{k}"),
            });
        }
    }

    let out = Building {
        project: single_item(s[9], "project_name")?.as_text()?.trim().to_string(),
        name: single_item(s[10], "building_name")?.as_text()?.trim().to_string(),
        unit_m,
        storeys: storeys(s[13], s[14])?,
        members,
        ..Default::default()
    };
    out.check()?;
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{EvalOutput, GraphDoc, default_registry, evaluate};

    fn try_run(graph: serde_json::Value) -> crate::Result<EvalOutput> {
        evaluate(&serde_json::from_value::<GraphDoc>(graph).unwrap(), &default_registry())
    }

    /// A frame drawn as one line through (0,0,0), (0,0,3), (0,0,6), (5,0,6), with more inputs.
    fn frame(inputs: serde_json::Value) -> serde_json::Value {
        let mut all = json!({ "section": "tube 60.3x4" });
        all.as_object_mut().unwrap().extend(inputs.as_object().unwrap().clone());
        json!({ "name": "Shed", "nodes": [
            { "id": "line", "op": "polyline", "inputs": { "points": [[0, 0, 0], [0, 0, 3], [0, 0, 6], [5, 0, 6]] } },
            { "id": "f", "op": "building_frame", "inputs": all }
        ], "wires": [{ "from": "line.curve", "to": "f.elements" }], "outputs": ["f.building"] })
    }

    fn fails(inputs: serde_json::Value) -> String {
        try_run(frame(inputs)).unwrap_err().to_string()
    }

    #[test]
    fn a_bent_line_is_a_column_and_a_beam() {
        let b = try_run(frame(json!({ "names": ["A"], "yield_mpa": 235 }))).unwrap().collect_building().unwrap();
        let got: Vec<_> = b.members.iter().map(|m| (m.kind.as_str(), m.name.as_deref().unwrap(), m.length())).collect();
        assert_eq!(got, [("column", "A.1", 6.0), ("beam", "A.2", 5.0)]);
        assert_eq!(b.members[1].key, "f.building/{0}/0/0/1");
        let m = &b.members[0].material;
        assert_eq!((m.name.as_str(), m.density_kg_m3, m.e_modulus_pa, m.yield_pa), ("Steel", 7850.0, None, Some(235e6)));
    }

    #[test]
    fn the_example_is_the_frame_that_was_checked() {
        let doc: GraphDoc = serde_json::from_str(include_str!("../../../examples/braced_frame_ifc.json")).unwrap();
        let out = evaluate(&doc, &default_registry()).unwrap();
        let number = |end: &str| out.outputs.iter().find(|(e, _)| e == end).unwrap().1.iter_items().next().unwrap().as_number().unwrap();
        assert!((number("frame.mass_kg") - number("fe.mass_kg")).abs() < 1e-9 * number("fe.mass_kg"));
        assert!(number("fe.max_utilization") < 1.0);
        let report = serde_json::to_value(out.inspection_report(&doc)).unwrap();
        let stats = &report["outputs"][0]["building_stats"];
        assert_eq!(stats["members"], json!({ "column": 6, "beam": 10, "brace": 8 }));
        assert_eq!(stats["storeys"][2], json!({ "name": "Roof", "elevation_m": 7.0, "members": 5, "walls": 0, "slabs": 0 }));
        assert_eq!(stats["sections"]["CHS 76.1x4"], 8);
        // The building shows on its own, and once when its mesh is there too.
        let faces = out.collect_merged_mesh().unwrap().faces().len();
        let mut alone = doc.clone();
        alone.outputs = vec!["frame.building".into()];
        assert_eq!(evaluate(&alone, &default_registry()).unwrap().collect_merged_mesh().unwrap().faces().len(), faces);
    }

    #[test]
    fn scripts_and_lists_pass_buildings_on() {
        let mut g = frame(json!({}));
        g["nodes"].as_array_mut().unwrap().push(json!({ "id": "s", "op": "script", "inputs": { "code": "a = x;" } }));
        g["wires"].as_array_mut().unwrap().push(json!({ "from": "f.building", "to": "s.x" }));
        g["outputs"] = json!(["s.a"]);
        assert_eq!(try_run(g).unwrap().collect_building().unwrap().members.len(), 2);
    }

    #[test]
    fn wrong_inputs_say_what_to_change() {
        for (inputs, says) in [
            (json!({ "section": "HEB 200" }), "i_beam WxHxWEBxFLANGE"),
            (json!({ "section": ["tube 60x4", "tube 50x4"] }), "section has 2 values for 1 items"),
            (json!({ "kind": "wall" }), "auto, column, beam or brace"),
            (json!({ "material_kind": "stone" }), "got 'stone'"),
            (json!({ "material_kind": "other" }), "set density_kg_m3"),
            (json!({ "material_kind": "wood", "yield_mpa": 24 }), "steel only"),
            (json!({ "names": ["A", "B"] }), "one per curve"),
            (json!({ "storey_levels": [0, 3], "storey_names": ["Ground"] }), "one per level"),
            (json!({ "model_unit_m": 1e-4 }), "shorter than 1 mm"),
            (json!({ "model_unit_m": 0 }), "model_unit_m must be > 0"),
        ] {
            let err = fails(inputs.clone());
            assert!(err.contains(says), "{inputs}: {err}");
        }
    }

    #[test]
    fn levels_can_be_given_in_any_order() {
        let g = frame(json!({ "storey_levels": [6, 0, 3], "storey_names": ["Roof", "", "First"], "project_name": "P", "building_name": "B" }));
        let b = try_run(g).unwrap().collect_building().unwrap();
        assert_eq!((b.project.as_str(), b.name.as_str()), ("P", "B"));
        assert_eq!(b.levels().iter().map(|l| l.name.clone()).collect::<Vec<_>>(), ["Level 0", "First", "Roof"]);
        assert_eq!(b.on_storey(&b.levels()).members, [0, 2]);
    }
}
