//! `building_walls`, `building_slabs` and `building_join`: walls and slabs with openings for BIM
//! programs, and several parts as one building. The model is `algo_core::building`.

use std::collections::BTreeMap;

use algo_core::building::straight_runs;
use algo_core::{
    Building, CoreError, DataTree, OpeningKind, OpensTo, Slab, SlabFace, SlabKind, SlabOpening, Value, ValueType, Wall,
    WallOpening, WallSide,
};
use serde_json::json;

use crate::building::{bad, material, material_kind, names_for, sizes, storeys, texts, unit_of};
use crate::nodes::{one_or_each, require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, ParamAccess, PortSpec, optional_port, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

/// Run `f` on each matched branch of the required and then the optional ports (empty where
/// nothing is wired), putting its lists on the outputs in order.
fn per_branch(
    inputs: &Outputs,
    ports: &[&str],
    optional: &[&str],
    outs: &[&str],
    mut f: impl FnMut(&[&[Value]]) -> Result<Vec<Vec<Value>>, CoreError>,
) -> Result<Outputs, CoreError> {
    let mut trees: Vec<&DataTree<Value>> = ports.iter().map(|n| require_input(inputs, n)).collect::<Result<_, _>>()?;
    let none = DataTree::from_list(Vec::new());
    trees.extend(optional.iter().map(|n| inputs.get(*n).filter(|t| t.item_count() > 0).unwrap_or(&none)));
    let mut out: Vec<DataTree<Value>> = outs.iter().map(|_| DataTree::new()).collect();
    for (path, slices) in DataTree::match_branches(&trees) {
        for (tree, items) in out.iter_mut().zip(f(&slices)?) {
            tree.insert_branch(path.clone(), items);
        }
    }
    Ok(outs.iter().map(|n| n.to_string()).zip(out).collect())
}

/// The error of one item of a port, saying which.
fn at_item(port: &str, i: usize, e: CoreError) -> CoreError {
    match e {
        CoreError::InvalidParameter(reason) => bad(format!("{port} {i}: {reason}")),
        other => other,
    }
}

fn flags(slice: &[Value], n: usize, port: &str) -> Result<Vec<bool>, CoreError> {
    one_or_each(slice.iter().map(Value::as_bool).collect::<Result<_, _>>()?, n, port)
}

/// The material and role inputs walls and slabs share.
fn material_ports(kind: &str, each: &str) -> [PortSpec; 5] {
    [
        port("material", ValueType::Text, ParamAccess::List, Some(json!("")), &format!("Material or grade, e.g. \"C30/37\"; empty uses the name of `material_kind`{each}")),
        port("material_kind", ValueType::Text, ParamAccess::List, Some(json!(kind)), &format!("`concrete`, `brick`, `wood`, `steel`, `aluminium`, `glass` or `other`; sets the colour and the usual density{each}")),
        port("density_kg_m3", ValueType::Number, ParamAccess::List, Some(json!(0.0)), &format!("Density in kg/m³ for the weights; 0 = usual for `material_kind` (concrete 2400, brick 1800, wood 420, steel 7850, aluminium 2700, glass 2500){each}")),
        port("load_bearing", ValueType::Bool, ParamAccess::List, Some(json!(true)), &format!("Whether it carries load{each}")),
        port("external", ValueType::Bool, ParamAccess::List, Some(json!(false)), &format!("Whether it is on the outside of the building{each}")),
    ]
}

fn unit_port() -> PortSpec {
    port("model_unit_m", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Length of one model unit in metres: 1 for metres, 0.001 for millimetres. The same as in `building_frame`")
}

const WALL_PORTS: [&str; 15] = [
    "lines", "height", "thickness_mm", "side", "opening_width_mm", "opening_height_mm", "material", "material_kind",
    "density_kg_m3", "load_bearing", "external", "model_unit_m", "opening_kind", "door_opens_to", "frame_material",
];
const WALL_OPTIONAL: [&str; 3] = ["opening_points", "names", "opening_names"];
const WALL_OUTS: [&str; 5] = ["building", "mesh", "areas_m2", "volumes_m3", "mass_kg"];

pub(crate) struct BuildingWallsNode;
impl NodeOp for BuildingWallsNode {
    fn meta(&self) -> NodeMeta {
        let each = "; one for all lines or one per line";
        let hole = "; one for all openings or one per point";
        let [material, material_kind, density, load_bearing, external] = material_ports("concrete", each);
        NodeMeta {
            op: "building_walls".into(),
            category: "structure".into(),
            description: "Turn lines on the floor into the upright walls of a building, with doors, windows and passages in them, for BIM programs: output `building` and export with `--out house.ifc` (IFC4). Each straight run of a line or polyline is one wall. Walls that meet at their ends with the same foot and height get a mitred corner, and a wall that ends on another one stops at its face, also between several of these nodes. Give openings as points on the walls: the middle of the bottom edge, so z is the floor for a door and the sill for a window. They stay openings in the file, so the BIM program cuts them. `opening_kind` puts a door or window in them, with a frame and leaves or glass, which the program lists as doors and windows; without it they are empty holes. Several building outputs in one graph go into one file. Each branch is one building part.".into(),
            inputs: vec![
                port("lines", ValueType::Curve, ParamAccess::List, None, "Lines along the foot of the walls, level. A closed outline makes a ring of walls"),
                port("height", ValueType::Number, ParamAccess::List, None, &format!("Height of the walls in model units{each}")),
                port("thickness_mm", ValueType::Number, ParamAccess::List, Some(json!(200.0)), &format!("Thickness in mm{each}")),
                port("side", ValueType::Text, ParamAccess::List, Some(json!("center")), &format!("Where the wall stands: `center` on the line, or `left` or `right` of it, looking along the line (`left` is inside a counter-clockwise outline){each}")),
                optional_port("opening_points", ValueType::Point, ParamAccess::List, "Middle of the bottom edge of each opening, on its wall"),
                port("opening_width_mm", ValueType::Number, ParamAccess::List, Some(json!(900.0)), &format!("Width of the openings in mm{hole}")),
                port("opening_height_mm", ValueType::Number, ParamAccess::List, Some(json!(2100.0)), &format!("Height of the openings in mm{hole}")),
                port("opening_kind", ValueType::Text, ParamAccess::List, Some(json!("opening")), &format!("What stands in the openings: `opening` (nothing, a hole), `door` or `door_left` (hinges on the left), `door_right`, `door_double` (two leaves), `window`, `window_2_panes` or `window_3_panes` (side by side), or `auto`: a door when the opening starts at the wall's foot, a window otherwise. Hinges are left or right as seen by someone who pushes the door open, the way IFC counts them{hole}")),
                port("door_opens_to", ValueType::Text, ParamAccess::List, Some(json!("left")), &format!("Side of the wall a door swings to: `left` or `right` of the line, looking along it (`left` is inside a counter-clockwise outline). The door stands flush with that face{hole}")),
                port("frame_material", ValueType::Text, ParamAccess::List, Some(json!("wood")), &format!("What window frames, door frames and door leaves are made of: `wood`, `aluminium`, `steel`, `concrete`, `brick`, `glass`, or `other` for plastic{hole}")),
                optional_port("names", ValueType::Text, ParamAccess::List, "A name per line, shown in the BIM program; unnamed walls are numbered (Wall 1, ...). A line with several walls numbers them NAME.1, NAME.2"),
                optional_port("opening_names", ValueType::Text, ParamAccess::List, "A name per opening, e.g. \"Door D1\", which its door or window gets too; unnamed ones are numbered"),
                material, material_kind, density, load_bearing, external,
                unit_port(),
            ],
            outputs: vec![
                out_port("building", ValueType::Building, "The walls, for `.ifc` export or `building_join`; previews and renders show it"),
                out_port("mesh", ValueType::Mesh, "The walls with their openings cut and the doors and windows in them, as a mesh in model units, for `.glb` and other mesh exports, drawings and other nodes"),
                out_port("areas_m2", ValueType::Number, "Area of one side of each wall in m², openings taken off"),
                out_port("volumes_m3", ValueType::Number, "Volume of each wall in m³, openings taken off"),
                out_port("mass_kg", ValueType::Number, "Total mass of the walls in kg, doors and windows left out"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &WALL_PORTS, &WALL_OPTIONAL, &WALL_OUTS, |s| {
            let building = walls(s)?;
            building.check()?;
            let (bodies, _) = building.wall_bodies()?;
            let areas: Vec<f64> = bodies.iter().map(|b| b.side_areas()[1]).collect();
            let volumes = bodies.iter().zip(&areas).map(|(b, a)| a * b.thickness()).collect();
            outputs(building, areas, volumes)
        })
    }
}

/// `building`, `mesh`, `areas_m2`, `volumes_m3` and `mass_kg`.
fn outputs(building: Building, areas: Vec<f64>, volumes: Vec<f64>) -> Result<Vec<Vec<Value>>, CoreError> {
    let list = |v: Vec<f64>| v.into_iter().map(Value::Number).collect();
    let (mesh, mass) = (building.to_mesh()?, building.mass_kg()?);
    Ok(vec![vec![Value::Building(building)], vec![Value::Mesh(mesh)], list(areas), list(volumes), vec![Value::Number(mass)]])
}

fn walls(s: &[&[Value]]) -> Result<Building, CoreError> {
    let unit_m = unit_of(s[11])?;
    let n = s[0].len();
    let (heights, thicknesses) = (sizes(s[1], n, "height")?, sizes(s[2], n, "thickness_mm")?);
    let sides = one_or_each(texts(s[3])?, n, "side")?;
    let materials = one_or_each(texts(s[6])?, n, "material")?;
    let kinds = one_or_each(texts(s[7])?, n, "material_kind")?;
    let densities = sizes(s[8], n, "density_kg_m3")?;
    let (load_bearing, external) = (flags(s[9], n, "load_bearing")?, flags(s[10], n, "external")?);
    let names = names_for(s[16], n, "names", "line")?;

    let mut out = Building { unit_m, ..Default::default() };
    for (i, line) in s[0].iter().enumerate() {
        let line = line.as_curve()?;
        let material = material(&materials[i], &kinds[i], densities[i])?;
        let side = WallSide::from_name(&sides[i])
            .ok_or_else(|| bad(format!("side must be center, left or right, got '{}'", sides[i])))?;
        let runs = straight_runs(line.points(), line.is_closed(), unit_m);
        let several = runs.len() > 1;
        for (k, ends) in runs.into_iter().enumerate() {
            out.walls.push(Wall {
                ends,
                height: heights[i],
                thickness_mm: thicknesses[i],
                side,
                openings: Vec::new(),
                material: material.clone(),
                load_bearing: load_bearing[i],
                external: external[i],
                name: names[i].as_ref().map(|n| if several { format!("{n}.{}", k + 1) } else { n.clone() }),
                key: format!("{i}/{k}"),
            });
        }
    }

    let count = s[15].len();
    if count > 0 {
        let (widths, heights) = (sizes(s[4], count, "opening_width_mm")?, sizes(s[5], count, "opening_height_mm")?);
        let names = names_for(s[17], count, "opening_names", "point")?;
        let kinds = one_or_each(texts(s[12])?, count, "opening_kind")?;
        let sides = one_or_each(texts(s[13])?, count, "door_opens_to")?;
        let frames = one_or_each(texts(s[14])?, count, "frame_material")?;
        for (i, name) in names.into_iter().enumerate() {
            let opening =
                WallOpening { at: 0.0, sill: 0.0, width_mm: widths[i], height_mm: heights[i], filling: None, name, key: format!("{i}") };
            let kind = OpeningKind::from_name(&kinds[i]).ok_or_else(|| {
                let words: Vec<&str> = OpeningKind::WORDS.iter().map(|(word, _)| *word).collect();
                bad(format!("opening_kind must be one of {}, got '{}'", words.join(", "), kinds[i]))
            })?;
            let opens_to = OpensTo::from_name(&sides[i])
                .ok_or_else(|| bad(format!("door_opens_to must be left or right, got '{}'", sides[i])))?;
            let frame = material_kind(&frames[i], "frame_material")?;
            let point = s[15][i].as_point()?;
            let opening = out.add_wall_opening(point, opening).map_err(|e| at_item("opening_points", i, e))?;
            opening.filling = kind.filling(opening.at_foot(unit_m), opens_to, frame);
        }
    }
    Ok(out)
}

const SLAB_PORTS: [&str; 10] = [
    "outlines", "thickness_mm", "outline_at", "kind", "material", "material_kind", "density_kg_m3", "load_bearing",
    "external", "model_unit_m",
];
const SLAB_OPTIONAL: [&str; 3] = ["openings", "names", "opening_names"];

pub(crate) struct BuildingSlabsNode;
impl NodeOp for BuildingSlabsNode {
    fn meta(&self) -> NodeMeta {
        let each = "; one for all outlines or one per outline";
        let [material, material_kind, density, load_bearing, external] = material_ports("concrete", each);
        NodeMeta {
            op: "building_slabs".into(),
            category: "structure".into(),
            description: "Turn closed outlines into the floors, base slabs and roofs of a building, with stair and shaft openings cut out of them, for BIM programs: output `building` and export with `--out house.ifc` (IFC4). An outline may have any flat shape, level or sloping (a pitched roof plane), and is the top of the slab unless `outline_at` says otherwise. Openings stay openings in the file, so the BIM program cuts them. Level slabs set the storeys of the building when none are given. Several building outputs in one graph go into one file. Each branch is one building part.".into(),
            inputs: vec![
                port("outlines", ValueType::Curve, ParamAccess::List, None, "Closed flat outlines, one per slab"),
                port("thickness_mm", ValueType::Number, ParamAccess::List, Some(json!(200.0)), &format!("Thickness in mm, square to the slab{each}")),
                port("outline_at", ValueType::Text, ParamAccess::List, Some(json!("top")), &format!("Which face the outline is: `top` (finished floor level, the slab hangs below), `middle` or `bottom`{each}")),
                port("kind", ValueType::Text, ParamAccess::List, Some(json!("auto")), &format!("`floor`, `roof`, `base` (on the ground), `landing`, or `auto`: floor when level, roof when it slopes 3 degrees or more{each}")),
                optional_port("openings", ValueType::Curve, ParamAccess::List, "Closed outlines of holes. Each cuts the slab it lies in seen from above, the nearest in height (within 0.5 m), straight through its thickness. Holes must stay clear of the slab's edge and of each other"),
                optional_port("names", ValueType::Text, ParamAccess::List, "A name per outline, shown in the BIM program; unnamed slabs are numbered (Floor 1, Roof 1, ...)"),
                optional_port("opening_names", ValueType::Text, ParamAccess::List, "A name per opening, e.g. \"Stair\"; unnamed ones are numbered"),
                material, material_kind, density, load_bearing, external,
                unit_port(),
            ],
            outputs: vec![
                out_port("building", ValueType::Building, "The slabs, for `.ifc` export or `building_join`; previews and renders show it"),
                out_port("mesh", ValueType::Mesh, "The slabs with their openings cut, as a mesh in model units, for `.glb` and other mesh exports, drawings and other nodes"),
                out_port("areas_m2", ValueType::Number, "Area of each slab in m², openings taken off"),
                out_port("volumes_m3", ValueType::Number, "Volume of each slab in m³, openings taken off"),
                out_port("mass_kg", ValueType::Number, "Total mass in kg"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        per_branch(inputs, &SLAB_PORTS, &SLAB_OPTIONAL, &WALL_OUTS, |s| {
            let building = slabs(s)?;
            building.check()?;
            let bodies = building.slab_bodies()?;
            let areas: Vec<f64> = bodies.iter().map(|b| b.areas()[1]).collect();
            let volumes = bodies.iter().zip(&areas).map(|(b, a)| a * b.thickness).collect();
            outputs(building, areas, volumes)
        })
    }
}

fn slabs(s: &[&[Value]]) -> Result<Building, CoreError> {
    let unit_m = unit_of(s[9])?;
    let n = s[0].len();
    let thicknesses = sizes(s[1], n, "thickness_mm")?;
    let faces = one_or_each(texts(s[2])?, n, "outline_at")?;
    let kinds = one_or_each(texts(s[3])?, n, "kind")?;
    let materials = one_or_each(texts(s[4])?, n, "material")?;
    let material_kinds = one_or_each(texts(s[5])?, n, "material_kind")?;
    let densities = sizes(s[6], n, "density_kg_m3")?;
    let (load_bearing, external) = (flags(s[7], n, "load_bearing")?, flags(s[8], n, "external")?);
    let names = names_for(s[11], n, "names", "outline")?;
    let closed = |v: &Value, port: &str, i: usize| {
        let curve = v.as_curve()?;
        if curve.is_closed() {
            Ok(curve.points().to_vec())
        } else {
            Err(bad(format!("{port} {i} is an open curve; close it")))
        }
    };

    let mut out = Building { unit_m, ..Default::default() };
    for (i, (outline, name)) in s[0].iter().zip(names).enumerate() {
        let mut slab = Slab {
            outline: closed(outline, "outlines", i)?,
            openings: Vec::new(),
            thickness_mm: thicknesses[i],
            face: SlabFace::from_name(&faces[i])
                .ok_or_else(|| bad(format!("outline_at must be top, middle or bottom, got '{}'", faces[i])))?,
            kind: SlabKind::Floor,
            material: material(&materials[i], &material_kinds[i], densities[i])?,
            load_bearing: load_bearing[i],
            external: external[i],
            name,
            key: format!("{i}"),
        };
        slab.kind = match kinds[i].to_ascii_lowercase().as_str() {
            "auto" | "" => SlabKind::from_slope(slab.body(unit_m).map_err(|e| at_item("outlines", i, e))?.slope_deg()),
            other => SlabKind::from_name(other)
                .ok_or_else(|| bad(format!("kind must be auto, floor, roof, base or landing, got '{other}'")))?,
        };
        out.slabs.push(slab);
    }
    let names = names_for(s[12], s[10].len(), "opening_names", "opening")?;
    for (i, (hole, name)) in s[10].iter().zip(names).enumerate() {
        let opening = SlabOpening { outline: closed(hole, "openings", i)?, name, key: format!("{i}") };
        out.add_slab_opening(opening).map_err(|e| at_item("openings", i, e))?;
    }
    Ok(out)
}

pub(crate) struct BuildingJoinNode;
impl NodeOp for BuildingJoinNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "building_join".into(),
            category: "structure".into(),
            description: "Put frames, walls and slabs together as one building, with its storeys and names, for `.ifc` export. An export joins a graph's building outputs by itself, so use this to name the project, building and storeys of a building without a frame, to give levels to all parts at once, or to see the walls of several nodes joined.".into(),
            inputs: vec![
                port("parts", ValueType::Building, ParamAccess::List, None, "Buildings from `building_frame`, `building_walls`, `building_slabs` or this node (use `merge_lists` to join several wires)"),
                optional_port("storey_levels", ValueType::Number, ParamAccess::List, "Floor levels as heights in the model units of the first part, in any order. They replace the levels given in the parts. Left out, the parts' own levels count, and without any they are the tops of level slabs at least 2 m apart, then the lowest point and every height of level beams at least 2 m from those"),
                optional_port("storey_names", ValueType::Text, ParamAccess::List, "A name per level, in the order of `storey_levels`; without them Level 0, Level 1, ... from the bottom"),
                port("project_name", ValueType::Text, ParamAccess::Item, Some(json!("")), "Project name in the file; empty uses the parts' name, or the graph's"),
                port("building_name", ValueType::Text, ParamAccess::Item, Some(json!("")), "Building name in the file; empty uses the parts' name, or \"Building\""),
            ],
            outputs: vec![
                out_port("building", ValueType::Building, "All parts, for `.ifc` export"),
                out_port("mesh", ValueType::Mesh, "All parts as a mesh, in the model units of the first one"),
                out_port("mass_kg", ValueType::Number, "Total mass in kg, doors and windows left out; where a column stands in a wall or a beam in a slab, both count"),
            ],
        }
    }

    fn eval(&self, inputs: &Outputs) -> Result<Outputs, CoreError> {
        let ports = ["parts", "project_name", "building_name"];
        per_branch(inputs, &ports, &["storey_levels", "storey_names"], &["building", "mesh", "mass_kg"], |s| {
            let mut parts = s[0].iter().map(|v| v.as_building().cloned()).collect::<Result<Vec<_>, _>>()?;
            let unit_m = parts.first().ok_or_else(|| bad("nothing is wired to `parts`, or its list is empty"))?.unit_m;
            let given = |i: usize, port: &str| Ok::<_, CoreError>(single_item(s[i], port)?.as_text()?.trim().to_string());
            let (project, name) = (given(1, "project_name")?, given(2, "building_name")?);
            for (i, part) in parts.iter_mut().enumerate() {
                part.prefix_keys(&format!("{i}/"));
                // A name given here goes for every part.
                if !project.is_empty() {
                    part.project.clone_from(&project);
                }
                if !name.is_empty() {
                    part.name.clone_from(&name);
                }
            }
            let levels = storeys(s[3], s[4])?;
            let mut out = Building::merge(parts, unit_m)?;
            if !levels.is_empty() {
                out.storeys = levels;
            }
            out.check()?;
            let (mesh, mass) = (out.to_mesh()?, out.mass_kg()?);
            Ok(vec![vec![Value::Building(out)], vec![Value::Mesh(mesh)], vec![Value::Number(mass)]])
        })
    }
}

#[cfg(test)]
mod tests;
