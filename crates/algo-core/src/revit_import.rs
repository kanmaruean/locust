//! Reading Revit family files (`.rfa`): the product shapes Revit saved in them, as meshes in mm.
//!
//! The file is opened with the `rvt` crate (rvt-rs, Apache-2.0). A family keeps, for every form in
//! it, the picture Revit last drew of it: exact surfaces and edges, which `rvt` turns into
//! triangles. This module decides which of those forms are the product:
//!
//! - a void cuts and is never drawn, and a solid cut by voids is drawn by the combination that
//!   holds both, not by itself;
//! - the block a face-based family is modelled on (its host) is named by the family's own record;
//!   the host of a wall-based family is a wall, which is no form;
//! - a form whose `Visible` is off is hidden, and one shown only in coarse or medium views stands
//!   in for another at full detail.
//!
//! What can't be read is said in [`RevitFamily::notes`] and never replaced by a stand-in. Only the
//! type the file was saved with has shapes in it: Revit builds the others when it needs them.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::panic::{AssertUnwindSafe, catch_unwind};

use glam::DVec3;
use rvt::RevitFile;
use rvt::part_atom::FamilyType;
use rvt::reader::OpenLimits;
use rvt::research::graph_value::Fv;
use rvt::research::native_document::{NATIVE_RELEASES, Options};
use rvt::research::native_element_parameters::ElementParameter;
use rvt::research::native_parameters::{GraphLimits, ObjectGraph, decode_graph_with_limits};
use rvt::research::{native_family_types, native_form_geometry, native_saved_scene};

use crate::csg::stitch_t_junctions;
use crate::error::{CoreError, Result};
use crate::geometry::Mesh;

/// Revit's own length unit, in mm.
const FOOT: f64 = 304.8;
/// Corners this close (mm) are one: faces that share an edge put its points in the same place, but
/// for rounding.
const WELD: f64 = 0.005;
/// How far (mm) off an edge a corner of the face beside it may lie: first as rounding leaves it,
/// then, for a body still open, as far as two faces that divide the curve between them differently
/// can be apart (Revit draws curves to 0.001 ft).
const STITCH: [f64; 2] = [0.02, 0.35];
/// Largest file read, and most values in one record of it.
const MAX_FILE_BYTES: u64 = 512 * 1024 * 1024;
const MAX_VALUES: usize = 20_000_000;

/// The first bytes of a Revit file (and of any other Microsoft compound file).
const COMPOUND_FILE: [u8; 8] = [0xD0, 0xCF, 0x11, 0xE0, 0xA1, 0xB1, 0x1A, 0xE1];

/// The view-detail bits of a form's `m_famElemVisibility`.
const SHOWN_FINE: u64 = 0x8000;
/// The built-in parameter `Visible` (`IS_VISIBLE_PARAM`).
const VISIBLE: i64 = -1_006_205;

/// Whether `bytes` start as a Revit file does. Old Word, Excel and MSI files start the same.
pub fn looks_like_revit(bytes: &[u8]) -> bool {
    bytes.starts_with(&COMPOUND_FILE)
}

/// One body of a family.
#[derive(Debug, Clone)]
pub struct RevitPart {
    /// What it is in the file: the subcategory it is on, else its material, else the kind of form.
    pub name: String,
    /// The subcategory the author put it on, when it has one of its own.
    pub category: Option<String>,
    pub material: Option<String>,
    pub mesh: Mesh,
    /// Whether every face of it was read and they close into a solid.
    pub complete: bool,
}

/// What a family file holds.
#[derive(Debug, Clone, Default)]
pub struct RevitFamily {
    /// The Revit release that saved it (2021).
    pub release: u32,
    /// The type the shapes are of, and every type in the file, by name.
    pub current_type: Option<String>,
    pub types: Vec<String>,
    /// `name: value` of the current type's parameters, lengths in mm.
    pub parameters: Vec<(String, String)>,
    pub parts: Vec<RevitPart>,
    /// What was left out or could not be read.
    pub notes: Vec<String>,
}

fn bad(why: impl std::fmt::Display) -> CoreError {
    CoreError::InvalidParameter(format!("cannot import the Revit file: {why}"))
}

/// Read a Revit family saved by Revit 2015 to 2027. `leave_out` holds words: a body whose
/// subcategory or material has one of them in its name is left out, with a note.
pub fn read_rfa(bytes: &[u8], scale: f64, leave_out: &[String]) -> Result<RevitFamily> {
    if !scale.is_finite() || scale <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "import scale must be a finite number > 0, got {scale}"
        )));
    }
    if !looks_like_revit(bytes) {
        return Err(bad("it does not start as a Revit file does"));
    }
    // The file is someone else's, and the reader is a large one: a slip in it should fail this
    // node, not the program.
    catch_unwind(AssertUnwindSafe(|| read(bytes, scale, leave_out)))
        .unwrap_or_else(|_| Err(bad("the reader stopped on data it does not know")))
}

/// How a form is shown.
#[derive(Debug, Clone, Default)]
struct Form {
    class: String,
    cutting: bool,
    hidden: bool,
    not_in_fine: bool,
    category: Option<i64>,
    material: Option<i64>,
    /// The type a nested instance is of.
    symbol: Option<i64>,
}

#[derive(Debug, Default)]
struct Records {
    /// The class of every element.
    classes: BTreeMap<u64, String>,
    forms: BTreeMap<u64, Form>,
    /// Each combination's solids, which it draws in their place.
    combinations: BTreeMap<u64, Vec<u64>>,
    categories: BTreeMap<i64, String>,
    materials: BTreeMap<i64, Material>,
    hosts: BTreeSet<u64>,
    /// Nested families, and their types with the family each is of.
    families: BTreeMap<i64, String>,
    symbols: BTreeMap<i64, (Option<i64>, String)>,
    unread: usize,
}

#[derive(Debug, Clone)]
struct Material {
    name: String,
    color: [u8; 3],
}

/// The classes that hold a family's model geometry.
const FORMS: [&str; 11] = [
    "ExtrusionElem",
    "RevolutionElem",
    "SweepElem",
    "BlendElem",
    "SweptBlendElem",
    "FreeFormElement",
    "FormElem",
    "Text3dElem",
    "FamilyInstance",
    "ImportInstance",
    "DirectShape",
];

/// Other classes that hold faces: what the forms are drawn from, flat drawing symbols, and the
/// wall a wall-based family is modelled on.
const NOT_FORMS: [&str; 4] = [
    "FamilySymbol",
    "MasterImportSymbol",
    "FilledRegion",
    "SWall",
];

fn is_combination(class: &str) -> bool {
    class.ends_with("GeomCombination")
}

/// An ElementId as either shape of the schema saves it: `m_id64` from Revit 2024, `m_id` before.
fn element_id(value: &Fv) -> Option<i64> {
    let inner = value.get("m_id")?;
    inner.as_i64().or_else(|| {
        inner
            .get("m_id64")
            .or_else(|| inner.get("m_id"))
            .and_then(Fv::as_i64)
    })
}

/// An ElementId field that names an element of the file.
fn named(root: &Fv, field: &str) -> Option<i64> {
    root.get(field).and_then(element_id).filter(|id| *id > 0)
}

fn visible(graph: &ObjectGraph) -> bool {
    graph
        .objects
        .iter()
        .filter(|o| o.class_name == "ParamValueSetInt")
        .filter_map(|o| o.fields.get("m_paramSet")?.as_array())
        .flatten()
        .find(|p| p.get("m_paramId").and_then(element_id) == Some(VISIBLE))
        .and_then(|p| p.get("m_value")?.as_i64())
        != Some(0)
}

fn form(class: &str, graph: &ObjectGraph) -> Form {
    let root = &graph.objects[0].fields;
    let flag = |name: &str| root.get(name).and_then(Fv::as_bool) == Some(true);
    let in_view = root.get("m_ownerDBViewId").and_then(element_id);
    let detail = root
        .get("m_famElemVisibility")
        .and_then(|v| v.get("m_flags")?.as_u64());
    Form {
        class: class.to_string(),
        cutting: flag("m_cutting"),
        // An element of one view (a detail, a symbol) is no part of the product.
        hidden: !visible(graph) || flag("m_invisible") || in_view.is_some_and(|id| id != -1),
        not_in_fine: detail.is_some_and(|bits| bits & SHOWN_FINE == 0),
        category: named(root, "m_categoryId"),
        material: named(root, "m_materialId"),
        symbol: named(root, "m_masterSymbolId"),
    }
}

impl Records {
    fn take(&mut self, id: u64, class: &str, graph: &ObjectGraph) {
        let root = &graph.objects[0].fields;
        let object = |class: &str| graph.objects.iter().find(|o| o.class_name == class);
        let text = |v: &Fv, k: &str| v.get(k).and_then(Fv::as_str).map(str::to_string);
        let Ok(key) = i64::try_from(id) else { return };
        if FORMS.contains(&class) {
            self.forms.insert(id, form(class, graph));
        } else if is_combination(class) {
            self.forms.insert(id, form(class, graph));
            let solids = root
                .get("m_svMap")
                .and_then(Fv::as_array)
                .into_iter()
                .flatten()
                .filter_map(|pair| u64::try_from(element_id(pair.get("first")?)?).ok())
                .collect();
            self.combinations.insert(id, solids);
        } else if class == "CategoryElem" {
            if let Some(name) = object("Category").and_then(|c| text(&c.fields, "m_name")) {
                self.categories.insert(key, name);
            }
        } else if class == "MaterialElem" {
            if let Some(m) = object("Material")
                && let Some(name) = text(&m.fields, "m_name")
            {
                let rgb = m.fields.get("m_color").and_then(Fv::as_u64);
                let color = rgb.map_or([200; 3], |c| [c as u8, (c >> 8) as u8, (c >> 16) as u8]);
                self.materials.insert(key, Material { name, color });
            }
        } else if class == "FamilySymbol" {
            if let Some(name) = object("SymbolInfo").and_then(|s| text(&s.fields, "m_name")) {
                self.symbols.insert(key, (named(root, "m_familyId"), name));
            }
        } else if class == "Family" {
            // The family's own record has no name (a nested one's does); it names the host.
            if let Some(name) = text(root, "m_name").filter(|n| !n.is_empty()) {
                self.families.insert(key, name);
                return;
            }
            self.hosts.extend(
                graph
                    .objects
                    .iter()
                    .filter(|o| o.class_name == "FamilyElemRef")
                    .filter_map(|o| u64::try_from(element_id(o.fields.get("m_elemId")?)?).ok()),
            );
        }
    }
}

fn read(bytes: &[u8], scale: f64, leave_out: &[String]) -> Result<RevitFamily> {
    let limits = OpenLimits {
        max_file_bytes: MAX_FILE_BYTES,
        ..OpenLimits::default()
    };
    let mut file = RevitFile::open_bytes_with_limits(bytes.to_vec(), limits).map_err(bad)?;
    let release = file.layout_release().map_err(bad)?;
    if !NATIVE_RELEASES.contains(&release) {
        return Err(bad(format!(
            "it was saved by Revit {release}, and files of Revit {} to {} are read",
            NATIVE_RELEASES.start(),
            NATIVE_RELEASES.end()
        )));
    }
    let Ok(about) = file.part_atom() else {
        return Err(bad(
            "it is not a family (.rfa); projects and templates are not read",
        ));
    };
    let printed = about.family_types().unwrap_or_default();

    let document = native_form_geometry::open(&mut file).map_err(bad)?;
    let limits = GraphLimits {
        max_values: MAX_VALUES,
        max_objects: MAX_VALUES,
        max_depth: 128,
    };
    let mut records = Records::default();
    let walked = native_form_geometry::walk(&mut file, &document, &[102], |entry| {
        let class = entry.class.unwrap_or_default();
        records.classes.insert(entry.id, class.to_string());
        let model = FORMS.contains(&class) || is_combination(class);
        if model
            || matches!(
                class,
                "CategoryElem" | "MaterialElem" | "Family" | "FamilySymbol"
            )
        {
            match decode_graph_with_limits(entry.body, &document.registry, &limits) {
                Ok(graph) if !graph.objects.is_empty() => records.take(entry.id, class, &graph),
                _ if model => records.unread += 1,
                _ => {}
            }
        }
        Ok(())
    })
    .map_err(bad)?;

    let unknown = unknown_solids(&mut file, &document, &records)?;

    let mut family = RevitFamily {
        release,
        ..RevitFamily::default()
    };
    if records.unread > 0 || walked.unframed_groups > 0 {
        family.notes.push(format!(
            "INCOMPLETE: {} could not be read, so a body may be missing",
            count(records.unread + walked.unframed_groups, "record")
        ));
    }
    if !unknown.is_empty() {
        let kinds: Vec<&str> = unknown.iter().map(String::as_str).collect();
        family.notes.push(format!(
            "INCOMPLETE: the file has shapes of a kind that is not read ({})",
            kinds.join(", ")
        ));
    }
    read_types(&mut file, &printed, &mut family);

    let shown = choose(&records, leave_out, &mut family.notes);
    if shown.is_empty() {
        family
            .notes
            .push("the family has no solid shapes to show".into());
        return Ok(family);
    }
    let options = Options {
        selected_ids: shown.iter().map(|(id, _)| *id).collect(),
        releases: NATIVE_RELEASES,
        max_graph_values: MAX_VALUES,
        max_graph_objects: MAX_VALUES,
        ..Options::default()
    };
    let scene = native_saved_scene::extract(&mut file, &options).map_err(bad)?;
    let mut saved: BTreeMap<u64, _> = scene
        .elements
        .into_iter()
        .map(|e| (e.id, e.meshes))
        .collect();
    let mut empty = 0;
    for (id, look) in shown {
        let what = look.name(&records);
        let Some(meshes) = saved.remove(&id) else {
            family
                .notes
                .push(format!("MISSING: '{what}' has no saved shape in the file"));
            continue;
        };
        let (mesh, closed) = join(&meshes.primitives, scale)?;
        if mesh.faces().is_empty() {
            // A form the family's settings leave empty (a void took it all) draws nothing.
            if !meshes.diagnostics.is_empty() || meshes.unbounded_faces > 0 {
                family.notes.push(format!(
                    "MISSING: '{what}' could not be read ({})",
                    reason(&meshes.diagnostics)
                ));
            } else {
                empty += 1;
            }
            continue;
        }
        // Surfaces with no edge of their own are what a cut left over. They matter only where the
        // rest does not close without them.
        let complete = meshes.diagnostics.is_empty() && closed;
        if !complete {
            family.notes.push(if meshes.diagnostics.is_empty() {
                format!("'{what}' is not a closed solid")
            } else {
                format!(
                    "INCOMPLETE: '{what}' misses faces that could not be read ({})",
                    reason(&meshes.diagnostics)
                )
            });
        }
        let material = look.material.and_then(|m| records.materials.get(&m));
        let faces = mesh.faces().len();
        family.parts.push(RevitPart {
            name: what,
            category: look
                .category
                .and_then(|c| records.categories.get(&c).cloned()),
            material: material.map(|m| m.name.clone()),
            mesh: match material {
                Some(m) => mesh.with_face_colors(vec![m.color; faces])?,
                None => mesh,
            },
            complete,
        });
    }
    if empty > 0 {
        family.notes.push(format!(
            "{} saved with no surfaces in the file, so nothing is drawn for {}",
            if empty == 1 {
                "1 shape is".into()
            } else {
                format!("{empty} shapes are")
            },
            if empty == 1 { "it" } else { "them" }
        ));
    }
    Ok(family)
}

/// The classes of elements that hold faces and are neither forms nor known to be something else, so
/// that a kind of shape this module does not know is named, not dropped.
fn unknown_solids(
    file: &mut RevitFile,
    document: &native_form_geometry::Document,
    records: &Records,
) -> Result<BTreeSet<String>> {
    // An object written in place starts with this token and the tag of its class.
    let marks: Vec<[u8; 6]> = ["Geometry", "GPolyMesh"]
        .iter()
        .filter_map(|name| document.registry.named(name))
        .map(|class| {
            let [a, b] = class.tag.to_le_bytes();
            [0xFF, 0xFF, 0xFF, 0xFF, a, b]
        })
        .collect();
    let mut found = BTreeSet::new();
    native_form_geometry::walk(file, document, &[103], |entry| {
        let class = records.classes.get(&entry.id).map_or("unnamed", |c| c);
        if !FORMS.contains(&class)
            && !NOT_FORMS.contains(&class)
            && !is_combination(class)
            && !found.contains(class)
            && entry.body.windows(6).any(|w| marks.iter().any(|m| w == m))
        {
            found.insert(class.to_string());
        }
        Ok(())
    })
    .map_err(bad)?;
    Ok(found)
}

fn count(n: usize, what: &str) -> String {
    format!("{n} {what}{}", if n == 1 { "" } else { "s" })
}

fn reason(diagnostics: &[String]) -> String {
    let Some(first) = diagnostics.first() else {
        return "its faces have no edges".into();
    };
    let text = first.split_once(": ").map_or(first.as_str(), |(_, t)| t);
    match diagnostics.len() {
        1 => text.to_string(),
        n => format!("{text}, and {} more", n - 1),
    }
}

impl Form {
    fn name(&self, records: &Records) -> String {
        let category = self.category.and_then(|c| records.categories.get(&c));
        let material = self.material.and_then(|m| records.materials.get(&m));
        let nested = self.symbol.and_then(|s| records.symbols.get(&s));
        category
            .or(material.map(|m| &m.name))
            .cloned()
            .or_else(|| {
                let (family, kind) = nested?;
                let family = family.and_then(|f| records.families.get(&f));
                Some(family.map_or(kind.clone(), |f| format!("{f} : {kind}")))
            })
            .unwrap_or_else(|| {
                match self.class.as_str() {
                    "ExtrusionElem" => "extrusion",
                    "RevolutionElem" => "revolution",
                    "SweepElem" => "sweep",
                    "BlendElem" => "blend",
                    "SweptBlendElem" => "swept blend",
                    "FormElem" => "mass form",
                    "FreeFormElement" | "DirectShape" => "imported solid",
                    "Text3dElem" => "model text",
                    "FamilyInstance" => "nested family",
                    "ImportInstance" => "imported CAD",
                    _ => "solid",
                }
                .into()
            })
    }
}

/// The forms that are drawn, each with how it looks, in the file's order.
fn choose(records: &Records, leave_out: &[String], notes: &mut Vec<String>) -> Vec<(u64, Form)> {
    let combined: BTreeSet<u64> = records.combinations.values().flatten().copied().collect();
    let mut shown = Vec::new();
    let (mut hidden, mut coarse, mut hosts) = (0, 0, 0);
    let mut left: BTreeMap<String, usize> = BTreeMap::new();
    for (&id, own) in &records.forms {
        if own.cutting || combined.contains(&id) {
            continue;
        }
        // A combination looks as the solids in it do.
        let mut look = own.clone();
        if let Some(solids) = records.combinations.get(&id) {
            let solids: Vec<&Form> = solids.iter().filter_map(|s| records.forms.get(s)).collect();
            if let Some(first) = solids.iter().find(|f| !f.hidden).or(solids.first()) {
                look = Form {
                    hidden: solids.iter().all(|f| f.hidden),
                    not_in_fine: solids.iter().all(|f| f.not_in_fine),
                    ..(*first).clone()
                };
            }
            if solids.iter().any(|f| f.hidden) && !look.hidden {
                notes.push(format!(
                    "'{}' joins shown and hidden solids: the hidden ones are in it too",
                    look.name(records)
                ));
            }
            if solids.iter().any(|s| s.not_in_fine) && !look.not_in_fine {
                notes.push(format!(
                    "'{}' joins solids of different view details",
                    look.name(records)
                ));
            }
        }
        let on = |id: Option<i64>, name: &dyn Fn(i64) -> Option<String>| {
            id.and_then(name)
                .map(|n| n.to_lowercase())
                .is_some_and(|n| leave_out.iter().any(|w| n.contains(&w.to_lowercase())))
        };
        let wanted_out = on(look.category, &|c| records.categories.get(&c).cloned())
            || on(look.material, &|m| {
                records.materials.get(&m).map(|m| m.name.clone())
            });
        if records.hosts.contains(&id)
            || records
                .combinations
                .get(&id)
                .is_some_and(|s| s.iter().any(|s| records.hosts.contains(s)))
        {
            hosts += 1;
        } else if look.hidden {
            hidden += 1;
        } else if look.not_in_fine {
            coarse += 1;
        } else if wanted_out {
            *left.entry(look.name(records)).or_default() += 1;
        } else {
            shown.push((id, look));
        }
    }
    if hosts > 0 {
        notes.push("left out: the wall, ceiling or face block the family is modelled on".into());
    }
    if hidden > 0 {
        notes.push(format!(
            "left out: {} that Revit hides",
            count(hidden, "form")
        ));
    }
    if coarse > 0 {
        notes.push(format!(
            "left out: {} drawn only in coarse or medium views",
            count(coarse, "simplified form")
        ));
    }
    for (name, n) in left {
        notes.push(format!(
            "left out: {} on '{name}' (see `leave_out`)",
            count(n, "form")
        ));
    }
    shown
}

/// The types of the family and the values of the one it was saved with. They only describe the
/// shapes, so a table that can't be read is a note.
fn read_types(file: &mut RevitFile, printed: &[FamilyType], family: &mut RevitFamily) {
    let Ok(Some(table)) = native_family_types::read(file) else {
        family
            .notes
            .push("the table of types and parameters could not be read".into());
        return;
    };
    for kind in table.types {
        if kind.current {
            family.current_type = kind.name.clone();
            // Lengths and angles come from the family's records. Other numbers are kept there in
            // units of Revit's own, so they are taken as Revit printed them (`120 V`).
            let mut values: BTreeMap<String, String> = printed
                .iter()
                .filter(|t| printed.len() == 1 || Some(&t.name) == kind.name.as_ref())
                .flat_map(|t| &t.parameters)
                .map(|p| {
                    let name = p.display_name.as_ref().unwrap_or(&p.name);
                    (name.clone(), with_unit(p))
                })
                .collect();
            for p in &kind.parameters {
                if let Some(name) = &p.name
                    && let Some(value) = parameter(p)
                {
                    values.insert(name.clone(), value);
                }
            }
            values.retain(|_, v| !v.is_empty());
            family.parameters = values.into_iter().collect();
        }
        family.types.extend(kind.name);
    }
}

/// A value as Revit printed it, with its unit where the print leaves it out.
fn with_unit(p: &rvt::part_atom::TypeParameter) -> String {
    let value = p.value.trim();
    match (p.units.as_deref(), value.parse::<f64>()) {
        (Some("\""), Ok(inches)) => format!("{} mm", number(inches * 25.4)),
        (Some(unit), Ok(_)) => format!("{value} {unit}"),
        _ => value.to_string(),
    }
}

/// The value of a parameter whose unit is known, or that has none.
fn parameter(p: &ElementParameter) -> Option<String> {
    match (p.si_value, p.si_unit) {
        (Some(v), Some("m")) => Some(format!("{} mm", number(v * 1000.0))),
        (Some(v), Some("rad")) => Some(format!("{} deg", number(v.to_degrees()))),
        _ => p.target_name.clone().or_else(|| {
            let yes = p.value.as_bool().map(|b| if b { "yes" } else { "no" });
            yes.or(p.value.as_str()).map(str::to_string)
        }),
    }
}

fn number(v: f64) -> String {
    let text = format!("{v:.3}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// One mesh in mm from the faces of a body, with the corners along shared edges joined, and
/// whether it is closed.
fn join(faces: &[rvt::research::native_saved_mesh::Primitive], scale: f64) -> Result<(Mesh, bool)> {
    let mut welder = Welder::default();
    let mut triangles = Vec::new();
    for face in faces {
        let corners: Vec<u32> = face
            .vertices
            .iter()
            .map(|&p| welder.index(DVec3::from_array(p) * FOOT))
            .collect::<Result<_>>()?;
        for t in &face.triangles {
            let at = |i: u32| corners.get(i as usize).copied();
            let (Some(a), Some(b), Some(c)) = (at(t[0]), at(t[1]), at(t[2])) else {
                return Err(bad("a face names a corner it does not have"));
            };
            if a != b && b != c && c != a {
                triangles.push([a, b, c]);
            }
        }
    }
    let mut triangles = stitch_t_junctions(&welder.points, triangles, STITCH[0]);
    let mut closed = is_closed(&triangles);
    if !closed {
        let wider = stitch_t_junctions(&welder.points, triangles.clone(), STITCH[1]);
        if is_closed(&wider) {
            (triangles, closed) = (wider, true);
        }
    }
    if closed && signed_volume(&welder.points, &triangles) < 0.0 {
        for t in &mut triangles {
            t.swap(1, 2);
        }
    }
    let points = welder.points.into_iter().map(|p| p * scale).collect();
    Ok((Mesh::new(points, triangles)?, closed))
}

/// Whether every edge is walked as often one way as the other: a closed surface, also where
/// bodies touch along an edge.
fn is_closed(triangles: &[[u32; 3]]) -> bool {
    let mut edges: HashMap<(u32, u32), i64> = HashMap::new();
    for &[a, b, c] in triangles {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            *edges.entry((u.min(v), u.max(v))).or_default() += if u < v { 1 } else { -1 };
        }
    }
    !triangles.is_empty() && edges.values().all(|&n| n == 0)
}

fn signed_volume(points: &[DVec3], triangles: &[[u32; 3]]) -> f64 {
    let at = |i: u32| points[i as usize];
    triangles
        .iter()
        .map(|&[a, b, c]| at(a).dot(at(b).cross(at(c))) / 6.0)
        .sum()
}

/// Joins points within [`WELD`] of one another.
#[derive(Default)]
struct Welder {
    points: Vec<DVec3>,
    cells: HashMap<[i64; 3], Vec<u32>>,
}

impl Welder {
    fn index(&mut self, p: DVec3) -> Result<u32> {
        let cell = (p / WELD).floor().to_array().map(|c| c as i64);
        for x in -1..=1 {
            for y in -1..=1 {
                for z in -1..=1 {
                    let near = [cell[0] + x, cell[1] + y, cell[2] + z];
                    for &i in self.cells.get(&near).into_iter().flatten() {
                        if self.points[i as usize].distance_squared(p) <= WELD * WELD {
                            return Ok(i);
                        }
                    }
                }
            }
        }
        let i = u32::try_from(self.points.len()).map_err(|_| CoreError::VertexOverflow)?;
        self.points.push(p);
        self.cells.entry(cell).or_default().push(i);
        Ok(i)
    }
}

#[cfg(test)]
mod tests;
