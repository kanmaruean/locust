//! What an IFC file says about its objects besides their shapes: types, materials, properties and
//! colours.

use std::collections::{BTreeMap, HashMap};

use super::file::{Arg, Entity, File};

/// How the file ties objects to what it says about them.
#[derive(Default)]
pub(super) struct Links {
    /// The type of an object.
    pub types: HashMap<u64, u64>,
    materials: HashMap<u64, Vec<u64>>,
    properties: HashMap<u64, Vec<u64>>,
    /// The object an object is part of.
    pub wholes: HashMap<u64, u64>,
    /// The openings cut into an object.
    pub openings: HashMap<u64, Vec<u64>>,
    /// The colour of each material that has one.
    material_colors: HashMap<u64, [u8; 3]>,
}

impl Links {
    pub fn read(file: &File, colors: &HashMap<u64, [u8; 3]>) -> Self {
        let mut out = Self::default();
        for e in file.all("IFCRELDEFINESBYTYPE") {
            if let Some(kind) = e.link(5) {
                out.types.extend(e.refs(4).into_iter().map(|o| (o, kind)));
            }
        }
        for e in file.all("IFCRELASSOCIATESMATERIAL") {
            if let Some(material) = e.link(5) {
                e.refs(4)
                    .into_iter()
                    .for_each(|o| out.materials.entry(o).or_default().push(material));
            }
        }
        for e in file.all("IFCRELDEFINESBYPROPERTIES") {
            // One set, or in IFC4 also a list of sets in one.
            let sets = match e.arg(5) {
                Arg::Ref(set) => vec![*set],
                Arg::Typed(_, args) => args.first().map(Arg::refs).unwrap_or_default(),
                other => other.refs(),
            };
            for o in e.refs(4) {
                out.properties.entry(o).or_default().extend(&sets);
            }
        }
        for kind in ["IFCRELAGGREGATES", "IFCRELNESTS"] {
            for e in file.all(kind) {
                if let Some(whole) = e.link(4) {
                    out.wholes
                        .extend(e.refs(5).into_iter().map(|part| (part, whole)));
                }
            }
        }
        for e in file.all("IFCRELVOIDSELEMENT") {
            if let (Some(object), Some(opening)) = (e.link(4), e.link(5)) {
                out.openings.entry(object).or_default().push(opening);
            }
        }
        for e in file.all("IFCMATERIALDEFINITIONREPRESENTATION") {
            let styled = e
                .refs(2)
                .into_iter()
                .filter_map(|r| file.get(r).ok())
                .flat_map(|r| r.refs(3));
            if let (Some(material), Some(color)) = (
                e.link(3),
                styled.filter_map(|item| colors.get(&item)).next(),
            ) {
                out.material_colors.insert(material, *color);
            }
        }
        out
    }

    /// The names of an object's materials: its own, or else its type's.
    pub fn materials(&self, file: &File, object: u64) -> Vec<String> {
        let mut names = Vec::new();
        for id in self.plain_materials(file, object) {
            if let Some(name) = file.get(id).ok().and_then(|m| m.text(0))
                && !names.contains(&name)
            {
                names.push(name);
            }
        }
        names
    }

    /// The colour of the first of an object's materials that has one.
    pub fn material_color(&self, file: &File, object: u64) -> Option<[u8; 3]> {
        self.plain_materials(file, object)
            .iter()
            .find_map(|m| self.material_colors.get(m))
            .copied()
    }

    fn plain_materials(&self, file: &File, object: u64) -> Vec<u64> {
        let from = |o: &u64| {
            let mut out = Vec::new();
            self.materials
                .get(o)
                .into_iter()
                .flatten()
                .for_each(|m| gather_materials(file, *m, 0, &mut out));
            out
        };
        let own = from(&object);
        if own.is_empty() {
            self.types.get(&object).map(from).unwrap_or_default()
        } else {
            own
        }
    }

    /// An object's properties and quantities, by set and name: its type's, and over them its own.
    pub fn properties(&self, file: &File, object: u64) -> BTreeMap<String, String> {
        let mut out = BTreeMap::new();
        let of_type = self
            .types
            .get(&object)
            .and_then(|t| file.get(*t).ok())
            .map(|t| t.refs(5))
            .unwrap_or_default();
        let own = self.properties.get(&object).cloned().unwrap_or_default();
        // A type that stands for itself has its sets on it.
        let itself = if self.types.contains_key(&object) || !is_type(file.kind(object)) {
            Vec::new()
        } else {
            file.get(object).map(|t| t.refs(5)).unwrap_or_default()
        };
        for set in of_type.into_iter().chain(itself).chain(own) {
            let Ok(set) = file.get(set) else { continue };
            let name = set.text(2).unwrap_or_else(|| "Properties".into());
            let members = match set.kind {
                "IFCPROPERTYSET" => set.refs(4),
                "IFCELEMENTQUANTITY" => set.refs(5),
                _ => continue,
            };
            for member in members.into_iter().filter_map(|p| file.get(p).ok()) {
                let Some(property) = member.text(0) else {
                    continue;
                };
                for (part, value) in value_of(file, &member, 0) {
                    let part = if part.is_empty() {
                        String::new()
                    } else {
                        format!(".{part}")
                    };
                    // One property a line, whatever line breaks its text has.
                    let value = value.split_whitespace().collect::<Vec<_>>().join(" ");
                    out.insert(format!("{name}.{property}{part}"), value);
                }
            }
        }
        out
    }
}

/// True for the kinds that describe a product without placing one (`IfcDoorType`, `IfcDoorStyle`).
pub(super) fn is_type(kind: &str) -> bool {
    kind.ends_with("TYPE") || matches!(kind, "IFCDOORSTYLE" | "IFCWINDOWSTYLE")
}

fn gather_materials(file: &File, id: u64, depth: usize, out: &mut Vec<u64>) {
    let Ok(e) = file.get(id) else { return };
    if depth > 8 {
        return;
    }
    let parts = match e.kind {
        "IFCMATERIAL" => {
            out.push(id);
            return;
        }
        "IFCMATERIALLIST" | "IFCMATERIALLAYERSET" => e.refs(0),
        "IFCMATERIALLAYERSETUSAGE"
        | "IFCMATERIALPROFILESETUSAGE"
        | "IFCMATERIALPROFILESETUSAGETAPERING"
        | "IFCMATERIALLAYER"
        | "IFCMATERIALLAYERWITHOFFSETS" => e.link(0).into_iter().collect(),
        "IFCMATERIALPROFILESET" | "IFCMATERIALCONSTITUENTSET" => e.refs(2),
        "IFCMATERIALPROFILE" | "IFCMATERIALPROFILEWITHOFFSETS" | "IFCMATERIALCONSTITUENT" => {
            e.link(2).into_iter().collect()
        }
        _ => Vec::new(),
    };
    parts
        .into_iter()
        .for_each(|p| gather_materials(file, p, depth + 1, out));
}

fn shown(value: &Arg) -> Option<String> {
    match value {
        Arg::Typed(_, args) => args.first().and_then(shown),
        Arg::Number(x) => Some(format!("{x}")),
        Arg::Word("T") => Some("true".into()),
        Arg::Word("F") => Some("false".into()),
        Arg::Word("U") => Some("unknown".into()),
        Arg::Word(w) => Some((*w).into()),
        Arg::Text(_) => value.as_text(),
        Arg::List(items) => {
            let all: Vec<String> = items.iter().filter_map(shown).collect();
            (!all.is_empty()).then(|| all.join(", "))
        }
        Arg::Ref(_) | Arg::None => None,
    }
}

/// A property's value as text; a complex property gives the name of each of its parts too.
fn value_of(file: &File, e: &Entity, depth: usize) -> Vec<(String, String)> {
    let one = |value: Option<String>| value.map(|v| (String::new(), v)).into_iter().collect();
    match e.kind {
        "IFCPROPERTYSINGLEVALUE" | "IFCPROPERTYENUMERATEDVALUE" | "IFCPROPERTYLISTVALUE" => {
            one(shown(e.arg(2)))
        }
        "IFCPROPERTYBOUNDEDVALUE" => {
            let (high, low) = (shown(e.arg(2)), shown(e.arg(3)));
            one(match (low, high) {
                (Some(low), Some(high)) => Some(format!("{low} to {high}")),
                (Some(low), None) => Some(format!("at least {low}")),
                (None, Some(high)) => Some(format!("at most {high}")),
                (None, None) => None,
            })
        }
        "IFCCOMPLEXPROPERTY" if depth < 4 => {
            let mut out = Vec::new();
            for part in e.refs(3).into_iter().filter_map(|p| file.get(p).ok()) {
                let name = part.text(0).unwrap_or_default();
                for (inner, value) in value_of(file, &part, depth + 1) {
                    out.push((
                        if inner.is_empty() {
                            name.clone()
                        } else {
                            format!("{name}.{inner}")
                        },
                        value,
                    ));
                }
            }
            out
        }
        kind if kind.starts_with("IFCQUANTITY") => one(shown(e.arg(3))),
        _ => Vec::new(),
    }
}

/// A colour from parts between 0 and 1.
pub(super) fn rgb(parts: &[f64]) -> Option<[u8; 3]> {
    let [r, g, b] = parts else { return None };
    Some([r, g, b].map(|c| (c.clamp(0.0, 1.0) * 255.0).round() as u8))
}

/// The colour of each shape that has one of its own (`IfcStyledItem`). Styles of materials hang on
/// no shape; they go by the styled item's own number.
pub(super) fn colors(file: &File) -> HashMap<u64, [u8; 3]> {
    fn color(file: &File, id: u64, depth: usize) -> Option<[u8; 3]> {
        let e = file.get(id).ok()?;
        let parts = match e.kind {
            "IFCCOLOURRGB" => return rgb(&[e.number(1)?, e.number(2)?, e.number(3)?]),
            "IFCPRESENTATIONSTYLEASSIGNMENT" => e.refs(0),
            "IFCSURFACESTYLE" => e.refs(2),
            "IFCSURFACESTYLERENDERING" | "IFCSURFACESTYLESHADING" => {
                e.link(0).into_iter().collect()
            }
            _ => return None,
        };
        parts
            .into_iter()
            .filter(|_| depth < 8)
            .find_map(|p| color(file, p, depth + 1))
    }
    let mut out = HashMap::new();
    for e in file.all("IFCSTYLEDITEM") {
        if let Some(c) = e.refs(1).into_iter().find_map(|s| color(file, s, 0)) {
            out.insert(e.link(0).unwrap_or(e.id), c);
        }
    }
    out
}
