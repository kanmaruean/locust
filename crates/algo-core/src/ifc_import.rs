//! Reading IFC files (ISO 16739: IFC2x3, IFC4 and IFC4x3, as STEP text), the format BIM programs
//! and makers of building products share, into meshes with the name, type, materials and
//! properties of each object.
//!
//! Every object with a body becomes one mesh, in millimetres, standing where its placements put
//! it, with its openings cut out. Solids with curved faces given exactly (`IfcAdvancedBrep`) come
//! as exact B-Reps as well. What can't be read is left out and noted.

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::rc::Rc;
use std::sync::LazyLock;

use glam::{DMat3, DMat4, DVec3, Vec4Swizzles};

use crate::brep::Brep;
use crate::error::{CoreError, Result};
use crate::geometry::Mesh;
use crate::import::MAX_IMPORT_TRIANGLES;
use crate::plane::{Plane, RigidMove};

mod about;
mod booleans;
mod curved;
mod curves;
mod cut;
mod exact;
mod faces;
mod file;
mod profiles;
mod solids;
#[cfg(test)]
mod tests;
mod tidy;

use about::{Links, is_type};
use file::{Entity, File};

/// What came of reading a part of the file; the text says in plain words what was in the way.
type Res<T> = std::result::Result<T, String>;

/// Most shapes nested in each other (copies of copies, profiles of profiles).
const MAX_DEPTH: usize = 64;
/// Most steps from an object's placement to the world's.
const MAX_PLACEMENTS: usize = 1000;
/// Objects that stand for room rather than for things; they come in only when asked for by kind.
const NOT_THINGS: [&str; 7] = [
    "IFCOPENINGELEMENT",
    "IFCOPENINGSTANDARDCASE",
    "IFCSPACE",
    "IFCSPATIALZONE",
    "IFCEXTERNALSPATIALELEMENT",
    "IFCVIRTUALELEMENT",
    "IFCVOIDINGFEATURE",
];
/// Names a body's representation goes by, best first.
const BODIES: [&str; 5] = [
    "Body",
    "Facetation",
    "Tessellation",
    "Body-FallBack",
    "Surface",
];
/// Representations that are never an object's body.
const NOT_BODIES: [&str; 11] = [
    "Axis",
    "Box",
    "FootPrint",
    "Annotation",
    "Profile",
    "Reference",
    "Clearance",
    "CoG",
    "Lighting",
    "SurveyPoints",
    "Plan",
];

/// How to read an IFC file.
#[derive(Debug, Clone)]
pub struct IfcOptions {
    /// Multiplies every coordinate after the file's unit has been converted to millimetres.
    pub scale: f64,
    /// How far, in millimetres before `scale`, flat pieces may be from the curves they stand for.
    pub tolerance: f64,
    /// Kinds of object to read, such as `IfcDoor` (`Ifc` and capitals may be left out); all of
    /// them when empty.
    pub only: Vec<String>,
    /// Also bring solids with curved faces as exact solids, which takes much longer.
    pub exact: bool,
}

impl Default for IfcOptions {
    fn default() -> Self {
        Self {
            scale: 1.0,
            tolerance: 0.1,
            only: Vec::new(),
            exact: false,
        }
    }
}

/// An object of an IFC file, in millimetres times the scale asked for.
#[derive(Debug, Clone)]
pub struct IfcObject {
    /// The file's lasting id for the object (`GlobalId`).
    pub id: String,
    pub name: String,
    /// What the object is, such as `IfcDoor`.
    pub kind: String,
    /// Name of the object's type, such as the maker's product; may be empty.
    pub type_name: String,
    pub materials: Vec<String>,
    /// The object's shape where it stands, coloured when the file has colours.
    pub mesh: Mesh,
    /// Its shapes that the file gives as exact solids.
    pub solids: Vec<Brep>,
    /// The object's own axes where it stands.
    pub place: Plane,
    /// Width, depth and height along the object's own axes.
    pub size: DVec3,
    /// Values by `Set.Property`.
    pub properties: BTreeMap<String, String>,
}

/// What an IFC file held.
#[derive(Debug, Clone, Default)]
pub struct IfcImport {
    /// The file's version of IFC, such as `IFC2X3`.
    pub schema: String,
    /// The file's length unit, as a word.
    pub unit_name: String,
    pub mm_per_unit: f64,
    pub objects: Vec<IfcObject>,
    /// What was left out or changed, one line each.
    pub notes: Vec<String>,
}

/// One shape of an object: a mesh in one colour, and as exact solids where the file has it
/// so.
#[derive(Debug, Clone)]
struct Piece {
    mesh: Mesh,
    color: Option<[u8; 3]>,
    solids: Vec<Brep>,
}

struct Reader<'a> {
    file: File<'a>,
    /// Millimetres in the file's unit of length, and radians in its unit of angle.
    mm: f64,
    radians: f64,
    tolerance: f64,
    exact: bool,
    colors: HashMap<u64, [u8; 3]>,
    /// The colour map (`IfcIndexedColourMap`) of each face set that has one.
    face_colors: HashMap<u64, u64>,
    /// Shapes that objects share, read once.
    shared: RefCell<HashMap<u64, Rc<Res<Vec<Piece>>>>>,
    /// Parts left out so far, by what they are, and how many.
    left_out: RefCell<BTreeMap<String, usize>>,
    remarks: RefCell<BTreeSet<String>>,
    depth: Cell<usize>,
}

/// True for the text of an IFC file, which starts like any STEP file.
pub fn is_ifc(text: &str) -> bool {
    let head = &text.as_bytes()[..text.len().min(16 * 1024)];
    let head = String::from_utf8_lossy(head).to_uppercase();
    let schema = head
        .split_once("FILE_SCHEMA")
        .map(|(_, rest)| rest.trim_start_matches(['(', ' ', '\r', '\n', '\t', '\'']));
    head.trim_start_matches('\u{feff}')
        .trim_start()
        .starts_with("ISO-10303-21")
        && schema.is_some_and(|s| s.starts_with("IFC"))
}

fn bad_file(why: &str) -> CoreError {
    CoreError::InvalidParameter(format!("cannot import the IFC file: {why}"))
}

/// Read an IFC file's text.
pub fn read_ifc(text: &str, options: &IfcOptions) -> Result<IfcImport> {
    for (value, what) in [(options.scale, "scale"), (options.tolerance, "tolerance")] {
        if !value.is_finite() || value <= 0.0 {
            return Err(CoreError::InvalidParameter(format!(
                "import {what} must be a finite number > 0, got {value}"
            )));
        }
    }
    let body = text.trim_start_matches('\u{feff}').trim_start();
    if body.starts_with("PK\u{3}\u{4}") {
        return Err(bad_file(
            "it is a ZIP archive (.ifczip): unpack it and give the .ifc file inside",
        ));
    }
    if body.starts_with('<') {
        return Err(bad_file(
            "it is XML (.ifcXML): only .ifc files, which are plain STEP text, are read",
        ));
    }
    if !body.starts_with("ISO-10303-21") {
        return Err(bad_file(
            "it does not start with ISO-10303-21; (is it an IFC file?)",
        ));
    }
    if !is_ifc(body) {
        return Err(bad_file(
            "it is a STEP file but not an IFC one: use `import_step`",
        ));
    }
    let file = File::read(body).map_err(|e| bad_file(&e))?;
    let mut reader = Reader {
        colors: about::colors(&file),
        face_colors: file
            .all("IFCINDEXEDCOLOURMAP")
            .filter_map(|e| Some((e.link(0)?, e.id)))
            .collect(),
        file,
        mm: 1.0,
        radians: 1.0,
        tolerance: options.tolerance,
        exact: options.exact,
        shared: RefCell::default(),
        left_out: RefCell::default(),
        remarks: RefCell::default(),
        depth: Cell::new(0),
    };
    let unit_name = reader.read_units();
    let objects = reader.objects(options)?;
    if objects.is_empty() {
        let notes = reader.notes();
        let why = if notes.is_empty() {
            String::new()
        } else {
            format!(": {}", notes.join("; "))
        };
        return Err(bad_file(&format!(
            "it has no objects with a shape to import{why}"
        )));
    }
    let notes = reader.notes();
    Ok(IfcImport {
        schema: reader.file.schema.clone(),
        unit_name,
        mm_per_unit: reader.mm,
        objects,
        notes,
    })
}

/// `IFCDOORTYPE` as people write it. The file has capitals only, so words inside a name are found
/// from a list of those IFC's names are made of.
fn proper_name(kind: &str) -> String {
    static WORDS: LazyLock<Vec<(String, &str)>> = LazyLock::new(|| {
        include_str!("ifc_import/words.txt")
            .split_whitespace()
            .map(|w| (w.to_uppercase(), w))
            .collect()
    });
    let Some(rest) = kind.strip_prefix("IFC") else {
        return kind.to_string();
    };
    // The longest word that lets the rest be made of words too.
    fn split(rest: &str, words: &[(String, &str)]) -> Option<String> {
        if rest.is_empty() {
            return Some(String::new());
        }
        let mut fits: Vec<_> = words
            .iter()
            .filter(|(w, _)| rest.starts_with(w.as_str()))
            .collect();
        fits.sort_by_key(|(w, _)| std::cmp::Reverse(w.len()));
        fits.into_iter()
            .find_map(|(w, word)| Some(format!("{word}{}", split(&rest[w.len()..], words)?)))
    }
    let name = split(rest, &WORDS).unwrap_or_else(|| {
        let lower = rest.to_lowercase();
        lower
            .chars()
            .take(1)
            .flat_map(char::to_uppercase)
            .chain(lower.chars().skip(1))
            .collect()
    });
    format!("Ifc{name}")
}

/// The mesh moved and turned by `m`, with its faces still looking out when `m` is a mirror.
fn placed(mesh: &Mesh, m: &DMat4) -> Res<Mesh> {
    if *m == DMat4::IDENTITY {
        return Ok(mesh.clone());
    }
    let mirror = m.determinant() < 0.0;
    let faces = mesh
        .faces()
        .iter()
        .map(|&[a, b, c]| if mirror { [a, c, b] } else { [a, b, c] })
        .collect();
    let points = mesh
        .vertices()
        .iter()
        .map(|&p| m.transform_point3(p))
        .collect();
    let out = Mesh::new(points, faces).map_err(|e| e.to_string())?;
    match mesh.face_colors() {
        Some(colors) => out
            .with_face_colors(colors.to_vec())
            .map_err(|e| e.to_string()),
        None => Ok(out),
    }
}

/// The solid moved by `m`; `None` for a stretch that is not the same all ways.
fn placed_solid(solid: &Brep, m: &DMat4) -> Option<Brep> {
    if *m == DMat4::IDENTITY {
        return Some(solid.clone());
    }
    let turn = DMat3::from_mat4(*m);
    let scale = turn.x_axis.length();
    let even = [turn.y_axis, turn.z_axis]
        .iter()
        .all(|a| (a.length() - scale).abs() < 1e-9 * scale);
    let sized = if (scale - 1.0).abs() < 1e-12 {
        solid.clone()
    } else {
        solid.scale_about(DVec3::ZERO, DVec3::splat(scale)).ok()?
    };
    let by = RigidMove {
        linear: turn * (1.0 / scale),
        from: DVec3::ZERO,
        to: m.w_axis.xyz(),
    };
    even.then(|| sized.moved(&by).ok()).flatten()
}

/// Takes one off the depth when a nested shape has been read.
struct Deeper<'r>(&'r Cell<usize>);

impl Drop for Deeper<'_> {
    fn drop(&mut self) {
        self.0.set(self.0.get() - 1);
    }
}

impl Reader<'_> {
    fn deeper(&self) -> Res<Deeper<'_>> {
        self.depth.set(self.depth.get() + 1);
        let guard = Deeper(&self.depth);
        if self.depth.get() > MAX_DEPTH {
            Err("shapes are nested too deep, or in a circle".into())
        } else {
            Ok(guard)
        }
    }

    fn leave_out(&self, what: &str, count: usize) {
        *self
            .left_out
            .borrow_mut()
            .entry(what.to_string())
            .or_default() += count;
    }

    fn note_once(&self, remark: String) {
        self.remarks.borrow_mut().insert(remark);
    }

    /// Why an entity of this kind stops a shape from being read.
    fn unread(&self, kind: &str) -> String {
        if kind.is_empty() {
            "a part is missing from the file".into()
        } else {
            format!("{} is not read", proper_name(kind))
        }
    }

    fn notes(&self) -> Vec<String> {
        let left_out = self.left_out.borrow();
        let counted = left_out
            .iter()
            .map(|(what, count)| format!("{count} x {what}"));
        counted
            .chain(self.remarks.borrow().iter().cloned())
            .collect()
    }

    /// Set the sizes of the file's units; the name of its unit of length.
    fn read_units(&mut self) -> String {
        let assigned = self
            .file
            .all("IFCPROJECT")
            .chain(self.file.all("IFCPROJECTLIBRARY"))
            .find_map(|p| p.link(8));
        let assigned = assigned
            .and_then(|id| self.file.get(id).ok())
            .or_else(|| self.file.all("IFCUNITASSIGNMENT").next());
        let units: Vec<u64> = assigned.map(|a| a.refs(0)).unwrap_or_default();
        let find = |kind: &str| {
            let of_kind = |id: &&u64| {
                self.file
                    .get(**id)
                    .is_ok_and(|u| u.arg(1).as_word() == Some(kind))
            };
            units.iter().find(of_kind).and_then(|id| self.unit(*id, 0))
        };
        let (length, angle) = (find("LENGTHUNIT"), find("PLANEANGLEUNIT"));
        if length.is_none() {
            self.note_once("the file names no length unit; metres assumed".into());
        }
        let (metres, name) = length.unwrap_or((1.0, "metre".into()));
        self.radians = angle.map_or(1.0, |a| a.0);
        self.mm = metres * 1000.0;
        // Whole and simple numbers stay so: a millimetre is 1, not 0.001 x 1000.
        let rounded = (self.mm * 1e9).round() / 1e9;
        if (rounded - self.mm).abs() < 1e-12 * self.mm {
            self.mm = rounded;
        }
        name
    }

    /// Size of a unit in metres or radians, and its name.
    fn unit(&self, id: u64, depth: usize) -> Option<(f64, String)> {
        let e = self.file.get(id).ok()?;
        match e.kind {
            "IFCSIUNIT" => {
                const PREFIXES: [(&str, f64); 16] = [
                    ("EXA", 1e18),
                    ("PETA", 1e15),
                    ("TERA", 1e12),
                    ("GIGA", 1e9),
                    ("MEGA", 1e6),
                    ("KILO", 1e3),
                    ("HECTO", 1e2),
                    ("DECA", 1e1),
                    ("DECI", 1e-1),
                    ("CENTI", 1e-2),
                    ("MILLI", 1e-3),
                    ("MICRO", 1e-6),
                    ("NANO", 1e-9),
                    ("PICO", 1e-12),
                    ("FEMTO", 1e-15),
                    ("ATTO", 1e-18),
                ];
                let prefix = e.arg(2).as_word();
                let size = prefix.map_or(Some(1.0), |p| {
                    PREFIXES.iter().find(|x| x.0 == p).map(|x| x.1)
                })?;
                Some((
                    size,
                    format!("{}{}", prefix.unwrap_or(""), e.arg(3).as_word()?).to_lowercase(),
                ))
            }
            "IFCCONVERSIONBASEDUNIT" | "IFCCONVERSIONBASEDUNITWITHOFFSET" if depth < 8 => {
                let measure = self.file.get(e.link(3)?).ok()?;
                let size = measure.number(0)? * self.unit(measure.link(1)?, depth + 1)?.0;
                let name = e.text(2).unwrap_or_else(|| "unit".into()).to_lowercase();
                (size.is_finite() && size > 0.0).then_some((size, name))
            }
            _ => None,
        }
    }

    /// The objects asked for that have a shape.
    fn objects(&self, options: &IfcOptions) -> Result<Vec<IfcObject>> {
        let plain = |name: &str| {
            let name = name.trim().to_uppercase();
            if name.starts_with("IFC") {
                name
            } else {
                format!("IFC{name}")
            }
        };
        let only: BTreeSet<String> = options
            .only
            .iter()
            .filter(|n| !n.trim().is_empty())
            .map(|n| plain(n))
            .collect();
        let wanted = |kind: &str| {
            if only.is_empty() {
                !NOT_THINGS.contains(&kind)
            } else {
                only.contains(kind)
            }
        };
        let links = Links::read(&self.file, &self.colors);

        // Anything with a place and a shape, whatever its kind: new kinds come with each version.
        let mut found: Vec<(u64, Vec<u64>)> = Vec::new();
        let (mut shapeless, mut unasked) = (0usize, BTreeMap::<&str, usize>::new());
        for (kind, ids) in self.file.kinds() {
            if is_type(kind) || kind.starts_with("IFCREL") || kind.starts_with("IFCPROPERTY") {
                continue;
            }
            for &id in ids {
                let Ok(e) = self.file.get(id) else { continue };
                let Some(shape) = e.link(6).filter(|s| {
                    matches!(
                        self.file.kind(*s),
                        "IFCPRODUCTDEFINITIONSHAPE" | "IFCPRODUCTREPRESENTATION"
                    )
                }) else {
                    continue;
                };
                if !wanted(kind) {
                    *unasked.entry(kind).or_default() += 1;
                    continue;
                }
                match self.file.get(shape).map(|s| self.body(&s.refs(2))) {
                    Ok(Some(items)) => found.push((id, items)),
                    _ => shapeless += 1,
                }
            }
        }
        // Product libraries hold types that nobody has placed.
        let mut types: Vec<(u64, Vec<u64>)> = Vec::new();
        for (kind, ids) in self.file.kinds().filter(|(kind, _)| is_type(kind)) {
            for &id in ids {
                let Ok(e) = self.file.get(id) else { continue };
                let maps: Vec<Entity> = e
                    .refs(6)
                    .into_iter()
                    .filter_map(|m| self.file.get(m).ok())
                    .filter(|m| m.kind == "IFCREPRESENTATIONMAP")
                    .collect();
                let shapes: Vec<u64> = maps.iter().filter_map(|m| m.link(1)).collect();
                if wanted(kind) || wanted(kind.trim_end_matches("TYPE").trim_end_matches("STYLE")) {
                    types.extend(self.body(&shapes).map(|items| (id, items)));
                }
            }
        }
        let placed: BTreeSet<u64> = links.types.values().copied().collect();
        types.retain(|(id, _)| !placed.contains(id));
        if found.is_empty() && !types.is_empty() {
            self.note_once("the file places no objects: these are the products in its library, each at the origin".into());
            found = types;
        } else if !types.is_empty() {
            self.note_once(format!(
                "{} product types with a shape are not placed anywhere and were left out",
                types.len()
            ));
        }
        if shapeless > 0 {
            self.note_once(format!(
                "{shapeless} objects have only lines or no shape and were left out"
            ));
        }
        if only.is_empty() && !unasked.is_empty() {
            let kinds: Vec<String> = unasked
                .iter()
                .map(|(k, n)| format!("{n} {}", proper_name(k)))
                .collect();
            self.note_once(format!(
                "left out as room, not things: {} (name the kind in `only` to get them)",
                kinds.join(", ")
            ));
        }
        found.sort_by_key(|(id, _)| *id);

        let mut out = Vec::with_capacity(found.len());
        let mut triangles = 0usize;
        let mut failed: BTreeMap<String, Vec<String>> = BTreeMap::new();
        for (id, items) in found {
            let Ok(e) = self.file.get(id) else { continue };
            let read = catch_unwind(AssertUnwindSafe(|| {
                self.object(&e, &items, &links, options)
            }));
            self.depth.set(0);
            match read.unwrap_or_else(|_| Err("its shape could not be worked out".into())) {
                Ok(object) => {
                    triangles += object.mesh.faces().len();
                    if triangles > MAX_IMPORT_TRIANGLES {
                        return Err(bad_file(&format!(
                            "it has more than {MAX_IMPORT_TRIANGLES} triangles; name the kinds to read in `only`"
                        )));
                    }
                    out.push(object);
                }
                Err(why) => {
                    let name = e.text(2).map_or(String::new(), |n| format!(" '{n}'"));
                    failed
                        .entry(why)
                        .or_default()
                        .push(format!("{}{name}", proper_name(e.kind)));
                }
            }
        }
        for (why, names) in failed {
            let some = names.iter().take(3).cloned().collect::<Vec<_>>().join(", ");
            let more = if names.len() > 3 {
                format!(" and {} more", names.len() - 3)
            } else {
                String::new()
            };
            self.note_once(format!("left out: {some}{more} ({why})"));
        }
        Ok(out)
    }

    /// The items of the representation that is an object's body, or `None` if it has none.
    fn body(&self, representations: &[u64]) -> Option<Vec<u64>> {
        let all: Vec<Entity> = representations
            .iter()
            .filter_map(|&r| self.file.get(r).ok())
            .filter(|r| !r.refs(3).is_empty())
            .collect();
        let name = |r: &Entity| r.text(1).unwrap_or_default();
        let named = BODIES.iter().find_map(|body| {
            let mut same = all.iter().filter(|r| name(r).eq_ignore_ascii_case(body));
            // Of several bodies for different scales the first is the model's own.
            same.next()
        });
        let other = || {
            all.iter().find(|r| {
                let flat = r.text(2).is_some_and(|t| {
                    matches!(
                        t.as_str(),
                        "Curve2D"
                            | "Curve3D"
                            | "Curve"
                            | "GeometricCurveSet"
                            | "Annotation2D"
                            | "Point"
                            | "PointCloud"
                            | "BoundingBox"
                    )
                });
                !flat && !NOT_BODIES.iter().any(|n| name(r).eq_ignore_ascii_case(n))
            })
        };
        let items = named.or_else(other)?.refs(3);
        items.iter().any(|&i| !self.is_line(i, 0)).then_some(items)
    }

    /// True for items that are points or lines, which make no body.
    fn is_line(&self, id: u64, depth: usize) -> bool {
        let kind = self.file.kind(id);
        if kind == "IFCMAPPEDITEM" && depth < MAX_DEPTH {
            let shown = || {
                let map = self.file.get(self.file.get(id).ok()?.link(0)?).ok()?;
                Some(self.file.get(map.link(1)?).ok()?.refs(3))
            };
            return shown().is_none_or(|items| items.iter().all(|&i| self.is_line(i, depth + 1)));
        }
        let curve =
            kind.ends_with("CURVE") || kind.contains("CURVEWITHKNOTS") || kind.ends_with("SEGMENT");
        curve
            || matches!(
                kind,
                "" | "IFCGEOMETRICCURVESET"
                    | "IFCPOLYLINE"
                    | "IFCLINE"
                    | "IFCCIRCLE"
                    | "IFCELLIPSE"
                    | "IFCCARTESIANPOINT"
                    | "IFCBOUNDINGBOX"
                    | "IFCTEXTLITERAL"
                    | "IFCTEXTLITERALWITHEXTENT"
                    | "IFCANNOTATIONFILLAREA"
            )
            || kind == "IFCGEOMETRICSET"
                && self.file.get(id).is_ok_and(|e| {
                    depth < MAX_DEPTH && e.refs(0).iter().all(|&i| self.is_line(i, depth + 1))
                })
    }

    fn object(
        &self,
        e: &Entity,
        items: &[u64],
        links: &Links,
        options: &IfcOptions,
    ) -> Res<IfcObject> {
        // A type's sixth argument lists its property sets; it has no place of its own.
        let place = if is_type(e.kind) {
            DMat4::IDENTITY
        } else {
            self.placement(e.link(5))?
        };
        let mut pieces = Vec::new();
        let mut trouble: Option<String> = None;
        for &item in items {
            if self.is_line(item, 0) {
                continue;
            }
            match self.item(item) {
                Ok(more) => pieces.extend(more),
                Err(why) => trouble = Some(why),
            }
        }
        match trouble {
            Some(why) if pieces.is_empty() => return Err(why),
            Some(why) => self.leave_out(&format!("a part of an object with more parts ({why})"), 1),
            None if pieces.is_empty() => return Err("it has no shape".into()),
            None => {}
        }

        // Openings in the whole are openings in its parts too.
        let mut openings = Vec::new();
        let mut owner = Some(e.id);
        for _ in 0..MAX_DEPTH {
            let Some(id) = owner else { break };
            for &opening in links.openings.get(&id).into_iter().flatten() {
                match self.opening(opening, &place) {
                    Ok(meshes) => openings.extend(meshes),
                    Err(_) => {
                        self.leave_out("openings whose shape could not be read (not cut out)", 1)
                    }
                }
            }
            owner = links.wholes.get(&id).copied();
        }
        if !openings.is_empty() {
            pieces = self.cut_openings(pieces, &openings)?;
        }

        // Shapes without a colour of their own take that of the material.
        let of_material = links.material_color(&self.file, e.id);
        let mut meshes = Vec::with_capacity(pieces.len());
        for piece in &pieces {
            let mesh = piece.mesh.clone();
            meshes.push(match piece.color.or(of_material) {
                Some(color) if mesh.face_colors().is_none() => {
                    let colors = vec![color; mesh.faces().len()];
                    mesh.with_face_colors(colors).map_err(|e| e.to_string())?
                }
                _ => mesh,
            });
        }
        let local = Mesh::merge(&meshes.iter().collect::<Vec<_>>()).map_err(|e| e.to_string())?;
        let mut used = local
            .faces()
            .iter()
            .flatten()
            .map(|&i| local.vertices()[i as usize]);
        let first = used.next().ok_or("it has no shape")?;
        let (min, max) = used.fold((first, first), |(a, b), p| (a.min(p), b.max(p)));
        let to_world = DMat4::from_scale(DVec3::splat(options.scale)) * place;
        let mut solids = Vec::new();
        for piece in &pieces {
            for solid in &piece.solids {
                match placed_solid(solid, &to_world) {
                    Some(solid) => solids.push(solid),
                    None => self.leave_out(
                        "exact solids stretched by the file, which came in as meshes only",
                        1,
                    ),
                }
            }
        }
        let kind = links.types.get(&e.id).and_then(|t| self.file.get(*t).ok());
        let type_name = kind
            .and_then(|t| t.text(2))
            .or_else(|| if is_type(e.kind) { None } else { e.text(4) })
            .unwrap_or_default();
        Ok(IfcObject {
            id: e.text(0).unwrap_or_default(),
            name: e.text(2).unwrap_or_else(|| type_name.clone()),
            kind: proper_name(e.kind),
            type_name,
            materials: links.materials(&self.file, e.id),
            mesh: placed(&local, &to_world)?,
            solids,
            place: Plane::new(
                to_world.w_axis.xyz(),
                to_world.z_axis.xyz(),
                Some(to_world.x_axis.xyz()),
            )
            .map_err(|e| e.to_string())?,
            size: (max - min) * options.scale,
            properties: links.properties(&self.file, e.id),
        })
    }

    /// An opening's shapes as seen from an object placed at `place`.
    fn opening(&self, id: u64, place: &DMat4) -> Res<Vec<Mesh>> {
        let e = self.file.get(id)?;
        let shape = self.file.get(e.need(6)?)?;
        let items = self.body(&shape.refs(2)).ok_or("an opening has no body")?;
        let to_object = place.inverse() * self.placement(e.link(5))?;
        let mut out = Vec::new();
        for item in items {
            for piece in self.item(item)? {
                out.push(placed(&piece.mesh, &to_object)?);
            }
        }
        Ok(out)
    }

    /// From an object's own coordinates to the world's.
    fn placement(&self, id: Option<u64>) -> Res<DMat4> {
        let mut out = DMat4::IDENTITY;
        let mut next = id;
        for _ in 0..MAX_PLACEMENTS {
            let Some(id) = next else { return Ok(out) };
            let e = self.file.get(id)?;
            // IFC4x3 gives every kind of placement the one it is relative to first.
            next = e.link(0);
            match e.kind {
                "IFCLOCALPLACEMENT" => out = self.axes(e.need(1)?)? * out,
                "IFCLINEARPLACEMENT" if e.link(2).is_some() => out = self.axes(e.need(2)?)? * out,
                other => {
                    self.leave_out(
                        &format!(
                            "{} not followed, so objects placed by it may stand in the wrong place",
                            proper_name(other)
                        ),
                        1,
                    );
                    if other == "IFCGRIDPLACEMENT" {
                        next = e
                            .link(0)
                            .filter(|p| self.file.kind(*p).ends_with("PLACEMENT"));
                    }
                }
            }
        }
        Err("its placements run in a circle".into())
    }

    /// The shapes of a representation item, each in its colour.
    fn item(&self, id: u64) -> Res<Vec<Piece>> {
        let _deeper = self.deeper()?;
        let e = self.file.get(id)?;
        let one = |mesh: Mesh| {
            vec![Piece {
                mesh,
                color: None,
                solids: Vec::new(),
            }]
        };
        let mut pieces = match e.kind {
            "IFCEXTRUDEDAREASOLID" | "IFCEXTRUDEDAREASOLIDTAPERED" => one(self.extrusion(&e)?),
            "IFCREVOLVEDAREASOLID" => one(self.revolution(&e)?),
            "IFCSWEPTDISKSOLID" | "IFCSWEPTDISKSOLIDPOLYGONAL" => one(self.pipe(&e)?),
            "IFCSURFACECURVESWEPTAREASOLID" | "IFCFIXEDREFERENCESWEPTAREASOLID" => {
                one(self.curve_sweep(&e)?)
            }
            "IFCBLOCK"
            | "IFCRECTANGULARPYRAMID"
            | "IFCRIGHTCIRCULARCONE"
            | "IFCRIGHTCIRCULARCYLINDER"
            | "IFCSPHERE" => one(self.primitive(&e)?),
            "IFCFACETEDBREP"
            | "IFCFACETEDBREPWITHVOIDS"
            | "IFCADVANCEDBREP"
            | "IFCADVANCEDBREPWITHVOIDS" => self.brep(&e)?,
            "IFCTRIANGULATEDFACESET"
            | "IFCTRIANGULATEDIRREGULARNETWORK"
            | "IFCPOLYGONALFACESET" => one(self.face_set(&e)?),
            "IFCCLOSEDSHELL" | "IFCOPENSHELL" | "IFCCONNECTEDFACESET" => self.shell(id)?,
            "IFCSHELLBASEDSURFACEMODEL" | "IFCFACEBASEDSURFACEMODEL" => {
                let mut out = Vec::new();
                for shell in e.refs(0) {
                    out.extend(self.shell(shell)?);
                }
                out
            }
            "IFCBOOLEANRESULT" | "IFCBOOLEANCLIPPINGRESULT" => self.boolean_result(&e)?,
            "IFCCSGSOLID" => self.item(e.need(0)?)?,
            "IFCGEOMETRICSET" => {
                let mut out = Vec::new();
                for item in e.refs(0).into_iter().filter(|&i| !self.is_line(i, 0)) {
                    out.extend(self.item(item)?);
                }
                out
            }
            "IFCMAPPEDITEM" => self.copy(&e)?,
            other => return Err(self.unread(other)),
        };
        if let Some(&color) = self.colors.get(&id) {
            pieces
                .iter_mut()
                .for_each(|p| p.color = p.color.or(Some(color)));
        }
        Ok(pieces)
    }

    /// `IfcMappedItem`: a shape kept once in the file and placed, turned and scaled where needed.
    fn copy(&self, e: &Entity) -> Res<Vec<Piece>> {
        let source = e.need(0)?;
        let shared = self.shared.borrow().get(&source).cloned();
        let shared = match shared {
            Some(done) => done,
            None => {
                let read = || -> Res<Vec<Piece>> {
                    let map = self.file.get(source)?;
                    let origin = self.axes_or_none(&map, 0)?;
                    let mut out = Vec::new();
                    for item in self
                        .file
                        .get(map.need(1)?)?
                        .refs(3)
                        .into_iter()
                        .filter(|&i| !self.is_line(i, 0))
                    {
                        for piece in self.item(item)? {
                            out.push(self.moved(&piece, &origin)?);
                        }
                    }
                    Ok(out)
                };
                let done = Rc::new(read());
                self.shared.borrow_mut().insert(source, Rc::clone(&done));
                done
            }
        };
        let target = self.transformation(e.need(1)?)?;
        shared
            .as_ref()
            .as_ref()
            .map_err(Clone::clone)?
            .iter()
            .map(|p| self.moved(p, &target))
            .collect()
    }

    fn moved(&self, piece: &Piece, by: &DMat4) -> Res<Piece> {
        let solids: Vec<Brep> = piece
            .solids
            .iter()
            .filter_map(|s| placed_solid(s, by))
            .collect();
        if solids.len() < piece.solids.len() {
            self.leave_out(
                "exact solids stretched by the file, which came in as meshes only",
                1,
            );
        }
        Ok(Piece {
            mesh: placed(&piece.mesh, by)?,
            color: piece.color,
            solids,
        })
    }
}
