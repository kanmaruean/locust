//! Writing a [`Building`] as an IFC4 file (ISO 16739-1:2018, STEP text), the format BIM programs
//! share.
//!
//! Every member becomes an `IfcColumn`, `IfcBeam` or `IfcMember` (a brace) with its type, a named
//! section and material, and an extruded solid of the section's own shape, so programs can list
//! and schedule members instead of showing loose surfaces. Walls and slabs are `IfcWall` and
//! `IfcSlab` with a material layer, and their openings `IfcOpeningElement`s that the reading
//! program cuts out of them (`walls_slabs.rs`). What stands in an opening is an `IfcDoor` or
//! `IfcWindow` that fills it (`fillings.rs`). The member's object axes are local z
//! along the member, local x across the section's width and local y up its depth, as IFC expects of
//! profiles swept along a member.
//!
//! The file is in millimetres with z up. It holds no date and the ids come from what the members
//! are (project and building name, and each member's `key`), so the same building always gives the
//! same bytes, and an edited one keeps the ids of the members that are still there.

mod fillings;
mod walls_slabs;

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::io::Write;

use glam::DVec3;

use crate::building::{Building, Material, MaterialKind, MemberKind, Storey};
use crate::error::{CoreError, Result};
use crate::section::SectionShape;

/// Longest text an IFC label or identifier holds.
const MAX_LABEL: usize = 255;

/// Mid-depth centre: where Locust's centre lines run through a section.
const CARDINAL_CENTRE: u8 = 5;

/// How far glass is seen through, from 0 to 1.
const GLASS_TRANSPARENCY: f64 = 0.6;

/// Write `building` as an IFC4 file. `project` names the project when the building does not.
pub fn write_ifc<W: Write>(building: &Building, project: &str, writer: &mut W) -> Result<()> {
    building.check()?;
    let b = building.clone().in_metres();
    let project = [b.project.as_str(), project, "Locust model"].into_iter().find(|n| !n.trim().is_empty()).unwrap_or_default();
    let name = if b.name.trim().is_empty() { "Building" } else { b.name.as_str() };
    let levels = b.levels();
    let labels = [project, name].into_iter().chain(levels.iter().map(|l| l.name.as_str()));
    let members = b.members.iter().map(|m| (&m.name, &m.material));
    let parts = members.chain(b.walls.iter().map(|w| (&w.name, &w.material))).chain(b.slabs.iter().map(|s| (&s.name, &s.material)));
    let parts = parts.flat_map(|(name, material)| [name.as_deref().unwrap_or(""), material.name.as_str()]);
    let holes = b.walls.iter().flat_map(|w| w.openings.iter().map(|o| &o.name));
    let holes = holes.chain(b.slabs.iter().flat_map(|s| s.openings.iter().map(|o| &o.name))).flatten();
    for text in labels.chain(parts).chain(holes.map(String::as_str)) {
        if text.chars().count() > MAX_LABEL {
            let start: String = text.chars().take(40).collect();
            return Err(CoreError::InvalidParameter(format!("names in an IFC file hold at most {MAX_LABEL} characters: '{start}...'")));
        }
    }

    let mut f = File::new(project, name);
    f.building(&b, project, name, &levels)?;

    // The schema name and view definition tell a reader what to expect of the file.
    writeln!(writer, "ISO-10303-21;\nHEADER;")?;
    writeln!(writer, "FILE_DESCRIPTION(('ViewDefinition [DesignTransferView_V1.0]'),'2;1');")?;
    // The date is left at zero on purpose: the same graph gives the same file.
    writeln!(
        writer,
        "FILE_NAME({},'1970-01-01T00:00:00',(''),(''),'Locust {version}','Locust {version}','');",
        text(&format!("{project}.ifc")),
        version = env!("CARGO_PKG_VERSION")
    )?;
    writeln!(writer, "FILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;")?;
    writer.write_all(f.data.as_bytes())?;
    writeln!(writer, "ENDSEC;\nEND-ISO-10303-21;")?;
    Ok(())
}

/// Number of an entity in the file (`#12`).
type Id = usize;

struct File {
    data: String,
    last: Id,
    /// Start of every id's seed: the project's and building's names.
    scope: String,
}

/// The materials written so far, each with its number and that of its colour.
#[derive(Default)]
struct Materials<'a> {
    list: Vec<(&'a Material, Id, Id)>,
    /// Those known only by their family.
    families: BTreeMap<MaterialKind, (Id, Id)>,
}

impl<'a> Materials<'a> {
    /// A material's place in the list, its number and its colour's, writing it when it is new.
    fn of(&mut self, f: &mut File, m: &'a Material) -> (usize, Id, Id) {
        let i = self.list.iter().position(|(have, ..)| *have == m).unwrap_or_else(|| {
            let (id, style) = f.material(&m.name, m.kind, [Some(m.density_kg_m3), m.e_modulus_pa, m.yield_pa]);
            self.list.push((m, id, style));
            self.list.len() - 1
        });
        (i, self.list[i].1, self.list[i].2)
    }

    /// The number and colour of the plain material of a family: one that goes by its name
    /// already, or a new one.
    fn family(&mut self, f: &mut File, kind: MaterialKind) -> (Id, Id) {
        if let Some(&(_, id, style)) = self.list.iter().find(|(m, ..)| m.kind == kind && m.name == kind.title()) {
            return (id, style);
        }
        *self.families.entry(kind).or_insert_with(|| f.material(&kind.title(), kind, [kind.usual_density(), None, None]))
    }
}

/// Makes keys that come up twice (a building sent through twice) differ, so that both parts get
/// their own ids.
#[derive(Default)]
struct Seen<'a>(BTreeMap<&'a str, usize>);

impl<'a> Seen<'a> {
    fn key(&mut self, key: &'a str) -> String {
        let times = self.0.entry(key).or_insert(0);
        *times += 1;
        if *times == 1 { key.to_string() } else { format!("{key}\u{1f}{times}") }
    }
}

/// A storey in the file and what stands on it.
struct Level {
    storey: Id,
    place: Id,
    elevation: f64,
    parts: Vec<Id>,
}

/// The entities all parts share.
struct Shared {
    axis_context: Id,
    body_context: Id,
    z: Id,
    section_origin: Id,
    /// Placement at the object's own origin.
    origin: Id,
}

impl File {
    fn new(project: &str, building: &str) -> Self {
        Self { data: String::new(), last: 0, scope: format!("{project}\u{1f}{building}") }
    }

    fn add(&mut self, entity: &str, args: std::fmt::Arguments<'_>) -> Id {
        self.last += 1;
        writeln!(self.data, "#{}={entity}({args});", self.last).expect("writing to a string");
        self.last
    }

    /// A `GlobalId` that belongs to one thing (`what`) in this project.
    fn guid(&self, what: &str, key: &str) -> String {
        guid(&format!("{}\u{1f}{what}\u{1f}{key}", self.scope))
    }

    fn point(&mut self, p: DVec3) -> Id {
        self.add("IFCCARTESIANPOINT", format_args!("({},{},{})", mm(p.x), mm(p.y), mm(p.z)))
    }

    fn direction(&mut self, d: DVec3) -> Id {
        self.add("IFCDIRECTION", format_args!("({},{},{})", unit(d.x), unit(d.y), unit(d.z)))
    }

    /// Placement at `p` (metres), relative to `parent`, with the parent's directions.
    fn level_placement(&mut self, parent: Option<Id>, p: DVec3) -> Id {
        let at = self.point(p);
        let axes = self.add("IFCAXIS2PLACEMENT3D", format_args!("#{at},$,$"));
        let parent = parent.map_or("$".to_string(), |p| format!("#{p}"));
        self.add("IFCLOCALPLACEMENT", format_args!("{parent},#{axes}"))
    }

    fn property(&mut self, name: &str, value: &str) -> Id {
        self.add("IFCPROPERTYSINGLEVALUE", format_args!("'{name}',$,{value},$"))
    }

    fn units(&mut self) -> Id {
        let si = |f: &mut Self, kind: &str, prefix: &str, name: &str| {
            f.add("IFCSIUNIT", format_args!("*,.{kind}.,{prefix},.{name}."))
        };
        let length = si(self, "LENGTHUNIT", ".MILLI.", "METRE");
        let area = si(self, "AREAUNIT", "$", "SQUARE_METRE");
        let volume = si(self, "VOLUMEUNIT", "$", "CUBIC_METRE");
        let mass = si(self, "MASSUNIT", ".KILO.", "GRAM");
        let pressure = si(self, "PRESSUREUNIT", "$", "PASCAL");
        let radian = si(self, "PLANEANGLEUNIT", "$", "RADIAN");
        let zero = self.add("IFCDIMENSIONALEXPONENTS", format_args!("0,0,0,0,0,0,0"));
        let ratio = self.add("IFCMEASUREWITHUNIT", format_args!("IFCPLANEANGLEMEASURE({}),#{radian}", real(1f64.to_radians())));
        let degree = self.add("IFCCONVERSIONBASEDUNIT", format_args!("#{zero},.PLANEANGLEUNIT.,'DEGREE',#{ratio}"));
        let metre = si(self, "LENGTHUNIT", "$", "METRE");
        let kg = self.add("IFCDERIVEDUNITELEMENT", format_args!("#{mass},1"));
        let per_m3 = self.add("IFCDERIVEDUNITELEMENT", format_args!("#{metre},-3"));
        let density = self.add("IFCDERIVEDUNIT", format_args!("(#{kg},#{per_m3}),.MASSDENSITYUNIT.,$"));
        self.add("IFCUNITASSIGNMENT", format_args!("({})", refs(&[length, area, volume, mass, pressure, degree, density])))
    }

    fn building(&mut self, b: &Building, project_name: &str, building_name: &str, levels: &[Storey]) -> Result<()> {
        // Project, units and drawing contexts.
        let units = self.units();
        let zero = self.point(DVec3::ZERO);
        let z = self.direction(DVec3::Z);
        let x = self.direction(DVec3::X);
        let origin = self.add("IFCAXIS2PLACEMENT3D", format_args!("#{zero},#{z},#{x}"));
        let model = self.add("IFCGEOMETRICREPRESENTATIONCONTEXT", format_args!("$,'Model',3,1.E-5,#{origin},$"));
        let mut context = |name: &str, view: &str| {
            self.add("IFCGEOMETRICREPRESENTATIONSUBCONTEXT", format_args!("'{name}','Model',*,*,*,*,#{model},$,.{view}.,$"))
        };
        let (axis_context, body_context) = (context("Axis", "GRAPH_VIEW"), context("Body", "MODEL_VIEW"));
        let flat_zero = self.add("IFCCARTESIANPOINT", format_args!("(0.,0.)"));
        let flat_x = self.add("IFCDIRECTION", format_args!("(1.,0.)"));
        let section_origin = self.add("IFCAXIS2PLACEMENT2D", format_args!("#{flat_zero},#{flat_x}"));
        let shared = Shared { axis_context, body_context, z, section_origin, origin };

        // Project > site > building > storeys.
        let id = self.guid("project", "");
        let project = self.add("IFCPROJECT", format_args!("'{id}',$,{},$,$,$,$,(#{model}),#{units}", text(project_name)));
        let place = self.level_placement(None, DVec3::ZERO);
        let id = self.guid("site", "");
        let site = self.add("IFCSITE", format_args!("'{id}',$,'Site',$,$,#{place},$,$,.ELEMENT.,$,$,$,$,$"));
        let place = self.level_placement(Some(place), DVec3::ZERO);
        let id = self.guid("building", "");
        let building =
            self.add("IFCBUILDING", format_args!("'{id}',$,{},$,$,#{place},$,$,.ELEMENT.,$,$,$", text(building_name)));
        let mut storeys: Vec<Level> = levels
            .iter()
            .enumerate()
            .map(|(i, l)| {
                let at = self.level_placement(Some(place), DVec3::Z * l.elevation);
                let id = self.guid("storey", &i.to_string());
                let storey = self.add(
                    "IFCBUILDINGSTOREY",
                    format_args!("'{id}',$,{},$,$,#{at},$,$,.ELEMENT.,{}", text(&l.name), mm(l.elevation)),
                );
                Level { storey, place: at, elevation: l.elevation, parts: Vec::new() }
            })
            .collect();
        let storey_ids: Vec<Id> = storeys.iter().map(|s| s.storey).collect();
        for (what, whole, parts) in
            [("project parts", project, vec![site]), ("site parts", site, vec![building]), ("building parts", building, storey_ids)]
        {
            let id = self.guid(what, "");
            self.add("IFCRELAGGREGATES", format_args!("'{id}',$,$,$,#{whole},({})", refs(&parts)));
        }

        // Members, grouped by type (kind, section and material) as they are written.
        let mut materials = Materials::default();
        let mut profiles: BTreeMap<String, Id> = BTreeMap::new();
        let mut types: BTreeMap<(MemberKind, String, usize), MemberType> = BTreeMap::new();
        let on_storey = b.on_storey(levels);
        let mut counts = BTreeMap::new();
        let mut seen = Seen::default();
        for (m, storey) in b.members.iter().zip(on_storey.members) {
            let (material, material_id, style) = materials.of(self, &m.material);
            let section = m.shape.to_string();
            let profile = *profiles.entry(section.clone()).or_insert_with(|| self.profile(&m.shape, shared.section_origin));

            let n = counts.entry(m.kind).or_insert(0);
            *n += 1;
            let (class, mark, title) = match m.kind {
                MemberKind::Column => ("COLUMN", "C", "Column"),
                MemberKind::Beam => ("BEAM", "B", "Beam"),
                MemberKind::Brace => ("MEMBER", "BR", "Brace"),
            };
            let (name, tag) = match &m.name {
                Some(name) => (name.clone(), name.clone()),
                None => (format!("{title} {n}"), format!("{mark}{n}")),
            };
            let key = seen.key(&m.key);

            let storey = &mut storeys[storey];
            let [along, across, _] = m.axes();
            let start = self.point(m.ends[0] - DVec3::Z * storey.elevation);
            let (along, across) = (self.direction(along), self.direction(across));
            let axes = self.add("IFCAXIS2PLACEMENT3D", format_args!("#{start},#{along},#{across}"));
            let place = self.add("IFCLOCALPLACEMENT", format_args!("#{},#{axes}", storey.place));
            let shape = self.member_shape(&shared, profile, style, m.length());

            let id = self.guid("member", &key);
            let designation = m.shape.designation();
            let predefined = if m.kind == MemberKind::Brace { "BRACE" } else { class };
            let element = self.add(
                &format!("IFC{class}"),
                format_args!(
                    "'{id}',$,{},$,{},#{place},#{shape},{},.{predefined}.",
                    text(&name),
                    text(&designation),
                    text(&tag)
                ),
            );
            storey.parts.push(element);

            // What a schedule lists: the section's name, the slope, the quantities.
            let (_, set_kind) = class.split_at(1);
            let set_kind = format!("{}{}", &class[..1], set_kind.to_ascii_lowercase());
            let props = [
                self.property("Reference", &format!("IFCIDENTIFIER({})", text(&designation))),
                self.property("Slope", &format!("IFCPLANEANGLEMEASURE({})", real(rounded(m.slope_deg(), 1e6)))),
                self.property("LoadBearing", "IFCBOOLEAN(.T.)"),
            ];
            let id = self.guid("properties", &key);
            let set = self.add("IFCPROPERTYSET", format_args!("'{id}',$,'Pset_{set_kind}Common',$,({})", refs(&props)));
            self.attach(set, element, "has properties", &key);

            let area = m.shape.properties()[0] * 1e-6;
            let volume = area * m.length();
            let weight = volume * m.material.density_kg_m3;
            let quantities = [
                ("LENGTH", "Length", m.length() * 1e3),
                ("AREA", "CrossSectionArea", area),
                ("AREA", "OuterSurfaceArea", m.shape.outer_perimeter() * 1e-3 * m.length()),
                ("VOLUME", "GrossVolume", volume),
                ("VOLUME", "NetVolume", volume),
                ("WEIGHT", "GrossWeight", weight),
                ("WEIGHT", "NetWeight", weight),
            ];
            self.quantities(set_kind.as_str(), &quantities, element, "", &key);

            types
                .entry((m.kind, section, material))
                .or_insert_with(|| MemberType {
                    class,
                    predefined,
                    designation,
                    material: m.material.name.clone(),
                    material_id,
                    profile,
                    members: Vec::new(),
                })
                .members
                .push(element);
        }

        for (&(kind, ref section, material), t) in &types {
            self.member_type(t, &format!("{kind}\u{1f}{section}\u{1f}{}\u{1f}{material}", t.material));
        }
        let filled = self.walls(b, &shared, &mut materials, &mut storeys, &on_storey.walls)?;
        self.slabs(b, &shared, &mut materials, &mut storeys, &on_storey.slabs)?;
        self.fillings(&filled, &shared, &mut materials, &mut storeys);
        for (i, level) in storeys.iter().enumerate() {
            if !level.parts.is_empty() {
                let id = self.guid("storey members", &i.to_string());
                self.add("IFCRELCONTAINEDINSPATIALSTRUCTURE", format_args!("'{id}',$,$,$,({}),#{}", refs(&level.parts), level.storey));
            }
        }
        Ok(())
    }

    /// The quantities a part's kind has, as `IFCQUANTITY` kind, name and value (lengths in mm).
    /// `what` tells the ids of parts other than members apart.
    fn quantities(&mut self, set_kind: &str, list: &[(&str, &str, f64)], element: Id, what: &str, key: &str) {
        let quantities: Vec<Id> = list
            .iter()
            .map(|(kind, name, v)| self.add(&format!("IFCQUANTITY{kind}"), format_args!("'{name}',$,$,{},$", real(rounded(*v, 1e9)))))
            .collect();
        let id = self.guid(&format!("{what}quantities"), key);
        let set = self.add(
            "IFCELEMENTQUANTITY",
            format_args!("'{id}',$,'Qto_{set_kind}BaseQuantities',$,$,({})", refs(&quantities)),
        );
        self.attach(set, element, &format!("{what}has quantities"), key);
    }

    fn attach(&mut self, set: Id, element: Id, what: &str, key: &str) {
        let id = self.guid(what, key);
        self.add("IFCRELDEFINESBYPROPERTIES", format_args!("'{id}',$,$,$,(#{element}),#{set}"));
    }

    /// A material with what is known of it (density, Young's modulus and yield stress), and the
    /// colour its parts are shown in.
    fn material(&mut self, name: &str, kind: MaterialKind, [density, e_modulus, yield_stress]: [Option<f64>; 3]) -> (Id, Id) {
        let category = kind.as_str();
        let id = self.add("IFCMATERIAL", format_args!("{},$,'{category}'", text(name)));
        let set = |f: &mut Self, name: &str, props: &[(&str, &str, f64)]| {
            let props: Vec<Id> =
                props.iter().map(|(name, measure, v)| f.property(name, &format!("{measure}({})", real(*v)))).collect();
            f.add("IFCMATERIALPROPERTIES", format_args!("'{name}',$,({}),#{id}", refs(&props)));
        };
        if let Some(density) = density {
            set(self, "Pset_MaterialCommon", &[("MassDensity", "IFCMASSDENSITYMEASURE", density)]);
        }
        if let Some(e) = e_modulus {
            set(self, "Pset_MaterialMechanical", &[("YoungModulus", "IFCMODULUSOFELASTICITYMEASURE", e)]);
        }
        if let Some(fy) = yield_stress {
            set(self, "Pset_MaterialSteel", &[("YieldStress", "IFCPRESSUREMEASURE", fy)]);
        }
        let [r, g, b] = kind.color().map(|c| real(rounded(f64::from(c) / 255.0, 1e4)));
        let color = self.add("IFCCOLOURRGB", format_args!("$,{r},{g},{b}"));
        let clear = real(if kind == MaterialKind::Glass { GLASS_TRANSPARENCY } else { 0.0 });
        let shading = self.add("IFCSURFACESTYLERENDERING", format_args!("#{color},{clear},$,$,$,$,$,$,.NOTDEFINED."));
        let style = self.add("IFCSURFACESTYLE", format_args!("{},.BOTH.,(#{shading})", text(name)));
        (id, style)
    }

    /// The section as a profile with its own sizes: width along the profile's x, depth along y.
    fn profile(&mut self, shape: &SectionShape, origin: Id) -> Id {
        let start = format!(".AREA.,{},#{origin}", text(&shape.designation()));
        match *shape {
            SectionShape::Circle { diameter } => {
                self.add("IFCCIRCLEPROFILEDEF", format_args!("{start},{}", real(diameter / 2.0)))
            }
            SectionShape::Tube { diameter, wall } => {
                self.add("IFCCIRCLEHOLLOWPROFILEDEF", format_args!("{start},{},{}", real(diameter / 2.0), real(wall)))
            }
            SectionShape::Rectangle { width, height } => {
                self.add("IFCRECTANGLEPROFILEDEF", format_args!("{start},{},{}", real(width), real(height)))
            }
            SectionShape::Box { width, height, wall } => self.add(
                "IFCRECTANGLEHOLLOWPROFILEDEF",
                format_args!("{start},{},{},{},$,$", real(width), real(height), real(wall)),
            ),
            SectionShape::IBeam { width, height, web, flange } => self.add(
                "IFCISHAPEPROFILEDEF",
                format_args!("{start},{},{},{},{},$,$,$", real(width), real(height), real(web), real(flange)),
            ),
        }
    }

    /// Centre line and solid of a member `length` metres long, in its own axes.
    fn member_shape(&mut self, s: &Shared, profile: Id, style: Id, length: f64) -> Id {
        let (start, end) = (self.point(DVec3::ZERO), self.point(DVec3::Z * length));
        let line = self.add("IFCPOLYLINE", format_args!("(#{start},#{end})"));
        let axis = self.add("IFCSHAPEREPRESENTATION", format_args!("#{},'Axis','Curve3D',(#{line})", s.axis_context));
        let solid = self.add("IFCEXTRUDEDAREASOLID", format_args!("#{profile},#{},#{},{}", s.origin, s.z, mm(length)));
        self.add("IFCSTYLEDITEM", format_args!("#{solid},(#{style}),$"));
        let body = self.add("IFCSHAPEREPRESENTATION", format_args!("#{},'Body','SweptSolid',(#{solid})", s.body_context));
        self.add("IFCPRODUCTDEFINITIONSHAPE", format_args!("$,$,(#{axis},#{body})"))
    }

    /// The type a group of members shares, with its section and material.
    fn member_type(&mut self, t: &MemberType, key: &str) {
        let name = text(&format!("{} - {}", t.designation, t.material));
        let id = self.guid("type", key);
        let kind = self.add(
            &format!("IFC{}TYPE", t.class),
            format_args!("'{id}',$,{name},$,$,$,$,$,$,.{}.", t.predefined),
        );
        let id = self.guid("type members", key);
        self.add("IFCRELDEFINESBYTYPE", format_args!("'{id}',$,$,$,({}),#{kind}", refs(&t.members)));
        let section = text(&t.designation);
        let profile =
            self.add("IFCMATERIALPROFILE", format_args!("{section},$,#{},#{},$,'LoadBearing'", t.material_id, t.profile));
        let set = self.add("IFCMATERIALPROFILESET", format_args!("{section},$,(#{profile}),$"));
        let id = self.guid("type material", key);
        self.add("IFCRELASSOCIATESMATERIAL", format_args!("'{id}',$,$,$,(#{kind}),#{set}"));
        let usage = self.add("IFCMATERIALPROFILESETUSAGE", format_args!("#{set},{CARDINAL_CENTRE},$"));
        let id = self.guid("member material", key);
        self.add("IFCRELASSOCIATESMATERIAL", format_args!("'{id}',$,$,$,({}),#{usage}", refs(&t.members)));
    }
}

struct MemberType {
    class: &'static str,
    predefined: &'static str,
    designation: String,
    material: String,
    material_id: Id,
    profile: Id,
    members: Vec<Id>,
}

fn refs(ids: &[Id]) -> String {
    ids.iter().map(|i| format!("#{i}")).collect::<Vec<_>>().join(",")
}

/// A STEP real: always with a decimal point.
fn real(v: f64) -> String {
    let mut s = format!("{}", v + 0.0);
    if !s.contains('.') {
        s.push('.');
    }
    s
}

fn rounded(v: f64, steps: f64) -> f64 {
    let r = (v * steps).round() / steps;
    if r.is_finite() { r } else { v }
}

/// A length in metres as millimetres, to a millionth.
fn mm(metres: f64) -> String {
    real(rounded(metres * 1e3, 1e6))
}

/// One part of a unit direction.
fn unit(v: f64) -> String {
    real(rounded(v, 1e12))
}

/// A STEP string: quotes and backslashes doubled, everything outside plain ASCII as UTF-16 or
/// UTF-32 code units.
fn text(s: &str) -> String {
    let mut out = String::from("'");
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            '\'' => out.push_str("''"),
            '\\' => out.push_str("\\\\"),
            ' '..='~' => out.push(c),
            _ => {
                let wide = u32::from(c) > 0xFFFF;
                let code = |c: char| if wide { format!("{:08X}", u32::from(c)) } else { format!("{:04X}", u32::from(c)) };
                out.push_str(if wide { "\\X4\\" } else { "\\X2\\" });
                out.push_str(&code(c));
                while let Some(c) = chars.next_if(|&c| !(' '..='~').contains(&c) && (u32::from(c) > 0xFFFF) == wide) {
                    out.push_str(&code(c));
                }
                out.push_str("\\X0\\");
            }
        }
    }
    out.push('\'');
    out
}

/// A `GlobalId` made from `seed`: a 128-bit hash laid out as a UUID (version 8, for ids made this
/// way) in the 22 characters IFC uses.
fn guid(seed: &str) -> String {
    // FNV-1a, then each half stirred so that near-equal seeds give unlike ids.
    let mut h: u128 = 0x6c62_272e_07bb_0142_62b8_2175_6295_c58d;
    for b in seed.bytes() {
        h = (h ^ u128::from(b)).wrapping_mul(0x0000_0000_0100_0000_0000_0000_0000_013B);
    }
    let stir = |mut x: u64| {
        x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        x ^ (x >> 31)
    };
    let low = stir(h as u64);
    let high = stir((h >> 64) as u64 ^ low);
    let mut id = (u128::from(high) << 64) | u128::from(low);
    id = (id & !(0xF << 76)) | (0x8 << 76);
    id = (id & !(0x3 << 62)) | (0x2 << 62);
    const CHARS: &[u8; 64] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$";
    (0..22).rev().map(|i| char::from(CHARS[(id >> (6 * i)) as usize & 63])).collect()
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use super::*;
    use crate::building::{BuildingMember, Filling, OpeningKind, OpensTo, WallOpening};

    fn member(key: &str, kind: MemberKind, a: [f64; 3], b: [f64; 3], shape: &str) -> BuildingMember {
        BuildingMember {
            ends: [a.into(), b.into()],
            up: DVec3::Z,
            shape: shape.parse().unwrap(),
            material: Material {
                name: "S355".into(),
                kind: MaterialKind::Steel,
                density_kg_m3: 7850.0,
                e_modulus_pa: Some(210e9),
                yield_pa: None,
            },
            kind,
            name: None,
            key: key.into(),
        }
    }

    /// Two columns, a beam and a brace.
    fn portal() -> Building {
        Building {
            unit_m: 1.0,
            members: vec![
                member("0", MemberKind::Column, [0.0, 0.0, 0.0], [0.0, 0.0, 3.5], "box 150x150x6"),
                member("1", MemberKind::Column, [6.0, 0.0, 0.0], [6.0, 0.0, 3.5], "box 150x150x6"),
                member("2", MemberKind::Beam, [0.0, 0.0, 3.5], [6.0, 0.0, 3.5], "i_beam 120x240x6.2x9.8"),
                member("3", MemberKind::Brace, [0.0, 0.0, 0.0], [6.0, 0.0, 3.5], "tube 60.3x4"),
            ],
            ..Default::default()
        }
    }

    fn ifc(b: &Building) -> String {
        let mut out = Vec::new();
        write_ifc(b, "Test hall", &mut out).unwrap();
        String::from_utf8(out).unwrap()
    }

    fn lines<'a>(file: &'a str, entity: &str) -> Vec<&'a str> {
        let start = format!("={entity}(");
        file.lines().filter(|l| l.contains(&start)).collect()
    }

    /// The argument list of the entity numbered `id`, e.g. `#12`.
    fn args<'a>(file: &'a str, id: &str) -> &'a str {
        let line = file.lines().find(|l| l.starts_with(&format!("{id}="))).unwrap();
        &line[line.find('(').unwrap() + 1..line.len() - 2]
    }

    #[test]
    fn members_become_columns_beams_and_braces() {
        let f = ifc(&portal());
        assert!(f.starts_with("ISO-10303-21;") && f.ends_with("END-ISO-10303-21;\n"));
        assert!(f.contains("FILE_SCHEMA(('IFC4'));") && f.is_ascii());
        assert_eq!([lines(&f, "IFCCOLUMN").len(), lines(&f, "IFCBEAM").len(), lines(&f, "IFCMEMBER").len()], [2, 1, 1]);
        assert_eq!([lines(&f, "IFCCOLUMNTYPE").len(), lines(&f, "IFCBUILDINGSTOREY").len()], [1, 2]);
        assert!(lines(&f, "IFCMEMBER")[0].contains("'Brace 1',$,'CHS 60.3x4'") && lines(&f, "IFCMEMBER")[0].ends_with("'BR1',.BRACE.);"));
        assert!(lines(&f, "IFCRECTANGLEHOLLOWPROFILEDEF")[0].ends_with(",150.,150.,6.,$,$);"));
        assert!(lines(&f, "IFCISHAPEPROFILEDEF")[0].ends_with(",120.,240.,6.2,9.8,$,$,$);"));
        assert!(lines(&f, "IFCCIRCLEHOLLOWPROFILEDEF")[0].ends_with(",30.15,4.);"));
        assert!(lines(&f, "IFCPROJECT")[0].contains("'Test hall'"));
        // The beam sits on the storey at its own height, along x with its width along y.
        let beam = lines(&f, "IFCBEAM")[0];
        let place = beam.split(',').nth(5).unwrap();
        let axes = args(&f, args(&f, place).split(',').nth(1).unwrap());
        let parts: Vec<&str> = axes.split(',').map(|id| args(&f, id)).collect();
        assert_eq!(parts, ["(0.,0.,0.)", "(1.,0.,0.)", "(0.,1.,0.)"]);
        assert!(lines(&f, "IFCEXTRUDEDAREASOLID").iter().any(|l| l.ends_with(",6000.);")));
    }

    #[test]
    fn every_reference_points_at_an_earlier_entity() {
        let f = ifc(&portal());
        for line in f.lines().filter(|l| l.starts_with('#')) {
            let (id, rest) = line[1..].split_once('=').unwrap();
            let id: usize = id.parse().unwrap();
            for r in rest.split('#').skip(1) {
                let r: usize = r[..r.find(|c: char| !c.is_ascii_digit()).unwrap()].parse().unwrap();
                assert!(r < id, "{line}");
            }
        }
    }

    fn ids(file: &str) -> Vec<&str> {
        file.lines()
            .filter_map(|l| l.split_once("('").map(|(_, rest)| rest))
            .filter(|r| r.as_bytes().get(22) == Some(&b'\'') && r[23..].starts_with(",$"))
            .map(|r| &r[..22])
            .collect()
    }

    #[test]
    fn ids_are_unique_and_stay_with_their_members() {
        let before = ifc(&portal());
        assert_eq!(before, ifc(&portal()), "the same building gives the same file");
        let all = ids(&before);
        assert!(all.len() > 30 && all.iter().all(|i| b"0123".contains(&i.as_bytes()[0])));
        assert_eq!(all.iter().collect::<BTreeSet<_>>().len(), all.len());

        // A thicker, longer beam and one more column in front: the others keep their ids.
        let mut b = portal();
        b.members[2].shape = "i_beam 120x300x6.2x12".parse().unwrap();
        b.members[2].ends[1].x = 7.0;
        b.members.insert(0, member("new", MemberKind::Column, [3.0, 0.0, 0.0], [3.0, 0.0, 3.5], "circle 50"));
        let after = ifc(&b);
        let of = |f: &str, e: &str| lines(f, e).iter().map(|l| l.split('\'').nth(1).unwrap().to_string()).collect::<Vec<_>>();
        assert_eq!(of(&before, "IFCBEAM"), of(&after, "IFCBEAM"));
        assert_eq!(of(&before, "IFCMEMBER"), of(&after, "IFCMEMBER"));
        assert_eq!(of(&before, "IFCCOLUMN"), of(&after, "IFCCOLUMN")[1..]);

        // Another project's members are other members; one sent twice is two.
        b = portal();
        b.project = "Other".into();
        assert!(!of(&ifc(&b), "IFCBEAM").contains(&of(&before, "IFCBEAM")[0]));
        b.members.push(b.members[2].clone());
        let twice = ifc(&b);
        assert_eq!(ids(&twice).iter().collect::<BTreeSet<_>>().len(), ids(&twice).len());
    }

    #[test]
    fn text_is_written_as_step_strings() {
        assert_eq!(text(r"it's C:\x"), r"'it''s C:\\x'");
        assert_eq!(text("อาคาร A"), r"'\X2\0E2D0E320E040E320E23\X0\ A'");
        assert_eq!(text("é😀"), r"'\X2\00E9\X0\\X4\0001F600\X0\'");
        assert_eq!(text("a\nb"), r"'a\X2\000A\X0\b'");
        let mut b = portal();
        b.members[0].name = Some("x".repeat(256));
        assert!(write_ifc(&b, "", &mut Vec::new()).unwrap_err().to_string().contains("255"));
    }

    #[test]
    fn numbers_always_have_a_point() {
        assert_eq!([real(5.0), real(-0.0), real(210e9), real(6.2)], ["5.", "0.", "210000000000.", "6.2"]);
        assert_eq!([mm(3.5), mm(0.1 + 0.2), unit(-1e-17)], ["3500.", "300.", "0."]);
    }
    /// Two walls at a corner, one with a window, on a slab with a hole.
    fn shell() -> Building {
        use crate::building::{Slab, SlabFace, SlabKind, SlabOpening, Wall, WallSide};
        let material = |name: &str, kind| Material { name: name.into(), kind, density_kg_m3: 2000.0, e_modulus_pa: None, yield_pa: None };
        let wall = |key: &str, a: [f64; 3], b: [f64; 3], openings| Wall {
            ends: [a.into(), b.into()],
            height: 3.0,
            thickness_mm: 200.0,
            side: WallSide::Center,
            openings,
            material: material("Brick", MaterialKind::Brick),
            load_bearing: false,
            external: true,
            name: None,
            key: key.into(),
        };
        let window = WallOpening { at: 2.0, sill: 0.9, width_mm: 1200.0, height_mm: 1300.0, filling: None, name: Some("W1".into()), key: "0".into() };
        let ring = |x: f64, y: f64, w: f64| [[x, y, 0.0], [x + w, y, 0.0], [x + w, y + w, 0.0], [x, y + w, 0.0]].map(DVec3::from).to_vec();
        Building {
            unit_m: 1.0,
            walls: vec![
                wall("0", [0.0; 3], [5.0, 0.0, 0.0], vec![window]),
                wall("1", [5.0, 0.0, 0.0], [5.0, 5.0, 0.0], Vec::new()),
            ],
            slabs: vec![Slab {
                outline: ring(0.0, 0.0, 5.0),
                openings: vec![SlabOpening { outline: ring(1.0, 1.0, 1.0), name: None, key: "0".into() }],
                thickness_mm: 250.0,
                face: SlabFace::Top,
                kind: SlabKind::Base,
                material: material("C30/37", MaterialKind::Concrete),
                load_bearing: true,
                external: true,
                name: None,
                key: "0".into(),
            }],
            ..Default::default()
        }
    }

    #[test]
    fn walls_and_slabs_are_cut_by_openings() {
        let f = ifc(&shell());
        let count = |e: &str| lines(&f, e).len();
        assert_eq!(["IFCWALL", "IFCSLAB", "IFCOPENINGELEMENT", "IFCRELVOIDSELEMENT"].map(count), [2, 1, 2, 2]);
        assert_eq!(["IFCWALLTYPE", "IFCSLABTYPE", "IFCMATERIALLAYERSETUSAGE", "IFCBUILDINGSTOREY"].map(count), [1, 1, 2, 1]);
        assert!(lines(&f, "IFCSLAB")[0].ends_with(",'BS1',.BASESLAB.);"));
        // Each opening is placed in the part it cuts, and only the parts stand on the storey.
        for (cut, class, solid) in [(0, "IFCWALL", ",300.);"), (1, "IFCSLAB", ",350.);")] {
            let cut: Vec<&str> = args(&f, lines(&f, "IFCRELVOIDSELEMENT")[cut].split('=').next().unwrap()).split(',').skip(4).collect();
            assert!(lines(&f, class)[0].starts_with(&format!("{}=", cut[0])));
            let place = |id: &str| args(&f, id).split(',').nth(5).unwrap();
            assert!(args(&f, place(cut[1])).starts_with(&format!("{},", place(cut[0]))));
            assert!(lines(&f, "IFCEXTRUDEDAREASOLID").iter().any(|l| l.ends_with(solid)));
            assert!(!lines(&f, "IFCRELCONTAINEDINSPATIALSTRUCTURE")[0].contains(&format!("{},", cut[1])));
        }
        // The first wall ends where the second starts: the related wall's end comes first.
        assert!(lines(&f, "IFCRELCONNECTSPATHELEMENTS")[0].ends_with(",(),(),.ATSTART.,.ATEND.);"));
        // Net and gross: 5 m mitred at one end only, less the window.
        for (name, value) in [("GrossSideArea", 15.0), ("NetSideArea", 15.0 - 1.56), ("NetArea", 24.0), ("Perimeter", 20000.0)] {
            assert!(f.contains(&format!("'{name}',$,$,{},$", real(rounded(value, 1e9)))), "{name}");
        }
        assert_eq!(ids(&f).iter().collect::<BTreeSet<_>>().len(), ids(&f).len());
        for line in f.lines().filter(|l| l.starts_with('#')) {
            let (id, rest) = line[1..].split_once('=').unwrap();
            let refs = rest.split('#').skip(1).map(|r| r[..r.find(|c: char| !c.is_ascii_digit()).unwrap()].parse::<usize>().unwrap());
            assert!(refs.max().unwrap_or(0) < id.parse().unwrap(), "{line}");
        }
    }

    #[test]
    fn a_moved_window_keeps_its_id() {
        let of = |f: &str| {
            let ids = ["IFCOPENINGELEMENT", "IFCWINDOW"].into_iter().flat_map(|e| lines(f, e));
            ids.map(|l| l.split('\'').nth(1).unwrap().to_string()).collect::<Vec<_>>()
        };
        let mut b = shell();
        b.walls[0].openings[0].filling = fill("window", OpensTo::Left);
        let before = of(&ifc(&b));
        assert_eq!(before.len(), 3);
        b.walls[0].openings[0].at = 3.0;
        b.walls[0].openings[0].width_mm = 800.0;
        assert_eq!(of(&ifc(&b)), before);
    }

    fn fill(word: &str, opens_to: OpensTo) -> Option<Filling> {
        OpeningKind::from_name(word).unwrap().filling(false, opens_to, MaterialKind::Wood)
    }

    /// The numbers of a placement's or axes' point and directions, in order.
    fn numbers(file: &str, id: &str) -> Vec<Vec<f64>> {
        let points = args(file, id).split(',').map(|id| args(file, id).trim_matches(['(', ')']));
        points.map(|p| p.split(',').map(|v| v.parse().unwrap()).collect()).collect()
    }

    #[test]
    fn doors_and_windows_fill_their_openings() {
        let mut b = shell();
        b.walls[0].openings[0].filling = fill("window_2_panes", OpensTo::Left);
        let door = |at: f64, key: &str, opens_to| WallOpening {
            at,
            sill: 0.0,
            width_mm: 900.0,
            height_mm: 2100.0,
            filling: fill("door_right", opens_to),
            name: None,
            key: key.into(),
        };
        b.walls[0].openings.push(door(4.0, "1", OpensTo::Left));
        b.walls[1].openings.push(door(2.0, "2", OpensTo::Right));
        let f = ifc(&b);
        let count = |e: &str| lines(&f, e).len();
        assert_eq!(["IFCDOOR", "IFCWINDOW", "IFCRELFILLSELEMENT", "IFCDOORTYPE", "IFCWINDOWTYPE"].map(count), [2, 1, 3, 1, 1]);
        // The size is the opening's, the name too when it has one. Hinges on the right stay on the
        // right when the door opens to the other side.
        for (class, name, end) in [
            ("IFCWINDOW", "'W1'", ",'W1',1300.,1200.,.WINDOW.,.DOUBLE_PANEL_VERTICAL.,$);"),
            ("IFCDOOR", "'Door 1'", ",'D1',2100.,900.,.DOOR.,.SINGLE_SWING_RIGHT.,$);"),
        ] {
            assert!(lines(&f, class)[0].contains(name) && lines(&f, class)[0].ends_with(end), "{}", lines(&f, class)[0]);
        }
        assert!(lines(&f, "IFCDOOR")[1].contains(",'D2',2100.,900.,.DOOR.,.SINGLE_SWING_RIGHT.,"));
        // Each is placed in the opening it fills and stands on the wall's storey. In an opening's
        // axes z runs to the wall's right face, which is where the second door's y points.
        let on_storey = args(&f, lines(&f, "IFCRELCONTAINEDINSPATIALSTRUCTURE")[0].split('=').next().unwrap());
        for (rel, class, n, corner, x) in [
            (0, "IFCWINDOW", 0, [-600.0, -650.0, 250.0], [1.0, 0.0, 0.0]),
            (1, "IFCDOOR", 0, [-450.0, -1050.0, 250.0], [1.0, 0.0, 0.0]),
            (2, "IFCDOOR", 1, [450.0, -1050.0, 50.0], [-1.0, 0.0, 0.0]),
        ] {
            let fills: Vec<&str> = args(&f, lines(&f, "IFCRELFILLSELEMENT")[rel].split('=').next().unwrap()).split(',').skip(4).collect();
            assert!(lines(&f, class)[n].starts_with(&format!("{}=", fills[1])));
            assert!(on_storey.contains(&format!("{},", fills[1])) || on_storey.contains(&format!("{})", fills[1])));
            let place = |id: &str| args(&f, id).split(',').nth(5).unwrap();
            let (parent, axes) = args(&f, place(fills[1])).split_once(',').unwrap();
            assert_eq!(parent, place(fills[0]));
            assert_eq!(numbers(&f, axes), [corner, [0.0, 1.0, 0.0], x], "{class}");
        }
        // Frame and panes of the window: 70 mm of frame with two holes, 20 mm of glass.
        let swept = |mm: &str| lines(&f, "IFCEXTRUDEDAREASOLID").iter().filter(|l| l.ends_with(&format!(",{mm}.);"))).count();
        assert_eq!([swept("70"), swept("20"), swept("100"), swept("40")], [1, 2, 2, 2]);
        assert_eq!(count("IFCARBITRARYPROFILEDEFWITHVOIDS"), 1);
        for (class, want) in [
            ("Window", ["'Width',$,$,1200.", "'Height',$,$,1300.", "'Perimeter',$,$,5000.", "'Area',$,$,1.56"]),
            ("Door", ["'Width',$,$,900.", "'Height',$,$,2100.", "'Perimeter',$,$,6000.", "'Area',$,$,1.89"]),
        ] {
            let set = lines(&f, "IFCELEMENTQUANTITY").into_iter().find(|l| l.contains(&format!("'Qto_{class}BaseQuantities'"))).unwrap();
            let list = set[set.rfind('(').unwrap() + 1..set.len() - 3].split(',');
            let got: Vec<&str> = list.map(|id| args(&f, id).strip_suffix(",$").unwrap()).collect();
            assert_eq!(got, want);
        }
        // Only glass is see-through.
        assert_eq!(lines(&f, "IFCSURFACESTYLERENDERING").iter().filter(|l| !l.contains(",0.,$,")).count(), 1);
        assert!(lines(&f, "IFCMATERIALCONSTITUENTSET").iter().any(|l| l.contains("'Window with 2 panes 1200 x 1300 mm - Wood'")));
        assert_eq!(ids(&f).iter().collect::<BTreeSet<_>>().len(), ids(&f).len());
        // The walls and openings are written as they were without the doors and windows.
        let mut empty = b.clone();
        empty.walls.iter_mut().flat_map(|w| &mut w.openings).for_each(|o| o.filling = None);
        let empty = ifc(&empty);
        for class in ["IFCOPENINGELEMENT", "IFCWALL", "IFCSLAB", "IFCRELVOIDSELEMENT"] {
            assert_eq!(lines(&f, class), lines(&empty, class));
        }
    }
}
