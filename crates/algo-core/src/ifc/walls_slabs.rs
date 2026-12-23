//! Walls, slabs and their openings in an IFC file.
//!
//! Each is one extruded solid with its thickness as a material layer: walls drawn from above and
//! swept up, slabs swept from their underside. Openings are bodies of their own that go through
//! their wall or slab (`IfcRelVoidsElement`), so a BIM program cuts them and can move them.

use std::collections::BTreeMap;

use glam::{DVec2, DVec3};

use super::fillings::Filled;
use super::{File, Id, Level, Materials, Seen, Shared, mm, real, refs, rounded, text};
use crate::building::{Building, JoinAt, Material, Slab, SlabBody, SlabKind, Wall, WallBody, WallJoin};
use crate::error::Result;

/// How far an opening's body reaches past the faces of its wall or slab, in metres, so that no
/// skin is left where the two would end in the same plane.
const PAST_FACE: f64 = 0.05;

/// What walls and slabs have in common.
struct Plate<'a> {
    /// `Wall` or `Slab`: with `IFC` in front the entity, and the name of its property sets.
    class: &'static str,
    predefined: &'static str,
    /// Name shown and tag.
    label: (String, String),
    key: &'a str,
    place: Id,
    shape: Id,
    thickness: f64,
    /// Where the layer starts from the reference line or plane, across the thickness.
    offset: f64,
    material: &'a Material,
    /// Its place in the list, and its number in the file.
    material_id: (usize, Id),
    load_bearing: bool,
    external: bool,
}

/// The walls or slabs of one type (kind, thickness and material).
struct PlateType {
    class: &'static str,
    thickness: f64,
    material: String,
    material_id: Id,
    parts: Vec<Id>,
    /// Parts by where their layer starts.
    by_offset: BTreeMap<String, Vec<Id>>,
}

/// By predefined type, thickness as text and place of the material.
type PlateTypes = BTreeMap<(&'static str, String, usize), PlateType>;

/// A hole through a wall or slab, in its axes.
struct Hole<'a> {
    /// `wall` or `slab`.
    host: &'static str,
    name: &'a Option<String>,
    key: String,
    place: Id,
    solid: Id,
    /// Width and height in metres, for a rectangle.
    size: Option<[f64; 2]>,
    depth: f64,
    area: f64,
}

/// The name shown and the tag of a part: its own, or its title and number.
pub(super) fn label(name: &Option<String>, title: &str, mark: &str, n: usize) -> (String, String) {
    match name {
        Some(name) => (name.clone(), name.clone()),
        None => (format!("{title} {n}"), format!("{mark}{n}")),
    }
}

pub(super) fn logical(v: bool) -> &'static str {
    if v { "IFCBOOLEAN(.T.)" } else { "IFCBOOLEAN(.F.)" }
}

impl File {
    fn flat_line(&mut self, points: impl IntoIterator<Item = DVec2>) -> Id {
        let points: Vec<Id> =
            points.into_iter().map(|p| self.add("IFCCARTESIANPOINT", format_args!("({},{})", mm(p.x), mm(p.y)))).collect();
        self.add("IFCPOLYLINE", format_args!("({})", refs(&points)))
    }

    /// A closed outline.
    pub(super) fn ring(&mut self, points: &[DVec2]) -> Id {
        self.flat_line(points.iter().chain(points.first()).copied())
    }

    /// A closed outline as a profile.
    fn outline(&mut self, points: &[DVec2]) -> Id {
        let line = self.ring(points);
        self.add("IFCARBITRARYCLOSEDPROFILEDEF", format_args!(".AREA.,$,#{line}"))
    }

    /// Axes from `p` (metres), with z and x along the given directions.
    pub(super) fn axes(&mut self, p: DVec3, z: DVec3, x: DVec3) -> Id {
        let at = self.point(p);
        if z == DVec3::Z && x == DVec3::X {
            self.add("IFCAXIS2PLACEMENT3D", format_args!("#{at},$,$"))
        } else {
            let (z, x) = (self.direction(z), self.direction(x));
            self.add("IFCAXIS2PLACEMENT3D", format_args!("#{at},#{z},#{x}"))
        }
    }

    /// Place something at `p` (metres) of `parent`, with its z and x along the given directions.
    pub(super) fn placed(&mut self, parent: Id, p: DVec3, z: DVec3, x: DVec3) -> Id {
        let axes = self.axes(p, z, x);
        self.add("IFCLOCALPLACEMENT", format_args!("#{parent},#{axes}"))
    }

    fn swept(&mut self, s: &Shared, profile: Id, depth: f64) -> Id {
        self.add("IFCEXTRUDEDAREASOLID", format_args!("#{profile},#{},#{},{}", s.origin, s.z, mm(depth)))
    }

    pub(super) fn body(&mut self, s: &Shared, solids: &[Id]) -> Id {
        self.add("IFCSHAPEREPRESENTATION", format_args!("#{},'Body','SweptSolid',({})", s.body_context, refs(solids)))
    }

    /// Write the walls with their openings. Gives back the doors and windows to put in those.
    pub(super) fn walls<'a>(
        &mut self,
        b: &'a Building,
        shared: &Shared,
        materials: &mut Materials<'a>,
        storeys: &mut [Level],
        on_storey: &[usize],
    ) -> Result<Vec<Filled<'a>>> {
        let (bodies, joins) = b.wall_bodies()?;
        let (mut types, mut seen, mut holes_seen) = (PlateTypes::new(), Seen::default(), Seen::default());
        let mut openings = 0;
        let mut written: Vec<(Id, String)> = Vec::new();
        let mut filled = Vec::new();
        for (i, ((wall, body), &on)) in b.walls.iter().zip(&bodies).zip(on_storey).enumerate() {
            let (material, material_id, style) = materials.of(self, &wall.material);
            let storey = &mut storeys[on];
            let [along, _] = wall.axes();
            let place = self.placed(storey.place, wall.ends[0] - DVec3::Z * storey.elevation, DVec3::Z, along);
            let shape = self.wall_shape(shared, wall, body, style);
            let key = seen.key(&wall.key);
            let (length, thickness) = (body.length(), body.thickness());
            let plate = Plate {
                class: "Wall",
                predefined: "STANDARD",
                label: label(&wall.name, "Wall", "W", i + 1),
                key: &key,
                place,
                shape,
                thickness,
                offset: body.faces[0],
                material: &wall.material,
                material_id: (material, material_id),
                load_bearing: wall.load_bearing,
                external: wall.external,
            };
            let element = self.plate(&plate, &[], &mut types);
            storey.parts.push(element);
            let [gross, net] = body.side_areas();
            let own = [
                ("LENGTH", "Length", length * 1e3),
                ("LENGTH", "Width", thickness * 1e3),
                ("LENGTH", "Height", body.height * 1e3),
                ("AREA", "GrossFootprintArea", length * thickness),
                ("AREA", "GrossSideArea", gross),
                ("AREA", "NetSideArea", net),
            ];
            self.plate_quantities(&plate, element, &own, [gross, net]);

            for (o, &cut @ [x, z]) in wall.openings.iter().zip(&body.holes) {
                let size = [x[1] - x[0], z[1] - z[0]];
                // Seen from the left face: x along the wall, y up, swept through to the right.
                let middle = DVec3::new(0.5 * (x[0] + x[1]), body.faces[1] + PAST_FACE, 0.5 * (z[0] + z[1]));
                let place = self.placed(place, middle, -DVec3::Y, DVec3::X);
                let profile = self.add(
                    "IFCRECTANGLEPROFILEDEF",
                    format_args!(".AREA.,$,#{},{},{}", shared.section_origin, mm(size[0]), mm(size[1])),
                );
                let solid = self.swept(shared, profile, thickness + 2.0 * PAST_FACE);
                openings += 1;
                let key = holes_seen.key(&o.key);
                let hole = Hole {
                    host: "wall",
                    name: &o.name,
                    key: key.clone(),
                    place,
                    solid,
                    size: Some(size),
                    depth: thickness,
                    area: size[0] * size[1],
                };
                let opening = self.opening(shared, element, openings, hole);
                if let Some(filling) = &o.filling {
                    let body = filling.body(cut, body.faces);
                    let external = wall.external;
                    filled.push(Filled { filling, body, name: &o.name, key, opening, place, middle, storey: on, external });
                }
            }
            written.push((element, key));
        }
        self.plate_types(&types);
        self.wall_joins(&joins, &written);
        Ok(filled)
    }

    /// The wall's line and solid, in its own axes: from the start of its line, x along it.
    fn wall_shape(&mut self, s: &Shared, wall: &Wall, body: &WallBody, style: Id) -> Id {
        let length = wall.ends[0].truncate().distance(wall.ends[1].truncate());
        let line = self.flat_line([DVec2::ZERO, DVec2::X * length]);
        let axis = self.add("IFCSHAPEREPRESENTATION", format_args!("#{},'Axis','Curve2D',(#{line})", s.axis_context));
        let [right, left] = body.faces;
        let profile = self.outline(&[
            DVec2::new(body.start[0], right),
            DVec2::new(body.end[0], right),
            DVec2::new(body.end[1], left),
            DVec2::new(body.start[1], left),
        ]);
        let solid = self.swept(s, profile, body.height);
        self.add("IFCSTYLEDITEM", format_args!("#{solid},(#{style}),$"));
        let body = self.body(s, &[solid]);
        self.add("IFCPRODUCTDEFINITIONSHAPE", format_args!("$,$,(#{axis},#{body})"))
    }

    /// Which walls meet, for programs that keep corners joined when a wall moves.
    fn wall_joins(&mut self, joins: &[WallJoin], walls: &[(Id, String)]) {
        for j in joins {
            let [(a, key_a), (b, key_b)] = j.walls.map(|w| &walls[w]);
            let [at_a, at_b] = j.at.map(|at| match at {
                JoinAt::Start => "ATSTART",
                JoinAt::End => "ATEND",
                JoinAt::Path => "ATPATH",
            });
            let id = self.guid("wall join", &format!("{key_a}\u{1f}{at_a}\u{1f}{key_b}\u{1f}{at_b}"));
            // The connection types stand in the other order than the walls.
            self.add(
                "IFCRELCONNECTSPATHELEMENTS",
                format_args!("'{id}',$,$,$,$,#{a},#{b},(),(),.{at_b}.,.{at_a}."),
            );
        }
    }

    pub(super) fn slabs<'a>(
        &mut self,
        b: &'a Building,
        shared: &Shared,
        materials: &mut Materials<'a>,
        storeys: &mut [Level],
        on_storey: &[usize],
    ) -> Result<()> {
        let bodies = b.slab_bodies()?;
        let (mut types, mut seen, mut holes_seen) = (PlateTypes::new(), Seen::default(), Seen::default());
        let mut counts = BTreeMap::new();
        let mut openings = b.walls.iter().map(|w| w.openings.len()).sum();
        for ((slab, body), &storey) in b.slabs.iter().zip(&bodies).zip(on_storey) {
            let (material, material_id, style) = materials.of(self, &slab.material);
            let storey = &mut storeys[storey];
            let [x, _, z] = body.axes;
            let place = self.placed(storey.place, body.origin - DVec3::Z * storey.elevation, z, x);
            let shape = self.slab_shape(shared, body, style);
            let n = counts.entry(slab.kind).or_insert(0);
            *n += 1;
            let (predefined, title, mark) = match slab.kind {
                SlabKind::Floor => ("FLOOR", "Floor", "F"),
                SlabKind::Roof => ("ROOF", "Roof", "R"),
                SlabKind::Base => ("BASESLAB", "Base slab", "BS"),
                SlabKind::Landing => ("LANDING", "Landing", "L"),
            };
            let key = seen.key(&slab.key);
            let plate = Plate {
                class: "Slab",
                predefined,
                label: label(&slab.name, title, mark, *n),
                key: &key,
                place,
                shape,
                thickness: body.thickness,
                offset: 0.0,
                material: &slab.material,
                material_id: (material, material_id),
                load_bearing: slab.load_bearing,
                external: slab.external,
            };
            let pitch = format!("IFCPLANEANGLEMEASURE({})", real(rounded(body.slope_deg(), 1e6)));
            let pitch = self.property("PitchAngle", &pitch);
            let element = self.plate(&plate, &[pitch], &mut types);
            storey.parts.push(element);
            let [gross, net] = body.areas();
            let own = [
                ("LENGTH", "Width", body.thickness * 1e3),
                ("LENGTH", "Perimeter", body.perimeter() * 1e3),
                ("AREA", "GrossArea", gross),
                ("AREA", "NetArea", net),
            ];
            self.plate_quantities(&plate, element, &own, [gross, net]);

            for hole in self.slab_holes(shared, slab, body, place, &mut holes_seen) {
                openings += 1;
                self.opening(shared, element, openings, hole);
            }
        }
        self.plate_types(&types);
        Ok(())
    }

    fn slab_shape(&mut self, s: &Shared, body: &SlabBody, style: Id) -> Id {
        let profile = self.outline(&body.outline);
        let solid = self.swept(s, profile, body.thickness);
        self.add("IFCSTYLEDITEM", format_args!("#{solid},(#{style}),$"));
        let body = self.body(s, &[solid]);
        self.add("IFCPRODUCTDEFINITIONSHAPE", format_args!("$,$,(#{body})"))
    }

    fn slab_holes<'a>(
        &mut self,
        s: &Shared,
        slab: &'a Slab,
        body: &SlabBody,
        place: Id,
        seen: &mut Seen<'a>,
    ) -> Vec<Hole<'a>> {
        let holes = slab.openings.iter().zip(&body.holes).zip(body.hole_areas());
        holes
            .map(|((o, outline), area)| {
                let from = outline[0];
                let place = self.placed(place, from.extend(-PAST_FACE), DVec3::Z, DVec3::X);
                let points: Vec<DVec2> = outline.iter().map(|&p| p - from).collect();
                let profile = self.outline(&points);
                let solid = self.swept(s, profile, body.thickness + 2.0 * PAST_FACE);
                let key = seen.key(&o.key);
                Hole { host: "slab", name: &o.name, key, place, solid, size: None, depth: body.thickness, area }
            })
            .collect()
    }

    /// Write a wall or slab with its common properties, and note its type.
    fn plate(&mut self, p: &Plate<'_>, more: &[Id], types: &mut PlateTypes) -> Id {
        let what = p.class.to_ascii_lowercase();
        let thickness = format!("{} mm", rounded(p.thickness * 1e3, 1e3));
        let id = self.guid(&what, p.key);
        let element = self.add(
            &format!("IFC{}", p.class.to_ascii_uppercase()),
            format_args!(
                "'{id}',$,{},$,{},#{},#{},{},.{}.",
                text(&p.label.0),
                text(&thickness),
                p.place,
                p.shape,
                text(&p.label.1),
                p.predefined
            ),
        );
        let mut props = vec![
            self.property("Reference", &format!("IFCIDENTIFIER({})", text(&thickness))),
            self.property("LoadBearing", logical(p.load_bearing)),
            self.property("IsExternal", logical(p.external)),
        ];
        props.extend(more);
        let id = self.guid(&format!("{what} properties"), p.key);
        let set = self.add("IFCPROPERTYSET", format_args!("'{id}',$,'Pset_{}Common',$,({})", p.class, refs(&props)));
        self.attach(set, element, &format!("{what} has properties"), p.key);

        let entry = types.entry((p.predefined, thickness, p.material_id.0)).or_insert_with(|| PlateType {
            class: p.class,
            thickness: p.thickness,
            material: p.material.name.clone(),
            material_id: p.material_id.1,
            parts: Vec::new(),
            by_offset: BTreeMap::new(),
        });
        entry.parts.push(element);
        entry.by_offset.entry(mm(p.offset)).or_default().push(element);
        element
    }

    /// Quantities of a wall or slab: its own, then volumes and weights from its areas before and
    /// after the openings.
    fn plate_quantities(&mut self, p: &Plate<'_>, element: Id, own: &[(&str, &str, f64)], areas: [f64; 2]) {
        let [gross, net] = areas.map(|a| a * p.thickness);
        let density = p.material.density_kg_m3;
        let mut list = own.to_vec();
        list.extend([
            ("VOLUME", "GrossVolume", gross),
            ("VOLUME", "NetVolume", net),
            ("WEIGHT", "GrossWeight", gross * density),
            ("WEIGHT", "NetWeight", net * density),
        ]);
        self.quantities(p.class, &list, element, &format!("{} ", p.class.to_ascii_lowercase()), p.key);
    }

    /// Cut a hole into `element`; `n` is its number in the file. Gives back the opening.
    fn opening(&mut self, shared: &Shared, element: Id, n: usize, hole: Hole<'_>) -> Id {
        let body = self.body(shared, &[hole.solid]);
        let shape = self.add("IFCPRODUCTDEFINITIONSHAPE", format_args!("$,$,(#{body})"));
        let (name, tag) = label(hole.name, "Opening", "O", n);
        let what = format!("{} opening", hole.host);
        let id = self.guid(&what, &hole.key);
        let opening = self.add(
            "IFCOPENINGELEMENT",
            format_args!("'{id}',$,{},$,$,#{},#{shape},{},.OPENING.", text(&name), hole.place, text(&tag)),
        );
        let id = self.guid(&format!("{what} cuts"), &hole.key);
        self.add("IFCRELVOIDSELEMENT", format_args!("'{id}',$,$,$,#{element},#{opening}"));
        let mut list = Vec::new();
        if let Some([width, height]) = hole.size {
            list.extend([("LENGTH", "Width", width * 1e3), ("LENGTH", "Height", height * 1e3)]);
        }
        list.extend([
            ("LENGTH", "Depth", hole.depth * 1e3),
            ("AREA", "Area", hole.area),
            ("VOLUME", "Volume", hole.area * hole.depth),
        ]);
        self.quantities("OpeningElement", &list, opening, &format!("{what} "), &hole.key);
        opening
    }

    /// The types the walls or slabs share, each with its material layer.
    fn plate_types(&mut self, types: &PlateTypes) {
        for ((predefined, thickness, material), t) in types {
            let what = t.class.to_ascii_lowercase();
            let key = format!("{predefined}\u{1f}{thickness}\u{1f}{}\u{1f}{material}", t.material);
            let name = text(&format!("{thickness} - {}", t.material));
            let id = self.guid(&format!("{what} type"), &key);
            let kind = self.add(
                &format!("IFC{}TYPE", t.class.to_ascii_uppercase()),
                format_args!("'{id}',$,{name},$,$,$,$,$,$,.{predefined}."),
            );
            let id = self.guid(&format!("{what} type parts"), &key);
            self.add("IFCRELDEFINESBYTYPE", format_args!("'{id}',$,$,$,({}),#{kind}", refs(&t.parts)));
            let layer = self
                .add("IFCMATERIALLAYER", format_args!("#{},{},.F.,{name},$,$,$", t.material_id, mm(t.thickness)));
            let set = self.add("IFCMATERIALLAYERSET", format_args!("(#{layer}),{name},$"));
            let id = self.guid(&format!("{what} type material"), &key);
            self.add("IFCRELASSOCIATESMATERIAL", format_args!("'{id}',$,$,$,(#{kind}),#{set}"));
            // Walls are layered across their thickness (y), slabs upward (z).
            let across = if t.class == "Wall" { "AXIS2" } else { "AXIS3" };
            for (offset, parts) in &t.by_offset {
                let usage =
                    self.add("IFCMATERIALLAYERSETUSAGE", format_args!("#{set},.{across}.,.POSITIVE.,{offset},$"));
                let id = self.guid(&format!("{what} material"), &format!("{key}\u{1f}{offset}"));
                self.add("IFCRELASSOCIATESMATERIAL", format_args!("'{id}',$,$,$,({}),#{usage}", refs(parts)));
            }
        }
    }
}
