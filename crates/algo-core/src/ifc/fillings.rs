//! Doors and windows in an IFC file.
//!
//! Each fills its wall's `IfcOpeningElement` (`IfcRelFillsElement`) and stands on the wall's
//! storey. It is placed in the opening with x across it, y through the wall and z up. A swinging
//! door opens along its y, and `SINGLE_SWING_LEFT` has its hinges on the left looking that way
//! (IfcDoorTypeOperationEnum in ISO 16739-1:2018), so a door that opens to the other side of the
//! wall is turned round, not given another type.

use std::collections::BTreeMap;

use glam::DVec3;

use super::walls_slabs::{label, logical};
use super::{File, Id, Level, Materials, Shared, mm, refs, rounded, text};
use crate::building::{DoorLeaves, Filling, FillingBody, FillingKind, FillingPart, MaterialKind, WindowPanes};

/// A door or window whose opening is in the file.
pub(super) struct Filled<'a> {
    pub filling: &'a Filling,
    pub body: FillingBody,
    /// The opening's name and key.
    pub name: &'a Option<String>,
    pub key: String,
    /// The opening's number and placement in the file, and where that is in the wall's axes.
    pub opening: Id,
    pub place: Id,
    pub middle: DVec3,
    /// The storey the wall stands on, by its place in the levels.
    pub storey: usize,
    pub external: bool,
}

/// How IFC and people call a kind of door or window.
struct Words {
    /// With `IFC` in front the entity.
    entity: &'static str,
    /// As in names and property sets.
    title: &'static str,
    mark: &'static str,
    /// What the leaves or panes are in a material constituent set.
    panels: &'static str,
    /// How a door swings or a window is divided, for IFC and for people.
    layout: &'static str,
    says: &'static str,
}

impl Words {
    fn of(kind: FillingKind) -> Self {
        let (layout, says) = match kind {
            FillingKind::Door { leaves: DoorLeaves::HingedLeft, .. } => ("SINGLE_SWING_LEFT", " hinged left"),
            FillingKind::Door { leaves: DoorLeaves::HingedRight, .. } => ("SINGLE_SWING_RIGHT", " hinged right"),
            FillingKind::Door { leaves: DoorLeaves::Double, .. } => ("DOUBLE_DOOR_SINGLE_SWING", " with 2 leaves"),
            // Panes beside each other are the vertical ones in IFC: it means the bar between them.
            FillingKind::Window { panes: WindowPanes::One } => ("SINGLE_PANEL", ""),
            FillingKind::Window { panes: WindowPanes::Two } => ("DOUBLE_PANEL_VERTICAL", " with 2 panes"),
            FillingKind::Window { panes: WindowPanes::Three } => ("TRIPLE_PANEL_VERTICAL", " with 3 panes"),
        };
        match kind {
            FillingKind::Door { .. } => Self { entity: "DOOR", title: "Door", mark: "D", panels: "Framing", layout, says },
            FillingKind::Window { .. } => Self { entity: "WINDOW", title: "Window", mark: "WN", panels: "Glazing", layout, says },
        }
    }
}

/// Doors or windows of one kind, size and frame material.
struct FillingType {
    words: Words,
    /// Materials of the frame and of the leaves or panes.
    materials: [Id; 2],
    parts: Vec<Id>,
}

impl File {
    pub(super) fn fillings(
        &mut self,
        list: &[Filled<'_>],
        shared: &Shared,
        materials: &mut Materials<'_>,
        storeys: &mut [Level],
    ) {
        let mut types: BTreeMap<(String, MaterialKind), FillingType> = BTreeMap::new();
        let mut counts = BTreeMap::new();
        for f in list {
            let words = Words::of(f.filling.kind);
            let (frame, frame_style) = materials.family(self, f.filling.frame);
            let (panel, panel_style) = materials.family(self, f.filling.panel_material());

            // The opening's own axes are x along the wall, y up and z toward its right face.
            let from = f.body.origin - f.middle;
            let across = if f.body.turned { -DVec3::X } else { DVec3::X };
            let place = self.placed(f.place, DVec3::new(from.x, from.z, -from.y), DVec3::Y, across);
            let frame_solid = self.board(shared, &f.body.frame, frame_style);
            let panel_solids: Vec<Id> = f.body.panels.iter().map(|p| self.board(shared, p, panel_style)).collect();
            let body = self.body(shared, &[&[frame_solid], &panel_solids[..]].concat());
            let shape = self.add("IFCPRODUCTDEFINITIONSHAPE", format_args!("$,$,(#{body})"));
            // Names for the solids of each material, the same as in the material set.
            for (name, solids) in [("Lining", &[frame_solid][..]), (words.panels, &panel_solids)] {
                let body = self.body(shared, solids);
                self.add("IFCSHAPEASPECT", format_args!("(#{body}),'{name}',$,.T.,#{shape}"));
            }

            let n = counts.entry(words.title).or_insert(0);
            *n += 1;
            let (name, tag) = label(f.name, words.title, words.mark, *n);
            let [width, height] = f.body.size;
            let designation =
                format!("{}{} {} x {} mm", words.title, words.says, rounded(width * 1e3, 1e3), rounded(height * 1e3, 1e3));
            let id = self.guid("filling", &f.key);
            let element = self.add(
                &format!("IFC{}", words.entity),
                format_args!(
                    "'{id}',$,{},$,{},#{place},#{shape},{},{},{},.{}.,.{}.,$",
                    text(&name),
                    text(&designation),
                    text(&tag),
                    mm(height),
                    mm(width),
                    words.entity,
                    words.layout
                ),
            );
            let id = self.guid("filling fills", &f.key);
            self.add("IFCRELFILLSELEMENT", format_args!("'{id}',$,$,$,#{},#{element}", f.opening));
            storeys[f.storey].parts.push(element);

            let props = [
                self.property("Reference", &format!("IFCIDENTIFIER({})", text(&designation))),
                self.property("IsExternal", logical(f.external)),
            ];
            let id = self.guid("filling properties", &f.key);
            let set = self.add("IFCPROPERTYSET", format_args!("'{id}',$,'Pset_{}Common',$,({})", words.title, refs(&props)));
            self.attach(set, element, "filling has properties", &f.key);
            let quantities = [
                ("LENGTH", "Width", width * 1e3),
                ("LENGTH", "Height", height * 1e3),
                ("LENGTH", "Perimeter", 2.0 * (width + height) * 1e3),
                ("AREA", "Area", width * height),
            ];
            self.quantities(words.title, &quantities, element, "filling ", &f.key);

            types
                .entry((designation, f.filling.frame))
                .or_insert_with(|| FillingType { words, materials: [frame, panel], parts: Vec::new() })
                .parts
                .push(element);
        }
        for ((designation, frame), t) in &types {
            self.filling_type(designation, *frame, t);
        }
    }

    /// A flat upright board, swept back from its front.
    fn board(&mut self, s: &Shared, part: &FillingPart, style: Id) -> Id {
        let rings: Vec<Id> = part.outlines().iter().map(|ring| self.ring(ring)).collect();
        let profile = match &rings[..] {
            [outline] => self.add("IFCARBITRARYCLOSEDPROFILEDEF", format_args!(".AREA.,$,#{outline}")),
            [outline, holes @ ..] => {
                self.add("IFCARBITRARYPROFILEDEFWITHVOIDS", format_args!(".AREA.,$,#{outline},({})", refs(holes)))
            }
            [] => unreachable!("a board has an outline"),
        };
        let [back, front] = part.y;
        let at = self.axes(DVec3::Y * front, -DVec3::Y, DVec3::X);
        let solid = self.add("IFCEXTRUDEDAREASOLID", format_args!("#{profile},#{at},#{},{}", s.z, mm(front - back)));
        self.add("IFCSTYLEDITEM", format_args!("#{solid},(#{style}),$"));
        solid
    }

    /// The type of doors or windows that are alike, with its materials, which its doors or
    /// windows are given too.
    fn filling_type(&mut self, designation: &str, frame: MaterialKind, t: &FillingType) {
        let w = &t.words;
        let key = format!("{designation}\u{1f}{frame:?}");
        let name = text(&format!("{designation} - {}", frame.title()));
        let id = self.guid("filling type", &key);
        let kind = self.add(
            &format!("IFC{}TYPE", w.entity),
            format_args!("'{id}',$,{name},$,$,$,$,$,$,.{}.,.{}.,$,$", w.entity, w.layout),
        );
        let id = self.guid("filling type parts", &key);
        self.add("IFCRELDEFINESBYTYPE", format_args!("'{id}',$,$,$,({}),#{kind}", refs(&t.parts)));
        let [frame, panels] = t.materials;
        let parts = [("Lining", frame), (w.panels, panels)]
            .map(|(part, material)| self.add("IFCMATERIALCONSTITUENT", format_args!("'{part}',$,#{material},$,$")));
        let set = self.add("IFCMATERIALCONSTITUENTSET", format_args!("{name},$,({})", refs(&parts)));
        let id = self.guid("filling type material", &key);
        self.add("IFCRELASSOCIATESMATERIAL", format_args!("'{id}',$,$,$,(#{kind},{}),#{set}", refs(&t.parts)));
    }
}
