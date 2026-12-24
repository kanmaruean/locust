//! Reading STEP files (ISO 10303-21, AP203 / AP214 / AP242 geometry) into exact B-Rep solids.
//!
//! The file is parsed by `ruststep` and its shells read by `truck-stepio`, whose curves and
//! surfaces are then rebuilt as the kinds Locust's CAD kernel works with: lines, B-splines and
//! exact rational NURBS for conics; planes, NURBS, and surfaces of revolution for cylinders,
//! cones, spheres and tori. A shell that can't be rebuilt as a closed solid comes out as a mesh,
//! tessellated from the file's own geometry, and the report says why. Faceted shells
//! (`FACETED_BREP`, `POLY_LOOP` faces, as Locust's own mesh STEP export writes) come out as meshes.
//!
//! Coordinates are converted to millimetres from the file's length unit.

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;
use std::panic::{AssertUnwindSafe, catch_unwind};

use glam::DVec3;
use ruststep::ast::{EntityInstance, Name, Parameter, Record};
use truck_geometry::prelude::{TrimmedCurve, UnitHyperbola, UnitParabola};
use truck_meshalgo::prelude::{MeshedShape, PolygonMesh, RobustMeshableShape};
use truck_modeling::{
    BSplineCurve, BSplineSurface, BoundedCurve, Curve, Cut, EuclideanSpace, InnerSpace, Invertible,
    KnotVec, Line, Matrix4, MetricSpace, NurbsCurve, NurbsSurface, ParametricCurve,
    ParametricSurface, ParametricSurface3D, Point3, Processor, RevolutedCurve,
    SearchNearestParameter, Solid, SquareMatrix, Surface, TOLERANCE, Transform, Transformed,
    Vector3, Vector4,
};
use truck_stepio::r#in::alias::{
    Conic3D, Curve3D as StepCurve, ElementarySurface, Surface as StepSurface, SweptCurve,
};
use truck_stepio::r#in::{ShellHolder, Table};
use truck_topology::compress::{
    CompressedEdge, CompressedEdgeIndex, CompressedFace, CompressedShell, CompressedSolid,
};

use crate::brep::Brep;
use crate::error::{CoreError, Result};
use crate::geometry::Mesh;
use crate::import::triangulate_polygon;
use crate::step_revolution::{as_nurbs, widest_gap};
use crate::surface_search::search_nearest_parameter;

mod round_faces;

/// Deepest nesting of brackets accepted: the parser recurses on each level, so a hostile file
/// with millions of `(` would overflow the stack. Real files nest a handful of levels.
const MAX_NESTING: usize = 64;
/// Most entity instances read from one file.
const MAX_ENTITIES: usize = 5_000_000;
/// Points sampled along each edge to place and orient the rebuilt surfaces.
const EDGE_SAMPLES: usize = 6;

/// What a STEP file held, in millimetres.
#[derive(Debug, Clone, Default)]
pub struct StepImport {
    /// Shells rebuilt as exact B-Rep solids, in the file's order.
    pub breps: Vec<Brep>,
    /// Shells that came in as meshes: faceted shells, open shells (surface bodies), and closed
    /// shells that could not be rebuilt as exact solids.
    pub meshes: Vec<Mesh>,
    /// Millimetres per unit of length in the file.
    pub mm_per_unit: f64,
    /// The file's length unit, as a word ("millimetre", "inch", ...).
    pub unit_name: String,
    /// What happened, one line per point worth knowing (fallbacks, approximations, skipped parts).
    pub notes: Vec<String>,
}

/// The largest length, in mm, a file may grow to before its solids are built: a few times
/// farther out truck starts to lose faces, and then to stall.
const BUILD_REACH: f64 = 1e5;

/// Read a STEP file's text. `scale` multiplies every coordinate after the file's unit has been
/// converted to millimetres (1 keeps millimetres).
pub fn read_step(text: &str, scale: f64) -> Result<StepImport> {
    read(text, scale, false)
}

/// As [`read_step`], for the exact solids alone: what is not one is left out, not meshed.
pub(crate) fn read_step_solids(text: &str) -> Result<Vec<Brep>> {
    read(text, 1.0, true).map(|r| r.breps)
}

fn read(text: &str, scale: f64, solids_only: bool) -> Result<StepImport> {
    if !scale.is_finite() || scale <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "import scale must be a finite number > 0, got {scale}"
        )));
    }
    let body = text.trim_start_matches('\u{feff}').trim_start();
    if !body.starts_with("ISO-10303-21") {
        return Err(bad_file(
            "it does not start with ISO-10303-21; (is it a STEP file?)",
        ));
    }
    check_nesting(body)?;
    // A SURFACE_CURVE always carries its 3D curve; truck-stepio reads the 2D curve on a surface
    // instead when the file names that as the master representation, which turns lines and
    // circles into curves on surfaces with no exact form here. Read the 3D curve always.
    let body = body
        .replace(",.PCURVE_S1.)", ",.CURVE_3D.)")
        .replace(",.PCURVE_S2.)", ",.CURVE_3D.)");
    let body = body.as_str();
    let mut exchange = catch_unwind(|| ruststep::parser::parse(body))
        .map_err(|_| bad_file("the STEP parser failed on it"))?
        .map_err(|e| {
            // The parser's message runs over many lines, quoting the file; its gist is enough.
            let msg = e.to_string();
            let short: String = msg
                .split_whitespace()
                .collect::<Vec<_>>()
                .join(" ")
                .chars()
                .take(160)
                .collect();
            bad_file(&format!("it could not be parsed ({short})"))
        })?;
    let sections = exchange.data.len();
    let Some(data) = exchange.data.first_mut() else {
        return Err(bad_file("it has no DATA section"));
    };
    if data.entities.len() > MAX_ENTITIES {
        return Err(bad_file(&format!(
            "it has more than {MAX_ENTITIES} entities"
        )));
    }
    let mut out = StepImport {
        mm_per_unit: 1.0,
        unit_name: "millimetre".into(),
        ..Default::default()
    };
    if sections > 1 {
        out.notes.push(format!(
            "only the first of {sections} DATA sections was read"
        ));
    }

    let (mm, unit_name) = Entities::new(&data.entities).length_unit(&mut out.notes);
    out.mm_per_unit = mm;
    out.unit_name = unit_name;
    let radians = Entities::new(&data.entities).angle_unit(&mut out.notes);
    if radians != 1.0 {
        for_each_angle(&mut data.entities, |x| *x *= radians);
    }
    // Truck's tolerances suit solids of a few mm and up, so a file in inches or metres grows to
    // mm before truck reads it, as far as its size allows. The rest of the scale, and one below
    // 1, waits until the solids are built.
    let mut reach = 0.0f64;
    for_each_length(&mut data.entities, |x| reach = reach.max(x.abs()));
    let grow = (mm * scale).min(BUILD_REACH / reach).max(1.0);
    if grow > 1.0 {
        for_each_length(&mut data.entities, |x| *x *= grow);
    }
    let factor = mm * scale / grow;
    let ents = Entities::new(&data.entities);

    let kinds = ents.shell_kinds();
    if kinds.is_empty() {
        return Err(bad_file(
            "it has no shells (CLOSED_SHELL or OPEN_SHELL), so no solids or surfaces to import",
        ));
    }
    let shell_ids: BTreeSet<u64> = kinds.keys().copied().collect();
    let instances = ents.instances(&shell_ids, &mut out.notes);
    let placed_copies: usize = instances.values().map(|m| m.len().saturating_sub(1)).sum();
    if placed_copies > 0 {
        out.notes.push(format!(
            "the assembly places {placed_copies} more copies of its parts"
        ));
    }

    // Faceted shells first, by our own reader; everything else through truck-stepio.
    let mut exact_ids = Vec::new();
    for (&id, kind) in &kinds {
        if kind.void_of.is_some() {
            continue;
        }
        if ents.is_faceted_shell(id) {
            let meshed = ents.faceted_mesh(id, 1.0).and_then(|(mesh, mut skipped)| {
                let mut parts = vec![mesh];
                for &(void, turned) in &kind.voids {
                    let (void, lost) = ents.faceted_mesh(void, 1.0)?;
                    parts.push(if turned { turned_over(&void)? } else { void });
                    skipped += lost;
                }
                Ok((Mesh::merge(&parts.iter().collect::<Vec<_>>())?, skipped))
            });
            match meshed {
                Ok((mesh, skipped)) => {
                    if skipped > 0 {
                        out.notes.push(format!("shell #{id}: {skipped} faceted faces with holes or too few points were skipped"));
                    }
                    if !mesh.faces().is_empty() {
                        for m in &instances[&id] {
                            out.meshes
                                .push(transform_mesh(&mesh, &(Matrix4::from_scale(factor) * m))?);
                        }
                    }
                }
                Err(e) => out.notes.push(format!("shell #{id}: skipped ({e})")),
            }
        } else {
            exact_ids.push(id);
        }
    }
    if exact_ids.is_empty() {
        return finish(out);
    }

    let table = catch_unwind(|| Table::from_data_section(data))
        .map_err(|_| bad_file("its entities could not be read"))?;
    for id in exact_ids {
        let kind = &kinds[&id];
        let Some(shell) = table.shell.get(&id) else {
            out.notes
                .push(format!("shell #{id}: its faces could not be read, skipped"));
            continue;
        };
        let voids: Vec<(&ShellHolder, bool)> = kind
            .voids
            .iter()
            .filter_map(|&(v, turned)| Some((table.shell.get(&v)?, turned)))
            .collect();
        if voids.len() < kind.voids.len() {
            out.notes.push(format!(
                "shell #{id}: some of its inner voids could not be read and are left out"
            ));
        }
        let res = catch_unwind(AssertUnwindSafe(|| {
            import_shell(
                &table,
                shell,
                &voids,
                kind.closed,
                factor,
                &instances[&id],
                solids_only,
            )
        }));
        match res {
            Ok(Ok(Imported::Solid(breps, approx))) => {
                if approx > 0 {
                    out.notes.push(format!("shell #{id}: {approx} curves had no exact form here and were fitted within 1e-6 of the file's"));
                }
                if let Some(gap) = breps.first().and_then(loose_edges) {
                    out.notes.push(format!(
                        "shell #{id}: the file's edges are up to {gap:.1e} mm off the surfaces they bound, \
                         so its faces meet only that closely"
                    ));
                }
                out.breps.extend(breps);
            }
            Ok(Ok(Imported::Mesh(meshes, why))) => {
                if let Some(why) = why {
                    out.notes.push(format!(
                        "shell #{id}: imported as a mesh, not an exact solid ({why})"
                    ));
                }
                out.meshes.extend(meshes);
            }
            Ok(Err(e)) => out.notes.push(format!("shell #{id}: skipped ({e})")),
            Err(_) => out.notes.push(format!(
                "shell #{id}: skipped (the CAD kernel failed on it)"
            )),
        }
    }
    finish(out)
}

/// Every length in a STEP file's shapes: coordinates, radii and the lengths of vectors.
fn for_each_length(entities: &mut [EntityInstance], visit: impl FnMut(&mut f64)) {
    let lengths = |name: &str| match name {
        "CARTESIAN_POINT" => Some(1..2),
        "VECTOR"
        | "CIRCLE"
        | "PARABOLA"
        | "SPHERICAL_SURFACE"
        | "CYLINDRICAL_SURFACE"
        | "CONICAL_SURFACE" => Some(2..3),
        "ELLIPSE" | "HYPERBOLA" | "TOROIDAL_SURFACE" => Some(2..4),
        _ => None,
    };
    for_each_number(entities, lengths, visit);
}

/// Every angle in a STEP file's shapes that is read: the half angle of cones. Curves trimmed by
/// angles aren't, as edges end at their corners.
fn for_each_angle(entities: &mut [EntityInstance], visit: impl FnMut(&mut f64)) {
    let angles = |name: &str| (name == "CONICAL_SURFACE").then_some(3..4);
    for_each_number(entities, angles, visit);
}

/// The numbers in the parameters that `places` gives for an entity's name.
fn for_each_number(
    entities: &mut [EntityInstance],
    places: impl Fn(&str) -> Option<Range<usize>>,
    mut visit: impl FnMut(&mut f64),
) {
    fn walk(p: &mut Parameter, visit: &mut impl FnMut(&mut f64)) {
        match p {
            Parameter::Real(x) => visit(x),
            Parameter::Integer(n) => {
                let mut x = *n as f64;
                visit(&mut x);
                *p = Parameter::Real(x);
            }
            Parameter::List(items) => items.iter_mut().for_each(|p| walk(p, visit)),
            Parameter::Typed { parameter, .. } => walk(parameter, visit),
            _ => {}
        }
    }
    for entity in entities {
        let EntityInstance::Simple { record, .. } = entity else {
            continue;
        };
        let Some(places) = places(&record.name) else {
            continue;
        };
        if let Parameter::List(params) = &mut record.parameter {
            for p in params.get_mut(places).into_iter().flatten() {
                walk(p, &mut visit);
            }
        }
    }
}

fn finish(out: StepImport) -> Result<StepImport> {
    if out.breps.is_empty() && out.meshes.is_empty() {
        let why = if out.notes.is_empty() {
            String::new()
        } else {
            format!(": {}", out.notes.join("; "))
        };
        return Err(bad_file(&format!(
            "none of its shells could be imported{why}"
        )));
    }
    Ok(out)
}

fn bad_file(why: &str) -> CoreError {
    CoreError::InvalidParameter(format!("cannot import the STEP file: {why}"))
}

/// Refuse brackets nested deeper than `MAX_NESTING` (outside strings), before the parser sees them.
fn check_nesting(text: &str) -> Result<()> {
    let mut depth = 0usize;
    let mut in_string = false;
    for b in text.bytes() {
        match (in_string, b) {
            (false, b'\'') | (true, b'\'') => in_string = !in_string,
            (false, b'(') => {
                depth += 1;
                if depth > MAX_NESTING {
                    return Err(bad_file(&format!(
                        "its brackets nest more than {MAX_NESTING} deep"
                    )));
                }
            }
            (false, b')') => depth = depth.saturating_sub(1),
            _ => {}
        }
    }
    Ok(())
}

// ------------------------------------------------------------------------------------------------
// The raw entities, for what truck-stepio doesn't read: units, solids and voids, faceted shells.
// ------------------------------------------------------------------------------------------------

struct Entities<'a> {
    by_id: BTreeMap<u64, Vec<&'a Record>>,
}

#[derive(Debug, Default)]
struct ShellKind {
    closed: bool,
    /// The solid's other shells, around its holes and its separate pieces, and whether each is
    /// stored facing the wrong way round.
    voids: Vec<(u64, bool)>,
    void_of: Option<u64>,
}

fn params(record: &Record) -> &[Parameter] {
    match &record.parameter {
        Parameter::List(list) => list,
        _ => &[],
    }
}

fn as_ref(p: &Parameter) -> Option<u64> {
    match p {
        Parameter::Ref(Name::Entity(id)) => Some(*id),
        _ => None,
    }
}

fn as_real(p: &Parameter) -> Option<f64> {
    match p {
        Parameter::Real(x) => Some(*x),
        Parameter::Integer(i) => Some(*i as f64),
        Parameter::Typed { parameter, .. } => as_real(parameter),
        _ => None,
    }
}

fn as_list(p: &Parameter) -> &[Parameter] {
    match p {
        Parameter::List(list) => list,
        _ => &[],
    }
}

impl<'a> Entities<'a> {
    fn new(instances: &'a [EntityInstance]) -> Self {
        let mut by_id = BTreeMap::new();
        for inst in instances {
            match inst {
                EntityInstance::Simple { id, record } => {
                    by_id.insert(*id, vec![record]);
                }
                EntityInstance::Complex { id, subsuper } => {
                    by_id.insert(*id, subsuper.0.iter().collect());
                }
            }
        }
        Self { by_id }
    }

    /// The record of entity `id` named `name` (a simple entity, or one part of a complex one).
    fn record(&self, id: u64, name: &str) -> Option<&'a Record> {
        self.by_id
            .get(&id)?
            .iter()
            .copied()
            .find(|r| r.name == name)
    }

    fn simple(&self, id: u64) -> Option<&'a Record> {
        match self.by_id.get(&id)?.as_slice() {
            [r] => Some(*r),
            _ => None,
        }
    }

    /// The different units of one kind that every `GLOBAL_UNIT_ASSIGNED_CONTEXT` assigns, with
    /// their sizes and names as `size` gives them.
    fn assigned_units(
        &self,
        kind: &str,
        size: impl Fn(u64) -> Option<(f64, String)>,
    ) -> Vec<(f64, String)> {
        let mut found: Vec<(f64, String)> = Vec::new();
        for records in self.by_id.values() {
            for r in records
                .iter()
                .filter(|r| r.name == "GLOBAL_UNIT_ASSIGNED_CONTEXT")
            {
                for unit in params(r).first().map(as_list).unwrap_or_default() {
                    if let Some(id) = as_ref(unit)
                        && self.record(id, kind).is_some()
                        && let Some(u) = size(id)
                        && !found.iter().any(|f| f.0 == u.0)
                    {
                        found.push(u);
                    }
                }
            }
        }
        found
    }

    /// Radians per angle unit of the file; 1 when none is named.
    fn angle_unit(&self, notes: &mut Vec<String>) -> f64 {
        let found = self.assigned_units("PLANE_ANGLE_UNIT", |id| self.unit_radians(id, 0));
        if found.len() > 1 {
            let names: Vec<&str> = found.iter().map(|f| f.1.as_str()).collect();
            notes.push(format!(
                "the file uses several angle units ({}); the first is used for all",
                names.join(", ")
            ));
        }
        found.first().map_or(1.0, |f| f.0)
    }

    fn unit_radians(&self, id: u64, depth: usize) -> Option<(f64, String)> {
        if depth > 8 {
            return None;
        }
        if let Some(si) = self.record(id, "SI_UNIT") {
            let radian = matches!(
                params(si),
                [Parameter::NotProvided, Parameter::Enumeration(name)] if name == "RADIAN"
            );
            return radian.then(|| (1.0, "radian".into()));
        }
        self.converted_unit(id, "PLANE_ANGLE_MEASURE_WITH_UNIT", |base| {
            self.unit_radians(base, depth + 1)
        })
    }

    /// The size and name of a `CONVERSION_BASED_UNIT`, a number of another unit, whose size
    /// `base` gives.
    fn converted_unit(
        &self,
        id: u64,
        measure_name: &str,
        base: impl Fn(u64) -> Option<(f64, String)>,
    ) -> Option<(f64, String)> {
        let p = params(self.record(id, "CONVERSION_BASED_UNIT")?);
        let label = match p.first() {
            Some(Parameter::String(s)) => s.to_lowercase(),
            _ => "unit".into(),
        };
        let measure = as_ref(p.get(1)?)?;
        let m = self
            .record(measure, measure_name)
            .or_else(|| self.record(measure, "MEASURE_WITH_UNIT"))?;
        let mp = params(m);
        let size = as_real(mp.first()?)? * base(as_ref(mp.get(1)?)?)?.0;
        (size.is_finite() && size > 0.0).then_some((size, label))
    }

    /// Millimetres per length unit of the file, and the unit's name; millimetres when none is
    /// named.
    fn length_unit(&self, notes: &mut Vec<String>) -> (f64, String) {
        let mut found = self.assigned_units("LENGTH_UNIT", |id| self.unit_mm(id, 0));
        match found.len() {
            0 => {
                notes.push("the file names no length unit; millimetres assumed".into());
                (1.0, "millimetre".into())
            }
            1 => found.remove(0),
            _ => {
                let names: Vec<&str> = found.iter().map(|f| f.1.as_str()).collect();
                notes.push(format!(
                    "the file uses several length units ({}); the first is used for all",
                    names.join(", ")
                ));
                found.remove(0)
            }
        }
    }

    fn unit_mm(&self, id: u64, depth: usize) -> Option<(f64, String)> {
        if depth > 8 {
            return None;
        }
        if let Some(si) = self.record(id, "SI_UNIT") {
            let p = params(si);
            let name = match p.get(1)? {
                Parameter::Enumeration(n) => n.as_str(),
                _ => return None,
            };
            if name != "METRE" {
                return None;
            }
            let (factor, word) = match p.first() {
                Some(Parameter::Enumeration(prefix)) => match prefix.as_str() {
                    "MILLI" => (1.0, "millimetre"),
                    "CENTI" => (10.0, "centimetre"),
                    "DECI" => (100.0, "decimetre"),
                    "KILO" => (1e6, "kilometre"),
                    "MICRO" => (1e-3, "micrometre"),
                    "NANO" => (1e-6, "nanometre"),
                    _ => return None,
                },
                _ => (1000.0, "metre"),
            };
            return Some((factor, word.into()));
        }
        self.converted_unit(id, "LENGTH_MEASURE_WITH_UNIT", |base| {
            self.unit_mm(base, depth + 1)
        })
    }

    /// Every closed and open shell, with which are solids' voids.
    fn shell_kinds(&self) -> BTreeMap<u64, ShellKind> {
        let mut kinds: BTreeMap<u64, ShellKind> = BTreeMap::new();
        for (&id, records) in &self.by_id {
            if let [r] = records.as_slice() {
                match r.name.as_str() {
                    "CLOSED_SHELL" => kinds.entry(id).or_default().closed = true,
                    "OPEN_SHELL" => {
                        kinds.entry(id).or_default();
                    }
                    _ => {}
                }
            }
        }
        for records in self.by_id.values() {
            for r in records.iter().filter(|r| r.name == "BREP_WITH_VOIDS") {
                let p = params(r);
                let Some(outer) = p.get(1).and_then(as_ref) else {
                    continue;
                };
                for v in p.get(2).map(as_list).unwrap_or_default() {
                    // An ORIENTED_CLOSED_SHELL('', *, #shell, .F.) around the void's shell.
                    let Some(ocs) = as_ref(v) else { continue };
                    let oriented = self.record(ocs, "ORIENTED_CLOSED_SHELL").map(params);
                    let inner = oriented
                        .and_then(|o| o.get(2).and_then(as_ref))
                        .unwrap_or(ocs);
                    let turned = oriented.is_some_and(
                        |o| matches!(o.get(3), Some(Parameter::Enumeration(e)) if e == "F"),
                    );
                    if inner != outer && kinds.contains_key(&inner) && kinds.contains_key(&outer) {
                        kinds
                            .get_mut(&outer)
                            .expect("checked")
                            .voids
                            .push((inner, turned));
                        kinds.get_mut(&inner).expect("checked").void_of = Some(outer);
                    }
                }
            }
        }
        kinds
    }

    /// The frame an `AXIS2_PLACEMENT_3D` stands for, as a matrix from local to parent coordinates.
    fn placement(&self, id: u64) -> Option<Matrix4> {
        let r = self.simple(id).filter(|r| r.name == "AXIS2_PLACEMENT_3D")?;
        let p = params(r);
        let loc = self.point(as_ref(p.get(1)?)?)?;
        let dir = |k: usize| -> Option<Vector3> {
            let d = self
                .simple(as_ref(p.get(k)?)?)
                .filter(|r| r.name == "DIRECTION")?;
            let c = as_list(params(d).get(1)?);
            let v = Vector3::new(
                as_real(c.first()?)?,
                as_real(c.get(1)?)?,
                c.get(2).and_then(as_real).unwrap_or(0.0),
            );
            (v.magnitude() > 0.0).then(|| v.normalize())
        };
        let z = dir(2).unwrap_or(Vector3::unit_z());
        let xr = dir(3).unwrap_or_else(|| {
            if z.x.abs() < 0.9 {
                Vector3::unit_x()
            } else {
                Vector3::unit_y()
            }
        });
        let x = xr - z * xr.dot(z);
        if x.magnitude() < 1e-12 {
            return None;
        }
        let x = x.normalize();
        let y = z.cross(x);
        Some(Matrix4::from_cols(
            x.extend(0.0),
            y.extend(0.0),
            z.extend(0.0),
            Vector4::new(loc.x, loc.y, loc.z, 1.0),
        ))
    }

    /// The map from a placement `from` to a placement `to`: `to * from⁻¹`.
    fn placement_map(&self, from: u64, to: u64) -> Option<Matrix4> {
        let a = self.placement(from)?;
        let b = self.placement(to)?;
        Some(b * a.inverse_transform()?)
    }

    /// Where each shell's solid stands in the assembly: one matrix per instance, from the
    /// shell's own coordinates to the file's top-level ones. Shells outside any assembly get the
    /// identity once.
    fn instances(
        &self,
        shells: &BTreeSet<u64>,
        notes: &mut Vec<String>,
    ) -> BTreeMap<u64, Vec<Matrix4>> {
        let identity = Matrix4::from_scale(1.0);
        // Representations and the items they hold.
        let mut items: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
        for (&id, records) in &self.by_id {
            for r in records {
                let p = params(r);
                let is_rep = r.name == "REPRESENTATION"
                    || (r.name.ends_with("_REPRESENTATION") && r.name.contains("SHAPE"));
                if is_rep && p.len() == 3 {
                    items.insert(id, as_list(&p[1]).iter().filter_map(as_ref).collect());
                }
            }
        }
        // Representations that stand for the same frame (no transform between them).
        let mut parent: BTreeMap<u64, u64> = items.keys().map(|&k| (k, k)).collect();
        fn find(parent: &mut BTreeMap<u64, u64>, x: u64) -> u64 {
            let mut root = x;
            while let Some(&p) = parent.get(&root) {
                if p == root {
                    break;
                }
                root = p;
            }
            parent.insert(x, root);
            root
        }
        // Placed children: (parent rep, child rep, child-to-parent matrix).
        let mut placed: Vec<(u64, u64, Matrix4)> = Vec::new();
        let mut unsupported = 0usize;
        for records in self.by_id.values() {
            let rel = records.iter().find(|r| {
                r.name == "REPRESENTATION_RELATIONSHIP"
                    || r.name == "SHAPE_REPRESENTATION_RELATIONSHIP"
            });
            let with = records
                .iter()
                .find(|r| r.name == "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION");
            if let Some(rel) = rel {
                let p = params(rel);
                let (Some(r1), Some(r2)) = (p.get(2).and_then(as_ref), p.get(3).and_then(as_ref))
                else {
                    continue;
                };
                match with {
                    None => {
                        if parent.contains_key(&r1) && parent.contains_key(&r2) {
                            let (a, b) = (find(&mut parent, r1), find(&mut parent, r2));
                            parent.insert(a, b);
                        }
                    }
                    Some(w) => {
                        let m = params(w)
                            .first()
                            .and_then(as_ref)
                            .and_then(|t| self.record(t, "ITEM_DEFINED_TRANSFORMATION"))
                            .and_then(|idt| {
                                let ip = params(idt);
                                self.placement_map(as_ref(ip.get(2)?)?, as_ref(ip.get(3)?)?)
                            });
                        match m {
                            Some(m) => placed.push((r2, r1, m)),
                            None => unsupported += 1,
                        }
                    }
                }
            }
        }
        for (&rep, its) in &items {
            for &it in its {
                let Some(mi) = self.record(it, "MAPPED_ITEM") else {
                    continue;
                };
                let mp = params(mi);
                let target = mp.get(2).and_then(as_ref);
                let map = mp
                    .get(1)
                    .and_then(as_ref)
                    .and_then(|m| self.record(m, "REPRESENTATION_MAP"));
                let (Some(target), Some(map)) = (target, map) else {
                    continue;
                };
                let rp = params(map);
                let (Some(origin), Some(child)) =
                    (rp.first().and_then(as_ref), rp.get(1).and_then(as_ref))
                else {
                    continue;
                };
                match self.placement_map(origin, target) {
                    Some(m) => placed.push((rep, child, m)),
                    None => unsupported += 1,
                }
            }
        }
        if unsupported > 0 {
            notes.push(format!("{unsupported} assembly placements use transforms other than axis placements and were left out"));
        }
        // Frame groups and the placed edges between them.
        let keys: Vec<u64> = parent.keys().copied().collect();
        let group: BTreeMap<u64, u64> = keys.iter().map(|&k| (k, find(&mut parent, k))).collect();
        let mut children: BTreeMap<u64, Vec<(u64, Matrix4)>> = BTreeMap::new();
        let mut is_child: BTreeSet<u64> = BTreeSet::new();
        for (p, c, m) in placed {
            let (Some(&gp), Some(&gc)) = (group.get(&p), group.get(&c)) else {
                continue;
            };
            if gp != gc {
                children.entry(gp).or_default().push((gc, m));
                is_child.insert(gc);
            }
        }
        // Each shell's group: the representation whose items reach its solid.
        let mut shell_group: BTreeMap<u64, u64> = BTreeMap::new();
        for (&rep, its) in &items {
            for &it in its {
                for shell in self.item_shells(it) {
                    if shells.contains(&shell) {
                        shell_group.entry(shell).or_insert(group[&rep]);
                    }
                }
            }
        }
        // Walk down from every top group, collecting each group's world matrices.
        const MAX_INSTANCES: usize = 10_000;
        let mut world: BTreeMap<u64, Vec<Matrix4>> = BTreeMap::new();
        let mut stack: Vec<(u64, Matrix4, usize)> = group
            .values()
            .copied()
            .collect::<BTreeSet<_>>()
            .into_iter()
            .filter(|g| !is_child.contains(g))
            .map(|g| (g, identity, 0))
            .collect();
        let mut count = 0usize;
        let mut capped = false;
        while let Some((g, m, depth)) = stack.pop() {
            count += 1;
            if count > MAX_INSTANCES || depth > 64 {
                capped = true;
                break;
            }
            world.entry(g).or_default().push(m);
            for &(c, cm) in children.get(&g).map(Vec::as_slice).unwrap_or_default() {
                stack.push((c, m * cm, depth + 1));
            }
        }
        if capped {
            notes.push(format!("the assembly has more than {MAX_INSTANCES} placed parts (or nests deeper than 64); the rest were left out"));
        }
        shells
            .iter()
            .map(|&s| {
                let ms = shell_group
                    .get(&s)
                    .and_then(|g| world.get(g))
                    .cloned()
                    .unwrap_or_else(|| vec![identity]);
                (s, ms)
            })
            .collect()
    }

    /// The shells a representation item (a solid or surface model) is made of.
    fn item_shells(&self, item: u64) -> Vec<u64> {
        let Some(r) = self.simple(item) else {
            return Vec::new();
        };
        let p = params(r);
        match r.name.as_str() {
            "MANIFOLD_SOLID_BREP" | "FACETED_BREP" | "BREP_WITH_VOIDS" => {
                p.get(1).and_then(as_ref).into_iter().collect()
            }
            "SHELL_BASED_SURFACE_MODEL" => p
                .get(1)
                .map(|l| as_list(l).iter().filter_map(as_ref).collect())
                .unwrap_or_default(),
            _ => Vec::new(),
        }
    }

    fn shell_faces(&self, shell: u64) -> Vec<u64> {
        self.simple(shell)
            .and_then(|r| params(r).get(1))
            .map(|faces| as_list(faces).iter().filter_map(as_ref).collect())
            .unwrap_or_default()
    }

    /// True when the shell's faces are bounded by `POLY_LOOP`s (a faceted B-Rep).
    fn is_faceted_shell(&self, shell: u64) -> bool {
        self.shell_faces(shell).iter().any(|&f| {
            self.face_loops(f)
                .iter()
                .any(|&(lp, _)| self.simple(lp).is_some_and(|r| r.name == "POLY_LOOP"))
        })
    }

    /// The loops of a face (`FACE`, `ADVANCED_FACE`, `FACE_SURFACE`), with each bound's orientation.
    fn face_loops(&self, face: u64) -> Vec<(u64, bool)> {
        let Some(r) = self.simple(face) else {
            return Vec::new();
        };
        let Some(bounds) = params(r).get(1) else {
            return Vec::new();
        };
        as_list(bounds)
            .iter()
            .filter_map(as_ref)
            .filter_map(|b| {
                let br = self.simple(b)?;
                if br.name != "FACE_OUTER_BOUND" && br.name != "FACE_BOUND" {
                    return None;
                }
                let p = params(br);
                let lp = as_ref(p.get(1)?)?;
                let orient = !matches!(p.get(2), Some(Parameter::Enumeration(e)) if e == "F");
                Some((lp, orient))
            })
            .collect()
    }

    fn point(&self, id: u64) -> Option<DVec3> {
        let r = self.simple(id).filter(|r| r.name == "CARTESIAN_POINT")?;
        let c = as_list(params(r).get(1)?);
        let x = as_real(c.first()?)?;
        let y = as_real(c.get(1)?)?;
        let z = c.get(2).and_then(as_real).unwrap_or(0.0);
        let p = DVec3::new(x, y, z);
        p.is_finite().then_some(p)
    }

    /// A faceted shell as a triangle mesh, and how many faces were skipped.
    fn faceted_mesh(&self, shell: u64, factor: f64) -> Result<(Mesh, usize)> {
        let mut index: BTreeMap<u64, u32> = BTreeMap::new();
        let mut vertices: Vec<DVec3> = Vec::new();
        let mut faces: Vec<[u32; 3]> = Vec::new();
        let mut skipped = 0;
        for face in self.shell_faces(shell) {
            let loops = self.face_loops(face);
            let [(lp, orient)] = loops.as_slice() else {
                skipped += 1;
                continue;
            };
            let Some(lr) = self.simple(*lp).filter(|r| r.name == "POLY_LOOP") else {
                skipped += 1;
                continue;
            };
            let mut ids: Vec<u32> = Vec::new();
            for pid in params(lr)
                .get(1)
                .map(as_list)
                .unwrap_or_default()
                .iter()
                .filter_map(as_ref)
            {
                let i = match index.get(&pid) {
                    Some(&i) => i,
                    None => {
                        let Some(p) = self.point(pid) else { continue };
                        let i =
                            u32::try_from(vertices.len()).map_err(|_| CoreError::VertexOverflow)?;
                        vertices.push(p * factor);
                        index.insert(pid, i);
                        i
                    }
                };
                if ids.last() != Some(&i) {
                    ids.push(i);
                }
            }
            if ids.len() > 1 && ids.first() == ids.last() {
                ids.pop();
            }
            if ids.len() < 3 {
                skipped += 1;
                continue;
            }
            if !orient {
                ids.reverse();
            }
            let pts: Vec<DVec3> = ids.iter().map(|&i| vertices[i as usize]).collect();
            faces.extend(
                triangulate_polygon(&pts)
                    .into_iter()
                    .map(|[a, b, c]| [ids[a], ids[b], ids[c]]),
            );
        }
        Ok((Mesh::new(vertices, faces)?, skipped))
    }
}

// ------------------------------------------------------------------------------------------------
// Rebuilding a truck-stepio shell in Locust's kernel.
// ------------------------------------------------------------------------------------------------

enum Imported {
    /// The solid (once per placed copy), and how many curves were fitted rather than converted exactly.
    Solid(Vec<Brep>, usize),
    /// A mesh (once per placed copy), and why it is not a solid (`None` for an open shell, which
    /// is never a solid).
    Mesh(Vec<Mesh>, Option<String>),
}

fn transform_mesh(mesh: &Mesh, m: &Matrix4) -> Result<Mesh> {
    let vertices = mesh
        .vertices()
        .iter()
        .map(|v| {
            let p = m.transform_point(Point3::new(v.x, v.y, v.z));
            DVec3::new(p.x, p.y, p.z)
        })
        .collect();
    Mesh::new(vertices, mesh.faces().to_vec())
}

type StepShell = CompressedShell<Point3, StepCurve, StepSurface>;
type KernelShell = CompressedShell<Point3, Curve, Surface>;

fn import_shell(
    table: &Table,
    shell: &ShellHolder,
    voids: &[(&ShellHolder, bool)],
    closed: bool,
    factor: f64,
    placements: &[Matrix4],
    solids_only: bool,
) -> Result<Imported> {
    let maps: Vec<Matrix4> = placements
        .iter()
        .map(|m| Matrix4::from_scale(factor) * m)
        .collect();
    let meshes = |mesh: Mesh| -> Result<Vec<Mesh>> {
        maps.iter().map(|m| transform_mesh(&mesh, m)).collect()
    };
    let read = |s: &ShellHolder| -> Result<StepShell> {
        let cs = table.to_compressed_shell(s).map_err(|e| {
            CoreError::InvalidParameter(format!("its faces could not be read: {e}"))
        })?;
        Ok(agree_on_directions(split_closed_edges(trim_edges(
            keep_to_domains(cs),
        ))))
    };
    let outer = read(shell)?;
    let mut shells = vec![outer.clone()];
    for &(void, turned) in voids {
        let mut void = read(void)?;
        if turned {
            void.faces
                .iter_mut()
                .for_each(|f| f.orientation = !f.orientation);
        }
        shells.push(void);
    }
    if outer.faces.is_empty() {
        return Err(CoreError::InvalidParameter(
            "none of its faces could be read".into(),
        ));
    }
    let lost = shell.cfs_faces.len().saturating_sub(outer.faces.len());
    let left_out = |dropped: usize| {
        if dropped > 0 {
            format!("; {dropped} faces could not be meshed and are left out, so the mesh has holes")
        } else {
            String::new()
        }
    };
    if !closed {
        let (mesh, dropped) = tessellate_step_shell(&outer, 1.0)?;
        if mesh.faces().is_empty() {
            return Err(CoreError::InvalidParameter(
                "its faces could not be meshed".into(),
            ));
        }
        let why = (dropped > 0).then(|| format!("an open surface{}", left_out(dropped)));
        return Ok(Imported::Mesh(meshes(mesh)?, why));
    }
    let why_mesh = |why: String| -> Result<Imported> {
        if solids_only {
            return Err(CoreError::InvalidParameter(why));
        }
        let meshed = shells
            .iter()
            .map(|s| tessellate_step_shell(s, 1.0))
            .collect::<Result<Vec<_>>>()
            .and_then(|parts| {
                let meshes: Vec<&Mesh> = parts.iter().map(|(mesh, _)| mesh).collect();
                let dropped = parts.iter().map(|(_, dropped)| dropped).sum::<usize>();
                Ok((Mesh::merge(&meshes)?, dropped))
            });
        let (mesh, dropped) = meshed.map_err(|e| {
            CoreError::InvalidParameter(format!(
                "it is not an exact solid ({why}) and could not be meshed ({e})"
            ))
        })?;
        if mesh.faces().is_empty() {
            return Err(CoreError::InvalidParameter(format!(
                "it is not an exact solid ({why}) and meshed into no triangles"
            )));
        }
        Ok(Imported::Mesh(
            meshes(mesh)?,
            Some(format!("{why}{}", left_out(dropped))),
        ))
    };
    // Every copy's corners, where they end up: past what doubles hold, nothing can be made; past
    // what the CAD kernel works to, the shell is meshed instead.
    let size_marks = [outer.vertices.clone(), whole_face_points(&outer)].concat();
    let corners = |m: &Matrix4| -> (DVec3, DVec3) {
        size_marks
            .iter()
            .map(|p| m.transform_point(*p))
            .map(|p| DVec3::new(p.x, p.y, p.z))
            .fold(
                (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
                |(lo, hi), p| (lo.min(p), hi.max(p)),
            )
    };
    let mut too_big = None;
    for m in maps.iter().filter(|_| !size_marks.is_empty()) {
        let (lo, hi) = corners(m);
        if !(lo.is_finite() && hi.is_finite()) || (hi - lo).length() > f64::MAX / 4.0 {
            return Err(CoreError::InvalidParameter(
                "its coordinates are too large to hold after scaling".into(),
            ));
        }
        let far = lo.abs().max(hi.abs()).max_element();
        let size = (hi - lo).max_element();
        if far > crate::brep::MAX_BREP_COORD || size > 2.0 * crate::brep::MAX_BREP_SIZE {
            too_big = Some(format!(
                "it spans {size:.3e} mm and reaches {far:.3e} mm from the origin, more than B-Rep solids support ({:e} across, {:e} from the origin)",
                2.0 * crate::brep::MAX_BREP_SIZE,
                crate::brep::MAX_BREP_COORD
            ));
        }
    }
    if lost > 0 {
        return why_mesh(format!(
            "{lost} of its {} faces use geometry that could not be read",
            shell.cfs_faces.len()
        ));
    }
    if let Some(why) = too_big {
        return why_mesh(why);
    }
    if voids.is_empty()
        && let Some(face) = edgeless_face(&outer)
        && let Some(breps) = maps
            .iter()
            .map(|m| Some(whole_sphere(&face.surface, m)?.0))
            .collect::<Option<Vec<_>>>()
    {
        return Ok(Imported::Solid(breps, 0));
    }
    let mut approximated = 0;
    let mut boundaries = Vec::new();
    for s in &shells {
        // Where the kernel fails on a shell, there is still its mesh.
        let exact = catch_unwind(AssertUnwindSafe(|| exact_shell(s)))
            .unwrap_or_else(|_| Err("the CAD kernel failed on it".into()));
        match exact {
            Ok((ks, approx)) => {
                approximated += approx;
                boundaries.push(ks);
            }
            Err(e) => return why_mesh(e),
        }
    }
    let solid = match Solid::extract(CompressedSolid { boundaries }) {
        Ok(s) => s,
        Err(e) => return why_mesh(format!("its faces don't close into a solid: {e}")),
    };
    let mut breps = Vec::with_capacity(maps.len());
    let mut flipped = false;
    for (k, m) in maps.iter().enumerate() {
        let brep = Brep::from_solid(truck_modeling::builder::transformed(&solid, *m));
        if k == 0 {
            // Copies are moved rigidly, so the first one speaks for all.
            match brep.check_imported() {
                Ok(f) => flipped = f,
                Err(e) => return why_mesh(e),
            }
        }
        breps.push(if flipped { brep.inverted() } else { brep });
    }
    Ok(Imported::Solid(breps, approximated))
}

/// The shell with its splines cut to the range they are defined on. The knots of a periodic
/// spline run on past both ends of it, where truck would evaluate the formula all the same.
fn keep_to_domains(mut cs: StepShell) -> StepShell {
    for e in &mut cs.edges {
        match &mut e.curve {
            StepCurve::BSplineCurve(b) => *b = in_domain(b.clone()),
            StepCurve::NurbsCurve(n) => {
                *n = NurbsCurve::new(in_domain(n.non_rationalized().clone()));
            }
            _ => {}
        }
    }
    for f in &mut cs.faces {
        match &mut f.surface {
            StepSurface::BSplineSurface(b) => {
                let knots = [(b.uknot_vec(), b.udegree()), (b.vknot_vec(), b.vdegree())];
                let cuts = [BSplineSurface::ucut, BSplineSurface::vcut];
                **b = surface_in_domain(b.as_ref().clone(), knots, cuts);
            }
            StepSurface::NurbsSurface(n) => {
                let knots = [(n.uknot_vec(), n.udegree()), (n.vknot_vec(), n.vdegree())];
                let cuts = [NurbsSurface::ucut, NurbsSurface::vcut];
                **n = surface_in_domain(n.as_ref().clone(), knots, cuts);
            }
            _ => {}
        }
    }
    cs
}

/// Where a spline's knots start to define it and where they stop, if they run on past there.
fn domain(knots: &KnotVec, degree: usize) -> (Option<f64>, Option<f64>) {
    let last = knots.len() - 1;
    let (from, to) = (knots[degree], knots[last - degree]);
    if from >= to {
        // Too few points for the degree: it is defined nowhere, and there is nothing to keep.
        return (None, None);
    }
    (
        (knots[0] < from).then_some(from),
        (to < knots[last]).then_some(to),
    )
}

fn in_domain<P>(mut curve: BSplineCurve<P>) -> BSplineCurve<P>
where
    BSplineCurve<P>: Cut,
{
    let (from, to) = domain(curve.knot_vec(), curve.degree());
    if let Some(t) = from {
        curve = curve.cut(t);
    }
    if let Some(t) = to {
        let _ = curve.cut(t);
    }
    curve
}

/// [`in_domain`] both ways across a surface, given its knots and degree each way and how to cut it.
fn surface_in_domain<S>(
    mut surface: S,
    knots: [(&KnotVec, usize); 2],
    cuts: [fn(&mut S, f64) -> S; 2],
) -> S {
    for ((knots, degree), cut) in knots.into_iter().zip(cuts) {
        let (from, to) = domain(knots, degree);
        if let Some(t) = from {
            surface = cut(&mut surface, t);
        }
        if let Some(t) = to {
            let _ = cut(&mut surface, t);
        }
    }
    surface
}

/// The shell with its curves ending at their edges' vertices. Truck's reader leaves splines whole,
/// mixes up a hyperbola's parameters when it trims one, so that the edge can run far past its
/// end, and reads a parabola as a hyperbola of the same placement.
fn trim_edges(mut cs: StepShell) -> StepShell {
    for e in &mut cs.edges {
        let [p, q] = [e.vertices.0, e.vertices.1].map(|v| cs.vertices[v]);
        let line = StepCurve::Line(Line(p, q));
        let read = match &e.curve {
            StepCurve::Conic(Conic3D::Hyperbola(read)) => read,
            StepCurve::BSplineCurve(b) => {
                e.curve = trim(b.clone(), p, q, join).map_or(line, StepCurve::BSplineCurve);
                continue;
            }
            StepCurve::NurbsCurve(n) => {
                e.curve = trim(n.clone(), p, q, join_rational).map_or(line, StepCurve::NurbsCurve);
                continue;
            }
            StepCurve::Polyline(pl) if pl.len() > 1 => {
                let spline = polyline_bspline(&pl.iter().copied().collect::<Vec<_>>());
                e.curve = trim(spline, p, q, join).map_or(line, StepCurve::BSplineCurve);
                continue;
            }
            _ => continue,
        };
        let placed = *read.transform();
        let Some(back) = placed.invert() else {
            continue;
        };
        let ends = [p, q].map(|p| back.transform_point(p));
        // The unit hyperbola is (cosh t, sinh t) and the unit parabola (t², 2t).
        let off = |x_at: fn(f64) -> f64| ends.iter().map(|p| (p.x - x_at(p.y)).abs()).sum::<f64>();
        let conic = if off(|y| y.hypot(1.0)) <= off(|y| y * y / 4.0) {
            let range = ends.map(|p| p.y.asinh());
            Conic3D::Hyperbola(placed_arc(UnitHyperbola::new(), range, placed))
        } else {
            let range = ends.map(|p| p.y / 2.0);
            Conic3D::Parabola(placed_arc(UnitParabola::new(), range, placed))
        };
        e.curve = StepCurve::Conic(conic);
    }
    cs
}

/// How far, in mm, a solid's edges lie off the surfaces they bound, when that is more than the
/// finest meshes in use would show.
fn loose_edges(brep: &Brep) -> Option<f64> {
    let limit = (brep.vertex_diagonal() * 1e-4).min(1e-3);
    let mut widest = 0.0f64;
    for face in brep
        .solid()
        .boundaries()
        .iter()
        .flat_map(|shell| shell.face_iter())
    {
        let surface = face.surface();
        let mut hint = None;
        for edge in face.edge_iter() {
            let curve = edge.curve();
            let (t0, t1) = curve.range_tuple();
            for k in 0..=EDGE_SAMPLES {
                let part = k as f64 / EDGE_SAMPLES as f64;
                let part = if edge.orientation() { part } else { 1.0 - part };
                let p = curve.subs(t0 + (t1 - t0) * part);
                let from = |start: Option<(f64, f64)>| {
                    let at = search_nearest_parameter(&surface, p, start, 100)?;
                    Some((at, surface.subs(at.0, at.1).distance(p)))
                };
                // From a poor start the search can end on another part of the surface.
                let found = from(hint).filter(|found| found.1 <= limit);
                if let Some((at, off)) = found.or_else(|| {
                    let both = [from(hint), from(None)].into_iter().flatten();
                    both.min_by(|a, b| a.1.total_cmp(&b.1))
                }) {
                    hint = Some(at);
                    widest = widest.max(off);
                }
            }
        }
    }
    (widest > limit).then_some(widest)
}

/// The part of a unit curve from one parameter to another, either way along it, moved into place.
fn placed_arc<C>(
    unit: C,
    [from, to]: [f64; 2],
    placed: Matrix4,
) -> Processor<TrimmedCurve<C>, Matrix4>
where
    C: ParametricCurve<Point = Point3, Vector = Vector3>,
{
    let arc = TrimmedCurve::new(unit, (from.min(to), from.max(to)));
    let mut arc = Processor::new(arc).transformed(placed);
    if from > to {
        arc.invert();
    }
    arc
}

/// The shell with every edge that starts and ends at one vertex (a full circle, a closed
/// spline) split in two at its middle: the kernel's edges join two different vertices.
fn split_closed_edges(mut cs: StepShell) -> StepShell {
    let closed: Vec<usize> = (0..cs.edges.len())
        .filter(|&i| cs.edges[i].vertices.0 == cs.edges[i].vertices.1)
        .collect();
    let mut halves: Vec<Option<usize>> = vec![None; cs.edges.len()];
    for i in closed {
        let a = cs.edges[i].vertices.0;
        let (t0, t1) = cs.edges[i].curve.range_tuple();
        let tm = 0.5 * (t0 + t1);
        let mid = cs.edges[i].curve.subs(tm);
        let m = cs.vertices.len();
        cs.vertices.push(mid);
        let second = cs.edges[i].curve.cut(tm);
        cs.edges[i].vertices = (a, m);
        cs.edges.push(CompressedEdge {
            vertices: (m, a),
            curve: second,
        });
        halves[i] = Some(cs.edges.len() - 1);
    }
    if halves.iter().all(Option::is_none) {
        return cs;
    }
    for face in &mut cs.faces {
        for boundary in &mut face.boundaries {
            let old = std::mem::take(boundary);
            for e in old {
                match halves.get(e.index).copied().flatten() {
                    None => boundary.push(e),
                    Some(j) if e.orientation => {
                        boundary.push(e);
                        boundary.push(CompressedEdgeIndex {
                            index: j,
                            orientation: true,
                        });
                    }
                    Some(j) => {
                        boundary.push(CompressedEdgeIndex {
                            index: j,
                            orientation: false,
                        });
                        boundary.push(e);
                    }
                }
            }
        }
    }
    cs
}

/// The shell with every edge passed once each way, as a closed shell's edges are. OpenCascade
/// writes the loops of some faces (a rounded circular edge, on a torus whose axes it had to turn
/// into a right-handed set) the wrong way round; where faces disagree, the fewer are reversed.
/// A shell that can't be settled is left as it is.
fn agree_on_directions(mut cs: StepShell) -> StepShell {
    let mut passes: BTreeMap<usize, Vec<(usize, bool)>> = BTreeMap::new();
    for (f, face) in cs.faces.iter().enumerate() {
        for e in face.boundaries.iter().flatten() {
            let way = e.orientation == face.orientation;
            passes.entry(e.index).or_default().push((f, way));
        }
    }
    // The faces each face meets, and whether the two disagree there.
    let mut meets: Vec<Vec<(usize, bool)>> = vec![Vec::new(); cs.faces.len()];
    for at in passes.values() {
        if let [(f, a), (g, b)] = at[..]
            && f != g
        {
            meets[f].push((g, a == b));
            meets[g].push((f, a == b));
        }
    }
    if !meets.iter().flatten().any(|&(_, disagree)| disagree) {
        return cs;
    }
    let mut reversed: Vec<Option<bool>> = vec![None; cs.faces.len()];
    for start in 0..cs.faces.len() {
        if reversed[start].is_some() {
            continue;
        }
        reversed[start] = Some(false);
        let mut group = vec![start];
        let mut next = 0;
        while let Some(&f) = group.get(next) {
            next += 1;
            for &(g, disagree) in &meets[f] {
                let want = reversed[f].map(|r| r != disagree);
                if reversed[g].is_none() {
                    reversed[g] = want;
                    group.push(g);
                } else if reversed[g] != want {
                    return cs;
                }
            }
        }
        let count = group.iter().filter(|&&f| reversed[f] == Some(true)).count();
        if 2 * count > group.len() {
            for f in group {
                reversed[f] = reversed[f].map(|r| !r);
            }
        }
    }
    for (face, _) in cs
        .faces
        .iter_mut()
        .zip(&reversed)
        .filter(|(_, r)| **r == Some(true))
    {
        for lp in &mut face.boundaries {
            lp.reverse();
            lp.iter_mut().for_each(|e| e.orientation = !e.orientation);
        }
    }
    cs
}

/// The one face of a shell that has no edges.
fn edgeless_face(shell: &StepShell) -> Option<&CompressedFace<StepSurface>> {
    match shell.faces.as_slice() {
        [face] if face.boundaries.iter().all(Vec::is_empty) => Some(face),
        _ => None,
    }
}

/// A closed shell with curves and surfaces of the kernel's kinds, and how many edges had to be
/// approximated.
fn exact_shell(shell: &StepShell) -> std::result::Result<(KernelShell, usize), String> {
    if let Some(face) = edgeless_face(shell)
        && let Some((ball, surface_faces_out)) = whole_sphere(&face.surface, &Matrix4::identity())
    {
        let origin = ball.origin();
        let move_back = Matrix4::from_translation(Vector3::new(origin.x, origin.y, origin.z));
        let mut ball = truck_modeling::builder::transformed(ball.solid(), move_back);
        if face.orientation != surface_faces_out {
            ball.not();
        }
        return Ok((ball.boundaries()[0].compress(), 0));
    }
    let whole_ring = edgeless_face(shell).is_some_and(|face| match &face.surface {
        StepSurface::ElementarySurface(e) => {
            matches!(e.as_ref(), ElementarySurface::ToroidalSurface(_))
        }
        // Cut into patches if it closes on itself, and refused then if it doesn't.
        surface => is_spline(surface),
    });
    let edgeless = |f: &CompressedFace<StepSurface>| f.boundaries.iter().all(Vec::is_empty);
    if !whole_ring && shell.faces.iter().any(edgeless) {
        return Err(
            "a face has no edges (a whole closed surface other than a sphere or a torus)".into(),
        );
    }
    let (rebuilt, approximated) = rebuild_shell(shell)?;
    let split = round_faces::split_round_faces(rebuilt)?;
    let mut parted = part_touching_corners(reframe_revolved_faces(split));
    for face in &mut parted.faces {
        face.surface = crate::brep::flat_turn_as_plane(&face.surface);
    }
    Ok((parted, approximated))
}

fn is_spline(surface: &StepSurface) -> bool {
    matches!(
        surface,
        StepSurface::BSplineSurface(_) | StepSurface::NurbsSurface(_)
    )
}

/// Where a solid touches itself at one point, a file has one vertex for both sides, which truck
/// refuses; here each side gets a vertex of its own in the same place.
fn part_touching_corners(mut ks: KernelShell) -> KernelShell {
    // The edges that follow one another round each vertex, joined into groups.
    let mut groups: BTreeMap<usize, Vec<BTreeSet<usize>>> = BTreeMap::new();
    for lp in ks.faces.iter().flat_map(|f| &f.boundaries) {
        for (k, e) in lp.iter().enumerate() {
            let (a, b) = ks.edges[e.index].vertices;
            let at = groups.entry(if e.orientation { b } else { a }).or_default();
            let mut joined = BTreeSet::from([e.index, lp[(k + 1) % lp.len()].index]);
            at.retain(|g| {
                let apart = g.is_disjoint(&joined);
                if !apart {
                    joined.extend(g);
                }
                apart
            });
            at.push(joined);
        }
    }
    for (v, at) in groups {
        for group in at.iter().skip(1) {
            ks.vertices.push(ks.vertices[v]);
            let new = ks.vertices.len() - 1;
            for &e in group {
                let (a, b) = &mut ks.edges[e].vertices;
                *(if *a == v { a } else { b }) = new;
            }
        }
    }
    ks
}

/// A mesh with its triangles facing the other way.
fn turned_over(mesh: &Mesh) -> Result<Mesh> {
    let faces = mesh.faces().iter().map(|&[a, b, c]| [a, c, b]).collect();
    Mesh::new(mesh.vertices().to_vec(), faces)
}

/// A face with no edges on a spherical surface (how CAD files write a whole sphere) as the
/// kernel's own sphere, and whether the file's surface faces out of it.
fn whole_sphere(surface: &StepSurface, map: &Matrix4) -> Option<(Brep, bool)> {
    let StepSurface::ElementarySurface(e) = surface else {
        return None;
    };
    let ElementarySurface::Sphere(sp) = e.as_ref() else {
        return None;
    };
    let sphere = sp.entity().0;
    let full = *map * *sp.transform();
    let c = full.transform_point(sphere.center());
    let r = full
        .transform_vector(Vector3::new(sphere.radius(), 0.0, 0.0))
        .magnitude();
    let ball = Brep::sphere(DVec3::new(c.x, c.y, c.z), r).ok()?;
    Some((ball, sp.orientation()))
}

/// Points on the faces that have no edges to tell their size: a whole ball or ring, at every
/// quarter turn of its surface's two angles, or a whole closed spline surface.
fn whole_face_points(cs: &StepShell) -> Vec<Point3> {
    let quarter = |k: i32| f64::from(k) * std::f64::consts::FRAC_PI_2;
    let points = |surface: &StepSurface| -> Vec<Point3> {
        match surface.try_range_tuple() {
            (Some((u0, u1)), Some((v0, v1))) if is_spline(surface) => (0..81)
                .map(|k| [k / 9, k % 9].map(|k| f64::from(k) / 8.0))
                .map(|[a, b]| surface.subs(u0 + (u1 - u0) * a, v0 + (v1 - v0) * b))
                .collect(),
            _ => (0..16)
                .map(|k| surface.subs(quarter(k / 4), quarter(k % 4)))
                .collect(),
        }
    };
    cs.faces
        .iter()
        .filter(|f| f.boundaries.iter().all(Vec::is_empty))
        .flat_map(|f| points(&f.surface))
        .collect()
}

/// A shell read from the file, meshed with its own geometry, face by face. A face whose mesh
/// strays far outside the box around the shell's edges (the mesher lost its way on it) is left
/// out, and so is a face that meshes into nothing; the second number counts them.
fn tessellate_step_shell(cs: &StepShell, factor: f64) -> Result<(Mesh, usize)> {
    let on_edges = cs.edges.iter().flat_map(|e| {
        let (t0, t1) = e.curve.range_tuple();
        (0..=8).map(move |k| e.curve.subs(t0 + (t1 - t0) * k as f64 / 8.0))
    });
    let size_points: Vec<DVec3> = on_edges
        .chain(whole_face_points(cs))
        .chain(cs.vertices.iter().copied())
        .map(|p| DVec3::new(p.x, p.y, p.z))
        .collect();
    let (lo, hi) = size_points.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(lo, hi), &p| (lo.min(p), hi.max(p)),
    );
    let diag = (hi - lo).length();
    let tol = if diag.is_finite() && diag > 0.0 {
        diag * 1e-3
    } else {
        1e-2
    };
    let has_edges = !cs.edges.is_empty() && diag.is_finite() && diag > 0.0;
    let (lo, hi) = (
        lo - DVec3::splat(diag * 0.25),
        hi + DVec3::splat(diag * 0.25),
    );
    let mut parts = Vec::new();
    let mut dropped = 0;
    for face in standalone_faces(cs) {
        let one: truck_topology::Shell<_, _, _> = vec![face].into();
        let poly = one.robust_triangulation(tol).to_polygon();
        let inside = poly.positions().iter().all(|p| {
            let p = DVec3::new(p.x, p.y, p.z);
            p.is_finite() && (!has_edges || (p.cmpge(lo).all() && p.cmple(hi).all()))
        });
        if poly.positions().is_empty() || !inside {
            dropped += 1;
            continue;
        }
        parts.push(polygon_mesh_to_mesh(&poly, factor)?);
    }
    let refs: Vec<&Mesh> = parts.iter().collect();
    let merged = if refs.is_empty() {
        Mesh::empty()
    } else {
        Mesh::merge(&refs)?
    };
    Ok((crate::import::weld_exact(&merged), dropped))
}

/// The shell's faces as truck topology, each standing alone, with a fresh vertex at every
/// corner of every loop. CAD files are full of loops that run along a seam twice, which truck
/// refuses as faces (and its mesher checks again in debug builds); with corners of their own
/// the loops are simple, and the meshes of neighbouring faces are joined again by position.
/// Closed edges must already be split ([`split_closed_edges`]).
fn standalone_faces<C: Clone + Invertible, S: Clone>(
    cs: &CompressedShell<Point3, C, S>,
) -> Vec<truck_topology::Face<Point3, C, S>> {
    use truck_topology::{Edge, Face, Vertex, Wire};
    cs.faces
        .iter()
        .map(|f| {
            let wires: Vec<Wire<Point3, C>> = f
                .boundaries
                .iter()
                .filter(|lp| !lp.is_empty())
                .map(|lp| {
                    let corners: Vec<Vertex<Point3>> = lp
                        .iter()
                        .map(|e| {
                            let (a, b) = cs.edges[e.index].vertices;
                            Vertex::new(cs.vertices[if e.orientation { a } else { b }])
                        })
                        .collect();
                    let n = corners.len();
                    lp.iter()
                        .enumerate()
                        .map(|(i, e)| {
                            let (from, to) = (&corners[i], &corners[(i + 1) % n]);
                            let curve = cs.edges[e.index].curve.clone();
                            if e.orientation {
                                Edge::new_unchecked(from, to, curve)
                            } else {
                                Edge::new_unchecked(to, from, curve).inverse()
                            }
                        })
                        .collect()
                })
                .collect();
            let mut face = Face::new_unchecked(wires, f.surface.clone());
            if !f.orientation {
                face.invert();
            }
            face
        })
        .collect()
}

pub(crate) fn polygon_mesh_to_mesh(poly: &PolygonMesh, factor: f64) -> Result<Mesh> {
    let vertices: Vec<DVec3> = poly
        .positions()
        .iter()
        .map(|p| DVec3::new(p.x, p.y, p.z) * factor)
        .collect();
    let mut faces = Vec::new();
    for t in poly.tri_faces() {
        faces.push([t[0].pos as u32, t[1].pos as u32, t[2].pos as u32]);
    }
    for q in poly.quad_faces() {
        faces.push([q[0].pos as u32, q[1].pos as u32, q[2].pos as u32]);
        faces.push([q[0].pos as u32, q[2].pos as u32, q[3].pos as u32]);
    }
    for o in poly.other_faces() {
        for k in 1..o.len().saturating_sub(1) {
            faces.push([o[0].pos as u32, o[k].pos as u32, o[k + 1].pos as u32]);
        }
    }
    let mesh = Mesh::new(vertices, faces)?;
    Ok(crate::import::weld_exact(&mesh))
}

/// The shell with its curves and surfaces as kinds the kernel works with, and how many curves
/// were fitted. Fails with the reason when a surface has no form here.
fn rebuild_shell(cs: &StepShell) -> std::result::Result<(KernelShell, usize), String> {
    let mut approximated = 0;
    let mut edges = Vec::with_capacity(cs.edges.len());
    for e in &cs.edges {
        let p = cs.vertices[e.vertices.0];
        let q = cs.vertices[e.vertices.1];
        let (curve, exact) = edge_curve(&e.curve, p, q)?;
        if !exact {
            approximated += 1;
        }
        edges.push(CompressedEdge {
            vertices: e.vertices,
            curve,
        });
    }
    let mut faces = Vec::with_capacity(cs.faces.len());
    for f in &cs.faces {
        let mut samples: Vec<Point3> = f
            .boundaries
            .iter()
            .flatten()
            .flat_map(|ei| {
                let c = &cs.edges[ei.index].curve;
                let (t0, t1) = c.range_tuple();
                (0..EDGE_SAMPLES)
                    .map(move |k| c.subs(t0 + (t1 - t0) * (k as f64 + 0.5) / EDGE_SAMPLES as f64))
            })
            // Both ends: the tip of a cone can be the end of every edge that meets it.
            .chain(f.boundaries.iter().flatten().flat_map(|ei| {
                let (from, to) = cs.edges[ei.index].vertices;
                [cs.vertices[from], cs.vertices[to]]
            }))
            .collect();
        samples.extend(tip_inside(cs, f));
        let mut seen = BTreeSet::new();
        let has_seam = f.boundaries.iter().flatten().any(|e| !seen.insert(e.index));
        let surface = rebuild_surface(&f.surface, &samples, has_seam)?;
        faces.push(CompressedFace {
            surface,
            boundaries: f.boundaries.clone(),
            orientation: f.orientation,
        });
    }
    Ok((
        CompressedShell {
            vertices: cs.vertices.clone(),
            edges,
            faces,
        },
        approximated,
    ))
}

/// Every face on a surface of revolution with its profile turned about the axis so the face's
/// angles run from near 0 up, never across the 0 / 360° wrap of the surface's parameters, where
/// the mesher would stretch triangles across the whole turn. truck's own revolutions are built
/// the same way, each face starting at its own profile. A torus's profile closes too, and starts
/// where the face is not.
fn reframe_revolved_faces(mut ks: KernelShell) -> KernelShell {
    for f in 0..ks.faces.len() {
        let Surface::RevolutedCurve(proc) = &ks.faces[f].surface else {
            continue;
        };
        let samples: Vec<Point3> = ks.faces[f]
            .boundaries
            .iter()
            .flatten()
            .flat_map(|e| {
                let c = &ks.edges[e.index].curve;
                let (t0, t1) = c.range_tuple();
                (0..=EDGE_SAMPLES)
                    .map(move |k| c.subs(t0 + (t1 - t0) * k as f64 / EDGE_SAMPLES as f64))
            })
            .collect();
        // Angles about the axis in the surface's own frame, from the profile's middle (where
        // a meridian is off the axis). An inverted surface swaps its parameters, so the angles
        // are measured from the points, not asked of the surface.
        let rev = proc.entity();
        let Some(inv) = proc.transform().inverse_transform() else {
            continue;
        };
        let axis = rev.axis().normalize();
        let radial = |p: Point3| {
            let d = p - rev.origin();
            d - axis * d.dot(axis)
        };
        let (t0, t1) = rev.entity_curve().range_tuple();
        let reference = radial(rev.entity_curve().subs(0.5 * (t0 + t1)));
        if reference.magnitude() < 1e-12 {
            continue;
        }
        let x = reference.normalize();
        let y = axis.cross(x);
        let mut angles: Vec<f64> = samples
            .iter()
            .map(|&p| radial(inv.transform_point(p)))
            .filter(|r| r.magnitude() > 1e-9 * (1.0 + reference.magnitude()))
            .map(|r| r.dot(y).atan2(r.dot(x)).rem_euclid(std::f64::consts::TAU))
            .collect();
        if angles.len() < 2 {
            continue;
        }
        let gap = widest_gap(&mut angles).expect("there are angles");
        let start = gap.1 + gap.0 / 2.0;
        let local: Vec<Point3> = samples.iter().map(|&p| inv.transform_point(p)).collect();
        let around_tube =
            round_faces::start_ring_clear_of(rev.entity_curve(), rev.origin(), axis, &local);
        if around_tube.is_none()
            && start
                .rem_euclid(std::f64::consts::TAU)
                .min(std::f64::consts::TAU - start.rem_euclid(std::f64::consts::TAU))
                < 1e-9
        {
            continue;
        }
        let turn = Matrix4::from_translation(rev.origin().to_vec())
            * Matrix4::from_axis_angle(rev.axis().normalize(), truck_modeling::Rad(start))
            * Matrix4::from_translation(-rev.origin().to_vec());
        let turn = turn * around_tube.unwrap_or_else(Matrix4::identity);
        let profile = rev.entity_curve().transformed(turn);
        let turned = RevolutedCurve::by_revolution(profile, rev.origin(), rev.axis());
        let mut new_proc = Processor::new(turned).transformed(*proc.transform());
        if !proc.orientation() {
            new_proc.invert();
        }
        ks.faces[f].surface = Surface::RevolutedCurve(new_proc);
    }
    ks
}

/// The tip of a cone (or the middle of a disc) when it is inside the face: when the face's
/// boundary goes once round the axis and not back. Files without seams don't mark it.
fn tip_inside(cs: &StepShell, face: &CompressedFace<StepSurface>) -> Option<Point3> {
    let (line, origin, axis, transform) = match &face.surface {
        StepSurface::ElementarySurface(e) => match e.as_ref() {
            ElementarySurface::ConicalSurface(c) => {
                let rev = c.entity();
                (
                    *rev.entity_curve(),
                    rev.origin(),
                    rev.axis(),
                    *c.transform(),
                )
            }
            _ => return None,
        },
        StepSurface::SweptCurve(sw) => match sw.as_ref() {
            SweptCurve::RevolutedCurve(rp) => {
                let rev = rp.entity();
                let StepCurve::Line(line) = rev.entity_curve() else {
                    return None;
                };
                (*line, rev.origin(), rev.axis(), *rp.transform())
            }
            _ => return None,
        },
        _ => return None,
    };
    let tip = crossing_of_axis(line, origin, axis.normalize())?;
    let inverse = transform.inverse_transform()?;
    let axis = axis.normalize();
    let mut turned = 0.0;
    for e in face.boundaries.iter().flatten() {
        let curve = &cs.edges[e.index].curve;
        let (t0, t1) = curve.range_tuple();
        let out: Vec<Vector3> = (0..=24)
            .map(|k| curve.subs(t0 + (t1 - t0) * f64::from(k) / 24.0))
            .map(|p| inverse.transform_point(p) - origin)
            .map(|d| d - axis * d.dot(axis))
            .collect();
        for w in out.windows(2) {
            let by = axis.dot(w[0].cross(w[1])).atan2(w[0].dot(w[1]));
            turned += if e.orientation { by } else { -by };
        }
    }
    (turned.abs() > std::f64::consts::PI).then(|| transform.transform_point(tip))
}

fn size_of(points: &[Point3]) -> f64 {
    let (lo, hi) = points.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(lo, hi), p| {
            (
                lo.min(DVec3::new(p.x, p.y, p.z)),
                hi.max(DVec3::new(p.x, p.y, p.z)),
            )
        },
    );
    let d = (hi - lo).length();
    if d.is_finite() { d } else { 0.0 }
}

/// An edge's curve from `p` to `q` as the kernel's curve, and whether it is exact.
fn edge_curve(c: &StepCurve, p: Point3, q: Point3) -> std::result::Result<(Curve, bool), String> {
    let closed = p.distance(q) < 1e-9 * (1.0 + p.to_vec().magnitude());
    match c {
        StepCurve::Line(_) => {
            if closed {
                return Err("an edge is a line that starts and ends at the same point".into());
            }
            Ok((Curve::Line(Line(p, q)), true))
        }
        StepCurve::BSplineCurve(b) => Ok((Curve::BSplineCurve(b.clone()), true)),
        StepCurve::NurbsCurve(n) => Ok((Curve::NurbsCurve(n.clone()), true)),
        StepCurve::Polyline(_) => Err("an edge is a polyline with fewer than two points".into()),
        _ => match exact_conic(c) {
            Some(n) => Ok((Curve::NurbsCurve(n), true)),
            None => fitted(c).map(|b| (Curve::BSplineCurve(b), false)),
        },
    }
}

/// `curve` cut down to the part from the point nearest `p` to the one nearest `q`. On a closed
/// curve that part can run on through the curve's start, where `join` puts its halves together.
/// `None` where that part is too short for truck to cut out, and so as good as straight.
fn trim<C>(mut curve: C, p: Point3, q: Point3, join: impl Fn(C, C) -> C) -> Option<C>
where
    C: ParametricCurve<Point = Point3, Vector = Vector3>
        + BoundedCurve
        + Cut
        + Invertible
        + SearchNearestParameter<truck_modeling::D1, Point = Point3>
        + Clone,
{
    let (t0, t1) = curve.range_tuple();
    let tol = 1e-7 * (1.0 + p.to_vec().magnitude().max(q.to_vec().magnitude()));
    let (front, back) = (curve.subs(t0), curve.subs(t1));
    if front.distance(p) < tol && back.distance(q) < tol {
        return Some(curve);
    }
    let loops = front.distance(back) < tol;
    if !loops && p.distance(q) < tol {
        return Some(curve);
    }
    let (mut a, da) = nearest_in_range(&curve, p);
    let (mut b, db) = nearest_in_range(&curve, q);
    if !(da.is_finite() && db.is_finite()) {
        return Some(curve);
    }
    if loops {
        // The curve's start is its end too: leave from the one and arrive at the other.
        let close = 1e-9 * (t1 - t0);
        a = if t1 - a < close || front.distance(p) < tol {
            t0
        } else {
            a
        };
        b = if b - t0 < close || back.distance(q) < tol {
            t1
        } else {
            b
        };
        if a >= b {
            // Truck leaves nothing of a part this short.
            return match (t1 - a <= TOLERANCE, b - t0 <= TOLERANCE) {
                (true, true) => None,
                (true, false) => Some(sub_curve(curve, t0, b)),
                (false, true) => Some(curve.cut(a)),
                (false, false) => {
                    let after = curve.cut(a);
                    let _ = curve.cut(b);
                    Some(join(after, curve))
                }
            };
        }
    }
    let (lo, hi, flip) = if a <= b { (a, b, false) } else { (b, a, true) };
    if hi - lo <= TOLERANCE {
        return None;
    }
    curve = sub_curve(curve, lo, hi);
    if flip {
        curve.invert();
    }
    Some(curve)
}

/// One spline carried on by another of the same degree that starts where it ends.
fn join(mut first: BSplineCurve<Point3>, mut second: BSplineCurve<Point3>) -> BSplineCurve<Point3> {
    first.clamp();
    second.clamp();
    let knots = join_knots(first.knot_vec(), second.knot_vec(), first.degree());
    let mut points = first.control_points().clone();
    points.extend(&second.control_points()[1..]);
    BSplineCurve::new(knots, points)
}

/// [`join`] for rational splines, whose weights are first made to meet too.
fn join_rational(first: NurbsCurve<Vector4>, second: NurbsCurve<Vector4>) -> NurbsCurve<Vector4> {
    let [mut first, mut second] = [first, second].map(|c| c.non_rationalized().clone());
    first.clamp();
    second.clamp();
    let knots = join_knots(first.knot_vec(), second.knot_vec(), first.degree());
    let mut points = first.control_points().clone();
    let scale = points[points.len() - 1].w / second.control_points()[0].w;
    points.extend(second.control_points()[1..].iter().map(|p| *p * scale));
    NurbsCurve::new(BSplineCurve::new(knots, points))
}

fn join_knots(first: &KnotVec, second: &KnotVec, degree: usize) -> KnotVec {
    let shift = first[first.len() - 1] - second[0];
    let more = second[degree + 1..].iter().map(|t| t + shift);
    let knots = first[..first.len() - 1].iter().copied();
    KnotVec::from(knots.chain(more).collect::<Vec<f64>>())
}

/// The parameter in the curve's own range nearest `p`, and the distance there. A rational
/// curve's search can wander past its range, where the formula still gives points on the same
/// conic, so the search starts from the best of a sampling and the answer is kept in range.
///
/// Where a curve closes, or comes back past itself, a point can be as near to the samples of
/// another part of it as to those of its own, so the search tries each part that could be nearer.
fn nearest_in_range<C>(curve: &C, p: Point3) -> (f64, f64)
where
    C: ParametricCurve<Point = Point3, Vector = Vector3>
        + BoundedCurve
        + SearchNearestParameter<truck_modeling::D1, Point = Point3>,
{
    const N: usize = 64;
    let (t0, t1) = curve.range_tuple();
    let at = |k: usize| t0 + (t1 - t0) * k as f64 / N as f64;
    let samples: Vec<Point3> = (0..=N).map(|k| curve.subs(at(k))).collect();
    let off = |k: usize| samples[k].distance(p);
    let beside = |k: usize| (k.saturating_sub(1), (k + 1).min(N));
    let mut valleys: Vec<usize> = (0..=N)
        .filter(|&k| {
            let (before, after) = beside(k);
            off(k) <= off(before) && off(k) <= off(after)
        })
        .collect();
    valleys.sort_by(|&a, &b| off(a).total_cmp(&off(b)));
    let (mut bt, mut bd) = (t0, f64::INFINITY);
    for k in valleys {
        let (before, after) = beside(k);
        let step = [before, after].map(|j| samples[j].distance(samples[k]));
        if off(k) - step[0].max(step[1]) >= bd {
            continue;
        }
        if off(k) < bd {
            (bt, bd) = (at(k), off(k));
        }
        let (mut lo, mut hi) = (at(before), at(after));
        let found = curve
            .search_nearest_parameter(p, at(k), 100)
            .filter(|t| (lo..=hi).contains(t))
            .or_else(|| {
                // Towards `p` from either side, if there is a nearest point between them.
                let uphill = |t: f64| (curve.subs(t) - p).dot(curve.der(t)) > 0.0;
                if uphill(lo) || !uphill(hi) {
                    return None;
                }
                for _ in 0..60 {
                    let middle = 0.5 * (lo + hi);
                    if uphill(middle) {
                        hi = middle;
                    } else {
                        lo = middle;
                    }
                }
                Some(0.5 * (lo + hi))
            });
        if let Some(t) = found {
            let d = curve.subs(t).distance(p);
            if d < bd {
                (bt, bd) = (t, d);
            }
        }
    }
    (bt, bd)
}

/// The part of `curve` between parameters `lo` and `hi`. Some curves (lines) take new parameters
/// when cut, so the second cut is placed by its point, not its old parameter.
fn sub_curve<C>(mut curve: C, lo: f64, hi: f64) -> C
where
    C: ParametricCurve<Point = Point3, Vector = Vector3>
        + BoundedCurve
        + Cut
        + SearchNearestParameter<truck_modeling::D1, Point = Point3>,
{
    let (t0, t1) = curve.range_tuple();
    let span = t1 - t0;
    let start = curve.subs(lo);
    if hi < t1 - span * 1e-12 {
        let _ = curve.cut(hi);
    }
    if lo > t0 + span * 1e-12 {
        let (t, _) = nearest_in_range(&curve, start);
        let (n0, _) = curve.range_tuple();
        if t > n0 {
            curve = curve.cut(t);
        }
    }
    curve
}

fn polyline_bspline(pts: &[Point3]) -> BSplineCurve<Point3> {
    let n = pts.len();
    let mut knots = vec![0.0];
    knots.extend((0..n).map(|i| i as f64));
    knots.push((n - 1) as f64);
    BSplineCurve::new(KnotVec::from(knots), pts.to_vec())
}

/// A STEP conic as an exact rational quadratic NURBS over the same parameters: an affine image
/// of a circle by its angle (circles and ellipses), of the hyperbola (cosh t, sinh t), or of the
/// parabola (t², 2t). `None` when the curve is none of these (checked on the result).
fn exact_conic<C: ParametricCurve<Point = Point3, Vector = Vector3> + BoundedCurve>(
    c: &C,
) -> Option<NurbsCurve<Vector4>> {
    let (t0, t1) = c.range_tuple();
    let span = t1 - t0;
    if !(span.is_finite() && span > 0.0) {
        return None;
    }
    // How far along the tangent at an arc's start the tangents at its two ends meet, and the
    // weight of that point, from half the arc's parameter length.
    let circle = |h: f64| (h.tan(), h.cos());
    let hyperbola = |h: f64| (h.tanh(), h.cosh());
    let parabola = |h: f64| (h, 1.0);
    if span <= 2.0 * std::f64::consts::PI + 1e-9
        && let Some(found) = conic_arcs(c, circle)
    {
        return Some(found);
    }
    // A longer hyperbola than this spans e^50 times its size.
    (span <= 100.0)
        .then(|| conic_arcs(c, hyperbola))
        .flatten()
        .or_else(|| conic_arcs(c, parabola))
}

/// A conic in arcs of at most a quarter turn's parameter length; `None` unless they lie on it.
fn conic_arcs<C: ParametricCurve<Point = Point3, Vector = Vector3> + BoundedCurve>(
    c: &C,
    corner: impl Fn(f64) -> (f64, f64),
) -> Option<NurbsCurve<Vector4>> {
    let (t0, t1) = c.range_tuple();
    let span = t1 - t0;
    // One arc of a parabola is exact however long; the cap keeps a huge range from many pieces.
    let n = (span / std::f64::consts::FRAC_PI_2 - 1e-9)
        .ceil()
        .clamp(1.0, 64.0) as usize;
    let step = span / n as f64;
    let (reach, w) = corner(step / 2.0);
    let mut knots = vec![t0, t0, t0];
    let mut ctrl: Vec<Vector4> = Vec::new();
    let mut scale = 0.0f64;
    for k in 0..n {
        let a = t0 + step * k as f64;
        let b = if k + 1 == n { t1 } else { a + step };
        let p0 = c.subs(a);
        let p2 = c.subs(b);
        let p1 = p0 + c.der(a) * reach;
        scale = scale
            .max(p0.to_vec().magnitude())
            .max((p1 - p0).magnitude());
        if k == 0 {
            ctrl.push(p0.to_vec().extend(1.0));
        }
        ctrl.push((p1.to_vec() * w).extend(w));
        ctrl.push(p2.to_vec().extend(1.0));
        if k + 1 < n {
            knots.push(b);
            knots.push(b);
        }
    }
    knots.extend([t1, t1, t1]);
    let nurbs = NurbsCurve::new(BSplineCurve::new(KnotVec::from(knots), ctrl));
    // A rational quadratic arc meets a conic of its own kind at its ends and, by symmetry, at its
    // middle knot value too (between those its parameter runs at another speed). Any other curve
    // misses at the middle.
    let tol = 1e-9 * (1.0 + scale);
    let ok = (0..n).all(|k| {
        let a = t0 + step * k as f64;
        let b = if k + 1 == n { t1 } else { a + step };
        let m = 0.5 * (a + b);
        nurbs.subs(m).distance(c.subs(m)) < tol && nurbs.subs(b).distance(c.subs(b)) < tol
    });
    ok.then_some(nurbs)
}

/// A cubic B-spline within about 1e-6 of a curve with no exact form here.
fn fitted(c: &StepCurve) -> std::result::Result<BSplineCurve<Point3>, String> {
    let range = c.range_tuple();
    let size = size_of(
        &(0..=8)
            .map(|i| c.subs(range.0 + (range.1 - range.0) * i as f64 / 8.0))
            .collect::<Vec<_>>(),
    );
    let tol = (size * 1e-7).max(1e-7);
    BSplineCurve::cubic_approximation(c, range, tol, tol * 100.0, 12)
        .ok_or_else(|| "a curve could not be fitted".to_string())
}

/// The surface as one of the kernel's kinds, covering every point in `samples` (points on the
/// face's boundary), facing the way the file's surface faces.
fn rebuild_surface(
    s: &StepSurface,
    samples: &[Point3],
    has_seam: bool,
) -> std::result::Result<Surface, String> {
    let mut surface = match s {
        StepSurface::ElementarySurface(e) => match e.as_ref() {
            ElementarySurface::Plane(p) => Surface::Plane(*p),
            ElementarySurface::CylindricalSurface(c) | ElementarySurface::ConicalSurface(c) => {
                let rev = c.entity();
                let line = *rev.entity_curve();
                let local = local_points(c.transform(), samples)?;
                let line = extend_line(line, rev.origin(), rev.axis(), &local);
                revolved(Curve::Line(line), rev.origin(), rev.axis(), *c.transform())
            }
            ElementarySurface::Sphere(sp) => {
                let sphere = sp.entity().0;
                let o = sphere.center();
                let r = sphere.radius();
                let semi = arc_nurbs(
                    o,
                    r,
                    -std::f64::consts::FRAC_PI_2,
                    std::f64::consts::FRAC_PI_2,
                );
                let local = local_points(sp.transform(), samples)?;
                // A patch keeps the file's axis when it runs along a pole-to-pole seam; otherwise
                // the poles, where a sphere's parameters fold up, are turned away from the patch.
                let frame = if has_seam {
                    Matrix4::from_scale(1.0)
                } else {
                    pole_away_frame(o, &local)
                };
                revolved(
                    Curve::NurbsCurve(semi),
                    o,
                    Vector3::unit_z(),
                    *sp.transform() * frame,
                )
            }
            ElementarySurface::ToroidalSurface(t) => {
                let torus = t.entity();
                let o = torus.center();
                let ring = arc_nurbs(
                    o + Vector3::new(torus.large_radius(), 0.0, 0.0),
                    torus.small_radius(),
                    -std::f64::consts::PI,
                    std::f64::consts::PI,
                );
                revolved(
                    Curve::NurbsCurve(ring),
                    o,
                    Vector3::unit_z(),
                    *t.transform(),
                )
            }
        },
        StepSurface::SweptCurve(sw) => match sw.as_ref() {
            SweptCurve::ExtrudedCurve(ex) => {
                extruded(ex.entity_curve(), ex.extruding_vector(), s, samples)?
            }
            SweptCurve::RevolutedCurve(rp) => {
                let rev = rp.entity();
                let local = local_points(rp.transform(), samples)?;
                let profile = match rev.entity_curve() {
                    StepCurve::Line(l) => {
                        Curve::Line(extend_line(*l, rev.origin(), rev.axis(), &local))
                    }
                    other => surface_curve(other)?,
                };
                revolved(profile, rev.origin(), rev.axis(), *rp.transform())
            }
        },
        StepSurface::BSplineSurface(b) => Surface::BSplineSurface(b.as_ref().clone()),
        StepSurface::NurbsSurface(n) => Surface::NurbsSurface(n.as_ref().clone()),
    };
    if faces_opposite(s, &surface, samples) {
        surface = match surface {
            // Turned over by running the profile the other way: inverting the processor swaps the
            // surface's parameters, and truck's mesher fills such faces with stray triangles.
            Surface::RevolutedCurve(p) => {
                let rev = p.entity();
                let mut profile = rev.entity_curve().clone();
                profile.invert();
                let turned = RevolutedCurve::by_revolution(profile, rev.origin(), rev.axis());
                let mut q = Processor::new(turned).transformed(*p.transform());
                if !p.orientation() {
                    q.invert();
                }
                Surface::RevolutedCurve(q)
            }
            mut other => {
                other.invert();
                other
            }
        };
    }
    Ok(surface)
}

/// A rotation about `o` that turns a sphere's poles (on its z axis) as far from `points` as
/// the candidate directions allow.
fn pole_away_frame(o: Point3, points: &[Point3]) -> Matrix4 {
    let dirs: Vec<Vector3> = points
        .iter()
        .filter_map(|&p| {
            let d = p - o;
            (d.magnitude() > 0.0).then(|| d.normalize())
        })
        .collect();
    let s = 1.0 / 3f64.sqrt();
    let candidates = [
        Vector3::unit_z(),
        Vector3::unit_x(),
        Vector3::unit_y(),
        Vector3::new(s, s, s),
        Vector3::new(-s, s, s),
        Vector3::new(s, -s, s),
        Vector3::new(s, s, -s),
    ];
    // The worst (largest) |cos| between a pole and the points: smaller is farther from the poles.
    let worst = |axis: Vector3| dirs.iter().map(|d| d.dot(axis).abs()).fold(0.0, f64::max);
    let best = candidates
        .iter()
        .copied()
        .min_by(|a, b| worst(*a).total_cmp(&worst(*b)))
        .unwrap_or(Vector3::unit_z());
    if best == Vector3::unit_z() {
        return Matrix4::from_scale(1.0);
    }
    // Rotate +z onto `best` about the center.
    let axis = Vector3::unit_z().cross(best);
    let angle = Vector3::unit_z().dot(best).clamp(-1.0, 1.0).acos();
    Matrix4::from_translation(o.to_vec())
        * Matrix4::from_axis_angle(axis.normalize(), truck_modeling::Rad(angle))
        * Matrix4::from_translation(-o.to_vec())
}

fn revolved(profile: Curve, origin: Point3, axis: Vector3, transform: Matrix4) -> Surface {
    let rev = RevolutedCurve::by_revolution(profile, origin, axis.normalize());
    Surface::RevolutedCurve(Processor::new(rev).transformed(transform))
}

/// The samples in the frame a processor's surface is built in.
fn local_points(
    transform: &Matrix4,
    samples: &[Point3],
) -> std::result::Result<Vec<Point3>, String> {
    let inv = transform
        .inverse_transform()
        .ok_or_else(|| "a surface's placement can't be inverted".to_string())?;
    Ok(samples.iter().map(|p| inv.transform_point(*p)).collect())
}

/// A line profile of a surface of revolution, lengthened (or shortened) to cover the samples
/// with a margin: STEP's cylinders and cones are unbounded, truck's revolved lines are not.
fn extend_line(
    line: Line<Point3>,
    origin: Point3,
    axis: Vector3,
    samples: &[Point3],
) -> Line<Point3> {
    let axis = axis.normalize();
    let d = line.1 - line.0;
    let along = d.dot(axis);
    let radial_of = |p: Point3| {
        let v = p - origin;
        (v - axis * v.dot(axis)).magnitude()
    };
    let dr = radial_of(line.1) - radial_of(line.0);
    // The line's parameter at each sample, from its height along the axis (or its distance from
    // the axis, for a flat ring).
    let ts: Vec<f64> = samples
        .iter()
        .map(|&p| {
            if along.abs() >= dr.abs() {
                (p - line.0).dot(axis) / along
            } else {
                (radial_of(p) - radial_of(line.0)) / dr
            }
        })
        .filter(|t| t.is_finite())
        .collect();
    if ts.is_empty() {
        return line;
    }
    let (lo, hi) = ts
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &t| {
            (lo.min(t), hi.max(t))
        });
    let margin = (hi - lo) * 0.05 + 1e-3;
    let (mut from, mut to) = (line.0 + d * (lo - margin), line.0 + d * (hi + margin));
    // A cone ends at its tip and a disc at its middle: a line run on across the axis would have
    // the tip inside it, where the surface folds over and truck can't mesh the face.
    if let Some(tip) = crossing_of_axis(line, origin, axis) {
        let at = d.dot(tip - line.0) / d.magnitude2();
        let near = 1e-6 * (hi - lo) + 1e-9;
        if (lo - margin..=lo + near).contains(&at) {
            from = tip;
        } else if (hi - near..=hi + margin).contains(&at) {
            to = tip;
        }
    }
    Line(from, to)
}

/// Where a line meets the axis, if it does.
fn crossing_of_axis(line: Line<Point3>, origin: Point3, axis: Vector3) -> Option<Point3> {
    let across = |v: Vector3| v - axis * v.dot(axis);
    let (start, step) = (across(line.0 - origin), across(line.1 - line.0));
    if step.magnitude2() <= 1e-18 * (line.1 - line.0).magnitude2() {
        return None;
    }
    let at = -start.dot(step) / step.magnitude2();
    let meets = line.0 + (line.1 - line.0) * at;
    let size = start.magnitude().max(step.magnitude());
    (across(meets - origin).magnitude() <= 1e-7 * size)
        .then(|| origin + axis * axis.dot(meets - origin))
}

/// An arc of a circle in the xz-plane around `center`, from angle `a` to `b` (from +x toward +z),
/// as an exact rational NURBS.
fn arc_nurbs(center: Point3, r: f64, a: f64, b: f64) -> NurbsCurve<Vector4> {
    circle_arc(center, Vector3::unit_x() * r, Vector3::unit_z() * r, a, b)
}

/// An arc around `center` from angle `a` to `b`, where the radius `x` is angle 0 and the radius
/// `y` a quarter turn, as an exact rational NURBS.
fn circle_arc(center: Point3, x: Vector3, y: Vector3, a: f64, b: f64) -> NurbsCurve<Vector4> {
    #[derive(Clone)]
    struct Arc {
        center: Point3,
        x: Vector3,
        y: Vector3,
        range: (f64, f64),
    }
    impl ParametricCurve for Arc {
        type Point = Point3;
        type Vector = Vector3;
        fn subs(&self, t: f64) -> Point3 {
            self.center + self.x * t.cos() + self.y * t.sin()
        }
        fn der(&self, t: f64) -> Vector3 {
            self.y * t.cos() - self.x * t.sin()
        }
        fn der2(&self, t: f64) -> Vector3 {
            self.x * -t.cos() - self.y * t.sin()
        }
        fn parameter_range(&self) -> truck_modeling::ParameterRange {
            use std::ops::Bound::Included;
            (Included(self.range.0), Included(self.range.1))
        }
    }
    impl BoundedCurve for Arc {}
    let range = (a, b);
    exact_conic(&Arc {
        center,
        x,
        y,
        range,
    })
    .expect("a circle's arc is exact")
}

/// A curve used to build a surface (a revolution's profile, an extrusion's base) as a kernel curve.
fn surface_curve(c: &StepCurve) -> std::result::Result<Curve, String> {
    Ok(match c {
        StepCurve::Line(l) => Curve::Line(*l),
        StepCurve::BSplineCurve(b) => Curve::BSplineCurve(in_domain(b.clone())),
        StepCurve::NurbsCurve(n) => {
            Curve::NurbsCurve(NurbsCurve::new(in_domain(n.non_rationalized().clone())))
        }
        StepCurve::Polyline(pl) => {
            Curve::BSplineCurve(polyline_bspline(&pl.iter().copied().collect::<Vec<_>>()))
        }
        other => match exact_conic(other) {
            Some(n) => Curve::NurbsCurve(n),
            None => Curve::BSplineCurve(fitted(other)?),
        },
    })
}

/// A surface of linear extrusion as a NURBS surface spanning the face's samples.
fn extruded(
    curve: &StepCurve,
    vector: Vector3,
    s: &StepSurface,
    samples: &[Point3],
) -> std::result::Result<Surface, String> {
    let uv: Vec<(f64, f64)> = samples
        .iter()
        .filter_map(|&p| s.search_nearest_parameter(p, None, 100))
        .collect();
    if uv.len() < samples.len() / 2 + 1 {
        return Err("an extruded surface's extent could not be found".into());
    }
    let (vlo, vhi) = uv
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &(_, v)| {
            (lo.min(v), hi.max(v))
        });
    let vm = (vhi - vlo) * 0.05 + 1e-3;
    let (vlo, vhi) = (vlo - vm, vhi + vm);
    let base = match curve {
        StepCurve::Line(l) => {
            let (ulo, uhi) = uv
                .iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &(u, _)| {
                    (lo.min(u), hi.max(u))
                });
            let um = (uhi - ulo) * 0.05 + 1e-3;
            let d = l.1 - l.0;
            Curve::Line(Line(l.0 + d * (ulo - um), l.0 + d * (uhi + um)))
        }
        other => surface_curve(other)?,
    };
    let base = as_nurbs(&base).expect("surface curves are never intersection curves");
    let bs = base.non_rationalized();
    let rows: Vec<Vec<Vector4>> = bs
        .control_points()
        .iter()
        .map(|c| {
            let w = c.w;
            [vlo, vhi]
                .iter()
                .map(|&v| *c + (vector * (v * w)).extend(0.0))
                .collect()
        })
        .collect();
    let surface = BSplineSurface::new((bs.knot_vec().clone(), KnotVec::bezier_knot(1)), rows);
    Ok(Surface::NurbsSurface(NurbsSurface::new(surface)))
}

/// Whether the rebuilt surface's normal points against the file's surface's at most samples.
fn faces_opposite(s: &StepSurface, rebuilt: &Surface, samples: &[Point3]) -> bool {
    let mut votes = 0i64;
    for &p in samples {
        let (Some((u, v)), Some((a, b))) = (
            s.search_nearest_parameter(p, None, 100),
            rebuilt.search_nearest_parameter(p, None, 100),
        ) else {
            continue;
        };
        let n0 = s.normal(u, v);
        let n1 = rebuilt.normal(a, b);
        let d = n0.dot(n1);
        if d.is_finite() && d.abs() > 0.5 {
            votes += if d < 0.0 { 1 } else { -1 };
        }
    }
    votes > 0
}

/// Ids of shells, deduplicated and sorted (for messages).
#[allow(dead_code)]
fn sorted(ids: impl IntoIterator<Item = u64>) -> Vec<u64> {
    ids.into_iter()
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::export::write_mesh_step_faceted;
    use crate::write_step;

    fn fixture(name: &str) -> String {
        std::fs::read_to_string(format!("{}/tests/step/{name}", env!("CARGO_MANIFEST_DIR")))
            .unwrap()
    }

    /// Volume a closed mesh encloses (measured around its own centre).
    fn volume(m: &Mesh) -> f64 {
        let v = m.vertices();
        let c = v.iter().fold(DVec3::ZERO, |a, &x| a + x) / v.len().max(1) as f64;
        m.faces()
            .iter()
            .map(|&[a, b, d]| (v[a as usize] - c).dot((v[b as usize] - c).cross(v[d as usize] - c)))
            .sum::<f64>()
            / 6.0
    }

    fn fine_mesh(b: &Brep) -> Mesh {
        b.to_mesh((b.vertex_diagonal() * 2e-4).max(1e-4)).unwrap()
    }

    /// Locust used to write the flat ends of turned solids as lines turned square to the axis.
    /// This is the end of a cone cut off by an extrusion, 0.38239352 mm³ by OpenCascade.
    #[test]
    fn flat_ends_written_as_turned_lines_measure_right() {
        let r = read_step(&fixture("turned_flat_ends.step"), 1.0).unwrap();
        assert_eq!((r.breps.len(), r.meshes.len()), (1, 0));
        let volume = crate::finish::measure(&r.breps[0], None).unwrap().volume;
        assert!((volume - 0.382_393_52).abs() < 1e-5, "{volume}");
    }

    /// Files written by OpenCascade, with the volume and box OpenCascade itself reports for them.
    #[test]
    fn opencascade_files_import_as_exact_solids() {
        // (file, solids, OpenCascade's volume in mm³, box min, box max)
        type Case = (&'static str, usize, f64, [f64; 3], [f64; 3]);
        let cases: [Case; 10] = [
            (
                "plate_holes.step",
                1,
                43878.230,
                [0.0, 0.0, 0.0],
                [100.0, 60.0, 8.0],
            ),
            (
                "box_fillet.step",
                1,
                11418.106,
                [-20.0, -15.0, 0.0],
                [20.0, 15.0, 10.0],
            ),
            (
                "cone.step",
                1,
                2450.442,
                [-10.0, -10.0, 0.0],
                [10.0, 10.0, 15.0],
            ),
            (
                "revolve_spline.step",
                1,
                8091.189,
                [-12.355, -12.355, 0.0],
                [12.355, 12.355, 30.0],
            ),
            (
                "spline_extrude.step",
                1,
                11238.462,
                [0.0, -20.0, 0.0],
                [40.0, 9.065, 12.0],
            ),
            (
                "sphere.step",
                1,
                7238.229,
                [-7.0, -12.0, -12.0],
                [17.0, 12.0, 12.0],
            ),
            (
                "box_in.step",
                1,
                12000.0,
                [-20.0, -15.0, 0.0],
                [20.0, 15.0, 10.0],
            ),
            (
                "assembly_pegs.step",
                5,
                9761.947,
                [0.0, 0.0, 0.0],
                [50.0, 30.0, 25.0],
            ),
            (
                "blind_hole.step",
                1,
                1388.399,
                [-6.0, -6.0, 0.0],
                [6.0, 6.0, 10.0],
            ),
            (
                "cone_sections.step",
                1,
                71.836,
                [-0.549, -2.597, -4.226],
                [6.182, 4.417, 2.261],
            ),
        ];
        for (name, solids, occ_volume, lo, hi) in cases {
            let r = read_step(&fixture(name), 1.0).unwrap_or_else(|e| panic!("{name}: {e}"));
            assert_eq!(r.breps.len(), solids, "{name}: {:?}", r.notes);
            assert!(r.meshes.is_empty(), "{name}: {:?}", r.notes);
            let meshes: Vec<Mesh> = r.breps.iter().map(fine_mesh).collect();
            for m in &meshes {
                assert!(m.stats().is_watertight, "{name}: {:?}", m.stats());
            }
            let v: f64 = meshes.iter().map(volume).sum();
            assert!(
                (v - occ_volume).abs() < 2e-3 * occ_volume,
                "{name}: volume {v} vs OpenCascade's {occ_volume}"
            );
            let pts: Vec<DVec3> = meshes
                .iter()
                .flat_map(|m| m.vertices().iter().copied())
                .collect();
            let (a, b) = pts.iter().fold(
                (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
                |(a, b), &p| (a.min(p), b.max(p)),
            );
            // A tessellation lies inside a curved surface, by up to its chord tolerance.
            assert!(
                (a - DVec3::from(lo)).abs().max_element() < 0.05,
                "{name}: box min {a}"
            );
            assert!(
                (b - DVec3::from(hi)).abs().max_element() < 0.05,
                "{name}: box max {b}"
            );
        }
    }

    #[test]
    fn turned_solids_that_reach_the_axis_read_back() {
        let profiles: [&[[f64; 2]]; 3] = [
            &[[0.0, 0.0], [4.0, 0.0], [4.0, 5.0], [0.0, 5.0]],
            &[[0.0, 0.0], [5.0, 0.0], [0.0, 6.0]],
            &[[0.0, 0.0], [4.0, 2.5], [1.5, 4.0], [0.0, 5.0]],
        ];
        let axes = [
            DVec3::Z,
            DVec3::new(1.0, 2.0, 3.0),
            DVec3::new(-2.0, 0.5, 1.0),
        ];
        let turns = [(360.0, 0.0), (180.0, 40.0), (75.0, -300.0)];
        // Every pair of a profile, an axis and a turn, in 9 cases of the 27.
        for (n, profile) in profiles.into_iter().enumerate() {
            for (k, axis) in axes.into_iter().enumerate() {
                let (degrees, at) = turns[(n + k) % 3];
                let (axis, at) = (axis.normalize(), DVec3::new(at, -at, 0.5 * at));
                let across = axis.any_orthonormal_vector();
                let points = profile.iter().map(|&[r, z]| at + across * r + axis * z);
                let outline = crate::Polyline::new(points.collect(), true).unwrap();
                let solid = Brep::revolve_curve(&outline, at, axis, degrees).unwrap();
                let mut file = Vec::new();
                write_step(&[&solid], &mut file).unwrap();
                let r = read_step(std::str::from_utf8(&file).unwrap(), 1.0).unwrap();
                let name = format!("profile {n} about {axis} by {degrees}");
                assert_eq!(r.breps.len(), 1, "{name}: {:?}", r.notes);
                let mesh = r.breps[0].to_mesh(0.01).unwrap();
                assert!(mesh.stats().is_watertight, "{name}");
                let [v0, v1] =
                    [&solid, &r.breps[0]].map(|b| crate::finish::measure(b, None).unwrap().volume);
                assert!((v1 / v0 - 1.0).abs() < 1e-8, "{name}: {v0} vs {v1}");
            }
        }
    }

    #[test]
    fn hyperbolas_and_parabolas_end_at_their_edges() {
        // A cone cut parallel to its axis, parallel to its side, and across.
        let r = read_step(&fixture("cone_sections.step"), 1.0).unwrap();
        assert!(r.notes.is_empty(), "{:?}", r.notes);
        let volume = crate::finish::measure(&r.breps[0], None).unwrap().volume;
        assert!((volume / 71.835902346 - 1.0).abs() < 1e-8, "{volume}");
        for edge in r.breps[0].solid().edge_iter() {
            let curve = edge.absolute_clone().curve();
            let (t0, t1) = curve.range_tuple();
            let (p, q) = (edge.absolute_front().point(), edge.absolute_back().point());
            assert!(curve.subs(t0).distance(p) < 1e-6 && curve.subs(t1).distance(q) < 1e-6);
        }
    }

    /// The file with its angles written in degrees, as some CAD programs do.
    fn in_degrees(text: &str, radians_per_degree: &str) -> String {
        const RADIANS: &str = "( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )";
        let mut lines: Vec<String> = Vec::new();
        for line in text.lines() {
            if let Some((id, _)) = line.split_once(&format!(" = {RADIANS}")) {
                lines.push(format!(
                    "{id} = ( CONVERSION_BASED_UNIT('DEGREE',#900001) NAMED_UNIT(#900002) PLANE_ANGLE_UNIT() );"
                ));
                lines.push(format!(
                    "#900001 = PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE({radians_per_degree}),#900003);"
                ));
                lines.push("#900002 = DIMENSIONAL_EXPONENTS(0.,0.,0.,0.,0.,0.,0.);".into());
                lines.push(format!("#900003 = {RADIANS};"));
            } else if let Some((id, rest)) = line.split_once(" = CONICAL_SURFACE(") {
                let (start, angle) = rest.trim_end_matches(");").rsplit_once(',').unwrap();
                let degrees = angle.parse::<f64>().unwrap().to_degrees();
                lines.push(format!("{id} = CONICAL_SURFACE({start},{degrees:?});"));
            } else {
                lines.push(line.into());
            }
        }
        lines.join("\n")
    }

    #[test]
    fn cones_in_degrees_read_like_those_in_radians() {
        for (name, unit) in [
            ("cone_sections.step", "0.017453292519943295"),
            ("cone_sections.step", "1.745329252E-02"),
            ("cone.step", "0.0174532925199433"),
        ] {
            let text = fixture(name);
            let degrees = in_degrees(&text, unit);
            assert!(degrees.contains("'DEGREE'"), "{name}");
            let [a, b] = [&text, &degrees].map(|t| read_step(t, 1.0).unwrap());
            assert_eq!(b.notes, a.notes, "{name}");
            assert_eq!((b.breps.len(), b.meshes.len()), (1, 0), "{name}");
            let [va, vb] =
                [a, b].map(|r| crate::finish::measure(&r.breps[0], None).unwrap().volume);
            assert!((vb / va - 1.0).abs() < 1e-8, "{name}: {vb} vs {va}");
        }
    }

    #[test]
    fn units_and_scale() {
        let r = read_step(&fixture("box_in.step"), 2.0).unwrap();
        assert_eq!(r.unit_name, "inch");
        assert!((r.mm_per_unit - 25.4).abs() < 1e-12);
        let m = r.breps[0].to_mesh(0.1).unwrap();
        let size = m.bbox().unwrap().size();
        assert!(
            (size[0] - 80.0).abs() < 1e-6 && (size[2] - 20.0).abs() < 1e-6,
            "{size:?}"
        );
        assert!(read_step(&fixture("box_in.step"), 0.0).is_err());
        assert!(read_step(&fixture("box_in.step"), f64::NAN).is_err());
    }

    /// Near the point where a closed curve starts and ends, the search has to run on from the end
    /// that the place is at.
    #[test]
    fn nearest_places_beside_the_ends_of_a_closed_curve() {
        let at = |x, y| Point3::new(x, y, 0.0);
        let points = vec![
            at(0., 0.),
            at(10., 0.),
            at(10., 10.),
            at(0., 10.),
            at(0., 0.),
        ];
        let curve = BSplineCurve::new(KnotVec::bezier_knot(4), points);
        for t in [0.0, 0.002, 0.005, 0.4, 0.995, 0.998, 1.0] {
            let p = curve.subs(t);
            let (found, off) = nearest_in_range(&curve, p);
            assert!(
                off < 1e-9 && curve.subs(found).distance(p) < 1e-9,
                "{t}: {found}, {off} off"
            );
        }
    }

    /// Holes whose edges lie beside their surfaces, as files from programs with loose tolerances
    /// have them.
    #[test]
    fn edges_beside_their_surfaces_still_close_the_mesh() {
        let text = fixture("plate_holes.step");
        let loose = text.replacen("('',#283,4.)", "('',#283,4.0005)", 1);
        assert_ne!(loose, text);
        let r = read_step(&loose, 1.0).unwrap();
        assert_eq!(
            (r.breps.len(), r.meshes.len(), r.notes.len()),
            (1, 0, 0),
            "{:?}",
            r.notes
        );
        for tolerance in [0.02, 0.005, 0.002, 0.001, 0.0005] {
            let stats = r.breps[0].to_mesh(tolerance).unwrap().stats();
            assert!(stats.is_watertight, "at {tolerance}: {stats:?}");
        }
        // Further off, the file is said to be loose.
        let text = fixture("box_fillet.step");
        assert!(read_step(&text, 1.0).unwrap().notes.is_empty());
        let start = text.find("CYLINDRICAL_SURFACE").unwrap();
        let end = start + text[start..].find(')').unwrap();
        let radius = start + text[start..end].rfind(',').unwrap() + 1;
        let wider = text[radius..end].trim().parse::<f64>().unwrap() + 0.003;
        let r = read_step(&format!("{}{wider}{}", &text[..radius], &text[end..]), 1.0).unwrap();
        assert_eq!(r.breps.len(), 1, "{:?}", r.notes);
        assert!(
            r.notes.len() == 1 && r.notes[0].contains("up to 3.0e-3 mm off"),
            "{:?}",
            r.notes
        );
        assert!(r.breps[0].to_mesh(0.001).unwrap().stats().is_watertight);
    }

    /// Faces on spline surfaces that close on themselves, written by OpenCascade, with its volumes
    /// from before writing, or exact ones.
    #[test]
    fn closed_spline_faces_become_solids() {
        let pi = std::f64::consts::PI;
        let files = [
            // The side of a loft between circles, as one face with a seam.
            ("loft_vase", 5768.551),
            // The same without the seam. Its splines are periodic: their knots run on past both
            // their ends.
            ("vase_no_seams", 5768.551),
            // A notch across the seam, and a round hole clear of it that goes through both sides.
            ("vase_holes", 18321.267639073),
            // Between lobed outlines, no two alike, and cut across the seam.
            ("lobed_loft_cut", 11408.747604831),
            // The surface comes to one point, where every angle is the same.
            ("loft_to_a_tip", 9076.393683111),
            // The same with the point and a part of the seam cut away.
            ("loft_to_a_tip_cut", 8420.666097247),
            // Closed both ways, and cut where the two seams cross.
            ("spline_ring_cut", 3707.095),
            // A whole ball as one spline surface, which comes to a point at both ends.
            ("spline_ball", 4.0 / 3.0 * pi * 512.0),
            // An ellipse turned about an axis, which no angle around a tube describes.
            ("oval_ring", 2.0 * pi * 15.0 * pi * 5.0 * 3.0),
            // A part of that, where a cut ends just where another one passes.
            ("oval_ring_part", 3330.991486907),
            // Two cuts cross on an edge, which is split there once.
            ("spline_ring_part", 3102.608990520),
            // The surface almost folds over beside its rim, so that places on the rim have false
            // nearest ones inside.
            ("folded_loft", 5808.952941097),
            // Edges that end at a point the surface comes to, at a slant.
            ("loft_to_a_tip_notched", 66350.266537195),
        ];
        for (name, expected) in files {
            let r = read_step(&fixture(&format!("{name}.step")), 1.0).unwrap();
            let found = (r.breps.len(), r.meshes.len());
            assert_eq!(found, (1, 0), "{name}: {:?}", r.notes);
            let solid = &r.breps[0];
            let measured = crate::finish::measure(solid, None).unwrap().volume;
            let off = measured / expected - 1.0;
            assert!(off.abs() < 1e-6, "{name}: {measured}");
            for tolerance in [0.3, 0.02] {
                let mesh = solid.to_mesh(tolerance).unwrap();
                let stats = mesh.stats();
                assert!(stats.is_watertight, "{name} at {tolerance}: {stats:?}");
                let off = volume(&mesh) / expected - 1.0;
                assert!(off.abs() < 0.25 * tolerance, "{name} at {tolerance}: {off}");
            }
        }
    }

    #[test]
    fn closed_spline_solids_can_be_cut_and_written() {
        let r = read_step(&fixture("loft_to_a_tip.step"), 1.0).unwrap();
        let solid = &r.breps[0];
        let volume = |b: &Brep| crate::finish::measure(b, None).unwrap().volume;
        let whole = volume(solid);

        let mut file = Vec::new();
        write_step(&[solid], &mut file).unwrap();
        let back = read_step(std::str::from_utf8(&file).unwrap(), 1.0).unwrap();
        assert_eq!(back.breps.len(), 1, "{:?}", back.notes);
        assert!((volume(&back.breps[0]) / whole - 1.0).abs() < 1e-9);

        // Through the tip of the surface's patches, and beside it.
        let half =
            Brep::box_centered(DVec3::new(20.3, 0.7, 16.0), DVec3::new(40.0, 60.0, 60.0)).unwrap();
        let rest = volume(&solid.difference(&half, 0.01).unwrap());
        let part = volume(&solid.intersection(&half, 0.01).unwrap());
        assert!(
            rest > 0.3 * whole && part > 0.3 * whole,
            "{rest} and {part}"
        );
        assert!(
            ((rest + part) / whole - 1.0).abs() < 1e-7,
            "{rest} + {part}"
        );
    }

    /// A cut that ends a hair past the seam leaves a strip of the face far narrower than its mesh
    /// is near it. The strip's long sides have to stay whole for the faces beside it. In the
    /// second file it is 5e-6 mm wide, and its short sides are too short for truck to cut out of
    /// the rims.
    #[test]
    fn a_hair_of_a_closed_spline_face_meshes_closed() {
        for (name, volume) in [
            ("hair_past_seam.step", 10932.761183331),
            ("sliver_past_seam.step", 14323.117696320),
        ] {
            let r = read_step(&fixture(name), 1.0).unwrap();
            let found = (r.breps.len(), r.meshes.len());
            assert_eq!(found, (1, 0), "{name}: {:?}", r.notes);
            let measured = crate::finish::measure(&r.breps[0], None).unwrap().volume;
            let off = measured / volume - 1.0;
            assert!(off.abs() < 1e-9, "{name}: {measured}");
            for tolerance in [0.3, 0.05, 0.02, 0.005] {
                let stats = r.breps[0].to_mesh(tolerance).unwrap().stats();
                assert!(stats.is_watertight, "{name} at {tolerance}: {stats:?}");
            }
        }
    }

    /// Faces that go all the way round an axis, written by OpenCascade, with its volumes.
    #[test]
    fn faces_that_go_round_an_axis_become_solids() {
        let ring = fixture("torus.step");
        let start = ring.find("EDGE_LOOP").unwrap();
        let end = start + ring[start..].find(';').unwrap();
        let bare_ring = format!("{}VERTEX_LOOP('',#22){}", &ring[..start], &ring[end..]);
        let files = [
            // Rounded ends, one of whose loops the file has the wrong way round; a ring groove
            // that a keyway cuts through; and a cross hole that cuts the shaft's seam in two.
            ("a shaft", fixture("shaft.step"), 1422.578268586),
            // A corner cut off across the seam, and a hole beside the poles.
            ("a ball", fixture("ball_cuts.step"), 806.847316166),
            // A round scoop whose edge passes so near the pole that its angle jumps there.
            ("a scooped ball", fixture("near_pole.step"), 176.130986686),
            // A notch cuts the edge of a round dent, a closed curve, and what is left of it runs on
            // through the curve's start. Trimmed the wrong way round, the volume is 10% off.
            ("a dented cone", fixture("past_start.step"), 164.670162999),
            // Hollow cones, and hollow pyramids, that touch at their tips.
            (
                "touching tips",
                fixture("touching_tips.step"),
                3629.427748532,
            ),
            // Rings, closed both ways: with a corner cut out, whole, and whole with no edges.
            ("a cut ring", fixture("ring_cut.step"), 463.721198177),
            ("a ring", ring, 9869.604401089),
            ("a ring without edges", bare_ring, 9869.604401089),
            // As programs write it that give the loops of a face and no seam.
            ("a cone", fixture("cone_no_seams.step"), 214.915007998),
        ];
        for (name, text, occ_volume) in files {
            let r = read_step(&text, 1.0).unwrap();
            assert_eq!(
                (r.breps.len(), r.meshes.len()),
                (1, 0),
                "{name}: {:?}",
                r.notes
            );
            let measured = crate::finish::measure(&r.breps[0], None).unwrap().volume;
            assert!(
                (measured / occ_volume - 1.0).abs() < 1e-6,
                "{name}: {measured}"
            );
            let mesh = r.breps[0].to_mesh(0.01).unwrap();
            assert!(mesh.stats().is_watertight, "{name}: {:?}", mesh.stats());
            let v = volume(&mesh);
            assert!(
                (v / occ_volume - 1.0).abs() < 5e-3,
                "{name}: mesh volume {v}"
            );
        }
    }

    /// Two edges of a sliver of a face, so close that a coarse mesh makes them one line with four
    /// triangles on it.
    #[test]
    fn a_sliver_of_a_face_does_not_fold_the_mesh() {
        let r = read_step(&fixture("sliver.step"), 1.0).unwrap();
        assert_eq!((r.breps.len(), r.meshes.len()), (1, 0), "{:?}", r.notes);
        for tolerance in [0.2, 0.09, 0.02] {
            let stats = r.breps[0].to_mesh(tolerance).unwrap().stats();
            assert!(stats.is_watertight, "at {tolerance}: {stats:?}");
        }
    }

    /// A hole that cuts 0.0004 mm into the rim of a cavity, through a window 0.05 mm long between
    /// two arcs that both mesh as the line between its corners.
    #[test]
    fn a_hole_that_just_cuts_into_a_cavity_comes_in_as_a_solid() {
        let text = fixture("grazing_hole.step");
        let r = read_step(&text, 1.0).unwrap();
        assert_eq!((r.breps.len(), r.meshes.len()), (1, 0), "{:?}", r.notes);
        let volume = crate::finish::measure(&r.breps[0], None).unwrap().volume;
        assert!((volume - 344.215371).abs() < 1e-5, "{volume}");
        for tolerance in [0.2, 0.05, 0.02, 0.002] {
            let stats = r.breps[0].to_mesh(tolerance).unwrap().stats();
            assert!(stats.is_watertight, "at {tolerance}: {stats:?}");
            // The mesh that drawings are made from.
            let faced = crate::brep::tessellate_solid_faces(r.breps[0].solid(), tolerance).unwrap();
            let stats = Mesh::new(faced.vertices, faced.faces).unwrap().stats();
            assert!(stats.is_watertight, "faces at {tolerance}: {stats:?}");
        }
        // With one arc for both sides the window has no width, and the solid isn't sound.
        let shut = text.replace("('',#501,#503,#537,.T.)", "('',#501,#503,#505,.T.)");
        assert_ne!(shut, text);
        let r = read_step(&shut, 1.0).unwrap();
        assert_eq!((r.breps.len(), r.meshes.len()), (0, 1), "{:?}", r.notes);
        let note = r.notes.concat();
        assert!(note.contains("imported as a mesh, not an exact"), "{note}");
    }

    #[test]
    fn locust_step_files_read_back() {
        let a =
            Brep::box_centered(DVec3::new(0.0, 0.0, 5.0), DVec3::new(40.0, 30.0, 10.0)).unwrap();
        let b = Brep::cylinder(DVec3::new(0.0, 0.0, 4.0), 6.0, 20.0).unwrap();
        let ball = Brep::sphere(DVec3::new(50.0, 0.0, 0.0), 8.0).unwrap();
        let union = a.union(&b, 0.01).unwrap();
        // Far from the origin, as survey coordinates are.
        let far = Brep::box_centered(DVec3::new(3.0e6, 1.0e6, 0.0), DVec3::splat(10.0)).unwrap();
        for brep in [union, ball, far] {
            let mut buf = Vec::new();
            write_step(&[&brep], &mut buf).unwrap();
            let r = read_step(std::str::from_utf8(&buf).unwrap(), 1.0).unwrap();
            assert_eq!(r.breps.len(), 1, "{:?}", r.notes);
            assert_eq!(r.breps[0].stats().shell_count, 1);
            let (m0, m1) = (fine_mesh(&brep), fine_mesh(&r.breps[0]));
            assert!(m1.stats().is_watertight);
            let (v0, v1) = (volume(&m0), volume(&m1));
            assert!((v0 - v1).abs() < 1e-3 * v0, "volume {v0} vs {v1}");
            // Not the middles of the meshes: a ball read back has its mesh points elsewhere.
            let [c0, c1] =
                [&brep, &r.breps[0]].map(|b| crate::finish::measure(b, None).unwrap().centroid);
            assert!(c0.distance(c1) < 1e-6, "{c0} vs {c1}");
        }

        let mesh = Mesh::box_centered(DVec3::ZERO, DVec3::splat(2.0)).unwrap();
        let mut buf = Vec::new();
        write_mesh_step_faceted(&mesh, &mut buf).unwrap();
        let r = read_step(std::str::from_utf8(&buf).unwrap(), 1.0).unwrap();
        assert!(r.breps.is_empty());
        assert_eq!(r.meshes[0].faces().len(), 12);
        assert!(r.meshes[0].stats().is_watertight);
    }

    /// The volume and the fine mesh of the one solid in a file.
    fn only_solid(text: &str) -> (f64, Mesh) {
        let r = read_step(text, 1.0).unwrap();
        assert_eq!((r.breps.len(), r.meshes.len()), (1, 0), "{:?}", r.notes);
        let volume = crate::finish::measure(&r.breps[0], None).unwrap().volume;
        (volume, r.breps[0].to_mesh(0.002).unwrap())
    }

    #[test]
    fn holes_inside_a_solid_are_taken_away_whichever_way_they_are_stored() {
        // A box with a ball and a cone hollowed out of it.
        let text = fixture("hollow.step");
        assert_eq!(text.matches("ORIENTED_CLOSED_SHELL").count(), 2);
        // The same solid with the ball's one face, and the flag of its shell, both the other way.
        let (_, flag) = text.split_once("ORIENTED_CLOSED_SHELL('',*,").unwrap();
        let (hole, _) = flag.split_once(',').unwrap();
        let (_, face) = text
            .split_once(&format!("{hole} = CLOSED_SHELL('',("))
            .unwrap();
        let (face, _) = face.split_once(')').unwrap();
        let at = text.find(&format!("{face} = ADVANCED_FACE")).unwrap();
        let end = at + text[at..].find(';').unwrap();
        let turned = format!(
            "{}{}{}",
            &text[..at],
            text[at..end].replace(".T.", ".F."),
            &text[end..]
        );
        assert_ne!(text, turned);
        let flag = format!("ORIENTED_CLOSED_SHELL('',*,{hole},.F.)");
        assert!(turned.contains(&flag));
        let turned = turned.replace(&flag, &flag.replace(".F.", ".T."));
        for text in [text, turned] {
            let (measured, mesh) = only_solid(&text);
            assert!((measured / 1686.112098 - 1.0).abs() < 1e-7, "{measured}");
            assert!(mesh.stats().is_watertight);
            assert!((volume(&mesh) / 1686.112098 - 1.0).abs() < 1e-3);
        }
    }

    #[test]
    fn files_in_inches_are_as_exact_as_in_millimetres() {
        // A 12 mm box with a round hole through it and a ball inside.
        let (measured, mesh) = only_solid(&fixture("hollow_inch.step"));
        assert!((measured / 1577.727151 - 1.0).abs() < 1e-7, "{measured}");
        assert!(mesh.stats().is_watertight);
        let bounds = mesh.bbox().unwrap();
        assert!((DVec3::from(bounds.min) + 6.0).abs().max_element() < 1e-9);
        assert!((DVec3::from(bounds.max) - 6.0).abs().max_element() < 1e-9);
        // Too big for exact solids, it is meshed instead.
        let huge = read_step(&fixture("hollow_inch.step"), 1e6).unwrap();
        assert_eq!((huge.breps.len(), huge.meshes.len()), (0, 1));
        // The ball has no edges to take a size from, and still isn't meshed to 0.01 mm.
        assert!(huge.meshes[0].faces().len() < 100_000);
        // Nor would a ring 500 m across, grown to all of that before it is built.
        let ring = read_step(&fixture("torus.step"), 1e4).unwrap();
        assert_eq!((ring.breps.len(), ring.meshes.len()), (1, 0));
        let v = crate::finish::measure(&ring.breps[0], None).unwrap().volume;
        assert!((v / 9869.604401089e12 - 1.0).abs() < 1e-9, "{v}");
        let huge = read_step(&fixture("torus.step"), 1e6).unwrap();
        assert_eq!((huge.breps.len(), huge.meshes.len()), (0, 1));
        // Nor does a ball on its own have a corner to tell that it is too big.
        let huge = read_step(&fixture("sphere.step"), 1e6).unwrap();
        assert_eq!((huge.breps.len(), huge.meshes.len()), (0, 1));
    }

    #[test]
    fn every_length_in_a_file_is_scaled_and_nothing_else() {
        let scaled = |text: &str| {
            let mut entity: EntityInstance = text.parse().unwrap();
            for_each_length(std::slice::from_mut(&mut entity), |x| *x *= 10.0);
            entity
        };
        for (from, to) in [
            (
                "#1=CARTESIAN_POINT('',(1.5,-2.,3));",
                "#1=CARTESIAN_POINT('',(15.,-20.,30.));",
            ),
            (
                "#1=DIRECTION('',(0.6,0.8,0.));",
                "#1=DIRECTION('',(0.6,0.8,0.));",
            ),
            ("#1=VECTOR('',#2,4.);", "#1=VECTOR('',#2,40.);"),
            ("#1=CIRCLE('',#2,4.);", "#1=CIRCLE('',#2,40.);"),
            ("#1=ELLIPSE('',#2,4.,3.);", "#1=ELLIPSE('',#2,40.,30.);"),
            ("#1=HYPERBOLA('',#2,4.,3.);", "#1=HYPERBOLA('',#2,40.,30.);"),
            ("#1=PARABOLA('',#2,4.);", "#1=PARABOLA('',#2,40.);"),
            (
                "#1=CONICAL_SURFACE('',#2,4.,0.5);",
                "#1=CONICAL_SURFACE('',#2,40.,0.5);",
            ),
            (
                "#1=CYLINDRICAL_SURFACE('',#2,4.);",
                "#1=CYLINDRICAL_SURFACE('',#2,40.);",
            ),
            (
                "#1=SPHERICAL_SURFACE('',#2,4.);",
                "#1=SPHERICAL_SURFACE('',#2,40.);",
            ),
            (
                "#1=TOROIDAL_SURFACE('',#2,4.,3.);",
                "#1=TOROIDAL_SURFACE('',#2,40.,30.);",
            ),
        ] {
            assert_eq!(scaled(from), to.parse().unwrap(), "{from}");
        }
    }

    #[test]
    fn holes_stay_in_solids_that_come_in_as_meshes() {
        // One faceted box inside another, facing either way.
        let shell = |size: f64, from: usize| {
            let cube = Mesh::box_centered(DVec3::ZERO, DVec3::splat(size)).unwrap();
            let mut file = Vec::new();
            write_mesh_step_faceted(&cube, &mut file).unwrap();
            let file = String::from_utf8(file).unwrap();
            let own = file.split_once("#17 = CLOSED_SHELL").unwrap().1;
            let own = format!("#17 = CLOSED_SHELL{}", own.split_once("ENDSEC;").unwrap().0);
            // Entity numbers of its own.
            let mut parts = own.split('#');
            let mut moved = parts.next().unwrap().to_string();
            for part in parts {
                let digits = part.find(|c: char| !c.is_ascii_digit()).unwrap();
                let id: usize = part[..digits].parse().unwrap();
                moved.push_str(&format!("#{}{}", id + from, &part[digits..]));
            }
            (file, moved)
        };
        let (file, _) = shell(10.0, 0);
        let (_, hole) = shell(4.0, 100_000);
        let file = file.replace(
            "#16 = FACETED_BREP('',#17);",
            &format!("#16 = BREP_WITH_VOIDS('',#17,(#99999));\n#99999 = ORIENTED_CLOSED_SHELL('',*,#100017,.F.);\n{hole}"),
        );
        let r = read_step(&file, 1.0).unwrap();
        assert_eq!((r.breps.len(), r.meshes.len()), (0, 1), "{:?}", r.notes);
        assert!(r.meshes[0].stats().is_watertight);
        assert!((volume(&r.meshes[0]) - (1000.0 - 64.0)).abs() < 1e-9);

        // A shell can also be stored facing the way it should.
        let away = file.replace("#100017,.F.)", "#100017,.T.)");
        let r = read_step(&away, 1.0).unwrap();
        assert!((volume(&r.meshes[0]) - (1000.0 + 64.0)).abs() < 1e-9);
    }

    #[test]
    fn a_solid_in_separate_pieces_reads_back_whole() {
        let rod = Brep::cylinder(DVec3::ZERO, 3.0, 10.0).unwrap();
        let slot =
            Brep::box_centered(DVec3::new(0.0, 0.0, 4.0), DVec3::new(9.0, 9.0, 2.0)).unwrap();
        let pieces = rod.difference(&slot, 0.01).unwrap();
        assert_eq!(pieces.stats().shell_count, 2);
        let mut file = Vec::new();
        write_step(&[&pieces], &mut file).unwrap();
        let (measured, mesh) = only_solid(std::str::from_utf8(&file).unwrap());
        let exact = std::f64::consts::PI * 9.0 * 8.0;
        assert!((measured / exact - 1.0).abs() < 1e-8, "{measured}");
        assert!(mesh.stats().is_watertight);
    }

    #[test]
    fn bad_files_are_refused_cleanly() {
        let refused = |text: &str| read_step(text, 1.0).unwrap_err().to_string();
        let file = |data: &str| {
            format!(
                "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('test'),'2;1');\nFILE_NAME('t','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n{data}\nENDSEC;\nEND-ISO-10303-21;\n"
            )
        };
        assert!(refused("hello").contains("ISO-10303-21"));
        assert!(refused("").contains("ISO-10303-21"));
        let deep = file(&format!(
            "#1=A({}1{});",
            "(".repeat(100_000),
            ")".repeat(100_000)
        ));
        assert!(refused(&deep).contains("nest"));
        // Brackets inside strings don't count.
        let quoted = file(&format!(
            "#1=CARTESIAN_POINT('{}',(0.,0.,0.));",
            "(".repeat(1000)
        ));
        assert!(refused(&quoted).contains("no shells"));
        let plate = fixture("plate_holes.step");
        let truncated = &plate[..plate.len() / 2];
        assert!(!refused(truncated).is_empty());
        let msg = refused(&file("#1=CARTESIAN_POINT('',(0.,0.,0.));"));
        assert!(msg.contains("no shells"), "{msg}");
        // A shell whose faces point at entities that are not there.
        let msg = refused(&file(
            "#1=CLOSED_SHELL('',(#2,#3));\n#2=ADVANCED_FACE('',(#9),#8,.T.);",
        ));
        assert!(msg.contains("none of its shells"), "{msg}");
        // Coordinates past what a solid can hold.
        let huge = plate.replacen(
            "CARTESIAN_POINT('',(0.,0.,0.))",
            "CARTESIAN_POINT('',(1.E300,0.,0.))",
            1,
        );
        let _ = read_step(&huge, 1.0);
        let _ = read_step(&plate, 1e300);
    }
}
