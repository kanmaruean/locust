//! Shells with curved faces (`IfcAdvancedBrep`, `IfcFaceSurface`), read as exact solids. IFC has
//! these entities from STEP (ISO 10303-42), only without their names, so a shell is written out
//! as STEP text, in millimetres, and read by `step_import`.

use std::collections::HashMap;
use std::fmt::Write as _;

use glam::{DMat4, DVec3, Vec4Swizzles};

use super::curves::SAME;
use super::file::Entity;
use super::{MAX_DEPTH, Piece, Reader, Res};
use crate::brep::Brep;
use crate::geometry::Mesh;
use crate::step_import::read_step_solids;

/// STEP text as it grows, and the numbers its entities got.
struct Step<'r, 'a> {
    reader: &'r Reader<'a>,
    text: String,
    last: usize,
    /// STEP numbers of IFC entities written as they stand.
    done: HashMap<u64, usize>,
    /// Vertices by their place and straight edges by their vertices, for loops of plain corners.
    corners: HashMap<[u64; 3], usize>,
    lines: HashMap<(usize, usize), usize>,
}

fn list(ids: &[usize]) -> String {
    ids.iter()
        .map(|i| format!("#{i}"))
        .collect::<Vec<_>>()
        .join(",")
}

/// A STEP real, which has a point even before an exponent.
fn real(x: f64) -> String {
    let text = format!("{x:?}");
    match text.split_once('e') {
        Some((digits, power)) if !digits.contains('.') => format!("{digits}.0E{power}"),
        _ => text.replace('e', "E"),
    }
}

fn numbers(xs: &[f64]) -> String {
    xs.iter().map(|&x| real(x)).collect::<Vec<_>>().join(",")
}

fn counts(xs: &[f64]) -> String {
    xs.iter()
        .map(|x| format!("{}", *x as i64))
        .collect::<Vec<_>>()
        .join(",")
}

fn flag(yes: bool) -> &'static str {
    if yes { ".T." } else { ".F." }
}

impl Step<'_, '_> {
    fn add(&mut self, record: std::fmt::Arguments<'_>) -> usize {
        self.last += 1;
        writeln!(self.text, "#{}={record};", self.last).expect("writing to a string");
        self.last
    }

    fn point(&mut self, p: DVec3) -> usize {
        self.add(format_args!(
            "CARTESIAN_POINT('',({}))",
            numbers(&p.to_array())
        ))
    }

    fn direction(&mut self, d: DVec3) -> usize {
        self.add(format_args!("DIRECTION('',({}))", numbers(&d.to_array())))
    }

    fn axes(&mut self, m: &DMat4) -> usize {
        let origin = self.point(m.w_axis.xyz());
        let (z, x) = (
            self.direction(m.z_axis.xyz()),
            self.direction(m.x_axis.xyz()),
        );
        self.add(format_args!("AXIS2_PLACEMENT_3D('',#{origin},#{z},#{x})"))
    }

    fn line(&mut self, from: DVec3, along: DVec3) -> Res<usize> {
        let unit = along.try_normalize().ok_or("an edge has no direction")?;
        let (p, d) = (self.point(from), self.direction(unit));
        let v = self.add(format_args!("VECTOR('',#{d},{})", real(along.length())));
        Ok(self.add(format_args!("LINE('',#{p},#{v})")))
    }

    /// A chain of straight pieces, as a spline that is straight between its knots.
    fn chain(&mut self, points: &[DVec3]) -> Res<usize> {
        if let [a, b] = points {
            return self.line(*a, *b - *a);
        }
        if points.len() < 2 {
            return Err("an edge has no length".into());
        }
        let poles: Vec<usize> = points.iter().map(|&p| self.point(p)).collect();
        let n = points.len();
        let times: Vec<f64> = (0..n)
            .map(|i| if i == 0 || i == n - 1 { 2.0 } else { 1.0 })
            .collect();
        let knots: Vec<f64> = (0..n).map(|i| i as f64).collect();
        Ok(self.add(format_args!(
            "B_SPLINE_CURVE_WITH_KNOTS('',1,({}),.UNSPECIFIED.,.F.,.F.,({}),({}),.UNSPECIFIED.)",
            list(&poles),
            counts(&times),
            numbers(&knots)
        )))
    }

    /// Curve `id`, moved by `m` (a turn and a shift).
    fn curve(&mut self, id: u64, m: &DMat4) -> Res<usize> {
        let _guard = self.reader.deeper()?;
        let reader = self.reader;
        let e = reader.file.get(id)?;
        let poles = |step: &mut Self, ids: Vec<u64>| -> Res<Vec<usize>> {
            ids.into_iter()
                .map(|p| Ok(step.point(m.transform_point3(reader.point(p)?))))
                .collect()
        };
        match e.kind {
            "IFCLINE" => {
                let (from, along) = (reader.point(e.need(0)?)?, reader.vector(e.need(1)?)?);
                self.line(m.transform_point3(from), m.transform_vector3(along))
            }
            "IFCCIRCLE" | "IFCELLIPSE" => {
                let axes = self.axes(&(*m * reader.axes(e.need(0)?)?));
                let a = e.need_number(1)? * reader.mm;
                if e.kind == "IFCCIRCLE" {
                    return Ok(self.add(format_args!("CIRCLE('',#{axes},{})", real(a))));
                }
                let b = e.need_number(2)? * reader.mm;
                Ok(self.add(format_args!("ELLIPSE('',#{axes},{},{})", real(a), real(b))))
            }
            // An edge ends at its vertices, so what trims its curve says nothing new.
            "IFCTRIMMEDCURVE" | "IFCSURFACECURVE" | "IFCSEAMCURVE" | "IFCINTERSECTIONCURVE" => {
                self.curve(e.need(0)?, m)
            }
            "IFCPOLYLINE" => {
                let points = e
                    .refs(0)
                    .into_iter()
                    .map(|p| Ok(m.transform_point3(reader.point(p)?)))
                    .collect::<Res<Vec<_>>>()?;
                self.chain(&points)
            }
            "IFCBSPLINECURVEWITHKNOTS" | "IFCRATIONALBSPLINECURVEWITHKNOTS" => {
                let poles = list(&poles(self, e.refs(1))?);
                let degree = e.need_number(0)?;
                let shape = format!(
                    "{degree},({poles}),.UNSPECIFIED.,{},.F.",
                    flag(e.flag(3, false))
                );
                let knots = format!(
                    "({}),({}),.UNSPECIFIED.",
                    counts(&e.arg(5).numbers()),
                    numbers(&e.arg(6).numbers())
                );
                if e.kind == "IFCBSPLINECURVEWITHKNOTS" {
                    return Ok(self.add(format_args!(
                        "B_SPLINE_CURVE_WITH_KNOTS('',{shape},{knots})"
                    )));
                }
                let weights = numbers(&e.arg(8).numbers());
                Ok(self.add(format_args!(
                    "(BOUNDED_CURVE()B_SPLINE_CURVE({shape})B_SPLINE_CURVE_WITH_KNOTS({knots})CURVE()\
                     GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE(({weights}))REPRESENTATION_ITEM(''))"
                )))
            }
            other => Err(reader.unread(other)),
        }
    }

    /// The curve of an open or closed profile, in space.
    fn profile_curve(&mut self, id: u64, m: &DMat4) -> Res<usize> {
        let e = self.reader.file.get(id)?;
        match e.kind {
            "IFCARBITRARYOPENPROFILEDEF" | "IFCARBITRARYCLOSEDPROFILEDEF" => {
                self.curve(e.need(2)?, m)
            }
            other => Err(self.reader.unread(other)),
        }
    }

    fn surface(&mut self, id: u64) -> Res<usize> {
        if let Some(&done) = self.done.get(&id) {
            return Ok(done);
        }
        let reader = self.reader;
        let e = reader.file.get(id)?;
        let mm = reader.mm;
        let axes = |step: &mut Self| -> Res<usize> { Ok(step.axes(&reader.axes(e.need(0)?)?)) };
        let out = match e.kind {
            "IFCPLANE" => {
                let axes = axes(self)?;
                self.add(format_args!("PLANE('',#{axes})"))
            }
            "IFCCYLINDRICALSURFACE" | "IFCSPHERICALSURFACE" => {
                let (axes, r) = (axes(self)?, e.need_number(1)? * mm);
                let name = if e.kind == "IFCSPHERICALSURFACE" {
                    "SPHERICAL_SURFACE"
                } else {
                    "CYLINDRICAL_SURFACE"
                };
                self.add(format_args!("{name}('',#{axes},{})", real(r)))
            }
            "IFCTOROIDALSURFACE" => {
                let (axes, r, tube) = (axes(self)?, e.need_number(1)? * mm, e.need_number(2)? * mm);
                self.add(format_args!(
                    "TOROIDAL_SURFACE('',#{axes},{},{})",
                    real(r),
                    real(tube)
                ))
            }
            "IFCSURFACEOFLINEAREXTRUSION" => {
                let place = reader.axes_or_none(&e, 1)?;
                let along = reader
                    .direction(e.need(2)?)
                    .ok_or("a surface has no direction")?;
                let curve = self.profile_curve(e.need(0)?, &place)?;
                let along = self.direction(place.transform_vector3(along));
                let depth = e.need_number(3)? * mm;
                let vector = self.add(format_args!("VECTOR('',#{along},{})", real(depth)));
                self.add(format_args!(
                    "SURFACE_OF_LINEAR_EXTRUSION('',#{curve},#{vector})"
                ))
            }
            "IFCSURFACEOFREVOLUTION" => {
                let place = reader.axes_or_none(&e, 1)?;
                let axis = reader.file.get(e.need(2)?)?;
                let center = place.transform_point3(reader.point(axis.need(0)?)?);
                let along = axis
                    .link(1)
                    .and_then(|d| reader.direction(d))
                    .unwrap_or(DVec3::Z);
                let curve = self.profile_curve(e.need(0)?, &place)?;
                let (p, d) = (
                    self.point(center),
                    self.direction(place.transform_vector3(along)),
                );
                let axis = self.add(format_args!("AXIS1_PLACEMENT('',#{p},#{d})"));
                self.add(format_args!("SURFACE_OF_REVOLUTION('',#{curve},#{axis})"))
            }
            "IFCBSPLINESURFACEWITHKNOTS" | "IFCRATIONALBSPLINESURFACEWITHKNOTS" => {
                let mut rows = Vec::new();
                for row in e.arg(2).as_list() {
                    let poles = row
                        .refs()
                        .into_iter()
                        .map(|p| Ok(self.point(reader.point(p)?)))
                        .collect::<Res<Vec<_>>>()?;
                    rows.push(format!("({})", list(&poles)));
                }
                let (u, v) = (e.need_number(0)?, e.need_number(1)?);
                let closed = |i: usize| flag(e.flag(i, false));
                let shape = format!(
                    "{u},{v},({}),.UNSPECIFIED.,{},{},.F.",
                    rows.join(","),
                    closed(4),
                    closed(5)
                );
                let (times, knots) = (
                    |i: usize| counts(&e.arg(i).numbers()),
                    |i: usize| numbers(&e.arg(i).numbers()),
                );
                let knots = format!(
                    "({}),({}),({}),({}),.UNSPECIFIED.",
                    times(7),
                    times(8),
                    knots(9),
                    knots(10)
                );
                if e.kind == "IFCBSPLINESURFACEWITHKNOTS" {
                    self.add(format_args!(
                        "B_SPLINE_SURFACE_WITH_KNOTS('',{shape},{knots})"
                    ))
                } else {
                    let weights: Vec<String> = e
                        .arg(12)
                        .as_list()
                        .iter()
                        .map(|row| format!("({})", numbers(&row.numbers())))
                        .collect();
                    self.add(format_args!(
                        "(BOUNDED_SURFACE()B_SPLINE_SURFACE({shape})B_SPLINE_SURFACE_WITH_KNOTS({knots})\
                         GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_SURFACE(({}))REPRESENTATION_ITEM('')SURFACE())",
                        weights.join(",")
                    ))
                }
            }
            other => return Err(reader.unread(other)),
        };
        self.done.insert(id, out);
        Ok(out)
    }

    fn corner(&mut self, p: DVec3) -> usize {
        // Nought and minus nought are one place.
        let key = (p + DVec3::ZERO).to_array().map(f64::to_bits);
        if let Some(&done) = self.corners.get(&key) {
            return done;
        }
        let point = self.point(p);
        let out = self.add(format_args!("VERTEX_POINT('',#{point})"));
        self.corners.insert(key, out);
        out
    }

    fn vertex(&mut self, id: u64) -> Res<usize> {
        if let Some(&done) = self.done.get(&id) {
            return Ok(done);
        }
        let e = self.reader.file.get(id)?;
        if e.kind != "IFCVERTEXPOINT" {
            return Err(self.reader.unread(e.kind));
        }
        let point = self.reader.point(e.need(0)?)?;
        let out = self.corner(point);
        self.done.insert(id, out);
        Ok(out)
    }

    fn edge(&mut self, id: u64) -> Res<usize> {
        if let Some(&done) = self.done.get(&id) {
            return Ok(done);
        }
        let e = self.reader.file.get(id)?;
        if e.kind != "IFCEDGECURVE" {
            return Err(self.reader.unread(e.kind));
        }
        let (a, b) = (self.vertex(e.need(0)?)?, self.vertex(e.need(1)?)?);
        let mut same = e.flag(3, true);
        let mut curve = e.need(2)?;
        // A trimmed curve that runs against the curve it is part of turns the edge with it.
        let mut steps = 0;
        while matches!(
            self.reader.file.kind(curve),
            "IFCTRIMMEDCURVE" | "IFCSURFACECURVE" | "IFCSEAMCURVE" | "IFCINTERSECTIONCURVE"
        ) {
            steps += 1;
            if steps > MAX_DEPTH {
                return Err("curves are nested in a circle".into());
            }
            let c = self.reader.file.get(curve)?;
            same ^= c.kind == "IFCTRIMMEDCURVE" && !c.flag(3, true);
            curve = c.need(0)?;
        }
        let curve = self.curve(curve, &DMat4::IDENTITY)?;
        let out = self.add(format_args!(
            "EDGE_CURVE('',#{a},#{b},#{curve},{})",
            flag(same)
        ));
        self.done.insert(id, out);
        Ok(out)
    }

    fn face_loop(&mut self, id: u64) -> Res<usize> {
        let e = self.reader.file.get(id)?;
        let mut edges = Vec::new();
        match e.kind {
            "IFCEDGELOOP" => {
                for id in e.refs(0) {
                    let oriented = self.reader.file.get(id)?;
                    let edge = self.edge(oriented.need(2)?)?;
                    edges.push(self.add(format_args!(
                        "ORIENTED_EDGE('',*,*,#{edge},{})",
                        flag(oriented.flag(3, true))
                    )));
                }
            }
            "IFCPOLYLOOP" => {
                let mut points = e
                    .refs(0)
                    .into_iter()
                    .map(|p| self.reader.point(p))
                    .collect::<Res<Vec<_>>>()?;
                points.dedup_by(|a, b| a.distance(*b) < SAME);
                for (i, &p) in points.iter().enumerate() {
                    let q = points[(i + 1) % points.len()];
                    let (a, b) = (self.corner(p), self.corner(q));
                    if a == b {
                        continue;
                    }
                    let (edge, along) = match (self.lines.get(&(a, b)), self.lines.get(&(b, a))) {
                        (Some(&edge), _) => (edge, true),
                        (None, Some(&edge)) => (edge, false),
                        (None, None) => {
                            let line = self.line(p, q - p)?;
                            let edge =
                                self.add(format_args!("EDGE_CURVE('',#{a},#{b},#{line},.T.)"));
                            self.lines.insert((a, b), edge);
                            (edge, true)
                        }
                    };
                    edges.push(self.add(format_args!(
                        "ORIENTED_EDGE('',*,*,#{edge},{})",
                        flag(along)
                    )));
                }
            }
            other => return Err(self.reader.unread(other)),
        }
        Ok(self.add(format_args!("EDGE_LOOP('',({}))", list(&edges))))
    }

    /// Refuse a face on a spline surface with spline edges that leave the box around the surface.
    /// Some programs write the poles of rational curves twice too far out, and meshing a face
    /// with such edges never ends.
    fn edges_on_surface(&self, face: &Entity) -> Res<()> {
        let reader = self.reader;
        let surface = reader.file.get(face.need(1)?)?;
        if !surface.kind.contains("BSPLINESURFACE") {
            return Ok(());
        }
        let (mut low, mut high) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        for pole in surface.arg(2).as_list().iter().flat_map(|row| row.refs()) {
            let p = reader.point(pole)?;
            (low, high) = (low.min(p), high.max(p));
        }
        let room = low.distance(high) * 0.02 + SAME;
        for bound in face.refs(0) {
            let around = reader.file.get(reader.file.get(bound)?.need(0)?)?;
            for edge in around.refs(0) {
                let Some(edge) = reader.file.get(edge)?.link(2) else {
                    continue;
                };
                let Some(curve) = reader.file.get(edge)?.link(2) else {
                    continue;
                };
                let points = reader.curve(curve).map(|c| c.points).unwrap_or_default();
                if points
                    .iter()
                    .any(|p| p.cmplt(low - room).any() || p.cmpgt(high + room).any())
                {
                    return Err("a face's edges are not on its surface".into());
                }
            }
        }
        Ok(())
    }

    /// Whether a face's outer loop runs the wrong way round the face's own normal, as some
    /// programs write it. `false` where the loop cannot tell.
    fn runs_backwards(&self, face: &Entity) -> Res<bool> {
        let reader = self.reader;
        let bounds = face
            .refs(0)
            .into_iter()
            .map(|b| reader.file.get(b))
            .collect::<Res<Vec<_>>>()?;
        let Some(bound) = bounds
            .iter()
            .find(|b| b.kind == "IFCFACEOUTERBOUND")
            .or(bounds.first())
        else {
            return Ok(false);
        };
        let mut corners = Vec::new();
        for id in reader.file.get(bound.need(0)?)?.refs(0) {
            let oriented = reader.file.get(id)?;
            if oriented.kind != "IFCORIENTEDEDGE" {
                return Ok(false);
            }
            let edge = reader.file.get(oriented.need(2)?)?;
            let along = oriented.flag(3, true);
            let vertex = reader.file.get(edge.need(if along { 0 } else { 1 })?)?;
            let start = reader.point(vertex.need(0)?)?;
            let curve = edge.need(2)?;
            let whole =
                edge.need(0)? == edge.need(1)? || reader.file.kind(curve).contains("BSPLINE");
            corners.push(start);
            if let Ok(path) = if whole {
                reader.curve(curve)
            } else {
                Err("".into())
            } {
                let mut points = path.points;
                if along != edge.flag(3, true) {
                    points.reverse();
                }
                corners.extend(points);
            }
        }
        let Some(&first) = corners.first() else {
            return Ok(false);
        };
        let turn: DVec3 = corners
            .windows(2)
            .map(|w| (w[0] - first).cross(w[1] - first))
            .sum();
        let around: f64 = corners
            .iter()
            .zip(corners.iter().cycle().skip(1))
            .map(|(a, b)| a.distance(*b))
            .sum();
        // A thin loop, or one that winds round a tube, says little.
        if turn.length() < 0.01 * around * around {
            return Ok(false);
        }
        let surface = reader.file.get(face.need(1)?)?;
        let normal = match surface.kind {
            "IFCPLANE" => reader.axes(surface.need(0)?)?.z_axis.xyz(),
            "IFCBSPLINESURFACEWITHKNOTS" | "IFCRATIONALBSPLINESURFACEWITHKNOTS" => {
                let mut rows = Vec::new();
                for row in surface.arg(2).as_list() {
                    rows.push(
                        row.refs()
                            .into_iter()
                            .map(|p| reader.point(p))
                            .collect::<Res<Vec<_>>>()?,
                    );
                }
                let turns = rows.windows(2).flat_map(|r| {
                    let n = r[0].len().min(r[1].len());
                    (1..n).map(|j| (r[1][j] - r[0][j - 1]).cross(r[0][j] - r[1][j - 1]))
                });
                turns.sum()
            }
            _ => return Ok(false),
        };
        let agree = turn.normalize_or_zero().dot(normal.normalize_or_zero());
        let same = face.flag(2, true) == bound.flag(1, true);
        Ok(agree.abs() > 0.5 && (agree > 0.0) != same)
    }

    fn shell(&mut self, id: u64) -> Res<usize> {
        let e = self.reader.file.get(id)?;
        let mut faces = Vec::new();
        for face in e.refs(0) {
            let face = self.reader.file.get(face)?;
            if !matches!(face.kind, "IFCADVANCEDFACE" | "IFCFACESURFACE") {
                return Err(self
                    .reader
                    .unread("a shell of curved faces and faces without a surface"));
            }
            let backwards = self.runs_backwards(&face)?;
            let mut bounds = Vec::new();
            for id in face.refs(0) {
                let bound = self.reader.file.get(id)?;
                let around = self.face_loop(bound.need(0)?)?;
                let name = if bound.kind == "IFCFACEOUTERBOUND" {
                    "FACE_OUTER_BOUND"
                } else {
                    "FACE_BOUND"
                };
                bounds.push(self.add(format_args!(
                    "{name}('',#{around},{})",
                    flag(bound.flag(1, true) != backwards)
                )));
            }
            self.edges_on_surface(&face)?;
            let surface = self.surface(face.need(1)?)?;
            let same = flag(face.flag(2, true));
            faces.push(self.add(format_args!(
                "ADVANCED_FACE('',({}),#{surface},{same})",
                list(&bounds)
            )));
        }
        let name = if e.kind == "IFCCLOSEDSHELL" {
            "CLOSED_SHELL"
        } else {
            "OPEN_SHELL"
        };
        Ok(self.add(format_args!("{name}('',({}))", list(&faces))))
    }
}

impl Reader<'_> {
    /// A closed shell with curved faces, and the shells of the hollows in it, as exact solids.
    fn exact_solids(&self, shell: u64, voids: &[u64]) -> Res<Vec<Brep>> {
        let mut step = Step {
            reader: self,
            text: String::new(),
            last: 0,
            done: HashMap::new(),
            corners: HashMap::new(),
            lines: HashMap::new(),
        };
        let outer = step.shell(shell)?;
        if voids.is_empty() {
            step.add(format_args!("MANIFOLD_SOLID_BREP('',#{outer})"));
        } else {
            let mut around = Vec::new();
            for &id in voids {
                let shell = step.shell(id)?;
                around.push(step.add(format_args!("ORIENTED_CLOSED_SHELL('',*,#{shell},.T.)")));
            }
            step.add(format_args!(
                "BREP_WITH_VOIDS('',#{outer},({}))",
                list(&around)
            ));
        }
        let length = step.add(format_args!(
            "(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))"
        ));
        let angle = step.add(format_args!(
            "(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))"
        ));
        step.add(format_args!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle}))REPRESENTATION_CONTEXT('',''))"
        ));
        let text = format!(
            "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\n\
             FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
            step.text
        );
        let solids = read_step_solids(&text).map_err(|e| e.to_string())?;
        if solids.is_empty() {
            Err("it is no solid".into())
        } else {
            Ok(solids)
        }
    }

    /// A shell with curved faces as a mesh and, where asked for and closed, as an exact solid.
    fn curved_shell(&self, shell: u64, voids: &[u64]) -> Res<Vec<Piece>> {
        let shells: Vec<u64> = std::iter::once(shell)
            .chain(voids.iter().copied())
            .collect();
        let mesh = self.meshed_shells(&shells)?;
        let mut solids = Vec::new();
        if self.exact && self.file.kind(shell) == "IFCCLOSEDSHELL" {
            match self.exact_solids(shell, voids) {
                Ok(found) => solids = found,
                Err(_) => self.leave_out(
                    "curved solids that could not be rebuilt exactly, which came in as meshes only",
                    1,
                ),
            }
        }
        Ok(vec![Piece {
            mesh,
            color: None,
            solids,
        }])
    }

    /// The faces of a shell of either sort.
    pub fn shell(&self, shell: u64) -> Res<Vec<Piece>> {
        if self.is_faceted(shell)? {
            return Ok(vec![Piece {
                mesh: self.faceted_shell(shell)?,
                color: None,
                solids: Vec::new(),
            }]);
        }
        self.curved_shell(shell, &[])
    }

    /// `IfcFacetedBrep` and `IfcAdvancedBrep`, with or without voids.
    pub fn brep(&self, e: &Entity) -> Res<Vec<Piece>> {
        let outer = e.need(0)?;
        let voids = if e.kind.ends_with("WITHVOIDS") {
            e.refs(1)
        } else {
            Vec::new()
        };
        let shells = std::iter::once(outer).chain(voids.iter().copied());
        let faceted = shells
            .map(|s| self.is_faceted(s))
            .collect::<Res<Vec<_>>>()?;
        if faceted.contains(&false) {
            return self.curved_shell(outer, &voids);
        }
        let mut parts = vec![self.faceted_shell(outer)?];
        for id in voids {
            // Read facing out, as solids are; around a hollow the faces look into it.
            let hollow = self.faceted_shell(id)?;
            let faces = hollow.faces().iter().map(|&[a, b, c]| [a, c, b]).collect();
            parts.push(Mesh::new(hollow.vertices().to_vec(), faces).map_err(|e| e.to_string())?);
        }
        let mesh = Mesh::merge(&parts.iter().collect::<Vec<_>>()).map_err(|e| e.to_string())?;
        Ok(vec![Piece {
            mesh,
            color: None,
            solids: Vec::new(),
        }])
    }
}
