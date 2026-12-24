//! Reading mesh files (Wavefront OBJ, STL in binary or ASCII) and the file text that import
//! nodes take (plain text, or `data:...;base64,` for binary files).

use std::borrow::Cow;
use std::collections::HashMap;

use base64::Engine;
use glam::{DVec2, DVec3};

use crate::error::{CoreError, Result};
use crate::geometry::Mesh;

/// Most triangles read from one file.
pub const MAX_IMPORT_TRIANGLES: usize = 50_000_000;
/// Most corners of one OBJ polygon.
const MAX_POLYGON_CORNERS: usize = 100_000;

/// The kinds of file the import nodes read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FileFormat {
    Obj,
    Stl,
    Step,
    /// A Revit file, or another Microsoft compound file.
    Revit,
}

impl FileFormat {
    /// Parse a format name: `obj`, `stl`, `step` / `stp`; `None` for `auto` or an unknown name.
    pub fn from_name(name: &str) -> Option<Self> {
        match name
            .trim()
            .trim_start_matches('.')
            .to_ascii_lowercase()
            .as_str()
        {
            "obj" => Some(Self::Obj),
            "stl" => Some(Self::Stl),
            "step" | "stp" | "p21" => Some(Self::Step),
            "rfa" => Some(Self::Revit),
            _ => None,
        }
    }

    /// Tell the format from a file's first bytes and size.
    pub fn detect(bytes: &[u8]) -> Option<Self> {
        if crate::revit_import::looks_like_revit(bytes) {
            return Some(Self::Revit);
        }
        let head = String::from_utf8_lossy(&bytes[..bytes.len().min(512)]);
        let head = head.trim_start_matches('\u{feff}').trim_start();
        if head.starts_with("ISO-10303-21") {
            return Some(Self::Step);
        }
        if is_binary_stl(bytes) {
            return Some(Self::Stl);
        }
        if head.starts_with("solid")
            && bytes
                .windows(5)
                .take(4096)
                .any(|w| w.eq_ignore_ascii_case(b"facet"))
        {
            return Some(Self::Stl);
        }
        if head.starts_with("solid") && bytes.len() >= 84 {
            // Binary STL files often begin their header with "solid" too.
            return Some(Self::Stl);
        }
        let text = String::from_utf8_lossy(&bytes[..bytes.len().min(64 * 1024)]);
        if text.lines().any(|l| {
            let l = l.trim_start();
            l.starts_with("v ")
                || l.starts_with("f ")
                || l.starts_with("v\t")
                || l.starts_with("f\t")
        }) {
            return Some(Self::Obj);
        }
        None
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Obj => "OBJ",
            Self::Stl => "STL",
            Self::Step => "STEP",
            Self::Revit => "Revit",
        }
    }
}

/// The bytes of a file given as an import node's text: the text itself, or the bytes a
/// `data:[<type>];base64,<data>` URL (as browsers and `--file` give binary files) decodes to.
pub fn file_bytes(text: &str) -> Result<Cow<'_, [u8]>> {
    let trimmed = text.trim_start();
    if let Some(rest) = trimmed.strip_prefix("data:") {
        let Some((meta, data)) = rest.split_once(',') else {
            return Err(CoreError::InvalidParameter(
                "the file text starts with 'data:' but has no ',' before its data".into(),
            ));
        };
        if !meta.ends_with(";base64") {
            return Err(CoreError::InvalidParameter(
                "only base64 data URLs ('data:...;base64,...') are read".into(),
            ));
        }
        let clean: String = data.chars().filter(|c| !c.is_ascii_whitespace()).collect();
        let bytes = base64::engine::general_purpose::STANDARD
            .decode(clean.as_bytes())
            .map_err(|e| {
                CoreError::InvalidParameter(format!(
                    "the file's base64 data could not be decoded: {e}"
                ))
            })?;
        return Ok(Cow::Owned(bytes));
    }
    Ok(Cow::Borrowed(text.as_bytes()))
}

/// Meshes read from a file, one per object, group or solid in it.
#[derive(Debug, Clone, Default)]
pub struct MeshImport {
    /// `(name, mesh)` per part, in file order; names may be empty.
    pub parts: Vec<(String, Mesh)>,
    /// Things worth knowing (skipped lines, dropped triangles).
    pub notes: Vec<String>,
}

fn check_scale(scale: f64) -> Result<()> {
    if !scale.is_finite() || scale <= 0.0 {
        return Err(CoreError::InvalidParameter(format!(
            "import scale must be a finite number > 0, got {scale}"
        )));
    }
    Ok(())
}

fn bad(format: &str, why: String) -> CoreError {
    CoreError::InvalidParameter(format!("cannot import the {format} file: {why}"))
}

// ------------------------------------------------------------------------------------------------
// OBJ
// ------------------------------------------------------------------------------------------------

/// Read a Wavefront OBJ file: `v` vertices and `f` faces (polygons are triangulated), split into
/// parts at each `o` object and `g` group. Texture coordinates, normals, materials, lines and
/// free-form curves are ignored. `scale` multiplies every coordinate.
pub fn read_obj(bytes: &[u8], scale: f64) -> Result<MeshImport> {
    check_scale(scale)?;
    let text = String::from_utf8_lossy(bytes);
    let mut vertices: Vec<DVec3> = Vec::new();
    let mut parts: Vec<(String, Vec<[u32; 3]>)> = vec![(String::new(), Vec::new())];
    let mut notes = Vec::new();
    let mut ignored_lines = 0usize;
    let mut bad_faces = 0usize;
    let mut triangles = 0usize;

    let mut pending = String::new();
    for (lineno, raw) in text.lines().enumerate() {
        let lineno = lineno + 1;
        let line = raw.split('#').next().unwrap_or("").trim_end();
        if let Some(cont) = line.strip_suffix('\\') {
            pending.push_str(cont);
            pending.push(' ');
            continue;
        }
        pending.push_str(line);
        let line = std::mem::take(&mut pending);
        let mut words = line.split_ascii_whitespace();
        let Some(key) = words.next() else { continue };
        match key {
            "v" => {
                let mut xyz = [0.0f64; 3];
                for c in &mut xyz {
                    let w = words.next().ok_or_else(|| {
                        bad(
                            "OBJ",
                            format!("line {lineno}: a vertex needs 3 coordinates"),
                        )
                    })?;
                    *c = w
                        .parse::<f64>()
                        .map_err(|_| bad("OBJ", format!("line {lineno}: '{w}' is not a number")))?;
                }
                let v = DVec3::from_array(xyz) * scale;
                if !v.is_finite() {
                    return Err(bad(
                        "OBJ",
                        format!("line {lineno}: the vertex is not finite"),
                    ));
                }
                if vertices.len() >= u32::MAX as usize {
                    return Err(CoreError::VertexOverflow);
                }
                vertices.push(v);
            }
            "f" | "fo" => {
                let mut corners: Vec<u32> = Vec::new();
                for w in words {
                    let idx = w.split('/').next().unwrap_or("");
                    let i: i64 = idx.parse().map_err(|_| {
                        bad("OBJ", format!("line {lineno}: '{w}' is not a vertex index"))
                    })?;
                    let n = vertices.len() as i64;
                    let resolved = if i > 0 {
                        i - 1
                    } else if i < 0 {
                        n + i
                    } else {
                        -1
                    };
                    if resolved < 0 || resolved >= n {
                        return Err(bad(
                            "OBJ",
                            format!(
                                "line {lineno}: vertex index {i} is out of range (the file has {n} vertices so far)"
                            ),
                        ));
                    }
                    if corners.len() >= MAX_POLYGON_CORNERS {
                        return Err(bad(
                            "OBJ",
                            format!(
                                "line {lineno}: a face has more than {MAX_POLYGON_CORNERS} corners"
                            ),
                        ));
                    }
                    corners.push(resolved as u32);
                }
                corners.dedup();
                if corners.len() > 1 && corners.first() == corners.last() {
                    corners.pop();
                }
                if corners.len() < 3 {
                    bad_faces += 1;
                    continue;
                }
                let pts: Vec<DVec3> = corners.iter().map(|&i| vertices[i as usize]).collect();
                let tris = triangulate_polygon(&pts);
                triangles += tris.len();
                if triangles > MAX_IMPORT_TRIANGLES {
                    return Err(bad(
                        "OBJ",
                        format!("it has more than {MAX_IMPORT_TRIANGLES} triangles"),
                    ));
                }
                let part = &mut parts.last_mut().expect("there is always a part").1;
                part.extend(
                    tris.into_iter()
                        .map(|[a, b, c]| [corners[a], corners[b], corners[c]]),
                );
            }
            "o" | "g" => {
                let name = line[key.len()..].trim().to_string();
                if parts.last().is_some_and(|p| p.1.is_empty()) {
                    parts.last_mut().expect("checked").0 = name;
                } else {
                    parts.push((name, Vec::new()));
                }
            }
            "vt" | "vn" | "vp" | "s" | "usemtl" | "mtllib" | "usemap" | "maplib" | "lod"
            | "shadow_obj" | "trace_obj" | "bevel" | "c_interp" | "d_interp" => {}
            _ => ignored_lines += 1,
        }
    }
    if ignored_lines > 0 {
        notes.push(format!("{ignored_lines} lines that are not vertices or faces (such as lines, points or free-form curves) were ignored"));
    }
    if bad_faces > 0 {
        notes.push(format!(
            "{bad_faces} faces with fewer than 3 different corners were skipped"
        ));
    }
    let parts: Vec<(String, Mesh)> = parts
        .into_iter()
        .filter(|(_, f)| !f.is_empty())
        .map(|(name, faces)| Ok((name, compact(&vertices, &faces)?)))
        .collect::<Result<_>>()?;
    if parts.is_empty() {
        return Err(bad("OBJ", "it has no faces".into()));
    }
    Ok(MeshImport { parts, notes })
}

/// The vertices `faces` use, renumbered from 0 in the file's order.
fn compact(vertices: &[DVec3], faces: &[[u32; 3]]) -> Result<Mesh> {
    let used: std::collections::BTreeSet<u32> = faces.iter().flatten().copied().collect();
    let map: HashMap<u32, u32> = used
        .iter()
        .enumerate()
        .map(|(new, &old)| (old, new as u32))
        .collect();
    let verts = used.iter().map(|&i| vertices[i as usize]).collect();
    let faces = faces.iter().map(|f| f.map(|i| map[&i])).collect();
    Mesh::new(verts, faces)
}

// ------------------------------------------------------------------------------------------------
// STL
// ------------------------------------------------------------------------------------------------

fn is_binary_stl(bytes: &[u8]) -> bool {
    if bytes.len() < 84 {
        return false;
    }
    let n = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as u64;
    84 + 50 * n == bytes.len() as u64
}

/// Read an STL file, binary or ASCII. Corners at exactly the same position are joined, so the
/// mesh is connected where the file's triangles meet. `scale` multiplies every coordinate.
pub fn read_stl(bytes: &[u8], scale: f64) -> Result<MeshImport> {
    check_scale(scale)?;
    let ascii_start = {
        let head = String::from_utf8_lossy(&bytes[..bytes.len().min(256)]);
        head.trim_start().starts_with("solid")
    };
    if is_binary_stl(bytes) {
        return read_stl_binary(bytes, scale);
    }
    if ascii_start {
        return read_stl_ascii(bytes, scale);
    }
    if bytes.len() >= 84 {
        let n = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as u64;
        return Err(bad(
            "STL",
            format!(
                "its header says {n} triangles ({} bytes), but it has {} bytes",
                84 + 50 * n,
                bytes.len()
            ),
        ));
    }
    Err(bad(
        "STL",
        "it is neither a binary STL nor an ASCII one starting with 'solid'".into(),
    ))
}

fn read_stl_binary(bytes: &[u8], scale: f64) -> Result<MeshImport> {
    let n = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    if n > MAX_IMPORT_TRIANGLES {
        return Err(bad(
            "STL",
            format!("it has more than {MAX_IMPORT_TRIANGLES} triangles"),
        ));
    }
    let mut welder = Welder::default();
    let mut faces = Vec::with_capacity(n);
    let mut degenerate = 0;
    for t in 0..n {
        let rec = &bytes[84 + 50 * t..84 + 50 * (t + 1)];
        let mut tri = [0u32; 3];
        for (k, corner) in tri.iter_mut().enumerate() {
            let at = 12 + 12 * k;
            let f = |o: usize| {
                f32::from_le_bytes([
                    rec[at + o],
                    rec[at + o + 1],
                    rec[at + o + 2],
                    rec[at + o + 3],
                ]) as f64
            };
            let p = DVec3::new(f(0), f(4), f(8));
            if !p.is_finite() {
                return Err(bad(
                    "STL",
                    format!("triangle {t} has a corner that is not finite"),
                ));
            }
            *corner = welder.index(p * scale)?;
        }
        if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
            degenerate += 1;
            continue;
        }
        faces.push(tri);
    }
    finish_stl(String::new(), welder, faces, degenerate, Vec::new())
}

fn read_stl_ascii(bytes: &[u8], scale: f64) -> Result<MeshImport> {
    let text = String::from_utf8_lossy(bytes);
    let mut out = MeshImport::default();
    let mut name = String::new();
    let mut welder = Welder::default();
    let mut faces: Vec<[u32; 3]> = Vec::new();
    let mut loop_pts: Vec<DVec3> = Vec::new();
    let mut degenerate = 0;
    let mut triangles = 0usize;
    let mut in_solid = false;
    for (lineno, line) in text.lines().enumerate() {
        let lineno = lineno + 1;
        let mut words = line.split_ascii_whitespace();
        let Some(key) = words.next() else { continue };
        match key.to_ascii_lowercase().as_str() {
            "solid" => {
                if in_solid && !faces.is_empty() {
                    let done = std::mem::take(&mut welder);
                    let part = finish_stl(
                        std::mem::take(&mut name),
                        done,
                        std::mem::take(&mut faces),
                        degenerate,
                        Vec::new(),
                    )?;
                    out.parts.extend(part.parts);
                    out.notes.extend(part.notes);
                    degenerate = 0;
                }
                in_solid = true;
                name = line.trim_start()[5..].trim().to_string();
            }
            "vertex" => {
                let mut xyz = [0.0f64; 3];
                for c in &mut xyz {
                    let w = words.next().ok_or_else(|| {
                        bad(
                            "STL",
                            format!("line {lineno}: a vertex needs 3 coordinates"),
                        )
                    })?;
                    *c = w
                        .parse::<f64>()
                        .map_err(|_| bad("STL", format!("line {lineno}: '{w}' is not a number")))?;
                }
                let p = DVec3::from_array(xyz) * scale;
                if !p.is_finite() {
                    return Err(bad(
                        "STL",
                        format!("line {lineno}: the vertex is not finite"),
                    ));
                }
                if loop_pts.len() >= MAX_POLYGON_CORNERS {
                    return Err(bad(
                        "STL",
                        format!(
                            "line {lineno}: a facet has more than {MAX_POLYGON_CORNERS} corners"
                        ),
                    ));
                }
                loop_pts.push(p);
            }
            "endloop" => {
                let pts = std::mem::take(&mut loop_pts);
                if pts.len() < 3 {
                    degenerate += 1;
                    continue;
                }
                let ids: Vec<u32> = pts
                    .iter()
                    .map(|&p| welder.index(p))
                    .collect::<Result<_>>()?;
                for [a, b, c] in triangulate_polygon(&pts) {
                    let tri = [ids[a], ids[b], ids[c]];
                    if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                        degenerate += 1;
                    } else {
                        faces.push(tri);
                        triangles += 1;
                    }
                }
                if triangles > MAX_IMPORT_TRIANGLES {
                    return Err(bad(
                        "STL",
                        format!("it has more than {MAX_IMPORT_TRIANGLES} triangles"),
                    ));
                }
            }
            _ => {}
        }
    }
    if !faces.is_empty() || out.parts.is_empty() {
        let part = finish_stl(name, welder, faces, degenerate, Vec::new())?;
        out.parts.extend(part.parts);
        out.notes.extend(part.notes);
    }
    Ok(out)
}

fn finish_stl(
    name: String,
    welder: Welder,
    faces: Vec<[u32; 3]>,
    degenerate: usize,
    mut notes: Vec<String>,
) -> Result<MeshImport> {
    if faces.is_empty() {
        return Err(bad("STL", "it has no triangles".into()));
    }
    if degenerate > 0 {
        notes.push(format!(
            "{degenerate} triangles with two corners at the same point were dropped"
        ));
    }
    Ok(MeshImport {
        parts: vec![(name, Mesh::new(welder.vertices, faces)?)],
        notes,
    })
}

/// Gives each distinct position one vertex index.
#[derive(Default)]
struct Welder {
    vertices: Vec<DVec3>,
    index: HashMap<[u64; 3], u32>,
}

impl Welder {
    fn index(&mut self, p: DVec3) -> Result<u32> {
        // +0.0 for -0.0, so the two zeros join.
        let key = [p.x + 0.0, p.y + 0.0, p.z + 0.0].map(f64::to_bits);
        if let Some(&i) = self.index.get(&key) {
            return Ok(i);
        }
        let i = u32::try_from(self.vertices.len()).map_err(|_| CoreError::VertexOverflow)?;
        self.vertices.push(p);
        self.index.insert(key, i);
        Ok(i)
    }
}

/// The mesh with vertices at exactly the same position joined, and triangles that collapse dropped.
pub(crate) fn weld_exact(mesh: &Mesh) -> Mesh {
    let mut welder = Welder::default();
    let map: Vec<u32> = mesh
        .vertices()
        .iter()
        .map(|&p| welder.index(p).expect("fewer vertices than before"))
        .collect();
    let faces: Vec<[u32; 3]> = mesh
        .faces()
        .iter()
        .map(|f| f.map(|i| map[i as usize]))
        .filter(|[a, b, c]| a != b && b != c && a != c)
        .collect();
    Mesh::new(welder.vertices, faces).expect("indices come from the welder")
}

// ------------------------------------------------------------------------------------------------
// Polygons
// ------------------------------------------------------------------------------------------------

/// Triangles (as corner indices) covering a simple polygon in 3D, wound the way the polygon
/// runs: a fan for a convex polygon, ear clipping in the polygon's best-fit plane otherwise.
pub fn triangulate_polygon(pts: &[DVec3]) -> Vec<[usize; 3]> {
    let n = pts.len();
    if n < 3 {
        return Vec::new();
    }
    if n == 3 {
        return vec![[0, 1, 2]];
    }
    let fan = || (1..n - 1).map(|k| [0, k, k + 1]).collect::<Vec<_>>();
    // Newell's normal, and a 2D frame in its plane.
    let normal = (0..n).fold(DVec3::ZERO, |acc, i| {
        let (a, b) = (pts[i], pts[(i + 1) % n]);
        acc + DVec3::new(
            (a.y - b.y) * (a.z + b.z),
            (a.z - b.z) * (a.x + b.x),
            (a.x - b.x) * (a.y + b.y),
        )
    });
    let Some(normal) = normal.try_normalize() else {
        return fan();
    };
    let u = normal.any_orthonormal_vector();
    let v = normal.cross(u);
    let flat: Vec<DVec2> = pts
        .iter()
        .map(|&p| DVec2::new(p.dot(u), p.dot(v)))
        .collect();
    let cross = |a: DVec2, b: DVec2, c: DVec2| (b - a).perp_dot(c - a);
    // In this frame the polygon winds counter-clockwise (the normal faces +u x v).
    if (0..n).all(|i| cross(flat[i], flat[(i + 1) % n], flat[(i + 2) % n]) >= 0.0) {
        return fan();
    }
    let mut idx: Vec<usize> = (0..n).collect();
    let mut tris = Vec::with_capacity(n - 2);
    let mut guard = 0usize;
    let mut i = 0usize;
    while idx.len() > 3 {
        let m = idx.len();
        let (ia, ib, ic) = (idx[(i + m - 1) % m], idx[i % m], idx[(i + 1) % m]);
        let (a, b, c) = (flat[ia], flat[ib], flat[ic]);
        let convex = cross(a, b, c) > 0.0;
        let empty = convex
            && idx.iter().all(|&j| {
                if j == ia || j == ib || j == ic {
                    return true;
                }
                let p = flat[j];
                !(cross(a, b, p) >= 0.0 && cross(b, c, p) >= 0.0 && cross(c, a, p) >= 0.0)
            });
        if empty {
            tris.push([ia, ib, ic]);
            idx.remove(i % m);
            guard = 0;
            i = i.saturating_sub(1);
        } else {
            i = (i + 1) % m;
            guard += 1;
            if guard > m {
                // Self-intersecting or degenerate: finish with a fan of what is left.
                let first = idx[0];
                tris.extend((1..idx.len() - 1).map(|k| [first, idx[k], idx[k + 1]]));
                return tris;
            }
        }
    }
    tris.push([idx[0], idx[1], idx[2]]);
    tris
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::export::{write_obj, write_stl_binary};

    fn cube() -> Mesh {
        Mesh::box_centered(DVec3::new(1.0, 2.0, 3.0), DVec3::new(2.0, 4.0, 6.0)).unwrap()
    }

    #[test]
    fn obj_round_trip() {
        let mesh = cube();
        let mut buf = Vec::new();
        write_obj(&mesh, &mut buf).unwrap();
        let back = read_obj(&buf, 1.0).unwrap();
        assert_eq!(back.parts.len(), 1);
        let m = &back.parts[0].1;
        assert_eq!(m.faces(), mesh.faces());
        for (a, b) in m.vertices().iter().zip(mesh.vertices()) {
            assert!((*a - *b).length() < 1e-6);
        }
        assert!(m.stats().is_watertight);
    }

    #[test]
    fn stl_round_trip_binary_and_ascii() {
        let mesh = cube();
        let mut buf = Vec::new();
        write_stl_binary(&mesh, &mut buf).unwrap();
        let back = read_stl(&buf, 1.0).unwrap();
        let m = &back.parts[0].1;
        assert_eq!(m.faces().len(), mesh.faces().len());
        assert_eq!(
            m.vertices().len(),
            mesh.vertices().len(),
            "corners are welded"
        );
        assert!(m.stats().is_watertight);

        let ascii = "solid t\n facet normal 0 0 1\n  outer loop\n   vertex 0 0 0\n   vertex 1 0 0\n   vertex 1 1 0\n  endloop\n endfacet\n facet normal 0 0 1\n  outer loop\n   vertex 0 0 0\n   vertex 1 1 0\n   vertex 0 1 0\n  endloop\n endfacet\nendsolid t\n";
        let back = read_stl(ascii.as_bytes(), 2.0).unwrap();
        let m = &back.parts[0].1;
        assert_eq!(back.parts[0].0, "t");
        assert_eq!(m.vertices().len(), 4);
        assert_eq!(m.faces().len(), 2);
        assert!(m.vertices().contains(&DVec3::new(2.0, 2.0, 0.0)));
    }

    #[test]
    fn obj_polygons_groups_and_negative_indices() {
        let text = "# L shape\no first\nv 0 0 0\nv 2 0 0\nv 2 1 0\nv 1 1 0\nv 1 2 0\nv 0 2 0\nf 1/1/1 2//1 3 4 5 6\ng second\nv 5 0 0\nv 6 0 0\nv 6 1 0\nf -3 -2 -1\nl 1 2\n";
        let back = read_obj(text.as_bytes(), 1.0).unwrap();
        assert_eq!(back.parts.len(), 2);
        assert_eq!(back.parts[0].0, "first");
        assert_eq!(
            back.parts[0].1.faces().len(),
            4,
            "a concave hexagon makes 4 triangles"
        );
        let area = back.parts[0].1.stats().surface_area;
        assert!(
            (area - 3.0).abs() < 1e-9,
            "ear clipping covers the L exactly, got {area}"
        );
        assert_eq!(back.parts[1].0, "second");
        assert_eq!(back.parts[1].1.vertices().len(), 3);
        assert!(back.notes.iter().any(|n| n.contains("ignored")));
    }

    #[test]
    fn bad_files_are_refused_cleanly() {
        assert!(
            read_obj(b"v 0 0 0\nf 1 2 3\n", 1.0).is_err(),
            "index out of range"
        );
        assert!(read_obj(b"v 0 0 nan\n", 1.0).is_err());
        assert!(read_obj(b"v 0 0\n", 1.0).is_err());
        assert!(read_obj(b"# nothing\n", 1.0).is_err());
        assert!(
            read_obj(b"v 1e308 0 0\nv 0 0 0\nv 0 1 0\nf 1 2 3\n", 10.0).is_err(),
            "scaled past f64"
        );
        assert!(
            read_obj(b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2\n", 1.0).is_err(),
            "OBJ indices start at 1"
        );
        // A binary header claiming more triangles than the file holds.
        let mut b = vec![0u8; 84];
        b[80..84].copy_from_slice(&1000u32.to_le_bytes());
        assert!(read_stl(&b, 1.0).is_err());
        assert!(read_stl(b"solid x\nendsolid x\n", 1.0).is_err());
        assert!(read_stl(b"hello", 1.0).is_err());
        assert!(read_obj(b"v 0 0 0\n", 0.0).is_err());
    }

    #[test]
    fn data_urls_and_detection() {
        let mut buf = Vec::new();
        write_stl_binary(&cube(), &mut buf).unwrap();
        let url = format!(
            "data:model/stl;base64,{}",
            base64::engine::general_purpose::STANDARD.encode(&buf)
        );
        let bytes = file_bytes(&url).unwrap();
        assert_eq!(&*bytes, &buf[..]);
        assert_eq!(FileFormat::detect(&bytes), Some(FileFormat::Stl));
        assert_eq!(FileFormat::detect(b"v 0 0 0\n"), Some(FileFormat::Obj));
        assert_eq!(
            FileFormat::detect(b"ISO-10303-21;\nHEADER;"),
            Some(FileFormat::Step)
        );
        assert_eq!(FileFormat::detect(b"hello"), None);
        assert!(file_bytes("data:text/plain,abc").is_err());
        assert!(file_bytes("data:;base64,@@@").is_err());
        assert_eq!(&*file_bytes("v 1 2 3").unwrap(), b"v 1 2 3");
    }
}
