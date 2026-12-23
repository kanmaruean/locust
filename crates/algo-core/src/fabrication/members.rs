//! The list of members to cut for a building.

use std::collections::BTreeMap;

use glam::{DVec2, DVec3};

use super::lettering;
use super::{bad, csv, layer};
use crate::building::{Building, MemberKind};
use crate::drawing::{Drawing, Linetype, Shape, ViewFrame};
use crate::error::Result;
use crate::section::SectionShape;

/// Members whose lengths differ by up to this much, in mm, are the same part, cut to the longest.
const SAME_LENGTH_MM: f64 = 0.5;

/// Members that are cut alike.
#[derive(Debug, Clone, PartialEq)]
pub struct MemberPart {
    /// `M1`, `M2`, ...
    pub mark: String,
    pub kind: MemberKind,
    pub shape: SectionShape,
    pub material: String,
    /// Length of the centre line, from joint to joint.
    pub line_mm: f64,
    /// `line_mm` less what the ends are cut back by.
    pub cut_mm: f64,
    /// Weight of one, at its cut length.
    pub each_kg: f64,
    /// Outside surface of one in m², without its ends: what gets painted.
    pub each_surface_m2: f64,
    /// The members, by their place in the lists of all buildings put together.
    pub members: Vec<usize>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MemberParts {
    pub parts: Vec<MemberPart>,
    /// The part each member is, by its place in `parts`.
    pub part_of: Vec<usize>,
    /// One line per part, as CSV.
    pub table: String,
    /// The members' centre lines with their marks, seen from a corner.
    pub key: Drawing,
}

impl MemberParts {
    pub fn total_kg(&self) -> f64 {
        self.parts.iter().map(|p| p.each_kg * p.members.len() as f64).sum()
    }
}

/// The parts of `buildings`, taken together. `end_trims_mm` is cut off each end of the members:
/// one for all, or one each.
pub fn member_parts(buildings: &[&Building], end_trims_mm: &[f64]) -> Result<MemberParts> {
    for b in buildings {
        b.check()?;
    }
    let members: Vec<_> = buildings.iter().flat_map(|b| b.members.iter().map(|m| (m, 1000.0 * b.unit_m))).collect();
    if members.is_empty() {
        return Err(bad("the building has no columns, beams or braces to list; walls and slabs are not listed"));
    }
    if end_trims_mm.len() != 1 && end_trims_mm.len() != members.len() {
        return Err(bad(format!(
            "end_trim_mm has {} values for {} members; give one for all or one per member",
            end_trims_mm.len(),
            members.len()
        )));
    }
    let names = names(&members.iter().map(|(m, _)| (m.kind, m.name.as_deref())).collect::<Vec<_>>());
    let trimmed = end_trims_mm.iter().any(|t| *t != 0.0);

    struct Cut {
        member: usize,
        line: f64,
        cut: f64,
    }
    // Members of one kind, section and material, then by length.
    type Group<'a> = (MemberKind, String, &'a str, u64);
    let mut groups: BTreeMap<Group, Vec<Cut>> = BTreeMap::new();
    for (i, (m, mm)) in members.iter().enumerate() {
        let trim = end_trims_mm[if end_trims_mm.len() == 1 { 0 } else { i }];
        let line = m.length() * mm;
        let cut = line - 2.0 * trim;
        if !(cut.is_finite() && cut >= 1.0) {
            return Err(bad(format!("{} is {line:.1} mm long; cutting {trim} mm off each end leaves nothing", names[i])));
        }
        let group = (m.kind, m.shape.designation(), m.material.name.as_str(), m.material.density_kg_m3.to_bits());
        groups.entry(group).or_default().push(Cut { member: i, line, cut });
    }
    let mut parts: Vec<MemberPart> = Vec::new();
    for (_, mut cuts) in groups {
        cuts.sort_by(|a, b| b.cut.total_cmp(&a.cut).then(b.line.total_cmp(&a.line)).then(a.member.cmp(&b.member)));
        let mut from = 0;
        while from < cuts.len() {
            let longest = &cuts[from];
            let same = cuts[from..]
                .iter()
                .take_while(|c| longest.cut - c.cut <= SAME_LENGTH_MM && (longest.line - c.line).abs() <= SAME_LENGTH_MM)
                .count();
            let m = members[longest.member].0;
            let mut who: Vec<usize> = cuts[from..from + same].iter().map(|c| c.member).collect();
            who.sort_unstable();
            parts.push(MemberPart {
                mark: format!("M{}", parts.len() + 1),
                kind: m.kind,
                shape: m.shape,
                material: m.material.name.clone(),
                line_mm: longest.line,
                cut_mm: longest.cut,
                each_kg: longest.cut * m.shape.properties()[0] * 1e-9 * m.material.density_kg_m3,
                each_surface_m2: longest.cut * m.shape.outer_perimeter() * 1e-6,
                members: who,
            });
            from += same;
        }
    }
    let mut part_of = vec![0; members.len()];
    for (k, p) in parts.iter().enumerate() {
        p.members.iter().for_each(|&i| part_of[i] = k);
    }

    let header = [
        "mark", "quantity", "kind", "section", "material", "centre_line_mm", "cut_length_mm", "weight_each_kg", "total_length_m",
        "total_weight_kg", "surface_m2", "members",
    ];
    let table = csv(
        &header,
        parts.iter().map(|p| {
            let n = p.members.len() as f64;
            vec![
                p.mark.clone(),
                p.members.len().to_string(),
                p.kind.to_string(),
                p.shape.designation(),
                p.material.clone(),
                format!("{:.1}", p.line_mm),
                // Without trims nobody has said what to cut, only where the joints are.
                if trimmed { format!("{:.1}", p.cut_mm) } else { String::new() },
                format!("{:.2}", p.each_kg),
                format!("{:.3}", n * p.cut_mm * 1e-3),
                format!("{:.2}", n * p.each_kg),
                format!("{:.3}", n * p.each_surface_m2),
                p.members.iter().map(|&i| names[i].as_str()).collect::<Vec<_>>().join("; "),
            ]
        }),
    );
    let lines: Vec<_> = members.iter().map(|(m, mm)| m.ends.map(|p| p * *mm)).collect();
    let key = draw_key(&lines, &part_of.iter().map(|&k| (parts[k].mark.as_str(), parts[k].kind)).collect::<Vec<_>>());
    Ok(MemberParts { parts, part_of, table, key })
}

/// What an IFC file calls the members: their own names, or `Column 1`, `Beam 1`, ... counted
/// through each kind.
fn names(members: &[(MemberKind, Option<&str>)]) -> Vec<String> {
    let mut counts = BTreeMap::new();
    members
        .iter()
        .map(|(kind, name)| {
            let n = counts.entry(kind).or_insert(0);
            *n += 1;
            let title = match kind {
                MemberKind::Column => "Column",
                MemberKind::Beam => "Beam",
                MemberKind::Brace => "Brace",
            };
            name.map_or_else(|| format!("{title} {n}"), str::to_string)
        })
        .collect()
}

fn draw_key(lines: &[[DVec3; 2]], marks: &[(&str, MemberKind)]) -> Drawing {
    let mut d = Drawing::default();
    let members = d.layer(layer("KEY", 7, Linetype::Continuous));
    let labels = d.layer(layer("KEY-LABELS", 5, Linetype::Continuous));
    let Ok(frame) = ViewFrame::named("iso") else { return d };
    let flat = lines.iter().map(|l| l.map(|p| DVec2::new(p.dot(frame.right), p.dot(frame.up)))).collect::<Vec<_>>();
    let points: Vec<DVec2> = flat.iter().flatten().copied().collect();
    let (lo, hi) = super::nest::corners(&points);
    let height = 0.012 * (hi - lo).max_element();
    for (&[a, b], (mark, kind)) in flat.iter().zip(marks) {
        let (a, b) = (a - lo, b - lo);
        d.push(members, Shape::Line(a, b));
        // Members meet and braces cross in the middle, so marks sit nearer one end.
        let at = a.lerp(b, if *kind == MemberKind::Brace { 0.3 } else { 0.4 });
        let along = (b - a).normalize_or(DVec2::X);
        let along = if along.x < -1e-9 || (along.x.abs() <= 1e-9 && along.y < 0.0) { -along } else { along };
        let mark = lettering::letter(mark, at + along.perp() * 0.9 * height, height, along);
        mark.into_iter().for_each(|s| d.push(labels, s));
    }
    d
}
