//! Leaders, old and new: lines from an arrow to a text or a block.

use glam::{DAffine3, DVec2, DVec3};

use super::build::{Build, Look, Place, Target, plane_axes};
use super::curves::{chord_tolerance, size, through};
use super::pairs::{Item, Pair};
use crate::drawing::{Fill, Path, Shape, nearest_index};
use crate::drawing::Ink;

/// The end of a leader, from the name of the block that draws it.
#[derive(Debug, Clone, PartialEq)]
enum Head {
    Arrow,
    /// Filled, with this radius in lengths of an arrow.
    Dot(f64),
    /// Drawn by a block of the file, one unit of it to the length of an arrow.
    Block(String),
    None,
}

impl Head {
    /// How far it reaches along the line, in lengths of an arrow.
    fn length(&self) -> f64 {
        if let Self::Dot(r) = self { 2.0 * r } else { 1.0 }
    }
}

impl<'a, 'f> Build<'a, 'f> {
    /// A leader's line and its arrow; `points` start at the arrow.
    #[allow(clippy::too_many_arguments)]
    fn arrow_line(&mut self, points: &[DVec3], curved: bool, head: &Head, arrow: f64, place: &Place, look: Look, target: &mut Target) {
        let on = |p: DVec3| place.at.transform_point3(p).truncate();
        let mut line: Vec<DVec2> = points.iter().copied().map(on).collect();
        line.dedup();
        if line.len() < 2 {
            return;
        }
        if curved && let Some(s) = through(points, None, None) {
            line = s.chords(chord_tolerance(size(line.iter().copied())), on);
        }
        let reach = line[0].distance(line[1]);
        let way = (line[0] - line[1]).normalize_or_zero();
        let size = arrow * place.at.matrix3.determinant().abs().cbrt();
        let vertices = line.iter().map(|p| (*p, 0.0)).collect();
        let tip = line[0];
        self.add(target, look, Shape::Path(Path { vertices, closed: false }));
        // CAD programs leave the arrow off a line too short for it.
        if size <= 0.0 || (!curved && reach < 2.0 * size * head.length() - 1e-9) {
            return;
        }
        match head {
            Head::Arrow => {
                let (back, side) = (tip - way * size, way.perp() * (size / 6.0));
                self.add(target, look, Shape::Solid([tip, back + side, back - side]));
            }
            Head::Dot(radius) => {
                let r = DVec2::X * (radius * size);
                let ring = Path { vertices: vec![(tip - r, 1.0), (tip + r, 1.0)], closed: true };
                self.add(target, look, Shape::Fill(Fill::solid(vec![ring])));
            }
            Head::Block(name) => {
                let way = (points[0] - points[1]).truncate();
                let turned = DAffine3::from_translation(points[0]) * DAffine3::from_rotation_z(way.to_angle());
                let at = place.at * turned * DAffine3::from_scale(DVec3::splat(arrow));
                self.explode_with(name, &Place { at, ..*place }, look, &[], target);
            }
            Head::None => {}
        }
    }

    /// The end of a leader, by the handle of the block that draws it.
    fn head(&self, handle: Option<&[u8]>) -> Head {
        let handle = handle.map(|h| self.letters.name(h).to_uppercase());
        let Some(name) = handle.and_then(|h| self.tables.block_names.get(&h)) else { return Head::Arrow };
        let name = name.to_uppercase();
        match name.trim_start_matches('_') {
            "NONE" => Head::None,
            "DOT" => Head::Dot(0.5),
            "DOTSMALL" => Head::Dot(0.125),
            _ if self.has_block(&name) => Head::Block(name),
            _ => Head::Arrow,
        }
    }

    /// `LEADER`. Its text is an entity of its own.
    pub fn leader(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        let style = self.letters.name(i.text(3).unwrap_or(b"")).to_uppercase();
        let header = |name: &str, usual: f64| self.tables.number(name).unwrap_or(usual);
        let mut sizes = self.tables.dimstyles.get(&style).cloned().unwrap_or_default();
        sizes.scale = sizes.scale.or(Some(header("$DIMSCALE", 1.0)));
        sizes.arrow = sizes.arrow.or(Some(header("$DIMASZ", 0.18)));
        // Sizes set for this one alone: pairs of a code of the style and its value.
        let mut set = None;
        for p in i.extra {
            match p.code {
                1070 => set = p.whole(),
                1040 if set == Some(40) => sizes.scale = p.real(),
                1040 if set == Some(41) => sizes.arrow = p.real(),
                1005 if set == Some(341) => sizes.head = Some(p.text().to_vec()),
                _ => {}
            }
        }
        // 0 stands for the scale of the sheet it is seen on.
        let scale = sizes.scale.filter(|s| *s > 0.0).unwrap_or(1.0);
        let head = if i.whole(71) == Some(0) { Head::None } else { self.head(sizes.head.as_deref()) };
        let arrow = sizes.arrow.unwrap_or(0.0) * scale;
        self.arrow_line(&i.points(10), i.whole(72) == Some(1), &head, arrow, place, look, target);
    }

    /// `MULTILEADER`: lines, arrows, and a text or a block, all in one.
    pub fn multileader(&mut self, i: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        let at = |code: i32, text: &[u8]| i.pairs.iter().position(|p| p.code == code && p.text().trim_ascii() == text);
        let (Some(from), Some(to)) = (at(300, b"CONTEXT_DATA{"), i.pairs.iter().position(|p| p.code == 301)) else {
            return self.notes.left_out("MULTILEADER without its data");
        };
        if to < from {
            return self.notes.left_out("MULTILEADER without its data");
        }
        // Its own values, those of what it shows, and those of its lines, one group for each leader.
        let part = |pairs| Item { kind: i.kind, pairs, extra: &[], parts: Vec::new() };
        let own: Vec<Pair> = i.pairs[..from].iter().chain(&i.pairs[to..]).copied().collect();
        let own = Item { kind: i.kind, pairs: &own, extra: &[], parts: Vec::<Item>::new() };
        let context = &i.pairs[from + 1..to];
        let first = context.iter().position(|p| p.code == 302).unwrap_or(context.len());
        let content = part(&context[..first]);
        let arrow = content.real(140).or(own.real(42)).unwrap_or(0.0);
        let curved = own.whole(170) == Some(2);
        let head = self.head(own.text(342));
        let line_look = look.colored(raw_color(own.whole(91)));
        let shown = own.whole(170) != Some(0);

        let starts: Vec<usize> = context.iter().enumerate().filter(|(_, p)| p.code == 302).map(|(n, _)| n).collect();
        for (n, &s) in starts.iter().enumerate().filter(|_| shown) {
            let leader = &context[s..starts.get(n + 1).copied().unwrap_or(context.len())];
            let lines: Vec<usize> =
                leader.iter().enumerate().filter(|(_, p)| p.code == 304 && p.text().trim_ascii() == b"LEADER_LINE{").map(|(n, _)| n).collect();
            let before = part(&leader[..lines.first().copied().unwrap_or(leader.len())]);
            // What follows its lines belongs to it again.
            let after = leader.iter().rposition(|p| p.code == 305).map_or(leader.len(), |n| n + 1);
            let after = part(&leader[after..]);
            let end = before.point(10);
            let length = after.real(40).or(before.real(40)).unwrap_or(0.0);
            // The level piece before the text.
            let landing = before.point(11).and_then(|v| v.try_normalize()).filter(|_| own.whole(291) != Some(0) && !curved && length > 0.0);
            for (k, &l) in lines.iter().enumerate() {
                let line = &leader[l..lines.get(k + 1).copied().unwrap_or(leader.len())];
                let line = &line[..line.iter().position(|p| p.code == 305).unwrap_or(line.len())];
                let mut points = part(line).points(10);
                points.extend(end);
                if let (Some(end), Some(way)) = (end, landing) {
                    points.push(end + way * length);
                }
                self.arrow_line(&points, curved, &head, arrow, place, line_look, target);
            }
        }

        let axes = plane_axes(content.point(11).unwrap_or(DVec3::Z)).transpose();
        if content.flags(290) == 1
            && let Some(p) = content.point(12)
        {
            let angle = content.point(13).map_or(0.0, |d| (axes * d).truncate().to_angle());
            let scale = content.real(40).unwrap_or(1.0);
            let raw = self.joined(content.pairs, &[304]);
            let width = content.real(43).map(|w| w * scale);
            let anchor = content.whole(171).unwrap_or(1);
            let text = self.wrapped(&content, &raw, axes * p, content.real(41), width, angle, anchor);
            if let Some(t) = text {
                self.note_letters(&t);
                let m = self.normal_plane(content.point(11).unwrap_or(DVec3::Z), place, t.at.z);
                self.add_moved(target, look.colored(raw_color(own.whole(92))), t.shape(), &m);
            }
        }
        if content.flags(296) == 1
            && let (Some(p), Some(handle)) = (content.point(15), content.text(341))
        {
            let handle = self.letters.name(handle).to_uppercase();
            let Some(name) = self.tables.block_names.get(&handle).map(|n| n.to_uppercase()) else { return };
            let size = content.point(16).unwrap_or(DVec3::ONE);
            let turn = content.real(46).unwrap_or(0.0);
            let axes = plane_axes(content.point(14).unwrap_or(DVec3::Z));
            let at = place.at
                * DAffine3::from_translation(p)
                * DAffine3::from_mat3(axes)
                * DAffine3::from_rotation_z(turn)
                * DAffine3::from_scale(size);
            let look = look.colored(raw_color(own.whole(93)));
            let values = attribute_values(own.pairs);
            self.explode_with(&name, &Place { at, ..*place }, look, &values, target);
        }
    }
}

/// The values of a block's attributes, in the block's order: each follows its number.
fn attribute_values<'a>(pairs: &[Pair<'a>]) -> Vec<&'a [u8]> {
    let mut out = Vec::new();
    let mut number = None;
    for p in pairs {
        match p.code {
            177 => number = p.whole(),
            302 if number.take().is_some() => out.push(p.text()),
            _ => {}
        }
    }
    out
}

/// A colour as multileaders keep it: its kind in the first byte. `None` for that of the entity.
fn raw_color(raw: Option<i64>) -> Option<Ink> {
    let [kind, r, g, b] = (raw? as u32).to_be_bytes();
    match kind {
        0xC0 => Some(Ink::ByLayer),
        0xC2 => Some(Ink::Index(nearest_index([r, g, b]))),
        0xC3 if b > 0 => Some(Ink::Index(b)),
        _ => None,
    }
}
