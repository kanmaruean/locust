//! Leaders, old and new: lines from an arrow to a text or a block.

use std::sync::Arc;

use glam::{DAffine3, DVec2, DVec3};

use super::build::{Build, Look, Place, Target, plane_axes};
use super::curves::{chord_tolerance, size, through};
use super::pairs::{Item, Pair};
use super::preview::{Preview, Stand, preview};
use crate::drawing::{Fill, Form, Ink, LeaderEnd, Note, Path, Shape, StyledText, TextStyle, nearest_index};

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

/// What the leaders of a note look like: how they end, how long an arrow is on the drawing, and their
/// own colour and thickness.
struct Leaders<'h> {
    head: &'h Head,
    arrow: f64,
    ink: Option<Ink>,
    lineweight: Option<u16>,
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

    /// Put leaders and their text on the drawing as one note; the leaders start at their arrows. False
    /// for leaders no note has: those that end in a block, and those of which only some have arrows.
    fn note(&mut self, leaders: Vec<Vec<DVec2>>, own: Leaders, text: Option<StyledText>, look: Look, target: &mut Target) -> bool {
        let Leaders { head, arrow, ink, lineweight } = own;
        let long_enough = |l: &Vec<DVec2>| l[0].distance(l[1]) >= 2.0 * arrow * head.length() - 1e-9;
        let with = if arrow > 0.0 { leaders.iter().filter(|l| long_enough(l)).count() } else { 0 };
        let (end, arrow) = match head {
            _ if with == 0 => (LeaderEnd::Plain, arrow),
            _ if with < leaders.len() => return false,
            Head::Arrow => (LeaderEnd::Arrow, arrow),
            // The dot of a note is half as wide as its arrow is long.
            Head::Dot(r) => (LeaderEnd::Dot, 4.0 * r * arrow),
            Head::Block(_) => return false,
            Head::None => (LeaderEnd::Plain, arrow),
        };
        let note = Note { ink: ink.unwrap_or(Ink::ByLayer), lineweight, ..Note::as_given(leaders, text, end, arrow) };
        self.put(target, look, Shape::Note(Box::new(note)), Some(1.0));
        true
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
        let (points, curved) = (i.points(10), i.whole(72) == Some(1));
        let (line, size) = on_drawing(&points, arrow, place);
        if curved || line.len() < 2 || !self.note(vec![line], Leaders { head: &head, arrow: size, ink: None, lineweight: None }, None, look, target) {
            self.arrow_line(&points, curved, &head, arrow, place, look, target);
        }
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
        let seen = preview(i);
        if is_nonsense(context) || content.real(41).is_some_and(|h| h < 0.0) {
            return match seen {
                Some(seen) => self.seen_note(&seen, &content, place, look, target),
                None => self.notes.left_out("MULTILEADER with broken numbers"),
            };
        }
        let arrow = content.real(140).or(own.real(42)).unwrap_or(0.0);
        let curved = own.whole(170) == Some(2);
        let head = self.head(own.text(342));
        let leader_ink = raw_color(own.whole(91));
        let shown = own.whole(170) != Some(0);

        // The corners of each leader, from its arrow.
        let mut leaders: Vec<Vec<DVec3>> = Vec::new();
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
                leaders.push(points);
            }
        }

        let text = self.content_text(&content, &own, seen.as_ref(), &leaders, place);
        if let (Some(t), Some(first)) = (&text, leaders.first_mut())
            && !curved
            && let Some(end) = under_text(t, first, &content, seen.as_ref(), place)
        {
            first.push(end);
        }
        let on = |points: &Vec<DVec3>| on_drawing(points, arrow, place);
        let mut lines: Vec<Vec<DVec2>> = leaders.iter().map(|l| on(l).0).collect();
        lines.retain(|l| l.len() > 1);
        let weight = own.whole(171).and_then(|w| u16::try_from(w).ok());
        // A note has the colour of its text, and that of its leaders where it is another.
        let ink = raw_color(own.whole(92));
        let is_whole = !curved && !lines.is_empty() && content.flags(296) == 0;
        let size = on(&Vec::new()).1;
        let with = Leaders { head: &head, arrow: size, ink: leader_ink.or(Some(look.ink)), lineweight: weight };
        if is_whole && self.note(lines, with, text.clone(), look.colored(ink), target) {
            return;
        }
        for points in &leaders {
            self.arrow_line(points, curved, &head, arrow, place, look.colored(leader_ink), target);
        }
        if let Some(t) = text {
            self.add(target, look.colored(ink), Shape::Styled(Box::new(t)));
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
    /// The text of a multileader. Files converted from DWG can lack some of its words, or all of them,
    /// and then the picture of it in the file has them.
    fn content_text(&mut self, content: &Item<'a, 'f>, own: &Item<'a, '_>, seen: Option<&Preview>, leaders: &[Vec<DVec3>], place: &Place) -> Option<StyledText> {
        let is_text = content.flags(290) == 1;
        let style = self.content_style(content, own);
        let scale = content.real(40).filter(|k| *k > 0.0).unwrap_or(1.0);
        let form = |width: f64, place: i64| Form::Paragraph {
            width: width.max(0.0) * scale,
            place: place.clamp(1, 9),
            spacing: (content.whole(170).unwrap_or(1).clamp(1, 2), content.real(45).filter(|k| *k > 0.0).unwrap_or(1.0)),
            tall: None,
        };
        let angle = content.point(13).map_or(0.0, |d| d.truncate().to_angle());
        let height = content.real(41).filter(|h| *h > 0.0).unwrap_or(1.0);
        let at = content.point(12).unwrap_or(DVec3::ZERO);
        let raw = self.joined(content.pairs, &[304]);
        let mut text = self.styled(at.truncate(), height, angle, style, &raw, form(content.real(43).unwrap_or(0.0), content.whole(171).unwrap_or(1)));

        let letters = |t: &str| t.chars().filter(|c| !c.is_whitespace() && !c.is_control()).count();
        let has = if is_text { letters(&text.words()) } else { 0 };
        if let Some(seen) = seen.filter(|s| s.texts.iter().map(|t| letters(&t.words)).sum::<usize>() > has) {
            self.notes.count("# multileaders lack words in the file, as conversion from DWG can lose them: they are taken from the picture of them in the file");
            text.raw = seen.paragraph(text.style.letters().width);
            text.stored = Default::default();
            text.height = seen.texts[0].height;
            let mut stands = Stand { at: text.at, place: content.whole(171).unwrap_or(1) };
            if has == 0 {
                let end = leaders.first().and_then(|l| Some((*l.last()?, l.iter().rev().nth(1)?.x > l.last()?.x)));
                stands = seen.stand(end.is_some_and(|e| e.1))?;
                text.angle = seen.texts[0].way.truncate().to_angle();
                // The exact place, as far from the leader as it is to be.
                if let Some((end, leftward)) = end {
                    let gap = content.real(145).unwrap_or(0.0);
                    let x = end.x + if leftward { -gap } else { gap };
                    if stands.place == if leftward { 3 } else { 1 } && text.angle == 0.0 && (stands.at.x - x).abs() < 0.3 * text.height {
                        stands.at.x = x;
                    }
                }
            }
            (text.at, text.form) = (stands.at, form(0.0, stands.place));
        } else if has == 0 {
            if is_text {
                self.notes.count("# multileaders have no words in the file, only their leaders");
            }
            return None;
        }
        self.note_stored(text.stored);
        Some(text.transformed(&self.normal_plane(content.point(11).unwrap_or(DVec3::Z), place, at.z)))
    }

    fn content_style(&self, content: &Item<'a, 'f>, own: &Item<'a, '_>) -> Arc<TextStyle> {
        let known = |h: Option<&[u8]>| self.tables.style_handles.get(&self.letters.name(h?).to_uppercase()).cloned();
        known(content.text(340)).or_else(|| known(own.text(343))).unwrap_or_else(|| self.text_style(content))
    }

    /// A multileader with broken numbers as the picture of it shows it.
    fn seen_note(&mut self, seen: &Preview, content: &Item<'a, 'f>, place: &Place, look: Look, target: &mut Target) {
        self.notes.count("# multileaders have broken numbers in the file and are drawn from the picture of them in it: lines, arrows and a text of their own");
        let on = |l: &[DVec3]| -> Vec<(DVec2, f64)> { l.iter().map(|p| (place.at.transform_point3(*p).truncate(), 0.0)).collect() };
        for (area, color) in &seen.filled {
            let path = Path { vertices: on(area), closed: true };
            self.add(target, look.colored(raw_color(*color)), Shape::Fill(Fill::solid(vec![path])));
        }
        for (line, color) in seen.joined() {
            self.add(target, look.colored(raw_color(color)), Shape::Path(Path { vertices: on(&line), closed: false }));
        }
        let (Some(first), Some(stands)) = (seen.texts.first(), seen.stand(false)) else { return };
        let style = self.content_style(content, content);
        let form = Form::Paragraph { width: 0.0, place: stands.place, spacing: (1, 1.0), tall: None };
        let text = StyledText {
            at: stands.at,
            height: first.height,
            angle: first.way.truncate().to_angle(),
            raw: seen.paragraph(style.letters().width),
            style,
            stored: Default::default(),
            form,
        };
        let m = self.normal_plane(DVec3::Z, place, first.at.z);
        self.add(target, look.colored(raw_color(first.color)), Shape::Styled(Box::new(text.transformed(&m))));
    }
}

/// Points and a length as they are on the drawing, points that lie on each other as one.
fn on_drawing(points: &[DVec3], length: f64, place: &Place) -> (Vec<DVec2>, f64) {
    let mut line: Vec<DVec2> = points.iter().map(|p| place.at.transform_point3(*p).truncate()).collect();
    line.dedup();
    (line, length * place.at.matrix3.determinant().abs().cbrt())
}

/// Where a leader ends that runs on as a line under the text, for those that do.
fn under_text(text: &StyledText, leader: &[DVec3], content: &Item, seen: Option<&Preview>, place: &Place) -> Option<DVec3> {
    let [.., before, end] = leader else { return None };
    let way = (*end - *before).normalize_or_zero();
    // How the text's left side meets a leader that comes from there, and its right side.
    let meets = content.whole(if way.x > 0.0 { 174 } else { 175 })?;
    if !matches!(meets, 5 | 6 | 8) || way.y.abs() > 1e-6 {
        return None;
    }
    let near = |p: DVec3| p.distance(*end) < 1e-3 * text.height;
    let on = |l: &(Vec<DVec3>, Option<i64>)| Some((*l.0.first()?, *l.0.last()?));
    let ends = seen.into_iter().flat_map(|s| &s.lines).filter_map(on);
    let past = |p: DVec3| ((p - *end).dot(way) > 0.0).then_some(p);
    if let Some(p) = ends.into_iter().find_map(|(a, b)| if near(a) { past(b) } else if near(b) { past(a) } else { None }) {
        return Some(p);
    }
    let (lo, hi) = text.bounds()?;
    let wide = (hi.x - lo.x) / place.at.matrix3.determinant().abs().cbrt();
    Some(*end + way * (wide + 2.0 * content.real(145).unwrap_or(0.0)))
}

/// Numbers past this come from files that were not read rightly by the program that wrote them.
const NONSENSE: f64 = 1e13;

/// Whether sizes or places of a multileader can't be.
fn is_nonsense(context: &[Pair]) -> bool {
    let counts = |p: &&Pair| matches!(p.code, 10..=13 | 20..=23 | 40 | 41 | 43 | 140 | 145);
    context.iter().filter(counts).filter_map(Pair::real).any(|x| x.abs() >= NONSENSE)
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
pub(super) fn raw_color(raw: Option<i64>) -> Option<Ink> {
    let [kind, r, g, b] = (raw? as u32).to_be_bytes();
    match kind {
        0xC0 => Some(Ink::ByLayer),
        0xC2 => Some(Ink::Index(nearest_index([r, g, b]))),
        0xC3 if b > 0 => Some(Ink::Index(b)),
        _ => None,
    }
}
