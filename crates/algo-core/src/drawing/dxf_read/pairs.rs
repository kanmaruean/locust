//! A DXF file as group codes and values, from text and binary files alike.

use glam::DVec3;

use super::cannot;
use crate::error::Result;

/// The first bytes of a binary DXF file.
const BINARY: &[u8] = b"AutoCAD Binary DXF\r\n\x1a\0";

/// Sections that hold nothing Locust shows; they can be most of a file.
const SKIPPED: [&[u8]; 3] = [b"CLASSES", b"THUMBNAILIMAGE", b"ACDSDATA"];

/// The only objects of use: sheets, picture files, and the order things are drawn in.
const OBJECTS: [&[u8]; 5] = [b"LAYOUT", b"IMAGEDEF", b"SORTENTSTABLE", b"DICTIONARY", b"SPATIAL_FILTER"];

/// A value as the file has it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Value<'a> {
    /// Text of any file, and the numbers of text files.
    Text(&'a [u8]),
    Real(f64),
    Whole(i64),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Pair<'a> {
    pub code: i32,
    pub value: Value<'a>,
}

impl<'a> Pair<'a> {
    pub fn text(&self) -> &'a [u8] {
        if let Value::Text(t) = self.value { t } else { b"" }
    }

    /// The value as a number, when it is a finite one.
    pub fn real(&self) -> Option<f64> {
        let x = match self.value {
            Value::Real(x) => x,
            Value::Whole(n) => n as f64,
            Value::Text(t) => std::str::from_utf8(t).ok()?.trim().parse().ok()?,
        };
        x.is_finite().then_some(x)
    }

    pub fn whole(&self) -> Option<i64> {
        match self.value {
            Value::Whole(n) => Some(n),
            Value::Real(x) => Some(x as i64),
            Value::Text(t) => {
                let t = std::str::from_utf8(t).ok()?.trim();
                // Some programs write whole numbers with a decimal point.
                t.parse().ok().or_else(|| t.parse::<f64>().ok().filter(|x| x.is_finite()).map(|x| x as i64))
            }
        }
    }
}

/// The parts of a file that say what is drawn.
#[derive(Debug, Default)]
pub(super) struct Sections<'a> {
    pub header: Vec<Pair<'a>>,
    pub tables: Vec<Pair<'a>>,
    pub blocks: Vec<Pair<'a>>,
    pub entities: Vec<Pair<'a>>,
    pub objects: Vec<Pair<'a>>,
}

/// Something with a kind and values: an entity, a table entry, the start of a block.
#[derive(Debug, Clone)]
pub(super) struct Item<'a, 'f> {
    pub kind: &'a str,
    /// Its own values, without what programs attach to it.
    pub pairs: &'f [Pair<'a>],
    /// What programs attach to it (extended data).
    pub extra: &'f [Pair<'a>],
    /// The vertices of a polyline and the attributes of an insert.
    pub parts: Vec<Item<'a, 'f>>,
}

impl<'a> Item<'a, '_> {
    fn first(&self, code: i32) -> Option<&Pair<'a>> {
        self.pairs.iter().find(|p| p.code == code)
    }

    pub fn has(&self, code: i32) -> bool {
        self.first(code).is_some()
    }

    pub fn real(&self, code: i32) -> Option<f64> {
        self.first(code).and_then(Pair::real)
    }

    pub fn whole(&self, code: i32) -> Option<i64> {
        self.first(code).and_then(Pair::whole)
    }

    /// Bit flags, none when they are missing.
    pub fn flags(&self, code: i32) -> i64 {
        self.whole(code).unwrap_or(0)
    }

    pub fn text(&self, code: i32) -> Option<&'a [u8]> {
        self.first(code).map(Pair::text)
    }

    /// The point whose x is `code`; its y and z are 10 and 20 further on.
    pub fn point(&self, code: i32) -> Option<DVec3> {
        let x = self.real(code)?;
        Some(DVec3::new(x, self.real(code + 10).unwrap_or(0.0), self.real(code + 20).unwrap_or(0.0)))
    }

    /// The handle of what it belongs to: the block record of a sheet, or of the model. What programs
    /// note in brackets before it is something else.
    pub fn owner(&self) -> Option<&'a [u8]> {
        let mut inside = false;
        self.pairs.iter().find_map(|p| {
            if p.code == 102 {
                inside = p.text().trim_ascii().starts_with(b"{");
            }
            (p.code == 330 && !inside).then(|| p.text().trim_ascii())
        })
    }

    /// The handle of the dictionary with what programs keep about it.
    pub fn dictionary(&self) -> Option<u64> {
        let from = self.pairs.iter().position(|p| p.code == 102 && p.text().trim_ascii() == b"{ACAD_XDICTIONARY")?;
        self.pairs.get(from + 1).filter(|p| p.code == 360).and_then(|p| handle(p.text()))
    }

    /// Whether CAD programs show it only in views of the scales it was made for: they note a version
    /// and then whether that is on.
    pub fn is_annotative(&self) -> bool {
        let from = self.extra.iter().position(|p| p.code == 1001 && p.text().trim_ascii().eq_ignore_ascii_case(b"AcadAnnotative"));
        let own = self.extra[from.map_or(self.extra.len(), |n| n + 1)..].iter().take_while(|p| p.code != 1001);
        own.filter(|p| p.code == 1070).nth(1).and_then(Pair::whole) == Some(1)
    }

    /// Every point whose x is `code`, in order.
    pub fn points(&self, code: i32) -> Vec<DVec3> {
        points(self.pairs, code)
    }
}

/// A handle, which files write with the digits of 16.
pub(super) fn handle(raw: &[u8]) -> Option<u64> {
    u64::from_str_radix(std::str::from_utf8(raw.trim_ascii()).ok()?, 16).ok()
}

/// Every point whose x is `code`, in order: y and z are read as they follow.
pub(super) fn points(pairs: &[Pair], code: i32) -> Vec<DVec3> {
    let mut out: Vec<DVec3> = Vec::new();
    for p in pairs {
        if p.code == code {
            out.push(DVec3::new(p.real().unwrap_or(0.0), 0.0, 0.0));
        } else if let Some(last) = out.last_mut() {
            if p.code == code + 10 {
                last.y = p.real().unwrap_or(0.0);
            } else if p.code == code + 20 {
                last.z = p.real().unwrap_or(0.0);
            }
        }
    }
    out
}

/// Split at every group 0, polylines with their vertices and inserts with their attributes.
pub(super) fn items<'a, 'f>(pairs: &'f [Pair<'a>]) -> Vec<Item<'a, 'f>> {
    let mut out: Vec<Item> = Vec::new();
    let mut open = false;
    let starts: Vec<usize> = pairs.iter().enumerate().filter(|(_, p)| p.code == 0).map(|(i, _)| i).collect();
    for (n, &start) in starts.iter().enumerate() {
        let end = starts.get(n + 1).copied().unwrap_or(pairs.len());
        let kind = std::str::from_utf8(pairs[start].text()).unwrap_or("").trim();
        let all = &pairs[start + 1..end];
        let own = all.iter().position(|p| p.code >= 1000).unwrap_or(all.len());
        // The newest files put an object of its own inside some entities, with codes that mean
        // other things.
        let inner = all[..own].iter().position(|p| p.code == 101).unwrap_or(own);
        let item = Item { kind, pairs: &all[..inner], extra: &all[own..], parts: Vec::new() };
        match (kind, out.last_mut()) {
            ("SEQEND", _) => open = false,
            ("VERTEX", Some(last)) if open && last.kind == "POLYLINE" => last.parts.push(item),
            ("ATTRIB", Some(last)) if open && last.kind == "INSERT" => last.parts.push(item),
            _ => {
                open = kind == "POLYLINE" || (kind == "INSERT" && item.flags(66) == 1);
                out.push(item);
            }
        }
    }
    out
}

/// Read a file's pairs, section by section.
pub(super) fn read(bytes: &[u8]) -> Result<Sections<'_>> {
    let bytes = bytes.strip_prefix(b"\xEF\xBB\xBF").unwrap_or(bytes);
    if bytes.starts_with(b"AC10") || bytes.starts_with(b"AC1.") || bytes.starts_with(b"AC2.") || bytes.starts_with(b"MC0.") {
        return Err(cannot(
            "it is a DWG file, which only CAD programs read. Save a DXF copy of it: in AutoCAD open it and use SAVEAS \
             with the type `AutoCAD 2018 DXF`; without AutoCAD, the free ODA File Converter turns DWG files into DXF. \
             A sheet can still link to the DWG itself: give its path to `drawing_xref`, and the DXF copy to `import_dxf` to show it",
        ));
    }
    if let Some(data) = bytes.strip_prefix(BINARY) {
        return sections(Binary { data, at: 0, wide: data.get(1) == Some(&0) });
    }
    if bytes.iter().all(u8::is_ascii_whitespace) {
        return Err(cannot("it is empty"));
    }
    if bytes[..bytes.len().min(4096)].contains(&0) {
        return Err(cannot("it is a binary file of another kind"));
    }
    // Very old Mac files end their lines with a carriage return alone.
    let end = if bytes.contains(&b'\n') { b'\n' } else { b'\r' };
    sections(Lines { data: bytes, at: 0, line: 0, end })
}

/// Where pairs come from: `None` at the end of the data.
trait Source<'a> {
    fn next(&mut self) -> Result<Option<Pair<'a>>>;
}

fn sections<'a>(mut source: impl Source<'a>) -> Result<Sections<'a>> {
    let mut out = Sections::default();
    let (mut any, mut ended, mut drawn) = (false, false, false);
    while let Some(p) = source.next()? {
        match (p.code, p.text().trim_ascii()) {
            (0, b"SECTION") => {}
            (0, b"EOF") => {
                ended = true;
                break;
            }
            // Comments, and what stands between sections in files put together by hand.
            _ if any => continue,
            (999, _) => continue,
            _ => return Err(cannot("it does not start as DXF files do, with a SECTION")),
        }
        any = true;
        let Some(name) = source.next()? else { return Err(cut_short("")) };
        let name = name.text().trim_ascii();
        let mut skipped = Vec::new();
        let kept = match name {
            b"HEADER" => &mut out.header,
            b"TABLES" => &mut out.tables,
            b"BLOCKS" => &mut out.blocks,
            b"ENTITIES" => &mut out.entities,
            b"OBJECTS" => &mut out.objects,
            _ => &mut skipped,
        };
        let objects = name == b"OBJECTS";
        let mut skip = SKIPPED.contains(&name) || objects;
        drawn |= name == b"ENTITIES";
        loop {
            match source.next()? {
                None => return Err(cut_short(&format!(" in the middle of its {} section", String::from_utf8_lossy(name)))),
                Some(p) if p.code == 0 && p.text().trim_ascii() == b"ENDSEC" => break,
                Some(p) => {
                    if objects && p.code == 0 {
                        skip = !OBJECTS.contains(&p.text().trim_ascii());
                    }
                    if p.code != 999 && !skip {
                        kept.push(p);
                    }
                }
            }
        }
    }
    match (any, ended || drawn) {
        (true, true) => Ok(out),
        (true, false) => Err(cut_short(" before its entities")),
        (false, _) => Err(cannot("it holds no SECTION, so it is no DXF file")),
    }
}

fn cut_short(place: &str) -> crate::error::CoreError {
    cannot(format!("it ends{place}, so part of it is missing: save or copy it again"))
}

/// A text file: a line for the code, a line for the value.
struct Lines<'a> {
    data: &'a [u8],
    at: usize,
    line: usize,
    end: u8,
}

impl<'a> Lines<'a> {
    fn line(&mut self) -> Option<&'a [u8]> {
        let rest = &self.data[self.at..];
        if rest.is_empty() {
            return None;
        }
        self.line += 1;
        let n = rest.iter().position(|b| *b == self.end).unwrap_or(rest.len());
        self.at = (self.at + n + 1).min(self.data.len());
        Some(rest[..n].strip_suffix(b"\r").unwrap_or(&rest[..n]))
    }
}

impl<'a> Source<'a> for Lines<'a> {
    fn next(&mut self) -> Result<Option<Pair<'a>>> {
        let Some(raw) = self.line() else { return Ok(None) };
        let code = std::str::from_utf8(raw).ok().and_then(|t| t.trim().parse::<i32>().ok());
        let Some(code) = code else {
            // Empty lines at the end of a file are common.
            if raw.trim_ascii().is_empty() && self.data[self.at..].iter().all(u8::is_ascii_whitespace) {
                return Ok(None);
            }
            let shown: String = String::from_utf8_lossy(raw).trim().chars().take(40).collect();
            return Err(cannot(format!(
                "line {} should be a group code, a whole number, but says '{shown}': it is no DXF file, or it is damaged there",
                self.line
            )));
        };
        Ok(self.line().map(|value| Pair { code, value: Value::Text(value) }))
    }
}

/// A binary file: codes of two bytes, or one in files of release 12.
struct Binary<'a> {
    data: &'a [u8],
    at: usize,
    wide: bool,
}

impl<'a> Binary<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let part = self.data.get(self.at..self.at.checked_add(n)?)?;
        self.at += n;
        Some(part)
    }

    fn number<const N: usize>(&mut self) -> Option<[u8; N]> {
        self.take(N)?.try_into().ok()
    }

    fn pair(&mut self) -> Option<Pair<'a>> {
        let code = if self.wide {
            i32::from(i16::from_le_bytes(self.number()?))
        } else {
            match self.number::<1>()?[0] {
                255 => i32::from(i16::from_le_bytes(self.number()?)),
                n => i32::from(n),
            }
        };
        let value = match code {
            310..=319 | 1004 => {
                let n = self.number::<1>()?[0];
                self.take(n.into())?;
                Value::Text(b"")
            }
            10..=59 | 110..=149 | 210..=239 | 460..=469 | 1010..=1059 => Value::Real(f64::from_le_bytes(self.number()?)),
            60..=79 | 170..=179 | 270..=289 | 370..=389 | 400..=409 | 1060..=1070 => {
                Value::Whole(i16::from_le_bytes(self.number()?).into())
            }
            90..=99 | 420..=429 | 440..=459 | 1071 => Value::Whole(i32::from_le_bytes(self.number()?).into()),
            160..=169 => Value::Whole(i64::from_le_bytes(self.number()?)),
            290..=299 => Value::Whole(self.number::<1>()?[0].into()),
            _ => {
                let n = self.data.get(self.at..)?.iter().position(|b| *b == 0)?;
                let text = self.take(n)?;
                self.at += 1;
                Value::Text(text)
            }
        };
        Some(Pair { code, value })
    }
}

impl<'a> Source<'a> for Binary<'a> {
    fn next(&mut self) -> Result<Option<Pair<'a>>> {
        // A pair that is not all there counts as the end: the section it lies in is then not closed.
        Ok(self.pair())
    }
}
