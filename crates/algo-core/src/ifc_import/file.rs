//! The text of an IFC file (ISO 10303-21) as numbered entities, each read when it is asked for.
//!
//! IFC files run to millions of lines, of which a model's shapes use a part, and every IFC entity
//! is one plain record. So the text is only cut into records here, and a record's arguments are
//! read from its text each time it is looked up.

use std::collections::BTreeMap;

use super::Res;

/// Deepest nesting of brackets in one record; the reader recurses on each level.
const MAX_NESTING: usize = 64;

/// One argument of an entity.
#[derive(Debug, Clone, PartialEq)]
pub(super) enum Arg<'a> {
    /// `$` (not given) or `*` (worked out from other arguments).
    None,
    Ref(u64),
    Number(f64),
    /// A string as the file writes it, escapes and all.
    Text(&'a str),
    /// An enumeration or logical value without its dots.
    Word(&'a str),
    List(Vec<Arg<'a>>),
    /// A value with its type's name in front, as in `IFCLABEL('Oak')`.
    Typed(&'a str, Vec<Arg<'a>>),
}

impl<'a> Arg<'a> {
    pub fn as_ref(&self) -> Option<u64> {
        match self {
            Arg::Ref(id) => Some(*id),
            _ => None,
        }
    }

    pub fn as_number(&self) -> Option<f64> {
        match self {
            Arg::Number(x) => Some(*x),
            Arg::Typed(_, args) => args.first().and_then(Arg::as_number),
            _ => None,
        }
    }

    pub fn as_word(&self) -> Option<&'a str> {
        match self {
            Arg::Word(w) => Some(w),
            _ => None,
        }
    }

    pub fn as_list(&self) -> &[Arg<'a>] {
        match self {
            Arg::List(items) => items,
            _ => &[],
        }
    }

    /// The text of a string that isn't blank.
    pub fn as_text(&self) -> Option<String> {
        match self {
            Arg::Text(raw) => {
                let text = unescape(raw);
                let text = text.trim();
                (!text.is_empty()).then(|| text.to_string())
            }
            Arg::Typed(_, args) => args.first().and_then(Arg::as_text),
            _ => None,
        }
    }

    pub fn refs(&self) -> Vec<u64> {
        self.as_list().iter().filter_map(Arg::as_ref).collect()
    }

    pub fn numbers(&self) -> Vec<f64> {
        self.as_list().iter().filter_map(Arg::as_number).collect()
    }
}

/// An entity with its arguments. An argument the record doesn't have reads as not given.
#[derive(Debug, Clone)]
pub(super) struct Entity<'a> {
    pub id: u64,
    pub kind: &'a str,
    args: Vec<Arg<'a>>,
}

impl<'a> Entity<'a> {
    pub fn arg(&self, i: usize) -> &Arg<'a> {
        self.args.get(i).unwrap_or(&Arg::None)
    }

    pub fn len(&self) -> usize {
        self.args.len()
    }

    pub fn number(&self, i: usize) -> Option<f64> {
        self.arg(i).as_number()
    }

    pub fn text(&self, i: usize) -> Option<String> {
        self.arg(i).as_text()
    }

    pub fn refs(&self, i: usize) -> Vec<u64> {
        self.arg(i).refs()
    }

    pub fn link(&self, i: usize) -> Option<u64> {
        self.arg(i).as_ref()
    }

    /// The entity an argument must point to.
    pub fn need(&self, i: usize) -> Res<u64> {
        self.link(i)
            .ok_or_else(|| format!("{} #{} is incomplete", self.kind, self.id))
    }

    /// A number the entity can't do without.
    pub fn need_number(&self, i: usize) -> Res<f64> {
        self.number(i)
            .filter(|x| x.is_finite())
            .ok_or_else(|| format!("{} #{} is incomplete", self.kind, self.id))
    }

    /// A logical argument; `default` where the file says neither true nor false.
    pub fn flag(&self, i: usize, default: bool) -> bool {
        match self.arg(i).as_word() {
            Some("T") => true,
            Some("F") => false,
            _ => default,
        }
    }
}

/// A file's records.
pub(super) struct File<'a> {
    /// Number, name and argument text of each entity, by number.
    records: Vec<(u64, &'a str, &'a str)>,
    /// The entities of each kind, in the order of their numbers.
    by_kind: BTreeMap<&'a str, Vec<u64>>,
    pub schema: String,
}

impl<'a> File<'a> {
    pub fn read(text: &'a str) -> Res<Self> {
        let mut records = Vec::new();
        let mut schema = String::new();
        let mut in_data = false;
        let mut ended = false;
        let mut rest = text;
        while !ended {
            rest = skip_space(rest);
            if rest.is_empty() {
                break;
            }
            let end = record_end(rest).unwrap_or(rest.len());
            let record = rest[..end].trim_end();
            rest = rest.get(end + 1..).unwrap_or("");
            if !in_data {
                if let Some(names) = record.strip_prefix("FILE_SCHEMA") {
                    schema = names.split('\'').nth(1).unwrap_or("").trim().to_uppercase();
                }
                // A DATA section may be named, as in `DATA('part',('IFC4'))`.
                in_data = record
                    .strip_prefix("DATA")
                    .is_some_and(|r| r.is_empty() || skip_space(r).starts_with('('));
            } else if record == "ENDSEC" {
                in_data = false;
            } else if let Some((id, body)) =
                record.strip_prefix('#').and_then(|r| r.split_once('='))
            {
                let Ok(id) = id.trim().parse::<u64>() else {
                    continue;
                };
                let body = skip_space(body);
                let Some(open) = body.find('(') else { continue };
                records.push((id, body[..open].trim_end(), &body[open..]));
            }
            ended = record == "END-ISO-10303-21";
        }
        records.sort_by_key(|r| r.0);
        // Where a number is used twice the first entity keeps it.
        records.dedup_by_key(|r| r.0);
        let mut by_kind: BTreeMap<&str, Vec<u64>> = BTreeMap::new();
        for &(id, kind, _) in &records {
            by_kind.entry(kind).or_default().push(id);
        }
        Ok(Self {
            records,
            by_kind,
            schema,
        })
    }

    fn record(&self, id: u64) -> Option<&(u64, &'a str, &'a str)> {
        self.records
            .binary_search_by_key(&id, |r| r.0)
            .ok()
            .map(|i| &self.records[i])
    }

    /// An entity's kind, without reading its arguments.
    pub fn kind(&self, id: u64) -> &'a str {
        self.record(id).map_or("", |r| r.1)
    }

    pub fn get(&self, id: u64) -> Res<Entity<'a>> {
        let &(id, kind, text) = self
            .record(id)
            .ok_or_else(|| format!("#{id} is missing from the file"))?;
        let mut reader = Args { rest: text };
        let args = reader
            .list(0)
            .ok_or_else(|| format!("{kind} #{id} could not be read"))?;
        Ok(Entity { id, kind, args })
    }

    /// Every entity of a kind that can be read.
    pub fn all(&self, kind: &str) -> impl Iterator<Item = Entity<'a>> + '_ {
        self.by_kind
            .get(kind)
            .into_iter()
            .flatten()
            .filter_map(|&id| self.get(id).ok())
    }

    pub fn kinds(&self) -> impl Iterator<Item = (&'a str, &[u64])> + '_ {
        self.by_kind.iter().map(|(k, ids)| (*k, ids.as_slice()))
    }
}

/// The text after any blanks and `/* comments */`.
fn skip_space(mut s: &str) -> &str {
    loop {
        s = s.trim_start();
        match s.strip_prefix("/*") {
            Some(comment) => s = comment.find("*/").map_or("", |end| &comment[end + 2..]),
            None => return s,
        }
    }
}

/// Where the record ends: its `;`, outside strings and comments.
fn record_end(s: &str) -> Option<usize> {
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b';' => return Some(i),
            quote @ (b'\'' | b'"') => i += 1 + bytes[i + 1..].iter().position(|&b| b == quote)?,
            b'/' if bytes.get(i + 1) == Some(&b'*') => i += 3 + s[i + 2..].find("*/")?,
            _ => {}
        }
        i += 1;
    }
    None
}

struct Args<'a> {
    rest: &'a str,
}

impl<'a> Args<'a> {
    fn take(&mut self, c: char) -> bool {
        self.rest = skip_space(self.rest);
        match self.rest.strip_prefix(c) {
            Some(rest) => {
                self.rest = rest;
                true
            }
            None => false,
        }
    }

    fn list(&mut self, depth: usize) -> Option<Vec<Arg<'a>>> {
        if depth > MAX_NESTING || !self.take('(') {
            return None;
        }
        let mut out = Vec::new();
        if self.take(')') {
            return Some(out);
        }
        loop {
            out.push(self.value(depth)?);
            if self.take(')') {
                return Some(out);
            }
            if !self.take(',') {
                return None;
            }
        }
    }

    /// The characters from the front that `keep` holds for.
    fn run(&mut self, keep: impl Fn(char) -> bool) -> &'a str {
        let end = self.rest.find(|c| !keep(c)).unwrap_or(self.rest.len());
        let (run, rest) = self.rest.split_at(end);
        self.rest = rest;
        run
    }

    fn value(&mut self, depth: usize) -> Option<Arg<'a>> {
        self.rest = skip_space(self.rest);
        let first = self.rest.chars().next()?;
        Some(match first {
            '$' | '*' => {
                self.rest = &self.rest[1..];
                Arg::None
            }
            '#' => {
                self.rest = &self.rest[1..];
                Arg::Ref(self.run(|c| c.is_ascii_digit()).parse().ok()?)
            }
            '(' => Arg::List(self.list(depth + 1)?),
            '.' if self.rest[1..].starts_with(|c: char| c.is_ascii_alphabetic()) => {
                let (word, rest) = self.rest[1..].split_once('.')?;
                self.rest = rest;
                Arg::Word(word)
            }
            '\'' => {
                // A quote inside a string is written twice.
                let body = &self.rest[1..];
                let mut end = 0;
                loop {
                    end += body[end..].find('\'')?;
                    if !body[end + 1..].starts_with('\'') {
                        break;
                    }
                    end += 2;
                }
                self.rest = &body[end + 1..];
                Arg::Text(&body[..end])
            }
            '"' => {
                // Binary data, such as the pixels of a texture: nothing here uses any.
                self.rest = self.rest[1..].split_once('"')?.1;
                Arg::None
            }
            c if c.is_ascii_alphabetic() => {
                let name = self.run(|c| c.is_ascii_alphanumeric() || c == '_');
                Arg::Typed(name, self.list(depth + 1)?)
            }
            _ => {
                let number =
                    self.run(|c| c.is_ascii_digit() || matches!(c, '+' | '-' | '.' | 'e' | 'E'));
                Arg::Number(number.parse().ok()?)
            }
        })
    }
}

/// A string as people read it: `''` is one quote, and `\X2\...\X0\`, `\X4\...\X0\`, `\X\hh` and
/// `\S\c` stand for characters outside plain ASCII.
fn unescape(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    let mut rest = raw;
    while let Some(at) = rest.find(['\'', '\\']) {
        out.push_str(&rest[..at]);
        rest = &rest[at..];
        let wide = |digits: usize| {
            let (hex, after) = rest[4..].split_once("\\X0\\")?;
            hex.is_ascii().then_some(())?;
            let codes: Option<Vec<u32>> = hex
                .as_bytes()
                .chunks(digits)
                .map(|c| u32::from_str_radix(std::str::from_utf8(c).ok()?, 16).ok())
                .collect();
            let codes = codes?;
            let text = if digits == 4 {
                let units: Vec<u16> = codes.iter().map(|&c| c as u16).collect();
                String::from_utf16_lossy(&units)
            } else {
                codes.iter().filter_map(|&c| char::from_u32(c)).collect()
            };
            Some((text, after))
        };
        let read = if let Some(after) = rest.strip_prefix("''") {
            Some(("'".to_string(), after))
        } else if let Some(after) = rest.strip_prefix("\\\\") {
            Some(("\\".to_string(), after))
        } else if rest.starts_with("\\X2\\") {
            wide(4)
        } else if rest.starts_with("\\X4\\") {
            wide(8)
        } else if let Some(hex) = rest.strip_prefix("\\X\\") {
            let code = hex.get(..2).and_then(|h| u8::from_str_radix(h, 16).ok());
            code.map(|c| ((c as char).to_string(), &hex[2..]))
        } else if let Some(shifted) = rest.strip_prefix("\\S\\") {
            let c = shifted.chars().next().filter(char::is_ascii);
            c.map(|c| (((c as u8 + 128) as char).to_string(), &shifted[1..]))
        } else {
            None
        };
        match read {
            Some((text, after)) => {
                out.push_str(&text);
                rest = after;
            }
            // Not an escape: keep the character as it stands.
            None => {
                out.push_str(&rest[..1]);
                rest = &rest[1..];
            }
        }
    }
    out.push_str(rest);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_records_with_comments_strings_and_odd_spacing() {
        let text = "ISO-10303-21;\nHEADER;/* a ; comment */FILE_SCHEMA (('Ifc4x3_add2'));\nENDSEC;\nDATA;\n\
                    #2 = IFCWALL ( 'it''s; (ok)' , $, * ,.T. , (1.,-2.5E-1,#7), IFCLABEL('x'), .5, \"0FF\" ) ;\n\
                    /* #3=IFCSLAB(); */ #1=IFCDOOR();\nENDSEC;\nEND-ISO-10303-21;\n#9=IFCJUNK();";
        let file = File::read(text).unwrap();
        assert_eq!(
            (file.schema.as_str(), file.records.len()),
            ("IFC4X3_ADD2", 2)
        );
        let wall = file.get(2).unwrap();
        assert_eq!((wall.kind, wall.len()), ("IFCWALL", 8));
        assert_eq!(wall.text(0).unwrap(), "it's; (ok)");
        assert!(wall.flag(3, false) && wall.link(1).is_none());
        assert_eq!(
            (wall.arg(4).numbers(), wall.refs(4)),
            (vec![1.0, -0.25], vec![7])
        );
        assert_eq!(
            (wall.text(5).unwrap().as_str(), wall.number(6)),
            ("x", Some(0.5))
        );
        assert_eq!(file.all("IFCDOOR").count(), 1);
        assert!(file.get(9).is_err());
    }

    #[test]
    fn reads_strings_with_every_kind_of_escape() {
        for (raw, text) in [
            (
                "\\X2\\0E1B0E230E300E150E39\\X0\\ 1",
                "\u{e1b}\u{e23}\u{e30}\u{e15}\u{e39} 1",
            ),
            ("\\X2\\D83DDE00\\X0\\", "\u{1f600}"),
            ("\\X4\\0001F600\\X0\\", "\u{1f600}"),
            ("T\\X\\FCr M\\S\\|ller", "Tür Müller"),
            ("a\\\\b \\Q \\X2\\zz", "a\\b \\Q \\X2\\zz"),
            ("ประตู", "ประตู"),
        ] {
            assert_eq!(unescape(raw), text);
        }
    }

    #[test]
    fn broken_records_are_errors_and_not_panics() {
        for args in [
            "(1,2", "((1)", "('open)", "(.T)", "(#x)", "(1 2)", "(1..2)", "(\"0)",
        ] {
            let text = format!("DATA;\n#1=IFCX{args};");
            assert!(File::read(&text).unwrap().get(1).is_err(), "{args}");
        }
        let deep = format!("DATA;\n#1=IFCX{}{};", "(".repeat(5000), ")".repeat(5000));
        assert!(File::read(&deep).unwrap().get(1).is_err());
    }
}
