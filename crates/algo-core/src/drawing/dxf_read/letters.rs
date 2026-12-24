//! The letters of a DXF file: Windows code pages up to AutoCAD 2006 and UTF-8 since, with codes
//! such as `\U+0E01` and `%%c` in any of them.

use super::super::Align;

/// The upper halves of single-byte code pages, by the names files give them.
#[rustfmt::skip]
const PAGES: [(&str, &str); 9] = [
    ("ANSI_1250", "€\u{fffd}‚\u{fffd}„…†‡\u{fffd}‰Š‹ŚŤŽŹ\u{fffd}‘’“”•–—\u{fffd}™š›śťžź\u{a0}ˇ˘Ł¤Ą¦§¨©Ş«¬\u{ad}®Ż°±˛ł´µ¶·¸ąş»Ľ˝ľżŔÁÂĂÄĹĆÇČÉĘËĚÍÎĎĐŃŇÓÔŐÖ×ŘŮÚŰÜÝŢßŕáâăäĺćçčéęëěíîďđńňóôőö÷řůúűüýţ˙"),
    ("ANSI_1251", "ЂЃ‚ѓ„…†‡€‰Љ‹ЊЌЋЏђ‘’“”•–—\u{fffd}™љ›њќћџ\u{a0}ЎўЈ¤Ґ¦§Ё©Є«¬\u{ad}®Ї°±Ііґµ¶·ё№є»јЅѕїАБВГДЕЖЗИЙКЛМНОПРСТУФХЦЧШЩЪЫЬЭЮЯабвгдежзийклмнопрстуфхцчшщъыьэюя"),
    ("ANSI_1252", "€\u{fffd}‚ƒ„…†‡ˆ‰Š‹Œ\u{fffd}Ž\u{fffd}\u{fffd}‘’“”•–—˜™š›œ\u{fffd}žŸ\u{a0}¡¢£¤¥¦§¨©ª«¬\u{ad}®¯°±²³´µ¶·¸¹º»¼½¾¿ÀÁÂÃÄÅÆÇÈÉÊËÌÍÎÏÐÑÒÓÔÕÖ×ØÙÚÛÜÝÞßàáâãäåæçèéêëìíîïðñòóôõö÷øùúûüýþÿ"),
    ("ANSI_1253", "€\u{fffd}‚ƒ„…†‡\u{fffd}‰\u{fffd}‹\u{fffd}\u{fffd}\u{fffd}\u{fffd}\u{fffd}‘’“”•–—\u{fffd}™\u{fffd}›\u{fffd}\u{fffd}\u{fffd}\u{fffd}\u{a0}΅Ά£¤¥¦§¨©\u{fffd}«¬\u{ad}®―°±²³΄µ¶·ΈΉΊ»Ό½ΎΏΐΑΒΓΔΕΖΗΘΙΚΛΜΝΞΟΠΡ\u{fffd}ΣΤΥΦΧΨΩΪΫάέήίΰαβγδεζηθικλμνξοπρςστυφχψωϊϋόύώ\u{fffd}"),
    ("ANSI_1254", "€\u{fffd}‚ƒ„…†‡ˆ‰Š‹Œ\u{fffd}\u{fffd}\u{fffd}\u{fffd}‘’“”•–—˜™š›œ\u{fffd}\u{fffd}Ÿ\u{a0}¡¢£¤¥¦§¨©ª«¬\u{ad}®¯°±²³´µ¶·¸¹º»¼½¾¿ÀÁÂÃÄÅÆÇÈÉÊËÌÍÎÏĞÑÒÓÔÕÖ×ØÙÚÛÜİŞßàáâãäåæçèéêëìíîïğñòóôõö÷øùúûüışÿ"),
    ("ANSI_1257", "€\u{fffd}‚\u{fffd}„…†‡\u{fffd}‰\u{fffd}‹\u{fffd}¨ˇ¸\u{fffd}‘’“”•–—\u{fffd}™\u{fffd}›\u{fffd}¯˛\u{fffd}\u{a0}\u{fffd}¢£¤\u{fffd}¦§Ø©Ŗ«¬\u{ad}®Æ°±²³´µ¶·ø¹ŗ»¼½¾æĄĮĀĆÄÅĘĒČÉŹĖĢĶĪĻŠŃŅÓŌÕÖ×ŲŁŚŪÜŻŽßąįāćäåęēčéźėģķīļšńņóōõö÷ųłśūüżž˙"),
    ("ANSI_1258", "€\u{fffd}‚ƒ„…†‡ˆ‰\u{fffd}‹Œ\u{fffd}\u{fffd}\u{fffd}\u{fffd}‘’“”•–—˜™\u{fffd}›œ\u{fffd}\u{fffd}Ÿ\u{a0}¡¢£¤¥¦§¨©ª«¬\u{ad}®¯°±²³´µ¶·¸¹º»¼½¾¿ÀÁÂĂÄÅÆÇÈÉÊË\u{300}ÍÎÏĐÑ\u{309}ÓÔƠÖ×ØÙÚÛÜƯ\u{303}ßàáâăäåæçèéêë\u{301}íîïđñ\u{323}óôơö÷øùúûüư₫ÿ"),
    ("DOS437", "ÇüéâäàåçêëèïîìÄÅÉæÆôöòûùÿÖÜ¢£¥₧ƒáíóúñÑªº¿⌐¬½¼¡«»░▒▓│┤╡╢╖╕╣║╗╝╜╛┐└┴┬├─┼╞╟╚╔╩╦╠═╬╧╨╤╥╙╘╒╓╫╪┘┌█▄▌▐▀αßΓπΣσµτΦΘΩδ∞φε∩≡±≥≤⌠⌡÷≈°∙·√ⁿ²■\u{a0}"),
    ("DOS850", "ÇüéâäàåçêëèïîìÄÅÉæÆôöòûùÿÖÜø£Ø×ƒáíóúñÑªº¿®¬½¼¡«»░▒▓│┤ÁÂÀ©╣║╗╝¢¥┐└┴┬├─┼ãÃ╚╔╩╦╠═╬¤ðÐÊËÈıÍÎÏ┘┌█▄¦Ì▀ÓßÔÒõÕµþÞÚÛÙýÝ¯´\u{ad}±‗¾¶§÷¸°¨·¹³²■\u{a0}"),];

/// What a file's bytes above 127 mean.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Page {
    Utf8,
    /// Windows 874 and TIS-620.
    Thai,
    /// The upper half of a single-byte page.
    Upper(&'static str),
    /// Chinese, Japanese or Korean: two bytes to a letter, which Locust has no tables for.
    Double,
}

#[derive(Debug, Clone)]
pub(super) struct Letters {
    page: Page,
    /// For text that is not UTF-8 in a file that should be.
    other: Page,
    /// Something to know about how the file's letters were read.
    pub note: Option<String>,
}

/// A paragraph with its codes taken out.
#[derive(Debug, Default, PartialEq)]
pub(super) struct Paragraph {
    pub text: String,
    /// The height its text starts with, as a number of its own or times the height given.
    pub height: Option<(f64, bool)>,
    pub align: Option<Align>,
}

fn page(name: &str) -> Option<Page> {
    let name = name.trim().to_uppercase().replace("WINDOWS-", "ANSI_").replace("CP", "ANSI_").replace('-', "_");
    match name.as_str() {
        "ANSI_874" | "TIS_620" | "TIS620" | "ISO8859_11" | "8859_11" | "DOS874" => Some(Page::Thai),
        "UTF_8" | "UTF8" => Some(Page::Utf8),
        "ANSI_932" | "ANSI_936" | "ANSI_949" | "ANSI_950" | "ANSI_1361" | "DOS932" | "JOHAB" | "KSC5601" | "BIG5" | "GB2312" => {
            Some(Page::Double)
        }
        _ => PAGES.iter().find(|p| p.0 == name).map(|p| Page::Upper(p.1)),
    }
}

/// A byte of Windows 874.
fn thai(byte: u8) -> char {
    match byte {
        0x80 => '€',
        0x85 => '…',
        0x91..=0x94 => ['‘', '’', '“', '”'][usize::from(byte - 0x91)],
        0x95..=0x97 => ['•', '–', '—'][usize::from(byte - 0x95)],
        0xA0 => '\u{A0}',
        0xA1..=0xDA | 0xDF..=0xFB => char::from_u32(0x0E00 + u32::from(byte) - 0xA0).unwrap_or('\u{FFFD}'),
        _ => '\u{FFFD}',
    }
}

impl Page {
    fn letter(self, byte: u8) -> char {
        match self {
            _ if byte < 128 => char::from(byte),
            Self::Thai => thai(byte),
            Self::Upper(half) => half.chars().nth(usize::from(byte - 128)).unwrap_or('\u{FFFD}'),
            Self::Utf8 | Self::Double => char::from(byte),
        }
    }

    fn read(self, raw: &[u8]) -> Option<String> {
        if raw.is_ascii() {
            return Some(raw.iter().map(|b| char::from(*b)).collect());
        }
        match self {
            Self::Utf8 => std::str::from_utf8(raw).ok().map(str::to_string),
            Self::Double => {
                let mut out = String::new();
                let mut bytes = raw.iter();
                while let Some(b) = bytes.next() {
                    if *b < 128 {
                        out.push(char::from(*b));
                    } else {
                        bytes.next();
                        out.push('\u{25A1}');
                    }
                }
                Some(out)
            }
            _ => Some(raw.iter().map(|b| self.letter(*b)).collect()),
        }
    }
}

/// Whether text that is valid UTF-8 can't well be anything else: Thai bytes can form valid UTF-8 by
/// chance, but have none between 80 and 9F.
fn surely_utf8(raw: &[u8]) -> bool {
    raw.iter().any(|b| (0x80..0xA0).contains(b))
}

impl Letters {
    /// For a file of a version (`AC1015`) that names a code page, and all its text.
    pub fn of<'a>(version: &str, name: &str, texts: impl Iterator<Item = &'a [u8]>) -> Self {
        let named = page(name);
        let mut note = None;
        let fallback = named.unwrap_or(Page::Upper(PAGES[2].1));
        if version >= "AC1021" {
            return Self { page: Page::Utf8, other: if fallback == Page::Utf8 { Page::Thai } else { fallback }, note };
        }
        let mut texts = texts.filter(|t| !t.is_ascii()).peekable();
        let any = texts.peek().is_some();
        let (mut valid, mut sure) = (true, false);
        for t in texts {
            valid &= std::str::from_utf8(t).is_ok();
            sure |= surely_utf8(t);
        }
        if any && valid && (sure || fallback != Page::Thai) && fallback != Page::Utf8 {
            note = Some(format!("the file says its letters are in code page {name}, but they are UTF-8 and were read as that"));
            return Self { page: Page::Utf8, other: fallback, note };
        }
        if any && fallback == Page::Double {
            note = Some(format!("letters in code page {name} (two bytes each) show as boxes: save the file as DXF 2007 or later to keep them"));
        } else if any && named.is_none() && !name.is_empty() {
            note = Some(format!("code page {name} is not known here, so letters outside ASCII were read as Windows 1252"));
        }
        Self { page: fallback, other: fallback, note }
    }

    fn bytes(&self, raw: &[u8]) -> String {
        self.page.read(raw).or_else(|| self.other.read(raw)).unwrap_or_else(|| String::from_utf8_lossy(raw).into_owned())
    }

    /// A name (of a layer, a block, a file) as the file has it.
    pub fn name(&self, raw: &[u8]) -> String {
        let text = self.bytes(raw.trim_ascii());
        if !text.contains("\\U+") && !text.contains("\\M+") {
            return text;
        }
        let mut out = String::with_capacity(text.len());
        let mut rest = text.as_str();
        while let Some(i) = rest.find('\\') {
            out.push_str(&rest[..i]);
            rest = &rest[i..];
            match coded(rest) {
                Some((c, n)) => {
                    out.push(c);
                    rest = &rest[n..];
                }
                None => {
                    out.push('\\');
                    rest = &rest[1..];
                }
            }
        }
        out + rest
    }

    /// A text as the file has it, codes and all, with letters written as `\U+0E01` in place.
    pub fn raw(&self, raw: &[u8]) -> String {
        let text = self.bytes(raw);
        if !text.contains("\\U+") && !text.contains("\\M+") {
            return text;
        }
        let mut out = String::with_capacity(text.len());
        let mut rest = text.as_str();
        while let Some(c) = rest.chars().next() {
            let (n, coded) = coded(rest).map_or((c.len_utf8(), None), |(c, n)| (n, Some(c)));
            // What would start a code of its own stays written as it is.
            match coded.filter(|c| !"\\{}^%".contains(*c)) {
                Some(c) => out.push(c),
                None => out.push_str(&rest[..n]),
            }
            rest = &rest[n..];
        }
        out
    }

    /// One line of text, its signs in place of their codes.
    pub fn line(&self, raw: &[u8]) -> String {
        let text = self.bytes(raw);
        let mut out = String::with_capacity(text.len());
        let mut rest = text.as_str();
        while let Some(c) = rest.chars().next() {
            let (sign, n) = coded(rest).map(|(c, n)| (Some(c), n)).or_else(|| self.sign(rest)).unwrap_or((Some(c), c.len_utf8()));
            out.extend(sign.map(|c| if c.is_control() { ' ' } else { c }));
            rest = &rest[n..];
        }
        out
    }

    /// A code of the kind `%%c`, or a control character written with `^`: what it stands for, if
    /// anything that shows, and how many bytes it takes.
    fn sign(&self, text: &str) -> Option<(Option<char>, usize)> {
        if let Some(rest) = text.strip_prefix("%%") {
            let next = rest.chars().next()?;
            return Some(match next.to_ascii_lowercase() {
                'c' => (Some('Ø'), 3),
                'd' => (Some('°'), 3),
                'p' => (Some('±'), 3),
                '%' => (Some('%'), 3),
                // Underlined, overlined and struck through, on and off.
                'u' | 'o' | 'k' => (None, 3),
                _ => {
                    let number: u8 = rest.get(..3).filter(|d| d.bytes().all(|b| b.is_ascii_digit()))?.parse().ok()?;
                    let page = if self.page == Page::Utf8 { self.other } else { self.page };
                    (Some(page.letter(number)), 5)
                }
            });
        }
        let next = text.strip_prefix('^')?.chars().next()?;
        match next {
            ' ' => Some((Some('^'), 2)),
            'J' => Some((Some('\n'), 2)),
            'I' => Some((Some(' '), 2)),
            'M' => Some((None, 2)),
            _ => None,
        }
    }

    /// Text of several lines with formatting codes, as `MTEXT` has it.
    pub fn paragraph(&self, raw: &[u8]) -> Paragraph {
        self.plain(&self.bytes(raw))
    }

    fn plain(&self, text: &str) -> Paragraph {
        let mut out = Paragraph::default();
        let mut rest = text;
        while let Some(c) = rest.chars().next() {
            if let Some((c, n)) = coded(rest) {
                out.text.push(c);
                rest = &rest[n..];
                continue;
            }
            if let Some((sign, n)) = self.sign(rest) {
                out.text.extend(sign);
                rest = &rest[n..];
                continue;
            }
            rest = &rest[c.len_utf8()..];
            match c {
                '{' | '}' => {}
                '\\' => rest = self.code(rest, &mut out),
                c if c.is_control() => out.text.push(' '),
                c => out.text.push(c),
            }
        }
        out
    }

    /// What follows a backslash; gives the text after it.
    fn code<'t>(&self, text: &'t str, out: &mut Paragraph) -> &'t str {
        let Some(c) = text.chars().next() else { return text };
        let rest = &text[c.len_utf8()..];
        match c {
            'P' | 'N' | 'X' => out.text.push('\n'),
            '~' => out.text.push(' '),
            'L' | 'l' | 'O' | 'o' | 'K' | 'k' => {}
            'A' | 'C' | 'c' | 'F' | 'f' | 'H' | 'Q' | 'T' | 'W' | 'p' | 'S' => {
                let Some(end) = rest.find(';') else {
                    out.text.push(c);
                    return rest;
                };
                let value = &rest[..end];
                match c {
                    // Only what is said before any letter counts for the whole.
                    'H' if out.text.is_empty() => {
                        let times = value.ends_with(['x', 'X']);
                        let number = value.trim_end_matches(['x', 'X']).trim().parse::<f64>();
                        out.height = number.ok().filter(|h| h.is_finite() && *h > 0.0).map(|h| (h, times)).or(out.height);
                    }
                    'p' => {
                        out.align = match value.split_once('q').and_then(|(_, a)| a.chars().next()) {
                            Some('l' | 'j' | 'd') => Some(Align::Left),
                            Some('c') => Some(Align::Center),
                            Some('r') => Some(Align::Right),
                            _ => out.align,
                        }
                    }
                    'S' => self.stack(value, &mut out.text),
                    _ => {}
                }
                return &rest[end + 1..];
            }
            c => out.text.push(c),
        }
        rest
    }

    /// Two texts over each other, as a fraction or tolerance: written side by side.
    fn stack(&self, value: &str, out: &mut String) {
        let (over, under) = match value.find(['^', '/', '#']) {
            Some(i) => (&value[..i], value[i + 1..].trim_start()),
            None => (value, ""),
        };
        if out.ends_with(|c: char| c.is_ascii_digit()) {
            out.push(' ');
        }
        let [over, under] = [over, under].map(|t| self.plain(t.trim()).text);
        out.push_str(&over);
        if !over.is_empty() && !under.is_empty() {
            out.push('/');
        }
        out.push_str(&under);
    }
}

/// A letter written as `\U+0E01` or `\M+18140`, and how many bytes that takes. The second kind, two
/// bytes of a Chinese, Japanese or Korean page, gives a box.
pub(in crate::drawing) fn coded(text: &str) -> Option<(char, usize)> {
    let hex = |digits: Option<&str>| digits.filter(|d| d.bytes().all(|b| b.is_ascii_hexdigit())).and_then(|d| u32::from_str_radix(d, 16).ok());
    if text.starts_with("\\U+") {
        let first = hex(text.get(3..7))?;
        // Letters past FFFF are written as two halves.
        if (0xD800..0xDC00).contains(&first)
            && text.get(7..10) == Some("\\U+")
            && let Some(second) = hex(text.get(10..14)).filter(|s| (0xDC00..0xE000).contains(s))
        {
            return char::from_u32(0x10000 + ((first - 0xD800) << 10) + (second - 0xDC00)).map(|c| (c, 14));
        }
        return Some((char::from_u32(first).unwrap_or('\u{FFFD}'), 7));
    }
    if text.starts_with("\\M+") {
        let code = hex(text.get(3..8))?;
        return Some((char::from_u32(code & 0xFFFF).filter(|c| c.is_ascii()).unwrap_or('\u{25A1}'), 8));
    }
    None
}

/// Whether a Thai letter is a mark over or under the letter before it.
fn mark(c: char) -> bool {
    matches!(c, '\u{0E31}' | '\u{0E34}'..='\u{0E3A}' | '\u{0E47}'..='\u{0E4E}')
}

/// Whether these letters can stand together in Thai: marks and following vowels after a
/// consonant, leading vowels before one.
fn reads_as_thai(run: &[char]) -> bool {
    let consonant = |c: char| ('\u{0E01}'..='\u{0E2E}').contains(&c);
    run.iter().enumerate().all(|(i, &c)| {
        let before = i.checked_sub(1).map(|i| run[i]);
        match c {
            c if mark(c) => before.is_some_and(|b| consonant(b) || (mark(b) && i > 1 && !mark(run[i - 2]))),
            '\u{0E30}' | '\u{0E32}' | '\u{0E33}' | '\u{0E45}' => before.is_some_and(|b| consonant(b) || mark(b) || b == '\u{0E32}'),
            '\u{0E40}'..='\u{0E44}' => run.get(i + 1).is_some_and(|c| consonant(*c)),
            _ => true,
        }
    })
}

/// Thai that a file holds as Western letters: `ËéÍ§` for `ห้อง`. Drawings made on Thai Windows with
/// Thai SHX fonts, then saved in a Western code page or by a newer CAD program, come like this: the
/// font alone made Thai of the letters. `None` when the text doesn't read as Thai that way.
pub(in crate::drawing) fn thai_in_western(text: &str) -> Option<String> {
    let as_thai = |c: char| match c as u32 {
        n @ (0xA1..=0xDA | 0xDF..=0xFB) => char::from_u32(n - 0xA0 + 0x0E00),
        _ => None,
    };
    let letters: Vec<char> = text.chars().collect();
    let mut out = String::with_capacity(3 * text.len());
    let mut found = false;
    let mut i = 0;
    while i < letters.len() {
        let run: Vec<char> = letters[i..].iter().map_while(|c| as_thai(*c)).collect();
        if run.is_empty() {
            out.push(letters[i]);
            i += 1;
            continue;
        }
        let end = i + run.len();
        let touches = |c: Option<&char>| c.is_some_and(|c| c.is_alphabetic());
        let alone = !touches(i.checked_sub(1).and_then(|k| letters.get(k))) && !touches(letters.get(end));
        if alone && reads_as_thai(&run) && (run.len() > 1 || run[0].is_alphabetic() && letters[i].is_alphabetic()) {
            found |= run.len() > 2 || run.iter().any(|c| mark(*c));
            out.extend(run);
        } else {
            out.extend(&letters[i..end]);
        }
        i = end;
    }
    found.then_some(out)
}

/// What the keys `!` to `~` of an American keyboard type on a Thai one (Kedmanee).
const THAI_KEYS: &str = "+.\u{0E52}\u{0E53}\u{0E54}\u{0E3F}\u{0E07}\u{0E56}\u{0E57}\u{0E55}\u{0E59}\u{0E21}\u{0E02}\u{0E43}\
    \u{0E1D}\u{0E08}\u{0E45}/-\u{0E20}\u{0E16}\u{0E38}\u{0E36}\u{0E04}\u{0E15}\u{0E0B}\u{0E27}\u{0E12}\
    \u{0E0A}\u{0E2C}\u{0E26}\u{0E51}\u{0E24}\u{0E3A}\u{0E09}\u{0E0F}\u{0E0E}\u{0E42}\u{0E0C}\u{0E47}\
    \u{0E13}\u{0E4B}\u{0E29}\u{0E28}?\u{0E4C}\u{0E2F}\u{0E0D}\u{0E50}\u{0E11}\u{0E06}\u{0E18}\u{0E4A}\
    \u{0E2E}\")\u{0E4D}(\u{0E1A}\u{0E03}\u{0E25}\u{0E39}\u{0E58}_\u{0E1F}\u{0E34}\u{0E41}\u{0E01}\
    \u{0E33}\u{0E14}\u{0E40}\u{0E49}\u{0E23}\u{0E48}\u{0E32}\u{0E2A}\u{0E17}\u{0E37}\u{0E19}\u{0E22}\
    \u{0E46}\u{0E1E}\u{0E2B}\u{0E30}\u{0E35}\u{0E2D}\u{0E44}\u{0E1B}\u{0E31}\u{0E1C}\u{0E10}\u{0E05},%";

/// Thai that a file holds as the keys it was typed with: `shk,` for `ห้าม`. Old Thai SHX fonts
/// draw the Thai letter of each key. `None` when the text doesn't read as Thai that way, such as
/// a plain number.
pub(in crate::drawing) fn thai_from_keys(text: &str) -> Option<String> {
    let typed = text.is_ascii() && text.bytes().any(|b| b.is_ascii_alphabetic());
    let on_keys = |c: char| (c as usize).checked_sub(33).and_then(|k| THAI_KEYS.chars().nth(k)).unwrap_or(c);
    let thai: Vec<char> = text.chars().map(on_keys).collect();
    (typed && thai.split(|c| c.is_whitespace()).all(reads_as_thai)).then(|| thai.into_iter().collect())
}

/// The key of a Thai letter, for texts in fonts that draw the letter of each key.
pub(in crate::drawing) fn key_for_thai(c: char) -> Option<char> {
    let thai = ('\u{0E01}'..='\u{0E5B}').contains(&c);
    let key = THAI_KEYS.chars().position(|k| k == c).filter(|_| thai)?;
    char::from_u32(33 + key as u32)
}
