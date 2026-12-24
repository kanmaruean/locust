//! The parts any PDF is made of: numbered objects, streams of packed data, and the list at the end
//! that says where each one is.

use std::io::Write;

use crate::error::Result;

/// A PDF as it is written, object by object.
pub(super) struct File<'w, W> {
    w: &'w mut W,
    /// Bytes written so far.
    at: usize,
    /// Where each object starts, the first being number 1.
    objects: Vec<usize>,
}

/// A length as a PDF holds it: PDF knows no exponents, and a ten-thousandth of a millimetre is finer
/// than any printer.
pub(super) fn number(x: f64) -> String {
    let text = format!("{x:.4}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0".into() } else { text.into() }
}

/// Text as a PDF holds it outside of its pages.
pub(super) fn words(text: &str) -> String {
    let plain = |c: char| matches!(c, ' '..='~') && !"()\\".contains(c);
    if text.chars().all(plain) {
        return format!("({text})");
    }
    format!("<FEFF{}>", utf16(text))
}

pub(super) fn utf16(text: &str) -> String {
    text.encode_utf16().map(|u| format!("{u:04X}")).collect()
}

/// Data packed the way PDF and PNG do.
pub(super) fn packed(data: &[u8]) -> Vec<u8> {
    miniz_oxide::deflate::compress_to_vec_zlib(data, 6)
}

impl<'w, W: Write> File<'w, W> {
    pub fn start(w: &'w mut W) -> Result<Self> {
        let mut file = Self { w, at: 0, objects: Vec::new() };
        // The second line tells programs that move files about that this one isn't text.
        file.put(b"%PDF-1.7\n%\xE2\xE3\xCF\xD3\n")?;
        Ok(file)
    }

    fn put(&mut self, bytes: &[u8]) -> Result<()> {
        self.w.write_all(bytes)?;
        self.at += bytes.len();
        Ok(())
    }

    /// The number of an object to be written later.
    pub fn reserve(&mut self) -> usize {
        self.objects.push(0);
        self.objects.len()
    }

    pub fn object(&mut self, number: usize, body: &str) -> Result<()> {
        self.objects[number - 1] = self.at;
        self.put(format!("{number} 0 obj\n{body}\nendobj\n").as_bytes())
    }

    /// An object that holds data, packed here; `about` is what else it says of it.
    pub fn stream(&mut self, number: usize, about: &str, data: &[u8]) -> Result<()> {
        self.data(number, &format!("/Filter/FlateDecode{about}"), &packed(data))
    }

    /// An object that holds data as it is.
    pub fn data(&mut self, number: usize, about: &str, data: &[u8]) -> Result<()> {
        self.objects[number - 1] = self.at;
        self.put(format!("{number} 0 obj\n<<{about}/Length {}>>\nstream\n", data.len()).as_bytes())?;
        self.put(data)?;
        self.put(b"\nendstream\nendobj\n")
    }

    /// Say where everything is.
    pub fn finish(mut self, catalog: usize, info: usize) -> Result<()> {
        let (start, count) = (self.at, self.objects.len() + 1);
        let mut end = format!("xref\n0 {count}\n0000000000 65535 f \n");
        for at in &self.objects {
            debug_assert!(*at > 0, "every number has its object");
            end += &format!("{at:010} 00000 n \n");
        }
        end += &format!("trailer\n<</Size {count}/Root {catalog} 0 R/Info {info} 0 R>>\nstartxref\n{start}\n%%EOF\n");
        self.put(end.as_bytes())
    }
}
