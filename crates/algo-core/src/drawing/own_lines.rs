//! Line types of files, which can have any pattern.

use std::sync::Mutex;

use super::Linetype;

/// A line type as a file has it.
///
/// Each is kept once for as long as the program runs, so that a line type is as easy to pass around
/// as a colour.
#[derive(Debug, PartialEq)]
pub struct OwnLines {
    pub name: String,
    /// What CAD programs show for it in lists.
    pub about: String,
    /// Dash (positive), gap (negative) and dot (zero) lengths, as the file has them.
    pub pattern: Vec<f64>,
}

// Patterns only hold finite numbers.
impl Eq for OwnLines {}

/// Most line types kept: files are not trusted, and a program that runs for days reads many.
const MOST: usize = 4096;
/// The most dashes a line type can have in CAD programs, with some to spare.
const LONGEST: usize = 32;

impl Linetype {
    /// The line type of a file with this name and pattern; none when it can't be one, or there are
    /// too many already.
    pub fn own(name: &str, about: &str, pattern: &[f64]) -> Option<Self> {
        static KEPT: Mutex<Vec<&OwnLines>> = Mutex::new(Vec::new());
        if name.is_empty() || name.len() > 255 || pattern.len() > LONGEST || !pattern.iter().all(|p| p.is_finite()) {
            return None;
        }
        let about: String = about.chars().take(200).collect();
        let same = Self::from_name(name).filter(|l| l.pattern() == pattern);
        if same.is_some() {
            return same;
        }
        let mut kept = KEPT.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(known) = kept.iter().find(|k| k.name == name && k.pattern == pattern && k.about == about) {
            return Some(Self::Own(known));
        }
        if kept.len() >= MOST {
            return None;
        }
        let new: &OwnLines = Box::leak(Box::new(OwnLines { name: name.into(), about, pattern: pattern.to_vec() }));
        kept.push(new);
        Some(Self::Own(new))
    }
}
