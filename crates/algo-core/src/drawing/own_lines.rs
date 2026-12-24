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
    /// How much longer its dashes are where nothing says how long all of them are: they repeat as
    /// often as those of the line type of Locust that is most like it.
    pub(super) usual: f64,
}

// Patterns only hold finite numbers.
impl Eq for OwnLines {}

/// Most line types kept: files are not trusted, and a program that runs for days reads many.
const MOST: usize = 4096;
/// The most dashes a line type can have in CAD programs, with some to spare.
const LONGEST: usize = 32;

impl Linetype {
    /// The nearest line type Locust has, by the lengths of its dashes and, between two of the same
    /// kind, its name.
    pub(super) fn nearest(name: &str, dashes: &[f64]) -> Self {
        if let Some(l) = Self::from_name(name) {
            return l;
        }
        let name = name.to_uppercase();
        let says = |words: &[&str]| words.iter().any(|w| name.contains(w));
        let marks: Vec<f64> = dashes.iter().copied().filter(|d| *d >= 0.0).collect();
        let longest = marks.iter().copied().fold(0.0, f64::max);
        if dashes.len() < 2 {
            // Without its pattern only the name tells.
            return if says(&["CENTER", "CENTRE", "DASHDOT", "PHANTOM", "DIVIDE", "AXIS"]) {
                Self::Center
            } else if says(&["HIDDEN", "DOT"]) {
                Self::Hidden
            } else if says(&["DASH"]) {
                Self::Dashed
            } else {
                Self::Continuous
            };
        }
        if marks.iter().any(|m| *m < 0.6 * longest) {
            Self::Center
        } else if says(&["DASH"]) {
            Self::Dashed
        } else {
            // Rows of dots, and dashes of one length.
            Self::Hidden
        }
    }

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
        let long = |pattern: &[f64]| pattern.iter().map(|p| p.abs()).sum::<f64>();
        let (like, own) = (long(Self::nearest(name, pattern).pattern()), long(pattern));
        let usual = if like > 0.0 && own > 0.0 { like / own } else { 1.0 };
        let new: &OwnLines = Box::leak(Box::new(OwnLines { name: name.into(), about, pattern: pattern.to_vec(), usual }));
        kept.push(new);
        Some(Self::Own(new))
    }
}
