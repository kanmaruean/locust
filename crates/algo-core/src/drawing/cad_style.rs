//! Dimension styles of an office: the variables of a DXF file's `DIMSTYLE` table, kept as the file
//! has them, so that dimensions look the office's way and stay editable in it.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use super::{Block, DimStyle, Ends, Letters, TextStyle, bad};
use crate::error::Result;

/// A dimension style as a file has it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct CadStyle {
    pub name: String,
    /// Its variables by their group codes; those left out are as [`VARIABLES`] says.
    pub values: BTreeMap<u16, f64>,
    /// What stands before and after a size, `<>` standing for it (`DIMPOST`), and the same for sizes
    /// in other units.
    pub post: String,
    pub other_post: String,
    /// The blocks drawn for arrows by their group codes: 341 for leaders, 342 for both ends of a
    /// dimension line, 343 and 344 for each. One left out is the usual filled arrow.
    pub heads: BTreeMap<u16, Arc<Block>>,
    /// The text style it writes with, and how that looks.
    pub text: Option<Arc<TextStyle>>,
    pub letters: Letters,
    /// What it does another way for some kinds of dimensions, by the number their styles have in the
    /// file: 0 for lengths, 2 for angles, 3 for diameters, 4 for radii, 7 for leaders.
    pub kinds: BTreeMap<u8, CadStyle>,
}

/// A variable of a dimension style: its group code, its name in the header, whether it is a whole
/// number, and what it is in files that leave it out.
pub(crate) type Variable = (u16, &'static str, bool, f64);

pub(crate) const VARIABLES: [Variable; 59] = [
    (40, "$DIMSCALE", false, 1.0),
    (41, "$DIMASZ", false, 0.18),
    (42, "$DIMEXO", false, 0.0625),
    (43, "$DIMDLI", false, 0.38),
    (44, "$DIMEXE", false, 0.18),
    (45, "$DIMRND", false, 0.0),
    (46, "$DIMDLE", false, 0.0),
    (47, "$DIMTP", false, 0.0),
    (48, "$DIMTM", false, 0.0),
    (49, "$DIMFXL", false, 1.0),
    (140, "$DIMTXT", false, 0.18),
    (141, "$DIMCEN", false, 0.09),
    (142, "$DIMTSZ", false, 0.0),
    (143, "$DIMALTF", false, 25.4),
    (144, "$DIMLFAC", false, 1.0),
    (145, "$DIMTVP", false, 0.0),
    (146, "$DIMTFAC", false, 1.0),
    (147, "$DIMGAP", false, 0.09),
    (148, "$DIMALTRND", false, 0.0),
    (71, "$DIMTOL", true, 0.0),
    (72, "$DIMLIM", true, 0.0),
    (73, "$DIMTIH", true, 1.0),
    (74, "$DIMTOH", true, 1.0),
    (75, "$DIMSE1", true, 0.0),
    (76, "$DIMSE2", true, 0.0),
    (77, "$DIMTAD", true, 0.0),
    (78, "$DIMZIN", true, 0.0),
    (79, "$DIMAZIN", true, 0.0),
    (170, "$DIMALT", true, 0.0),
    (171, "$DIMALTD", true, 2.0),
    (172, "$DIMTOFL", true, 0.0),
    (173, "$DIMSAH", true, 0.0),
    (174, "$DIMTIX", true, 0.0),
    (175, "$DIMSOXD", true, 0.0),
    (176, "$DIMCLRD", true, 0.0),
    (177, "$DIMCLRE", true, 0.0),
    (178, "$DIMCLRT", true, 0.0),
    (179, "$DIMADEC", true, 0.0),
    (271, "$DIMDEC", true, 4.0),
    (272, "$DIMTDEC", true, 4.0),
    (273, "$DIMALTU", true, 2.0),
    (274, "$DIMALTTD", true, 2.0),
    (275, "$DIMAUNIT", true, 0.0),
    (276, "$DIMFRAC", true, 0.0),
    (277, "$DIMLUNIT", true, 2.0),
    (278, "$DIMDSEP", true, 46.0),
    (279, "$DIMTMOVE", true, 0.0),
    (280, "$DIMJUST", true, 0.0),
    (281, "$DIMSD1", true, 0.0),
    (282, "$DIMSD2", true, 0.0),
    (283, "$DIMTOLJ", true, 1.0),
    (284, "$DIMTZIN", true, 0.0),
    (285, "$DIMALTZ", true, 0.0),
    (286, "$DIMALTTZ", true, 0.0),
    (288, "$DIMUPT", true, 0.0),
    (289, "$DIMATFIT", true, 3.0),
    (290, "$DIMFXLON", true, 0.0),
    (371, "$DIMLWD", true, -2.0),
    (372, "$DIMLWE", true, -2.0),
];

impl CadStyle {
    /// A variable by its group code.
    pub fn real(&self, code: u16) -> f64 {
        let usual = || VARIABLES.iter().find(|v| v.0 == code).map_or(0.0, |v| v.3);
        self.values.get(&code).copied().unwrap_or_else(usual)
    }

    pub fn whole(&self, code: u16) -> i64 {
        self.real(code) as i64
    }

    pub fn is_on(&self, code: u16) -> bool {
        self.whole(code) != 0
    }

    /// The style for a kind of dimensions, itself where it has none for them.
    pub(crate) fn of_kind(&self, kind: u8) -> &Self {
        self.kinds.get(&kind).unwrap_or(self)
    }

    /// A number as the style writes it: `decimals` places at most, `zeros` saying which to leave out
    /// (4 for the one before the point, 8 for those at the end).
    fn number(&self, x: f64, decimals: i64, zeros: i64) -> String {
        let text = format!("{x:.*}", decimals.clamp(0, 8) as usize);
        let (whole, part) = text.split_once('.').unwrap_or((&text, ""));
        let part = if zeros & 8 != 0 { part.trim_end_matches('0') } else { part };
        if part.is_empty() {
            return if whole == "-0" { "0".into() } else { whole.into() };
        }
        let whole = if zeros & 4 != 0 && matches!(whole, "0" | "-0") { whole.trim_end_matches('0') } else { whole };
        let point = u32::try_from(self.whole(278)).ok().and_then(char::from_u32).filter(|c| !c.is_control()).unwrap_or('.');
        format!("{whole}{point}{part}")
    }

    /// A length as the style writes it. `sign` stands before a radius or diameter, where the style has
    /// nothing else there.
    pub(crate) fn length(&self, x: f64, sign: &str) -> String {
        let factor = self.real(144);
        let x = x * if factor > 0.0 { factor } else { 1.0 };
        let round = self.real(45);
        let x = if round > 0.0 { (x / round).round() * round } else { x };
        let number = self.number(x, self.whole(271), self.whole(78));
        // What follows `[]` is for sizes in other units.
        let post = self.post.split("[]").next().unwrap_or("");
        match post.split_once("<>") {
            Some(("", after)) => format!("{sign}{number}{after}"),
            Some((before, after)) => format!("{before}{number}{after}"),
            None => format!("{sign}{number}{post}"),
        }
    }

    /// An angle in degrees as the style writes it.
    pub(crate) fn angle(&self, degrees: f64) -> String {
        let decimals = Some(self.whole(179)).filter(|d| *d >= 0).unwrap_or_else(|| self.whole(271));
        let zeros = self.whole(79);
        format!("{}°", self.number(degrees, decimals, (zeros & 1) * 4 + (zeros & 2) * 4))
    }

    /// Whether Locust can draw what it says.
    fn check(&self) -> Result<()> {
        let out = |what: &str, way: &str| {
            Err(bad(format!(
                "dimension style `{}` writes {what}, which Locust can't draw yet; {way} in the CAD program and save the DXF again, or leave `style` out and use `ends`, `decimals` and `text_height_mm`",
                self.name
            )))
        };
        if ![2, 6].contains(&self.whole(277)) {
            return out("sizes in feet, fractions or powers of ten", "set its unit format to Decimal");
        }
        if self.is_on(71) || self.is_on(72) {
            return out("tolerances or limits", "set its tolerance method to None");
        }
        if self.is_on(170) {
            return out("sizes in a second unit too", "turn off its alternate units");
        }
        let height = self.text.as_ref().map_or(0.0, |t| t.height).max(self.real(140));
        if !(height > 0.0 && height <= 1e6 && (0.0..=1e6).contains(&self.real(40)) && self.values.values().all(|v| v.abs() <= 1e9)) {
            return Err(bad(format!("dimension style `{}` has impossible sizes: its text is {height} high, at an overall scale of {}", self.name, self.real(40))));
        }
        Ok(())
    }

    /// The style called `name` among those of a drawing.
    pub fn named<'a>(styles: &'a [Self], name: &str) -> Result<&'a Self> {
        let known = || styles.iter().map(|s| format!("`{}`", s.name)).collect::<Vec<_>>().join(", ");
        if styles.is_empty() {
            return Err(bad("the drawing in `style_from` has no dimension styles: wire the `drawing` of `import_dxf` to it, straight from the node"));
        }
        let name = name.trim();
        if name.is_empty() {
            return Err(bad(format!("`style` must name a dimension style of the drawing in `style_from`: {}", known())));
        }
        styles
            .iter()
            .find(|s| s.name == name)
            .or_else(|| styles.iter().find(|s| s.name.to_lowercase() == name.to_lowercase()))
            .ok_or_else(|| bad(format!("there is no dimension style `{name}` in `style_from`; it has {}", known())))
    }
}

/// A dimension style of a file in use. Each is kept once for as long as the program runs, so that a
/// style is as easy to pass around as a colour.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InUse {
    pub style: &'static CadStyle,
    /// What its sizes are multiplied by, its own overall scale (`DIMSCALE`) or another; none goes by
    /// the plot scale of the drawing.
    pub scale: Option<f64>,
}

/// Most styles kept: files are not trusted, and a program that runs for days reads many.
const MOST: usize = 1024;

impl DimStyle {
    /// Dimensions as `style` has them, at its own overall scale or, with `to_plot`, sized for the
    /// plot scale of the drawing.
    pub fn from_cad(style: &CadStyle, to_plot: bool) -> Result<Self> {
        static KEPT: Mutex<Vec<&CadStyle>> = Mutex::new(Vec::new());
        style.check()?;
        style.kinds.values().try_for_each(CadStyle::check)?;
        let mut kept = KEPT.lock().unwrap_or_else(|e| e.into_inner());
        let style: &'static CadStyle = match kept.iter().find(|k| ***k == *style) {
            Some(known) => known,
            None if kept.len() >= MOST => return Err(bad("too many dimension styles were read; start Locust again")),
            None => {
                kept.push(Box::leak(Box::new(style.clone())));
                kept[kept.len() - 1]
            }
        };
        let scale = Some(style.real(40)).filter(|s| *s > 0.0 && !to_plot);
        Ok(Self { ends: Ends::Arrow, decimals: style.whole(271).clamp(0, 8) as u8, text_height: style.real(140), cad: Some(InUse { style, scale }) })
    }

    /// Capital height on paper at a plot scale.
    pub(crate) fn height_at(&self, plot: f64) -> f64 {
        self.text_height * self.cad.and_then(|c| c.scale).map_or(1.0, |s| s / plot)
    }
}
