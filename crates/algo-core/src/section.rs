//! Cross-section shapes of bars: solid circles and rectangles, tubes, boxes and I-beams.
//!
//! A shape lies in the member's local y-z plane, centred on the member's axis: widths run along
//! y, depths along z (see [`crate::frame::member_axes`]). Sizes are in millimetres.
//!
//! [`SectionShape`] turns into text and back without loss (`tube 60.3x4`, `i_beam
//! 120x240x6.2x9.8`), which is how a section travels between nodes.

use std::f64::consts::PI;
use std::fmt;
use std::str::FromStr;

use crate::error::{CoreError, Result};

/// A cross-section with sharp corners, sizes in mm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SectionShape {
    Circle { diameter: f64 },
    Tube { diameter: f64, wall: f64 },
    Rectangle { width: f64, height: f64 },
    Box { width: f64, height: f64, wall: f64 },
    IBeam { width: f64, height: f64, web: f64, flange: f64 },
}

fn invalid(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

impl SectionShape {
    /// The shape called `name` (circle, tube, rectangle, box or i_beam). `b` is the diameter or
    /// width along local y, `h` the depth along local z, `t` the wall or web thickness and `tf`
    /// the flange thickness (0 = same as the web). Sizes a shape does not have are ignored.
    pub fn new(name: &str, b: f64, h: f64, t: f64, tf: f64) -> Result<Self> {
        let need = |v: f64, label: &str| -> Result<f64> {
            if v.is_finite() && v > 0.0 { Ok(v) } else { Err(invalid(format!("section {name} needs {label} > 0, got {v}"))) }
        };
        Ok(match name {
            "circle" => Self::Circle { diameter: need(b, "width_mm (the diameter)")? },
            "tube" => {
                let (d, t) = (need(b, "width_mm (the outside diameter)")?, need(t, "thickness_mm")?);
                if 2.0 * t >= d {
                    return Err(invalid(format!("section tube wall {t} mm is too thick for diameter {d} mm")));
                }
                Self::Tube { diameter: d, wall: t }
            }
            "rectangle" => Self::Rectangle { width: need(b, "width_mm")?, height: need(h, "height_mm")? },
            "box" => {
                let (b, h, t) = (need(b, "width_mm")?, need(h, "height_mm")?, need(t, "thickness_mm")?);
                if 2.0 * t >= b.min(h) {
                    return Err(invalid(format!("section box wall {t} mm is too thick for {b} x {h} mm")));
                }
                Self::Box { width: b, height: h, wall: t }
            }
            "i_beam" => {
                let (b, h) = (need(b, "width_mm (flange width)")?, need(h, "height_mm")?);
                let tw = need(t, "thickness_mm (web)")?;
                let tf = if tf == 0.0 { tw } else { need(tf, "flange_mm")? };
                if 2.0 * tf >= h || tw >= b {
                    return Err(invalid(format!(
                        "section i_beam plates ({tw} mm web, {tf} mm flange) do not fit {b} x {h} mm"
                    )));
                }
                Self::IBeam { width: b, height: h, web: tw, flange: tf }
            }
            other => {
                return Err(invalid(format!("section shape must be circle, tube, rectangle, box or i_beam, got '{other}'")));
            }
        })
    }

    /// `[A, Iy, Iz, J, Wy, Wz]` in mm units: area, second moments of area about local y (depth
    /// along z) and z, torsion constant, elastic section moduli.
    pub fn properties(&self) -> [f64; 6] {
        match *self {
            Self::Circle { diameter: d } => {
                let i = PI * d.powi(4) / 64.0;
                [PI * d * d / 4.0, i, i, 2.0 * i, i / (d / 2.0), i / (d / 2.0)]
            }
            Self::Tube { diameter: d, wall: t } => {
                let di = d - 2.0 * t;
                let i = PI * (d.powi(4) - di.powi(4)) / 64.0;
                [PI * (d * d - di * di) / 4.0, i, i, 2.0 * i, i / (d / 2.0), i / (d / 2.0)]
            }
            Self::Rectangle { width: b, height: h } => {
                let (long, short) = (b.max(h), b.min(h));
                // Torsion constant of a solid rectangle (Roark).
                let j = long * short.powi(3) * (1.0 / 3.0 - 0.21 * short / long * (1.0 - short.powi(4) / (12.0 * long.powi(4))));
                [b * h, b * h.powi(3) / 12.0, h * b.powi(3) / 12.0, j, b * h * h / 6.0, h * b * b / 6.0]
            }
            Self::Box { width: b, height: h, wall: t } => {
                let (bi, hi) = (b - 2.0 * t, h - 2.0 * t);
                let iy = (b * h.powi(3) - bi * hi.powi(3)) / 12.0;
                let iz = (h * b.powi(3) - hi * bi.powi(3)) / 12.0;
                // Thin-walled closed section (Bredt): J = 4 Am² t / perimeter of the mid-line.
                let (bm, hm) = (b - t, h - t);
                let j = 2.0 * t * bm * bm * hm * hm / (bm + hm);
                [b * h - bi * hi, iy, iz, j, iy / (h / 2.0), iz / (b / 2.0)]
            }
            Self::IBeam { width: b, height: h, web: tw, flange: tf } => {
                let hw = h - 2.0 * tf;
                let iy = (b * h.powi(3) - (b - tw) * hw.powi(3)) / 12.0;
                let iz = 2.0 * tf * b.powi(3) / 12.0 + hw * tw.powi(3) / 12.0;
                // Open thin-walled section: sum of b t³ / 3 over the plates (mid-line lengths).
                let j = (2.0 * b * tf.powi(3) + (h - tf) * tw.powi(3)) / 3.0;
                [2.0 * b * tf + hw * tw, iy, iz, j, iy / (h / 2.0), iz / (b / 2.0)]
            }
        }
    }

    /// Slenderness of the walls: D/t for a tube, largest side / t for a box, the larger of web
    /// depth / web thickness and flange outstand / flange thickness for an I-beam, 0 for solids.
    pub fn wall_ratio(&self) -> f64 {
        match *self {
            Self::Tube { diameter, wall } => diameter / wall,
            Self::Box { width, height, wall } => width.max(height) / wall,
            Self::IBeam { width, height, web, flange } => {
                ((height - 2.0 * flange) / web).max((width - web) / (2.0 * flange))
            }
            Self::Circle { .. } | Self::Rectangle { .. } => 0.0,
        }
    }

    /// Length of the outside outline in mm (what gets painted, per length of bar).
    pub fn outer_perimeter(&self) -> f64 {
        match *self {
            Self::Circle { diameter } | Self::Tube { diameter, .. } => PI * diameter,
            Self::Rectangle { width, height } | Self::Box { width, height, .. } => 2.0 * (width + height),
            Self::IBeam { width, height, web, .. } => 2.0 * height + 4.0 * width - 2.0 * web,
        }
    }

    /// The name a drawing or a steel list would use: `CHS 60.3x4`, `SHS 150x150x6`, `RHS 300x150x8`
    /// (depth first), `I 240x120x6.2x9.8` (depth, width, web, flange).
    pub fn designation(&self) -> String {
        match *self {
            Self::Circle { diameter } => format!("Round {diameter}"),
            Self::Tube { diameter, wall } => format!("CHS {diameter}x{wall}"),
            Self::Rectangle { width, height } => format!("Rectangle {height}x{width}"),
            Self::Box { width, height, wall } => {
                format!("{} {height}x{width}x{wall}", if width == height { "SHS" } else { "RHS" })
            }
            Self::IBeam { width, height, web, flange } => format!("I {height}x{width}x{web}x{flange}"),
        }
    }
}

/// `circle D`, `tube DxT`, `rectangle WxH`, `box WxHxT` or `i_beam WxHxWEBxFLANGE`, in the order of
/// the `frame_section` inputs.
impl fmt::Display for SectionShape {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Circle { diameter } => write!(f, "circle {diameter}"),
            Self::Tube { diameter, wall } => write!(f, "tube {diameter}x{wall}"),
            Self::Rectangle { width, height } => write!(f, "rectangle {width}x{height}"),
            Self::Box { width, height, wall } => write!(f, "box {width}x{height}x{wall}"),
            Self::IBeam { width, height, web, flange } => write!(f, "i_beam {width}x{height}x{web}x{flange}"),
        }
    }
}

impl FromStr for SectionShape {
    type Err = CoreError;

    fn from_str(text: &str) -> Result<Self> {
        let bad = || {
            invalid(format!(
                "cannot read section '{text}'; write a shape and its sizes in mm: circle D, tube DxT, rectangle WxH, box WxHxT or i_beam WxHxWEBxFLANGE, e.g. \"tube 60.3x4\""
            ))
        };
        let lower = text.trim().to_lowercase();
        let (name, sizes) = lower.split_once(char::is_whitespace).ok_or_else(bad)?;
        let sizes: Vec<f64> =
            sizes.split(['x', '×']).map(|s| s.trim().parse::<f64>().map_err(|_| bad())).collect::<Result<_>>()?;
        match (name, sizes[..].as_ref()) {
            ("circle", &[d]) => Self::new(name, d, 0.0, 0.0, 0.0),
            ("tube", &[d, t]) => Self::new(name, d, 0.0, t, 0.0),
            ("rectangle", &[b, h]) => Self::new(name, b, h, 0.0, 0.0),
            ("box", &[b, h, t]) => Self::new(name, b, h, t, 0.0),
            ("i_beam", &[b, h, tw, tf]) if tf != 0.0 => Self::new(name, b, h, tw, tf),
            _ => Err(bad()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_goes_there_and_back() {
        for text in ["circle 20", "tube 60.3x4", "rectangle 100x200.5", "box 150x300x8", "i_beam 120x240x6.2x9.8"] {
            assert_eq!(text.parse::<SectionShape>().unwrap().to_string(), text);
        }
        let third = SectionShape::new("tube", 100.0 / 3.0, 0.0, 0.1 + 0.2, 0.0).unwrap();
        assert_eq!(third.to_string().parse::<SectionShape>().unwrap(), third);
        assert_eq!(" I_Beam 120 × 240 x 6 x 10 ".parse::<SectionShape>().unwrap().to_string(), "i_beam 120x240x6x10");
        for text in ["", "tube", "tube 60.3", "tube 60x4x2", "pipe 60x4", "tube 60xNaN", "tube -60x4", "tube 60x30", "box 9x9x9", "i_beam 1x2x3", "i_beam 120x240x6x0"] {
            assert!(text.parse::<SectionShape>().is_err(), "{text}");
        }
    }

    #[test]
    fn names_and_outlines() {
        let shape = |t: &str| t.parse::<SectionShape>().unwrap();
        assert_eq!(shape("box 150x300x8").designation(), "RHS 300x150x8");
        assert_eq!(shape("box 150x150x6").designation(), "SHS 150x150x6");
        assert_eq!(shape("i_beam 120x240x6.2x9.8").designation(), "I 240x120x6.2x9.8");
        // Round the I: two flange outsides, four flange edges, four undersides, two web faces.
        let around = 2.0 * 120.0 + 4.0 * 9.8 + 2.0 * (120.0 - 6.2) + 2.0 * (240.0 - 2.0 * 9.8);
        assert!((shape("i_beam 120x240x6.2x9.8").outer_perimeter() - around).abs() < 1e-9);
    }
}
