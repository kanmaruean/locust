//! Load cases and load combinations for frame analysis.
//!
//! A [`LoadCase`] is a named set of loads (dead, live, wind). A [`Combination`] adds cases up,
//! each times a factor, and is written the way engineers write it: `1.2 dead + 1.6 live`,
//! optionally with a name in front (`ULS 1: 1.2 dead + 1.6 live`).

use glam::DVec3;

use crate::error::{CoreError, Result};

/// Largest number of combinations one analysis takes.
pub const MAX_COMBINATIONS: usize = 200;

/// A force and a moment at a point: the point in model units, the rest in kN and kN·m, global axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CasePointLoad {
    pub point: DVec3,
    pub force_kn: DVec3,
    pub moment_knm: DVec3,
}

/// A named set of loads that act together (the `load_case` wire type).
#[derive(Debug, Clone, PartialEq)]
pub struct LoadCase {
    name: String,
    pub point_loads: Vec<CasePointLoad>,
    /// Uniform loads in kN per metre of member: none, one for all curves or one per curve.
    pub line_loads_kn_m: Vec<DVec3>,
    /// The members' own weight belongs to this case.
    pub self_weight: bool,
}

fn invalid(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Trim, and turn every run of white space into one space.
fn tidy(text: &str) -> String {
    text.split_whitespace().collect::<Vec<_>>().join(" ")
}

impl LoadCase {
    pub fn new(name: &str) -> Result<Self> {
        let name = tidy(name);
        let first = name
            .chars()
            .next()
            .ok_or_else(|| invalid("a load case needs a name, e.g. dead, live or wind"))?;
        if first.is_ascii_digit() || first == '.' {
            return Err(invalid(format!(
                "load case name '{name}' starts with a number, which a combination would read as a factor; start it with a letter"
            )));
        }
        if let Some(c) = name.chars().find(|c| "+-−*×:()".contains(*c)) {
            return Err(invalid(format!(
                "load case name '{name}' contains '{c}', which has a meaning in combinations; use letters, digits, spaces or _"
            )));
        }
        Ok(Self {
            name,
            point_loads: Vec::new(),
            line_loads_kn_m: Vec::new(),
            self_weight: false,
        })
    }

    pub fn name(&self) -> &str {
        &self.name
    }
}

/// Load cases added up, each times a factor.
#[derive(Debug, Clone, PartialEq)]
pub struct Combination {
    /// The name in front of the colon, or the whole text when there is none.
    pub name: String,
    /// Index into the load cases and the factor on it; every case at most once.
    pub factors: Vec<(usize, f64)>,
}

impl Combination {
    /// Read `1.2 dead + 1.6 live - wind`, with an optional `name:` in front. A term is a factor
    /// (1 when left out) and a case name, with or without `*` between them.
    pub fn parse(text: &str, cases: &[LoadCase]) -> Result<Self> {
        let text = tidy(text);
        let (name, sum) = match text.split_once(':') {
            Some((name, sum)) => (name.trim(), sum.trim()),
            None => (text.as_str(), text.as_str()),
        };
        let bad = |why: String| {
            invalid(format!(
                "load combination '{text}': {why}; write it like 1.2 dead + 1.6 live, or ULS 1: 1.2 dead + 1.6 live"
            ))
        };
        if name.is_empty() {
            return Err(bad("it has no name or no terms".into()));
        }
        let mut factors: Vec<(usize, f64)> = Vec::new();
        let mut rest = sum;
        loop {
            // Signs in front of the term; the first term may do without one.
            let mut sign = 1.0;
            while let Some(c) = rest.chars().next().filter(|c| matches!(c, '+' | '-' | '−')) {
                if c != '+' {
                    sign = -sign;
                }
                rest = rest[c.len_utf8()..].trim_start();
            }
            let end = rest.find(['+', '-', '−']).unwrap_or(rest.len());
            let (term, after) = (rest[..end].trim(), &rest[end..]);
            // Digits and dots only: in 1.5E the E is the case (earthquake), not an exponent.
            let digits = term
                .find(|c: char| !(c.is_ascii_digit() || c == '.'))
                .unwrap_or(term.len());
            let (number, case) = term.split_at(digits);
            let factor = match number {
                "" => 1.0,
                n => n
                    .parse::<f64>()
                    .map_err(|_| bad(format!("'{n}' is not a number")))?,
            };
            let case = case.trim_start();
            let case = case.strip_prefix(['*', '×']).unwrap_or(case).trim();
            if case.is_empty() {
                return Err(bad(if term.is_empty() {
                    "a term is missing".into()
                } else {
                    format!("'{term}' names no load case")
                }));
            }
            let index = cases.iter().position(|c| c.name == case).ok_or_else(|| {
                let known: Vec<&str> = cases.iter().map(LoadCase::name).collect();
                bad(format!(
                    "there is no load case '{case}' (the cases are {})",
                    known.join(", ")
                ))
            })?;
            if factors.iter().any(|&(i, _)| i == index) {
                return Err(bad(format!("it has '{case}' twice")));
            }
            factors.push((index, sign * factor));
            if after.is_empty() {
                break;
            }
            rest = after;
        }
        let weights: Vec<&str> = factors
            .iter()
            .filter(|&&(i, f)| f != 0.0 && cases[i].self_weight)
            .map(|&(i, _)| cases[i].name())
            .collect();
        if weights.len() > 1 {
            return Err(bad(format!(
                "self-weight would count {} times (in {})",
                weights.len(),
                weights.join(", ")
            )));
        }
        Ok(Self {
            name: name.to_string(),
            factors,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cases(names: &[&str]) -> Vec<LoadCase> {
        names.iter().map(|n| LoadCase::new(n).unwrap()).collect()
    }

    fn factors(text: &str, names: &[&str]) -> Vec<(usize, f64)> {
        Combination::parse(text, &cases(names)).unwrap().factors
    }

    #[test]
    fn reads_factors_signs_and_names() {
        let names = ["dead", "live", "wind x"];
        assert_eq!(
            factors("1.35 dead + 1.5 live", &names),
            [(0, 1.35), (1, 1.5)]
        );
        assert_eq!(
            factors("0.9dead-1.5*wind  x", &names),
            [(0, 0.9), (2, -1.5)]
        );
        assert_eq!(factors("live", &names), [(1, 1.0)]);
        assert_eq!(
            factors("- live + -2 × dead", &names),
            [(1, -1.0), (0, -2.0)]
        );
        assert_eq!(factors("dead − .5 wind x", &names), [(0, 1.0), (2, -0.5)]);
        let c = Combination::parse(" ULS  1 : 1.2 dead+1.6 live ", &cases(&names)).unwrap();
        assert_eq!((c.name.as_str(), c.factors.len()), ("ULS 1", 2));
        // Without a name the text is the name.
        assert_eq!(
            Combination::parse("1.2  dead", &cases(&names))
                .unwrap()
                .name,
            "1.2 dead"
        );
    }

    #[test]
    fn a_case_called_e_is_not_an_exponent() {
        assert_eq!(
            factors("1.2D + 1.0E + 0.5 L", &["D", "L", "E"]),
            [(0, 1.2), (2, 1.0), (1, 0.5)]
        );
        assert_eq!(factors("1.0E1 + 2 E", &["E", "E1"]), [(1, 1.0), (0, 2.0)]);
    }

    #[test]
    fn mistakes_are_named() {
        let names = ["dead", "live"];
        for (text, why) in [
            (
                "1.2 dead + 1.6 snow",
                "no load case 'snow' (the cases are dead, live)",
            ),
            ("1.2 dead +", "a term is missing"),
            ("1.2 dead + 1.6", "'1.6' names no load case"),
            ("dead + 0.5 dead", "'dead' twice"),
            ("1.2.3 dead", "'1.2.3' is not a number"),
            ("1,2 dead", "no load case ',2 dead'"),
            ("ULS:", "a term is missing"),
            (": dead", "no name"),
            ("", "no name or no terms"),
        ] {
            let err = Combination::parse(text, &cases(&names))
                .unwrap_err()
                .to_string();
            assert!(err.contains(why), "{text}: {err}");
        }
        for name in ["", "  ", "2nd floor", ".5", "wind-x", "a+b", "x: y"] {
            assert!(LoadCase::new(name).is_err(), "{name}");
        }
    }

    #[test]
    fn self_weight_counts_once() {
        let mut both = cases(&["dead", "steel"]);
        both.iter_mut().for_each(|c| c.self_weight = true);
        assert!(
            Combination::parse("dead + steel", &both)
                .unwrap_err()
                .to_string()
                .contains("count 2 times")
        );
        assert!(Combination::parse("dead + 0 steel", &both).is_ok());
    }
}
