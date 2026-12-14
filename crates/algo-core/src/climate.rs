//! Climate analysis in the spirit of Ladybug: weather files, sun positions, sun paths, cumulative
//! sky radiation and direct sun hours on meshes, with shading by context geometry.
//!
//! Conventions:
//! - Weather is one typical (non-leap) year of 8760 hourly records, as in an EPW file. Record `i`
//!   covers the hour from `i % 24` to `i % 24 + 1` local standard time on day `i / 24`; its sun
//!   position is taken at the middle of that hour.
//! - Model axes: +Z is up and, with `north_deg = 0`, +Y points north and +X east. `north_deg`
//!   turns north counter-clockwise from +Y (as Ladybug's `north` input does).
//! - Azimuths are degrees clockwise from north; altitudes are degrees above the horizon.
//! - Sun directions point from the ground *toward* the sun.
//! - Radiation values are irradiation (energy per area) in Wh/m² inside this module.

use std::f64::consts::PI;

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::Mesh;

pub(crate) fn invalid(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Hours in the typical (non-leap) year used for weather data.
pub const HOURS_PER_YEAR: usize = 8760;

/// Days in each month of a non-leap year.
pub const DAYS_IN_MONTH: [usize; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];

/// Day of year (1-based) of a month (1-12) and day (1-31) in a non-leap year.
pub fn day_of_year(month: usize, day: usize) -> Result<usize> {
    if !(1..=12).contains(&month) {
        return Err(invalid(format!("month must be 1..12, got {month}")));
    }
    let days = DAYS_IN_MONTH[month - 1];
    if !(1..=days).contains(&day) {
        return Err(invalid(format!("day must be 1..{days} for month {month}, got {day}")));
    }
    Ok(DAYS_IN_MONTH[..month - 1].iter().sum::<usize>() + day)
}

/// Month (1-12) of a 0-based hour of the year.
pub fn month_of_hour(hoy: usize) -> usize {
    let mut doy = hoy / 24;
    for (m, &d) in DAYS_IN_MONTH.iter().enumerate() {
        if doy < d {
            return m + 1;
        }
        doy -= d;
    }
    12
}

// ============================================================================
// Location & sun position
// ============================================================================

/// A site on the globe.
#[derive(Debug, Clone, PartialEq)]
pub struct Location {
    pub name: String,
    /// Degrees, north positive.
    pub latitude_deg: f64,
    /// Degrees, east positive.
    pub longitude_deg: f64,
    /// Hours from UTC of local standard time, east positive (Bangkok +7, New York -5).
    pub time_zone_h: f64,
    pub elevation_m: f64,
}

impl Location {
    pub fn new(latitude_deg: f64, longitude_deg: f64, time_zone_h: f64, elevation_m: f64) -> Result<Self> {
        for (v, label) in [
            (latitude_deg, "latitude_deg"),
            (longitude_deg, "longitude_deg"),
            (time_zone_h, "time_zone_h"),
            (elevation_m, "elevation_m"),
        ] {
            if !v.is_finite() {
                return Err(invalid(format!("{label} must be finite, got {v}")));
            }
        }
        if !(-90.0..=90.0).contains(&latitude_deg) {
            return Err(invalid(format!("latitude_deg must be in -90..90, got {latitude_deg}")));
        }
        if !(-180.0..=180.0).contains(&longitude_deg) {
            return Err(invalid(format!("longitude_deg must be in -180..180, got {longitude_deg}")));
        }
        if !(-12.0..=14.0).contains(&time_zone_h) {
            return Err(invalid(format!("time_zone_h must be in -12..14, got {time_zone_h}")));
        }
        // The same range EnergyPlus accepts in weather files; far outside it the clear-sky model
        // overflows (it takes exp(-elevation / 1250)).
        if !(-1000.0..=10_000.0).contains(&elevation_m) {
            return Err(invalid(format!("elevation_m must be in -1000..10000 metres, got {elevation_m}")));
        }
        Ok(Self {
            name: String::new(),
            latitude_deg,
            longitude_deg,
            time_zone_h,
            elevation_m,
        })
    }
}

/// Where the sun is at one moment.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SunPosition {
    pub altitude_deg: f64,
    /// Degrees clockwise from north.
    pub azimuth_deg: f64,
    /// Unit vector from the ground toward the sun in model axes (see module docs).
    pub to_sun: DVec3,
}

impl SunPosition {
    pub fn is_up(&self) -> bool {
        self.altitude_deg > 0.0
    }
}

/// Unit vector toward a sky direction given by altitude and azimuth (degrees), with north turned
/// `north_deg` counter-clockwise from +Y.
pub fn sky_direction(altitude_deg: f64, azimuth_deg: f64, north_deg: f64) -> DVec3 {
    let (alt, az, n) = (altitude_deg.to_radians(), azimuth_deg.to_radians(), north_deg.to_radians());
    let east_c = alt.cos() * az.sin();
    let north_c = alt.cos() * az.cos();
    let north = DVec3::new(-n.sin(), n.cos(), 0.0);
    let east = DVec3::new(n.cos(), n.sin(), 0.0);
    (east * east_c + north * north_c + DVec3::Z * alt.sin()).normalize()
}

/// Sun position (NOAA general solar position equations, geometric, no refraction) for a day of
/// the year (1-365) and a decimal hour of local standard time (12.5 = 12:30).
pub fn sun_position(loc: &Location, doy: f64, hour: f64, north_deg: f64) -> SunPosition {
    let lat = loc.latitude_deg.to_radians();
    let gamma = 2.0 * PI / 365.0 * (doy - 1.0 + (hour - 12.0) / 24.0);
    let eqtime = 229.18
        * (0.000075 + 0.001868 * gamma.cos() - 0.032077 * gamma.sin()
            - 0.014615 * (2.0 * gamma).cos()
            - 0.040849 * (2.0 * gamma).sin());
    let decl = 0.006918 - 0.399912 * gamma.cos() + 0.070257 * gamma.sin()
        - 0.006758 * (2.0 * gamma).cos()
        + 0.000907 * (2.0 * gamma).sin()
        - 0.002697 * (3.0 * gamma).cos()
        + 0.00148 * (3.0 * gamma).sin();
    let time_offset = eqtime + 4.0 * loc.longitude_deg - 60.0 * loc.time_zone_h;
    let true_solar_min = hour * 60.0 + time_offset;
    let ha = (true_solar_min / 4.0 - 180.0).to_radians();
    let cos_zen = (lat.sin() * decl.sin() + lat.cos() * decl.cos() * ha.cos()).clamp(-1.0, 1.0);
    let altitude = 90.0 - cos_zen.acos().to_degrees();
    // Azimuth measured from south toward west, then turned to clockwise from north.
    let az_south = ha.sin().atan2(ha.cos() * lat.sin() - decl.tan() * lat.cos());
    let azimuth = (az_south.to_degrees() + 180.0).rem_euclid(360.0);
    SunPosition {
        altitude_deg: altitude,
        azimuth_deg: azimuth,
        to_sun: sky_direction(altitude, azimuth, north_deg),
    }
}

/// Sun position at the middle of a 0-based hour of the year.
pub fn sun_at_hour(loc: &Location, hoy: usize, north_deg: f64) -> SunPosition {
    sun_position(loc, (hoy / 24 + 1) as f64, (hoy % 24) as f64 + 0.5, north_deg)
}

// ============================================================================
// Weather (EPW)
// ============================================================================

/// One typical year of hourly weather (8760 records).
#[derive(Debug, Clone, PartialEq)]
pub struct Weather {
    pub location: Location,
    pub dry_bulb_c: Vec<f64>,
    pub dew_point_c: Vec<f64>,
    pub relative_humidity_pct: Vec<f64>,
    pub pressure_pa: Vec<f64>,
    /// Global horizontal irradiance over the hour, Wh/m².
    pub ghi_wh_m2: Vec<f64>,
    /// Direct normal irradiance over the hour, Wh/m².
    pub dni_wh_m2: Vec<f64>,
    /// Diffuse horizontal irradiance over the hour, Wh/m².
    pub dhi_wh_m2: Vec<f64>,
    pub wind_direction_deg: Vec<f64>,
    pub wind_speed_m_s: Vec<f64>,
    /// Values marked missing in the file and filled in (previous valid value, or 0 for radiation).
    pub missing_values: usize,
}

fn parse_f64(field: Option<&str>, what: &str, line_no: usize) -> Result<f64> {
    let raw = field.ok_or_else(|| invalid(format!("EPW line {line_no}: missing field {what}")))?;
    let v: f64 = raw
        .trim()
        .parse()
        .map_err(|_| invalid(format!("EPW line {line_no}: {what} is not a number: '{}'", raw.trim())))?;
    if !v.is_finite() {
        return Err(invalid(format!("EPW line {line_no}: {what} is not finite")));
    }
    Ok(v)
}

/// Fill missing values (None) with the previous valid one (the first valid one at the start).
fn fill_missing(values: Vec<Option<f64>>, label: &str, missing: &mut usize) -> Result<Vec<f64>> {
    let first = values
        .iter()
        .flatten()
        .copied()
        .next()
        .ok_or_else(|| invalid(format!("EPW has no valid {label} values")))?;
    let mut last = first;
    Ok(values
        .into_iter()
        .map(|v| match v {
            Some(x) => {
                last = x;
                x
            }
            None => {
                *missing += 1;
                last
            }
        })
        .collect())
}

impl Weather {
    /// Parse the text of an EnergyPlus weather (EPW) file. Leap-year files (8784 records) drop
    /// 29 February. Records must run in order from 1 January hour 1 to 31 December hour 24.
    pub fn from_epw(text: &str) -> Result<Self> {
        let mut lines = text.lines().enumerate().map(|(i, l)| (i + 1, l.trim_end_matches('\r')));
        let (_, loc_line) = lines
            .by_ref()
            .find(|(_, l)| !l.trim().is_empty())
            .ok_or_else(|| invalid("EPW text is empty"))?;
        let loc_fields: Vec<&str> = loc_line.split(',').collect();
        if !loc_fields.first().is_some_and(|f| f.trim().eq_ignore_ascii_case("LOCATION")) {
            return Err(invalid("EPW text must start with a LOCATION line (is this an .epw file?)"));
        }
        let mut location = Location::new(
            parse_f64(loc_fields.get(6).copied(), "latitude", 1)?,
            parse_f64(loc_fields.get(7).copied(), "longitude", 1)?,
            parse_f64(loc_fields.get(8).copied(), "time zone", 1)?,
            parse_f64(loc_fields.get(9).copied(), "elevation", 1)?,
        )?;
        location.name = [1usize, 2, 3]
            .iter()
            .filter_map(|&i| loc_fields.get(i).map(|s| s.trim()))
            .filter(|s| !s.is_empty() && *s != "-")
            .collect::<Vec<_>>()
            .join(", ");

        // Skip the remaining header lines up to and including DATA PERIODS.
        let mut found_periods = false;
        for (_, l) in lines.by_ref() {
            if l.trim_start().to_ascii_uppercase().starts_with("DATA PERIODS") {
                found_periods = true;
                break;
            }
        }
        if !found_periods {
            return Err(invalid("EPW text has no DATA PERIODS header line"));
        }

        let mut missing = 0usize;
        let mut cols: [Vec<Option<f64>>; 9] = Default::default();
        let mut hoy = 0usize;
        for (line_no, l) in lines {
            if l.trim().is_empty() {
                continue;
            }
            let f: Vec<&str> = l.split(',').collect();
            let month = parse_f64(f.get(1).copied(), "month", line_no)? as usize;
            let day = parse_f64(f.get(2).copied(), "day", line_no)? as usize;
            let hour = parse_f64(f.get(3).copied(), "hour", line_no)? as usize;
            if month == 2 && day == 29 {
                continue;
            }
            if hoy >= HOURS_PER_YEAR {
                return Err(invalid(format!("EPW line {line_no}: more than {HOURS_PER_YEAR} hourly records (sub-hourly files are not supported)")));
            }
            let expect_doy = hoy / 24 + 1;
            let expect_hour = hoy % 24 + 1;
            if day_of_year(month, day).ok() != Some(expect_doy) || hour != expect_hour {
                return Err(invalid(format!(
                    "EPW line {line_no}: expected the record for day {expect_doy} of the year, hour {expect_hour}, found {month}/{day} hour {hour}; records must cover one full year in order"
                )));
            }
            // (column, missing threshold): a value >= threshold is missing.
            const SPEC: [(usize, f64); 9] = [
                (6, 99.9),
                (7, 99.9),
                (8, 999.0),
                (9, 999_999.0),
                (13, 9999.0),
                (14, 9999.0),
                (15, 9999.0),
                (20, 999.0),
                (21, 999.0),
            ];
            for (k, &(col, missing_at)) in SPEC.iter().enumerate() {
                let v = parse_f64(f.get(col).copied(), "data field", line_no)?;
                let negative_radiation = (4..=6).contains(&k) && v < 0.0;
                cols[k].push(if v >= missing_at || negative_radiation { None } else { Some(v) });
            }
            hoy += 1;
        }
        if hoy != HOURS_PER_YEAR {
            return Err(invalid(format!("EPW has {hoy} hourly records; a full year needs {HOURS_PER_YEAR}")));
        }
        let [t, td, rh, p, ghi, dni, dhi, wd, ws] = cols;
        let rad = |v: Vec<Option<f64>>, missing: &mut usize| -> Vec<f64> {
            v.into_iter()
                .map(|x| {
                    x.unwrap_or_else(|| {
                        *missing += 1;
                        0.0
                    })
                })
                .collect()
        };
        Ok(Self {
            location,
            dry_bulb_c: fill_missing(t, "dry bulb temperature", &mut missing)?,
            dew_point_c: fill_missing(td, "dew point", &mut missing)?,
            relative_humidity_pct: fill_missing(rh, "relative humidity", &mut missing)?,
            pressure_pa: fill_missing(p, "pressure", &mut missing)?,
            ghi_wh_m2: rad(ghi, &mut missing),
            dni_wh_m2: rad(dni, &mut missing),
            dhi_wh_m2: rad(dhi, &mut missing),
            wind_direction_deg: fill_missing(wd, "wind direction", &mut missing)?,
            wind_speed_m_s: fill_missing(ws, "wind speed", &mut missing)?,
            missing_values: missing,
        })
    }

    /// Write this weather as EPW text (fields this module does not model are written as missing).
    pub fn to_epw(&self) -> String {
        let loc = &self.location;
        let name = if loc.name.is_empty() { "Locust".to_string() } else { loc.name.replace(',', " ") };
        let mut s = String::with_capacity(HOURS_PER_YEAR * 120);
        s.push_str(&format!(
            "LOCATION,{name},-,-,Locust synthetic,000000,{:.4},{:.4},{},{:.1}\n",
            loc.latitude_deg, loc.longitude_deg, loc.time_zone_h, loc.elevation_m
        ));
        s.push_str("DESIGN CONDITIONS,0\nTYPICAL/EXTREME PERIODS,0\nGROUND TEMPERATURES,0\n");
        s.push_str("HOLIDAYS/DAYLIGHT SAVINGS,No,0,0,0\n");
        s.push_str("COMMENTS 1,Synthetic weather written by Locust\nCOMMENTS 2,\n");
        s.push_str("DATA PERIODS,1,1,Data,Sunday, 1/ 1,12/31\n");
        for hoy in 0..HOURS_PER_YEAR {
            let doy0 = hoy / 24;
            let month = month_of_hour(hoy);
            let day = doy0 + 1 - DAYS_IN_MONTH[..month - 1].iter().sum::<usize>();
            s.push_str(&format!(
                "1999,{month},{day},{},60,?9?9?9?9E0?9?9?9?9?9?9?9?9?9?9?9?9?9?9?9*9*9?9?9?9,{:.1},{:.1},{:.0},{:.0},9999,9999,9999,{:.0},{:.0},{:.0},999999,999999,999999,9999,{:.0},{:.1},0,0,9999,99999,9,999999999,999,0.999,999,99,999,999,99\n",
                hoy % 24 + 1,
                self.dry_bulb_c[hoy],
                self.dew_point_c[hoy],
                self.relative_humidity_pct[hoy],
                self.pressure_pa[hoy],
                self.ghi_wh_m2[hoy],
                self.dni_wh_m2[hoy],
                self.dhi_wh_m2[hoy],
                self.wind_direction_deg[hoy],
                self.wind_speed_m_s[hoy],
            ));
        }
        s
    }
}

/// Settings for a synthetic clear-sky year.
#[derive(Debug, Clone, PartialEq)]
pub struct ClearSkySpec {
    pub location: Location,
    /// Linke turbidity (2 very clean air, 3 typical rural, 4-6 hazy or urban).
    pub linke_turbidity: f64,
    /// Monthly mean dry bulb temperatures, January first.
    pub monthly_mean_c: [f64; 12],
    /// Daily swing from the coolest (around 03:00) to the warmest hour (around 15:00).
    pub daily_range_c: f64,
    pub relative_humidity_pct: f64,
    pub wind_speed_m_s: f64,
}

/// Dew point (°C) from temperature and relative humidity (Magnus formula).
pub fn dew_point_c(temp_c: f64, rh_pct: f64) -> f64 {
    let (a, b) = (17.62, 243.12);
    let g = (rh_pct.clamp(1.0, 100.0) / 100.0).ln() + a * temp_c / (b + temp_c);
    b * g / (a - g)
}

/// Clear-sky irradiance (Ineichen-Perez) for a solar zenith cosine: (GHI, DNI, DHI) in W/m².
pub fn ineichen_clear_sky(cos_zenith: f64, doy: f64, elevation_m: f64, linke: f64) -> (f64, f64, f64) {
    if cos_zenith <= 0.0 {
        return (0.0, 0.0, 0.0);
    }
    let zenith_deg = cos_zenith.acos().to_degrees();
    let am_rel = 1.0 / (cos_zenith + 0.50572 * (96.07995 - zenith_deg).powf(-1.6364));
    let am = am_rel * (-0.0001184 * elevation_m).exp();
    let i0 = 1367.0 * (1.0 + 0.033 * (2.0 * PI * doy / 365.0).cos());
    let fh1 = (-elevation_m / 8000.0).exp();
    let fh2 = (-elevation_m / 1250.0).exp();
    let cg1 = 5.09e-5 * elevation_m + 0.868;
    let cg2 = 3.92e-5 * elevation_m + 0.0387;
    let ghi = cg1 * i0 * cos_zenith * (-cg2 * am * (fh1 + fh2 * (linke - 1.0))).exp().max(0.0);
    let b = 0.664 + 0.163 / fh1;
    let bnci = i0 * (b * (-0.09 * am * (linke - 1.0)).exp()).max(0.0);
    let bnci2 = ghi * ((1.0 - (0.1 - 0.2 * (-linke).exp()) / (0.1 + 0.882 / fh1)) / cos_zenith).max(0.0);
    let dni = bnci.min(bnci2);
    let dhi = (ghi - dni * cos_zenith).max(0.0);
    (ghi, dni, dhi)
}

/// A synthetic year: clear-sky radiation (Ineichen-Perez, sun at mid-hour) and temperatures that
/// follow the monthly means, interpolated between mid-months, with a cosine daily swing peaking
/// at 15:00. Good for quick studies and tests; use a real EPW file for design decisions.
pub fn clear_sky_weather(spec: &ClearSkySpec) -> Result<Weather> {
    if !(spec.linke_turbidity.is_finite() && (1.0..=10.0).contains(&spec.linke_turbidity)) {
        return Err(invalid(format!("linke_turbidity must be in 1..10, got {}", spec.linke_turbidity)));
    }
    if spec.monthly_mean_c.iter().any(|t| !t.is_finite() || !(-80.0..=60.0).contains(t)) {
        return Err(invalid("monthly_mean_c values must be in -80..60 °C"));
    }
    if !(spec.daily_range_c.is_finite() && (0.0..=40.0).contains(&spec.daily_range_c)) {
        return Err(invalid(format!("daily_range_c must be in 0..40, got {}", spec.daily_range_c)));
    }
    if !(spec.relative_humidity_pct.is_finite() && (1.0..=100.0).contains(&spec.relative_humidity_pct)) {
        return Err(invalid(format!("relative_humidity_pct must be in 1..100, got {}", spec.relative_humidity_pct)));
    }
    if !(spec.wind_speed_m_s.is_finite() && (0.0..=60.0).contains(&spec.wind_speed_m_s)) {
        return Err(invalid(format!("wind_speed_m_s must be in 0..60, got {}", spec.wind_speed_m_s)));
    }
    let loc = &spec.location;
    // Middle of each month, in days since 1 January 00:00 (the same clock as `doy - 1 + hour / 24`).
    let mid: Vec<f64> = (0..12)
        .map(|m| DAYS_IN_MONTH[..m].iter().sum::<usize>() as f64 + DAYS_IN_MONTH[m] as f64 / 2.0)
        .collect();
    let mean_at = |d: f64| -> f64 {
        // Circular linear interpolation between mid-month points.
        let (mut lo, mut hi) = (11usize, 0usize);
        for (m, &mid_m) in mid.iter().enumerate() {
            if mid_m <= d {
                lo = m;
                hi = (m + 1) % 12;
            }
        }
        let (d0, mut d1) = (mid[lo], mid[hi]);
        let mut x = d;
        if d1 <= d0 {
            d1 += 365.0;
        }
        if x < d0 {
            x += 365.0;
        }
        let f = (x - d0) / (d1 - d0);
        spec.monthly_mean_c[lo] + (spec.monthly_mean_c[hi] - spec.monthly_mean_c[lo]) * f
    };
    let pressure = 101_325.0 * (-0.0001184 * loc.elevation_m).exp();
    let n = HOURS_PER_YEAR;
    let mut w = Weather {
        location: loc.clone(),
        dry_bulb_c: Vec::with_capacity(n),
        dew_point_c: Vec::with_capacity(n),
        relative_humidity_pct: vec![spec.relative_humidity_pct; n],
        pressure_pa: vec![pressure; n],
        ghi_wh_m2: Vec::with_capacity(n),
        dni_wh_m2: Vec::with_capacity(n),
        dhi_wh_m2: Vec::with_capacity(n),
        wind_direction_deg: vec![0.0; n],
        wind_speed_m_s: vec![spec.wind_speed_m_s; n],
        missing_values: 0,
    };
    for hoy in 0..n {
        let doy = (hoy / 24 + 1) as f64;
        let hour = (hoy % 24) as f64 + 0.5;
        let sun = sun_position(loc, doy, hour, 0.0);
        let (ghi, dni, dhi) = ineichen_clear_sky(sun.altitude_deg.to_radians().sin(), doy, loc.elevation_m, spec.linke_turbidity);
        let t = mean_at(doy - 1.0 + hour / 24.0)
            + spec.daily_range_c / 2.0 * (2.0 * PI * (hour - 15.0) / 24.0).cos();
        w.dry_bulb_c.push(t);
        w.dew_point_c.push(dew_point_c(t, spec.relative_humidity_pct));
        w.ghi_wh_m2.push(ghi);
        w.dni_wh_m2.push(dni);
        w.dhi_wh_m2.push(dhi);
    }
    Ok(w)
}

// ============================================================================
// Analysis period
// ============================================================================

/// A Ladybug-style analysis period: the days from start to end date (wrapping past New Year
/// when the end comes first), and on each of them the hours from `start_hour` to `end_hour`
/// (wrapping past midnight when `end_hour < start_hour`). Hours are 0-23, hour `h` meaning the
/// hour from h:00 to h+1:00.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AnalysisPeriod {
    pub start_month: usize,
    pub start_day: usize,
    pub start_hour: usize,
    pub end_month: usize,
    pub end_day: usize,
    pub end_hour: usize,
}

impl AnalysisPeriod {
    pub const WHOLE_YEAR: Self = Self {
        start_month: 1,
        start_day: 1,
        start_hour: 0,
        end_month: 12,
        end_day: 31,
        end_hour: 23,
    };

    /// 0-based hours of the year in the period, in time order.
    pub fn hours(&self) -> Result<Vec<usize>> {
        let d0 = day_of_year(self.start_month, self.start_day)? - 1;
        let d1 = day_of_year(self.end_month, self.end_day)? - 1;
        for (h, label) in [(self.start_hour, "start_hour"), (self.end_hour, "end_hour")] {
            if h > 23 {
                return Err(invalid(format!("{label} must be 0..23, got {h}")));
            }
        }
        let days: Vec<usize> = if d0 <= d1 { (d0..=d1).collect() } else { (d0..365).chain(0..=d1).collect() };
        let hours: Vec<usize> = if self.start_hour <= self.end_hour {
            (self.start_hour..=self.end_hour).collect()
        } else {
            (self.start_hour..24).chain(0..=self.end_hour).collect()
        };
        let mut out: Vec<usize> = days.iter().flat_map(|d| hours.iter().map(move |h| d * 24 + h)).collect();
        out.sort_unstable();
        Ok(out)
    }
}

// ============================================================================
// Sky patches & cumulative sky
// ============================================================================

const TREGENZA_ROW_COUNTS: [usize; 7] = [30, 30, 24, 24, 18, 12, 6];

/// One patch of a Tregenza (density 1, 145 patches) or Reinhart (density 2, 577 patches) sky.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkyPatch {
    /// Unit vector toward the patch centre.
    pub direction: DVec3,
    pub altitude_deg: f64,
    pub azimuth_deg: f64,
    pub solid_angle_sr: f64,
}

/// Sky dome subdivision: `density` 1 gives the 145 Tregenza patches, 2 the 577 Reinhart patches
/// (each Tregenza row split into 2 x 2). Rows of patches run up from the horizon; within a row
/// the first patch is centred on north and the rest follow clockwise; the last patch is the
/// zenith cap.
#[derive(Debug, Clone)]
pub struct SkyDome {
    pub patches: Vec<SkyPatch>,
    row_height_deg: f64,
    row_starts: Vec<usize>,
    row_counts: Vec<usize>,
}

impl SkyDome {
    pub fn new(density: usize, north_deg: f64) -> Result<Self> {
        if !(1..=2).contains(&density) {
            return Err(invalid(format!("sky_density must be 1 (Tregenza, 145 patches) or 2 (Reinhart, 577 patches), got {density}")));
        }
        let m = density;
        let row_h = 90.0 / (7.0 * m as f64 + 0.5);
        let mut patches = Vec::new();
        let mut row_starts = Vec::new();
        let mut row_counts = Vec::new();
        for (band, &count) in TREGENZA_ROW_COUNTS.iter().enumerate() {
            for sub in 0..m {
                let row = band * m + sub;
                let n = count * m;
                let (lo, hi) = (row as f64 * row_h, (row + 1) as f64 * row_h);
                let width = 360.0 / n as f64;
                let solid = width.to_radians() * (hi.to_radians().sin() - lo.to_radians().sin());
                row_starts.push(patches.len());
                row_counts.push(n);
                for j in 0..n {
                    let (alt, az) = ((lo + hi) / 2.0, j as f64 * width);
                    patches.push(SkyPatch {
                        direction: sky_direction(alt, az, north_deg),
                        altitude_deg: alt,
                        azimuth_deg: az,
                        solid_angle_sr: solid,
                    });
                }
            }
        }
        let cap_lo = 7.0 * m as f64 * row_h;
        patches.push(SkyPatch {
            direction: sky_direction(90.0, 0.0, north_deg),
            altitude_deg: 90.0,
            azimuth_deg: 0.0,
            solid_angle_sr: 2.0 * PI * (1.0 - cap_lo.to_radians().sin()),
        });
        Ok(Self {
            patches,
            row_height_deg: row_h,
            row_starts,
            row_counts,
        })
    }

    /// Index of the patch containing a sky direction above the horizon.
    pub fn patch_of(&self, altitude_deg: f64, azimuth_deg: f64) -> usize {
        let row = (altitude_deg.max(0.0) / self.row_height_deg).floor() as usize;
        if row >= self.row_starts.len() {
            return self.patches.len() - 1;
        }
        let n = self.row_counts[row];
        let width = 360.0 / n as f64;
        let j = ((azimuth_deg + width / 2.0).rem_euclid(360.0) / width).floor() as usize % n;
        self.row_starts[row] + j
    }
}

/// Radiation from the sky over a period, binned onto sky patches.
#[derive(Debug, Clone)]
pub struct CumulativeSky {
    pub dome: SkyDome,
    /// Per patch: sum over the period of DNI x (unit vector to the sun) for the hours the sun was
    /// in that patch, Wh/m². A surface with unit normal `n` that sees the patch receives
    /// `max(0, n · direct)` from it, exact for every sun position in the patch it faces.
    pub direct: Vec<DVec3>,
    /// Per patch: diffuse irradiation received normal to the patch direction, Wh/m², isotropic
    /// sky scaled so an unshaded horizontal surface receives exactly the period's DHI.
    pub diffuse: Vec<f64>,
    /// Period total of global horizontal irradiation, Wh/m² (for ground reflection).
    pub ghi_total: f64,
    pub dhi_total: f64,
    pub hours: usize,
}

impl CumulativeSky {
    pub fn new(weather: &Weather, period: &AnalysisPeriod, density: usize, north_deg: f64) -> Result<Self> {
        let dome = SkyDome::new(density, north_deg)?;
        let hours = period.hours()?;
        let mut direct = vec![DVec3::ZERO; dome.patches.len()];
        let (mut ghi_total, mut dhi_total) = (0.0, 0.0);
        for &h in &hours {
            ghi_total += weather.ghi_wh_m2[h];
            dhi_total += weather.dhi_wh_m2[h];
            let dni = weather.dni_wh_m2[h];
            if dni <= 0.0 {
                continue;
            }
            let sun = sun_at_hour(&weather.location, h, north_deg);
            if sun.is_up() {
                direct[dome.patch_of(sun.altitude_deg, sun.azimuth_deg)] += sun.to_sun * dni;
            }
        }
        let horizontal: f64 = dome
            .patches
            .iter()
            .map(|p| p.solid_angle_sr * p.altitude_deg.to_radians().sin())
            .sum();
        let diffuse = dome
            .patches
            .iter()
            .map(|p| dhi_total * p.solid_angle_sr / horizontal)
            .collect();
        Ok(Self {
            dome,
            direct,
            diffuse,
            ghi_total,
            dhi_total,
            hours: hours.len(),
        })
    }
}

// ============================================================================
// Ray casting (BVH over triangles)
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct Aabb {
    min: DVec3,
    max: DVec3,
}

impl Aabb {
    fn empty() -> Self {
        Self { min: DVec3::splat(f64::INFINITY), max: DVec3::splat(f64::NEG_INFINITY) }
    }
    fn grow(&mut self, p: DVec3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }
    fn hit(&self, origin: DVec3, inv_dir: DVec3, t_max: f64) -> bool {
        let (mut t_near, mut t_far) = (0.0f64, t_max);
        for axis in 0..3 {
            let (o, inv) = (origin[axis], inv_dir[axis]);
            if inv.is_infinite() {
                // Ray parallel to this slab: inside it or never.
                if o < self.min[axis] || o > self.max[axis] {
                    return false;
                }
                continue;
            }
            let (a, b) = ((self.min[axis] - o) * inv, (self.max[axis] - o) * inv);
            t_near = t_near.max(a.min(b));
            t_far = t_far.min(a.max(b));
            if t_near > t_far {
                return false;
            }
        }
        true
    }
}

#[derive(Debug, Clone, Copy)]
struct BvhNode {
    bounds: Aabb,
    /// Leaf: first triangle and count; inner: `left` child index and count 0 (right = left + 1).
    first: usize,
    count: usize,
}

/// Bounding volume hierarchy over triangles for shadow-ray (any hit) queries.
#[derive(Debug, Clone)]
pub struct Occluder {
    tris: Vec<[DVec3; 3]>,
    nodes: Vec<BvhNode>,
    /// Hits closer than this along a ray are ignored (avoids a surface shading itself).
    t_min: f64,
}

impl Occluder {
    /// Build from triangle meshes (all scaled by `scale`).
    pub fn new(meshes: &[&Mesh], scale: f64) -> Self {
        let mut tris = Vec::new();
        for m in meshes {
            let v = m.vertices();
            for &[a, b, c] in m.faces() {
                let t = [v[a as usize] * scale, v[b as usize] * scale, v[c as usize] * scale];
                if (t[1] - t[0]).cross(t[2] - t[0]).length_squared() > 0.0 {
                    tris.push(t);
                }
            }
        }
        let mut bounds = Aabb::empty();
        for t in &tris {
            for &p in t {
                bounds.grow(p);
            }
        }
        let diag = if tris.is_empty() { 1.0 } else { (bounds.max - bounds.min).length().max(1e-9) };
        let mut occ = Self { tris, nodes: Vec::new(), t_min: diag * 1e-9 };
        if !occ.tris.is_empty() {
            let n = occ.tris.len();
            occ.nodes.push(BvhNode { bounds, first: 0, count: n });
            occ.split(0);
        }
        occ
    }

    pub fn is_empty(&self) -> bool {
        self.tris.is_empty()
    }

    fn split(&mut self, node: usize) {
        let BvhNode { bounds, first, count } = self.nodes[node];
        if count <= 4 {
            return;
        }
        let mut cb = Aabb::empty();
        for t in &self.tris[first..first + count] {
            cb.grow((t[0] + t[1] + t[2]) / 3.0);
        }
        let ext = cb.max - cb.min;
        let axis = if ext.x >= ext.y && ext.x >= ext.z { 0 } else if ext.y >= ext.z { 1 } else { 2 };
        if ext[axis] <= 0.0 {
            return;
        }
        let slice = &mut self.tris[first..first + count];
        let mid = count / 2;
        slice.select_nth_unstable_by(mid, |a, b| {
            let ca = a[0][axis] + a[1][axis] + a[2][axis];
            let cb = b[0][axis] + b[1][axis] + b[2][axis];
            ca.total_cmp(&cb)
        });
        let left = self.nodes.len();
        for (start, n) in [(first, mid), (first + mid, count - mid)] {
            let mut b = Aabb::empty();
            for t in &self.tris[start..start + n] {
                for &p in t {
                    b.grow(p);
                }
            }
            self.nodes.push(BvhNode { bounds: b, first: start, count: n });
        }
        self.nodes[node] = BvhNode { bounds, first: left, count: 0 };
        self.split(left);
        self.split(left + 1);
    }

    /// True if a ray from `origin` along unit `dir` hits any triangle.
    pub fn occluded(&self, origin: DVec3, dir: DVec3) -> bool {
        if self.nodes.is_empty() {
            return false;
        }
        let inv = DVec3::ONE / dir;
        let mut stack = [0usize; 128];
        let mut sp = 1usize;
        while sp > 0 {
            sp -= 1;
            let node = self.nodes[stack[sp]];
            if !node.bounds.hit(origin, inv, f64::INFINITY) {
                continue;
            }
            if node.count == 0 {
                if sp + 2 > stack.len() {
                    // Pathologically deep tree: fall back to testing the subtree's leaves directly.
                    if self.subtree_hit(node.first, origin, dir) || self.subtree_hit(node.first + 1, origin, dir) {
                        return true;
                    }
                    continue;
                }
                stack[sp] = node.first;
                stack[sp + 1] = node.first + 1;
                sp += 2;
            } else {
                for t in &self.tris[node.first..node.first + node.count] {
                    if self.ray_hits(t, origin, dir) {
                        return true;
                    }
                }
            }
        }
        false
    }

    fn subtree_hit(&self, node: usize, origin: DVec3, dir: DVec3) -> bool {
        let n = self.nodes[node];
        if n.count == 0 {
            self.subtree_hit(n.first, origin, dir) || self.subtree_hit(n.first + 1, origin, dir)
        } else {
            self.tris[n.first..n.first + n.count].iter().any(|t| self.ray_hits(t, origin, dir))
        }
    }

    /// Möller-Trumbore ray / triangle test (either side).
    fn ray_hits(&self, t: &[DVec3; 3], origin: DVec3, dir: DVec3) -> bool {
        let e1 = t[1] - t[0];
        let e2 = t[2] - t[0];
        let p = dir.cross(e2);
        let det = e1.dot(p);
        if det.abs() < 1e-14 * e1.length() * e2.length() {
            return false;
        }
        let inv = 1.0 / det;
        let s = origin - t[0];
        let u = s.dot(p) * inv;
        if !(0.0..=1.0).contains(&u) {
            return false;
        }
        let q = s.cross(e1);
        let v = dir.dot(q) * inv;
        if v < 0.0 || u + v > 1.0 {
            return false;
        }
        e2.dot(q) * inv > self.t_min
    }
}

/// Extra analysis threads running now, across every caller in the process.
static EXTRA_THREADS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// Gives back claimed extra threads when dropped, also on panic.
struct ThreadClaim(usize);
impl Drop for ThreadClaim {
    fn drop(&mut self) {
        EXTRA_THREADS.fetch_sub(self.0, std::sync::atomic::Ordering::AcqRel);
    }
}

/// Run `f(i)` for `i` in `0..n`, results in index order. The calling thread works too, helped by
/// extra threads from one process-wide budget of (cores - 1): when several analyses run at once,
/// such as `solar_radiation` objectives evaluated by the optimizer's worker threads, later ones
/// get fewer helpers or run on their own thread, so the machine is never oversubscribed.
pub(crate) fn par_map<T: Send>(n: usize, f: impl Fn(usize) -> T + Sync) -> Vec<T> {
    use std::sync::atomic::Ordering;
    let cores = std::thread::available_parallelism().map_or(1, |t| t.get());
    let wanted = cores.min(n.max(1)).saturating_sub(1);
    if wanted == 0 || n < 64 {
        return (0..n).map(f).collect();
    }
    let budget = cores - 1;
    // Claim up to `wanted` helpers from what is left of the budget (a compare-exchange loop).
    let mut busy = EXTRA_THREADS.load(Ordering::Acquire);
    let got = loop {
        let take = wanted.min(budget.saturating_sub(busy));
        if take == 0 {
            break 0;
        }
        match EXTRA_THREADS.compare_exchange_weak(busy, busy + take, Ordering::AcqRel, Ordering::Acquire) {
            Ok(_) => break take,
            Err(now) => busy = now,
        }
    };
    if got == 0 {
        return (0..n).map(f).collect();
    }
    let _claim = ThreadClaim(got);
    let threads = got + 1;
    let chunk = n.div_ceil(threads);
    let f = &f;
    std::thread::scope(|scope| {
        let handles: Vec<_> = (1..threads)
            .map(|k| scope.spawn(move || (k * chunk..((k + 1) * chunk).min(n)).map(f).collect::<Vec<T>>()))
            .collect();
        let mut out: Vec<T> = (0..chunk.min(n)).map(f).collect();
        for h in handles {
            out.extend(h.join().expect("analysis thread panicked"));
        }
        out
    })
}

// ============================================================================
// Surface analysis (radiation, sun hours)
// ============================================================================

/// One triangle face of an analysed mesh, in metres.
#[derive(Debug, Clone, Copy)]
pub struct TestFace {
    pub center: DVec3,
    pub normal: DVec3,
    pub area_m2: f64,
}

/// Faces of meshes as test points (centroid moved `offset_m` along the normal), in metres.
/// Degenerate faces get a zero normal and area.
pub fn test_faces(meshes: &[&Mesh], scale: f64, offset_m: f64) -> Vec<TestFace> {
    let mut out = Vec::new();
    for m in meshes {
        let v = m.vertices();
        for &[a, b, c] in m.faces() {
            let (pa, pb, pc) = (v[a as usize] * scale, v[b as usize] * scale, v[c as usize] * scale);
            let cr = (pb - pa).cross(pc - pa);
            let len = cr.length();
            let normal = if len > 0.0 { cr / len } else { DVec3::ZERO };
            out.push(TestFace {
                center: (pa + pb + pc) / 3.0 + normal * offset_m,
                normal,
                area_m2: 0.5 * len,
            });
        }
    }
    out
}

/// Largest number of shadow rays one analysis may cast.
pub const MAX_RAYS: usize = 400_000_000;

/// Incident irradiation (Wh/m²) on each face over the cumulative sky: direct and diffuse from
/// every sky patch the face turns toward and can see past `occluder`, plus ground-reflected
/// radiation `ground_reflectance x GHI x (1 - n_z) / 2` (not shaded).
pub fn incident_radiation(faces: &[TestFace], sky: &CumulativeSky, occluder: &Occluder, ground_reflectance: f64) -> Result<Vec<f64>> {
    if !(ground_reflectance.is_finite() && (0.0..=1.0).contains(&ground_reflectance)) {
        return Err(invalid(format!("ground_reflectance must be in 0..1, got {ground_reflectance}")));
    }
    let rays = faces.len().saturating_mul(sky.dome.patches.len());
    if rays > MAX_RAYS {
        return Err(invalid(format!("{} faces x {} sky patches is over the limit of {MAX_RAYS} rays; use a coarser mesh or sky_density 1", faces.len(), sky.dome.patches.len())));
    }
    let shadow_dirs: Vec<Option<DVec3>> = sky
        .direct
        .iter()
        .zip(&sky.dome.patches)
        .map(|(d, p)| {
            let has_diffuse = sky.dhi_total > 0.0;
            if d.length_squared() > 0.0 {
                Some(d.normalize())
            } else if has_diffuse {
                Some(p.direction)
            } else {
                None
            }
        })
        .collect();
    Ok(par_map(faces.len(), |i| {
        let f = faces[i];
        if f.area_m2 <= 0.0 {
            return 0.0;
        }
        let mut total = ground_reflectance * sky.ghi_total * (1.0 - f.normal.z) / 2.0;
        for (k, patch) in sky.dome.patches.iter().enumerate() {
            let Some(dir) = shadow_dirs[k] else { continue };
            let direct = f.normal.dot(sky.direct[k]).max(0.0);
            let diffuse = sky.diffuse[k] * f.normal.dot(patch.direction).max(0.0);
            if direct + diffuse <= 0.0 {
                continue;
            }
            // Diffuse and direct of one patch share the shadow test toward the patch's sun
            // direction (or its centre when the sun never stood in it).
            if !occluder.occluded(f.center, dir) {
                total += direct + diffuse;
            }
        }
        total
    }))
}

/// Sun directions (to the sun) for every sub-step of the period when the sun is up.
pub fn sun_vectors(loc: &Location, period: &AnalysisPeriod, timestep: usize, north_deg: f64) -> Result<Vec<DVec3>> {
    if !(1..=60).contains(&timestep) {
        return Err(invalid(format!("timestep must be 1..60 steps per hour, got {timestep}")));
    }
    let mut out = Vec::new();
    for h in period.hours()? {
        for k in 0..timestep {
            let hour = (h % 24) as f64 + (k as f64 + 0.5) / timestep as f64;
            let sun = sun_position(loc, (h / 24 + 1) as f64, hour, north_deg);
            if sun.is_up() {
                out.push(sun.to_sun);
            }
        }
    }
    Ok(out)
}

/// Hours of direct sun on each face: sun sub-steps (each 1/timestep hours long) when the face
/// turns toward the sun and nothing in `occluder` blocks it.
pub fn direct_sun_hours(faces: &[TestFace], suns: &[DVec3], timestep: usize, occluder: &Occluder) -> Result<Vec<f64>> {
    let rays = faces.len().saturating_mul(suns.len());
    if rays > MAX_RAYS {
        return Err(invalid(format!("{} faces x {} sun positions is over the limit of {MAX_RAYS} rays; use a coarser mesh, a shorter period or a smaller timestep", faces.len(), suns.len())));
    }
    Ok(par_map(faces.len(), |i| {
        let f = faces[i];
        if f.area_m2 <= 0.0 {
            return 0.0;
        }
        let lit = suns
            .iter()
            .filter(|&&s| f.normal.dot(s) > 0.0 && !occluder.occluded(f.center, s))
            .count();
        lit as f64 / timestep as f64
    }))
}

/// Legend colour ramp: dark blue at 0, light blue, green, yellow, red at 1 (clamped).
pub fn legend_color(t: f64) -> [u8; 3] {
    let stops: [(f64, [f64; 3]); 5] = [
        (0.0, [45.0, 60.0, 150.0]),
        (0.25, [40.0, 150.0, 220.0]),
        (0.5, [70.0, 190.0, 90.0]),
        (0.75, [250.0, 210.0, 40.0]),
        (1.0, [220.0, 40.0, 40.0]),
    ];
    let u = if t.is_finite() { t.clamp(0.0, 1.0) } else { 0.0 };
    for w in stops.windows(2) {
        let ((t0, c0), (t1, c1)) = (w[0], w[1]);
        if u <= t1 {
            let f = (u - t0) / (t1 - t0);
            return [0, 1, 2].map(|i| (c0[i] + (c1[i] - c0[i]) * f).round() as u8);
        }
    }
    [220, 40, 40]
}

/// Colour each face of `meshes` by its value in `values` (all faces of all meshes in order)
/// between `lo` and `hi`.
pub fn color_meshes(meshes: &[&Mesh], values: &[f64], lo: f64, hi: f64) -> Result<Vec<Mesh>> {
    let total: usize = meshes.iter().map(|m| m.faces().len()).sum();
    if total != values.len() {
        return Err(invalid("color_meshes needs one value per face"));
    }
    let span = hi - lo;
    let mut k = 0;
    meshes
        .iter()
        .map(|m| {
            let colors = (0..m.faces().len())
                .map(|_| {
                    let v = values[k];
                    k += 1;
                    legend_color(if span > 0.0 { (v - lo) / span } else { 0.5 })
                })
                .collect();
            (*m).clone().with_face_colors(colors)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn elevation_outside_the_earths_range_is_refused() {
        assert!(Location::new(13.7, 100.5, 7.0, -430.0).is_ok(), "the Dead Sea shore");
        assert!(Location::new(13.7, 100.5, 7.0, 8849.0).is_ok(), "Everest");
        // Before, -1e300 m passed and the clear-sky irradiance came out as infinity.
        let msg = Location::new(13.7, 100.5, 7.0, -1e300).unwrap_err().to_string();
        assert!(msg.contains("elevation_m must be in -1000..10000"), "{msg}");
        assert!(Location::new(13.7, 100.5, 7.0, 1e6).is_err());
    }

    #[test]
    fn par_map_keeps_order_and_shares_the_thread_budget() {
        let serial: Vec<usize> = (0..5000).map(|i| i * 3).collect();
        assert_eq!(par_map(5000, |i| i * 3), serial);
        // Many callers at once (like optimizer workers) all finish with the right results.
        std::thread::scope(|scope| {
            let hs: Vec<_> = (0..8).map(|_| scope.spawn(|| par_map(5000, |i| i * 3))).collect();
            for h in hs {
                assert_eq!(h.join().unwrap(), serial);
            }
        });
        assert_eq!(par_map(10, |i| i), (0..10).collect::<Vec<_>>());
        assert!(par_map(0, |i| i).is_empty());
    }

    fn loc(lat: f64, lon: f64, tz: f64) -> Location {
        Location::new(lat, lon, tz, 0.0).unwrap()
    }

    #[test]
    fn day_of_year_and_months() {
        assert_eq!(day_of_year(1, 1).unwrap(), 1);
        assert_eq!(day_of_year(3, 1).unwrap(), 60);
        assert_eq!(day_of_year(12, 31).unwrap(), 365);
        assert!(day_of_year(2, 29).is_err());
        assert_eq!(month_of_hour(0), 1);
        assert_eq!(month_of_hour(59 * 24), 3);
        assert_eq!(month_of_hour(8759), 12);
    }

    #[test]
    fn sun_at_solar_noon_and_sunrise() {
        // Greenwich, summer solstice, solar noon is near 12:02 UTC: altitude 90 - 51.48 + 23.44.
        let l = loc(51.48, 0.0, 0.0);
        let doy = day_of_year(6, 21).unwrap() as f64;
        let best = (0..240)
            .map(|k| sun_position(&l, doy, 11.0 + k as f64 / 120.0, 0.0))
            .max_by(|a, b| a.altitude_deg.total_cmp(&b.altitude_deg))
            .unwrap();
        assert!((best.altitude_deg - (90.0 - 51.48 + 23.44)).abs() < 0.1, "{}", best.altitude_deg);
        assert!((best.azimuth_deg - 180.0).abs() < 1.0);
        assert!(best.to_sun.y < 0.0, "noon sun is in the south");

        // Equator at the March equinox: sun rises in the east, passes near the zenith.
        let e = loc(0.0, 0.0, 0.0);
        let doy = day_of_year(3, 20).unwrap() as f64;
        let morning = sun_position(&e, doy, 6.5, 0.0);
        assert!((morning.azimuth_deg - 90.0).abs() < 2.0, "{}", morning.azimuth_deg);
        assert!(morning.to_sun.x > 0.9);
        let noon = sun_position(&e, doy, 12.12, 0.0);
        assert!(noon.altitude_deg > 89.0, "{}", noon.altitude_deg);
        // Southern hemisphere noon sun is in the north.
        let s = sun_position(&loc(-33.9, 151.2, 10.0), 172.0, 12.0, 0.0);
        assert!(s.azimuth_deg < 20.0 || s.azimuth_deg > 340.0);
        // Turning north by 90° counter-clockwise moves north to -X.
        let turned = sun_position(&l, 172.0, 12.0, 90.0);
        assert!(turned.to_sun.x > 0.4 && turned.to_sun.y.abs() < 0.1, "{:?}", turned.to_sun);
    }

    #[test]
    fn clear_sky_values_are_plausible() {
        let (ghi, dni, dhi) = ineichen_clear_sky(1.0, 80.0, 0.0, 3.0);
        assert!((950.0..1150.0).contains(&ghi), "{ghi}");
        assert!((800.0..1050.0).contains(&dni), "{dni}");
        assert!((50.0..200.0).contains(&dhi), "{dhi}");
        assert!((ghi - dni - dhi).abs() < 1e-6);
        assert_eq!(ineichen_clear_sky(-0.1, 80.0, 0.0, 3.0), (0.0, 0.0, 0.0));
        let hazy = ineichen_clear_sky(1.0, 80.0, 0.0, 6.0);
        assert!(hazy.1 < dni);
    }

    fn bangkok_spec() -> ClearSkySpec {
        ClearSkySpec {
            location: Location { name: "Bangkok".into(), ..loc(13.75, 100.5, 7.0) },
            linke_turbidity: 3.5,
            monthly_mean_c: [27.0, 28.5, 29.9, 30.9, 30.4, 29.8, 29.4, 29.1, 28.6, 28.3, 27.9, 26.6],
            daily_range_c: 8.0,
            relative_humidity_pct: 70.0,
            wind_speed_m_s: 2.5,
        }
    }

    #[test]
    fn epw_round_trip() {
        let w = clear_sky_weather(&bangkok_spec()).unwrap();
        assert_eq!(w.dry_bulb_c.len(), HOURS_PER_YEAR);
        let mean: f64 = w.dry_bulb_c.iter().sum::<f64>() / 8760.0;
        assert!((mean - 28.9).abs() < 0.3, "{mean}");
        // No sun at night, plenty at noon.
        assert_eq!(w.ghi_wh_m2[0], 0.0);
        assert!(w.ghi_wh_m2[12] > 600.0);
        let text = w.to_epw();
        let back = Weather::from_epw(&text).unwrap();
        assert_eq!(back.location.name, "Bangkok");
        assert!((back.location.latitude_deg - 13.75).abs() < 1e-9);
        assert_eq!(back.missing_values, 0);
        for h in [0, 12, 4000, 8759] {
            assert!((back.dry_bulb_c[h] - w.dry_bulb_c[h]).abs() <= 0.05);
            assert!((back.dni_wh_m2[h] - w.dni_wh_m2[h]).abs() <= 0.5);
        }
    }

    #[test]
    fn epw_keeps_fractional_time_zones() {
        // Kathmandu is UTC+5:45; one decimal would write 5.8 and shift every sun position by 3 minutes.
        let spec = ClearSkySpec { location: Location { name: "Kathmandu".into(), ..loc(27.7, 85.3, 5.75) }, ..bangkok_spec() };
        let back = Weather::from_epw(&clear_sky_weather(&spec).unwrap().to_epw()).unwrap();
        assert_eq!(back.location.time_zone_h, 5.75);
        let back = Weather::from_epw(&clear_sky_weather(&bangkok_spec()).unwrap().to_epw()).unwrap();
        assert_eq!(back.location.time_zone_h, 7.0);
    }

    #[test]
    fn synthetic_temperatures_use_the_sun_clock() {
        // Mid-January 0 °C rising to mid-February 29.5 °C: 1 °C per day along the same clock as the
        // sun, days since 1 January 00:00, so hour h of the year (centred at h + 0.5) is known exactly.
        let mut monthly_mean_c = [0.0; 12];
        monthly_mean_c[1] = 29.5;
        let spec = ClearSkySpec { monthly_mean_c, daily_range_c: 0.0, ..bangkok_spec() };
        let w = clear_sky_weather(&spec).unwrap();
        for hoy in [16 * 24, 20 * 24 + 7, 30 * 24 + 23, 44 * 24] {
            let expected = (hoy as f64 + 0.5) / 24.0 - 15.5;
            assert!((w.dry_bulb_c[hoy] - expected).abs() < 1e-9, "hour {hoy}: {} vs {expected}", w.dry_bulb_c[hoy]);
        }
    }

    #[test]
    fn epw_errors_and_missing_values() {
        assert!(Weather::from_epw("").is_err());
        assert!(Weather::from_epw("hello,world").is_err());
        let w = clear_sky_weather(&bangkok_spec()).unwrap();
        let text = w.to_epw();
        // Drop the last record.
        let short: String = text.lines().take(8 + 8759).map(|l| format!("{l}\n")).collect();
        let err = Weather::from_epw(&short).unwrap_err().to_string();
        assert!(err.contains("8759"), "{err}");
        // Mark one temperature and one DNI value missing.
        let mut lines: Vec<String> = text.lines().map(String::from).collect();
        let mut f: Vec<String> = lines[8 + 12].split(',').map(String::from).collect();
        f[6] = "99.9".into();
        f[14] = "9999".into();
        lines[8 + 12] = f.join(",");
        let back = Weather::from_epw(&lines.join("\n")).unwrap();
        assert_eq!(back.missing_values, 2);
        assert_eq!(back.dry_bulb_c[12], back.dry_bulb_c[11]);
        assert_eq!(back.dni_wh_m2[12], 0.0);
    }

    #[test]
    fn analysis_period_hours() {
        assert_eq!(AnalysisPeriod::WHOLE_YEAR.hours().unwrap().len(), 8760);
        let winter = AnalysisPeriod { start_month: 12, start_day: 1, start_hour: 9, end_month: 2, end_day: 28, end_hour: 16 };
        let h = winter.hours().unwrap();
        assert_eq!(h.len(), (31 + 31 + 28) * 8);
        assert!(h.windows(2).all(|w| w[0] < w[1]));
        let night = AnalysisPeriod { start_hour: 22, end_hour: 1, ..AnalysisPeriod::WHOLE_YEAR };
        assert_eq!(night.hours().unwrap().len(), 365 * 4);
        assert!(AnalysisPeriod { end_hour: 24, ..AnalysisPeriod::WHOLE_YEAR }.hours().is_err());
    }

    #[test]
    fn sky_domes_cover_the_hemisphere() {
        for (density, count) in [(1, 145), (2, 577)] {
            let dome = SkyDome::new(density, 0.0).unwrap();
            assert_eq!(dome.patches.len(), count);
            let solid: f64 = dome.patches.iter().map(|p| p.solid_angle_sr).sum();
            assert!((solid - 2.0 * PI).abs() < 1e-9, "{solid}");
            // Every patch centre maps back to its own patch.
            for (i, p) in dome.patches.iter().enumerate() {
                assert_eq!(dome.patch_of(p.altitude_deg, p.azimuth_deg), i);
            }
        }
        assert!(SkyDome::new(3, 0.0).is_err());
    }

    fn plane(z: f64, size: f64, n: usize) -> Mesh {
        Mesh::plane(DVec3::new(0.0, 0.0, z), size, size, n, n).unwrap()
    }

    #[test]
    fn unshaded_horizontal_surface_gets_ghi() {
        let w = clear_sky_weather(&bangkok_spec()).unwrap();
        let sky = CumulativeSky::new(&w, &AnalysisPeriod::WHOLE_YEAR, 1, 0.0).unwrap();
        let m = plane(0.0, 10.0, 2);
        let faces = test_faces(&[&m], 1.0, 0.01);
        assert!(faces.iter().all(|f| f.normal.z > 0.99));
        let occ = Occluder::new(&[&m], 1.0);
        let r = incident_radiation(&faces, &sky, &occ, 0.2).unwrap();
        // Hours with DNI but the mid-hour sun still below the horizon are dropped; they hold little.
        let ghi: f64 = w.ghi_wh_m2.iter().sum();
        for v in &r {
            assert!((v - ghi).abs() / ghi < 0.01, "{v} vs {ghi}");
        }
    }

    #[test]
    fn walls_and_shading() {
        let w = clear_sky_weather(&bangkok_spec()).unwrap();
        let sky = CumulativeSky::new(&w, &AnalysisPeriod::WHOLE_YEAR, 2, 0.0).unwrap();
        let empty = Occluder::new(&[], 1.0);
        let wall = |n: DVec3| TestFace { center: DVec3::ZERO, normal: n, area_m2: 1.0 };
        let r = incident_radiation(&[wall(DVec3::Z), wall(DVec3::NEG_Y), wall(DVec3::Y), wall(DVec3::X)], &sky, &empty, 0.0).unwrap();
        // At 13.75° N a roof gets the most; the south wall more than the north wall.
        assert!(r[0] > r[1] && r[1] > r[2], "{r:?}");
        assert!(r[3] > r[2]);

        // A canopy above a plane cuts most of the radiation of the faces under it.
        let ground = plane(0.0, 10.0, 10);
        let canopy = plane(3.0, 6.0, 1);
        let faces = test_faces(&[&ground], 1.0, 0.01);
        let free = incident_radiation(&faces, &sky, &Occluder::new(&[&ground], 1.0), 0.2).unwrap();
        let shaded = incident_radiation(&faces, &sky, &Occluder::new(&[&ground, &canopy], 1.0), 0.2).unwrap();
        let centre = faces
            .iter()
            .enumerate()
            .min_by(|a, b| a.1.center.length().total_cmp(&b.1.center.length()))
            .unwrap()
            .0;
        assert!(shaded[centre] < 0.5 * free[centre], "{} vs {}", shaded[centre], free[centre]);
        assert!(shaded.iter().zip(&free).all(|(s, f)| s <= f));
    }

    #[test]
    fn sun_hours_under_a_canopy() {
        let l = loc(13.75, 100.5, 7.0);
        let period = AnalysisPeriod { start_month: 6, start_day: 21, end_month: 6, end_day: 21, ..AnalysisPeriod::WHOLE_YEAR };
        let suns = sun_vectors(&l, &period, 4, 0.0).unwrap();
        // About 12.7 hours of daylight on the June solstice at 13.75° N.
        let day = suns.len() as f64 / 4.0;
        assert!((12.0..13.5).contains(&day), "{day}");
        let ground = plane(0.0, 10.0, 4);
        let faces = test_faces(&[&ground], 1.0, 0.01);
        let open = direct_sun_hours(&faces, &suns, 4, &Occluder::new(&[&ground], 1.0)).unwrap();
        assert!(open.iter().all(|&h| (h - day).abs() < 1e-9));
        let canopy = plane(2.0, 30.0, 1);
        let covered = direct_sun_hours(&faces, &suns, 4, &Occluder::new(&[&ground, &canopy], 1.0)).unwrap();
        assert!(covered.iter().all(|&h| h < day));
        assert!(sun_vectors(&l, &period, 0, 0.0).is_err());
    }

    #[test]
    fn occluder_hits_and_misses() {
        let canopy = plane(1.0, 2.0, 1);
        let occ = Occluder::new(&[&canopy], 1.0);
        assert!(occ.occluded(DVec3::ZERO, DVec3::Z));
        assert!(!occ.occluded(DVec3::ZERO, DVec3::NEG_Z));
        assert!(!occ.occluded(DVec3::new(3.0, 0.0, 0.0), DVec3::Z));
        // Many triangles: a fine sphere blocks rays from inside in every direction.
        let sphere = Mesh::sphere(DVec3::ZERO, 5.0, 32, 16).unwrap();
        let occ = Occluder::new(&[&sphere], 1.0);
        for d in [DVec3::X, DVec3::Y, DVec3::Z, DVec3::new(1.0, -2.0, 0.5).normalize()] {
            assert!(occ.occluded(DVec3::ZERO, d));
            assert!(!occ.occluded(DVec3::new(20.0, 0.0, 0.0), d.with_x(d.x.abs())));
        }
    }

    #[test]
    fn legend_colors() {
        assert_eq!(legend_color(0.0), [45, 60, 150]);
        assert_eq!(legend_color(1.0), [220, 40, 40]);
        assert_eq!(legend_color(2.0), [220, 40, 40]);
        assert_eq!(legend_color(f64::NAN), [45, 60, 150]);
        let m = plane(0.0, 1.0, 1);
        let colored = color_meshes(&[&m], &[0.0, 10.0], 0.0, 10.0).unwrap();
        assert_eq!(colored[0].face_colors().unwrap(), &[[45, 60, 150], [220, 40, 40]]);
    }
}
