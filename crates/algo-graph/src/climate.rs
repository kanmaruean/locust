//! Climate and energy operators (Ladybug / Honeybee-style): weather, sun position and sun path,
//! solar radiation and direct sun hours on meshes, and an hourly zone energy balance.
//!
//! Weather travels between nodes as the text of an EPW file on a `text` wire, so a real weather
//! file (`weather_data`) and a synthetic clear-sky year (`weather_clear_sky`) feed every analysis
//! node the same way.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use algo_core::climate::{DAYS_IN_MONTH, HOURS_PER_YEAR};
use algo_core::{
    AnalysisPeriod, ClearSkySpec, CoreError, CumulativeSky, DataTree, Location, Mesh, Occluder, Polyline, Value,
    ValueType, Weather, ZoneSpec, clear_sky_weather, color_meshes, direct_sun_hours, incident_radiation,
    simulate_zone, sun_position, sun_vectors, test_faces,
};
use glam::DVec3;
use serde_json::json;

use crate::nodes::{numbers, require_finite, require_input, single_item};
use crate::registry::{NodeMeta, NodeOp, OutputPortSpec, ParamAccess, PortSpec, out_port, port};

type Outputs = BTreeMap<String, DataTree<Value>>;

/// The inputs of one matched branch, read by port index.
struct Branch<'a> {
    names: &'a [&'a str],
    slices: Vec<&'a [Value]>,
}

impl<'a> Branch<'a> {
    fn item(&self, i: usize) -> Result<&Value, CoreError> {
        single_item(self.slices[i], self.names[i])
    }
    fn num(&self, i: usize) -> Result<f64, CoreError> {
        let v = self.item(i)?.as_number()?;
        if !v.is_finite() {
            return Err(CoreError::InvalidParameter(format!("{} must be finite, got {v}", self.names[i])));
        }
        Ok(v)
    }
    fn int(&self, i: usize) -> Result<i64, CoreError> {
        self.item(i)?.as_int()
    }
    fn count(&self, i: usize) -> Result<usize, CoreError> {
        let v = self.int(i)?;
        usize::try_from(v).map_err(|_| CoreError::InvalidParameter(format!("{} must be >= 0, got {v}", self.names[i])))
    }
    fn text(&self, i: usize) -> Result<&str, CoreError> {
        self.item(i)?.as_text()
    }
    fn meshes(&self, i: usize) -> Result<Vec<&'a Mesh>, CoreError> {
        self.slices[i].iter().map(Value::as_mesh).collect()
    }
    fn location(&self, lat: usize) -> Result<Location, CoreError> {
        Location::new(self.num(lat)?, self.num(lat + 1)?, self.num(lat + 2)?, 0.0)
    }
    /// Six consecutive ports: start month, day, hour, end month, day, hour.
    fn period(&self, first: usize) -> Result<AnalysisPeriod, CoreError> {
        let p = AnalysisPeriod {
            start_month: self.count(first)?,
            start_day: self.count(first + 1)?,
            start_hour: self.count(first + 2)?,
            end_month: self.count(first + 3)?,
            end_day: self.count(first + 4)?,
            end_hour: self.count(first + 5)?,
        };
        p.hours()?;
        Ok(p)
    }
    fn unit(&self, i: usize) -> Result<f64, CoreError> {
        let u = self.num(i)?;
        if u <= 0.0 {
            return Err(CoreError::InvalidParameter(format!("model_unit_m must be > 0, got {u}")));
        }
        Ok(u)
    }
}

/// Evaluate `f` once per matched branch; it returns one list per output port.
fn per_branch(
    inputs: &BTreeMap<String, DataTree<Value>>,
    ports: &[&str],
    outs: &[&str],
    mut f: impl FnMut(&Branch) -> Result<Vec<Vec<Value>>, CoreError>,
) -> Result<Outputs, CoreError> {
    let trees: Vec<&DataTree<Value>> = ports.iter().map(|n| require_input(inputs, n)).collect::<Result<_, _>>()?;
    let mut out_trees: Vec<DataTree<Value>> = outs.iter().map(|_| DataTree::new()).collect();
    for (path, slices) in DataTree::match_branches(&trees) {
        let lists = f(&Branch { names: ports, slices })?;
        debug_assert_eq!(lists.len(), outs.len());
        for (tree, items) in out_trees.iter_mut().zip(lists) {
            tree.insert_branch(path.clone(), items);
        }
    }
    Ok(outs.iter().map(|n| n.to_string()).zip(out_trees).collect())
}

fn nums(values: impl IntoIterator<Item = f64>) -> Vec<Value> {
    values.into_iter().map(Value::Number).collect()
}

fn one(v: f64) -> Vec<Value> {
    vec![Value::Number(v)]
}

fn location_ports() -> Vec<PortSpec> {
    vec![
        port("latitude_deg", ValueType::Number, ParamAccess::Item, None, "Site latitude in degrees, north positive (e.g. `weather_data.latitude_deg`)"),
        port("longitude_deg", ValueType::Number, ParamAccess::Item, None, "Site longitude in degrees, east positive"),
        port("time_zone_h", ValueType::Number, ParamAccess::Item, None, "Hours of local standard time from UTC, east positive (Bangkok 7, New York -5)"),
    ]
}

fn north_port() -> PortSpec {
    port("north_deg", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "North, in degrees counter-clockwise from +Y (0: +Y is north, +X east)")
}

fn period_ports() -> Vec<PortSpec> {
    vec![
        port("start_month", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Analysis period start month (1-12)"),
        port("start_day", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Analysis period start day of the month"),
        port("start_hour", ValueType::Int, ParamAccess::Item, Some(json!(0)), "First hour of each day (0-23; hour 9 is 9:00-10:00)"),
        port("end_month", ValueType::Int, ParamAccess::Item, Some(json!(12)), "Analysis period end month (1-12); before the start month wraps past New Year"),
        port("end_day", ValueType::Int, ParamAccess::Item, Some(json!(31)), "Analysis period end day of the month"),
        port("end_hour", ValueType::Int, ParamAccess::Item, Some(json!(23)), "Last hour of each day (0-23); below start_hour wraps past midnight"),
    ]
}

fn surface_ports(extra: Vec<PortSpec>) -> Vec<PortSpec> {
    let mut v = vec![
        port("meshes", ValueType::Mesh, ParamAccess::List, None, "Surfaces to analyse; every triangle is one test point at its centre, facing along its normal (they also shade each other)"),
        port("context", ValueType::Mesh, ParamAccess::List, Some(json!([])), "Surrounding geometry that casts shadows but is not analysed"),
    ];
    v.extend(extra);
    v
}

fn display_ports() -> Vec<PortSpec> {
    vec![
        port("offset", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Distance in model units to lift test points off their faces; 0 picks 0.1% of the analysed meshes' size"),
        port("model_unit_m", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Length of one model unit in metres: 1 for metres, 0.001 for millimetres"),
        port("legend_min", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Value coloured dark blue; with legend_max <= legend_min the result range is used"),
        port("legend_max", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Value coloured red"),
    ]
}

fn result_outputs(value_port: &str, value_desc: &str) -> Vec<OutputPortSpec> {
    vec![
        out_port(value_port, ValueType::Number, value_desc),
        out_port("mesh", ValueType::Mesh, "The analysed meshes with faces coloured by value: dark blue at legend_min, light blue, green, yellow, red at legend_max"),
        out_port("face_centers", ValueType::Point, "Test point of every face (centre, lifted by offset), in the order of the values"),
        out_port("legend_min", ValueType::Number, "Value shown as dark blue"),
        out_port("legend_max", ValueType::Number, "Value shown as red"),
    ]
}

/// Shared tail of the surface analyses: offsets, test faces, occluder, colouring.
struct SurfaceSetup<'a> {
    meshes: Vec<&'a Mesh>,
    faces: Vec<algo_core::TestFace>,
    occluder: Occluder,
    unit: f64,
}

fn surface_setup<'a>(b: &Branch<'a>, meshes_i: usize, context_i: usize, offset_i: usize, unit_i: usize) -> Result<SurfaceSetup<'a>, CoreError> {
    let meshes = b.meshes(meshes_i)?;
    if meshes.iter().all(|m| m.faces().is_empty()) {
        return Err(CoreError::InvalidParameter("meshes has no faces to analyse".into()));
    }
    let context = b.meshes(context_i)?;
    let unit = b.unit(unit_i)?;
    let mut offset = b.num(offset_i)?;
    if offset < 0.0 {
        return Err(CoreError::InvalidParameter(format!("offset must be >= 0, got {offset}")));
    }
    if offset == 0.0 {
        let bbox = meshes
            .iter()
            .filter_map(|m| m.bbox())
            .reduce(|a, b| a.merge(&b))
            .ok_or_else(|| CoreError::InvalidParameter("meshes has no vertices".into()))?;
        offset = 0.001 * DVec3::from_array(bbox.size()).length().max(1e-9);
    }
    let faces = test_faces(&meshes, unit, offset * unit);
    let mut all: Vec<&Mesh> = meshes.clone();
    all.extend(context);
    let occluder = Occluder::new(&all, unit);
    Ok(SurfaceSetup { meshes, faces, occluder, unit })
}

fn finish_surface(s: &SurfaceSetup, values: &[f64], legend: (f64, f64)) -> Result<Vec<Vec<Value>>, CoreError> {
    let (lo, hi) = if legend.1 > legend.0 {
        legend
    } else {
        let lo = values.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        (lo, hi)
    };
    let colored = color_meshes(&s.meshes, values, lo, hi)?;
    Ok(vec![
        nums(values.iter().copied()),
        colored.into_iter().map(Value::Mesh).collect(),
        s.faces.iter().map(|f| Value::Point(f.center / s.unit)).collect(),
        one(lo),
        one(hi),
    ])
}

/// Parsed weather, shared between the nodes of one evaluation and across optimizer candidates.
/// The last few weather texts are kept with their parse; a text is matched by length, hash and
/// then full comparison, so a hit never returns another file's weather.
fn parse_weather(text: &str) -> Result<Arc<Weather>, CoreError> {
    use std::hash::{Hash, Hasher};
    struct Entry {
        hash: u64,
        text: Arc<str>,
        weather: Arc<Weather>,
    }
    const KEEP: usize = 4;
    static CACHE: Mutex<Vec<Entry>> = Mutex::new(Vec::new());

    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    text.hash(&mut hasher);
    let hash = hasher.finish();
    {
        let mut cache = CACHE.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(i) = cache.iter().position(|e| e.hash == hash && *e.text == *text) {
            let entry = cache.remove(i);
            let weather = Arc::clone(&entry.weather);
            cache.push(entry);
            return Ok(weather);
        }
    }
    // Parse outside the lock so other threads are not held up.
    let weather = Arc::new(Weather::from_epw(text)?);
    let mut cache = CACHE.lock().unwrap_or_else(|e| e.into_inner());
    if !cache.iter().any(|e| e.hash == hash && *e.text == *text) {
        if cache.len() >= KEEP {
            cache.remove(0);
        }
        cache.push(Entry { hash, text: Arc::from(text), weather: Arc::clone(&weather) });
    }
    Ok(weather)
}

// ============================================================================
// Weather
// ============================================================================

pub(crate) struct WeatherClearSkyNode;
impl NodeOp for WeatherClearSkyNode {
    fn meta(&self) -> NodeMeta {
        let mut inputs = location_ports();
        inputs.extend([
            port("elevation_m", ValueType::Number, ParamAccess::Item, Some(json!(0.0)), "Site elevation above sea level in metres (-1000..10000)"),
            port("monthly_mean_c", ValueType::Number, ParamAccess::List, Some(json!([2.0, 3.0, 7.0, 11.0, 15.0, 18.0, 20.0, 20.0, 16.0, 12.0, 7.0, 3.0])), "Twelve monthly mean dry bulb temperatures in °C, January first (default: a mild northern climate)"),
            port("daily_range_c", ValueType::Number, ParamAccess::Item, Some(json!(8.0)), "Daily temperature swing in °C, coolest near 03:00, warmest near 15:00"),
            port("linke_turbidity", ValueType::Number, ParamAccess::Item, Some(json!(3.0)), "Haze of the air: 2 very clean, 3 typical, 4-6 hazy or urban"),
            port("relative_humidity_pct", ValueType::Number, ParamAccess::Item, Some(json!(60.0)), "Relative humidity in %, all hours"),
            port("wind_speed_m_s", ValueType::Number, ParamAccess::Item, Some(json!(3.0)), "Wind speed in m/s, all hours"),
            port("name", ValueType::Text, ParamAccess::Item, Some(json!("Synthetic")), "Site name written into the weather"),
        ]);
        NodeMeta {
            op: "weather_clear_sky".into(),
            category: "climate".into(),
            description: "A synthetic weather year for a site, for quick studies without a weather file: cloudless-sky sunlight every day (Ineichen-Perez clear-sky model) and temperatures following twelve monthly means with a daily swing. Clear skies overstate sunlight compared with real weather, so use `weather_data` with a real EPW file for design decisions. Output is EPW text for `weather_data`, `solar_radiation` and `energy_balance`.".into(),
            inputs,
            outputs: vec![
                out_port("weather", ValueType::Text, "The year as EPW text"),
                out_port("annual_ghi_kwh_m2", ValueType::Number, "Global horizontal irradiation over the year, kWh/m²"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        const P: [&str; 10] = [
            "latitude_deg", "longitude_deg", "time_zone_h", "elevation_m", "monthly_mean_c", "daily_range_c",
            "linke_turbidity", "relative_humidity_pct", "wind_speed_m_s", "name",
        ];
        per_branch(inputs, &P, &["weather", "annual_ghi_kwh_m2"], |b| {
            let mut location = Location::new(b.num(0)?, b.num(1)?, b.num(2)?, b.num(3)?)?;
            location.name = b.text(9)?.to_string();
            let months = numbers(b.slices[4])?;
            let monthly_mean_c: [f64; 12] = months.as_slice().try_into().map_err(|_| {
                CoreError::InvalidParameter(format!("monthly_mean_c needs 12 values (January to December), got {}", months.len()))
            })?;
            let w = clear_sky_weather(&ClearSkySpec {
                location,
                linke_turbidity: b.num(6)?,
                monthly_mean_c,
                daily_range_c: b.num(5)?,
                relative_humidity_pct: b.num(7)?,
                wind_speed_m_s: b.num(8)?,
            })?;
            let ghi = w.ghi_wh_m2.iter().sum::<f64>() / 1000.0;
            Ok(vec![vec![Value::Text(w.to_epw())], one(ghi)])
        })
    }
}

pub(crate) struct WeatherDataNode;
impl NodeOp for WeatherDataNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "weather_data".into(),
            category: "climate".into(),
            description: "Read EPW weather text (the contents of an EnergyPlus .epw file, or `weather_clear_sky.weather`) and output the site and its hourly data. Hourly lists have 8760 values, one per hour of a non-leap year starting 1 January 00:00-01:00 (leap-year files drop 29 February). Values the file marks missing are filled from the previous hour (radiation: 0) and counted. Pass a file in with `--text NODE.PORT=site.epw` on `locust eval`, `validate`, `render` or `optimize`, or put its text in the input.".into(),
            inputs: vec![port("weather", ValueType::Text, ParamAccess::Item, None, "EPW text")],
            outputs: vec![
                out_port("weather", ValueType::Text, "The same weather, checked, to wire on"),
                out_port("name", ValueType::Text, "Site name from the file"),
                out_port("latitude_deg", ValueType::Number, "Latitude, north positive"),
                out_port("longitude_deg", ValueType::Number, "Longitude, east positive"),
                out_port("time_zone_h", ValueType::Number, "Time zone in hours from UTC"),
                out_port("elevation_m", ValueType::Number, "Elevation in metres"),
                out_port("dry_bulb_c", ValueType::Number, "Hourly dry bulb temperature, °C (8760 values)"),
                out_port("relative_humidity_pct", ValueType::Number, "Hourly relative humidity, % (8760 values)"),
                out_port("ghi_wh_m2", ValueType::Number, "Hourly global horizontal irradiation, Wh/m² (8760 values)"),
                out_port("dni_wh_m2", ValueType::Number, "Hourly direct normal irradiation, Wh/m² (8760 values)"),
                out_port("dhi_wh_m2", ValueType::Number, "Hourly diffuse horizontal irradiation, Wh/m² (8760 values)"),
                out_port("wind_speed_m_s", ValueType::Number, "Hourly wind speed, m/s (8760 values)"),
                out_port("monthly_mean_c", ValueType::Number, "Mean dry bulb temperature of each month, °C (12 values)"),
                out_port("annual_ghi_kwh_m2", ValueType::Number, "Global horizontal irradiation over the year, kWh/m²"),
                out_port("missing_values", ValueType::Int, "Number of values marked missing in the file and filled in"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        const OUTS: [&str; 15] = [
            "weather", "name", "latitude_deg", "longitude_deg", "time_zone_h", "elevation_m", "dry_bulb_c",
            "relative_humidity_pct", "ghi_wh_m2", "dni_wh_m2", "dhi_wh_m2", "wind_speed_m_s", "monthly_mean_c",
            "annual_ghi_kwh_m2", "missing_values",
        ];
        per_branch(inputs, &["weather"], &OUTS, |b| {
            let text = b.text(0)?;
            let w = parse_weather(text)?;
            let mut monthly = [0.0; 12];
            let mut h = 0;
            for (m, &days) in DAYS_IN_MONTH.iter().enumerate() {
                let n = days * 24;
                monthly[m] = w.dry_bulb_c[h..h + n].iter().sum::<f64>() / n as f64;
                h += n;
            }
            let l = &w.location;
            Ok(vec![
                vec![Value::Text(text.to_string())],
                vec![Value::Text(l.name.clone())],
                one(l.latitude_deg),
                one(l.longitude_deg),
                one(l.time_zone_h),
                one(l.elevation_m),
                nums(w.dry_bulb_c.iter().copied()),
                nums(w.relative_humidity_pct.iter().copied()),
                nums(w.ghi_wh_m2.iter().copied()),
                nums(w.dni_wh_m2.iter().copied()),
                nums(w.dhi_wh_m2.iter().copied()),
                nums(w.wind_speed_m_s.iter().copied()),
                nums(monthly),
                one(w.ghi_wh_m2.iter().sum::<f64>() / 1000.0),
                vec![Value::Int(w.missing_values as i64)],
            ])
        })
    }
}

// ============================================================================
// Sun
// ============================================================================

pub(crate) struct SunPositionNode;
impl NodeOp for SunPositionNode {
    fn meta(&self) -> NodeMeta {
        let mut inputs = location_ports();
        inputs.extend([
            north_port(),
            port("month", ValueType::Int, ParamAccess::Item, None, "Month (1-12)"),
            port("day", ValueType::Int, ParamAccess::Item, None, "Day of the month"),
            port("hour", ValueType::Number, ParamAccess::Item, None, "Local standard time as a decimal hour (12.5 = 12:30, no daylight saving)"),
        ]);
        NodeMeta {
            op: "sun_position".into(),
            category: "climate".into(),
            description: "Where the sun is at a date and time (NOAA solar position equations, non-leap year, no refraction). Item-wise: give lists of months, days or hours for many positions. Scale `to_sun` and add it to a centre point to place a sun, or use it as a light direction.".into(),
            inputs,
            outputs: vec![
                out_port("altitude_deg", ValueType::Number, "Angle above the horizon, degrees (negative: below)"),
                out_port("azimuth_deg", ValueType::Number, "Compass bearing, degrees clockwise from north"),
                out_port("to_sun", ValueType::Vector, "Unit vector from the ground toward the sun, in model axes"),
                out_port("is_up", ValueType::Bool, "True when the sun is above the horizon"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        const P: [&str; 7] = ["latitude_deg", "longitude_deg", "time_zone_h", "north_deg", "month", "day", "hour"];
        crate::registry::eval_item_node_multi(inputs, &P, &["altitude_deg", "azimuth_deg", "to_sun", "is_up"], |v| {
            let n = |i: usize| -> Result<f64, CoreError> { require_finite(v[i].as_number()?, "sun_position input") };
            let loc = Location::new(n(0)?, n(1)?, n(2)?, 0.0)?;
            let whole = |i: usize, name: &str| -> Result<usize, CoreError> {
                let x = v[i].as_int()?;
                usize::try_from(x).map_err(|_| CoreError::InvalidParameter(format!("{name} must be >= 1, got {x}")))
            };
            let month = whole(4, "month")?;
            let day = whole(5, "day")?;
            let doy = algo_core::climate::day_of_year(month, day)?;
            let hour = n(6)?;
            if !(0.0..=24.0).contains(&hour) {
                return Err(CoreError::InvalidParameter(format!("hour must be 0..24, got {hour}")));
            }
            let s = sun_position(&loc, doy as f64, hour, n(3)?);
            Ok(vec![
                Value::Number(s.altitude_deg),
                Value::Number(s.azimuth_deg),
                Value::Vector(s.to_sun),
                Value::Bool(s.is_up()),
            ])
        })
    }
}

/// Split a cyclic sequence of sun samples (the last is followed by the first again) into curves
/// through the samples above the horizon. A run that reaches the end continues from the start, so
/// a day arc past midnight or an analemma across New Year stays one curve; when every sample is up
/// the result is one closed curve.
fn above_horizon_runs(samples: &[(bool, DVec3)]) -> Result<Vec<Value>, CoreError> {
    let Some(start) = samples.iter().position(|s| !s.0) else {
        if samples.len() < 3 {
            return Ok(Vec::new());
        }
        return Ok(vec![Value::Curve(Polyline::new(samples.iter().map(|s| s.1).collect(), true)?)]);
    };
    // Start at a sample below the horizon so no run is cut by the end of the slice.
    let mut out = Vec::new();
    let mut run: Vec<DVec3> = Vec::new();
    for &(up, p) in samples[start..].iter().chain(&samples[..start]).chain(std::iter::once(&(false, DVec3::ZERO))) {
        if up {
            run.push(p);
        } else {
            if run.len() >= 2 {
                out.push(Value::Curve(Polyline::new(std::mem::take(&mut run), false)?));
            }
            run.clear();
        }
    }
    Ok(out)
}

pub(crate) struct SunPathNode;
impl NodeOp for SunPathNode {
    fn meta(&self) -> NodeMeta {
        let mut inputs = location_ports();
        inputs.extend([
            north_port(),
            port("center", ValueType::Point, ParamAccess::Item, Some(json!([0.0, 0.0, 0.0])), "Centre of the sun path dome"),
            port("radius", ValueType::Number, ParamAccess::Item, Some(json!(100.0)), "Dome radius in model units"),
        ]);
        NodeMeta {
            op: "sun_path".into(),
            category: "climate".into(),
            description: "Ladybug-style sun path diagram on a dome: the sun's daily arc on the 21st of each month and its yearly figure-eight (analemma) at each whole hour, only where the sun is above the horizon, plus a compass circle and a north line. Pipe the curves (e.g. `multipipe`) to render them.".into(),
            inputs,
            outputs: vec![
                out_port("day_arcs", ValueType::Curve, "Daily sun arcs on the 21st of each month, January first (months with no sun are skipped; under the midnight sun the arc is a closed loop)"),
                out_port("hour_curves", ValueType::Curve, "Analemmas: the sun at each whole hour of local standard time over the year"),
                out_port("compass", ValueType::Curve, "Horizon circle"),
                out_port("north", ValueType::Curve, "Line from the centre toward north, 1.2 x radius long"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        const P: [&str; 6] = ["latitude_deg", "longitude_deg", "time_zone_h", "north_deg", "center", "radius"];
        per_branch(inputs, &P, &["day_arcs", "hour_curves", "compass", "north"], |b| {
            let loc = b.location(0)?;
            let north = b.num(3)?;
            let center = b.item(4)?.as_point()?;
            let radius = b.num(5)?;
            if radius <= 0.0 {
                return Err(CoreError::InvalidParameter(format!("radius must be > 0, got {radius}")));
            }
            let at = |doy: f64, hour: f64| {
                let s = sun_position(&loc, doy, hour, north);
                (s.altitude_deg >= 0.0, center + s.to_sun * radius)
            };
            let mut arcs = Vec::new();
            for m in 1..=12 {
                let doy = algo_core::climate::day_of_year(m, 21)? as f64;
                let samples: Vec<_> = (0..96).map(|k| at(doy, k as f64 * 0.25)).collect();
                arcs.extend(above_horizon_runs(&samples)?);
            }
            let mut hours = Vec::new();
            for h in 0..24 {
                let samples: Vec<_> = (1..=365).step_by(2).map(|d| at(d as f64, h as f64)).collect();
                hours.extend(above_horizon_runs(&samples)?);
            }
            let n = north.to_radians();
            let north_dir = DVec3::new(-n.sin(), n.cos(), 0.0);
            Ok(vec![
                arcs,
                hours,
                vec![Value::Curve(Polyline::polygon(center, radius, 96)?)],
                vec![Value::Curve(Polyline::new(vec![center, center + north_dir * radius * 1.2], false)?)],
            ])
        })
    }
}

// ============================================================================
// Surface analyses
// ============================================================================

pub(crate) struct SolarRadiationNode;
impl NodeOp for SolarRadiationNode {
    fn meta(&self) -> NodeMeta {
        let mut extra = vec![port("weather", ValueType::Text, ParamAccess::Item, None, "EPW weather text, from `weather_data` or `weather_clear_sky`")];
        extra.extend(period_ports());
        extra.extend([
            north_port(),
            port("sky_density", ValueType::Int, ParamAccess::Item, Some(json!(1)), "1: Tregenza sky, 145 patches (fast); 2: Reinhart sky, 577 patches (finer shadows)"),
            port("ground_reflectance", ValueType::Number, ParamAccess::Item, Some(json!(0.2)), "Share of global horizontal radiation the ground reflects onto faces turned away from the sky (not shaded)"),
        ]);
        extra.extend(display_ports());
        NodeMeta {
            op: "solar_radiation".into(),
            category: "climate".into(),
            description: "Ladybug-style incident radiation: the sunlight energy that falls on each face over an analysis period, in kWh/m², with shadows from the analysed meshes and context. The weather's hourly direct and diffuse radiation are gathered onto sky patches (a cumulative sky); each face receives the patches it faces and can see. The direct part keeps each hour's exact sun direction; the diffuse sky is uniform (isotropic), which slightly understates radiation near the sun's path. Use it for facade and roof studies, PV placement, or as an objective for `locust optimize`.".into(),
            inputs: surface_ports(extra),
            outputs: {
                let mut o = result_outputs("radiation_kwh_m2", "Incident radiation per face over the period, kWh/m², faces of all meshes in order");
                o.extend([
                    out_port("total_kwh", ValueType::Number, "Radiation times face area summed over all faces, kWh"),
                    out_port("mean_kwh_m2", ValueType::Number, "Area-weighted mean radiation, kWh/m²"),
                ]);
                o
            },
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        const P: [&str; 16] = [
            "meshes", "context", "weather", "start_month", "start_day", "start_hour", "end_month", "end_day",
            "end_hour", "north_deg", "sky_density", "ground_reflectance", "offset", "model_unit_m", "legend_min",
            "legend_max",
        ];
        const OUTS: [&str; 7] = ["radiation_kwh_m2", "mesh", "face_centers", "legend_min", "legend_max", "total_kwh", "mean_kwh_m2"];
        per_branch(inputs, &P, &OUTS, |b| {
            let weather = parse_weather(b.text(2)?)?;
            let period = b.period(3)?;
            let sky = CumulativeSky::new(&weather, &period, b.count(10)?, b.num(9)?)?;
            let setup = surface_setup(b, 0, 1, 12, 13)?;
            let wh = incident_radiation(&setup.faces, &sky, &setup.occluder, b.num(11)?)?;
            let kwh: Vec<f64> = wh.iter().map(|v| v / 1000.0).collect();
            let area: f64 = setup.faces.iter().map(|f| f.area_m2).sum();
            let total: f64 = kwh.iter().zip(&setup.faces).map(|(v, f)| v * f.area_m2).sum();
            let mut out = finish_surface(&setup, &kwh, (b.num(14)?, b.num(15)?))?;
            out.push(one(total));
            out.push(one(if area > 0.0 { total / area } else { 0.0 }));
            Ok(out)
        })
    }
}

pub(crate) struct SunHoursNode;
impl NodeOp for SunHoursNode {
    fn meta(&self) -> NodeMeta {
        let mut extra = location_ports();
        extra.push(north_port());
        extra.extend(period_ports());
        extra.push(port("timestep", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Sun positions per hour (1-60); more gives smoother results and takes longer"));
        extra.extend(display_ports());
        NodeMeta {
            op: "sun_hours".into(),
            category: "climate".into(),
            description: "Ladybug-style direct sun hours: for each face, how many hours of the analysis period the sun is above the horizon, in front of the face and not blocked by the analysed meshes or context. Geometry only (no weather, no clouds): use it for right-to-light and overshadowing checks, courtyards and outdoor spaces.".into(),
            inputs: surface_ports(extra),
            outputs: {
                let mut o = result_outputs("sun_hours", "Hours of direct sun per face over the period, faces of all meshes in order");
                o.extend([
                    out_port("mean_hours", ValueType::Number, "Area-weighted mean of sun_hours"),
                    out_port("possible_hours", ValueType::Number, "Hours the sun is above the horizon in the period (an unshaded upward face gets this)"),
                ]);
                o
            },
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        const P: [&str; 17] = [
            "meshes", "context", "latitude_deg", "longitude_deg", "time_zone_h", "north_deg", "start_month",
            "start_day", "start_hour", "end_month", "end_day", "end_hour", "timestep", "offset", "model_unit_m",
            "legend_min", "legend_max",
        ];
        const OUTS: [&str; 7] = ["sun_hours", "mesh", "face_centers", "legend_min", "legend_max", "mean_hours", "possible_hours"];
        per_branch(inputs, &P, &OUTS, |b| {
            let loc = b.location(2)?;
            let period = b.period(6)?;
            let timestep = b.count(12)?;
            let suns = sun_vectors(&loc, &period, timestep, b.num(5)?)?;
            let setup = surface_setup(b, 0, 1, 13, 14)?;
            let hours = direct_sun_hours(&setup.faces, &suns, timestep, &setup.occluder)?;
            let area: f64 = setup.faces.iter().map(|f| f.area_m2).sum();
            let weighted: f64 = hours.iter().zip(&setup.faces).map(|(h, f)| h * f.area_m2).sum();
            let mut out = finish_surface(&setup, &hours, (b.num(15)?, b.num(16)?))?;
            out.push(one(if area > 0.0 { weighted / area } else { 0.0 }));
            out.push(one(suns.len() as f64 / timestep as f64));
            Ok(out)
        })
    }
}

// ============================================================================
// Energy
// ============================================================================

pub(crate) struct EnergyBalanceNode;
impl NodeOp for EnergyBalanceNode {
    fn meta(&self) -> NodeMeta {
        NodeMeta {
            op: "energy_balance".into(),
            category: "energy".into(),
            description: "Honeybee-style quick energy model of one thermal zone over a weather year: the ideal heating and cooling that keep the zone air between two setpoints, hour by hour (ISO 13790 simple hourly method, 5R1C network, after a warm-up year). The zone is a closed mesh: faces turned up more than 45° are roof, turned down more than 45° ground floor (losing heat to the ground at the year's mean air temperature), the rest walls, each with windows as `window_to_wall` of its area. Solar gains come through the windows (sun shaded by context and the zone itself, sky and ground light unshaded). Internal gains and air changes are constant. Results are loads delivered to the air, not fuel or electricity: divide by a boiler efficiency or a heat pump's COP for energy use. It is an early-design comparison tool, not a code-compliance simulation like EnergyPlus.".into(),
            inputs: vec![
                port("zone", ValueType::Mesh, ParamAccess::Item, None, "Closed mesh of the zone (e.g. `box` or a capped `extrude`)"),
                port("context", ValueType::Mesh, ParamAccess::List, Some(json!([])), "Neighbouring geometry that shades the windows"),
                port("weather", ValueType::Text, ParamAccess::Item, None, "EPW weather text, from `weather_data` or `weather_clear_sky`"),
                port("wall_u_w_m2k", ValueType::Number, ParamAccess::Item, Some(json!(0.35)), "Wall U-value, W/m²K"),
                port("roof_u_w_m2k", ValueType::Number, ParamAccess::Item, Some(json!(0.25)), "Roof U-value, W/m²K"),
                port("floor_u_w_m2k", ValueType::Number, ParamAccess::Item, Some(json!(0.35)), "Ground floor U-value, W/m²K (0: adiabatic)"),
                port("window_u_w_m2k", ValueType::Number, ParamAccess::Item, Some(json!(2.0)), "Window U-value including frame, W/m²K"),
                port("window_shgc", ValueType::Number, ParamAccess::Item, Some(json!(0.4)), "Window solar heat gain coefficient including frame and shading (0-1)"),
                port("window_to_wall", ValueType::Number, ParamAccess::Item, Some(json!(0.3)), "Window area as a share of each wall's area (0-0.95)"),
                port("floors", ValueType::Int, ParamAccess::Item, Some(json!(1)), "Storeys in the zone: floor area is this x the ground floor area"),
                port("heating_setpoint_c", ValueType::Number, ParamAccess::Item, Some(json!(20.0)), "Heat below this air temperature, °C (-50 turns heating off)"),
                port("cooling_setpoint_c", ValueType::Number, ParamAccess::Item, Some(json!(26.0)), "Cool above this air temperature, °C (60 turns cooling off)"),
                port("internal_gains_w_m2", ValueType::Number, ParamAccess::Item, Some(json!(8.0)), "People, lighting and equipment, W per m² floor area, all hours"),
                port("air_changes_per_hour", ValueType::Number, ParamAccess::Item, Some(json!(0.5)), "Outdoor air changes per hour, infiltration plus ventilation"),
                port("thermal_mass", ValueType::Text, ParamAccess::Item, Some(json!("medium")), "ISO 13790 mass class: very_light, light, medium, heavy or very_heavy"),
                port("ground_reflectance", ValueType::Number, ParamAccess::Item, Some(json!(0.2)), "Share of global horizontal radiation reflected by the ground onto the windows"),
                north_port(),
                port("model_unit_m", ValueType::Number, ParamAccess::Item, Some(json!(1.0)), "Length of one model unit in metres: 1 for metres, 0.001 for millimetres"),
            ],
            outputs: vec![
                out_port("heating_kwh", ValueType::Number, "Annual heating load, kWh"),
                out_port("cooling_kwh", ValueType::Number, "Annual cooling load (heat removed), kWh"),
                out_port("eui_kwh_m2", ValueType::Number, "(heating + cooling) per m² floor area, kWh/m² per year; e.g. an objective for `locust optimize`"),
                out_port("monthly_heating_kwh", ValueType::Number, "Heating load per month, January first (12 values)"),
                out_port("monthly_cooling_kwh", ValueType::Number, "Cooling load per month, January first (12 values)"),
                out_port("peak_heating_kw", ValueType::Number, "Largest hourly heating load, kW"),
                out_port("peak_cooling_kw", ValueType::Number, "Largest hourly cooling load, kW"),
                out_port("floor_area_m2", ValueType::Number, "Floor area, m²"),
                out_port("window_area_m2", ValueType::Number, "Window area, m²"),
                out_port("solar_gains_kwh", ValueType::Number, "Solar heat entering through the windows over the year, kWh"),
                out_port("heat_loss_w_k", ValueType::Number, "Transmission plus ventilation heat loss coefficient, W/K"),
                out_port("air_temp_c", ValueType::Number, "Zone air temperature each hour, °C (8760 values)"),
                out_port("operative_temp_c", ValueType::Number, "Operative (felt) temperature each hour, °C (8760 values)"),
            ],
        }
    }

    fn eval(&self, inputs: &BTreeMap<String, DataTree<Value>>) -> Result<Outputs, CoreError> {
        const P: [&str; 18] = [
            "zone", "context", "weather", "wall_u_w_m2k", "roof_u_w_m2k", "floor_u_w_m2k", "window_u_w_m2k", "window_shgc", "window_to_wall",
            "floors", "heating_setpoint_c", "cooling_setpoint_c", "internal_gains_w_m2", "air_changes_per_hour",
            "thermal_mass", "ground_reflectance", "north_deg", "model_unit_m",
        ];
        const OUTS: [&str; 13] = [
            "heating_kwh", "cooling_kwh", "eui_kwh_m2", "monthly_heating_kwh", "monthly_cooling_kwh", "peak_heating_kw",
            "peak_cooling_kw", "floor_area_m2", "window_area_m2", "solar_gains_kwh", "heat_loss_w_k", "air_temp_c",
            "operative_temp_c",
        ];
        per_branch(inputs, &P, &OUTS, |b| {
            let unit = b.unit(17)?;
            let scale = |m: &Mesh| m.scale_about(DVec3::ZERO, DVec3::splat(unit));
            let zone = scale(b.item(0)?.as_mesh()?)?;
            let context: Vec<Mesh> = b.meshes(1)?.into_iter().map(scale).collect::<Result<_, _>>()?;
            let context_refs: Vec<&Mesh> = context.iter().collect();
            let weather = parse_weather(b.text(2)?)?;
            let spec = ZoneSpec {
                wall_u_w_m2k: b.num(3)?,
                roof_u_w_m2k: b.num(4)?,
                floor_u_w_m2k: b.num(5)?,
                window_u_w_m2k: b.num(6)?,
                window_shgc: b.num(7)?,
                window_to_wall: b.num(8)?,
                floors: b.count(9)?,
                heating_setpoint_c: b.num(10)?,
                cooling_setpoint_c: b.num(11)?,
                internal_gains_w_m2: b.num(12)?,
                air_changes_per_hour: b.num(13)?,
                thermal_mass: b.text(14)?.to_string(),
                ground_reflectance: b.num(15)?,
            };
            let r = simulate_zone(&zone, &context_refs, &weather, &spec, b.num(16)?)?;
            debug_assert_eq!(r.air_temp_c.len(), HOURS_PER_YEAR);
            Ok(vec![
                one(r.heating_kwh),
                one(r.cooling_kwh),
                one((r.heating_kwh + r.cooling_kwh) / r.floor_area_m2),
                nums(r.monthly_heating_kwh),
                nums(r.monthly_cooling_kwh),
                one(r.peak_heating_w / 1000.0),
                one(r.peak_cooling_w / 1000.0),
                one(r.floor_area_m2),
                one(r.window_area_m2),
                one(r.solar_gains_kwh),
                one(r.transmission_w_k + r.ventilation_w_k),
                nums(r.air_temp_c),
                nums(r.operative_temp_c),
            ])
        })
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use crate::{GraphDoc, default_registry, evaluate};
    use algo_core::Value;

    fn run(graph: serde_json::Value) -> crate::EvalOutput {
        let doc: GraphDoc = serde_json::from_value(graph).unwrap();
        evaluate(&doc, &default_registry()).unwrap()
    }

    fn numbers(out: &crate::EvalOutput, idx: usize) -> Vec<f64> {
        out.outputs[idx].1.iter_items().map(|v| v.as_number().unwrap()).collect()
    }

    fn weather_node() -> serde_json::Value {
        json!({"id": "w", "op": "weather_clear_sky", "inputs": {
            "latitude_deg": 13.75, "longitude_deg": 100.5, "time_zone_h": 7, "name": "Bangkok",
            "monthly_mean_c": [27.0, 28.5, 29.9, 30.9, 30.4, 29.8, 29.4, 29.1, 28.6, 28.3, 27.9, 26.6]
        }})
    }

    #[test]
    fn weather_round_trips_through_weather_data() {
        let out = run(json!({
            "nodes": [weather_node(), {"id": "d", "op": "weather_data"}],
            "wires": [{"from": "w.weather", "to": "d.weather"}],
            "outputs": ["d.name", "d.latitude_deg", "d.dry_bulb_c", "d.monthly_mean_c", "d.missing_values", "w.annual_ghi_kwh_m2", "d.annual_ghi_kwh_m2"]
        }));
        assert_eq!(out.outputs[0].1.iter_items().next().unwrap().as_text().unwrap(), "Bangkok");
        assert_eq!(numbers(&out, 1), vec![13.75]);
        assert_eq!(numbers(&out, 2).len(), 8760);
        let monthly = numbers(&out, 3);
        assert!((monthly[3] - 30.9).abs() < 0.5, "{monthly:?}");
        assert_eq!(out.outputs[4].1.iter_items().next(), Some(&Value::Int(0)));
        let (a, b) = (numbers(&out, 5)[0], numbers(&out, 6)[0]);
        assert!((a - b).abs() / a < 0.001 && a > 1500.0, "{a} {b}");
    }

    #[test]
    fn sun_position_and_path() {
        let out = run(json!({
            "nodes": [
                {"id": "s", "op": "sun_position", "inputs": {"latitude_deg": 51.48, "longitude_deg": 0, "time_zone_h": 0, "month": 6, "day": 21, "hour": [6, 12, 23]}},
                {"id": "p", "op": "sun_path", "inputs": {"latitude_deg": 51.48, "longitude_deg": 0, "time_zone_h": 0, "radius": 10}}
            ],
            "outputs": ["s.altitude_deg", "s.is_up", "p.day_arcs", "p.hour_curves", "p.compass"]
        }));
        let alt = numbers(&out, 0);
        assert!(alt[0] > 0.0 && alt[1] > 60.0 && alt[2] < 0.0, "{alt:?}");
        assert_eq!(out.outputs[1].1.iter_items().cloned().collect::<Vec<_>>(), vec![Value::Bool(true), Value::Bool(true), Value::Bool(false)]);
        assert_eq!(out.outputs[2].1.item_count(), 12);
        let hours = out.outputs[3].1.item_count();
        assert!((14..=20).contains(&hours), "{hours}");
        for c in out.outputs[2].1.iter_items() {
            assert!(c.as_curve().unwrap().points().iter().all(|p| p.z >= -1e-9 && (p.length() - 10.0).abs() < 1e-9));
        }
    }

    #[test]
    fn above_horizon_runs_wrap_around() {
        use glam::DVec3;
        let pts = |ups: &[bool]| -> Vec<(bool, DVec3)> {
            ups.iter().enumerate().map(|(i, &up)| (up, DVec3::new(i as f64, 0.0, 0.0))).collect()
        };
        let xs = |v: &Value| v.as_curve().unwrap().points().iter().map(|p| p.x).collect::<Vec<_>>();
        // A run across the end of the cycle is one curve, continuing from the last sample to the first.
        let runs = super::above_horizon_runs(&pts(&[true, true, false, false, true, true])).unwrap();
        assert_eq!(runs.len(), 1);
        assert_eq!(xs(&runs[0]), vec![4.0, 5.0, 0.0, 1.0]);
        assert!(!runs[0].as_curve().unwrap().is_closed());
        // Separate runs stay separate; a lone sample above the horizon is no curve.
        let runs = super::above_horizon_runs(&pts(&[true, false, true, true, false, true, true, false])).unwrap();
        assert_eq!(runs.iter().map(xs).collect::<Vec<_>>(), vec![vec![2.0, 3.0], vec![5.0, 6.0]]);
        // All up: one closed curve.
        let runs = super::above_horizon_runs(&pts(&[true; 4])).unwrap();
        assert_eq!(runs.len(), 1);
        assert!(runs[0].as_curve().unwrap().is_closed());
        assert!(super::above_horizon_runs(&pts(&[false; 4])).unwrap().is_empty());
    }

    #[test]
    fn sun_path_wraps_midnight_and_new_year() {
        let path = |lat: f64, tz: f64| {
            run(json!({
                "nodes": [{"id": "p", "op": "sun_path", "inputs": {"latitude_deg": lat, "longitude_deg": 0, "time_zone_h": tz, "radius": 10}}],
                "outputs": ["p.day_arcs", "p.hour_curves"]
            }))
        };
        let closed = |out: &crate::EvalOutput, idx: usize| {
            out.outputs[idx].1.iter_items().filter(|c| c.as_curve().unwrap().is_closed()).count()
        };
        // Midnight sun at 75°N: the May, June and July arcs are closed loops, not cut at 24:00.
        let arctic = path(75.0, 0.0);
        assert_eq!(arctic.outputs[0].1.item_count(), 9, "no sun on the 21st of November, December and January");
        assert_eq!(closed(&arctic, 0), 3);
        // Clock 12 h off solar time: every day arc crosses local midnight and is still one curve.
        let shifted = path(51.48, 12.0);
        assert_eq!(shifted.outputs[0].1.item_count(), 12);
        assert_eq!(closed(&shifted, 0), 0);
        // Southern summer mornings: an hour whose sun is up around New Year is one analemma, not two.
        let north = path(51.48, 0.0).outputs[1].1.item_count();
        let south = path(-51.48, 0.0).outputs[1].1.item_count();
        assert!((14..=20).contains(&south) && south.abs_diff(north) <= 1, "{south} vs {north}");
    }

    #[test]
    fn radiation_and_sun_hours_on_a_courtyard() {
        let out = run(json!({
            "nodes": [
                weather_node(),
                {"id": "ground", "op": "mesh_plane", "inputs": {"width": 20, "depth": 20, "u_count": 4, "v_count": 4}},
                {"id": "block", "op": "box", "inputs": {"center": [0, 0, 6], "size_x": 4, "size_y": 4, "size_z": 12}},
                {"id": "r", "op": "solar_radiation", "inputs": {"legend_min": 0, "legend_max": 2500}},
                {"id": "h", "op": "sun_hours", "inputs": {"latitude_deg": 13.75, "longitude_deg": 100.5, "time_zone_h": 7, "start_month": 12, "start_day": 21, "end_month": 12, "end_day": 21, "timestep": 4}}
            ],
            "wires": [
                {"from": "w.weather", "to": "r.weather"},
                {"from": "ground.mesh", "to": "r.meshes"},
                {"from": "block.mesh", "to": "r.context"},
                {"from": "ground.mesh", "to": "h.meshes"},
                {"from": "block.mesh", "to": "h.context"}
            ],
            "outputs": ["r.radiation_kwh_m2", "r.mesh", "r.total_kwh", "r.legend_max", "h.sun_hours", "h.possible_hours", "w.annual_ghi_kwh_m2"]
        }));
        let rad = numbers(&out, 0);
        assert_eq!(rad.len(), 32);
        let ghi = numbers(&out, 6)[0];
        let max = rad.iter().copied().fold(0.0, f64::max);
        let min = rad.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(max <= ghi * 1.001 && max > ghi * 0.95, "{max} vs {ghi}");
        assert!(min < max * 0.9, "the tower shades its neighbours: {min} vs {max}");
        assert!(out.outputs[1].1.iter_items().next().unwrap().as_mesh().unwrap().face_colors().is_some());
        assert_eq!(numbers(&out, 3), vec![2500.0]);
        let total = numbers(&out, 2)[0];
        assert!(total > min * 400.0 && total < max * 400.0);
        let hours = numbers(&out, 4);
        let possible = numbers(&out, 5)[0];
        assert!((10.5..12.0).contains(&possible), "{possible}");
        assert!(hours.iter().all(|&h| h <= possible + 1e-9));
        assert!(hours.iter().any(|&h| h < possible));
    }

    #[test]
    fn energy_balance_of_a_box() {
        let graph = |wwr: serde_json::Value| json!({
            "nodes": [
                weather_node(),
                {"id": "zone", "op": "box", "inputs": {"center": [0, 0, 1500], "size_x": 10000, "size_y": 8000, "size_z": 3000}},
                {"id": "e", "op": "energy_balance", "inputs": {"model_unit_m": 0.001, "window_to_wall": wwr}}
            ],
            "wires": [{"from": "w.weather", "to": "e.weather"}, {"from": "zone.mesh", "to": "e.zone"}],
            "outputs": ["e.cooling_kwh", "e.heating_kwh", "e.floor_area_m2", "e.monthly_cooling_kwh", "e.air_temp_c", "e.eui_kwh_m2"]
        });
        let small = run(graph(json!(0.2)));
        let large = run(graph(json!(0.6)));
        assert!((numbers(&small, 2)[0] - 80.0).abs() < 1e-9);
        assert!(numbers(&small, 0)[0] > 1000.0);
        assert_eq!(numbers(&small, 1)[0], 0.0);
        assert_eq!(numbers(&small, 3).len(), 12);
        assert_eq!(numbers(&small, 4).len(), 8760);
        assert!(numbers(&large, 0)[0] > numbers(&small, 0)[0], "more glass, more cooling in Bangkok");
        let eui = numbers(&small, 5)[0];
        assert!((eui - numbers(&small, 0)[0] / 80.0).abs() < 1e-9);

        // Item ports take one value per branch.
        let doc: GraphDoc = serde_json::from_value(graph(json!([0.2, 0.6]))).unwrap();
        let err = evaluate(&doc, &default_registry()).unwrap_err().to_string();
        assert!(err.contains("one value per branch"), "{err}");
    }
    #[test]
    fn negative_month_or_day_is_reported_as_given() {
        for (month, day, needle) in [(-3, 21, "month must be >= 1, got -3"), (6, -1, "day must be >= 1, got -1")] {
            let doc: GraphDoc = serde_json::from_value(json!({
                "nodes": [{"id": "s", "op": "sun_position", "inputs": {"latitude_deg": 13.75, "longitude_deg": 100.5, "time_zone_h": 7, "month": month, "day": day, "hour": 12}}]
            }))
            .unwrap();
            let err = evaluate(&doc, &default_registry()).unwrap_err().to_string();
            assert!(err.contains(needle), "{err}");
        }
    }

    #[test]
    fn weather_text_is_parsed_once_and_shared() {
        let epw = |lat: f64| {
            let spec = algo_core::ClearSkySpec {
                location: algo_core::Location::new(lat, 100.5, 7.0, 2.0).unwrap(),
                linke_turbidity: 3.0,
                monthly_mean_c: [28.0; 12],
                daily_range_c: 8.0,
                relative_humidity_pct: 70.0,
                wind_speed_m_s: 2.0,
            };
            algo_core::clear_sky_weather(&spec).unwrap().to_epw()
        };
        let text = epw(13.75);
        let a = super::parse_weather(&text).unwrap();
        let b = super::parse_weather(&text.clone()).unwrap();
        assert!(std::sync::Arc::ptr_eq(&a, &b));
        let c = super::parse_weather(&epw(14.0)).unwrap();
        assert!(!std::sync::Arc::ptr_eq(&a, &c));
        assert!((c.location.latitude_deg - 14.0).abs() < 1e-6);
    }
}
