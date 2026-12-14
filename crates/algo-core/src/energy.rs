//! Hourly building energy balance of one thermal zone with the simple hourly method of
//! ISO 13790 (the 5R1C resistance-capacitance network, Annex C), in the spirit of a quick
//! Honeybee study. It finds the ideal heating and cooling loads that hold the zone air between
//! two setpoints over a weather year.
//!
//! The zone is a closed triangle mesh in metres. Faces turned up more than 45° are roof, faces
//! turned down more than 45° are ground floor (losing heat to the ground at the year's mean air
//! temperature), all others are walls with windows as a share of their area. Solar gains enter
//! through the windows: beam (shaded by context and the zone itself), isotropic sky diffuse and
//! ground-reflected radiation on each wall's plane, times the window's solar heat gain
//! coefficient. Internal gains and the air change rate are constant over the year.

use glam::DVec3;

use crate::climate::{HOURS_PER_YEAR, Occluder, Weather, invalid, month_of_hour, sun_at_hour};
use crate::error::Result;
use crate::geometry::Mesh;

/// Thermal mass classes of ISO 13790 Table 12: (effective mass area per floor area,
/// internal heat capacity in J/K per m² floor area).
pub fn thermal_mass_class(name: &str) -> Result<(f64, f64)> {
    Ok(match name.trim().to_ascii_lowercase().replace([' ', '-'], "_").as_str() {
        "very_light" => (2.5, 80_000.0),
        "light" => (2.5, 110_000.0),
        "medium" => (2.5, 165_000.0),
        "heavy" => (3.0, 260_000.0),
        "very_heavy" => (3.5, 370_000.0),
        other => {
            return Err(invalid(format!(
                "thermal_mass must be very_light, light, medium, heavy or very_heavy, got '{other}'"
            )));
        }
    })
}

/// Envelope, use and setpoints of the zone.
#[derive(Debug, Clone, PartialEq)]
pub struct ZoneSpec {
    pub wall_u_w_m2k: f64,
    pub roof_u_w_m2k: f64,
    pub floor_u_w_m2k: f64,
    pub window_u_w_m2k: f64,
    pub window_shgc: f64,
    /// Window area as a share of each wall's area (0..0.95).
    pub window_to_wall: f64,
    /// Number of storeys: the floor area is this times the ground floor area.
    pub floors: usize,
    pub heating_setpoint_c: f64,
    pub cooling_setpoint_c: f64,
    /// People, lights and equipment, W per m² of floor area, all hours.
    pub internal_gains_w_m2: f64,
    /// Outdoor air changes per hour (infiltration plus ventilation).
    pub air_changes_per_hour: f64,
    /// ISO 13790 class name: very_light, light, medium, heavy, very_heavy.
    pub thermal_mass: String,
    pub ground_reflectance: f64,
}

/// Annual results.
#[derive(Debug, Clone, PartialEq)]
pub struct EnergyResult {
    pub floor_area_m2: f64,
    pub volume_m3: f64,
    pub wall_area_m2: f64,
    pub window_area_m2: f64,
    pub roof_area_m2: f64,
    pub ground_floor_area_m2: f64,
    /// Heat transfer coefficients in W/K: transmission (walls, roof, floor, windows) and ventilation.
    pub transmission_w_k: f64,
    pub ventilation_w_k: f64,
    pub heating_kwh: f64,
    pub cooling_kwh: f64,
    pub monthly_heating_kwh: [f64; 12],
    pub monthly_cooling_kwh: [f64; 12],
    pub peak_heating_w: f64,
    pub peak_cooling_w: f64,
    pub solar_gains_kwh: f64,
    pub internal_gains_kwh: f64,
    /// Zone air temperature at each hour, °C.
    pub air_temp_c: Vec<f64>,
    /// Operative temperature (0.3 air + 0.7 mean surface) at each hour, °C.
    pub operative_temp_c: Vec<f64>,
}

#[derive(Debug, Clone, Copy)]
struct Wall {
    center: DVec3,
    normal: DVec3,
    window_m2: f64,
}

/// The 5R1C network's constant conductances (W/K) and capacity.
#[derive(Debug, Clone, Copy)]
struct Network {
    h_ve: f64,
    h_tr_w: f64,
    h_tr_is: f64,
    h_tr_ms: f64,
    h_tr_em: f64,
    c_m: f64,
    a_m: f64,
    a_t: f64,
}

#[derive(Debug, Clone, Copy)]
struct State {
    theta_m: f64,
    theta_air: f64,
    theta_s: f64,
}

impl Network {
    /// One hour of ISO 13790 C.3 with heating (+) or cooling (-) power `phi_hc` into the air.
    /// `t_e` drives windows and supply air, `t_e_op` the opaque elements.
    fn step(&self, theta_m_prev: f64, t_e: f64, t_e_op: f64, phi_int: f64, phi_sol: f64, phi_hc: f64) -> State {
        let n = self;
        let t_sup = t_e;
        let phi_ia = 0.5 * phi_int;
        let gains = 0.5 * phi_int + phi_sol;
        let phi_m = n.a_m / n.a_t * gains;
        let phi_st = (1.0 - n.a_m / n.a_t - n.h_tr_w / (9.1 * n.a_t)) * gains;
        let h1 = 1.0 / (1.0 / n.h_ve + 1.0 / n.h_tr_is);
        let h2 = h1 + n.h_tr_w;
        let h3 = 1.0 / (1.0 / h2 + 1.0 / n.h_tr_ms);
        let phi_mtot = phi_m
            + n.h_tr_em * t_e_op
            + h3 * (phi_st + n.h_tr_w * t_e + h1 * ((phi_ia + phi_hc) / n.h_ve + t_sup)) / h2;
        let cap = n.c_m / 3600.0;
        let theta_m_t = (theta_m_prev * (cap - 0.5 * (h3 + n.h_tr_em)) + phi_mtot) / (cap + 0.5 * (h3 + n.h_tr_em));
        let theta_m = 0.5 * (theta_m_t + theta_m_prev);
        let theta_s = (n.h_tr_ms * theta_m + phi_st + n.h_tr_w * t_e + h1 * (t_sup + (phi_ia + phi_hc) / n.h_ve))
            / (n.h_tr_ms + n.h_tr_w + h1);
        let theta_air = (n.h_tr_is * theta_s + n.h_ve * t_sup + phi_ia + phi_hc) / (n.h_tr_is + n.h_ve);
        State { theta_m: theta_m_t, theta_air, theta_s }
    }
}

fn check(v: f64, lo: f64, hi: f64, label: &str) -> Result<f64> {
    if v.is_finite() && (lo..=hi).contains(&v) {
        Ok(v)
    } else {
        Err(invalid(format!("{label} must be in {lo}..{hi}, got {v}")))
    }
}

/// Simulate a full year (after one warm-up year) and return the ideal loads.
/// `zone` is in metres; `context` shades the windows (the zone itself always does).
pub fn simulate_zone(zone: &Mesh, context: &[&Mesh], weather: &Weather, spec: &ZoneSpec, north_deg: f64) -> Result<EnergyResult> {
    check(spec.wall_u_w_m2k, 0.01, 10.0, "wall_u_w_m2k")?;
    check(spec.roof_u_w_m2k, 0.01, 10.0, "roof_u_w_m2k")?;
    check(spec.floor_u_w_m2k, 0.0, 10.0, "floor_u_w_m2k")?;
    check(spec.window_u_w_m2k, 0.1, 10.0, "window_u_w_m2k")?;
    check(spec.window_shgc, 0.0, 1.0, "window_shgc")?;
    check(spec.window_to_wall, 0.0, 0.95, "window_to_wall")?;
    check(spec.heating_setpoint_c, -50.0, 50.0, "heating_setpoint_c")?;
    check(spec.cooling_setpoint_c, -50.0, 60.0, "cooling_setpoint_c")?;
    check(spec.internal_gains_w_m2, 0.0, 1000.0, "internal_gains_w_m2")?;
    check(spec.air_changes_per_hour, 0.01, 100.0, "air_changes_per_hour")?;
    check(spec.ground_reflectance, 0.0, 1.0, "ground_reflectance")?;
    if spec.heating_setpoint_c > spec.cooling_setpoint_c {
        return Err(invalid(format!(
            "heating_setpoint_c ({}) must not be above cooling_setpoint_c ({})",
            spec.heating_setpoint_c, spec.cooling_setpoint_c
        )));
    }
    if !(1..=200).contains(&spec.floors) {
        return Err(invalid(format!("floors must be 1..200, got {}", spec.floors)));
    }
    let (am_factor, cm_per_m2) = thermal_mass_class(&spec.thermal_mass)?;

    let stats = zone.stats();
    if !stats.is_watertight {
        return Err(invalid(format!(
            "the zone mesh must be closed (watertight with consistent faces): it has {} open edges, {} non-manifold edges and {} degenerate faces",
            stats.open_boundary_edges, stats.non_manifold_edges, stats.degenerate_faces
        )));
    }
    let v = zone.vertices();
    let signed_volume: f64 = zone
        .faces()
        .iter()
        .map(|&[a, b, c]| v[a as usize].dot(v[b as usize].cross(v[c as usize])) / 6.0)
        .sum();
    if signed_volume.abs() < 1e-6 {
        return Err(invalid("the zone mesh encloses no volume"));
    }
    // Normals point out when the signed volume is positive.
    let flip = if signed_volume < 0.0 { -1.0 } else { 1.0 };
    let volume = signed_volume.abs();

    let (mut wall_area, mut roof_area, mut ground_area) = (0.0, 0.0, 0.0);
    let mut walls = Vec::new();
    for &[a, b, c] in zone.faces() {
        let (pa, pb, pc) = (v[a as usize], v[b as usize], v[c as usize]);
        let cr = (pb - pa).cross(pc - pa) * flip;
        let area = 0.5 * cr.length();
        let n = cr.normalize();
        if n.z > std::f64::consts::FRAC_1_SQRT_2 {
            roof_area += area;
        } else if n.z < -std::f64::consts::FRAC_1_SQRT_2 {
            ground_area += area;
        } else {
            wall_area += area;
            walls.push(Wall {
                center: (pa + pb + pc) / 3.0,
                normal: n,
                window_m2: area * spec.window_to_wall,
            });
        }
    }
    if ground_area <= 0.0 {
        return Err(invalid("the zone mesh has no floor (faces turned down); a zone needs a ground floor"));
    }
    let floor_area = ground_area * spec.floors as f64;
    let window_area = wall_area * spec.window_to_wall;
    let h_opaque_air = spec.wall_u_w_m2k * (wall_area - window_area) + spec.roof_u_w_m2k * roof_area;
    let h_ground = spec.floor_u_w_m2k * ground_area;
    let h_tr_op = h_opaque_air + h_ground;
    let h_tr_w = spec.window_u_w_m2k * window_area;
    let h_ve = 1200.0 * spec.air_changes_per_hour * volume / 3600.0;
    let a_m = am_factor * floor_area;
    let a_t = 4.5 * floor_area;
    let h_tr_ms = 9.1 * a_m;
    if h_tr_op >= h_tr_ms {
        return Err(invalid(format!(
            "the opaque envelope conducts {h_tr_op:.0} W/K, more than the 5R1C model's mass coupling ({h_tr_ms:.0} W/K) allows; lower the U-values or use a heavier thermal_mass"
        )));
    }
    let net = Network {
        h_ve,
        h_tr_w,
        h_tr_is: 3.45 * a_t,
        h_tr_ms,
        h_tr_em: if h_tr_op > 0.0 { 1.0 / (1.0 / h_tr_op - 1.0 / h_tr_ms) } else { 0.0 },
        c_m: cm_per_m2 * floor_area,
        a_m,
        a_t,
    };

    // Hourly solar gains through the windows.
    let mut solar = vec![0.0; HOURS_PER_YEAR];
    if window_area > 0.0 && spec.window_shgc > 0.0 {
        let mut shade_meshes: Vec<&Mesh> = vec![zone];
        shade_meshes.extend_from_slice(context);
        let occ = Occluder::new(&shade_meshes, 1.0);
        let diag = stats.size.map_or(1.0, |s| DVec3::from_array(s).length());
        for (h, gain) in solar.iter_mut().enumerate() {
            let (ghi, dni, dhi) = (weather.ghi_wh_m2[h], weather.dni_wh_m2[h], weather.dhi_wh_m2[h]);
            if ghi <= 0.0 && dni <= 0.0 && dhi <= 0.0 {
                continue;
            }
            let sun = sun_at_hour(&weather.location, h, north_deg);
            let mut total = 0.0;
            for w in &walls {
                let cos_tilt = w.normal.z;
                let mut irr = dhi * (1.0 + cos_tilt) / 2.0 + spec.ground_reflectance * ghi * (1.0 - cos_tilt) / 2.0;
                let cos_inc = w.normal.dot(sun.to_sun);
                if sun.is_up() && dni > 0.0 && cos_inc > 0.0 && !occ.occluded(w.center + w.normal * diag * 1e-6, sun.to_sun) {
                    irr += dni * cos_inc;
                }
                total += irr * w.window_m2;
            }
            *gain = total * spec.window_shgc;
        }
    }

    let phi_int = spec.internal_gains_w_m2 * floor_area;
    let t_ground = weather.dry_bulb_c.iter().sum::<f64>() / HOURS_PER_YEAR as f64;
    let mut res = EnergyResult {
        floor_area_m2: floor_area,
        volume_m3: volume,
        wall_area_m2: wall_area,
        window_area_m2: window_area,
        roof_area_m2: roof_area,
        ground_floor_area_m2: ground_area,
        transmission_w_k: h_tr_op + h_tr_w,
        ventilation_w_k: h_ve,
        heating_kwh: 0.0,
        cooling_kwh: 0.0,
        monthly_heating_kwh: [0.0; 12],
        monthly_cooling_kwh: [0.0; 12],
        peak_heating_w: 0.0,
        peak_cooling_w: 0.0,
        solar_gains_kwh: solar.iter().sum::<f64>() / 1000.0,
        internal_gains_kwh: phi_int * HOURS_PER_YEAR as f64 / 1000.0,
        air_temp_c: Vec::with_capacity(HOURS_PER_YEAR),
        operative_temp_c: Vec::with_capacity(HOURS_PER_YEAR),
    };

    let (heat_set, cool_set) = (spec.heating_setpoint_c, spec.cooling_setpoint_c);
    let phi_10 = 10.0 * floor_area;
    let mut theta_m = 0.5 * (heat_set + cool_set);
    for pass in 0..2 {
        for (h, &phi_sol) in solar.iter().enumerate() {
            let t_e = weather.dry_bulb_c[h];
            let t_e_op = if h_tr_op > 0.0 { (h_opaque_air * t_e + h_ground * t_ground) / h_tr_op } else { t_e };
            let free = net.step(theta_m, t_e, t_e_op, phi_int, phi_sol, 0.0);
            let (state, phi) = if free.theta_air < heat_set || free.theta_air > cool_set {
                let set = if free.theta_air < heat_set { heat_set } else { cool_set };
                let probe = net.step(theta_m, t_e, t_e_op, phi_int, phi_sol, phi_10);
                let phi = phi_10 * (set - free.theta_air) / (probe.theta_air - free.theta_air);
                (net.step(theta_m, t_e, t_e_op, phi_int, phi_sol, phi), phi)
            } else {
                (free, 0.0)
            };
            theta_m = state.theta_m;
            if pass == 1 {
                let m = month_of_hour(h) - 1;
                if phi > 0.0 {
                    res.heating_kwh += phi / 1000.0;
                    res.monthly_heating_kwh[m] += phi / 1000.0;
                    res.peak_heating_w = res.peak_heating_w.max(phi);
                } else if phi < 0.0 {
                    res.cooling_kwh -= phi / 1000.0;
                    res.monthly_cooling_kwh[m] -= phi / 1000.0;
                    res.peak_cooling_w = res.peak_cooling_w.max(-phi);
                }
                res.air_temp_c.push(state.theta_air);
                res.operative_temp_c.push(0.3 * state.theta_air + 0.7 * state.theta_s);
            }
        }
    }
    Ok(res)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::climate::{ClearSkySpec, Location, clear_sky_weather};

    fn spec() -> ZoneSpec {
        ZoneSpec {
            wall_u_w_m2k: 0.3,
            roof_u_w_m2k: 0.2,
            floor_u_w_m2k: 0.3,
            window_u_w_m2k: 1.4,
            window_shgc: 0.4,
            window_to_wall: 0.3,
            floors: 1,
            heating_setpoint_c: 20.0,
            cooling_setpoint_c: 26.0,
            internal_gains_w_m2: 5.0,
            air_changes_per_hour: 0.5,
            thermal_mass: "medium".into(),
            ground_reflectance: 0.2,
        }
    }

    fn weather(monthly: [f64; 12], range: f64) -> Weather {
        clear_sky_weather(&ClearSkySpec {
            location: Location::new(50.0, 8.0, 1.0, 100.0).unwrap(),
            linke_turbidity: 3.0,
            monthly_mean_c: monthly,
            daily_range_c: range,
            relative_humidity_pct: 70.0,
            wind_speed_m_s: 3.0,
        })
        .unwrap()
    }

    fn zone() -> Mesh {
        Mesh::box_centered(DVec3::new(0.0, 0.0, 1.5), DVec3::new(10.0, 8.0, 3.0)).unwrap()
    }

    #[test]
    fn steady_state_heating_matches_the_network() {
        // Constant 0 °C outside, no sun, no internal gains: the load is the network's
        // steady-state loss with the air at the heating setpoint.
        let mut w = weather([0.0; 12], 0.0);
        w.ghi_wh_m2.iter_mut().for_each(|x| *x = 0.0);
        w.dni_wh_m2.iter_mut().for_each(|x| *x = 0.0);
        w.dhi_wh_m2.iter_mut().for_each(|x| *x = 0.0);
        let s = ZoneSpec { internal_gains_w_m2: 0.0, floor_u_w_m2k: 0.0, ..spec() };
        let r = simulate_zone(&zone(), &[], &w, &s, 0.0).unwrap();
        assert!((r.floor_area_m2 - 80.0).abs() < 1e-9);
        assert!((r.volume_m3 - 240.0).abs() < 1e-9);
        assert!((r.wall_area_m2 - 108.0).abs() < 1e-9);
        assert!((r.window_area_m2 - 32.4).abs() < 1e-9);
        let a_f = 80.0;
        let h_tr_is = 3.45 * 4.5 * a_f;
        let h_op = 0.3 * (108.0 - 32.4) + 0.2 * 80.0;
        let h_w = 1.4 * 32.4;
        let h_ve = 1200.0 * 0.5 * 240.0 / 3600.0;
        // Air -> surface node -> (windows || opaque via mass) in series with h_tr_is.
        let h_envelope = 1.0 / (1.0 / h_tr_is + 1.0 / (h_w + h_op));
        let expected_w = (h_ve + h_envelope) * 20.0;
        assert!((r.peak_heating_w - expected_w).abs() / expected_w < 1e-6, "{} vs {expected_w}", r.peak_heating_w);
        assert!((r.heating_kwh - expected_w * 8760.0 / 1000.0).abs() / r.heating_kwh < 1e-6);
        assert_eq!(r.cooling_kwh, 0.0);
        assert!(r.air_temp_c.iter().all(|t| (t - 20.0).abs() < 1e-9));
    }

    #[test]
    fn hot_climate_cools_and_free_runs_between_setpoints() {
        let hot = weather([30.0; 12], 8.0);
        let r = simulate_zone(&zone(), &[], &hot, &spec(), 0.0).unwrap();
        assert!(r.cooling_kwh > 1000.0, "{}", r.cooling_kwh);
        assert!(r.heating_kwh < 1.0);
        assert!(r.solar_gains_kwh > 0.0);
        let mild = weather([23.0; 12], 2.0);
        let m = simulate_zone(&zone(), &[], &mild, &ZoneSpec { internal_gains_w_m2: 0.0, window_shgc: 0.0, ..spec() }, 0.0).unwrap();
        assert!(m.heating_kwh + m.cooling_kwh < 1.0, "{} {}", m.heating_kwh, m.cooling_kwh);
        // Monthly sums add up to the year.
        let sum: f64 = r.monthly_cooling_kwh.iter().sum();
        assert!((sum - r.cooling_kwh).abs() < 1e-6);
    }

    #[test]
    fn more_glass_and_less_insulation_cost_more() {
        let cold = weather([-2.0, 0.0, 4.0, 9.0, 13.0, 17.0, 19.0, 18.0, 15.0, 10.0, 5.0, 1.0], 8.0);
        let base = simulate_zone(&zone(), &[], &cold, &spec(), 0.0).unwrap();
        let leaky = simulate_zone(&zone(), &[], &cold, &ZoneSpec { wall_u_w_m2k: 1.5, ..spec() }, 0.0).unwrap();
        assert!(leaky.heating_kwh > base.heating_kwh * 1.3);
        let heavy = simulate_zone(&zone(), &[], &cold, &ZoneSpec { thermal_mass: "very heavy".into(), ..spec() }, 0.0).unwrap();
        assert!(heavy.heating_kwh <= base.heating_kwh * 1.02);
        // A context block shading the south windows lowers solar gains.
        let wall = Mesh::box_centered(DVec3::new(0.0, -9.0, 5.0), DVec3::new(30.0, 1.0, 10.0)).unwrap();
        let shaded = simulate_zone(&zone(), &[&wall], &cold, &spec(), 0.0).unwrap();
        assert!(shaded.solar_gains_kwh < base.solar_gains_kwh * 0.9);
        // Inverted faces give the same answer.
        let v = zone();
        let flipped = Mesh::new(v.vertices().to_vec(), v.faces().iter().map(|&[a, b, c]| [a, c, b]).collect()).unwrap();
        let f = simulate_zone(&flipped, &[], &cold, &spec(), 0.0).unwrap();
        assert!((f.heating_kwh - base.heating_kwh).abs() < 1e-6);
    }

    #[test]
    fn rejects_bad_input() {
        let w = weather([10.0; 12], 5.0);
        let open = Mesh::plane(DVec3::ZERO, 5.0, 5.0, 1, 1).unwrap();
        assert!(simulate_zone(&open, &[], &w, &spec(), 0.0).unwrap_err().to_string().contains("closed"));
        let bad = ZoneSpec { heating_setpoint_c: 27.0, ..spec() };
        assert!(simulate_zone(&zone(), &[], &w, &bad, 0.0).is_err());
        let bad = ZoneSpec { thermal_mass: "concrete".into(), ..spec() };
        assert!(simulate_zone(&zone(), &[], &w, &bad, 0.0).is_err());
        let bad = ZoneSpec { air_changes_per_hour: 0.0, ..spec() };
        assert!(simulate_zone(&zone(), &[], &w, &bad, 0.0).is_err());
    }
}
