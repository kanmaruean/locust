//! The worst of several results for the same frame.

use glam::DVec3;

use super::FrameResult;

/// Two values closer than this, as a fraction, count as equal, so that e.g. wind from either side
/// of a symmetric frame names the first one on every platform.
const TIE: f64 = 1e-9;

/// The worst of several results of [`super::analyze_frame_sets`].
///
/// Every value is the largest in magnitude over the results, with its sign, each on its own: a
/// member's axial force and its moment can come from different results.
#[derive(Debug, Clone)]
pub struct FrameEnvelope {
    /// For each member, the index of the result with its largest utilisation.
    pub governing: Vec<usize>,
    /// Index of the result with the largest displacement.
    pub most_displaced: usize,
    pub max_displacement_m: f64,
    pub max_moment_nm: f64,
    pub axial_n: Vec<f64>,
    pub shear_y_n: Vec<f64>,
    pub shear_z_n: Vec<f64>,
    pub torsion_nm: Vec<f64>,
    pub moment_y_nm: Vec<f64>,
    pub moment_z_nm: Vec<f64>,
    pub stress_pa: Vec<f64>,
    pub utilization: Vec<f64>,
    /// Per node: the largest displacement and the largest rotation.
    pub displacements: Vec<DVec3>,
    pub rotations: Vec<DVec3>,
    /// Per support: the largest reaction force and the largest reaction moment.
    pub reactions_n: Vec<DVec3>,
    pub reaction_moments_nm: Vec<DVec3>,
}

/// Index of the largest of `sizes`, the first one of a tie.
fn largest(sizes: impl Iterator<Item = f64>) -> usize {
    let mut best = (0, 0.0);
    for (i, size) in sizes.enumerate() {
        if size > best.1 * (1.0 + TIE) {
            best = (i, size);
        }
    }
    best.0
}

impl FrameEnvelope {
    /// # Panics
    /// When `results` is empty.
    pub fn of(results: &[&FrameResult]) -> Self {
        // For each member, node or support, the largest value of `list` over the results.
        let numbers = |list: fn(&FrameResult) -> &Vec<f64>| -> Vec<f64> {
            (0..list(results[0]).len())
                .map(|i| list(results[largest(results.iter().map(|r| list(r)[i].abs()))])[i])
                .collect()
        };
        let vectors = |list: fn(&FrameResult) -> &Vec<DVec3>| -> Vec<DVec3> {
            (0..list(results[0]).len())
                .map(|i| list(results[largest(results.iter().map(|r| list(r)[i].length()))])[i])
                .collect()
        };
        let displaced: Vec<f64> = results.iter().map(|r| r.max_displacement_m()).collect();
        let most_displaced = largest(displaced.iter().copied());
        Self {
            governing: (0..results[0].members.len())
                .map(|mi| largest(results.iter().map(|r| r.utilization[mi])))
                .collect(),
            most_displaced,
            max_displacement_m: displaced[most_displaced],
            max_moment_nm: results
                .iter()
                .map(|r| r.max_moment_nm())
                .fold(0.0, f64::max),
            axial_n: numbers(|r| &r.axial_n),
            shear_y_n: numbers(|r| &r.shear_y_n),
            shear_z_n: numbers(|r| &r.shear_z_n),
            torsion_nm: numbers(|r| &r.torsion_nm),
            moment_y_nm: numbers(|r| &r.moment_y_nm),
            moment_z_nm: numbers(|r| &r.moment_z_nm),
            stress_pa: numbers(|r| &r.stress_pa),
            utilization: numbers(|r| &r.utilization),
            displacements: vectors(|r| &r.displacements),
            rotations: vectors(|r| &r.rotations),
            reactions_n: vectors(|r| &r.reactions_n),
            reaction_moments_nm: vectors(|r| &r.reaction_moments_nm),
        }
    }

    pub fn max_utilization(&self) -> f64 {
        self.utilization.iter().copied().fold(0.0, f64::max)
    }
}
