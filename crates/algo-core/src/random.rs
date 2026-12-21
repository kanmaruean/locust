//! Seeded random numbers that come out the same on every run and on every platform.
//!
//! Everything here is built from integer arithmetic, IEEE-exact `+ - * /` and `sqrt`, never from
//! `sin`, `cos`, `ln` or `exp` (whose last digit can differ between platforms' maths libraries),
//! so the same seed always gives the same values, bit for bit.

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::Mesh;

/// SplitMix64: small, fast and the same on every platform.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed ^ 0x9E37_79B9_7F4A_7C15)
    }

    /// A generator for `seed` on its own `stream`, so two operators given the same seed (say
    /// `random_numbers` and `random_points`) don't draw the same sequence.
    pub fn seeded(seed: i64, stream: &str) -> Self {
        // FNV-1a over the stream name.
        let mut h: u64 = 0xCBF2_9CE4_8422_2325;
        for b in stream.bytes() {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0000_0100_0000_01B3);
        }
        Self::new((seed as u64) ^ h)
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in [0, 1).
    pub fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }

    /// Uniform whole number in `0..n` without bias (`n` > 0).
    pub fn below(&mut self, n: u64) -> u64 {
        debug_assert!(n > 0);
        // Lemire's multiply-and-reject.
        let threshold = n.wrapping_neg() % n;
        loop {
            let m = u128::from(self.next_u64()) * u128::from(n);
            if (m as u64) >= threshold {
                return (m >> 64) as u64;
            }
        }
    }

    /// Uniform in the box with corners `lo` and `hi`.
    pub fn in_box(&mut self, lo: DVec3, hi: DVec3) -> DVec3 {
        let r = DVec3::new(self.next_f64(), self.next_f64(), self.next_f64());
        lo + (hi - lo) * r
    }

    /// Uniform inside the ball of radius 1 (rejection from the cube around it).
    pub fn in_unit_ball(&mut self) -> DVec3 {
        loop {
            let p = self.in_box(DVec3::splat(-1.0), DVec3::ONE);
            if p.length_squared() <= 1.0 {
                return p;
            }
        }
    }

    /// Uniform direction: a unit vector (a point in the ball pushed out to its surface).
    pub fn unit_vector(&mut self) -> DVec3 {
        loop {
            let p = self.in_unit_ball();
            let l2 = p.length_squared();
            if l2 > 1e-6 {
                return p / l2.sqrt();
            }
        }
    }

    /// Fisher-Yates shuffle in place.
    pub fn shuffle<T>(&mut self, items: &mut [T]) {
        for i in (1..items.len()).rev() {
            let j = self.below(i as u64 + 1) as usize;
            items.swap(i, j);
        }
    }
}

/// `count` random points on the surface of `mesh`, spread evenly by area (a face twice as big
/// gets twice as many points on average), each with the normal of the face it lies on.
pub fn populate_mesh(mesh: &Mesh, count: usize, seed: i64) -> Result<(Vec<DVec3>, Vec<DVec3>)> {
    let verts = mesh.vertices();
    let mut cumulative = Vec::with_capacity(mesh.faces().len());
    let mut total = 0.0;
    for f in mesh.faces() {
        let [a, b, c] = f.map(|i| verts[i as usize]);
        total += 0.5 * (b - a).cross(c - a).length();
        cumulative.push(total);
    }
    if count == 0 {
        return Ok((Vec::new(), Vec::new()));
    }
    if !total.is_finite() || total <= 0.0 {
        return Err(CoreError::InvalidParameter(
            "populate_mesh needs a mesh with some surface area".into(),
        ));
    }
    let mut rng = Rng::seeded(seed, "populate_mesh");
    let mut points = Vec::with_capacity(count);
    let mut normals = Vec::with_capacity(count);
    for _ in 0..count {
        let target = rng.next_f64() * total;
        // First face whose running area passes the target; zero-area faces are never picked.
        let k = cumulative.partition_point(|&s| s <= target).min(cumulative.len() - 1);
        let [a, b, c] = mesh.faces()[k].map(|i| verts[i as usize]);
        let (mut u, mut v) = (rng.next_f64(), rng.next_f64());
        if u + v > 1.0 {
            u = 1.0 - u;
            v = 1.0 - v;
        }
        points.push(a + (b - a) * u + (c - a) * v);
        normals.push((b - a).cross(c - a).normalize_or_zero());
    }
    Ok((points, normals))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn same_seed_same_stream() {
        let mut a = Rng::seeded(7, "x");
        let mut b = Rng::seeded(7, "x");
        let mut c = Rng::seeded(7, "y");
        let va: Vec<u64> = (0..5).map(|_| a.next_u64()).collect();
        let vb: Vec<u64> = (0..5).map(|_| b.next_u64()).collect();
        let vc: Vec<u64> = (0..5).map(|_| c.next_u64()).collect();
        assert_eq!(va, vb);
        assert_ne!(va, vc);
    }

    #[test]
    fn known_values_do_not_drift() {
        // Pinned so a change to the generator (which would change every seeded design) is noticed.
        let mut r = Rng::new(1);
        assert_eq!(r.next_u64(), 0xe99f_f867_dbf6_82c9);
    }

    #[test]
    fn below_is_in_range_and_covers_it() {
        let mut r = Rng::new(3);
        let mut seen = [0usize; 6];
        for _ in 0..6000 {
            seen[r.below(6) as usize] += 1;
        }
        assert!(seen.iter().all(|&n| (800..1200).contains(&n)), "{seen:?}");
    }

    #[test]
    fn unit_vectors_and_ball() {
        let mut r = Rng::new(5);
        let mut mean = DVec3::ZERO;
        for _ in 0..4000 {
            let v = r.unit_vector();
            assert!((v.length() - 1.0).abs() < 1e-12);
            mean += v;
            assert!(r.in_unit_ball().length() <= 1.0);
        }
        assert!((mean / 4000.0).length() < 0.05);
    }

    #[test]
    fn shuffle_is_a_permutation() {
        let mut r = Rng::new(9);
        let mut v: Vec<u32> = (0..50).collect();
        r.shuffle(&mut v);
        let mut sorted = v.clone();
        sorted.sort();
        assert_eq!(sorted, (0..50).collect::<Vec<_>>());
        assert_ne!(v, sorted);
    }

    #[test]
    fn mesh_points_lie_on_faces_by_area() {
        // Two triangles in z = 0: the big one (area 2) should get about 4x the small one's (0.5).
        let mesh = Mesh::new(
            vec![
                DVec3::ZERO,
                DVec3::new(2.0, 0.0, 0.0),
                DVec3::new(0.0, 2.0, 0.0),
                DVec3::new(10.0, 0.0, 0.0),
                DVec3::new(11.0, 0.0, 0.0),
                DVec3::new(10.0, 1.0, 0.0),
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        )
        .unwrap();
        let (pts, normals) = populate_mesh(&mesh, 5000, 1).unwrap();
        let big = pts.iter().filter(|p| p.x < 5.0).count();
        assert!((3800..4200).contains(&big), "{big}");
        for (p, n) in pts.iter().zip(&normals) {
            assert_eq!(p.z, 0.0);
            assert_eq!(*n, DVec3::Z);
            if p.x < 5.0 {
                assert!(p.x >= 0.0 && p.y >= 0.0 && p.x + p.y <= 2.0 + 1e-12);
            } else {
                assert!(p.x >= 10.0 && p.y >= 0.0 && (p.x - 10.0) + p.y <= 1.0 + 1e-12);
            }
        }
        assert_eq!(populate_mesh(&mesh, 5000, 1).unwrap().0, pts);
    }
}
