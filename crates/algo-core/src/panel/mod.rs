//! Surface panelling: divide a surface into a grid of points with normals (`surface.rs`, with the
//! flattening of mesh and B-Rep surfaces in `flatten.rs`), cut the grid into panels
//! (`panels.rs`), and place a part in every cell (`place.rs`).

mod flatten;
mod panels;
mod place;
mod surface;
#[cfg(test)]
mod tests;

use glam::DVec3;

pub use panels::{Panel, PanelPattern, PanelSpec, make_panels};
pub use place::{CellBox, Cells, Placement};
pub use surface::{GridSpec, grid_from_brep, grid_from_curves, grid_from_mesh};

use crate::error::{CoreError, Result};

pub(crate) fn bad(msg: impl Into<String>) -> CoreError {
    CoreError::InvalidParameter(msg.into())
}

/// Points on a surface in rows: `rows[j][i]` is point `i` along u in row `j` along v. u, v and
/// the surface's normal are right-handed. On a surface that is closed around u, every row ends on
/// the point it started from.
#[derive(Debug, Clone, PartialEq)]
pub struct PointGrid {
    pub rows: Vec<Vec<DVec3>>,
    /// Cells along u and v.
    pub nu: usize,
    pub nv: usize,
    pub closed: bool,
    /// The grid's overall size, for tolerances.
    pub size: f64,
}

impl PointGrid {
    /// Check rows of points and read them as a grid.
    pub fn new(rows: Vec<Vec<DVec3>>) -> Result<Self> {
        if rows.len() < 2 || rows[0].len() < 2 {
            return Err(bad(
                "the grid needs at least 2 rows of 2 points, one row per branch, as `surface_grid.points` gives them \
                 (a flattened list has lost its rows)",
            ));
        }
        let n = rows[0].len();
        if let Some(j) = rows.iter().position(|r| r.len() != n) {
            return Err(bad(format!(
                "every row of the grid needs the same number of points: row 0 has {n}, row {j} has {}",
                rows[j].len()
            )));
        }
        if rows.iter().flatten().any(|p| !p.is_finite()) {
            return Err(CoreError::NonFiniteCoordinate { context: "grid point" });
        }
        let mut lo = rows[0][0];
        let mut hi = lo;
        for &p in rows.iter().flatten() {
            lo = lo.min(p);
            hi = hi.max(p);
        }
        let size = (hi - lo).length();
        if size <= 0.0 {
            return Err(bad("every point of the grid is the same point"));
        }
        let closed = n >= 4 && rows.iter().all(|r| r[0].distance(r[n - 1]) <= 1e-9 * size);
        Ok(Self { nu: n - 1, nv: rows.len() - 1, rows, closed, size })
    }

    pub fn point(&self, i: usize, j: usize) -> DVec3 {
        self.rows[j][i]
    }

    /// The corners of cell `(i, j)`, counterclockwise around the normal from its low-u, low-v corner.
    pub fn cell(&self, i: usize, j: usize) -> [DVec3; 4] {
        [self.point(i, j), self.point(i + 1, j), self.point(i + 1, j + 1), self.point(i, j + 1)]
    }

    /// A cell's normal (from its diagonals), zero if the cell has no area.
    pub fn cell_normal(&self, i: usize, j: usize) -> DVec3 {
        let [a, b, c, d] = self.cell(i, j);
        (c - a).cross(d - b).normalize_or_zero()
    }

    /// Normals at the grid's points, averaged from the cells around each.
    pub fn point_normals(&self) -> Vec<Vec<DVec3>> {
        let mut sums = vec![vec![DVec3::ZERO; self.nu + 1]; self.nv + 1];
        for j in 0..self.nv {
            for i in 0..self.nu {
                let n = self.cell_normal(i, j);
                for (a, b) in [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)] {
                    sums[b][a] += n;
                }
            }
        }
        for row in &mut sums {
            if self.closed {
                let both = row[0] + row[self.nu];
                row[0] = both;
                row[self.nu] = both;
            }
            for n in row.iter_mut() {
                *n = n.normalize_or_zero();
            }
        }
        sums
    }
}

/// A divided surface: its grid of points and the surface's normal at each.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceGrid {
    pub grid: PointGrid,
    pub normals: Vec<Vec<DVec3>>,
    /// For each cell, row by row, whether its middle is on the surface and not over a filled hole.
    pub on_surface: Vec<bool>,
}
