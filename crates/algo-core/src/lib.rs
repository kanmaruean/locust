pub mod brep;
pub mod csg;
pub mod error;
pub mod export;
pub mod fea;
pub mod geometry;
pub mod multipipe;
pub mod physics;
pub mod render;
pub mod tree;
pub mod value;

pub use brep::{Brep, BrepStats, write_step};
pub use csg::CsgOp;
pub use error::{CoreError, Result};
pub use fea::{
    TrussInput, TrussResult, TrussSection, analyze_truss, member_mesh, utilization_color,
};
pub use geometry::{BBox, Mesh, MeshStats, Polyline};
pub use multipipe::{
    SpaceTrussFrame, SpaceTrussSpec, color_mesh_by_curves, multipipe, multipipe_radii,
    space_truss_dish,
};
pub use physics::{EdgeGoals, FormCurve, FormFindInput, FormFindResult, FormMesh, Spring, DEFAULT_WORK_BUDGET, form_find, mesh_boundary_points};
pub use render::{CameraView, RenderOptions, render_mesh_png};
pub use tree::{DataPath, DataTree, zip_longest};
pub use value::{Value, ValueType};
