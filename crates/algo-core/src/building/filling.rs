//! Doors and windows: what stands in a wall's openings.
//!
//! A [`Filling`] says what it is; its size is its opening's. [`Filling::body`] works out the
//! frame, the leaves and the glass once, and both the mesh and the IFC file are made from that.

use glam::{DVec2, DVec3};

use super::MaterialKind;
use super::wall::WallBody;

// Sizes in metres.
const DOOR_FRAME_WIDTH: f64 = 0.050;
const DOOR_FRAME_DEPTH: f64 = 0.100;
const LEAF_THICKNESS: f64 = 0.040;
/// How far a leaf stands back from the frame's front. They have one colour, so without this step
/// they look like one board; much less than this doesn't show in a picture of a whole wall.
const LEAF_SETBACK: f64 = 0.020;
/// Room between two leaves.
const LEAF_PLAY: f64 = 0.003;
const WINDOW_FRAME_WIDTH: f64 = 0.060;
const WINDOW_FRAME_DEPTH: f64 = 0.070;
const GLASS_THICKNESS: f64 = 0.020;
/// Openings lower than this, or narrower per leaf or pane, get thinner frames, with less setback
/// and play.
const FULL_SIZE: f64 = 0.300;

/// The side of a wall a door opens to, looking along the wall's line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpensTo {
    Left,
    Right,
}

impl OpensTo {
    pub fn from_name(name: &str) -> Option<Self> {
        match name.trim().to_ascii_lowercase().as_str() {
            "left" => Some(Self::Left),
            "right" => Some(Self::Right),
            _ => None,
        }
    }
}

/// A door's leaves by their hinges, as seen by someone pushing the door open. IFC names the sides
/// the same way.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DoorLeaves {
    HingedLeft,
    HingedRight,
    Double,
}

/// Panes side by side.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WindowPanes {
    One,
    Two,
    Three,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FillingKind {
    Door { leaves: DoorLeaves, opens_to: OpensTo },
    Window { panes: WindowPanes },
}

/// A door or window in an opening.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Filling {
    pub kind: FillingKind,
    /// What the frame and a door's leaves are made of.
    pub frame: MaterialKind,
}

/// What a designer says stands in an opening.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpeningKind {
    /// Nothing: a hole.
    Empty,
    /// A door when the opening starts at the wall's foot, a window otherwise.
    Auto,
    Door(DoorLeaves),
    Window(WindowPanes),
}

impl OpeningKind {
    pub const WORDS: [(&'static str, Self); 9] = [
        ("opening", Self::Empty),
        ("auto", Self::Auto),
        ("door", Self::Door(DoorLeaves::HingedLeft)),
        ("door_left", Self::Door(DoorLeaves::HingedLeft)),
        ("door_right", Self::Door(DoorLeaves::HingedRight)),
        ("door_double", Self::Door(DoorLeaves::Double)),
        ("window", Self::Window(WindowPanes::One)),
        ("window_2_panes", Self::Window(WindowPanes::Two)),
        ("window_3_panes", Self::Window(WindowPanes::Three)),
    ];

    pub fn from_name(name: &str) -> Option<Self> {
        Self::WORDS.into_iter().find(|(word, _)| word.eq_ignore_ascii_case(name.trim())).map(|(_, kind)| kind)
    }

    /// What to put in an opening. `at_foot` says whether it starts at the wall's foot.
    pub fn filling(self, at_foot: bool, opens_to: OpensTo, frame: MaterialKind) -> Option<Filling> {
        let kind = match self {
            Self::Empty => return None,
            Self::Auto if at_foot => FillingKind::Door { leaves: DoorLeaves::HingedLeft, opens_to },
            Self::Auto => FillingKind::Window { panes: WindowPanes::One },
            Self::Door(leaves) => FillingKind::Door { leaves, opens_to },
            Self::Window(panes) => FillingKind::Window { panes },
        };
        Some(Filling { kind, frame })
    }
}

/// A flat upright board with rectangles cut through it, in metres in its door's or window's axes.
#[derive(Debug, Clone, PartialEq)]
pub struct FillingPart {
    /// From and to along each axis.
    pub x: [f64; 2],
    pub y: [f64; 2],
    pub z: [f64; 2],
    /// x from and to, z from and to. One that starts at the bottom leaves the board open there.
    pub holes: Vec<[[f64; 2]; 2]>,
}

impl FillingPart {
    /// The board seen from the front, as x and z: its outline, then the holes inside it.
    pub fn outlines(&self) -> Vec<Vec<DVec2>> {
        let [x, z] = [self.x, self.z];
        let (open, closed): (Vec<[[f64; 2]; 2]>, Vec<_>) = self.holes.iter().partition(|h| h[1][0] <= z[0]);
        let mut outline = vec![DVec2::new(x[0], z[0])];
        for [hx, hz] in open {
            outline.extend([(hx[0], z[0]), (hx[0], hz[1]), (hx[1], hz[1]), (hx[1], z[0])].map(DVec2::from));
        }
        outline.extend([(x[1], z[0]), (x[1], z[1]), (x[0], z[1])].map(DVec2::from));
        let ring = |[x, z]: [[f64; 2]; 2]| [(x[0], z[0]), (x[1], z[0]), (x[1], z[1]), (x[0], z[1])].map(DVec2::from).to_vec();
        std::iter::once(outline).chain(closed.into_iter().map(ring)).collect()
    }

    /// Closed mesh. A board with holes is a wall with openings, only smaller.
    fn mesh(&self) -> (Vec<DVec3>, Vec<[u32; 3]>) {
        let [foot, top] = self.z;
        let board = WallBody {
            faces: self.y,
            start: [self.x[0]; 2],
            end: [self.x[1]; 2],
            height: top - foot,
            holes: self.holes.iter().map(|&[x, z]| [x, z.map(|z| z - foot)]).collect(),
        };
        let (mut vertices, faces) = board.mesh();
        vertices.iter_mut().for_each(|v| v.z += foot);
        (vertices, faces)
    }
}

/// The solids of a door or window, in metres in its own axes: from the lower left corner of its
/// opening, x across it, y through the wall the way a door opens, z up.
#[derive(Debug, Clone, PartialEq)]
pub struct FillingBody {
    /// Where those axes start, in the wall's.
    pub origin: DVec3,
    /// Whether x and y run against the wall's.
    pub turned: bool,
    /// Width and height of the opening.
    pub size: [f64; 2],
    pub frame: FillingPart,
    /// A door's leaves or a window's panes, from left to right.
    pub panels: Vec<FillingPart>,
}

impl FillingBody {
    /// Every part's mesh in the wall's axes with its material, the frame first.
    #[allow(clippy::type_complexity)]
    pub(super) fn meshes(&self, filling: &Filling) -> Vec<((Vec<DVec3>, Vec<[u32; 3]>), MaterialKind)> {
        let along = if self.turned { -1.0 } else { 1.0 };
        let placed = |part: &FillingPart| {
            let (mut vertices, faces) = part.mesh();
            for v in &mut vertices {
                *v = self.origin + DVec3::new(along * v.x, along * v.y, v.z);
            }
            (vertices, faces)
        };
        let panels = self.panels.iter().map(|p| (placed(p), filling.panel_material()));
        std::iter::once((placed(&self.frame), filling.frame)).chain(panels).collect()
    }
}

impl Filling {
    pub fn is_door(&self) -> bool {
        matches!(self.kind, FillingKind::Door { .. })
    }

    /// What the leaves or panes are made of.
    pub fn panel_material(&self) -> MaterialKind {
        if self.is_door() { self.frame } else { MaterialKind::Glass }
    }

    /// The door or window for a hole (x and z from and to) in a wall with these faces (y of the
    /// right and the left one), all in metres in the wall's axes.
    pub fn body(&self, [x, z]: [[f64; 2]; 2], faces: [f64; 2]) -> FillingBody {
        let size = [x[1] - x[0], z[1] - z[0]];
        let thickness = faces[1] - faces[0];
        let count = match self.kind {
            FillingKind::Door { leaves: DoorLeaves::Double, .. } | FillingKind::Window { panes: WindowPanes::Two } => 2,
            FillingKind::Window { panes: WindowPanes::Three } => 3,
            _ => 1,
        };
        let scale = (size[0] / count as f64).min(size[1]).min(FULL_SIZE) / FULL_SIZE;
        // `count` equal boards from one edge to the other, with `room` between them.
        let row = |[from, to]: [f64; 2], room: f64| {
            let width = (to - from - (count - 1) as f64 * room) / count as f64;
            (0..count).map(move |i| from + i as f64 * (width + room)).map(move |x| [x, x + width])
        };
        let board = |x, y, z, holes| FillingPart { x, y, z, holes };
        // The frame fills the opening.
        let outer = |y, holes| board([0.0, size[0]], y, [0.0, size[1]], holes);
        let (frame, panels) = match self.kind {
            FillingKind::Door { .. } => {
                let (bar, depth) = (DOOR_FRAME_WIDTH * scale, DOOR_FRAME_DEPTH.min(thickness));
                let clear = [[bar, size[0] - bar], [0.0, size[1] - bar]];
                // The frame is flush with the face the door opens to.
                let front = thickness - (LEAF_SETBACK * scale).min(depth / 4.0);
                let leaf = [front - LEAF_THICKNESS.min(depth / 2.0), front];
                let leaves = row(clear[0], LEAF_PLAY * scale).map(|x| board(x, leaf, clear[1], Vec::new()));
                (outer([thickness - depth, thickness], vec![clear]), leaves.collect())
            }
            FillingKind::Window { .. } => {
                let (bar, depth) = (WINDOW_FRAME_WIDTH * scale, WINDOW_FRAME_DEPTH.min(thickness));
                let middle = |t: f64| [0.5 * (thickness - t), 0.5 * (thickness + t)];
                let panes: Vec<_> = row([bar, size[0] - bar], bar).map(|x| [x, [bar, size[1] - bar]]).collect();
                let glass = middle(GLASS_THICKNESS.min(depth / 3.0));
                (outer(middle(depth), panes.clone()), panes.into_iter().map(|[x, z]| board(x, glass, z, Vec::new())).collect())
            }
        };
        let turned = matches!(self.kind, FillingKind::Door { opens_to: OpensTo::Right, .. });
        let origin = if turned { DVec3::new(x[1], faces[1], z[0]) } else { DVec3::new(x[0], faces[0], z[0]) };
        FillingBody { origin, turned, size, frame, panels }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::building::{Building, Material, Wall, WallOpening, WallSide};
    use crate::geometry::Mesh;

    const DOOR: FillingKind = FillingKind::Door { leaves: DoorLeaves::HingedLeft, opens_to: OpensTo::Left };
    const WINDOW: FillingKind = FillingKind::Window { panes: WindowPanes::One };

    /// A 3 m high brick wall with one opening in it.
    fn wall(ends: [[f64; 3]; 2], thickness_mm: f64, side: WallSide, kind: FillingKind, [at, sill, w, h]: [f64; 4]) -> Building {
        let filling = Some(Filling { kind, frame: MaterialKind::Wood });
        let kind = MaterialKind::Brick;
        let wall = Wall {
            ends: ends.map(DVec3::from),
            height: 3.0,
            thickness_mm,
            side,
            openings: vec![WallOpening { at, sill, width_mm: w * 1e3, height_mm: h * 1e3, filling, name: None, key: "0".into() }],
            material: Material { name: "Brick".into(), kind, density_kg_m3: 1800.0, e_modulus_pa: None, yield_pa: None },
            load_bearing: true,
            external: true,
            name: None,
            key: "0".into(),
        };
        Building { unit_m: 1.0, walls: vec![wall], ..Default::default() }
    }

    /// Volume and corners of what is made of `kind`.
    fn part(mesh: &Mesh, kind: MaterialKind) -> (f64, [DVec3; 2]) {
        let v = mesh.vertices();
        let of_kind = mesh.faces().iter().zip(mesh.face_colors().unwrap()).filter(|(_, c)| **c == kind.color());
        of_kind.fold((0.0, [DVec3::INFINITY, DVec3::NEG_INFINITY]), |(volume, [lo, hi]), (f, _)| {
            let [a, b, c] = f.map(|i| v[i as usize]);
            (volume + a.dot(b.cross(c)) / 6.0, [lo.min(a).min(b).min(c), hi.max(a).max(b).max(c)])
        })
    }

    /// Area of the wood that faces along y at `y`.
    fn front_area(mesh: &Mesh, y: f64) -> f64 {
        let v = mesh.vertices();
        let wood = mesh.faces().iter().zip(mesh.face_colors().unwrap()).filter(|(_, c)| **c == MaterialKind::Wood.color());
        let corners = wood.map(|(f, _)| f.map(|i| v[i as usize]));
        corners.filter(|t| t.iter().all(|p| (p.y - y).abs() < 1e-9)).map(|[a, b, c]| 0.5 * (b - a).cross(c - a).y).sum()
    }

    fn near(got: DVec3, want: [f64; 3]) -> bool {
        got.distance(want.into()) < 1e-9
    }

    #[test]
    fn a_door_is_a_frame_around_a_closed_leaf() {
        let line = [[0.0; 3], [4.0, 0.0, 0.0]];
        let b = wall(line, 200.0, WallSide::Center, DOOR, [2.0, 0.0, 1.0, 2.1]);
        let mesh = b.to_mesh().unwrap();
        assert!(mesh.stats().is_watertight);
        // The frame fills the opening with bars of 50 mm, open at the bottom, 100 mm deep. The leaf
        // fills the frame, 40 mm thick.
        let frame = (1.0 * 2.1 - 0.9 * 2.05) * 0.1;
        let leaf = 0.9 * 2.05 * 0.04;
        let (volume, [lo, hi]) = part(&mesh, MaterialKind::Wood);
        assert!((volume - frame - leaf).abs() < 1e-9, "{volume}");
        assert!(near(lo, [1.5, 0.0, 0.0]) && near(hi, [2.5, 0.1, 2.1]), "{lo} {hi}");
        // The leaf stands 20 mm back from the frame, with no slit between them.
        assert!((front_area(&mesh, 0.1) - (1.0 * 2.1 - 0.9 * 2.05)).abs() < 1e-9);
        assert!((front_area(&mesh, 0.08) - 0.9 * 2.05).abs() < 1e-9);
        // The wall is what it was without the door, and so is the mass.
        let hole = 4.0 * 3.0 - 2.1;
        assert!((part(&mesh, MaterialKind::Brick).0 - hole * 0.2).abs() < 1e-9);
        assert!((b.mass_kg().unwrap() - hole * 0.2 * 1800.0).abs() < 1e-6);
        // Two leaves share the width, less 3 mm between them.
        let two = FillingKind::Door { leaves: DoorLeaves::Double, opens_to: OpensTo::Left };
        let mesh = wall(line, 200.0, WallSide::Center, two, [2.0, 0.0, 1.0, 2.1]).to_mesh().unwrap();
        assert!((part(&mesh, MaterialKind::Wood).0 - frame - 0.897 * 2.05 * 0.04).abs() < 1e-9);
    }

    #[test]
    fn a_window_is_a_frame_with_panes_in_the_middle_of_the_wall() {
        for (panes, count) in [(WindowPanes::One, 1.0), (WindowPanes::Two, 2.0), (WindowPanes::Three, 3.0)] {
            let kind = FillingKind::Window { panes };
            let mesh = wall([[0.0; 3], [4.0, 0.0, 0.0]], 300.0, WallSide::Left, kind, [2.0, 0.9, 1.2, 1.3]).to_mesh().unwrap();
            assert!(mesh.stats().is_watertight);
            // Bars of 60 mm around and between panes 1180 mm high, 70 mm deep with 20 mm of glass.
            let panes = (1.2 - (count + 1.0) * 0.06) * 1.18;
            let (frame, [lo, hi]) = part(&mesh, MaterialKind::Wood);
            assert!((frame - (1.2 * 1.3 - panes) * 0.07).abs() < 1e-9, "{count}: {frame}");
            assert!(near(lo, [1.4, 0.115, 0.9]) && near(hi, [2.6, 0.185, 2.2]), "{lo} {hi}");
            let (glass, [lo, hi]) = part(&mesh, MaterialKind::Glass);
            assert!((glass - panes * 0.02).abs() < 1e-9, "{count}: {glass}");
            assert!(near(lo, [1.46, 0.14, 0.96]) && near(hi, [2.54, 0.16, 2.14]), "{lo} {hi}");
        }
    }

    #[test]
    fn a_door_stands_on_the_side_it_opens_to() {
        // Along x, along y and back again: left of the line is y = 0.3, x = -0.3 and y = -0.3 in
        // a wall whose right face is on the line.
        for (end, left, right) in [
            ([4.0, 0.0, 0.0], [None, Some(0.3)], [None, Some(0.0)]),
            ([0.0, 4.0, 0.0], [Some(-0.3), None], [Some(0.0), None]),
            ([-4.0, 0.0, 0.0], [None, Some(-0.3)], [None, Some(0.0)]),
        ] {
            for (opens_to, face) in [(OpensTo::Left, left), (OpensTo::Right, right)] {
                let kind = FillingKind::Door { leaves: DoorLeaves::HingedRight, opens_to };
                let mesh = wall([[0.0; 3], end], 300.0, WallSide::Left, kind, [2.0, 0.0, 0.9, 2.1]).to_mesh().unwrap();
                let [lo, hi] = part(&mesh, MaterialKind::Wood).1;
                for (axis, at) in face.into_iter().enumerate().filter_map(|(i, at)| Some((i, at?))) {
                    assert!((hi[axis] - lo[axis] - 0.1).abs() < 1e-9, "{end:?} {opens_to:?}: as deep as the frame");
                    assert!((lo[axis] - at).abs().min((hi[axis] - at).abs()) < 1e-9, "{end:?} {opens_to:?}: {lo} {hi}");
                }
            }
        }
    }

    #[test]
    fn every_opening_a_wall_takes_can_be_filled() {
        let double = FillingKind::Door { leaves: DoorLeaves::Double, opens_to: OpensTo::Right };
        for kind in [DOOR, double, WINDOW, FillingKind::Window { panes: WindowPanes::Three }] {
            for (w, h) in [(0.001, 0.001), (0.001, 2.0), (3.0, 0.001), (0.12, 0.12), (0.4, 2.0), (3.8, 2.9)] {
                for thickness_mm in [1.0, 30.0, 120.0, 600.0] {
                    let b = wall([[0.0; 3], [4.0, 0.0, 0.0]], thickness_mm, WallSide::Left, kind, [2.0, 0.05, w, h]);
                    let mesh = b.to_mesh().unwrap();
                    let what = format!("{kind:?} of {w} x {h} in {thickness_mm} mm");
                    assert!(mesh.stats().is_watertight, "{what}");
                    let (volume, [lo, hi]) = part(&mesh, MaterialKind::Wood);
                    assert!(volume > 0.0, "{what}");
                    let t = thickness_mm * 1e-3;
                    let hole = [DVec3::new(2.0 - w / 2.0, 0.0, 0.05), DVec3::new(2.0 + w / 2.0, t, 0.05 + h)];
                    assert!((lo - hole[0]).min_element() > -1e-9 && (hole[1] - hi).min_element() > -1e-9, "{what}: {lo} {hi}");
                    let body = Filling { kind, frame: MaterialKind::Wood }.body([[0.0, w], [0.0, h]], [0.0, t]);
                    let [back, front] = body.frame.y;
                    assert!(body.panels.iter().all(|p| back < p.y[0] && p.y[0] < p.y[1] && p.y[1] < front), "{what}");
                }
            }
        }
    }

    #[test]
    fn words_say_what_stands_in_an_opening() {
        let fill = |word: &str, at_foot| {
            OpeningKind::from_name(word).unwrap().filling(at_foot, OpensTo::Left, MaterialKind::Wood).map(|f| f.kind)
        };
        assert_eq!([fill("opening", true), fill("opening", false)], [None, None]);
        assert_eq!([fill("auto", true), fill("auto", false)], [Some(DOOR), Some(WINDOW)]);
        assert_eq!([fill("door", false), fill(" Door_Left ", false), fill("window", true)], [Some(DOOR), Some(DOOR), Some(WINDOW)]);
        assert_eq!(OpeningKind::from_name("hatch"), None);
    }
}
