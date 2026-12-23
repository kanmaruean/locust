//! Packing flat parts on sheets.
//!
//! Parts are packed by their true outline as long as it is convex, and otherwise by the convex
//! outline around it (nothing goes into a hollow or a hole). A part may touch another's outline
//! grown by the spacing exactly where its corner lies on the edge of their no-fit polygon, which
//! for convex parts is a Minkowski sum. So every place worth trying is a corner of a no-fit
//! polygon, or where two of them, or one and the sheet's edge, cross. Each part, large ones
//! first, takes the place furthest to the left, so what is left over is one strip on the right.
//! A few orders and ways to measure "furthest left" are tried, and the one that needs the fewest
//! sheets is kept.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use glam::DVec2;

/// Which ways a part may be turned on the sheet. Parts are never turned over.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Turning {
    /// Any way that puts a side along the sheet's sides.
    #[default]
    Free,
    /// By quarter turns: the part's up direction stays square to the sheet.
    Quarter,
    /// The part's up direction stays along the sheet's width, for material with a grain.
    Grain,
}

impl Turning {
    pub const NAMES: [&str; 3] = ["free", "quarter", "grain"];

    pub fn from_name(name: &str) -> Option<Self> {
        match name.trim().to_ascii_lowercase().as_str() {
            "free" => Some(Self::Free),
            "quarter" => Some(Self::Quarter),
            "grain" => Some(Self::Grain),
            _ => None,
        }
    }
}

/// The room on a sheet and between parts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Stock {
    /// The part of the sheet that can be used, from its lower left corner.
    pub size: DVec2,
    pub spacing: f64,
}

/// Where a part goes: turned by `angle` about its own origin, then moved by `by`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Place {
    pub sheet: usize,
    pub angle: f64,
    pub by: DVec2,
}

impl Place {
    pub fn put(&self, p: DVec2) -> DVec2 {
        DVec2::from_angle(self.angle).rotate(p) + self.by
    }
}

/// Lengths closer than this, in mm, are equal.
const EPS: f64 = 1e-6;
/// Corners of the outline a part with a round edge is packed by.
const ROUND_CORNERS: usize = 24;
/// Up to this many parts, no effort is spared.
const FEW_PARTS: usize = 100;

/// How hard to look for a good packing.
struct Effort {
    /// Orders to try, the best being kept.
    orders: usize,
    /// What each part goes as far left with: 0 its middle, 1 its right end, or a point between.
    /// The middle lets triangles lie head to tail.
    aims: &'static [f64],
    /// Longest sides of a part that are tried along the sheet's sides.
    sides: usize,
    /// Corners of the outline that stands for the circle of the spacing.
    round: usize,
    /// A sheet that had no room for a part isn't tried again until parts are smaller by this share.
    smaller: f64,
}

impl Effort {
    fn of(parts: usize) -> Self {
        if parts <= FEW_PARTS {
            Self { orders: 3, aims: &[0.0, 0.25], sides: 4, round: 16, smaller: 0.0 }
        } else {
            Self { orders: 1, aims: &[0.0], sides: 2, round: 8, smaller: 0.1 }
        }
    }
}

pub(super) fn corners(points: &[DVec2]) -> (DVec2, DVec2) {
    points
        .iter()
        .fold((DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)), |(lo, hi), &p| (lo.min(p), hi.max(p)))
}

/// Twice the signed area, positive counterclockwise.
pub(super) fn twice_area(points: &[DVec2]) -> f64 {
    let o = points[0];
    (1..points.len()).map(|i| (points[i - 1] - o).perp_dot(points[i] - o)).sum()
}

/// The middle of the area inside a closed outline.
pub(super) fn centroid(points: &[DVec2]) -> DVec2 {
    let o = points[0];
    let (sum, area) = (1..points.len()).fold((DVec2::ZERO, 0.0), |(sum, area), i| {
        let (a, b) = (points[i - 1] - o, points[i] - o);
        let twice = a.perp_dot(b);
        (sum + (a + b) * twice, area + twice)
    });
    if area == 0.0 { o } else { o + sum / (3.0 * area) }
}

/// The convex outline around `points`, counterclockwise, without points along its sides.
pub(super) fn convex_hull(points: &[DVec2]) -> Vec<DVec2> {
    let mut pts = points.to_vec();
    pts.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    pts.dedup();
    if pts.len() < 3 {
        return pts;
    }
    let mut hull: Vec<DVec2> = Vec::new();
    let mut half = |pts: &mut dyn Iterator<Item = &DVec2>| {
        let start = hull.len();
        for &p in pts {
            while hull.len() >= start + 2 && (hull[hull.len() - 1] - hull[hull.len() - 2]).perp_dot(p - hull[hull.len() - 1]) <= 0.0 {
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    };
    half(&mut pts.iter());
    half(&mut pts.iter().rev());
    hull
}

/// A convex outline of a few corners around a hull: the hull itself, or, round ones, straight
/// lines touching it all round.
fn few_corners(hull: Vec<DVec2>) -> Vec<DVec2> {
    if hull.len() <= ROUND_CORNERS {
        return hull;
    }
    let lines: Vec<(DVec2, f64)> = (0..ROUND_CORNERS)
        .map(|k| DVec2::from_angle(TAU * k as f64 / ROUND_CORNERS as f64))
        .map(|n| (n, hull.iter().map(|p| p.dot(n)).fold(f64::NEG_INFINITY, f64::max)))
        .collect();
    let meet = |(n, d): (DVec2, f64), (m, e): (DVec2, f64)| DVec2::new(d * m.y - e * n.y, e * n.x - d * m.x) / n.perp_dot(m);
    let around: Vec<DVec2> = (0..ROUND_CORNERS).map(|k| meet(lines[k], lines[(k + 1) % ROUND_CORNERS])).collect();
    convex_hull(&around)
}

/// The smallest rectangle around a convex outline, one side along a side of the outline: its
/// longer and shorter side.
pub(super) fn smallest_box(hull: &[DVec2]) -> DVec2 {
    (0..hull.len())
        .map(|i| {
            let back = (hull[(i + 1) % hull.len()] - hull[i]).normalize_or(DVec2::X) * DVec2::new(1.0, -1.0);
            let turned: Vec<DVec2> = hull.iter().map(|&p| back.rotate(p)).collect();
            let (lo, hi) = corners(&turned);
            hi - lo
        })
        .min_by(|a, b| (a.x * a.y).total_cmp(&(b.x * b.y)))
        .map_or(DVec2::ZERO, |s| DVec2::new(s.max_element(), s.min_element()))
}

/// All sums of a point of one convex outline and a point of the other, both counterclockwise.
fn minkowski(a: &[DVec2], b: &[DVec2]) -> Vec<DVec2> {
    let lowest = |p: &[DVec2]| {
        (0..p.len()).min_by(|&i, &j| p[i].y.total_cmp(&p[j].y).then(p[i].x.total_cmp(&p[j].x))).unwrap_or(0)
    };
    let (ia, ib) = (lowest(a), lowest(b));
    let (n, m) = (a.len(), b.len());
    let mut out = Vec::with_capacity(n + m);
    let (mut i, mut j) = (0, 0);
    while i < n || j < m {
        let (pa, pb) = (a[(ia + i) % n], b[(ib + j) % m]);
        out.push(pa + pb);
        let turn = (a[(ia + i + 1) % n] - pa).perp_dot(b[(ib + j + 1) % m] - pb);
        if j == m || (i < n && turn > 0.0) {
            i += 1;
        } else if i == n || turn < 0.0 {
            j += 1;
        } else {
            i += 1;
            j += 1;
        }
    }
    out
}

/// A part turned one way, its lower left corner at the origin.
struct Turned {
    angle: f64,
    /// What was taken off the turned part to bring its corner to the origin.
    corner: DVec2,
    size: DVec2,
    /// The middle of its area.
    middle: DVec2,
    outline: Vec<DVec2>,
    /// The outline through the origin.
    mirrored: Vec<DVec2>,
}

fn turned_ways(hull: &[DVec2], turning: Turning, sides_tried: usize) -> Vec<Turned> {
    let angles: Vec<f64> = match turning {
        Turning::Grain => vec![-FRAC_PI_2, FRAC_PI_2],
        Turning::Quarter => vec![0.0, FRAC_PI_2, PI, -FRAC_PI_2],
        Turning::Free => {
            let mut sides: Vec<DVec2> = (0..hull.len()).map(|i| hull[(i + 1) % hull.len()] - hull[i]).collect();
            sides.sort_by(|a, b| b.length_squared().total_cmp(&a.length_squared()));
            sides
                .iter()
                .take(sides_tried)
                .flat_map(|s| [0.0, FRAC_PI_2, PI, -FRAC_PI_2].map(|q| q - s.to_angle()))
                .collect()
        }
    };
    let mut out: Vec<Turned> = Vec::new();
    for angle in angles {
        let turn = DVec2::from_angle(angle);
        let mut outline: Vec<DVec2> = hull.iter().map(|&p| turn.rotate(p)).collect();
        let (corner, hi) = corners(&outline);
        for p in &mut outline {
            *p -= corner;
        }
        // Half and quarter turns of a rectangle are the same shape again.
        let same = |t: &Turned| {
            outline.iter().all(|p| t.outline.iter().any(|q| p.distance_squared(*q) < 1e-6))
        };
        if !out.iter().any(same) {
            let mirrored = outline.iter().map(|p| -*p).collect();
            out.push(Turned { angle, corner, size: hi - corner, middle: centroid(&outline), outline, mirrored });
        }
    }
    out
}

/// Where a part may not go: a no-fit polygon with its corners.
struct NoFit {
    outline: Vec<DVec2>,
    lo: DVec2,
    hi: DVec2,
}

impl NoFit {
    fn holds(&self, p: DVec2) -> bool {
        if p.x <= self.lo.x + EPS || p.y <= self.lo.y + EPS || p.x >= self.hi.x - EPS || p.y >= self.hi.y - EPS {
            return false;
        }
        let n = self.outline.len();
        (0..n).all(|i| {
            let (a, b) = (self.outline[i], self.outline[(i + 1) % n]);
            (b - a).perp_dot(p - a) > EPS * a.distance(b)
        })
    }
}

/// No-fit polygons by the squares of a grid they reach into, to find those near a point.
struct Near {
    room: DVec2,
    cells: Vec<Vec<usize>>,
}

impl Near {
    const SIDE: usize = 24;

    fn cell(&self, p: DVec2) -> [usize; 2] {
        let at = p / self.room.max(DVec2::splat(EPS)) * Self::SIDE as f64;
        [at.x, at.y].map(|v| (v.max(0.0) as usize).min(Self::SIDE - 1))
    }

    fn new(room: DVec2, no_fits: &[NoFit]) -> Self {
        let mut near = Self { room, cells: vec![Vec::new(); Self::SIDE * Self::SIDE] };
        for (k, f) in no_fits.iter().enumerate() {
            let ([x0, y0], [x1, y1]) = (near.cell(f.lo), near.cell(f.hi));
            for y in y0..=y1 {
                for x in x0..=x1 {
                    near.cells[y * Self::SIDE + x].push(k);
                }
            }
        }
        near
    }

    fn free(&self, p: DVec2, no_fits: &[NoFit]) -> bool {
        let [x, y] = self.cell(p);
        !self.cells[y * Self::SIDE + x].iter().any(|&k| no_fits[k].holds(p))
    }
}

/// Where a segment enters and leaves a convex outline, as a share of its length.
fn crossings(a: DVec2, b: DVec2, outline: &[DVec2]) -> Option<[f64; 2]> {
    let (mut from, mut to) = (0.0, 1.0);
    let d = b - a;
    for (i, &p) in outline.iter().enumerate() {
        let side = outline[(i + 1) % outline.len()] - p;
        // Inside is where side x (point - p) is positive.
        let (at, slope) = (side.perp_dot(a - p), side.perp_dot(d));
        if slope == 0.0 {
            if at < 0.0 {
                return None;
            }
        } else if slope > 0.0 {
            from = f64::max(from, -at / slope);
        } else {
            to = f64::min(to, -at / slope);
        }
    }
    (from <= to).then_some([from, to])
}

#[derive(Clone, Copy)]
struct Size {
    /// Sides of the smallest box around the part.
    sides: DVec2,
    area: f64,
}

impl Size {
    /// Whether this is more than a `share` of another size in every way.
    fn is_over(&self, share: f64, other: Size) -> bool {
        self.sides.x > share * other.sides.x && self.sides.y > share * other.sides.y && self.area > share * other.area
    }
}

/// A sheet and the outlines on it, grown by the spacing.
#[derive(Default)]
struct Filled {
    grown: Vec<Vec<DVec2>>,
    /// The last part there was no room for.
    refused: Option<Size>,
}

impl Filled {
    /// The best place for a part: the way it is turned and its lower left corner. See
    /// [`Effort::aims`] for `aim`.
    fn find(&self, ways: &[Turned], stock: &Stock, aim: f64) -> Option<(usize, DVec2)> {
        let mut best: Option<(f64, f64, usize, DVec2)> = None;
        for (k, way) in ways.iter().enumerate() {
            let far = way.middle.lerp(way.size, aim);
            let room = stock.size - way.size;
            if room.x < -EPS || room.y < -EPS {
                continue;
            }
            let room = room.max(DVec2::ZERO);
            let no_fits: Vec<NoFit> = self
                .grown
                .iter()
                .map(|g| {
                    let outline = minkowski(g, &way.mirrored);
                    let (lo, hi) = corners(&outline);
                    NoFit { outline, lo, hi }
                })
                .filter(|f| f.lo.x < room.x + EPS && f.lo.y < room.y + EPS && f.hi.x > -EPS && f.hi.y > -EPS)
                .collect();
            // Places further right than the best so far can't win.
            let right = |best: &Option<(f64, f64, usize, DVec2)>| best.map_or(room.x, |b| room.x.min(b.0 - far.x)) + EPS;
            let limit = right(&best);
            let frame = [DVec2::ZERO, DVec2::new(room.x, 0.0), room, DVec2::new(0.0, room.y)];
            let mut places: Vec<DVec2> = Vec::new();
            let mut add = |p: DVec2| {
                if p.x > -EPS && p.y > -EPS && p.x < limit && p.y < room.y + EPS {
                    places.push(p.clamp(DVec2::ZERO, room));
                }
            };
            frame.into_iter().for_each(&mut add);
            for (i, f) in no_fits.iter().enumerate() {
                if f.lo.x > limit {
                    continue;
                }
                f.outline.iter().copied().for_each(&mut add);
                for s in 0..4 {
                    let (a, b) = (frame[s], frame[(s + 1) % 4]);
                    for t in crossings(a, b, &f.outline).into_iter().flatten() {
                        add(a + (b - a) * t);
                    }
                }
                for g in &no_fits[i + 1..] {
                    if f.lo.x > g.hi.x || g.lo.x > f.hi.x || f.lo.y > g.hi.y || g.lo.y > f.hi.y || f.lo.x.max(g.lo.x) > limit {
                        continue;
                    }
                    let n = f.outline.len();
                    for e in 0..n {
                        let (a, b) = (f.outline[e], f.outline[(e + 1) % n]);
                        let (lo, hi) = (a.min(b), a.max(b));
                        if lo.x > g.hi.x || hi.x < g.lo.x || lo.y > g.hi.y || hi.y < g.lo.y {
                            continue;
                        }
                        for t in crossings(a, b, &g.outline).into_iter().flatten().filter(|t| *t > 0.0 && *t < 1.0) {
                            add(a + (b - a) * t);
                        }
                    }
                }
            }
            places.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
            let near = Near::new(room, &no_fits);
            if let Some(&p) = places.iter().find(|p| near.free(**p, &no_fits)) {
                let (x, y) = (p.x + far.x, p.y + far.y);
                if best.is_none_or(|(bx, by, ..)| x < bx - EPS || (x < bx + EPS && y < by - EPS)) {
                    best = Some((x, y, k, p));
                }
            }
        }
        best.map(|(_, _, k, p)| (k, p))
    }
}

/// A many-sided outline that holds a circle of radius `r`.
fn round(r: f64, sides: usize) -> Vec<DVec2> {
    if r <= 0.0 {
        return vec![DVec2::ZERO];
    }
    // Sides square to x and y, so straight-sided parts end up exactly the spacing apart.
    let reach = r / (PI / sides as f64).cos();
    (0..sides).map(|k| DVec2::from_angle(TAU * (k as f64 + 0.5) / sides as f64) * reach).collect()
}

/// Pack parts, given by their outlines, on as few sheets as it finds. A part that fits no empty
/// sheet gets no place.
pub(super) fn pack(outlines: &[&[DVec2]], stock: &Stock, turning: Turning) -> Vec<Option<Place>> {
    let hulls: Vec<Vec<DVec2>> = outlines.iter().map(|o| few_corners(convex_hull(o))).collect();
    let effort = Effort::of(hulls.len());
    let ways: Vec<Vec<Turned>> = hulls.iter().map(|h| turned_ways(h, turning, effort.sides)).collect();
    let fits = |w: &Turned| w.size.x <= stock.size.x + EPS && w.size.y <= stock.size.y + EPS;
    let fitting: Vec<usize> = (0..hulls.len()).filter(|&i| ways[i].iter().any(fits)).collect();
    let grow = round(stock.spacing, effort.round);
    let sizes: Vec<Size> = hulls.iter().map(|h| Size { sides: smallest_box(h), area: 0.5 * twice_area(h) }).collect();
    // What the orders go by.
    let keys: [fn(&Size) -> f64; 3] = [|s| s.area, |s| s.sides.x, |s| s.sides.y];

    let mut best: Option<(usize, f64, Vec<Option<Place>>)> = None;
    for (key, &aim) in keys[..effort.orders].iter().flat_map(|k| effort.aims.iter().map(move |a| (k, a))) {
        let mut order = fitting.clone();
        order.sort_by(|&a, &b| key(&sizes[b]).total_cmp(&key(&sizes[a])).then(a.cmp(&b)));
        let mut sheets: Vec<Filled> = Vec::new();
        let mut places = vec![None; hulls.len()];
        // How far the last sheet is filled.
        let mut reach = 0.0;
        for i in order {
            let size = sizes[i];
            let mut found = None;
            for (s, filled) in sheets.iter_mut().enumerate() {
                if effort.smaller > 0.0 && filled.refused.is_some_and(|r| size.is_over(1.0 - effort.smaller, r)) {
                    continue;
                }
                if let Some(at) = filled.find(&ways[i], stock, aim) {
                    found = Some((s, at));
                    break;
                }
                filled.refused = Some(size);
            }
            let (sheet, (k, at)) = found.unwrap_or_else(|| {
                sheets.push(Filled::default());
                reach = 0.0;
                (sheets.len() - 1, Filled::default().find(&ways[i], stock, aim).expect("the part fits an empty sheet"))
            });
            let way = &ways[i][k];
            let outline: Vec<DVec2> = way.outline.iter().map(|&p| p + at).collect();
            sheets[sheet].grown.push(minkowski(&outline, &grow));
            if sheet + 1 == sheets.len() {
                reach = f64::max(reach, at.x + way.size.x);
            }
            places[i] = Some(Place { sheet, angle: way.angle, by: at - way.corner });
        }
        if best.as_ref().is_none_or(|(n, r, _)| (sheets.len(), reach) < (*n, *r - EPS)) {
            best = Some((sheets.len(), reach, places));
        }
    }
    best.map(|b| b.2).unwrap_or_default()
}
