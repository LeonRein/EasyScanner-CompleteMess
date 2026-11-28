//! Which viewing angles a camera calibration's views cover.
//!
//! Views of a plane parallel to the sensor cannot tell the focal length
//! from the distance: shrinking f and moving closer give the same picture.
//! Only views with foreshortening, the board's plane turned against the
//! sensor, pin f down. A set of views collected while the phone moves
//! parallel to the board is therefore diverse by position but useless for
//! K, and the solve's focal-uncertainty gate rejects it however many such
//! views it holds.
//!
//! So every view is binned by how the board's plane is turned in the
//! camera: the direction its normal leans away from the optical axis. It
//! is the orientation that matters, not where the camera stands: a phone
//! held over the board and turned 30° to look at one of its edges sees as
//! much foreshortening as one moved aside to look at the centre. The
//! calibration waits until each side holds a few views tilted at least
//! [`CoverageCfg::min_tilt_deg`]. Sides are named in the camera image
//! (x right, y down): "left" means the camera looks at the board as from
//! the left of its normal, its left edge nearer.

use crate::geom::{Pose, V3};

/// Where the camera looks at the board from, relative to its normal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViewSide {
    /// Within [`CoverageCfg::min_tilt_deg`] of square-on.
    Frontal,
    Left,
    Right,
    Above,
    Below,
}

impl ViewSide {
    /// The tilted sides, in the order of [`Coverage::missing`]'s bits.
    pub const TILTED: [ViewSide; 4] = [ViewSide::Left, ViewSide::Right, ViewSide::Above, ViewSide::Below];

    /// This side's bit in a [`SideSet`]; none for [`ViewSide::Frontal`].
    fn bit(self) -> Option<u8> {
        Self::TILTED.iter().position(|&s| s == self).map(|i| 1 << i)
    }
}

impl std::fmt::Display for ViewSide {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            ViewSide::Frontal => "square-on",
            ViewSide::Left => "the left",
            ViewSide::Right => "the right",
            ViewSide::Above => "above",
            ViewSide::Below => "below",
        })
    }
}

/// A set of tilted [`ViewSide`]s as a bit mask: bit 0 left, 1 right,
/// 2 above, 3 below. The app reads it from a header slot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SideSet(u8);

impl SideSet {
    pub fn bits(self) -> u8 {
        self.0
    }

    pub fn is_empty(self) -> bool {
        self.0 == 0
    }

    pub fn contains(self, side: ViewSide) -> bool {
        side.bit().is_some_and(|b| self.0 & b != 0)
    }

    pub fn sides(self) -> impl Iterator<Item = ViewSide> {
        ViewSide::TILTED.into_iter().filter(move |&s| self.contains(s))
    }
}

/// How many tilted views a calibration needs, and how tilted.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoverageCfg {
    /// A view is tilted when the line of sight is at least this far from
    /// the board's normal (degrees).
    pub min_tilt_deg: f64,
    /// Tilted views needed on each of the four sides.
    pub per_side: usize,
}

impl CoverageCfg {
    /// The requirement for a calibration of `target` views: a sixteenth of
    /// them on each side, so a quarter of the set is tilted.
    pub fn for_target(target: usize) -> Self {
        CoverageCfg { min_tilt_deg: 20.0, per_side: (target / 16).max(1) }
    }

    /// The side `pose` sees the board from: the way the board's normal
    /// leans away from the optical axis, in image directions.
    pub fn side(&self, pose: &Pose) -> ViewSide {
        let n = board_normal(pose);
        let tilt = n[2].abs().clamp(0.0, 1.0).acos().to_degrees();
        if tilt < self.min_tilt_deg {
            return ViewSide::Frontal;
        }
        match (n[0].abs() >= n[1].abs(), n[0] < 0.0, n[1] < 0.0) {
            (true, true, _) => ViewSide::Left,
            (true, false, _) => ViewSide::Right,
            (false, _, true) => ViewSide::Above,
            (false, _, false) => ViewSide::Below,
        }
    }
}

/// The board's normal (its +Z, pointing away from the viewer) in camera
/// coordinates: (0, 0, 1) for a board parallel to the sensor.
pub fn board_normal(pose: &Pose) -> V3 {
    [pose.r[0][2], pose.r[1][2], pose.r[2][2]]
}

/// The tilted views collected per side.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Coverage {
    counts: [usize; 4],
}

impl Coverage {
    pub fn add(&mut self, side: ViewSide) {
        if let Some(i) = ViewSide::TILTED.iter().position(|&s| s == side) {
            self.counts[i] += 1;
        }
    }

    pub fn clear(&mut self) {
        self.counts = [0; 4];
    }

    /// The tilted views collected from `side`; 0 for [`ViewSide::Frontal`].
    pub fn count(&self, side: ViewSide) -> usize {
        ViewSide::TILTED.iter().position(|&s| s == side).map_or(0, |i| self.counts[i])
    }

    /// The per-side counts for the app, four bits each (capped at 15) in
    /// the order of [`ViewSide::TILTED`], left in the lowest.
    pub fn packed(&self) -> u16 {
        self.counts.iter().enumerate().fold(0, |m, (i, &n)| m | (n.min(15) as u16) << (4 * i))
    }

    /// The sides with fewer than `cfg.per_side` views.
    pub fn missing(&self, cfg: &CoverageCfg) -> SideSet {
        let bits = self.counts.iter().enumerate().filter(|&(_, &n)| n < cfg.per_side).fold(0, |m, (i, _)| m | 1 << i);
        SideSet(bits)
    }

    /// Whether a view from `side` adds to a side still short of views.
    pub fn wants(&self, cfg: &CoverageCfg, side: ViewSide) -> bool {
        self.missing(cfg).contains(side)
    }
}

/// Which parts of the image a calibration's corners cover. The lens
/// distortion and the principal point are measured where corners were
/// seen: a set whose board always sat in the middle of the picture leaves
/// the image edges, where distortion is largest, unmeasured.
///
/// The image is split into [`ImageGrid::COLS`] × [`ImageGrid::ROWS`]
/// cells. A cell is covered once [`ImageGrid::VIEWS_PER_CELL`] views have
/// put corners in it, [`ImageGrid::CORNERS_PER_CELL`] corners in all. The
/// corners are summed over views rather than asked of each one: from close
/// up a cell holds only one or two squares of a coarse board, and every
/// corner seen constrains the distortion there as much as any other.
/// Partial views count like any other: the ChArUco markers name every
/// corner seen.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ImageGrid {
    views: [usize; ImageGrid::CELLS],
    corners: [usize; ImageGrid::CELLS],
}

/// How many of one view's corners fall in each [`ImageGrid`] cell.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CellCorners([u16; ImageGrid::CELLS]);

impl CellCorners {
    /// The cells holding at least one corner.
    pub fn cells(self) -> CellSet {
        CellSet(self.0.iter().enumerate().filter(|&(_, &n)| n > 0).fold(0, |m, (i, _)| m | 1 << i))
    }
}

/// A set of [`ImageGrid`] cells as a bit mask, row by row from the top
/// left: bit `row * COLS + col`. The app reads it from a header slot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CellSet(u16);

impl CellSet {
    pub fn bits(self) -> u16 {
        self.0
    }

    pub fn is_empty(self) -> bool {
        self.0 == 0
    }

    pub fn len(self) -> usize {
        self.0.count_ones() as usize
    }

    /// Whether the two sets share a cell.
    pub fn meets(self, other: CellSet) -> bool {
        self.0 & other.0 != 0
    }
}

impl ImageGrid {
    pub const COLS: usize = 4;
    pub const ROWS: usize = 3;
    pub const CELLS: usize = Self::COLS * Self::ROWS;
    pub const VIEWS_PER_CELL: usize = 2;
    pub const CORNERS_PER_CELL: usize = 8;

    /// How many of a view's `corners` (pixels in a `wh` frame) fall in
    /// each cell.
    pub fn cells_of(corners: impl IntoIterator<Item = (f32, f32)>, wh: (u32, u32)) -> CellCorners {
        let mut per_cell = [0u16; Self::CELLS];
        let (w, h) = (wh.0.max(1) as f32, wh.1.max(1) as f32);
        for (x, y) in corners {
            if !(0.0..w).contains(&x) || !(0.0..h).contains(&y) {
                continue;
            }
            let col = ((x / w * Self::COLS as f32) as usize).min(Self::COLS - 1);
            let row = ((y / h * Self::ROWS as f32) as usize).min(Self::ROWS - 1);
            per_cell[row * Self::COLS + col] += 1;
        }
        CellCorners(per_cell)
    }

    pub fn add(&mut self, view: CellCorners) {
        for (i, &n) in view.0.iter().enumerate() {
            if n > 0 {
                self.views[i] += 1;
                self.corners[i] += usize::from(n);
            }
        }
    }

    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// The cells still short of views or corners.
    pub fn missing(&self) -> CellSet {
        let short = |i: usize| self.views[i] < Self::VIEWS_PER_CELL || self.corners[i] < Self::CORNERS_PER_CELL;
        CellSet((0..Self::CELLS).filter(|&i| short(i)).fold(0, |m, i| m | 1 << i))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{mat_mul, mat_vec, norm, rodrigues, scale};

    /// The camera at `c` (board frame, mm; the board's +Z points away from
    /// the viewer, so c[2] < 0) looking at the board centre, its image x
    /// axis along the board's x as far as the view allows.
    fn looking_from(c: [f64; 3]) -> Pose {
        let z = scale(c, -1.0 / norm(c));
        let x0 = [1.0, 0.0, 0.0];
        let x = {
            let d = x0[0] * z[0];
            let v = [x0[0] - d * z[0], -d * z[1], -d * z[2]];
            scale(v, 1.0 / norm(v))
        };
        let y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
        // rows: the camera axes in board coordinates
        let r = [x, y, z];
        let t = scale(mat_vec(&r, c), -1.0);
        Pose { r, t }
    }

    #[test]
    fn square_on_is_frontal() {
        let cfg = CoverageCfg::for_target(64);
        assert_eq!(cfg.side(&looking_from([0.0, 0.0, -400.0])), ViewSide::Frontal);
        // 10° off the normal
        assert_eq!(cfg.side(&looking_from([70.0, 0.0, -400.0])), ViewSide::Frontal);
    }

    #[test]
    fn tilted_views_are_named_after_where_the_camera_is() {
        let cfg = CoverageCfg::for_target(64);
        // 30° off the normal to each side; the image x runs along the board's x,
        // and the image y (down) along the board's y
        let d = 400.0 * 30f64.to_radians().tan();
        assert_eq!(cfg.side(&looking_from([-d, 0.0, -400.0])), ViewSide::Left);
        assert_eq!(cfg.side(&looking_from([d, 0.0, -400.0])), ViewSide::Right);
        assert_eq!(cfg.side(&looking_from([0.0, -d, -400.0])), ViewSide::Above);
        assert_eq!(cfg.side(&looking_from([0.0, d, -400.0])), ViewSide::Below);
    }

    #[test]
    fn the_side_follows_the_image_not_the_board() {
        // the phone turned by 90° about its axis: the board's x is now the
        // image's y, so a camera off along the board's x is above or below
        let cfg = CoverageCfg::for_target(64);
        let d = 400.0 * 30f64.to_radians().tan();
        let p = looking_from([d, 0.0, -400.0]);
        let quarter = rodrigues([0.0, 0.0, std::f64::consts::FRAC_PI_2]);
        let turned = Pose { r: mat_mul(&quarter, &p.r), t: mat_vec(&quarter, p.t) };
        assert!(matches!(cfg.side(&turned), ViewSide::Above | ViewSide::Below));
    }

    #[test]
    fn the_board_off_centre_but_square_on_is_frontal() {
        // the board parallel to the sensor at the image edge: off the optical
        // axis, but without foreshortening
        let cfg = CoverageCfg::for_target(64);
        let pose = Pose { r: rodrigues([0.0, 0.0, 0.0]), t: [120.0, 0.0, 400.0] };
        assert_eq!(cfg.side(&pose), ViewSide::Frontal);
    }

    #[test]
    fn a_phone_turned_in_place_over_the_board_is_tilted() {
        // held over the board's centre and turned 30° to look at an edge:
        // the camera stands on the normal, but the board is foreshortened as
        // much as from 30° aside; this is how a hand tilts a phone
        let cfg = CoverageCfg::for_target(64);
        let a = 30f64.to_radians();
        let over = |r: [f64; 3]| {
            let r = rodrigues(r);
            Pose { r, t: scale(mat_vec(&r, [0.0, 0.0, -400.0]), -1.0) }
        };
        // turned about the image's y axis one way: seen as from the board's left
        assert_eq!(cfg.side(&over([0.0, -a, 0.0])), ViewSide::Left);
        assert_eq!(cfg.side(&over([0.0, a, 0.0])), ViewSide::Right);
        assert_eq!(cfg.side(&over([a, 0.0, 0.0])), ViewSide::Above);
        assert_eq!(cfg.side(&over([-a, 0.0, 0.0])), ViewSide::Below);
        // the same turn seen from 30° aside, looking at the centre, agrees
        let d = 400.0 * a.tan();
        assert_eq!(cfg.side(&looking_from([-d, 0.0, -400.0])), cfg.side(&over([0.0, -a, 0.0])));
    }

    #[test]
    fn side_counts_pack_into_four_bits_each() {
        let mut c = Coverage::default();
        for _ in 0..3 {
            c.add(ViewSide::Left);
        }
        c.add(ViewSide::Below);
        for _ in 0..20 {
            c.add(ViewSide::Above);
        }
        assert_eq!(c.count(ViewSide::Left), 3);
        assert_eq!(c.count(ViewSide::Frontal), 0);
        assert_eq!(c.packed(), 3 | 15 << 8 | 1 << 12);
    }

    #[test]
    fn coverage_counts_until_every_side_has_its_views() {
        let cfg = CoverageCfg { min_tilt_deg: 20.0, per_side: 2 };
        let mut c = Coverage::default();
        assert_eq!(c.missing(&cfg).bits(), 0b1111);
        c.add(ViewSide::Frontal);
        c.add(ViewSide::Left);
        c.add(ViewSide::Left);
        c.add(ViewSide::Above);
        let missing = c.missing(&cfg);
        assert!(!missing.contains(ViewSide::Left));
        assert!(missing.contains(ViewSide::Above));
        assert_eq!(missing.sides().collect::<Vec<_>>(), vec![ViewSide::Right, ViewSide::Above, ViewSide::Below]);
        assert!(c.wants(&cfg, ViewSide::Right));
        assert!(!c.wants(&cfg, ViewSide::Left));
        assert!(!c.wants(&cfg, ViewSide::Frontal));
        for s in [ViewSide::Right, ViewSide::Right, ViewSide::Above, ViewSide::Below, ViewSide::Below] {
            c.add(s);
        }
        assert!(c.missing(&cfg).is_empty());
        c.clear();
        assert_eq!(c.missing(&cfg).bits(), 0b1111);
    }

    #[test]
    fn image_cells_fill_from_the_corners_of_views_in_every_part_of_the_picture() {
        let wh = (1280, 960);
        // an n×n patch of corners from (x, y), 20 px apart
        let patch = |x: f32, y: f32, n: usize| (0..n * n).map(move |i| (x + (i % n) as f32 * 20.0, y + (i / n) as f32 * 20.0));
        assert_eq!(ImageGrid::cells_of(patch(20.0, 20.0, 4), wh).cells().bits(), 1, "top left");
        assert_eq!(ImageGrid::cells_of(patch(1180.0, 860.0, 4), wh).cells().bits(), 1 << 11, "bottom right");
        assert_eq!(ImageGrid::cells_of(patch(290.0, 20.0, 4), wh).cells().bits(), 0b11, "straddling two cells");
        assert!(ImageGrid::cells_of(patch(-200.0, -200.0, 4), wh).cells().is_empty(), "off the frame");

        let mut g = ImageGrid::default();
        assert_eq!(g.missing().len(), ImageGrid::CELLS);
        g.add(ImageGrid::cells_of(patch(20.0, 20.0, 4), wh));
        assert!(g.missing().meets(CellSet(1)), "one view is not enough, however many corners");
        g.add(ImageGrid::cells_of(patch(30.0, 30.0, 4), wh));
        assert!(!g.missing().meets(CellSet(1)));
        assert_eq!(g.missing().len(), ImageGrid::CELLS - 1);
        // close up, a cell holds two corners of a view: enough views of them fill it
        g.clear();
        for _ in 0..3 {
            g.add(ImageGrid::cells_of(patch(1200.0, 20.0, 1).chain(patch(1220.0, 20.0, 1)), wh));
        }
        assert!(g.missing().meets(CellSet(1 << 3)), "6 corners");
        g.add(ImageGrid::cells_of(patch(1200.0, 20.0, 1).chain(patch(1220.0, 20.0, 1)), wh));
        assert!(!g.missing().meets(CellSet(1 << 3)), "8 corners");
        g.clear();
        assert_eq!(g.missing().len(), ImageGrid::CELLS);
    }
}
