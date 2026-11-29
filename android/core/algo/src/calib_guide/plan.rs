//! The target poses a guided camera calibration walks the user through.
//!
//! A target is not a full camera pose: the user's turn of the phone about
//! the board's normal is free, and the distance is the one the focus was
//! locked at. A target fixes what matters for the calibration and for the
//! board's shape, in terms the user can match on screen:
//!
//! - **where** the camera looks: a point of the board ([`Target::aim_mm`])
//!   that must sit in the middle of the picture, shown as a patch of
//!   squares around it;
//! - **how the phone is tilted** against the board ([`Tilt`]), in the
//!   camera's own axes, so "the phone's top edge 30° lower" is the same
//!   target whichever way the user stands at the table.
//!
//! The optical axis through the aimed point keeps the sharp strip of a
//! tilted view (the depth of field at the locked focus) in the middle of
//! the picture, where the patch is.
//!
//! The plan follows what makes a calibration converge (Rojtberg & Kuijper
//! 2018, Peng & Sturm 2019, calib.io): views square-on to the board that
//! fill the picture measure the distortion out to the image corners and
//! the principal point; views tilted by about 30° in both image axes and
//! the diagonals pin the focal length (square-on views cannot tell focal
//! length from distance). Tilts stay at 30–35°: the depth of field at
//! 20 cm narrows the sharp strip as the tilt grows, and corners seen at
//! more than ~45° are located with a bias. The aimed points are spread
//! over the board, so the same views measure its shape.

use crate::config::BoardSpec;

/// How the phone is tilted against the board.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tilt {
    /// Angle between the line of sight and the board's normal (degrees).
    pub deg: f64,
    /// The direction the phone is tilted toward, in the camera image
    /// (degrees, 0 = +x, 90 = +y): the side of the phone that is lowered
    /// toward the board. Meaningless when [`Self::deg`] is 0.
    pub toward_deg: f64,
}

impl Tilt {
    pub const SQUARE_ON: Tilt = Tilt { deg: 0.0, toward_deg: 0.0 };

    /// The tilt as the guidance's ball sees it (see
    /// [`super::align::ball`]): the board's normal leaned toward the
    /// lowered side, `sin(deg)` long.
    pub fn ball(&self) -> [f64; 2] {
        let (s, a) = (self.deg.to_radians().sin(), self.toward_deg.to_radians());
        [s * a.cos(), s * a.sin()]
    }

    pub fn is_square_on(&self) -> bool {
        self.deg < 1.0
    }
}

/// One pose the user is asked to hold.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Target {
    /// The board point (mm, board frame) in the middle of the picture: an
    /// inner corner of the grid, so the patch around it covers whole squares.
    pub aim_mm: [f64; 2],
    pub tilt: Tilt,
}

/// The shape of a plan.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanCfg {
    /// The tilt of the tilted targets (degrees).
    pub tilt_deg: f64,
    /// The tilt of the targets added after a rejected solve: a little
    /// steeper, as a rejection mostly means the focal length was not
    /// pinned down.
    pub extra_tilt_deg: f64,
    /// How far in from the board's edges the outer aimed points lie, as a
    /// fraction of the board's width and height.
    pub inset: f64,
    /// The least distance of an aimed point from the board's edge (mm):
    /// about half the picture's short side at 20 cm, so the board fills the
    /// picture and the view has corners enough to be taken.
    pub edge_margin_mm: f64,
}

impl Default for PlanCfg {
    fn default() -> Self {
        PlanCfg { tilt_deg: 30.0, extra_tilt_deg: 35.0, inset: 0.3, edge_margin_mm: 110.0 }
    }
}

/// The patch drawn around the aimed point: `2 * half_squares` squares on a
/// side, about 9 cm whatever the square size, so it is easy to see and
/// still small enough to sit inside the ring from 20 cm.
pub fn patch_half_squares(spec: &BoardSpec) -> i32 {
    ((45.0 / spec.square_mm as f64).round() as i32).max(1)
}

/// The aimed points: an inner grid corner at fractions `fx`, `fy` of the
/// board, kept far enough from the edge that the whole patch lies on it
/// and the picture around it is filled with the board
/// ([`PlanCfg::edge_margin_mm`]); on a small board, its middle.
pub(crate) fn aim(spec: &BoardSpec, cfg: &PlanCfg, fx: f64, fy: f64) -> [f64; 2] {
    let s = spec.square_mm as f64;
    let k = patch_half_squares(spec).max((cfg.edge_margin_mm / s).ceil() as i32);
    let snap = |frac: f64, squares: i32| -> f64 {
        let lo = k.min(squares / 2);
        let hi = (squares - k).max(lo);
        ((frac * squares as f64).round() as i32).clamp(lo, hi) as f64 * s
    };
    [snap(fx, spec.squares_x), snap(fy, spec.squares_y)]
}

/// The plan of a calibration: five square-on views (the middle and the
/// four quarters of the board), then eight views tilted by
/// [`PlanCfg::tilt_deg`] toward the four sides and the four corners of the
/// phone, each aimed at another part of the board.
pub fn plan(spec: &BoardSpec, cfg: &PlanCfg) -> Vec<Target> {
    let (lo, hi) = (cfg.inset, 1.0 - cfg.inset);
    let square_on = [(0.5, 0.5), (lo, lo), (hi, lo), (hi, hi), (lo, hi)]
        .into_iter()
        .map(|(x, y)| Target { aim_mm: aim(spec, cfg, x, y), tilt: Tilt::SQUARE_ON });
    // opposite directions follow each other, so the user rocks the phone
    // back and forth instead of walking around the table
    let tilted_aims = [(0.5, 0.5), (lo, 0.5), (hi, 0.5), (0.5, lo), (0.5, hi), (lo, lo), (hi, hi), (hi, lo)];
    let toward = [0.0, 180.0, 90.0, 270.0, 45.0, 225.0, 135.0, 315.0];
    let tilted = toward
        .into_iter()
        .zip(tilted_aims)
        .map(|(t, (x, y))| Target { aim_mm: aim(spec, cfg, x, y), tilt: Tilt { deg: cfg.tilt_deg, toward_deg: t } });
    square_on.chain(tilted).collect()
}

/// Four more targets after the `round`th rejected solve (from 1): tilted
/// by [`PlanCfg::extra_tilt_deg`] toward directions between those of the
/// plan, aimed at the board's four quarters.
pub fn extra(spec: &BoardSpec, cfg: &PlanCfg, round: usize) -> Vec<Target> {
    let (lo, hi) = (cfg.inset, 1.0 - cfg.inset);
    let aims = [(lo, hi), (hi, lo), (lo, lo), (hi, hi)];
    let turn = 22.5 + 45.0 * (round.saturating_sub(1) % 2) as f64;
    aims.into_iter()
        .enumerate()
        .map(|(i, (x, y))| Target {
            aim_mm: aim(spec, cfg, x, y),
            tilt: Tilt { deg: cfg.extra_tilt_deg, toward_deg: (turn + 90.0 * i as f64) % 360.0 },
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn a2() -> BoardSpec {
        BoardSpec { squares_x: 8, squares_y: 10, square_mm: 45.0, marker_mm: 33.3, dict: 5 }
    }

    #[test]
    fn aimed_points_are_inner_grid_corners_with_the_patch_on_the_board() {
        for spec in [a2(), BoardSpec::default(), BoardSpec { squares_x: 5, squares_y: 7, square_mm: 30.0, ..a2() }] {
            let k = patch_half_squares(&spec) as f64 * spec.square_mm as f64;
            let all = plan(&spec, &PlanCfg::default()).into_iter().chain(extra(&spec, &PlanCfg::default(), 1));
            for t in all {
                for (v, size) in t.aim_mm.iter().zip([spec.width_mm(), spec.height_mm()]) {
                    let squares = v / spec.square_mm as f64;
                    assert!((squares - squares.round()).abs() < 1e-9, "{t:?} not on a grid corner");
                    assert!(*v >= k.min(size / 2.0) - 1e-9 && *v <= (size - k).max(size / 2.0) + 1e-9, "{t:?} patch off the board");
                }
            }
        }
    }

    #[test]
    fn on_a_large_board_the_picture_stays_on_the_board() {
        let cfg = PlanCfg::default();
        let spec = a2();
        let p = plan(&spec, &cfg);
        for t in p.iter().chain(&extra(&spec, &cfg, 1)) {
            let [x, y] = t.aim_mm;
            let edge = x.min(spec.width_mm() - x).min(y).min(spec.height_mm() - y);
            assert!(edge >= cfg.edge_margin_mm, "{t:?} {edge} mm from the edge");
        }
        // and the five square-on views still look at five places
        let mut square_on: Vec<[i64; 2]> = p[..5].iter().map(|t| t.aim_mm.map(|v| v as i64)).collect();
        square_on.sort_unstable();
        square_on.dedup();
        assert_eq!(square_on.len(), 5);
    }

    #[test]
    fn the_plan_tilts_toward_every_side_and_corner_of_the_phone() {
        let p = plan(&a2(), &PlanCfg::default());
        assert_eq!(p.len(), 13);
        assert_eq!(p.iter().filter(|t| t.tilt.is_square_on()).count(), 5);
        let mut toward: Vec<i32> = p.iter().filter(|t| !t.tilt.is_square_on()).map(|t| t.tilt.toward_deg as i32).collect();
        toward.sort_unstable();
        assert_eq!(toward, [0, 45, 90, 135, 180, 225, 270, 315]);
        // the first target is the middle of the board, square-on
        assert_eq!(p[0].aim_mm, [180.0, 225.0]);
    }

    #[test]
    fn a_tilts_ball_leans_toward_the_lowered_side() {
        let b = Tilt { deg: 30.0, toward_deg: 90.0 }.ball();
        assert!(b[0].abs() < 1e-12 && (b[1] - 0.5).abs() < 1e-12);
        assert_eq!(Tilt::SQUARE_ON.ball(), [0.0, 0.0]);
    }
}
