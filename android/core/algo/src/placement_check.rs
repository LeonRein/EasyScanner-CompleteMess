//! The board's shape checked anew before a scan starts (docs/workflow.md,
//! `T-5-placed`, `T-5-placed-timeout`).
//!
//! Placing the object may press a curled print flat, and it hides corners.
//! On every entry to the scan's `place` sub-state the check collects a few
//! views of its own and has the shape monitor judge them
//! ([`SurfaceMonitor::recheck`]); *Start* waits for that verdict. A large
//! object may hide too much for any verdict: after [`TIMEOUT_S`] of steady
//! frames the check gives up, and the scan starts with the shape as it is.
//!
//! Pure logic, no OpenCV or Android calls.

use crate::board_surface::SurfaceView;
use crate::geom::{Intrinsics, dot};
use crate::surface_monitor::{SurfaceMonitor, Verdict};

/// Views the verdict is taken from.
pub const VIEWS: usize = 3;
/// A view's viewing direction differs from those already taken by at least this (deg).
pub const MIN_SEPARATION_DEG: f64 = 5.0;
/// Corners a view needs at least (`MIN_BOARD_CORNERS`, P11).
pub const MIN_CORNERS: usize = 12;
/// Corners moving at most this fast (px/s at [`SPEED_REFERENCE_WIDTH`]) are steady.
pub const MAX_IMAGE_SPEED_PX_S: f64 = 75.0;
/// The frame width [`MAX_IMAGE_SPEED_PX_S`] is given at (px).
pub const SPEED_REFERENCE_WIDTH: f64 = 1920.0;
/// Steady time without a verdict after which the check gives up (s).
pub const TIMEOUT_S: f64 = 10.0;
/// A gap between frames longer than this (s) counts as this much: a
/// stalled camera is not steady time.
const MAX_FRAME_GAP_S: f64 = 0.25;

/// Where the check stands, as reported to the app (`h::PLACE_CHECK`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
pub enum PlacementState {
    /// Not in `place`, or no shape model to check.
    Idle = 0,
    /// Collecting views: *Start* waits.
    Checking = 1,
    /// The shape in use holds.
    Confirmed = 2,
    /// The board lies differently now: its shape was measured anew.
    Replaced = 3,
    /// No verdict within [`TIMEOUT_S`]: the shape stays as it is.
    TimedOut = 4,
}

impl PlacementState {
    /// *Start* may be tapped.
    pub fn settled(self) -> bool {
        self != PlacementState::Checking
    }
}

/// One frame in `place`, as the check sees it.
pub struct PlacementFrame<'a> {
    /// Seconds, any monotonic clock.
    pub t_s: f64,
    /// The frame's width (px), for the steadiness limit.
    pub width_px: f64,
    /// How fast the board's corners move in the image (px/s); `None` while
    /// the board is not tracked.
    pub image_speed: Option<f64>,
    /// The frame's corners with their pose, when the pose is unambiguous.
    pub view: Option<&'a SurfaceView>,
}

/// See the [module documentation](self).
#[derive(Clone, Debug)]
pub struct PlacementCheck {
    centre: [f64; 2],
    state: PlacementState,
    views: Vec<SurfaceView>,
    steady_s: f64,
    last_t_s: Option<f64>,
}

impl PlacementCheck {
    /// For a `width`×`height` mm board.
    pub fn new(width_mm: f64, height_mm: f64) -> Self {
        PlacementCheck {
            centre: [0.5 * width_mm, 0.5 * height_mm],
            state: PlacementState::Idle,
            views: Vec::new(),
            steady_s: 0.0,
            last_t_s: None,
        }
    }

    /// Check anew: the scan's `place` was entered.
    pub fn start(&mut self) {
        self.views.clear();
        self.steady_s = 0.0;
        self.last_t_s = None;
        self.state = PlacementState::Checking;
    }

    /// Stop checking: `place` was left, or there is no shape to check.
    pub fn stop(&mut self) {
        self.views.clear();
        self.last_t_s = None;
        self.state = PlacementState::Idle;
    }

    pub fn state(&self) -> PlacementState {
        self.state
    }

    /// Views taken toward the verdict.
    pub fn views_taken(&self) -> usize {
        self.views.len()
    }

    /// Feed one frame; with [`VIEWS`] views the monitor judges them through
    /// `k`. Returns the monitor's verdict when it reached one this frame.
    pub fn frame(&mut self, f: &PlacementFrame, monitor: &mut SurfaceMonitor, k: &Intrinsics) -> Option<Verdict> {
        if self.state != PlacementState::Checking {
            return None;
        }
        let gap = self.last_t_s.map_or(0.0, |t| (f.t_s - t).clamp(0.0, MAX_FRAME_GAP_S));
        self.last_t_s = Some(f.t_s);
        let limit = MAX_IMAGE_SPEED_PX_S * f.width_px / SPEED_REFERENCE_WIDTH;
        if !f.image_speed.is_some_and(|v| v.is_finite() && v <= limit) {
            return None;
        }
        self.steady_s += gap;
        if let Some(view) = f.view.filter(|v| v.xy.len() >= MIN_CORNERS && self.is_new(v)) {
            self.views.push(view.clone());
        }
        let verdict = (self.views.len() == VIEWS).then(|| monitor.recheck(k, &self.views));
        match verdict {
            Some(Verdict::Confirmed { .. }) => self.state = PlacementState::Confirmed,
            Some(Verdict::First | Verdict::Replaced { .. }) => self.state = PlacementState::Replaced,
            Some(_) => {
                // nothing decided: the oldest view makes room for another
                self.views.remove(0);
            }
            None => {}
        }
        if self.state == PlacementState::Checking && self.steady_s >= TIMEOUT_S {
            self.state = PlacementState::TimedOut;
        }
        verdict.filter(|v| !matches!(v, Verdict::Undetermined))
    }

    /// Whether `view` looks from a direction none of the views taken shares.
    fn is_new(&self, view: &SurfaceView) -> bool {
        let Some(dir) = view.direction(self.centre) else { return false };
        let max_cos = MIN_SEPARATION_DEG.to_radians().cos();
        self.views.iter().all(|v| v.direction(self.centre).is_none_or(|d| dot(d, dir) <= max_cos))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board_surface::BoardSurface;
    use crate::board_surface::tests::{H, W, k, observe, view_pose, warped};
    use crate::plane::Rng;
    use crate::surface_monitor::{MeasuredSurface, SurfaceState};

    /// The monitor after the calibration measured `shape`, as a sharp fit does.
    fn measured(shape: BoardSurface) -> SurfaceMonitor {
        let mut m = SurfaceMonitor::new(W, H, 3);
        m.adopt(MeasuredSurface { surface: shape, rms_px: 0.15, flat_rms_px: 0.6, height_sigma_mm: 0.05, covered_mm: None });
        m
    }

    /// A shape pressed flat in the middle: the object's weight on a curled print.
    fn pressed() -> BoardSurface {
        let s = warped();
        let c = s.coeffs().to_vec();
        s.with_coeffs(c.iter().map(|x| x * 0.2).collect()).unwrap()
    }

    /// Frames 1/30 s apart from directions `step_deg` apart, held still,
    /// until a verdict or `max_s`.
    fn hold(check: &mut PlacementCheck, m: &mut SurfaceMonitor, truth: &BoardSurface, step_deg: f64, max_s: f64) -> Option<Verdict> {
        let mut rng = Rng::new(5);
        let mut t = 0.0;
        while t < max_s {
            let az = 20.0 + step_deg * (t * 2.0).floor();
            let view = observe(truth, &view_pose(60.0, az, 420.0), 0.15, &mut rng);
            let f = PlacementFrame { t_s: t, width_px: 1920.0, image_speed: Some(20.0), view: Some(&view) };
            if let Some(v) = check.frame(&f, m, &k()) {
                return Some(v);
            }
            if check.state().settled() {
                return None;
            }
            t += 1.0 / 30.0;
        }
        None
    }

    #[test]
    fn the_shape_in_use_is_confirmed_from_three_views() {
        let mut m = measured(warped());
        let mut check = PlacementCheck::new(W, H);
        check.start();
        assert!(!check.state().settled());
        let verdict = hold(&mut check, &mut m, &warped(), 8.0, 10.0);
        assert!(matches!(verdict, Some(Verdict::Confirmed { .. })), "{verdict:?}");
        assert_eq!(check.state(), PlacementState::Confirmed);
        assert_eq!(check.views_taken(), VIEWS);
        assert_eq!(m.state(), SurfaceState::Verified);
    }

    #[test]
    fn a_board_pressed_flat_is_not_confirmed() {
        let mut m = measured(warped());
        let mut check = PlacementCheck::new(W, H);
        check.start();
        let verdict = hold(&mut check, &mut m, &pressed(), 8.0, 12.0);
        assert!(matches!(verdict, Some(Verdict::Replaced { .. })), "{verdict:?}");
        assert_eq!(check.state(), PlacementState::Replaced);
        assert_eq!(m.state(), SurfaceState::Replaced);
        assert!(m.surface().max_difference(&pressed(), W, H) < m.surface().max_difference(&warped(), W, H));
    }

    #[test]
    fn an_object_hiding_the_middle_still_lets_the_shape_be_confirmed() {
        let mut m = measured(warped());
        let mut check = PlacementCheck::new(W, H);
        check.start();
        let mut rng = Rng::new(9);
        let mut t: f64 = 0.0;
        let mut verdict = None;
        while t < 10.0 && verdict.is_none() {
            let az = 20.0 + 8.0 * (t * 2.0).floor();
            let mut view = observe(&warped(), &view_pose(60.0, az, 420.0), 0.15, &mut rng);
            // the object covers the board's middle third
            let keep: Vec<bool> = view.xy.iter().map(|p| !(96.0..=192.0).contains(&p[0]) || !(96.0..=192.0).contains(&p[1])).collect();
            let mut it = keep.iter();
            view.xy.retain(|_| *it.next().unwrap());
            let mut it = keep.iter();
            view.px.retain(|_| *it.next().unwrap());
            assert!(view.xy.len() >= MIN_CORNERS);
            verdict = check.frame(&PlacementFrame { t_s: t, width_px: 1920.0, image_speed: Some(20.0), view: Some(&view) }, &mut m, &k());
            t += 1.0 / 30.0;
        }
        assert!(matches!(verdict, Some(Verdict::Confirmed { .. })), "{verdict:?}");
    }

    #[test]
    fn views_from_the_same_direction_count_once() {
        let mut m = measured(warped());
        let mut check = PlacementCheck::new(W, H);
        check.start();
        // 2° apart: every view after the first is too close to one taken
        hold(&mut check, &mut m, &warped(), 2.0, 1.4);
        assert_eq!(check.views_taken(), 1);
        assert_eq!(check.state(), PlacementState::Checking);
    }

    #[test]
    fn too_few_corners_time_out_after_ten_steady_seconds() {
        let mut m = measured(warped());
        let mut check = PlacementCheck::new(W, H);
        check.start();
        let mut rng = Rng::new(3);
        let mut view = observe(&warped(), &view_pose(60.0, 20.0, 420.0), 0.15, &mut rng);
        // a large object hides all but a few corners
        view.xy.truncate(MIN_CORNERS - 1);
        view.px.truncate(MIN_CORNERS - 1);
        let mut t = 0.0;
        while t < 9.9 {
            check.frame(&PlacementFrame { t_s: t, width_px: 1920.0, image_speed: Some(10.0), view: Some(&view) }, &mut m, &k());
            t += 0.05;
        }
        assert_eq!(check.state(), PlacementState::Checking);
        assert_eq!(check.views_taken(), 0);
        check.frame(&PlacementFrame { t_s: 10.05, width_px: 1920.0, image_speed: Some(10.0), view: Some(&view) }, &mut m, &k());
        assert_eq!(check.state(), PlacementState::TimedOut);
        assert!(check.state().settled());
    }

    #[test]
    fn only_steady_frames_count_toward_the_timeout() {
        let mut m = measured(warped());
        let mut check = PlacementCheck::new(W, H);
        check.start();
        let mut t = 0.0;
        // 20 s of moving (at 1280 px, 60 px/s is above the scaled 50 px/s), or no board at all
        while t < 20.0 {
            let speed = if (t as i32) % 2 == 0 { Some(60.0) } else { None };
            check.frame(&PlacementFrame { t_s: t, width_px: 1280.0, image_speed: speed, view: None }, &mut m, &k());
            t += 0.05;
        }
        assert_eq!(check.state(), PlacementState::Checking);
    }

    #[test]
    fn entering_place_again_checks_anew() {
        let mut m = measured(warped());
        let mut check = PlacementCheck::new(W, H);
        check.start();
        hold(&mut check, &mut m, &warped(), 8.0, 10.0);
        assert_eq!(check.state(), PlacementState::Confirmed);
        check.stop();
        assert_eq!(check.state(), PlacementState::Idle);
        check.start();
        assert_eq!(check.state(), PlacementState::Checking);
        assert_eq!(check.views_taken(), 0);
    }
}
