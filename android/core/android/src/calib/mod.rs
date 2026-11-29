//! The camera calibration: guided views, solved on a background thread so
//! the viewfinder keeps going (`solve`).
//!
//! The views come from [`scan_algo::calib_guide`]: the user is shown one
//! target pose at a time and the view is taken when it is held there,
//! still and sharp. When every target is done (or skipped), the set is
//! solved, the camera and the board's shape together. A solve that does
//! not pin either down adds the targets that help most (the solve picks
//! them from its covariance; a few steeper ones after other rejections) and
//! goes on collecting by itself, up to [`MAX_EXTRA_ROUNDS`] times; only
//! then does the calibration stop and ask for a fresh start.
//!
//! ```text
//!            start                 every target done or skipped
//!   Idle ──────────▶ Collecting ──────────────────────────────▶ Solving
//!    ▲  ▲             │    ▲  ▲                                 │     │
//!    │  │       pause │    │  └──── rejected, targets added ────┘     │
//!    │  │             ▼    │ start                          saved │     │ rejected, no rounds left
//!    │  │            Paused                                       ▼     ▼
//!    │  └─ reset ─────────────────────────────────────────────── Saved  Rejected
//!    └──── reset / start ◀─────────────────────────────────────────────┘
//! ```

#[cfg(feature = "recording")]
pub mod record;
mod solve;

use std::thread::JoinHandle;

use opencv::core::{Point2f, Vector};
use opencv::prelude::*;
use scan_algo::calib_guide::next_view::{NextPoses, Optimism};
use scan_algo::calib_guide::{Guide, GuideCfg, Observation, Phase, PlanCfg, TargetState};
use scan_algo::config::BoardSpec;
use scan_algo::geom::{Intrinsics, Pose};

pub use solve::{Calibration, Outcome, Rejection};
use solve::{Limits, Planning, ViewCorners};

/// Where the calibration is, as the app reads it from `h::CALIB_STATE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibState {
    Idle = 0,
    Collecting = 1,
    Solving = 2,
    Saved = 3,
    /// The last solve was rejected and no extra round is left.
    Rejected = 4,
    /// Collection stopped by the user or by another mode; the views are kept.
    Paused = 5,
}

/// How a `start` began.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Start {
    Fresh,
    /// Went on with the views already collected.
    Resumed,
}

/// Rejected solves that add targets before the calibration gives up.
pub const MAX_EXTRA_ROUNDS: usize = 4;
/// Fewest views a solve is tried with: fewer cannot pin K and the
/// distortion down from partial views.
pub const MIN_VIEWS: usize = 8;
/// Views a shape-only pass needs at least (`start_remeasure`): the five
/// square-on targets, one of them skipped.
pub const REMEASURE_MIN_VIEWS: usize = 4;
/// After this many views the corners per view are checked
/// (`T-3-too-few-corners`) …
pub const EARLY_CHECK_VIEWS: usize = 3;
/// … and a median below this many sharp corners stops the pass before it
/// gets long: fewer pin the focal length down only from several times the
/// planned views.
pub const EARLY_MIN_CORNERS: usize = 15;

/// One frame offered to the calibration while it collects.
pub struct Frame<'a> {
    pub ts_ns: i64,
    pub wh: (u32, u32),
    /// The board's pose and the camera model it was solved with; `None`
    /// without a board.
    pub pose: Option<(&'a Pose, &'a Intrinsics)>,
    /// The detected corners sharp enough to calibrate with.
    pub sharp_corners: &'a Vector<Point2f>,
    pub sharp_ids: &'a Vector<i32>,
    /// The detected corners whose sharpness could be measured (not those
    /// too near the frame's edge), sharp or not.
    pub measured_corners: usize,
    /// How fast the corners move in the image (px/s at
    /// [`ImageMotion::REF_WIDTH`](scan_algo::image_motion::ImageMotion::REF_WIDTH));
    /// `None` until two frames saw the board.
    pub image_speed: Option<f64>,
    /// The lens does not report stationary at its lock: no view is taken.
    pub lens_moving: bool,
}

/// The fastest image motion (px/s at the reference width) a view is taken
/// at. Stricter than a scan frame's gate: the rolling shutter shears a
/// moving picture (at 20 ms readout, 1 px top to bottom per 50 px/s at the
/// analysis width) and a long exposure smears it, and both would go into K
/// rather than average out over 13 views. 75 px/s is 50 px/s at 1280 px.
pub const MAX_IMAGE_SPEED_PX_S: f64 = 75.0;

/// What a frame did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    /// Not collecting.
    Idle,
    /// The guidance's phase; [`Phase::Capture`] means the view was taken.
    Guided(Phase),
}

pub struct LiveCalibrator {
    spec: BoardSpec,
    /// A shape-only pass through this camera (`start_remeasure`).
    fixed_k: Option<Intrinsics>,
    min_corners: usize,
    state: CalibState,
    guide: Guide,
    views: Vec<ViewCorners>,
    wh: Option<(u32, u32)>,
    job: Option<JoinHandle<Outcome>>,
    rejection: Option<Rejection>,
    last_rms: Option<f64>,
    /// The stillest frame of the hold so far, with its speed: the view
    /// taken when the hold is full.
    stillest: Option<(f64, ViewCorners)>,
    /// The shortfall predicted for the poses asked for last, to learn
    /// [`Self::optimism`] from once their views are solved.
    predicted: Option<f64>,
    /// How far the rounds fell short of their predictions: learnt over the
    /// calibrator's life, as it is the person's hand and the phone's camera.
    optimism: Optimism,
    /// The latest frame held too few corners in view to judge their
    /// sharpness: the board is too coarse for the picture, not blurred.
    few_corners: bool,
    /// The focal length of the latest posed frame (px), for the square
    /// size [`Rejection::TooFewCorners`] names.
    fx: Option<f64>,
    /// *Continue anyway* was chosen on [`Rejection::TooFewCorners`]: it is
    /// not raised again for this set.
    few_corners_accepted: bool,
    /// The estimate of the last rejected solve and the views there were
    /// then, for [`Self::more_poses`].
    more: Option<(usize, usize)>,
}

impl LiveCalibrator {
    pub fn new(spec: BoardSpec) -> Self {
        LiveCalibrator {
            spec,
            fixed_k: None,
            min_corners: 8,
            state: CalibState::Idle,
            guide: new_guide(spec),
            views: Vec::new(),
            wh: None,
            job: None,
            rejection: None,
            last_rms: None,
            stillest: None,
            predicted: None,
            optimism: Optimism::PRIOR,
            few_corners: false,
            fx: None,
            few_corners_accepted: false,
            more: None,
        }
    }

    /// Another board: its targets are other points, so the set starts over.
    pub fn set_board(&mut self, spec: BoardSpec) {
        if spec != self.spec {
            self.spec = spec;
            self.reset();
        }
    }

    pub fn state(&self) -> CalibState {
        self.state
    }

    /// Corners a view needs to count.
    pub fn min_corners(&self) -> usize {
        self.min_corners
    }

    /// Collecting views from the stream.
    pub fn collecting(&self) -> bool {
        self.state == CalibState::Collecting
    }

    pub fn solving(&self) -> bool {
        self.state == CalibState::Solving
    }

    /// Views taken.
    pub fn count(&self) -> usize {
        self.views.len()
    }

    /// The guidance: the targets and how the camera stands against the current one.
    pub fn guide(&self) -> &Guide {
        &self.guide
    }

    /// Why the last solve was rejected, while the calibration either
    /// stopped on it or collects the targets it added.
    pub fn rejection(&self) -> Option<&Rejection> {
        self.rejection.as_ref()
    }

    pub fn last_rms(&self) -> Option<f64> {
        self.last_rms
    }

    /// The latest frame had too few corners in view for a view, sharp or
    /// not (see [`Frame::measured_corners`]).
    pub fn few_corners(&self) -> bool {
        self.few_corners
    }

    /// About how many more views the last rejected solve still needs,
    /// counting down as views are taken; `None` before a rejected solve.
    pub fn more_poses(&self) -> Option<usize> {
        self.more.map(|(more, at)| more.saturating_sub(self.views.len().saturating_sub(at)))
    }

    /// The last rejection stopped the calibration: only a fresh start helps.
    pub fn exhausted(&self) -> bool {
        self.state == CalibState::Rejected
    }

    /// Collect views: go on with a paused set, or begin anew. Refused
    /// (None) while a solve runs.
    pub fn start(&mut self) -> Option<Start> {
        let how = match self.state {
            CalibState::Solving => return None,
            CalibState::Collecting => Start::Resumed,
            CalibState::Paused if !self.guide.finished() || !self.views.is_empty() => {
                // a start on a pass stopped for too few corners is *Continue anyway*
                self.few_corners_accepted |= matches!(self.rejection, Some(Rejection::TooFewCorners { .. }));
                self.guide.resume();
                Start::Resumed
            }
            _ => {
                self.fixed_k = None;
                self.clear_views();
                Start::Fresh
            }
        };
        self.state = CalibState::Collecting;
        Some(how)
    }

    /// Measure the board's shape again with the camera held at `k`: the
    /// square-on targets, then the next best poses for the shape
    /// (`T-3-remeasure`). Drops any views collected so far.
    pub fn start_remeasure(&mut self, k: Intrinsics) -> Option<Start> {
        if self.state == CalibState::Solving {
            return None;
        }
        self.fixed_k = Some(k);
        self.clear_views();
        self.state = CalibState::Collecting;
        Some(Start::Fresh)
    }

    fn min_views(&self) -> usize {
        if self.fixed_k.is_some() { REMEASURE_MIN_VIEWS } else { MIN_VIEWS }
    }

    /// Stop collecting and keep the views, for a later `start`.
    pub fn pause(&mut self) {
        if self.state == CalibState::Collecting {
            self.state = CalibState::Paused;
        }
    }

    /// Back to idle with no views. A solve still running is abandoned: its
    /// views belong to the set being dropped (another camera, focus or
    /// board), so its result must never be saved. The thread finishes on
    /// its own.
    pub fn reset(&mut self) {
        self.job = None;
        self.fixed_k = None;
        self.clear_views();
        self.state = CalibState::Idle;
        self.last_rms = None;
    }

    fn clear_views(&mut self) {
        self.views.clear();
        self.stillest = None;
        self.wh = None;
        self.guide = new_guide(self.spec);
        self.rejection = None;
        self.predicted = None;
        self.few_corners_accepted = false;
        self.more = None;
        if self.fixed_k.is_some() {
            self.guide.keep_square_on();
        }
    }

    /// The user cannot reach the current target: go on with the next.
    pub fn skip(&mut self) {
        if self.state == CalibState::Collecting {
            self.guide.skip();
            self.stillest = None;
        }
    }

    /// Guide with one frame, and take it as a view when its target is held.
    pub fn step(&mut self, f: &Frame<'_>) -> Step {
        if self.state != CalibState::Collecting {
            return Step::Idle;
        }
        if self.wh.is_some_and(|wh| wh != f.wh) {
            // views of one solve share one resolution; the app keeps the
            // size while views are held, so the camera refused it after a
            // resume: start over, and say why
            self.clear_views();
            self.rejection = Some(Rejection::SizeChanged);
        }
        let sharp_count = f.sharp_corners.len();
        // the first view sets the distance of all others: when it looks
        // square-on at the board, most of its corners must be sharp, so it
        // is taken where the focus is (a tilted view is sharp in a strip only)
        let first_square_on = self.guide.range_mm().is_none() && self.guide.current().is_some_and(|t| t.tilt.is_square_on());
        let sharp = sharp_count >= self.min_corners && (!first_square_on || 5 * sharp_count >= 4 * f.measured_corners);
        self.few_corners = f.pose.is_some() && f.measured_corners < self.min_corners;
        if let Some((_, k)) = f.pose {
            self.fx = Some(k.fx);
        }
        let speed = f.image_speed.filter(|v| v.is_finite());
        let still = speed.is_some_and(|v| v <= MAX_IMAGE_SPEED_PX_S) && !f.lens_moving;
        let obs = f.pose.map(|(pose, k)| Observation { pose, k, still, sharp });
        let phase = self.guide.step(f.ts_ns, obs);
        match phase {
            Phase::Holding { .. } | Phase::Capture => {
                // the hold ran only on still frames with enough sharp corners;
                // of those, the one that moved least is the view: a hand's
                // tremor passes through slower and faster moments
                if let Some(v) = speed.filter(|_| still && sharp)
                    && self.stillest.as_ref().is_none_or(|(best, _)| v < *best)
                {
                    self.stillest = Some((v, ViewCorners { corners: f.sharp_corners.to_vec(), ids: f.sharp_ids.to_vec() }));
                }
            }
            // a hold that broke starts its search for the stillest frame anew
            _ => self.stillest = None,
        }
        if phase == Phase::Capture {
            let view = self
                .stillest
                .take()
                .map_or_else(|| ViewCorners { corners: f.sharp_corners.to_vec(), ids: f.sharp_ids.to_vec() }, |(_, v)| v);
            self.wh = Some(f.wh);
            self.views.push(view);
            self.guide.captured();
            self.check_corners_early();
        }
        Step::Guided(phase)
    }

    /// Too few sharp corners in the first views (`T-3-too-few-corners`):
    /// the pass stops with its views kept, before it gets long.
    fn check_corners_early(&mut self) {
        if self.few_corners_accepted || self.fixed_k.is_some() || self.views.len() != EARLY_CHECK_VIEWS {
            return;
        }
        let mut corners: Vec<usize> = self.views.iter().map(|v| v.corners.len()).collect();
        corners.sort_unstable();
        let median = corners[corners.len() / 2];
        if median >= EARLY_MIN_CORNERS {
            return;
        }
        let max_square_mm = match (self.guide.range_mm(), self.wh, self.fx) {
            (Some(d), Some((w, _)), Some(fx)) => solve::max_square_mm(d, w, fx),
            _ => f64::NAN,
        };
        self.rejection =
            Some(Rejection::TooFewCorners { rms: f64::NAN, corners: median, max_square_mm, more: 0, next: NextPoses::default() });
        self.state = CalibState::Paused;
    }

    /// Take the current frame as a view by hand (expert mode), whatever
    /// the target. False when it has too few sharp corners.
    pub fn capture_now(&mut self, sharp_corners: &Vector<Point2f>, sharp_ids: &Vector<i32>, wh: (u32, u32)) -> bool {
        if self.state != CalibState::Collecting || sharp_corners.len() < self.min_corners || self.wh.is_some_and(|w| w != wh) {
            return false;
        }
        self.wh = Some(wh);
        self.views.push(ViewCorners { corners: sharp_corners.to_vec(), ids: sharp_ids.to_vec() });
        true
    }

    /// Start the background solve once every target is done or skipped.
    /// With a `surface_degree` the board's shape is measured along; while
    /// rounds of targets are left, a shape the views do not determine asks
    /// for more of them, like a K they do not. `gyro_open`: the phone has
    /// a gyro that is not fitted yet; while rounds are left, a solve in its
    /// other gates asks for tilted poses (turning the phone is what the
    /// fit needs).
    pub fn maybe_solve(&mut self, seed: Intrinsics, surface_degree: Option<u8>, gyro_open: bool) -> bool {
        if self.state != CalibState::Collecting || !self.guide.finished() {
            return false;
        }
        let min_views = self.min_views();
        let Some(wh) = self.wh.filter(|_| self.views.len() >= min_views) else {
            // too few views to try: the skipped targets are needed after all
            self.rejected(Rejection::TooFewViews { usable: self.views.len(), needed: min_views });
            return false;
        };
        self.state = CalibState::Solving;
        let views: Vec<ViewCorners> = self.views.iter().map(|v| ViewCorners { corners: v.corners.clone(), ids: v.ids.clone() }).collect();
        let surface_required = surface_degree.is_some() && self.guide.extra_rounds() < MAX_EXTRA_ROUNDS;
        let planning = self.guide.range_mm().map(|range_mm| Planning {
            range_mm,
            cfg: *self.guide.plan_cfg(),
            taken: self.guide.targets().filter(|(_, s)| *s == TargetState::Done).map(|(t, _)| *t).collect(),
            optimism: self.optimism,
        });
        if let Some(k) = self.fixed_k.filter(|k| (k.width, k.height) != (f64::from(wh.0), f64::from(wh.1))) {
            // K holds only at the size it was measured at
            log::warn!("shape pass at {wh:?} through a calibration at {}x{}", k.width, k.height);
            self.state = CalibState::Collecting;
            self.clear_views();
            self.rejection = Some(Rejection::SizeChanged);
            return false;
        }
        let gyro_required = gyro_open && self.fixed_k.is_none() && self.guide.extra_rounds() < MAX_EXTRA_ROUNDS;
        let views_left = MAX_EXTRA_ROUNDS.saturating_sub(self.guide.extra_rounds()) * solve::NEXT_POSES;
        let limits = Limits {
            min_corners: self.min_corners,
            min_views,
            surface_degree,
            surface_required,
            planning,
            fixed_k: self.fixed_k,
            gyro_required,
            views_left,
            few_corners_accepted: self.few_corners_accepted,
        };
        let spec = self.spec;
        self.job = Some(std::thread::spawn(move || {
            solve::solve(spec, &views, wh, seed, limits).unwrap_or_else(|e| Outcome::Rejected(Rejection::SolverFailed(e.to_string())))
        }));
        true
    }

    /// A rejection adds targets and collects on, until no round is left.
    /// Too few views first brings back the targets the user skipped; a
    /// board moved during the pass starts the poses again.
    fn rejected(&mut self, r: Rejection) {
        self.last_rms = r.rms().or(self.last_rms);
        if matches!(r, Rejection::BoardMoved { .. }) {
            // views of two shapes: the poses start again
            self.clear_views();
            self.rejection = Some(r);
            self.state = CalibState::Collecting;
            return;
        }
        let too_few = matches!(r, Rejection::TooFewViews { .. });
        // stopped for too few corners: the views stay, and *Continue
        // anyway* collects the poses asked for here
        let stop = matches!(r, Rejection::TooFewCorners { .. });
        // the poses the solve found would help most, if it could tell
        let next = match &r {
            Rejection::FocalUncertain { next, .. }
            | Rejection::ShapeUncertain { next, .. }
            | Rejection::GyroUnfitted { next, .. }
            | Rejection::TooFewCorners { next, .. } => next.clone(),
            _ => NextPoses::default(),
        };
        self.more = match &r {
            Rejection::FocalUncertain { more, .. } | Rejection::ShapeUncertain { more, .. } | Rejection::TooFewCorners { more, .. } => {
                Some((*more, self.views.len()))
            }
            _ => None,
        };
        // the round just solved, against what was predicted for it
        if let Some(predicted) = self.predicted.take().filter(|_| next.open > 0.0) {
            self.optimism = self.optimism.learnt(predicted, next.open);
        }
        self.rejection = Some(r);
        if too_few && self.guide.reopen_skipped() > 0 {
            self.state = CalibState::Collecting;
        } else if self.guide.extra_rounds() < MAX_EXTRA_ROUNDS {
            if next.targets.is_empty() {
                self.guide.add_targets();
            } else {
                self.predicted = Some(next.predicted);
                self.guide.add_planned(next.targets);
            }
            self.state = if stop { CalibState::Paused } else { CalibState::Collecting };
        } else {
            self.state = CalibState::Rejected;
        }
    }

    /// The finished background solve, if any: a saved one ends the set, a
    /// rejected one adds targets or stops the calibration.
    pub fn poll(&mut self) -> Option<Outcome> {
        if !self.job.as_ref()?.is_finished() {
            return None;
        }
        let out = self.job.take()?.join().unwrap_or_else(|_| Outcome::Rejected(Rejection::SolverFailed("solver panicked".into())));
        match &out {
            Outcome::Solved(c) => {
                self.last_rms = Some(c.rms);
                self.views.clear();
                self.rejection = None;
                self.more = None;
                self.state = CalibState::Saved;
            }
            Outcome::Rejected(r) => self.rejected(r.clone()),
        }
        Some(out)
    }
}

fn new_guide(spec: BoardSpec) -> Guide {
    Guide::new(spec, GuideCfg::default(), PlanCfg::default())
}

#[cfg(test)]
mod tests;
