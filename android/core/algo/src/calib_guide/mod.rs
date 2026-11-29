//! The guided camera calibration: one target pose at a time.
//!
//! The user is never asked to understand coverage or angles. The screen
//! shows one target ([`plan`]) as three things to match, each fixed on
//! screen while the target lasts:
//!
//! - a ring in the middle of the picture the aimed patch of the board must
//!   sit in (where to point the phone),
//! - the ring's size, which the patch must fill (how far away),
//! - a ring for the tilt ball (how to tilt the phone).
//!
//! When all three match, the board is still and its corners sharp for
//! [`GuideCfg::hold_ns`], the frame is captured and the next target is
//! shown. Each match has hysteresis: it is entered within a tolerance and
//! left only beyond a wider one, so a trembling hand does not make the
//! screen flicker between "fits" and "does not fit".

pub mod align;
pub mod next_view;
pub mod plan;

pub use align::{Alignment, align, ball, target_pose};
pub use plan::{PlanCfg, Target, Tilt};

use crate::config::BoardSpec;
use crate::geom::{Intrinsics, Pose};

/// Tolerances of the guidance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuideCfg {
    /// The aimed point counts as in the ring within this many ring radii,
    /// and stops counting beyond `aim_exit`.
    pub aim_enter: f64,
    pub aim_exit: f64,
    /// The distance counts as right within this fraction of the target
    /// distance. The depth of field at 20 cm is about ±2 cm, ±10 %.
    pub range_enter: f64,
    pub range_exit: f64,
    /// The tilt counts as right within this distance of the ball from its
    /// target (sin units: 0.1 ≈ 6°), for a tilted target …
    pub tilt_enter: f64,
    pub tilt_exit: f64,
    /// … and for a square-on one, which only needs to be roughly square-on.
    pub square_on_enter: f64,
    pub square_on_exit: f64,
    /// How long everything must fit, still and sharp, before the frame is
    /// taken: long enough to be deliberate, short enough not to tire.
    pub hold_ns: i64,
    /// The board out of view for longer than this drops the matches.
    pub lost_ns: i64,
    /// The board out of view for shorter than this is detection noise:
    /// the screen goes on showing the last frame's guidance.
    pub no_board_ns: i64,
}

impl Default for GuideCfg {
    fn default() -> Self {
        GuideCfg {
            aim_enter: 0.35,
            aim_exit: 0.6,
            range_enter: 0.07,
            range_exit: 0.11,
            tilt_enter: 0.10,
            tilt_exit: 0.15,
            square_on_enter: 0.17,
            square_on_exit: 0.23,
            hold_ns: 400_000_000,
            lost_ns: 500_000_000,
            no_board_ns: 150_000_000,
        }
    }
}

/// One of the three things a target asks for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Latch(bool);

impl Latch {
    /// In when `err` is within `enter`, out beyond `exit` (or unknown,
    /// NaN), else as it was.
    fn update(&mut self, err: f64, enter: f64, exit: f64) -> bool {
        if err <= enter {
            self.0 = true;
        } else if err.is_nan() || err > exit {
            self.0 = false;
        }
        self.0
    }
}

/// What a target asks for, and which of it holds now.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Fit {
    pub aim: bool,
    pub range: bool,
    pub tilt: bool,
}

impl Fit {
    pub fn all(self) -> bool {
        self.aim && self.range && self.tilt
    }

    /// As bits for the app: 1 aim, 2 distance, 4 tilt.
    pub fn bits(self) -> u8 {
        u8::from(self.aim) | u8::from(self.range) << 1 | u8::from(self.tilt) << 2
    }
}

/// Which way the distance is off, while it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RangeHint {
    Fine,
    TooClose,
    TooFar,
}

/// What became of one target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TargetState {
    Open,
    Done,
    /// The user skipped it.
    Skipped,
}

/// The guidance for one frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Phase {
    /// Every target is done or skipped.
    Finished,
    /// No board pose in this frame.
    NoBoard,
    /// Moving toward the target.
    Aligning { fit: Fit, range: RangeHint },
    /// Everything fits; the hold runs while the board is still and sharp.
    Holding { progress: f64, still: bool, sharp: bool },
    /// The hold is complete: take this frame and report back with
    /// [`Guide::captured`].
    Capture,
}

/// What the guidance needs from one frame with a board pose.
#[derive(Clone, Copy, Debug)]
pub struct Observation<'a> {
    pub pose: &'a Pose,
    /// The camera model of this frame.
    pub k: &'a Intrinsics,
    /// The corners move slowly enough in the image for a view.
    pub still: bool,
    /// Enough of the corners are sharp for a view.
    pub sharp: bool,
}

/// The guidance state for a whole calibration.
#[derive(Clone, Debug)]
pub struct Guide {
    cfg: GuideCfg,
    plan_cfg: PlanCfg,
    spec: BoardSpec,
    targets: Vec<(Target, TargetState)>,
    /// Rejected solves that added targets.
    extra_rounds: usize,
    /// The skipped targets were offered again once.
    reopened: bool,
    /// The distance of the first captured view: every later target is
    /// held there, where the focus is locked.
    range_mm: Option<f64>,
    aim: Latch,
    range: Latch,
    tilt: Latch,
    hold_ns: i64,
    last_ts: Option<i64>,
    lost_since: Option<i64>,
    last: Option<Alignment>,
    /// The phase of the last frame with a board, kept through a short dropout.
    last_phase: Phase,
}

impl Guide {
    /// Only the plan's square-on targets: the board's shape measured anew
    /// through a camera held fixed needs no tilt.
    pub fn keep_square_on(&mut self) {
        self.targets.retain(|(t, _)| t.tilt.is_square_on());
    }

    pub fn new(spec: BoardSpec, cfg: GuideCfg, plan_cfg: PlanCfg) -> Self {
        let targets = plan::plan(&spec, &plan_cfg).into_iter().map(|t| (t, TargetState::Open)).collect();
        Guide {
            cfg,
            plan_cfg,
            spec,
            targets,
            extra_rounds: 0,
            reopened: false,
            range_mm: None,
            aim: Latch::default(),
            range: Latch::default(),
            tilt: Latch::default(),
            hold_ns: 0,
            last_ts: None,
            lost_since: None,
            last: None,
            last_phase: Phase::NoBoard,
        }
    }

    pub fn cfg(&self) -> &GuideCfg {
        &self.cfg
    }

    /// The patch's half side (mm).
    pub fn patch_half_mm(&self) -> f64 {
        f64::from(plan::patch_half_squares(&self.spec)) * f64::from(self.spec.square_mm)
    }

    /// The plan the targets come from.
    pub fn plan_cfg(&self) -> &PlanCfg {
        &self.plan_cfg
    }

    pub fn targets(&self) -> impl ExactSizeIterator<Item = &(Target, TargetState)> {
        self.targets.iter()
    }

    /// The index of the target on screen: the first open one.
    pub fn current_index(&self) -> Option<usize> {
        self.targets.iter().position(|(_, s)| *s == TargetState::Open)
    }

    pub fn current(&self) -> Option<&Target> {
        self.current_index().map(|i| &self.targets[i].0)
    }

    pub fn done(&self) -> usize {
        self.count(TargetState::Done)
    }

    pub fn skipped(&self) -> usize {
        self.count(TargetState::Skipped)
    }

    /// Targets still to take.
    pub fn open(&self) -> usize {
        self.count(TargetState::Open)
    }

    fn count(&self, state: TargetState) -> usize {
        self.targets.iter().filter(|(_, s)| *s == state).count()
    }

    pub fn finished(&self) -> bool {
        self.current_index().is_none()
    }

    /// The distance every target after the first is held at, once known.
    pub fn range_mm(&self) -> Option<f64> {
        self.range_mm
    }

    /// The last frame's alignment against the current target.
    pub fn alignment(&self) -> Option<&Alignment> {
        self.last.as_ref()
    }

    /// Bits of the targets in `state`, in plan order (at most 32).
    pub fn mask(&self, state: TargetState) -> u32 {
        self.targets.iter().take(32).enumerate().filter(|(_, (_, s))| *s == state).fold(0, |m, (i, _)| m | 1 << i)
    }

    /// Advance with a frame at `ts_ns`: `None` when no board pose was found.
    fn step_inner(&mut self, ts_ns: i64, obs: Option<Observation<'_>>) -> Phase {
        let dt = self.last_ts.map_or(0, |t| (ts_ns - t).clamp(0, 200_000_000));
        self.last_ts = Some(ts_ns);
        let Some(target) = self.current().copied() else {
            self.last = None;
            return Phase::Finished;
        };
        let Some(obs) = obs else {
            let since = *self.lost_since.get_or_insert(ts_ns);
            if ts_ns - since > self.cfg.lost_ns {
                self.reset_fit();
                self.last = None;
            }
            // a frame or two without a board is detection noise, not a lost
            // board: the screen keeps what it showed, the hold waits
            return if ts_ns - since >= self.cfg.no_board_ns { Phase::NoBoard } else { self.last_phase };
        };
        self.lost_since = None;
        let half_mm = self.patch_half_mm();
        let a = &*self.last.insert(align(obs.pose, obs.k, &target, half_mm, self.range_mm));
        let c = &self.cfg;
        let (tilt_enter, tilt_exit) =
            if target.tilt.is_square_on() { (c.square_on_enter, c.square_on_exit) } else { (c.tilt_enter, c.tilt_exit) };
        let fit = Fit {
            aim: self.aim.update(a.aim_err, c.aim_enter, c.aim_exit),
            // the first view sets the distance: any distance the corners are sharp at
            range: self.range_mm.is_none() || self.range.update((a.range_ratio - 1.0).abs(), c.range_enter, c.range_exit),
            tilt: self.tilt.update(a.tilt_err, tilt_enter, tilt_exit),
        };
        if !fit.all() {
            self.hold_ns = 0;
            let range = match () {
                _ if fit.range => RangeHint::Fine,
                _ if a.range_ratio < 1.0 => RangeHint::TooClose,
                _ => RangeHint::TooFar,
            };
            return Phase::Aligning { fit, range };
        }
        if obs.still && obs.sharp {
            self.hold_ns += dt;
        }
        if self.hold_ns >= self.cfg.hold_ns {
            return Phase::Capture;
        }
        Phase::Holding { progress: self.hold_ns as f64 / self.cfg.hold_ns as f64, still: obs.still, sharp: obs.sharp }
    }

    /// The phase of the last frame with a board: what the screen keeps
    /// showing (fits, hold) while the board is briefly lost; [`Phase::NoBoard`]
    /// once the fit was reset.
    pub fn held_phase(&self) -> Phase {
        self.last_phase
    }

    /// [`Self::step_inner`], remembering the phase for frames without a board.
    pub fn step(&mut self, ts_ns: i64, obs: Option<Observation<'_>>) -> Phase {
        let phase = self.step_inner(ts_ns, obs);
        if !matches!(phase, Phase::NoBoard | Phase::Capture) {
            self.last_phase = phase;
        }
        phase
    }

    /// The frame of the last [`Phase::Capture`] went into the calibration:
    /// the target is done, the next one is shown.
    pub fn captured(&mut self) {
        if let Some(i) = self.current_index() {
            self.targets[i].1 = TargetState::Done;
            if self.range_mm.is_none() {
                self.range_mm = self.last.as_ref().map(|a| a.range_mm);
            }
        }
        self.reset_fit();
    }

    /// The user cannot reach the current target.
    pub fn skip(&mut self) {
        if let Some(i) = self.current_index() {
            self.targets[i].1 = TargetState::Skipped;
        }
        self.reset_fit();
    }

    /// A solve was rejected: four more targets, steeper and elsewhere on
    /// the board. Returns how many were added.
    pub fn add_targets(&mut self) -> usize {
        self.extra_rounds += 1;
        let more = plan::extra(&self.spec, &self.plan_cfg, self.extra_rounds);
        let n = more.len();
        self.targets.extend(more.into_iter().map(|t| (t, TargetState::Open)));
        self.reset_fit();
        n
    }

    /// The targets a solve found would help most ([`next_view`]), after a
    /// solve that did not pin the camera or the board's shape down.
    /// Returns how many.
    pub fn add_planned(&mut self, targets: Vec<Target>) -> usize {
        self.extra_rounds += 1;
        let n = targets.len();
        self.targets.extend(targets.into_iter().map(|t| (t, TargetState::Open)));
        self.reset_fit();
        n
    }

    /// Rejected solves so far that added targets.
    pub fn extra_rounds(&self) -> usize {
        self.extra_rounds
    }

    /// Collecting goes on after a pause: the phone has moved meanwhile, so
    /// nothing fits until a frame shows it does, and the hold starts anew.
    pub fn resume(&mut self) {
        self.reset_fit();
        self.last_ts = None;
    }

    /// The skipped targets are needed after all (too few views to solve):
    /// they are open again, once per calibration. Returns how many.
    pub fn reopen_skipped(&mut self) -> usize {
        if self.reopened {
            return 0;
        }
        self.reopened = true;
        let mut n = 0;
        for (_, s) in self.targets.iter_mut().filter(|(_, s)| *s == TargetState::Skipped) {
            *s = TargetState::Open;
            n += 1;
        }
        self.reset_fit();
        n
    }

    /// Whatever was measured against the target on screen no longer holds:
    /// another target comes, or the phone moved while paused.
    fn reset_fit(&mut self) {
        self.aim = Latch::default();
        self.range = Latch::default();
        self.tilt = Latch::default();
        self.hold_ns = 0;
        self.lost_since = None;
        self.last = None;
        self.last_phase = Phase::NoBoard;
    }
}

#[cfg(test)]
mod tests {
    use super::align::tests::{k, pose_at};
    use super::*;

    fn a2() -> BoardSpec {
        BoardSpec { squares_x: 8, squares_y: 10, square_mm: 45.0, marker_mm: 33.3, dict: 5 }
    }

    fn guide() -> Guide {
        Guide::new(a2(), GuideCfg::default(), PlanCfg::default())
    }

    const FRAME: i64 = 33_000_000;

    /// Hold the camera exactly on the current target at `range` until the
    /// guide asks for the capture; the frames it took.
    fn hold(g: &mut Guide, t0: &mut i64, range: f64) -> usize {
        let target = *g.current().unwrap();
        let pose = pose_at(target.aim_mm, range, target.tilt, 20.0);
        for n in 1..100 {
            *t0 += FRAME;
            if g.step(*t0, Some(Observation { pose: &pose, k: &k(), still: true, sharp: true })) == Phase::Capture {
                g.captured();
                return n;
            }
        }
        panic!("never captured");
    }

    #[test]
    fn holding_each_target_still_walks_through_the_plan() {
        let mut g = guide();
        let mut t = 0;
        let n = g.targets().len();
        for i in 0..n {
            assert_eq!(g.current_index(), Some(i));
            let frames = hold(&mut g, &mut t, 210.0);
            // ~0.4 s at 30 fps, after the first frame that starts the clock
            assert!((12..=15).contains(&frames), "{frames}");
        }
        assert!(g.finished());
        assert_eq!(g.done(), n);
        assert_eq!(g.range_mm().map(f64::round), Some(210.0));
        assert_eq!(g.step(t + FRAME, None), Phase::Finished);
    }

    #[test]
    fn after_the_first_view_the_distance_must_stay() {
        let mut g = guide();
        let mut t = 0;
        hold(&mut g, &mut t, 200.0);
        let target = *g.current().unwrap();
        let far = pose_at(target.aim_mm, 240.0, target.tilt, 0.0);
        t += FRAME;
        let phase = g.step(t, Some(Observation { pose: &far, k: &k(), still: true, sharp: true }));
        assert!(
            matches!(phase, Phase::Aligning { fit: Fit { aim: true, range: false, tilt: true }, range: RangeHint::TooFar }),
            "{phase:?}"
        );
    }

    #[test]
    fn a_trembling_hand_does_not_flicker_the_fit() {
        let mut g = guide();
        let mut t = 0;
        hold(&mut g, &mut t, 200.0);
        let target = *g.current().unwrap();
        // the aim wobbles between 0.3 and 0.5 ring radii around the target:
        // entered once, it holds
        let mut changes = 0;
        let mut last = None;
        for i in 0..60 {
            let off = if i % 2 == 0 { 0.3 } else { 0.5 } * 45.0;
            let pose = pose_at([target.aim_mm[0] + off, target.aim_mm[1]], 200.0, target.tilt, 0.0);
            t += FRAME;
            let fit = match g.step(t, Some(Observation { pose: &pose, k: &k(), still: false, sharp: true })) {
                Phase::Aligning { fit, .. } => fit.aim,
                Phase::Holding { .. } => true,
                p => panic!("{p:?}"),
            };
            if last.is_some_and(|l| l != fit) {
                changes += 1;
            }
            last = Some(fit);
        }
        assert_eq!(changes, 0);
    }

    #[test]
    fn moving_pauses_the_hold_and_leaving_the_target_restarts_it() {
        let mut g = guide();
        let target = *g.current().unwrap();
        let on = pose_at(target.aim_mm, 200.0, target.tilt, 0.0);
        let cam = k();
        let obs = |still| Observation { pose: &on, k: &cam, still, sharp: true };
        let mut t = 0;
        for _ in 0..7 {
            t += FRAME;
            g.step(t, Some(obs(true)));
        }
        let Phase::Holding { progress, .. } = g.step(t + FRAME, Some(obs(false))) else { panic!() };
        t += FRAME;
        assert!(progress > 0.4 && progress < 0.8, "{progress}");
        // still moving: the hold waits, it does not start over
        t += FRAME;
        let Phase::Holding { progress: p2, still: false, .. } = g.step(t, Some(obs(false))) else { panic!() };
        assert_eq!(progress, p2);
        // aimed far off: it does
        let off = pose_at([target.aim_mm[0] + 60.0, target.aim_mm[1]], 200.0, target.tilt, 0.0);
        t += FRAME;
        assert!(matches!(g.step(t, Some(Observation { pose: &off, k: &k(), still: true, sharp: true })), Phase::Aligning { .. }));
        t += FRAME;
        let Phase::Holding { progress: p3, .. } = g.step(t, Some(obs(true))) else { panic!() };
        assert!(p3 < 0.1);
    }

    #[test]
    fn skipping_and_rejections_never_leave_the_user_without_a_target() {
        let mut g = guide();
        let n = g.targets().len();
        for _ in 0..n {
            g.skip();
        }
        assert!(g.finished());
        assert_eq!(g.skipped(), n);
        assert_eq!(g.add_targets(), 4);
        assert_eq!(g.current_index(), Some(n));
        assert!(!g.current().unwrap().tilt.is_square_on());
        assert_eq!(g.mask(TargetState::Skipped), (1 << n) - 1);
    }

    #[test]
    fn losing_the_board_briefly_keeps_the_fit() {
        let mut g = guide();
        let target = *g.current().unwrap();
        let on = pose_at(target.aim_mm, 200.0, target.tilt, 0.0);
        let mut t = 0;
        for _ in 0..5 {
            t += FRAME;
            g.step(t, Some(Observation { pose: &on, k: &k(), still: true, sharp: true }));
        }
        // a dropped detection shows what was shown; the hold does not advance
        t += FRAME;
        let shown = g.step(t, None);
        assert!(matches!(shown, Phase::Holding { .. }), "{shown:?}");
        // gone longer: said so, the fit still kept
        for _ in 0..8 {
            t += FRAME;
        }
        assert_eq!(g.step(t, None), Phase::NoBoard);
        t += FRAME;
        assert!(matches!(g.step(t, Some(Observation { pose: &on, k: &k(), still: true, sharp: true })), Phase::Holding { .. }));
    }
}
