//! Putting the engine on the bench into a matrix column's state, the way
//! the app gets it there: the step it tells the core (`cmd::STEP`), and the
//! commands the step's panel sends.
//!
//! Every column starts from a session in which everything before the scan
//! is done (the camera calibrated, the laser plane fitted), as when the user
//! opens an earlier step again: a component that must be OFF in a step is
//! then off because of the step, not because it lacks a calibration. With
//! a gyroscope on the bench, its calibration is done too: an OFF cell of a
//! gyro consumer then has a calibrated gyro as its input.

use std::fmt;

use super::probe::Files;
use super::rig::{Hold, Rig, ring_of_holds};
use crate::calib::CalibState;
use crate::e2e_tests::camera::A2;
use crate::engine::cmd;
use crate::frame_out::{h, photo_state};
use crate::spec_tests::matrix::{Column, Step};
use scan_algo::calib_guide::Tilt;
use scan_algo::fusion::GyroState;

/// Views the bench takes by hand before skipping to the solve: the
/// calibration's minimum.
const MANUAL_VIEWS: usize = 8;

/// How long each hold of a scan before its pause lasts (s).
const SCANNING_S: f64 = 0.5;

/// How long the bench turns the phone at most for the gyro calibration.
const GYRO_WARM_UP_S: f64 = 40.0;

/// Why a column's state could not be set up.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum StageError {
    /// The matrix has a sub-state the bench has no recipe for.
    UnknownSubState(Column),
    /// A command the setup sends was refused.
    Refused { column: Column, command: &'static str, reply: String },
    /// The engine did not reach the column's state.
    NotReached { column: Column, why: String },
}

impl fmt::Display for StageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StageError::UnknownSubState(c) => write!(f, "{c}: the bench cannot set up this sub-state"),
            StageError::Refused { column, command, reply } => write!(f, "{column}: {command} refused: {reply}"),
            StageError::NotReached { column, why } => write!(f, "{column}: not reached: {why}"),
        }
    }
}

impl std::error::Error for StageError {}

/// The step name `cmd::STEP` takes.
fn step_arg(step: Step) -> &'static str {
    match step {
        Step::Board => "board",
        Step::Focus => "focus",
        Step::Calibrate => "calibrate",
        Step::Laser => "laser",
        Step::Scan => "scan",
        Step::Saved => "saved",
    }
}

/// Bring `rig` into `column`'s state. The files then are those from just
/// before the column was entered: what entering writes (the checkpoint of a
/// pause) is the column's.
pub(crate) fn enter(rig: &mut Rig, column: &Column) -> Result<Files, StageError> {
    rig.adopt_truth(true);
    let mut s = Setup { rig, column };
    if s.rig.scene().gyro {
        s.calibrate_gyro()?;
    }
    s.send(cmd::STEP, "STEP", step_arg(column.step), |r| r.starts_with("step"))?;
    match (column.step, column.sub.as_deref()) {
        (Step::Board | Step::Focus | Step::Saved, None) | (Step::Calibrate, Some("idle")) | (Step::Laser, Some("idle")) => {}
        (Step::Scan, Some("place")) => {}
        (Step::Calibrate, Some("collecting")) => s.start_calibration()?,
        (Step::Calibrate, Some("solving")) => {
            s.start_calibration()?;
            s.solve()?;
        }
        (Step::Laser, Some("collecting")) => s.send(cmd::PLANE_START, "PLANE_START", "", |r| r.starts_with("laser lines"))?,
        (Step::Scan, Some("running")) => s.start_scan()?,
        (Step::Scan, Some("paused")) => {
            // a scan with points in it, then the pause
            s.start_scan()?;
            s.rig.run(&ring_of_holds(SCANNING_S));
            let before = s.rig.files();
            s.send(cmd::SCAN_STOP, "SCAN_STOP", "", |_| true)?;
            return Ok(before);
        }
        _ => return Err(StageError::UnknownSubState(column.clone())),
    }
    if column.step == Step::Saved {
        // a finished scan: started in SCAN, finished, then the result is on screen
        s.send(cmd::STEP, "STEP", "scan", |r| r.starts_with("step"))?;
        s.start_scan()?;
        s.send(cmd::SCAN_STOP, "SCAN_STOP", "", |_| true)?;
        s.send(cmd::PHOTOS_STOP, "PHOTOS_STOP", "", |_| true)?;
        s.send(cmd::STEP, "STEP", "saved", |r| r.starts_with("step"))?;
    }
    Ok(s.rig.files())
}

/// Whether the calibration solves in frame `out`.
pub(crate) fn solving(out: &[f32]) -> bool {
    out[h::CALIB_STATE] as i32 == CalibState::Solving as i32
}

/// Whether frame `out` is in `column`, read from its header: the step the
/// core reports, and the sub-state from the flags that define it
/// (docs/workflow.md, section 3).
pub(crate) fn frame_in(out: &[f32], column: &Column) -> bool {
    let step = match out[h::STEP] as i32 {
        1 => Step::Board,
        2 => Step::Focus,
        3 => Step::Calibrate,
        4 => Step::Laser,
        5 => Step::Scan,
        6 => Step::Saved,
        _ => return false,
    };
    let sub = match step {
        Step::Calibrate => Some(match out[h::CALIB_STATE] as i32 {
            s if s == CalibState::Solving as i32 => "solving",
            s if s == CalibState::Collecting as i32 => "collecting",
            _ => "idle",
        }),
        Step::Laser => Some(if out[h::PLANE_ACTIVE] == 1.0 { "collecting" } else { "idle" }),
        Step::Scan if out[h::SCAN_ON] == 1.0 => Some("running"),
        Step::Scan if f64::from(out[h::PHOTO_STATE]) != photo_state::OFF => Some("paused"),
        Step::Scan => Some("place"),
        _ => None,
    };
    step == column.step && (column.sub.is_none() || sub == column.sub.as_deref())
}

/// Square-on holds (tilted at most a little) over a 5 × 4 spread of the
/// board's middle: views a person takes by hand.
fn spread_of_holds() -> Vec<Hold> {
    let (cx, cy) = (0.5 * A2.width_mm(), 0.5 * A2.height_mm());
    let step = 1.5 * f64::from(A2.square_mm);
    (0..20)
        .map(|i| {
            let aim_mm = [cx + step * (f64::from(i % 5) - 2.0), cy + step * (f64::from(i / 5) - 1.5)];
            Hold::tilted(aim_mm, Tilt { deg: 6.0, toward_deg: 40.0 * f64::from(i) }, 0.8)
        })
        .collect()
}

struct Setup<'a> {
    rig: &'a mut Rig,
    column: &'a Column,
}

impl Setup<'_> {
    /// Send `code` with `arg`; `accepted` judges the engine's reply.
    fn send(&mut self, code: i32, command: &'static str, arg: &str, accepted: impl Fn(&str) -> bool) -> Result<(), StageError> {
        let reply = self.rig.engine.command(code, arg);
        if accepted(&reply) { Ok(()) } else { Err(StageError::Refused { column: self.column.clone(), command, reply }) }
    }

    fn start_calibration(&mut self) -> Result<(), StageError> {
        self.send(cmd::CALIB_START, "CALIB_START", "", |r| r.starts_with("calibrating"))
    }

    fn start_scan(&mut self) -> Result<(), StageError> {
        self.rig.open_session();
        self.send(cmd::SCAN_START, "SCAN_START", "", |r| r.starts_with("scanning"))
    }

    /// Turn the phone in a step that fits the gyro (LASER) until its
    /// calibration converges. The phone looks at the board beside the
    /// middle, where an object leaves the markers whole: the fit trusts
    /// only poses from enough corners.
    fn calibrate_gyro(&mut self) -> Result<(), StageError> {
        self.send(cmd::STEP, "STEP", "laser", |r| r.starts_with("step"))?;
        let beside = |hold: Hold| Hold { aim_mm: [hold.aim_mm[0], hold.aim_mm[1] + 3.0 * f64::from(A2.square_mm)], ..hold };
        let ring: Vec<Hold> = ring_of_holds(0.8).into_iter().map(beside).collect();
        let rounds = (GYRO_WARM_UP_S / ring.iter().map(|h| h.seconds).sum::<f64>()).ceil() as usize;
        for _ in 0..rounds {
            let frames = self.rig.run(&ring);
            if frames.last().is_some_and(|o| o[h::GYRO_STATE] as i32 >= GyroState::PlatformMount as i32) {
                return self.send(cmd::STEP, "STEP", step_arg(self.column.step), |r| r.starts_with("step"));
            }
        }
        Err(StageError::NotReached { column: self.column.clone(), why: format!("the gyro did not calibrate in {GYRO_WARM_UP_S} s") })
    }

    /// Take views by hand, square on over a spread of the board (a tilted
    /// view at 20 cm leaves too few corners sharp), then skip the remaining
    /// targets, until the engine solves.
    fn solve(&mut self) -> Result<(), StageError> {
        let mut taken = 0;
        for hold in spread_of_holds() {
            self.rig.run(&[hold]);
            if self.rig.engine.command(cmd::CALIB_CAPTURE, "").starts_with("captured") {
                taken += 1;
            }
        }
        if taken < MANUAL_VIEWS {
            return Err(StageError::NotReached { column: self.column.clone(), why: format!("only {taken} views taken by hand") });
        }
        // skip the rest, holding still, until the first frame that solves
        for _ in 0..64 {
            self.rig.engine.command(cmd::CALIB_SKIP, "");
            if self.rig.hold_until(0.5, solving).frames.last().is_some_and(|o| solving(o)) {
                return Ok(());
            }
        }
        Err(StageError::NotReached { column: self.column.clone(), why: "the solve never started".into() })
    }
}
