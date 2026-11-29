//! Leaving a step and coming back (docs/workflow.md, section 5,
//! `T-nav-leave-stops`): the core pauses what the step runs on every
//! `cmd::STEP` that names another step, keeps what was collected, and
//! nothing resumes on return until *Resume* or *Start*.

use super::calibrate::{calibrating, take_views};
use super::laser::{EMPTY_BOARD, collecting, lines, varied_holds};
use super::rig::ring_of_holds;
use super::scan::{points, scanning, sweeps, with_points};
use crate::calib::CalibState;
use crate::engine::cmd;
use crate::frame_out::{h, photo_state};

fn step(rig: &mut super::rig::Rig, name: &str) {
    let reply = rig.engine.command(cmd::STEP, name);
    assert!(reply.starts_with("step"), "{reply}");
}

// spec: T-nav-leave-stops, T-3-pause
#[test]
fn calibration_views_wait_for_resume_after_a_return() {
    let mut rig = calibrating("nav_calibration");
    take_views(&mut rig, 2);
    let count = rig.last_frame().unwrap()[h::CALIB_COUNT];
    step(&mut rig, "focus");
    rig.run(&ring_of_holds(0.5));
    step(&mut rig, "calibrate");
    let frames = rig.run(&ring_of_holds(0.8));
    assert!(frames.iter().all(|o| o[h::CALIB_STATE] as i32 != CalibState::Collecting as i32), "collecting again without Resume");
    assert!(frames.iter().all(|o| o[h::CALIB_COUNT] == count), "views changed: {count} before");
    rig.engine.command(cmd::CALIB_START, "");
    let frames = rig.run(&ring_of_holds(0.0)[..1]);
    assert!(frames.iter().any(|o| o[h::CALIB_STATE] as i32 == CalibState::Collecting as i32), "Resume did not resume");
}

// spec: T-nav-leave-stops, T-4-pause
#[test]
fn laser_lines_wait_for_resume_after_a_return() {
    let mut rig = collecting("nav_plane", EMPTY_BOARD);
    let frames = rig.run(&varied_holds(3));
    let n = lines(frames.last().unwrap());
    assert!(n >= 2.0, "only {n} lines before leaving");
    step(&mut rig, "scan");
    rig.run(&varied_holds(1));
    step(&mut rig, "laser");
    let frames = rig.run(&varied_holds(3));
    assert!(frames.iter().all(|o| o[h::PLANE_ACTIVE] == 0.0), "collecting lines again without Resume");
    assert!(frames.iter().all(|o| lines(o) == n), "lines changed: {n} before");
    rig.engine.command(cmd::PLANE_START, "");
    let frames = rig.run(&varied_holds(2));
    assert!(lines(frames.last().unwrap()) > n, "Resume did not resume");
}

// spec: T-nav-leave-stops, T-5-leave
#[test]
fn a_scan_left_is_checkpointed_and_waits_for_resume() {
    let mut rig = scanning("nav_scan");
    let n = with_points(&mut rig);
    let before = rig.files();
    step(&mut rig, "laser");
    let written = before.written_by(&rig.files());
    assert!(written.iter().any(|p| p.ends_with("laser.ply")), "leaving did not checkpoint the scan: {written:?}");
    rig.run(&sweeps(1, 0.5));
    step(&mut rig, "scan");
    let frames = rig.run(&sweeps(3, 0.8));
    assert!(frames.iter().all(|o| o[h::SCAN_ON] == 0.0), "scanning again without Resume");
    let kept = points(&frames[0]);
    assert!(kept >= n && frames.iter().all(|o| points(o) == kept), "points changed: {n} before leaving");
    assert!(frames.iter().all(|o| f64::from(o[h::PHOTO_STATE]) != photo_state::OFF), "the session closed");
    assert!(rig.engine.command(cmd::SCAN_START, "").starts_with("scanning"));
    let frames = rig.run(&sweeps(2, 0.8));
    assert!(points(frames.last().unwrap()) > kept, "Resume did not add to the kept points");
}
