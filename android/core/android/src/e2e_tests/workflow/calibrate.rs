//! The rules of step 3, CALIBRATE (docs/workflow.md, 4.3), as a person
//! following the guidance meets them: the frames come from the bench's
//! phone camera at a locked focus, a laser line is in the picture
//! throughout (it must change nothing), and the gyro runs.

use scan_algo::config::BoardSpec;
use scan_algo::geom::{V3, mat_mul, rotation_vector};

use super::super::camera::A2;
use super::super::camera::{Lens, PhoneCamera, phone_k};
use super::super::hand::Person;
use super::probe::Scene;
use super::rig::{GYRO_FROM_CAM, GYRO_OFFSET_NS, Hold, Rig, Script, printed_a2, printed_a2_laid_anew};
use super::stage;
use crate::calib::CalibState;
use crate::calib::Rejection;
use crate::engine::cmd;
use crate::frame_out::{calib_fit, calib_phase, ev, h};
use crate::spec_tests::matrix::Column;

/// The scene of every calibration test: the laser plugged in (its line must
/// not reach the calibration), the gyro running.
const SCENE: Scene = Scene { laser: true, gyro: true, object: false };

/// A rig in CALIBRATE, collecting.
pub(super) fn calibrating(name: &str) -> Rig {
    let mut rig = Rig::new(name, SCENE);
    assert!(rig.engine.command(cmd::STEP, "calibrate").starts_with("step"));
    assert!(rig.engine.command(cmd::CALIB_START, "").starts_with("calibrating"));
    rig
}

fn events(out: &[f32]) -> u32 {
    out[h::EVENTS] as u32
}

fn captured(out: &[f32]) -> bool {
    events(out) & ev::CALIB_CAPTURED != 0
}

fn phase(out: &[f32]) -> f64 {
    f64::from(out[h::CALIB_PHASE])
}

fn fit(out: &[f32]) -> u32 {
    if out[h::CALIB_FIT].is_finite() { out[h::CALIB_FIT] as u32 } else { 0 }
}

fn target(out: &[f32]) -> Option<usize> {
    out[h::CALIB_TARGET_INDEX].is_finite().then(|| out[h::CALIB_TARGET_INDEX] as usize)
}

fn state(out: &[f32]) -> i32 {
    out[h::CALIB_STATE] as i32
}

/// Let the person take `n` views.
pub(super) fn take_views(rig: &mut Rig, n: usize) {
    for i in 0..n {
        let w = rig.follow(Person::CAREFUL, 30.0, &mut (), captured);
        assert!(w.frames.last().is_some_and(|o| captured(o)), "view {} not taken in 30 s", i + 1);
    }
}

/// Starts doing something to the person once a hold is under way
/// (`CALIB_HOLD` past `hold`), for `seconds`: a jolt, or a hand over the lens.
struct DuringHold {
    hold: f32,
    seconds: f64,
    cover: bool,
    jolt: fn(f64) -> V3,
    /// When it started: the run's time, and the rig's frame count.
    since: Option<(f64, u64)>,
    /// The target on screen then.
    target: Option<usize>,
}

impl DuringHold {
    fn new(hold: f32, seconds: f64, cover: bool, jolt: fn(f64) -> V3) -> DuringHold {
        DuringHold { hold, seconds, cover, jolt, since: None, target: None }
    }

    fn active(&self, t: f64) -> Option<f64> {
        self.since.map(|(s, _)| t - s).filter(|dt| (0.0..self.seconds).contains(dt))
    }

    /// The index in a window that began at frame `first` of the first frame disturbed.
    fn first_frame(&self, first: u64) -> usize {
        let (_, frame) = self.since.expect("no hold to disturb");
        (frame - first) as usize
    }
}

impl Script for DuringHold {
    fn before(&mut self, rig: &mut Rig, t: f64) {
        if self.since.is_none()
            && let Some(o) = rig.last_frame()
            && phase(o) == calib_phase::HOLDING
            && o[h::CALIB_HOLD] >= self.hold
        {
            self.target = target(o);
            self.since = Some((t, rig.frames_shot()));
        }
    }

    fn jolt(&self, t: f64) -> V3 {
        self.active(t).map_or([0.0; 3], self.jolt)
    }

    fn covered(&self, t: f64) -> bool {
        self.cover && self.active(t).is_some()
    }
}

/// A hand circling the phone 0.6° around its pose at 3 Hz: about 11°/s,
/// at the same speed all the time, so that no frame of it is still (a back
/// and forth movement stops at each turn, and those frames are still).
fn wobble(dt: f64) -> V3 {
    let a = 0.6f64.to_radians();
    let phase = std::f64::consts::TAU * 3.0 * dt;
    [a * phase.sin(), a * (phase.cos() - 1.0), 0.0]
}

fn none(_: f64) -> V3 {
    [0.0; 3]
}

// spec: T-3-lens-moving, T-2-settled
#[test]
fn no_view_is_taken_while_the_lens_is_not_stationary() {
    let mut rig = calibrating("lens_moving");
    rig.engine.command(cmd::LENS, "moving");
    let w = rig.follow(Person::CAREFUL, 10.0, &mut (), |_| false);
    assert!(!w.frames.iter().any(|o| captured(o)), "a view was taken while the lens moved");
    let fitting = w.frames.iter().filter(|o| fit(o) & (calib_fit::AIM | calib_fit::TILT) == calib_fit::AIM | calib_fit::TILT).count();
    assert!(!w.frames.iter().any(|o| fit(o) & calib_fit::STILL != 0), "a moving lens counted as still");
    assert!(fitting >= 10, "the pose fitted in only {fitting} frames: the test proves nothing");
    rig.engine.command(cmd::LENS, "stationary");
    let w = rig.follow(Person::CAREFUL, 15.0, &mut (), captured);
    assert!(w.frames.last().is_some_and(|o| captured(o)), "no view once the lens settled");
}

// spec: T-3-hold-still
#[test]
fn moving_while_the_pose_fits_pauses_the_hold_and_keeps_the_pose() {
    let mut rig = calibrating("hold_still");
    take_views(&mut rig, 1);
    let mut script = DuringHold::new(0.2, 1.5, false, wobble);
    let first = rig.frames_shot();
    let w = rig.follow(Person::CAREFUL, 25.0, &mut script, captured);
    let start = script.first_frame(first);
    let during = &w.frames[start..(start + 22).min(w.frames.len())];
    let trace: Vec<String> = during
        .iter()
        .map(|o| format!("{}:{:.2}:{:.0}px/s:{:#b}", u8::from(captured(o)), o[h::CALIB_HOLD], o[h::VIEW_SPEED], fit(o)))
        .collect();
    // the hold grows only on a still frame: a moving one pauses it
    for pair in during.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        if !captured(b) && fit(b) & calib_fit::STILL == 0 {
            assert!(b[h::CALIB_HOLD] <= a[h::CALIB_HOLD], "the hold grew while the phone moved (captured:hold:speed:fit) {trace:?}");
        }
    }
    assert!(during.iter().any(|o| fit(o) & calib_fit::STILL == 0), "the movement never counted as moving");
    // until the hold completes on still frames, the pose stays
    let held = during.iter().position(|o| captured(o)).unwrap_or(during.len());
    assert!(during[..held].iter().all(|o| target(o) == script.target), "the pose changed while the phone moved {trace:?}");
    assert!(w.frames.last().is_some_and(|o| captured(o) || target(o) == script.target), "the pose was left");
}

/// Covers the lens for `seconds` during a hold; the frames from the cover
/// on, and the target.
fn cover_during_hold(name: &str, seconds: f64) -> (Vec<Vec<f32>>, Option<usize>) {
    let mut rig = calibrating(name);
    take_views(&mut rig, 1);
    let mut script = DuringHold::new(0.15, seconds, true, none);
    let first = rig.frames_shot();
    let w = rig.follow(Person::CAREFUL, 12.0, &mut script, |_| false);
    // from the last frame before the cover on
    let start = script.first_frame(first).saturating_sub(1);
    (w.frames[start..].to_vec(), script.target)
}

// spec: T-3-board-lost, P9
#[test]
fn a_moment_without_the_board_changes_nothing() {
    // 0.1 s: under the 0.15 s before "board not found", and the hold goes on
    let (frames, aimed) = cover_during_hold("lost_short", 0.1);
    let hold_before = frames[0][h::CALIB_HOLD];
    assert!(frames[..4].iter().all(|o| phase(o) != calib_phase::NO_BOARD), "board not found within 0.15 s");
    assert!(frames[..4].iter().all(|o| target(o) == aimed));
    assert!(frames[1..4].iter().all(|o| o[h::CALIB_HOLD] >= hold_before), "the hold went back");
}

// spec: T-3-board-lost
#[test]
fn the_board_lost_for_long_says_so_and_then_starts_the_hold_over() {
    // 0.3 s: "board not found" after 0.15 s, the hold still kept
    let (frames, _) = cover_during_hold("lost_mid", 0.3);
    let hold_before = frames[0][h::CALIB_HOLD];
    assert!(frames[..3].iter().all(|o| phase(o) != calib_phase::NO_BOARD), "board not found before 0.15 s");
    assert!(frames[..7].iter().any(|o| phase(o) == calib_phase::NO_BOARD), "no 'board not found' after 0.15 s");
    assert!(frames[6..9].iter().any(|o| o[h::CALIB_HOLD] >= hold_before), "the hold started over before 0.5 s");
    // 0.8 s: the hold starts over
    let (frames, _) = cover_during_hold("lost_long", 0.8);
    assert!(frames[12..16].iter().any(|o| o[h::CALIB_HOLD] < 0.05), "the hold did not start over after 0.5 s");
}

// spec: T-3-blurred
#[test]
fn a_blurred_board_at_a_fitting_pose_gives_no_view() {
    let mut rig = calibrating("blurred");
    take_views(&mut rig, 1);
    // the lens jumped to 12 cm: the board at the poses' 20 cm is blurred
    rig.camera.lens = Lens { focus_mm: 120.0, ..Lens::PHONE_20CM };
    let w = rig.follow(Person::CAREFUL, 15.0, &mut (), |_| false);
    assert!(!w.frames.iter().any(|o| captured(o)), "a blurred view was taken");
    let fits = calib_fit::AIM | calib_fit::TILT;
    let blurred = w.frames.iter().filter(|o| o[h::DETECTED] == 1.0 && fit(o) & fits == fits && fit(o) & calib_fit::SHARP == 0).count();
    assert!(blurred >= 5, "the board was never found blurred at a fitting pose ({blurred} frames)");
}

// spec: T-3-skip
#[test]
fn skipped_poses_come_back_when_too_few_views_were_taken() {
    let mut rig = calibrating("skip");
    take_views(&mut rig, 1);
    let first = rig.last_frame().map(|o| o[h::CALIB_SKIPPED_MASK] as u32).unwrap_or(0);
    assert_eq!(first, 0);
    let mut skipped = Vec::new();
    for _ in 0..6 {
        let before = rig.last_frame().and_then(target);
        rig.engine.command(cmd::CALIB_SKIP, "");
        let after = rig.run(&[super::rig::ring_of_holds(0.1)[0]]);
        let now = after.last().and_then(|o| target(o));
        assert_ne!(now, before, "Skip did not move on");
        skipped.extend(before);
    }
    let mask = rig.last_frame().map(|o| o[h::CALIB_SKIPPED_MASK] as u32).unwrap();
    assert_eq!(mask.count_ones(), 6, "skipped mask {mask:#b}");
    // the six left: with 7 views, too few, the skipped poses come back before the solve
    // (the core finds the views too few by trying the solve: a moment of
    // solving before the poses come back is allowed, an accepted solve not)
    // a pose the person cannot reach (no board in view for 10 s) is skipped as well
    let mut last = rig.last_frame().unwrap().to_vec();
    for _ in 0..20 {
        let w = rig.follow(Person::CAREFUL, 10.0, &mut (), |o| target(o).is_some_and(|t| skipped.contains(&t)) || o[h::K_OK] == 1.0);
        last = w.frames.last().unwrap().clone();
        if target(&last).is_some_and(|t| skipped.contains(&t)) || last[h::K_OK] == 1.0 {
            break;
        }
        if phase(&last) == calib_phase::NO_BOARD {
            skipped.extend(target(&last));
            rig.engine.command(cmd::CALIB_SKIP, "");
        }
    }
    let last = &last;
    assert_eq!(last[h::K_OK], 0.0, "solved with fewer than 8 views");
    assert!(
        target(last).is_some_and(|t| skipped.contains(&t)),
        "the skipped poses did not come back (target {:?}, phase {}, fit {:#b}): {}",
        target(last),
        phase(last),
        fit(last),
        rig.engine.messages()
    );
}

// spec: T-3-pause, T-nav-leave-stops
#[test]
fn pausing_or_leaving_keeps_the_views_and_resuming_holds_anew() {
    let mut rig = calibrating("pause");
    take_views(&mut rig, 2);
    let count = rig.last_frame().unwrap()[h::CALIB_COUNT];
    rig.engine.command(cmd::CALIB_STOP, "");
    let w = rig.follow(Person::CAREFUL, 6.0, &mut (), |_| false);
    assert!(w.frames.iter().all(|o| !captured(o) && o[h::CALIB_ACTIVE] != 1.0), "collected while paused");
    assert!(w.frames.iter().all(|o| o[h::CALIB_COUNT] == count), "views lost on pause");
    rig.engine.command(cmd::CALIB_START, "");
    let w = rig.follow(Person::CAREFUL, 0.5, &mut (), |_| false);
    assert!(w.frames[0][h::CALIB_HOLD] < 0.05, "the hold went on across the pause");
    assert_eq!(w.frames[0][h::CALIB_COUNT], count);
    // leaving the step pauses too
    rig.engine.command(cmd::STEP, "focus");
    let w = rig.follow(Person::CAREFUL, 6.0, &mut (), |_| false);
    assert!(w.frames.iter().all(|o| !captured(o) && o[h::CALIB_ACTIVE] != 1.0), "collected outside the step");
    assert!(w.frames.iter().all(|o| o[h::CALIB_COUNT] == count));
}

// spec: T-3-size-changed, I-size-changed, L-size-refused
#[test]
fn another_frame_size_while_collecting_drops_the_views_and_says_why() {
    let mut rig = calibrating("size_changed");
    take_views(&mut rig, 2);
    // the camera came back from a pause at a smaller size
    let k = phone_k();
    let small = scan_algo::geom::Intrinsics {
        fx: k.fx * 0.75,
        fy: k.fy * 0.75,
        cx: k.cx * 0.75,
        cy: k.cy * 0.75,
        width: 960.0,
        height: 720.0,
        ..k
    };
    rig.camera =
        PhoneCamera::new(super::super::camera::A2, small, Lens::PHONE_20CM, 0.016, super::super::camera::Light::ROOM, printed_a2())
            .with_laser(super::rig::mounted_laser());
    let w = rig.follow(Person::CAREFUL, 1.0, &mut (), |_| false);
    let last = w.frames.last().unwrap();
    assert_eq!(last[h::CALIB_COUNT], 0.0, "views measured at the old size were kept");
    assert_eq!(last[h::CALIB_RETRY_REASON] as u8, Rejection::SizeChanged.code(), "the reason is not the size change");
}

// spec: T-3-leave-solving
#[test]
#[ignore = "spec §11.3: after a rejected solve the set goes back to collecting, also when the user left the step"]
fn a_solve_finishes_after_leaving_the_step_and_never_collects_there() {
    let mut rig = Rig::new("leave_solving", SCENE);
    let solving: Column = "CALIBRATE.solving".parse().unwrap();
    stage::enter(&mut rig, &solving).unwrap_or_else(|e| panic!("{e}"));
    rig.engine.command(cmd::STEP, "focus");
    let w = rig.follow(Person::CAREFUL, 30.0, &mut (), |o| state(o) != CalibState::Solving as i32);
    let last = w.frames.last().unwrap();
    assert_ne!(state(last), CalibState::Solving as i32, "the solve never finished");
    let w = rig.follow(Person::CAREFUL, 8.0, &mut (), |_| false);
    assert!(w.frames.iter().all(|o| state(o) != CalibState::Collecting as i32 && !captured(o)), "collecting on FOCUS");
    let accepted = w.frames.iter().any(|o| o[h::K_OK] == 1.0 && events(o) & ev::CALIBRATION_SOLVED != 0) || last[h::CALIB_REJECTION] == 0.0;
    if !accepted {
        assert_eq!(state(w.frames.last().unwrap()), CalibState::Paused as i32, "a rejected set is not paused");
    }
}

// spec: T-3-board-moved
#[test]
fn a_board_turned_on_the_table_during_the_pass_keeps_its_views() {
    let mut rig = calibrating("board_turned");
    take_views(&mut rig, 4);
    // the board is turned 5° on the table while the phone follows it: the
    // picture shows the same board, the gyro a 5° turn of the phone
    let middle = [0.5 * A2.width_mm(), 0.5 * A2.height_mm()];
    rig.turn_board(5.0, 0.1, 1.0);
    rig.run(&[Hold::over(middle, 1.5)]);
    let w = rig.follow(Person::CAREFUL, 10.0, &mut (), |o| o[h::CALIB_COUNT] < 4.0);
    let last = w.frames.last().unwrap();
    assert!(last[h::CALIB_COUNT] >= 4.0, "a rigid turn of the board dropped the views: {}", rig.engine.messages());
    assert_eq!(last[h::CALIB_RETRY_REASON], 0.0, "a rigid turn of the board gave a reason to start again");
}

// spec: T-3-again, I-new-calibration
#[test]
fn calibrating_again_keeps_the_old_calibration_in_use_until_replaced() {
    let mut rig = Rig::new("again", SCENE);
    rig.adopt_truth(true);
    assert!(rig.engine.command(cmd::STEP, "calibrate").starts_with("step"));
    let w = rig.follow(Person::CAREFUL, 1.0, &mut (), |_| false);
    assert!(w.frames.iter().all(|o| o[h::K_OK] == 1.0));
    rig.engine.command(cmd::CALIB_START, "");
    let w = rig.follow(Person::CAREFUL, 10.0, &mut (), |_| false);
    assert!(w.frames.iter().any(|o| o[h::CALIB_ACTIVE] == 1.0), "not collecting");
    assert!(w.frames.iter().all(|o| o[h::K_OK] == 1.0), "the old calibration went before a new one replaced it");
}

/// The long runs: in the CI's Full tier only.
mod full {
    use super::*;

    // spec: T-3-board-moved, P10
    #[test]
    #[ignore = "spec §11.30: a board bent differently during the pass is not detected"]
    fn a_board_laid_down_anew_halfway_through_the_pass_rejects_the_solve_and_starts_the_poses_again() {
        let mut rig = calibrating("board_laid_anew");
        take_views(&mut rig, 6);
        // the person lifts the sheet and lays it down again: the later half
        // of the views sees another bend, which the poses would absorb
        let old = std::mem::replace(&mut rig.camera.surface, printed_a2_laid_anew());
        let bend = rig.camera.surface.max_difference(&old, A2.width_mm(), A2.height_mm());
        assert!(bend >= 3.0, "the new bend differs by only {bend:.2} mm");
        let solved = |o: &[f32]| events(o) & (ev::CALIBRATION_SOLVED | ev::CALIBRATION_ADOPTED) != 0 || o[h::CALIB_RETRY_REASON] != 0.0;
        let w = rig.follow(Person::CAREFUL, 300.0, &mut (), solved);
        let last = w.frames.last().unwrap();
        assert!(events(last) & ev::CALIBRATION_ADOPTED == 0, "a solve over two bends of the board was kept: {}", rig.engine.messages());
        assert!(!w.written.iter().any(|p| p.ends_with(scan_algo::config::INTRINSICS_FILE)), "a solve over two bends was stored");
        assert_ne!(last[h::CALIB_RETRY_REASON], 0.0, "no reason for the rejected solve (P10): {}", rig.engine.messages());
        let w = rig.follow(Person::CAREFUL, 1.0, &mut (), |_| false);
        assert!(w.frames.last().unwrap()[h::CALIB_COUNT] < 6.0, "the views of the two bends were kept: {}", rig.engine.messages());
    }

    // spec: T-3-board-moved
    #[test]
    #[ignore = "spec §11.31: the gyro fit is plain least squares, so the pose pairs across a board move pull it"]
    fn a_board_turned_on_the_table_halfway_through_the_pass_leaves_the_gyro_fit_true() {
        let mut rig = calibrating("board_turned_gyro");
        take_views(&mut rig, 6);
        // a 5° turn on the table that the gyro never sees: only the pose
        // pairs that span it disagree with the gyro
        rig.turn_board(5.0, 0.1, 1.0);
        let w = rig.follow(Person::CAREFUL, 300.0, &mut (), |o| events(o) & ev::CALIBRATION_ADOPTED != 0 || o[h::CALIB_EXHAUSTED] == 1.0);
        let last = w.frames.last().unwrap();
        assert!(events(last) & ev::CALIBRATION_ADOPTED != 0, "no accepted solve in 300 s: {}", rig.engine.messages());
        assert!(last[h::GYRO_STATE] >= 2.0, "the gyro did not pass its gate: state {}", last[h::GYRO_STATE]);
        let fit = rig.engine.gyro_fit().expect("no gyro fit");
        // the mount: the angle between the fitted and the true IMU→camera rotation
        let err = mat_mul(&fit.calib.cam_from_imu, &GYRO_FROM_CAM);
        let mount_deg = rotation_vector(&err).iter().map(|v| v * v).sum::<f64>().sqrt().to_degrees();
        assert!(mount_deg < 1.0, "the mount is {mount_deg:.2}° off");
        let offset_ms = (fit.calib.offset_ns - GYRO_OFFSET_NS as f64) / 1e6;
        assert!(offset_ms.abs() < 1.0, "the clock offset is {offset_ms:.2} ms off");
    }

    // spec: T-3-too-few-corners, P10
    #[test]
    #[ignore = "spec §11.32: there is no too-few-corners stop"]
    fn squares_too_big_for_the_distance_stop_the_pass_after_the_plan_until_continued() {
        // the A2 sheet printed with 72 mm squares: at 20 cm a view holds only
        // a few sharp corners, too few for the focal gate in any number of poses
        let big = BoardSpec { squares_x: 5, squares_y: 6, square_mm: 72.0, marker_mm: 53.0, dict: 5 };
        let mut rig = Rig::with_board("big_squares", SCENE, big);
        assert!(rig.engine.command(cmd::STEP, "calibrate").starts_with("step"));
        assert!(rig.engine.command(cmd::CALIB_START, "").starts_with("calibrating"));
        let stopped =
            |o: &[f32]| o[h::CALIB_RETRY_REASON] != 0.0 || events(o) & ev::CALIBRATION_ADOPTED != 0 || o[h::CALIB_EXHAUSTED] == 1.0;
        let w = rig.follow(Person::CAREFUL, 400.0, &mut (), stopped);
        let last = w.frames.last().unwrap();
        assert!(events(last) & ev::CALIBRATION_ADOPTED == 0, "a calibration from too few corners was kept: {}", rig.engine.messages());
        assert_ne!(last[h::CALIB_RETRY_REASON], 0.0, "the pass went on with too few corners: {}", rig.engine.messages());
        assert_eq!(last[h::CALIB_EXHAUSTED], 0.0, "too few corners counted as a failed calibration");
        let kept = last[h::CALIB_COUNT];
        assert!(kept >= 13.0, "stopped before the plan's 13 views ({kept}), or the views were not kept");
        assert!(rig.engine.messages().contains("squares"), "the reason does not name the square size: {}", rig.engine.messages());
        // stopped: no further view is taken while the person keeps holding
        let w = rig.follow(Person::CAREFUL, 10.0, &mut (), |_| false);
        assert!(!w.frames.iter().any(|o| captured(o)), "a view was taken after the stop");
        // Continue anyway: collecting goes on with the views kept
        assert!(rig.engine.command(cmd::CALIB_START, "").starts_with("calibrating"));
        take_views(&mut rig, 2);
        let w = rig.follow(Person::CAREFUL, 5.0, &mut (), |_| false);
        assert!(w.frames.last().unwrap()[h::CALIB_COUNT] >= kept + 2.0, "the views before Continue anyway were dropped");
    }

    // spec: T-3-start, T-3-done, T-3-too-few-corners, I-new-calibration
    #[test]
    fn a_careful_person_calibrates_camera_shape_and_gyro_in_one_pass() {
        let mut rig = calibrating("one_pass");
        let w = rig.follow(Person::CAREFUL, 300.0, &mut (), |o| events(o) & ev::CALIBRATION_ADOPTED != 0 || o[h::CALIB_EXHAUSTED] == 1.0);
        let last = w.frames.last().unwrap();
        assert!(w.written.iter().any(|p| p.ends_with(scan_algo::config::INTRINSICS_FILE)), "the calibration was not stored");
        assert!(events(last) & ev::CALIBRATION_ADOPTED != 0, "no accepted solve in 300 s: {}", rig.engine.messages());
        assert!(events(last) & ev::CALIBRATION_SOLVED != 0);
        let w = rig.follow(Person::CAREFUL, 1.0, &mut (), |_| false);
        let o = w.frames.last().unwrap();
        assert_eq!(o[h::K_OK], 1.0);
        let f = f64::from(o[h::FX]);
        let truth = phone_k().fx;
        assert!((f / truth - 1.0).abs() < 0.005, "f {f:.1} vs {truth:.1}");
        // the board shape comes with the solve, the gyro was fitted along
        assert!(
            o[h::SURFACE_STATE] as i32 >= scan_algo::surface_monitor::SurfaceState::Verified as i32,
            "shape state {}",
            o[h::SURFACE_STATE]
        );
        assert!(o[h::GYRO_STATE] >= 2.0, "gyro state {}", o[h::GYRO_STATE]);
    }

    // spec: T-3-save-failed
    #[test]
    fn a_calibration_that_cannot_be_kept_still_counts_for_the_session() {
        let mut rig = calibrating("save_failed");
        // a directory where the calibration file goes: the write fails
        let blocker = rig.dir().join(scan_algo::config::INTRINSICS_FILE);
        let _ = std::fs::remove_file(&blocker);
        std::fs::create_dir_all(&blocker).unwrap();
        let w = rig.follow(Person::CAREFUL, 600.0, &mut (), |o| events(o) & ev::CALIBRATION_ADOPTED != 0 || o[h::CALIB_EXHAUSTED] == 1.0);
        let last = w.frames.last().unwrap();
        assert!(events(last) & ev::CALIBRATION_ADOPTED != 0, "no accepted solve in 600 s: {}", rig.engine.messages());
        assert!(w.frames.iter().all(|o| events(o) & ev::INTRINSICS_SAVED == 0), "announced as saved");
        assert!(rig.engine.messages().contains("not kept for later"), "no note that it is not kept: {}", rig.engine.messages());
        let o = rig.follow(Person::CAREFUL, 1.0, &mut (), |_| false).frames.pop().unwrap();
        assert_eq!(o[h::K_OK], 1.0, "the solve is not in use for this session");
        assert!(
            o[h::SURFACE_STATE] as i32 >= scan_algo::surface_monitor::SurfaceState::Verified as i32,
            "shape state {}",
            o[h::SURFACE_STATE]
        );
    }
}
