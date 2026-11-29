//! The rules of step 4, LASER (docs/workflow.md, 4.4), on the bench: the
//! camera calibrated, the laser mounted beside it, the board empty, the
//! gyro running. The person holds the line still on the board and changes
//! the phone's height and tilt between holds.

use scan_algo::board_surface::BoardSurface;
use scan_algo::calib_guide::Tilt;
use scan_algo::geom::{dot, norm};

use super::super::camera::A2;
use super::probe::Scene;
use super::rig::{Hold, Rig, mounted_laser};
use crate::engine::cmd;
use crate::frame_out::{ev, h, laser_state, plane_advice};

/// The board empty, the laser plugged in, the gyro running.
pub(super) const EMPTY_BOARD: Scene = Scene { laser: true, gyro: true, object: false };
/// How long each hold lasts (s): a few steady frames to take a line from.
const HOLD_S: f64 = 1.0;

/// A rig in LASER: the camera calibrated and the board's shape known, no
/// plane yet.
fn in_laser_step(name: &str, scene: Scene) -> Rig {
    let mut rig = Rig::after_earlier_session(name, scene);
    rig.adopt_truth(false);
    assert!(rig.engine.command(cmd::STEP, "laser").starts_with("step"));
    rig
}

/// As [`in_laser_step`], collecting.
pub(super) fn collecting(name: &str, scene: Scene) -> Rig {
    let mut rig = in_laser_step(name, scene);
    let reply = rig.engine.command(cmd::PLANE_START, "");
    assert!(reply.starts_with("laser lines"), "{reply}");
    rig
}

fn middle() -> [f64; 2] {
    [0.5 * A2.width_mm(), 0.5 * A2.height_mm()]
}

/// Holds over the board's middle at other heights and tilts, as the step
/// asks: the lines then span the plane.
pub(super) fn varied_holds(n: usize) -> Vec<Hold> {
    const RANGES_MM: [f64; 7] = [170.0, 230.0, 200.0, 245.0, 180.0, 215.0, 190.0];
    (0..n)
        .map(|i| {
            let tilt = Tilt { deg: if i % 3 == 0 { 0.0 } else { 14.0 }, toward_deg: 72.0 * i as f64 };
            Hold::tilted(middle(), tilt, HOLD_S).at_range(RANGES_MM[i % RANGES_MM.len()])
        })
        .collect()
}

/// Holds square on, their heights 15 mm apart: distinct lines, all
/// nearly the same line of the plane, which they cannot pin down.
fn timid_holds(n: usize) -> Vec<Hold> {
    (0..n).map(|i| Hold::over(middle(), HOLD_S).at_range(185.0 + 15.0 * (i % 3) as f64)).collect()
}

/// [`varied_holds`] aimed beside the board's middle: an object there stays
/// under the line at the picture's edge, and the board around it in view.
pub(super) fn varied_holds_beside_the_middle(n: usize) -> Vec<Hold> {
    varied_holds(n).into_iter().map(|h| Hold { aim_mm: [h.aim_mm[0], h.aim_mm[1] + 70.0], ..h }).collect()
}

pub(super) fn lines(o: &[f32]) -> f32 {
    o[h::PLANE_LINES]
}

fn saved(o: &[f32]) -> bool {
    (o[h::EVENTS] as u32) & ev::PLANE_SAVED != 0
}

/// The angle (deg) between the saved plane and the mounted laser's, and
/// the difference of their distances from the camera (mm).
fn plane_error(rig: &Rig) -> (f64, f64) {
    let plane = rig.saved_plane().expect("no plane saved");
    let truth = mounted_laser();
    let angle = dot(plane.n, truth.n).abs().min(1.0).acos().to_degrees();
    let d = if dot(plane.n, truth.n) < 0.0 { -plane.d } else { plane.d };
    (angle, (d - truth.d).abs())
}

// spec: T-4-start, T-4-auto-save, T-4-done
#[test]
fn varied_holds_pin_the_plane_down_and_it_saves_on_its_own() {
    let mut rig = collecting("plane_saved", EMPTY_BOARD);
    let frames = rig.run(&varied_holds(12));
    let at = frames.iter().position(|o| saved(o)).unwrap_or_else(|| panic!("no plane saved: {}", rig.engine.messages()));
    // a line is taken from steady frames only
    for pair in frames[..=at].windows(2) {
        if lines(&pair[1]) > lines(&pair[0]) {
            let o = &pair[1];
            assert!(o[h::VIEW_SPEED] <= o[h::VIEW_SPEED_MAX], "a line from a moving frame ({} px/s)", o[h::VIEW_SPEED]);
        }
    }
    let after = &frames[at..];
    assert!(after.iter().all(|o| o[h::PLANE_OK] == 1.0), "the plane is saved but not in use");
    let (angle, d) = plane_error(&rig);
    assert!(angle < 0.5 && d < 1.0, "the plane is {angle:.2}° and {d:.2} mm off the laser's");
}

// spec: T-4-no-line, P5
#[test]
fn without_a_laser_line_no_line_is_taken_and_the_status_says_none_is_seen() {
    let mut rig = collecting("no_line", Scene { laser: false, ..EMPTY_BOARD });
    let frames = rig.run(&varied_holds(5));
    let with_board = frames.iter().filter(|o| o[h::DETECTED] == 1.0).count();
    assert!(with_board * 10 >= frames.len() * 8, "the board was found in {with_board} of {} frames", frames.len());
    assert!(frames.iter().all(|o| lines(o) == 0.0), "a line was taken without a laser");
    assert!(frames.iter().all(|o| f64::from(o[h::LASER_STATE]) == laser_state::NONE), "the status claims a line");
}

// spec: T-4-force
#[test]
fn save_now_saves_a_sound_plane_from_the_lines_so_far() {
    let mut rig = collecting("force", EMPTY_BOARD);
    let reply = rig.engine.command(cmd::PLANE_FORCE, "");
    rig.run(&[Hold::over(middle(), 0.3)]);
    assert!(rig.saved_plane().is_none(), "a plane without lines was saved: {reply}");
    let frames = rig.run(&varied_holds(4));
    let n = lines(frames.last().unwrap());
    assert!(n >= 3.0, "only {n} lines from four holds");
    assert!(!frames.iter().any(|o| saved(o)), "saved on its own after {n} lines: no Save now to test");
    rig.engine.command(cmd::PLANE_FORCE, "");
    let frames = rig.run(&[Hold::over(middle(), 0.3)]);
    assert!(frames.iter().all(|o| o[h::PLANE_OK] == 1.0), "Save now did not put a plane in use: {}", rig.engine.messages());
    let (angle, d) = plane_error(&rig);
    assert!(angle < 1.5 && d < 3.0, "the forced plane is {angle:.2}° and {d:.2} mm off the laser's");
}

// spec: T-4-need-tilt
#[test]
fn lines_from_one_height_ask_for_more_height_and_tilt() {
    let mut rig = collecting("need_tilt", EMPTY_BOARD);
    let frames = rig.run(&timid_holds(12));
    assert!(lines(frames.last().unwrap()) >= 2.0, "only {} lines taken", lines(frames.last().unwrap()));
    assert!(!frames.iter().any(|o| saved(o)), "a plane from one line of it was saved");
    assert!(
        frames.iter().any(|o| f64::from(o[h::PLANE_ADVICE]) == plane_advice::NEED_TILT),
        "no advice to vary height and tilt: {}",
        rig.engine.messages()
    );
}

// spec: T-4-not-flat
#[test]
fn an_object_under_the_line_asks_to_empty_the_board() {
    // the box in the middle, the line over it at every hold
    // twice the holds the fit needs lines: some come out as duplicates of earlier ones
    let mut rig = collecting("not_flat", Scene { object: true, ..EMPTY_BOARD });
    let frames = rig.run(&varied_holds(24));
    match frames.iter().position(|o| saved(o)) {
        // the stripe over the box never reached the lines: the plane is the laser's
        Some(_) => {
            let (angle, d) = plane_error(&rig);
            assert!(angle < 0.5 && d < 1.0, "a plane over the object was saved, {angle:.2}° and {d:.2} mm off the laser's");
        }
        None => assert!(
            frames.iter().any(|o| f64::from(o[h::PLANE_ADVICE]) == plane_advice::NOT_FLAT),
            "no plane and no advice to empty the board: {}",
            rig.engine.messages()
        ),
    }
}

// spec: T-4-pause
#[test]
fn pausing_or_leaving_the_step_keeps_the_lines() {
    let mut rig = collecting("plane_pause", EMPTY_BOARD);
    let frames = rig.run(&varied_holds(3));
    let n = lines(frames.last().unwrap());
    assert!(n >= 2.0, "only {n} lines before the pause");
    rig.engine.command(cmd::PLANE_STOP, "");
    let frames = rig.run(&varied_holds(2));
    assert!(frames.iter().all(|o| o[h::PLANE_ACTIVE] == 0.0 && lines(o) == n), "lines changed while paused");
    rig.engine.command(cmd::PLANE_START, "");
    rig.engine.command(cmd::STEP, "scan");
    let frames = rig.run(&varied_holds(2));
    assert!(frames.iter().all(|o| lines(o) == n), "collected outside the step");
    rig.engine.command(cmd::STEP, "laser");
    rig.engine.command(cmd::PLANE_START, "");
    // a pose not held before: a line from it is a new one
    let frames = rig.run(&varied_holds(4)[3..]);
    assert!(lines(frames.last().unwrap()) > n, "resuming did not go on from the kept lines");
}

// spec: T-4-board-lost
#[test]
fn frames_without_the_board_take_no_line_and_keep_the_lines_so_far() {
    let mut rig = collecting("plane_lost", EMPTY_BOARD);
    let frames = rig.run(&varied_holds(2));
    let n = lines(frames.last().unwrap());
    // the whole hold covered after its first 0.1 s
    let hold = varied_holds(3)[2];
    let frames = rig.run(&[Hold { seconds: 2.0, ..hold }.covered(0.1, 1.9)]);
    let gone: Vec<usize> = (1..frames.len()).filter(|&i| frames[i][h::DETECTED] != 1.0).collect();
    assert!(gone.len() >= 20, "the board was gone in only {} frames", gone.len());
    for &i in &gone {
        assert_eq!(lines(&frames[i]), lines(&frames[i - 1]), "a line was taken without the board");
    }
    assert!(frames.iter().all(|o| lines(o) >= n), "lines were dropped when the board was lost");
}

// spec: T-4-board-moved, P10
#[test]
fn a_board_laid_down_anew_drops_the_lines_but_not_the_saved_plane() {
    let mut rig = collecting("plane_board_moved", EMPTY_BOARD);
    let frames = rig.run(&varied_holds(12));
    assert!(frames.iter().any(|o| saved(o)), "no plane saved first: {}", rig.engine.messages());
    rig.engine.command(cmd::PLANE_START, "");
    let frames = rig.run(&varied_holds(3));
    let n = lines(frames.last().unwrap());
    assert!(n >= 2.0, "only {n} new lines before the move");
    // the sheet was picked up and laid down sagging the other way
    rig.camera.surface =
        BoardSurface::for_board(A2.width_mm(), A2.height_mm(), 3).with_coeffs(vec![1.5, -0.4, 1.0, 0.0, -0.1, 0.0, 0.08]).unwrap();
    let frames = rig.run(&varied_holds(6));
    let dropped = frames.iter().position(|o| lines(o) < n).unwrap_or_else(|| panic!("the lines were kept: {}", rig.engine.messages()));
    assert!(frames[dropped..].iter().all(|o| o[h::PLANE_OK] == 1.0), "the saved plane went with the lines");
}

/// The mounted laser's line falls where the plane says it does: the bench
/// is consistent with itself, or every plane test above would fail.
#[test]
fn the_mounted_lasers_plane_holds_the_camera_point_at_the_scan_distance() {
    let l = mounted_laser();
    let on_axis = [0.0, 0.0, super::rig::RANGE_MM];
    assert!((dot(l.n, on_axis) - l.d).abs() < 1e-9);
    assert!((norm(l.n) - 1.0).abs() < 1e-12);
    // and the laser's own position, 60 mm beside the camera
    assert!((dot(l.n, [60.0, 0.0, 0.0]) - l.d).abs() < 1e-9);
}
