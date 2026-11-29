//! The rules of step 5, SCAN (docs/workflow.md, 4.5), on the bench:
//! everything before the scan done (camera, plane, gyro), a 60 × 60 × 40 mm
//! box in the board's middle under the laser line, the phone held 20 cm
//! away and turned around it.
//!
//! Where a rule needs a scan that keeps points, the person aims beside the
//! object, so that it sits at the edge of the picture and leaves enough
//! markers whole: with the object in the middle of the picture no frame
//! passes the scan gate today (§11.22, `T-5-pose-points`).

use scan_algo::calib_guide::Tilt;
use scan_algo::geom::{mat_vec, normalize, rodrigues};
use scan_algo::surface_monitor::SurfaceState;

use super::super::camera::{A2, LaserLine};
use super::probe::Scene;
use super::rig::printed_a2_laid_anew;
use super::rig::{Hold, Rig, mounted_laser, ring_of_holds};
use super::stage;
use crate::engine::cmd;
use crate::frame_out::{h, photo_state, scan_stop};
use crate::spec_tests::matrix::Column;

/// The object on the board, the laser plugged in, the gyro running.
const SCENE: Scene = Scene { laser: true, gyro: true, object: true };
/// How far beside the object the person aims (mm along the laser line):
/// the object at the picture's edge, the board around it in view.
pub(super) const ASIDE_MM: f64 = 70.0;

/// A rig in SCAN with a scan running.
pub(super) fn scanning(name: &str) -> Rig {
    let mut rig = Rig::after_earlier_session(name, SCENE);
    let running: Column = "SCAN.running".parse().unwrap();
    stage::enter(&mut rig, &running).unwrap_or_else(|e| panic!("{e}"));
    rig
}

/// Holds that sweep the line over the object while the picture keeps the
/// board beside it: aimed `ASIDE_MM` beside the middle, on either side,
/// tilted a little toward changing sides.
pub(super) fn sweeps(n: usize, seconds: f64) -> Vec<Hold> {
    let (cx, cy) = (0.5 * A2.width_mm(), 0.5 * A2.height_mm());
    (0..n)
        .map(|i| {
            let side = if i % 2 == 0 { 1.0 } else { -1.0 };
            let tilt = Tilt { deg: 10.0, toward_deg: 50.0 * i as f64 };
            Hold::tilted([cx, cy + side * ASIDE_MM], tilt, seconds)
        })
        .collect()
}

pub(super) fn points(o: &[f32]) -> f32 {
    o[h::CLOUD_POINTS]
}

fn stop_reason(o: &[f32]) -> f64 {
    f64::from(o[h::SCAN_STOP_REASON])
}

/// A scan that has kept points: the bench's own check that the sweeps are
/// a scan at all.
pub(super) fn with_points(rig: &mut Rig) -> f32 {
    let frames = rig.run(&sweeps(4, 0.8));
    let n = points(frames.last().unwrap());
    assert!(n > 500.0, "the sweeps kept {n} points: {}", rig.engine.messages());
    n
}

// spec: T-5-pose-points, P11
#[test]
fn an_object_in_the_middle_of_the_picture_still_scans() {
    let mut rig = scanning("pose_points");
    let frames = rig.run(&ring_of_holds(1.0));
    let seen: Vec<&Vec<f32>> = frames.iter().filter(|o| o[h::DETECTED] == 1.0).collect();
    let kept = seen.iter().filter(|o| o[h::SCAN_GATE] == 0.0).count();
    assert!(kept * 10 >= seen.len() * 6, "the gate kept {kept} of {} frames with the board", seen.len());
    assert!(points(frames.last().unwrap()) > 2000.0, "only {} points", points(frames.last().unwrap()));
    // the gyro fit trusts these poses too: the motion stays corrected
    let corrected = seen.iter().filter(|o| o[h::RS_CORRECTED] == 1.0).count();
    assert!(corrected * 10 >= seen.len() * 6, "rolling shutter corrected in {corrected} of {} frames", seen.len());
}

// spec: T-5-gate
#[test]
fn frames_the_gate_rejects_keep_no_points() {
    let mut rig = scanning("scan_gate");
    let frames = rig.run(&sweeps(6, 0.6));
    let mut rejected = 0;
    for pair in frames.windows(2) {
        let o = &pair[1];
        if o[h::SCAN_GATE].is_finite() && o[h::SCAN_GATE] != 0.0 {
            rejected += 1;
            assert_eq!(points(o), points(&pair[0]), "a frame the gate rejected ({}) kept points", o[h::SCAN_GATE]);
        }
    }
    assert!(rejected >= 5, "the sweeps' moves were never rejected: the test proves nothing");
    assert!(points(frames.last().unwrap()) > 500.0, "no frame was kept");
}

// spec: T-5-board-lost
#[test]
fn frames_without_the_board_keep_no_points_and_the_scan_goes_on() {
    let mut rig = scanning("scan_lost");
    with_points(&mut rig);
    let hold = Hold { seconds: 3.5, ..sweeps(1, 0.0)[0] }.covered(0.3, 2.5);
    let frames = rig.run(&[hold]);
    let gone: Vec<usize> = (1..frames.len()).filter(|&i| frames[i][h::DETECTED] != 1.0).collect();
    assert!(gone.len() >= 30, "the board was gone in only {} frames", gone.len());
    for &i in &gone {
        assert_eq!(points(&frames[i]), points(&frames[i - 1]), "a frame without the board kept points");
    }
    assert!(frames.iter().all(|o| o[h::SCAN_ON] == 1.0), "the scan stopped when the board was lost");
    let after = rig.run(&sweeps(2, 0.8));
    assert!(points(after.last().unwrap()) > points(frames.last().unwrap()), "no points once the board was back");
}

// spec: T-5-board-moved, T-5-start, I-board-moved
#[test]
#[ignore = "spec §11.29: the shape monitor judges only its long-term set of views, which a scan beside the object barely renews"]
fn a_board_laid_down_anew_closes_the_scan_with_its_points_and_a_new_scan_starts_clean() {
    let mut rig = scanning("scan_board_moved");
    let n = with_points(&mut rig);
    let before = rig.files();
    // laid down anew, it differs where the scan looks by more than two
    // seconds of partial views can blur
    let old = std::mem::replace(&mut rig.camera.surface, printed_a2_laid_anew());
    let under_the_scan = rig.camera.surface.max_difference_within(&old, [90.0, 90.0], [270.0, 360.0]);
    assert!(under_the_scan >= 1.5, "the new bend differs by only {under_the_scan:.2} mm where the scan looks");
    let frames = rig.run(&sweeps(14, 0.8));
    let at = frames.iter().position(|o| o[h::SCAN_ON] == 0.0).unwrap_or_else(|| {
        // the monitor's view of it: surface state and gate, once a second
        let trace: Vec<String> =
            frames.iter().step_by(30).map(|o| format!("{}:{}:{}", o[h::SURFACE_STATE], o[h::SCAN_GATE], o[h::N_CORNERS])).collect();
        panic!("the scan went on over a moved board (surface:gate:corners each second {trace:?}): {}", rig.engine.messages())
    });
    assert_eq!(stop_reason(&frames[at]), scan_stop::BOARD_MOVED, "{}", rig.engine.messages());
    let written = before.written_by(&rig.files());
    assert!(written.iter().any(|p| p.ends_with("laser.ply") || p.ends_with("scan.ply")), "the points were not written: {written:?}");
    assert!(points(&frames[at]) >= n, "points were dropped");
    // a new session and Start: no reason from the last scan carries over
    rig.open_session();
    let reply = rig.engine.command(cmd::SCAN_START, "");
    assert!(reply.starts_with("scanning"), "{reply}");
    let frames = rig.run(&sweeps(1, 0.5));
    assert!(frames.iter().all(|o| stop_reason(o) == scan_stop::NONE), "the last scan's stop reason carried over");
}

// spec: T-5-laser-moved
#[test]
fn a_laser_knocked_off_its_plane_pauses_the_scan() {
    let mut rig = scanning("scan_laser_moved");
    with_points(&mut rig);
    paused_by_a_moved_laser(&mut rig);
    let frames = rig.run(&sweeps(1, 0.5));
    assert!(frames.iter().all(|o| o[h::SCAN_ON] == 0.0), "the scan resumed by itself");
    assert_eq!(stop_reason(&frames[0]), scan_stop::LASER_MOVED, "{}", rig.engine.messages());
    assert!(frames.iter().all(|o| f64::from(o[h::PHOTO_STATE]) != photo_state::OFF), "the session closed: a pause keeps it");
}

/// The laser turned by 1.5° in its mount, and the scan paused for it.
fn paused_by_a_moved_laser(rig: &mut Rig) {
    let l = mounted_laser();
    let n = normalize(mat_vec(&rodrigues([0.0, 1.5f64.to_radians(), 0.0]), l.n)).unwrap();
    rig.camera.laser = Some(LaserLine { n, d: l.d, ..l });
    let frames = rig.run(&sweeps(6, 0.8));
    assert!(frames.iter().any(|o| o[h::SCAN_ON] == 0.0), "the scan went on with a moved laser: {}", rig.engine.messages());
}

// spec: T-4-from-scan, I-plane-refit
#[test]
fn a_new_plane_after_the_laser_moved_ends_the_paused_scan_with_its_points() {
    let mut rig = scanning("from_scan");
    let n = with_points(&mut rig);
    paused_by_a_moved_laser(&mut rig);
    let before = rig.files();
    assert!(rig.engine.command(cmd::STEP, "laser").starts_with("step"));
    assert!(rig.engine.command(cmd::PLANE_START, "").starts_with("laser lines"));
    let frames = rig.run(&super::laser::varied_holds_beside_the_middle(8));
    let at = frames
        .iter()
        .position(|o| o[h::EVENTS] as u32 & crate::e2e_tests::ev::PLANE_SAVED != 0)
        .unwrap_or_else(|| panic!("no new plane from the moved laser: {}", rig.engine.messages()));
    let written = before.written_by(&rig.files());
    assert!(written.iter().any(|p| p.ends_with("scan.ply")), "the scan was not saved with its points: {written:?}");
    assert!(frames[at..].iter().skip(1).all(|o| f64::from(o[h::PHOTO_STATE]) == photo_state::OFF), "the scan of the old plane stays open");
    assert!(n > 0.0);
}

// spec: T-5-cloud-full, T-5-refused
#[test]
fn a_full_cloud_stops_the_scan_and_a_new_start_is_refused() {
    let mut rig = Rig::after_earlier_session("cloud_full", SCENE);
    rig.add_settings(r#","max_cloud_points":3000"#);
    let running: Column = "SCAN.running".parse().unwrap();
    stage::enter(&mut rig, &running).unwrap_or_else(|e| panic!("{e}"));
    let frames = rig.run(&sweeps(10, 0.8));
    let at = frames.iter().position(|o| o[h::SCAN_ON] == 0.0).unwrap_or_else(|| panic!("never full: {}", rig.engine.messages()));
    assert_eq!(stop_reason(&frames[at]), scan_stop::CLOUD_FULL);
    let reply = rig.engine.command(cmd::SCAN_START, "");
    assert!(!reply.starts_with("scanning"), "a full cloud started again: {reply}");
}

// spec: T-5-refused
#[test]
fn start_is_refused_without_a_calibration_or_a_plane() {
    let mut rig = Rig::new("scan_refused", SCENE);
    rig.engine.command(cmd::STEP, "scan");
    rig.open_session();
    let reply = rig.engine.command(cmd::SCAN_START, "");
    assert!(!reply.starts_with("scanning"), "started without a calibration: {reply}");
    rig.adopt_truth(false);
    let reply = rig.engine.command(cmd::SCAN_START, "");
    assert!(!reply.starts_with("scanning") && reply.contains("plane"), "started without a plane: {reply}");
}

// spec: T-5-occluded
#[test]
fn corners_the_object_hides_are_never_taken_for_a_moved_board() {
    let mut rig = scanning("scan_occluded");
    // the object in the middle of the picture, and beside it: a scan's views
    let mut holds = ring_of_holds(1.0);
    holds.extend(sweeps(6, 1.0));
    let frames = rig.run(&holds);
    assert!(frames.iter().all(|o| stop_reason(o) != scan_stop::BOARD_MOVED), "hidden corners read as a moved board");
    assert!(
        frames.iter().all(|o| o[h::SURFACE_STATE] as i32 != SurfaceState::Replaced as i32),
        "the shape was replaced over hidden corners"
    );
}

// spec: T-5-leave
#[test]
fn leaving_the_step_pauses_the_scan_and_keeps_the_session() {
    let mut rig = scanning("scan_leave");
    let n = with_points(&mut rig);
    rig.engine.command(cmd::STEP, "laser");
    let frames = rig.run(&sweeps(3, 0.8));
    let kept = points(frames.last().unwrap());
    assert!(kept >= n && frames.iter().all(|o| points(o) == kept), "points changed outside the step");
    assert!(frames.iter().all(|o| f64::from(o[h::PHOTO_STATE]) != photo_state::OFF), "the session closed on leaving");
    rig.engine.command(cmd::STEP, "scan");
    let reply = rig.engine.command(cmd::SCAN_START, "");
    assert!(reply.starts_with("scanning"), "{reply}");
    let frames = rig.run(&sweeps(2, 0.8));
    assert!(points(frames.last().unwrap()) > kept, "resuming did not add to the kept points");
}

// spec: T-5-finish
#[test]
fn finish_writes_the_session() {
    let mut rig = scanning("scan_finish");
    with_points(&mut rig);
    rig.engine.command(cmd::SCAN_STOP, "");
    let before = rig.files();
    let reply = rig.engine.command(cmd::PHOTOS_STOP, "");
    let written = before.written_by(&rig.files());
    for file in ["scan.ply", "scan.json"] {
        assert!(written.iter().any(|p| p.ends_with(file)), "{file} not written ({reply}): {written:?}");
    }
}

// spec: T-5-occluded
#[test]
#[ignore = "spec §11.29: no pooled residual check confirms the shape, and loose fits beside the object never verify it"]
fn a_stand_in_shape_is_verified_while_scanning_beside_the_object() {
    // the earlier session's shape stands in; the board has not moved since
    let mut rig = scanning("stand_in_verified");
    let frames = rig.run(&sweeps(10, 0.8));
    assert!(
        frames.iter().any(|o| o[h::SURFACE_STATE] as i32 == SurfaceState::Verified as i32),
        "the stand-in shape was never verified: {}",
        rig.engine.messages()
    );
    assert!(frames.iter().all(|o| o[h::SCAN_STOP_REASON] as f64 != scan_stop::BOARD_MOVED), "an unmoved board was taken for moved");
}

// spec: T-5-disk-full
#[cfg(feature = "recording")]
#[test]
fn a_recording_that_cannot_be_written_stops_and_the_scan_goes_on() {
    let mut rig = Rig::after_earlier_session("recording_full", SCENE);
    rig.add_settings(r#","record_sessions":true"#);
    let running: Column = "SCAN.running".parse().unwrap();
    stage::enter(&mut rig, &running).unwrap_or_else(|e| panic!("{e}"));
    // a directory where the recording goes, before its first frame: the
    // recording cannot be created
    let blocker = rig.dir().join("sessions").join("s1").join(scan_algo::recording::session::FILE_NAME);
    assert!(!blocker.exists(), "the recording started before the scan's first frame");
    std::fs::create_dir_all(&blocker).unwrap();
    let n = with_points(&mut rig);
    let frames = rig.run(&sweeps(2, 0.8));
    assert!(frames.iter().all(|o| o[h::SCAN_ON] == 1.0), "the scan stopped with the recording: {}", rig.engine.messages());
    assert!(points(frames.last().unwrap()) > n, "no points after the recording stopped");
    rig.engine.command(cmd::SCAN_STOP, "");
    let reply = rig.engine.command(cmd::PHOTOS_STOP, "");
    assert!(reply.contains("scan.ply"), "the scan was not saved: {reply}");
    assert!(reply.contains("stopped"), "no note that the recording stopped: {reply}");
}

// spec: T-5-placed
#[test]
#[ignore = "spec §11.15: Start in SCAN does not wait for the shape after the object is placed"]
fn entering_place_checks_the_shape_anew_from_three_views() {
    let mut rig = Rig::after_earlier_session("scan_placed", SCENE);
    let place: Column = "SCAN.place".parse().unwrap();
    stage::enter(&mut rig, &place).unwrap_or_else(|e| panic!("{e}"));
    let frames = rig.run(&sweeps(6, 1.0));
    let first = &frames[0];
    assert!(first[h::SURFACE_VIEWS] < 3.0, "the check did not start anew on entry ({} views)", first[h::SURFACE_VIEWS]);
    assert!(
        frames.iter().any(|o| o[h::SURFACE_VIEWS] >= 3.0
            && matches!(o[h::SURFACE_STATE] as i32, s if s == SurfaceState::Verified as i32 || s == SurfaceState::Replaced as i32)),
        "no verdict on the shape from the views in place"
    );
}

// spec: T-5-pose-points
#[test]
fn a_clean_view_with_enough_charuco_corners_keeps_its_precise_pose() {
    // no object: the ChArUco corners alone pass the gate, so the less
    // precise marker corners must stay out of the pose
    let mut rig = Rig::after_earlier_session("pose_clean", Scene { object: false, ..SCENE });
    let running: Column = "SCAN.running".parse().unwrap();
    stage::enter(&mut rig, &running).unwrap_or_else(|e| panic!("{e}"));
    let (cx, cy) = (0.5 * A2.width_mm(), 0.5 * A2.height_mm());
    let frames = rig.run(&[Hold::over([cx, cy], 3.0)]);
    let mut rms: Vec<f32> = frames.iter().filter(|o| o[h::DETECTED] == 1.0 && o[h::SCAN_GATE] == 0.0).map(|o| o[h::REPROJ_RMS]).collect();
    assert!(rms.len() >= 8, "only {} steady frames with the board", rms.len());
    rms.sort_by(f32::total_cmp);
    let median = rms[rms.len() / 2];
    assert!(median < 0.2, "the pose's reprojection RMS is {median:.2} px: marker corners in a clean view?");
}
