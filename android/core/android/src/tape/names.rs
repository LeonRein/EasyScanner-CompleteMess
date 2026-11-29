//! The names the tape's header carries, so a tape is read by the names of
//! the build that recorded it, whatever slots and codes later builds use.

use std::collections::BTreeMap;

use scan_algo::fusion::GyroState;
use scan_algo::placement_check::PlacementState;
use scan_algo::surface_monitor::SurfaceState;

use crate::engine::cmd;
use crate::frame_out::{calib_fit, calib_phase, ev, h, laser_state, photo_state, plane_advice, scan_stop};
use crate::workflow::Step;

/// `(name, value)` pairs of constants in `module`, named as in the source.
macro_rules! named {
    ($module:ident: $($name:ident),* $(,)?) => {
        [$((stringify!($name), $module::$name)),*]
    };
}

/// Every header slot. A slot added to `frame_out::h` must be added here:
/// the test below checks that the table covers `h::LEN`.
pub fn slots() -> BTreeMap<String, usize> {
    named!(h:
        FRAME_W, FRAME_H, DETECTED, N_CORNERS, CAM_X, CAM_Y,
        CAM_Z, ROLL, PITCH, YAW, DISTANCE, REPROJ_RMS,
        POSE_MARGIN, FOCUS_PCT, T_TOTAL_MS, T_BOARD_MS, T_LASER_MS, LASER_STATE,
        LASER_POINTS, LASER_PEAK, LASER_MEAN_X, LASER_MEAN_Y, LASER_ANGLE, LASER_LENGTH,
        LASER_PLANE_RMS, CALIB_STATE, CALIB_COUNT, CALIB_TARGET, CALIB_RMS, PLANE_ACTIVE,
        PLANE_LINES, PLANE_TARGET, PLANE_SPREAD, PLANE_RMS, PLANE_OK, SCAN_ON,
        CLOUD_POINTS, CLOUD_MB, IN_VOLUME, K_CALIBRATED, FX, FY,
        CX, CY, EVENTS, LASER_ROI_FRAC, CALIB_ACTIVE, PHOTO_STATE,
        PHOTO_COUNT, CAM_SPEED, CAM_TURN, PHOTO_SERIAL, K_OK, PLANE_STALE,
        N_MARKERS, SCAN_GATE, GATE_KEPT, GATE_REJECTED, GYRO_STATE, RS_CORRECTED,
        SURFACE_STATE, SURFACE_PV_MM, SURFACE_SIGMA_MM, SURFACE_VIEWS, SURFACE_VIEWS_MIN, CALIB_REJECTION,
        CALIB_TARGET_INDEX, CALIB_EXHAUSTED, SCAN_STOP_REASON, CALIB_DONE_MASK, CALIB_SKIPPED_MASK, CALIB_PHASE,
        CALIB_FIT, VIEW_SPEED, VIEW_SPEED_MAX, FOREIGN_MARKERS, PLANE_CHECK_MM, PLANE_ADVICE,
        CALIB_SHARP_CORNERS, CALIB_HOLD, CALIB_RANGE_HINT, CALIB_AIM_X, CALIB_AIM_Y, CALIB_RING_PX,
        CALIB_BALL_X, CALIB_BALL_Y, CALIB_BALL_TARGET_X, CALIB_BALL_TARGET_Y, CALIB_BALL_RING, CALIB_TILT_DEG,
        CALIB_TILT_TOWARD_DEG, CALIB_RANGE_MM, CALIB_RETRY_REASON, STEP, RAN, PLACE_CHECK,
        PLACE_VIEWS, CALIB_MAX_SQUARE_MM, CALIB_MORE_POSES, K_SCAN_ERROR_MM,
    )
    .into_iter()
    .map(|(n, i)| (n.to_string(), i))
    .collect()
}

/// The engine's commands by name.
pub fn commands() -> BTreeMap<String, i32> {
    named!(cmd:
        CALIB_START, CALIB_STOP, CALIB_CAPTURE, CALIB_RESET, PLANE_START, PLANE_STOP,
        PLANE_FORCE, SCAN_START, SCAN_STOP, CLOUD_CLEAR, EXPORT_PLY, FORGET_INTRINSICS,
        FORGET_PLANE, PHOTOS_START, PHOTOS_STOP, PHOTO_SNAP, PHOTO_ADD, PHOTO_FAILED,
        CHECKPOINT, PHOTOS_OFF, FORGET_SURFACE, ADOPT_SAVED, CALIB_SKIP, STEP,
        LENS, CALIB_REMEASURE, BENCHMARK,
    )
    .into_iter()
    .map(|(n, c)| (n.to_string(), c))
    .collect()
}

/// The bits of the `EVENTS` slot by name.
pub fn events() -> BTreeMap<String, u32> {
    named!(ev:
        MESSAGES, INTRINSICS_SAVED, PLANE_SAVED, PHOTO_DUE, CALIBRATION_ADOPTED, CALIB_CAPTURED,
        CALIBRATION_SOLVED,
    )
    .into_iter()
    .map(|(n, b)| (n.to_string(), b))
    .collect()
}

/// Labels of coded slot values, for the summary and timeline.
pub fn labels() -> BTreeMap<String, BTreeMap<String, String>> {
    fn table<V: Into<f64>>(entries: impl IntoIterator<Item = (&'static str, V)>) -> BTreeMap<String, String> {
        entries.into_iter().map(|(n, v)| (format!("{}", v.into() as i64), n.to_lowercase().replace('_', " "))).collect()
    }
    let gyro =
        [GyroState::Absent, GyroState::Calibrating, GyroState::PlatformMount, GyroState::FittedMount].map(|s| (gyro_name(s), s as i32));
    let surface =
        [SurfaceState::Unmeasured, SurfaceState::Measuring, SurfaceState::Verified, SurfaceState::Replaced, SurfaceState::Approximate]
            .map(|s| (surface_name(s), s as i32));
    let place =
        [PlacementState::Idle, PlacementState::Checking, PlacementState::Confirmed, PlacementState::Replaced, PlacementState::TimedOut]
            .map(|s| (placement_name(s), s as i32));
    let steps = [Step::Expert, Step::Board, Step::Focus, Step::Calibrate, Step::Laser, Step::Scan, Step::Saved]
        .map(|s| (step_name(s), i32::from(s.code())));
    BTreeMap::from([
        (
            "SCAN_STOP_REASON".to_string(),
            table(named!(scan_stop: NONE, CLOUD_FULL, BOARD_MOVED, LASER_MOVED, SETUP_CHANGED, SETUP_DISCARDED)),
        ),
        ("LASER_STATE".to_string(), table(named!(laser_state: OFF, NONE, FOUND))),
        ("CALIB_PHASE".to_string(), table(named!(calib_phase: NONE, NO_BOARD, ALIGNING, HOLDING, CAPTURED))),
        ("CALIB_FIT".to_string(), table(named!(calib_fit: AIM, RANGE, TILT, STILL, SHARP))),
        ("PLANE_ADVICE".to_string(), table(named!(plane_advice: NONE, NEED_TILT, NOT_FLAT))),
        (
            "PHOTO_STATE".to_string(),
            table(
                named!(photo_state: OFF, WAITING, IN_FLIGHT, HOLD_NO_BOARD, HOLD_POSE_RMS, HOLD_SETTLING, HOLD_MOVING, HOLD_FEW_CORNERS, NO_PHOTOS),
            ),
        ),
        ("GYRO_STATE".to_string(), table(gyro)),
        ("SURFACE_STATE".to_string(), table(surface)),
        ("PLACE_CHECK".to_string(), table(place)),
        ("STEP".to_string(), table(steps)),
        ("CALIB_REJECTION".to_string(), table(calib_rejections())),
        ("CALIB_RETRY_REASON".to_string(), table(calib_rejections())),
    ])
}

/// The calibration's rejection codes (`calib::solve::Rejection::code`).
fn calib_rejections() -> [(&'static str, i32); 10] {
    [
        ("TOO_FEW_VIEWS", 1),
        ("HIGH_RMS", 2),
        ("IMPLAUSIBLE", 3),
        ("FOCAL_UNCERTAIN", 4),
        ("SOLVER_FAILED", 5),
        ("SHAPE_UNCERTAIN", 6),
        ("SIZE_CHANGED", 7),
        ("GYRO_UNFITTED", 8),
        ("BOARD_MOVED", 9),
        ("TOO_FEW_CORNERS", 10),
    ]
}

fn gyro_name(s: GyroState) -> &'static str {
    match s {
        GyroState::Absent => "ABSENT",
        GyroState::Calibrating => "CALIBRATING",
        GyroState::PlatformMount => "PLATFORM_MOUNT",
        GyroState::FittedMount => "FITTED_MOUNT",
    }
}

fn surface_name(s: SurfaceState) -> &'static str {
    match s {
        SurfaceState::Unmeasured => "UNMEASURED",
        SurfaceState::Measuring => "MEASURING",
        SurfaceState::Verified => "VERIFIED",
        SurfaceState::Replaced => "REPLACED",
        SurfaceState::Approximate => "APPROXIMATE",
    }
}

fn placement_name(s: PlacementState) -> &'static str {
    match s {
        PlacementState::Idle => "IDLE",
        PlacementState::Checking => "CHECKING",
        PlacementState::Confirmed => "CONFIRMED",
        PlacementState::Replaced => "REPLACED",
        PlacementState::TimedOut => "TIMED_OUT",
    }
}

fn step_name(s: Step) -> &'static str {
    match s {
        Step::Expert => "EXPERT",
        Step::Board => "BOARD",
        Step::Focus => "FOCUS",
        Step::Calibrate => "CALIBRATE",
        Step::Laser => "LASER",
        Step::Scan => "SCAN",
        Step::Saved => "SAVED",
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use super::*;

    #[test]
    fn the_slot_table_names_every_slot_once() {
        let indices: BTreeSet<usize> = slots().into_values().collect();
        assert_eq!(indices, (0..h::LEN).collect(), "frame_out::h and tape::names::slots differ");
    }

    #[test]
    fn codes_and_bits_are_unique() {
        assert_eq!(commands().values().collect::<BTreeSet<_>>().len(), commands().len());
        assert_eq!(events().values().collect::<BTreeSet<_>>().len(), events().len());
        assert_eq!(labels()["CALIB_FIT"]["4"], "tilt");
        assert_eq!(labels()["GYRO_STATE"]["3"], "fitted mount");
        assert_eq!(labels()["STEP"]["3"], "calibrate");
    }
}
