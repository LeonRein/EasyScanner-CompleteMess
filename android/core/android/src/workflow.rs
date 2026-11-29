//! The core rows of the step × component matrix (`docs/workflow.md`,
//! section 9): what runs and what is drawn in each step and sub-state.
//!
//! The app tells the engine which step is on screen (`cmd::STEP`); the
//! sub-state follows from the engine's own flags ([`Column::of`]). Every
//! per-frame component asks [`Column::allows`] before it runs or draws, and
//! reports in `h::RAN` that it ran ([`Row::bit`]). Expert mode is outside
//! the matrix: there the settings decide, except that the camera
//! calibration's views are never mixed with a laser stripe or a shape view.

/// Expert mode exists in this build: the debug build (`expert` feature)
/// and the tests. The release build has no expert step (P12).
pub const EXPERT_BUILT: bool = cfg!(any(test, feature = "expert"));

/// The step on screen (`h::STEP` codes: Kotlin `Step` ordinal + 1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Expert mode: the settings decide. Only where [`EXPERT_BUILT`].
    Expert,
    Board,
    Focus,
    Calibrate,
    Laser,
    Scan,
    /// The scan's result.
    Saved,
}

impl Default for Step {
    /// Where the engine starts: expert mode where it is built (the app
    /// switches to its step at once), else the guided flow's first step.
    fn default() -> Step {
        if EXPERT_BUILT { Step::Expert } else { Step::Board }
    }
}

impl Step {
    /// The step named `name` (case-insensitive) as the app and the spec
    /// write it; "expert" only where [`EXPERT_BUILT`].
    pub fn parse(name: &str) -> Option<Step> {
        Some(match name.to_ascii_lowercase().as_str() {
            "expert" if EXPERT_BUILT => Step::Expert,
            "board" => Step::Board,
            "focus" => Step::Focus,
            "calibrate" => Step::Calibrate,
            "laser" => Step::Laser,
            "scan" => Step::Scan,
            "saved" | "done" => Step::Saved,
            _ => return None,
        })
    }

    /// The code in `h::STEP`.
    pub fn code(self) -> u8 {
        match self {
            Step::Expert => 0,
            Step::Board => 1,
            Step::Focus => 2,
            Step::Calibrate => 3,
            Step::Laser => 4,
            Step::Scan => 5,
            Step::Saved => 6,
        }
    }
}

/// A column of the matrix: a step and its sub-state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Column {
    Expert { calibrating: bool },
    Board,
    Focus,
    CalibrateIdle,
    CalibrateCollecting,
    CalibrateSolving,
    LaserIdle,
    LaserCollecting,
    ScanPlace,
    ScanRunning,
    ScanPaused,
    Saved,
}

/// The engine flags a step's sub-state is read from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Flags {
    pub calib_collecting: bool,
    pub calib_solving: bool,
    pub plane_active: bool,
    pub scan_on: bool,
    /// A scan session is open.
    pub session_open: bool,
}

/// The core rows of the matrix, in its order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Row {
    BoardDetector,
    CornerSharpness,
    CalibCollector,
    CalibSolver,
    CalibRecording,
    GyroFit,
    MotionCorrection,
    ShapeViews,
    LaserDetector,
    LaserClassify,
    PlaneCollector,
    PlaneCheck,
    CloudAccumulate,
    PhotoSession,
    Recording,
    Checkpoint,
    OverlayOutline,
    OverlayGrid,
    OverlayCorners,
    OverlayAxes,
    OverlayVolume,
    OverlayLaser,
    OverlayCloud,
}

impl Row {
    /// Every row, for tests that walk the matrix.
    #[allow(dead_code)]
    pub const ALL: [Row; 23] = [
        Row::BoardDetector,
        Row::CornerSharpness,
        Row::CalibCollector,
        Row::CalibSolver,
        Row::CalibRecording,
        Row::GyroFit,
        Row::MotionCorrection,
        Row::ShapeViews,
        Row::LaserDetector,
        Row::LaserClassify,
        Row::PlaneCollector,
        Row::PlaneCheck,
        Row::CloudAccumulate,
        Row::PhotoSession,
        Row::Recording,
        Row::Checkpoint,
        Row::OverlayOutline,
        Row::OverlayGrid,
        Row::OverlayCorners,
        Row::OverlayAxes,
        Row::OverlayVolume,
        Row::OverlayLaser,
        Row::OverlayCloud,
    ];

    /// The row's id in the spec's matrix.
    #[allow(dead_code)]
    pub fn id(self) -> &'static str {
        match self {
            Row::BoardDetector => "board_detector",
            Row::CornerSharpness => "corner_sharpness",
            Row::CalibCollector => "calib_collector",
            Row::CalibSolver => "calib_solver",
            Row::CalibRecording => "calib_recording",
            Row::GyroFit => "gyro_fit",
            Row::MotionCorrection => "motion_correction",
            Row::ShapeViews => "shape_views",
            Row::LaserDetector => "laser_detector",
            Row::LaserClassify => "laser_classify",
            Row::PlaneCollector => "plane_collector",
            Row::PlaneCheck => "plane_check",
            Row::CloudAccumulate => "cloud_accumulate",
            Row::PhotoSession => "photo_session",
            Row::Recording => "recording",
            Row::Checkpoint => "checkpoint",
            Row::OverlayOutline => "overlay_outline",
            Row::OverlayGrid => "overlay_grid",
            Row::OverlayCorners => "overlay_corners",
            Row::OverlayAxes => "overlay_axes",
            Row::OverlayVolume => "overlay_volume",
            Row::OverlayLaser => "overlay_laser",
            Row::OverlayCloud => "overlay_cloud",
        }
    }

    /// The row's bit in `h::RAN`: set when it ran (or drew) this frame.
    pub fn bit(self) -> u32 {
        1 << (self as u32)
    }
}

impl Column {
    /// The column `step` is in, given the engine's flags.
    pub fn of(step: Step, f: Flags) -> Column {
        match step {
            Step::Expert => Column::Expert { calibrating: f.calib_collecting || f.calib_solving },
            Step::Board => Column::Board,
            Step::Focus => Column::Focus,
            Step::Calibrate if f.calib_solving => Column::CalibrateSolving,
            Step::Calibrate if f.calib_collecting => Column::CalibrateCollecting,
            Step::Calibrate => Column::CalibrateIdle,
            Step::Laser if f.plane_active => Column::LaserCollecting,
            Step::Laser => Column::LaserIdle,
            Step::Scan if f.scan_on => Column::ScanRunning,
            Step::Scan if f.session_open => Column::ScanPaused,
            Step::Scan => Column::ScanPlace,
            Step::Saved => Column::Saved,
        }
    }

    /// The pose takes the corners of the whole markers as well as the
    /// ChArUco corners (`T-5-pose-points`): where the laser is measured, an
    /// object hides the corners around it. The camera calibration measures
    /// ChArUco corners only.
    pub fn pose_from_markers(self) -> bool {
        use Column::*;
        match self {
            Expert { calibrating } => !calibrating,
            col => matches!(col, LaserIdle | LaserCollecting | ScanPlace | ScanRunning | ScanPaused),
        }
    }

    /// Whether `row` may run (or draw) in this column: the matrix's cell.
    pub fn allows(self, row: Row) -> bool {
        use Column::*;
        use Row::*;
        match self {
            // the settings decide; a calibration's views see no stripe and
            // are no shape views, and its target is the only thing drawn
            Expert { calibrating } => {
                !calibrating
                    || !matches!(
                        row,
                        LaserDetector
                            | LaserClassify
                            | ShapeViews
                            | OverlayOutline
                            | OverlayGrid
                            | OverlayCorners
                            | OverlayAxes
                            | OverlayVolume
                            | OverlayLaser
                    )
            }
            col => match row {
                BoardDetector => true,
                CornerSharpness | CalibCollector | CalibRecording => col == CalibrateCollecting,
                CalibSolver => col == CalibrateSolving,
                GyroFit => matches!(
                    col,
                    CalibrateCollecting | CalibrateSolving | LaserIdle | LaserCollecting | ScanPlace | ScanRunning | ScanPaused
                ),
                MotionCorrection | ShapeViews | LaserDetector | OverlayLaser => {
                    matches!(col, LaserIdle | LaserCollecting | ScanPlace | ScanRunning | ScanPaused)
                }
                LaserClassify => matches!(col, ScanPlace | ScanRunning | ScanPaused),
                PlaneCollector => col == LaserCollecting,
                PlaneCheck | CloudAccumulate => col == ScanRunning,
                PhotoSession | Recording | Checkpoint | OverlayCloud => matches!(col, ScanRunning | ScanPaused),
                OverlayOutline => !matches!(col, CalibrateCollecting | CalibrateSolving),
                OverlayGrid => col == Board,
                OverlayCorners | OverlayAxes => false,
                OverlayVolume => matches!(col, Focus | ScanPlace | ScanRunning | ScanPaused),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_row_has_its_own_bit() {
        let all = Row::ALL.iter().fold(0u32, |acc, r| {
            assert_eq!(acc & r.bit(), 0, "{} shares a bit", r.id());
            acc | r.bit()
        });
        // h::RAN is an f32: the bits must stay exact
        assert!(all < 1 << 24);
    }

    #[test]
    fn only_laser_and_scan_pose_from_marker_corners() {
        let f = Flags::default();
        for (step, markers) in [
            (Step::Board, false),
            (Step::Focus, false),
            (Step::Calibrate, false),
            (Step::Laser, true),
            (Step::Scan, true),
            (Step::Saved, false),
        ] {
            assert_eq!(Column::of(step, f).pose_from_markers(), markers, "{step:?}");
        }
        let collecting = Flags { calib_collecting: true, ..f };
        assert!(!Column::of(Step::Expert, collecting).pose_from_markers());
    }

    #[test]
    fn steps_are_read_from_their_names() {
        for (name, step) in [
            ("expert", Step::Expert),
            ("BOARD", Step::Board),
            ("focus", Step::Focus),
            ("CALIBRATE", Step::Calibrate),
            ("laser", Step::Laser),
            ("SCAN", Step::Scan),
            ("SAVED", Step::Saved),
        ] {
            assert_eq!(Step::parse(name), Some(step));
        }
        assert_eq!(Step::parse("later"), None);
    }
}
