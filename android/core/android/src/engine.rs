//! The per-frame pipeline and the scanner's modes — the desktop prototype's `app.py`
//! main loop without the window: board pose (gyro-fused, rolling-shutter
//! corrected, on the board's measured shape) → live intrinsics calibration →
//! laser stripe in the working volume → laser-plane calibration → plane
//! triangulation into the board-frame cloud → overlay layers.
//!
//! One `Engine` is driven from a single thread (the app's processing thread):
//! frames, configuration and commands all arrive there, so it needs no locks.
//! Only the intrinsics solve and the board-shape fits run elsewhere (see
//! `calib` and `surface`).

use std::collections::VecDeque;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use opencv::core::{CV_8UC1, Mat, Point2f, Vector};
use scan_algo::atomic_file::{write_atomic, write_bytes_atomic};
use scan_algo::board_surface::{self, BoardSurface, SurfaceFit, SurfaceView};
use scan_algo::calib_guide::{Phase, RangeHint, TargetState};
use scan_algo::cloud::PointCloud;
use scan_algo::cloud_filter::{self, CleanStats};
use scan_algo::config::{self, BoardSpec, Config, IntrinsicsFile, SavedPlane};
use scan_algo::corner_sharpness::{MAX_SHARP_SIGMA_PX, edge_sigma, is_sharp};
use scan_algo::focus::laplacian_variance;
use scan_algo::fusion::{GyroState, PoseFusion};
use scan_algo::gate::{self, FrameQuality, GateStats, Reject};
use scan_algo::geom::{FaceOutFrame, Intrinsics, Pose, V3, euler_xyz_deg};
use scan_algo::image_motion::ImageMotion;
use scan_algo::imu::GyroSample;
use scan_algo::keyframe::{Due, Hold, Miss, PoseTrack, TrackedPose, Trigger};
use scan_algo::laser::{LaserDetector, LaserParams, Roi, YuvFrame};
use scan_algo::overlay;
use scan_algo::photo_session::{Cylinder, PhotoSession, SessionInfo};
use scan_algo::plane::{PlaneCalibrator, PlaneFit};
use scan_algo::plane_check::{PlaneCheck, PlaneVerdict};
use scan_algo::recording::session::SessionRecorder;
use scan_algo::recording::{CornerRec, FrameRec, Header, PlaneRec, PoseObs, ScanOutcome, Setup};
use scan_algo::rolling::RowClock;
use scan_algo::stripe::{self, BoardStripe};
use scan_algo::surface_monitor::Verdict;
use scan_algo::volume::Volume;
use serde::Deserialize;

use crate::board::{BoardTracker, PoseResult, corner_bbox, distance};
use crate::calib::record::{CalibRecorder, FrameLine, PoseLine};
use crate::calib::{CalibState, Calibration, Frame as CalibFrame, LiveCalibrator, Outcome, Start, Step};
use crate::frame_out::{FrameOut, calib_fit, calib_phase, calib_target, ev, h, laser_state, layer, photo_state, plane_advice, scan_stop};
use crate::session_calib::{SessionCalibration, SessionPlane};
use crate::surface::{Settled, SurfaceTracker};
use crate::workflow::{Column, Flags, Row, Step as FlowStep};

/// Commands from the app (`NativeCore.Cmd`).
pub mod cmd {
    pub const CALIB_START: i32 = 1;
    pub const CALIB_STOP: i32 = 2;
    pub const CALIB_CAPTURE: i32 = 3;
    pub const CALIB_RESET: i32 = 4;
    pub const PLANE_START: i32 = 5;
    pub const PLANE_STOP: i32 = 6;
    pub const PLANE_FORCE: i32 = 7;
    pub const SCAN_START: i32 = 8;
    pub const SCAN_STOP: i32 = 9;
    pub const CLOUD_CLEAR: i32 = 10;
    pub const EXPORT_PLY: i32 = 11;
    pub const FORGET_INTRINSICS: i32 = 12;
    pub const FORGET_PLANE: i32 = 13;
    /// arg: `{"dir", "session_id", "started_utc", "serial"}` — open a photo session
    pub const PHOTOS_START: i32 = 14;
    /// close it: drop stills in flight, write `laser.ply`
    pub const PHOTOS_STOP: i32 = 15;
    /// take the next keyframe as soon as the camera is steady
    pub const PHOTO_SNAP: i32 = 16;
    /// arg: `{"file", "ts", "w", "h"}` — a still the app wrote for a requested keyframe
    pub const PHOTO_ADD: i32 = 17;
    /// arg: why — the requested still could not be taken or written
    pub const PHOTO_FAILED: i32 = 18;
    /// pause the scan and write the cloud into the open session (the app is leaving the screen)
    pub const CHECKPOINT: i32 = 19;
    /// no more photos in the open session, which keeps the scan (no still stream can be had)
    pub const PHOTOS_OFF: i32 = 20;
    /// drop the board's measured shape and measure it again
    pub const FORGET_SURFACE: i32 = 21;
    /// use the saved camera calibration (and the laser plane fitted through
    /// it) as this session's: expert mode only, the guided flow measures anew
    pub const ADOPT_SAVED: i32 = 22;
    /// the user cannot reach the calibration's current target: show the next
    pub const CALIB_SKIP: i32 = 23;
    /// arg: the step on screen (`board`, `focus`, `calibrate`, `laser`,
    /// `scan`, `done`, or `expert`): what runs and is drawn follows it
    /// ([`crate::workflow`])
    pub const STEP: i32 = 24;
    /// arg: `moving` or `stationary`, the lens state at the focus lock: no
    /// calibration view is taken while it moves
    pub const LENS: i32 = 25;
    /// measure the board's shape again through the session's calibration,
    /// held fixed (`T-3-remeasure`)
    pub const CALIB_REMEASURE: i32 = 26;
}

/// The Z-up cloud a session keeps next to orbiter-native's `laser.ply`.
const SESSION_SCAN_PLY: &str = "scan.ply";
/// What the session's clouds are and how they were measured.
const SESSION_SUMMARY: &str = "scan.json";

/// A running scan writes its cloud into the open session at least this
/// often, so a crash or a dead battery loses at most this much of a sweep.
const CHECKPOINT_INTERVAL: Duration = Duration::from_secs(30);
/// ... and never spends more than 1/this of the scan's time writing it.
const CHECKPOINT_DUTY: u32 = 20;

/// Points drawn from the accumulated cloud each frame.
const PREVIEW_POINTS: usize = 4000;
/// The gyro's recent trusted views kept to refit it through a new camera
/// calibration: about the poses its fit uses (8 s at 30 fps).
const GYRO_REFIT_VIEWS: usize = 240;
/// `h::GYRO_STATE` for a gyro that did not fit in the calibration's rounds
/// (after `fusion::GyroState`'s codes).
const GYRO_UNUSABLE: f64 = 4.0;
/// Analysis frames kept for posing stills (~4 s at 30 fps, ~2 s at 60).
const TRACK_FRAMES: usize = 128;
/// A still whose own frame was skipped is posed between its neighbours only
/// when they are this close (≈ 4 frames at 30 fps).
const MAX_INTERP_GAP_NS: i64 = 140_000_000;
/// A still is given up on when no frame at or after its exposure arrives in
/// this many frames.
const STILL_PATIENCE_FRAMES: u32 = 60;
/// Laser points this close to the board are its surface, not the object
/// (orbiter-native's `floor_mm`).
const FLOOR_MM: f64 = 5.0;
/// A photo counts as laser-free only when no stripe was seen this close to
/// its exposure, either side: a stripe the detector missed in one frame would
/// otherwise go un-inpainted into the texture.
const LASER_NEAR_NS: i64 = 1_000_000_000;
/// Stills failing this many times in a row close the session: the cause
/// repeats (disk, camera) and retrying only burns captures.
const MAX_PHOTO_FAILURES: u32 = 5;

#[derive(Default)]
struct Messages {
    calib: String,
    plane: String,
    scan: String,
    photos: String,
    surface: String,
}

/// A still written by the app, waiting for its exposure's pose.
struct Still {
    file: PathBuf,
    ts_ns: i64,
    wh: (u32, u32),
    frames_waited: u32,
}

#[derive(Deserialize)]
struct PhotosStartArg {
    dir: PathBuf,
    session_id: String,
    started_utc: String,
    #[serde(default)]
    serial: f64,
    /// take photo keyframes; without them the session only keeps the scan
    #[serde(default = "yes")]
    photos: bool,
    /// a new scan: start from an empty cloud, unless it holds points no
    /// session has saved yet (those go into this one rather than away)
    #[serde(default)]
    fresh: bool,
}

fn yes() -> bool {
    true
}

#[derive(Deserialize)]
struct PhotoAddArg {
    file: PathBuf,
    ts: i64,
    w: u32,
    h: u32,
}

pub struct Engine {
    dir: PathBuf,
    cfg: Config,
    tracker: BoardTracker,
    k_base: Intrinsics,
    /// The saved calibration of this camera: a seed for the solve, never
    /// counted as calibrated by itself.
    k_file: Option<IntrinsicsFile>,
    /// The camera calibration this process made (or adopted on purpose).
    session_k: Option<SessionCalibration>,
    /// The serial the next session calibration gets.
    next_calibration: u32,
    calib: LiveCalibrator,
    /// The laser plane fitted in this process, and through which calibration.
    plane: Option<SessionPlane>,
    plane_cal: PlaneCalibrator,
    /// Whether the saved plane still matches the stripe on the board.
    plane_check: PlaneCheck,
    plane_active: bool,
    plane_solved_at: usize,
    /// The board's measured shape, kept current from steady frames.
    surface: SurfaceTracker,
    scan_on: bool,
    /// Why the core stopped the scan by itself (a `scan_stop` value), for
    /// the app to explain; cleared by the next start.
    scan_stop: f64,
    cloud: PointCloud,
    /// The cloud has points the open session (or, with none open, any session) has not written.
    cloud_unsaved: bool,
    /// The open session's points were measured with a setup that has since
    /// changed and could not be written: they wait for Finish, and no
    /// scan adds to them.
    cloud_stale: bool,
    preview: Vec<[f32; 3]>,
    frame_no: u64,
    laser: LaserDetector,
    laser_px: Vec<[f32; 2]>,
    full_roi: Roi,
    last_wh: (u32, u32),
    focus_max: f64,
    msgs: Messages,
    events: u32,
    out: FrameOut,
    segs: Vec<[f32; 4]>,
    pts: Vec<[f32; 2]>,
    pts_in: Vec<[f32; 2]>,
    pts_out: Vec<[f32; 2]>,
    track: PoseTrack,
    /// How fast the board's corners move in the image, and this frame's speed.
    image_motion: ImageMotion,
    /// The running camera calibration's record, when sessions are recorded.
    calib_rec: Option<CalibRecorder>,
    /// Each detected corner's edge width (px), in the tracker's order.
    corner_sigma: Vec<Option<f32>>,
    /// The detected corners sharp enough to calibrate with, and their ids.
    sharp_corners: Vector<Point2f>,
    sharp_ids: Vector<i32>,
    image_speed: Option<f64>,
    /// How fast the picture moves (`h::VIEW_SPEED`): the corners' speed,
    /// or without corners in view the gyro's, so a board lost to motion
    /// blur reads as moving, not as gone.
    view_speed: Option<f64>,
    /// What the calibration did with this frame, while it collects.
    calib_step: Option<Step>,
    /// Gyro samples, the gyro calibration and the recent motion.
    fusion: PoseFusion,
    trigger: Trigger,
    photos: Option<PhotoSession>,
    photos_enabled: bool,
    stills: Vec<Still>,
    photo_state: f64,
    photo_serial: f64,
    /// Timestamps of recent frames with a laser stripe in view.
    stripe_seen: VecDeque<i64>,
    /// The guided step on screen, which decides what runs and is drawn.
    step: FlowStep,
    /// What ran this frame and since the last one, as a command's
    /// checkpoint ([`Row::bit`]s, `h::RAN`).
    ran: u32,
    /// The lens reports moving (`cmd::LENS`).
    lens_moving: bool,
    /// The calibration was accepted with the gyro still not fitted after
    /// every round of poses: it is not usable this session.
    gyro_fit_missed: bool,
    /// The corners of the recent frames the gyro was fitted to, at their
    /// reference instants: refit through a new calibration's K.
    gyro_views: VecDeque<(f64, SurfaceView)>,
    /// The scan gate's verdicts on posed frames since the scan started.
    gate_stats: GateStats,
    /// The open session's raw recording, when sessions are recorded.
    recorder: Option<SessionRecorder>,
    /// When a running scan next writes its cloud into the open session.
    checkpoint_due: Instant,
    /// Why the open session's cloud could not be written last time (a full
    /// disk): a Finish that failed keeps the session open, a checkpoint that
    /// failed keeps scanning. Cleared by the next write that succeeds and
    /// when the session closes.
    save_error: Option<String>,
    /// Points of the cloud in the open session's `laser.ply`.
    laser_written: usize,
}

impl Engine {
    /// The calibration, for the end-to-end tests to look into.
    #[cfg(test)]
    pub(crate) fn calibrator(&self) -> &LiveCalibrator {
        &self.calib
    }

    pub fn new(dir: PathBuf) -> opencv::Result<Engine> {
        let cfg = Config::default();
        let tracker = BoardTracker::new(cfg.board, cfg.detector.aruco3, cfg.detector.roi_tracking)?;
        let surface = SurfaceTracker::new(&dir, cfg.board, cfg.board_surface);
        let mut e = Engine {
            surface,
            calib: LiveCalibrator::new(cfg.board),
            plane_cal: PlaneCalibrator::new(cfg.plane_views),
            plane_check: PlaneCheck::new(cfg.plane_check),
            cloud: PointCloud::new(cfg.max_cloud_points),
            dir,
            tracker,
            k_base: default_guess(),
            k_file: None,
            session_k: None,
            next_calibration: 1,
            plane: None,
            plane_active: false,
            plane_solved_at: 0,
            scan_on: false,
            scan_stop: scan_stop::NONE,
            cloud_unsaved: false,
            cloud_stale: false,
            preview: Vec::new(),
            frame_no: 0,
            laser: LaserDetector::default(),
            laser_px: Vec::new(),
            full_roi: Roi::default(),
            last_wh: (0, 0),
            focus_max: 1e-6,
            msgs: Messages::default(),
            events: ev::MESSAGES,
            out: FrameOut::default(),
            segs: Vec::new(),
            pts: Vec::new(),
            pts_in: Vec::new(),
            pts_out: Vec::new(),
            track: PoseTrack::new(TRACK_FRAMES),
            image_motion: ImageMotion::default(),
            calib_rec: None,
            corner_sigma: Vec::new(),
            sharp_corners: Vector::new(),
            sharp_ids: Vector::new(),
            image_speed: None,
            view_speed: None,
            calib_step: None,
            fusion: PoseFusion::new(cfg.fusion),
            trigger: Trigger::default(),
            photos: None,
            photos_enabled: true,
            stills: Vec::new(),
            photo_state: photo_state::OFF,
            photo_serial: 0.0,
            stripe_seen: VecDeque::new(),
            step: FlowStep::default(),
            ran: 0,
            lens_moving: false,
            gyro_fit_missed: false,
            gyro_views: VecDeque::with_capacity(GYRO_REFIT_VIEWS),
            gate_stats: GateStats::default(),
            recorder: None,
            checkpoint_due: Instant::now(),
            save_error: None,
            laser_written: 0,
            cfg,
        };
        e.reload_calibrations(true);
        Ok(e)
    }

    /// Apply a new configuration (JSON from the app).
    pub fn configure(&mut self, json: &str) -> Result<(), String> {
        let cfg: Config = serde_json::from_str(json).map_err(|e| format!("bad config: {e}"))?;
        if cfg.board != self.cfg.board || cfg.detector != self.cfg.detector {
            self.tracker = BoardTracker::new(cfg.board, cfg.detector.aruco3, cfg.detector.roi_tracking).map_err(|e| e.to_string())?;
        }
        let board_changed = cfg.board != self.cfg.board;
        let camera_changed = cfg.camera.id != self.cfg.camera.id;
        let focus_changed = cfg.camera.focus_diopters != self.cfg.camera.focus_diopters;
        if board_changed {
            // a different board invalidates collected views and lines, the
            // calibration measured against the old board's geometry, and the
            // frame the cloud and an open photo session's poses are in
            self.restart_calibrations("the board changed");
            self.drop_session_calibration();
            self.end_scan("board changed");
        }
        if camera_changed || focus_changed {
            // views and lines (and a solve in flight) were taken through the
            // old camera or focus; they must not end up in the new one's
            // files. Focus breathing makes another focus another lens model:
            // the calibration, the plane met through it, the shape seen
            // through it and the points so far all belong to the old one.
            self.restart_calibrations("the camera or its focus changed");
            self.drop_session_calibration();
            self.surface.camera_changed();
            self.end_scan(if camera_changed { "camera changed" } else { "focus changed" });
        }
        if camera_changed {
            // another camera sits at another angle to the gyro
            self.fusion = PoseFusion::new(cfg.fusion);
        }
        self.fusion.set_cfg(cfg.fusion);
        self.fusion.set_platform_mount(cfg.camera.cam_from_imu);
        self.calib.set_board(cfg.board);
        self.plane_cal.min_lines = cfg.plane_views.max(3);
        self.plane_cal.fit = cfg.plane_fit;
        self.plane_check.set_cfg(cfg.plane_check);
        self.cloud.max_points = cfg.max_cloud_points;
        self.surface.configure(&self.dir, cfg.board, cfg.board_surface);
        self.cfg = cfg;
        let k_before = self.k_base;
        self.reload_calibrations(camera_changed);
        // a model, not bits: a K just solved and the same K read back from its file differ in the last digits
        if !self.k_base.same_model(&k_before) {
            self.camera_model_changed("camera model changed");
        }
        self.events |= ev::MESSAGES;
        Ok(())
    }

    /// Drop the views and laser lines collected so far: `why` they no longer
    /// fit. A calibration that was running says so instead of quietly
    /// counting from zero.
    fn restart_calibrations(&mut self, why: &str) {
        // a saved calibration is not stopped: it was finished before
        if !matches!(self.calib.state(), CalibState::Idle | CalibState::Saved) {
            self.msgs.calib = format!("camera calibration stopped: {why} — start it again");
        }
        self.calib.reset();
        self.end_calib_record();
        if self.plane_active {
            self.msgs.plane = format!("laser lines dropped: {why}");
        }
        self.plane_cal.reset();
        self.plane_solved_at = 0;
    }

    /// `k_base` now holds another camera model: the session's photos and
    /// poses, and the laser lines collected so far, are in the old one.
    fn camera_model_changed(&mut self, why: &str) {
        self.end_scan(why);
        self.plane_cal.reset();
        self.plane_solved_at = 0;
        self.surface.camera_changed();
    }

    /// The laser plane, when it was fitted with the current camera model and
    /// that model was calibrated at the focus in use: at another focus the
    /// lens is another model, and the plane fitted through the old one
    /// would triangulate every point with it.
    fn usable_plane(&self) -> Option<(V3, f64)> {
        let calibration = self.session_k.as_ref().filter(|_| self.k_ok())?;
        self.plane.filter(|p| p.fits(calibration)).map(|p| (p.plane.n, p.plane.d))
    }

    /// The guided calibration ended without a gyro fit, and none came since:
    /// no motion correction, and a stricter scan gate (docs/workflow.md 4.3).
    fn gyro_unusable(&self) -> bool {
        self.gyro_fit_missed && self.fusion.gyro_state() == GyroState::Calibrating
    }

    /// This session's camera calibration holds for the camera and lens focus in use.
    fn k_ok(&self) -> bool {
        self.session_k.as_ref().is_some_and(|c| c.holds_for(&self.cfg.camera.id, self.cfg.camera.focus_diopters))
    }

    /// The session's camera calibration no longer holds (another board,
    /// camera or focus): calibrating again is the only way back, and the
    /// plane fitted through it goes with it.
    fn drop_session_calibration(&mut self) {
        if self.session_k.take().is_some() {
            self.plane = None;
            self.plane_check.reset();
        }
    }

    /// The camera model frames are processed with: this session's
    /// calibration, else the saved one of this camera as a seed, else the
    /// camera's own estimate, else the desktop prototype's default guess.
    /// `camera_changed`: the saved file is read again.
    fn reload_calibrations(&mut self, camera_changed: bool) {
        if camera_changed || self.k_file.is_none() {
            self.k_file = config::load_intrinsics(&self.dir, &self.cfg.camera.id);
        }
        self.k_base = match (&self.session_k, &self.k_file, self.cfg.camera.guess) {
            (Some(c), _, _) if c.camera_id() == self.cfg.camera.id => c.k(),
            (_, Some(f), _) => f.intrinsics(),
            (_, None, Some(g)) => g.into(),
            (_, None, None) => default_guess(),
        };
        self.announce_setup();
    }

    /// The frames are `w`×`h` now. A calibration holds only at the size it
    /// was measured at, and is never scaled to another (docs/workflow.md,
    /// 4.3, `I-size-changed`): one measured at another size, the plane
    /// fitted through it and the scan measured with both end, and say so.
    fn size_changed(&mut self, w: u32, h: u32) {
        let Some(old) = self.session_k.as_ref().map(SessionCalibration::k) else {
            return;
        };
        if (old.width, old.height) == (f64::from(w), f64::from(h)) {
            return;
        }
        let why = format!("the camera changed its picture size from {}×{} to {w}×{h}", old.width, old.height);
        self.camera_model_changed(&why);
        self.drop_session_calibration();
        self.reload_calibrations(false);
        self.msgs.calib = format!("camera calibration no longer holds: {why} — calibrate again");
        self.events |= ev::MESSAGES;
    }

    /// Take the saved calibration at this focus, and the plane fitted
    /// through it, as this session's (`cmd::ADOPT_SAVED`).
    fn adopt_saved(&mut self) -> String {
        let focus = self.cfg.camera.focus_diopters;
        let Some(file) = self.k_file.clone() else {
            return "no saved camera calibration for this camera".to_string();
        };
        let calibration = SessionCalibration::new(self.next_calibration, file.intrinsics(), &self.cfg.camera.id, file.focus_diopters);
        if !calibration.holds_for(&self.cfg.camera.id, focus) {
            return "the saved camera calibration was taken at another focus".to_string();
        }
        let (w, h) = self.last_wh;
        if w > 0 && (file.width, file.height) != (w, h) {
            return format!("the saved camera calibration was taken at {}×{}, not at {w}×{h}", file.width, file.height);
        }
        self.next_calibration += 1;
        let k_before = self.k_base;
        // the plane is replaced below even when the model stays: the scan
        // measured through the old one ends either way
        self.end_scan("saved calibration adopted");
        self.session_k = Some(calibration);
        self.reload_calibrations(false);
        if !self.k_base.same_model(&k_before) {
            self.camera_model_changed("saved calibration adopted");
        }
        self.events |= ev::CALIBRATION_ADOPTED;
        let serial = self.next_calibration - 1;
        self.plane = config::load_plane(&self.dir, &self.cfg.camera.id)
            .filter(|p| p.fits(&file.intrinsics()))
            .map(|plane| SessionPlane { plane, calibration: serial });
        self.plane_check.reset();
        self.announce_setup();
        if self.plane.is_some() { "saved camera calibration and laser plane in use" } else { "saved camera calibration in use" }.to_string()
    }

    /// End the scan and its session: the setup the cloud was measured
    /// through changed (`why`). Whatever the cloud holds is in the old
    /// setup's frame: it goes into the session's files, if one is open,
    /// and never into a later scan. The reason says which of the two
    /// happened to the points. Points that cannot be written (a full disk)
    /// keep their session open instead: nothing more is scanned into it
    /// ([`Self::cloud_stale`]), and Finish writes it once there is room.
    fn end_scan(&mut self, why: &str) {
        let session = self.photos.is_some();
        // points a Finish already wrote are no loss
        let had_points = self.scan_on || self.cloud_unsaved;
        self.scan_on = false;
        if session
            && self.cloud_unsaved
            && let Err(e) = self.write_session_clouds()
        {
            let reason = io_reason(&e);
            log::warn!("{why}: the scan could not be written: {reason}");
            self.msgs.scan = format!("scan stopped: {why} — its points could NOT be saved: {reason}");
            self.save_error = Some(reason);
            self.cloud_stale = true;
            self.scan_stop = scan_stop::SETUP_CHANGED;
            self.events |= ev::MESSAGES;
            return;
        }
        // closing the session clears its reason: the one set below is this end's
        self.close_photos(why);
        // a write that failed in closing leaves the points unsaved: they go all the same
        let saved = session && !self.cloud_unsaved;
        if session || had_points {
            self.scan_stop = if saved { scan_stop::SETUP_CHANGED } else { scan_stop::SETUP_DISCARDED };
            self.msgs.scan = format!("scan ended: {why}");
            self.events |= ev::MESSAGES;
        }
        self.cloud.clear();
        self.preview.clear();
        self.cloud_unsaved = false;
        self.laser_written = 0;
    }

    /// The calibration frames are processed with, for the session's recording.
    fn current_setup(&self) -> Setup {
        Setup {
            intrinsics: self.k_base.into(),
            laser_plane: self.usable_plane().map(|(n, d)| PlaneRec { n, d }),
            board_surface: self.surface.measured().map(|m| m.surface.clone()),
        }
    }

    /// Tell the recording the calibration may have changed.
    fn announce_setup(&mut self) {
        let setup = self.current_setup();
        if let Some(r) = &mut self.recorder {
            r.set_setup(setup);
        }
    }

    fn volume(&self) -> Volume {
        let b = &self.cfg.board;
        let height = if self.cfg.volume.height_mm > 0.0 { self.cfg.volume.height_mm } else { b.width_mm().max(b.height_mm()) };
        Volume { board_w: b.width_mm(), board_h: b.height_mm(), margin: self.cfg.volume.margin_mm, height }
    }

    fn laser_params(&self) -> LaserParams {
        LaserParams {
            color: self.cfg.laser.laser_color(),
            thresh: self.cfg.laser.thresh,
            min_sat: self.cfg.laser.min_sat,
            ..LaserParams::default()
        }
    }

    /// Gyroscope samples that arrived since the last frame (oldest first).
    pub fn push_gyro(&mut self, samples: &[GyroSample]) {
        for s in samples {
            self.fusion.push_gyro(*s);
        }
        if let Some(r) = &mut self.recorder {
            r.push_gyro(samples);
        }
    }

    /// Hand a frame's raw observations, and what the scan made of it, to the
    /// session's recorder.
    fn record_frame(&mut self, f: &YuvFrame, clock: &RowClock, pose: Option<&PoseResult>, scan: ScanOutcome) {
        if self.recorder.is_none() {
            return;
        }
        self.mark(Row::Recording);
        let corners: Vec<CornerRec> = self
            .tracker
            .ids
            .iter()
            .zip(self.tracker.corners.iter())
            .filter_map(|(id, q)| Some(CornerRec { id: u32::try_from(id).ok()?, u: q.x.into(), v: q.y.into() }))
            .collect();
        let frame = FrameRec {
            ts_ns: clock.start_ns,
            readout_ns: clock.readout_ns,
            exposure_ns: clock.exposure_ns,
            width: f.width() as u32,
            height: f.height() as u32,
            pose: pose.map(|p| PoseObs { r: p.pose.r, t: p.pose.t, reproj_rms: p.reproj_rms, margin: p.margin }),
            scan: Some(scan),
            corners: corners.into(),
            // a cleared stripe when none was found
            laser_px: self.laser_px.as_slice().into(),
        };
        let cfg = &self.cfg;
        if let Some(r) = &mut self.recorder {
            r.frame(|| recording_header(cfg), &frame);
        }
    }

    /// One analysis frame. `clock` says when its rows were exposed; its
    /// start (the sensor timestamp) is the clock the stills of a photo
    /// session are matched on.
    pub fn process(&mut self, f: &YuvFrame, clock: RowClock) -> opencv::Result<&[f32]> {
        let t0 = Instant::now();
        let ts_ns = clock.start_ns;
        let (w, hgt) = (f.width() as u32, f.height() as u32);
        if self.last_wh != (w, hgt) {
            // sharpness is not comparable across resolutions, nor are the
            // shape views' pixels
            self.focus_max = 1e-6;
            self.last_wh = (w, hgt);
            self.surface.restart_views();
            self.gyro_views.clear();
            self.size_changed(w, hgt);
        }
        self.frame_no += 1;
        self.poll_calibration();
        if self.calib.solving() && self.allows(Row::CalibSolver) {
            self.mark(Row::CalibSolver);
        }

        let k = self.k_base.for_frame(w, hgt);
        // the luma plane IS the grey image ArUco wants — wrapped, not copied
        // SAFETY: `YuvFrame::new` checked that the luma plane covers `hgt`
        // rows of `y_stride` bytes (the last one `w` long) and that both sides
        // fit in an i32; OpenCV only reads through this header, and `gray`
        // does not outlive `f`.
        let gray = unsafe {
            Mat::new_rows_cols_with_data_unsafe(hgt as i32, w as i32, CV_8UC1, f.luma().as_ptr().cast_mut().cast(), f.y_stride())
        }?;
        let n_corners = self.tracker.detect(&gray)?;
        self.mark(Row::BoardDetector);
        let image_speed = if n_corners > 0 {
            let px: Vec<[f32; 2]> = self.tracker.corners.iter().map(|p| [p.x, p.y]).collect();
            let ids: Vec<i32> = self.tracker.ids.iter().collect();
            self.image_motion.update(ts_ns, w, &ids, &px)
        } else {
            self.image_motion.lost();
            None
        };
        self.image_speed = image_speed;
        // a turn moves the picture at ω·f (px/s, at the corners' reference width)
        let gyro_speed =
            || self.fusion.turn_rate_deg_s(&clock).map(|w_deg| w_deg.to_radians() * k.fx * ImageMotion::REF_WIDTH / f64::from(w));
        self.view_speed = image_speed.or_else(gyro_speed);
        if self.allows(Row::CornerSharpness) {
            self.measure_corner_sharpness(f.luma(), f.y_stride(), (w as usize, hgt as usize));
            self.mark(Row::CornerSharpness);
            // the hand's tremor turns the phone while the rows are read
            // out: each corner is moved to the middle row by the turn the
            // gyro measured, or the shear goes into K
            if let Some(c) = self.fusion.turn_correction(&clock) {
                let px: Vec<[f64; 2]> = self.sharp_corners.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect();
                self.sharp_corners = c.turned_pixels(&k, &px).iter().map(|q| Point2f::new(q[0] as f32, q[1] as f32)).collect();
            }
        } else {
            self.sharp_corners.clear();
            self.sharp_ids.clear();
            self.corner_sigma.clear();
        }
        // the calibration measures raw corners: its K must not depend on a
        // gyro fitted through the K it replaces
        // without a usable gyro nothing measures the motion within a frame
        let (correction, expected) = if self.allows(Row::MotionCorrection) && !self.gyro_unusable() {
            self.mark(Row::MotionCorrection);
            (self.fusion.correction(&clock), self.fusion.expected_rotation(&clock))
        } else {
            (None, None)
        };
        let surface = self.surface.surface();
        let mut pose_res = self.tracker.solve_pose(&k, surface, expected.as_ref(), correction.as_ref(), false)?;
        // an object hides the corners around it: the whole markers' corners
        // join them where the ChArUco corners alone are too few for the scan
        // (T-5-pose-points). Only then: on a rendered board a marker corner
        // sits ~0.4 px off where the ChArUco corners put it, so it would
        // only add noise to a pose that has enough without
        let short = |p: &Option<PoseResult>| p.as_ref().is_none_or(|p| !self.cfg.scan_gate.enough_points(&pose_quality(p, (w, hgt), None)));
        if self.column().pose_from_markers()
            && short(&pose_res)
            && let Some(p) = self.tracker.solve_pose(&k, surface, expected.as_ref(), correction.as_ref(), true)?
        {
            pose_res = Some(p);
        }
        let t_board = t0.elapsed();

        let sharpness = corner_bbox(&self.tracker.corners)
            .and_then(|bb| laplacian_variance(f.luma(), f.y_stride(), (f.width(), f.height()), bb, 40_000));
        let focus_pct = sharpness.map(|s| {
            self.focus_max = self.focus_max.max(s);
            100.0 * s / self.focus_max
        });

        // ── this frame's pose into the track (its stripe numbers follow
        // below), so the camera speed includes it ──
        self.track.push(
            ts_ns,
            pose_res.as_ref().map(|p| TrackedPose {
                ts_ns,
                pose: p.pose,
                reproj_rms: p.reproj_rms,
                corners: n_corners,
                margin: p.margin.unwrap_or(f64::NAN),
                stripe_px: 0,
                kept: 0,
                sharpness: sharpness.unwrap_or(f64::NAN),
            }),
        );
        // the gyro's turn rate is instant and jitter-free; the board's is a window behind
        let turn = self.fusion.turn_rate_deg_s(&clock);
        let speed = self.track.speed(Trigger::SPEED_WINDOW_NS).map(|(v, w)| (v, turn.unwrap_or(w)));

        // ── quality gate: may this frame's laser points be kept? ──
        let quality = pose_res.as_ref().map(|p| pose_quality(p, (w, hgt), speed));
        let gate = if self.gyro_unusable() { self.cfg.scan_gate.without_gyro() } else { self.cfg.scan_gate };
        let gate = &gate;
        // the plane calibration tilts the board between still views: pose checks only
        let plane_pose_ok = quality.as_ref().is_some_and(|q| gate.check_pose(q).is_ok());
        let scan_verdict: Option<Result<(), Reject>> = quality.as_ref().map(|q| gate.check(q));
        // the gyro calibrates against the poses of partial views at scanning
        // distance, a dozen corners each: the view gate's corner count, not the scan's
        let motion_ok = quality.as_ref().is_some_and(|q| self.cfg.view_gate.check_gyro_pose(q, gate.max_reproj_px).is_ok());
        if self.allows(Row::GyroFit) {
            let trusted = pose_res.as_ref().filter(|_| motion_ok);
            self.fusion.observe(&clock, trusted.map(|p| &p.pose));
            if let Some(p) = trusted {
                if self.gyro_views.len() == GYRO_REFIT_VIEWS {
                    self.gyro_views.pop_front();
                }
                self.gyro_views.push_back((clock.mid_ns(), p.surface_view()));
            }
            self.mark(Row::GyroFit);
        }

        // ── the board's shape: steady frames through a calibrated camera ──
        let t_s = ts_ns as f64 * 1e-9;
        // not the scan verdict: its RMS is computed with the shape in use, so
        // a board laid down with another shape would starve its own re-measurement
        // the shape is measured from ChArUco corners only (`surface_view`)
        let view_ok = quality
            .as_ref()
            .zip(pose_res.as_ref())
            .is_some_and(|(q, p)| self.cfg.view_gate.check(&FrameQuality { corners: p.charuco, ..*q }, image_speed).is_ok());
        if self.k_ok() && self.allows(Row::ShapeViews) {
            self.mark(Row::ShapeViews);
            if let Some(p) = pose_res.as_ref().filter(|_| view_ok) {
                self.surface.offer(t_s, || p.surface_view());
            }
        }
        if let Some(settled) = self.surface.step(&self.dir, t_s, &k) {
            self.surface_settled(settled);
        }

        // ── camera calibration: one target pose at a time, taken when held ──
        // (still, by the calibration's own stricter limit: blur and the
        // rolling shutter's shear would go into K)
        self.calib_step = None;
        if self.calib.collecting() && self.allows(Row::CalibCollector) {
            self.mark(Row::CalibCollector);
            let frame = CalibFrame {
                ts_ns,
                wh: (w, hgt),
                pose: pose_res.as_ref().map(|p| (&p.pose, &k)),
                sharp_corners: &self.sharp_corners,
                sharp_ids: &self.sharp_ids,
                measured_corners: self.corner_sigma.iter().filter(|s| s.is_some()).count(),
                image_speed,
                lens_moving: self.lens_moving,
            };
            let step = self.calib.step(&frame);
            self.calib_step = Some(step);
            if step == Step::Guided(Phase::Capture) {
                self.events |= ev::CALIB_CAPTURED;
                self.set_calib_msg(self.calib_progress());
            }
            let pose = pose_res.as_ref().map(|p| p.pose);
            self.record_calib_frame(ts_ns, (w, hgt), (f.luma(), f.y_stride()), pose.as_ref(), step_verdict(step));
            let open_before = self.calib.guide().open();
            let gyro_open = self.fusion.gyro_state() == GyroState::Calibrating;
            if self.calib.maybe_solve(self.k_base, self.surface.degree(), gyro_open) {
                self.set_calib_msg(format!("solving over {} views… this takes a few seconds", self.calib.count()));
            } else if let Some(r) = self.calib.rejection().filter(|_| self.calib.collecting() && self.calib.guide().open() > open_before) {
                // too few views to solve: skipped targets came back, or targets were added
                self.set_calib_msg(format!("not solved: {r} — {} more targets", self.calib.guide().open()));
            }
        }

        // ── laser stripe, confined to the projected working volume ──
        let t_laser0 = Instant::now();
        let vol = self.volume();
        let params = self.laser_params();
        let pose = pose_res.as_ref().map(|p| p.pose);
        let mut found = false;
        let mut roi_frac = f64::NAN;
        let mut board_stripe: Option<BoardStripe> = None;
        if self.laser_detecting() {
            self.mark(Row::LaserDetector);
            if self.full_roi.spans.len() != f.height() || self.full_roi.spans.first().map(|s| s.1) != Some(w) {
                self.full_roi = Roi::full(f.width(), f.height());
            }
            let volume_roi;
            let roi = match pose {
                Some(p) => {
                    volume_roi = vol.roi(&p, &k, f.width(), f.height());
                    volume_roi.as_ref()
                }
                None if self.cfg.laser.without_board => Some(&self.full_roi),
                None => None,
            };
            if let Some(roi) = roi {
                roi_frac = roi.area() as f64 / (f.width() * f.height()) as f64;
                found = self.laser.detect(f, roi, &params, &mut self.laser_px);
            }
            if let (true, Some(p)) = (found, pose) {
                board_stripe = stripe::on_board(&self.laser_px, &k, &p, correction.as_ref(), self.surface.surface(), &vol);
            }
        }
        if !found {
            self.laser_px.clear();
        }

        // ── laser-plane calibration: on-board stripes across tilts ──
        // a line counts only while the phone is held still: blur and the
        // rolling shutter's shear go into a moving frame's pose, and lines
        // from a sweep share one error the jackknife cannot see
        let collect_lines = self.plane_active && self.allows(Row::PlaneCollector);
        if collect_lines {
            self.mark(Row::PlaneCollector);
        }
        if collect_lines
            && plane_pose_ok
            && self.cfg.view_gate.check_still(image_speed).is_ok()
            && let Some(s) = &board_stripe
        {
            let before = self.plane_cal.n_lines();
            let n_lines = self.plane_cal.add(&s.cam_pts, t_s);
            // only a new line changes the status: a fit's verdict stays
            // readable until the next line is in
            if n_lines != before {
                self.events |= ev::MESSAGES;
                self.msgs.plane = format!("{n_lines} lines — change the phone's height and tilt between holds");
                if self.plane_cal.ready() && n_lines != self.plane_solved_at {
                    self.plane_solved_at = n_lines;
                    match self.plane_cal.solve(false) {
                        Some(fit) => self.accept_plane(fit, false),
                        None => self.msgs.plane = self.plane_not_yet(n_lines),
                    }
                }
            }
        }

        // ── classify by 3-D volume membership; accumulate the scan ──
        self.pts_in.clear();
        self.pts_out.clear();
        let plane = self.usable_plane();
        let classified = !self.plane_active && plane.is_some() && pose.is_some() && found && self.allows(Row::LaserClassify);
        if classified {
            self.mark(Row::LaserClassify);
        }
        if let (true, Some((n, d)), Some(p)) = (classified, plane, pose) {
            let mut inside = vec![false; self.laser_px.len()];
            let (mut pushed, mut full) = (false, false);
            // a frame that fails the gate is classified and shown, never kept
            let keep = self.scan_on && scan_verdict == Some(Ok(())) && self.allows(Row::CloudAccumulate);
            let (cloud, px, scan_on, surface) = (&mut self.cloud, &self.laser_px, keep, self.surface.surface());
            let beside = colour_offset(px, f.width());
            stripe::to_laser_plane(px, &k, n, d, |i, x| {
                // the point in the camera frame of the instant the pose describes
                let x = correction.as_ref().map_or(x, |c| c.stripe_point(x, px[i][1] as f64));
                let b = p.to_board(x);
                if vol.contains(&p, b, surface) {
                    inside[i] = true;
                    if scan_on {
                        let (u, v) = (px[i][0].round() as usize, px[i][1].round() as usize);
                        if cloud.push(b, surface_colour(f, (u, v), beside)) {
                            pushed = true;
                        } else {
                            full = true;
                        }
                    }
                }
            });
            self.cloud_unsaved |= pushed;
            if pushed {
                self.mark(Row::CloudAccumulate);
            }
            if full {
                // stop rather than drop points unnoticed; the UI sees SCAN_ON fall
                self.scan_on = false;
                self.scan_stop = scan_stop::CLOUD_FULL;
                self.events |= ev::MESSAGES;
                self.msgs.scan = format!("scan stopped: the point cloud is full ({} points) — export or clear it", self.cloud.len());
            }
            if self.scan_on
                && inside.iter().any(|&i| i)
                && let Some(v) = scan_verdict
            {
                self.gate_stats.record(v);
            }
            for (q, ins) in self.laser_px.iter().zip(&inside) {
                if *ins { self.pts_in.push(*q) } else { self.pts_out.push(*q) }
            }
            // ── is the saved plane still where the laser is? ──
            if self.scan_on
                && scan_verdict == Some(Ok(()))
                && self.allows(Row::PlaneCheck)
                && let Some(s) = &board_stripe
            {
                // only the stripe the board shows its corners around: an
                // object, however flat, hides the corners under it
                let corners: Vec<[f32; 2]> = self.tracker.corners.iter().map(|c| [c.x, c.y]).collect();
                let on_board = stripe::near_corners(&s.footprint_px, &corners);
                let pts: Vec<V3> = s.footprint_cam_pts.iter().zip(&on_board).filter(|&(_, &b)| b).map(|(&p, _)| p).collect();
                self.plane_check.observe(&pts, (n, d));
                self.ran |= Row::PlaneCheck.bit();
                self.stop_if_laser_moved();
            }
        }
        if self.allows(Row::Checkpoint) {
            self.checkpoint_if_due();
        }
        if self.cloud.is_empty() {
            self.preview.clear();
        } else if self.preview.is_empty() || self.frame_no.is_multiple_of(10) {
            self.cloud.sample(PREVIEW_POINTS, &mut self.preview);
        }
        let t_laser = t_laser0.elapsed();
        let scan = match (self.scan_on, scan_verdict) {
            (false, _) => ScanOutcome::Paused,
            (true, None) => ScanOutcome::NoPose,
            (true, Some(Err(r))) => ScanOutcome::Rejected(r),
            (true, Some(Ok(()))) => ScanOutcome::Kept,
        };
        if self.allows(Row::Recording) {
            self.record_frame(f, &clock, pose_res.as_ref(), scan);
        }

        // ── photo keyframes: this frame's pose for the stills, then the trigger ──
        self.track.set_latest_stripe(if found { self.laser_px.len() } else { 0 }, self.pts_in.len());
        if found {
            self.stripe_seen.push_back(ts_ns);
        }
        while self.stripe_seen.front().is_some_and(|&t| t < ts_ns - 4 * LASER_NEAR_NS || t > ts_ns) {
            // too old, or from before a camera clock restart
            self.stripe_seen.pop_front();
        }
        if self.allows(Row::PhotoSession) {
            self.photos_step();
            if self.photos.is_some() {
                self.mark(Row::PhotoSession);
            }
        }

        // ── result: header + overlay layers ──
        self.out.begin();
        self.fill_header(&k, n_corners, pose_res.as_ref(), focus_pct, board_stripe.as_ref(), found, roi_frac);
        self.emit_layers(&k, pose, &vol, classified, board_stripe.as_ref());
        let gyro_unusable = self.gyro_unusable();
        let o = &mut self.out;
        o.set(h::STEP, f64::from(self.step.code()));
        o.set(h::RAN, f64::from(self.ran));
        // what runs between frames (a command's checkpoint) shows in the next
        self.ran = 0;
        o.set(h::T_TOTAL_MS, t0.elapsed().as_secs_f64() * 1e3);
        o.set(h::T_BOARD_MS, t_board.as_secs_f64() * 1e3);
        o.set(h::T_LASER_MS, t_laser.as_secs_f64() * 1e3);
        o.set(h::PHOTO_STATE, self.photo_state);
        o.set(h::PHOTO_COUNT, self.photos.as_ref().map_or(0, |s| s.count()) as f64);
        o.set(h::PHOTO_SERIAL, self.photo_serial);
        if let Some((v, w)) = speed {
            o.set(h::CAM_SPEED, v);
            o.set(h::CAM_TURN, w);
        }
        if let Some(v) = scan_verdict {
            o.set(h::SCAN_GATE, v.err().map_or(0.0, |r| r as i32 as f64));
        }
        let gyro = match self.fusion.gyro_state() {
            GyroState::Calibrating if gyro_unusable => GYRO_UNUSABLE,
            state => state as i32 as f64,
        };
        o.set(h::GYRO_STATE, gyro);
        o.set(h::RS_CORRECTED, correction.is_some() as u8 as f64);
        let (b, (views, views_min)) = (self.cfg.board, self.surface.progress());
        o.set(h::SURFACE_STATE, self.surface.state() as i32 as f64);
        if let Some(m) = self.surface.measured() {
            o.set(h::SURFACE_PV_MM, m.surface.peak_to_valley(b.width_mm(), b.height_mm()));
            o.set(h::SURFACE_SIGMA_MM, m.height_sigma_mm);
        }
        o.set(h::SURFACE_VIEWS, views as f64);
        o.set(h::SURFACE_VIEWS_MIN, views_min as f64);
        o.set(h::GATE_KEPT, self.gate_stats.kept as f64);
        o.set(h::GATE_REJECTED, self.gate_stats.rejected() as f64);
        o.set(h::EVENTS, self.events as f64);
        Ok(&self.out.buf)
    }

    /// The last result reached the app: its one-shot events are delivered.
    pub fn clear_events(&mut self) {
        self.events = 0;
    }

    /// Record the calibration that starts now, when sessions are recorded
    /// and none is being recorded yet (a resumed one goes on in its record).
    fn start_calib_record(&mut self) {
        let Some(root) = self.cfg.sessions_root.as_ref().filter(|_| self.cfg.record_sessions && self.calib_rec.is_none()) else {
            return;
        };
        let k = self.k_base;
        let setup = serde_json::json!({
            "board": self.cfg.board,
            "camera_id": self.cfg.camera.id,
            "focus_diopters": self.cfg.camera.focus_diopters,
            "k_start": { "fx": k.fx, "fy": k.fy, "cx": k.cx, "cy": k.cy, "dist": k.dist, "width": k.width, "height": k.height },
            "targets": self.calib.guide().targets().map(|(t, _)| serde_json::json!({ "aim_mm": t.aim_mm, "tilt_deg": t.tilt.deg, "toward_deg": t.tilt.toward_deg })).collect::<Vec<_>>(),
            "view_gate": self.cfg.view_gate,
            "max_sharp_sigma_px": MAX_SHARP_SIGMA_PX,
        });
        match CalibRecorder::start(Path::new(root), &setup) {
            Ok(r) => self.calib_rec = Some(r),
            Err(e) => log::warn!("calibration record not started: {e}"),
        }
    }

    /// One collecting frame into the calibration's record; a failed write ends it.
    fn record_calib_frame(&mut self, ts_ns: i64, wh: (u32, u32), (gray, stride): (&[u8], usize), pose: Option<&Pose>, verdict: &str) {
        let Some(rec) = self.calib_rec.as_mut() else { return };
        self.ran |= Row::CalibRecording.bit();
        let corners = self.tracker.corners.iter().zip(&self.tracker.ids).zip(&self.corner_sigma);
        let line = |image| FrameLine {
            ts_ns,
            width: wh.0,
            height: wh.1,
            corners: corners.map(|((p, id), s)| (id, p.x, p.y, s.unwrap_or(f32::NAN))).collect(),
            pose: pose.map(PoseLine::from),
            image_speed: self.image_speed,
            verdict,
            image,
        };
        let written = if rec.image_due(ts_ns) { rec.image(ts_ns, gray, stride, wh).map(Some) } else { Ok(None) }
            .and_then(|image| rec.frame(&line(image)));
        if let Err(e) = written {
            log::warn!("calibration record ended: {e}");
            self.calib_rec = None;
        }
    }

    fn record_calib_outcome(&mut self, outcome: serde_json::Value) {
        if let Some(rec) = self.calib_rec.as_mut()
            && let Err(e) = rec.outcome(&outcome)
        {
            log::warn!("calibration record ended: {e}");
            self.calib_rec = None;
        }
    }

    /// Close the calibration's record; " | <what it holds>" for a status line.
    fn end_calib_record(&mut self) -> String {
        self.calib_rec.take().map(|r| format!(" | recorded {}", r.finish())).unwrap_or_default()
    }

    /// Measure every detected corner's edge width in the grey image and
    /// keep the sharp ones for the calibration: a tilted view at close range
    /// is sharp only in a strip, and its blurred corners would bend K.
    fn measure_corner_sharpness(&mut self, gray: &[u8], stride: usize, wh: (usize, usize)) {
        self.corner_sigma.clear();
        self.corner_sigma.extend(self.tracker.corners.iter().map(|p| edge_sigma(gray, stride, wh, [p.x, p.y])));
        self.sharp_corners.clear();
        self.sharp_ids.clear();
        for ((p, id), sigma) in self.tracker.corners.iter().zip(&self.tracker.ids).zip(&self.corner_sigma) {
            if is_sharp(*sigma) {
                self.sharp_corners.push(p);
                self.sharp_ids.push(id);
            }
        }
    }

    /// Where the collection stands, for the calibration's message.
    fn calib_progress(&self) -> String {
        let g = self.calib.guide();
        let total = g.targets().len();
        let skipped = match g.skipped() {
            0 => String::new(),
            n => format!(", {n} skipped"),
        };
        match g.current_index() {
            Some(i) => format!("{} of {total} views{skipped} — next: target {}", g.done(), i + 1),
            None => format!("{} of {total} views{skipped}", g.done()),
        }
    }

    fn set_calib_msg(&mut self, msg: String) {
        if self.msgs.calib != msg {
            self.msgs.calib = msg;
            self.events |= ev::MESSAGES;
        }
    }

    fn poll_calibration(&mut self) {
        match self.calib.poll() {
            Some(Outcome::Solved(c)) if c.k_fixed => self.shape_remeasured(c.surface),
            Some(Outcome::Solved(c)) => {
                let Calibration { k, rms, sigma, dropped, surface, .. } = *c;
                let file = IntrinsicsFile {
                    fx: k.fx,
                    fy: k.fy,
                    cx: k.cx,
                    cy: k.cy,
                    dist: k.dist.to_vec(),
                    calibrated: true,
                    width: k.width as u32,
                    height: k.height as u32,
                    camera_id: Some(self.cfg.camera.id.clone()),
                    focus_diopters: self.cfg.camera.focus_diopters,
                    rms_px: Some(rms),
                    sigma_px: Some(sigma),
                };
                let saved = config::save_intrinsics(&self.dir, &file);
                // this session's calibration, whether or not the file could be written
                self.session_k =
                    Some(SessionCalibration::new(self.next_calibration, k, &self.cfg.camera.id, self.cfg.camera.focus_diopters));
                self.next_calibration += 1;
                self.k_base = k;
                self.camera_model_changed("camera re-calibrated");
                // this session's, whether or not the file below can be written
                self.events |= ev::CALIBRATION_ADOPTED | ev::CALIBRATION_SOLVED;
                self.gyro_fit_missed = self.fusion.gyro_state() == GyroState::Calibrating;
                let shape = surface.as_ref().map_or_else(|| self.surface.surface().clone(), |f| f.surface.clone());
                self.refit_gyro(&k, &shape);
                self.record_calib_outcome(serde_json::json!({
                    "solved": true, "saved": saved.is_ok(), "fx": k.fx, "fy": k.fy, "cx": k.cx, "cy": k.cy,
                    "dist": k.dist, "rms": rms, "sigma": sigma, "dropped": dropped,
                }));
                let record = self.end_calib_record();
                self.msgs.calib = match saved {
                    Ok(()) => {
                        self.k_file = Some(file);
                        // only a saved calibration is announced: the app would take a
                        // calibration that the next settings change reloads away
                        self.events |= ev::INTRINSICS_SAVED;
                        let outliers = if dropped > 0 { format!(", {dropped} poor views dropped") } else { String::new() };
                        format!("saved | fx {:.0} ±{:.1} cx {:.0} ±{:.1} rms {rms:.2}px{outliers}{record}", k.fx, sigma[0], k.cx, sigma[2])
                    }
                    Err(e) => format!("solved (rms {rms:.2}px) and in use, but not kept for later: {e}{record}"),
                };
                self.events |= ev::MESSAGES;
                // the shape the calibration measured is a first (or another)
                // measurement; one too loose to use leaves it to the monitor
                if let Some(fit) = surface {
                    let sigma = fit.height_sigma_mm;
                    match self.surface.adopt(&self.dir, fit.clone()) {
                        Some(settled) => self.surface_settled(settled),
                        None => {
                            // every round of poses is used up: approximate,
                            // and refined by the shape views of steps 4–5
                            self.surface.adopt_approximate(fit);
                            self.msgs.surface = format!("board shape approximate (±{sigma:.2} mm) — refined while you go on");
                        }
                    }
                }
            }
            Some(Outcome::Rejected(reason)) => {
                self.record_calib_outcome(serde_json::json!({ "solved": false, "rejected": reason.to_string() }));
                // more targets were added, or the calibration stopped on it
                self.msgs.calib = if self.calib.exhausted() {
                    format!("not saved: {reason} — start over")
                } else {
                    format!("not saved yet: {reason} — {} more targets", self.calib.guide().open())
                };
                self.events |= ev::MESSAGES;
                // a set left while it solved waits, paused, for the user to
                // come back to the step (T-3-leave-solving)
                if !matches!(self.step, FlowStep::Calibrate | FlowStep::Expert) {
                    self.calib.pause();
                }
            }
            None => {}
        }
    }

    /// A shape-only pass finished (`T-3-remeasure`): its shape replaces the
    /// one in use; the camera and everything measured through it stay.
    fn shape_remeasured(&mut self, surface: Option<SurfaceFit>) {
        self.record_calib_outcome(serde_json::json!({ "solved": true, "shape_only": true }));
        let record = self.end_calib_record();
        self.msgs.calib = match surface {
            Some(fit) => {
                let sigma = fit.height_sigma_mm;
                match self.surface.adopt(&self.dir, fit.clone()) {
                    Some(settled) => {
                        self.surface_settled(settled);
                        format!("board measured (±{sigma:.2} mm){record}")
                    }
                    None => {
                        self.surface.adopt_approximate(fit);
                        format!("board shape approximate (±{sigma:.2} mm){record}")
                    }
                }
            }
            None => format!("board shape not measured{record}"),
        };
        self.events |= ev::MESSAGES;
    }

    /// Fit the gyro again to its recent frames, posed through the new
    /// calibration `k` on `shape`: the fit so far rests on poses through
    /// the start values of the solve (workflow 4.3, gyro after the solve).
    fn refit_gyro(&mut self, k: &Intrinsics, shape: &BoardSurface) {
        let (times, views): (Vec<f64>, Vec<SurfaceView>) = self.gyro_views.drain(..).unzip();
        let refit = board_surface::refine_poses(k, shape, &views).is_some_and(|poses| self.fusion.refit(times.into_iter().zip(poses)));
        log::info!("gyro refit through the new calibration over {} frames: {}", views.len(), if refit { "done" } else { "kept the fit" });
    }

    /// The board shape in use changed: the laser lines collected so far
    /// were met with the old one.
    fn board_shape_changed(&mut self) {
        if self.plane_cal.n_lines() > 0 {
            self.msgs.plane = "laser lines dropped: the board was moved — hold the line on the board again".to_string();
            self.events |= ev::MESSAGES;
        }
        self.plane_cal.reset();
        self.plane_solved_at = 0;
        self.announce_setup();
    }

    /// Report what came of a board-shape fit.
    fn surface_settled(&mut self, Settled { verdict, saved }: Settled) {
        let verdict_changed = verdict.changed_shape();
        let moved = matches!(verdict, Verdict::Replaced { .. });
        let pv = self.surface.measured().map_or(0.0, |m| m.surface.peak_to_valley(self.cfg.board.width_mm(), self.cfg.board.height_mm()));
        let msg = match verdict {
            Verdict::Undetermined => return,
            Verdict::Inconsistent { rms_px } => format!("board shape: views disagree ({rms_px:.2} px) — measuring again"),
            Verdict::First => format!("board shape measured: {pv:.1} mm off flat"),
            Verdict::Confirmed { refined: false, .. } => {
                if self.msgs.surface.starts_with("board shape verified") {
                    return;
                }
                format!("board shape verified ({pv:.1} mm off flat)")
            }
            Verdict::Confirmed { refined: true, .. } => format!("board shape refined: {pv:.1} mm off flat"),
            Verdict::Suspect { difference_mm } => format!("board shape differs by {difference_mm:.1} mm — checking"),
            Verdict::Replaced { difference_mm } => {
                format!("board moved: shape re-measured ({pv:.1} mm off flat, {difference_mm:.1} mm change)")
            }
        };
        log::info!("{msg}");
        if moved {
            // the board was laid down anew: the cloud so far is in the old
            // placement's frame, and the laser lines were met on the old shape
            self.end_scan("board moved");
            // its points went into the session's files; when they did not, end_scan's reason says they were dropped
            if self.scan_stop == scan_stop::SETUP_CHANGED {
                self.scan_stop = scan_stop::BOARD_MOVED;
            }
            self.board_shape_changed();
        } else if verdict_changed {
            // the same placement, measured (better): lines met on it stay
            self.announce_setup();
        }
        self.msgs.surface = match saved {
            Ok(()) => msg,
            Err(e) => format!("{msg} — NOT saved: {e}"),
        };
        self.events |= ev::MESSAGES;
    }

    /// The last plane fit's lines do not lie on one plane: something other
    /// than the empty board was in the stripe.
    fn plane_fit_scattered(&self) -> bool {
        let (cal, cfg) = (&self.plane_cal, &self.cfg.plane_fit);
        let rms = cal.last_rms.unwrap_or(f64::NAN);
        let inliers = cal.last_inlier_frac.unwrap_or(f64::NAN);
        !(rms <= cfg.max_rms_mm && inliers >= cfg.min_inlier_frac)
    }

    /// What the user should change while the laser plane calibration runs
    /// (`h::PLANE_ADVICE`): only a fit that was tried over the lines so far
    /// and not saved has advice.
    fn plane_advice(&self) -> f64 {
        let n_lines = self.plane_cal.n_lines();
        if !self.plane_active || n_lines == 0 || n_lines != self.plane_solved_at {
            plane_advice::NONE
        } else if self.plane_fit_scattered() {
            plane_advice::NOT_FLAT
        } else {
            plane_advice::NEED_TILT
        }
    }

    /// Why the plane fit over `n_lines` lines is not saved yet, and what to do.
    fn plane_not_yet(&self, n_lines: usize) -> String {
        let (cal, cfg) = (&self.plane_cal, &self.cfg.plane_fit);
        let rms = cal.last_rms.unwrap_or(f64::NAN);
        let inliers = cal.last_inlier_frac.unwrap_or(f64::NAN);
        if self.plane_fit_scattered() {
            return format!(
                "{n_lines} lines — fit {rms:.1}mm, {:.0}% inliers (need ≤ {:.1}mm, ≥ {:.0}%): is the board empty? Vary the tilt, or force the fit",
                100.0 * inliers,
                cfg.max_rms_mm,
                100.0 * cfg.min_inlier_frac,
            );
        }
        match cal.last_uncertainty {
            Some(u) => format!(
                "{n_lines} lines — plane tilt ±{:.2}°, offset ±{:.2}mm (need ≤ {:.2}°, ≤ {:.2}mm): hold the phone higher and lower, and tilted more, between holds",
                u.tilt_deg, u.offset_mm, cfg.max_tilt_sigma_deg, cfg.max_offset_sigma_mm,
            ),
            None => format!("{n_lines} lines — hold the phone higher and lower, and tilted more, between holds"),
        }
    }

    /// The on-board stripe has left the saved plane: the laser moved in its
    /// holder (or another module is in), and the points from here on would
    /// be triangulated with a plane it no longer sweeps. The scan pauses
    /// with the points so far; the user re-calibrates the laser plane, or
    /// resumes when the check was wrong.
    fn stop_if_laser_moved(&mut self) {
        if let PlaneVerdict::Off { offset_mm } = self.plane_check.verdict() {
            self.scan_on = false;
            self.scan_stop = scan_stop::LASER_MOVED;
            self.plane_check.reset();
            self.events |= ev::MESSAGES;
            self.msgs.scan = format!(
                "scan paused: the stripe on the board is {offset_mm:.1} mm off the laser plane — did the laser move in its holder? Calibrate the laser plane again"
            );
            log::warn!("{}", self.msgs.scan);
        }
    }

    fn accept_plane(&mut self, fit: PlaneFit, forced: bool) {
        let uncertainty = self.plane_cal.last_uncertainty;
        let Some(calibration) = self.session_k.as_ref().filter(|_| self.k_ok()).map(SessionCalibration::serial) else {
            // PLANE_START needs a calibration, and losing it resets the lines: not reached
            self.msgs.plane = "plane not used: the camera calibration changed — calibrate the laser again".to_string();
            self.plane_cal.reset();
            self.plane_active = false;
            return;
        };
        if !self.cloud.is_empty() {
            // the points so far are triangulated with the old plane: they end that scan
            self.end_scan("laser plane re-fitted");
        } else if self.scan_stop == scan_stop::LASER_MOVED {
            // the plane the stripe left is replaced: nothing stands in the way of scanning on
            self.scan_stop = scan_stop::NONE;
        }
        let plane = SavedPlane { n: fit.n, d: fit.d, k: Some(self.k_base) };
        let saved = config::save_plane(&self.dir, &self.cfg.camera.id, &plane, fit.rms_mm, self.plane_cal.count());
        self.plane = Some(SessionPlane { plane, calibration });
        self.plane_check.reset();
        self.announce_setup();
        self.plane_active = false;
        self.plane_cal.reset();
        self.plane_solved_at = 0;
        let tag = if forced { " (forced)" } else { "" };
        self.msgs.plane = match saved {
            Ok(()) => match uncertainty {
                Some(u) => format!("SAVED plane{tag} | rms {:.2} mm, tilt ±{:.2}°, offset ±{:.2} mm", fit.rms_mm, u.tilt_deg, u.offset_mm),
                None => format!("SAVED plane{tag} | rms {:.2} mm", fit.rms_mm),
            },
            Err(e) => format!("plane fitted{tag} but NOT saved: {e}"),
        };
        self.events |= ev::MESSAGES | ev::PLANE_SAVED;
    }

    #[allow(clippy::too_many_arguments)]
    fn fill_header(
        &mut self,
        k: &Intrinsics,
        n_corners: usize,
        pose: Option<&PoseResult>,
        focus_pct: Option<f64>,
        stripe: Option<&BoardStripe>,
        found: bool,
        roi_frac: f64,
    ) {
        let (plane_ok, k_ok, n_markers) = (self.usable_plane().is_some(), self.k_ok(), self.tracker.n_markers());
        let plane_advice = self.plane_advice();
        let laser_detecting = self.laser_detecting();
        let o = &mut self.out;
        o.set(h::FRAME_W, self.last_wh.0 as f64);
        o.set(h::FRAME_H, self.last_wh.1 as f64);
        o.set(h::N_CORNERS, n_corners as f64);
        o.set(h::DETECTED, pose.is_some() as u8 as f64);
        if let Some(p) = pose {
            let c = p.pose.camera_position();
            let e = euler_xyz_deg(&scan_algo::geom::transpose(&p.pose.r));
            o.set(h::CAM_X, c[0]);
            o.set(h::CAM_Y, c[1]);
            o.set(h::CAM_Z, c[2]);
            o.set(h::ROLL, e[0]);
            o.set(h::PITCH, e[1]);
            o.set(h::YAW, e[2]);
            o.set(h::DISTANCE, distance(&p.pose));
            o.set(h::REPROJ_RMS, p.reproj_rms);
            o.set(h::POSE_MARGIN, p.margin.unwrap_or(f64::NAN));
        }
        o.set(h::FOCUS_PCT, focus_pct.unwrap_or(f64::NAN));
        o.set(
            h::LASER_STATE,
            // where the detector does not run, the status claims no search (P5)
            if !laser_detecting {
                laser_state::OFF
            } else if found {
                laser_state::FOUND
            } else {
                laser_state::NONE
            },
        );
        o.set(h::LASER_POINTS, self.laser_px.len() as f64);
        o.set(h::LASER_PEAK, self.laser.stats.peak as f64);
        o.set(h::LASER_ROI_FRAC, roi_frac);
        if let Some(s) = stripe {
            o.set(h::LASER_MEAN_X, s.mean[0]);
            o.set(h::LASER_MEAN_Y, s.mean[1]);
            o.set(h::LASER_ANGLE, s.angle_deg);
            o.set(h::LASER_LENGTH, s.length_mm);
            o.set(h::LASER_PLANE_RMS, s.plane_rms_mm);
        }
        o.set(h::CALIB_STATE, self.calib.state() as i32 as f64);
        o.set(h::CALIB_ACTIVE, self.calib.collecting() as u8 as f64);
        o.set(h::CALIB_COUNT, self.calib.count() as f64);
        o.set(h::CALIB_RMS, self.calib.last_rms().unwrap_or(f64::NAN));
        let rejection = self.calib.rejection().map_or(0.0, |r| f64::from(r.code()));
        o.set(h::CALIB_REJECTION, if self.calib.exhausted() { rejection } else { 0.0 });
        o.set(h::CALIB_RETRY_REASON, rejection);
        o.set(h::CALIB_EXHAUSTED, self.calib.exhausted() as u8 as f64);
        o.set(h::CALIB_SHARP_CORNERS, self.sharp_corners.len() as f64);
        guidance_header(o, &self.calib, self.calib_step);
        o.set(h::VIEW_SPEED, self.view_speed.unwrap_or(f64::NAN));
        o.set(h::VIEW_SPEED_MAX, self.cfg.view_gate.max_image_speed_px_s);
        o.set(h::PLANE_ACTIVE, self.plane_active as u8 as f64);
        o.set(h::PLANE_ADVICE, plane_advice);
        o.set(h::PLANE_LINES, self.plane_cal.n_lines() as f64);
        o.set(h::PLANE_TARGET, self.plane_cal.min_lines as f64);
        o.set(h::PLANE_SPREAD, self.plane_cal.spread_mm());
        o.set(h::PLANE_RMS, self.plane_cal.last_rms.unwrap_or(f64::NAN));
        o.set(h::PLANE_OK, plane_ok as u8 as f64);
        o.set(h::PLANE_STALE, (self.plane.is_some() && !plane_ok) as u8 as f64);
        o.set(h::SCAN_ON, self.scan_on as u8 as f64);
        o.set(h::SCAN_STOP_REASON, self.scan_stop);
        o.set(h::CLOUD_POINTS, self.cloud.len() as f64);
        o.set(h::CLOUD_MB, self.cloud.nbytes() as f64 / 1e6);
        o.set(h::IN_VOLUME, self.pts_in.len() as f64);
        o.set(h::K_CALIBRATED, self.k_file.is_some() as u8 as f64);
        o.set(h::K_OK, k_ok as u8 as f64);
        o.set(h::N_MARKERS, n_markers as f64);
        o.set(h::FOREIGN_MARKERS, self.tracker.n_foreign_markers() as f64);
        o.set(
            h::PLANE_CHECK_MM,
            match self.plane_check.verdict() {
                PlaneVerdict::Holds { offset_mm } | PlaneVerdict::Off { offset_mm } => offset_mm,
                PlaneVerdict::Unknown => f64::NAN,
            },
        );
        o.set(h::FX, k.fx);
        o.set(h::FY, k.fy);
        o.set(h::CX, k.cx);
        o.set(h::CY, k.cy);
    }

    fn emit_layers(&mut self, k: &Intrinsics, pose: Option<Pose>, vol: &Volume, classified: bool, stripe: Option<&BoardStripe>) {
        // the guided steps draw what the matrix says; the draw settings are
        // expert mode's
        let draw = self.cfg.draw;
        let expert = self.step == FlowStep::Expert;
        let col = self.column();
        let show = |row: Row, setting: bool| col.allows(row) && (setting || !expert);
        let b = self.cfg.board;
        let mut drawn = 0;
        if show(Row::OverlayCorners, draw.corners) {
            self.pts.clear();
            self.pts.extend(self.tracker.corners.iter().map(|p| [p.x, p.y]));
            self.out.points(layer::CORNERS, &self.pts);
            drawn |= Row::OverlayCorners.bit();
        }
        guidance_layers(&mut self.out, &self.calib, &self.cfg.board);
        if let Some(p) = pose {
            let (nx, ny, sq) = (b.squares_x as usize, b.squares_y as usize, b.square_mm as f64);
            if show(Row::OverlayGrid, draw.grid) {
                self.segs.clear();
                overlay::board_grid(k, &p, nx, ny, sq, &mut self.segs);
                self.out.segments(layer::GRID, &self.segs);
                drawn |= Row::OverlayGrid.bit();
            }
            if show(Row::OverlayOutline, true) {
                self.segs.clear();
                overlay::board_outline(k, &p, nx, ny, sq, &mut self.segs);
                self.out.segments(layer::OUTLINE, &self.segs);
                drawn |= Row::OverlayOutline.bit();
            }
            if show(Row::OverlayAxes, draw.axes) {
                let len = 0.5 * b.width_mm().min(b.height_mm());
                for (kind, seg) in [layer::AXIS_X, layer::AXIS_Y, layer::AXIS_Z].into_iter().zip(overlay::axes(k, &p, len)) {
                    if let Some(s) = seg {
                        self.out.segments(kind, &[s]);
                    }
                }
                drawn |= Row::OverlayAxes.bit();
            }
            if show(Row::OverlayVolume, draw.volume) {
                self.segs.clear();
                overlay::volume_edges(k, &p, vol, 4, &mut self.segs);
                self.out.segments(layer::VOLUME, &self.segs);
                drawn |= Row::OverlayVolume.bit();
            }
            if show(Row::OverlayCloud, draw.cloud) && !self.preview.is_empty() {
                self.pts.clear();
                overlay::project_points(k, &p, &self.preview, &mut self.pts);
                self.out.points(layer::CLOUD, &self.pts);
                drawn |= Row::OverlayCloud.bit();
            }
        }
        if show(Row::OverlayLaser, true) {
            let surface = self.surface.surface();
            if classified {
                self.out.points(layer::LASER_OUT, &self.pts_out);
                self.out.points(layer::LASER_IN, &self.pts_in);
            } else {
                self.out.points(layer::LASER_RAW, &self.laser_px);
                if let (Some(s), Some(p)) = (stripe, pose)
                    && let Some(seg) = overlay::segment(k, &p, surface.point(s.fit_a[0], s.fit_a[1]), surface.point(s.fit_b[0], s.fit_b[1]))
                {
                    self.out.segments(layer::LASER_FIT, &[seg]);
                }
            }
            drawn |= Row::OverlayLaser.bit();
        }
        self.ran |= drawn;
    }

    /// The board's shape in use, for tests.
    #[cfg(test)]
    pub(crate) fn board_shape(&self) -> &BoardSurface {
        self.surface.surface()
    }

    /// The scan's cloud, for tests that need points without rendering an
    /// object; what they push counts as not yet written.
    #[cfg(test)]
    pub(crate) fn cloud_mut(&mut self) -> &mut PointCloud {
        self.cloud_unsaved = true;
        &mut self.cloud
    }

    pub fn command(&mut self, code: i32, arg: &str) -> String {
        self.events |= ev::MESSAGES;
        let solving = self.calib.solving();
        let msg = match code {
            cmd::CALIB_START | cmd::CALIB_STOP | cmd::CALIB_RESET if solving => "solving… please wait".to_string(),
            cmd::CALIB_START => {
                let how = self.calib.start();
                self.start_calib_record();
                self.plane_active = false;
                self.scan_on = false;
                match how {
                    Some(Start::Resumed) => self.calib_progress(),
                    _ => "calibrating — hold the phone as each target shows".to_string(),
                }
            }
            cmd::CALIB_REMEASURE => {
                let Some(k) = self.session_k.as_ref().filter(|_| self.k_ok()).map(SessionCalibration::k) else {
                    return "calibrate the camera first".to_string();
                };
                if self.calib.start_remeasure(k).is_none() {
                    return "solving… please wait".to_string();
                }
                self.start_calib_record();
                self.plane_active = false;
                self.scan_on = false;
                "measuring the board — hold the phone as each target shows".to_string()
            }
            cmd::CALIB_STOP => {
                self.calib.pause();
                format!("calibration paused ({} views kept)", self.calib.count())
            }
            cmd::CALIB_CAPTURE | cmd::CALIB_SKIP if solving => "solving… please wait".to_string(),
            cmd::CALIB_CAPTURE => {
                if self.calib.capture_now(&self.sharp_corners, &self.sharp_ids, self.last_wh) {
                    format!("captured — {} views", self.calib.count())
                } else if !self.calib.collecting() {
                    "start the calibration first".to_string()
                } else {
                    format!("view not taken: fewer than {} sharp corners", self.calib.min_corners())
                }
            }
            cmd::LENS => {
                self.lens_moving = arg == "moving";
                format!("lens {arg}")
            }
            cmd::STEP => match FlowStep::parse(arg) {
                Some(step) if step == self.step => format!("step {arg}"),
                Some(step) => {
                    self.step = step;
                    // leaving a step stops what it collects, and nothing
                    // resumes by itself on return (T-nav-leave-stops): the
                    // views, lines and the session with its points are kept,
                    // a solve running finishes (T-3-leave-solving)
                    self.calib.pause();
                    self.plane_active = false;
                    let saved = if self.scan_on {
                        self.scan_on = false;
                        self.checkpoint()
                    } else {
                        String::new()
                    };
                    format!("step {arg}{saved}")
                }
                None => format!("unknown step {arg:?}"),
            },
            cmd::CALIB_SKIP => {
                self.calib.skip();
                self.calib_progress()
            }
            cmd::CALIB_RESET => {
                self.calib.reset();
                self.end_calib_record();
                "calibration reset".to_string()
            }
            cmd::PLANE_START if !self.k_ok() => {
                // lines met through an uncalibrated lens would be saved with it
                "calibrate the camera at this focus first".to_string()
            }
            cmd::PLANE_START => {
                // lines collected before a pause are kept: a fitted plane
                // or anything that invalidates them clears them already
                self.plane_active = true;
                self.calib.pause();
                self.scan_on = false;
                match self.plane_cal.n_lines() {
                    // sliding the phone over the board repeats the same line: only height and tilt add one
                    0 => "laser lines: hold the stripe on the empty board, changing the phone's height and tilt between holds".to_string(),
                    n => format!("laser lines: {n} kept — go on at other heights and tilts"),
                }
            }
            cmd::PLANE_STOP => {
                self.plane_active = false;
                format!("plane calibration paused ({} lines kept)", self.plane_cal.n_lines())
            }
            cmd::PLANE_FORCE => {
                if !self.plane_active {
                    "start the laser-plane calibration first".to_string()
                } else if let Some(fit) = self.plane_cal.solve(true) {
                    self.accept_plane(fit, true);
                    return self.msgs.plane.clone();
                } else {
                    "can't fit yet — collect a few more varied tilts".to_string()
                }
            }
            cmd::SCAN_START => {
                if self.cloud_stale {
                    "this scan's points were measured before the setup changed — finish it first".to_string()
                } else if !self.k_ok() {
                    "calibrate the camera at this focus first".to_string()
                } else if self.plane.is_none() {
                    "calibrate the laser plane first".to_string()
                } else if self.usable_plane().is_none() {
                    "the laser plane was fitted with another camera calibration — calibrate it again".to_string()
                } else if self.cloud.is_full() {
                    // the next frame would stop it again
                    self.scan_stop = scan_stop::CLOUD_FULL;
                    format!("the point cloud is full ({} points) — finish this scan", self.cloud.len())
                } else {
                    self.scan_on = true;
                    self.scan_stop = scan_stop::NONE;
                    self.checkpoint_due = Instant::now() + CHECKPOINT_INTERVAL;
                    self.plane_check.reset();
                    self.plane_active = false;
                    self.calib.pause();
                    "scanning…".to_string()
                }
            }
            cmd::SCAN_STOP => {
                self.scan_on = false;
                let saved = self.checkpoint();
                format!("paused — {} pts{saved}", self.cloud.len())
            }
            cmd::CHECKPOINT => {
                self.scan_on = false;
                // the camera is closing: a still asked for now never comes back
                self.trigger.camera_closed();
                let saved = self.checkpoint();
                format!("paused — {} pts{saved}", self.cloud.len())
            }
            cmd::CLOUD_CLEAR => {
                self.scan_stop = scan_stop::NONE;
                self.cloud.clear();
                self.preview.clear();
                self.cloud_unsaved = false;
                self.cloud_stale = false;
                self.save_error = None;
                self.laser_written = 0;
                self.gate_stats = GateStats::default();
                self.scan_on = false;
                // a checkpoint already on disk would bring the points back on finish
                match self.remove_session_clouds() {
                    Ok(()) => "cloud cleared".to_string(),
                    Err(e) => format!("cloud cleared, but the session's saved copy stays: {e}"),
                }
            }
            cmd::PHOTOS_OFF => {
                if self.photos.is_none() {
                    "photos are off".to_string()
                } else {
                    self.stop_photos_keep_session(arg)
                }
            }
            cmd::EXPORT_PLY => self.export_ply(arg),
            cmd::PHOTOS_START => self.open_photos(arg),
            cmd::PHOTOS_STOP => self.finish_session(),
            cmd::PHOTO_SNAP => {
                if self.photos.is_none() {
                    "start photos first".to_string()
                } else {
                    self.trigger.force();
                    "photo: next steady frame".to_string()
                }
            }
            cmd::PHOTO_ADD => self.add_still(arg),
            cmd::PHOTO_FAILED => {
                if self.photos.is_some() {
                    self.photo_failed(&format!("photo failed: {arg}"));
                }
                self.msgs.photos.clone()
            }
            cmd::FORGET_INTRINSICS => {
                // a solve in flight would write the file straight back
                self.calib.reset();
                self.end_calib_record();
                let _ = fs::remove_file(self.dir.join(config::INTRINSICS_FILE));
                self.k_file = None;
                self.drop_session_calibration();
                self.reload_calibrations(true);
                self.camera_model_changed("intrinsics reset");
                "intrinsics reset to the camera estimate".to_string()
            }
            cmd::FORGET_PLANE => {
                let _ = fs::remove_file(self.dir.join(config::PLANE_FILE));
                self.plane = None;
                // the lines collected toward a new one go too: a fresh start
                self.plane_cal.reset();
                self.plane_solved_at = 0;
                self.announce_setup();
                self.scan_on = false;
                "laser plane cleared".to_string()
            }
            cmd::ADOPT_SAVED => self.adopt_saved(),
            cmd::FORGET_SURFACE => {
                let removed = self.surface.forget(&self.dir);
                self.board_shape_changed();
                match removed {
                    Ok(()) => "board shape cleared — measuring it again".to_string(),
                    Err(e) => format!("board shape cleared, but its file stays: {e}"),
                }
            }
            _ => format!("unknown command {code}"),
        };
        match code {
            cmd::CALIB_START..=cmd::CALIB_RESET | cmd::CALIB_SKIP | cmd::FORGET_INTRINSICS | cmd::ADOPT_SAVED => {
                self.msgs.calib = msg.clone()
            }
            cmd::PLANE_START..=cmd::PLANE_FORCE | cmd::FORGET_PLANE => self.msgs.plane = msg.clone(),
            cmd::PHOTOS_START..=cmd::PHOTO_FAILED | cmd::PHOTOS_OFF => self.msgs.photos = msg.clone(),
            cmd::FORGET_SURFACE => self.msgs.surface = msg.clone(),
            _ => self.msgs.scan = msg.clone(),
        }
        msg
    }

    fn export_ply(&self, path: &str) -> String {
        if self.cloud.is_empty() {
            return "nothing to export yet".to_string();
        }
        match self.write_scan_ply(Path::new(path)) {
            Ok(st) => format!("exported {} pts ({} raw) -> {path}", st.merged - st.isolated, st.raw_points),
            Err(e) => format!("export failed: {e}"),
        }
    }

    /// The cloud, cleaned ([`cloud_filter`]), as a Z-up PLY over the board,
    /// through a temporary file so a reader never finds half of one.
    fn write_scan_ply(&self, path: &Path) -> std::io::Result<CleanStats> {
        // Z up over the board: OpenCV's board +Z points away from the camera, so
        // in the board frame objects sit at -Z and viewers show them upside down
        let frame = FaceOutFrame::cornered(self.cfg.board.height_mm());
        let (clean, stats) = cloud_filter::clean(&self.cloud, &self.cfg.export_clean);
        log::info!("scan.ply: {} raw points, {} voxels, {} isolated dropped", stats.raw_points, stats.merged, stats.isolated);
        write_atomic(path, |w| clean.write_ply_in(w, &frame))?;
        Ok(stats)
    }

    /// `scan.json`: what the session's clouds are and what they were
    /// measured through, so a scan can be judged and reused without the app.
    fn scan_summary(&self, clean: &CleanStats) -> serde_json::Value {
        let b = self.cfg.board;
        let k = &self.k_base;
        serde_json::json!({
            "schema": "easyscanner.scan/1",
            "units": "mm",
            SESSION_SCAN_PLY: {
                "frame": "the board frame turned Z up: x along the board, y = board height - board y, z up from the board surface",
                "points": clean.merged - clean.isolated,
                "raw_points": clean.raw_points,
                "voxel_mm": self.cfg.export_clean.voxel_mm,
                "isolated_dropped": clean.isolated,
            },
            "laser.ply": { "frame": "board centre, z out of the printed face (orbiter-recon)", "points": clean.raw_points },
            "board": { "squares_x": b.squares_x, "squares_y": b.squares_y, "square_mm": b.square_mm, "marker_mm": b.marker_mm },
            "board_shape": self.surface.measured().map(|m| serde_json::json!({
                "peak_to_valley_mm": m.surface.peak_to_valley(b.width_mm(), b.height_mm()),
                "height_sigma_mm": m.height_sigma_mm,
            })),
            "camera": {
                "id": self.cfg.camera.id,
                "calibrated_in_session": self.k_ok(),
                "focus_diopters": self.cfg.camera.focus_diopters,
                "intrinsics": { "width": k.width, "height": k.height, "fx": k.fx, "fy": k.fy, "cx": k.cx, "cy": k.cy, "dist": k.dist },
            },
            "laser_plane": self.usable_plane().map(|(n, d)| serde_json::json!({ "n": n, "d": d, "frame": "camera, mm" })),
            "frames": self.gate_stats,
        })
    }

    /// Write the cloud into the open session (`laser.ply` for orbiter-recon,
    /// `scan.ply` Z up) when it has points the session lacks, so leaving the
    /// screen or a killed process loses nothing. Returns a note for the status line.
    /// Pausing, or the app leaving the screen: what the scan holds goes
    /// into the session's `laser.ply`, in case the process does not come back.
    fn checkpoint(&mut self) -> String {
        if let Some(r) = &mut self.recorder {
            r.flush();
        }
        if self.photos.is_none() || self.cloud.is_empty() {
            return String::new();
        }
        if self.laser_written == self.cloud.len() {
            return match &self.save_error {
                None => ", saved".to_string(),
                Some(why) => format!(", NOT saved: {why}"),
            };
        }
        // the raw laser.ply only: the cleaned scan.ply takes seconds on a
        // large cloud and is written when the scan is finished. A pause's
        // checkpoint is the matrix's; one on leaving the step is not
        if self.allows(Row::Checkpoint) {
            self.mark(Row::Checkpoint);
        }
        match self.write_session_laser() {
            Ok(_) => {
                if self.save_error.take().is_some() {
                    self.events |= ev::MESSAGES;
                }
                ", saved".to_string()
            }
            Err(e) => {
                let why = io_reason(&e);
                self.save_error = Some(why.clone());
                self.events |= ev::MESSAGES;
                format!(", NOT saved: {why}")
            }
        }
    }

    fn write_session_clouds(&mut self) -> std::io::Result<usize> {
        let n = self.write_session_laser()?;
        let Some(s) = &self.photos else { return Ok(0) };
        let clean = self.write_scan_ply(&s.dir().join(SESSION_SCAN_PLY))?;
        write_bytes_atomic(&s.dir().join(SESSION_SUMMARY), serde_json::to_string_pretty(&self.scan_summary(&clean))?)?;
        self.cloud_unsaved = false;
        self.save_error = None;
        Ok(n)
    }

    /// Only the raw `laser.ply` of the open session: quick enough for a
    /// running scan's checkpoint, and all a crash needs to keep.
    fn write_session_laser(&mut self) -> std::io::Result<usize> {
        let Some(s) = &self.photos else { return Ok(0) };
        let n = s.write_laser(&self.cloud)?.unwrap_or(0);
        self.laser_written = self.cloud.len();
        Ok(n)
    }

    /// A running scan's periodic checkpoint (see [`CHECKPOINT_INTERVAL`]).
    /// A failure is reported and retried at the next interval; the points
    /// stay in memory either way.
    fn checkpoint_if_due(&mut self) {
        let new_points = self.cloud.len() != self.laser_written;
        if !(self.scan_on && new_points && self.photos.is_some()) || Instant::now() < self.checkpoint_due {
            return;
        }
        let t0 = Instant::now();
        let res = self.write_session_laser();
        self.mark(Row::Checkpoint);
        let took = t0.elapsed();
        self.checkpoint_due = Instant::now() + CHECKPOINT_INTERVAL.max(took * CHECKPOINT_DUTY);
        match res {
            Ok(_) if self.save_error.is_some() => {
                // the disk takes the points again
                self.save_error = None;
                self.msgs.scan = "scanning…".to_string();
                self.events |= ev::MESSAGES;
            }
            Ok(_) => {}
            Err(e) => {
                log::warn!("scan checkpoint failed: {e}");
                let why = io_reason(&e);
                self.msgs.scan = format!("scanning — the points so far could NOT be saved: {why}");
                self.save_error = Some(why);
                self.events |= ev::MESSAGES;
            }
        }
    }

    /// Remove the open session's checkpointed clouds.
    fn remove_session_clouds(&self) -> std::io::Result<()> {
        let Some(s) = &self.photos else { return Ok(()) };
        s.remove_laser()?;
        for name in [SESSION_SCAN_PLY, SESSION_SUMMARY] {
            match fs::remove_file(s.dir().join(name)) {
                Err(e) if e.kind() != std::io::ErrorKind::NotFound => return Err(e),
                _ => {}
            }
        }
        Ok(())
    }

    /// No more photos in the open session; it carries on with the scan alone.
    fn stop_photos_keep_session(&mut self, why: &str) -> String {
        for st in self.stills.drain(..) {
            let _ = fs::remove_file(&st.file);
        }
        self.photos_enabled = false;
        self.trigger.reset();
        self.photo_state = photo_state::NO_PHOTOS;
        self.events |= ev::MESSAGES;
        self.msgs.photos = format!("photos off ({why}) — the scan carries on and is kept");
        self.msgs.photos.clone()
    }

    // ── photo keyframes ──────────────────────────────────────────────────────

    fn open_photos(&mut self, arg: &str) -> String {
        let a: PhotosStartArg = match serde_json::from_str(arg) {
            Ok(a) => a,
            Err(e) => return format!("bad photo session request: {e}"),
        };
        if self.cloud_stale {
            // closing it would drop its points, or carry them into the new setup's session
            return "the open scan's points were measured before the setup changed — finish it first".to_string();
        }
        self.close_photos("replaced");
        // the reason the last scan ended belongs to it (closed above, or by the core before)
        self.scan_stop = scan_stop::NONE;
        let vol = self.volume();
        let info = SessionInfo {
            session_id: a.session_id,
            started_utc: a.started_utc,
            camera_id: self.cfg.camera.id.clone(),
            board: self.cfg.board,
            // the cylinder inside the box this app scans in
            volume: Cylinder { height_mm: vol.height, radius_mm: 0.5 * vol.board_w.min(vol.board_h) + vol.margin, floor_mm: FLOOR_MM },
            k: self.k_base,
            calibrated: self.k_ok(),
            k_rms_px: self.k_file.as_ref().filter(|_| self.k_ok()).and_then(|f| f.rms_px),
            params: serde_json::json!({
                "source": "easyscanner",
                "capture": self.cfg.keyframes,
                "max_interpolation_ms": MAX_INTERP_GAP_NS as f64 * 1e-6,
            }),
        };
        match PhotoSession::open(a.dir, info) {
            Ok(s) => {
                let msg = format!(
                    "photos on -> {}{}{}",
                    s.dir().display(),
                    if a.photos { "" } else { " (scan only, no photos)" },
                    if self.k_ok() { "" } else { " (camera NOT calibrated)" }
                );
                if a.fresh && !self.cloud_unsaved {
                    self.cloud.clear();
                    self.preview.clear();
                }
                // whatever the cloud holds now is not in this session yet
                self.cloud_unsaved = !self.cloud.is_empty();
                self.laser_written = 0;
                // the session's summary counts its own frames, across pauses
                self.gate_stats = GateStats::default();
                let max_bytes = self.cfg.recording_max_mb << 20;
                self.recorder = self.cfg.record_sessions.then(|| SessionRecorder::new(s.dir(), max_bytes, self.current_setup()));
                self.photos = Some(s);
                self.photos_enabled = a.photos;
                self.photo_serial = a.serial;
                self.trigger.reset();
                self.stills.clear();
                msg
            }
            Err(e) => format!("photo session failed: {e}"),
        }
    }

    /// The user finishes the scan: its cloud is written, then the session
    /// closes. A session whose cloud cannot be written (a full disk) stays
    /// open with the cloud in memory, so Finish can be tried again;
    /// `save_error` tells the app.
    fn finish_session(&mut self) -> String {
        self.scan_on = false;
        if self.photos.is_some()
            && self.cloud_unsaved
            && let Err(e) = self.write_session_clouds()
        {
            log::warn!("finish: the cloud was not written: {e}");
            let why = io_reason(&e);
            let msg = format!("the scan was NOT saved: {why}");
            self.save_error = Some(why);
            self.events |= ev::MESSAGES;
            return msg;
        }
        self.close_photos("stopped")
    }

    /// Close the photo session: stills still in flight are dropped, the laser
    /// cloud goes into `laser.ply`.
    fn close_photos(&mut self, why: &str) -> String {
        if self.photos.is_none() {
            return "photos are off".to_string();
        }
        // the scan belongs to its session: no session, no scanning, and no
        // reason left over from it for the next one
        self.scan_on = false;
        self.scan_stop = scan_stop::NONE;
        // an error belongs to the session's files: the next session starts without one
        self.save_error = None;
        self.cloud_stale = false;
        for st in self.stills.drain(..) {
            let _ = fs::remove_file(&st.file);
        }
        self.photo_state = photo_state::OFF;
        self.events |= ev::MESSAGES;
        let laser = if self.cloud.is_empty() {
            "no laser cloud (orbiter-recon needs laser.ply)".to_string()
        } else if !self.cloud_unsaved {
            format!("laser.ply + {SESSION_SCAN_PLY} {} pts", self.cloud.len())
        } else {
            match self.write_session_clouds() {
                Ok(n) => format!("laser.ply + {SESSION_SCAN_PLY} {n} pts"),
                Err(e) => format!("the cloud was NOT written: {}", io_reason(&e)),
            }
        };
        let recording = self.recorder.take().map(SessionRecorder::finish);
        let recorded = recording.as_ref().is_some_and(|o| o.frames > 0);
        let recording = recording.map(|o| format!(" | {o}")).unwrap_or_default();
        let s = self.photos.take().expect("checked above");
        if s.count() == 0 && self.cloud.is_empty() {
            if recorded {
                // a scan that kept nothing is the one worth replaying
                self.msgs.photos = format!("photos {why}: no photos, no points{recording}");
            } else {
                // nothing taken: leave no session behind
                remove_empty_session(&s.dir().join("photos"));
                self.msgs.photos = format!("photos {why}: nothing taken");
            }
            return self.msgs.photos.clone();
        }
        self.msgs.photos = format!("photos {why}: {} in {} | {laser}{recording}", s.count(), s.dir().display());
        self.msgs.photos.clone()
    }

    fn add_still(&mut self, arg: &str) -> String {
        let a: PhotoAddArg = match serde_json::from_str(arg) {
            Ok(a) => a,
            Err(e) => return format!("bad photo: {e}"),
        };
        if self.photos.as_ref().is_none_or(|s| !a.file.starts_with(s.dir())) {
            // came back after its session closed
            let _ = fs::remove_file(&a.file);
            if let Some(photos) = a.file.parent() {
                remove_empty_session(photos);
            }
            return "photo dropped: photos are off".to_string();
        }
        self.stills.push(Still { file: a.file, ts_ns: a.ts, wh: (a.w, a.h), frames_waited: 0 });
        self.resolve_stills();
        self.msgs.photos.clone()
    }

    /// A still failed: back off, and give up on the session when it keeps failing.
    fn photo_failed(&mut self, msg: &str) {
        self.trigger.failed(self.track.newest_ts().unwrap_or(0));
        self.msgs.photos = msg.to_string();
        self.events |= ev::MESSAGES;
        if self.trigger.failures() >= MAX_PHOTO_FAILURES {
            // the cause repeats (disk, camera): stop the photos, never the scan
            self.stop_photos_keep_session(&format!("{MAX_PHOTO_FAILURES} failed in a row: {msg}"));
        }
    }

    /// Whether the laser detector runs: in the steps the laser is used in,
    /// and never while the camera calibration collects or solves (the laser
    /// is off then, and what the detector finds on the print is no stripe).
    fn laser_detecting(&self) -> bool {
        self.allows(Row::LaserDetector) && (self.step != FlowStep::Expert || self.cfg.laser.enabled)
    }

    /// The matrix column the engine is in: the step on screen and its
    /// sub-state.
    fn column(&self) -> Column {
        let flags = Flags {
            calib_collecting: self.calib.collecting(),
            calib_solving: self.calib.solving(),
            plane_active: self.plane_active,
            scan_on: self.scan_on,
            session_open: self.photos.is_some(),
        };
        Column::of(self.step, flags)
    }

    /// Whether `row` may run or draw now (docs/workflow.md, section 9).
    fn allows(&self, row: Row) -> bool {
        self.column().allows(row)
    }

    /// Report that `row` ran this frame (`h::RAN`).
    fn mark(&mut self, row: Row) {
        self.ran |= row.bit();
    }

    /// Whether a laser stripe was in view near `ts_ns`. Unknown — the
    /// detector is off — counts as yes: a stripe left in a "clean" photo is
    /// worse than an unneeded inpaint.
    fn laser_near(&self, ts_ns: i64) -> bool {
        !self.laser_detecting() || self.stripe_seen.iter().any(|&t| (t - ts_ns).abs() <= LASER_NEAR_NS)
    }

    /// Pose every waiting still whose exposure the track now covers.
    fn resolve_stills(&mut self) {
        let mut i = 0;
        while i < self.stills.len() && self.photos.is_some() {
            let st = &mut self.stills[i];
            let res = match self.track.at(st.ts_ns, MAX_INTERP_GAP_NS) {
                Err(Miss::NotYet) if st.frames_waited < STILL_PATIENCE_FRAMES => {
                    st.frames_waited += 1;
                    i += 1;
                    continue;
                }
                Err(Miss::NotYet) => Err("its frame never arrived".to_string()),
                Err(Miss::NoPose) => Err("no board pose at its exposure".to_string()),
                Err(Miss::Evicted) => Err("it came back too late to be posed".to_string()),
                Ok(at) => Ok(at),
            };
            let st = self.stills.swap_remove(i);
            let laser_on = self.laser_near(st.ts_ns);
            let session = self.photos.as_mut().expect("checked by the loop");
            match res.and_then(|at| session.add(&st.file, st.ts_ns, st.wh, &at, laser_on).map(|name| (name, at))) {
                Ok((name, at)) => {
                    self.trigger.taken(st.ts_ns, at.pose);
                    let how = if at.interpolated_gap_ns == 0 {
                        String::new()
                    } else {
                        format!(", pose interpolated over {:.0} ms", at.interpolated_gap_ns as f64 * 1e-6)
                    };
                    self.msgs.photos = format!("photo {} {name} {}x{}{how}", session.count(), st.wh.0, st.wh.1);
                    self.events |= ev::MESSAGES;
                }
                Err(e) => {
                    let _ = fs::remove_file(&st.file);
                    self.photo_failed(&format!("photo dropped: {e}"));
                }
            }
        }
    }

    fn photos_step(&mut self) {
        if self.photos.is_none() {
            self.photo_state = photo_state::OFF;
            return;
        }
        if !self.photos_enabled {
            self.photo_state = photo_state::NO_PHOTOS;
            return;
        }
        self.resolve_stills();
        self.photo_state = match self.trigger.check(&self.cfg.keyframes, &self.track) {
            Due::Now => {
                self.events |= ev::PHOTO_DUE;
                photo_state::IN_FLIGHT
            }
            Due::No if self.trigger.pending() => photo_state::IN_FLIGHT,
            Due::No => photo_state::WAITING,
            Due::Hold(Hold::NoBoard) => photo_state::HOLD_NO_BOARD,
            Due::Hold(Hold::PoseRms) => photo_state::HOLD_POSE_RMS,
            Due::Hold(Hold::FewCorners) => photo_state::HOLD_FEW_CORNERS,
            Due::Hold(Hold::Settling) => photo_state::HOLD_SETTLING,
            Due::Hold(Hold::Moving) => photo_state::HOLD_MOVING,
        };
    }

    /// Status lines for the HUD, as JSON.
    pub fn messages(&self) -> String {
        let intr = match (&self.session_k, &self.k_file) {
            (Some(_), _) if self.k_ok() => "calibrated in this session".to_string(),
            (Some(_), _) => "this session's calibration does not hold at this focus".to_string(),
            (None, Some(f)) => format!("saved calibration as the start value ({}x{})", f.width, f.height),
            (None, None) if self.cfg.camera.guess.is_some() => "camera estimate (uncalibrated)".to_string(),
            (None, None) => "DEFAULT guess (uncalibrated)".to_string(),
        };
        let focus_note = if self.cfg.camera.focus_diopters.is_none() { " — autofocus on, K may drift" } else { "" };
        serde_json::json!({
            "calib": self.msgs.calib,
            "plane": self.msgs.plane,
            "scan": self.msgs.scan,
            "photos": self.msgs.photos,
            "surface": self.msgs.surface,
            "save_error": self.save_error,
            "intrinsics": format!("{intr}{focus_note}"),
            "plane_file": match (self.plane, self.usable_plane()) {
                (None, _) => "no laser plane in this session",
                (Some(_), None) if !self.k_ok() => "laser plane unused: the camera is not calibrated at this focus",
                (Some(_), None) => "laser plane fitted with another camera calibration",
                (Some(_), Some(_)) => "laser plane in use",
            },
        })
        .to_string()
    }
}

/// Where a stripe point's surface colour is read: beside the stripe, across
/// it, where the laser does not tint it red. The stripe's direction is the
/// longer side of its points' bounding box; the offset clears a wide stripe
/// (12 px at 1920 px width).
fn colour_offset(px: &[[f32; 2]], width: usize) -> (isize, isize) {
    let span = |axis: usize| {
        let (lo, hi) = px.iter().fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), p| (lo.min(p[axis]), hi.max(p[axis])));
        hi - lo
    };
    let off = ((12 * width) / 1920).max(4) as isize;
    // a stripe running down the picture is read beside it, left and right
    if span(1) > span(0) { (off, 0) } else { (0, off) }
}

/// The surface's colour at stripe point `(u, v)`: the mean of the two pixels
/// `off` to either side of it (the frame's border pixel past its edge).
fn surface_colour(f: &YuvFrame, (u, v): (usize, usize), (dx, dy): (isize, isize)) -> [u8; 3] {
    let at = |s: isize| {
        let x = (u as isize + s * dx).clamp(0, f.width() as isize - 1) as usize;
        let y = (v as isize + s * dy).clamp(0, f.height() as isize - 1) as usize;
        f.rgb_at(x, y)
    };
    let (a, b) = (at(-1), at(1));
    [0, 1, 2].map(|c| ((u16::from(a[c]) + u16::from(b[c])) / 2) as u8)
}

/// Why a write failed, in words for the user: a full disk says so, anything
/// else is the system's own message without its error number.
/// What pose `p` of a `wh` frame offers the gates, the camera moving at `speed`.
fn pose_quality(p: &PoseResult, wh: (u32, u32), speed: Option<(f64, f64)>) -> FrameQuality {
    FrameQuality {
        reproj_rms: p.reproj_rms,
        corners: p.xy.len(),
        markers: p.markers,
        spread: gate::spread(p.px.iter().copied(), f64::from(wh.0), f64::from(wh.1)),
        margin: p.margin.unwrap_or(f64::NAN),
        speed,
    }
}

fn io_reason(e: &std::io::Error) -> String {
    if e.kind() == std::io::ErrorKind::StorageFull {
        return "the phone's storage is full".to_string();
    }
    let msg = e.to_string();
    match msg.find(" (os error") {
        Some(i) => msg[..i].to_string(),
        None => msg,
    }
}

/// Remove a photo session's `photos/` and the session directory itself when
/// nothing but unposed stills (`.pending_*`) is left in them. Directories with
/// anything else in them stay.
fn remove_empty_session(photos: &Path) {
    if let Ok(entries) = fs::read_dir(photos) {
        for e in entries.flatten() {
            if e.file_name().to_string_lossy().starts_with(".pending_") {
                let _ = fs::remove_file(e.path());
            }
        }
    }
    if fs::remove_dir(photos).is_ok()
        && let Some(dir) = photos.parent()
    {
        let _ = fs::remove_dir(dir);
    }
}

/// the desktop prototype's fallback when nothing better is known: f = 1500 at 1920x1080.
/// What stays the same for a session's recording.
fn recording_header(cfg: &Config) -> Header {
    Header {
        source: format!("easyscanner, camera {}", cfg.camera.id),
        board: cfg.board.into(),
        volume: cfg.volume.into(),
        cam_from_imu: cfg.camera.cam_from_imu,
        fusion: cfg.fusion,
        scan_gate: cfg.scan_gate,
    }
}

fn default_guess() -> Intrinsics {
    Intrinsics { fx: 1500.0, fy: 1500.0, cx: 960.0, cy: 540.0, dist: [0.0; 5], width: 1920.0, height: 1080.0 }
}

/// What a calibration frame did, for the calibration's record.
fn step_verdict(step: Step) -> &'static str {
    match step {
        Step::Idle => "not_collecting",
        Step::Guided(Phase::Finished) => "finished",
        Step::Guided(Phase::NoBoard) => "no_pose",
        Step::Guided(Phase::Aligning { .. }) => "aligning",
        Step::Guided(Phase::Holding { still: false, .. }) => "holding_moving",
        Step::Guided(Phase::Holding { sharp: false, .. }) => "holding_blurred",
        Step::Guided(Phase::Holding { .. }) => "holding",
        Step::Guided(Phase::Capture) => "captured",
    }
}

/// The calibration's guidance in the header: the target, what fits of it,
/// the ring and the tilt ball.
fn guidance_header(o: &mut FrameOut, calib: &LiveCalibrator, step: Option<Step>) {
    let g = calib.guide();
    o.set(h::CALIB_TARGET, g.targets().len() as f64);
    o.set(h::CALIB_DONE_MASK, f64::from(g.mask(TargetState::Done)));
    o.set(h::CALIB_SKIPPED_MASK, f64::from(g.mask(TargetState::Skipped)));
    o.set(h::CALIB_RANGE_MM, g.range_mm().unwrap_or(f64::NAN));
    // the target, also while paused: the panel names the pose that comes next
    if let Some((i, t)) = g.current_index().zip(g.current()) {
        o.set(h::CALIB_TARGET_INDEX, i as f64);
        o.set(h::CALIB_TILT_DEG, t.tilt.deg);
        o.set(h::CALIB_TILT_TOWARD_DEG, t.tilt.toward_deg);
        let [bx, by] = t.tilt.ball();
        o.set(h::CALIB_BALL_TARGET_X, bx);
        o.set(h::CALIB_BALL_TARGET_Y, by);
        let cfg = g.cfg();
        o.set(h::CALIB_BALL_RING, if t.tilt.is_square_on() { cfg.square_on_enter } else { cfg.tilt_enter });
    }
    let Some(step) = step else {
        o.set(h::CALIB_PHASE, calib_phase::NONE);
        return;
    };
    if let Some(a) = g.alignment() {
        o.set(h::CALIB_AIM_X, a.aim_px[0]);
        o.set(h::CALIB_AIM_Y, a.aim_px[1]);
        o.set(h::CALIB_RING_PX, a.ring_px);
        o.set(h::CALIB_BALL_X, a.ball[0]);
        o.set(h::CALIB_BALL_Y, a.ball[1]);
    }
    let shown = |phase: Phase| match phase {
        Phase::Finished | Phase::NoBoard => (calib_phase::NONE, 0, 0.0, RangeHint::Fine),
        Phase::Aligning { fit, range } => (calib_phase::ALIGNING, u32::from(fit.bits()), 0.0, range),
        Phase::Holding { progress, still, sharp } => {
            let bits = calib_fit::AIM | calib_fit::RANGE | calib_fit::TILT;
            let bits = bits | if still { calib_fit::STILL } else { 0 } | if sharp { calib_fit::SHARP } else { 0 };
            (calib_phase::HOLDING, bits, progress, RangeHint::Fine)
        }
        Phase::Capture => (calib_phase::CAPTURED, 0, 1.0, RangeHint::Fine),
    };
    let (phase, fit, hold, range) = match step {
        Step::Idle => (calib_phase::NONE, 0, 0.0, RangeHint::Fine),
        // the board is lost: said so, while the fits and the hold the guide
        // still keeps stay on screen until it gives them up
        Step::Guided(Phase::NoBoard) => {
            let (_, fit, hold, range) = shown(g.held_phase());
            (calib_phase::NO_BOARD, fit, hold, range)
        }
        Step::Guided(p) => shown(p),
    };
    o.set(h::CALIB_PHASE, phase);
    o.set(h::CALIB_FIT, f64::from(fit));
    o.set(h::CALIB_HOLD, hold);
    o.set(
        h::CALIB_RANGE_HINT,
        match range {
            RangeHint::Fine => 0.0,
            RangeHint::TooClose => -1.0,
            RangeHint::TooFar => 1.0,
        },
    );
}

/// The calibration's layers: the target's patch on the board, and the
/// plan for the panel's map of the board.
fn guidance_layers(o: &mut FrameOut, calib: &LiveCalibrator, board: &BoardSpec) {
    if !calib.collecting() {
        return;
    }
    let g = calib.guide();
    if let Some(patch) = g.alignment().and_then(|a| a.patch_px) {
        o.points(layer::CALIB_PATCH, &patch.map(|p| [p[0] as f32, p[1] as f32]));
    }
    let current = g.current_index();
    let (w, hgt) = (board.width_mm(), board.height_mm());
    let plan: Vec<[f32; 4]> = g
        .targets()
        .enumerate()
        .map(|(i, (t, state))| {
            let state = match state {
                _ if Some(i) == current => calib_target::CURRENT,
                TargetState::Open => calib_target::OPEN,
                TargetState::Done => calib_target::DONE,
                TargetState::Skipped => calib_target::SKIPPED,
            };
            [(t.aim_mm[0] / w) as f32, (t.aim_mm[1] / hgt) as f32, state, t.tilt.deg as f32]
        })
        .collect();
    o.segments(layer::CALIB_PLAN, &plan);
}
