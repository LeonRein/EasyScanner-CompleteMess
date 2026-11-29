//! The per-frame result handed to the app as one flat `float[]`: a fixed
//! header of numbers, then drawable layers `[kind, stride, count, data…]` in
//! frame pixel coordinates. `FrameResult.kt` mirrors these indices.

/// Header slots.
pub mod h {
    pub const FRAME_W: usize = 0;
    pub const FRAME_H: usize = 1;
    pub const DETECTED: usize = 2;
    pub const N_CORNERS: usize = 3;
    pub const CAM_X: usize = 4;
    pub const CAM_Y: usize = 5;
    pub const CAM_Z: usize = 6;
    pub const ROLL: usize = 7;
    pub const PITCH: usize = 8;
    pub const YAW: usize = 9;
    pub const DISTANCE: usize = 10;
    pub const REPROJ_RMS: usize = 11;
    pub const POSE_MARGIN: usize = 12;
    pub const FOCUS_PCT: usize = 13;
    pub const T_TOTAL_MS: usize = 14;
    pub const T_BOARD_MS: usize = 15;
    pub const T_LASER_MS: usize = 16;
    /// 0 off, 1 searching (nothing), 2 stripe found
    pub const LASER_STATE: usize = 17;
    pub const LASER_POINTS: usize = 18;
    pub const LASER_PEAK: usize = 19;
    pub const LASER_MEAN_X: usize = 20;
    pub const LASER_MEAN_Y: usize = 21;
    pub const LASER_ANGLE: usize = 22;
    pub const LASER_LENGTH: usize = 23;
    pub const LASER_PLANE_RMS: usize = 24;
    pub const CALIB_STATE: usize = 25;
    pub const CALIB_COUNT: usize = 26;
    pub const CALIB_TARGET: usize = 27;
    pub const CALIB_RMS: usize = 28;
    pub const PLANE_ACTIVE: usize = 29;
    pub const PLANE_LINES: usize = 30;
    pub const PLANE_TARGET: usize = 31;
    /// How far the laser-plane points spread across the lines (mm).
    pub const PLANE_SPREAD: usize = 32;
    pub const PLANE_RMS: usize = 33;
    pub const PLANE_OK: usize = 34;
    pub const SCAN_ON: usize = 35;
    pub const CLOUD_POINTS: usize = 36;
    pub const CLOUD_MB: usize = 37;
    pub const IN_VOLUME: usize = 38;
    pub const K_CALIBRATED: usize = 39;
    pub const FX: usize = 40;
    pub const FY: usize = 41;
    pub const CX: usize = 42;
    pub const CY: usize = 43;
    /// bit flags, see `ev`
    pub const EVENTS: usize = 44;
    pub const LASER_ROI_FRAC: usize = 45;
    /// the camera calibration is collecting views (resolution must hold)
    pub const CALIB_ACTIVE: usize = 46;
    /// photo keyframes: see `photo_state`
    pub const PHOTO_STATE: usize = 47;
    pub const PHOTO_COUNT: usize = 48;
    /// camera speed over the last 200 ms: mm/s and deg/s
    pub const CAM_SPEED: usize = 49;
    pub const CAM_TURN: usize = 50;
    /// the serial the app gave the last photo session opened (open or closed)
    pub const PHOTO_SERIAL: usize = 51;
    /// a saved camera calibration taken at the current lens focus
    pub const K_OK: usize = 52;
    /// a laser plane is saved but was fitted with another camera model
    pub const PLANE_STALE: usize = 53;
    pub const N_MARKERS: usize = 54;
    /// this frame's scan-gate verdict: 0 kept, else `scan_algo::gate::Reject`
    /// (1 pose RMS, 2 few corners, 3 ambiguous pose, 4 moving, 5 settling);
    /// NaN without a board pose
    pub const SCAN_GATE: usize = 55;
    /// posed frames with a stripe in the volume the gate kept / rejected since the scan started
    pub const GATE_KEPT: usize = 56;
    pub const GATE_REJECTED: usize = 57;
    /// `scan_algo::fusion::GyroState`: 0 no samples, 1 calibrating, 2 calibrated
    pub const GYRO_STATE: usize = 58;
    /// 1 when this frame's corners and stripe were rolling-shutter corrected
    pub const RS_CORRECTED: usize = 59;
    /// `scan_algo::surface_monitor::SurfaceState`: 0 unmeasured (flat),
    /// 1 measuring, 2 verified, 3 replaced (the board was laid down anew)
    pub const SURFACE_STATE: usize = 60;
    /// the measured shape's peak-to-valley and largest height sigma (mm); NaN while unmeasured
    pub const SURFACE_PV_MM: usize = 61;
    pub const SURFACE_SIGMA_MM: usize = 62;
    /// views collected toward the next shape fit, and the fewest a fit needs
    pub const SURFACE_VIEWS: usize = 63;
    pub const SURFACE_VIEWS_MIN: usize = 64;
    /// Why the last camera calibration solve was not saved
    /// (`calib::Rejection::code`), while that is its state; 0 otherwise.
    pub const CALIB_REJECTION: usize = 65;
    /// The guided calibration's target on screen (index into its plan);
    /// NaN when there is none (not collecting, or every target done).
    pub const CALIB_TARGET_INDEX: usize = 66;
    /// 1 when the last rejection stopped the calibration: only a fresh
    /// start helps.
    pub const CALIB_EXHAUSTED: usize = 67;
    /// Why the core ended the scan by itself (`scan_stop`); 0 while it runs
    /// or when the app stopped it.
    pub const SCAN_STOP_REASON: usize = 68;
    /// The calibration targets taken and skipped, one bit per target in
    /// plan order (`calib_guide::Guide::mask`).
    pub const CALIB_DONE_MASK: usize = 69;
    pub const CALIB_SKIPPED_MASK: usize = 70;
    /// This frame's guidance, `calib_phase`.
    pub const CALIB_PHASE: usize = 71;
    /// What fits of the current target: `calib_fit` bits.
    pub const CALIB_FIT: usize = 72;
    /// How fast the board's corners move in the image (px/s at 1920 px
    /// wide), from the gyro's turn rate where no corner is in view (a
    /// board blurred away reads as moving); NaN when neither is known. With
    /// it the fastest a measuring view may move
    /// (`gate::ViewGateCfg`): the camera calibration and the board-shape
    /// views wait for the phone to be held still.
    pub const VIEW_SPEED: usize = 73;
    pub const VIEW_SPEED_MAX: usize = 74;
    /// Markers in view that are not on the configured board: a larger
    /// printed board than the settings say.
    pub const FOREIGN_MARKERS: usize = 75;
    /// While scanning: the median distance (mm) of the stripe on the board
    /// from the saved laser plane, over the recent frames; NaN until known.
    pub const PLANE_CHECK_MM: usize = 76;
    /// While the laser plane calibration runs: what to change, a `plane_advice` value.
    pub const PLANE_ADVICE: usize = 77;
    /// While calibrating: the corners of this frame sharp enough to count.
    pub const CALIB_SHARP_CORNERS: usize = 78;
    /// How far the hold on the current target has come, 0–1.
    pub const CALIB_HOLD: usize = 79;
    /// Which way the distance is off: −1 too close, 0 right, 1 too far.
    pub const CALIB_RANGE_HINT: usize = 80;
    /// The aimed point of the board in the frame (px; outside the picture
    /// too, in its direction), and the radius of the ring it belongs in, centred in the
    /// frame (px).
    pub const CALIB_AIM_X: usize = 81;
    pub const CALIB_AIM_Y: usize = 82;
    pub const CALIB_RING_PX: usize = 83;
    /// The tilt ball now and its target, in the frame's axes (sin of the
    /// tilt; `calib_guide::ball`), and the radius of the target ring: the
    /// tolerance that decides the tilt's fit now (entry, or the wider exit
    /// while it fits), so the ball is inside it exactly while the tilt counts.
    pub const CALIB_BALL_X: usize = 84;
    pub const CALIB_BALL_Y: usize = 85;
    pub const CALIB_BALL_TARGET_X: usize = 86;
    pub const CALIB_BALL_TARGET_Y: usize = 87;
    pub const CALIB_BALL_RING: usize = 88;
    /// The current target's tilt (degrees) and the side of the phone it
    /// lowers, in the frame's axes (degrees, 0 = +x, 90 = +y).
    pub const CALIB_TILT_DEG: usize = 89;
    pub const CALIB_TILT_TOWARD_DEG: usize = 90;
    /// The distance the first view set (mm from the aimed point; NaN before).
    pub const CALIB_RANGE_MM: usize = 91;
    /// Why the targets added since were needed: the rejection code of the
    /// last solve (`calib::Rejection::code`), 0 when none was rejected.
    pub const CALIB_RETRY_REASON: usize = 92;
    /// The guided step the engine runs for (`workflow::Step` code; 0 expert).
    pub const STEP: usize = 93;
    /// The matrix rows that ran (or drew) this frame: `workflow::Row::bit`s.
    pub const RAN: usize = 94;
    /// The shape check after placing the object (`T-5-placed`):
    /// `placement_check::PlacementState` code, 0 outside the scan's `place`.
    pub const PLACE_CHECK: usize = 95;
    /// Views that check has taken, of `placement_check::VIEWS`.
    pub const PLACE_VIEWS: usize = 96;
    /// The largest board square (mm) that gives enough sharp corners at the
    /// calibration's distance, while it stopped for too few
    /// (`calib::Rejection::TooFewCorners`, `T-3-too-few-corners`); NaN
    /// otherwise.
    pub const CALIB_MAX_SQUARE_MM: usize = 97;
    /// About how many more poses the last rejected solve still needs,
    /// counting down as poses are taken (`n·(σ/goal)² − n`); NaN before a
    /// rejected solve and once one is saved.
    pub const CALIB_MORE_POSES: usize = 98;
    /// What the focal uncertainty of the calibration in use may add to a
    /// scan (mm RMS); above `calib::MAX_FOCAL_SCAN_ERROR_MM` (0.05) the
    /// calibration is approximate and the scan's accuracy reduced, which
    /// the app says. NaN without a calibration or when not known.
    pub const K_SCAN_ERROR_MM: usize = 99;
    pub const LEN: usize = 100;
}

/// One-shot event bits in `h::EVENTS`.
pub mod ev {
    pub const MESSAGES: u32 = 1;
    pub const INTRINSICS_SAVED: u32 = 2;
    pub const PLANE_SAVED: u32 = 4;
    /// take a photo keyframe now (the app requests a still)
    pub const PHOTO_DUE: u32 = 8;
    /// a calibration became this session's, solved or a saved one taken
    /// (`cmd::ADOPT_SAVED`): what was measured through the old one is redone.
    /// It does not depend on the file write (`INTRINSICS_SAVED`)
    pub const CALIBRATION_ADOPTED: u32 = 16;
    /// a calibration view was taken (the app confirms it with a haptic)
    pub const CALIB_CAPTURED: u32 = 32;
    /// the camera calibration's solve was accepted (with `CALIBRATION_ADOPTED`)
    pub const CALIBRATION_SOLVED: u32 = 64;
}

/// Values of `h::CALIB_PHASE`.
pub mod calib_phase {
    /// Not collecting, or every target done.
    pub const NONE: f64 = 0.0;
    pub const NO_BOARD: f64 = 1.0;
    pub const ALIGNING: f64 = 2.0;
    pub const HOLDING: f64 = 3.0;
    /// This frame was taken; the next target is on.
    pub const CAPTURED: f64 = 4.0;
}

/// Bits of `h::CALIB_FIT`.
pub mod calib_fit {
    pub const AIM: u32 = 1;
    pub const RANGE: u32 = 2;
    pub const TILT: u32 = 4;
    /// The board is still enough in the image.
    pub const STILL: u32 = 8;
    /// Enough of its corners are sharp.
    pub const SHARP: u32 = 16;
    /// Enough corners are in view to judge their sharpness: without it a
    /// missing [`SHARP`] means a board too coarse for the picture (or too
    /// little of it in view), not a blurred one.
    pub const CORNERS: u32 = 32;
}

/// The state of a target in the `layer::CALIB_PLAN` layer.
pub mod calib_target {
    pub const OPEN: f32 = 0.0;
    pub const DONE: f32 = 1.0;
    pub const SKIPPED: f32 = 2.0;
    pub const CURRENT: f32 = 3.0;
}

/// Values of `h::LASER_STATE`.
pub mod laser_state {
    /// stripe detection does not run: this step has no laser detector
    /// (docs/workflow.md, section 9), or expert mode switched it off
    pub const OFF: f64 = 0.0;
    /// on, but no stripe in this frame
    pub const NONE: f64 = 1.0;
    pub const FOUND: f64 = 2.0;
}

/// Values of `h::SCAN_STOP_REASON`.
pub mod scan_stop {
    pub const NONE: f64 = 0.0;
    /// The point cloud reached its size limit.
    pub const CLOUD_FULL: f64 = 1.0;
    /// The board was laid down anew: the cloud is in the old placement's frame.
    pub const BOARD_MOVED: f64 = 2.0;
    /// The stripe on the board left the saved laser plane: the laser moved.
    pub const LASER_MOVED: f64 = 3.0;
    /// The board, camera, lens focus, camera calibration or laser plane
    /// changed: the cloud so far was measured through the old setup, and
    /// went into the session's files.
    pub const SETUP_CHANGED: f64 = 4.0;
    /// As `SETUP_CHANGED`, with no session open: the points were dropped.
    pub const SETUP_DISCARDED: f64 = 5.0;
}

/// Values of `h::PLANE_ADVICE`.
pub mod plane_advice {
    /// Collecting, or nothing tried yet.
    pub const NONE: f64 = 0.0;
    /// The last fit was too uncertain, or the phone is held as at an earlier
    /// hold: the lines need more height and tilt between them.
    pub const NEED_TILT: f64 = 1.0;
    /// The lines do not lie on one plane: something other than the empty board is in the stripe.
    pub const NOT_FLAT: f64 = 2.0;
}

/// Values of `h::PHOTO_STATE`.
pub mod photo_state {
    pub const OFF: f64 = 0.0;
    /// on, the next keyframe is not due yet
    pub const WAITING: f64 = 1.0;
    /// a still is requested and not back yet
    pub const IN_FLIGHT: f64 = 2.0;
    // due, but held:
    pub const HOLD_NO_BOARD: f64 = 3.0;
    pub const HOLD_POSE_RMS: f64 = 4.0;
    pub const HOLD_SETTLING: f64 = 5.0;
    pub const HOLD_MOVING: f64 = 6.0;
    pub const HOLD_FEW_CORNERS: f64 = 7.0;
    /// a session is open for the scan, without photos
    pub const NO_PHOTOS: f64 = 8.0;
}

/// Layer kinds.
pub mod layer {
    pub const CORNERS: f32 = 1.0;
    pub const GRID: f32 = 2.0;
    pub const OUTLINE: f32 = 3.0;
    pub const AXIS_X: f32 = 4.0;
    pub const AXIS_Y: f32 = 5.0;
    pub const AXIS_Z: f32 = 6.0;
    pub const VOLUME: f32 = 7.0;
    pub const CLOUD: f32 = 8.0;
    pub const LASER_RAW: f32 = 9.0;
    pub const LASER_IN: f32 = 10.0;
    pub const LASER_OUT: f32 = 11.0;
    pub const LASER_FIT: f32 = 12.0;
    /// The calibration target's patch of the board: its four corners (px).
    pub const CALIB_PATCH: f32 = 15.0;
    /// The calibration plan, four numbers per target: the aimed point as a
    /// fraction of the board's width and height, its `calib_target`
    /// state, and its tilt in degrees (0 square-on).
    pub const CALIB_PLAN: f32 = 16.0;
}

#[derive(Default)]
pub struct FrameOut {
    pub buf: Vec<f32>,
}

impl FrameOut {
    pub fn begin(&mut self) {
        self.buf.clear();
        self.buf.resize(h::LEN, f32::NAN);
    }

    #[inline]
    pub fn set(&mut self, idx: usize, v: f64) {
        self.buf[idx] = v as f32;
    }

    pub fn points(&mut self, kind: f32, pts: &[[f32; 2]]) {
        if pts.is_empty() {
            return;
        }
        self.buf.extend_from_slice(&[kind, 2.0, pts.len() as f32]);
        self.buf.extend(pts.iter().flatten());
    }

    pub fn segments(&mut self, kind: f32, segs: &[[f32; 4]]) {
        if segs.is_empty() {
            return;
        }
        self.buf.extend_from_slice(&[kind, 4.0, segs.len() as f32]);
        self.buf.extend(segs.iter().flatten());
    }
}
