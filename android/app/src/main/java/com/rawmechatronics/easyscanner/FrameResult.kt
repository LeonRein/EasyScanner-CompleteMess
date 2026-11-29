package com.rawmechatronics.easyscanner

import java.util.concurrent.atomic.AtomicInteger

/**
 * One frame's result as the core writes it (`core/android/src/frame_out.rs`):
 * a fixed header of numbers, then layers `[kind, stride, count, data…]` in
 * analysis-frame pixel coordinates.
 */
class FrameResult(capacity: Int = 32 * 1024) {
    var data = FloatArray(capacity)
    var length = 0

    /** Wall time of the JNI call, measured by [FrameProcessor]. */
    var procMs = 0.0
    var timestampNs = 0L

    /** The [FrameProcessor.generation] of the configuration it was processed with. */
    var generation = 0

    operator fun get(slot: Int): Float = data[slot]
    fun flag(slot: Int) = data[slot] > 0.5f
    fun events() = data[H.EVENTS].toInt()

    /** The board moves too fast in the picture for a calibration or board-shape view. */
    val viewMoving get() = data[H.VIEW_SPEED] > data[H.VIEW_SPEED_MAX]

    /** Visit each layer: kind, floats per item, item count, offset of the first float. */
    inline fun forEachLayer(visit: (kind: Int, stride: Int, count: Int, offset: Int) -> Unit) {
        var i = H.LEN
        while (i + 3 <= length) {
            val kind = data[i].toInt()
            val stride = data[i + 1].toInt()
            val count = data[i + 2].toInt()
            visit(kind, stride, count, i + 3)
            i += 3 + stride * count
        }
    }

    /** Header slots, mirroring `frame_out::h`. */
    object H {
        const val FRAME_W = 0
        const val FRAME_H = 1
        const val DETECTED = 2
        const val N_CORNERS = 3
        const val CAM_X = 4
        const val CAM_Y = 5
        const val CAM_Z = 6
        const val ROLL = 7
        const val PITCH = 8
        const val YAW = 9
        const val DISTANCE = 10
        const val REPROJ_RMS = 11
        const val POSE_MARGIN = 12
        const val FOCUS_PCT = 13
        const val T_TOTAL_MS = 14
        const val T_BOARD_MS = 15
        const val T_LASER_MS = 16
        const val LASER_STATE = 17
        const val LASER_POINTS = 18
        const val LASER_PEAK = 19
        const val LASER_MEAN_X = 20
        const val LASER_MEAN_Y = 21
        const val LASER_ANGLE = 22
        const val LASER_LENGTH = 23
        const val LASER_PLANE_RMS = 24
        const val CALIB_STATE = 25
        const val CALIB_COUNT = 26
        const val CALIB_TARGET = 27
        const val CALIB_RMS = 28
        const val PLANE_ACTIVE = 29
        const val PLANE_LINES = 30
        const val PLANE_TARGET = 31
        const val PLANE_SPREAD = 32
        const val PLANE_RMS = 33
        const val PLANE_OK = 34
        const val SCAN_ON = 35
        const val CLOUD_POINTS = 36
        const val CLOUD_MB = 37
        const val IN_VOLUME = 38
        const val K_CALIBRATED = 39
        const val FX = 40
        const val FY = 41
        const val CX = 42
        const val CY = 43
        const val EVENTS = 44
        const val LASER_ROI_FRAC = 45
        const val CALIB_ACTIVE = 46
        const val PHOTO_STATE = 47
        const val PHOTO_COUNT = 48
        const val CAM_SPEED = 49
        const val CAM_TURN = 50
        const val PHOTO_SERIAL = 51
        const val K_OK = 52
        const val PLANE_STALE = 53
        const val N_MARKERS = 54
        /** Scan-gate verdict: 0 kept, else a [Gate] reason; NaN without a board pose. */
        const val SCAN_GATE = 55
        const val GATE_KEPT = 56
        const val GATE_REJECTED = 57
        /** A [Gyro] state. */
        const val GYRO_STATE = 58
        /** 1 when the frame was rolling-shutter corrected. */
        const val RS_CORRECTED = 59
        /** A [Surface] state: how the board's shape is known. */
        const val SURFACE_STATE = 60
        /** The measured shape's peak-to-valley and height uncertainty (mm); NaN while unmeasured. */
        const val SURFACE_PV_MM = 61
        const val SURFACE_SIGMA_MM = 62
        /** Views collected toward the next shape fit, and the fewest a fit needs. */
        const val SURFACE_VIEWS = 63
        const val SURFACE_VIEWS_MIN = 64
        /** Why the calibration stopped, a [Calib] reason; 0 unless it stopped on a rejection. */
        const val CALIB_REJECTION = 65
        /** The calibration target on screen (index into its plan); NaN when none. */
        const val CALIB_TARGET_INDEX = 66
        /** 1 when the last rejection stopped the calibration: only a fresh start helps. */
        const val CALIB_EXHAUSTED = 67
        /** Why the core ended the scan by itself, a [ScanStop] reason. */
        const val SCAN_STOP_REASON = 68
        /** The calibration targets taken and skipped, one bit per target in plan order. */
        const val CALIB_DONE_MASK = 69
        const val CALIB_SKIPPED_MASK = 70
        /** This frame's guidance, a [CalibPhase]. */
        const val CALIB_PHASE = 71
        /** What fits of the current target, [CalibFit] bits. */
        const val CALIB_FIT = 72
        /** How fast the board's corners move in the picture (px/s at 1920 px wide); NaN when unknown. */
        const val VIEW_SPEED = 73
        /** The fastest a calibration or board-shape view may move: above it the phone must be held still. */
        const val VIEW_SPEED_MAX = 74
        /** Markers in view that are not on the configured board: a larger printed board. */
        const val FOREIGN_MARKERS = 75
        /** While scanning: the on-board stripe's median distance (mm) from the saved laser plane; NaN until known. */
        const val PLANE_CHECK_MM = 76
        /** While the laser plane calibration runs: what to change, a [PlaneAdvice] value. */
        const val PLANE_ADVICE = 77
        /** While calibrating: the corners of this frame sharp enough to count. */
        const val CALIB_SHARP_CORNERS = 78
        /** How far the hold on the current target has come, 0–1. */
        const val CALIB_HOLD = 79
        /** Which way the distance is off: −1 too close, 0 right, 1 too far. */
        const val CALIB_RANGE_HINT = 80
        /** The aimed point of the board in the frame (px, NaN when it does not project), and the radius of its ring, centred in the frame. */
        const val CALIB_AIM_X = 81
        const val CALIB_AIM_Y = 82
        const val CALIB_RING_PX = 83
        /** The tilt ball now and its target, in the frame's axes (sin of the tilt), and the target ring's radius. */
        const val CALIB_BALL_X = 84
        const val CALIB_BALL_Y = 85
        const val CALIB_BALL_TARGET_X = 86
        const val CALIB_BALL_TARGET_Y = 87
        const val CALIB_BALL_RING = 88
        /** The current target's tilt (degrees) and the side of the phone it lowers, in the frame's axes (degrees, 0 = +x, 90 = +y). */
        const val CALIB_TILT_DEG = 89
        const val CALIB_TILT_TOWARD_DEG = 90
        /** The distance the first view set (mm); NaN before. */
        const val CALIB_RANGE_MM = 91
        /** Why the targets added since were needed: the last rejection's [Calib] reason, 0 when none. */
        const val CALIB_RETRY_REASON = 92
        /** The guided step the core runs for ([Step] ordinal + 1; 0 is expert mode). */
        const val STEP = 93
        /** The components that ran this frame (`frame_out::ran` bits). */
        const val RAN = 94
        /** The shape check after placing the object: a [Place] state, [Place.IDLE] outside the scan's `place`. */
        const val PLACE_CHECK = 95
        /** Views that check has taken, of [Place.VIEWS]. */
        const val PLACE_VIEWS = 96
        /** The largest board square (mm) that gives enough sharp corners at the calibration's distance, while it stopped for too few ([Calib.REJECT_TOO_FEW_CORNERS]); NaN otherwise. */
        const val CALIB_MAX_SQUARE_MM = 97
        /** About how many more poses the last rejected solve still needs, counting down as poses are taken; NaN before a rejected solve and once one is saved. */
        const val CALIB_MORE_POSES = 98
        /** What the focal uncertainty of the calibration in use may add to a scan (mm RMS); above [Calib.MAX_FOCAL_SCAN_ERROR_MM] it is approximate and the accuracy reduced. NaN when not known. */
        const val K_SCAN_ERROR_MM = 99
        const val LEN = 100
    }

    /** States in [H.PLACE_CHECK], mirroring `scan_algo::placement_check::PlacementState`. */
    object Place {
        const val IDLE = 0
        const val CHECKING = 1
        const val CONFIRMED = 2
        const val REPLACED = 3
        const val TIMED_OUT = 4

        /** Views the verdict is taken from (`placement_check::VIEWS`). */
        const val VIEWS = 3
    }

    /** States in [H.GYRO_STATE], mirroring `scan_algo::fusion::GyroState`. */
    object Gyro {
        const val ABSENT = 0
        const val CALIBRATING = 1
        const val PLATFORM_MOUNT = 2
        const val FITTED_MOUNT = 3
        /** Not fitted after every round of the calibration's poses: not usable this session. */
        const val UNUSABLE = 4

        fun label(code: Int) = when (code) {
            ABSENT -> "off"
            UNUSABLE -> "not usable"
            CALIBRATING -> "calibrating (turn the phone)"
            PLATFORM_MOUNT -> "calibrated (platform mount)"
            FITTED_MOUNT -> "calibrated (fitted mount)"
            else -> "?"
        }
    }

    /** States in [H.SURFACE_STATE], mirroring `scan_algo::surface_monitor::SurfaceState`. */
    object Surface {
        /** Nothing measured yet: the board is taken as flat. */
        const val UNMEASURED = 0
        /** Collecting views to measure it (again). */
        const val MEASURING = 1
        /** The shape in use matches the latest views. */
        const val VERIFIED = 2
        /** The board was laid down anew and its shape re-measured. */
        const val REPLACED = 3
        /** The calibration's shape, not pinned down by its views: in use, refined by later views. */
        const val APPROXIMATE = 4
    }

    /** Values of [H.LASER_STATE], mirroring `frame_out::laser_state`. */
    object Laser {
        const val OFF = 0
        const val NONE = 1
        const val FOUND = 2
    }

    /** Reasons in [H.SCAN_GATE], mirroring `scan_algo::gate::Reject`. */
    object Gate {
        const val KEPT = 0
        const val POSE_RMS = 1
        const val FEW_CORNERS = 2
        const val AMBIGUOUS = 3
        const val MOVING = 4
        const val SETTLING = 5

        fun label(code: Int) = when (code) {
            KEPT -> "kept"
            POSE_RMS -> "pose fit poor"
            FEW_CORNERS -> "too little of the board"
            AMBIGUOUS -> "pose ambiguous"
            MOVING -> "moving too fast"
            SETTLING -> "settling"
            else -> "?"
        }
    }

    /** Event bits in [H.EVENTS], mirroring `frame_out::ev`. */
    object Ev {
        const val MESSAGES = 1
        const val INTRINSICS_SAVED = 2
        const val PLANE_SAVED = 4
        const val PHOTO_DUE = 8
        /** A saved calibration became the session's (expert "Use saved"). */
        const val CALIBRATION_ADOPTED = 16
        /** The camera calibration's solve was accepted (with [CALIBRATION_ADOPTED], whether or not the file was written). */
        const val CALIBRATION_SOLVED = 64
        /** A calibration view was taken. */
        const val CALIB_CAPTURED = 32
    }

    /** Values of [H.PLANE_ADVICE], mirroring `frame_out::plane_advice`. */
    object PlaneAdvice {
        const val NONE = 0
        /** The last fit was too uncertain: more height and tilt between the lines. */
        const val NEED_TILT = 1
        /** The lines do not lie on one plane: something other than the empty board is in the stripe. */
        const val NOT_FLAT = 2
    }

    /** Values of [H.CALIB_PHASE], mirroring `frame_out::calib_phase`. */
    object CalibPhase {
        const val NONE = 0
        const val NO_BOARD = 1
        const val ALIGNING = 2
        const val HOLDING = 3
        const val CAPTURED = 4
    }

    /** Bits of [H.CALIB_FIT], mirroring `frame_out::calib_fit`. */
    object CalibFit {
        const val AIM = 1
        const val RANGE = 2
        const val TILT = 4
        const val STILL = 8
        const val SHARP = 16
        /** Enough corners are in view to judge their sharpness: without it a missing [SHARP] means too few corners, not blur. */
        const val CORNERS = 32
    }

    /** Target states in the [Layer.CALIB_PLAN] layer, mirroring `frame_out::calib_target`. */
    object CalibTarget {
        const val OPEN = 0
        const val DONE = 1
        const val SKIPPED = 2
        const val CURRENT = 3
    }

    /** Photo keyframe states in [H.PHOTO_STATE], mirroring `frame_out::photo_state`. */
    object Photo {
        const val OFF = 0
        const val WAITING = 1
        const val IN_FLIGHT = 2
        const val HOLD_NO_BOARD = 3
        const val HOLD_POSE_RMS = 4
        const val HOLD_SETTLING = 5
        const val HOLD_MOVING = 6
        const val HOLD_FEW_CORNERS = 7
        const val NO_PHOTOS = 8
    }

    /** Layer kinds, mirroring `frame_out::layer`. */
    object Layer {
        const val CORNERS = 1
        const val GRID = 2
        const val OUTLINE = 3
        const val AXIS_X = 4
        const val AXIS_Y = 5
        const val AXIS_Z = 6
        const val VOLUME = 7
        const val CLOUD = 8
        const val LASER_RAW = 9
        const val LASER_IN = 10
        const val LASER_OUT = 11
        const val LASER_FIT = 12
        /** The calibration target's patch of the board: its four corners. */
        const val CALIB_PATCH = 15
        /** The calibration plan, per target: aimed point as a fraction of the board, [CalibTarget] state, tilt in degrees. */
        const val CALIB_PLAN = 16
    }

    /** Reasons in [H.SCAN_STOP_REASON], mirroring `frame_out::scan_stop`. */
    object ScanStop {
        /** Running, or stopped by the app. */
        const val NONE = 0
        const val CLOUD_FULL = 1
        const val BOARD_MOVED = 2
        /** The stripe on the board left the saved laser plane: the laser moved. */
        const val LASER_MOVED = 3
        /** The board, camera, focus, camera calibration or laser plane changed. */
        const val SETUP_CHANGED = 4
        /** As [SETUP_CHANGED], with no session open: the points were discarded. */
        const val SETUP_DISCARDED = 5
    }

    /** Calibration states in [H.CALIB_STATE], mirroring `calib::CalibState`. */
    object Calib {
        const val IDLE = 0
        const val COLLECTING = 1
        const val SOLVING = 2
        const val SAVED = 3
        const val REJECTED = 4
        /** Stopped with its views kept; Start goes on with them. */
        const val PAUSED = 5

        /** Reasons in [H.CALIB_REJECTION], mirroring `calib::Rejection::code`. */
        const val REJECT_TOO_FEW_VIEWS = 1
        const val REJECT_HIGH_RMS = 2
        const val REJECT_IMPLAUSIBLE = 3
        const val REJECT_FOCAL_UNCERTAIN = 4
        const val REJECT_SOLVER_FAILED = 5
        const val REJECT_SHAPE_UNCERTAIN = 6
        /** The camera changed its picture size while views were held: they were dropped. */
        const val REJECT_SIZE_CHANGED = 7
        /** The gyro is not fitted yet: more tilted poses follow. */
        const val REJECT_GYRO_UNFITTED = 8
        /** The board's shape from the earlier and the later views disagree: it moved or bent, the poses start again. */
        const val REJECT_BOARD_MOVED = 9
        /** Too few sharp corners per view at this distance: the pass is paused with its views kept; [H.CALIB_MAX_SQUARE_MM] names the square size that would do. Start continues anyway. */
        const val REJECT_TOO_FEW_CORNERS = 10
        /** Above this [H.K_SCAN_ERROR_MM] (mm) a saved calibration is approximate: show that the scan's accuracy is reduced. */
        const val MAX_FOCAL_SCAN_ERROR_MM = 0.05
    }
}

/**
 * Lock-free triple buffer: the producer always has a buffer to write, the
 * consumer always reads the newest complete one, neither ever waits or
 * allocates.
 */
class TripleBuffer<T>(make: () -> T) {
    private val buffers = List(3) { make() }
    private val middle = AtomicInteger(1)
    private var back = 0
    private var front = 2

    /** The buffer the producer fills next. */
    fun writeBuffer(): T = buffers[back]

    /** Publish the filled write buffer. */
    fun publish() {
        back = middle.getAndSet(back or DIRTY) and MASK
    }

    /** The newest published buffer, or null before the first publish. */
    fun latest(): T? {
        if (middle.get() and DIRTY != 0) {
            front = middle.getAndSet(front) and MASK
            seen = true
        }
        return if (seen) buffers[front] else null
    }

    private var seen = false

    private companion object {
        const val DIRTY = 4
        const val MASK = 3
    }
}
