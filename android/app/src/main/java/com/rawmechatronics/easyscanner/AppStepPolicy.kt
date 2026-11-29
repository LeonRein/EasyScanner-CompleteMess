package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.FrameResult.Calib

/**
 * One column of the step × component matrix (docs/workflow.md, section 9):
 * a guided step together with its sub-state.
 */
enum class FlowState {
    BOARD,
    FOCUS,
    CALIBRATE_IDLE,
    CALIBRATE_COLLECTING,
    CALIBRATE_SOLVING,
    LASER_IDLE,
    LASER_COLLECTING,
    SCAN_PLACE,
    SCAN_RUNNING,
    SCAN_PAUSED,
    SAVED,
    ;

    companion object {
        /**
         * The column for [step], with the sub-state the core and the app
         * report: [calibState] a [Calib] state, [planeActive] the plane
         * collector, [sessionOpen] a scan session, [scanOn] a running scan.
         */
        fun of(step: Step, calibState: Int, planeActive: Boolean, sessionOpen: Boolean, scanOn: Boolean): FlowState =
            when (step) {
                Step.BOARD -> BOARD
                Step.FOCUS -> FOCUS
                Step.CALIBRATE -> when (calibState) {
                    Calib.COLLECTING -> CALIBRATE_COLLECTING
                    Calib.SOLVING -> CALIBRATE_SOLVING
                    else -> CALIBRATE_IDLE
                }
                Step.LASER -> if (planeActive) LASER_COLLECTING else LASER_IDLE
                Step.SCAN -> when {
                    scanOn -> SCAN_RUNNING
                    sessionOpen -> SCAN_PAUSED
                    else -> SCAN_PLACE
                }
                Step.DONE -> SAVED
            }
    }
}

/** How the camera exposes a frame (matrix row `exposure`). */
sealed interface ExposurePlan {
    /** The camera's own auto exposure. */
    data object Auto : ExposurePlan

    /** Auto exposure whose exposure time never exceeds [maxNs]; the ISO rises instead. */
    data class Capped(val maxNs: Long) : ExposurePlan

    /**
     * Metered once by auto exposure capped at [maxNs], then held: exposure
     * time and ISO stay as metered for the whole step, so the laser line's
     * brightness does not drift when the line or a dark object comes into
     * view (Leon's decision, 2026-11-29).
     */
    data class Locked(val maxNs: Long) : ExposurePlan

    /** Exposure time and ISO as Settings give them (expert mode only). */
    data class Manual(val exposureNs: Long, val iso: Int) : ExposurePlan
}

/** Whether the analysis frame size may change (matrix row `frame_size`). */
enum class FrameSizeRule { ALLOWED, LOCKED }

/** The lens mode (matrix row `af_mode`). */
enum class AfRule {
    /** Continuous autofocus, until the user locks the lens. */
    CONTINUOUS,

    /** The lens is held where the user locked it. */
    LOCKED,
}

/** What the app itself runs and draws in one [FlowState]: the rows of section 9 marked *(app)*. */
data class AppComponents(
    val afMode: AfRule,
    val exposure: ExposurePlan,
    val frameSize: FrameSizeRule,
    /** The still stream for photo keyframes; only with photos on. */
    val stills: Boolean,
    val gyroSensor: Boolean,
    val calibTarget: Boolean,
    /** The calibration target is drawn but no longer follows the frames (the solve runs). */
    val calibTargetFrozen: Boolean,
    val coachLine: Boolean,
)

/**
 * The app's rows of the step × component matrix (docs/workflow.md,
 * section 9). The core decides its own rows from `Cmd.STEP`; this decides
 * the app's from the same step, so the two cannot disagree. Pure logic, no
 * Android calls: the matrix test checks every cell against the document.
 *
 * Expert mode is outside the matrix (section 8): there [expert] answers,
 * from what the tools hold rather than from a step.
 */
class AppStepPolicy {
    /**
     * The app's components in [state]; [photosOn]: photo keyframes are on
     * for scans, [holdsMeasurements]: the session holds calibration views,
     * a calibration or a laser plane.
     */
    fun components(state: FlowState, photosOn: Boolean, holdsMeasurements: Boolean): AppComponents {
        val calibrating = state in CALIBRATE
        val laserOrScan = state in LASER_AND_SCAN
        return AppComponents(
            afMode = if (state == FlowState.BOARD || state == FlowState.FOCUS) AfRule.CONTINUOUS else AfRule.LOCKED,
            exposure = when {
                calibrating -> CALIBRATION_EXPOSURE
                laserOrScan -> SHORT_EXPOSURE
                else -> ExposurePlan.Auto
            },
            frameSize = frameSize(state, holdsMeasurements),
            stills = state == FlowState.SCAN_RUNNING && photosOn,
            gyroSensor = calibrating || laserOrScan,
            calibTarget = state == FlowState.CALIBRATE_COLLECTING || state == FlowState.CALIBRATE_SOLVING,
            calibTargetFrozen = state == FlowState.CALIBRATE_SOLVING,
            coachLine = state in COACHED,
        )
    }

    /**
     * The frame size in [state]. It is locked from the first calibration
     * view for as long as the session holds anything measured at it
     * ([holdsMeasurements]), in every step: intrinsics, shape views, laser
     * lines and scan points are all measured at that one size. Only the
     * events that drop all of it (another board, focus or camera) unlock it.
     */
    private fun frameSize(state: FlowState, holdsMeasurements: Boolean): FrameSizeRule = when {
        holdsMeasurements -> FrameSizeRule.LOCKED
        state in ALWAYS_LOCKED -> FrameSizeRule.LOCKED
        else -> FrameSizeRule.ALLOWED
    }

    /**
     * Expert mode: the frame size holds while the calibration holds views
     * or a photo session is open (its stills share one K); the exposure is
     * the one in Settings.
     */
    fun expert(viewsHeld: Boolean, photoSessionOpen: Boolean, settingsExposure: ExposurePlan) = AppComponents(
        afMode = AfRule.CONTINUOUS,
        exposure = settingsExposure,
        frameSize = if (viewsHeld || photoSessionOpen) FrameSizeRule.LOCKED else FrameSizeRule.ALLOWED,
        stills = photoSessionOpen,
        gyroSensor = true,
        calibTarget = true,
        calibTargetFrozen = false,
        coachLine = true,
    )

    companion object {
        /** `AUTO ≤ 8 ms` while calibrating: corners blur less under hand motion. */
        val CALIBRATION_EXPOSURE = ExposurePlan.Capped(8_000_000L)

        /** `SHORT` in the laser and scan steps: metered at most 4 ms long at the step's start, then held. */
        val SHORT_EXPOSURE = ExposurePlan.Locked(4_000_000L)

        private val CALIBRATE = setOf(FlowState.CALIBRATE_IDLE, FlowState.CALIBRATE_COLLECTING, FlowState.CALIBRATE_SOLVING)
        private val LASER_AND_SCAN = setOf(
            FlowState.LASER_IDLE, FlowState.LASER_COLLECTING,
            FlowState.SCAN_PLACE, FlowState.SCAN_RUNNING, FlowState.SCAN_PAUSED,
        )
        private val COACHED = setOf(FlowState.LASER_IDLE, FlowState.LASER_COLLECTING, FlowState.SCAN_PLACE, FlowState.SCAN_RUNNING)

        /** From the first view on, every later step works at the locked size. */
        private val ALWAYS_LOCKED = setOf(FlowState.CALIBRATE_COLLECTING, FlowState.CALIBRATE_SOLVING) + LASER_AND_SCAN
    }
}
