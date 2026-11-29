package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.CalibFit
import com.rawmechatronics.easyscanner.FrameResult.CalibPhase
import com.rawmechatronics.easyscanner.FrameResult.H
import kotlin.math.ceil

/**
 * The guided camera calibration as the core reports it
 * (`calib::LiveCalibrator` and `calib_guide::Guide`), read from one frame's
 * header: where it stands, the target on screen and how the phone stands
 * against it.
 */
data class CalibrationStatus(
    /** A [Calib] state. */
    val state: Int,
    /** Views taken. */
    val count: Int,
    /** Targets in the plan, including those added after a rejection. */
    val targets: Int,
    /** The target on screen (0-based), null when none. */
    val targetIndex: Int? = null,
    /** Bits of the targets taken and skipped, in plan order. */
    val doneMask: Int = 0,
    val skippedMask: Int = 0,
    /** The current target's tilt (degrees, 0 square-on) and the side of the phone it lowers (frame axes, degrees). */
    val tiltDeg: Float = 0f,
    val towardDeg: Float = 0f,
    /** This frame's [CalibPhase]. */
    val phase: Int = CalibPhase.NONE,
    /** [CalibFit] bits. */
    val fit: Int = 0,
    /** The hold's progress, 0–1. */
    val hold: Float = 0f,
    /** −1 too close, 0 right, 1 too far. */
    val rangeHint: Int = 0,
    /** A [Calib] reason when the calibration stopped on a rejection, else 0. */
    val rejection: Int = 0,
    /** A [Calib] reason when targets were added after a rejection, else 0. */
    val retryReason: Int = 0,
    /** The last rejection stopped the calibration: only a fresh start helps. */
    val exhausted: Boolean = false,
    /** A view has set the distance every pose is held at. */
    val distanceSet: Boolean = false,
    /** Poses still needed, from the last solve's estimate; null before it. */
    val morePoses: Int? = null,
    /** The largest square (mm) that works at this distance, when the core worked it out. */
    val maxSquareMm: Float? = null,
) {
    val collecting get() = state == Calib.COLLECTING

    /** Views are held for a solve to come: the frame size must not change. */
    val holdsViews get() = count > 0 && state in listOf(Calib.COLLECTING, Calib.SOLVING, Calib.PAUSED)

    /** The target on screen is the first one taken: its distance sets every other's. */
    val firstTarget get() = targetIndex != null && !distanceSet

    val squareOn get() = tiltDeg < 1f

    fun fits(bit: Int) = fit and bit != 0

    /**
     * The pose's three checks, the one state that both the panel's ticks and
     * the overlay's rings show (docs/workflow.md 4.3, Screen): neither turns
     * green without the other. The first pose takes any distance the board
     * is sharp at, so there a blurred board is a distance that does not fit,
     * as its notice says ([CameraCalibrationPanel.notice]).
     */
    val poseChecks get() = PoseChecks(
        square = fits(CalibFit.AIM),
        distance = fits(CalibFit.RANGE) && !(firstTarget && blurred),
        tilt = fits(CalibFit.TILT),
    )

    /** Everything fits, but fewer corners are in view than a view needs (`T-3-few-corners`): not blur. */
    val fewCorners get() = phase == CalibPhase.HOLDING && !fits(CalibFit.CORNERS)

    /** Everything fits, enough corners are in view, but they are not sharp enough (`T-3-blurred`). */
    val blurred get() = phase == CalibPhase.HOLDING && fits(CalibFit.CORNERS) && !fits(CalibFit.SHARP)

    /** The step stopped because the squares are too big for this distance (`T-3-too-few-corners`). */
    val squaresTooBig get() = state == Calib.PAUSED && retryReason == Calib.REJECT_TOO_FEW_CORNERS

    /** Targets done (taken or skipped). */
    val finished get() = Integer.bitCount(doneMask) + Integer.bitCount(skippedMask)

    /** What the main button does now. */
    val action: Action
        get() = when (state) {
            Calib.COLLECTING -> Action.PAUSE
            Calib.SOLVING -> Action.WAIT
            Calib.PAUSED -> Action.RESUME
            Calib.REJECTED -> Action.START_OVER
            Calib.SAVED -> Action.START_AGAIN
            else -> Action.START
        }

    /** The main button's choices; every one but [WAIT] sends a command. */
    enum class Action { START, PAUSE, WAIT, RESUME, START_OVER, START_AGAIN }

    /** Whether the target's square, distance and tilt fit now; see [poseChecks]. */
    data class PoseChecks(val square: Boolean, val distance: Boolean, val tilt: Boolean) {
        val all get() = square && distance && tilt
    }

    companion object {
        fun of(r: FrameResult): CalibrationStatus {
            fun int(slot: Int) = r[slot].let { if (it.isNaN()) 0 else it.toInt() }
            return CalibrationStatus(
                state = int(H.CALIB_STATE),
                count = int(H.CALIB_COUNT),
                targets = int(H.CALIB_TARGET),
                targetIndex = r[H.CALIB_TARGET_INDEX].takeUnless { it.isNaN() }?.toInt(),
                doneMask = int(H.CALIB_DONE_MASK),
                skippedMask = int(H.CALIB_SKIPPED_MASK),
                tiltDeg = r[H.CALIB_TILT_DEG].takeUnless { it.isNaN() } ?: 0f,
                towardDeg = r[H.CALIB_TILT_TOWARD_DEG].takeUnless { it.isNaN() } ?: 0f,
                phase = int(H.CALIB_PHASE),
                fit = int(H.CALIB_FIT),
                hold = r[H.CALIB_HOLD].takeUnless { it.isNaN() } ?: 0f,
                rangeHint = int(H.CALIB_RANGE_HINT),
                rejection = int(H.CALIB_REJECTION),
                retryReason = int(H.CALIB_RETRY_REASON),
                exhausted = r.flag(H.CALIB_EXHAUSTED),
                distanceSet = !r[H.CALIB_RANGE_MM].isNaN(),
                morePoses = r[H.CALIB_MORE_POSES].takeIf { it.isFinite() && it >= 0f }?.let { ceil(it).toInt() },
                maxSquareMm = r[H.CALIB_MAX_SQUARE_MM].takeIf { it.isFinite() && it > 0f },
            )
        }
    }
}
