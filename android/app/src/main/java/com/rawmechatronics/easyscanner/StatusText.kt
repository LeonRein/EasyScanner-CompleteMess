package com.rawmechatronics.easyscanner

import android.content.Context
import com.rawmechatronics.easyscanner.FrameResult.H
import com.rawmechatronics.easyscanner.FrameResult.Photo
import kotlin.math.abs

/**
 * The live states the result depends on, in the words the panels and the
 * coaching line use (docs/workflow.md, principle P5). Distances are only
 * ever ones measured from the board pose, never derived from the lens
 * focus value, which is not calibrated (principle P7).
 */
class StatusText(private val ctx: Context) {

    /** "Locked", with how high above the board the phone was when it was locked. */
    fun focusLocked(heightMm: Float?): String =
        heightMm?.let { ctx.getString(R.string.focus_locked_at, centimetres(it)) } ?: ctx.getString(R.string.focus_locked)

    /** How far the phone was from the board at the lock, for the hints; null when it was not measured. */
    fun lockDistance(lock: FocusLock?): String? = lock?.heightMm?.let { ctx.getString(R.string.distance_cm, centimetres(it)) }

    /** How high above the board the phone is in [r] (mm), when the board is in view. */
    fun heightMm(r: FrameResult): Float? = r[H.CAM_Z].takeIf { r.flag(H.DETECTED) && !it.isNaN() }?.let { abs(it) }

    /**
     * The calibration's result once the solve is accepted (docs/workflow.md
     * 4.3, Screen): camera, board shape and gyro, decided by the one solve,
     * then the results in words. During the pass only the pose's own checks
     * show, so this is never a progress of its own.
     */
    fun calibrationResult(rd: Readiness, r: FrameResult?, motion: MotionCorrection.State): String = listOfNotNull(
        // an approximate camera is never ticked as a full one (4.3, Exit 1)
        checks(
            *listOfNotNull(
                (rd.calibrated to ctx.getString(R.string.check_camera)).takeIf { cameraApproximate(r) == null },
                rd.shapeMeasured to ctx.getString(R.string.check_shape),
                rd.gyroReady to ctx.getString(R.string.check_gyro),
            ).toTypedArray(),
        ),
        cameraApproximate(r),
        listOfNotNull(shape(r), ctx.getString(R.string.gyro_not_usable).takeIf { gyroUnusable(motion) })
            .joinToString(" · ")
            .ifEmpty { null },
    ).joinToString("\n")

    /**
     * The calibration in use when it costs accuracy (docs/workflow.md 4.3,
     * Exit 1): how much it adds to a scan's error, in words; null when it
     * is a full one or there is none. Shown wherever a result depends on it
     * (Calibrate, Laser, Scan, Saved), so no scan reads as full accuracy.
     */
    fun cameraApproximate(r: FrameResult?): String? =
        r?.get(H.K_SCAN_ERROR_MM)?.takeIf { it.isFinite() && it > APPROXIMATE_MM }?.let { ctx.getString(R.string.camera_approximate, it) }

    /**
     * The board's shape in words (principle P5), the same in Calibrate,
     * Laser and Scan: measured, with how far it bends, or approximate; null
     * while no shape is in use.
     */
    fun shape(r: FrameResult?): String? = when (r?.get(H.SURFACE_STATE)?.toInt()) {
        FrameResult.Surface.VERIFIED, FrameResult.Surface.REPLACED ->
            r[H.SURFACE_PV_MM].takeUnless { it.isNaN() }?.let { ctx.getString(R.string.shape_measured_bend, it) }
                ?: ctx.getString(R.string.shape_measured)
        FrameResult.Surface.APPROXIMATE -> ctx.getString(R.string.check_shape_approximate)
        else -> null
    }

    /**
     * What the scan's points depend on, on one line (principle P5): the laser
     * calibration, the board's shape and the motion correction; below it the
     * board's shape in words. The numbers behind them go to the panel's detail.
     */
    fun scanChecks(rd: Readiness, r: FrameResult?, motion: MotionCorrection.State): String {
        val surface = r?.get(H.SURFACE_STATE)?.toInt()
        // being measured again (the board may have moved): not settled until it is
        val shape = rd.shapeMeasured && surface != FrameResult.Surface.MEASURING
        val corrected = motion != MotionCorrection.State.UNKNOWN && motion != MotionCorrection.State.GYRO_CALIBRATING
        return listOfNotNull(
            checks(
                rd.planeReady to ctx.getString(R.string.check_laser),
                shape to ctx.getString(R.string.check_shape),
                corrected to ctx.getString(R.string.check_motion),
            ),
            cameraApproximate(r),
            shape(r),
        ).joinToString("\n")
    }

    /** What the board pose's accuracy rests on, in words: an approximate camera, then the board's shape. */
    fun accuracy(r: FrameResult?): String? = listOfNotNull(cameraApproximate(r), shape(r)).joinToString("\n").ifEmpty { null }

    companion object {
        /** A calibration adding more than this to a scan's error (mm) is approximate (4.3, Exit 1). */
        const val APPROXIMATE_MM = 0.05f
    }

    private fun checks(vararg items: Pair<Boolean, String>) =
        items.joinToString("   ") { (done, label) -> "${if (done) "✓" else "○"} $label" }

    private fun gyroUnusable(motion: MotionCorrection.State) =
        motion == MotionCorrection.State.BOARD_ONLY || motion == MotionCorrection.State.NONE

    /** What the gyro and the rolling-shutter correction do, in one line; null until the board was seen. */
    fun motion(state: MotionCorrection.State): String? = when (state) {
        MotionCorrection.State.UNKNOWN -> null
        MotionCorrection.State.GYRO_CALIBRATING -> ctx.getString(R.string.motion_gyro_calibrating)
        MotionCorrection.State.FULL -> ctx.getString(R.string.motion_full)
        MotionCorrection.State.GYRO_ONLY -> ctx.getString(R.string.motion_gyro_only)
        MotionCorrection.State.BOARD_ONLY -> ctx.getString(R.string.motion_board_only)
        MotionCorrection.State.NONE -> ctx.getString(R.string.motion_none)
    }

    /** While the gyro calibrates, the small turn that completes it. */
    fun motionNotice(state: MotionCorrection.State): Notice? =
        if (state == MotionCorrection.State.GYRO_CALIBRATING) Notice(ctx.getString(R.string.motion_turn_phone), Notice.Level.INFO) else null

    /** The board was laid down anew and re-measured: say why the numbers changed. */
    fun surfaceNotice(r: FrameResult): Notice? =
        if (r[H.SURFACE_STATE].toInt() == FrameResult.Surface.REPLACED) Notice(ctx.getString(R.string.surface_replaced), Notice.Level.INFO) else null

    /** The photo keyframe state as the scanning user needs it. */
    fun photoState(state: Int): String = ctx.getString(
        when (state) {
            Photo.IN_FLIGHT -> R.string.photo_taking
            Photo.HOLD_NO_BOARD, Photo.HOLD_FEW_CORNERS -> R.string.photo_hold_board
            Photo.HOLD_POSE_RMS, Photo.HOLD_SETTLING, Photo.HOLD_MOVING -> R.string.photo_hold_steady
            else -> R.string.photo_waiting
        }
    )

    fun points(n: Float) = when {
        n.isNaN() -> "0"
        n >= 1e6f -> "%.1f M".format(n / 1e6f)
        n >= 1e3f -> "%.0f k".format(n / 1e3f)
        else -> n.toInt().toString()
    }

    private fun centimetres(mm: Float) = (mm / 10f).let { "%.0f".format(it) }
}
