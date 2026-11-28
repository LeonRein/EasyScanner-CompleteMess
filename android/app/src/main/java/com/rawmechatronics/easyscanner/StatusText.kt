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
     * Camera, board shape and gyro: what the calibration step still needs, on
     * one line. The counts are the progress bar's: each number shows once.
     */
    fun calibrationChecks(rd: Readiness, motion: MotionCorrection.State): String = checks(
        rd.calibrated to ctx.getString(R.string.check_camera),
        rd.shapeMeasured to ctx.getString(R.string.check_shape),
        rd.gyroReady to gyroCheck(motion),
    )

    /**
     * What the scan's points depend on, on one line (principle P5): the laser
     * calibration, the board's shape and the motion correction. The numbers
     * behind them go to the panel's detail.
     */
    fun scanChecks(rd: Readiness, r: FrameResult?, motion: MotionCorrection.State): String {
        val surface = r?.get(H.SURFACE_STATE)?.toInt()
        // being measured again (the board may have moved): not settled until it is
        val shape = rd.shapeMeasured && surface != FrameResult.Surface.MEASURING
        val corrected = motion != MotionCorrection.State.UNKNOWN && motion != MotionCorrection.State.GYRO_CALIBRATING
        return checks(
            rd.planeReady to ctx.getString(R.string.check_laser),
            shape to ctx.getString(R.string.check_shape),
            corrected to ctx.getString(R.string.check_motion),
        )
    }

    private fun checks(vararg items: Pair<Boolean, String>) =
        items.joinToString("   ") { (done, label) -> "${if (done) "✓" else "○"} $label" }

    private fun gyroCheck(motion: MotionCorrection.State) = ctx.getString(
        when (motion) {
            MotionCorrection.State.BOARD_ONLY, MotionCorrection.State.NONE -> R.string.check_no_gyro
            else -> R.string.check_gyro
        }
    )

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

    /** How well the stripe on the board agrees with the saved laser plane while scanning. */
    fun planeCheck(r: FrameResult, scanOn: Boolean): String? =
        r[H.PLANE_CHECK_MM].takeIf { scanOn && !it.isNaN() }?.let { ctx.getString(R.string.plane_check, "%.1f".format(it)) }

    fun surface(r: FrameResult): String? = when (r[H.SURFACE_STATE].toInt()) {
        FrameResult.Surface.UNMEASURED -> ctx.getString(R.string.surface_flat)
        FrameResult.Surface.MEASURING ->
            ctx.getString(R.string.surface_measuring, r[H.SURFACE_VIEWS].toInt(), r[H.SURFACE_VIEWS_MIN].toInt())
        FrameResult.Surface.VERIFIED, FrameResult.Surface.REPLACED ->
            r[H.SURFACE_PV_MM].takeUnless { it.isNaN() }?.let { ctx.getString(R.string.surface_verified, it) }
        else -> null
    }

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
