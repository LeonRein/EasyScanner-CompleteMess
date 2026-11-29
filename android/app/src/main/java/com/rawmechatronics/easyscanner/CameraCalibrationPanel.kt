package com.rawmechatronics.easyscanner

import android.content.Context
import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.CalibFit
import com.rawmechatronics.easyscanner.FrameResult.CalibPhase
import kotlin.math.floor
import kotlin.math.roundToInt

/**
 * The camera calibration's part of the bottom panel, the same in the guided
 * step and in expert mode.
 *
 * The screen shows one target at a time (the ring for the blue square, the
 * ring for the tilt ball). The panel says in words what that target asks,
 * one sentence that stays the same until the target is taken, which of the
 * three things fit, and the one problem that keeps the view from being
 * taken. [StableLine] in [PanelView] keeps that notice readable.
 */
class CameraCalibrationPanel(private val ctx: Context) {

    /** How the frames are turned onto the screen, for naming the phone's sides. */
    var sensorOrientation = 90

    /** What the current target asks, in one sentence that only changes with the target. */
    fun instruction(s: CalibrationStatus): String? = when {
        s.state == Calib.SOLVING -> ctx.getString(R.string.instr_calibrate_solving)
        // what now; why is the notice, the highest of them (workflow 4.3, Screen)
        s.state == Calib.REJECTED -> ctx.getString(R.string.calib_start_over)
        // stopped on the squares' size: the reason, with what to do (T-3-too-few-corners)
        s.squaresTooBig -> s.maxSquareMm?.let { ctx.getString(R.string.calib_squares_too_big, floor(it).toInt()) }
            ?: ctx.getString(R.string.calib_squares_too_big_any)
        s.state == Calib.PAUSED && s.targetIndex != null -> ctx.getString(R.string.instr_calibrate_paused, s.targetIndex + 1)
        s.state != Calib.COLLECTING || s.targetIndex == null -> null
        s.firstTarget -> ctx.getString(R.string.calib_instr_first)
        s.squareOn -> ctx.getString(R.string.calib_instr_flat)
        else -> ctx.getString(R.string.calib_instr_tilt, sideName(PhoneSide.of(s.towardDeg, sensorOrientation)), s.tiltDeg.roundToInt())
    }

    fun progress(s: CalibrationStatus): Progress? = when (s.state) {
        Calib.SOLVING -> Progress(null, ctx.getString(R.string.camera_solving))
        Calib.SAVED -> Progress(1f, ctx.getString(R.string.camera_saved))
        // a failed calibration starts over: no count of poses it no longer has
        Calib.IDLE, Calib.REJECTED -> null
        else -> if (s.targets > 0) {
            val pose = (s.targetIndex ?: s.targets - 1) + 1
            val skipped = Integer.bitCount(s.skippedMask)
            val more = s.morePoses?.takeIf { it > 0 }
            val res = ctx.resources
            // after a solve its estimate of what is left, not the plan's growing total (4.3, Solve)
            val label = when {
                more != null && skipped > 0 -> res.getQuantityString(R.plurals.calib_progress_more_skipped, more, pose, more, skipped)
                more != null -> res.getQuantityString(R.plurals.calib_progress_more, more, pose, more)
                skipped > 0 -> ctx.getString(R.string.calib_progress_skipped, pose, s.targets, skipped)
                else -> ctx.getString(R.string.calib_progress, pose, s.targets)
            }
            Progress.of(s.finished, s.targets, label)
        } else null
    }

    /**
     * Which of the target's three asks fit now, always the same three words
     * in the same places, shown with the progress; a distance that does not
     * fit says which way. Each tick is the same state as its drawing in
     * [CalibrationOverlay] (workflow 4.3, Screen): the square's ring and the
     * tilt ball's ring turn green exactly when their tick shows.
     */
    fun status(s: CalibrationStatus): String? {
        if (!s.collecting || s.targetIndex == null) return null
        val checks = s.poseChecks
        val distance = when {
            checks.distance || s.rangeHint == 0 -> R.string.calib_check_distance
            s.rangeHint > 0 -> R.string.calib_check_closer
            else -> R.string.calib_check_farther
        }
        return listOf(
            checks.square to R.string.calib_check_square,
            checks.distance to distance,
            checks.tilt to R.string.calib_check_tilt,
        ).joinToString("   ") { (ok, label) -> ctx.getString(if (ok) R.string.calib_check_ok else R.string.calib_check_todo, ctx.getString(label)) }
    }

    /**
     * Why the solve failed, or the one thing that keeps the view from being
     * taken, if any, by [Rank]; [PanelView] holds it steady.
     * [lensMoving]: the lens does not report stationary at its lock, so no view is taken.
     * [boardBlurred]: the board chip says the board is blurred ([BoardStatus.Kind.BLURRED]),
     * so a lost board is said as motion blur, not as a board out of view.
     */
    fun notice(s: CalibrationStatus, lensMoving: Boolean = false, boardBlurred: Boolean = false): Notice? = when {
        s.state == Calib.REJECTED -> Notice(rejectionText(s.rejection), Notice.Level.WARNING, Rank.FAILED)
        !s.collecting -> null
        // the board is there but blurred by motion: the same as the chip says ([BoardStatus.kindOf])
        s.phase == CalibPhase.NO_BOARD && boardBlurred -> Notice(ctx.getString(R.string.calib_board_blurred), Notice.Level.INFO, Rank.NO_BOARD)
        s.phase == CalibPhase.NO_BOARD -> Notice(ctx.getString(R.string.calib_no_board), Notice.Level.WARNING, Rank.NO_BOARD)
        // not blur: the corners a view needs are not in the picture (T-3-few-corners)
        s.fewCorners -> Notice(ctx.getString(R.string.calib_few_corners), Notice.Level.WARNING, Rank.FEW_CORNERS)
        lensMoving -> Notice(ctx.getString(R.string.calib_lens_settling), Notice.Level.INFO, Rank.LENS_SETTLING)
        // at the first pose the distance is what is wrong (its check says so);
        // later ones keep its distance, so it is not
        s.blurred -> Notice(
            ctx.getString(if (s.firstTarget) R.string.calib_blurred_first else R.string.calib_blurred),
            Notice.Level.WARNING,
            Rank.BLURRED,
        )
        s.phase == CalibPhase.HOLDING && !s.fits(CalibFit.STILL) -> Notice(ctx.getString(R.string.calib_hold_still), Notice.Level.INFO, Rank.HOLD_STILL)
        // the views were dropped: the poses start again, no "more poses follow"
        s.retryReason == Calib.REJECT_SIZE_CHANGED || s.retryReason == Calib.REJECT_BOARD_MOVED -> Notice(rejectionText(s.retryReason), Notice.Level.INFO, Rank.MORE_POSES)
        s.retryReason != 0 -> Notice(ctx.getString(R.string.calib_more_poses, rejectionText(s.retryReason)), Notice.Level.INFO, Rank.MORE_POSES)
        else -> null
    }

    fun primary(s: CalibrationStatus, send: (Cmd) -> Unit): PanelAction {
        val (label, icon) = when (s.action) {
            CalibrationStatus.Action.START -> R.string.act_start to R.drawable.ic_play_arrow
            CalibrationStatus.Action.PAUSE -> R.string.act_pause to R.drawable.ic_pause
            CalibrationStatus.Action.WAIT -> R.string.act_solving to R.drawable.ic_pause
            CalibrationStatus.Action.RESUME -> R.string.act_resume to R.drawable.ic_play_arrow
            CalibrationStatus.Action.START_OVER -> R.string.act_start_over to R.drawable.ic_play_arrow
            CalibrationStatus.Action.START_AGAIN -> R.string.act_calibrate_again to R.drawable.ic_play_arrow
        }
        return PanelAction(ctx.getString(label), enabled = s.action != CalibrationStatus.Action.WAIT, icon = icon) {
            send(if (s.action == CalibrationStatus.Action.PAUSE) Cmd.CALIB_STOP else Cmd.CALIB_START)
        }
    }

    /** Going on without the current target, for a pose the user cannot reach. */
    fun skip(s: CalibrationStatus, send: (Cmd) -> Unit): PanelAction? =
        if (s.collecting && s.targetIndex != null) PanelAction(ctx.getString(R.string.act_skip_pose)) { send(Cmd.CALIB_SKIP) } else null

    /** Starting over by hand, offered while there are views to drop. */
    fun reset(s: CalibrationStatus, send: (Cmd) -> Unit): PanelAction? =
        if (s.finished > 0 && s.state != Calib.SOLVING) {
            PanelAction(ctx.getString(R.string.act_start_over)) { send(Cmd.CALIB_RESET) }
        } else null

    private fun rejectionText(code: Int): String = ctx.getString(
        when (code) {
            Calib.REJECT_TOO_FEW_VIEWS -> R.string.camera_rejected_few_views
            Calib.REJECT_HIGH_RMS -> R.string.camera_rejected_rms
            Calib.REJECT_IMPLAUSIBLE -> R.string.camera_rejected_implausible
            Calib.REJECT_FOCAL_UNCERTAIN -> R.string.camera_rejected_focal
            Calib.REJECT_SHAPE_UNCERTAIN -> R.string.camera_rejected_shape
            Calib.REJECT_SIZE_CHANGED -> R.string.camera_rejected_size
            Calib.REJECT_GYRO_UNFITTED -> R.string.camera_rejected_gyro
            Calib.REJECT_BOARD_MOVED -> R.string.camera_rejected_board_moved
            else -> R.string.camera_rejected_failed
        }
    )

    private fun sideName(side: PhoneSide) = ctx.getString(
        when (side) {
            PhoneSide.TOP -> R.string.side_top
            PhoneSide.BOTTOM -> R.string.side_bottom
            PhoneSide.LEFT -> R.string.side_left
            PhoneSide.RIGHT -> R.string.side_right
            PhoneSide.TOP_LEFT -> R.string.side_top_left
            PhoneSide.TOP_RIGHT -> R.string.side_top_right
            PhoneSide.BOTTOM_LEFT -> R.string.side_bottom_left
            PhoneSide.BOTTOM_RIGHT -> R.string.side_bottom_right
        }
    )

    /**
     * The notices' precedence (docs/workflow.md 4.3, Screen), highest first:
     * a higher one replaces a lower one at once, any other is read first.
     */
    object Rank {
        const val FAILED = 7
        const val NO_BOARD = 6
        const val FEW_CORNERS = 5
        const val LENS_SETTLING = 4
        const val BLURRED = 3
        const val HOLD_STILL = 2
        const val MORE_POSES = 1
    }
}
