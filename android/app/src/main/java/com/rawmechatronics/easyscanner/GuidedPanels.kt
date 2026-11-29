package com.rawmechatronics.easyscanner

import android.content.Context
import android.net.Uri
import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.H
import com.rawmechatronics.easyscanner.FrameResult.Photo
import com.rawmechatronics.easyscanner.FrameResult.Place
import com.rawmechatronics.easyscanner.FrameResult.PlaneAdvice
import com.rawmechatronics.easyscanner.FrameResult.ScanStop
import java.text.DecimalFormat

/** The lens as the camera reports it. */
data class LensState(
    /** The lens position of the last frame (diopters), null before the first. */
    val diopters: Float?,
    /**
     * On autofocus: it settled there. Held: the lens reports stationary at
     * the held value (`T-2-settled`), so it counts as locked.
     */
    val settled: Boolean,
    /** The camera's request holds the lens at a value (Settings › manual focus, or the Focus step). */
    val locked: Boolean,
    /** The camera can hold its lens at a value at all. */
    val lockable: Boolean = true,
)

/** What the Saved step reports about the last finished scan. */
data class SavedResult(
    val note: String,
    val detail: String? = null,
    /** The copied scan.ply, to share; null while copying or when it failed. */
    val scanUri: Uri? = null,
)

/** Everything a guided step's panel shows at one moment: the latest frame and the app's own state. */
data class GuidedScreen(
    val step: Step,
    /** The latest frame result, null before the first one. */
    val frame: FrameResult?,
    val settings: AppSettings,
    val readiness: Readiness,
    val lens: LensState,
    /** The focus the user locked in this session. */
    val focusLock: FocusLock?,
    /** The lens is locked outside the Focus step: offer to keep that lock. */
    val lockToKeep: Boolean,
    val motion: MotionCorrection.State,
    val planeActive: Boolean,
    val scanOn: Boolean,
    /** A scan session is open (started, maybe paused). */
    val sessionOpen: Boolean,
    /** Finish was pressed and the scan is being written. */
    val finishing: Boolean = false,
    /** Why the open session's cloud could not be written (a failed Finish keeps the session open), null when it was. */
    val saveError: String? = null,
    /** Why the core ended the last scan by itself, until the next one starts. */
    val endedReason: String? = null,
    /** The camera calibration's own account, when it stopped for a reason the user did not give. */
    val calibStopped: String?,
    /** The last process ended while a step after the board was on screen (`L-process-killed`). */
    val restarted: Boolean = false,
    /** Start was tapped in step 3 and the frame size for the scan is being chosen first. */
    val choosingSize: Boolean = false,
    val result: SavedResult,
)

/** What the guided panels' buttons do; implemented by the scanner screen. */
interface GuidedActions {
    /** Open [step] from a button of another step (the step list rules apply). */
    fun openStep(step: Step)
    fun confirmBoard()
    fun chooseBoard()

    /** Lock the lens where it is now; the frame tells how high above the board the phone is. */
    fun lockFocus(diopters: Float)
    fun keepFocusLock()

    /** Back to autofocus; asks first when measurements of this session are lost by it. */
    fun unlockFocus()
    fun calibration(cmd: Cmd)
    fun togglePlane()
    fun forcePlane()
    fun toggleScan()
    fun finishScan()
    fun discardScan()
    fun snapPhoto()
    fun newScan()
    fun sharePly(uri: Uri)

    /** The step on screen is done (it was opened again): on to the first step still open. */
    fun next()
}

/**
 * The bottom panel of every guided step (docs/workflow.md, section 3), as
 * [PanelContent] built from a [GuidedScreen]. Pure presentation: every
 * decision about which step is on screen is made by [Wizard] and
 * [SessionProgress]; this only turns their state and the latest frame into
 * words and buttons. The essential lines (instruction, progress, status,
 * notice) are kept short, so they fit without scrolling (principle P6).
 */
class GuidedPanels(private val ctx: Context, private val actions: GuidedActions) {

    private val calib = CameraCalibrationPanel(ctx)

    /** How the camera's frames are turned onto the screen, for naming the phone's sides. */
    var sensorOrientation by calib::sensorOrientation
    private val text = StatusText(ctx)

    fun content(s: GuidedScreen): PanelContent {
        val position = STEPS.indexOf(if (s.step == Step.DONE) Step.SCAN else s.step)
        val label = if (s.step == Step.DONE) null else ctx.getString(R.string.step_position, position + 1, STEPS.size)
        return when (s.step) {
            Step.BOARD -> board(s)
            Step.FOCUS -> focus(s)
            Step.CALIBRATE -> calibrate(s)
            Step.LASER -> laser(s)
            Step.SCAN -> scan(s)
            Step.DONE -> done(s)
        }.copy(stepLabel = label)
    }

    private fun GuidedScreen.f(slot: Int) = frame?.get(slot) ?: Float.NaN

    /** On to the first step still open: offered by a step that is done, when it was opened again. */
    private fun next() = PanelAction(ctx.getString(R.string.act_next), icon = R.drawable.ic_check) { actions.next() }

    private fun board(s: GuidedScreen): PanelContent {
        val seen = s.frame?.flag(H.DETECTED) == true
        val mismatch = !seen && s.f(H.N_MARKERS) >= MISMATCH_MARKERS
        // found, yet markers beyond its rows: the print is a larger board
        val larger = s.f(H.FOREIGN_MARKERS) >= FOREIGN_MARKERS
        val tooLittle = seen && s.f(H.N_CORNERS) < MIN_BOARD_CORNERS
        // a lock from Settings can blur the board out of reach of this step: say so, with the way out
        val lockedBlind = !seen && s.lens.locked
        val openFocus = PanelAction(ctx.getString(R.string.act_open_focus)) { actions.openStep(Step.FOCUS) }
        val otherBoard = PanelAction(ctx.getString(R.string.act_board_change)) { actions.chooseBoard() }
        val notice = when {
            mismatch -> Notice(ctx.getString(R.string.board_mismatch), Notice.Level.WARNING)
            larger -> Notice(ctx.getString(R.string.board_larger), Notice.Level.WARNING)
            lockedBlind -> Notice(ctx.getString(R.string.board_focus_locked), Notice.Level.WARNING)
            // found, but too little of it to trust: say why the button waits
            tooLittle -> Notice(ctx.getString(R.string.board_too_little), Notice.Level.INFO)
            // why the flow starts over, until the board is confirmed
            s.restarted -> Notice(ctx.getString(R.string.restarted_note), Notice.Level.INFO)
            else -> null
        }
        return PanelContent(
            title = ctx.getString(R.string.title_board),
            instruction = ctx.getString(R.string.instr_board),
            help = ctx.getString(R.string.help_board),
            // a notice says what is wrong with the board in view: the seen/not seen line would only repeat it
            status = listOfNotNull(
                ctx.getString(R.string.board_detail, boardName(s.settings.board)),
                ctx.getString(if (seen) R.string.board_seen else R.string.board_not_seen).takeIf { notice == null },
            ).joinToString("\n"),
            notice = notice,
            primary = PanelAction(
                ctx.getString(R.string.act_board_ok),
                // never confirm a board the markers say is another one
                enabled = seen && !larger && !tooLittle,
                icon = R.drawable.ic_check,
            ) { actions.confirmBoard() },
            // the way out of a blurred board is the focus; the board choice moves aside then
            secondary = if (lockedBlind) openFocus else otherBoard,
            overflow = listOfNotNull(otherBoard.takeIf { lockedBlind }),
        )
    }

    private fun focus(s: GuidedScreen): PanelContent {
        val lens = s.lens
        val title = ctx.getString(R.string.title_focus)
        val help = ctx.getString(R.string.help_focus)
        if (!lens.lockable) {
            return PanelContent(title = title, instruction = ctx.getString(R.string.instr_focus_fixed), help = help, primary = next())
        }
        // the lens state is the step's essential line: its own line, never squeezed beside a bar
        val state = when {
            lens.locked && !lens.settled -> ctx.getString(R.string.focus_locking)
            lens.locked -> text.focusLocked(s.focusLock?.heightMm)
            lens.diopters != null && lens.settled -> ctx.getString(R.string.focus_settled)
            else -> ctx.getString(R.string.focus_moving)
        }
        val unlock = PanelAction(ctx.getString(R.string.act_focus_auto)) { actions.unlockFocus() }
        return PanelContent(
            title = title,
            instruction = ctx.getString(
                when {
                    s.lockToKeep -> R.string.instr_focus_keep
                    s.readiness.focusLocked -> R.string.instr_focus_done
                    else -> R.string.instr_focus
                }
            ),
            help = help,
            status = state,
            primary = when {
                s.lockToKeep -> PanelAction(ctx.getString(R.string.act_focus_keep), icon = R.drawable.ic_check) { actions.keepFocusLock() }
                s.readiness.focusLocked -> next()
                // not only once settled: some autofocus never reports it on a flat board
                else -> PanelAction(
                    ctx.getString(R.string.act_focus_lock),
                    enabled = lens.diopters != null,
                    icon = R.drawable.ic_lock,
                ) { lens.diopters?.let(actions::lockFocus) }
            },
            secondary = unlock.takeIf { lens.locked },
        )
    }

    /** Camera, board shape and gyro, measured in one pass (section 3.3). */
    private fun calibrate(s: GuidedScreen): PanelContent {
        val rd = s.readiness
        val c = s.frame?.let { CalibrationStatus.of(it) }
        val title = ctx.getString(R.string.title_calibrate)
        val help = ctx.getString(R.string.help_calibrate)
        // camera, shape and gyro are decided by the one solve: shown only once it is accepted
        val status = text.calibrationResult(rd, s.frame, s.motion)
        // collecting for a new calibration while the last one still holds ("Calibrate again"):
        // the collection's own progress, notices and buttons
        val collecting = c != null && c.state != Calib.IDLE && c.state != Calib.SAVED
        if (c != null && c.squaresTooBig) {
            // stopped on the squares' size, the views kept: the reason and the ways on (T-3-too-few-corners)
            return PanelContent(
                title = title,
                instruction = calib.instruction(c) ?: ctx.getString(R.string.calib_squares_too_big_any),
                help = help,
                progress = calib.progress(c),
                primary = PanelAction(ctx.getString(R.string.act_open_focus)) { actions.openStep(Step.FOCUS) },
                secondary = PanelAction(ctx.getString(R.string.act_board_change)) { actions.chooseBoard() },
                // goes on collecting up to the plan's end; the check does not come back
                overflow = listOfNotNull(
                    PanelAction(ctx.getString(R.string.act_continue_anyway)) { actions.calibration(Cmd.CALIB_START) },
                    calib.reset(c, actions::calibration),
                ),
            )
        }
        if (!rd.calibrated || collecting) {
            // the guidance: one pose at a time, drawn over the picture and said in words here
            return PanelContent(
                title = title,
                instruction = c?.let { calib.instruction(it) }
                    ?: ctx.getString(R.string.instr_calibrate),
                help = help,
                progress = c?.let { calib.progress(it) },
                // during the pass only the pose's own checks (workflow 4.3, Screen)
                status = c?.let { calib.status(it) },
                notice = s.calibStopped?.let { Notice(it, Notice.Level.WARNING, CameraCalibrationPanel.Rank.FAILED) }
                    ?: c?.let {
                        calib.notice(
                            it,
                            lensMoving = s.lens.locked && !s.lens.settled,
                            boardBlurred = s.frame?.let { r -> BoardStatus.kindOf(r, rd.boardConfirmed) } == BoardStatus.Kind.BLURRED,
                        )
                    },
                topic = c?.targetIndex,
                primary = if (s.choosingSize) {
                    PanelAction(ctx.getString(R.string.act_preparing), enabled = false, icon = R.drawable.ic_play_arrow) {}
                } else {
                    c?.let { calib.primary(it, actions::calibration) }
                        ?: PanelAction(ctx.getString(R.string.act_start), icon = R.drawable.ic_play_arrow) { actions.calibration(Cmd.CALIB_START) }
                },
                secondary = c?.let { calib.skip(it, actions::calibration) },
                overflow = listOfNotNull(c?.let { calib.reset(it, actions::calibration) }),
            )
        }
        val again = PanelAction(ctx.getString(R.string.act_calibrate_again)) { actions.calibration(Cmd.CALIB_START) }
        // the same square-on targets with the camera held fixed (T-3-remeasure)
        val remeasure = PanelAction(ctx.getString(R.string.act_measure_again)) { actions.calibration(Cmd.CALIB_REMEASURE) }
        if (rd.done(Step.CALIBRATE)) {
            // opened again from the step list: everything holds; going on is the main way
            return PanelContent(
                title = title,
                instruction = ctx.getString(R.string.instr_calibrate_done),
                help = help,
                status = status,
                primary = next(),
                overflow = listOf(again, remeasure),
            )
        }
        if (!rd.shapeMeasured) {
            // a calibration without its shape (one adopted in expert mode, or a
            // shape dropped): the board alone is measured, under the same guidance
            return PanelContent(
                title = title,
                instruction = ctx.getString(R.string.instr_calibrate_shape),
                help = help,
                status = status,
                primary = PanelAction(ctx.getString(R.string.act_measure_board), icon = R.drawable.ic_play_arrow) {
                    actions.calibration(Cmd.CALIB_REMEASURE)
                },
                overflow = listOf(again),
            )
        }
        // camera and shape hold; only the gyro is still fitting (it runs on
        // its own while the phone turns, nothing to press)
        return PanelContent(
            title = title,
            instruction = ctx.getString(R.string.instr_calibrate_gyro),
            help = help,
            status = status,
            primary = null,
            overflow = listOf(again, remeasure),
        )
    }

    private fun laser(s: GuidedScreen): PanelContent {
        val lines = s.f(H.PLANE_LINES)
        val started = s.planeActive || lines > 0f
        val again = PanelAction(ctx.getString(R.string.act_calibrate_again)) { actions.togglePlane() }
        // the scan's plane check paused it: the plane still counts as saved, but the user came to replace it
        val laserMoved = s.sessionOpen && !s.scanOn && s.f(H.SCAN_STOP_REASON).toInt() == ScanStop.LASER_MOVED
        if (s.readiness.planeReady && !s.planeActive && !laserMoved) {
            // opened again from the step list: the plane holds; going on is the main way
            return PanelContent(
                title = ctx.getString(R.string.title_laser),
                instruction = ctx.getString(R.string.instr_laser_done),
                help = ctx.getString(R.string.help_laser),
                status = listOfNotNull(ctx.getString(R.string.laser_saved), text.accuracy(s.frame)).joinToString("\n"),
                primary = next(),
                secondary = again,
            )
        }
        return PanelContent(
            title = ctx.getString(R.string.title_laser),
            instruction = ctx.getString(if (started) R.string.instr_laser_running else R.string.instr_laser),
            help = ctx.getString(R.string.help_laser),
            // past the target the fit decides, not the count: "12 lines", no longer "12 of 12"
            progress = countProgress(lines, s.f(H.PLANE_TARGET), R.string.laser_progress)
                ?.let { p -> if (lines >= s.f(H.PLANE_TARGET)) p.copy(label = ctx.resources.getQuantityString(R.plurals.laser_lines, lines.toInt(), lines.toInt())) else p },
            // the camera and the board's shape the plane is measured with, in words (P5)
            status = text.accuracy(s.frame),
            // what to change, once a fit over the lines so far was not saved
            notice = planeAdvice(s.f(H.PLANE_ADVICE).toInt())?.let { Notice(it, Notice.Level.INFO) }
                ?: Notice(ctx.getString(R.string.laser_moved_notice), Notice.Level.WARNING).takeIf { laserMoved && !started },
            primary = PanelAction(
                ctx.getString(
                    when {
                        s.planeActive -> R.string.act_pause
                        lines > 0f -> R.string.act_resume
                        else -> R.string.act_start
                    }
                ),
                icon = if (s.planeActive) R.drawable.ic_pause else R.drawable.ic_play_arrow,
            ) { actions.togglePlane() },
            secondary = if (s.planeActive) {
                PanelAction(ctx.getString(R.string.act_force), enabled = lines >= MIN_PLANE_LINES) { actions.forcePlane() }
            } else null,
        )
    }

    /** The laser calibration's advice ([H.PLANE_ADVICE]) in the user's words. */
    private fun planeAdvice(advice: Int): String? = when (advice) {
        PlaneAdvice.NEED_TILT -> ctx.getString(R.string.laser_need_tilt)
        PlaneAdvice.NOT_FLAT -> ctx.getString(R.string.laser_not_flat)
        else -> null
    }

    private fun scan(s: GuidedScreen): PanelContent {
        val r = s.frame
        val photoState = s.f(H.PHOTO_STATE).toInt()
        val photos = s.sessionOpen && photoState != Photo.NO_PHOTOS && photoState != Photo.OFF
        val stop = if (s.sessionOpen && !s.scanOn) s.f(H.SCAN_STOP_REASON).toInt() else ScanStop.NONE
        // the core paused the scan: the laser left its plane; re-calibrating it ends this scan (saved)
        val laserMoved = stop == ScanStop.LASER_MOVED
        // the cloud holds all it can: only finishing goes on
        val full = stop == ScanStop.CLOUD_FULL
        // the scan could not be written: its points are still here, Finish again is the way on
        val saveError = s.saveError.takeIf { s.sessionOpen }
        // the setup changed under a scan that could not be written (engine.rs end_scan):
        // its session waits for Finish, and nothing more is scanned into it
        val stale = stop == ScanStop.SETUP_CHANGED || stop == ScanStop.BOARD_MOVED
        val mustFinish = full || stale || saveError != null && !s.scanOn
        // the board's shape is checked anew before every scan (T-5-placed); Start waits for it
        val placeCheck = if (s.sessionOpen) Place.IDLE else s.f(H.PLACE_CHECK).toInt()
        val calibrateLaser = PanelAction(ctx.getString(R.string.act_calibrate_laser), enabled = !s.finishing) {
            actions.openStep(Step.LASER)
        }
        val instruction = when {
            !s.sessionOpen -> ctx.getString(R.string.instr_scan_place)
            full -> ctx.getString(R.string.instr_scan_full)
            laserMoved -> ctx.getString(R.string.instr_scan_laser_moved)
            !s.scanOn -> ctx.getString(R.string.instr_scan_paused)
            else -> ctx.getString(R.string.instr_scan)
        }
        val finish = PanelAction(
            ctx.getString(if (s.finishing) R.string.act_finishing else R.string.act_finish),
            enabled = s.sessionOpen && !s.finishing,
            icon = R.drawable.ic_check,
        ) { actions.finishScan() }
        val resume = PanelAction(
            ctx.getString(
                when {
                    s.scanOn -> R.string.act_pause
                    s.sessionOpen -> R.string.act_resume
                    else -> R.string.act_start
                }
            ),
            enabled = !s.finishing && placeCheck != Place.CHECKING,
            icon = if (s.scanOn) R.drawable.ic_pause else R.drawable.ic_play_arrow,
        ) { actions.toggleScan() }
        return PanelContent(
            title = ctx.getString(R.string.title_scan),
            instruction = instruction,
            help = ctx.getString(R.string.help_scan),
            metric = if (s.sessionOpen) ctx.getString(R.string.scan_points, text.points(s.f(H.CLOUD_POINTS))) else null,
            status = listOfNotNull(
                text.scanChecks(s.readiness, r, s.motion),
                if (photos) ctx.getString(
                    R.string.scan_photos_state,
                    ctx.resources.getQuantityString(R.plurals.photos, s.f(H.PHOTO_COUNT).toInt(), s.f(H.PHOTO_COUNT).toInt()),
                    text.photoState(photoState),
                ) else null,
                // the photo tip goes with the photos' own line
                if (photos && s.scanOn) ctx.getString(R.string.instr_scan_photos) else null,
            ).joinToString("\n"),
            notice = when {
                saveError != null -> Notice(ctx.getString(R.string.scan_not_saved_notice, saveError), Notice.Level.WARNING)
                // the instruction says it already
                full -> null
                laserMoved -> Notice(ctx.getString(R.string.scan_laser_moved_notice), Notice.Level.WARNING)
                // the core ended the last scan: say why until the next one starts
                !s.sessionOpen && s.endedReason != null -> Notice(s.endedReason, Notice.Level.WARNING)
                // the object hides too much of the board (T-5-placed-timeout)
                placeCheck == Place.TIMED_OUT -> Notice(ctx.getString(R.string.place_unchecked), Notice.Level.INFO)
                else -> r?.let { text.surfaceNotice(it) } ?: text.motionNotice(s.motion)
            },
            primary = when {
                mustFinish -> finish
                laserMoved -> calibrateLaser
                else -> resume
            },
            secondary = when {
                // the laser may not have moved after all: scanning on is the user's call
                laserMoved && !mustFinish -> resume
                // nothing to finish before a session is open
                !mustFinish -> finish.takeIf { s.sessionOpen }
                // a scan that could not be written can still go on while there is room in memory
                !full && !stale -> resume
                else -> null
            },
            overflow = listOfNotNull(
                finish.takeIf { laserMoved && !mustFinish },
                if (photos) PanelAction(ctx.getString(R.string.act_photo_now), enabled = !s.finishing) { actions.snapPhoto() } else null,
                if (s.sessionOpen) PanelAction(ctx.getString(R.string.act_discard), enabled = !s.finishing) { actions.discardScan() } else null,
            ),
        )
    }

    private fun done(s: GuidedScreen): PanelContent {
        val uri = s.result.scanUri
        val newScan = PanelAction(ctx.getString(R.string.act_new_scan), icon = R.drawable.ic_add) { actions.newScan() }
        return PanelContent(
            title = ctx.getString(R.string.title_done),
            instruction = s.result.note,
            help = ctx.getString(R.string.help_done),
            // the scan is never shown as full accuracy when the camera was not (4.3, Exit 1)
            status = listOfNotNull(text.cameraApproximate(s.frame), s.result.detail?.ifEmpty { null }).joinToString("\n").ifEmpty { null },
            primary = uri?.let { PanelAction(ctx.getString(R.string.act_share_ply), icon = R.drawable.ic_share) { actions.sharePly(it) } }
                ?: newScan,
            secondary = if (uri != null) newScan else null,
        )
    }

    /** "7 of 20 views" with its bar; nothing before the core reports a target. */
    private fun countProgress(done: Float, target: Float, label: Int): Progress? {
        if (done.isNaN() || target.isNaN() || target <= 0f) return null
        return Progress.of(done.toInt(), target.toInt(), ctx.getString(label, done.toInt(), target.toInt()))
    }

    private fun boardName(board: AppSettings.Board) =
        AppSettings.BOARD_PRESETS.firstOrNull { it.board == board }?.label
            ?: ctx.getString(R.string.board_custom, board.squaresX, board.squaresY, DecimalFormat("0.##").format(board.squareMm))

    companion object {
        /** The steps the step list and the step bar show, in order. */
        val STEPS = listOf(Step.BOARD, Step.FOCUS, Step.CALIBRATE, Step.LASER, Step.SCAN)

        /** ArUco markers in view without a board: the settings name another board. */
        const val MISMATCH_MARKERS = 4f

        /** Markers off the configured board that make it the wrong one (one can be a misread). */
        const val FOREIGN_MARKERS = 2f

        /** Board corners needed before the guided flow trusts the board. */
        const val MIN_BOARD_CORNERS = 12f

        /** Laser lines needed for an early plane fit. */
        const val MIN_PLANE_LINES = 3f
    }
}
