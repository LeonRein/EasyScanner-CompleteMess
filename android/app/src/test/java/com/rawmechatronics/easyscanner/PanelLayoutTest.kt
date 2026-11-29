package com.rawmechatronics.easyscanner

import android.net.Uri
import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.CalibFit
import com.rawmechatronics.easyscanner.FrameResult.CalibPhase
import com.rawmechatronics.easyscanner.FrameResult.H
import com.rawmechatronics.easyscanner.FrameResult.Place
import com.rawmechatronics.easyscanner.FrameResult.ScanStop
import com.rawmechatronics.easyscanner.FrameResult.Surface
import com.rawmechatronics.easyscanner.MotionCorrection.State
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * Every guided step laid out on the scanner screen's real layout at a
 * phone's size ([PanelScreens]). Expert mode's tabs, a debug-build tool, are
 * laid out by the debug build's own test.
 */
// spec: P6
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
abstract class PanelLayoutTest(device: String, widthDp: Int, heightDp: Int, whole: Boolean) {

    private val screens = PanelScreens(device, widthDp, heightDp, whole)
    private val ctx = screens.ctx
    private val board = screens.board
    private val collecting = screens.collecting
    private val settings = AppSettings.load(ctx)

    private val guided = GuidedPanels(ctx, NoGuidedActions)

    private val ready = Readiness(
        boardConfirmed = true,
        focusLocked = true,
        calibrated = true,
        shapeMeasured = true,
        gyroReady = true,
        planeReady = true,
    )
    private val calibrating = Readiness.NONE.copy(boardConfirmed = true, focusLocked = true)
    private val lens = LensState(diopters = 3.8f, settled = true, locked = true)
    private val lock = FocusLock(3.8f, heightMm = 262f)

    private fun frame(vararg slots: Pair<Int, Float>) = screens.frame(*slots)

    private fun screen(step: Step, readiness: Readiness, frame: FrameResult?, motion: State = State.FULL) = GuidedScreen(
        step = step,
        frame = frame,
        settings = settings,
        readiness = readiness,
        lens = lens,
        focusLock = lock,
        lockToKeep = false,
        motion = motion,
        planeActive = false,
        scanOn = false,
        sessionOpen = false,
        calibStopped = null,
        result = SavedResult(""),
    )

    @Test
    fun boardFound() = check("board-found", screen(Step.BOARD, Readiness.NONE, frame(*board)).copy(lens = lens.copy(locked = false)))

    @Test
    fun boardMismatch() = check("board-mismatch", screen(Step.BOARD, Readiness.NONE, frame(H.DETECTED to 0f, H.N_MARKERS to 9f)).copy(lens = lens.copy(locked = false)))

    @Test
    fun boardBlurredByALock() = check("board-locked-blind", screen(Step.BOARD, Readiness.NONE, frame(H.DETECTED to 0f, H.N_MARKERS to 0f)))

    @Test
    fun focusOnAutofocus() = check(
        "focus-auto",
        screen(Step.FOCUS, Readiness.NONE.copy(boardConfirmed = true), frame(*board)).copy(lens = lens.copy(locked = false), focusLock = null),
    )

    @Test
    fun focusLocked() = check("focus-locked", screen(Step.FOCUS, calibrating, frame(*board)))

    @Test
    fun focusLockToKeep() = check(
        "focus-keep",
        screen(Step.FOCUS, Readiness.NONE.copy(boardConfirmed = true), frame(*board)).copy(lockToKeep = true, focusLock = null),
    )

    @Test
    fun focusNotLockable() = check(
        "focus-fixed",
        screen(Step.FOCUS, Readiness.NONE.copy(boardConfirmed = true), frame(*board)).copy(lens = LensState(null, false, false, lockable = false)),
    )

    @Test
    fun calibrateCollecting() = check("calibrate-collecting", screen(Step.CALIBRATE, calibrating, frame(*collecting), State.GYRO_CALIBRATING))

    @Test
    fun calibrateRejected() = check(
        "calibrate-rejected",
        screen(
            Step.CALIBRATE, calibrating,
            frame(*collecting, H.CALIB_STATE to Calib.REJECTED.toFloat(), H.CALIB_REJECTION to Calib.REJECT_FOCAL_UNCERTAIN.toFloat()),
        ),
    )

    // a calibration without its shape (adopted in expert mode): the board alone is measured
    @Test
    fun calibrateShapeOnly() = check(
        "calibrate-shape-only",
        screen(Step.CALIBRATE, calibrating.copy(calibrated = true), frame(*board, H.CALIB_STATE to Calib.SAVED.toFloat())),
    )

    // the calibration as the person sees it: a frame of the simulated camera
    // and the core's result for it (core e2e test guided_calibration, saved
    // with EASYSCANNER_SCREENS), drawn by the real overlay and panel

    @Test
    fun calibrateFirstPose() = checkLive("calibrate-live-first", "careful-first")

    @Test
    fun calibrateFlatPose() = checkLive("calibrate-live-flat", "careful-flat")

    @Test
    fun calibrateTiltedPose() = checkLive("calibrate-live-tilted", "careful-tilted")

    @Test
    fun calibrateHolding() = checkLive("calibrate-live-holding", "careful-holding")

    // a moment after the last pose: camera and board shape saved together
    @Test
    fun calibrateSaved() = checkLive("calibrate-live-saved", "careful-saved", ready.copy(planeReady = false), State.FULL)

    // workflow 4.3, Screen: during the pass only the pose's checks; camera,
    // shape and gyro only once the one solve is accepted, the shape in words
    @Test
    fun calibratingShowsOnlyThePoseChecks() {
        val status = guided.content(screen(Step.CALIBRATE, calibrating, frame(*collecting), State.FULL)).status.orEmpty()
        assertTrue(status, status.contains(ctx.getString(R.string.calib_check_tilt)))
        assertFalse(status, status.contains(ctx.getString(R.string.check_camera)))
        assertFalse(status, status.contains(ctx.getString(R.string.check_gyro)))
    }

    @Test
    fun anAcceptedCalibrationSaysHowTheBoardBends() {
        val r = frame(*board, H.SURFACE_STATE to Surface.VERIFIED.toFloat(), H.SURFACE_PV_MM to 1.24f)
        val status = guided.content(screen(Step.CALIBRATE, ready.copy(planeReady = false), r)).status.orEmpty()
        assertTrue(status, status.contains("✓ ${ctx.getString(R.string.check_camera)}"))
        assertTrue(status, status.contains(ctx.getString(R.string.shape_measured_bend, 1.24f)))
        // the same words where the shape is used
        for (step in listOf(Step.LASER, Step.SCAN)) {
            val later = guided.content(screen(step, ready.copy(planeReady = step == Step.SCAN), r)).status.orEmpty()
            assertTrue("$step: $later", later.contains(ctx.getString(R.string.shape_measured_bend, 1.24f)))
        }
    }

    @Test
    fun anApproximateShapeIsSaidSo() {
        val r = frame(*board, H.SURFACE_STATE to Surface.APPROXIMATE.toFloat())
        val status = guided.content(screen(Step.CALIBRATE, ready.copy(planeReady = false), r)).status.orEmpty()
        assertTrue(status, status.contains(ctx.getString(R.string.check_shape_approximate)))
    }

    // T-3-remeasure: the board alone, through the session's camera
    @Test
    fun measuringTheBoardAgainSendsTheRemeasure() {
        val sent = mutableListOf<Cmd>()
        val panels = GuidedPanels(ctx, object : GuidedActions by NoGuidedActions {
            override fun calibration(cmd: Cmd) {
                sent += cmd
            }
        })
        val again = ctx.getString(R.string.act_measure_again)
        // opened again once done: in the overflow
        panels.content(screen(Step.CALIBRATE, ready.copy(planeReady = false), frame(*board))).overflow.single { it.label == again }.run()
        // a calibration without its shape: the main button
        panels.content(screen(Step.CALIBRATE, calibrating.copy(calibrated = true), frame(*board, H.CALIB_STATE to Calib.SAVED.toFloat())))
            .primary!!.run()
        assertEquals(listOf(Cmd.CALIB_REMEASURE, Cmd.CALIB_REMEASURE), sent)
    }

    // T-3-board-moved: the views were dropped, the pass starts again
    @Test
    fun aBoardThatMovedStartsThePosesAgain() {
        val r = frame(*collecting, H.CALIB_RETRY_REASON to Calib.REJECT_BOARD_MOVED.toFloat())
        val notice = guided.content(screen(Step.CALIBRATE, calibrating, r)).notice
        assertEquals(ctx.getString(R.string.camera_rejected_board_moved), notice?.text)
    }

    // a lost board while the board's own markers are still found: motion
    // blur, said as the chip says it (BoardStatus.kindOf), not "not found"
    @Test
    fun aBlurredBoardDuringThePassIsSaidAsBlurred() {
        val lost = arrayOf(*collecting, H.CALIB_PHASE to CalibPhase.NO_BOARD.toFloat(), H.DETECTED to 0f)
        val blurred = guided.content(screen(Step.CALIBRATE, calibrating, frame(*lost, H.N_MARKERS to 12f))).notice
        assertEquals(ctx.getString(R.string.calib_board_blurred), blurred?.text)
        val gone = guided.content(screen(Step.CALIBRATE, calibrating, frame(*lost, H.N_MARKERS to 0f))).notice
        assertEquals(ctx.getString(R.string.calib_no_board), gone?.text)
    }

    // one state, one message: a blurred first pose is a distance that does not fit yet
    @Test
    fun aBlurredFirstPoseIsADistanceThatDoesNotFit() {
        val holding = arrayOf(
            *collecting,
            H.CALIB_PHASE to CalibPhase.HOLDING.toFloat(),
            H.CALIB_FIT to (CalibFit.AIM or CalibFit.RANGE or CalibFit.TILT or CalibFit.STILL or CalibFit.CORNERS).toFloat(),
            H.CALIB_RANGE_HINT to 0f,
        )
        val distance = ctx.getString(R.string.calib_check_distance)
        val first = guided.content(screen(Step.CALIBRATE, calibrating, frame(*holding, H.CALIB_RANGE_MM to Float.NaN)))
        assertTrue(first.status, first.status.orEmpty().contains(ctx.getString(R.string.calib_check_todo, distance)))
        assertEquals(ctx.getString(R.string.calib_blurred_first), first.notice?.text)
        // later poses keep the first one's distance: it fits, and the notice does not blame it
        val later = guided.content(screen(Step.CALIBRATE, calibrating, frame(*holding)))
        assertTrue(later.status, later.status.orEmpty().contains(ctx.getString(R.string.calib_check_ok, distance)))
        val text = later.notice?.text.orEmpty()
        assertEquals(ctx.getString(R.string.calib_blurred), text)
        assertFalse(text, text.contains("distance", ignoreCase = true))
    }

    // T-3-few-corners: a fitting pose with too few corners in view is not blur
    @Test
    fun aPoseWithTooFewCornersInViewIsNotCalledBlurred() {
        val r = frame(
            *collecting,
            H.CALIB_PHASE to CalibPhase.HOLDING.toFloat(),
            H.CALIB_FIT to (CalibFit.AIM or CalibFit.RANGE or CalibFit.TILT or CalibFit.STILL).toFloat(),
        )
        val c = guided.content(screen(Step.CALIBRATE, calibrating, r))
        assertEquals(ctx.getString(R.string.calib_few_corners), c.notice?.text)
        assertEquals(CameraCalibrationPanel.Rank.FEW_CORNERS, c.notice?.rank)
        // the distance is not what is wrong
        assertTrue(c.status, c.status.orEmpty().contains(ctx.getString(R.string.calib_check_ok, ctx.getString(R.string.calib_check_distance))))
        // ranked after a lost board, before a settling lens (4.3, Screen)
        assertTrue(CameraCalibrationPanel.Rank.NO_BOARD > CameraCalibrationPanel.Rank.FEW_CORNERS)
        assertTrue(CameraCalibrationPanel.Rank.FEW_CORNERS > CameraCalibrationPanel.Rank.LENS_SETTLING)
    }

    // 4.3, Solve: after a solve, its estimate of the poses left instead of the plan's growing total
    @Test
    fun afterASolveTheProgressSaysAboutHowManyPosesAreLeft() {
        val before = guided.content(screen(Step.CALIBRATE, calibrating, frame(*collecting))).progress?.label.orEmpty()
        assertTrue(before, before.contains(" of 13"))
        val after = guided.content(screen(Step.CALIBRATE, calibrating, frame(*collecting, H.CALIB_TARGET to 17f, H.CALIB_MORE_POSES to 4.2f)))
        val label = after.progress?.label.orEmpty()
        assertTrue(label, label.contains(ctx.resources.getQuantityString(R.plurals.calib_progress_more_skipped, 5, 12, 5, 1)))
        assertFalse(label, label.contains(" of "))
    }

    // T-3-too-few-corners: the stop names the cause and the ways on, the views kept
    @Test
    fun squaresTooBigForTheDistanceStopWithTheReasonAndTheWaysOn() {
        val sent = mutableListOf<Cmd>()
        val opened = mutableListOf<Step>()
        var boards = 0
        val panels = GuidedPanels(ctx, object : GuidedActions by NoGuidedActions {
            override fun calibration(cmd: Cmd) {
                sent += cmd
            }
            override fun openStep(step: Step) {
                opened += step
            }
            override fun chooseBoard() {
                boards++
            }
        })
        val r = frame(
            *collecting,
            H.CALIB_STATE to Calib.PAUSED.toFloat(),
            H.CALIB_RETRY_REASON to Calib.REJECT_TOO_FEW_CORNERS.toFloat(),
            H.CALIB_MAX_SQUARE_MM to 23.7f,
        )
        val c = panels.content(screen(Step.CALIBRATE, calibrating, r))
        assertEquals(ctx.getString(R.string.calib_squares_too_big, 23), c.instruction)
        c.primary!!.run()
        c.secondary!!.run()
        c.overflow.single { it.label == ctx.getString(R.string.act_continue_anyway) }.run()
        assertEquals(listOf(Step.FOCUS), opened)
        assertEquals(1, boards)
        assertEquals(listOf(Cmd.CALIB_START), sent)
        // no "more poses follow": the instruction says why it stopped
        assertEquals(null, c.notice)
    }

    // 4.3, Exit 1: an approximate camera is said wherever a result depends on it, never ticked as full
    @Test
    fun anApproximateCameraIsNeverShownAsAFullOne() {
        val r = frame(*board, H.K_SCAN_ERROR_MM to 0.12f, H.SURFACE_STATE to Surface.VERIFIED.toFloat())
        val line = ctx.getString(R.string.camera_approximate, 0.12f)
        val calibrate = guided.content(screen(Step.CALIBRATE, ready.copy(planeReady = false), r)).status.orEmpty()
        assertTrue(calibrate, calibrate.contains(line))
        assertFalse(calibrate, calibrate.contains("✓ ${ctx.getString(R.string.check_camera)}"))
        for (step in listOf(Step.LASER, Step.SCAN, Step.DONE)) {
            val status = guided.content(screen(step, ready.copy(planeReady = step != Step.LASER), r)).status.orEmpty()
            assertTrue("$step: $status", status.contains(line))
        }
        // within 0.05 mm it is a full camera
        val full = guided.content(screen(Step.CALIBRATE, ready.copy(planeReady = false), frame(*board, H.K_SCAN_ERROR_MM to 0.03f))).status.orEmpty()
        assertTrue(full, full.contains("✓ ${ctx.getString(R.string.check_camera)}"))
    }

    @Test
    fun calibrateDone() = check("calibrate-done", screen(Step.CALIBRATE, ready.copy(planeReady = false), frame(*board)))

    @Test
    fun laserRunning() = check(
        "laser-running",
        screen(Step.LASER, ready.copy(planeReady = false), frame(*board, H.PLANE_LINES to 5f, H.PLANE_TARGET to 12f))
            .copy(planeActive = true),
    )

    @Test
    fun laserNeedsMoreTilt() = check(
        "laser-need-tilt",
        screen(
            Step.LASER,
            ready.copy(planeReady = false),
            frame(*board, H.PLANE_LINES to 12f, H.PLANE_TARGET to 12f, H.PLANE_ADVICE to FrameResult.PlaneAdvice.NEED_TILT.toFloat()),
        ).copy(planeActive = true),
    )

    @Test
    fun laserAfterTheScanSawItMove() = check(
        "laser-moved",
        screen(Step.LASER, ready, frame(*board, H.SCAN_STOP_REASON to ScanStop.LASER_MOVED.toFloat())).copy(sessionOpen = true),
    )

    @Test
    fun laserDone() = check("laser-done", screen(Step.LASER, ready, frame(*board)))

    @Test
    fun scanCloudFull() = check(
        "scan-full",
        screen(Step.SCAN, ready, frame(*board, H.CLOUD_POINTS to 2_000_000f, H.SCAN_STOP_REASON to ScanStop.CLOUD_FULL.toFloat()))
            .copy(sessionOpen = true),
    )

    @Test
    fun boardTooLittleInView() = check(
        "board-too-little",
        screen(Step.BOARD, Readiness.NONE, frame(*board, H.N_CORNERS to 6f)).copy(lens = lens.copy(locked = false)),
    )

    @Test
    fun scanPlaceTheObject() = check("scan-place", screen(Step.SCAN, ready, frame(*board, H.PLACE_CHECK to Place.CONFIRMED.toFloat())))

    @Test
    fun scanStartWaitsForTheShapeCheck() {
        val s = screen(Step.SCAN, ready, frame(*board, H.PLACE_CHECK to Place.CHECKING.toFloat(), H.PLACE_VIEWS to 1f))
        assertFalse("Start waits for the shape check (T-5-placed)", guided.content(s).primary!!.enabled)
        check("scan-place-checking", s)
    }

    @Test
    fun scanStartsAnywayWhenTheBoardCannotBeChecked() {
        val s = screen(Step.SCAN, ready, frame(*board, H.PLACE_CHECK to Place.TIMED_OUT.toFloat()))
        val content = guided.content(s)
        assertTrue("Start after the timeout (T-5-placed-timeout)", content.primary!!.enabled)
        assertEquals(ctx.getString(R.string.place_unchecked), content.notice?.text)
        check("scan-place-unchecked", s)
    }

    @Test
    fun scanRunning() = check(
        "scan-running",
        screen(
            Step.SCAN, ready,
            frame(*board, H.CLOUD_POINTS to 124_000f, H.PLANE_CHECK_MM to 0.4f, H.SURFACE_STATE to Surface.VERIFIED.toFloat(), H.SURFACE_PV_MM to 0.8f),
        ).copy(scanOn = true, sessionOpen = true),
    )

    @Test
    fun scanStoppedByTheLaser() = check(
        "scan-laser-moved",
        screen(Step.SCAN, ready, frame(*board, H.CLOUD_POINTS to 48_000f, H.SCAN_STOP_REASON to ScanStop.LASER_MOVED.toFloat()))
            .copy(sessionOpen = true),
    )

    @Test
    fun saved() = check(
        "done",
        screen(Step.DONE, ready, frame(*board)).copy(
            result = SavedResult(
                "Saved to Download/EasyScanner/2026-11-28_1912",
                "Point cloud and 18 photos (21 files)",
                Uri.parse("content://scan.ply"),
            ),
        ),
    )

    private fun check(name: String, s: GuidedScreen) = screens.render(name, guided.content(s))

    private fun checkLive(name: String, fixture: String, readiness: Readiness = calibrating, motion: State = State.GYRO_CALIBRATING) {
        val r = screens.fixtureResult(fixture)
        screens.render(name, guided.content(screen(Step.CALIBRATE, readiness, r, motion)), live = r to screens.fixtureFrame(fixture, r))
    }


    private object NoGuidedActions : GuidedActions {
        override fun openStep(step: Step) {}
        override fun confirmBoard() {}
        override fun chooseBoard() {}
        override fun lockFocus(diopters: Float) {}
        override fun keepFocusLock() {}
        override fun unlockFocus() {}
        override fun calibration(cmd: Cmd) {}
        override fun togglePlane() {}
        override fun forcePlane() {}
        override fun toggleScan() {}
        override fun finishScan() {}
        override fun discardScan() {}
        override fun snapPhoto() {}
        override fun newScan() {}
        override fun sharePly(uri: Uri) {}
        override fun next() {}
    }

}

/** Pixel 10 Pro, the screen below its status bar and gesture bar. */
@Config(sdk = [34], qualifiers = "w410dp-h838dp-port-xxhdpi")
class Pixel10ProPanelLayoutTest : PanelLayoutTest("pixel10pro", 410, 838, whole = true)

/** A small phone (360 × 640 dp, docs/workflow.md P6) below its status bar and three-button navigation bar. */
@Config(sdk = [34], qualifiers = "w360dp-h592dp-port-xhdpi")
class SmallPhonePanelLayoutTest : PanelLayoutTest("small", 360, 592, whole = false)
