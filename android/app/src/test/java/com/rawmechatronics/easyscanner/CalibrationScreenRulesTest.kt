package com.rawmechatronics.easyscanner

import android.view.LayoutInflater
import android.view.View
import androidx.appcompat.view.ContextThemeWrapper
import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.CalibFit
import com.rawmechatronics.easyscanner.FrameResult.CalibPhase
import com.rawmechatronics.easyscanner.FrameResult.H
import com.rawmechatronics.easyscanner.databinding.ActivityMainBinding
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.experimental.categories.Category
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config

/**
 * The calibration screen of docs/workflow.md, 4.3 *Screen*: which rows the
 * status has during the pass and after it, which notice wins when several
 * causes hold at once, and how long a notice stays. Written from the
 * specification; the panels are built with the app's real strings.
 */
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34])
class CalibrationScreenRulesTest {

    private val ctx = ContextThemeWrapper(RuntimeEnvironment.getApplication(), R.style.Theme_EasyScanner)
    private val panels = GuidedPanels(ctx, NoGuidedActions)
    private val locked = LensState(diopters = 3.8f, settled = true, locked = true)

    private val beforeTheSolve = Readiness.NONE.copy(boardConfirmed = true, focusLocked = true)
    private val solved = beforeTheSolve.copy(calibrated = true, shapeMeasured = true, gyroReady = true)

    private fun str(id: Int) = ctx.getString(id)

    /** A frame of the pass: collecting, pose 3 of 13, the board in view. */
    private fun collecting(vararg slots: Pair<Int, Float>) = FrameResult(H.LEN).apply {
        data.fill(Float.NaN)
        data[H.DETECTED] = 1f
        data[H.N_CORNERS] = 30f
        data[H.N_MARKERS] = 16f
        data[H.CAM_Z] = -200f
        data[H.CALIB_STATE] = Calib.COLLECTING.toFloat()
        data[H.CALIB_TARGET] = 13f
        data[H.CALIB_TARGET_INDEX] = 2f
        data[H.CALIB_DONE_MASK] = 3f
        data[H.CALIB_PHASE] = CalibPhase.ALIGNING.toFloat()
        data[H.CALIB_FIT] = 0f
        data[H.CALIB_RANGE_MM] = 200f
        data[H.VIEW_SPEED] = 0f
        data[H.VIEW_SPEED_MAX] = 1f
        slots.forEach { (slot, v) -> data[slot] = v }
        length = H.LEN
    }

    private fun screen(step: Step, frame: FrameResult?, readiness: Readiness, lens: LensState = locked) = GuidedScreen(
        step = step,
        frame = frame,
        settings = AppSettings.load(ctx),
        readiness = readiness,
        lens = lens,
        focusLock = FocusLock(3.8f, heightMm = 200f),
        lockToKeep = false,
        motion = MotionCorrection.State.FULL,
        planeActive = false,
        scanOn = false,
        sessionOpen = false,
        calibStopped = null,
        result = SavedResult(""),
    )

    private val resultRows get() = listOf(str(R.string.check_camera), str(R.string.check_gyro))

    @Test
    fun duringThePassTheStatusHasOnlyThePosesChecks() {
        val p = panels.content(screen(Step.CALIBRATE, collecting(), beforeTheSolve))
        val status = p.status.orEmpty()
        assertTrue("no checks of the pose: $status", status.contains(str(R.string.calib_check_square)))
        for (row in resultRows + str(R.string.check_shape)) {
            assertFalse("a `$row` row during the pass: $status", status.contains(row))
        }
    }

    // spec: P5
    // deviation: §11.27
    @Category(KnownDeviation::class)
    @Test
    fun anAcceptedSolveTicksCameraShapeAndGyroTogetherAndNamesTheShapeInWords() {
        val after = collecting(H.CALIB_STATE to Calib.SAVED.toFloat(), H.SURFACE_STATE to FrameResult.Surface.VERIFIED.toFloat())
        val status = panels.content(screen(Step.CALIBRATE, after, solved)).status.orEmpty()
        for (row in resultRows + str(R.string.check_shape)) {
            assertTrue("`$row` not ticked after the solve: $status", status.contains("✓ $row"))
        }
        assertFalse("a row left open after the solve: $status", status.contains("○"))
        // the shape's result in words: measured with its bend, or approximate
        assertTrue("the board shape is not said in words: $status", Regex("""Board shape (measured|approximate)""").containsMatchIn(status))
    }

    // spec: P5
    // deviation: §11.27
    @Category(KnownDeviation::class)
    @Test
    fun laserAndScanShowTheBoardShapeLineOfTheCalibration() {
        val after = collecting(H.CALIB_STATE to Calib.SAVED.toFloat(), H.SURFACE_STATE to FrameResult.Surface.VERIFIED.toFloat())
        val shape = Regex("""Board shape [^✓○·]*""").find(panels.content(screen(Step.CALIBRATE, after, solved)).status.orEmpty())?.value?.trim()
        assertNotNull("no board shape line in CALIBRATE", shape)
        for (step in listOf(Step.LASER, Step.SCAN)) {
            val p = panels.content(screen(step, after, solved.copy(planeReady = step == Step.SCAN)))
            val shown = listOfNotNull(p.status, p.detail).joinToString(" ")
            assertTrue("$step does not show `$shape`: $shown", shown.contains(shape!!))
        }
    }

    /** The notice for a frame of the pass with every cause in [causes] at once. */
    private fun noticeFor(vararg causes: Cause): String? {
        val slots = mutableListOf<Pair<Int, Float>>()
        var fit = CalibFit.AIM or CalibFit.RANGE or CalibFit.TILT or CalibFit.STILL or CalibFit.SHARP
        var phase = CalibPhase.HOLDING
        for (c in causes) when (c) {
            Cause.NO_BOARD -> phase = CalibPhase.NO_BOARD
            Cause.BLURRED -> fit = fit and CalibFit.SHARP.inv()
            Cause.MOVING -> fit = fit and CalibFit.STILL.inv()
            Cause.MORE_POSES -> slots += H.CALIB_RETRY_REASON to Calib.REJECT_HIGH_RMS.toFloat()
            Cause.SETTLING, Cause.FAILED -> Unit
        }
        if (Cause.FAILED in causes) {
            slots += H.CALIB_STATE to Calib.REJECTED.toFloat()
            slots += H.CALIB_REJECTION to Calib.REJECT_HIGH_RMS.toFloat()
            slots += H.CALIB_EXHAUSTED to 1f
        }
        val frame = collecting(H.CALIB_PHASE to phase.toFloat(), H.CALIB_FIT to fit.toFloat(), *slots.toTypedArray())
        val lens = if (Cause.SETTLING in causes) locked.copy(settled = false) else locked
        return panels.content(screen(Step.CALIBRATE, frame, beforeTheSolve, lens)).notice?.text
    }

    private enum class Cause { FAILED, NO_BOARD, SETTLING, BLURRED, MOVING, MORE_POSES }

    /** What each cause says on its own, and that it outranks every cause after it. */
    // spec: T-3-solve-rejected, P9
    // deviation: §11.26
    @Category(KnownDeviation::class)
    @Test
    fun ofSeveralCausesTheHighestNoticeIsShown() {
        val order = Cause.entries
        val alone = order.associateWith { noticeFor(it) }
        order.forEach { assertNotNull("no notice for $it alone", alone[it]) }
        for ((i, high) in order.withIndex()) {
            for (low in order.drop(i + 1)) {
                assertEquals("$high with $low", alone[high], noticeFor(high, low))
            }
        }
    }

    @Test
    fun theGyroHasNoNoticeOfItsOwnInThePass() {
        val gyro = collecting(H.CALIB_RETRY_REASON to Calib.REJECT_GYRO_UNFITTED.toFloat())
        val text = panels.content(screen(Step.CALIBRATE, gyro, beforeTheSolve)).notice?.text.orEmpty()
        val morePoses = ctx.getString(R.string.calib_more_poses, "").trim()
        assertTrue("a missing gyro fit is not said as more poses following: $text", text.endsWith(morePoses))
    }

    /** The panel on the real layout, with a clock the test turns. */
    private inner class Panel {
        var now = 0L
        val b = ActivityMainBinding.inflate(LayoutInflater.from(ctx))
        private val view = PanelView(b) { now }

        /** Renders the pass with [causes] every 33 ms for [ms]; the notice shown at the end. */
        fun show(ms: Long, vararg causes: Cause): String? {
            val until = now + ms
            while (now < until) {
                val frame = noticeFrame(*causes)
                view.render(panels.content(screen(Step.CALIBRATE, frame.first, beforeTheSolve, frame.second)))
                now += 33
            }
            return if (b.notice.visibility == View.VISIBLE) b.noticeText.text.toString() else null
        }
    }

    private fun noticeFrame(vararg causes: Cause): Pair<FrameResult, LensState> {
        var fit = CalibFit.AIM or CalibFit.RANGE or CalibFit.TILT or CalibFit.STILL or CalibFit.SHARP
        var phase = CalibPhase.HOLDING
        if (Cause.NO_BOARD in causes) phase = CalibPhase.NO_BOARD
        if (Cause.BLURRED in causes) fit = fit and CalibFit.SHARP.inv()
        if (Cause.MOVING in causes) fit = fit and CalibFit.STILL.inv()
        return collecting(H.CALIB_PHASE to phase.toFloat(), H.CALIB_FIT to fit.toFloat()) to
            if (Cause.SETTLING in causes) locked.copy(settled = false) else locked
    }

    // spec: P9
    // deviation: §11.25
    @Category(KnownDeviation::class)
    @Test
    fun aHigherNoticeReplacesALowerOneAtOnce() {
        val p = Panel()
        assertEquals(noticeFor(Cause.MOVING), p.show(1_000, Cause.MOVING))
        // the board is lost 1 s into "hold still": no waiting out its 2.5 s
        assertEquals(noticeFor(Cause.NO_BOARD), p.show(700, Cause.NO_BOARD))
    }

    // spec: P9
    @Test
    fun aLowerNoticeWaitsUntilTheShownOneWasReadFor2point5Seconds() {
        val p = Panel()
        val blurred = noticeFor(Cause.BLURRED)
        assertEquals(blurred, p.show(1_000, Cause.BLURRED))
        val shownAt = p.now - 1_000 + 600
        // sharp again but moving: the blur notice stays its 2.5 s
        while (p.now < shownAt + 2_400) assertEquals("at ${p.now - shownAt} ms", blurred, p.show(33, Cause.MOVING))
        assertEquals(noticeFor(Cause.MOVING), p.show(1_000, Cause.MOVING))
    }

    private object NoGuidedActions : GuidedActions {
        override fun openStep(step: Step) = Unit
        override fun confirmBoard() = Unit
        override fun chooseBoard() = Unit
        override fun lockFocus(diopters: Float) = Unit
        override fun keepFocusLock() = Unit
        override fun unlockFocus(confirm: Boolean) = Unit
        override fun calibration(cmd: Cmd) = Unit
        override fun measureShapeAgain() = Unit
        override fun togglePlane() = Unit
        override fun forcePlane() = Unit
        override fun toggleScan() = Unit
        override fun finishScan() = Unit
        override fun discardScan() = Unit
        override fun snapPhoto() = Unit
        override fun newScan() = Unit
        override fun sharePly(uri: android.net.Uri) = Unit
        override fun next() = Unit
    }
}
