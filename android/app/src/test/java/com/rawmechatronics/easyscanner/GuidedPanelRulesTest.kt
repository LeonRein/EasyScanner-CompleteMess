package com.rawmechatronics.easyscanner

import android.net.Uri
import androidx.appcompat.view.ContextThemeWrapper
import com.rawmechatronics.easyscanner.FrameResult.H
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config

/**
 * The rules of docs/workflow.md that the guided panels decide: what a step
 * shows and allows for a frame and the app's state. The panels are built
 * with the app's real strings (Robolectric) but not laid out or drawn; how
 * they look is PanelLayoutTest's.
 */
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34])
class GuidedPanelRulesTest {

    private val ctx = ContextThemeWrapper(RuntimeEnvironment.getApplication(), R.style.Theme_EasyScanner)
    private val panels = GuidedPanels(ctx, Inert)
    private val autofocus = LensState(diopters = 3.8f, settled = true, locked = false)

    private fun frame(vararg slots: Pair<Int, Float>) = FrameResult(H.LEN).apply {
        data.fill(Float.NaN)
        data[H.VIEW_SPEED] = 0f
        data[H.VIEW_SPEED_MAX] = 1f
        slots.forEach { (slot, v) -> data[slot] = v }
        length = H.LEN
    }

    /** The board in view, whole enough to confirm. */
    private val found = arrayOf(H.DETECTED to 1f, H.N_CORNERS to 42f, H.N_MARKERS to 24f, H.FOREIGN_MARKERS to 0f, H.CAM_Z to -262f)

    private fun screen(step: Step, frame: FrameResult?, lens: LensState = autofocus, focusLock: FocusLock? = null) = GuidedScreen(
        step = step,
        frame = frame,
        settings = AppSettings.load(ctx),
        readiness = Readiness.NONE,
        lens = lens,
        focusLock = focusLock,
        lockToKeep = false,
        motion = MotionCorrection.State.FULL,
        planeActive = false,
        scanOn = false,
        sessionOpen = false,
        calibStopped = null,
        result = SavedResult(""),
    )

    private fun board(vararg slots: Pair<Int, Float>, lens: LensState = autofocus) = panels.content(screen(Step.BOARD, frame(*slots), lens))

    private fun str(id: Int) = ctx.getString(id)

    // spec: T-1-confirm
    @Test
    fun aWholeBoardInViewCanBeConfirmed() {
        val p = board(*found)
        assertTrue(p.primary!!.enabled)
        assertNull(p.notice)
    }

    // spec: T-1-not-found
    @Test
    fun noBoardInViewSaysSoAndWaits() {
        val p = board(H.DETECTED to 0f, H.N_MARKERS to 0f, H.N_CORNERS to 0f)
        assertFalse("Board is right with no board", p.primary!!.enabled)
        assertTrue(p.status.orEmpty().contains(str(R.string.board_not_seen)))
    }

    // spec: T-1-wrong-board
    @Test
    fun markersThatFitNoBoardAreNamedAndWait() {
        val p = board(H.DETECTED to 0f, H.N_MARKERS to GuidedPanels.MISMATCH_MARKERS, H.N_CORNERS to 0f)
        assertFalse(p.primary!!.enabled)
        assertEquals(str(R.string.board_mismatch), p.notice?.text)
    }

    // spec: T-1-larger
    @Test
    fun markersBeyondTheBoardAskForTheLargerBoard() {
        val p = board(*found, H.FOREIGN_MARKERS to GuidedPanels.FOREIGN_MARKERS)
        assertFalse("a board the markers say is another one was confirmable", p.primary!!.enabled)
        assertEquals(str(R.string.board_larger), p.notice?.text)
    }

    // spec: T-1-blurred-by-lock, P3
    @Test
    fun noBoardUnderALockedLensOffersTheFocusStep() {
        val p = board(H.DETECTED to 0f, H.N_MARKERS to 0f, H.N_CORNERS to 0f, lens = autofocus.copy(locked = true))
        assertEquals(str(R.string.board_focus_locked), p.notice?.text)
        assertEquals(str(R.string.act_open_focus), p.secondary?.label)
    }

    // spec: T-1-too-little
    @Test
    fun aBoardWithTooFewCornersAsksForMoreOfIt() {
        val p = board(*found, H.N_CORNERS to GuidedPanels.MIN_BOARD_CORNERS - 1f)
        assertFalse(p.primary!!.enabled)
        assertEquals(str(R.string.board_too_little), p.notice?.text)
    }

    // spec: T-2-lock
    @Test
    fun lockFocusWaitsOnlyForAFocusDistanceNotForSettled() {
        val moving = panels.content(screen(Step.FOCUS, frame(*found), LensState(diopters = 3.8f, settled = false, locked = false)))
        assertTrue("Lock focus waited for an AF that never settles", moving.primary!!.enabled)
        val unknown = panels.content(screen(Step.FOCUS, frame(*found), LensState(diopters = null, settled = false, locked = false)))
        assertNotNull(unknown.primary)
        assertFalse("Lock focus without a focus distance", unknown.primary!!.enabled)
    }

    // spec: P7
    @Test
    fun aLockedFocusShowsTheDistanceFromTheBoardPoseNeverFromTheLens() {
        // the lens says 2.5 dpt (40 cm); the board pose at the lock said 26.2 cm
        val lens = LensState(diopters = 2.5f, settled = true, locked = true)
        val measured = panels.content(screen(Step.FOCUS, frame(*found), lens, FocusLock(2.5f, heightMm = 262f)))
        assertEquals(StatusText(ctx).focusLocked(262f), measured.status)
        val unmeasured = panels.content(screen(Step.FOCUS, frame(*found), lens, FocusLock(2.5f, heightMm = null)))
        assertEquals("no pose at the lock, so no distance", str(R.string.focus_locked), unmeasured.status)
        val shown = listOfNotNull(unmeasured.instruction, unmeasured.status, unmeasured.detail, unmeasured.notice?.text).joinToString(" ")
        assertFalse("a distance from the lens value: $shown", shown.contains(" cm"))
    }

    private object Inert : GuidedActions {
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
        override fun sharePly(uri: Uri) = Unit
        override fun next() = Unit
    }
}
