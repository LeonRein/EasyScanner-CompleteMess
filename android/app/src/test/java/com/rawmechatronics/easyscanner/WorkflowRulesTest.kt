package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * The guided flow's rules of docs/workflow.md that the pure logic decides
 * (`Wizard`, `SessionProgress`, `StableLine`, `LensFocus`), one test per
 * rule, each named by its id. Written from the specification, not from the
 * code: a failing test here is a bug in one of them.
 */
class WorkflowRulesTest {
    private val board = "8x10-45"

    /** What the scanner holds at an app start: nothing of this session. */
    private val fresh = ScannerFacts(
        boardKey = board,
        focusLockable = true,
        lockedFocus = null,
        calibrated = false,
        shapeMeasured = false,
        gyroSettled = false,
        planeUsable = false,
    )

    /** The lens locked at the scan distance. */
    private val locked = fresh.copy(lockedFocus = 3.4f)

    /** Everything before the scan done: calibrated, shape measured, gyro fitted, plane fitted. */
    private val ready = locked.copy(calibrated = true, shapeMeasured = true, gyroSettled = true, planeUsable = true)

    /** A session whose user confirmed the board and locked the focus. */
    private fun confirmed() = SessionProgress().apply {
        confirmBoard(board)
        confirmFocus(FocusLock(3.4f, heightMm = 210f))
    }

    /** A wizard driven by [p] through [facts] in turn; the step after the last. */
    private fun Wizard.through(p: SessionProgress, vararg facts: ScannerFacts): Step {
        facts.forEach { update(p.readiness(it)) }
        return step
    }

    // spec: T-nav-first-open, T-1-confirm, T-2-next, T-3-done, T-4-done
    @Test
    fun eachStepThatBecomesDoneMovesTheFlowOn() {
        val p = SessionProgress()
        val w = Wizard()
        assertEquals(Step.BOARD, w.through(p, fresh))
        p.confirmBoard(board)
        w.completed(p.readiness(fresh))
        assertEquals("T-1-confirm: on to the focus", Step.FOCUS, w.step)
        p.confirmFocus(FocusLock(3.4f, 210f))
        w.completed(p.readiness(locked))
        assertEquals("T-2-next: on to the first open step", Step.CALIBRATE, w.step)
        // T-3-done: the accepted solve carries camera, shape and gyro in one go
        p.newCalibration()
        assertEquals(Step.LASER, w.through(p, locked.copy(calibrated = true, shapeMeasured = true, gyroSettled = true)))
        assertEquals("T-4-done: the plane saved", Step.SCAN, w.through(p, ready))
    }

    // spec: T-1-confirm
    @Test
    fun confirmingTheBoardGoesOnToTheFirstOpenStepNotAlwaysTheFocus() {
        val p = confirmed()
        val w = Wizard()
        w.update(p.readiness(ready))
        assertTrue(w.open(Step.BOARD, p.readiness(ready)))
        w.completed(p.readiness(ready))
        assertEquals(Step.SCAN, w.step)
    }

    // spec: T-nav-step-list, T-2-reachable, P3
    @Test
    fun theStepListOpensDoneStepsTheFirstOpenOneAndAlwaysTheFocus() {
        val w = Wizard()
        val r = SessionProgress().readiness(fresh)
        w.update(r)
        assertTrue(w.canOpen(Step.BOARD, r))
        assertTrue("FOCUS opens even before the board is confirmed", w.canOpen(Step.FOCUS, r))
        for (later in listOf(Step.CALIBRATE, Step.LASER, Step.SCAN, Step.DONE)) {
            assertFalse("$later must wait", w.canOpen(later, r))
            assertFalse(w.open(later, r))
        }
        // from every step the focus can be opened
        val p = confirmed()
        for (facts in listOf(locked, locked.copy(calibrated = true, shapeMeasured = true, gyroSettled = true), ready)) {
            val rr = p.readiness(facts)
            val ww = Wizard().apply { update(rr) }
            assertTrue("FOCUS from ${ww.step}", ww.open(Step.FOCUS, rr))
            assertEquals(Step.FOCUS, ww.update(rr))
        }
    }

    // spec: T-nav-back
    @Test
    fun backOpensThePreviousStepAndLeavesOnBoardAndSaved() {
        val p = confirmed()
        val r = p.readiness(ready)
        val w = Wizard().apply { update(r) }
        assertEquals(Step.SCAN, w.step)
        for (expected in listOf(Step.LASER, Step.CALIBRATE, Step.FOCUS, Step.BOARD)) {
            assertTrue(w.back(r))
            assertEquals(expected, w.update(r))
        }
        assertFalse("Back on BOARD leaves the app", w.back(r))
        w.completed(r)
        w.finished()
        assertFalse("Back on SAVED leaves the app", w.back(r))
        assertEquals(Step.DONE, w.step)
    }

    // spec: T-nav-redo
    @Test
    fun aDoneStepOpenedAgainStaysUntilItCompletesAgainOrAStepBeforeItBreaks() {
        val p = confirmed()
        val w = Wizard().apply { update(p.readiness(ready)) }
        assertTrue(w.open(Step.LASER, p.readiness(ready)))
        // still done from before: the user has not redone it
        assertEquals(Step.LASER, w.through(p, ready, ready))
        // the re-fit drops the old plane, then saves a new one
        assertEquals(Step.LASER, w.through(p, ready.copy(planeUsable = false)))
        assertEquals(Step.SCAN, w.through(p, ready))
        // opened again, and a step before it breaks: back to that step
        assertTrue(w.open(Step.LASER, p.readiness(ready)))
        assertEquals(Step.FOCUS, w.through(p, ready.copy(lockedFocus = 2.0f, calibrated = false, shapeMeasured = false, planeUsable = false)))
    }

    // spec: T-3-done
    @Test
    fun aSolveThatLandsWhileAnotherStepIsOnScreenDoesNotMoveTheFlow() {
        val p = confirmed()
        val w = Wizard().apply { update(p.readiness(locked)) }
        assertEquals(Step.CALIBRATE, w.step)
        assertTrue(w.open(Step.FOCUS, p.readiness(locked)))
        p.newCalibration()
        assertEquals(Step.FOCUS, w.through(p, locked.copy(calibrated = true, shapeMeasured = true, gyroSettled = true)))
    }

    // spec: T-6-new-scan, T-6-broken
    @Test
    fun savedStaysUntilNewScanOrUntilAStepBeforeTheScanBreaks() {
        val p = confirmed()
        val w = Wizard().apply { update(p.readiness(ready)) }
        w.finished()
        assertEquals(Step.DONE, w.through(p, ready, ready))
        w.newScan(p.readiness(ready))
        assertEquals("T-6-new-scan: back to the scan, steps 1–4 stay done", Step.SCAN, w.step)
        w.finished()
        // T-6-broken: another board in the settings while SAVED is on screen
        assertEquals(Step.BOARD, w.through(p, ready.copy(boardKey = "8x8-45", calibrated = false, planeUsable = false)))
    }

    // spec: T-expert-leave
    @Test
    fun leavingExpertModeResumesAtTheFirstOpenStepAndKeepsSaved() {
        val p = confirmed()
        val w = Wizard().apply { update(p.readiness(ready)) }
        assertTrue(w.open(Step.CALIBRATE, p.readiness(ready)))
        w.resume(p.readiness(ready))
        assertEquals("a step being redone is left", Step.SCAN, w.step)
        w.finished()
        w.resume(p.readiness(ready))
        assertEquals("a finished scan's SAVED stays", Step.DONE, w.step)
    }

    // spec: T-expert-counts
    @Test
    fun calibrationsAndPlanesSavedInExpertModeCount() {
        // the core reports a calibration and a plane of this process, whichever mode made them
        val r = confirmed().readiness(ready)
        assertTrue(r.calibrated)
        assertTrue(r.planeReady)
        assertEquals(Step.SCAN, r.firstOpen)
    }

    // spec: I-process-start, P1, L-start
    @Test
    fun anAppStartDoesNoStepWhateverTheSettingsHold() {
        // the settings still hold the board and a lens lock from the last process
        val p = SessionProgress()
        val r = p.readiness(fresh.copy(lockedFocus = 3.4f))
        assertFalse(r.boardConfirmed)
        assertFalse("a lock left by an earlier process does not count", r.focusLocked)
        assertEquals(Step.BOARD, r.firstOpen)
        assertEquals(Step.BOARD, Wizard().update(r))
    }

    // spec: I-board-changed, T-1-other-board
    @Test
    fun anotherBoardUndoesTheBoardAndWhatWasMeasuredOnItButNotTheFocus() {
        val p = confirmed()
        val w = Wizard().apply { update(p.readiness(ready)) }
        // the core drops the calibration and the plane with the board
        val other = ready.copy(boardKey = "8x8-45", calibrated = false, shapeMeasured = false, planeUsable = false)
        val r = p.readiness(other)
        assertFalse(r.boardConfirmed)
        assertTrue("the focus lock belongs to the object distance and stays", r.focusLocked)
        assertFalse(r.shapeMeasured)
        assertEquals(Step.BOARD, w.update(r))
        p.confirmBoard("8x8-45")
        assertEquals("then straight to the calibration", Step.CALIBRATE, w.through(p, other))
    }

    // spec: I-focus-changed, T-2-lock-replaces
    @Test
    fun anotherFocusUndoesTheFocusAndEverythingAfterIt() {
        val p = confirmed()
        val w = Wizard().apply { update(p.readiness(ready)) }
        val relocked = ready.copy(lockedFocus = 2.9f, calibrated = false, shapeMeasured = false, planeUsable = false)
        assertEquals(Step.FOCUS, w.through(p, relocked))
        p.confirmFocus(FocusLock(2.9f, 260f))
        assertEquals(Step.CALIBRATE, w.through(p, relocked))
        // unlocked: the same
        assertEquals(Step.FOCUS, w.through(p, relocked.copy(lockedFocus = null)))
    }

    // spec: I-new-calibration
    @Test
    fun aNewCalibrationUndoesThePlaneAndAnExpertAdoptAlsoTheShape() {
        val p = confirmed()
        val w = Wizard().apply { update(p.readiness(ready)) }
        assertTrue(w.open(Step.CALIBRATE, p.readiness(ready)))
        // a guided solve: it carries its own shape; the plane fitted through the old K is gone
        p.newCalibration()
        w.completed(p.readiness(ready.copy(planeUsable = false)))
        assertEquals(Step.LASER, w.step)
        // an expert adopt: the core reports the shape unmeasured until it is re-measured
        p.newCalibration()
        assertEquals(Step.CALIBRATE, w.through(p, ready.copy(shapeMeasured = false, planeUsable = false)))
        assertEquals(Step.LASER, w.through(p, ready.copy(planeUsable = false)))
    }

    // spec: I-board-moved, I-laser-moved, I-plane-refit
    @Test
    fun eventsThatUndoNoStepLeaveTheFlowWhereItIs() {
        val p = confirmed()
        val w = Wizard().apply { update(p.readiness(ready)) }
        // the board moved: the core re-measures the shape; the step stays done meanwhile
        assertEquals(Step.SCAN, w.through(p, ready.copy(shapeMeasured = false), ready))
        // the laser moved: the scan pauses, the plane stays (the scan step points to LASER itself)
        assertEquals(Step.SCAN, w.through(p, ready))
        // the plane fitted again: a new plane is ready at once
        assertEquals(Step.SCAN, w.through(p, ready.copy(planeUsable = false), ready))
    }

    // spec: P4
    @Test
    fun onlyAResultThatIsGoneMovesTheFlowBackAndThenToTheFirstStepNotDone() {
        val p = confirmed()
        val w = Wizard().apply { update(p.readiness(ready)) }
        // frames that change no result (an exposure change, a pause and resume) never move the flow
        repeat(5) { assertEquals(Step.SCAN, w.update(p.readiness(ready))) }
        // each result the core reports gone sends the flow to the first step that is no longer done
        val gone = listOf(
            ready.copy(planeUsable = false) to Step.LASER,
            ready.copy(calibrated = false, planeUsable = false) to Step.CALIBRATE,
        )
        for ((facts, back) in gone) {
            assertEquals("after $facts", back, w.update(p.readiness(facts)))
            assertEquals("back with everything done", Step.SCAN, w.update(p.readiness(ready)))
        }
    }

    // spec: T-3-remeasure
    @Test
    fun remeasuringTheBoardKeepsTheCalibrationAndWaitsForTheNewShape() {
        val p = confirmed()
        val w = Wizard().apply { update(p.readiness(ready)) }
        assertTrue(w.open(Step.CALIBRATE, p.readiness(ready)))
        p.forgetShape()
        // frames from before the core forgot the shape still report it measured
        assertEquals(Step.CALIBRATE, w.through(p, ready, ready.copy(shapeMeasured = false)))
        assertTrue(p.readiness(ready.copy(shapeMeasured = false)).calibrated)
        w.completed(p.readiness(ready))
        assertEquals(Step.SCAN, w.step)
    }

    // spec: T-2-lock-from-settings
    @Test
    fun aLockSetInSettingsIsOfferedAndCountsOnlyWhenKept() {
        val p = SessionProgress().apply { confirmBoard(board) }
        assertTrue(p.offersLockToKeep(locked))
        assertFalse(p.readiness(locked).focusLocked)
        p.confirmFocus(FocusLock(3.4f, null))
        assertFalse(p.offersLockToKeep(locked))
        assertTrue(p.readiness(locked).focusLocked)
    }

    // spec: T-2-fixed
    @Test
    fun aCameraWithoutManualFocusHasNothingToLock() {
        val r = SessionProgress().apply { confirmBoard(board) }.readiness(fresh.copy(focusLockable = false))
        assertTrue(r.focusLocked)
        assertEquals(Step.CALIBRATE, r.firstOpen)
        // the camera not open yet: nothing is known, nothing is done
        assertFalse(SessionProgress().apply { confirmBoard(board) }.readiness(fresh.copy(focusLockable = null)).focusLocked)
    }

    // spec: T-2-unlock, P2
    @Test
    fun theLensIsLockedOnlyWhenAsked() {
        assertEquals(LensFocus.Auto, LensFocus.of(lockRequested = false, diopters = 3.4f, lockable = true, maxDiopters = 10f))
        assertEquals(LensFocus.Locked(3.4f), LensFocus.of(lockRequested = true, diopters = 3.4f, lockable = true, maxDiopters = 10f))
        assertEquals(LensFocus.Auto, LensFocus.of(lockRequested = true, diopters = 3.4f, lockable = false, maxDiopters = 10f))
    }

    // spec: P9
    @Test
    fun aNoticeAppearsAfterAHoldStaysReadableAndGoesAfterItsCause() {
        val line = StableLine<String>()
        assertNull(line.update("hold still", 0))
        assertNull("not before 0.6 s", line.update("hold still", 599))
        assertEquals("hold still", line.update("hold still", 600))
        // its cause clears at once: it stays at least 2.5 s
        assertEquals("hold still", line.update(null, 700))
        assertEquals("hold still", line.update(null, 3099))
        // and goes 0.8 s after its cause, once read
        assertNull(line.update(null, 3100 + 800))
        // a single frame asking for something else shows nothing
        assertNull(line.update("board not found", 4000))
        assertNull(line.update(null, 4033))
        assertNull(line.update(null, 5000))
        // one notice at a time: another replaces it only once the first was read
        line.update("hold still", 6000)
        assertEquals("hold still", line.update("hold still", 6600))
        line.update("board not found", 6700)
        assertEquals("hold still", line.update("board not found", 7300))
        assertEquals("board not found", line.update("board not found", 9100))
    }
}
