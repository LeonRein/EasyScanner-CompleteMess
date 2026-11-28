package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class WizardTest {
    private val none = Readiness(boardConfirmed = false, focusLocked = false, calibrated = false, shapeMeasured = false, planeReady = false)
    private val ready = Readiness(boardConfirmed = true, focusLocked = true, calibrated = true, shapeMeasured = true, planeReady = true)

    @Test
    fun followsTheFirstOpenStep() {
        val w = Wizard()
        assertEquals(Step.BOARD, w.update(none))
        assertEquals(Step.FOCUS, w.update(none.copy(boardConfirmed = true)))
        assertEquals(Step.LASER, w.update(ready.copy(planeReady = false)))
        assertEquals(Step.SCAN, w.update(ready))
    }

    @Test
    fun aBrokenPrerequisiteMovesBack() {
        val w = Wizard()
        w.update(ready)
        // a new focus lock invalidates the calibration (and the plane with it)
        assertEquals(Step.CAMERA, w.update(ready.copy(calibrated = false, planeReady = false)))
    }

    @Test
    fun redoStaysUntilCompleted() {
        val w = Wizard()
        w.update(ready)
        assertTrue(w.open(Step.LASER, ready))
        assertEquals(Step.LASER, w.update(ready))
        w.completed(ready)
        assertEquals(Step.SCAN, w.step)
    }

    @Test
    fun laterStepsWaitForTheirPrerequisites() {
        val w = Wizard()
        val board = none.copy(boardConfirmed = true)
        w.update(board)
        assertFalse(w.open(Step.LASER, board))
        assertFalse(w.open(Step.DONE, ready))
        assertTrue(w.open(Step.BOARD, board))
        assertEquals(Step.BOARD, w.update(board))
    }

    @Test
    fun theFocusOpensFromEveryStepSoALockCanAlwaysBeUndone() {
        val w = Wizard()
        // a fresh start: the board is not confirmed yet, which may need another focus
        assertEquals(Step.BOARD, w.update(none))
        assertTrue(w.open(Step.FOCUS, none))
        // switching to autofocus completes nothing: the focus step stays on screen
        assertEquals(Step.FOCUS, w.update(none))
        // Back returns to the board, and so does locking the focus
        assertTrue(w.back(none))
        assertEquals(Step.BOARD, w.update(none))
        assertTrue(w.open(Step.FOCUS, none))
        w.completed(none.copy(focusLocked = true))
        assertEquals(Step.BOARD, w.step)
        // later steps still wait for their prerequisites
        assertFalse(w.open(Step.CAMERA, none.copy(focusLocked = true)))
        // and from a later step too
        val calibrating = none.copy(boardConfirmed = true, focusLocked = true)
        assertEquals(Step.CAMERA, w.update(calibrating))
        assertTrue(w.open(Step.FOCUS, calibrating))
        assertEquals(Step.FOCUS, w.update(calibrating))
    }

    @Test
    fun theResultStaysUntilANewScan() {
        val w = Wizard()
        w.update(ready)
        w.finished()
        assertEquals(Step.DONE, w.update(ready))
        w.newScan(ready)
        assertEquals(Step.SCAN, w.step)
        w.finished()
        w.newScan(ready.copy(planeReady = false))
        assertEquals(Step.LASER, w.step)
    }

    @Test
    fun backOpensThePreviousStepUntilTheFirst() {
        val w = Wizard()
        val calibrated = ready.copy(planeReady = false)
        assertEquals(Step.LASER, w.update(calibrated))
        assertTrue(w.back(calibrated))
        assertEquals(Step.SHAPE, w.update(calibrated))
        assertTrue(w.back(calibrated))
        assertEquals(Step.CAMERA, w.update(calibrated))
        assertTrue(w.back(calibrated))
        assertTrue(w.back(calibrated))
        assertEquals(Step.BOARD, w.update(calibrated))
        // the first step: Back leaves the app instead
        assertFalse(w.back(calibrated))
        // confirming it again goes on to the first open step
        w.completed(calibrated)
        assertEquals(Step.LASER, w.step)
    }

    @Test
    fun aFreshStartAsksForTheBoardEvenWithEverythingElseSaved() {
        // focus, calibration and plane are saved; the board on the table is not known yet
        assertEquals(Step.BOARD, Wizard().update(ready.copy(boardConfirmed = false)))
    }

    @Test
    fun theBoardIsMeasuredAfterTheCameraAndBeforeTheLaser() {
        val w = Wizard()
        // calibrated in an earlier session: this session's board still needs measuring
        assertEquals(Step.SHAPE, w.update(ready.copy(shapeMeasured = false)))
        assertEquals(Step.SHAPE, w.update(ready.copy(shapeMeasured = false, planeReady = false)))
        assertEquals(Step.SCAN, w.update(ready))
    }
}
