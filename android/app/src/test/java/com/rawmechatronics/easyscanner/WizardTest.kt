package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class WizardTest {
    private val none = Readiness.NONE
    private val ready = Readiness(
        boardConfirmed = true,
        focusLocked = true,
        calibrated = true,
        shapeMeasured = true,
        gyroReady = true,
        planeReady = true,
    )
    private val calibrating = none.copy(boardConfirmed = true, focusLocked = true)

    @Test
    fun followsTheFirstOpenStep() {
        val w = Wizard()
        assertEquals(Step.BOARD, w.update(none))
        assertEquals(Step.FOCUS, w.update(none.copy(boardConfirmed = true)))
        assertEquals(Step.CALIBRATE, w.update(calibrating))
        assertEquals(Step.LASER, w.update(ready.copy(planeReady = false)))
        assertEquals(Step.SCAN, w.update(ready))
    }

    @Test
    fun theCalibrationStepEndsWithTheLastOfItsThreeMeasurements() {
        val w = Wizard()
        // the camera is solved first; the same movement finishes the shape and the gyro
        assertEquals(Step.CALIBRATE, w.update(calibrating.copy(calibrated = true)))
        assertEquals(Step.CALIBRATE, w.update(calibrating.copy(calibrated = true, shapeMeasured = true)))
        assertEquals(Step.CALIBRATE, w.update(calibrating.copy(calibrated = true, gyroReady = true)))
        assertEquals(Step.LASER, w.update(calibrating.copy(calibrated = true, shapeMeasured = true, gyroReady = true)))
    }

    @Test
    fun aBrokenPrerequisiteMovesBack() {
        val w = Wizard()
        w.update(ready)
        // a new focus lock ends the calibration and the plane fitted through it
        assertEquals(Step.CALIBRATE, w.update(ready.copy(calibrated = false, shapeMeasured = false, planeReady = false)))
    }

    @Test
    fun aRedoneStepStaysUntilItIsDoneAgain() {
        val w = Wizard()
        w.update(ready)
        assertTrue(w.open(Step.LASER, ready))
        // still done from before: the user has not redone it yet
        assertEquals(Step.LASER, w.update(ready))
        // a re-fit drops the old plane for a moment, then holds the new one
        assertEquals(Step.LASER, w.update(ready.copy(planeReady = false)))
        assertEquals(Step.SCAN, w.update(ready))
    }

    @Test
    fun theResultGoesBackWhenAStepBeforeTheScanBreaks() {
        val w = Wizard()
        w.update(ready)
        w.finished()
        assertEquals(Step.DONE, w.update(ready))
        // another board in the settings while the result is on screen
        assertEquals(Step.BOARD, w.update(ready.copy(boardConfirmed = false, calibrated = false, shapeMeasured = false, planeReady = false)))
    }

    @Test
    fun leavingExpertModeResumesAtTheFirstOpenStep() {
        val w = Wizard()
        w.update(ready)
        assertTrue(w.open(Step.FOCUS, ready))
        w.resume(ready)
        assertEquals(Step.SCAN, w.step)
        // a finished scan's result stays on screen
        w.finished()
        w.resume(ready)
        assertEquals(Step.DONE, w.step)
    }

    @Test
    fun aRedoEndsWhenItsUserCompletesIt() {
        val w = Wizard()
        w.update(ready)
        assertTrue(w.open(Step.LASER, ready))
        assertEquals(Step.LASER, w.update(ready))
        w.completed(ready)
        assertEquals(Step.SCAN, w.step)
    }

    @Test
    fun aRedoGoesBackWhenAStepBeforeItBreaks() {
        val w = Wizard()
        w.update(ready)
        assertTrue(w.open(Step.LASER, ready))
        // the calibration is gone while the laser step is open: back to it
        assertEquals(Step.CALIBRATE, w.update(ready.copy(calibrated = false, shapeMeasured = false, planeReady = false)))
        // the lens unlocked too: the focus comes first
        assertEquals(Step.FOCUS, w.update(ready.copy(focusLocked = false, calibrated = false, planeReady = false)))
    }

    @Test
    fun laterStepsWaitForTheirPrerequisites() {
        val w = Wizard()
        val board = none.copy(boardConfirmed = true)
        w.update(board)
        assertFalse(w.open(Step.LASER, board))
        assertFalse(w.open(Step.CALIBRATE, board))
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
        assertFalse(w.open(Step.CALIBRATE, none.copy(focusLocked = true)))
        // and from a later step too
        assertEquals(Step.CALIBRATE, w.update(calibrating))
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
        assertEquals(Step.CALIBRATE, w.update(calibrated))
        assertTrue(w.back(calibrated))
        assertEquals(Step.FOCUS, w.update(calibrated))
        assertTrue(w.back(calibrated))
        assertEquals(Step.BOARD, w.update(calibrated))
        // the first step: Back leaves the app instead
        assertFalse(w.back(calibrated))
        // confirming it again goes on to the first open step
        w.completed(calibrated)
        assertEquals(Step.LASER, w.step)
    }

    @Test
    fun everyStartAsksForTheBoardFirst() {
        assertEquals(Step.BOARD, Wizard().update(ready.copy(boardConfirmed = false)))
    }
}
