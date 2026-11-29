package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Every guided step's entry and exit (docs/workflow.md, section 3): no step
 * the user has to do is ever done without their action in this session.
 */
class SessionProgressTest {
    private val fresh = ScannerFacts(
        boardKey = "8x8-45",
        focusLockable = true,
        lockedFocus = null,
        calibrated = false,
        shapeMeasured = false,
        gyroSettled = false,
        planeUsable = false,
    )

    /** Everything the core and the camera can hold at once: locked, calibrated, measured, plane fitted. */
    private val held = fresh.copy(lockedFocus = 2.9f, calibrated = true, shapeMeasured = true, gyroSettled = true, planeUsable = true)

    private fun stepOf(p: SessionProgress, f: ScannerFacts, w: Wizard = Wizard()) = w.update(p.readiness(f))

    @Test
    fun everySessionStartsAtTheBoardAndWaitsThere() {
        val p = SessionProgress()
        assertEquals(Step.BOARD, stepOf(p, fresh))
        // the camera not open yet: the focus step cannot count as done either
        assertFalse(p.readiness(fresh.copy(focusLockable = null)).focusLocked)
    }

    @Test
    fun aLockFromTheSettingsIsOfferedButNotTaken() {
        val p = SessionProgress()
        p.confirmBoard("8x8-45")
        val locked = fresh.copy(lockedFocus = 3.0f)
        assertEquals(Step.FOCUS, stepOf(p, locked))
        assertTrue(p.offersLockToKeep(locked))
        p.confirmFocus(FocusLock(3.0f, heightMm = 250f))
        assertFalse(p.offersLockToKeep(locked))
        assertEquals(FocusLock(3.0f, 250f), p.focusLock)
        assertEquals(Step.CALIBRATE, stepOf(p, locked))
    }

    @Test
    fun aSessionGoesThroughEveryStepByTheUsersActions() {
        val p = SessionProgress()
        val w = Wizard()
        p.confirmBoard("8x8-45")
        assertEquals(Step.FOCUS, stepOf(p, fresh, w))
        val locked = fresh.copy(lockedFocus = 3.0f)
        p.confirmFocus(FocusLock(3.0f, null))
        assertEquals(Step.CALIBRATE, stepOf(p, locked, w))
        val calibrated = locked.copy(calibrated = true)
        p.newCalibration()
        assertEquals(Step.CALIBRATE, stepOf(p, calibrated, w))
        val measured = calibrated.copy(shapeMeasured = true, gyroSettled = true)
        assertEquals(Step.LASER, stepOf(p, measured, w))
        assertEquals(Step.SCAN, stepOf(p, measured.copy(planeUsable = true), w))
    }

    @Test
    fun anotherBoardOrFocusReopensItsStep() {
        val p = SessionProgress()
        p.confirmBoard("8x8-45")
        p.confirmFocus(FocusLock(2.9f, null))
        assertFalse(p.readiness(held.copy(boardKey = "8x10-45")).boardConfirmed)
        assertFalse(p.readiness(held.copy(lockedFocus = 2.0f)).focusLocked)
        assertTrue(p.readiness(held).focusLocked)
        // a camera without a lockable focus has nothing to do in that step
        assertTrue(SessionProgress().readiness(fresh.copy(focusLockable = false)).focusLocked)
    }

    @Test
    fun theShapeCountsOnlyThroughThisCalibrationAndThisBoard() {
        val p = SessionProgress()
        // measured before the board was confirmed: not this placement's
        assertFalse(p.readiness(held).shapeMeasured)
        p.confirmBoard("8x8-45")
        p.confirmFocus(FocusLock(2.9f, null))
        assertTrue(p.readiness(held).shapeMeasured)
        // the core re-checks it: a shape once measured stays measured
        assertTrue(p.readiness(held.copy(shapeMeasured = false)).shapeMeasured)
        // a new calibration: measured again through it
        p.newCalibration()
        assertFalse(p.readiness(held.copy(shapeMeasured = false)).shapeMeasured)
        assertTrue(p.readiness(held).shapeMeasured)
        // the calibration gone: so is the shape seen through it
        p.readiness(held.copy(calibrated = false))
        assertFalse(p.readiness(held.copy(shapeMeasured = false)).shapeMeasured)
    }

    @Test
    fun measuringAgainWaitsForTheCoreToForgetTheShape() {
        val p = SessionProgress()
        p.confirmBoard("8x8-45")
        p.confirmFocus(FocusLock(2.9f, null))
        assertTrue(p.readiness(held).shapeMeasured)
        p.forgetShape()
        // frames from before the core forgot it still say measured
        assertFalse(p.readiness(held).shapeMeasured)
        assertFalse(p.readiness(held.copy(shapeMeasured = false)).shapeMeasured)
        // measured anew
        assertTrue(p.readiness(held).shapeMeasured)
    }

    @Test
    fun theCoreJudgesTheCalibrationsAndTheGyro() {
        val p = SessionProgress()
        p.confirmBoard("8x8-45")
        p.confirmFocus(FocusLock(2.9f, null))
        val r = p.readiness(held.copy(gyroSettled = false))
        assertTrue(r.calibrated)
        assertTrue(r.planeReady)
        assertFalse(r.gyroReady)
        assertFalse(p.readiness(held.copy(calibrated = false)).calibrated)
        assertFalse(p.readiness(held.copy(planeUsable = false)).planeReady)
    }

    @Test
    fun calibratingAgainMeasuresTheShapeAgainBeforeTheFlowGoesOn() {
        // the production path: the old calibration holds until the new solve replaces it
        val p = SessionProgress()
        p.confirmBoard("8x8-45")
        p.confirmFocus(FocusLock(2.9f, 260f))
        val w = Wizard()
        assertEquals(Step.SCAN, stepOf(p, held, w))
        assertTrue(w.open(Step.CALIBRATE, p.readiness(held)))
        assertEquals(Step.CALIBRATE, stepOf(p, held, w))
        // INTRINSICS_SAVED: a new calibration; the core doubts the shape and drops the plane fitted through the old one
        p.newCalibration()
        val solved = held.copy(shapeMeasured = false, planeUsable = false)
        w.completed(p.readiness(solved))
        assertEquals(Step.CALIBRATE, w.step)
        assertEquals(Step.CALIBRATE, stepOf(p, solved, w))
        // the shape re-measured through the new calibration: on to the laser
        assertEquals(Step.LASER, stepOf(p, solved.copy(shapeMeasured = true), w))
    }
}
