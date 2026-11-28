package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Every guided step's entry and exit, from a fresh install and from the
 * state an earlier session left behind: no step the user has to do is ever
 * done without their action in this session.
 */
class SessionProgressTest {
    private val fresh = ScannerFacts(
        boardKey = "8x8-45",
        focusLockable = true,
        lockedFocus = null,
        calibrated = false,
        shapeMeasured = false,
        planeUsable = false,
    )

    /** What an earlier session leaves: the focus lock in the settings, both calibrations on disk. */
    private val restored = fresh.copy(lockedFocus = 2.9f, calibrated = true, shapeMeasured = true, planeUsable = true)

    private fun stepOf(p: SessionProgress, f: ScannerFacts, w: Wizard = Wizard()) = w.update(p.readiness(f))

    @Test
    fun aFreshInstallStartsAtTheBoardAndWaitsThere() {
        val p = SessionProgress()
        assertEquals(Step.BOARD, stepOf(p, fresh))
        // the camera not open yet: the focus step cannot count as done either
        assertFalse(p.readiness(fresh.copy(focusLockable = null)).focusLocked)
    }

    @Test
    fun aRestoredSessionStartsAtTheBoardWithEveryStepOpen() {
        val p = SessionProgress()
        val r = p.readiness(restored)
        assertFalse(r.boardConfirmed)
        assertFalse("a focus lock from an earlier session is not this session's", r.focusLocked)
        assertFalse("a saved calibration waits for the user's choice", r.calibrated)
        assertFalse(r.shapeMeasured)
        assertFalse("a saved laser plane waits for the user's choice", r.planeReady)
        assertEquals(Step.BOARD, stepOf(p, restored))
    }

    @Test
    fun eachStepOfARestoredSessionNeedsItsOwnAction() {
        val p = SessionProgress()
        val w = Wizard()
        assertEquals(Step.BOARD, stepOf(p, restored, w))
        p.confirmBoard("8x8-45")
        assertEquals(Step.FOCUS, stepOf(p, restored, w))
        assertTrue(p.offersSavedFocus(restored))
        p.confirmFocus(2.9f)
        assertFalse(p.offersSavedFocus(restored))
        assertEquals(Step.CAMERA, stepOf(p, restored, w))
        assertTrue(p.offersSavedCalibration(restored))
        p.acceptCalibration()
        // the shape measured before the board was confirmed is not taken over
        assertEquals(Step.SHAPE, stepOf(p, restored.copy(shapeMeasured = false), w))
        assertEquals(Step.LASER, stepOf(p, restored, w))
        assertTrue(p.offersSavedPlane(restored))
        p.acceptPlane()
        assertEquals(Step.SCAN, stepOf(p, restored, w))
    }

    @Test
    fun aFreshInstallGoesThroughEveryStepByTheUsersActions() {
        val p = SessionProgress()
        val w = Wizard()
        p.confirmBoard("8x8-45")
        assertEquals(Step.FOCUS, stepOf(p, fresh, w))
        val locked = fresh.copy(lockedFocus = 3.0f)
        // locked in Settings, not in the step: still the step's to do
        assertEquals(Step.FOCUS, stepOf(p, locked, w))
        p.confirmFocus(3.0f)
        assertEquals(Step.CAMERA, stepOf(p, locked, w))
        assertFalse(p.offersSavedCalibration(locked))
        val calibrated = locked.copy(calibrated = true)
        p.acceptCalibration()
        assertEquals(Step.SHAPE, stepOf(p, calibrated, w))
        val shaped = calibrated.copy(shapeMeasured = true)
        assertEquals(Step.LASER, stepOf(p, shaped, w))
        p.acceptPlane()
        assertEquals(Step.SCAN, stepOf(p, shaped.copy(planeUsable = true), w))
    }

    @Test
    fun anotherBoardOrFocusReopensItsStep() {
        val p = SessionProgress()
        p.confirmBoard("8x8-45")
        p.confirmFocus(2.9f)
        assertFalse(p.readiness(restored.copy(boardKey = "8x10-45")).boardConfirmed)
        assertFalse(p.readiness(restored.copy(lockedFocus = 2.0f)).focusLocked)
        assertTrue(p.readiness(restored).focusLocked)
        // a camera without a lockable focus has nothing to do in that step
        assertTrue(SessionProgress().readiness(fresh.copy(focusLockable = false)).focusLocked)
    }

    @Test
    fun anAcceptanceEndsWithWhatItAccepted() {
        val p = SessionProgress()
        p.confirmBoard("8x8-45")
        p.confirmFocus(2.9f)
        p.acceptCalibration()
        p.acceptPlane()
        assertTrue(p.readiness(restored).planeReady)
        // another focus retires the calibration and the plane met through it
        p.readiness(restored.copy(lockedFocus = 2.0f, calibrated = false, planeUsable = false))
        p.confirmFocus(2.9f)
        val back = p.readiness(restored)
        assertFalse("coming back to the saved calibration is a choice again", back.calibrated)
        assertFalse(back.planeReady)
        assertTrue(p.offersSavedCalibration(restored))
    }

    @Test
    fun aMovedBoardIsMeasuredAgain() {
        val p = SessionProgress()
        p.confirmBoard("8x8-45")
        p.confirmFocus(2.9f)
        p.acceptCalibration()
        assertTrue(p.readiness(restored).shapeMeasured)
        p.forgetShape()
        assertFalse(p.readiness(restored.copy(shapeMeasured = false)).shapeMeasured)
        p.confirmBoard("8x8-45")
        assertFalse("confirming the board again measures it anew", p.readiness(restored.copy(shapeMeasured = false)).shapeMeasured)
    }
}
