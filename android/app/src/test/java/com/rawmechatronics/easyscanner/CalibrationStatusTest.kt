package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.CalibrationStatus.Action
import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.CalibFit
import com.rawmechatronics.easyscanner.FrameResult.CalibPhase
import com.rawmechatronics.easyscanner.FrameResult.H
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class CalibrationStatusTest {

    private fun status(state: Int, count: Int = 0, vararg slots: Pair<Int, Float>) =
        CalibrationStatus.of(
            FrameResult(H.LEN).apply {
                data.fill(Float.NaN)
                data[H.CALIB_STATE] = state.toFloat()
                data[H.CALIB_COUNT] = count.toFloat()
                data[H.CALIB_TARGET] = 13f
                for ((slot, value) in slots) data[slot] = value
                length = H.LEN
            }
        )

    @Test
    fun theMainButtonFollowsTheState() {
        assertEquals(Action.START, status(Calib.IDLE).action)
        assertEquals(Action.PAUSE, status(Calib.COLLECTING, 3).action)
        assertEquals(Action.WAIT, status(Calib.SOLVING, 13).action)
        assertEquals(Action.RESUME, status(Calib.PAUSED, 3).action)
        assertEquals(Action.START_OVER, status(Calib.REJECTED, 13, H.CALIB_EXHAUSTED to 1f).action)
        assertEquals(Action.START_AGAIN, status(Calib.SAVED).action)
    }

    @Test
    fun theTargetAndHowThePhoneStandsAgainstItAreReadFromTheHeader() {
        val s = status(
            Calib.COLLECTING, 4,
            H.CALIB_TARGET_INDEX to 5f,
            H.CALIB_DONE_MASK to 0b01111.toFloat(),
            H.CALIB_SKIPPED_MASK to 0b10000.toFloat(),
            H.CALIB_TILT_DEG to 30f,
            H.CALIB_TILT_TOWARD_DEG to 180f,
            H.CALIB_PHASE to CalibPhase.ALIGNING.toFloat(),
            H.CALIB_FIT to (CalibFit.AIM or CalibFit.TILT).toFloat(),
            H.CALIB_RANGE_HINT to 1f,
            H.CALIB_RANGE_MM to 215f,
        )
        assertEquals(5, s.targetIndex)
        assertEquals(5, s.finished)
        assertFalse(s.squareOn)
        assertFalse(s.firstTarget)
        assertTrue(s.fits(CalibFit.AIM))
        assertFalse(s.fits(CalibFit.RANGE))
        assertTrue(s.fits(CalibFit.TILT))
        assertEquals(1, s.rangeHint)
    }

    @Test
    fun theFirstTargetIsTheOneBeforeTheDistanceIsSet() {
        assertTrue(status(Calib.COLLECTING, 0, H.CALIB_TARGET_INDEX to 0f).firstTarget)
        assertFalse(status(Calib.COLLECTING, 1, H.CALIB_TARGET_INDEX to 1f, H.CALIB_RANGE_MM to 215f).firstTarget)
        // the first pose skipped: the next one still sets the distance
        assertTrue(status(Calib.COLLECTING, 0, H.CALIB_TARGET_INDEX to 1f, H.CALIB_SKIPPED_MASK to 1f).firstTarget)
        assertTrue(status(Calib.COLLECTING, 0, H.CALIB_TARGET_INDEX to 0f, H.CALIB_TILT_DEG to 0f).squareOn)
    }

    @Test
    fun noTargetReadsAsNone() {
        val s = status(Calib.SOLVING, 13)
        assertNull(s.targetIndex)
        assertEquals(CalibPhase.NONE, s.phase)
        assertEquals(0f, s.hold)
    }

    @Test
    fun theFrameSizeHoldsWhileViewsWaitForASolve() {
        assertTrue(status(Calib.PAUSED, 3).holdsViews)
        assertTrue(status(Calib.SOLVING, 13).holdsViews)
        assertFalse(status(Calib.SAVED, 0).holdsViews)
        assertFalse(status(Calib.COLLECTING, 0).holdsViews)
    }
}
