package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.CalibrationStatus.Action
import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.H
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class CalibrationStatusTest {

    private fun status(state: Int, count: Int = 0, missing: Int = 0, exhausted: Boolean = false, rejection: Int = 0) =
        CalibrationStatus.of(
            FrameResult(H.LEN).apply {
                data.fill(Float.NaN)
                data[H.CALIB_STATE] = state.toFloat()
                data[H.CALIB_COUNT] = count.toFloat()
                data[H.CALIB_TARGET] = 64f
                data[H.CALIB_REJECTION] = rejection.toFloat()
                data[H.CALIB_MISSING_SIDES] = missing.toFloat()
                data[H.CALIB_EXHAUSTED] = if (exhausted) 1f else 0f
                length = H.LEN
            }
        )

    @Test
    fun theBoardMovesTooFastOnlyAboveTheLimit() {
        fun moving(speed: Float) = CalibrationStatus.of(
            FrameResult(H.LEN).apply {
                data.fill(Float.NaN)
                data[H.VIEW_SPEED] = speed
                data[H.VIEW_SPEED_MAX] = 150f
                length = H.LEN
            }
        ).moving
        assertTrue(moving(400f))
        assertFalse(moving(60f))
        assertFalse("unknown is not moving", moving(Float.NaN))
    }

    @Test
    fun aBoardInViewWithTooFewSharpCornersIsBlurred() {
        fun status(corners: Int, sharp: Int, speed: Float = 50f) = CalibrationStatus.of(
            FrameResult(H.LEN).apply {
                data.fill(Float.NaN)
                data[H.CALIB_STATE] = Calib.COLLECTING.toFloat()
                data[H.N_CORNERS] = corners.toFloat()
                data[H.CALIB_SHARP_CORNERS] = sharp.toFloat()
                data[H.VIEW_SPEED] = speed
                data[H.VIEW_SPEED_MAX] = 150f
                length = H.LEN
            }
        )
        assertTrue(status(20, 3).blurred)
        assertFalse("enough sharp corners", status(20, 12).blurred)
        assertFalse("too little of the board for any view", status(5, 0).blurred)
        assertFalse("moving says hold still instead", status(20, 3, speed = 400f).blurred)
    }

    @Test
    fun theMainButtonFollowsTheState() {
        assertEquals(Action.START, status(Calib.IDLE).action)
        assertEquals(Action.PAUSE, status(Calib.COLLECTING, 10).action)
        assertEquals(Action.WAIT, status(Calib.SOLVING, 64).action)
        assertEquals(Action.RESUME, status(Calib.PAUSED, 10).action)
        assertEquals(Action.START_AGAIN, status(Calib.SAVED).action)
    }

    @Test
    fun aRejectionAddsViewsUntilTheSetIsFull() {
        val rejected = status(Calib.REJECTED, 64, rejection = Calib.REJECT_FOCAL_UNCERTAIN)
        assertEquals(Action.ADD_VIEWS, rejected.action)
        assertEquals(Calib.REJECT_FOCAL_UNCERTAIN, rejected.rejection)
        assertEquals(Action.START_OVER, status(Calib.REJECTED, 128, exhausted = true).action)
    }

    @Test
    fun tiltedViewsAreAskedForOnlyOnceTheTargetIsReached() {
        assertFalse(status(Calib.COLLECTING, 30, missing = Calib.SIDE_LEFT).needsTilt)
        assertTrue(status(Calib.COLLECTING, 64, missing = Calib.SIDE_LEFT or Calib.SIDE_ABOVE).needsTilt)
        assertFalse(status(Calib.COLLECTING, 64, missing = 0).needsTilt)
        assertFalse(status(Calib.PAUSED, 64, missing = Calib.SIDE_LEFT).needsTilt)
    }

    @Test
    fun theFrameSizeHoldsWhileViewsWaitForASolve() {
        assertTrue(status(Calib.PAUSED, 12).holdsViews)
        assertTrue(status(Calib.REJECTED, 64).holdsViews)
        assertFalse(status(Calib.SAVED, 0).holdsViews)
        assertFalse(status(Calib.COLLECTING, 0).holdsViews)
    }

    @Test
    fun sideCountsAndUnseenCellsAreReadFromTheHeader() {
        val s = CalibrationStatus.of(
            FrameResult(H.LEN).apply {
                data.fill(Float.NaN)
                data[H.CALIB_STATE] = Calib.COLLECTING.toFloat()
                data[H.CALIB_COUNT] = 64f
                data[H.CALIB_TARGET] = 64f
                data[H.CALIB_MISSING_SIDES] = 0f
                data[H.CALIB_SIDE_VIEWS] = (3 or (15 shl 8) or (1 shl 12)).toFloat()
                data[H.CALIB_SIDE_NEED] = 4f
                data[H.CALIB_CELLS_MISSING] = (1 or (1 shl 11)).toFloat()
                data[H.CALIB_GRID] = (4 + 16 * 3).toFloat()
                length = H.LEN
            }
        )
        assertEquals(3, s.viewsFrom(Calib.SIDE_LEFT))
        assertEquals(0, s.viewsFrom(Calib.SIDE_RIGHT))
        assertEquals(15, s.viewsFrom(Calib.SIDE_ABOVE))
        assertEquals(1, s.viewsFrom(Calib.SIDE_BELOW))
        assertEquals(4 to 3, s.gridCols to s.gridRows)
        assertFalse(s.needsTilt)
        assertTrue(s.needsCells)
        assertTrue(s.showsCells)
        // a header without the slots (NaN) reads as nothing collected
        assertEquals(0, status(Calib.COLLECTING, 10).viewsFrom(Calib.SIDE_LEFT))
        assertFalse(status(Calib.COLLECTING, 10).showsCells)
    }
}
