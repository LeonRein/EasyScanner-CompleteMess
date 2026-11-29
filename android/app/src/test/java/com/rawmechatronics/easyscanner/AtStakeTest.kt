package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.H
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/** What a change of board or focus drops (docs/workflow.md, P10). */
class AtStakeTest {
    private fun frame(vararg slots: Pair<Int, Float>) = FrameResult(H.LEN).apply {
        data.fill(Float.NaN)
        slots.forEach { (slot, v) -> data[slot] = v }
        length = H.LEN
    }

    @Test
    fun aFreshSessionHasNothingAtStake() {
        assertTrue(AtStake.of(frame(H.CALIB_STATE to Calib.IDLE.toFloat()), scanOpen = false).isEmpty)
        assertTrue(AtStake.of(null, scanOpen = false).isEmpty)
    }

    @Test
    fun everyMeasurementIsNamed() {
        val r = frame(
            H.CALIB_STATE to Calib.PAUSED.toFloat(), H.CALIB_COUNT to 7f,
            H.K_OK to 1f, H.PLANE_LINES to 4f, H.PLANE_OK to 1f,
        )
        assertEquals(AtStake(7, calibration = true, laserLines = 4, laserPlane = true, openScan = true), AtStake.of(r, scanOpen = true))
    }

    @Test
    fun viewsOfASolvedCalibrationAreNotInProgress() {
        val r = frame(H.CALIB_STATE to Calib.SAVED.toFloat(), H.CALIB_COUNT to 13f, H.K_OK to 1f)
        assertEquals(0, AtStake.of(r, scanOpen = false).calibrationViews)
    }
}
