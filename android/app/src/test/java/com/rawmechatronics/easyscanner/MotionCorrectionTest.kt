package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.FrameResult.Gyro
import com.rawmechatronics.easyscanner.FrameResult.H
import com.rawmechatronics.easyscanner.MotionCorrection.State
import org.junit.Assert.assertEquals
import org.junit.Test

class MotionCorrectionTest {

    private fun frame(detected: Boolean, gyro: Int, corrected: Boolean) = FrameResult(H.LEN).apply {
        data.fill(Float.NaN)
        data[H.DETECTED] = if (detected) 1f else 0f
        data[H.GYRO_STATE] = gyro.toFloat()
        data[H.RS_CORRECTED] = if (corrected) 1f else 0f
        length = H.LEN
    }

    private fun MotionCorrection.feed(n: Int, detected: Boolean, gyro: Int, corrected: Boolean): State {
        repeat(n - 1) { update(frame(detected, gyro, corrected)) }
        return update(frame(detected, gyro, corrected))
    }

    @Test
    fun nothingIsClaimedBeforeTheBoardWasSeen() {
        val m = MotionCorrection()
        assertEquals(State.UNKNOWN, m.feed(100, detected = false, gyro = Gyro.CALIBRATING, corrected = false))
    }

    @Test
    fun theGyroCalibratesThenBothCorrectionsAreInUse() {
        val m = MotionCorrection()
        assertEquals(State.GYRO_CALIBRATING, m.feed(5, detected = true, gyro = Gyro.CALIBRATING, corrected = true))
        assertEquals(State.FULL, m.feed(1, detected = true, gyro = Gyro.PLATFORM_MOUNT, corrected = true))
        // a few frames without a motion estimate (board just re-acquired) change nothing
        assertEquals(State.FULL, m.feed(10, detected = true, gyro = Gyro.PLATFORM_MOUNT, corrected = false))
    }

    @Test
    fun aCameraWithoutReadoutTimeNeverCorrectsTheShear() {
        val m = MotionCorrection()
        assertEquals(State.GYRO_CALIBRATING, m.feed(30, detected = true, gyro = Gyro.CALIBRATING, corrected = false))
        assertEquals(State.GYRO_ONLY, m.feed(MotionCorrection.WINDOW, detected = true, gyro = Gyro.FITTED_MOUNT, corrected = false))
    }

    @Test
    fun withoutAGyroTheBoardPosesStillCorrectTheShear() {
        val m = MotionCorrection()
        assertEquals(State.BOARD_ONLY, m.feed(3, detected = true, gyro = Gyro.ABSENT, corrected = true))
        val none = MotionCorrection()
        assertEquals(State.UNKNOWN, none.feed(MotionCorrection.WINDOW - 1, detected = true, gyro = Gyro.ABSENT, corrected = false))
        assertEquals(State.NONE, none.feed(1, detected = true, gyro = Gyro.ABSENT, corrected = false))
        none.reset()
        assertEquals(State.UNKNOWN, none.state)
    }
}
