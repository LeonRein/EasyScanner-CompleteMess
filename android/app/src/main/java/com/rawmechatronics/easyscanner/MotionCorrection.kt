package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.FrameResult.Gyro
import com.rawmechatronics.easyscanner.FrameResult.H

/**
 * What the gyro and the rolling-shutter correction do for the frames, in the
 * terms the user needs: both run by themselves, but the user has to know
 * whether they are in use, and has to turn the phone a little for the gyro
 * to calibrate. Fed every frame result; pure logic, no Android calls.
 *
 * The core reports the correction per frame, and a frame without a motion
 * estimate (the board just came into view) is not corrected even where the
 * correction works. So the correction counts as unavailable only after
 * [WINDOW] posed frames in a row went uncorrected.
 */
class MotionCorrection {

    /** The state the screen shows. */
    enum class State {
        /** Nothing known yet: no board seen since the start. */
        UNKNOWN,
        /** The gyro is calibrating; turning the phone completes it. */
        GYRO_CALIBRATING,
        /** Gyro and rolling-shutter correction are in use. */
        FULL,
        /** The gyro is in use; the camera reports no row readout time, so the shear is not corrected. */
        GYRO_ONLY,
        /** This camera's clock does not match the gyro's: the shear is corrected from the board poses alone. */
        BOARD_ONLY,
        /** Neither the gyro nor a rolling-shutter correction is available. */
        NONE,
    }

    private var posedFrames = 0
    private var sinceCorrected = Int.MAX_VALUE

    /** Written on the processing thread, read by the panels on the UI thread. */
    @Volatile
    var state = State.UNKNOWN
        private set

    fun update(r: FrameResult): State {
        if (r.flag(H.DETECTED)) {
            posedFrames++
            sinceCorrected = if (r.flag(H.RS_CORRECTED)) 0 else sinceCorrected.saturatingInc()
        }
        if (posedFrames == 0) return state
        val corrected = when {
            sinceCorrected < WINDOW -> true
            posedFrames >= WINDOW -> false
            else -> null
        }
        state = when (r[H.GYRO_STATE].toInt()) {
            Gyro.CALIBRATING -> State.GYRO_CALIBRATING
            Gyro.PLATFORM_MOUNT, Gyro.FITTED_MOUNT -> when (corrected) {
                false -> State.GYRO_ONLY
                else -> State.FULL
            }
            else -> when (corrected) {
                true -> State.BOARD_ONLY
                false -> State.NONE
                null -> state
            }
        }
        return state
    }

    /**
     * The calibration step may finish as far as the motion goes: the gyro is
     * calibrated, or it is known that there is none to calibrate (no
     * samples for [WINDOW] posed frames: no gyro the scanner can use).
     */
    val settled get() = state != State.UNKNOWN && state != State.GYRO_CALIBRATING

    /** A new camera: what was known belongs to the old one. */
    fun reset() {
        posedFrames = 0
        sinceCorrected = Int.MAX_VALUE
        state = State.UNKNOWN
    }

    private fun Int.saturatingInc() = if (this == Int.MAX_VALUE) this else this + 1

    companion object {
        /** Posed frames without a correction before it counts as unavailable: 2 s at 30 fps. */
        const val WINDOW = 60
    }
}
