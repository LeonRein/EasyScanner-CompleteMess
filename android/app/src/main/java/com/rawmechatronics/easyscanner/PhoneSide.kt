package com.rawmechatronics.easyscanner

import kotlin.math.roundToInt

/**
 * A side or corner of the phone as the user holds it (portrait, screen up):
 * what a calibration target asks to lower toward the table.
 */
enum class PhoneSide {
    RIGHT, BOTTOM_RIGHT, BOTTOM, BOTTOM_LEFT, LEFT, TOP_LEFT, TOP, TOP_RIGHT;

    companion object {
        /**
         * The side of the phone in direction [frameDeg] of the analysis
         * frame (0 = +x, 90 = +y), for a camera whose frames are turned by
         * [sensorOrientation] degrees clockwise onto the portrait screen,
         * as the preview shows them. The back camera's preview is not
         * mirrored, so a direction on screen is the same direction of the
         * phone's body.
         */
        fun of(frameDeg: Float, sensorOrientation: Int): PhoneSide {
            val screenDeg = ((frameDeg + sensorOrientation) % 360f + 360f) % 360f
            return entries[(screenDeg / 45f).roundToInt() % entries.size]
        }
    }
}
