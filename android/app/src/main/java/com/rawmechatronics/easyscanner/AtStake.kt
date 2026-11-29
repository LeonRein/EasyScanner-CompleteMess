package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.FrameResult.H

/**
 * What the session has measured that a change of board or focus would drop
 * (docs/workflow.md, P10, `T-1-other-board`, `T-2-lock-replaces`,
 * `T-2-unlock`). The question before such a change names every part of it.
 * Pure logic, no Android calls.
 */
data class AtStake(
    /** Calibration views collected for a solve still to come. */
    val calibrationViews: Int,
    /** A camera calibration of this session. */
    val calibration: Boolean,
    /** Laser lines collected for a plane still to come. */
    val laserLines: Int,
    /** A laser plane of this session. */
    val laserPlane: Boolean,
    /** A scan session is open. */
    val openScan: Boolean,
) {
    /** Nothing would be lost: the change needs no question. */
    val isEmpty get() = calibrationViews == 0 && !calibration && laserLines == 0 && !laserPlane && !openScan

    companion object {
        val NOTHING = AtStake(0, calibration = false, laserLines = 0, laserPlane = false, openScan = false)

        /** What the core holds after frame [r], and whether a scan session is open on this side. */
        fun of(r: FrameResult?, scanOpen: Boolean): AtStake {
            if (r == null) return NOTHING.copy(openScan = scanOpen)
            val views = CalibrationStatus.of(r).takeIf { it.holdsViews }?.count ?: 0
            return AtStake(
                calibrationViews = views,
                calibration = r.flag(H.K_OK),
                // a fitted plane clears its lines: any left are a fit in progress
                laserLines = r[H.PLANE_LINES].takeUnless { it.isNaN() }?.toInt() ?: 0,
                laserPlane = r.flag(H.PLANE_OK),
                openScan = scanOpen,
            )
        }
    }
}
