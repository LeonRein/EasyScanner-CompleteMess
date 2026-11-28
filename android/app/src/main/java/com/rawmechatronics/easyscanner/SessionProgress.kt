package com.rawmechatronics.easyscanner

import kotlin.math.abs

/**
 * What the scanner holds right now: the settings, the camera and the latest
 * frame. The settings say nothing about this session; the core's flags do,
 * since it counts only calibrations made in this process (docs/workflow.md,
 * principle P1).
 */
data class ScannerFacts(
    /** The board in the settings. */
    val boardKey: String?,
    /** The camera can lock its focus; null until the camera is open. */
    val focusLockable: Boolean?,
    /** The focus the lens is locked at (diopters), or null on autofocus. */
    val lockedFocus: Float?,
    /** The core holds a camera calibration of this session at the camera and focus in use. */
    val calibrated: Boolean,
    /** The board's shape was measured through the calibration in use. */
    val shapeMeasured: Boolean,
    /** The gyro's state is settled: calibrated, or known to be unusable. */
    val gyroSettled: Boolean,
    /** The core holds a laser plane fitted through exactly that calibration. */
    val planeUsable: Boolean,
)

/** The focus the user locked in this session, and how high above the board the phone was then (mm), when the board was in view. */
data class FocusLock(val diopters: Float, val heightMm: Float?)

/**
 * The guided steps the user did in this session (docs/workflow.md,
 * principle P1). The board and the focus count only through the user's own
 * action on this screen: settings from earlier sessions never finish a
 * step, since the board on the table and the lens may have changed since.
 * The camera calibration and the laser plane are the core's to judge (it
 * counts only its own); the board's shape is followed here, so that a shape
 * once measured through this calibration stays measured while the core
 * re-checks it. Pure logic, no Android calls.
 */
class SessionProgress {
    private var confirmedBoard: String? = null

    /** The focus the user locked in this session. */
    var focusLock: FocusLock? = null
        private set

    private var shapeMeasured = false

    /**
     * The user asked to measure the shape again: frames made before the core
     * forgot it still report it measured, so none counts until one reports
     * it unmeasured.
     */
    private var shapeForgotten = false

    /** The user confirmed that the board [key] lies on the table. */
    fun confirmBoard(key: String) {
        confirmedBoard = key
    }

    /** The user locked the focus. */
    fun confirmFocus(lock: FocusLock) {
        focusLock = lock
    }

    /**
     * The core solved a new camera calibration. The shape measured so far
     * was seen through the old one: it counts again once the core measured
     * it through the new one.
     */
    fun newCalibration() {
        shapeMeasured = false
    }

    /** The user asked to measure the board again; the core is told to forget its shape. */
    fun forgetShape() {
        shapeMeasured = false
        shapeForgotten = true
    }

    /**
     * The steps done, given what the scanner holds now. A shape whose
     * calibration or board is gone is dropped: only measuring it again
     * brings it back.
     */
    fun readiness(f: ScannerFacts): Readiness {
        val board = f.boardKey != null && f.boardKey == confirmedBoard
        val focus = when (f.focusLockable) {
            null -> false
            // nothing to lock on this camera: nothing to do
            false -> true
            true -> focusConfirmed(f)
        }
        val calibrated = f.calibrated
        if (!f.shapeMeasured) shapeForgotten = false
        if (board && calibrated && f.shapeMeasured && !shapeForgotten) shapeMeasured = true
        if (!board || !calibrated) shapeMeasured = false
        return Readiness(
            boardConfirmed = board,
            focusLocked = focus,
            calibrated = calibrated,
            shapeMeasured = shapeMeasured,
            gyroReady = f.gyroSettled,
            planeReady = f.planeUsable,
        )
    }

    /**
     * The lens is locked, but not by the Focus step of this session (in
     * Settings or in expert mode): the step offers to keep that lock.
     */
    fun offersLockToKeep(f: ScannerFacts) = f.focusLockable == true && f.lockedFocus != null && !focusConfirmed(f)

    /** The lens is locked at the focus the user locked or kept in this session. */
    private fun focusConfirmed(f: ScannerFacts): Boolean {
        val locked = f.lockedFocus ?: return false
        return focusLock?.let { abs(it.diopters - locked) <= FOCUS_TOLERANCE } == true
    }

    private companion object {
        /** Focus values are kept in tenths of a diopter. */
        const val FOCUS_TOLERANCE = 0.05f
    }
}
