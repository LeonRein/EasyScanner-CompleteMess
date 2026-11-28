package com.rawmechatronics.easyscanner

import kotlin.math.abs

/**
 * What the scanner holds right now, wherever it comes from: the settings,
 * the calibration files of an earlier session, the latest frame. None of it
 * says that the user did a step in this session.
 */
data class ScannerFacts(
    /** The board in the settings. */
    val boardKey: String?,
    /** The camera can lock its focus; null until the camera is open. */
    val focusLockable: Boolean?,
    /** The focus the lens is locked at (diopters), or null on autofocus. */
    val lockedFocus: Float?,
    /** A camera calibration taken at the focus in use is loaded. */
    val calibrated: Boolean,
    /** The board's shape was measured through the calibration in use. */
    val shapeMeasured: Boolean,
    /** A laser plane fitted with the calibration in use is loaded. */
    val planeUsable: Boolean,
)

/**
 * The guided steps the user did in this app session. A step counts as done
 * only through the user's own action since the app started: confirming the
 * board, locking (or keeping) the focus, calibrating or accepting a saved
 * calibration, letting the board shape be measured, calibrating or accepting
 * the laser. Settings, files and defaults from earlier sessions never finish
 * a step by themselves: the board on the table, the lens focus and the laser
 * in its holder may all have changed since. Pure logic, no Android calls.
 */
class SessionProgress {
    private var confirmedBoard: String? = null
    private var confirmedFocus: Float? = null
    private var calibrationAccepted = false
    private var shapeMeasured = false
    private var planeAccepted = false

    /** The user confirmed that the board [key] lies on the table. */
    fun confirmBoard(key: String) {
        confirmedBoard = key
        // the board on the table is measured anew, whatever was measured before
        shapeMeasured = false
    }

    /** The user locked the focus at [diopters], or kept the lock found at the start. */
    fun confirmFocus(diopters: Float) {
        confirmedFocus = diopters
    }

    /** A camera calibration was saved in this session, or the user chose the saved one. */
    fun acceptCalibration() {
        calibrationAccepted = true
    }

    /** The board was moved or the user asked to measure it again. */
    fun forgetShape() {
        shapeMeasured = false
    }

    /** A laser plane was saved in this session, or the user chose the saved one. */
    fun acceptPlane() {
        planeAccepted = true
    }

    /**
     * The steps done, given what the scanner holds now. An acceptance whose
     * object is gone (another focus retires the calibration, a new
     * calibration the plane) is dropped: coming back to it is a choice again.
     */
    fun readiness(f: ScannerFacts): Readiness {
        val board = f.boardKey != null && f.boardKey == confirmedBoard
        val focus = when (f.focusLockable) {
            null -> false
            // nothing to lock on this camera: nothing to do
            false -> true
            true -> focusConfirmed(f)
        }
        if (!f.calibrated) calibrationAccepted = false
        if (!f.planeUsable) planeAccepted = false
        val calibrated = f.calibrated && calibrationAccepted
        if (board && calibrated && f.shapeMeasured) shapeMeasured = true
        return Readiness(
            boardConfirmed = board,
            focusLocked = focus,
            calibrated = calibrated,
            shapeMeasured = shapeMeasured,
            planeReady = f.planeUsable && planeAccepted,
        )
    }

    /** A saved camera calibration the user has not accepted yet in this session. */
    fun offersSavedCalibration(f: ScannerFacts) = f.calibrated && !calibrationAccepted

    /** A saved laser plane the user has not accepted yet in this session. */
    fun offersSavedPlane(f: ScannerFacts) = f.planeUsable && !planeAccepted

    /** A focus lock from an earlier session the user has not confirmed yet. */
    fun offersSavedFocus(f: ScannerFacts) = f.focusLockable == true && f.lockedFocus != null && !focusConfirmed(f)

    /** The lens is locked at the focus the user locked or kept in this session. */
    private fun focusConfirmed(f: ScannerFacts): Boolean {
        val locked = f.lockedFocus ?: return false
        return confirmedFocus?.let { abs(it - locked) <= FOCUS_TOLERANCE } == true
    }

    private companion object {
        /** Focus values are kept in tenths of a diopter. */
        const val FOCUS_TOLERANCE = 0.05f
    }
}
