package com.rawmechatronics.easyscanner

/** The guided flow's steps, in the order a first scan needs them. */
enum class Step { BOARD, FOCUS, CAMERA, SHAPE, LASER, SCAN, DONE }

/** What the guided flow needs to know, refreshed from every frame result. */
data class Readiness(
    /**
     * The user confirmed, since the app started, that the board in the
     * settings is the one on the table: a new print or another board can lie
     * there at every start, so this is never carried over.
     */
    val boardConfirmed: Boolean,
    /** The lens focus is locked, or the camera has no manual focus to lock. */
    val focusLocked: Boolean,
    /** A camera calibration taken at this focus is saved. */
    val calibrated: Boolean,
    /**
     * The board's shape was measured, through the camera calibration in
     * use, since the board was confirmed: the board may lie a little
     * differently every time, so a shape from an earlier session does not count.
     */
    val shapeMeasured: Boolean,
    /** A laser plane fitted with this calibration is saved. */
    val planeReady: Boolean,
) {
    fun done(s: Step) = when (s) {
        Step.BOARD -> boardConfirmed
        Step.FOCUS -> focusLocked
        Step.CAMERA -> calibrated
        Step.SHAPE -> shapeMeasured
        Step.LASER -> planeReady
        Step.SCAN, Step.DONE -> false
    }

    /** The first step still to do: everything before it holds. */
    val firstOpen get() = Step.entries.first { !done(it) }
}

/**
 * The step on screen. It follows the scanner's state — a step that becomes
 * done moves on, one whose prerequisite breaks (a new focus invalidates the
 * calibration) moves back — except while the user re-does a finished step,
 * which stays until it completes again. Pure logic, no Android calls.
 */
class Wizard {
    var step = Step.BOARD
        private set

    /** The user opened a finished step to do it again. */
    private var redoing = false

    fun update(r: Readiness): Step {
        if (step != Step.DONE && !redoing) step = r.firstOpen
        return step
    }

    /**
     * The user tapped [s]: any finished step or the first open one can be
     * opened; later ones wait for their prerequisites. The focus opens from
     * every step: a lock that blurs the board must never hide behind the
     * board step it blurs.
     */
    fun open(s: Step, r: Readiness): Boolean {
        val first = r.firstOpen
        if (s == Step.DONE || s > first && s != Step.FOCUS) return false
        step = s
        redoing = s != first
        return true
    }

    /**
     * Back: open the step before the one on screen, to check or re-do it.
     * False on the first step and on the result, where Back leaves.
     */
    fun back(r: Readiness): Boolean {
        if (step == Step.BOARD || step == Step.DONE) return false
        return open(Step.entries[step.ordinal - 1], r)
    }

    /** The step on screen did what it is for (confirmed, locked, saved). */
    fun completed(r: Readiness) {
        redoing = false
        update(r)
    }

    /** The scan is finished and saved. */
    fun finished() {
        step = Step.DONE
        redoing = false
    }

    /** Leave the result for a new scan. */
    fun newScan(r: Readiness) {
        step = Step.SCAN
        redoing = false
        update(r)
    }
}
