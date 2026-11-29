package com.rawmechatronics.easyscanner

/** The guided flow's steps, in the order a scan needs them (docs/workflow.md, section 3). */
enum class Step { BOARD, FOCUS, CALIBRATE, LASER, SCAN, DONE }

/** What the guided flow needs to know, refreshed from every frame result. */
data class Readiness(
    /**
     * The user confirmed, since the app started, that the board in the
     * settings is the one on the table: a new print or another board can lie
     * there at every start, so this is never carried over.
     */
    val boardConfirmed: Boolean,
    /** The user locked the lens in this session, or the camera has no manual focus to lock. */
    val focusLocked: Boolean,
    /** A camera calibration was saved in this session at the focus in use. */
    val calibrated: Boolean,
    /**
     * The board's shape in this placement was measured through that
     * calibration: the board may lie a little differently every time, so a
     * shape from an earlier session does not count.
     */
    val shapeMeasured: Boolean,
    /** The gyro is calibrated, or the phone has none the scanner can use. */
    val gyroReady: Boolean,
    /** A laser plane was fitted in this session through the calibration in use. */
    val planeReady: Boolean,
) {
    fun done(s: Step) = when (s) {
        Step.BOARD -> boardConfirmed
        Step.FOCUS -> focusLocked
        // one pass measures all three; it is done when the last one is
        Step.CALIBRATE -> calibrated && shapeMeasured && gyroReady
        Step.LASER -> planeReady
        Step.SCAN, Step.DONE -> false
    }

    /** The first step still to do: everything before it holds. */
    val firstOpen get() = Step.entries.first { !done(it) }

    companion object {
        /** Nothing done: the state of every app start. */
        val NONE = Readiness(
            boardConfirmed = false,
            focusLocked = false,
            calibrated = false,
            shapeMeasured = false,
            gyroReady = false,
            planeReady = false,
        )
    }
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

    /** The user opened a step other than the first open one, to do it again or out of order. */
    private var redoing = false

    /** Whether the step being redone was done at the last update. */
    private var redoneWasDone = false

    /** The first open step when the user opened the one being redone. */
    private var firstOpenAtOpen = Step.BOARD

    /**
     * The step for [r]. A step being redone stays on screen until it is
     * done again (it went undone, then done: re-measured, re-calibrated), or
     * until a step before it breaks, which the flow goes back to.
     */
    fun update(r: Readiness): Step {
        // the result stays on screen until New scan, unless a step before the scan broke
        if (step == Step.DONE && r.firstOpen >= Step.SCAN) return step
        if (redoing) {
            val done = r.done(step)
            // a step that held when the user opened this one broke: go back to it
            val brokenBefore = r.firstOpen < step && r.firstOpen < firstOpenAtOpen
            if (brokenBefore || done && !redoneWasDone) redoing = false
            redoneWasDone = done
        }
        if (!redoing) step = r.firstOpen
        return step
    }

    /**
     * Whether the step list lets the user open [s]: any finished step and
     * the first open one, and the focus from every step, since a lock that
     * blurs the board must never hide behind the step it blurs.
     */
    fun canOpen(s: Step, r: Readiness) = s != Step.DONE && (s <= r.firstOpen || s == Step.FOCUS)

    /** The user tapped [s] in the step list; false when [canOpen] says no. */
    fun open(s: Step, r: Readiness): Boolean {
        if (!canOpen(s, r)) return false
        step = s
        redoing = s != r.firstOpen
        redoneWasDone = r.done(s)
        firstOpenAtOpen = r.firstOpen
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

    /** The step on screen did what it is for (confirmed, locked, saved): the flow goes on. */
    fun completed(r: Readiness) {
        redoing = false
        update(r)
    }

    /**
     * Back from expert mode: the flow picks up at the first open step, not
     * at a step that was being redone before; a finished scan's result stays.
     */
    fun resume(r: Readiness) {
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
