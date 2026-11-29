package com.rawmechatronics.easyscanner

/**
 * A line of live feedback that stays readable: what the camera sees changes
 * every frame, a message on screen must not.
 *
 * - A new message appears only after its condition has held for
 *   [appearMs] (a single bad frame shows nothing).
 * - Once shown, it stays at least [minShowMs], long enough to read, even
 *   when its condition clears at once.
 * - It goes only after its condition has been gone for [clearMs]; another
 *   message replaces it only after that one has held for [appearMs] and the
 *   shown one has had its [minShowMs], unless the other one [outranks] it:
 *   a more important message replaces a lesser one as soon as it has held
 *   for [appearMs] (docs/workflow.md 4.3, the notice's precedence).
 *
 * Timing follows common guidance for transient indicators (≥ 500 ms to
 * avoid flicker; toasts 2–3 s; ARKit waits up to a second before removing
 * coaching). Pure logic, clocked by the caller, so it is unit tested.
 */
class StableLine<T : Any>(
    private val appearMs: Long = 600,
    private val minShowMs: Long = 2500,
    private val clearMs: Long = 800,
    /** Whether the first message is more important than the second. */
    private val outranks: (T, T) -> Boolean = { _, _ -> false },
) {
    /** The message on screen, and since when. */
    private var shown: T? = null
    private var shownSince = 0L

    /** The latest candidate other than [shown], and since when it holds. */
    private var pending: T? = null
    private var pendingSince = 0L

    /** When the shown message's condition was last true. */
    private var lastSeen = 0L

    /** Feed the message the current state asks for ([wanted], null for none) at [nowMs]; returns what to show. */
    fun update(wanted: T?, nowMs: Long): T? {
        if (wanted != null && wanted == shown) {
            lastSeen = nowMs
            pending = null
            return shown
        }
        if (wanted != pending) {
            pending = wanted
            pendingSince = nowMs
        }
        val current = shown
        val readLongEnough = current == null || nowMs - shownSince >= minShowMs
        val next = pending
        val pendingHeld = next != null && nowMs - pendingSince >= appearMs
        val more = next != null && current != null && outranks(next, current)
        when {
            pendingHeld && (readLongEnough || more) -> {
                shown = pending
                shownSince = nowMs
                lastSeen = nowMs
                pending = null
            }
            // nothing asked for any more, for a while: the line goes
            current != null && readLongEnough && pending == null && nowMs - lastSeen >= clearMs -> shown = null
        }
        return shown
    }

    /** Forget everything, e.g. when the step on screen changes. */
    fun reset() {
        shown = null
        pending = null
    }
}
