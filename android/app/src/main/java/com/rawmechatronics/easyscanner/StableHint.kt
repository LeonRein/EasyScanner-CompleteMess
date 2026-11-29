package com.rawmechatronics.easyscanner

/**
 * Keeps a live hint readable. The hint behind it is computed from single
 * frames, and a board or laser line missed for one frame would make it blink
 * on and off ten times a second. A hint is shown only once it has held for
 * [showAfterMs], and once shown it stays for at least [holdMs], even if the
 * frames stop asking for it, so it can be read by someone walking around the
 * object.
 */
class StableHint(private val showAfterMs: Long = SHOW_AFTER_MS, private val holdMs: Long = HOLD_MS) {
    private var candidate: String? = null
    private var candidateSince = 0L
    private var shown: String? = null
    private var shownSince = 0L

    /** The hint to show at [nowMs], given what the latest frame asks for ([wanted], null for none). */
    fun update(wanted: String?, nowMs: Long): String? {
        if (wanted != candidate) {
            candidate = wanted
            candidateSince = nowMs
        }
        val held = nowMs - candidateSince >= showAfterMs
        val shownLongEnough = nowMs - shownSince >= holdMs
        // the frames agree on another hint for long enough; a hint they stopped
        // asking for goes only once it has been readable
        if (wanted != shown && held && (wanted != null || shownLongEnough)) {
            shown = wanted
            shownSince = nowMs
        }
        return shown
    }

    /** Forget everything: the step or mode changed. */
    fun reset() {
        candidate = null
        shown = null
        candidateSince = 0L
        shownSince = 0L
    }

    companion object {
        const val SHOW_AFTER_MS = 500L
        const val HOLD_MS = 1500L
    }
}
