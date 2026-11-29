package com.rawmechatronics.easyscanner

import androidx.preference.PreferenceFragmentCompat

/**
 * The development aids (docs/workflow.md, P12): *Record sessions* and the
 * debug overlay. They exist only in the debug build. Each build type has
 * its own [DevAids] (`src/debug`, `src/release`); the release one offers
 * none of them, and its core is built without the recording writers.
 */
interface DevAidsApi {
    /** Whether this build has the development aids at all. */
    val available: Boolean

    /** Add their settings to the Settings screen. */
    fun addPreferences(fragment: PreferenceFragmentCompat)

    /** The debug overlay's text for frame [r], or null without the overlay. */
    fun hudText(r: FrameResult, context: HudContext): String?
}

/** What the debug overlay shows besides the frame itself. */
data class HudContext(
    val fps: Double,
    /** The resolution governor's state, or null at a fixed resolution. */
    val resolution: String?,
    /** Where the intrinsics came from (the core's "intrinsics" message). */
    val intrinsics: String,
    /** The core's latest messages, one per line. */
    val messages: List<String>,
)
