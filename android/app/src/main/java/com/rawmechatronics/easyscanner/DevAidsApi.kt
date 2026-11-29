package com.rawmechatronics.easyscanner

import android.content.Context
import android.view.ViewGroup
import androidx.appcompat.app.AppCompatActivity
import androidx.preference.PreferenceFragmentCompat

/**
 * The development aids (docs/workflow.md, P12): *Record sessions*, the
 * debug overlay, expert mode and the field tape (docs/field-tape.md). They
 * exist only in the debug build. Each build type has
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

    /** Expert mode for the scanner screen, its tabs acting through [actions]; null without it. */
    fun expertMode(ctx: Context, actions: ExpertActions): ExpertMode?

    // What the app shows and does, for the field tape. Each is called on the
    // main thread and returns at once; without the tape they do nothing.

    /** The scanner screen is up: [processor] runs the engine, [topActions] is the row of buttons over the picture. */
    fun attach(activity: AppCompatActivity, processor: FrameProcessor, topActions: ViewGroup) {}

    /** The scanner screen goes away, before the engine is released. */
    fun detach() {}

    /** The scanner screen came to the front ("resume") or left it ("pause"). */
    fun lifecycle(state: String) {}

    /** The guided step on screen (called on every render; only changes count). */
    fun step(name: String) {}

    /** The panel as it is shown, with the notice it shows (called on every render; only changes count). */
    fun panel(content: PanelContent, notice: Notice?) {}

    /** The user pressed a panel action. */
    fun tap(label: String) {}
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
