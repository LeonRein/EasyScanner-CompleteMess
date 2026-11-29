package com.rawmechatronics.easyscanner

import android.view.ViewGroup
import androidx.appcompat.app.AppCompatActivity
import androidx.preference.PreferenceFragmentCompat

/**
 * Hooks for the development aids, today the field tape (docs/field-tape.md).
 * Only debug builds implement them (src/debug); in a release build [devTools]
 * does nothing and the aids' code is not in the APK.
 *
 * Every hook is called on the main thread and must return at once.
 */
interface DevTools {
    /** The scanner screen is up: [processor] runs the engine, [topActions] is the row of buttons over the picture. */
    fun attach(activity: AppCompatActivity, processor: FrameProcessor, topActions: ViewGroup) {}

    /** The scanner screen goes away, before the engine is released. */
    fun detach() {}

    /** The scanner screen came to the front or left it. */
    fun lifecycle(state: String) {}

    /** The guided step on screen (called on every render; only changes count). */
    fun step(name: String) {}

    /** The panel as it is shown, with the notice it shows (called on every render; only changes count). */
    fun panel(content: PanelContent, notice: Notice?) {}

    /** The user pressed a panel action. */
    fun tap(label: String) {}

    /** The settings screen is built: the aids add their own settings. */
    fun addSettings(fragment: PreferenceFragmentCompat) {}
}
