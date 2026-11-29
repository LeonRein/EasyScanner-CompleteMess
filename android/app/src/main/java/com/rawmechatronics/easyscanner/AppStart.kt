package com.rawmechatronics.easyscanner

import android.content.SharedPreferences

/**
 * What every scanning session begins anew (docs/workflow.md, principle P2).
 * The focus lock belongs to the distance the phone was held at when it was
 * locked, and the phone is held anew in every session: so the camera always
 * opens on autofocus, and the guided Focus step stays open until the user
 * locks the focus again. A session is one scanner screen: when the system
 * recreates the screen, its steps, its core and its calibrations start over
 * too, so the lock goes with them rather than outlive the step that set it.
 */
object AppStart {
    /** Preference key of [AppSettings.manualFocus]. */
    const val KEY_MANUAL_FOCUS = "manual_focus"

    /** Start a session: the settings it begins without. */
    fun begin(prefs: SharedPreferences) = reset(prefs.edit()).apply()

    /** The settings an app start resets, written to [e]. */
    fun reset(e: SharedPreferences.Editor): SharedPreferences.Editor = e.putBoolean(KEY_MANUAL_FOCUS, false)
}
