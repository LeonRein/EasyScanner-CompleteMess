package com.rawmechatronics.easyscanner

import android.content.SharedPreferences

/**
 * What every app start begins anew. The focus lock belongs to the distance
 * the phone was held at when it was locked, and the phone is held anew at
 * every start: so the camera always opens on autofocus, and the guided Focus
 * step stays open until the user locks the focus again (or goes back to the
 * focus a saved calibration was taken at). Done once per process, so that a
 * screen the system recreates keeps the lock of the session it belongs to.
 */
object AppStart {
    /** Preference key of [AppSettings.manualFocus]. */
    const val KEY_MANUAL_FOCUS = "manual_focus"

    private var begun = false

    /** Start this process's session; true the first time, when the settings were reset. */
    @Synchronized
    fun begin(prefs: SharedPreferences): Boolean {
        if (begun) return false
        begun = true
        reset(prefs.edit()).apply()
        return true
    }

    /** The settings an app start resets, written to [e]. */
    fun reset(e: SharedPreferences.Editor): SharedPreferences.Editor = e.putBoolean(KEY_MANUAL_FOCUS, false)
}
