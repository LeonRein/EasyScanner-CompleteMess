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

    /** Preference key of the guided step last on screen, for the next start (`L-process-killed`). */
    const val KEY_LAST_STEP = "last_step"

    /** Start a session: the settings it begins without. */
    fun begin(prefs: SharedPreferences) = reset(prefs.edit()).apply()

    /** The settings an app start resets, written to [e]. */
    fun reset(e: SharedPreferences.Editor): SharedPreferences.Editor =
        e.putBoolean(KEY_MANUAL_FOCUS, false).putString(KEY_LAST_STEP, Step.BOARD.name)

    /**
     * The guided step on screen when the last session ended, null when none
     * was recorded. Read before [begin], which starts the new one at the board.
     */
    fun lastStep(prefs: SharedPreferences): Step? =
        prefs.getString(KEY_LAST_STEP, null)?.let { name -> Step.entries.firstOrNull { it.name == name } }

    /** The guided step on screen now, for the next start to know where this session ended. */
    fun recordStep(prefs: SharedPreferences, step: Step) = prefs.edit().putString(KEY_LAST_STEP, step.name).apply()
}
