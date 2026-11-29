package com.rawmechatronics.easyscanner

import android.content.SharedPreferences
import org.junit.Assert.assertEquals
import org.junit.Test

class AppStartTest {

    /** The preference values in a map, as the settings screen and the scanner write them. */
    private class Prefs(val values: MutableMap<String, Any?>) : SharedPreferences.Editor {
        private val pending = mutableMapOf<String, Any?>()
        private fun put(key: String, value: Any?): SharedPreferences.Editor {
            pending[key] = value
            return this
        }
        override fun putString(key: String, value: String?) = put(key, value)
        override fun putStringSet(key: String, set: MutableSet<String>?) = put(key, set)
        override fun putInt(key: String, value: Int) = put(key, value)
        override fun putLong(key: String, value: Long) = put(key, value)
        override fun putFloat(key: String, value: Float) = put(key, value)
        override fun putBoolean(key: String, value: Boolean) = put(key, value)
        override fun remove(key: String) = put(key, null)
        override fun clear(): SharedPreferences.Editor {
            values.clear()
            return this
        }
        override fun commit(): Boolean {
            apply()
            return true
        }
        override fun apply() {
            values.putAll(pending)
            pending.clear()
        }
    }

    /** The lens mode the camera's repeating request is built with, read from [values]. */
    private fun lensAtOpen(values: Map<String, Any?>) = LensFocus.of(
        lockRequested = values[AppStart.KEY_MANUAL_FOCUS] == true,
        diopters = (values["focus_tenths"] as Int) / 10f,
        lockable = true,
        maxDiopters = 10f,
    )

    @Test
    fun aLockFromTheLastStartIsNotGivenToTheCamera() {
        // yesterday's session ended with the lens locked at 22 cm
        val values = mutableMapOf<String, Any?>(AppStart.KEY_MANUAL_FOCUS to true, "focus_tenths" to 45)
        assertEquals(LensFocus.Locked(4.5f), lensAtOpen(values))
        AppStart.reset(Prefs(values)).apply()
        assertEquals(LensFocus.Auto, lensAtOpen(values))
        // the focus distance itself stays, for the Settings slider
        assertEquals(45, values["focus_tenths"])
    }

    @Test
    fun aLockMadeInThisSessionReachesTheCamera() {
        val values = mutableMapOf<String, Any?>(AppStart.KEY_MANUAL_FOCUS to false, "focus_tenths" to 30)
        Prefs(values).putBoolean(AppStart.KEY_MANUAL_FOCUS, true).putInt("focus_tenths", 28).apply()
        assertEquals(LensFocus.Locked(2.8f), lensAtOpen(values))
    }

    @Test
    fun theNextStartKnowsWhichStepTheLastOneEndedOn() {
        val values = mutableMapOf<String, Any?>()
        Prefs(values).putString(AppStart.KEY_LAST_STEP, Step.LASER.name).apply()
        assertEquals(Step.LASER, values[AppStart.KEY_LAST_STEP]?.let { n -> Step.entries.first { it.name == n } })
        // a start begins at the board again
        AppStart.reset(Prefs(values)).apply()
        assertEquals(Step.BOARD.name, values[AppStart.KEY_LAST_STEP])
    }
}
