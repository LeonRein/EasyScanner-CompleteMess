package com.rawmechatronics.easyscanner.journey

import android.os.Looper
import android.provider.MediaStore
import android.view.View
import android.view.ViewGroup
import com.rawmechatronics.easyscanner.MainActivity
import com.rawmechatronics.easyscanner.R
import org.robolectric.Shadows.shadowOf
import org.robolectric.shadows.ShadowPopupMenu
import org.robolectric.shadows.ShadowToast

/**
 * The field tape of the debug build (docs/field-tape.md) as a tester meets
 * it: the *Mark problem* button is there while the tape runs, a tap on it
 * answers with a short toast, and a long press saves the tapes. Where the
 * button sits among the other controls is the overlap check's job
 * ([Journey]); this checks what it does.
 *
 * The save goes through Robolectric's content resolver, so it proves the
 * tape is finished, zipped and handed to Downloads, not that a phone's
 * MediaStore takes it.
 */
internal class FieldTapeCheck(private val activity: MainActivity, private val watcher: Watcher) {
    private val label = activity.getString(R.string.dev_mark_problem)
    private var missingReported = false
    private var markedAt: Double? = null
    private var toastsAtMark = 0

    /** What the mark answered, once it has. */
    var markAnswer: String? = null
        private set

    /** What the save answered, once it has. */
    var saveAnswer: String? = null
        private set

    /** The *Mark problem* button, while it is on screen. */
    fun button(): View? = find(activity.window.decorView)

    /** Every frame of the calibration: the button must be there; [markAt] s in, the person marks a problem. */
    fun calibrating(t: Double, markAt: Double): Finding? {
        val b = button()
        if (b == null) {
            if (missingReported) return null
            missingReported = true
            return watcher.report(t, "tape-no-button", true, "The field tape is on, but there is no Mark problem button in the calibration")
        }
        if (markedAt == null && t >= markAt) {
            toastsAtMark = ShadowToast.shownToastCount()
            markedAt = t
            b.performClick()
        }
        return null
    }

    /** Every frame after the mark: it must answer with a toast within [ANSWER_S]. */
    fun answer(t: Double): Finding? {
        val at = markedAt ?: return null
        if (markAnswer != null) return null
        if (ShadowToast.shownToastCount() > toastsAtMark) {
            markAnswer = ShadowToast.getTextOfLatestToast()
            return null
        }
        if (t - at < ANSWER_S) return null
        markAnswer = "(none)"
        return watcher.report(t, "tape-mark-silent", true, "A tap on Mark problem gave no answer within ${ANSWER_S.toInt()} s")
    }

    /** At the end: long press, *Save tapes to Downloads*, and wait for its answer. */
    fun save(t: Double): Finding? {
        val b = button() ?: return watcher.report(t, "tape-no-button", true, "No Mark problem button left to save the tapes with")
        val toasts = ShadowToast.shownToastCount()
        b.performLongClick()
        val menu = ShadowPopupMenu.getLatestPopupMenu()
            ?: return watcher.report(t, "tape-save-menu", true, "A long press on Mark problem opened no menu")
        val item = menu.menu.getItem(0)
        shadowOf(menu).onMenuItemClickListener.onMenuItemClick(item)
        // the tape is finished on the core's thread and zipped on a thread of its own
        val main = shadowOf(Looper.getMainLooper())
        val deadline = System.nanoTime() + SAVE_WAIT_S * 1_000_000_000L
        while (ShadowToast.shownToastCount() == toasts && System.nanoTime() < deadline) {
            main.idle()
            Thread.sleep(50)
        }
        val answer = if (ShadowToast.shownToastCount() > toasts) ShadowToast.getTextOfLatestToast() else null
        // TapeExport writes through the application's resolver
        val inserted = shadowOf(activity.applicationContext.contentResolver).insertStatements
            .filter { it.uri == MediaStore.Downloads.EXTERNAL_CONTENT_URI }
            .mapNotNull { it.contentValues.getAsString(MediaStore.Downloads.DISPLAY_NAME) }
        saveAnswer = "${answer ?: "(none)"}; handed to Downloads: ${inserted.joinToString().ifEmpty { "nothing" }}"
        val saved = answer?.let { SAVED.find(it) }
        return if (saved == null || saved.groupValues[1] != saved.groupValues[2] || saved.groupValues[1] == "0" || inserted.isEmpty()) {
            watcher.report(t, "tape-save-failed", true, "Saving the tapes: $saveAnswer")
        } else {
            null
        }
    }

    private fun find(v: View): View? {
        if (v.isShown && v.contentDescription == label) return v
        if (v is ViewGroup) for (i in 0 until v.childCount) find(v.getChildAt(i))?.let { return it }
        return null
    }

    private companion object {
        /** A tap must be answered this soon (s of the journey's clock). */
        const val ANSWER_S = 2.0
        /** How long the save may take (s of real time). */
        const val SAVE_WAIT_S = 30L
        val SAVED = Regex("""(\d+) of (\d+) tapes saved""")
    }
}
