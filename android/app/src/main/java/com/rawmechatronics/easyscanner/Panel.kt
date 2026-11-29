package com.rawmechatronics.easyscanner

import androidx.annotation.DrawableRes
import com.rawmechatronics.easyscanner.FrameResult.H

/**
 * What the scanner screen's bottom panel shows for the current guided step or
 * expert mode, as plain data: the activity builds it from the latest frame and
 * [PanelView] puts it on screen. Every field but [instruction] is optional
 * and hidden when absent.
 */
data class PanelContent(
    /** "Step 3 of 5" above the title; null in expert mode. */
    val stepLabel: String? = null,
    /** The step's name; null in expert mode, where the mode toggle names it. */
    val title: String? = null,
    /** What to do now, in one or two short sentences. */
    val instruction: String,
    /** The long explanation behind the help button. */
    val help: String? = null,
    /** How far the running step has come. */
    val progress: Progress? = null,
    /** A large figure the step is about, e.g. the scan's point count. */
    val metric: String? = null,
    /**
     * The step's essential live state (what holds, what is missing), shown
     * with the instruction and the progress, so it is never scrolled away.
     */
    val status: String? = null,
    /** Secondary live state, below everything essential; may need scrolling on a small screen. */
    val detail: String? = null,
    /** Something that needs the user's attention before going on. */
    val notice: Notice? = null,
    /**
     * What the step is asking for now, e.g. the calibration's pose: when it
     * changes, a notice still held about the last one is dropped at once.
     */
    val topic: Any? = null,
    /**
     * The step's main action; none while the step runs by itself with
     * nothing for the user to press (its progress says what goes on).
     */
    val primary: PanelAction?,
    val secondary: PanelAction? = null,
    /** Rare or destructive actions, behind the overflow button (destructive ones confirm first). */
    val overflow: List<PanelAction> = emptyList(),
)

/** One button of the panel. [run] is called on the UI thread. */
class PanelAction(
    val label: String,
    val enabled: Boolean = true,
    @DrawableRes val icon: Int? = null,
    val run: () -> Unit,
)

/** A determinate bar when [fraction] is known (0..1), an indeterminate one otherwise. */
data class Progress(val fraction: Float?, val label: String) {
    companion object {
        /** [done] of [target], clamped to a full bar; indeterminate without a target. */
        fun of(done: Int, target: Int, label: String) =
            Progress(if (target > 0) (done.toFloat() / target).coerceIn(0f, 1f) else null, label)
    }
}

/**
 * The panel's one notice. [rank] orders notices that compete for the slot:
 * a higher one replaces a lower one at once, any other waits until the shown
 * one has been read ([StableLine]).
 */
data class Notice(val text: String, val level: Level, val rank: Int = 0) {
    enum class Level { INFO, WARNING }

    /** Its first line, what to do now: the panel keeps a notice short enough to fit (principle P6). */
    val lead get() = copy(text = text.substringBefore('\n'))

    /** The lines after the first, for the panel's secondary detail; null for a one-line notice. */
    val rest get() = text.substringAfter('\n', "").ifEmpty { null }
}

/** The pill over the top-left corner of the camera picture: is the board in view? */
data class BoardStatus(val label: String, val kind: Kind) {
    /** [BLURRED]: the confirmed board is there, but too blurred for a pose: the phone moves. */
    enum class Kind { FOUND, MISMATCH, BLURRED, NONE }

    companion object {
        /**
         * What the frame [r] says about the board. Markers of another board
         * are a mismatch at any time. Before the board is confirmed
         * ([boardConfirmed]), markers without a pose may also be another
         * layout; once it is confirmed they are this board, blurred by
         * motion, as is a board lost while the view moves fast.
         */
        fun kindOf(r: FrameResult, boardConfirmed: Boolean): Kind {
            val markersOnly = !r.flag(H.DETECTED) && r[H.N_MARKERS] >= GuidedPanels.MISMATCH_MARKERS
            return when {
                r[H.FOREIGN_MARKERS] >= GuidedPanels.FOREIGN_MARKERS -> Kind.MISMATCH
                r.flag(H.DETECTED) -> Kind.FOUND
                markersOnly && !boardConfirmed -> Kind.MISMATCH
                boardConfirmed && (markersOnly || r.viewMoving) -> Kind.BLURRED
                else -> Kind.NONE
            }
        }
    }
}
