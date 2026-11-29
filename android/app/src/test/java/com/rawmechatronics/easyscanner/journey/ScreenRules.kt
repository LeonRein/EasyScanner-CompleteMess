package com.rawmechatronics.easyscanner.journey

import com.rawmechatronics.easyscanner.MainActivity
import com.rawmechatronics.easyscanner.R

/**
 * Things the screen must never say at once: two of its parts that
 * contradict each other leave the person not knowing which to believe
 * (the distance ticked while a red notice says the board is blurred at
 * this distance), and a calibration that ends unsaved is the journey
 * failing, whatever the rest of the screen looks like.
 *
 * The texts are the app's own strings, so a reworded message is still
 * matched.
 */
internal class ScreenRules(a: MainActivity) {
    private val distanceOk = "✓ ${a.getString(R.string.calib_check_distance)}"
    private val squareOk = "✓ ${a.getString(R.string.calib_check_square)}"
    /** Notices that blame the distance for a blurred board. */
    private val blurredAtThisDistance = listOf(R.string.calib_blurred, R.string.calib_blurred_first).map(a::getString)
    /** Notices that say the board is not in the picture. */
    private val noBoard = listOf(R.string.stall_no_board, R.string.stall_no_board_at).map { lead(a.getString(it)) }
    private val chipFound = listOf(R.string.board_status_found, R.string.board_status_blurred).map(a::getString)
    private val chipNone = a.getString(R.string.board_status_none)
    /** The calibration ended without a result. */
    private val failed = listOf(
        R.string.camera_rejected_few_views, R.string.camera_rejected_rms, R.string.camera_rejected_implausible,
        R.string.camera_rejected_failed,
    ).map(a::getString)

    /** The rules [s] breaks, as (kind, what the person sees). */
    fun broken(s: Screen): List<Pair<String, String>> {
        val notice = s.notice.orEmpty()
        val out = mutableListOf<Pair<String, String>>()
        if (distanceOk in s.status && blurredAtThisDistance.any { it in notice || it == s.coach }) {
            out += "contradiction-distance" to "\"$distanceOk\" while the notice says \"$notice\""
        }
        if (s.boardStatus in chipFound && noBoard.any(notice::startsWith)) {
            out += "contradiction-board" to "The chip says \"${s.boardStatus}\" while the notice says \"$notice\""
        }
        if (s.boardStatus == chipNone && squareOk in s.status) {
            out += "contradiction-board" to "\"$squareOk\" while the chip says \"$chipNone\""
        }
        if (failed.any { it in notice || it in s.status }) {
            out += "calibration-failed" to "The calibration ended unsaved: \"${notice.ifEmpty { s.status }}\""
        }
        return out
    }

    /** A message's fixed start, before any value filled into it. */
    private fun lead(text: String) = text.substringBefore("%").substringBefore(":").trim()
}
