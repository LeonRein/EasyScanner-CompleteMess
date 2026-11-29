package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.BoardStatus.Kind
import com.rawmechatronics.easyscanner.FrameResult.H
import org.junit.Assert.assertEquals
import org.junit.Test

/** The board chip: "Wrong board?" only where another board is likely, motion blur said as such. */
class BoardStatusTest {

    private fun frame(vararg slots: Pair<Int, Float>) = FrameResult(H.LEN).apply {
        data.fill(Float.NaN)
        length = H.LEN
        data[H.DETECTED] = 0f
        data[H.N_MARKERS] = 0f
        data[H.FOREIGN_MARKERS] = 0f
        for ((slot, v) in slots) data[slot] = v
    }

    private val found = frame(H.DETECTED to 1f, H.N_MARKERS to 24f)
    private val markersOnly = frame(H.N_MARKERS to 12f)
    private val foreign = frame(H.DETECTED to 1f, H.N_MARKERS to 24f, H.FOREIGN_MARKERS to 6f)
    private val turning = frame(H.VIEW_SPEED to 900f, H.VIEW_SPEED_MAX to 75f)

    @Test
    fun markersOfAnotherBoardAreAMismatchAtAnyTime() {
        assertEquals(Kind.MISMATCH, BoardStatus.kindOf(foreign, boardConfirmed = false))
        assertEquals(Kind.MISMATCH, BoardStatus.kindOf(foreign, boardConfirmed = true))
    }

    @Test
    fun markersWithoutAPoseMayBeAnotherLayoutUntilTheBoardIsConfirmed() {
        assertEquals(Kind.MISMATCH, BoardStatus.kindOf(markersOnly, boardConfirmed = false))
    }

    @Test
    fun theConfirmedBoardsMarkersWithoutAPoseAreMotionBlur() {
        assertEquals(Kind.BLURRED, BoardStatus.kindOf(markersOnly, boardConfirmed = true))
    }

    @Test
    fun aBoardLostWhileTheViewTurnsFastIsBlurredNotGone() {
        assertEquals(Kind.BLURRED, BoardStatus.kindOf(turning, boardConfirmed = true))
        // no speed (NaN) and no markers: simply not in view
        assertEquals(Kind.NONE, BoardStatus.kindOf(frame(), boardConfirmed = true))
    }

    @Test
    fun aPoseIsFound() {
        assertEquals(Kind.FOUND, BoardStatus.kindOf(found, boardConfirmed = true))
    }
}
