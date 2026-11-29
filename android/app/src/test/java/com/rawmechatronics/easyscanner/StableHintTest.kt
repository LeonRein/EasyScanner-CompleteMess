package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class StableHintTest {

    /** Frames 100 ms apart, as the panel is rendered. */
    private fun StableHint.run(frames: List<String?>, start: Long = 0L): List<String?> =
        frames.mapIndexed { i, w -> update(w, start + 100L * i) }

    @Test
    fun aSingleMissedFrameShowsNothing() {
        val h = StableHint()
        val out = h.run(listOf(null, null, "no laser", null, null, null, null, null, null, null))
        assertEquals(List(10) { null }, out)
    }

    @Test
    fun aHintThatHoldsIsShownAfterHalfASecond() {
        val h = StableHint()
        val out = h.run(List(8) { "no laser" })
        assertNull(out[4])
        assertEquals("no laser", out[5])
        assertEquals("no laser", out[7])
    }

    @Test
    fun aShownHintStaysReadableWhenTheFramesFlicker() {
        val h = StableHint()
        h.run(List(6) { "no board" }) // shown at 500 ms
        // the board comes back and goes again every other frame for a second
        val flicker = h.run(List(10) { if (it % 2 == 0) null else "no board" }, start = 600L)
        assertEquals(List(10) { "no board" }, flicker)
    }

    @Test
    fun aHintGoesOnlyAfterItWasShownForTheHoldTime() {
        val h = StableHint()
        h.update("no board", 0L)
        assertEquals("no board", h.update("no board", 500L))
        // gone from the frames at 600 ms: still shown until 500 + 1500 ms
        assertEquals("no board", h.update(null, 600L))
        assertEquals("no board", h.update(null, 1900L))
        assertNull(h.update(null, 2000L))
    }

    @Test
    fun aNewStableHintReplacesTheOldOneWithoutWaitingForTheHoldTime() {
        val h = StableHint()
        h.update("no board", 0L)
        h.update("no board", 500L)
        h.update("points not kept: moving", 600L)
        assertEquals("points not kept: moving", h.update("points not kept: moving", 1100L))
    }

    @Test
    fun resetForgetsTheShownHint() {
        val h = StableHint()
        h.update("no board", 0L)
        h.update("no board", 500L)
        h.reset()
        assertNull(h.update(null, 600L))
    }
}
