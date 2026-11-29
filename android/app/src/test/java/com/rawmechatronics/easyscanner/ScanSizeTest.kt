package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

/** The scan's frame size from the core's benchmark (docs/workflow.md, section 9, `frame_size`, deviation 18). */
class ScanSizeTest {
    private val sizes = listOf(FrameSize(2560, 1920), FrameSize(1920, 1440), FrameSize(1280, 960), FrameSize(640, 480))

    @Test
    fun theLargestSizeThatReachesTwentyFramesPerSecondIsLocked() {
        val timings = listOf(SizeTiming(sizes[0], 92.0), SizeTiming(sizes[1], 48.0))
        assertEquals(1, ScanSize.pick(sizes, timings))
    }

    @Test
    fun theFullSizeIsKeptWhenItIsFastEnough() {
        assertEquals(0, ScanSize.pick(sizes, listOf(SizeTiming(sizes[0], 31.0))))
    }

    @Test
    fun aBenchmarkCutShortEstimatesTheNextSizesByTheirPixels() {
        // 1920x1440 at 80 ms: 1280x960 has 4/9 of its pixels, about 36 ms
        val timings = listOf(SizeTiming(sizes[0], 140.0), SizeTiming(sizes[1], 80.0))
        assertEquals(2, ScanSize.pick(sizes, timings))
    }

    @Test
    fun aPhoneTooSlowForEverySizeGetsTheSmallest() {
        val timings = sizes.map { SizeTiming(it, 400.0) }
        assertEquals(sizes.lastIndex, ScanSize.pick(sizes, timings))
    }

    @Test
    fun noTimingPicksNothing() {
        assertNull(ScanSize.pick(sizes, emptyList()))
        assertNull(ScanSize.pick(sizes, listOf(SizeTiming(FrameSize(800, 600), 10.0))))
    }
}
