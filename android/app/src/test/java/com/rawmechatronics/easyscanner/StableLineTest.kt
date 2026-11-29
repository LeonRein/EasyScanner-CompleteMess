package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class StableLineTest {

    /** Feed [wanted] every 100 ms from [from] to [to] (exclusive); what was shown each time. */
    private fun StableLine<String>.feed(wanted: String?, from: Long, to: Long) =
        (from until to step 100).map { update(wanted, it) }

    @Test
    fun aSingleBadFrameShowsNothing() {
        val line = StableLine<String>()
        assertNull(line.update("board not found", 0))
        assertNull(line.update(null, 33))
        assertNull(line.update("board not found", 66))
        assertNull(line.update(null, 100))
        assertEquals(listOf<String?>(null), line.feed(null, 200, 300))
    }

    @Test
    fun aMessageAppearsWhenItHoldsAndStaysLongEnoughToRead() {
        val line = StableLine<String>()
        val shown = line.feed("hold still", 0, 1000)
        // after 600 ms
        assertNull(shown[5])
        assertEquals("hold still", shown[6])
        // the condition clears at 1000 ms: still shown until 600 + 2500 ms
        val after = line.feed(null, 1000, 4000)
        assertEquals("hold still", after[20])
        assertNull(after.last())
    }

    @Test
    fun flickeringConditionsKeepOneSteadyMessage() {
        val line = StableLine<String>()
        line.feed("too far", 0, 700)
        // the condition flickers on and off every frame for 5 s
        val shown = (700L until 5700L step 33).mapIndexed { i, t -> line.update(if (i % 2 == 0) "too far" else null, t) }
        assertEquals(setOf<String?>("too far"), shown.toSet())
    }

    @Test
    fun anotherMessageWaitsForTheFirstToBeRead() {
        val line = StableLine<String>()
        line.feed("too far", 0, 700)
        val shown = line.feed("hold still", 700, 4000)
        // "too far" appeared at 600 ms: it is read until 3100 ms
        assertEquals("too far", shown[(3000 - 700) / 100])
        assertEquals("hold still", shown.last())
        // never a gap between the two
        assertEquals(0, shown.count { it == null })
    }

    /** Ranked as the calibration's notices are: the board lost outranks holding still. */
    private fun ranked() = StableLine<String>(outranks = { a, b -> rank(a) > rank(b) })

    private fun rank(s: String) = listOf("more poses", "hold still", "board not found").indexOf(s)

    @Test
    fun aMoreImportantMessageReplacesALesserOneAtOnce() {
        val line = ranked()
        line.feed("hold still", 0, 700)
        val shown = line.feed("board not found", 700, 1500)
        // it holds from 700 ms and shows 600 ms later, not after "hold still" was read
        assertEquals("hold still", shown[(1200 - 700) / 100])
        assertEquals("board not found", shown[(1300 - 700) / 100])
    }

    @Test
    fun aLesserMessageWaitsForTheMoreImportantOneToBeRead() {
        val line = ranked()
        line.feed("board not found", 0, 700)
        val shown = line.feed("hold still", 700, 4000)
        assertEquals("board not found", shown[(3000 - 700) / 100])
        assertEquals("hold still", shown.last())
    }

    @Test
    fun twoCausesTakingTurnsNeverMakeTheSlotBlink() {
        val line = ranked()
        line.feed("more poses", 0, 700)
        // hold still and more poses alternate every 300 ms for 6 s
        val shown = (700L until 6700L step 33).map { t -> line.update(if ((t / 300) % 2 == 0L) "hold still" else "more poses", t) }
        // whatever shows, shows for 2.5 s at least
        val changes = shown.zipWithNext().count { (a, b) -> a != b }
        assertTrue("$changes changes", changes <= 6000 / 2500)
        assertEquals(0, shown.count { it == null })
    }
}
