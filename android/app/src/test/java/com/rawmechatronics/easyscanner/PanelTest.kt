package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class PanelTest {

    @Test
    fun progressIsTheShareOfTheTarget() {
        assertEquals(0.35f, Progress.of(7, 20, "7 of 20").fraction!!, 1e-6f)
    }

    @Test
    fun progressPastTheTargetIsAFullBar() {
        assertEquals(1f, Progress.of(25, 20, "").fraction!!, 0f)
    }

    @Test
    fun progressWithoutATargetIsIndeterminate() {
        assertNull(Progress.of(3, 0, "").fraction)
    }
}
