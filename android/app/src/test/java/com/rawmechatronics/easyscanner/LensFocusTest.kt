package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Test

class LensFocusTest {

    @Test
    fun autofocusUnlessALockIsAskedForAndPossible() {
        assertEquals(LensFocus.Auto, LensFocus.of(lockRequested = false, diopters = 3f, lockable = true, maxDiopters = 10f))
        // a fixed-focus camera has nothing to lock
        assertEquals(LensFocus.Auto, LensFocus.of(lockRequested = true, diopters = 3f, lockable = false, maxDiopters = 10f))
        assertEquals(LensFocus.Locked(3f), LensFocus.of(lockRequested = true, diopters = 3f, lockable = true, maxDiopters = 10f))
    }

    @Test
    fun aLockStaysWithinTheLensRange() {
        assertEquals(LensFocus.Locked(8f), LensFocus.of(lockRequested = true, diopters = 9.5f, lockable = true, maxDiopters = 8f))
        assertEquals(LensFocus.Locked(0f), LensFocus.of(lockRequested = true, diopters = -1f, lockable = true, maxDiopters = 8f))
    }
}
