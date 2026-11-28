package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Test

class PhoneSideTest {

    @Test
    fun framesTurnedByNinetyDegreesNameThePortraitSides() {
        // a back camera with sensorOrientation 90: the frame's +x points to
        // the bottom of the portrait screen, its +y to the left
        assertEquals(PhoneSide.BOTTOM, PhoneSide.of(0f, 90))
        assertEquals(PhoneSide.LEFT, PhoneSide.of(90f, 90))
        assertEquals(PhoneSide.TOP, PhoneSide.of(180f, 90))
        assertEquals(PhoneSide.RIGHT, PhoneSide.of(270f, 90))
        assertEquals(PhoneSide.BOTTOM_LEFT, PhoneSide.of(45f, 90))
        assertEquals(PhoneSide.TOP_RIGHT, PhoneSide.of(225f, 90))
    }

    @Test
    fun otherOrientationsAndOddAnglesSnapToTheNearestSide() {
        assertEquals(PhoneSide.RIGHT, PhoneSide.of(0f, 0))
        assertEquals(PhoneSide.TOP, PhoneSide.of(0f, 270))
        assertEquals(PhoneSide.RIGHT, PhoneSide.of(-10f, 0))
        assertEquals(PhoneSide.RIGHT, PhoneSide.of(350f + 360f, 0))
        assertEquals(PhoneSide.BOTTOM_RIGHT, PhoneSide.of(30f, 0))
    }
}
