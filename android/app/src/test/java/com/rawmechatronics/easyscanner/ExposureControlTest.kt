package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** The exposure row of the matrix made out of Camera2's auto exposure (docs/workflow.md, section 9, `T-4-dark`). */
class ExposureControlTest {
    private fun control() = ExposureControl(manualSensor = true, exposureRangeNs = 10_000L..500_000_000L, isoRange = 50..6400)

    private fun ae(exposureMs: Double, iso: Int) = ExposureReading((exposureMs * 1e6).toLong(), iso, aeConverged = true)

    @Test
    fun autoExposureWithinTheCapIsLeftAlone() {
        val c = control()
        c.setPlan(ExposurePlan.Capped(4_000_000L), 0)
        assertFalse(c.onResult(ae(3.0, 200)))
        assertEquals(ExposureRequest.Auto(0), c.request)
    }

    @Test
    fun autoExposurePastTheCapTradesTimeForGain() {
        val c = control()
        c.setPlan(ExposurePlan.Capped(4_000_000L), 0)
        assertTrue(c.onResult(ae(16.0, 200)))
        assertEquals(ExposureRequest.Manual(4_000_000L, 800), c.request)
        assertTrue(c.needsLuma)
    }

    @Test
    fun theHeldGainFollowsTheSceneAndGivesWayToBrightLight() {
        val c = control()
        c.setPlan(ExposurePlan.Capped(4_000_000L), 0)
        c.onResult(ae(16.0, 200))
        val held = ExposureReading(4_000_000L, 800, aeConverged = false)
        // the first held frame sets the brightness to keep
        assertFalse(c.onLuma(120f, held))
        assertFalse(c.onLuma(118f, held))
        // half as bright: the gain rises by √2 per step
        assertTrue(c.onLuma(60f, held))
        assertEquals(ExposureRequest.Manual(4_000_000L, 1131), c.request)
        // much brighter than the lowest gain can hold at the cap: auto exposure again
        val c2 = control()
        c2.setPlan(ExposurePlan.Capped(4_000_000L), 0)
        c2.onResult(ae(5.0, 60))
        val low = ExposureReading(4_000_000L, 75, aeConverged = false)
        c2.onLuma(100f, low)
        assertTrue(c2.onLuma(400f, low))
        assertEquals(ExposureRequest.Auto(0), c2.request)
    }

    @Test
    fun aLockedPlanHoldsItsFirstMeteringAndDoesNotFollowTheScene() {
        val c = control()
        c.setPlan(ExposurePlan.Locked(4_000_000L), 0)
        // not converged yet: nothing to hold
        assertFalse(c.onResult(ExposureReading(2_500_000L, 300, aeConverged = false)))
        assertEquals(ExposureRequest.Auto(0), c.request)
        // within the cap: auto exposure's own values, held
        assertTrue(c.onResult(ae(2.5, 300)))
        assertEquals(ExposureRequest.Manual(2_500_000L, 300), c.request)
        assertFalse(c.needsLuma)
        // the laser line comes into view: nothing moves
        val held = ExposureReading(2_500_000L, 300, aeConverged = false)
        assertFalse(c.onLuma(200f, held))
        assertFalse(c.onResult(ae(1.0, 100)))
        assertEquals(ExposureRequest.Manual(2_500_000L, 300), c.request)
    }

    @Test
    fun aLockedPlanPastTheCapHoldsTheCapWithTheGainRaised() {
        val c = control()
        c.setPlan(ExposurePlan.Locked(4_000_000L), 0)
        assertTrue(c.onResult(ae(12.0, 200)))
        assertEquals(ExposureRequest.Manual(4_000_000L, 600), c.request)
    }

    @Test
    fun theNextStepMetersAgain() {
        val c = control()
        c.setPlan(ExposurePlan.Locked(4_000_000L), 0)
        c.onResult(ae(2.5, 300))
        // the same plan set again (another sub-state) keeps the hold
        assertFalse(c.setPlan(ExposurePlan.Locked(4_000_000L), 0))
        assertTrue(c.meterAgain())
        assertEquals(ExposureRequest.Auto(0), c.request)
        c.onResult(ae(3.5, 400))
        assertEquals(ExposureRequest.Manual(3_500_000L, 400), c.request)
        // only a held plan meters again
        val capped = control()
        capped.setPlan(ExposurePlan.Capped(4_000_000L), 0)
        assertFalse(capped.meterAgain())
    }

    @Test
    fun aDarkBoardUnderALockedExposureIsMeteredAgainWithMoreTime() {
        val c = control()
        c.setPlan(ExposurePlan.Locked(4_000_000L), 0)
        c.onResult(ae(20.0, 400))
        assertTrue(c.raiseForDarkBoard())
        assertEquals(ExposureRequest.Auto(0), c.request)
        c.onResult(ae(20.0, 400))
        assertEquals(ExposureRequest.Manual(8_000_000L, 1000), c.request)
    }

    @Test
    fun aDarkBoardRaisesTheCapUpToTheCalibrationsCap() {
        val c = control()
        c.setPlan(ExposurePlan.Capped(4_000_000L), 0)
        c.onResult(ae(20.0, 400))
        assertTrue(c.raiseForDarkBoard())
        // metered anew against 8 ms
        assertEquals(ExposureRequest.Auto(0), c.request)
        c.onResult(ae(20.0, 400))
        assertEquals(ExposureRequest.Manual(8_000_000L, 1000), c.request)
        assertFalse(c.raiseForDarkBoard())
    }

    @Test
    fun withoutManualSensorControlItIsAlwaysAuto() {
        val c = ExposureControl(manualSensor = false, exposureRangeNs = null, isoRange = null)
        c.setPlan(ExposurePlan.Capped(4_000_000L), 2)
        assertFalse(c.onResult(ae(16.0, 200)))
        assertEquals(ExposureRequest.Auto(2), c.request)
    }

    @Test
    fun theDarkBoardWatchRaisesOnceASecondAfterTheBoardWasSeen() {
        val w = DarkBoardWatch()
        // never seen before the short exposure: nothing to blame it on
        assertFalse(w.underShort(false, 0))
        assertFalse(w.underShort(false, 2000))
        w.beforeShort(true)
        assertFalse(w.underShort(false, 10_000))
        assertFalse(w.underShort(false, 10_900))
        assertTrue(w.underShort(false, 11_000))
        assertTrue(w.dark)
        assertFalse(w.underShort(false, 11_500))
        assertTrue(w.underShort(false, 12_000))
        // found again: the hint goes
        assertFalse(w.underShort(true, 12_100))
        assertFalse(w.dark)
    }
}
