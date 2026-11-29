package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.FrameResult.Calib
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

/** The app's rows of the step × component matrix (docs/workflow.md, section 9). */
class AppStepPolicyTest {
    private val policy = AppStepPolicy()

    private fun at(state: FlowState, holds: Boolean = false, photos: Boolean = true) =
        policy.components(state, photosOn = photos, holdsMeasurements = holds)

    @Test
    fun theSubStateComesFromTheCoreAndTheSession() {
        assertEquals(FlowState.CALIBRATE_COLLECTING, FlowState.of(Step.CALIBRATE, Calib.COLLECTING, false, false, false))
        assertEquals(FlowState.CALIBRATE_SOLVING, FlowState.of(Step.CALIBRATE, Calib.SOLVING, false, false, false))
        assertEquals(FlowState.CALIBRATE_IDLE, FlowState.of(Step.CALIBRATE, Calib.PAUSED, false, false, false))
        assertEquals(FlowState.LASER_COLLECTING, FlowState.of(Step.LASER, Calib.IDLE, true, false, false))
        assertEquals(FlowState.SCAN_PLACE, FlowState.of(Step.SCAN, Calib.IDLE, false, false, false))
        assertEquals(FlowState.SCAN_RUNNING, FlowState.of(Step.SCAN, Calib.IDLE, false, true, true))
        assertEquals(FlowState.SCAN_PAUSED, FlowState.of(Step.SCAN, Calib.IDLE, false, true, false))
        assertEquals(FlowState.SAVED, FlowState.of(Step.DONE, Calib.IDLE, false, false, false))
    }

    @Test
    fun exposureIsAutoCappedPerStep() {
        assertEquals(ExposurePlan.Auto, at(FlowState.BOARD).exposure)
        assertEquals(ExposurePlan.Auto, at(FlowState.FOCUS).exposure)
        assertEquals(ExposurePlan.Capped(8_000_000L), at(FlowState.CALIBRATE_COLLECTING).exposure)
        assertEquals(ExposurePlan.Locked(4_000_000L), at(FlowState.LASER_IDLE).exposure)
        assertEquals(ExposurePlan.Locked(4_000_000L), at(FlowState.SCAN_RUNNING).exposure)
        assertEquals(ExposurePlan.Auto, at(FlowState.SAVED).exposure)
    }

    @Test
    fun theLaserAndScanSubStatesShareOneHeldExposure() {
        // the same plan: switching sub-state keeps what was metered
        assertEquals(at(FlowState.LASER_IDLE).exposure, at(FlowState.LASER_COLLECTING).exposure)
        assertEquals(at(FlowState.SCAN_PLACE).exposure, at(FlowState.SCAN_RUNNING).exposure)
    }

    @Test
    fun theFrameSizeIsLockedWhileAnythingIsMeasuredAtIt() {
        assertEquals(FrameSizeRule.ALLOWED, at(FlowState.BOARD).frameSize)
        assertEquals(FrameSizeRule.ALLOWED, at(FlowState.CALIBRATE_IDLE).frameSize)
        assertEquals(FrameSizeRule.LOCKED, at(FlowState.CALIBRATE_COLLECTING).frameSize)
        assertEquals(FrameSizeRule.LOCKED, at(FlowState.SCAN_PLACE).frameSize)
        // a visit to Focus or the result keeps the size of the session's measurements
        assertEquals(FrameSizeRule.LOCKED, at(FlowState.FOCUS, holds = true).frameSize)
        assertEquals(FrameSizeRule.LOCKED, at(FlowState.SAVED, holds = true).frameSize)
        assertEquals(FrameSizeRule.ALLOWED, at(FlowState.SAVED).frameSize)
    }

    @Test
    fun stillsOnlyWhileScanningWithPhotos() {
        FlowState.entries.forEach { s -> assertEquals(s.name, s == FlowState.SCAN_RUNNING, at(s).stills) }
        assertFalse(at(FlowState.SCAN_RUNNING, photos = false).stills)
    }

    @Test
    fun theGyroRunsFromCalibrationToScan() {
        val off = setOf(FlowState.BOARD, FlowState.FOCUS, FlowState.SAVED)
        FlowState.entries.forEach { s -> assertEquals(s.name, s !in off, at(s).gyroSensor) }
    }

    @Test
    fun theTargetAndTheCoachLineFollowTheMatrix() {
        val target = setOf(FlowState.CALIBRATE_COLLECTING, FlowState.CALIBRATE_SOLVING)
        val coach = setOf(FlowState.LASER_IDLE, FlowState.LASER_COLLECTING, FlowState.SCAN_PLACE, FlowState.SCAN_RUNNING)
        FlowState.entries.forEach { s ->
            assertEquals(s.name, s in target, at(s).calibTarget)
            assertEquals(s.name, s in coach, at(s).coachLine)
        }
        assertTrue(at(FlowState.CALIBRATE_SOLVING).calibTargetFrozen)
    }

    @Test
    fun autofocusOnlyBeforeTheLock() {
        assertEquals(AfRule.CONTINUOUS, at(FlowState.BOARD).afMode)
        assertEquals(AfRule.CONTINUOUS, at(FlowState.FOCUS).afMode)
        assertEquals(AfRule.LOCKED, at(FlowState.CALIBRATE_IDLE).afMode)
        assertEquals(AfRule.LOCKED, at(FlowState.SAVED).afMode)
    }
}
