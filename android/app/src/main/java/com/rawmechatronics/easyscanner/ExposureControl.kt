package com.rawmechatronics.easyscanner

import kotlin.math.abs
import kotlin.math.ln
import kotlin.math.roundToInt
import kotlin.math.sqrt

/** The exposure fields of one capture request. */
sealed interface ExposureRequest {
    /** The camera's auto exposure, with its compensation in steps. */
    data class Auto(val compensation: Int = 0) : ExposureRequest

    /** Auto exposure off: this exposure time and sensitivity. */
    data class Manual(val exposureNs: Long, val iso: Int) : ExposureRequest
}

/** How one frame was exposed, from its capture result. */
data class ExposureReading(
    val exposureNs: Long,
    val iso: Int,
    /** Auto exposure ran and had converged (it is meaningful as a metering). */
    val aeConverged: Boolean,
)

/**
 * Turns an [ExposurePlan] into capture requests (docs/workflow.md,
 * section 9, row `exposure`). Camera2 has no cap on the auto exposure time,
 * so a cap is made here:
 *
 * - The camera meters with its own auto exposure. When that exposure stays
 *   within the cap, it is used as it is.
 * - When it exceeds the cap, the exposure is set to the cap and the ISO is
 *   raised by the same factor, so the picture keeps its brightness.
 * - While held, the frames' mean brightness keeps the ISO following the
 *   scene. A scene bright enough for the cap at the lowest ISO goes back to
 *   the camera's auto exposure.
 *
 * An [ExposurePlan.Locked] plan holds the first converged metering, at most
 * at the cap, and never follows the scene: exposure and ISO stay put until
 * [meterAgain] (the next step) or a dark board raises the cap. A camera
 * without manual sensor control always runs auto exposure.
 *
 * Pure logic, no Android calls; one thread at a time.
 */
class ExposureControl(
    private val manualSensor: Boolean,
    private val exposureRangeNs: LongRange?,
    private val isoRange: IntRange?,
) {
    private var plan: ExposurePlan = ExposurePlan.Auto
    private var compensation = 0

    /** The cap raised for a dark board (`T-4-dark`), null when not raised. */
    private var raisedCapNs: Long? = null

    /** The held exposure, null while the camera meters by itself. */
    private var held: ExposureRequest.Manual? = null

    /** The brightness the held exposure keeps: the first held frame's, which auto exposure chose. */
    private var targetLuma: Float? = null

    /** The request the camera should run now. */
    val request: ExposureRequest
        get() = held ?: ExposureRequest.Auto(compensation)

    /** Whether the frames' brightness is needed ([onLuma]). */
    val needsLuma get() = held != null && plan is ExposurePlan.Capped

    /** The exposure time a dark board may be given at most, the calibration's cap. */
    val maxRaisedNs get() = AppStepPolicy.CALIBRATION_EXPOSURE.maxNs

    /** Follow [plan] from now on; [compensation] is the auto exposure's. True when the request changed. */
    fun setPlan(plan: ExposurePlan, compensation: Int): Boolean {
        val before = request
        this.compensation = compensation
        if (plan != this.plan) {
            this.plan = plan
            raisedCapNs = null
            release()
            if (plan is ExposurePlan.Manual && manualSensor) {
                held = ExposureRequest.Manual(clampExposure(plan.exposureNs), clampIso(plan.iso))
            }
        }
        return request != before
    }

    /**
     * A frame's capture result. Auto exposure that metered past the cap is
     * taken over; returns true when the request changed.
     */
    fun onResult(r: ExposureReading): Boolean {
        if (!manualSensor || held != null || !r.aeConverged || r.exposureNs <= 0 || r.iso <= 0) return false
        val target = when (val p = plan) {
            ExposurePlan.Auto, is ExposurePlan.Manual -> return false
            is ExposurePlan.Capped -> (raisedCapNs ?: p.maxNs).takeIf { r.exposureNs > it * OVER_CAP } ?: return false
            // the first metering is held, at most at the cap
            is ExposurePlan.Locked -> minOf(r.exposureNs, raisedCapNs ?: p.maxNs)
        }
        val exposure = clampExposure(target)
        // the same light: exposure × gain stays as auto exposure metered it
        held = ExposureRequest.Manual(exposure, clampIso((r.iso.toDouble() * r.exposureNs / exposure).roundToInt()))
        targetLuma = null
        return true
    }

    /**
     * The mean brightness (0–255) of a frame exposed as [r]. Only frames of
     * the held request count; the ISO follows the scene by half the
     * brightness ratio per step, so it settles without overshoot.
     */
    fun onLuma(luma: Float, r: ExposureReading): Boolean {
        val h = held?.takeIf { needsLuma } ?: return false
        if (r.exposureNs != h.exposureNs || r.iso != h.iso || luma <= 0f) return false
        val target = targetLuma ?: run {
            targetLuma = luma
            return false
        }
        val ratio = target / luma
        if (abs(ln(ratio)) < LUMA_DEADBAND) return false
        val iso = (h.iso * sqrt(ratio)).roundToInt()
        val minIso = isoRange?.first ?: 0
        if (iso < minIso && plan is ExposurePlan.Capped) {
            // bright enough for less than the cap: the camera's own exposure fits again
            release()
            return true
        }
        val next = h.copy(iso = clampIso(iso))
        if (next == h) return false
        held = next
        return true
    }

    /**
     * The board is not found under the short exposure (`T-4-dark`): double
     * the cap, up to [maxRaisedNs]. False when it cannot be raised further,
     * or the plan has no cap to raise.
     */
    fun raiseForDarkBoard(): Boolean {
        val cap = when (val p = plan) {
            is ExposurePlan.Capped -> p.maxNs
            is ExposurePlan.Locked -> p.maxNs
            else -> return false
        }
        val now = raisedCapNs ?: cap
        if (now >= maxRaisedNs) return false
        raisedCapNs = minOf(now * 2, maxRaisedNs)
        // meter anew against the raised cap
        release()
        return true
    }

    /**
     * A new step begins under the same [ExposurePlan.Locked] plan: meter
     * again from the camera's auto exposure, at the plan's own cap. True
     * when the request changed.
     */
    fun meterAgain(): Boolean {
        if (plan !is ExposurePlan.Locked) return false
        val before = request
        raisedCapNs = null
        release()
        return request != before
    }

    private fun release() {
        held = null
        targetLuma = null
    }

    private fun clampExposure(ns: Long) = exposureRangeNs?.let { ns.coerceIn(it) } ?: ns

    private fun clampIso(iso: Int) = isoRange?.let { iso.coerceIn(it) } ?: iso

    private companion object {
        /** Auto exposure within 2 % of the cap is within it. */
        const val OVER_CAP = 1.02

        /** Brightness changes under about 10 % leave the ISO alone. */
        const val LUMA_DEADBAND = 0.1
    }
}

/**
 * When to raise the short exposure for a dark board (docs/workflow.md,
 * `T-4-dark`, `T-5-dark`): the board was found on the last frames under
 * exposure of the step before, and under the short exposure it has not been found for
 * [STEP_MS]. Each further [STEP_MS] without the board raises it again.
 * Pure logic, no Android calls.
 */
class DarkBoardWatch {
    private var seenBefore = false
    private var lostSinceMs: Long? = null
    private var raisedAtMs: Long? = null

    /** The hint *More light, please* is due. */
    var dark = false
        private set

    /** A frame under any exposure but the short one: whether the board was found on it. */
    fun beforeShort(found: Boolean) {
        seenBefore = found
        lostSinceMs = null
        raisedAtMs = null
        dark = false
    }

    /**
     * A frame under the short exposure at [nowMs]; true when the exposure
     * should be raised one step now.
     */
    fun underShort(found: Boolean, nowMs: Long): Boolean {
        if (found) {
            lostSinceMs = null
            raisedAtMs = null
            dark = false
            return false
        }
        if (!seenBefore) return false
        val since = lostSinceMs ?: nowMs.also { lostSinceMs = it }
        val last = raisedAtMs ?: since
        if (nowMs - last < STEP_MS) return false
        raisedAtMs = nowMs
        dark = true
        return true
    }

    companion object {
        const val STEP_MS = 1000L
    }
}
