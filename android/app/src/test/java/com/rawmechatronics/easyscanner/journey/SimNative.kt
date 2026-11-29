package com.rawmechatronics.easyscanner.journey

import java.nio.ByteBuffer

/**
 * The simulated phone camera and person of the core's end-to-end tests
 * (`core/android/src/e2e_tests/sim_jni.rs`), from the core library built
 * for the host with the `sim` feature. One handle is one phone over the
 * printed A2 board; every call for a handle comes from one thread.
 */
internal object SimNative {
    init {
        System.loadLibrary("easyscanner_core")
    }

    /** A phone for [scenarioJson] (person, start_range_mm, exposure_s, light, seed). */
    @JvmStatic external fun create(scenarioJson: String): Long
    @JvmStatic external fun destroy(handle: Long)

    /** Frame width, height and the true fx, fy, cx, cy. */
    @JvmStatic external fun camera(handle: Long): FloatArray

    /** Lock the lens at [focusMm], or (0) let it follow the board. */
    @JvmStatic external fun focus(handle: Long, focusMm: Double)
    @JvmStatic external fun focusMm(handle: Long): Double

    /** Render the frame centred on [t] (s) into the planar 4:2:0 direct buffers. */
    @JvmStatic external fun shoot(handle: Long, t: Double, seed: Long, y: ByteBuffer, u: ByteBuffer, v: ByteBuffer)

    /** Start, readout and exposure (ns) of the frame centred on [tNs]. */
    @JvmStatic external fun rowTiming(handle: Long, tNs: Long): LongArray

    /** The person looks at the screen: the first [n] floats of [out] are the frame result it shows. */
    @JvmStatic external fun see(handle: Long, t: Double, out: FloatArray, n: Int)

    /** Move the phone on by [dt] from [t] (s). */
    @JvmStatic external fun advance(handle: Long, t: Double, dt: Double)

    /** The phone's turn rate at [t] (rad/s, camera axes). */
    @JvmStatic external fun turnRate(handle: Long, t: Double): FloatArray

    /** The board's outline in the frame at [t] (x, y pairs, px; NaN where unseen). */
    @JvmStatic external fun outline(handle: Long, t: Double): FloatArray

    /** Height over the board (mm), tilt (degrees) and the board point in the middle of the picture (mm). */
    @JvmStatic external fun where(handle: Long, t: Double): FloatArray
}
