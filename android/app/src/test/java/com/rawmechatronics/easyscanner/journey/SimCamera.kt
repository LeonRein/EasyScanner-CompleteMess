package com.rawmechatronics.easyscanner.journey

import android.graphics.Bitmap
import android.util.Range
import android.util.Size
import com.rawmechatronics.easyscanner.AppSettings
import com.rawmechatronics.easyscanner.CameraFrame
import com.rawmechatronics.easyscanner.CameraInfo
import com.rawmechatronics.easyscanner.CameraSource
import com.rawmechatronics.easyscanner.ExposurePlan
import com.rawmechatronics.easyscanner.FrameResult
import com.rawmechatronics.easyscanner.IntrinsicsGuess
import com.rawmechatronics.easyscanner.RowTiming
import java.nio.ByteBuffer
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

/**
 * The scanner screen's camera in the user-journey harness: a phone in a
 * simulated person's hand ([SimNative]). The harness, not a camera thread,
 * decides when a frame is taken ([shoot]); the frame goes through the app's
 * real [com.rawmechatronics.easyscanner.FrameProcessor], and the person then
 * sees that frame's result.
 */
internal class SimCamera(private val callbacks: CameraSource.Callbacks, scenario: Scenario) : CameraSource {

    /** One simulated journey's phone, person and light. */
    data class Scenario(
        val name: String,
        val person: String = "careful",
        val startRangeMm: Double = 300.0,
        val exposureS: Double = 0.016,
        val light: String = "room",
        val seed: Long = 7,
        /** The debug build's field tape is switched on (Settings → Development). */
        val fieldTape: Boolean = false,
    ) {
        fun json() = """{"person":"$person","start_range_mm":$startRangeMm,"exposure_s":$exposureS,"light":"$light","seed":$seed}"""
    }

    private val handle = SimNative.create(scenario.json())
    private val size: Size
    private val y: ByteBuffer
    private val u: ByteBuffer
    private val v: ByteBuffer

    init {
        val cam = SimNative.camera(handle)
        size = Size(cam[0].toInt(), cam[1].toInt())
        y = ByteBuffer.allocateDirect(size.width * size.height)
        u = ByteBuffer.allocateDirect(size.width * size.height / 4)
        v = ByteBuffer.allocateDirect(size.width * size.height / 4)
    }

    /** The camera is open (the screen asked for it and did not close it since). */
    @Volatile var opened = false
        private set

    @Volatile private var settings: AppSettings? = null

    override val previewReady = true

    @Volatile override var focusDiopters: Float? = null
        private set
    override val focusSettled get() = focusDiopters != null
    @Volatile override var heldDiopters: Float? = null
        private set
    // the simulated lens is where it is asked to be at once
    override val lensSettled = true

    // the simulated exposure is the scenario's: no metering, nothing to follow
    override val wantsLuma = false

    override fun onFrameLuma(timestampNs: Long, luma: Float) {}

    override fun setExposurePlan(plan: ExposurePlan) {}

    override fun meterExposureAgain() {}

    override fun raiseForDarkBoard(done: (Boolean) -> Unit) = done(false)

    private var timing = RowTiming.UNKNOWN

    override fun rowTiming(timestampNs: Long): RowTiming = timing

    override fun backCameraIds() = listOf(CAMERA_ID)

    override fun describe(id: String, targetFps: Int, maxLongSide: Int): CameraInfo {
        val cam = SimNative.camera(handle)
        return CameraInfo(
            id = CAMERA_ID,
            label = "simulated main camera",
            sensorOrientation = SENSOR_ORIENTATION,
            gyroClockShared = true,
            camFromImu = CameraInfo.backCameraFromDevice(SENSOR_ORIENTATION),
            analysisSizes = listOf(size),
            stillSizes = emptyList(),
            previewSize = size,
            textureSizes = listOf(size),
            // the camera's own estimate, as a phone reports it: a few per cent off, no distortion
            guess = IntrinsicsGuess(
                fx = cam[2] * 1.04, fy = cam[3] * 1.04, cx = size.width / 2.0, cy = size.height / 2.0,
                dist = DoubleArray(5), width = size.width.toDouble(), height = size.height.toDouble(),
            ),
            manualFocus = true,
            maxDiopters = 10f,
            manualSensor = false,
            exposureRangeNs = null,
            isoRange = null,
            aeCompRange = Range(0, 0),
            fpsRanges = arrayOf(Range(15, 30)),
            hasOisOff = false,
            hasDistortionOff = false,
            hasStabilizationOff = false,
        )
    }

    override fun open(info: CameraInfo, analysis: Size, settings: AppSettings) {
        require(analysis == size) { "the simulated camera streams $size only, not $analysis" }
        applySettings(settings)
        opened = true
    }

    override fun setAnalysisSize(size: Size) {
        require(size == this.size) { "the simulated camera streams ${this.size} only, not $size" }
    }

    override fun setStills(sizes: List<Size>) {}

    override fun captureStill() = callbacks.onStillFailed("the simulated camera takes no stills", true)

    override fun applySettings(s: AppSettings) {
        settings = s
        // the request's lens position: a locked focus holds it, autofocus follows the board
        val held = s.focusDiopters.takeIf { s.manualFocus }
        onProcessingThread { SimNative.focus(handle, held?.let { 1000.0 / it } ?: 0.0) }
        heldDiopters = held
    }

    override fun close() {
        opened = false
    }

    override fun quit() {
        close()
        onProcessingThread { SimNative.destroy(handle) }
    }

    /**
     * Take the frame centred on [t] (s) and run it through the app's
     * processor; the person sees its result, then moves on by [dt]. Returns
     * the frame's luma as a picture (raw sensor orientation) and its result
     * header, or null while the camera is closed.
     */
    fun shoot(t: Double, frame: Long, dt: Double, gyro: (Double) -> Unit): Shot? {
        if (!opened) return null
        var shot: Shot? = null
        onProcessingThread {
            val tNs = (t * 1e9).toLong()
            SimNative.shoot(handle, t, frame, y, u, v)
            val rows = SimNative.rowTiming(handle, tNs)
            timing = RowTiming(readoutNs = rows[1], exposureNs = rows[2])
            focusDiopters = (1000.0 / SimNative.focusMm(handle)).toFloat()
            gyro(t)
            val r = callbacks.frames.process(
                CameraFrame(y, size.width, u, v, size.width / 2, 1, size.width, size.height, tNs),
            )
            if (r != null) SimNative.see(handle, t, r.data, r.length)
            shot = Shot(picture(), r?.let { FrameResult(it.length).apply { it.data.copyInto(data, 0, 0, it.length); length = it.length } }, SimNative.outline(handle, t), SimNative.where(handle, t))
            SimNative.advance(handle, t, dt)
        }
        return shot
    }

    /** The phone's turn rate at [t] (rad/s, camera axes); on the processing thread. */
    fun turnRate(t: Double): FloatArray = SimNative.turnRate(handle, t)

    /** A frame as the screen showed it: the picture, the core's result, the board's true outline (px) and where the phone was. */
    class Shot(val picture: Bitmap, val result: FrameResult?, val outline: FloatArray, val where: FloatArray)

    private fun picture(): Bitmap {
        val px = IntArray(size.width * size.height)
        y.rewind()
        for (i in px.indices) {
            val g = y.get(i).toInt() and 0xff
            px[i] = (0xff shl 24) or (g shl 16) or (g shl 8) or g
        }
        return Bitmap.createBitmap(px, size.width, size.height, Bitmap.Config.ARGB_8888)
    }

    /** Run [block] on the processing thread, which owns the simulation as it owns the core, and wait for it. */
    private fun onProcessingThread(block: () -> Unit) {
        val done = CountDownLatch(1)
        var failure: Throwable? = null
        val posted = callbacks.frames.handler.post {
            try {
                block()
            } catch (t: Throwable) {
                failure = t
            } finally {
                done.countDown()
            }
        }
        check(posted) { "the processing thread has stopped" }
        check(done.await(5, TimeUnit.MINUTES)) { "the processing thread did not answer" }
        failure?.let { throw it }
    }

    companion object {
        const val CAMERA_ID = "sim"
        const val SENSOR_ORIENTATION = 90
    }
}
