package com.rawmechatronics.easyscanner

import android.annotation.SuppressLint
import android.graphics.ImageFormat
import android.graphics.SurfaceTexture
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CaptureFailure
import android.hardware.camera2.CameraAccessException
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CameraMetadata
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.CaptureResult
import android.hardware.camera2.TotalCaptureResult
import android.hardware.camera2.params.OutputConfiguration
import android.hardware.camera2.params.SessionConfiguration
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import android.util.Range
import android.util.Size
import android.view.Surface
import android.view.TextureView
import java.util.concurrent.Executor
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

/** Factory intrinsics estimate, at the active-array resolution. */
data class IntrinsicsGuess(
    val fx: Double, val fy: Double, val cx: Double, val cy: Double,
    val dist: DoubleArray, val width: Double, val height: Double,
)

/** How a frame's rows were exposed, from its capture result; 0 = unknown. */
data class RowTiming(
    /** Rolling-shutter skew: first to last row readout. */
    val readoutNs: Long,
    val exposureNs: Long,
) {
    companion object {
        val UNKNOWN = RowTiming(0, 0)
    }
}

/** Something that knows the row timing of the frames it streams. */
interface RowTimingSource {
    /**
     * The timing of the frame with this sensor timestamp, or of the latest
     * frame when its capture result has not arrived yet: it changes only
     * with the sensor mode and the exposure, so a frame's neighbour is a
     * close stand-in.
     */
    fun rowTiming(timestampNs: Long): RowTiming
}

/** Something that wants the analysis frames' mean brightness, while [wantsLuma]. */
interface LumaSink {
    val wantsLuma: Boolean

    /** The mean luma (0–255) of the frame with this sensor timestamp (processing thread). */
    fun onFrameLuma(timestampNs: Long, luma: Float)
}

/** What the app needs to know about one back camera. */
data class CameraInfo(
    val id: String,
    val label: String,
    val sensorOrientation: Int,
    /**
     * Frame timestamps are on the `SensorEvent` clock (timestamp source
     * REALTIME), so gyro samples can be matched to frames.
     */
    val gyroClockShared: Boolean,
    /**
     * Rotation from the device's sensor axes (Android sensor coordinates)
     * to this back camera's axes (x right, y down, z forward in the raw
     * sensor image), rows = camera axes, as the platform defines it through
     * `SENSOR_ORIENTATION`; `null` without one. The core refines it.
     */
    val camFromImu: List<List<Double>>?,
    /** YUV sizes with the sensor's aspect that reach the target fps, largest first. */
    val analysisSizes: List<Size>,
    /** JPEG sizes with exactly the analysis stream's aspect, largest first: photo keyframes. */
    val stillSizes: List<Size>,
    /** Largest preview with the sensor's aspect: the viewfinder's shape. */
    val previewSize: Size,
    /** SurfaceTexture sizes the camera can stream. */
    val textureSizes: List<Size>,
    val guess: IntrinsicsGuess?,
    val manualFocus: Boolean,
    /** Closest focus, diopters. */
    val maxDiopters: Float,
    val manualSensor: Boolean,
    val exposureRangeNs: Range<Long>?,
    val isoRange: Range<Int>?,
    val aeCompRange: Range<Int>,
    val fpsRanges: Array<Range<Int>>,
    val hasOisOff: Boolean,
    val hasDistortionOff: Boolean,
    val hasStabilizationOff: Boolean,
) {
    /**
     * The preview stream next to an [analysis] stream: the same size when the
     * camera can stream it. Some HALs scale only to the largest stream and cut
     * the smaller ones from its top-left corner (Galaxy A23: a 640x480 YUV next
     * to a 1440x1080 preview held 640x480 pixels of the preview), so a larger
     * preview would leave the analysis with a corner of the view.
     */
    fun previewFor(analysis: Size): Size = if (analysis in textureSizes) analysis else previewSize

    companion object {
        fun backCameraIds(mgr: CameraManager): List<String> = mgr.cameraIdList.filter {
            mgr.getCameraCharacteristics(it).get(CameraCharacteristics.LENS_FACING) == CameraMetadata.LENS_FACING_BACK
        }

        /**
         * A back camera looks along −z of the device; its raw image, turned
         * clockwise by the sensor orientation θ, stands upright with the
         * device's +x to the right and +y up. Undoing that turn gives the raw
         * image's axes in device coordinates: x = (cos θ, −sin θ, 0),
         * y = (−sin θ, −cos θ, 0), z = (0, 0, −1).
         */
        fun backCameraFromDevice(orientationDeg: Int): List<List<Double>> {
            val t = orientationDeg * PI / 180
            val (c, s) = cos(t) to sin(t)
            return listOf(
                listOf(c, -s, 0.0),
                listOf(-s, -c, 0.0),
                listOf(0.0, 0.0, -1.0),
            )
        }

        fun query(mgr: CameraManager, id: String, targetFps: Int, maxLongSide: Int): CameraInfo {
            val c = mgr.getCameraCharacteristics(id)
            val map = c.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP)
                ?: throw CameraAccessException(CameraAccessException.CAMERA_ERROR, "camera $id has no stream configurations")
            val active = c.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE)
                ?: throw CameraAccessException(CameraAccessException.CAMERA_ERROR, "camera $id reports no sensor size")
            val aspect = active.width().toDouble() / active.height()
            val frameNs = 1e9 / targetFps
            // same tolerance as Intrinsics::for_frame, which scales K exactly within it
            fun sameAspect(s: Size) = abs(s.width.toDouble() / s.height - aspect) < 0.005 * aspect

            val yuv = map.getOutputSizes(ImageFormat.YUV_420_888).toList()
            // a target fps no size can reach leaves every size in play (the HUD shows the real fps)
            val reachable = yuv.filter {
                it.width * it.height >= 320 * 240 &&
                    map.getOutputMinFrameDuration(ImageFormat.YUV_420_888, it) <= frameNs * 1.02
            }.ifEmpty { yuv }
            val capped = reachable.filter { maxLongSide <= 0 || maxOf(it.width, it.height) <= maxLongSide }
                .ifEmpty { reachable.sortedBy { it.width * it.height }.take(1) }
            // same aspect as the sensor → every stream is the same crop and K scales exactly
            val analysis = capped.filter(::sameAspect).ifEmpty { capped }
                .sortedByDescending { it.width * it.height }

            // exactly the analysis aspect: Camera2 crops every stream to its own
            // aspect, so only an equal one is the same crop and K scales exactly
            val ref = analysis.first()
            val stills = map.getOutputSizes(ImageFormat.JPEG)
                .filter { it.width.toLong() * ref.height == it.height.toLong() * ref.width }
                .sortedByDescending { it.width * it.height }

            val texture = map.getOutputSizes(SurfaceTexture::class.java).toList()
            val preview = texture.filter { sameAspect(it) && maxOf(it.width, it.height) <= 1920 }
                .maxByOrNull { it.width * it.height }
                ?: analysis.first()

            val caps = c.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES) ?: IntArray(0)
            val minFocus = c.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE) ?: 0f
            val focal = c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.firstOrNull()
            val label = buildString {
                append("camera ").append(id)
                focal?.let { append(" · f %.2f mm".format(it)) }
                append(" · ").append(active.width()).append('x').append(active.height())
            }
            val orientation = c.get(CameraCharacteristics.SENSOR_ORIENTATION)
            return CameraInfo(
                id = id,
                label = label,
                sensorOrientation = orientation ?: 90,
                gyroClockShared = c.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE) ==
                    CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME,
                camFromImu = orientation?.let { backCameraFromDevice(it) },
                analysisSizes = analysis,
                stillSizes = stills,
                previewSize = preview,
                textureSizes = texture,
                guess = guess(c),
                manualFocus = minFocus > 0f,
                maxDiopters = minFocus,
                manualSensor = CameraMetadata.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR in caps,
                exposureRangeNs = c.get(CameraCharacteristics.SENSOR_INFO_EXPOSURE_TIME_RANGE),
                isoRange = c.get(CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE),
                aeCompRange = c.get(CameraCharacteristics.CONTROL_AE_COMPENSATION_RANGE) ?: Range(0, 0),
                fpsRanges = c.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES) ?: emptyArray(),
                hasOisOff = CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF in
                    (c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION) ?: IntArray(0)),
                hasDistortionOff = CameraMetadata.DISTORTION_CORRECTION_MODE_OFF in
                    (c.get(CameraCharacteristics.DISTORTION_CORRECTION_AVAILABLE_MODES) ?: IntArray(0)),
                hasStabilizationOff = CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF in
                    (c.get(CameraCharacteristics.CONTROL_AVAILABLE_VIDEO_STABILIZATION_MODES) ?: IntArray(0)),
            )
        }

        /**
         * The lens calibration the vendor ships, when there is one; otherwise
         * the focal length over the sensor's physical width. Expressed at the
         * active-array resolution (the streams are scaled from it).
         */
        private fun guess(c: CameraCharacteristics): IntrinsicsGuess? {
            val active = c.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE) ?: return null
            val w = active.width().toDouble()
            val h = active.height().toDouble()
            val k = c.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)
            if (k != null && k[0] > 0f && k[1] > 0f) {
                val pre = c.get(CameraCharacteristics.SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE) ?: active
                val d = c.get(CameraCharacteristics.LENS_DISTORTION)
                // Android orders (k1, k2, k3, p1, p2); keep the radial terms only
                val dist = if (d != null && d.size >= 3) doubleArrayOf(d[0].toDouble(), d[1].toDouble(), 0.0, 0.0, d[2].toDouble())
                else DoubleArray(5)
                val cx = k[2].toDouble() - (active.left - pre.left)
                val cy = k[3].toDouble() - (active.top - pre.top)
                // some HALs fill only the focal length and leave the principal point
                // at 0, 0 (Samsung Galaxy A23): far off-centre means unset, take the centre
                val centred = abs(cx - w / 2) <= 0.08 * w && abs(cy - h / 2) <= 0.08 * h
                return IntrinsicsGuess(
                    k[0].toDouble(), k[1].toDouble(),
                    if (centred) cx else w / 2, if (centred) cy else h / 2,
                    dist, w, h,
                )
            }
            val f = c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.firstOrNull() ?: return null
            val phys = c.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE) ?: return null
            val pixels = c.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE) ?: return null
            val fpx = f / phys.width * pixels.width
            return IntrinsicsGuess(fpx.toDouble(), fpx.toDouble(), w / 2, h / 2, DoubleArray(5), w, h)
        }
    }
}

/** A JPEG still and the sensor timestamp of its exposure. */
class Still(val jpeg: ByteArray, val timestampNs: Long, val width: Int, val height: Int)

/**
 * Camera2 pipeline: a hardware-composited preview plus a YUV ImageReader at
 * the analysis size, both in one session, and, while photo keyframes are on,
 * a JPEG reader for stills. Runs on its own thread; the reader's frames are
 * delivered on the processor's thread. Changing the analysis size or turning
 * stills on/off rebuilds the session, nothing else.
 *
 * A still is captured in one request together with the preview and the
 * analysis stream, so the analysis frame of the same exposure (same sensor
 * timestamp) carries its board pose.
 */
class CameraController(
    private val mgr: CameraManager,
    /** The viewfinder the preview stream is shown in. */
    private val viewfinder: TextureView,
    callbacks: CameraSource.Callbacks,
) : CameraSource {
    private val imageHandler: Handler = callbacks.frames.handler
    private val imageListener: ImageReader.OnImageAvailableListener = callbacks.frames
    private val onError = callbacks.onError
    private val onSizeFailed = callbacks.onSizeFailed
    private val onStill = callbacks.onStill
    private val onStillFailed = callbacks.onStillFailed
    private val onDisconnected = callbacks.onDisconnected
    private val onLensMoving = callbacks.onLensMoving
    private val thread = HandlerThread("es-camera").apply { start() }
    private val handler = Handler(thread.looper)
    private val stillThread = HandlerThread("es-still").apply { start() }
    private val stillHandler = Handler(stillThread.looper)
    // after quit() the looper is gone; run late callbacks inline so a device
    // that opens after close still gets closed
    private val executor = Executor { if (!handler.post(it)) it.run() }

    /** Bumped by every open/close; callbacks of an older open are stale. */
    @Volatile private var generation = 0

    private var device: CameraDevice? = null
    private var session: CameraCaptureSession? = null
    private var reader: ImageReader? = null
    private var stillReader: ImageReader? = null
    /** Still sizes to try, largest first; empty = no stills. */
    private var stillSizes: List<Size> = emptyList()
    /** A still was asked for while the session was being rebuilt: take it once configured. */
    private var stillWanted = false
    private var texture: SurfaceTexture? = null
    private var preview: Surface? = null
    private var info: CameraInfo? = null
    private var settings: AppSettings? = null
    private var analysisSize: Size? = null

    @Volatile override var focusDiopters: Float? = null
        private set
    @Volatile override var focusSettled = false
        private set
    @Volatile override var heldDiopters: Float? = null
        private set

    override val previewReady get() = viewfinder.isAvailable

    override fun backCameraIds() = CameraInfo.backCameraIds(mgr)

    override fun describe(id: String, targetFps: Int, maxLongSide: Int) = CameraInfo.query(mgr, id, targetFps, maxLongSide)

    /**
     * The lens is held and reports `LENS_STATE` stationary within
     * [LOCK_TOLERANCE_D] of the held value (docs/workflow.md, `T-2-settled`):
     * only then does it count as locked. True while it runs on autofocus.
     */
    @Volatile override var lensSettled = true
        private set
    private var reportedMoving: Boolean? = null

    /** Turns the step's exposure plan into requests; made for each opened camera (camera thread). */
    private var exposure: ExposureControl? = null
    private var exposurePlan: ExposurePlan = ExposurePlan.Auto

    /** How the recent frames were exposed, by sensor timestamp, for matching their brightness. */
    private val recentExposure = object : LinkedHashMap<Long, ExposureReading>() {
        override fun removeEldestEntry(eldest: MutableMap.MutableEntry<Long, ExposureReading>) = size > TIMING_FRAMES
    }

    /** The frames' mean brightness is wanted ([onFrameLuma]); read on the processing thread. */
    @Volatile override var wantsLuma = false
        private set


    /** Row timing of the recent frames by sensor timestamp, newest last. */
    private val recentTiming = object : LinkedHashMap<Long, RowTiming>() {
        override fun removeEldestEntry(eldest: MutableMap.MutableEntry<Long, RowTiming>) = size > TIMING_FRAMES
    }
    @Volatile private var latestTiming = RowTiming.UNKNOWN

    override fun rowTiming(timestampNs: Long): RowTiming =
        synchronized(recentTiming) { recentTiming[timestampNs] } ?: latestTiming

    private val frameCallback = object : CameraCaptureSession.CaptureCallback() {
        override fun onCaptureCompleted(session: CameraCaptureSession, request: CaptureRequest, result: TotalCaptureResult) {
            val af = result.get(CaptureResult.CONTROL_AF_STATE)
            val held = request.get(CaptureRequest.CONTROL_AF_MODE) == CameraMetadata.CONTROL_AF_MODE_OFF
            focusDiopters = result.get(CaptureResult.LENS_FOCUS_DISTANCE)
            heldDiopters = if (held) request.get(CaptureRequest.LENS_FOCUS_DISTANCE) else null
            focusSettled = held || af == CaptureResult.CONTROL_AF_STATE_PASSIVE_FOCUSED || af == CaptureResult.CONTROL_AF_STATE_FOCUSED_LOCKED
            noteLens(held, result)
            noteExposure(request, result)
            val timing = RowTiming(
                readoutNs = result.get(CaptureResult.SENSOR_ROLLING_SHUTTER_SKEW) ?: 0L,
                exposureNs = result.get(CaptureResult.SENSOR_EXPOSURE_TIME) ?: 0L,
            )
            result.get(CaptureResult.SENSOR_TIMESTAMP)?.let { ts -> synchronized(recentTiming) { recentTiming[ts] = timing } }
            latestTiming = timing
        }
    }

    override fun open(info: CameraInfo, analysis: Size, settings: AppSettings) {
        val texture = checkNotNull(viewfinder.surfaceTexture) { "the viewfinder is not ready" }
        handler.post { openNow(info, texture, analysis, settings) }
    }

    @SuppressLint("MissingPermission") // the activity checks CAMERA before opening
    private fun openNow(info: CameraInfo, texture: SurfaceTexture, analysis: Size, settings: AppSettings) {
        closeNow()
        val gen = generation
        this.info = info
        this.settings = settings
        this.analysisSize = analysis
        this.texture = texture
        exposure = ExposureControl(
            manualSensor = info.manualSensor,
            exposureRangeNs = info.exposureRangeNs?.let { it.lower..it.upper },
            isoRange = info.isoRange?.let { it.lower..it.upper },
        ).also { it.setPlan(exposurePlan, settings.exposureComp) }
        preview = Surface(texture)
        try {
            mgr.openCamera(info.id, executor, object : CameraDevice.StateCallback() {
                override fun onOpened(d: CameraDevice) {
                    if (gen != generation) {
                        d.close() // closed (or reopened) while this open was pending
                        return
                    }
                    device = d
                    startSession()
                }

                override fun onDisconnected(d: CameraDevice) {
                    d.close()
                    if (device === d) {
                        device = null
                        onDisconnected()
                    }
                }

                override fun onError(d: CameraDevice, error: Int) {
                    d.close()
                    if (device === d) device = null
                    onError("camera error $error")
                }
            })
        } catch (e: Exception) {
            onError("cannot open camera: ${e.message}")
        }
    }

    /**
     * Expose by [plan] from now on (the step's row of the matrix), with the
     * settings' auto exposure compensation.
     */
    override fun setExposurePlan(plan: ExposurePlan) {
        handler.post {
            exposurePlan = plan
            val control = exposure ?: return@post
            if (control.setPlan(plan, settings?.exposureComp ?: 0)) session?.let { repeat(it) }
            wantsLuma = control.needsLuma
        }
    }

    /** A new step under the same held plan: meter once more, then hold again. */
    override fun meterExposureAgain() {
        handler.post {
            if (exposure?.meterAgain() == true) session?.let { repeat(it) }
            wantsLuma = exposure?.needsLuma == true
        }
    }

    /**
     * The mean brightness (0–255) of the analysis frame with this sensor
     * timestamp, while [wantsLuma]: a held exposure follows the scene with it.
     */
    override fun onFrameLuma(timestampNs: Long, luma: Float) {
        handler.post { frameLuma(timestampNs, luma) }
    }

    private fun frameLuma(timestampNs: Long, luma: Float) {
        val control = exposure ?: return
        val reading = recentExposure[timestampNs] ?: return
        if (control.onLuma(luma, reading)) session?.let { repeat(it) }
        wantsLuma = control.needsLuma
    }

    /**
     * The board is not found under the short exposure (`T-4-dark`): raise
     * the exposure one step. [done] gets false on the camera thread when it
     * is at its limit already.
     */
    override fun raiseForDarkBoard(done: (Boolean) -> Unit) {
        handler.post {
            val raised = exposure?.raiseForDarkBoard() == true
            if (raised) session?.let { repeat(it) }
            wantsLuma = exposure?.needsLuma == true
            done(raised)
        }
    }

    /** Switch the analysis stream to [size] (rebuilds the session). */
    override fun setAnalysisSize(size: Size) {
        handler.post { switchAnalysisSize(size) }
    }

    private fun switchAnalysisSize(size: Size) {
        if (size == analysisSize) return
        analysisSize = size
        startSession()
    }

    /**
     * Stream stills at the first of [sizes] the camera accepts next to the
     * analysis stream (largest first), or none for an empty list. Rebuilds
     * the session.
     */
    override fun setStills(sizes: List<Size>) {
        handler.post { switchStills(sizes) }
    }

    private fun switchStills(sizes: List<Size>) {
        if (sizes == stillSizes) return
        stillSizes = sizes
        stillWanted = false
        startSession()
    }

    override fun captureStill() {
        handler.post { takeStill() }
    }

    private fun takeStill() {
        if (stillSizes.isEmpty()) {
            onStillFailed("no still stream", false)
            return
        }
        val s = session
        val sr = stillReader
        if (s == null || sr == null) {
            stillWanted = true // the session is being (re)built with the still stream
            return
        }
        try {
            val b = request(CameraDevice.TEMPLATE_STILL_CAPTURE)
            if (b == null) {
                onStillFailed("camera not ready", false)
                return
            }
            b.addTarget(sr.surface)
            // raw sensor orientation: the intrinsics are in it
            b.set(CaptureRequest.JPEG_ORIENTATION, 0)
            b.set(CaptureRequest.JPEG_QUALITY, 95.toByte())
            s.capture(b.build(), object : CameraCaptureSession.CaptureCallback() {
                override fun onCaptureFailed(session: CameraCaptureSession, request: CaptureRequest, failure: CaptureFailure) {
                    onStillFailed("still capture failed (reason ${failure.reason})", false)
                }
            }, handler)
        } catch (e: Exception) {
            Log.w(TAG, "still capture failed", e)
            onStillFailed("still capture failed: ${e.message}", false)
        }
    }

    /** New focus / fps / exposure compensation settings on the running session. */
    override fun applySettings(s: AppSettings) {
        handler.post {
            settings = s
            exposure?.setPlan(exposurePlan, s.exposureComp)
            session?.let { repeat(it) }
        }
    }

    override fun close() {
        handler.post { closeNow() }
    }

    override fun quit() {
        close()
        thread.quitSafely()
        stillThread.quitSafely()
    }

    private fun startSession() {
        val d = device ?: return
        val size = analysisSize ?: return
        val surface = preview ?: return
        val inf = info ?: return
        session?.close()
        session = null
        retireReader()
        inf.previewFor(size).let { texture?.setDefaultBufferSize(it.width, it.height) }
        val r = ImageReader.newInstance(size.width, size.height, ImageFormat.YUV_420_888, 3)
        r.setOnImageAvailableListener(imageListener, imageHandler)
        reader = r
        val stillSize = stillSizes.firstOrNull()
        val sr = stillSize?.let { ImageReader.newInstance(it.width, it.height, ImageFormat.JPEG, 2) }
        sr?.setOnImageAvailableListener(::deliverStill, stillHandler)
        stillReader = sr
        val outputs = listOfNotNull(OutputConfiguration(surface), OutputConfiguration(r.surface),
            sr?.let { OutputConfiguration(it.surface) })
        val cfg = SessionConfiguration(SessionConfiguration.SESSION_REGULAR, outputs, executor,
            object : CameraCaptureSession.StateCallback() {
                override fun onConfigured(s: CameraCaptureSession) {
                    if (reader !== r) {
                        s.close()
                        return
                    }
                    session = s
                    repeat(s)
                    if (stillWanted && sr != null) {
                        stillWanted = false
                        takeStill()
                    }
                }

                override fun onConfigureFailed(s: CameraCaptureSession) {
                    if (reader !== r) return
                    if (stillSize == null) {
                        onSizeFailed(size)
                        return
                    }
                    // the stills are what the camera refused: one size smaller, else none
                    stillSizes = stillSizes.drop(1)
                    if (stillSizes.isEmpty()) {
                        stillWanted = false
                        onStillFailed("the camera cannot add photos to a ${size.width}x${size.height} analysis stream", true)
                    }
                    startSession()
                }
            })
        try {
            d.createCaptureSession(cfg)
        } catch (e: Exception) {
            onError("cannot configure camera: ${e.message}")
        }
    }

    private fun repeat(s: CameraCaptureSession) {
        try {
            val b = request(CameraDevice.TEMPLATE_RECORD) ?: return
            s.setRepeatingRequest(b.build(), frameCallback, handler)
        } catch (e: Exception) {
            Log.w(TAG, "repeating request failed", e)
            onError("camera request failed: ${e.message}")
        }
    }

    /** A request to the preview and the analysis stream with the current focus / exposure / fps. */
    private fun request(template: Int): CaptureRequest.Builder? {
        val d = device ?: return null
        val r = reader ?: return null
        val inf = info ?: return null
        val st = settings ?: return null
        return d.createCaptureRequest(template).also { b ->
            preview?.let { b.addTarget(it) }
            b.addTarget(r.surface)
            b.set(CaptureRequest.CONTROL_MODE, CameraMetadata.CONTROL_MODE_AUTO)
            pickFpsRange(inf.fpsRanges, st.targetFps)?.let { b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, it) }
            // geometry must stay fixed for the calibration to hold
            if (inf.hasStabilizationOff) {
                b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF)
            }
            if (inf.hasOisOff) {
                b.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE, CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF)
            }
            if (inf.hasDistortionOff) {
                b.set(CaptureRequest.DISTORTION_CORRECTION_MODE, CameraMetadata.DISTORTION_CORRECTION_MODE_OFF)
            }
            when (val focus = LensFocus.of(st.manualFocus, st.focusDiopters, inf.manualFocus, inf.maxDiopters)) {
                is LensFocus.Locked -> {
                    b.set(CaptureRequest.CONTROL_AF_MODE, CameraMetadata.CONTROL_AF_MODE_OFF)
                    b.set(CaptureRequest.LENS_FOCUS_DISTANCE, focus.diopters)
                }
                LensFocus.Auto -> b.set(CaptureRequest.CONTROL_AF_MODE, CameraMetadata.CONTROL_AF_MODE_CONTINUOUS_VIDEO)
            }
            when (val e = exposure?.request ?: ExposureRequest.Auto(st.exposureComp)) {
                is ExposureRequest.Manual -> {
                    b.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_OFF)
                    b.set(CaptureRequest.SENSOR_EXPOSURE_TIME, e.exposureNs)
                    b.set(CaptureRequest.SENSOR_SENSITIVITY, e.iso)
                    b.set(CaptureRequest.SENSOR_FRAME_DURATION, maxOf(e.exposureNs, 1_000_000_000L / st.targetFps))
                }
                is ExposureRequest.Auto -> {
                    b.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_ON)
                    b.set(CaptureRequest.CONTROL_AE_EXPOSURE_COMPENSATION, inf.aeCompRange.clamp(e.compensation))
                }
            }
        }
    }

    /** Follow the lens on its way to a held value, and report when that changes. */
    private fun noteLens(held: Boolean, result: TotalCaptureResult) {
        val settled = !held || run {
            val stationary = result.get(CaptureResult.LENS_STATE) != CaptureResult.LENS_STATE_MOVING
            val at = result.get(CaptureResult.LENS_FOCUS_DISTANCE)
            val want = heldDiopters
            stationary && at != null && want != null && abs(at - want) <= LOCK_TOLERANCE_D
        }
        lensSettled = settled
        if (reportedMoving != !settled) {
            reportedMoving = !settled
            onLensMoving(!settled)
        }
    }

    /** Keep how this frame was exposed, and let a capped auto exposure take over when it metered past the cap. */
    private fun noteExposure(request: CaptureRequest, result: TotalCaptureResult) {
        val ts = result.get(CaptureResult.SENSOR_TIMESTAMP) ?: return
        val auto = request.get(CaptureRequest.CONTROL_AE_MODE) != CameraMetadata.CONTROL_AE_MODE_OFF
        val ae = result.get(CaptureResult.CONTROL_AE_STATE)
        val reading = ExposureReading(
            exposureNs = result.get(CaptureResult.SENSOR_EXPOSURE_TIME) ?: 0L,
            iso = result.get(CaptureResult.SENSOR_SENSITIVITY) ?: 0,
            aeConverged = auto && (ae == CaptureResult.CONTROL_AE_STATE_CONVERGED || ae == CaptureResult.CONTROL_AE_STATE_FLASH_REQUIRED),
        )
        recentExposure[ts] = reading
        val control = exposure ?: return
        if (control.onResult(reading)) session?.let { repeat(it) }
        wantsLuma = control.needsLuma
    }

    private fun deliverStill(r: ImageReader) {
        val img = try {
            r.acquireNextImage()
        } catch (e: IllegalStateException) {
            null // reader closed by a session rebuild
        } ?: return
        try {
            val buf = img.planes[0].buffer
            val bytes = ByteArray(buf.remaining()).also { buf.get(it) }
            onStill(Still(bytes, img.timestamp, img.width, img.height))
        } finally {
            img.close()
        }
    }

    /** Close the old readers on their threads, after any image they are still handling. */
    private fun retireReader() {
        stillReader?.let { old ->
            stillReader = null
            old.setOnImageAvailableListener(null, null)
            stillHandler.post { old.close() }
        }
        val old = reader ?: return
        reader = null
        old.setOnImageAvailableListener(null, null)
        imageHandler.post { old.close() }
    }

    private fun closeNow() {
        generation++
        // what the lens did belongs to the camera that is closing
        focusDiopters = null
        focusSettled = false
        heldDiopters = null
        lensSettled = true
        // the next camera reports its lens anew, also when it is the same state
        reportedMoving = null
        recentExposure.clear()
        wantsLuma = false
        session?.close()
        session = null
        device?.close()
        device = null
        retireReader()
        preview?.release()
        preview = null
        texture = null
    }

    companion object {
        private const val TAG = "EasyScanner"
        /** Capture results kept to match row timing to frames: a few frames of slack. */
        private const val TIMING_FRAMES = 8

        /** The reported lens position is quantised: within this many diopters it is at the held value. */
        const val LOCK_TOLERANCE_D = 0.05f

        /** A steady `[fps, fps]` when offered, else the closest range reaching fps. */
        fun pickFpsRange(ranges: Array<Range<Int>>, fps: Int): Range<Int>? =
            ranges.filter { it.upper == fps }.maxByOrNull { it.lower }
                ?: ranges.filter { it.upper >= fps }.minWithOrNull(compareBy({ it.upper }, { -it.lower }))
                ?: ranges.maxByOrNull { it.upper }
    }
}
