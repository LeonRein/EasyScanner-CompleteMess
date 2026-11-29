package com.rawmechatronics.easyscanner

import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.os.Looper
import android.os.Process
import android.util.Log
import java.nio.ByteBuffer

/**
 * One analysis frame's YUV_420_888 planes as the camera delivers them
 * ([timestampNs]: its sensor timestamp).
 */
class CameraFrame(
    val y: ByteBuffer,
    val yStride: Int,
    val u: ByteBuffer,
    val v: ByteBuffer,
    val uvStride: Int,
    val uvPixelStride: Int,
    val width: Int,
    val height: Int,
    val timestampNs: Long,
)

/**
 * The processing thread. Owns the native engine handle; camera frames,
 * configuration and commands all run here, in order, so the engine needs no
 * locks. Results go to the UI through a [TripleBuffer]: the camera never
 * waits for drawing and drawing never waits for the camera.
 */
class FrameProcessor(filesDir: String, private val listener: Listener) : ImageReader.OnImageAvailableListener {

    interface Listener {
        /** A new result is in [results] (called on the processing thread). */
        fun onResult(r: FrameResult)

        /** Status lines changed (JSON from the core), on the main thread. */
        fun onMessages(json: String)

        /** The core wants a photo keyframe now (called on the processing thread). */
        fun onPhotoDue()

        fun onError(msg: String)
    }

    private val thread = HandlerThread("es-proc", Process.THREAD_PRIORITY_URGENT_DISPLAY).apply { start() }
    val handler = Handler(thread.looper)
    private val main = Handler(Looper.getMainLooper())
    val results = TripleBuffer { FrameResult() }

    /** Gyro samples to fuse with each frame (null = none). */
    @Volatile var gyro: GyroStream? = null
    /** Rolling-shutter skew and exposure of the frames (null = unknown). */
    @Volatile var timing: RowTimingSource? = null
    /** Gets each frame's mean brightness while it wants it (the exposure control). */
    @Volatile var luma: LumaSink? = null
    private val gyroBatch = GyroStream.Batch()
    private var handle = 0L
    private var loggedW = 0
    private var loggedH = 0

    init {
        handler.post {
            try {
                handle = NativeLib.nativeCreate(filesDir)
            } catch (e: RuntimeException) {
                report("native core failed to start: ${e.message}")
            }
        }
    }

    /**
     * Counts the configurations handed to the core; [FrameResult.generation]
     * says which one a result was processed with, so the screen does not take
     * a result from before a settings change for one after it.
     */
    @Volatile var generation = 0
        private set
    private var appliedGeneration = 0

    fun configure(json: String) {
        val gen = ++generation
        handler.post {
            appliedGeneration = gen
            apply(json)
        }
    }

    private fun apply(json: String) {
        if (handle == 0L) return
        try {
            NativeLib.nativeConfigure(handle, json)
            pullMessages()
        } catch (e: RuntimeException) {
            report(e.message ?: "configure failed")
        }
    }

    /** Run [cmd] on the core's thread; [done] gets its reply on the main thread. */
    fun command(cmd: Cmd, arg: String? = null, done: (String) -> Unit = {}) {
        handler.post {
            if (handle == 0L) {
                // a caller waiting on the answer (Finish, a session start) must not wait for ever
                main.post { done(CORE_DOWN) }
                return@post
            }
            val msg = try {
                NativeLib.nativeCommand(handle, cmd.code, arg)
            } catch (e: RuntimeException) {
                e.message ?: "command failed"
            }
            pullMessages()
            main.post { done(msg) }
        }
    }

    /** Run [block] on the core's thread with the engine handle; nothing while the core is down. */
    fun withCore(block: (handle: Long) -> Unit) {
        handler.post { if (handle != 0L) block(handle) }
    }

    override fun onImageAvailable(reader: ImageReader) {
        val img = try {
            reader.acquireLatestImage()
        } catch (e: IllegalStateException) {
            null // reader closed by a resolution switch
        } ?: return
        try {
            val p = img.planes
            process(
                CameraFrame(
                    p[0].buffer, p[0].rowStride, p[1].buffer, p[2].buffer, p[1].rowStride, p[1].pixelStride,
                    img.width, img.height, img.timestamp,
                ),
            )
        } finally {
            img.close()
        }
    }

    /**
     * Run one analysis frame through the core and publish its result (on
     * the processing thread). The frame's buffers are read during the call
     * only. Returns the published result, which stays as it is until the
     * next call, or null when there is none.
     */
    fun process(f: CameraFrame): FrameResult? {
        if (handle == 0L) return null
        return try {
            if (f.width != loggedW || f.height != loggedH) {
                loggedW = f.width
                loggedH = f.height
                Log.i(TAG, "frames ${f.width}x${f.height}: y stride ${f.yStride}, uv stride ${f.uvStride} pixel stride ${f.uvPixelStride}")
            }
            gyro?.let { g ->
                g.drain(gyroBatch)
                if (gyroBatch.count > 0) {
                    NativeLib.nativePushGyro(handle, gyroBatch.timestampsNs, gyroBatch.rates, gyroBatch.count)
                }
            }
            luma?.takeIf { it.wantsLuma }?.onFrameLuma(f.timestampNs, meanLuma(f.y, f.yStride, f.width, f.height))
            val rows = timing?.rowTiming(f.timestampNs) ?: RowTiming.UNKNOWN
            val out = results.writeBuffer()
            val t0 = System.nanoTime()
            var n = NativeLib.nativeProcess(
                handle,
                f.y, f.yStride,
                f.u, f.v, f.uvStride, f.uvPixelStride,
                f.width, f.height, f.timestampNs, rows.readoutNs, rows.exposureNs, out.data,
            )
            out.procMs = (System.nanoTime() - t0) / 1e6
            if (n < 0) {
                // the frame was processed but its layers did not fit: grow for next time
                out.data = FloatArray(-n * 2)
                n = 0
            }
            out.length = n
            out.timestampNs = f.timestampNs
            out.generation = appliedGeneration
            if (n == 0) return null
            val ev = out.events()
            results.publish()
            if (ev and FrameResult.Ev.PHOTO_DUE != 0) listener.onPhotoDue()
            listener.onResult(out)
            if (ev and FrameResult.Ev.MESSAGES != 0) pullMessages()
            out
        } catch (e: RuntimeException) {
            Log.e(TAG, "frame failed", e)
            report(e.message ?: "frame failed")
            null
        }
    }

    /** The mean of a sparse grid of the luma plane: enough to follow the brightness, at no cost. */
    private fun meanLuma(y: ByteBuffer, rowStride: Int, width: Int, height: Int): Float {
        var sum = 0L
        var n = 0
        for (row in LUMA_STEP / 2 until height step LUMA_STEP) {
            val base = row * rowStride
            for (col in LUMA_STEP / 2 until width step LUMA_STEP) {
                sum += y.get(base + col).toInt() and 0xff
                n++
            }
        }
        return if (n == 0) 0f else sum.toFloat() / n
    }

    private fun pullMessages() {
        val json = try {
            NativeLib.nativeMessages(handle)
        } catch (e: RuntimeException) {
            return
        }
        main.post { listener.onMessages(json) }
    }

    private fun report(msg: String) = main.post { listener.onError(msg) }

    fun release() {
        handler.post {
            if (handle != 0L) NativeLib.nativeDestroy(handle)
            handle = 0L
        }
        thread.quitSafely()
    }

    companion object {
        private const val TAG = "EasyScanner"

        /** Pixels between the luma samples, in both directions. */
        private const val LUMA_STEP = 16

        /** What a command answers while the native core is not running. */
        const val CORE_DOWN = "the scanner core is not running"
    }
}
