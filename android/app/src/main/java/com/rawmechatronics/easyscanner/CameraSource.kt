package com.rawmechatronics.easyscanner

import android.util.Size

/**
 * The camera behind the scanner screen: it finds the back cameras, streams
 * the preview and the analysis frames, and takes the stills. On a phone this
 * is [CameraController] (Camera2); the user-journey harness puts a simulated
 * camera in its place (see [CameraSourceProvider]).
 */
interface CameraSource : RowTimingSource, LumaSink {

    /** Where the camera's frames and troubles go; called on the threads each says. */
    class Callbacks(
        /** Analysis frames, on the processing thread. */
        val frames: FrameProcessor,
        val onError: (String) -> Unit,
        /** The camera could not stream this analysis size (camera thread). */
        val onSizeFailed: (Size) -> Unit,
        /** A still arrived (still thread). */
        val onStill: (Still) -> Unit,
        /**
         * A still could not be taken (camera thread); `fatal` = no still stream
         * can be had at all, so asking again is pointless.
         */
        val onStillFailed: (msg: String, fatal: Boolean) -> Unit,
        /**
         * The open camera was taken away (another app, split screen, a policy;
         * camera thread). It is closed; opening it again is up to the caller.
         */
        val onDisconnected: () -> Unit,
        /** Whether the lens is still on its way to the held value changed (camera thread); see [lensSettled]. */
        val onLensMoving: (Boolean) -> Unit = {},
    )

    /** The preview has somewhere to go: the camera may be opened. */
    val previewReady: Boolean

    /** Lens focus of the last frame (diopters), for locking it where autofocus settled. */
    val focusDiopters: Float?

    /** Autofocus had settled (or the focus is manual) at [focusDiopters]. */
    val focusSettled: Boolean

    /**
     * The lens position the last frame's request held the lens at (diopters),
     * null while it ran on autofocus: what the camera really does, whatever
     * the settings say.
     */
    val heldDiopters: Float?

    /**
     * The lens is held and reports itself stationary at the held value
     * (docs/workflow.md, `T-2-settled`): only then does it count as locked.
     * True while it runs on autofocus.
     */
    val lensSettled: Boolean

    /** The back cameras' ids, best first; may throw `CameraAccessException`. */
    fun backCameraIds(): List<String>

    /** What the app needs to know about camera [id]; may throw `CameraAccessException`. */
    fun describe(id: String, targetFps: Int, maxLongSide: Int): CameraInfo

    /** Open camera [info] with the analysis stream at [analysis]. */
    fun open(info: CameraInfo, analysis: Size, settings: AppSettings)

    /** Switch the analysis stream to [size]. */
    fun setAnalysisSize(size: Size)

    /** Stream stills at the first of [sizes] the camera accepts (largest first), or none for an empty list. */
    fun setStills(sizes: List<Size>)

    /** Take one still with the current focus and exposure. */
    fun captureStill()

    /** New focus / exposure / fps settings on the running camera. */
    fun applySettings(s: AppSettings)

    /** Expose by [plan] from now on (the step's row of the matrix). */
    fun setExposurePlan(plan: ExposurePlan)

    /** A new step under the same held plan: meter once more, then hold again. */
    fun meterExposureAgain()

    /**
     * The board is not found under the short exposure (`T-4-dark`): raise
     * the exposure one step. [done] gets false when it is at its limit already.
     */
    fun raiseForDarkBoard(done: (Boolean) -> Unit = {})

    fun close()

    /** Close, and stop the camera's threads for good. */
    fun quit()
}

/**
 * An [android.app.Application] that brings its own camera: the scanner
 * screen takes its [CameraSource] from it instead of opening the phone's.
 * Only the user-journey harness's application implements it.
 */
fun interface CameraSourceProvider {
    fun cameraSource(callbacks: CameraSource.Callbacks): CameraSource
}
