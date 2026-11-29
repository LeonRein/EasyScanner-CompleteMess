package com.rawmechatronics.easyscanner

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Matrix
import android.net.Uri
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.ImageView
import android.widget.TextView
import androidx.appcompat.view.ContextThemeWrapper
import com.google.android.material.button.MaterialButton
import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.CalibFit
import com.rawmechatronics.easyscanner.FrameResult.CalibPhase
import com.rawmechatronics.easyscanner.FrameResult.H
import com.rawmechatronics.easyscanner.FrameResult.Place
import com.rawmechatronics.easyscanner.FrameResult.ScanStop
import com.rawmechatronics.easyscanner.FrameResult.Surface
import com.rawmechatronics.easyscanner.MotionCorrection.State
import com.rawmechatronics.easyscanner.databinding.ActivityMainBinding
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.roundToInt

/**
 * Every guided step and expert tab, laid out on the scanner screen's real
 * layout at a phone's size (docs/workflow.md, principle P6): the step's
 * essential lines (instruction, figure, progress, status, notice) are all
 * within the panel without scrolling, and no button label wraps. Each case
 * is also saved as a picture under build/screenshots/, for review.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
abstract class PanelLayoutTest(
    private val device: String,
    private val widthDp: Int,
    private val heightDp: Int,
    /**
     * Every essential line wholly in view. On a small phone only its start is
     * required: the user sees it is there and scrolls, rather than the camera
     * picture shrinking to nothing.
     */
    private val whole: Boolean,
) {

    private val ctx = ContextThemeWrapper(RuntimeEnvironment.getApplication(), R.style.Theme_EasyScanner)
    private val settings = AppSettings.load(ctx)

    private val guided = GuidedPanels(ctx, NoGuidedActions)
    private val expert = ExpertPanels(ctx, NoExpertActions)

    private val ready = Readiness(
        boardConfirmed = true,
        focusLocked = true,
        calibrated = true,
        shapeMeasured = true,
        gyroReady = true,
        planeReady = true,
    )
    private val calibrating = Readiness.NONE.copy(boardConfirmed = true, focusLocked = true)
    private val lens = LensState(diopters = 3.8f, settled = true, locked = true)
    private val lock = FocusLock(3.8f, heightMm = 262f)

    private fun frame(vararg slots: Pair<Int, Float>) = FrameResult(H.LEN).apply {
        data.fill(Float.NaN)
        data[H.VIEW_SPEED] = 0f
        data[H.VIEW_SPEED_MAX] = 1f
        slots.forEach { (slot, v) -> data[slot] = v }
        length = H.LEN
    }

    private val board = arrayOf(
        H.DETECTED to 1f, H.N_CORNERS to 42f, H.N_MARKERS to 24f, H.FOREIGN_MARKERS to 0f, H.CAM_Z to -262f,
        H.SURFACE_STATE to Surface.VERIFIED.toFloat(), H.SURFACE_PV_MM to 0.8f,
    )

    private fun screen(step: Step, readiness: Readiness, frame: FrameResult?, motion: State = State.FULL) = GuidedScreen(
        step = step,
        frame = frame,
        settings = settings,
        readiness = readiness,
        lens = lens,
        focusLock = lock,
        lockToKeep = false,
        motion = motion,
        planeActive = false,
        scanOn = false,
        sessionOpen = false,
        calibStopped = null,
        result = SavedResult(""),
    )

    @Test
    fun boardFound() = check("board-found", screen(Step.BOARD, Readiness.NONE, frame(*board)).copy(lens = lens.copy(locked = false)))

    @Test
    fun boardMismatch() = check("board-mismatch", screen(Step.BOARD, Readiness.NONE, frame(H.DETECTED to 0f, H.N_MARKERS to 9f)).copy(lens = lens.copy(locked = false)))

    @Test
    fun boardBlurredByALock() = check("board-locked-blind", screen(Step.BOARD, Readiness.NONE, frame(H.DETECTED to 0f, H.N_MARKERS to 0f)))

    @Test
    fun focusOnAutofocus() = check(
        "focus-auto",
        screen(Step.FOCUS, Readiness.NONE.copy(boardConfirmed = true), frame(*board)).copy(lens = lens.copy(locked = false), focusLock = null),
    )

    @Test
    fun focusLocked() = check("focus-locked", screen(Step.FOCUS, calibrating, frame(*board)))

    @Test
    fun focusLockToKeep() = check(
        "focus-keep",
        screen(Step.FOCUS, Readiness.NONE.copy(boardConfirmed = true), frame(*board)).copy(lockToKeep = true, focusLock = null),
    )

    @Test
    fun focusNotLockable() = check(
        "focus-fixed",
        screen(Step.FOCUS, Readiness.NONE.copy(boardConfirmed = true), frame(*board)).copy(lens = LensState(null, false, false, lockable = false)),
    )

    // a tilted pose with the square and the tilt in place, the distance not yet:
    // the longest instruction, all three checks and a notice at once
    private val collecting = arrayOf(
        *board,
        H.CALIB_STATE to Calib.COLLECTING.toFloat(), H.CALIB_COUNT to 6f, H.CALIB_TARGET to 13f,
        H.CALIB_TARGET_INDEX to 11f, H.CALIB_DONE_MASK to 0b11111110111.toFloat(), H.CALIB_SKIPPED_MASK to 0b1000.toFloat(),
        H.CALIB_TILT_DEG to 30f, H.CALIB_TILT_TOWARD_DEG to 135f,
        H.CALIB_PHASE to CalibPhase.ALIGNING.toFloat(), H.CALIB_FIT to (CalibFit.AIM or CalibFit.TILT).toFloat(),
        H.CALIB_RANGE_HINT to 1f, H.CALIB_RANGE_MM to 215f,
        H.SURFACE_VIEWS to 3f, H.SURFACE_VIEWS_MIN to 12f,
    )

    @Test
    fun calibrateCollecting() = check("calibrate-collecting", screen(Step.CALIBRATE, calibrating, frame(*collecting), State.GYRO_CALIBRATING))

    @Test
    fun calibrateRejected() = check(
        "calibrate-rejected",
        screen(
            Step.CALIBRATE, calibrating,
            frame(*collecting, H.CALIB_STATE to Calib.REJECTED.toFloat(), H.CALIB_REJECTION to Calib.REJECT_FOCAL_UNCERTAIN.toFloat()),
        ),
    )

    @Test
    fun calibrateFinishing() = check(
        "calibrate-finishing",
        screen(
            Step.CALIBRATE, calibrating.copy(calibrated = true),
            frame(*board, H.CALIB_STATE to Calib.SAVED.toFloat(), H.SURFACE_VIEWS to 7f, H.SURFACE_VIEWS_MIN to 12f),
            State.GYRO_CALIBRATING,
        ),
    )

    // the calibration as the person sees it: a frame of the simulated camera
    // and the core's result for it (core e2e test guided_calibration, saved
    // with EASYSCANNER_SCREENS), drawn by the real overlay and panel

    @Test
    fun calibrateFirstPose() = checkLive("calibrate-live-first", "careful-first")

    @Test
    fun calibrateFlatPose() = checkLive("calibrate-live-flat", "careful-flat")

    @Test
    fun calibrateTiltedPose() = checkLive("calibrate-live-tilted", "careful-tilted")

    @Test
    fun calibrateHolding() = checkLive("calibrate-live-holding", "careful-holding")

    // a moment after the last pose: camera and board shape saved together
    @Test
    fun calibrateSaved() = checkLive("calibrate-live-saved", "careful-saved", ready.copy(planeReady = false), State.FULL)

    @Test
    fun calibrateDone() = check("calibrate-done", screen(Step.CALIBRATE, ready.copy(planeReady = false), frame(*board)))

    @Test
    fun laserRunning() = check(
        "laser-running",
        screen(Step.LASER, ready.copy(planeReady = false), frame(*board, H.PLANE_LINES to 5f, H.PLANE_TARGET to 12f))
            .copy(planeActive = true),
    )

    @Test
    fun laserNeedsMoreTilt() = check(
        "laser-need-tilt",
        screen(
            Step.LASER,
            ready.copy(planeReady = false),
            frame(*board, H.PLANE_LINES to 12f, H.PLANE_TARGET to 12f, H.PLANE_ADVICE to FrameResult.PlaneAdvice.NEED_TILT.toFloat()),
        ).copy(planeActive = true),
    )

    @Test
    fun laserAfterTheScanSawItMove() = check(
        "laser-moved",
        screen(Step.LASER, ready, frame(*board, H.SCAN_STOP_REASON to ScanStop.LASER_MOVED.toFloat())).copy(sessionOpen = true),
    )

    @Test
    fun laserDone() = check("laser-done", screen(Step.LASER, ready, frame(*board)))

    @Test
    fun scanCloudFull() = check(
        "scan-full",
        screen(Step.SCAN, ready, frame(*board, H.CLOUD_POINTS to 2_000_000f, H.SCAN_STOP_REASON to ScanStop.CLOUD_FULL.toFloat()))
            .copy(sessionOpen = true),
    )

    @Test
    fun boardTooLittleInView() = check(
        "board-too-little",
        screen(Step.BOARD, Readiness.NONE, frame(*board, H.N_CORNERS to 6f)).copy(lens = lens.copy(locked = false)),
    )

    @Test
    fun scanPlaceTheObject() = check("scan-place", screen(Step.SCAN, ready, frame(*board, H.PLACE_CHECK to Place.CONFIRMED.toFloat())))

    @Test
    fun scanStartWaitsForTheShapeCheck() {
        val s = screen(Step.SCAN, ready, frame(*board, H.PLACE_CHECK to Place.CHECKING.toFloat(), H.PLACE_VIEWS to 1f))
        assertFalse("Start waits for the shape check (T-5-placed)", guided.content(s).primary!!.enabled)
        check("scan-place-checking", s)
    }

    @Test
    fun scanStartsAnywayWhenTheBoardCannotBeChecked() {
        val s = screen(Step.SCAN, ready, frame(*board, H.PLACE_CHECK to Place.TIMED_OUT.toFloat()))
        val content = guided.content(s)
        assertTrue("Start after the timeout (T-5-placed-timeout)", content.primary!!.enabled)
        assertEquals(ctx.getString(R.string.place_unchecked), content.notice?.text)
        check("scan-place-unchecked", s)
    }

    @Test
    fun scanRunning() = check(
        "scan-running",
        screen(
            Step.SCAN, ready,
            frame(*board, H.CLOUD_POINTS to 124_000f, H.PLANE_CHECK_MM to 0.4f, H.SURFACE_STATE to Surface.VERIFIED.toFloat(), H.SURFACE_PV_MM to 0.8f),
        ).copy(scanOn = true, sessionOpen = true),
    )

    @Test
    fun scanStoppedByTheLaser() = check(
        "scan-laser-moved",
        screen(Step.SCAN, ready, frame(*board, H.CLOUD_POINTS to 48_000f, H.SCAN_STOP_REASON to ScanStop.LASER_MOVED.toFloat()))
            .copy(sessionOpen = true),
    )

    @Test
    fun saved() = check(
        "done",
        screen(Step.DONE, ready, frame(*board)).copy(
            result = SavedResult(
                "Saved to Download/EasyScanner/2026-11-28_1912",
                "Point cloud and 18 photos (21 files)",
                Uri.parse("content://scan.ply"),
            ),
        ),
    )

    private fun expertScreen(mode: ExpertMode, frame: FrameResult) = ExpertScreen(
        mode = mode,
        frame = frame,
        details = listOf("motion: gyro and rolling shutter corrected", "calib: saved | fx 1382 ±1.2 cx 961 ±0.8 rms 0.31px"),
        laserEnabled = true,
        planeActive = mode == ExpertMode.LASER,
        scanOn = false,
        photosOpen = false,
    )

    @Test
    fun expertView() = checkExpert("expert-view", expertScreen(ExpertMode.VIEW, frame(*board)))

    @Test
    fun expertCamera() = checkExpert("expert-camera", expertScreen(ExpertMode.CAMERA, frame(*collecting)))

    @Test
    fun expertLaser() = checkExpert("expert-laser", expertScreen(ExpertMode.LASER, frame(*board, H.PLANE_LINES to 5f, H.PLANE_TARGET to 12f)))

    @Test
    fun expertScan() = checkExpert("expert-scan", expertScreen(ExpertMode.SCAN, frame(*board, H.CLOUD_POINTS to 124_000f)))

    private fun check(name: String, s: GuidedScreen) = render(name, guided.content(s), expert = false)

    private fun checkLive(name: String, fixture: String, readiness: Readiness = calibrating, motion: State = State.GYRO_CALIBRATING) {
        val r = fixtureResult(fixture)
        render(name, guided.content(screen(Step.CALIBRATE, readiness, r, motion)), expert = false, live = r to fixtureFrame(fixture, r))
    }

    /** A result the core wrote, as the JNI hands it over. */
    private fun fixtureResult(name: String): FrameResult {
        val bytes = javaClass.getResourceAsStream("/calib-screens/$name.bin")!!.use { it.readBytes() }
        val floats = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN).asFloatBuffer()
        return FrameResult(floats.remaining()).apply {
            floats.get(data)
            length = data.size
        }
    }

    /** The camera frame, at the analysis size and turned upright as the preview shows it (sensor at 90°). */
    private fun fixtureFrame(name: String, r: FrameResult): Bitmap {
        val jpeg = javaClass.getResourceAsStream("/calib-screens/$name.jpg")!!.use { BitmapFactory.decodeStream(it) }
        val full = Bitmap.createScaledBitmap(jpeg, r[H.FRAME_W].toInt(), r[H.FRAME_H].toInt(), true)
        return Bitmap.createBitmap(full, 0, 0, full.width, full.height, Matrix().apply { postRotate(90f) }, true)
    }

    private fun checkExpert(name: String, s: ExpertScreen) = render(name, expert.content(s), expert = true, tab = s.mode)

    private fun render(name: String, content: PanelContent, expert: Boolean, tab: ExpertMode? = null, live: Pair<FrameResult, Bitmap>? = null) {
        val b = ActivityMainBinding.inflate(LayoutInflater.from(ctx))
        b.previewFrame.setBackgroundColor(Color.DKGRAY)
        b.modes.showIf(expert)
        b.stepTitle.showIf(!expert)
        tab?.let {
            b.modes.check(
                when (it) {
                    ExpertMode.VIEW -> R.id.modeView
                    ExpertMode.CAMERA -> R.id.modeCamera
                    ExpertMode.LASER -> R.id.modeLaser
                    ExpertMode.SCAN -> R.id.modeScan
                }
            )
        }
        live?.let { (r, picture) ->
            b.previewFrame.addView(
                ImageView(ctx).apply {
                    scaleType = ImageView.ScaleType.FIT_CENTER
                    setImageBitmap(picture)
                },
                0,
            )
            b.overlay.sensorOrientation = 90
            b.overlay.keepBelow = b.topActions
            b.overlay.source = TripleBuffer { FrameResult(r.data.size) }.apply {
                writeBuffer().let { r.data.copyInto(it.data); it.length = r.length }
                publish()
            }
        }
        // the notice shows once it has held a moment: render twice, a second apart
        var now = 0L
        val panel = PanelView(b) { now }
        panel.render(content)
        now += 1000
        panel.render(content)
        if (!expert) panel.setStepPosition(2, GuidedPanels.STEPS.size)

        val density = ctx.resources.displayMetrics.density
        val w = (widthDp * density).roundToInt()
        val h = (heightDp * density).roundToInt()
        b.root.measure(View.MeasureSpec.makeMeasureSpec(w, View.MeasureSpec.EXACTLY), View.MeasureSpec.makeMeasureSpec(h, View.MeasureSpec.EXACTLY))
        b.root.layout(0, 0, w, h)
        save(name, b.root, w, h)

        // the notice is pinned over the actions: wholly on screen, its text uncut
        if (b.notice.visibility == View.VISIBLE) {
            assertTrue("$device/$name: the notice is squeezed", b.noticeText.height >= b.noticeText.layout.height)
        }
        // the essential lines, all within the panel's visible part
        val viewport = b.panelScroll.height - b.panelScroll.paddingBottom
        val essential = listOf(b.instruction, b.metric, b.progressRow, b.status).filter { it.visibility == View.VISIBLE }
        for (v in essential) {
            val bottom = bottomIn(v, b.panelScroll)
            val top = bottom - v.height
            val label = ctx.resources.getResourceEntryName(v.id)
            if (whole) {
                assertTrue("$device/$name: $label ends at $bottom px, below the visible $viewport px", bottom <= viewport)
            } else {
                assertTrue("$device/$name: $label starts at $top px, below the visible $viewport px", top < viewport)
            }
        }
        // the mode tabs of expert mode keep their whole names
        if (expert) {
            for (tab in listOf(b.modeView, b.modeCamera, b.modeLaser, b.modeScan)) {
                assertTrue("$device/$name: tab \"${tab.text}\" is cut off", !tab.isEllipsized() && tab.lineCount <= 1)
            }
        }
        for (button in listOf(b.primaryAction, b.secondaryAction).filter { it.visibility == View.VISIBLE }) {
            assertTrue("$device/$name: \"${button.text}\" wraps", button.lineCount <= 1)
        }
        val texts = listOf(b.instruction, b.status, b.noticeText, b.progressLabel, b.stepTitle).filter { it.visibility == View.VISIBLE }
        for (t in texts) assertTrue("$device/$name: ${ctx.resources.getResourceEntryName(t.id)} is cut off", !t.isEllipsized())
    }

    /** The bottom of [v] in [ancestor]'s content coordinates. */
    private fun bottomIn(v: View, ancestor: ViewGroup): Int {
        var bottom = v.bottom
        var parent = v.parent as View
        while (parent !== ancestor) {
            bottom += parent.top
            parent = parent.parent as View
        }
        return bottom
    }

    private fun TextView.isEllipsized(): Boolean {
        val l = layout ?: return false
        return (0 until l.lineCount).any { l.getEllipsisCount(it) > 0 }
    }

    private fun save(name: String, root: View, w: Int, h: Int) {
        val bitmap = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        root.draw(Canvas(bitmap))
        val dir = File("build/screenshots/$device").apply { mkdirs() }
        File(dir, "$name.png").outputStream().use { bitmap.compress(Bitmap.CompressFormat.PNG, 100, it) }
        // a small copy at two pixels per dp, which CI also prints into its log for reviewers
        // that cannot download the artifact
        val scale = 2f / ctx.resources.displayMetrics.density
        val small = Bitmap.createScaledBitmap(bitmap, (w * scale).roundToInt(), (h * scale).roundToInt(), true)
        val smallDir = File("build/screenshots-small/$device").apply { mkdirs() }
        File(smallDir, "$name.jpg").outputStream().use { small.compress(Bitmap.CompressFormat.JPEG, 80, it) }
    }

    private object NoGuidedActions : GuidedActions {
        override fun openStep(step: Step) {}
        override fun confirmBoard() {}
        override fun chooseBoard() {}
        override fun lockFocus(diopters: Float) {}
        override fun keepFocusLock() {}
        override fun unlockFocus() {}
        override fun calibration(cmd: Cmd) {}
        override fun measureShapeAgain() {}
        override fun togglePlane() {}
        override fun forcePlane() {}
        override fun toggleScan() {}
        override fun finishScan() {}
        override fun discardScan() {}
        override fun snapPhoto() {}
        override fun newScan() {}
        override fun sharePly(uri: Uri) {}
        override fun next() {}
    }

    private object NoExpertActions : ExpertActions {
        override fun toggleLaserDetection() {}
        override fun command(cmd: Cmd) {}
        override fun forcePlane() {}
        override fun toggleScan() {}
        override fun exportPly() {}
        override fun togglePhotos() {}
        override fun confirm(label: Int, question: Int, run: () -> Unit) {}
        override fun showHelp(text: String) {}
    }
}

/** Pixel 10 Pro, the screen below its status bar and gesture bar. */
@Config(sdk = [34], qualifiers = "w410dp-h838dp-port-xxhdpi")
class Pixel10ProPanelLayoutTest : PanelLayoutTest("pixel10pro", 410, 838, whole = true)

/** A small phone (360 × 640 dp, docs/workflow.md P6) below its status bar and three-button navigation bar. */
@Config(sdk = [34], qualifiers = "w360dp-h592dp-port-xhdpi")
class SmallPhonePanelLayoutTest : PanelLayoutTest("small", 360, 592, whole = false)
