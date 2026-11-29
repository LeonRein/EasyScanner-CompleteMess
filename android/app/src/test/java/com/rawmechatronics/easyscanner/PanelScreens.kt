package com.rawmechatronics.easyscanner

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Matrix
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.ImageView
import android.widget.TextView
import androidx.appcompat.view.ContextThemeWrapper
import com.rawmechatronics.easyscanner.FrameResult.Calib
import com.rawmechatronics.easyscanner.FrameResult.CalibFit
import com.rawmechatronics.easyscanner.FrameResult.CalibPhase
import com.rawmechatronics.easyscanner.FrameResult.H
import com.rawmechatronics.easyscanner.FrameResult.Surface
import com.rawmechatronics.easyscanner.databinding.ActivityMainBinding
import org.junit.Assert.assertTrue
import org.robolectric.RuntimeEnvironment
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.roundToInt

/**
 * The scanner screen's real layout at one phone's size, for laying panels out
 * and checking them (docs/workflow.md, principle P6): the step's essential
 * lines (instruction, figure, progress, status, notice) are all within the
 * panel without scrolling, and no button label wraps. Each case is also
 * saved as a picture under build/screenshots/, for review.
 */
class PanelScreens(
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

    val ctx = ContextThemeWrapper(RuntimeEnvironment.getApplication(), R.style.Theme_EasyScanner)

    fun frame(vararg slots: Pair<Int, Float>) = FrameResult(H.LEN).apply {
        data.fill(Float.NaN)
        data[H.VIEW_SPEED] = 0f
        data[H.VIEW_SPEED_MAX] = 1f
        slots.forEach { (slot, v) -> data[slot] = v }
        length = H.LEN
    }

    val board = arrayOf(
        H.DETECTED to 1f, H.N_CORNERS to 42f, H.N_MARKERS to 24f, H.FOREIGN_MARKERS to 0f, H.CAM_Z to -262f,
        H.SURFACE_STATE to Surface.VERIFIED.toFloat(), H.SURFACE_PV_MM to 0.8f,
    )

    // a tilted pose with the square and the tilt in place, the distance not yet:
    // the longest instruction, all three checks and a notice at once
    val collecting = arrayOf(
        *board,
        H.CALIB_STATE to Calib.COLLECTING.toFloat(), H.CALIB_COUNT to 6f, H.CALIB_TARGET to 13f,
        H.CALIB_TARGET_INDEX to 11f, H.CALIB_DONE_MASK to 0b11111110111.toFloat(), H.CALIB_SKIPPED_MASK to 0b1000.toFloat(),
        H.CALIB_TILT_DEG to 30f, H.CALIB_TILT_TOWARD_DEG to 135f,
        H.CALIB_PHASE to CalibPhase.ALIGNING.toFloat(), H.CALIB_FIT to (CalibFit.AIM or CalibFit.TILT).toFloat(),
        H.CALIB_RANGE_HINT to 1f, H.CALIB_RANGE_MM to 215f,
        H.SURFACE_VIEWS to 3f, H.SURFACE_VIEWS_MIN to 12f,
    )

    /** A result the core wrote, as the JNI hands it over. */
    fun fixtureResult(name: String): FrameResult {
        val bytes = javaClass.getResourceAsStream("/calib-screens/$name.bin")!!.use { it.readBytes() }
        val floats = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN).asFloatBuffer()
        return FrameResult(floats.remaining()).apply {
            floats.get(data)
            length = data.size
        }
    }

    /** The camera frame, at the analysis size and turned upright as the preview shows it (sensor at 90°). */
    fun fixtureFrame(name: String, r: FrameResult): Bitmap {
        val jpeg = javaClass.getResourceAsStream("/calib-screens/$name.jpg")!!.use { BitmapFactory.decodeStream(it) }
        val full = Bitmap.createScaledBitmap(jpeg, r[H.FRAME_W].toInt(), r[H.FRAME_H].toInt(), true)
        return Bitmap.createBitmap(full, 0, 0, full.width, full.height, Matrix().apply { postRotate(90f) }, true)
    }

    /**
     * Lay [content] out on the scanner screen and check it. [tabs] puts expert
     * mode's tab row into its slot and returns the tabs, whose names must fit.
     */
    fun render(name: String, content: PanelContent, tabs: ((ViewGroup) -> List<TextView>)? = null, live: Pair<FrameResult, Bitmap>? = null) {
        val b = ActivityMainBinding.inflate(LayoutInflater.from(ctx))
        b.previewFrame.setBackgroundColor(Color.DKGRAY)
        val expert = tabs != null
        val tabButtons = tabs?.invoke(b.expertTabs).orEmpty()
        b.expertTabs.showIf(expert)
        b.stepTitle.showIf(!expert)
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
        for (tab in tabButtons) {
            assertTrue("$device/$name: tab \"${tab.text}\" is cut off", !tab.isEllipsized() && tab.lineCount <= 1)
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
}
