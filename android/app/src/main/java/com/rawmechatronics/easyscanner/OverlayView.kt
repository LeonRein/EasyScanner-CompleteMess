package com.rawmechatronics.easyscanner

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Matrix
import android.graphics.Paint
import android.os.SystemClock
import android.util.AttributeSet
import android.view.View
import androidx.core.view.isVisible
import com.rawmechatronics.easyscanner.FrameResult.Layer

/**
 * Draws the newest [FrameResult]'s layers over the camera preview. Layers are
 * in analysis-frame pixels (sensor orientation); one matrix rotates and
 * scales them onto the view, so the float data is drawn in place, uncopied.
 */
class OverlayView @JvmOverloads constructor(ctx: Context, attrs: AttributeSet? = null) : View(ctx, attrs) {

    var source: TripleBuffer<FrameResult>? = null
    var sensorOrientation = 90

    private val m = Matrix()
    private val dp = resources.displayMetrics.density

    private fun stroke(color: Int, widthDp: Float, round: Boolean = false) = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        this.color = color
        style = Paint.Style.STROKE
        strokeWidth = widthDp * dp
        if (round) strokeCap = Paint.Cap.ROUND
    }

    private val paints = mapOf(
        Layer.CORNERS to stroke(Color.rgb(129, 140, 248), 5f, round = true),
        Layer.GRID to stroke(Color.argb(170, 90, 180, 200), 1f),
        Layer.OUTLINE to stroke(Color.rgb(129, 140, 248), 2f),
        Layer.AXIS_X to stroke(Color.rgb(255, 64, 64), 3f),
        Layer.AXIS_Y to stroke(Color.rgb(64, 230, 64), 3f),
        Layer.AXIS_Z to stroke(Color.rgb(64, 120, 255), 3f),
        Layer.VOLUME to stroke(Color.argb(150, 60, 110, 120), 1f),
        Layer.CLOUD to stroke(Color.rgb(170, 210, 190), 2f, round = true),
        Layer.LASER_RAW to stroke(Color.rgb(255, 0, 255), 3f, round = true),
        Layer.LASER_IN to stroke(Color.rgb(255, 255, 0), 3f, round = true),
        Layer.LASER_OUT to stroke(Color.rgb(120, 120, 120), 3f, round = true),
        Layer.LASER_FIT to stroke(Color.rgb(255, 165, 0), 2f),
    )

    /** The camera calibration's target, ring and level while it collects views. */
    private val calib = CalibrationOverlay(dp).apply { tiltLabel = ctx.getString(R.string.calib_check_tilt) }

    /**
     * The buttons over the picture's top (a sibling of this view): the
     * calibration's level stays below them while they show.
     */
    var keepBelow: View? = null

    /** A calibration view was just taken at [nowMs] (uptime): flash and tick. */
    fun captured(nowMs: Long) {
        calib.captured(nowMs)
        postInvalidateOnAnimation()
    }

    override fun onDraw(canvas: Canvas) {
        val r = source?.latest() ?: return
        val fw = r[FrameResult.H.FRAME_W]
        val fh = r[FrameResult.H.FRAME_H]
        if (fw <= 0f || fh <= 0f) return
        val rot = ((sensorOrientation % 360) + 360) % 360
        val (rw, rh) = if (rot % 180 == 0) fw to fh else fh to fw
        val s = minOf(width / rw, height / rh)
        m.reset()
        m.postRotate(rot.toFloat())
        when (rot) {
            90 -> m.postTranslate(fh, 0f)
            180 -> m.postTranslate(fw, fh)
            270 -> m.postTranslate(0f, fw)
        }
        m.postScale(s, s)
        m.postTranslate((width - rw * s) / 2f, (height - rh * s) / 2f)

        val status = CalibrationStatus.of(r)
        canvas.save()
        canvas.concat(m)
        r.forEachLayer { kind, stride, count, offset ->
            // while calibrating, the target square says enough about the board:
            // no corners, grid, outline, axes or scan volume
            if (status.collecting && kind in CALIBRATION_HIDDEN) return@forEachLayer
            val paint = paints[kind] ?: return@forEachLayer
            val base = paint.strokeWidth
            paint.strokeWidth = base / s // widths are in screen pixels
            if (stride == 4) canvas.drawLines(r.data, offset, count * 4, paint)
            else if (stride == 2) canvas.drawPoints(r.data, offset, count * 2, paint)
            paint.strokeWidth = base
        }
        canvas.restore()
        // in view pixels: the ring and the level keep their size on any screen
        calib.clearTop = keepBelow?.takeIf { it.isVisible }?.let { it.bottom - top.toFloat() } ?: 0f
        calib.draw(canvas, r, status, m, s, SystemClock.uptimeMillis())
    }

    private companion object {
        /** Layers left out while the calibration collects views. */
        val CALIBRATION_HIDDEN = setOf(Layer.CORNERS, Layer.GRID, Layer.OUTLINE, Layer.AXIS_X, Layer.AXIS_Y, Layer.AXIS_Z, Layer.VOLUME)
    }
}
