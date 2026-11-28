package com.rawmechatronics.easyscanner

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Matrix
import android.graphics.Paint
import android.util.AttributeSet
import android.view.View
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
        Layer.CORNERS_SHARP to stroke(Color.rgb(74, 222, 128), 6f, round = true),
        Layer.CORNERS_BLURRED to stroke(Color.argb(200, 150, 150, 150), 5f, round = true),
    )

    /** The image cells a camera calibration has not seen the board in yet. */
    private val unseenCell = Paint().apply {
        color = Color.argb(80, 255, 183, 77)
        style = Paint.Style.FILL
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

        canvas.save()
        canvas.concat(m)
        drawUnseenCells(canvas, CalibrationStatus.of(r), fw, fh)
        r.forEachLayer { kind, stride, count, offset ->
            val paint = paints[kind] ?: return@forEachLayer
            val base = paint.strokeWidth
            paint.strokeWidth = base / s // widths are in screen pixels
            if (stride == 4) canvas.drawLines(r.data, offset, count * 4, paint)
            else if (stride == 2) canvas.drawPoints(r.data, offset, count * 2, paint)
            paint.strokeWidth = base
        }
        canvas.restore()
    }

    /** Shade the frame's cells still short of calibration views, in frame pixels. */
    private fun drawUnseenCells(canvas: Canvas, s: CalibrationStatus, fw: Float, fh: Float) {
        if (!s.showsCells) return
        val (cw, ch) = fw / s.gridCols to fh / s.gridRows
        for (row in 0 until s.gridRows) {
            for (col in 0 until s.gridCols) {
                if ((s.missingCells and (1 shl (row * s.gridCols + col))) == 0) continue
                canvas.drawRect(col * cw, row * ch, (col + 1) * cw, (row + 1) * ch, unseenCell)
            }
        }
    }
}
