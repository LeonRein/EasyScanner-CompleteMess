package com.rawmechatronics.easyscanner

import android.graphics.Canvas
import android.graphics.Color
import android.graphics.DashPathEffect
import android.graphics.Matrix
import android.graphics.Paint
import android.graphics.Path
import android.graphics.RectF
import com.rawmechatronics.easyscanner.FrameResult.CalibFit
import com.rawmechatronics.easyscanner.FrameResult.CalibPhase
import com.rawmechatronics.easyscanner.FrameResult.H
import com.rawmechatronics.easyscanner.FrameResult.Layer
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * The calibration's guidance over the camera picture, the screen half of
 * `calib_guide`:
 *
 * - a ring fixed in the middle of the picture, where the blue square (a
 *   patch of the board, drawn on the board) must sit; its size is the
 *   distance the square must fill it at. It turns green when both fit and
 *   fills up while the phone is held there;
 * - an arrow toward the square while it is far outside the ring;
 * - a level with a ball and a fixed ring for the tilt, in a corner;
 * - a short flash and a check mark when a view is taken.
 *
 * Nothing here moves with the hand except the square and the ball, which
 * are what the hand moves.
 */
class CalibrationOverlay(private val dp: Float) {

    private val blue = Color.rgb(61, 123, 255)
    private val green = Color.rgb(76, 217, 100)
    private val ballColor = Color.rgb(255, 204, 0)

    private val patchFill = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val patchEdge = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 3 * dp }
    private val ring = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 3 * dp }
    private val ringShadow = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 6 * dp
        color = Color.argb(90, 0, 0, 0)
    }
    private val dashed = DashPathEffect(floatArrayOf(10 * dp, 7 * dp), 0f)
    /** Finer dashes for the level's small ring, which the big ones would break into a C. */
    private val dashedFine = DashPathEffect(floatArrayOf(3 * dp, 2.5f * dp), 0f)
    private val holdArc = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 6 * dp
        strokeCap = Paint.Cap.ROUND
        color = green
    }
    private val arrow = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL; color = Color.WHITE }
    private val card = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL; color = Color.argb(170, 0, 0, 0) }
    private val levelEdge = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.5f * dp
        color = Color.argb(150, 255, 255, 255)
    }
    private val ball = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val label = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.WHITE
        textSize = 14 * dp
        textAlign = Paint.Align.CENTER
    }
    private val flash = Paint().apply { style = Paint.Style.FILL }
    private val check = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 8 * dp
        strokeCap = Paint.Cap.ROUND
        strokeJoin = Paint.Join.ROUND
        color = Color.WHITE
    }
    private val rect = RectF()
    private val corners = FloatArray(4)
    /** The ring's radius (frame px) last published, kept through frames without one. */
    private var ringPx = Float.NaN
    private val path = Path()
    private val pts = FloatArray(8)
    private val vec = FloatArray(4)

    /** When the last view was taken (uptime ms), for the flash. */
    private var capturedAt = -1_000_000L

    /** The tilt label ("Tilt"), set by the view from resources. */
    var tiltLabel = "Tilt"

    fun captured(nowMs: Long) {
        capturedAt = nowMs
    }

    /**
     * Draw the guidance of [r] while the calibration collects. [m] maps the
     * frame's pixels onto the view; [s] is its scale (view px per frame px).
     */
    fun draw(canvas: Canvas, r: FrameResult, status: CalibrationStatus, m: Matrix, s: Float, nowMs: Long) {
        val sinceCapture = nowMs - capturedAt
        if (sinceCapture < FLASH_MS) drawFlash(canvas, sinceCapture)
        if (!status.collecting || status.targetIndex == null) {
            // the next calibration sets its own distance
            if (!status.collecting) ringPx = Float.NaN
            return
        }
        val fits = status.phase == CalibPhase.HOLDING || status.phase == CalibPhase.CAPTURED
        val fw = r[H.FRAME_W]
        val fh = r[H.FRAME_H]
        drawPatch(canvas, r, m, fits)
        // the ring, fixed in the middle of the picture
        vec[0] = fw / 2f; vec[1] = fh / 2f
        m.mapPoints(vec, 0, vec, 0, 1)
        val (cx, cy) = vec[0] to vec[1]
        // the ring stays where it is while no frame measures the board (a
        // capture, a lost board): its size is the distance, which only the
        // first view changes
        r[H.CALIB_RING_PX].takeUnless { it.isNaN() }?.let { ringPx = it }
        val radius = ringPx * s
        val placed = status.fits(CalibFit.AIM) && status.fits(CalibFit.RANGE)
        if (!radius.isNaN()) {
            ring.color = if (placed) green else Color.WHITE
            ring.pathEffect = if (placed) null else dashed
            canvas.drawCircle(cx, cy, radius, ringShadow)
            canvas.drawCircle(cx, cy, radius, ring)
            if (fits && status.hold > 0f) {
                val arc = radius + 8 * dp
                rect.set(cx - arc, cy - arc, cx + arc, cy + arc)
                canvas.drawArc(rect, -90f, 360f * status.hold, false, holdArc)
            }
            drawArrow(canvas, r, m, cx, cy, radius)
        }
        // the level sits in the picture's top-right corner, also where the
        // picture does not fill the view
        corners[0] = 0f; corners[1] = 0f; corners[2] = fw; corners[3] = fh
        m.mapPoints(corners)
        val right = min(canvas.width.toFloat(), max(corners[0], corners[2]))
        val top = max(0f, min(corners[1], corners[3]))
        drawLevel(canvas, r, status, m, right, top)
        if (sinceCapture < CHECK_MS) drawCheck(canvas, cx, cy, if (radius.isNaN()) 96 * dp else radius)
    }

    /** The target's patch of the board, as it lies on the board now. */
    private fun drawPatch(canvas: Canvas, r: FrameResult, m: Matrix, fits: Boolean) {
        var found = false
        r.forEachLayer { kind, stride, count, offset ->
            if (kind == Layer.CALIB_PATCH && stride == 2 && count == 4) {
                System.arraycopy(r.data, offset, pts, 0, 8)
                found = true
            }
        }
        if (!found) return
        m.mapPoints(pts)
        path.reset()
        path.moveTo(pts[0], pts[1])
        for (i in 1 until 4) path.lineTo(pts[2 * i], pts[2 * i + 1])
        path.close()
        val c = if (fits) green else blue
        patchFill.color = Color.argb(110, Color.red(c), Color.green(c), Color.blue(c))
        patchEdge.color = c
        canvas.drawPath(path, patchFill)
        canvas.drawPath(path, patchEdge)
    }

    /** While the square is well outside the ring: an arrow from the ring toward it. */
    private fun drawArrow(canvas: Canvas, r: FrameResult, m: Matrix, cx: Float, cy: Float, radius: Float) {
        val ax = r[H.CALIB_AIM_X]
        val ay = r[H.CALIB_AIM_Y]
        if (ax.isNaN() || ay.isNaN()) return
        vec[0] = ax; vec[1] = ay
        m.mapPoints(vec, 0, vec, 0, 1)
        val (dx, dy) = vec[0] - cx to vec[1] - cy
        val dist = hypot(dx, dy)
        if (dist < 1.8f * radius) return
        val a = atan2(dy, dx)
        val tip = min(dist - radius * 0.3f, radius * 1.9f)
        val base = radius * 1.15f
        val (ux, uy) = cos(a) to sin(a)
        val (nx, ny) = -uy to ux
        val head = 16 * dp
        // no room for a shaft: the square is next to the ring and in sight
        if (tip - head * 1.6f < base) return
        path.reset()
        path.moveTo(cx + ux * tip, cy + uy * tip)
        path.lineTo(cx + ux * (tip - head * 1.6f) + nx * head, cy + uy * (tip - head * 1.6f) + ny * head)
        path.lineTo(cx + ux * (tip - head * 1.6f) + nx * head * 0.4f, cy + uy * (tip - head * 1.6f) + ny * head * 0.4f)
        path.lineTo(cx + ux * base + nx * head * 0.4f, cy + uy * base + ny * head * 0.4f)
        path.lineTo(cx + ux * base - nx * head * 0.4f, cy + uy * base - ny * head * 0.4f)
        path.lineTo(cx + ux * (tip - head * 1.6f) - nx * head * 0.4f, cy + uy * (tip - head * 1.6f) - ny * head * 0.4f)
        path.lineTo(cx + ux * (tip - head * 1.6f) - nx * head, cy + uy * (tip - head * 1.6f) - ny * head)
        path.close()
        canvas.drawPath(path, arrow)
    }

    /**
     * The tilt level in the top-right corner: the ball is the board's normal
     * in the camera, so it rolls toward the side of the phone that is lowered;
     * its ring is the target tilt. Directions go through [m] like the picture,
     * so "toward the top edge" on the level is toward the phone's top edge.
     */
    private fun drawLevel(canvas: Canvas, r: FrameResult, status: CalibrationStatus, m: Matrix, pictureRight: Float, pictureTop: Float) {
        val size = 92 * dp
        val left = pictureRight - size - 12 * dp
        val top = max(64 * dp, pictureTop + 12 * dp)
        rect.set(left, top, left + size, top + size + 18 * dp)
        canvas.drawRoundRect(rect, 14 * dp, 14 * dp, card)
        val cx = left + size / 2
        val cy = top + size / 2 + 2 * dp
        val outer = size / 2 - 10 * dp
        canvas.drawCircle(cx, cy, outer, levelEdge)
        // sin of LEVEL_MAX_DEG at the edge
        val scale = outer / LEVEL_EDGE
        val (tx, ty) = screenVector(m, r[H.CALIB_BALL_TARGET_X], r[H.CALIB_BALL_TARGET_Y], scale)
        val (bx, by) = screenVector(m, r[H.CALIB_BALL_X], r[H.CALIB_BALL_Y], scale)
        val tilted = status.fits(CalibFit.TILT)
        // never smaller than the ball, or a flat pose's ring hides under it
        val ringR = max((r[H.CALIB_BALL_RING].takeUnless { it.isNaN() } ?: 0.1f) * scale, BALL_RADIUS * dp + 4 * dp)
        ring.color = if (tilted) green else Color.WHITE
        ring.pathEffect = if (tilted) null else dashedFine
        canvas.drawCircle(cx + tx, cy + ty, ringR, ring)
        val bLen = hypot(bx, by)
        val clamp = if (bLen > outer) outer / bLen else 1f
        ball.color = if (tilted) green else ballColor
        canvas.drawCircle(cx + bx * clamp, cy + by * clamp, BALL_RADIUS * dp, ball)
        canvas.drawText(tiltLabel, cx, top + size + 12 * dp, label)
    }

    /** A frame-axes vector ([x], [y]) on screen, [scale] long per unit. */
    private fun screenVector(m: Matrix, x: Float, y: Float, scale: Float): Pair<Float, Float> {
        if (x.isNaN() || y.isNaN()) return 0f to 0f
        vec[0] = x; vec[1] = y
        m.mapVectors(vec, 0, vec, 0, 1)
        val n = hypot(vec[0], vec[1])
        val len = hypot(x, y)
        return if (n < 1e-6f) 0f to 0f else vec[0] / n * len * scale to vec[1] / n * len * scale
    }

    private fun drawFlash(canvas: Canvas, sinceMs: Long) {
        val a = (110 * (1f - sinceMs.toFloat() / FLASH_MS)).toInt().coerceIn(0, 110)
        flash.color = Color.argb(a, 255, 255, 255)
        canvas.drawRect(0f, 0f, canvas.width.toFloat(), canvas.height.toFloat(), flash)
    }

    private fun drawCheck(canvas: Canvas, cx: Float, cy: Float, radius: Float) {
        val s = min(radius * 0.5f, 48 * dp)
        path.reset()
        path.moveTo(cx - s, cy)
        path.lineTo(cx - s * 0.3f, cy + s * 0.7f)
        path.lineTo(cx + s, cy - s * 0.6f)
        check.color = green
        canvas.drawPath(path, check)
    }

    companion object {
        /** The level's edge, as the sine of the tilt there (≈ 40°). */
        const val LEVEL_EDGE = 0.64f
        /** The tilt ball's radius (dp). */
        const val BALL_RADIUS = 7f
        const val FLASH_MS = 180L
        const val CHECK_MS = 700L
    }
}
