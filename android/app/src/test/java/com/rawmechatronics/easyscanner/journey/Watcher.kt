package com.rawmechatronics.easyscanner.journey

import com.rawmechatronics.easyscanner.FrameResult
import com.rawmechatronics.easyscanner.FrameResult.Layer
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min

/** What the screen showed at one moment, as the person reads it. */
data class Screen(
    val t: Double,
    val stepTitle: String,
    val stepLabel: String,
    val instruction: String,
    val status: String,
    val progressLabel: String,
    /** The panel's progress bar (0..1000), null when hidden or indeterminate. */
    val progress: Int?,
    val notice: String?,
    val primary: String?,
    val primaryEnabled: Boolean,
    val secondary: String?,
    val boardStatus: String,
    val coach: String?,
    val dialog: String?,
)

/** Something a user would notice, at [t] s, shown in [shot]. */
data class Finding(val t: Double, val kind: String, val blocking: Boolean, val text: String, var shot: String? = null)

/**
 * Watches the journey frame by frame for what would annoy a user: counters
 * that run backwards, flickering or churning text, overlay lines away from
 * the board, a step that gets nowhere, components running in the wrong
 * step. Each kind is reported again only after [REPEAT_S].
 */
class Watcher {
    val findings = mutableListOf<Finding>()
    private val lastReported = mutableMapOf<String, Double>()

    private var last: Screen? = null
    private var lastCount: Pair<Int, Int>? = null
    private var lastProgress: Int? = null
    /** The step's first total: what the person was told it takes. */
    private var planned: Int? = null
    private var openEndedReported = false
    private var noticeSince: Pair<String, Double>? = null
    /** The notice that went away last, and when: the same one back at once is a blink. */
    private var noticeGone: Pair<String, Double>? = null
    private val instructionChanges = ArrayDeque<Double>()
    /** The last few instructions with when they appeared, to find A → B → A. */
    private val recentInstructions = ArrayDeque<Pair<String, Double>>()
    private var progressAt = 0.0
    private var progressKey = ""
    private var stuckReported = false

    /** Report a finding unless the same kind was reported less than [REPEAT_S] ago. Returns whether it was new. */
    fun report(t: Double, kind: String, blocking: Boolean, text: String): Finding? {
        val prev = lastReported[kind]
        if (prev != null && t - prev < REPEAT_S) return null
        lastReported[kind] = t
        return Finding(t, kind, blocking, text).also { findings += it }
    }

    /** One moment of the screen, with the frame result behind it and the board's true outline (frame px). */
    fun see(s: Screen, r: FrameResult?, outline: FloatArray): List<Finding> {
        val out = mutableListOf<Finding>()
        val prev = last
        val sameStep = prev != null && prev.stepTitle == s.stepTitle

        // a counter of done things that runs backwards within one step
        val count = COUNT.find(s.progressLabel)?.let { it.groupValues[1].toInt() to it.groupValues[2].toInt() }
        val pc = lastCount
        if (sameStep && count != null && pc != null && count.first < pc.first) {
            report(s.t, "counter-backwards", true, "Progress went back from \"${pc.first} of ${pc.second}\" to \"${s.progressLabel}\" in step ${s.stepTitle}")?.let(out::add)
        }
        val lp = lastProgress
        if (sameStep && s.progress != null && lp != null && s.progress < lp - 50 && count == null) {
            report(s.t, "progress-backwards", true, "The progress bar fell from ${lp / 10}% to ${s.progress / 10}% in step ${s.stepTitle} (\"${s.progressLabel}\")")?.let(out::add)
        }
        // a plan that runs out: a count past its total, a total that grows once
        // reached, or one that keeps growing without end
        if (count != null) {
            val plan = planned.takeIf { sameStep } ?: count.second
            planned = plan
            if (count.first > count.second) {
                report(s.t, "counter-overrun", true, "\"${s.progressLabel}\": the count is past its total in step ${s.stepTitle}")?.let(out::add)
            }
            if (pc != null && sameStep && count.second > pc.second) {
                report(s.t, "total-grew", true, "The total grew from \"${pc.first} of ${pc.second}\" to \"${s.progressLabel}\": the person cannot tell when the step ends")?.let(out::add)
            }
            if (count.second > plan * OPEN_ENDED && !openEndedReported) {
                openEndedReported = true
                report(s.t, "open-ended", true, "\"${s.progressLabel}\" in step ${s.stepTitle}, planned as $plan: the step does not end")?.let(out::add)
            }
        } else if (!sameStep) {
            planned = null
        }
        lastCount = count ?: lastCount.takeIf { sameStep }
        lastProgress = s.progress ?: lastProgress.takeIf { sameStep }

        // a notice that is gone again before it can be read
        val ns = noticeSince
        if (s.notice != ns?.first) {
            if (ns != null && s.t - ns.second < MIN_READ_S) {
                report(s.t, "notice-flicker", false, "Notice \"${ns.first}\" was shown for only ${fmt(s.t - ns.second)} s")?.let(out::add)
            }
            val gone = noticeGone
            if (s.notice != null && gone != null && gone.first == s.notice && s.t - gone.second < MIN_READ_S) {
                report(s.t, "notice-blink", false, "Notice \"${s.notice}\" went away and came back after ${fmt(s.t - gone.second)} s")?.let(out::add)
            }
            if (ns != null) noticeGone = ns.first to s.t
            noticeSince = s.notice?.let { it to s.t }
        }

        // the instruction changing too often, or flipping back and forth
        if (prev != null && s.instruction != prev.instruction) {
            instructionChanges.addLast(s.t)
            while (instructionChanges.first() < s.t - CHURN_WINDOW_S) instructionChanges.removeFirst()
            if (instructionChanges.size > MAX_CHANGES) {
                report(s.t, "instruction-churn", false, "The instruction changed ${instructionChanges.size} times in ${CHURN_WINDOW_S.toInt()} s; now \"${s.instruction}\"")?.let(out::add)
            }
            val back = recentInstructions.lastOrNull { it.first == s.instruction }
            if (back != null && s.t - back.second < FLIP_S && recentInstructions.last().first != s.instruction) {
                report(s.t, "instruction-flip", false, "The instruction went to \"${prev.instruction}\" and back to \"${s.instruction}\" within ${fmt(s.t - back.second)} s")?.let(out::add)
            }
            recentInstructions.addLast(s.instruction to s.t)
            while (recentInstructions.size > 4) recentInstructions.removeFirst()
        }

        // a step that gets nowhere: same step, same progress, same instruction for long
        val key = "${s.stepTitle}|${s.progressLabel}|${s.status}"
        if (key != progressKey) {
            progressKey = key
            progressAt = s.t
            stuckReported = false
        } else if (s.t - progressAt > STUCK_S && !stuckReported) {
            stuckReported = true
            report(s.t, "stuck", true, "Nothing moved on for ${(s.t - progressAt).toInt()} s in step ${s.stepTitle}: \"${s.instruction}\" / \"${s.progressLabel}\" / \"${s.status}\"")?.let(out::add)
        }

        if (r != null) {
            out += checkOverlay(s, r, outline)
            checkPatch(s, r)?.let(out::add)
        }
        last = s
        return out
    }

    /** The board's overlay (corners, grid, outline, axes) must lie on the board. */
    private fun checkOverlay(s: Screen, r: FrameResult, outline: FloatArray): List<Finding> {
        val poly = outline.toList().chunked(2).filter { (x, y) -> x.isFinite() && y.isFinite() }
        if (poly.size < 8) return emptyList()
        val (w, h) = r[FrameResult.H.FRAME_W] to r[FrameResult.H.FRAME_H]
        var worst = 0.0
        var longest = 0.0
        // only what the person can see: the overlay's points (and lines, sampled) inside the frame
        fun look(x: Float, y: Float) {
            if (x in 0f..w && y in 0f..h) worst = max(worst, outside(poly, x, y))
        }
        r.forEachLayer { kind, stride, count, offset ->
            if (kind !in BOARD_LAYERS) return@forEachLayer
            for (i in 0 until count) {
                val base = offset + i * stride
                if (stride == 4) {
                    val (ax, ay, bx, by) = List(4) { r.data[base + it] }
                    for (k in 0..LINE_SAMPLES) {
                        val u = k.toFloat() / LINE_SAMPLES
                        look(ax + (bx - ax) * u, ay + (by - ay) * u)
                    }
                } else {
                    for (p in 0 until stride / 2) look(r.data[base + 2 * p], r.data[base + 2 * p + 1])
                }
                if (stride == 4) {
                    longest = max(longest, hypot((r.data[base + 2] - r.data[base]).toDouble(), (r.data[base + 3] - r.data[base + 1]).toDouble()))
                }
            }
        }
        val out = mutableListOf<Finding>()
        if (worst > OFF_BOARD_PX) {
            report(s.t, "overlay-off-board", true, "Board overlay drawn up to ${worst.toInt()} px (frame) off the real board in step ${s.stepTitle}")?.let(out::add)
        }
        val diagonal = hypot(r[FrameResult.H.FRAME_W].toDouble(), r[FrameResult.H.FRAME_H].toDouble())
        if (longest > 0.5 * diagonal) {
            report(s.t, "overlay-long-line", true, "A board overlay line ${longest.toInt()} px long crosses the picture in step ${s.stepTitle}")?.let(out::add)
        }
        return out
    }

    /**
     * The calibration's target patch, a small quadrilateral on the board,
     * however far off the picture it lies: drawn folded, broken or huge it
     * crosses the picture with lines.
     */
    private fun checkPatch(s: Screen, r: FrameResult): Finding? {
        val (w, h) = r[FrameResult.H.FRAME_W] to r[FrameResult.H.FRAME_H]
        var problem: String? = null
        r.forEachLayer { kind, stride, count, offset ->
            if (kind != Layer.CALIB_PATCH || stride != 2 || count == 0) return@forEachLayer
            val q = List(count) { i -> r.data[offset + 2 * i] to r.data[offset + 2 * i + 1] }
            if (q.any { (x, y) -> !x.isFinite() || !y.isFinite() }) {
                problem = "The target square has corners that cannot be drawn: lines across the picture"
                return@forEachLayer
            }
            val xs = q.map { it.first }
            val ys = q.map { it.second }
            // wholly off the picture, nothing of it is seen
            if (xs.max() < 0f || xs.min() > w || ys.max() < 0f || ys.min() > h) return@forEachLayer
            val longest = q.indices.maxOf { i ->
                val (ax, ay) = q[i]
                val (bx, by) = q[(i + 1) % q.size]
                hypot((bx - ax).toDouble(), (by - ay).toDouble())
            }
            when {
                !convex(q) -> problem = "The target square is drawn folded: its edges cross the picture"
                longest > PATCH_MAX * hypot(w.toDouble(), h.toDouble()) ->
                    problem = "The target square is drawn ${longest.toInt()} px across (frame ${w.toInt()}x${h.toInt()}): lines across the picture"
            }
        }
        return problem?.let { report(s.t, "patch-across", true, it) }
    }

    /** Whether the polygon's corners all turn the same way (a drawable, unfolded quadrilateral). */
    private fun convex(q: List<Pair<Float, Float>>): Boolean {
        if (q.size < 3) return false
        var sign = 0
        for (i in q.indices) {
            val (ax, ay) = q[i]
            val (bx, by) = q[(i + 1) % q.size]
            val (cx, cy) = q[(i + 2) % q.size]
            val z = (bx - ax) * (cy - by) - (by - ay) * (cx - bx)
            val sz = if (z > 0) 1 else if (z < 0) -1 else 0
            if (sz == 0) continue
            if (sign == 0) sign = sz else if (sz != sign) return false
        }
        return sign != 0
    }

    /** How far ([px]) the point is outside the polygon; 0 inside. */
    private fun outside(poly: List<List<Float>>, x: Float, y: Float): Double {
        if (!x.isFinite() || !y.isFinite()) return 0.0
        var inside = false
        var d = Double.MAX_VALUE
        for (i in poly.indices) {
            val (ax, ay) = poly[i]
            val (bx, by) = poly[(i + 1) % poly.size]
            if ((ay > y) != (by > y) && x < (bx - ax) * (y - ay) / (by - ay) + ax) inside = !inside
            d = min(d, segmentDistance(x, y, ax, ay, bx, by))
        }
        return if (inside) 0.0 else d
    }

    private fun segmentDistance(x: Float, y: Float, ax: Float, ay: Float, bx: Float, by: Float): Double {
        val (dx, dy) = (bx - ax).toDouble() to (by - ay).toDouble()
        val len2 = dx * dx + dy * dy
        val u = if (len2 == 0.0) 0.0 else (((x - ax) * dx + (y - ay) * dy) / len2).coerceIn(0.0, 1.0)
        return hypot(x - (ax + u * dx), y - (ay + u * dy))
    }

    private fun fmt(v: Double) = "%.1f".format(v)

    companion object {
        private val COUNT = Regex("""(\d+)\s*(?:of|/)\s*(\d+)""")
        private val BOARD_LAYERS = setOf(Layer.CORNERS, Layer.GRID, Layer.OUTLINE, Layer.AXIS_X, Layer.AXIS_Y)
        /** A notice shorter than this cannot be read. */
        const val MIN_READ_S = 1.0
        const val CHURN_WINDOW_S = 10.0
        const val MAX_CHANGES = 6
        const val FLIP_S = 1.5
        const val STUCK_S = 60.0
        /** Overlay further off the board than this (frame px) is in the wrong place. */
        const val OFF_BOARD_PX = 25.0
        /** Points checked along each overlay line. */
        const val LINE_SAMPLES = 16
        /** A target patch edge longer than this share of the frame diagonal reads as a line across. */
        const val PATCH_MAX = 0.6
        const val REPEAT_S = 5.0
        /** A total grown past this many times the planned one: the step has no end in sight. */
        const val OPEN_ENDED = 1.5
    }
}
