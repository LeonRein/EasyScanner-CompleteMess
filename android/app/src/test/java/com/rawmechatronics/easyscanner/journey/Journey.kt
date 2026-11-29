package com.rawmechatronics.easyscanner.journey

import android.Manifest
import android.app.Dialog
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Matrix
import android.graphics.Rect
import android.hardware.Sensor
import android.hardware.SensorManager
import android.os.Looper
import android.view.View
import android.widget.ImageView
import android.widget.TextView
import androidx.appcompat.app.AlertDialog
import androidx.preference.PreferenceManager
import com.google.android.material.button.MaterialButton
import com.google.android.material.progressindicator.LinearProgressIndicator
import com.rawmechatronics.easyscanner.AppSettings
import com.rawmechatronics.easyscanner.CameraInfo
import com.rawmechatronics.easyscanner.FrameResult
import com.rawmechatronics.easyscanner.FrameResult.Layer
import com.rawmechatronics.easyscanner.MainActivity
import com.rawmechatronics.easyscanner.R
import org.json.JSONArray
import org.json.JSONObject
import org.robolectric.Robolectric
import org.robolectric.Shadows.shadowOf
import org.robolectric.shadows.SensorEventBuilder
import org.robolectric.shadows.ShadowDialog
import org.robolectric.shadows.ShadowSensor
import java.io.File
import java.time.Duration
import kotlin.math.roundToInt

/**
 * One user journey through the guided flow: the real scanner screen
 * ([MainActivity]) with the real core, a simulated phone in a simulated
 * person's hand ([SimCamera]), and a person who reads the screen and taps
 * its buttons as Leon would. Records what the screen showed (a picture
 * every [SHOT_EVERY_S], every moment its text changed, and every finding)
 * and what a user would notice ([Watcher]) under `build/journey/<name>/`.
 */
internal class Journey(private val app: JourneyApp, private val scenario: SimCamera.Scenario, private val limitS: Double) {

    private val out = File("build/journey/${scenario.name}").apply {
        deleteRecursively()
        mkdirs()
    }
    private val frames = File(out, "frames").apply { mkdirs() }
    private val moments = File(out, "moments").apply { mkdirs() }
    private val timeline = File(out, "timeline.jsonl").bufferedWriter()
    private val watcher = Watcher()
    private val taps = mutableListOf<Pair<Double, String>>()
    /** Board corners found in each frame of the calibration, for comparing with real sessions. */
    private val corners = mutableListOf<Int>()
    private val sensors = app.getSystemService(SensorManager::class.java)
    private lateinit var gyroSensor: Sensor

    /** What the journey came to. */
    data class Outcome(val reachedTitle: String, val seconds: Double, val findings: List<Finding>, val dir: File)

    fun run(): Outcome {
        prepare()
        val controller = Robolectric.buildActivity(MainActivity::class.java).setup()
        val activity = controller.get()
        val camera = checkNotNull(app.camera) { "the screen did not open the camera" }
        val root = activity.window.decorView
        val preview = ImageView(activity).apply { scaleType = ImageView.ScaleType.FIT_CENTER }
        val previewFrame = root.findViewById<android.view.ViewGroup>(R.id.previewFrame)
        // above the (empty) TextureView, below the overlay: where Camera2 draws the preview
        previewFrame.addView(preview, 1)

        val user = User(activity)
        val rules = ScreenRules(activity)
        val tape = if (scenario.fieldTape) FieldTapeCheck(activity, watcher) else null
        var calibrateFrom: Double? = null
        val calibrateTitle = activity.getString(R.string.title_calibrate)
        val laserTitle = activity.getString(R.string.title_laser)
        val dt = 1.0 / FPS
        var t = 0.0
        var frame = 0L
        var lastShot = -SHOT_EVERY_S
        var lastText = ""
        var lastGyroT = 0.0
        val main = shadowOf(Looper.getMainLooper())
        var reached = ""
        while (t < limitS) {
            val shot = camera.shoot(t, frame, dt) { now -> feedGyro(camera, lastGyroT, now).also { lastGyroT = now } }
            main.idleFor(Duration.ofNanos((dt * 1e9).toLong()))
            shot?.let { preview.setImageBitmap(upright(it.picture)) }
            val screen = read(activity, t)
            val r = shot?.result
            val found = watcher.see(screen, r, shot?.outline ?: FloatArray(0)).toMutableList()
            if (r != null && screen.stepTitle == calibrateTitle) found += checkCalibrateStep(screen, r)
            if (screen.stepTitle == calibrateTitle) {
                r?.let { corners += it[FrameResult.H.N_CORNERS].toInt() }
                val from = calibrateFrom ?: t.also { calibrateFrom = it }
                tape?.calibrating(t, from + TAPE_MARK_AFTER_S)?.let(found::add)
            }
            tape?.answer(t)?.let(found::add)
            for ((kind, text) in rules.broken(screen)) watcher.report(t, kind, true, text)?.let(found::add)
            log(screen, r, shot)

            val text = "${screen.stepTitle}|${screen.instruction}|${screen.status}|${screen.progressLabel}|${screen.notice}|${screen.primary}|${screen.dialog}"
            if (text != lastText) found += checkControls(root, t)
            if (text != lastText || found.isNotEmpty() || t - lastShot >= SHOT_EVERY_S) {
                val name = "%06.2f".format(t)
                val picture = capture(root)
                save(picture, File(frames, "$name.jpg"), 0.5f, jpeg = true)
                if (text != lastText || found.isNotEmpty()) {
                    save(picture, File(moments, "$name.png"), 1f, jpeg = false)
                    found.forEach { it.shot = "moments/$name.png" }
                }
                lastShot = t
                lastText = text
            }
            user.act(screen)?.let { taps += t to it }
            reached = screen.stepTitle
            if (screen.stepTitle == laserTitle) {
                // the calibration is done: the journey this harness follows ends at the laser for now
                save(capture(root), File(moments, "end.png"), 1f, jpeg = false)
                tape?.save(t)?.let { it.shot = "moments/end.png" }
                break
            }
            // stuck for good: the person gives up half a minute after the watcher noticed;
            // a calibration that ended unsaved ends the journey a moment later
            if (watcher.findings.any { it.kind == "stuck" && t - it.t > GIVE_UP_S }) break
            if (watcher.findings.any { it.kind == "calibration-failed" && t - it.t > READ_S }) break
            t += dt
            frame++
        }
        timeline.close()
        controller.pause().stop().destroy()
        val outcome = Outcome(reached, t, watcher.findings.toList(), out)
        writeReport(outcome, tape)
        return outcome
    }

    /** Leon's setup: the A2 print, the camera allowed, a gyroscope in the phone. */
    private fun prepare() {
        app.scenario = scenario
        val a2 = AppSettings.BOARD_PRESETS.first { it.paper == "A2" }.board
        AppSettings.saveBoard(app, a2)
        shadowOf(app).grantPermissions(Manifest.permission.CAMERA)
        PreferenceManager.getDefaultSharedPreferences(app).edit().putBoolean(FIELD_TAPE_PREF, scenario.fieldTape).commit()
        gyroSensor = ShadowSensor.newInstance(Sensor.TYPE_GYROSCOPE)
        shadowOf(sensors).addSensor(gyroSensor)
    }

    /** The gyro's samples from [from] to [to] (s), at 200 Hz, in the device's axes. */
    private fun feedGyro(camera: SimCamera, from: Double, to: Double) {
        val m = CameraInfo.backCameraFromDevice(SimCamera.SENSOR_ORIENTATION)
        var ts = (from * GYRO_HZ).toLong() + 1
        while (ts / GYRO_HZ <= to) {
            val tt = ts / GYRO_HZ
            val w = camera.turnRate(tt)
            // rows of m are the camera's axes in device coordinates: device = mᵀ·camera
            val dev = FloatArray(3) { j -> (0 until 3).sumOf { i -> m[i][j] * w[i] }.toFloat() }
            val event = SensorEventBuilder.newBuilder()
                .setSensor(gyroSensor)
                .setTimestamp((tt * 1e9).toLong())
                .setValues(dev)
                .build()
            shadowOf(sensors).sendSensorEventToListeners(event)
            ts++
        }
    }

    /** Components that must not run while the camera is calibrated (docs/workflow.md, step x component matrix). */
    private fun checkCalibrateStep(s: Screen, r: FrameResult): List<Finding> {
        var laser = false
        r.forEachLayer { kind, _, count, _ ->
            if (count > 0 && kind in LASER_LAYERS) laser = true
        }
        if (r[FrameResult.H.LASER_POINTS] > 0f) laser = true
        // what the core itself says ran this frame (h::RAN)
        val ran = r[FrameResult.H.RAN].toInt()
        val wrong = NOT_WHILE_CALIBRATING.filter { (bit, _) -> ran and (1 shl bit) != 0 }.map { it.second }
        return listOfNotNull(
            if (laser) watcher.report(s.t, "laser-while-calibrating", true, "The laser detector ran (and drew) during the camera calibration") else null,
            if (wrong.isNotEmpty()) watcher.report(s.t, "ran-while-calibrating", true, "Ran during the camera calibration: ${wrong.joinToString()}") else null,
        )
    }

    /**
     * Controls that cover each other: two visible clickable controls (not
     * the picture or a panel a tap goes through to), neither inside the
     * other, whose bounds overlap. A button crowding another one is tapped
     * by mistake.
     */
    private fun checkControls(root: View, t: Double): List<Finding> {
        val controls = mutableListOf<Pair<View, Rect>>()
        val largest = root.width * root.height * MAX_CONTROL_SHARE
        fun walk(v: View) {
            if (!v.isShown) return
            if (v.isClickable && v.width > 0 && v.height > 0 && v.width * v.height < largest) {
                val at = IntArray(2).also(v::getLocationInWindow)
                controls += v to Rect(at[0], at[1], at[0] + v.width, at[1] + v.height)
            }
            if (v is android.view.ViewGroup) for (i in 0 until v.childCount) walk(v.getChildAt(i))
        }
        walk(root)
        fun contains(outer: View, inner: View): Boolean {
            var p = inner.parent
            while (p is View) {
                if (p === outer) return true
                p = p.parent
            }
            return false
        }
        val out = mutableListOf<Finding>()
        for (i in controls.indices) for (j in i + 1 until controls.size) {
            val (a, ra) = controls[i]
            val (b, rb) = controls[j]
            if (contains(a, b) || contains(b, a) || !Rect.intersects(ra, rb)) continue
            watcher.report(t, "controls-overlap", true, "Controls overlap: ${describe(a)} and ${describe(b)}")?.let(out::add)
        }
        return out
    }

    private fun describe(v: View): String {
        val name = runCatching { v.resources.getResourceEntryName(v.id) }.getOrNull()
        val text = (v as? TextView)?.text?.takeIf { it.isNotBlank() } ?: v.contentDescription
        return listOfNotNull(name, text?.let { "\"$it\"" }).joinToString(" ").ifEmpty { v.javaClass.simpleName }
    }

    /** The screen as the person reads it. */
    private fun read(a: MainActivity, t: Double): Screen {
        fun text(id: Int) = a.findViewById<TextView>(id)?.takeIf { it.isShown }?.text?.toString().orEmpty()
        fun button(id: Int) = a.findViewById<MaterialButton>(id)?.takeIf { it.isShown }
        val progress = a.findViewById<LinearProgressIndicator>(R.id.progress)?.takeIf { it.isShown && !it.isIndeterminate }
        val primary = button(R.id.primaryAction)
        return Screen(
            t = t,
            stepTitle = text(R.id.stepTitle),
            stepLabel = text(R.id.stepLabel),
            instruction = text(R.id.instruction),
            status = text(R.id.status),
            progressLabel = text(R.id.progressLabel),
            progress = progress?.let { (1000L * it.progress / it.max.coerceAtLeast(1)).toInt() },
            notice = text(R.id.noticeText).ifEmpty { null },
            primary = primary?.text?.toString(),
            primaryEnabled = primary?.isEnabled == true,
            secondary = button(R.id.secondaryAction)?.text?.toString(),
            boardStatus = text(R.id.boardStatus),
            coach = text(R.id.coach).ifEmpty { null },
            dialog = openDialog()?.let { dialogText(it) },
        )
    }

    private fun openDialog(): Dialog? = ShadowDialog.getLatestDialog()?.takeIf { it.isShowing }

    private fun dialogText(d: Dialog): String {
        val texts = mutableListOf<String>()
        fun walk(v: View) {
            if (v is TextView && v.isShown && v.text.isNotBlank()) texts += v.text.toString()
            if (v is android.view.ViewGroup) for (i in 0 until v.childCount) walk(v.getChildAt(i))
        }
        d.window?.decorView?.let(::walk)
        return texts.joinToString(" | ")
    }

    /** The person: reads the screen, and taps what moves the flow on once they have read it. */
    private inner class User(private val a: MainActivity) {
        private val willTap = setOf(
            R.string.act_board_ok, R.string.act_focus_lock, R.string.act_focus_keep, R.string.act_next,
            R.string.act_start, R.string.act_resume,
        ).map { a.getString(it) }.toSet()
        private var seen: String? = null
        private var seenSince = 0.0

        /** Act on [s]; returns what was tapped. */
        fun act(s: Screen): String? {
            val offer = s.dialog ?: s.primary?.takeIf { s.primaryEnabled && it in willTap }
            if (offer != seen) {
                seen = offer
                seenSince = s.t
                return null
            }
            if (offer == null || s.t - seenSince < READ_S) return null
            seen = null
            openDialog()?.let { d ->
                // a question: the person takes the offered way on
                (d as? AlertDialog)?.getButton(AlertDialog.BUTTON_POSITIVE)?.performClick()
                return "dialog: $offer"
            }
            a.findViewById<MaterialButton>(R.id.primaryAction).performClick()
            return offer
        }
    }

    private fun log(s: Screen, r: FrameResult?, shot: SimCamera.Shot?) {
        val j = JSONObject()
            .put("t", s.t)
            .put("step", s.stepTitle)
            .put("instruction", s.instruction)
            .put("status", s.status)
            .put("progress", s.progressLabel)
            .put("notice", s.notice ?: JSONObject.NULL)
            .put("primary", s.primary ?: JSONObject.NULL)
            .put("board", s.boardStatus)
        shot?.where?.let { w -> j.put("phone", JSONArray(w.map { it.toDouble() }.map { if (it.isFinite()) it else 0.0 })) }
        r?.let {
            val h = JSONObject()
            for ((name, slot) in HEADER) {
                val v = it[slot].toDouble()
                if (v.isFinite()) h.put(name, v)
            }
            j.put("core", h)
        }
        timeline.write(j.toString())
        timeline.newLine()
    }

    private fun writeReport(o: Outcome, tape: FieldTapeCheck?) {
        val md = buildString {
            appendLine("# User journey: ${scenario.name}")
            appendLine()
            appendLine("Scenario: $scenario")
            appendLine()
            appendLine("Reached step **${o.reachedTitle}** after ${"%.1f".format(o.seconds)} s.")
            appendLine()
            appendLine("## Findings (${o.findings.size}, blocking: ${o.findings.count { it.blocking }})")
            appendLine()
            for (f in o.findings) appendLine("- ${"%.1f".format(f.t)} s ${if (f.blocking) "**BLOCKING** " else ""}[${f.kind}] ${f.text}${f.shot?.let { " ($it)" } ?: ""}")
            appendLine()
            corners.takeIf { it.isNotEmpty() }?.sorted()?.let { c ->
                fun q(f: Double) = c[((c.size - 1) * f).toInt()]
                appendLine("Board corners found per frame in the calibration: median ${q(0.5)}, 10% ${q(0.1)}, 90% ${q(0.9)} (Leon's session of 2026-11-29: 8, 5, 11).")
                appendLine()
            }
            appendLine("## Taps")
            appendLine()
            for ((t, what) in taps) appendLine("- ${"%.1f".format(t)} s: $what")
            if (tape != null) {
                appendLine()
                appendLine("## Field tape")
                appendLine()
                appendLine("- Mark problem: ${tape.markAnswer ?: "(not tapped)"}")
                appendLine("- Save tapes: ${tape.saveAnswer ?: "(not saved)"}")
            }
        }
        File(out, "report.md").writeText(md)
        val json = JSONArray(o.findings.map { f ->
            JSONObject().put("t", f.t).put("kind", f.kind).put("blocking", f.blocking).put("text", f.text).put("shot", f.shot ?: JSONObject.NULL)
        })
        File(out, "findings.json").writeText(json.toString(2))
    }

    /** The whole window, as the person sees it, including an open dialog. */
    private fun capture(root: View): Bitmap {
        val bitmap = Bitmap.createBitmap(root.width, root.height, Bitmap.Config.ARGB_8888)
        val canvas = Canvas(bitmap)
        root.draw(canvas)
        openDialog()?.window?.decorView?.let { d ->
            canvas.drawColor(0x66000000)
            canvas.save()
            canvas.translate((root.width - d.width) / 2f, (root.height - d.height) / 2f)
            d.draw(canvas)
            canvas.restore()
        }
        return bitmap
    }

    /** The frame turned upright as the preview shows it (sensor at 90°). */
    private fun upright(raw: Bitmap): Bitmap =
        Bitmap.createBitmap(raw, 0, 0, raw.width, raw.height, Matrix().apply { postRotate(SimCamera.SENSOR_ORIENTATION.toFloat()) }, true)

    private fun save(b: Bitmap, f: File, scale: Float, jpeg: Boolean) {
        val pic = if (scale == 1f) b else Bitmap.createScaledBitmap(b, (b.width * scale).roundToInt(), (b.height * scale).roundToInt(), true)
        f.outputStream().use { pic.compress(if (jpeg) Bitmap.CompressFormat.JPEG else Bitmap.CompressFormat.PNG, 85, it) }
    }

    companion object {
        /** Analysis frames per second of the simulated camera. */
        const val FPS = 15.0
        const val GYRO_HZ = 200.0
        /** A picture of the screen at least this often (s), for the video. */
        const val SHOT_EVERY_S = 0.2
        /** The person reads an offered button this long before tapping it (s). */
        const val READ_S = 1.5
        /** The person gives up this long after the flow got stuck (s). */
        const val GIVE_UP_S = 30.0
        /** The tester marks a problem this long into the calibration (s). */
        const val TAPE_MARK_AFTER_S = 10.0
        /** A clickable view larger than this share of the screen is a surface, not a control. */
        const val MAX_CONTROL_SHARE = 0.25
        /** The debug build's field tape switch (FieldTape). */
        const val FIELD_TAPE_PREF = "field_tape"
        private val LASER_LAYERS = setOf(Layer.LASER_RAW, Layer.LASER_IN, Layer.LASER_OUT, Layer.LASER_FIT)
        /**
         * Rows of the step x component matrix that never run in the
         * Calibrate step, by their bit in h::RAN (the order of `Row` in
         * core/android/src/workflow.rs).
         */
        private val NOT_WHILE_CALIBRATING = listOf(
            8 to "laser detector", 9 to "laser classification", 10 to "laser plane collector",
            11 to "laser plane check", 12 to "point cloud", 13 to "photo session",
            21 to "laser overlay", 22 to "cloud overlay",
        )
        private val HEADER = listOf(
            "detected" to FrameResult.H.DETECTED, "corners" to FrameResult.H.N_CORNERS, "k_ok" to FrameResult.H.K_OK,
            "calib_state" to FrameResult.H.CALIB_STATE, "calib_count" to FrameResult.H.CALIB_COUNT,
            "calib_target" to FrameResult.H.CALIB_TARGET_INDEX, "calib_phase" to FrameResult.H.CALIB_PHASE,
            "surface_views" to FrameResult.H.SURFACE_VIEWS, "surface_state" to FrameResult.H.SURFACE_STATE,
            "laser_points" to FrameResult.H.LASER_POINTS, "cam_z" to FrameResult.H.CAM_Z,
            "step" to FrameResult.H.STEP, "ran" to FrameResult.H.RAN,
        )
    }
}
