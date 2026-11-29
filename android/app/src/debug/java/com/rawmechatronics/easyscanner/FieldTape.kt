package com.rawmechatronics.easyscanner

import android.os.Build
import android.os.Handler
import android.os.Looper
import android.util.Log
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.PopupMenu
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import androidx.preference.PreferenceManager
import org.json.JSONObject
import java.io.File
import java.util.concurrent.Executors

/**
 * The field tape's side in the app (docs/field-tape.md): starts and finishes
 * the core's recorder with the scanner screen, tells it what the app shows
 * and does, and adds the *Mark problem* button over the picture. Finished
 * tapes go to Downloads by themselves (see [lifecycle]); a long press on the
 * button closes the running one and saves it too.
 *
 * Everything here runs on the main thread; the core is reached through
 * [FrameProcessor.withCore].
 */
internal class FieldTape {
    private val main = Handler(Looper.getMainLooper())
    private val exports = Executors.newSingleThreadExecutor()
    private var activity: AppCompatActivity? = null
    private var processor: FrameProcessor? = null
    private var topActions: ViewGroup? = null
    private var button: View? = null
    /** The running tape's directory, as the core reported it. */
    private var running: File? = null
    /** A start the core has not answered yet. */
    private var starting = false
    private var lastStep: String? = null
    private var lastPanel: String? = null
    private var lastNotice: Notice? = null

    fun attach(activity: AppCompatActivity, processor: FrameProcessor, topActions: ViewGroup) {
        this.activity = activity
        this.processor = processor
        this.topActions = topActions
        if (enabled(activity)) start()
    }

    fun detach() {
        finish("the scanner screen closed")
        removeButton()
        activity = null
        processor = null
        topActions = null
    }

    /**
     * The tape follows the screen: it is closed and saved to Downloads when
     * the app goes to the background (the process may not come back), and a
     * new one starts on return. Nothing waits for a save by hand.
     */
    fun lifecycle(state: String) {
        note(JSONObject().put("type", "lifecycle").put("state", state))
        val act = activity ?: return
        when {
            state == "pause" -> finish("the app went to the background") { exportFinished() }
            // the switch may have changed in the settings meanwhile
            state == "resume" && enabled(act) && running == null && !starting -> start()
        }
    }

    fun step(name: String) {
        if (name == lastStep) return
        lastStep = name
        note(JSONObject().put("type", "step").put("step", name))
    }

    fun panel(content: PanelContent, notice: Notice?) {
        if (running == null) return
        val key = listOf(content.title, content.instruction, content.status, content.primary?.label).joinToString("\u0000")
        if (key != lastPanel) {
            lastPanel = key
            note(
                JSONObject().put("type", "panel")
                    .put("title", content.title ?: "")
                    .put("text", content.instruction)
                    .putOpt("status", content.status)
                    .putOpt("progress", content.progress?.label)
                    .putOpt("primary", content.primary?.label),
            )
        }
        if (notice != lastNotice) {
            lastNotice = notice
            if (notice != null) {
                note(JSONObject().put("type", "notice").put("level", notice.level.name.lowercase()).put("text", notice.text))
            }
        }
    }

    fun tap(label: String) = note(JSONObject().put("type", "tap").put("label", label))

    private fun start() {
        val act = activity ?: return
        val proc = processor ?: return
        starting = true
        val root = tapesRoot(act)
        val args = JSONObject().put("app", appInfo(act)).toString()
        proc.withCore { handle ->
            TapeExport.prune(root, null)
            val dir = runCatching { TapeNative.nativeStart(handle, root.path, args) }
            main.post {
                starting = false
                dir.onSuccess {
                    running = File(it)
                    lastStep = null
                    lastPanel = null
                    lastNotice = null
                    addButton()
                    // tapes a killed process left were closed by the start: save them now
                    exportFinished()
                }.onFailure { toast("Field tape not started: ${it.message}") }
            }
        }
    }

    private fun finish(reason: String, then: (File?) -> Unit = {}) {
        val proc = processor
        if (running == null || proc == null) {
            then(null)
            return
        }
        running = null
        removeButton()
        proc.withCore { handle ->
            val dir = runCatching { TapeNative.nativeFinish(handle, reason) }.getOrNull()?.takeIf { it.isNotEmpty() }
            main.post { then(dir?.let(::File)) }
        }
    }

    private fun note(json: JSONObject) {
        if (running == null) return
        val text = json.toString()
        processor?.withCore { handle -> runCatching { TapeNative.nativeNote(handle, text) } }
    }

    private fun mark() {
        val proc = processor ?: return
        proc.withCore { handle ->
            val msg = runCatching { TapeNative.nativeMark(handle, "", false) }.getOrElse { it.message ?: "mark failed" }
            main.post { toast(msg) }
        }
    }

    /**
     * Save every finished tape to Downloads (each is deleted here once its
     * zip is written), off the main thread; one that fails stays for the
     * next try. [done] gets the zips' paths and the number tried.
     */
    private fun exportFinished(done: (saved: List<String>, tried: Int) -> Unit = { _, _ -> }) {
        val act = activity ?: return
        val ctx = act.applicationContext
        // listed now, while no new tape can have started; saved one after the
        // other, so a tape an earlier save already took (and deleted) is passed over
        val tapes = TapeExport.finished(tapesRoot(act), running)
        exports.execute {
            val saved = tapes.filter { it.exists() }.mapNotNull { tape ->
                runCatching { TapeExport.save(ctx, tape) }.onFailure { Log.w(TAG, "tape ${tape.name} not saved", it) }.getOrNull()
            }
            main.post { done(saved, tapes.size) }
        }
    }

    /** Finish the running tape, start a new one, and save every finished tape to Downloads. */
    private fun saveTapes() {
        finish("saved to Downloads") {
            exportFinished { saved, tried ->
                toast(if (tried == 0) "No finished tape to save" else "${saved.size} of $tried tapes saved to Download/${TapeExport.DOWNLOADS_DIR}")
            }
            start()
        }
    }

    private fun addButton() {
        val row = topActions ?: return
        if (button != null) return
        val b = LayoutInflater.from(row.context).inflate(R.layout.dev_mark_button, row, false)
        b.setOnClickListener { mark() }
        b.setOnLongClickListener { v ->
            PopupMenu(v.context, v).apply {
                menu.add(0, 1, 0, "Save tapes to Downloads")
                setOnMenuItemClickListener { saveTapes(); true }
            }.show()
            true
        }
        row.addView(b, 0)
        button = b
    }

    private fun removeButton() {
        button?.let { topActions?.removeView(it) }
        button = null
    }

    private fun toast(msg: String) {
        activity?.let { Toast.makeText(it, msg, Toast.LENGTH_SHORT).show() }
    }

    private companion object {
        const val TAG = "EasyScanner"
        /**
         * On unless turned off. A new key: the settings screen stored the
         * old one's former default (off) on every phone that opened it.
         */
        const val PREF = "field_tape_recording"

        fun enabled(act: AppCompatActivity) =
            PreferenceManager.getDefaultSharedPreferences(act).getBoolean(PREF, act.resources.getBoolean(R.bool.field_tape_default))

        fun tapesRoot(act: AppCompatActivity) = File(act.filesDir, "tapes")

        fun appInfo(act: AppCompatActivity): JSONObject {
            val version = runCatching { act.packageManager.getPackageInfo(act.packageName, 0).versionName }.getOrNull()
            return JSONObject()
                .put("app", "EasyScanner ${version ?: "?"} (debug)")
                .put("phone", "${Build.MANUFACTURER} ${Build.MODEL}")
                .put("android", Build.VERSION.SDK_INT)
        }
    }
}
