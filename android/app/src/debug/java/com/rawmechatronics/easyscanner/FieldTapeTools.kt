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
import androidx.preference.PreferenceFragmentCompat
import androidx.preference.PreferenceManager
import org.json.JSONObject
import java.io.File

/**
 * The field tape's side in the app (docs/field-tape.md): starts and finishes
 * the core's recorder with the scanner screen, tells it what the app shows
 * and does, and adds the *Mark problem* button over the picture. A long press
 * on the button saves the finished tapes to Downloads.
 *
 * Everything here runs on the main thread; the core is reached through
 * [FrameProcessor.withCore].
 */
internal class FieldTapeTools : DevTools {
    private val main = Handler(Looper.getMainLooper())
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

    override fun attach(activity: AppCompatActivity, processor: FrameProcessor, topActions: ViewGroup) {
        this.activity = activity
        this.processor = processor
        this.topActions = topActions
        if (enabled(activity)) start()
    }

    override fun detach() {
        finish("the scanner screen closed")
        removeButton()
        activity = null
        processor = null
        topActions = null
    }

    override fun lifecycle(state: String) {
        // the switch may have changed in the settings meanwhile
        val act = activity
        if (state == "resume" && act != null && enabled(act) != (running != null || starting)) {
            if (enabled(act)) start() else finish("switched off in the settings")
        }
        note(JSONObject().put("type", "lifecycle").put("state", state))
    }

    override fun step(name: String) {
        if (name == lastStep) return
        lastStep = name
        note(JSONObject().put("type", "step").put("step", name))
    }

    override fun panel(content: PanelContent, notice: Notice?) {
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

    override fun tap(label: String) = note(JSONObject().put("type", "tap").put("label", label))

    override fun addSettings(fragment: PreferenceFragmentCompat) {
        fragment.addPreferencesFromResource(R.xml.dev_preferences)
    }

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

    /** Finish the running tape, start a new one, and save every finished tape to Downloads. */
    private fun saveTapes() {
        val act = activity ?: return
        val ctx = act.applicationContext
        finish("saved to Downloads") {
            // listed before the next tape starts: every one of them is finished
            val tapes = TapeExport.finished(tapesRoot(act), null)
            start()
            Thread {
                val saved = tapes.mapNotNull { tape ->
                    runCatching { TapeExport.save(ctx, tape) }.onFailure { Log.w(TAG, "tape ${tape.name} not saved", it) }.getOrNull()
                }
                main.post {
                    toast(
                        if (tapes.isEmpty()) "No finished tape to save"
                        else "${saved.size} of ${tapes.size} tapes saved to Download/${TapeExport.DOWNLOADS_DIR}",
                    )
                }
            }.start()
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
        const val PREF = "field_tape"

        fun enabled(act: AppCompatActivity) = PreferenceManager.getDefaultSharedPreferences(act).getBoolean(PREF, false)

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
