package com.rawmechatronics.easyscanner

import android.content.Context
import android.view.ViewGroup
import androidx.appcompat.app.AppCompatActivity
import androidx.preference.PreferenceFragmentCompat

/**
 * The debug build's development aids: Record sessions, the debug overlay,
 * expert mode (docs/workflow.md, P12) and the field tape (docs/field-tape.md).
 */
object DevAids : DevAidsApi {
    private val tape = FieldTape()

    override val available = true

    override fun addPreferences(fragment: PreferenceFragmentCompat) = fragment.addPreferencesFromResource(R.xml.preferences_dev)

    override fun hudText(r: FrameResult, context: HudContext): String = DebugHud.text(r, context)

    override fun expertMode(ctx: Context, actions: ExpertActions): ExpertMode = ExpertTabs(ctx, actions)

    override fun attach(activity: AppCompatActivity, processor: FrameProcessor, topActions: ViewGroup) =
        tape.attach(activity, processor, topActions)

    override fun detach() = tape.detach()

    override fun lifecycle(state: String) = tape.lifecycle(state)

    override fun step(name: String) = tape.step(name)

    override fun panel(content: PanelContent, notice: Notice?) = tape.panel(content, notice)

    override fun tap(label: String) = tape.tap(label)
}
