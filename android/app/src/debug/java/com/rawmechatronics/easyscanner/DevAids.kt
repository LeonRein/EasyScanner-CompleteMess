package com.rawmechatronics.easyscanner

import android.content.Context
import androidx.preference.PreferenceFragmentCompat

/** The debug build's development aids: Record sessions, the debug overlay and expert mode (docs/workflow.md, P12). */
object DevAids : DevAidsApi {
    override val available = true

    override fun addPreferences(fragment: PreferenceFragmentCompat) = fragment.addPreferencesFromResource(R.xml.preferences_dev)

    override fun hudText(r: FrameResult, context: HudContext): String = DebugHud.text(r, context)

    override fun expertMode(ctx: Context, actions: ExpertActions): ExpertMode = ExpertTabs(ctx, actions)
}
