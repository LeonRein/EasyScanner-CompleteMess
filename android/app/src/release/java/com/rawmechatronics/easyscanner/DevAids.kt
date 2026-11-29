package com.rawmechatronics.easyscanner

import androidx.preference.PreferenceFragmentCompat

/** The release build has no development aids (docs/workflow.md, P12): no setting, no overlay, no recording. */
object DevAids : DevAidsApi {
    override val available = false

    override fun addPreferences(fragment: PreferenceFragmentCompat) = Unit

    override fun hudText(r: FrameResult, context: HudContext): String? = null
}
