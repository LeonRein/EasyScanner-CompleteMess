package com.rawmechatronics.easyscanner

import androidx.preference.PreferenceManager
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.RuntimeEnvironment
import org.robolectric.annotation.Config

/**
 * The release build has no development aids (docs/workflow.md, P12): no
 * expert mode, no recording, no debug overlay, whatever the settings an
 * earlier debug install left behind say.
 */
@RunWith(RobolectricTestRunner::class)
@Config(sdk = [34])
class ReleaseBuildTest {

    private val ctx = RuntimeEnvironment.getApplication()

    @Test
    fun theReleaseBuildHasNoDevelopmentAids() {
        assertFalse(DevAids.available)
        assertNull(DevAids.expertMode(ctx, NoActions))
    }

    @Test
    fun settingsLeftByADebugInstallChangeNothing() {
        PreferenceManager.getDefaultSharedPreferences(ctx).edit()
            .putBoolean("expert_mode", true)
            .putBoolean(AppSettings.KEY_RECORD_SESSIONS, true)
            .putBoolean(AppSettings.KEY_DEBUG_OVERLAY, true)
            .commit()
        val st = AppSettings.load(ctx)
        assertFalse(st.expertMode)
        assertFalse(st.recordSessions)
        assertFalse(st.debugOverlay)
    }

    private object NoActions : ExpertActions {
        override fun selectTool(tool: Tool) {}
        override fun toggleLaserDetection() {}
        override fun command(cmd: Cmd) {}
        override fun forcePlane() {}
        override fun toggleScan() {}
        override fun exportPly() {}
        override fun togglePhotos() {}
        override fun confirm(label: Int, question: Int, run: () -> Unit) {}
        override fun showHelp(text: String) {}
    }
}
