package com.rawmechatronics.easyscanner

import android.view.ViewGroup
import android.widget.TextView
import androidx.core.view.children
import com.rawmechatronics.easyscanner.FrameResult.H
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * Expert mode's four tabs laid out on the scanner screen ([PanelScreens]):
 * a debug-build tool (docs/workflow.md, P12), so its layout test is the
 * debug build's.
 */
@RunWith(RobolectricTestRunner::class)
@GraphicsMode(GraphicsMode.Mode.NATIVE)
abstract class ExpertPanelLayoutTest(device: String, widthDp: Int, heightDp: Int, whole: Boolean) {

    private val screens = PanelScreens(device, widthDp, heightDp, whole)
    private val tabs = ExpertTabs(screens.ctx, NoExpertActions)

    private fun screen(mode: Tool, frame: FrameResult) = ExpertScreen(
        mode = mode,
        frame = frame,
        details = listOf("motion: gyro and rolling shutter corrected", "calib: saved | fx 1382 ±1.2 cx 961 ±0.8 rms 0.31px"),
        laserEnabled = true,
        planeActive = mode == Tool.LASER,
        scanOn = false,
        photosOpen = false,
    )

    @Test
    fun expertView() = check("expert-view", screen(Tool.VIEW, screens.frame(*screens.board)))

    @Test
    fun expertCamera() = check("expert-camera", screen(Tool.CAMERA, screens.frame(*screens.collecting)))

    @Test
    fun expertLaser() = check("expert-laser", screen(Tool.LASER, screens.frame(*screens.board, H.PLANE_LINES to 5f, H.PLANE_TARGET to 12f)))

    @Test
    fun expertScan() = check("expert-scan", screen(Tool.SCAN, screens.frame(*screens.board, H.CLOUD_POINTS to 124_000f)))

    private fun check(name: String, s: ExpertScreen) = screens.render(name, tabs.content(s), tabs = { container -> tabRow(container, s.mode) })

    /** The tab row in its slot, [mode]'s tab selected; returns the tabs. */
    private fun tabRow(container: ViewGroup, mode: Tool): List<TextView> {
        tabs.attach(container)
        tabs.select(mode)
        return (container.getChildAt(0) as ViewGroup).children.filterIsInstance<TextView>().toList()
    }

    private object NoExpertActions : ExpertActions {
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

/** Pixel 10 Pro, the screen below its status bar and gesture bar. */
@Config(sdk = [34], qualifiers = "w410dp-h838dp-port-xxhdpi")
class Pixel10ProExpertPanelLayoutTest : ExpertPanelLayoutTest("pixel10pro", 410, 838, whole = true)

/** A small phone (360 × 640 dp, docs/workflow.md P6) below its status bar and three-button navigation bar. */
@Config(sdk = [34], qualifiers = "w360dp-h592dp-port-xhdpi")
class SmallPhoneExpertPanelLayoutTest : ExpertPanelLayoutTest("small", 360, 592, whole = false)
