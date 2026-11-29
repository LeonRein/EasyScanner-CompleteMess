package com.rawmechatronics.easyscanner

import android.view.ViewGroup

/**
 * Expert mode: the desktop prototype's four tool tabs in place of the
 * guided steps. A development aid like every other (docs/workflow.md, P12,
 * section 8): only the debug build has it ([DevAidsApi.expertMode]); in the
 * release build the guided flow is the whole app.
 */
interface ExpertMode {
    /** Put the tab row into [container], the panel header's slot for it. */
    fun attach(container: ViewGroup)

    /** Show [tool]'s tab as the selected one. */
    fun select(tool: Tool)

    /** The panel of the tab [ExpertScreen.mode]. */
    fun content(s: ExpertScreen): PanelContent

    /** How the camera's frames are turned onto the screen, for naming the phone's sides. */
    var sensorOrientation: Int
}

/** Everything an expert tab's panel shows at one moment. */
data class ExpertScreen(
    val mode: Tool,
    val frame: FrameResult?,
    /** The motion correction's line and the core's latest messages. */
    val details: List<String>,
    val laserEnabled: Boolean,
    val planeActive: Boolean,
    val scanOn: Boolean,
    /** A photo session is open. */
    val photosOpen: Boolean,
)

/** What the expert tabs do; implemented by the scanner screen. */
interface ExpertActions {
    /** The user picked [tool]'s tab. */
    fun selectTool(tool: Tool)
    fun toggleLaserDetection()
    fun command(cmd: Cmd)
    fun forcePlane()
    fun toggleScan()
    fun exportPly()
    fun togglePhotos()

    /** Run [run] after the user confirmed [question] under the title [label]. */
    fun confirm(label: Int, question: Int, run: () -> Unit)
    fun showHelp(text: String)
}
