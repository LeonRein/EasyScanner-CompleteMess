package com.rawmechatronics.easyscanner

import android.content.Context
import com.rawmechatronics.easyscanner.FrameResult.H

/** Expert mode's tools: the desktop prototype's four modes. */
enum class ExpertMode { VIEW, CAMERA, LASER, SCAN }

/** Everything an expert tab's panel shows at one moment. */
data class ExpertScreen(
    val mode: ExpertMode,
    val frame: FrameResult?,
    /** The motion correction's line and the core's latest messages. */
    val details: List<String>,
    val laserEnabled: Boolean,
    val planeActive: Boolean,
    val scanOn: Boolean,
    /** A photo session is open. */
    val photosOpen: Boolean,
)

/** What the expert tabs' buttons do; implemented by the scanner screen. */
interface ExpertActions {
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

/** The bottom panel of expert mode's tabs, as [PanelContent]. Pure presentation. */
class ExpertPanels(private val ctx: Context, private val actions: ExpertActions) {

    private val calib = CameraCalibrationPanel(ctx)

    /** How the camera's frames are turned onto the screen, for naming the phone's sides. */
    var sensorOrientation by calib::sensorOrientation

    fun content(s: ExpertScreen): PanelContent {
        val r = s.frame
        val details = s.details.joinToString("\n").ifEmpty { null }
        // every tab: what to do, its live state, a main action with an icon,
        // and its help as the last entry of the overflow menu
        fun help(text: Int) = PanelAction(ctx.getString(R.string.help)) { actions.showHelp(ctx.getString(text)) }
        fun destructive(label: Int, question: Int, run: () -> Unit) =
            PanelAction(ctx.getString(label)) { actions.confirm(label, question, run) }
        return when (s.mode) {
            ExpertMode.VIEW -> PanelContent(
                instruction = ctx.getString(R.string.hint_view),
                detail = details,
                primary = PanelAction(
                    ctx.getString(if (s.laserEnabled) R.string.act_laser_turn_off else R.string.act_laser_turn_on),
                    icon = R.drawable.ic_power,
                ) { actions.toggleLaserDetection() },
                overflow = listOf(help(R.string.help_expert_view)),
            )
            ExpertMode.CAMERA -> {
                val c = r?.let { CalibrationStatus.of(it) }
                PanelContent(
                    instruction = c?.let { calib.instruction(it) } ?: ctx.getString(R.string.hint_camera),
                    progress = c?.let { calib.progress(it) },
                    status = c?.let { calib.status(it) },
                    notice = c?.let { calib.notice(it) },
                    topic = c?.targetIndex,
                    detail = details,
                    primary = c?.let { calib.primary(it, actions::command) }
                        ?: startPause(false) { actions.command(Cmd.CALIB_START) },
                    secondary = PanelAction(ctx.getString(R.string.act_capture), enabled = c?.collecting == true) {
                        actions.command(Cmd.CALIB_CAPTURE)
                    },
                    overflow = listOfNotNull(
                        c?.let { calib.skip(it, actions::command) },
                        c?.let { calib.reset(it, actions::command) },
                        // a calibration file from an earlier session, at this focus: only on purpose (principle P1)
                        PanelAction(ctx.getString(R.string.act_adopt_saved)) { actions.command(Cmd.ADOPT_SAVED) },
                        destructive(R.string.act_forget_k, R.string.confirm_forget_k) { actions.command(Cmd.FORGET_INTRINSICS) },
                        help(R.string.help_expert_camera),
                    ),
                )
            }
            ExpertMode.LASER -> {
                val lines = r?.get(H.PLANE_LINES) ?: 0f
                PanelContent(
                    instruction = ctx.getString(R.string.hint_laser),
                    progress = r?.let { countProgress(it[H.PLANE_LINES], it[H.PLANE_TARGET]) },
                    detail = details,
                    primary = startPause(s.planeActive, idle = if (lines > 0f) R.string.act_resume else R.string.act_start) {
                        actions.command(if (s.planeActive) Cmd.PLANE_STOP else Cmd.PLANE_START)
                    },
                    secondary = PanelAction(
                        ctx.getString(R.string.act_force),
                        enabled = s.planeActive && lines >= GuidedPanels.MIN_PLANE_LINES,
                    ) { actions.forcePlane() },
                    overflow = listOf(
                        destructive(R.string.act_forget_plane, R.string.confirm_forget_plane) { actions.command(Cmd.FORGET_PLANE) },
                        destructive(R.string.act_forget_surface, R.string.confirm_forget_surface) { actions.command(Cmd.FORGET_SURFACE) },
                        help(R.string.help_expert_laser),
                    ),
                )
            }
            ExpertMode.SCAN -> PanelContent(
                instruction = ctx.getString(R.string.hint_scan),
                detail = details,
                primary = startPause(s.scanOn, idle = if ((r?.get(H.CLOUD_POINTS) ?: 0f) > 0f) R.string.act_resume else R.string.act_start) {
                    actions.toggleScan()
                },
                secondary = PanelAction(ctx.getString(R.string.act_export), icon = R.drawable.ic_share) { actions.exportPly() },
                overflow = listOfNotNull(
                    PanelAction(ctx.getString(if (s.photosOpen) R.string.act_photos_stop else R.string.act_photos_start)) {
                        actions.togglePhotos()
                    },
                    if (s.photosOpen) PanelAction(ctx.getString(R.string.act_photo_now)) { actions.command(Cmd.PHOTO_SNAP) } else null,
                    destructive(R.string.act_clear, R.string.confirm_clear) { actions.command(Cmd.CLOUD_CLEAR) },
                    help(R.string.help_expert_scan),
                ),
            )
        }
    }

    private fun startPause(running: Boolean, idle: Int = R.string.act_start, run: () -> Unit) = PanelAction(
        ctx.getString(if (running) R.string.act_pause else idle),
        icon = if (running) R.drawable.ic_pause else R.drawable.ic_play_arrow,
        run = run,
    )

    private fun countProgress(done: Float, target: Float): Progress? {
        if (done.isNaN() || target.isNaN() || target <= 0f) return null
        return Progress.of(done.toInt(), target.toInt(), ctx.getString(R.string.laser_progress, done.toInt(), target.toInt()))
    }
}
