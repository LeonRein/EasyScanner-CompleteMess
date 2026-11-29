package com.rawmechatronics.easyscanner

import android.Manifest
import android.content.ContentValues
import android.content.Intent
import android.content.pm.PackageManager
import android.graphics.SurfaceTexture
import android.hardware.SensorManager
import android.hardware.camera2.CameraAccessException
import android.hardware.camera2.CameraManager
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.Environment
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.provider.MediaStore
import android.provider.Settings
import android.util.Log
import android.view.HapticFeedbackConstants
import android.view.TextureView
import android.view.WindowManager
import androidx.activity.OnBackPressedCallback
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.constraintlayout.widget.ConstraintLayout
import androidx.core.content.ContextCompat
import androidx.preference.PreferenceManager
import com.google.android.material.dialog.MaterialAlertDialogBuilder
import com.google.android.material.snackbar.Snackbar
import com.rawmechatronics.easyscanner.FrameResult.Ev
import com.rawmechatronics.easyscanner.FrameResult.H
import com.rawmechatronics.easyscanner.FrameResult.Photo
import com.rawmechatronics.easyscanner.FrameResult.ScanStop
import com.rawmechatronics.easyscanner.databinding.ActivityMainBinding
import org.json.JSONObject
import java.io.File
import java.io.IOException
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.TimeZone
import java.util.concurrent.atomic.AtomicBoolean
import kotlin.math.roundToInt

/**
 * The scanner screen: live preview + pose overlay + HUD under one of two
 * panels — the guided steps (board → focus → camera → laser plane → scan →
 * saved), or in expert mode the desktop prototype's four modes: viewfinder,
 * camera (intrinsics) calibration, laser-plane calibration and scanning.
 */
class MainActivity : AppCompatActivity(), FrameProcessor.Listener {

    private lateinit var b: ActivityMainBinding
    private lateinit var mgr: CameraManager
    private lateinit var processor: FrameProcessor
    private lateinit var camera: CameraSource
    private lateinit var gyro: GyroStream
    private val main = Handler(Looper.getMainLooper())

    @Volatile private var info: CameraInfo? = null
    @Volatile private var governor: ResolutionGovernor? = null

    /**
     * The analysis size the session's measurements were taken at, on which
     * camera; null while nothing pins it. A camera reopened after a pause
     * starts there, not at the largest size: a new size would drop them.
     */
    @Volatile private var pinnedSize: Pair<String, android.util.Size>? = null
    /** Start in step 3 was tapped: the scan's frame size is chosen first (section 9, `frame_size`). */
    @Volatile private var scanSizing: ScanSizing? = null
    /** The serial of the last size benchmark taken in, to tell a new one. */
    private var benchmarkSerial = 0

    /** The matrix says the frame size must not change now (read on the processing thread). */
    @Volatile private var frameSizeLocked = false

    /** The app's rows of the step × component matrix. */
    private val policy = AppStepPolicy()
    /** The guided step the held exposure was metered for: a new step meters again. */
    private var exposureStep: Step? = null

    /** What [applyComponents] last handed to the camera and the gyro; null after the camera (re)opens. */
    private var applied: AppComponents? = null

    /** Whether the stills last handed to the camera were on. */
    private var stillsOn = false

    /** The open session takes photo keyframes (it was started with them). */
    private var sessionPhotos = false

    /** The camera cannot add a still stream: the session goes on without photos. */
    private var stillsUnavailable = false

    /** When the short exposure leaves a dim board undetected (`T-4-dark`). */
    private val darkBoard = DarkBoardWatch()

    /** The last process ended while a step after the board was on screen (`L-process-killed`). */
    private var restarted = false

    /** The step last written to the settings, for the next start to know where this one ended. */
    private var recordedStep: Step? = null

    /** Back was pressed on Saved while the copy runs: leave once it is done (`T-6-back`). */
    private var leaveAfterCopy = false
    private var settings: AppSettings? = null
    private var mode = Tool.VIEW
    private var messages = JSONObject()
    private val fps = FpsMeter()

    /** Whether the gyro and the rolling-shutter correction are in use, for the panels. */
    private val motion = MotionCorrection()
    private val hudPending = AtomicBoolean(false)

    // last header values the buttons depend on (UI thread)
    private var calibActive = false
    private var planeActive = false
    private var scanOn = false
    /** Whether the panel shows expert mode, to notice leaving it. */
    private var shownExpert = false
    /** The scan stop reason of the latest frame: a note is shown when one first appears. */
    private var stopReasonShown = ScanStop.NONE

    /** Back in the guided flow goes to the previous step before it leaves the app. */
    private val stepBack = object : OnBackPressedCallback(false) {
        override fun handleOnBackPressed() {
            wizard.back(currentReadiness())
            renderWizard()
        }
    }

    /** Back while a scan session is open asks first instead of leaving it behind. */
    private val leaveScanGuard = object : OnBackPressedCallback(false) {
        override fun handleOnBackPressed() = confirmLeaveScan()
    }

    /** Back on Saved while the scan is being copied waits for the copy (`T-6-back`). */
    private val copyGuard = object : OnBackPressedCallback(false) {
        override fun handleOnBackPressed() {
            leaveAfterCopy = true
            showNote(getString(R.string.copy_wait), Snackbar.LENGTH_INDEFINITE)
        }
    }

    /** The open photo session's directory (set on the UI thread, read on the still thread). */
    @Volatile private var photoDir: File? = null
        set(value) {
            field = value
            leaveScanGuard.isEnabled = value != null
        }
    /**
     * The serial this side gave its photo session. The core echoes the serial
     * of the last session it opened, so "off" with OUR serial means the core
     * closed it, and results from before the session started are told apart.
     */
    private var photoSerial = 0
    /** Finish was pressed and the core is writing the scan: the session closes by our hand, not the core's. */
    private var finishing = false

    /** Why the core ended the last scan by itself, shown on the Scan step until the next one starts. */
    private var endedReason: String? = null
    /** The coach line under the picture, kept readable over single-frame misses. */
    private val coach = StableHint()

    private val wizard = Wizard()
    /** The guided steps the user did since the app started: only these count as done. */
    private val session = SessionProgress()
    private var readiness = Readiness.NONE
    private lateinit var panel: PanelView
    private lateinit var statusText: StatusText
    private lateinit var guidedPanels: GuidedPanels
    /** Expert mode's tabs; null in the release build, which has none (P12). */
    private var expertMode: ExpertMode? = null
    /** The last copy to Download, for the Saved step, and the session it is of. */
    private var copied: SessionExport.Copied? = null
    private var exporting: File? = null
    private var copyNote = ""
    /** The copy to Download of the last finished scan is running. */
    private var copying = false
    /** What the copy holds, under [copyNote]. */
    private var copyDetail: String? = null
    /** Unsaved sessions are offered once per process. */
    private var pendingOffered = false

    private val expert get() = expertMode != null && settings?.expertMode == true

    // on a grant the activity resumes next, and onResume opens the camera
    private val askCamera = registerForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
        if (!granted) {
            cameraDenied = true
            explainCameraDenied()
        }
    }

    /**
     * The user turned the camera permission down. The system prompt pauses and
     * resumes the activity, so asking again from onResume would put it right
     * back up; from here on only the explanation with a way to Settings shows.
     */
    private var cameraDenied = false
    private var cameraDeniedDialog: AlertDialog? = null

    /** The camera was (re)opened for the current resume; reset by onPause. */
    private var cameraStarted = false
    /** Another client took the camera while resumed; it reopens once available. */
    private var cameraLost = false
    /** Analysis sizes the camera refused to stream: never asked for again this process. */
    private val refusedSizes = mutableSetOf<android.util.Size>()
    /** The note that the camera is unavailable (denied, lost), dismissed once it opens. */
    private var cameraNote: Snackbar? = null

    private val cameraAvailability = object : CameraManager.AvailabilityCallback() {
        override fun onCameraAvailable(id: String) {
            if (cameraLost && id == info?.id) {
                cameraLost = false
                startCamera()
            }
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        b = ActivityMainBinding.inflate(layoutInflater)
        setContentView(b.root)
        // the last one added goes first: an open scan asks before anything else
        onBackPressedDispatcher.addCallback(this, stepBack)
        onBackPressedDispatcher.addCallback(this, leaveScanGuard)
        onBackPressedDispatcher.addCallback(this, copyGuard)
        // the confirmation lived in the settings once; it is per app start now
        prefs().edit().remove(LEGACY_BOARD_CONFIRMED).apply()
        // before the settings are first read: the camera opens on autofocus
        restarted = AppStart.lastStep(prefs())?.let { it != Step.BOARD } == true
        AppStart.begin(prefs())
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        mgr = getSystemService(CameraManager::class.java)
        processor = FrameProcessor(filesDir.absolutePath, this)
        val callbacks = CameraSource.Callbacks(
            frames = processor,
            onError = { msg -> main.post { onCameraError(msg) } },
            onSizeFailed = { size -> main.post { fallBackFrom(size) } },
            onStill = ::onStill,
            onStillFailed = { msg, fatal -> main.post { onStillFailed(msg, fatal) } },
            onDisconnected = { main.post { onCameraLost() } },
            // the core takes no calibration view while the lens travels (T-3-lens-moving)
            onLensMoving = { moving -> processor.command(Cmd.LENS, if (moving) "moving" else "stationary") },
        )
        // the phone's camera, unless the application brings its own (the user-journey harness)
        camera = (application as? CameraSourceProvider)?.cameraSource(callbacks) ?: CameraController(mgr, b.texture, callbacks)
        gyro = GyroStream(getSystemService(SensorManager::class.java))
        processor.gyro = gyro
        processor.timing = camera
        processor.luma = camera
        b.overlay.source = processor.results
        b.overlay.keepBelow = b.topActions
        settings = AppSettings.load(this)

        panel = PanelView(b)
        statusText = StatusText(this)
        guidedPanels = GuidedPanels(this, guidedActions)
        expertMode = DevAids.expertMode(this, expertActions)?.also { it.attach(b.expertTabs) }
        b.settingsButton.setOnClickListener { startActivity(Intent(this, SettingsActivity::class.java)) }
        b.libraryButton.setOnClickListener { startActivity(Intent(this, LibraryActivity::class.java)) }
        b.stepLabel.setOnClickListener { showSteps() }
        // the debug overlay exists in the debug build only (P12)
        if (DevAids.available) {
            b.boardStatus.setOnLongClickListener {
                toggleDebugOverlay()
                true
            }
        }
        b.texture.surfaceTextureListener = object : TextureView.SurfaceTextureListener {
            override fun onSurfaceTextureAvailable(st: SurfaceTexture, w: Int, h: Int) = startCamera()
            override fun onSurfaceTextureSizeChanged(st: SurfaceTexture, w: Int, h: Int) {}
            override fun onSurfaceTextureDestroyed(st: SurfaceTexture) = true
            override fun onSurfaceTextureUpdated(st: SurfaceTexture) {}
        }
        applyInterface()
        setMode(Tool.VIEW)
        DevAids.attach(this, processor, b.topActions)
    }

    override fun onResume() {
        super.onResume()
        DevAids.lifecycle("resume")
        mgr.registerAvailabilityCallback(cameraAvailability, main)
        when {
            ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED -> {
                // granted, possibly in Settings after a denial
                cameraDenied = false
                cameraDeniedDialog?.dismiss()
                startCamera()
            }
            cameraDenied -> explainCameraDenied()
            else -> askCamera.launch(Manifest.permission.CAMERA)
        }
    }

    override fun onPause() {
        pauseWork()
        mgr.unregisterAvailabilityCallback(cameraAvailability)
        closeCamera()
        cameraLost = false
        DevAids.lifecycle("pause")
        super.onPause()
    }

    /**
     * The camera is closing (`L-pause`, `L-camera-lost`, `L-camera-error`):
     * a running scan pauses and its cloud goes to disk, in case the process
     * does not come back; the calibration and the plane collection pause
     * with their views and lines kept. The scan session stays open.
     */
    private fun pauseWork() {
        if (scanOn || photoDir != null) processor.command(Cmd.CHECKPOINT)
        if (calibActive) processor.command(Cmd.CALIB_STOP)
        if (planeActive) processor.command(Cmd.PLANE_STOP)
    }

    override fun onDestroy() {
        camera.quit()
        DevAids.detach()
        processor.release()
        super.onDestroy()
    }

    /** (Re)read the settings and (re)open the camera with them. */
    private fun startCamera() {
        if (cameraStarted || !camera.previewReady || !hasCameraPermission()) return
        cameraStarted = true
        val before = settings
        val stake = atStake()
        var st = AppSettings.load(this)
        settings = st
        before?.let { noteDroppedBySettings(it, st, stake) }
        applyInterface()
        // the camera service can refuse even the lookup (camera disabled by a policy, a service error)
        val inf = try {
            val ids = camera.backCameraIds()
            if (ids.isEmpty()) {
                showNote(getString(R.string.no_camera), Snackbar.LENGTH_INDEFINITE)
                return
            }
            camera.describe(st.cameraId.takeIf { it in ids } ?: ids.first(), st.targetFps, st.maxLongSide)
        } catch (e: CameraAccessException) {
            Log.w(TAG, "camera lookup failed", e)
            showNote(getString(R.string.camera_unavailable, e.message ?: e.reason.toString()), Snackbar.LENGTH_INDEFINITE)
            cameraStarted = false
            return
        }
        // the first open of this screen, or another camera than before the pause
        val cameraChanged = info?.id != inf.id
        if (info != null && cameraChanged) {
            // a lock belongs to the lens it was set on: another camera starts on autofocus
            AppStart.begin(prefs())
            recordedStep = null
            st = AppSettings.load(this)
            settings = st
        }
        info = inf
        cameraNote?.dismiss()
        cameraNote = null
        val pv = inf.previewSize
        val portrait = inf.sensorOrientation % 180 != 0
        (b.previewFrame.layoutParams as ConstraintLayout.LayoutParams).dimensionRatio =
            if (portrait) "${pv.height}:${pv.width}" else "${pv.width}:${pv.height}"
        b.previewFrame.requestLayout()
        b.overlay.sensorOrientation = inf.sensorOrientation
        guidedPanels.sensorOrientation = inf.sensorOrientation
        expertMode?.sensorOrientation = inf.sensorOrientation

        processor.configure(st.nativeConfig(inf))
        // the gyro, the exposure and the stills follow the step again
        applied = null
        val sizes = inf.analysisSizes
        // a size the camera refused before is not tried again on every resume
        val largest = sizes.indexOfFirst { it !in refusedSizes }.takeIf { it >= 0 } ?: sizes.lastIndex
        val pinned = pinnedSize?.takeIf { it.first == inf.id }?.second
        val first = sizes.indexOf(pinned).takeIf { it >= 0 && pinned !in refusedSizes } ?: largest
        governor = if (st.autoResolution) {
            ResolutionGovernor(sizes.map { FrameSize(it.width, it.height) }, st.targetFps, first)
                .also { it.limitTo(largest, System.nanoTime()) }
        } else null
        // the gyro calibration and the shutter timing belong to the camera:
        // a resume keeps them (the core keeps its gyro fit), another camera
        // starts over; reset on the thread that feeds it
        if (cameraChanged) processor.handler.post { motion.reset() }
        camera.open(inf, sizes[first], st)
        applyComponents(processor.results.latest())
        renderPanel()
        offerPending()
    }

    /** The camera refused [size]: continue one size smaller and never retry it. */
    private fun fallBackFrom(size: android.util.Size) {
        val sizes = info?.analysisSizes ?: return
        val next = sizes.indexOf(size) + 1
        if (next <= 0 || next > sizes.lastIndex) {
            // nothing left to try: say so until the camera opens again
            onCameraError("camera session failed at ${size.width}x${size.height}")
            return
        }
        refusedSizes += size
        showNote("camera refused ${size.width}x${size.height}, using ${sizes[next].width}x${sizes[next].height}")
        processor.handler.post { governor?.limitTo(next, System.nanoTime()) }
        // a size chosen for the scan that the camera refused: the calibration starts at the one it takes
        if (scanSizing is ScanSizing.Switching) scanSizing = ScanSizing.Switching(FrameSize(sizes[next].width, sizes[next].height))
        camera.setAnalysisSize(sizes[next])
    }

    private fun hasCameraPermission() =
        ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED

    /** Settings changed here (focus lock, board, laser): reload them and hand them on. */
    private fun applySettingsLive() {
        val st = AppSettings.load(this)
        settings = st
        camera.applySettings(st)
        processor.configure(st.nativeConfig(info))
    }

    // ── processing-thread callbacks ──────────────────────────────────────────

    override fun onResult(r: FrameResult) {
        fps.tick(r.timestampNs)
        motion.update(r)
        // with or without the governor: a reopened camera starts where the views were taken
        val locked = frameSizeLocked
        pinnedSize = info?.takeIf { locked }?.let { it.id to android.util.Size(r[H.FRAME_W].toInt(), r[H.FRAME_H].toInt()) }
        // the size chosen for the scan has arrived: its first frame starts the calibration
        (scanSizing as? ScanSizing.Switching)?.takeIf { it.size == FrameSize(r[H.FRAME_W].toInt(), r[H.FRAME_H].toInt()) }?.let {
            main.post { if (scanSizing == it) startCalibration() }
        }
        governor?.let { g ->
            // the size being chosen for the scan holds until the calibration locks it
            g.frozen = locked || scanSizing != null
            val from = g.size
            // frames still in flight from before a switch say nothing about the new size
            if (r[H.FRAME_W].toInt() != from.width || r[H.FRAME_H].toInt() != from.height) return@let
            g.onFrame(r.procMs, System.nanoTime())?.let { idx ->
                info?.analysisSizes?.getOrNull(idx)?.let { size ->
                    Log.i(TAG, "resolution $from -> ${size.width}x${size.height}")
                    camera.setAnalysisSize(size)
                }
            }
        }
        if (r.events() and Ev.CALIBRATION_ADOPTED != 0) {
            // a solve or an adopted file: the shape so far was seen through the old calibration
            main.post { session.newCalibration() }
        }
        // a solve counts for this session whether or not its file could be
        // written (workflow 4.3, Exit 1): the file is only a later start value
        val solved = r.events() and Ev.CALIBRATION_SOLVED != 0
        val saved = (r.events() and Ev.PLANE_SAVED) or (if (solved) Ev.INTRINSICS_SAVED else 0)
        if (saved != 0) {
            val rms = r[if (solved) H.CALIB_RMS else H.PLANE_RMS]
            val kept = r.events() and Ev.INTRINSICS_SAVED != 0
            main.post {
                // a calibration step is complete: say so, as the guided flow moves on to the next step
                showNote(if (solved && !kept) getString(R.string.note_camera_not_kept) else savedNote(saved, rms))
                // only the step that ran it moves on: a solve that lands while
                // the user looks at another step leaves them there
                if (wizard.step == Step.CALIBRATE && solved || wizard.step == Step.LASER && saved and Ev.PLANE_SAVED != 0) {
                    wizard.completed(currentReadiness())
                }
            }
        }
        if (r.events() and Ev.CALIB_CAPTURED != 0) main.post { confirmCapture() }
        b.overlay.postInvalidateOnAnimation()
        if (hudPending.compareAndSet(false, true)) {
            main.postDelayed({
                hudPending.set(false)
                renderHud()
            }, HUD_PERIOD_MS)
        }
    }

    /**
     * The app's own components for the step on screen and its sub-state
     * (docs/workflow.md, section 9, rows marked *(app)*): the exposure, the
     * gyro, the frame size lock, the still stream and the calibration
     * target. Called from every panel update; hands on only what changed.
     */
    private fun applyComponents(r: FrameResult?) {
        // a closed camera gets its components when it opens again
        if (!cameraStarted) return
        val inf = info ?: return
        val st = settings ?: return
        val c = componentsNow(r, st)
        frameSizeLocked = c.frameSize == FrameSizeRule.LOCKED
        b.overlay.calibTarget = c.calibTarget
        val last = applied
        applied = c
        val step = wizard.step.takeIf { !expert }
        if (last?.exposure != c.exposure) {
            camera.setExposurePlan(c.exposure)
        } else if (c.exposure is ExposurePlan.Locked && step != exposureStep) {
            // the laser and scan steps each meter once at their start, then hold
            camera.meterExposureAgain()
        }
        exposureStep = step
        if (last?.gyroSensor != c.gyroSensor) {
            if (c.gyroSensor && inf.gyroClockShared) gyro.start() else gyro.stop()
        }
        val stills = c.stills && sessionPhotos && !stillsUnavailable && inf.stillSizes.isNotEmpty()
        if (last == null || stills != stillsOn) {
            stillsOn = stills
            camera.setStills(if (stills) inf.stillSizes else emptyList())
        }
    }

    /** The matrix column on screen, or expert mode's components, after frame [r]. */
    private fun componentsNow(r: FrameResult?, st: AppSettings): AppComponents {
        val calib = r?.let { CalibrationStatus.of(it) }
        if (expert) return policy.expert(calib?.holdsViews == true, photoDir != null, st.expertExposure)
        val state = FlowState.of(wizard.step, calib?.state ?: FrameResult.Calib.IDLE, planeActive, photoDir != null, scanOn)
        return policy.components(state, photosOn = true, holdsMeasurements = holdsMeasurements(r))
    }

    /**
     * The session holds something measured at the current frame size:
     * calibration views, a calibration or a laser plane (section 9,
     * `frame_size`). An open scan session holds them too.
     */
    private fun holdsMeasurements(r: FrameResult?): Boolean {
        r ?: return photoDir != null
        return CalibrationStatus.of(r).holdsViews || r.flag(H.K_OK) || r.flag(H.PLANE_OK) || photoDir != null
    }

    /** What a change of board or focus would drop now (P10). */
    private fun atStake(): AtStake = AtStake.of(processor.results.latest(), scanOpen = photoDir != null)

    /** "7 calibration views, the camera calibration and the laser plane". */
    private fun lossText(stake: AtStake): String {
        val parts = listOfNotNull(
            stake.calibrationViews.takeIf { it > 0 }?.let { resources.getQuantityString(R.plurals.lost_views, it, it) },
            getString(R.string.lost_calibration).takeIf { stake.calibration },
            stake.laserLines.takeIf { it > 0 }?.let { resources.getQuantityString(R.plurals.lost_lines, it, it) },
            getString(R.string.lost_plane).takeIf { stake.laserPlane },
            getString(R.string.lost_scan).takeIf { stake.openScan },
        )
        return if (parts.size <= 1) parts.joinToString() else getString(R.string.lost_list_last, parts.dropLast(1).joinToString(", "), parts.last())
    }

    /**
     * Ask before [run] drops what [stake] names (P10); with nothing at
     * stake it runs at once.
     */
    private fun confirmLoss(stake: AtStake, title: Int, body: Int, action: Int, run: () -> Unit) {
        if (stake.isEmpty) {
            run()
            return
        }
        MaterialAlertDialogBuilder(this)
            .setTitle(title)
            .setMessage(getString(body, lossText(stake)))
            .setPositiveButton(action) { _, _ -> run() }
            .setNegativeButton(android.R.string.cancel, null)
            .show()
    }

    /**
     * Settings changed the board, the focus or the camera while the app
     * was away (section 6): what that dropped is said, never dropped silently.
     */
    private fun noteDroppedBySettings(old: AppSettings, new: AppSettings, stake: AtStake) {
        if (stake.isEmpty) return
        val why = when {
            old.board != new.board -> R.string.dropped_board
            old.cameraId != new.cameraId -> R.string.dropped_camera
            old.manualFocus != new.manualFocus || new.manualFocus && old.focusDiopters != new.focusDiopters -> R.string.dropped_focus
            else -> return
        }
        showNote(getString(why, lossText(stake)))
    }

    /**
     * What a calibration that was just saved ([events] bits) means; [rms] is
     * its error, in px for the camera, in mm for the laser.
     */
    private fun savedNote(events: Int, rms: Float): String {
        val camera = events and Ev.INTRINSICS_SAVED != 0
        val what = when {
            camera && rms.isNaN() -> getString(R.string.note_camera_saved)
            camera -> getString(R.string.note_camera_saved_rms, rms)
            rms.isNaN() -> getString(R.string.note_laser_saved)
            else -> getString(R.string.note_laser_saved_rms, rms)
        }
        return what
    }

    override fun onPhotoDue() {
        camera.captureStill()
    }

    /** A still is back (still thread): onto disk, then to the core to be posed and named. */
    private fun onStill(s: Still) {
        val file = photoDir?.let { File(it, "photos/.pending_${s.timestampNs}.jpg") } ?: return
        try {
            file.writeBytes(s.jpeg)
        } catch (e: IOException) {
            main.post { onStillFailed("photo not written: ${e.message}", false) }
            return
        }
        val arg = JSONObject().put("file", file.absolutePath).put("ts", s.timestampNs)
            .put("w", s.width).put("h", s.height)
        processor.command(Cmd.PHOTO_ADD, arg.toString())
    }

    /**
     * A still did not happen: the core backs off (and stops the photos after a
     * few); when none is possible at all the session carries on without photos.
     */
    private fun onStillFailed(msg: String, fatal: Boolean) {
        if (photoDir == null) return
        showNote(msg)
        if (fatal) {
            processor.command(Cmd.PHOTOS_OFF, msg) { renderPanel() }
            stillsUnavailable = true
            applyComponents(processor.results.latest())
        } else {
            processor.command(Cmd.PHOTO_FAILED, msg) { renderPanel() }
        }
    }

    override fun onMessages(json: String) {
        messages = runCatching { JSONObject(json) }.getOrDefault(messages)
        newBenchmark()?.let { onScanSizeMeasured(it) }
        renderPanel()
    }

    /**
     * Before the first calibration view, the size the session will be
     * locked at is chosen for the scan: the core times the board and laser
     * detectors at every size (`cmd::BENCHMARK`), the largest that reaches
     * [ScanSize.TARGET_FPS] is set, and the calibration starts on its first
     * frame. False when there is nothing to choose: a fixed resolution, or a
     * size already locked by what the session holds.
     */
    private fun chooseScanSize(): Boolean {
        if (scanSizing != null) return true
        val sizes = info?.analysisSizes?.filter { it !in refusedSizes }
        if (governor == null || frameSizeLocked || sizes.isNullOrEmpty()) return false
        scanSizing = ScanSizing.Measuring
        processor.command(Cmd.BENCHMARK, sizes.joinToString(",") { "${it.width}x${it.height}" }) { reply ->
            // refused: start at the size there is
            if (!reply.startsWith("timing")) startCalibration()
        }
        renderWizard()
        return true
    }

    /** The core's size benchmark, when a new one came while the size is being chosen. */
    private fun newBenchmark(): List<SizeTiming>? {
        val b = messages.optJSONObject("benchmark") ?: return null
        val serial = b.optInt("serial")
        if (serial <= benchmarkSerial) return null
        benchmarkSerial = serial
        if (scanSizing != ScanSizing.Measuring) return null
        val sizes = b.optJSONArray("sizes") ?: return emptyList()
        return (0 until sizes.length()).mapNotNull { i ->
            sizes.optJSONObject(i)?.let { SizeTiming(FrameSize(it.optInt("width"), it.optInt("height")), it.optDouble("ms")) }
        }
    }

    /** Set the size [timings] pick, and start the calibration on its first frame. */
    private fun onScanSizeMeasured(timings: List<SizeTiming>) {
        val sizes = info?.analysisSizes
        val g = governor
        val pick = sizes?.let { s -> ScanSize.pick(s.map { FrameSize(it.width, it.height) }, timings) }
        if (sizes == null || g == null || pick == null) {
            startCalibration()
            return
        }
        val target = sizes[pick]
        Log.i(TAG, "scan size ${target.width}x${target.height} from $timings")
        processor.handler.post { governor?.reset(pick, System.nanoTime()) }
        if (g.size == FrameSize(target.width, target.height)) {
            startCalibration()
        } else {
            scanSizing = ScanSizing.Switching(FrameSize(target.width, target.height))
            camera.setAnalysisSize(target)
        }
    }

    /** The scan's size is set: start the calibration. */
    private fun startCalibration() {
        scanSizing = null
        processor.command(Cmd.CALIB_START) { renderWizard() }
    }

    override fun onError(msg: String) {
        showNote(msg)
    }

    // ── preview overlays and the panel ───────────────────────────────────────

    private fun renderHud() {
        val r = processor.results.latest() ?: return
        val st = settings
        if (st?.debugOverlay == true) {
            val context = HudContext(
                fps = fps.fps,
                resolution = governor?.status,
                intrinsics = messages.optString("intrinsics", "?"),
                messages = coreMessages(),
            )
            DevAids.hudText(r, context)?.let { b.hud.text = it }
        }
        panel.renderBoardStatus(boardStatusOf(r))
        applyComponents(r)
        watchDarkBoard(r)
        panel.renderCoach(coach.update(st?.let { stallHint(r, it) }, SystemClock.elapsedRealtime()))

        // the core closed our session (board, camera or calibration changed, the laser plane re-fitted)
        val closedByCore = !finishing && r[H.PHOTO_STATE].toInt() == Photo.OFF && photoDir != null &&
            r[H.PHOTO_SERIAL].toInt() == photoSerial
        // every read of r is above: what follows can render, which takes a newer frame
        val newCalib = r.flag(H.CALIB_ACTIVE)
        val newPlane = r.flag(H.PLANE_ACTIVE)
        val newScan = r.flag(H.SCAN_ON)
        val stopReason = r[H.SCAN_STOP_REASON].toInt()
        if (closedByCore) {
            val dir = photoDir
            endPhotos()
            endedReason = stopReasonText(stopReason)
            // its files are kept: hand them to Download right away rather than at the next start
            dir?.let { exportClosed(it, endedReason) }
        }
        // a cloud dropped while paused ends no running scan, but its points are gone all the same
        val discarded = stopReason == ScanStop.SETUP_DISCARDED && stopReasonShown != ScanStop.SETUP_DISCARDED
        if (discarded) endedReason = stopReasonText(stopReason)
        stopReasonShown = stopReason
        if (!closedByCore && (scanOn && !newScan || discarded)) {
            // a setup change that leaves the session open could not write it (engine.rs end_scan)
            val unsaved = photoDir != null && (stopReason == ScanStop.SETUP_CHANGED || stopReason == ScanStop.BOARD_MOVED)
            (if (unsaved) getString(R.string.scan_stopped_not_saved) else stopReasonText(stopReason))?.let { showNote(it) }
        }
        if (newCalib != calibActive || newPlane != planeActive || newScan != scanOn) {
            calibActive = newCalib
            planeActive = newPlane
            scanOn = newScan
            // nothing to reach for in the top corner while walking around the object
            b.topActions.showIf(!scanOn)
        }
        renderPanel()
    }

    /** A calibration view was taken: a flash and a tick on the target, and a short buzz. */
    private fun confirmCapture() {
        b.overlay.captured(SystemClock.uptimeMillis())
        val effect = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) HapticFeedbackConstants.CONFIRM else HapticFeedbackConstants.VIRTUAL_KEY
        b.overlay.performHapticFeedback(effect)
    }

    /**
     * The guided laser and scan steps run the short exposure: a board found
     * before and lost under it for a second gets more exposure, step by
     * step up to the calibration's cap (`T-4-dark`, `T-5-dark`).
     */
    private fun watchDarkBoard(r: FrameResult) {
        val short = !expert && wizard.step in DARK_WATCHED_STEPS
        val found = r.flag(H.DETECTED)
        if (!short) {
            darkBoard.beforeShort(found)
        } else if (darkBoard.underShort(found, SystemClock.elapsedRealtime())) {
            camera.raiseForDarkBoard()
        }
    }

    /** The core's latest messages, for the debug overlay and expert mode. */
    private fun coreMessages(): List<String> =
        messages.keys().asSequence().mapNotNull { messages.opt(it) as? String }.filter { it.isNotEmpty() }.toList()

    private fun boardStatusOf(r: FrameResult): BoardStatus {
        val kind = BoardStatus.kindOf(r, readiness.boardConfirmed)
        val label = when (kind) {
            BoardStatus.Kind.FOUND -> R.string.board_status_found
            BoardStatus.Kind.MISMATCH -> R.string.board_status_mismatch
            BoardStatus.Kind.BLURRED -> R.string.board_status_blurred
            BoardStatus.Kind.NONE -> R.string.board_status_none
        }
        return BoardStatus(getString(label), kind)
    }

    /**
     * Why the running step makes no progress on the latest frame, in plain
     * words: the counters alone do not say that the board is out of view or
     * that the laser colour setting does not match the laser. Null while the
     * step is idle or progressing.
     */
    private fun stallHint(r: FrameResult, st: AppSettings): String? {
        val running = if (expert) {
            when (mode) {
                Tool.CAMERA -> calibActive
                Tool.LASER -> planeActive
                Tool.SCAN -> scanOn
                Tool.VIEW -> false
            }
        } else {
            // the guided steps show it where the matrix says (row coach_line): in the
            // Laser step also before Start, where the line in view is the check that
            // the laser is plugged in
            applied?.coachLine == true
        }
        if (!running) return null
        // the short exposure left a dim board too dark to find (T-4-dark, T-5-dark)
        if (!expert && darkBoard.dark && !r.flag(H.DETECTED)) return getString(R.string.stall_more_light)
        // while the camera calibration collects, its own panel says when the
        // board is lost, next to the pose it asks for: one message, not two
        if (mode == Tool.CAMERA && r[H.CALIB_STATE].toInt() == FrameResult.Calib.COLLECTING) return null
        // with a locked lens, a board out of sight is mostly a board out of
        // focus: the phone left the distance the focus was locked at
        // the board's own markers without a pose, or a view turning fast: motion blur
        if (BoardStatus.kindOf(r, readiness.boardConfirmed) == BoardStatus.Kind.BLURRED) return getString(R.string.calib_hold_still)
        if (!r.flag(H.DETECTED)) {
            return statusText.lockDistance(session.focusLock)?.let { getString(R.string.stall_no_board_at, it) }
                ?: getString(R.string.stall_no_board)
        }
        if (mode == Tool.CAMERA) return null
        // the board's shape is checked before Start (T-5-placed): the user holds still for it
        if (!expert && r[H.PLACE_CHECK].toInt() == FrameResult.Place.CHECKING) {
            return getString(R.string.place_checking, r[H.PLACE_VIEWS].toInt(), FrameResult.Place.VIEWS)
        }
        when (r[H.LASER_STATE].toInt()) {
            FrameResult.Laser.OFF -> return getString(R.string.stall_laser_off)
            FrameResult.Laser.NONE -> return getString(R.string.stall_no_laser, laserColorLabel(st.laserColor))
        }
        val gate = r[H.SCAN_GATE]
        if (mode == Tool.SCAN && !gate.isNaN() && gate.toInt() != FrameResult.Gate.KEPT) {
            return getString(R.string.stall_gate, FrameResult.Gate.label(gate.toInt()))
        }
        return null
    }

    /** The label Settings shows for a laser colour value. */
    private fun laserColorLabel(value: String): String {
        val i = resources.getStringArray(R.array.laser_color_values).indexOf(value)
        return resources.getStringArray(R.array.laser_color_labels).getOrElse(i) { value }
    }

    /** Settings › Debug overlay, also toggled by a long press on the board status. */
    private fun toggleDebugOverlay() {
        val on = settings?.debugOverlay != true
        prefs().edit().putBoolean(AppSettings.KEY_DEBUG_OVERLAY, on).apply()
        settings = AppSettings.load(this)
        applyInterface()
        showNote(getString(if (on) R.string.debug_overlay_on else R.string.debug_overlay_off), Snackbar.LENGTH_SHORT)
    }

    /**
     * [keepSession]: leaving Scan only pauses the scan and saves its cloud (the
     * guided flow comes back to the same session); otherwise the session ends.
     */
    private fun setMode(m: Tool, keepSession: Boolean = false) {
        // leaving a mode stops what it was doing
        when (mode) {
            Tool.CAMERA -> if (m != Tool.CAMERA && calibActive) processor.command(Cmd.CALIB_STOP)
            Tool.LASER -> if (m != Tool.LASER && planeActive) processor.command(Cmd.PLANE_STOP)
            Tool.SCAN -> if (m != Tool.SCAN) {
                if (scanOn) stopScan()
                if (!keepSession && photoDir != null) stopPhotos()
            }
            Tool.VIEW -> {}
        }
        mode = m
        coach.reset()
        renderPanel()
    }

    private fun laserEnabled() = prefs().getBoolean("laser_enabled", true)

    /**
     * Leaving expert mode stops what its tools started (`T-expert-leave`):
     * the calibration, the plane collection, a scan without a session, and
     * the photo session. The guided flow then sends its own step.
     */
    private fun stopExpertWork() {
        if (calibActive) processor.command(Cmd.CALIB_STOP)
        if (planeActive) processor.command(Cmd.PLANE_STOP)
        if (scanOn && photoDir == null) stopScan()
        if (photoDir != null) stopPhotos()
    }

    /** Guided steps or the expert mode toggle, and the debug overlay, as the settings say. */
    private fun applyInterface() {
        val e = expert
        if (shownExpert && !e) {
            stopExpertWork()
            wizard.resume(currentReadiness())
        }
        shownExpert = e
        b.expertTabs.showIf(e)
        b.hud.showIf(settings?.debugOverlay == true)
        if (e) expertMode?.select(mode)
        renderPanel()
    }

    /** The bottom panel: the guided step, or the expert mode's tools. */
    private fun renderPanel() {
        val tabs = expertMode?.takeIf { expert }
        if (tabs != null) {
            stepBack.isEnabled = false
            syncCoreStep(processor.results.latest(), null)
            panel.render(expertPanel(tabs))
        } else {
            renderWizard()
        }
    }

    /** A short note at the bottom of the screen, above the actions. */
    private fun showNote(text: String, duration: Int = Snackbar.LENGTH_LONG): Snackbar =
        Snackbar.make(b.root, text, duration)
            .setAnchorView(b.primaryAction)
            .setTextMaxLines(SNACKBAR_LINES)
            .also { it.show() }

    // ── expert mode ──────────────────────────────────────────────────────────

    private val expertActions = object : ExpertActions {
        override fun selectTool(tool: Tool) {
            if (expert) setMode(tool)
        }

        override fun toggleLaserDetection() {
            prefs().edit().putBoolean("laser_enabled", !laserEnabled()).apply()
            applySettingsLive()
            renderPanel()
        }

        override fun command(cmd: Cmd) = processor.command(cmd) { renderPanel() }

        override fun forcePlane() = processor.command(Cmd.PLANE_FORCE) { msg ->
            renderPanel()
            showNote(msg)
        }

        override fun toggleScan() = if (scanOn) stopScan { renderPanel() } else processor.command(Cmd.SCAN_START) { renderPanel() }

        override fun exportPly() = this@MainActivity.exportPly()

        override fun togglePhotos() = if (photoDir == null) startPhotos() else stopPhotos()

        override fun confirm(label: Int, question: Int, run: () -> Unit) {
            MaterialAlertDialogBuilder(this@MainActivity)
                .setTitle(label)
                .setMessage(question)
                .setPositiveButton(label) { _, _ -> run() }
                .setNegativeButton(android.R.string.cancel, null)
                .show()
        }

        override fun showHelp(text: String) = panel.showHelp(text)
    }

    private fun expertPanel(tabs: ExpertMode): PanelContent = tabs.content(
        ExpertScreen(
            mode = mode,
            frame = processor.results.latest(),
            details = listOfNotNull(statusText.motion(motion.state)) + coreMessages(),
            laserEnabled = laserEnabled(),
            planeActive = planeActive,
            scanOn = scanOn,
            photosOpen = photoDir != null,
        )
    )

    /** Write the cloud as a PLY into the app's files, then copy it to Download and offer it. */
    private fun exportPly() {
        val dir = File(getExternalFilesDir(null), "scans").apply { mkdirs() }
        val name = "scan_" + SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date()) + ".ply"
        val file = File(dir, name)
        processor.command(Cmd.EXPORT_PLY, file.absolutePath) { msg ->
            renderPanel()
            showNote(msg)
            if (msg.startsWith("exported")) shareScan(file)   // engine.rs export_ply
        }
    }

    // ── guided steps ─────────────────────────────────────────────────────────

    /** What the scanner holds now, from the settings, the camera and the frame [r]. */
    private fun factsOf(r: FrameResult): ScannerFacts {
        val st = settings
        val surface = r[H.SURFACE_STATE].toInt()
        return ScannerFacts(
            boardKey = st?.board?.key,
            focusLockable = info?.manualFocus,
            lockedFocus = st?.focusDiopters?.takeIf { st.manualFocus },
            calibrated = r.flag(H.K_OK),
            // an approximate shape does not block (workflow 4.3, Exit 2)
            shapeMeasured = surface == FrameResult.Surface.VERIFIED || surface == FrameResult.Surface.REPLACED ||
                surface == FrameResult.Surface.APPROXIMATE,
            gyroSettled = motion.settled,
            planeUsable = r.flag(H.PLANE_OK),
        )
    }

    private fun readinessOf(r: FrameResult): Readiness = session.readiness(factsOf(r))

    /**
     * The readiness now. Only a frame processed with the current settings
     * counts: one from before a settings change still shows what the change
     * just ended (a calibration at the old focus), so until the first new
     * frame the last readiness stands.
     */
    private fun currentReadiness(): Readiness = readinessFrom(processor.results.latest())

    /**
     * The readiness after frame [r], when it was processed with the current
     * settings. A caller that goes on reading [r] passes it here rather than
     * taking the latest frame again: that hands [r]'s buffer back to the
     * frame thread.
     */
    private fun readinessFrom(r: FrameResult?): Readiness {
        r?.takeIf { it.generation == processor.generation }?.let { readiness = readinessOf(it) }
        return readiness
    }

    private fun modeFor(s: Step) = when (s) {
        Step.CALIBRATE -> Tool.CAMERA
        Step.LASER -> Tool.LASER
        Step.SCAN -> Tool.SCAN
        Step.BOARD, Step.FOCUS, Step.DONE -> Tool.VIEW
    }

    private fun openStep(s: Step) {
        if (expert) return
        val rd = currentReadiness()
        if (!wizard.open(s, rd)) {
            showNote(getString(R.string.step_locked, getString(stepLabel(rd.firstOpen))), Snackbar.LENGTH_SHORT)
        }
        renderWizard()
    }

    private fun stepLabel(s: Step) = when (s) {
        Step.BOARD -> R.string.step_board
        Step.FOCUS -> R.string.step_focus
        Step.CALIBRATE -> R.string.step_calibrate
        Step.LASER -> R.string.step_laser
        Step.SCAN, Step.DONE -> R.string.step_scan
    }

    /** All steps with their state; a tap opens a finished step again, the first open one, or the focus. */
    private fun showSteps() {
        val rd = currentReadiness()
        val steps = GuidedPanels.STEPS
        val labels = steps.map { s ->
            val name = getString(stepLabel(s))
            when {
                s == wizard.step || wizard.step == Step.DONE && s == Step.SCAN -> getString(R.string.step_entry_current, name)
                rd.done(s) -> getString(R.string.step_entry_done, name)
                else -> getString(R.string.step_entry_todo, name)
            }
        }
        MaterialAlertDialogBuilder(this)
            .setTitle(R.string.steps_title)
            .setItems(labels.toTypedArray()) { _, i -> openStep(steps[i]) }
            .setNegativeButton(android.R.string.cancel, null)
            .show()
    }

    /**
     * Tell the core which step is on screen: what runs and what is drawn
     * follows it (docs/workflow.md, step × component matrix). Sent again
     * whenever a frame shows the core on another step.
     */
    private fun syncCoreStep(r: FrameResult?, step: Step?) {
        val code = step?.let { it.ordinal + 1 } ?: 0
        if (r != null && r[H.STEP].toInt() == code) return
        processor.command(Cmd.STEP, step?.name?.lowercase() ?: "expert")
    }

    /** The guided panel for the step the wizard is on. */
    private fun renderWizard() {
        if (expert) return
        val r = processor.results.latest()
        val rd = readinessFrom(r)
        val step = wizard.update(rd)
        syncCoreStep(r, step)
        if (step != recordedStep) {
            recordedStep = step
            AppStart.recordStep(prefs(), step)
        }
        DevAids.step(step.name)
        stepBack.isEnabled = step != Step.BOARD && step != Step.DONE
        copyGuard.isEnabled = step == Step.DONE && copying
        if (modeFor(step) != mode) {
            // setMode renders the panel itself, from a newer frame than r
            setMode(modeFor(step), keepSession = true)
            return
        }
        val st = settings ?: return
        val steps = GuidedPanels.STEPS
        panel.setStepPosition(steps.indexOf(if (step == Step.DONE) Step.SCAN else step), steps.size)
        panel.render(guidedPanels.content(guidedScreen(step, r, st, rd)))
    }

    private fun guidedScreen(step: Step, r: FrameResult?, st: AppSettings, rd: Readiness) = GuidedScreen(
        step = step,
        frame = r,
        settings = st,
        readiness = rd,
        lens = LensState(
            diopters = camera.focusDiopters,
            // held: stationary at the held value (T-2-settled); else autofocus settled
            settled = if (camera.heldDiopters != null) camera.lensSettled else camera.focusSettled,
            // what the camera's request holds, not what the settings ask for
            locked = camera.heldDiopters != null,
            lockable = info?.manualFocus != false,
        ),
        focusLock = session.focusLock,
        lockToKeep = r?.let { session.offersLockToKeep(factsOf(it)) } == true,
        motion = motion.state,
        planeActive = planeActive,
        scanOn = scanOn,
        sessionOpen = photoDir != null,
        finishing = finishing,
        // engine.rs save_error: the session's cloud could not be written, its points are still in memory
        saveError = saveError(),
        endedReason = endedReason,
        // engine.rs: a calibration the core ended by itself (the setup changed under it)
        calibStopped = messages.optString("calib", "").takeIf { it.startsWith("camera calibration stopped") },
        choosingSize = scanSizing != null,
        restarted = restarted,
        result = SavedResult(copyNote, copyDetail, copied?.scanUri),
    )

    private val guidedActions = object : GuidedActions {
        override fun openStep(step: Step) = this@MainActivity.openStep(step)

        override fun confirmBoard() {
            val st = settings ?: return
            session.confirmBoard(st.board.key)
            restarted = false
            wizard.completed(currentReadiness())
            renderWizard()
        }

        override fun chooseBoard() = this@MainActivity.chooseBoard()

        override fun lockFocus(diopters: Float) = this@MainActivity.lockFocus(diopters)

        override fun keepFocusLock() {
            val st = settings ?: return
            session.confirmFocus(FocusLock(st.focusDiopters, heightNow()))
            wizard.completed(currentReadiness())
            renderWizard()
        }

        override fun unlockFocus() = confirmLoss(
            atStake(), R.string.confirm_focus_auto_title, R.string.confirm_focus_auto_body, R.string.act_focus_auto,
        ) { this@MainActivity.unlockFocus() }

        override fun calibration(cmd: Cmd) {
            if (cmd == Cmd.CALIB_START && chooseScanSize()) return
            processor.command(cmd) { renderWizard() }
        }

        override fun togglePlane() {
            if (planeActive) {
                processor.command(Cmd.PLANE_STOP) { renderWizard() }
            } else {
                processor.command(Cmd.PLANE_START) { msg ->
                    renderWizard()
                    // engine.rs PLANE_START: anything else is a refusal, and says what to do first
                    if (!msg.startsWith("laser lines")) showNote(msg)
                }
            }
        }

        // a refused fit says why; a saved one moves the steps on
        override fun forcePlane() = processor.command(Cmd.PLANE_FORCE) { msg -> if (!msg.startsWith("SAVED")) showNote(msg) }

        override fun toggleScan() = this@MainActivity.toggleScan()

        override fun finishScan() = this@MainActivity.finishScan()

        override fun discardScan() = this@MainActivity.discardScan()

        override fun snapPhoto() = processor.command(Cmd.PHOTO_SNAP)

        override fun newScan() = this@MainActivity.newScan()

        override fun sharePly(uri: Uri) = this@MainActivity.sharePly(uri)

        override fun next() {
            wizard.completed(currentReadiness())
            renderWizard()
        }
    }

    /** How high above the board the phone is now (mm), when the board is in view. */
    private fun heightNow(): Float? = processor.results.latest()?.let { statusText.heightMm(it) }

    private fun prefs() = PreferenceManager.getDefaultSharedPreferences(this)

    private fun chooseBoard() {
        val presets = AppSettings.BOARD_PRESETS
        val labels = presets.map { it.label } + getString(R.string.board_other)
        MaterialAlertDialogBuilder(this)
            .setTitle(R.string.board_pick)
            .setItems(labels.toTypedArray()) { _, i ->
                if (i < presets.size) {
                    val board = presets[i].board
                    // the same board again drops nothing; another one drops what was measured on this one
                    val stake = if (board == settings?.board) AtStake.NOTHING else atStake()
                    confirmLoss(stake, R.string.confirm_board_title, R.string.confirm_board_body, R.string.act_board_switch) {
                        AppSettings.saveBoard(this, board)
                        applySettingsLive()
                        renderWizard()
                    }
                } else {
                    startActivity(Intent(this, SettingsActivity::class.java))
                }
            }
            .show()
    }

    /**
     * Lock the lens at [diopters], where autofocus brought it. A lock at
     * another value than the one held asks first when anything was measured
     * at the old one (`T-2-lock-replaces`).
     */
    private fun lockFocus(diopters: Float) {
        // the Settings slider holds tenths up to 10 D; the lens may stop sooner
        val closest = ((info?.maxDiopters ?: 10f) * 10).toInt().coerceIn(0, 100)
        val tenths = (diopters * 10).roundToInt().coerceIn(0, closest)
        val st = settings
        val replaces = st != null && st.manualFocus && (st.focusDiopters * 10).roundToInt() != tenths
        val stake = if (replaces) atStake() else AtStake.NOTHING
        confirmLoss(stake, R.string.confirm_focus_lock_title, R.string.confirm_focus_lock_body, R.string.act_focus_lock) {
            lockFocusAt(tenths)
        }
    }

    private fun lockFocusAt(tenths: Int) {
        prefs().edit()
            .putBoolean(AppStart.KEY_MANUAL_FOCUS, true)
            .putInt("focus_tenths", tenths)
            .apply()
        applySettingsLive()
        session.confirmFocus(FocusLock(tenths / 10f, heightNow()))
        wizard.completed(currentReadiness())
        renderWizard()
    }

    private fun unlockFocus() {
        prefs().edit().putBoolean(AppStart.KEY_MANUAL_FOCUS, false).apply()
        applySettingsLive()
    }

    private fun stopScan(done: (String) -> Unit = {}) = processor.command(Cmd.SCAN_STOP, done = done)

    /**
     * Why the core ended the scan by itself ([reason], a `scan_stop` value),
     * or the user keeps sweeping for nothing. Stops this side asked for
     * (pause, finish, discard, leaving the app) have no reason and need no note.
     */
    private fun stopReasonText(reason: Int): String? = when (reason) {
        ScanStop.CLOUD_FULL -> getString(R.string.scan_stopped_full)
        ScanStop.BOARD_MOVED -> getString(R.string.scan_stopped_board_moved)
        ScanStop.LASER_MOVED -> getString(R.string.scan_stopped_laser_moved)
        ScanStop.SETUP_CHANGED -> getString(R.string.scan_stopped_setup_changed)
        ScanStop.SETUP_DISCARDED -> getString(R.string.scan_stopped_setup_discarded)
        else -> null
    }

    /** Start (a new session for the first start), pause or resume the scan. */
    private fun toggleScan() {
        if (scanOn) {
            stopScan()
            return
        }
        if (photoDir != null) {
            processor.command(Cmd.SCAN_START, done = ::noteRefusedScan)
            return
        }
        val inf = info ?: return
        // a fresh session starts from an empty cloud, unless it holds points no
        // session saved; the scan runs only once the session is there
        startPhotos(settings?.photos?.withScan == true && inf.stillSizes.isNotEmpty(), fresh = true) {
            processor.command(Cmd.SCAN_START, done = ::noteRefusedScan)
        }
    }

    /** engine.rs SCAN_START: anything but "scanning…" is a refusal that says what to do first. */
    private fun noteRefusedScan(msg: String) {
        if (!msg.startsWith("scanning")) showNote(msg)
    }

    /**
     * Close the session (the core stops the scan and writes its clouds) and
     * copy it to Download. When the core cannot write the scan (a full disk)
     * the session stays open with its points and the Scan step says why, so
     * Finish can be pressed again once there is room.
     */
    private fun finishScan() {
        val dir = photoDir ?: return
        if (finishing) return
        finishing = true
        renderPanel()
        processor.command(Cmd.PHOTOS_STOP) { msg ->
            finishing = false
            if (photoDir != dir) return@command
            // engine.rs close_photos: the core closed the session itself a moment
            // before; the next frame reports why and hands its files to Download
            if (msg == "photos are off") {
                renderPanel()
                return@command
            }
            if (msg == FrameProcessor.CORE_DOWN) {
                showNote(msg)
                renderPanel()
                return@command
            }
            saveError()?.let { why ->
                // the guided Scan step says it in its notice; expert mode has none
                if (expert) showNote(getString(R.string.scan_not_saved_notice, why))
                renderPanel()
                return@command
            }
            endPhotos()
            copied = null
            exporting = dir
            copyNote = getString(R.string.done_saving)
            copyDetail = null
            exportSession(dir)
            // expert mode has no Saved step: the copy reports in a note instead
            if (expert) showNote(copyNote) else {
                wizard.finished()
                renderWizard()
            }
        }
    }

    /**
     * The camera device failed (a HAL or service error): like a camera taken
     * by another app, the note stays and the camera reopens once it is available.
     */
    private fun onCameraError(msg: String) {
        if (!cameraStarted) return
        pauseWork()
        closeCamera()
        cameraLost = true
        cameraNote = showNote(getString(R.string.camera_failed, msg), Snackbar.LENGTH_INDEFINITE)
    }

    /** No more frames: a live hint would stay frozen on the last one. */
    private fun closeCamera() {
        camera.close()
        // a Start that waited for the scan's size is not carried over a closed camera
        scanSizing = null
        // no frames, no gyro: both come back with the step's components on the next open
        gyro.stop()
        applied = null
        cameraStarted = false
        coach.reset()
        panel.renderCoach(null)
    }

    /** Another app took the camera: say so, and reopen it once it is free again. */
    private fun onCameraLost() {
        if (!cameraStarted) return
        pauseWork()
        closeCamera()
        cameraLost = true
        cameraNote = showNote(getString(R.string.camera_lost), Snackbar.LENGTH_INDEFINITE)
    }

    /** Why nothing works without the camera, and the way to grant it in Settings. */
    private fun explainCameraDenied() {
        cameraNote = showNote(getString(R.string.need_camera), Snackbar.LENGTH_INDEFINITE)
        if (cameraDeniedDialog?.isShowing == true) return
        cameraDeniedDialog = MaterialAlertDialogBuilder(this)
            .setTitle(R.string.camera_denied_title)
            .setMessage(R.string.camera_denied_body)
            .setPositiveButton(R.string.act_open_settings) { _, _ ->
                startActivity(Intent(Settings.ACTION_APPLICATION_DETAILS_SETTINGS, Uri.fromParts("package", packageName, null)))
            }
            .setNegativeButton(R.string.act_ask_again) { _, _ -> askCamera.launch(Manifest.permission.CAMERA) }
            .show()
    }

    /** Back during a scan: finish it, discard it, or stay. */
    private fun confirmLeaveScan() {
        MaterialAlertDialogBuilder(this)
            .setTitle(R.string.leave_scan_title)
            .setMessage(R.string.leave_scan_body)
            .setPositiveButton(R.string.act_finish) { _, _ -> finishScan() }
            .setNeutralButton(R.string.act_discard) { _, _ -> discardScan() }
            .setNegativeButton(R.string.act_keep_scanning, null)
            .show()
    }

    private fun discardScan() {
        // the scan is being written: discarding now would delete what Finish saves
        if (finishing) return
        MaterialAlertDialogBuilder(this)
            .setTitle(R.string.discard_title)
            .setMessage(R.string.discard_body)
            .setPositiveButton(R.string.act_discard) { _, _ ->
                val dir = photoDir
                // cleared first, so closing the session writes no cloud just to delete it
                processor.command(Cmd.CLOUD_CLEAR)
                processor.command(Cmd.PHOTOS_STOP) { dir?.let { Thread { it.deleteRecursively() }.start() } }
                endPhotos()
                renderWizard()
            }
            .setNegativeButton(android.R.string.cancel, null)
            .show()
    }

    private fun newScan() {
        processor.command(Cmd.CLOUD_CLEAR)
        endedReason = null
        copied = null
        wizard.newScan(currentReadiness())
    }

    private fun exportSession(dir: File) {
        copying = true
        Thread { copyToDownloads(dir) }.start()
    }

    /** The copy of [exportSession], on its own thread; leaving by Home does not stop it (`T-6-back`). */
    private fun copyToDownloads(dir: File) {
        val res = runCatching { SessionExport.copyToDownloads(this, dir) }
        runOnUiThread {
            // a later Finish owns the Saved step now
            if (isFinishing || isDestroyed || exporting != dir) return@runOnUiThread
            copying = false
            copyGuard.isEnabled = false
            // Back was pressed while it ran: it leaves now that the scan is in Download, or could not be copied
            if (leaveAfterCopy) {
                finish()
                return@runOnUiThread
            }
            copied = res.getOrNull()
            copyDetail = res.getOrNull()?.let { contentsText(it) }
            copyNote = res.fold(
                { getString(R.string.done_saved, it.relativeDir) },
                // the core leaves no session behind when nothing was captured
                { if (dir.exists()) getString(R.string.done_failed, it.message, dir.absolutePath) else getString(R.string.done_empty) },
            )
            // the user may have left the Saved step already (New scan): the result must still be seen
            if (expert || wizard.step != Step.DONE) showNote(copyNote) else renderWizard()
        }
    }

    /** What a copied session holds, in the user's words: "Point cloud and 12 photos (17 files)". */
    private fun contentsText(c: SessionExport.Copied): String {
        val cloud = SessionExport.SCAN_PLY in c.names || "laser.ply" in c.names
        val photos = if (c.photos > 0) resources.getQuantityString(R.plurals.photos, c.photos, c.photos) else null
        val what = when {
            cloud && photos != null -> getString(R.string.done_cloud_and, photos)
            cloud -> getString(R.string.done_cloud)
            photos != null -> photos.replaceFirstChar { it.uppercase() }
            else -> getString(R.string.done_data)
        }
        return getString(R.string.done_contents, what, c.files)
    }

    /** The core closed the session mid-scan; its files go to Download now, with a note. */
    private fun exportClosed(dir: File, reason: String?) = Thread {
        if (!dir.exists()) return@Thread
        val res = runCatching { SessionExport.copyToDownloads(this, dir) }
        runOnUiThread {
            if (isFinishing || isDestroyed) return@runOnUiThread
            // the core's own account is for expert mode; the note says it plainly
            val detail = if (expert) messages.optString("photos", "") else ""
            val note = res.fold({ getString(R.string.closed_saved, it.relativeDir) }, { getString(R.string.closed_kept, dir.name) })
            showNote(listOfNotNull(reason, note, detail.ifEmpty { null }).joinToString("\n"))
        }
    }.start()

    /** Sessions that never reached Download (the app was killed, or a scan from before): copy them on a yes. */
    private fun offerPending() {
        if (pendingOffered) return
        pendingOffered = true
        val root = File(getExternalFilesDir(null), "sessions")
        val open = photoDir
        Thread {
            val pending = SessionExport.pending(root, open)
            if (pending.isEmpty()) return@Thread
            val latest = pending.last()
            runOnUiThread {
                if (isFinishing || isDestroyed) return@runOnUiThread
                MaterialAlertDialogBuilder(this)
                    .setTitle(R.string.pending_title)
                    .setMessage(
                        resources.getQuantityString(
                            R.plurals.pending_body, pending.size, pending.size, latest.name,
                            resources.getQuantityString(R.plurals.photos, SessionExport.photoCount(latest), SessionExport.photoCount(latest)),
                        )
                    )
                    .setPositiveButton(R.string.act_save_now) { _, _ -> copyPending(pending) }
                    .setNegativeButton(R.string.act_later, null)
                    .show()
            }
        }.start()
    }

    private fun copyPending(dirs: List<File>) = Thread {
        val ok = dirs.count { runCatching { SessionExport.copyToDownloads(this, it) }.onFailure { e -> Log.w(TAG, "copy ${it.name}", e) }.isSuccess }
        runOnUiThread { showNote(resources.getQuantityString(R.plurals.pending_saved, ok, ok)) }
    }.start()

    private fun sharePly(uri: Uri) {
        val send = Intent(Intent.ACTION_SEND)
            .setType(PLY_MIME)
            .putExtra(Intent.EXTRA_STREAM, uri)
            .addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
        startActivity(Intent.createChooser(send, getString(R.string.share_scan)))
    }

    // ── export and photo sessions ────────────────────────────────────────────

    /**
     * Copy an exported scan to Download/EasyScanner (our own MediaStore entry needs no
     * storage permission) and offer it to other apps; the original stays in the app's files.
     */
    private fun shareScan(file: File) = Thread {
        val values = ContentValues().apply {
            put(MediaStore.Downloads.DISPLAY_NAME, file.name)
            put(MediaStore.Downloads.MIME_TYPE, PLY_MIME)
            put(MediaStore.Downloads.RELATIVE_PATH, Environment.DIRECTORY_DOWNLOADS + "/" + SessionExport.DOWNLOADS_DIR)
            put(MediaStore.Downloads.IS_PENDING, 1)
        }
        var uri: Uri? = null
        try {
            uri = contentResolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values)
                ?: throw IOException("MediaStore refused the entry")
            contentResolver.openOutputStream(uri)!!.use { out -> file.inputStream().use { it.copyTo(out) } }
            contentResolver.update(uri, ContentValues().apply { put(MediaStore.Downloads.IS_PENDING, 0) }, null, null)
        } catch (e: Exception) {
            Log.w(TAG, "copy to Downloads failed", e)
            uri?.let { runCatching { contentResolver.delete(it, null, null) } }
            uri = null
        }
        runOnUiThread {
            if (isFinishing || isDestroyed) return@runOnUiThread
            if (uri == null) {
                showNote(getString(R.string.scan_copy_failed))
                return@runOnUiThread
            }
            showNote(getString(R.string.scan_saved, "${SessionExport.DOWNLOADS_DIR}/${file.name}"))
            sharePly(uri)
        }
    }.start()

    /**
     * Open a photo session (orbiter-native's layout) under the app's files and,
     * with [photos], add the still stream to the camera; without, the session
     * only keeps the scan. [fresh]: a new scan (see `engine.rs` PhotosStartArg);
     * [onOpen] runs once the core has opened it.
     */
    private fun startPhotos(photos: Boolean = true, fresh: Boolean = false, onOpen: () -> Unit = {}) {
        val inf = info ?: return
        if (photos && inf.stillSizes.isEmpty()) {
            onError(getString(R.string.photos_unavailable))
            return
        }
        val now = Date()
        val id = SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(now)
        val utc = SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US)
            .apply { timeZone = TimeZone.getTimeZone("UTC") }.format(now)
        val root = File(getExternalFilesDir(null), "sessions")
        // the core refuses an existing directory: a second start within the same second gets a suffix
        val dir = generateSequence(1) { it + 1 }.map { File(root, if (it == 1) id else "$id-$it") }.first { !it.exists() }
        photoDir = dir
        ScanLibrary.inUse = dir
        endedReason = null
        val serial = ++photoSerial
        sessionPhotos = photos
        stillsUnavailable = false
        val arg = JSONObject().put("dir", dir.absolutePath).put("session_id", dir.name)
            .put("started_utc", utc).put("serial", serial).put("photos", photos).put("fresh", fresh)
        processor.command(Cmd.PHOTOS_START, arg.toString()) { msg ->
            renderPanel()
            // engine.rs open_photos: anything else is a refusal
            if (msg.startsWith("photos on")) {
                if (photoSerial == serial && photoDir != null) onOpen()
            } else if (photoSerial == serial && photoDir != null) {
                showNote(msg)
                endPhotos()
            }
        }
        renderPanel()
    }

    /** Expert mode's end of a session: like [finishScan], a session whose cloud cannot be written stays open. */
    private fun stopPhotos() {
        val dir = photoDir ?: return
        if (finishing) return
        finishing = true
        processor.command(Cmd.PHOTOS_STOP) { msg ->
            finishing = false
            if (photoDir == dir) {
                val why = saveError()
                if (why == null) endPhotos()
                showNote(why?.let { getString(R.string.scan_not_saved_notice, it) } ?: msg)
            }
            renderPanel()
        }
        renderPanel()
    }

    /** engine.rs `save_error`: why the open session's cloud could not be written, null when it was. */
    private fun saveError(): String? = if (messages.isNull("save_error")) null else messages.optString("save_error")

    /** Forget the session on this side and give the camera its still stream back. */
    private fun endPhotos() {
        photoDir = null
        ScanLibrary.inUse = null
        sessionPhotos = false
        applyComponents(processor.results.latest())
        renderPanel()
    }

    /** Delivered frame rate from sensor timestamps (smoothed). */
    private class FpsMeter {
        @Volatile var fps = 0.0
            private set
        private var last = 0L

        fun tick(ts: Long) {
            if (last != 0L && ts > last) {
                val inst = 1e9 / (ts - last)
                fps = if (fps == 0.0) inst else fps * 0.9 + inst * 0.1
            }
            last = ts
        }
    }

    private companion object {
        const val TAG = "EasyScanner"
        const val HUD_PERIOD_MS = 100L
        /** No registered PLY type; a generic one keeps MediaStore from renaming the file. */
        const val PLY_MIME = "application/octet-stream"
        const val SNACKBAR_LINES = 4
        /** Where the board confirmation was kept before it became per app start. */
        const val LEGACY_BOARD_CONFIRMED = "board_confirmed"
        /** The steps that run the short exposure (section 9, `exposure`). */
        val DARK_WATCHED_STEPS = setOf(Step.LASER, Step.SCAN)
    }
}

/** Where choosing the scan's frame size stands (`MainActivity.chooseScanSize`). */
private sealed interface ScanSizing {
    /** The core times the detectors. */
    data object Measuring : ScanSizing

    /** The camera switches to [size]; its first frame starts the calibration. */
    data class Switching(val size: FrameSize) : ScanSizing
}
