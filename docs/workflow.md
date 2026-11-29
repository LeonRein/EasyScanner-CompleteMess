# The scanning workflow

This document specifies how the EasyScanner app takes a user from opening the
app to a saved scan:

- the steps and their order;
- what is known and unknown at each step;
- what the user does;
- which components run, what is drawn and shown, and what is stored;
- how each step ends;
- every transition and exception.

It is the single source of truth for the guided flow (`Wizard`,
`SessionProgress`, `GuidedPanels`, `MainActivity`), the camera control
(`CameraController`, `ResolutionGovernor`) and the core (`engine.rs`,
`workflow.rs`). Tests are derived from it (section 10). Where the code and this
document disagree, one of them is a bug.

Every rule has an id (`P…` principle, `T-…` transition or exception, `I-…` invalidation,
`L-…` lifecycle). A test names the id it checks.

**Build variants (`P12`).** Every development aid exists only in the debug
build: *Record sessions* (`recording.jsonl`, `calibration.jsonl`, raw frame
dumps), the debug HUD, and any other recording or diagnostic mode. The
release build has none of them: no setting, no menu entry, no code path that
writes them. Where this document says *with Record sessions*, the cell is OFF
in the release build.

Expert mode (the tabs Viewfinder / Camera / Laser / Scan) is a development
tool and, like every development aid, exists only in the debug build (`P12`).
It is specified only where it touches the guided flow (section 8). In the
release build every rule that names expert mode does not apply.

## 1. Physical facts the flow is built on

1. **The intrinsics depend on the focus.** Focus breathing changes the focal
   length by about 0.3 % per 0.5 D on the Pixel 10 Pro. A camera calibration
   holds only at the lens position it was taken at. So does a laser plane
   fitted through it.
2. **The scan distance is set by the object.** The user holds the phone just
   far enough away that the object fits fully into the picture. The focus is
   locked there, and every later step happens at about that distance.
3. **After the focus lock the whole board is never sharp at once.** At scan
   distance only part of the board is in the picture or within the depth of
   field. Every step after the lock works with ChArUco partial views. No step
   may require the whole board in view, or a different distance.
4. **The board is not flat and lies differently every time.** Every user
   prints their own board. Its shape belongs to one placement on the table: it
   is measured anew in every session and re-measured when the board moves.
5. **The gyro needs a calibration per run.** Its clock offset and mount are
   estimated from board poses while the phone turns.
6. **The laser is fixed in its holder, but the holder can be bumped.** Its plane
   is expressed in the camera frame of one camera calibration.
7. **The laser is powered over USB-C from the phone.** The app cannot switch it
   or tell whether it is plugged in. That changes only once the ESP32 link is
   used. Until then the app only sees whether a laser line is in the picture.
8. **The rolling shutter shears a moving picture.** Rows are exposed one after
   the other (about 20 ms per frame). Hand motion therefore bends straight
   lines and moves corners by up to a few pixels.

## 2. Principles

- **P1 – Only this session counts.** A guided step is done only through the
  user's action in the current app process. Nothing saved by an earlier
  process finishes a step by itself.
- **P2 – The camera starts on continuous autofocus.** Every app start opens the
  camera in `CONTROL_AF_MODE_CONTINUOUS_VIDEO`, whatever lock an earlier
  process left in the settings. Only the user locks the lens, in step 2.
- **P3 – The user is never stuck.** Every state has an action on screen that
  leads forward, or to the step that blocks progress. The Focus step can
  always be opened, because a wrong focus can make the board undetectable in
  any other step.
- **P4 – Exactly the events of section 6 invalidate a result.** The flow then
  moves back to the first step that is no longer done. No other event moves it
  back, and none of these events may be missed.
- **P5 – What the result depends on is visible without the debug overlay.**
  This covers: board found / wrong board, focus locked or not, calibration
  progress and result, board shape, gyro and rolling-shutter correction, laser
  line seen, laser plane, scan gate, and why a scan stopped.
- **P6 – The essential lines are visible without scrolling.** This holds on a
  Pixel 10 Pro and on a 360 × 640 dp phone. The essential lines are the title,
  the one-sentence instruction, the live status (progress, focus state,
  warnings) and the primary action. Longer explanations belong in Help.
- **P7 – No number the app has not measured.** No distance shown comes from the
  lens focus value. Distances come from the board pose.
- **P8 – Nothing runs without a purpose in the current step.** A component runs,
  and a layer is drawn, only where section 9 says so. The app tells the core
  its step (`Cmd.STEP`). One table in the core (`workflow.rs`) decides from
  the step what runs and what is drawn, and the app draws its own overlays
  from the same step. Settings from expert mode (laser detection, the `draw.*`
  layer switches, the debug HUD aside) never switch a component on or off, or
  a layer on or off, in the guided flow.
- **P9 – One message at a time, held steady.** A step shows at most one notice.
  Every notice and every live hint is debounced: it appears after 0.6 s,
  stays at least 2.5 s, and goes 0.8 s after its cause. A rule may give its own
  delay for one hint; that delay then replaces the 0.6 s, and the rest still
  holds. A frame without the board changes nothing on screen.
- **P10 – Nothing the user did is dropped without asking.** An action that
  would throw away collected calibration views, a calibration, laser lines, a
  plane or an open scan asks first and names what is lost. Events the user
  did not cause (section 6) drop it with a notice that names what was lost and
  why. Nothing is ever dropped silently.
- **P11 – A corner is used only where it is sure.** A ChArUco corner counts
  only when both neighbouring markers are fully detected. A corner at the edge
  of the object, with a marker partly hidden, is dropped, in every step.

## 3. Steps and sub-states

| Step id | Sub-state | Defined by | Purpose |
|---|---|---|---|
| BOARD | – | | Confirm which printed board lies on the table |
| FOCUS | – | | Lock the lens at the scan distance |
| CALIBRATE | `idle` | not started, paused, failed (four rounds, K out of its gates, *Start over* shown), or done (opened again) | Camera intrinsics, board shape and gyro in one pass |
| | `collecting` | `CALIB_STATE` = COLLECTING; also while re-measuring the board with K held fixed (`T-3-remeasure`) | |
| | `solving` | `CALIB_STATE` = SOLVING; for a re-measure, a shape-only solve | |
| LASER | `idle` | `PLANE_ACTIVE` = 0 | Fit the laser plane |
| | `collecting` | `PLANE_ACTIVE` = 1 | |
| SCAN | `place` | no scan session open | Place the object, scan, finish |
| | `running` | `SCAN_ON` = 1 | |
| | `paused` | session open, `SCAN_ON` = 0 (by the user or by a stop reason) | |
| SAVED | – | | The result, with Share and New scan |

CALIBRATE has no phase after the solve. Camera, board shape and gyro finish
together, under one progress (4.3). When the solve is accepted, the step is
done.

The step on screen is the first step that is not done (`Readiness.firstOpen`),
unless the user opened an earlier step to redo it (section 5).

The app sends `Cmd.STEP` with the step id whenever the step on screen changes.
It sends it again when a frame reports another step (`h::STEP`). That covers a
core restart and a missed command. The sub-state is never sent: the core knows
it from its own flags.

## 4. The steps

Each step lists, in order:

- **Entry:** what is known and what is not.
- **User:** what the user does.
- **Runs:** the column of section 9 that applies.
- **Screen:** title, instruction, status, notice, actions.
- **Stores:** what the step stores.
- **Exit:** when the step is done.
- **Rules:** its transitions and exceptions.

### 4.1 BOARD

- **Entry:** the board in the settings (a preset or custom), possibly from an
  earlier process. The lens is on continuous autofocus (P2). It is unknown
  whether that board is the one on the table.
- **User:** lays the board on the table and points the phone at it. Checks
  that the drawn grid lies on the printed squares, and picks another board if
  it does not.
- **Runs:** column BOARD. The board detector runs. The grid and outline are
  drawn. No laser, no gyro, nothing collected.
- **Screen:**
  - Title *Check the board*, step *1 of 5*.
  - Instruction: point the phone at the board; the drawn grid must lie on the
    printed squares.
  - Status: the board's name, then *✓ Board in view* or *○ No board in view*.
    The second line gives way to a notice.
  - Notice, at most one, in this order of precedence: wrong board (markers
    seen that do not fit), a larger print than configured, a focus lock
    blurring the board, too little of the board in view.
  - Primary action: *Board is right*. It is enabled only while the configured
    board is detected with at least `MIN_BOARD_CORNERS` corners, and no notice
    other than none applies.
  - Secondary action: *Other board*. When the focus lock blurs the board, it is
    *Open the Focus step* instead.
- **Stores:** the confirmation in `SessionProgress`, for this process only. The
  board choice goes to the settings.
- **Exit:** *Board is right* tapped (`T-1-confirm`).
- **Rules:**
  - `T-1-confirm`: tapping *Board is right* goes to FOCUS (or to the first open
    step).
  - `T-1-not-found`: no board → *○ No board in view*, primary disabled. The
    autofocus makes a close view sharp.
  - `T-1-wrong-board`: ≥ `MISMATCH_MARKERS` markers without a board → notice
    *Markers seen, but they do not fit this board*, primary disabled.
  - `T-1-larger`: markers off the board (≥ `FOREIGN_MARKERS`) → notice to pick
    the larger board, primary disabled.
  - `T-1-blurred-by-lock`: no board while the lens is locked → notice and
    *Open the Focus step* (P3).
  - `T-1-too-little`: board found with fewer than `MIN_BOARD_CORNERS`
    corners → notice to show more of it, primary disabled.
  - `T-1-other-board`: *Other board* opens the presets. Picking another
    board asks first when anything of section 6 depends on the board in this
    session (calibration views, a calibration, lines, a plane, an open scan),
    and names it (P10). The focus lock does not depend on the board: it
    belongs to the object distance and stays. A changed board triggers
    `I-board-changed`.

### 4.2 FOCUS

- **Entry:** the board is known. The lens is on continuous autofocus, unless
  the user locked it earlier in this process. The scan distance and the lens
  position are unknown.
- **User:** keeps the board empty, and holds the phone just far enough away
  that the object will fit fully into the picture. Waits until the picture is
  sharp, then taps *Lock focus*.
- **Runs:** column FOCUS. As BOARD, without the grid. The scan volume is drawn
  on the board, so the user sees whether the object will fit at this
  distance.
- **Screen:**
  - Title *Lock the focus*, step *2 of 5*.
  - Instruction.
  - Status: one line that is always visible, reading *Focusing…*, *Sharp* or
    *Locked, n cm above the board*. The distance comes from the board pose
    (P7); without the board it is left out.
  - Primary action: *Lock focus*. Once locked, *Next* (`T-2-next`).
  - Secondary action, once locked: *Autofocus*.
- **Stores:** the lock (diopters and the pose height) in `SessionProgress`. The
  lens value goes to the settings, so a pause and resume re-applies it (`L-resume`).
- **Exit:** the lens is locked by the user in this process, and the camera runs
  `CONTROL_AF_MODE_OFF` at that value. A camera without manual focus is done
  without action (`T-2-fixed`).
- **Rules:**
  - `T-2-lock`: *Lock focus* is enabled as soon as the lens reports a focus
    distance, even if the AF never reports *settled* on a flat board.
  - `T-2-lock-replaces`: locking at another value asks first when anything
    measured at the old lock exists in this session: calibration views, a
    calibration, lines, a plane, an open scan. The question names what is
    lost (P10, `I-focus-changed`).
  - `T-2-unlock`: *Autofocus* asks first under the same condition. With
    nothing measured at the lock it unlocks directly.
  - `T-2-settled`: the lens counts as locked only once it reports
    `LENS_STATE` stationary, with `LENS_FOCUS_DISTANCE` within 0.05 D of
    the locked value (the reported value is quantised). Until then the status reads
    *Locking…* and step 3 takes no view.
  - `T-2-lock-from-settings`: a lock left in the settings by an earlier
    process is not applied (P2). A lock set in this process in Settings or
    expert mode is offered as *Keep this lock*, and counts only when the user
    taps it.
  - `T-2-reachable`: the step list opens FOCUS from every step (P3).
  - `T-2-fixed`: on a camera without manual focus the step shows *fixed focus*
    and *Next*.
  - `T-2-next`: *Next* goes to the first open step.

### 4.3 CALIBRATE (camera, board shape, gyro in one pass)

- **Entry:** the board and the locked focus are known. Unknown: the intrinsics
  at this focus, the board's shape in this placement, and the gyro's clock
  offset and mount.
- **User:** taps *Start*, then follows one target pose after the other. Each
  pose is drawn in the picture:
  - a blue square on the board, to be brought into a fixed circle in the
    middle of the picture; the circle's size is the distance;
  - a level with a ball for the phone's tilt, and a ring where the ball must
    go.
  When the square and the ball sit in their rings, both turn green. A ring
  around the circle then fills while the phone is held still (0.4 s), and the
  view is taken with a flash, a tick and a short vibration. The next pose
  appears only after that.
- **Runs:** columns CALIBRATE.*:
  - `idle`: the board detector and the outline only. Nothing is collected.
  - `collecting`: the corner sharpness, the collector, the gyro fit, and the
    target overlay. No laser detector, no shape views, no board layers: the
    target is the only thing drawn.
  - `solving`: nothing new is collected. The last picture with the target
    stays.
  - The collector takes views only while the step is CALIBRATE
    (`h::STEP`), whatever its own state. A set left in another step is
    paused (`T-3-leave-solving`).
- **Plan:**
  - The first pose is square-on over the middle of the board. Its distance,
    where the board is sharp, becomes the distance of every other pose.
  - Four more square-on poses move the square to the board's four quarters.
    Aimed points stay at least 110 mm from the board's edge.
  - Eight poses are tilted 30° toward eight directions: the phone's edges and
    corners. The square stays in the middle of the picture, so the tilted
    strip near the centre stays in focus.
  - That is 13 poses in all.
- **What a view is:**
  - Every corner gets a sharpness value. Only sharp corners (edge width about
    2 px or less) count.
  - The first view needs most of its corners sharp.
  - The hold runs only on frames whose corners move at most 75 px/s (at
    1920 px width). Of the hold's frames, the one that moved least is taken.
- **Solve:**
  1. The solve runs once every pose is taken or skipped (at least 8 views).
  2. OpenCV's flat-board solve gives the start values.
  3. Then one bundle adjustment fits fx, fy, cx, cy, k1, k2, the board's height
     polynomial (degree 3, else 2) and every view's pose (`fit_with_camera`).
  4. Gates: RMS; a plausible K; σ(f)/f ≤ 0.05 mm / (0.085 · d); and
     σ(height) ≤ 0.25 mm over the covered board. Both σ come from the joint
     covariance. d is the median camera-to-corner distance of the views.
     The focal gate is derived from the scan error with the laser plane
     calibrated through the same K (`I-new-calibration` always refits it):
     the scan RMS is then about 0.085 · e · d for a relative focal error e,
     and the gate keeps that share at 0.05 mm. That is 0.29 % at 205 mm,
     0.20 % at 300 mm and 0.15 % at 380 mm.
- **Next best poses:**
  - When σ(f), σ(height) or the gyro misses its gate, candidates are scored.
    They are the 9 aimed points × (square-on, or tilted 30°/35° toward 8
    sides), at the first pose's distance.
  - Only corners predicted sharp count: inside the picture, within ±10 % of
    the focus distance, at least 8.
  - Each candidate is scored by the shortfall left after adding its
    information. The best two are asked for next, as normal targets, and the
    notice names what is missing (*the board's left edge*, *more tilt*,
    *turn the phone more between poses*).
  - The gyro's gate: the clock offset is fitted and the mount is known,
    either fitted (`FITTED_MOUNT`) or taken from the platform
    (`PLATFORM_MOUNT`); or the gyro is known to be unusable. A tilted pose,
    reached by turning the phone, is what the gyro fit needs, so a missing gyro
    fit is answered by more tilted targets, not by a separate instruction.
  - After every solve the poses still needed per gate are estimated as
    n · (σ/goal)² − n, for n views so far. The progress shows the result as
    *about N more poses*.
  - When the shape's estimate exceeds what the remaining rounds can give, K
    is saved now with the shape *approximate* (Exit 2). No further rounds
    are asked for the shape alone.
  - When the focal estimate exceeds it, the step stops early with an honest
    reason (`T-3-too-few-corners`). It does not ask for poses that cannot
    reach the gate.
  - Up to four rounds. A round of next best poses adds 2 poses; a round of
    35° poses (too few views, RMS, implausible K) adds 4. So m runs from 13
    to at most 29. A growing m is intended: it is the one combined progress
    Leon asked for, and the extra poses are never a phase of their own.
- **Gyro after the solve:** the gyro fit collected during the pass used board
  poses computed with the start values. When the solve is accepted it is
  refit once from the kept samples with the new K, before the step counts as
  done. That takes no user action.
- **Screen:**
  - Title *Calibrate*, step *3 of 5*.
  - Instruction: one sentence for the current pose, e.g. *Lower the phone's
    top edge about 30° toward the table, until the ball sits in its ring*. It
    changes only with the pose (P9).
  - Progress: one line for the whole pass, *Pose n of m · k skipped*. m grows
    when a round of next best poses is added, and the notice says why. There
    is no second counter and no second phase.
  - Status while `idle` (before the first view) and `collecting`: only the
    three checks for the current pose (square, distance as
    *Closer*/*Farther*, tilt). There is no Camera / Board shape / Gyro row
    during the pass, because all three are decided by the one solve.
  - Status once the solve is accepted (and whenever the step is opened
    again): *✓ Camera ✓ Board shape ✓ Gyro*, ticked together, with the
    results in words: *Board shape measured, bends up to x mm* or *Board
    shape approximate*, and *Gyro not usable* where it applies. With an
    approximate K (`K_SCAN_ERROR_MM` above 0.05 mm) the camera line reads
    *Camera approximate: accuracy reduced by about x mm*. The same line is
    shown in the LASER and SCAN status and on SAVED, so a scan made with it
    is never presented as full accuracy (P5). The same
    shape line is shown in the status of LASER and SCAN (*Board shape*), so
    the result is visible without the debug overlay (P5).
  - Tilt and square: the check's tick and the drawn ring's green are one
    state. They use the same tolerance and the same hysteresis
    (*Steadiness* below); neither may turn green without the other.
  - Notice, at most one, in this order of precedence (highest first): the
    solve failed because …; board not found; too few corners in view; focus
    is settling; blurred
    (left the focus distance); hold the phone still; more poses follow
    because …. A higher notice replaces a lower one at once; otherwise every
    notice stays its 2.5 s minimum (P9), so two causes never make the slot
    blink. The gyro has no notice of its own in this step: a missing gyro fit
    is named only in *more poses follow because the phone needs to turn
    more*.
  - Actions:
    - `idle`: *Start*, or *Resume* after a pause.
    - `collecting`: *Pause*, plus *Skip this pose*.
    - `solving`: none. The progress line stays, and the status reads
      *Computing the calibration…* with a spinner. It takes a few seconds.
    - done (opened again): *Next*, with *Calibrate again* and *Re-measure
      board* in the menu.
- **Steadiness:** the fits use hysteresis. The square enters at 0.35 ring radii
  and leaves at 0.6. The distance enters at 7 % and leaves at 11 %. The tilt
  enters at about 6° and leaves at about 9°. *Board not found* appears only
  after 0.15 s without the board. The hold starts over only after 0.5 s
  without it.
- **Stores:**
  - `live_intrinsics.json`: K, the focus, the camera id and the frame size.
    It is written on an accepted solve. Its use in a later process is only as
    the start value of a solve (P1).
  - `board_surface.json`: the shape from the solve, with its σ.
  - `calibration.jsonl`: the views, when *Record sessions* is on.
  - The session calibration (`session_k`, a new serial) and the gyro fit, in
    memory.
- **Exit:** the solve is accepted (`T-3-done`). There is no extra tap and no
  later phase. An accepted solve means, in one go:
  1. K passed its gates at the locked focus, or K is *approximate*: its
     focal σ is out of reach of the rounds left but within 2 × its gate
     (`APPROXIMATE_FOCAL_FACTOR`). The core reports `K_OK`, and the event
     `CALIBRATION_ADOPTED` is raised. This, not the file write, is what makes
     the step done. The calibration in use reports the scan error its focal
     σ adds, `h::K_SCAN_ERROR_MM` = (σ(f)/f) / gate × 0.05 mm, which is
     stored in `live_intrinsics.json` as `scan_error_mm`. An approximate K
     adds up to 0.10 mm (on the realistic bench 0.21 mm in all instead of
     0.18 mm).
  2. The board shape is measured (σ(height) in its gate), or, after the
     fourth round, kept as *approximate*. An approximate shape is refined by
     the shape views of steps 4–5 and does not block.
  3. The gyro is fitted and refit with the new K, or known to be unusable.
     *Gyro not usable* turns motion correction off, and the scan gate gets
     stricter (slower motion only).
- **Rules:**
  - `T-3-start`: *Start* begins collecting. The frame size is locked from the
    first view (section 9).
  - `T-3-lens-moving`: no view is taken while the lens does not report
    stationary at the lock (`T-2-settled`). The notice reads *Focus is
    settling*.
  - `T-3-hold-still`: moving while the pose fits pauses the hold. The notice
    says *Hold the phone still*. The pose stays.
  - `T-3-board-lost`: a frame without the board changes nothing. After 0.15 s
    the notice reads *Board not found*. After 0.5 s the hold starts over.
  - `T-3-few-corners`: a fitting pose with fewer corners in view than a
    view needs (8) is not blur. The core reports it apart
    (`calib_fit::CORNERS`, record verdict `holding_few_corners`), and the
    notice reads *Too few corners in view: show more of the board*, never
    *blurred*. On a board whose squares are too big for the distance this is
    what the user sees most; `T-3-too-few-corners` then names the cause.
  - `T-3-blurred`: the board is blurred at an otherwise fitting pose. The view
    is not taken, and the notice says the phone left the focus distance.
  - `T-3-skip`: *Skip this pose* moves on. Skipped poses come back once
    before the solve, if fewer than 8 views were taken.
  - `T-3-pause`: *Pause*, or leaving the step, pauses. The views are kept.
    After *Resume* the pose must be held anew.
  - `T-3-leave-solving`: leaving the step while the solve runs lets it finish.
    An accepted solve counts (it does not move the flow, `T-3-done`). A
    rejected one leaves the set *paused*, never collecting, and the step shows
    the reason when it is opened again.
  - `T-3-size-changed`: the frame size changes although it is locked (the
    camera refused it after a resume, `L-size-refused`). The views are
    dropped, and the notice says *The camera changed its picture size; the
    poses start again*. Settings that change the size (size cap, frame rate)
    take effect only where the size is ALLOWED, and say so when changed.
  - `T-3-too-few-corners`: checked once, after a solve, when the focal
    estimate above exceeds the views the plan can still collect (rounds
    included) and σ(f) is more than 2 × its gate. Within 2 × it, K is saved
    as approximate instead (Exit 1). There is no early check from corner counts: Leon's first
    three views had 11, 11, 12 sharp corners in a session that reaches K at
    15 views, and 9, 11, 11 in one that cannot, so only the solve's σ tells a
    workable setup from a hopeless one. Holds with fewer than 8 corners
    already get `T-3-few-corners`. The step then stops,
    keeps the views, and says *At this
    distance the squares are too big for enough sharp corners. Print a board
    with squares of at most X mm, or focus farther away.* X = d · W / (7 · f),
    for W the frame width in pixels, so that 7 squares span the picture.
    Actions: *Open the Focus step* and *Other board*; *Continue anyway* keeps
    collecting up to the plan's end.
  - `T-3-solve-rejected`:
    - σ(f), σ(height) or the gyro out of its gate brings the next best poses.
    - Too few views, the RMS, or an implausible K adds four poses tilted 35°.
    - Each case says why, in the notice.
    - After the fourth round: K out of its gates stops the step with the
      reason and offers *Start over*. K in its gates with the shape open gives
      an *approximate* shape (Exit 2). A gyro still not fitted is marked
      *not usable* (Exit 3).
  - `T-3-save-failed`: `live_intrinsics.json` cannot be written. The solve
    still counts for this session (Exit 1). A note says the calibration is not
    kept for later; that matters only as the next start value.
  - `T-3-done`: accepted solve → LASER. A solve that lands while another step
    is on screen does not move the flow.
  - `T-3-again`: *Calibrate again* asks (P10), drops the views and starts
    over. The old calibration stays in use until the new solve replaces it
    (`I-new-calibration`).
  - `T-3-remeasure`: *Re-measure board* runs the same targets with K held
    fixed: the five square-on poses, plus next best poses for the shape. It is
    the only way the shape is measured under guidance. It is also what step 3
    shows when a calibration was adopted in expert mode (`I-new-calibration`).
  - `T-3-board-moved`: a rigid move of the board does no harm: every view
    has its own pose, so K and the shape in the board's frame do not depend
    on where the board lies. What harms the solve is a board bent differently
    (pressed, lifted, or moved and lying differently), and the residuals do
    not show it: with partial views the poses absorb about 3 mm at an RMS of
    0.2 px. So after the joint solve the shape is refit twice with K held,
    once from the earlier half of the views and once from the later half (by
    time). Where both halves have corners, a difference beyond
    3·hypot(σ_a, σ_b) rejects the solve. The reason says *The board seems
    to have moved or bent; the poses start again*, and the views are dropped
    (P10). If either half leaves the shape open, there is no judgement.
    The gyro fit, unlike K and the shape, does depend on the board staying
    put: it compares the gyro's turn with the turn between board poses, and a
    board turned on the table adds a turn the gyro never saw. The fit
    therefore compares only pose pairs at most 1 s apart, and is robust: a
    pair whose turn disagrees with the gyro's by more than 1° (or 5 × the
    fit's median residual, whichever is larger) is dropped as an outlier. A
    rigid move spoils only the pairs that span it, so the fit, its gate and
    the views stay as they are, with no reason shown.
- **Known limits:**
  - Strong hand tremor (0.15° at about 10 Hz in dim light) shears every view
    by up to about 1 px. f then comes out up to about 0.7 % off. Undoing that
    needs the gyro's rate at each row during calibration, which is not
    implemented. Advice in Help: brace the phone, use good light. The short
    exposure of section 9 reduces it.
  - The lens of a VCM camera sags slightly with gravity at a fixed focus.
    Calibration poses are tilted up to 35°; a scan may hold the phone
    steeper. Not compensated.
  - K holds only at the frame size it was measured at. It is stored with
    that size and is never scaled to another. That is why the size stays
    locked while the session holds anything measured at it (section 9).

### 4.4 LASER

- **Entry:** board, focus, intrinsics, board shape and gyro are known. The
  laser plane in this calibration's camera frame is unknown.
- **User:** plugs the laser in and keeps the board empty. Taps *Start*, holds
  the line still on the board, and changes the phone's height and tilt
  between holds.
- **Runs:** columns LASER.*:
  - The laser detector runs from entry, also in `idle`: whether a line is
    seen is the check that the laser is plugged in.
  - Shape views run (board moved?).
  - Motion correction runs.
  - In `collecting`: the plane collector and solver.
- **Screen:**
  - Title *Calibrate the laser*, step *4 of 5*.
  - Instruction.
  - Progress: *n of m lines*. At the target or beyond: *n lines*.
  - Status: *✓/○ Laser line seen*, *Board shape measured / approximate*,
    *Motion: gyro / board only / none* (P5).
  - Live hint: no laser line seen (is it plugged in?), board not found, hold
    still.
  - Notice (`PLANE_ADVICE`): more height and tilt between holds, or the lines
    are not on one plane (is the board empty?).
  - Actions:
    - `idle`: *Start*, or *Resume* when lines are kept.
    - `collecting`: *Pause*, with *Save now* (forced fit) as secondary.
    - done: *Next*, with *Calibrate again* as secondary.
- **Stores:** `laser_plane.json`, bound to the session calibration's serial.
- **Exit:** the plane was fitted and saved in this session through this
  session's calibration (`PLANE_SAVED`, `PLANE_OK`).
- **Rules:**
  - `T-4-start`: *Start* begins collecting. Lines are taken only from steady
    frames, grouped into holds.
  - `T-4-auto-save`: the plane saves on its own once it is pinned down.
  - `T-4-force`: *Save now* saves with the lines so far, if the plane is
    sound.
  - `T-4-no-line`: no laser line seen → hint (laser plugged in? colour
    setting?).
  - `T-4-not-flat`: the lines are not on one plane → notice to empty the
    board.
  - `T-4-need-tilt`: the fit is too uncertain → notice to vary height and
    tilt.
  - `T-4-pause`: *Pause*, or leaving the step, pauses. The lines are kept.
  - `T-4-dark`: the held short exposure (SHORT, section 9) can make a dim
    board too dark to detect. When the board is not found under it for 1 s,
    the cap is doubled (4 → 8 ms at most), the camera meters once more, and
    the new exposure is held again. The hint reads *More light, please* while
    the board is not found; it stays at the 8 ms cap until the board is found
    again. This does not invalidate anything. The same rule holds in
    SCAN (`T-5-dark`), where a running scan keeps going and frames without the
    board keep no points (`T-5-board-lost`).
  - `T-4-board-lost`: frames without the board take no line. A hold in
    progress ends after 0.5 s without the board; its lines so far are kept.
    After 0.15 s the hint reads *Board not found*.
  - `T-4-board-moved`: the shape is replaced. The lines collected so far are
    dropped, and a saved plane stays valid. The notice says *The board moved;
    n lines dropped* (P10).
  - `T-4-shape-refined`: every line keeps its stripe's image points and its
    board pose. When the shape is refined (an approximate shape measured, or
    a measured one confirmed with a change), the lines are met with the new
    shape again and the plane is refit from them. With a scan session that
    holds points, the refit waits until that session is closed, so one scan
    never mixes two planes. A refit plane that fails its gates is not used:
    the old plane stays, and the notice says *The laser plane could not be
    updated to the new board shape; calibrate the laser again for best
    accuracy*.
  - `T-4-from-scan`: reached from a scan the plane check paused
    (`T-5-laser-moved`). The step offers *Start*, not *Next*, and a notice
    explains why. A new plane ends that scan (saved, `I-plane-refit`).
  - `T-4-done`: plane saved → SCAN.

### 4.5 SCAN

- **Entry:** everything above is known. The object is not yet placed.
  `place` is split in two by the shape check after placing (`T-5-placed`).
- **User:** places the object on the board without moving the board, and taps
  *Start*. Sweeps the laser over the object while walking slowly around it,
  keeping part of the board in view. *Pause* / *Resume*. *Finish* saves.
  *Discard* throws the scan away.
- **Runs:** columns SCAN.*:
  - The laser detector, laser classification, motion correction and shape
    views run in every sub-state.
  - In `running`: cloud accumulation, the plane check, stills (with photos
    on) and the periodic checkpoint.
  - The photo session and recording run from *Start* until it closes.
  - The scan volume, laser and cloud are drawn.
- **Screen:**
  - Title *Scan the object*, step *5 of 5*.
  - Instruction per sub-state: place / sweep / paused / laser moved / cloud
    full.
  - Metric: *n k points*.
  - Status, three short items and the photo state when photos are on:
    - *Laser*: *line seen*, *plane checked* (the stripe on the board agrees
      with the saved plane), or *no line*.
    - *Board shape*: *measured* or *approximate*.
    - *Motion*: *gyro* (rolling shutter corrected from the gyro), *board only*
      (from board poses), or *none*.
  - Notice, at most one, in this order of precedence: not saved (save error),
    laser moved, why the last scan ended, board re-measured.
  - The gyro fit keeps running. A gyro marked *not usable* that fits later
    switches motion correction on; the status changes, no notice.
  - Actions:
    - `place`: *Start*.
    - `running`: *Pause*, with *Finish* secondary.
    - `paused`: *Resume*, with *Finish*.
    - laser moved: *Calibrate the laser again*, with *Resume*; *Finish* moves
      to the menu.
    - cloud full or setup changed with an unsaved session: *Finish* only.
    - The menu holds *Take photo now* and *Discard*.
- **Stores:** the session directory, with `laser.ply` (raw), `scan.ply`
  (cleaned), `scan.json`, `session.json`, `recording.jsonl` (with *Record
  sessions*) and photos. It is checkpointed every 30 s while running, and on
  every pause.
- **Exit:** *Finish*. The session is written and copied to
  Download/EasyScanner, and the flow shows SAVED (`T-5-finish`).
- **Rules:**
  - `T-5-pose-points`: an object hides the markers around it. At scan
    distance a small object in the middle of a 45 mm board leaves only 8–9
    ChArUco corners. The pose in LASER and SCAN, and the poses the gyro fit
    trusts there, are solved from the ChArUco corners first. Only when these
    alone fail the gate below are the four corners of every fully detected
    marker added. Marker corners are about 0.4 px less precise, so they are
    never mixed into a pose the ChArUco corners already pin down. The scan gate asks for at least 12
    points from at least 3 markers, spread over at least a third of the
    picture's width or height, and a reprojection RMS within its limit. P11
    still holds for the corners used: a partly hidden marker contributes
    nothing. The calibration (step 3) keeps using ChArUco corners only.
  - `T-5-placed`: placing the object may press a curled print flat, and it
    hides corners. On entry to `place` the shape views keep running, and the
    shape is checked anew on every entry, whether or not an object was placed:
    *Start* is enabled once the shape monitor has a verdict (confirmed or
    replaced) from 3 views taken in `place`. A view here is the shape
    monitor's own view: a steady frame (corners moving at most 75 px/s at
    1920 px width) with at least `MIN_BOARD_CORNERS` corners (P11), whose
    viewing direction differs by at least 5° from the views already taken. The coach line reads *Checking the
    board n/3 – hold the phone over it a moment*. A shape replaced here closes
    nothing: no session is open yet.
  - `T-5-placed-timeout`: when no verdict comes within 10 s of steady frames
    (a large object hides too much), *Start* is enabled anyway with the shape
    as it is. A note says *The board under the object could not be checked*
    (P3).
  - `T-5-occluded`: corners hidden by the object are missing corners, not a
    move. The monitor judges only the corners it sees. Its long-term set keeps
    one view per direction for 90 s, so a scan from one side replaces few of
    them, and fits beside an object stay loose (σ 0.35–0.5 mm, above the
    0.25 mm gate). The monitor therefore alternates its long-term fit with a
    pool of the views of the last 2 s that pass the view gate (8 ChArUco
    corners). The pool is checked once it holds at least 3 views and 24
    corner observations spread over at least a third of the board along one
    axis (any extent across it).
    - *Changed*: a fit, pooled or long-term, that differs from the current
      shape by more than 3·hypot(σ_old, σ_new) counts as a change even when
      it is loose (σ above the 0.25 mm gate).
    - *Unchanged*: a pool whose corners the current shape explains within
      1.5 × its own RMS (or + 0.15 px, whichever is larger) confirms the
      shape where the pool has corners. This residual check needs no tight
      fit. A loose fit never refines a shape.
    - A stand-in shape counts as verified once such confirmations cover the
      board region under the scanned points.
    - Fewer views means *no judgement*, never *moved*.
  - `T-5-board-lost`: a frame without the board keeps no points and does not
    feed the plane check. After 2 s the hint reads *Keep part of the board in
    view*. The scan keeps running.
  - `T-5-start`: *Start* opens a new session (no stop reason from an earlier
    scan carries over) and starts the scan.
  - `T-5-refused`: the core refuses to start (no calibration at this focus,
    no plane, the cloud full, a stale session). A note gives the reason.
  - `T-5-gate`: a frame that is too fast, has too few corners or a bad pose
    keeps no points. The live hint says why, after the debounce.
  - `T-5-laser-moved`: the stripe on the board leaves the saved plane. The
    scan pauses and the notice says so. The primary action opens LASER
    (`T-4-from-scan`), and *Resume* continues if the laser did not move.
  - `T-5-cloud-full`: the scan stops. Only *Finish* goes on.
  - `T-5-board-moved`: the shape is replaced. The session closes with its
    points (in the old placement's frame) and is copied to Download. The
    notice says why until the next scan.
  - `T-5-setup-changed`: any other change of section 6 closes the session the
    same way, and the notice names it.
  - `T-5-save-failed`: the cloud cannot be written (e.g. storage full). The
    session stays open with its points, and the notice says why. *Finish* can
    be tapped again. A setup change in that state keeps the points for
    *Finish* and refuses a new scan until then.
  - `T-5-finish`: *Finish* writes the session. While it writes, the actions
    are disabled. Success → SAVED. Failure → `T-5-save-failed`.
  - `T-5-discard`: *Discard* asks, then deletes the session.
  - `T-5-back`: *Back* with a session open asks *Finish / Discard / Keep
    scanning*.
  - `T-5-leave`: leaving for another step (step list, `T-5-laser-moved`)
    pauses the scan. The session stays open, and nothing is recorded meanwhile.
  - `T-5-disk-full`: the recording cannot be written. Recording stops with a
    note, the scan goes on. A full disk for the cloud itself is
    `T-5-save-failed`.

### 4.6 SAVED

- **Entry:** a finished scan, being copied or copied to Download.
- **Runs:** column SAVED. The board detector and the outline only. The cloud of
  the finished scan is no longer drawn.
- **Screen:**
  - Title *Scan finished*.
  - Where the scan was copied, and what it holds (*Point cloud and n photos
    (m files)*).
  - *Share PLY* and *New scan*.
- **Rules:**
  - `T-6-new-scan`: *New scan* clears the cloud and returns to SCAN.place.
    Steps 1–4 stay done.
  - `T-6-broken`: an event of section 6 that breaks a step before SCAN leaves
    SAVED for that step. The copy carries on and reports in a note.
  - `T-6-copy-failed`: the copy to Download failed. The text says so and where
    the scan is kept in the app's files.
  - `T-6-back`: *Back* while the copy runs shows *Copying…* and leaves only
    once the copy has finished or failed. Leaving the app by Home does not
    stop the copy; it finishes in the background.

## 5. Navigation

- `T-nav-first-open`: the step on screen follows `Readiness.firstOpen`. A step
  that becomes done moves the flow on. A step that becomes undone (section 6)
  moves it back.
- `T-nav-step-list`: the step list (tap on the step label) shows every step as
  done / current / to do. A tap opens any done step, the first open step, and
  always FOCUS (P3). A later step says which step must be finished first.
- `T-nav-back`: *Back* opens the previous step. On BOARD and SAVED it leaves the
  app, except with an open scan session (`T-5-back`).
- `T-nav-redo`: a done step opened again stays on screen until it completes
  again, or until a step before it breaks.
- `T-nav-leave-stops`: leaving a step pauses what it runs (calibration
  collection, plane collection, scan). The core does this itself on every
  `Cmd.STEP` that names another step: it clears `CALIB_STATE` COLLECTING,
  `PLANE_ACTIVE` and `SCAN_ON`, keeps the views, lines and the open session
  with its points, and checkpoints the session. On return the step shows its
  paused state, and only *Resume* (or *Start*) continues; nothing resumes by
  itself. The app may send the matching stop command first, but the flow
  does not depend on it.
- `T-nav-step-sent`: every step change sends `Cmd.STEP`. A frame that reports
  another step makes the app send it again.

## 6. Invalidation

| Id | Event | Invalidates | The flow returns to |
|---|---|---|---|
| `I-process-start` | App process starts | everything (P1) | BOARD |
| `I-board-changed` | Board changed (here or in Settings) | 1 and 3–5 (the focus stays); the calibration views; an open session is closed | BOARD |
| `I-camera-changed` | Camera changed in Settings | 2–5; the gyro fit; the session is closed | FOCUS |
| `I-focus-changed` | Focus unlocked or locked at another value | 3–5; the session is closed | FOCUS (then CALIBRATE) |
| `I-new-calibration` | A guided solve accepted, or a saved calibration adopted in expert mode | the laser plane, the session; after an expert adopt also the board shape | LASER after a guided solve (it carries its own shape); CALIBRATE with *Re-measure board* (`T-3-remeasure`) after an expert adopt |
| `I-size-changed` | The frame size changed while LOCKED (`T-3-size-changed`, `L-size-refused`) | the calibration views; a calibration, a plane and a session measured at the old size | the first step that measured at the old size |
| `I-board-moved` | Board moved (shape replaced) | the laser lines in progress; the session with its points is closed | stays: no step undone |
| `I-laser-moved` | The plane check fails while scanning | the scan is paused, nothing else | SCAN, pointing to LASER |
| `I-plane-refit` | Laser plane fitted again | the session with points is closed | SCAN |
| `I-pause` | App paused and resumed | nothing | the same step |

Readiness only moves back through these events. A component's internal
refinement never un-does a step. For example, the gyro fit refined while
scanning, or the shape monitor re-checking a measured shape.

## 7. Lifecycle

- `L-start`:
  - At start the focus is set to autofocus (P2), and the readiness is empty.
  - The core loads `live_intrinsics.json` only as the start value of a solve,
    and `board_surface.json` only as a stand-in.
  - Unsaved scans from a killed process are offered for copying to
    Download. Only a session with a cloud or a photo counts: an empty session
    or a calibration record is never offered.
- `L-pause` (home, Settings, screen off):
  - An open scan is paused and checkpointed.
  - Calibration and plane collection pause, keeping their views and lines.
  - The camera closes and the gyro stops.
- `L-resume`:
  - The camera reopens with the current settings. A size locked by section 9
    stays the same, so the views stay valid.
  - This process's focus lock is re-applied.
  - The app sends `Cmd.STEP` again.
  - Section 6 applies to whatever changed in Settings.
- `L-camera-lost` (another app takes the camera) and `L-camera-error`: as
  `L-pause`, with a persistent note. The camera reopens when it is free, and
  the step's state is kept.
- `L-size-refused`: the camera refuses an analysis size. The next smaller size
  is used and a note says so. A size locked by section 9 that is refused drops
  the views measured at it, and the user is told.
- `L-permission`: camera permission denied. A dialog explains why, opens the
  app's settings and offers *Ask again*. There is no retry loop.
- `L-process-killed`: unsaved sessions are offered at the next start
  (`L-start`). When the last process ended while a step after BOARD was on
  screen, the first screen says so: *The app was restarted. Board, focus and
  calibration are measured again.*

## 8. Expert mode

Debug build only (`P12`). The release build has no expert entry, no tabs and
no `Cmd.STEP expert`; the guided flow is the whole app.

- `T-expert-enter`: entering expert mode sends `Cmd.STEP expert`. Components
  then follow the tab and the expert switches, such as laser detection.
- `T-expert-leave`: leaving expert mode stops what the tabs started. That is
  the calibration, plane collection, a scan without a session, and the photo
  session. The guided step is then sent again, and the flow resumes at
  `firstOpen`. A step being redone is left, and a finished scan's SAVED stays.
- `T-expert-counts`: calibrations and planes saved in expert mode count in this
  session, because they are the user's action in this process.
- `T-expert-isolated`: no expert setting changes what runs in the guided flow
  (P8). Laser detection switched off in expert mode is on again in the
  guided LASER and SCAN steps.

## 9. Step × component matrix

Keywords:
- **ON / OFF:** the component runs or not.
- **DRAWN / HIDDEN:** for layers.
- **LOCKED / ALLOWED:** the frame size may or may not change; the focus.
- **CONTINUOUS:** the AF mode.
- **AUTO / AUTO ≤ x / SHORT:** the exposure (see the note below). SHORT is
  metered on entry and then held.

A cell may add a condition after " — ". The core's table (`workflow.rs`)
implements the core rows. The app implements the rows marked *(app)*. The
column for a step without sub-states applies to the whole step.

<!-- matrix:begin -->
| Component | BOARD | FOCUS | CALIBRATE.idle | CALIBRATE.collecting | CALIBRATE.solving | LASER.idle | LASER.collecting | SCAN.place | SCAN.running | SCAN.paused | SAVED |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `af_mode` *(app)* | CONTINUOUS | CONTINUOUS — LOCKED once the user locks | LOCKED | LOCKED | LOCKED | LOCKED | LOCKED | LOCKED | LOCKED | LOCKED | LOCKED |
| `exposure` *(app)* | AUTO | AUTO | AUTO ≤ 8 ms | AUTO ≤ 8 ms | AUTO ≤ 8 ms | SHORT | SHORT | SHORT | SHORT | SHORT | AUTO |
| `frame_size` *(app)* | ALLOWED — LOCKED while the session holds views, a calibration or a plane | ALLOWED — LOCKED while the session holds views, a calibration or a plane | ALLOWED — LOCKED while the session holds views, a calibration or a plane | LOCKED | LOCKED | LOCKED | LOCKED | LOCKED | LOCKED | LOCKED | LOCKED |
| `stills` *(app)* | OFF | OFF | OFF | OFF | OFF | OFF | OFF | OFF | ON — with photos on | OFF | OFF |
| `gyro_sensor` *(app)* | OFF | OFF | ON | ON | ON | ON | ON | ON | ON | ON | OFF |
| `board_detector` | ON | ON | ON | ON | ON | ON | ON | ON | ON | ON | ON |
| `corner_sharpness` | OFF | OFF | OFF | ON | OFF | OFF | OFF | OFF | OFF | OFF | OFF |
| `calib_collector` | OFF | OFF | OFF | ON | OFF | OFF | OFF | OFF | OFF | OFF | OFF |
| `calib_solver` | OFF | OFF | OFF | OFF | ON | OFF | OFF | OFF | OFF | OFF | OFF |
| `calib_recording` | OFF | OFF | OFF | ON — with Record sessions | OFF | OFF | OFF | OFF | OFF | OFF | OFF |
| `gyro_fit` | OFF | OFF | OFF | ON | ON | ON | ON | ON | ON | ON | OFF |
| `motion_correction` | OFF | OFF | OFF | OFF | OFF | ON | ON | ON | ON | ON | OFF |
| `shape_views` | OFF | OFF | OFF | OFF | OFF | ON | ON | ON | ON | ON | OFF |
| `laser_detector` | OFF | OFF | OFF | OFF | OFF | ON | ON | ON | ON | ON | OFF |
| `laser_classify` | OFF | OFF | OFF | OFF | OFF | OFF | OFF | ON | ON | ON | OFF |
| `plane_collector` | OFF | OFF | OFF | OFF | OFF | OFF | ON | OFF | OFF | OFF | OFF |
| `plane_check` | OFF | OFF | OFF | OFF | OFF | OFF | OFF | OFF | ON | OFF | OFF |
| `cloud_accumulate` | OFF | OFF | OFF | OFF | OFF | OFF | OFF | OFF | ON | OFF | OFF |
| `photo_session` | OFF | OFF | OFF | OFF | OFF | OFF | OFF | OFF | ON | ON | OFF |
| `recording` | OFF | OFF | OFF | OFF | OFF | OFF | OFF | OFF | ON — with Record sessions | ON — with Record sessions | OFF |
| `checkpoint` | OFF | OFF | OFF | OFF | OFF | OFF | OFF | OFF | ON — every 30 s | ON — once, on pause | OFF |
| `overlay_outline` | DRAWN | DRAWN | DRAWN | HIDDEN | HIDDEN | DRAWN | DRAWN | DRAWN | DRAWN | DRAWN | DRAWN |
| `overlay_grid` | DRAWN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN |
| `overlay_corners` | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN |
| `overlay_axes` | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN |
| `overlay_volume` | HIDDEN | DRAWN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | DRAWN | DRAWN | DRAWN | HIDDEN |
| `overlay_laser` | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | DRAWN | DRAWN | DRAWN | DRAWN | DRAWN | HIDDEN |
| `overlay_cloud` | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | DRAWN | DRAWN | HIDDEN |
| `overlay_calib_target` *(app)* | HIDDEN | HIDDEN | HIDDEN | DRAWN | DRAWN — frozen | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN | HIDDEN |
| `coach_line` *(app)* | OFF | OFF | OFF | OFF | OFF | ON | ON | ON | ON | OFF | OFF |
<!-- matrix:end -->

Notes on the matrix:

- **`board_detector` runs everywhere.** Each step either needs the pose, or
  shows whether the board is in view. Its overlays follow their own rows.
- **`corner_sharpness`** (per-corner edge width) costs time and serves only the
  calibration.
- **`frame_size`.**
  - The size is locked from the first calibration view for as long as the
    session holds views, a calibration or a plane, in every step, including
    a visit to FOCUS (P3) and SAVED. Intrinsics, shape views, plane lines and
    scan points are all measured at that one size: a switch would drop them
    (`I-size-changed`). Only `I-board-changed`, `I-focus-changed` and
    `I-camera-changed`, which drop all of that anyway, unlock it.
  - The locked size is the scan size, so it is chosen for the scan. When
    *Start* is tapped in step 3, the governor picks the largest size of the
    sensor's aspect at which the board detector and the laser detector
    together reach 20 frames per second on this phone. It measures that once,
    at that tap, with a short benchmark (under 1 s) on copies of the current
    frame, outside the frame path: nothing of it is used, drawn or reported
    in `h::RAN`.
  - If frames are too slow while locked, frames are dropped; the size does
    not change.
  - Before the first view the governor may pick any size.
- **`gyro_fit` after CALIBRATE** only refines. It never makes the step undone
  (section 6).
- **`overlay_volume` in FOCUS** shows where the object must fit while the
  user picks the distance.
- **`motion_correction` is off in CALIBRATE.** The calibration uses raw
  corners (see the known limit in 4.3).
- **`exposure`.**
  - AUTO is the camera's auto exposure. AUTO ≤ 8 ms caps the exposure time
    at 8 ms and lets the ISO rise instead: corners blur less under hand
    motion (fact 8).
  - SHORT (Leon's decision, 2026-11-29) is a metered, then held, short
    exposure for the laser steps. On entry to LASER and on entry to SCAN the
    camera meters once with auto exposure capped at 4 ms. Exposure time and
    ISO are then held for the whole step, across its sub-states (LASER idle
    and collecting; SCAN place, running and paused). They do not follow the
    scene, so the laser line's brightness does not drift when the line or a
    dark object comes into view. The next step meters again. Only
    `T-4-dark` / `T-5-dark` meter again within a step. There is no exposure
    setting.
  - In CALIBRATE the exposure follows the scene, capped at 8 ms.
  - An exposure change never invalidates anything (section 6): it changes
    neither K, nor the plane, nor the shape.
- **`recording` and `calib_recording`** (*Record sessions*) exist only in the
  debug build (`P12`), and are off by default there. They cost about 1 MB per
  second of scan and live in the session directory, so deleting a scan in the
  Library deletes its recording. In the release build both rows are OFF in
  every column, and `T-5-disk-full` does not occur.
- **`coach_line`** is the live hint under the picture. In SCAN.place it
  carries the shape check (`T-5-placed`). In
  CALIBRATE.collecting the target and the notice carry all the guidance, so
  there is no coach line there.
- **The debug HUD** is not part of the guided flow, and exists only in the
  debug build (`P12`). There it follows its setting in every step and is
  outside the matrix.
- **The field tape** (debug build only, `P12`) records at the JNI boundary:
  what goes into the core (configuration, commands, gyro, frame clock), what
  comes out (header, messages, events), the app's UI events, a thumbnail at
  1 Hz, and raw frames only around a mark (*Mark problem*, or a trouble event
  of the core). It changes nothing the core or the app decides, so it is
  outside the matrix and `h::RAN` never reports it. It has its own switch,
  separate from *Record sessions* and off by default. Its only UI is the
  *Mark problem* button, which never covers an essential line (P6), and an
  export entry in Settings › Diagnostics. Release builds contain neither its
  Kotlin nor its Rust code.

## 10. Tests derived from this document

**Where each test runs.** Not every test runs on every build. The tiers are:

| Tier | When | What | Budget |
|---|---|---|---|
| Fast | every push to a PR | formatting and lint; Rust unit tests; JVM unit tests (`Wizard`, `SessionProgress`, focus and panel logic); the matrix against the core's step table (no frames); the rule tests of the core that run on synthetic headers, without rendered frames; the debug APK build | ≤ 10 min wall clock |
| Changed area | every push to a PR, filtered by path | the matrix's rendered-frame column runs, when the core or the e2e harness changes; the realistic e2e tests of a component (calibration, plane, scan, shape) when its core files or the e2e harness change; the panel screenshots when layouts, strings, `GuidedPanels` or `OverlayView` change; the firmware jobs when `firmware/` changes | ≤ 20 min more |
| Full | merge to `main`, nightly, and before every APK handed to Leon | everything above, every e2e test regardless of path, screenshots at both sizes, the release-variant test (`P12`), and the long realistic runs (tremor, defocus, many seeds) | no limit |

A test is placed in the cheapest tier that still catches the bug it is
written for. A rendered-frame e2e test belongs to *Changed area* or *Full*,
never to *Fast*. An APK for Leon is built only from a commit that passed
*Full*.

- **Matrix:** an engine test sends every step and drives every sub-state. For
  each core row it checks the cell against `h::RAN` (what ran) and against
  the frame's layer list (what was drawn). The app rows are checked by unit
  tests of the app's own decision (`af_mode`, `frame_size`, `stills`,
  `gyro_sensor`, `overlay_calib_target`, `coach_line`). The test parses the
  table between the markers above, so a changed cell fails until code and
  spec agree.
- **Rules:** every `T-`, `I-` and `L-` id has at least one test that names it.
  The pure logic (`Wizard`, `SessionProgress`, focus decision, panel content)
  is tested on the JVM. What the core decides is tested in an engine e2e test.
- **Screens:** every panel state of every step is rendered at Pixel 10 Pro
  size and at 360 × 592 dp (a 360 × 640 dp phone without system bars). The
  rendering fails if an essential line (P6) lies outside the visible panel.
  The screenshots are reviewed by someone who gets only them and this
  document.
- **Realistic input:** the calibration and scan e2e tests run on rendered
  frames with defocus, rolling shutter, hand tremor and, where the step
  expects it, a laser line. A component that must be OFF is tested with the
  input it would react to. For example, a laser line in the picture during
  CALIBRATE.
- **Gyro in the one pass:** the calibration e2e test feeds a synthetic gyro
  that matches the rendered hand motion (rate, clock offset, mount). It checks
  that the 13 poses plus next best poses pass the gyro gate before the
  solve is accepted, and that the refit with the new K moves the mount
  toward the truth.
- **Object on the board:** an e2e test places an object on a bent board
  after the plane is saved. Neither the placement nor the occlusion during
  the scan may close the session as *board moved* (`T-5-placed`,
  `T-5-occluded`). A board that is really moved still is
  (`T-5-board-moved`).
- **Build variants (`P12`):** a test on the release variant checks that no
  recording or debug setting, menu entry or HUD is reachable, and that a full
  guided scan writes no `recording.jsonl`, `calibration.jsonl` or frame dump.
- **Not testable automatically:** the readability of the screens for a real
  user (screenshots and a human reviewer), the lens sag with gravity, and the
  rolling-shutter shear under tremor beyond the simulated model.

## 11. Where the code differs today

This list is for the implementation. Each item is a bug against this
document, and each gets a test named after the rule it breaks. Items keep
their numbers, because tests cite them as §11.N. A fixed item starts with
*(fixed)* and stays in the list.

1. *(fixed)* The core has no notion of the step. Board detection, corner sharpness,
   gyro, shape views and the laser detector run in every step (P8, section 9).
2. *(fixed)* The laser detector runs whenever the calibration does not collect or
   solve: in BOARD, FOCUS, CALIBRATE.idle and after the solve. The layers
   follow the calibration state, not the step.
3. After a rejected solve the set goes back to collecting, also when the
   user left the step meanwhile. Views are then taken on BOARD or FOCUS
   (`T-3-leave-solving`).
4. Autofocus asks only when a calibration is saved. Collected views, lines
   and a plane are dropped without asking. A board change never asks (P10,
   `T-2-unlock`, `T-1-other-board`).
5. *(fixed)* K is scaled to other frame sizes (`Intrinsics::for_frame`), against the
   known limit of 4.3. A frame-size change drops the calibration views silently. Shape views and
   plane lines do not hold the size at all (`T-3-size-changed`, section 9).
6. `session_k` is set even when the file write fails, so `K_OK` is set but
   `INTRINSICS_SAVED` is missing, and the session's new-calibration reset does
   not run. The reset must hang on the adoption (`CALIBRATION_ADOPTED`), not
   on the write (Exit 1 of 4.3).
7. After the solve the step shows separate shape and gyro phases with their
   own instructions. They go: the shape is part of the solve, a missing gyro
   fit is answered by targets, and the gyro is refit with the new K (4.3).
8. *(fixed)* Recording continues outside SCAN. *Record sessions* defaults to on, and
   it and the debug HUD exist in the release build (`P12`).
9. An expert scan without a session keeps running after resume
   (`T-expert-leave`).
10. A camera error does not checkpoint an open scan (`L-camera-error`).
11. Laser detection switched off in expert mode stays off in the guided flow
    (`T-expert-isolated`). The `draw.*` settings act on the guided flow.
12. The cloud of a finished scan stays drawn on SAVED. Its test needs a
    scanned cloud, so it can pass only once 22 is fixed.
13. There is no exposure control per step (section 9, `exposure`).
14. No step waits for the lens to report stationary (`T-2-settled`).
15. *Start* in SCAN does not wait for the shape after the object is placed
    (`T-5-placed`).
16. Back on SAVED does not wait for the copy (`T-6-back`).
17. A restart after a killed process starts at BOARD without a word
    (`L-process-killed`).
18. The governor does not pick the locked size for the scan's frame rate
    (section 9, `frame_size`).
19. *(fixed)* Corners with a partly hidden marker are used (P11).
20. *(fixed)* Expert mode exists in the release build (`P12`, section 8).
21. *(fixed)* CI runs every test on every build; there are no tiers (section 10).
22. *(fixed)* The scan gate counts only ChArUco corners (`min_corners` 10), so an
    object in the board's middle blocks almost every frame
    (`T-5-pose-points`).
23. *(fixed)* `h::LASER_STATE` reports NONE (searching) where the laser detector is OFF.
    It must report OFF there, so the status never claims a search that does
    not run (P5).
24. *(fixed)* A step change stops collection, but the active flags stay set
    (`PLANE_ACTIVE`, `SCAN_ON`), so collection resumes on return without
    *Resume* (`T-nav-leave-stops`).
25. *(fixed)* Notices have no precedence: a higher notice waits out the 2.5 s of a
    lower one (4.3 Screen, P9).
26. *(fixed)* A rejected solve puts its reason only into the instruction, never into
    the notice slot (4.3 Screen, `T-3-solve-rejected`).
27. *(fixed)* The board shape is shown only as *✓ Board shape*; the result in words
    (*measured, bends up to x mm* / *approximate*) is missing in CALIBRATE,
    LASER and SCAN (4.3 Screen, P5).
28. *(fixed)* The pose checks and the drawn rings read different states (the square
    tick is AIM, the ring AIM and RANGE; while holding, the tilt ring follows
    the raw TILT bit). Both must read one shared function (4.3 Screen).
29. The shape monitor's long-term set barely changes during a one-sided
    scan, and its loose fits beside a centred object never judge. A moved board is not noticed and
    a stand-in shape never verified during a scan (`T-5-occluded`,
    `T-5-board-moved`).
30. A board bent differently during the calibration pass is not detected:
    the solve passes its RMS gate with views of two shapes
    (`T-3-board-moved`).
31. The gyro fit is a plain least-squares fit over all pose pairs, so a board
    turned on the table during the pass biases it (`T-3-board-moved`).
32. The focal gate is a fixed 0.2 % of f; there is no estimate of the poses
    still needed and no too-few-corners stop (4.3, `T-3-too-few-corners`).
33. A hold with fewer than 8 corners in view is shown as blurred; there is no
    CORNERS check (`T-3-few-corners`).
34. A focal length out of reach of the rounds left always stops the step;
    there is no approximate K, no `h::K_SCAN_ERROR_MM` and no *accuracy
    reduced* line (Exit 1 of 4.3).
