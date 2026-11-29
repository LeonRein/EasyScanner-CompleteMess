# The scanning workflow

This document is the specification of how the EasyScanner app guides a user
from opening the app to a saved scan. It is the reference for the guided flow
(`Wizard`, `SessionProgress`, `MainActivity`), the camera control
(`CameraController`) and the core's state (`engine.rs`). When the code and this
document disagree, one of them is a bug.

Expert mode (the four tabs Viewfinder / Camera / Laser / Scan) is a tool for
development. It shares the core with the guided flow but is not specified here,
except where it must not corrupt the guided flow (section 7).

## 1. Physical facts the flow is built on

1. **The intrinsics depend on the focus.** Focus breathing changes the focal
   length by about 0.3 % per 0.5 D on the Pixel 10 Pro. A camera calibration
   holds only at the lens position it was taken at, and so does a laser plane
   fitted through it.
2. **The scan distance is set by the object.** The user holds the phone just
   far enough away that the object fits fully into the picture. The focus is
   locked there, and every later step happens at about that distance.
3. **After the focus lock the whole board is never sharp at once.** At scan
   distance only part of the board is in the picture or within the depth of
   field. Every step after the lock works with ChArUco partial views; no step
   may require the whole board in view or a different distance.
4. **The board is not flat and lies differently every time.** Every user
   prints their own board. Its shape is a property of one placement on the
   table, measured anew in every session and re-measured when the board moves.
5. **The gyro needs a calibration per run.** Its clock offset and mount are
   estimated from board poses while the phone turns.
6. **The laser is fixed in its holder, but the holder can be bumped.** Its plane
   is expressed in the camera frame of one camera calibration.
7. **The laser is powered over USB-C from the phone.** The app cannot switch it
   or tell whether it is plugged in (until the ESP32 link is used); it only
   sees whether a laser line is in the picture.

## 2. Principles

- **P1: Only this session counts.** A guided step counts as done only through
  the user's action in the current app process. Nothing saved by an earlier
  process finishes a step by itself. Saved values may be offered as a choice
  where this document says so, never applied silently.
- **P2: The camera starts on continuous autofocus.** Every app start opens the
  camera in `CONTROL_AF_MODE_CONTINUOUS_VIDEO`, whatever lock an earlier
  process left in the settings. The lens is locked only by the user in the
  Focus step (or in expert mode / Settings).
- **P3: The user is never stuck.** From every state there is an action on
  screen that leads forward or to the step that blocks progress. In particular
  the Focus step can always be opened, because a wrong focus can make the
  board undetectable in any other step.
- **P4: A step's result is invalidated by exactly the events listed in section
  5**, and the flow moves back to the first step that is no longer done. No
  other event may move the flow back, and none of these may be missed.
- **P5: Every state the result depends on is visible without the debug
  overlay**: board found / wrong board, focus locked or not, calibration
  progress and result, board shape, gyro and rolling-shutter correction, laser
  line seen, laser plane, scan gate, scan stop reasons.
- **P6: The essential line of every step is visible without scrolling** on a
  Pixel 10 Pro and on a 360 × 640 dp phone: title, the one-sentence
  instruction, the live status (progress, focus state, warnings) and the
  primary action. Longer explanations belong in Help.
- **P7: No number the app has not measured.** The panel shows no distance in
  centimetres that comes from the lens focus value (it is not calibrated). A
  distance is shown only where it is measured from the board pose.

## 3. Steps in order

The guided flow has five steps, then the result:

| # | Step | Purpose |
|---|------|---------|
| 1 | Board | Confirm which printed board lies on the table |
| 2 | Focus | Lock the lens at the scan distance |
| 3 | Calibrate | One combined pass: camera intrinsics, board shape, gyro |
| 4 | Laser | Fit the laser plane |
| 5 | Scan | Place the object, scan, finish |
| – | Saved | The result, with Share and New scan |

The step on screen is the first step that is not done (`Readiness.firstOpen`),
unless the user opened an earlier step to redo it (section 4.7).

### 3.1 Step 1: Board

- **Known at entry:** the board in the settings (preset or custom), possibly
  from an earlier process. The lens is on continuous autofocus (P2).
- **Unknown:** whether that board is the one on the table.
- **User does:** lays the board on the table, points the phone at it, checks
  that the drawn grid lies on the printed squares, picks another board if not.
- **Screen:** title, instruction, the board name, and a status line: board
  found / no board in view / wrong board (markers seen but the board does not
  match) / larger print than configured.
- **Done when:** the user taps *Board is right* while the configured board is
  detected with at least `MIN_BOARD_CORNERS` corners. The confirmation is
  stored in `SessionProgress` for this process only.
- **Exceptions:**
  - Board not detected (too far, blurred, glare): the status says so; the
    autofocus makes a close view sharp. *Board is right* stays disabled.
  - Wrong board selected: the status says so; *Other board* opens the presets.
  - A lock from Settings or expert mode makes the board blurry: the Focus step
    is reachable from the step list (P3) and its autofocus action works there.
  - Changing the board (here or in Settings) resets everything after step 1
    (section 5).

### 3.2 Step 2: Focus

- **Known at entry:** the board. The lens is on continuous autofocus.
- **Unknown:** the scan distance and the lens position.
- **User does:** keeps the board empty, holds the phone just far enough that
  the object will fit fully into the picture, waits until the picture is
  sharp, taps *Lock focus*.
- **Screen:** title, a short instruction, the focus state on one line that is
  always visible: *Focusing…*, *Sharp* or *Locked*. No distance from the lens
  value (P7).
- **Done when:** the user locked the lens in this process (`SessionProgress.
  confirmFocus`) and the camera runs with `CONTROL_AF_MODE_OFF` at that value.
  On a camera without manual focus the step is done without action.
- **Exceptions:**
  - Autofocus never reports *settled* on a flat board: *Lock focus* is
    enabled as soon as the lens reports any focus distance.
  - The user wants another distance: *Autofocus* unlocks. If a calibration at
    the locked focus exists in this session, the app asks first, because the
    calibration and the laser plane are lost (section 5).
  - The step is reachable from every other step (P3). Unlocking or locking a
    different value invalidates steps 3 and 4.

### 3.3 Step 3: Calibrate (camera, board shape, gyro in one pass)

- **Known at entry:** board, locked focus.
- **Unknown:** the intrinsics at this focus, the board's shape in this
  placement, the gyro's clock offset and mount.
- **User does:** presses *Start*, then follows one target pose after the
  other (13 in all). Each pose is shown in the picture, not described in
  side names: a blue square drawn on the board must be brought into a fixed
  circle in the middle of the picture, and the circle's size is the distance;
  a level in a right-hand corner of the picture (top right below the
  buttons, else bottom right, smaller on a small screen, never over the
  circle) shows a ball for the phone's tilt and a ring where the ball must
  go. When the square and the ball sit in their rings, both turn green, a
  ring around the circle fills while the phone is held still (0.4 s), and
  the view is taken with a flash, a tick and a short vibration. The next
  pose appears only after that.
- **Laser:** off. While the step collects views or solves, the laser
  detector does not run and no laser points are drawn: whatever it would
  find on the board's print is no stripe.
- **Still:** the hold runs only on frames whose corners move at most
  75 px/s (at 1920 px; 50 px/s at the 1280 px analysis width), half the
  scan's limit: the rolling shutter shears a moving picture and a long
  exposure smears it, and both would go into K. Of the hold's frames the one
  that moved least is taken, since a hand's tremor passes through slower and
  faster moments. Known limit: a hand that trembles strongly (0.15° at
  ~10 Hz, the core's "shaky" e2e run) still shears every view by up to
  ~1 px, and f comes out up to ~0.7 % off (the same run without a rolling
  shutter: 0.06 %). The frames cannot measure a 10 Hz tremor at 30 fps;
  undoing the shear needs the gyro's rate at each row, which is not
  implemented.
- **Plan:** the first pose is square-on over the middle of the board; its
  distance (where the board is sharp) becomes the distance of every other
  pose. Four more square-on poses move the square to the four quarters of the
  board, so the board reaches every part of the picture. Aimed points stay at
  least 110 mm (half the picture's short side at 20 cm) from the board's
  edge, so the picture stays filled with the board and every pose yields
  enough corners. Eight poses are
  tilted 30° toward eight directions (the phone's top, bottom, left and right
  edges and its four corners), always with the square in the middle of the
  picture, so the tilted strip near the centre stays in focus. Tilts stay well
  inside the 40–45° that calibration guides (OpenCV's interactive calibration,
  mrcal, calib.io) treat as the useful limit.
- **Screen:** the panel says in one sentence what the pose asks, for example
  *Lower the phone's top edge about 30° toward the table, until the ball sits
  in its ring*. The sentence changes only with the pose. Below it, *Pose n
  of 13* (more after a rejected solve, see below; skipped poses are named)
  and three checks (square, distance, tilt) show which parts fit; a distance
  that does not fit reads *Closer* or *Farther*. At most one notice tells
  what keeps the view from being taken (board not found, blurred, hold
  still, more poses follow); a notice about one pose goes when the next
  pose comes. Every notice is held
  steady: it appears after 0.6 s, stays at least 2.5 s, and goes 0.8 s after
  its cause. A pose the user cannot reach can be skipped.
- **Steadiness:** whether the square, the distance and the tilt fit uses
  hysteresis (a fit is entered at 0.35 ring radii, 7 % of the distance and
  about 6° of tilt, and only left at 0.6 radii, 11 % and about 9°), so hand
  tremor never makes the screen flicker. A frame without the board changes
  nothing on screen; *board not found* comes only after 0.15 s without it,
  and the fits and the hold stay as they were until the board has been lost
  for 0.5 s, when the hold starts over. The ring keeps its place and size
  throughout. After a
  pause the pose must be held anew.
- **One solve for camera and board:** the camera and the board's shape
  depend on each other (a K solved for a flat board absorbs the warp, and a
  warp seen through the wrong K is wrong). So OpenCV's flat-board solve only
  starts one bundle adjustment of fx, fy, cx, cy, k1, k2, the board's height
  polynomial and every view's pose together (`fit_with_camera`). Its joint
  covariance gives the focal lengths' sigma (gate: 0.2 % of f) and the
  height's sigma over the covered board (gate: 0.25 mm), each including what
  the other leaves open. When the configured degree (3) is not pinned down,
  the highest lower degree that is (2: bowl, saddle, twist) is used. The shape
  from that solve is the board's measured shape: nothing more is collected for
  it, and the surface monitor only verifies it from then on (and re-measures
  it if the board is moved).
- **Next best poses:** when the focal length or the shape falls short, the
  same covariance picks the poses that help most (`calib_guide::next_view`).
  Every pose the user could hold (the plan's nine aimed points, square-on or
  tilted 30° or 35° toward eight sides, at the first pose's distance and
  turned as the user holds the phone) is scored by the corners it would show
  sharp (inside the picture and within ±10 % of the focus distance): their
  information is added to the solve's, and the worse of the focal and height
  shortfalls that remains is the score. The best two are asked for next
  (one when it already reaches both goals), with the same square, circle and
  level, and the notice says what is missing (*the board's shape is not
  measured well enough in one area* or *the poses were too alike*); the
  square on the board shows where. Up to four such rounds.
- **Done when all three hold:**
  1. a camera calibration was solved and saved in this session at the locked
     focus (`INTRINSICS_SAVED` with this focus; `K_OK`);
  2. the board shape for this placement is measured with that calibration
     (in the same solve; only when four rounds of next poses did not pin it
     down is it measured afterwards from views the surface monitor collects,
     with the frame size held while it does), and
  3. the gyro is calibrated, or the phone has no usable gyro (the state then
     says so).
  The step stays on screen with the same instruction until all three hold, so
  for the user it is one pass. Each part's progress is shown.
- **What a view is:** every corner gets a sharpness value; only sharp corners
  (edge width about 2 px or less) count, so a tilted view contributes its
  in-focus strip and the part outside the depth of field is left out. The
  first view needs most of its corners sharp, as it sets the distance. The
  solve runs once every pose is taken or skipped (at least 8 views) and must
  pass the RMS and focal-length gates.
- **Saved values:** per Leon's decision of 2026-11-28 the camera and the board
  are measured in every session. A saved calibration at the same focus is not
  offered in the guided flow. The camera's own reported intrinsics are only the
  start value of the solve; nothing phone-specific is built in, so the solve
  works on any phone from its own views.
- **Exceptions:**
  - Phone moving while the pose fits: the hold pauses and the notice says
    *hold the phone still*; the pose stays on screen.
  - Board blurred (phone left the locked distance): the view is not taken
    and the notice says so (only when everything else fits, so it is never
    one of several messages). The Focus step stays reachable.
  - Too few views because poses were skipped: the skipped poses come back
    once before anything else is asked.
  - Solve rejected: the focal length or the shape not pinned down brings the
    next best poses (above); too few views, RMS or an implausible K adds
    four more poses tilted 35°. Each says why; after four rounds it stops
    with the reason and offers *Start over* (a shape still not pinned down
    then no longer stops the camera from being saved). Never a loop that
    asks for views it cannot take.
  - App paused (Settings, home, screen off): collected views are kept; the
    camera reopens at the same analysis size so the set stays valid.
  - Focus, camera or board change: views are dropped and the user is told.
  - Board moved during the pass: the shape is re-measured; the calibration
    stays valid (it does not depend on the board placement).

### 3.4 Step 4: Laser

- **Known at entry:** board, focus, intrinsics, board shape, gyro.
- **Unknown:** the laser plane in this calibration's camera frame.
- **User does:** plugs the laser in, keeps the board empty, presses *Start*,
  holds the line still on the board, changes the phone's height and tilt
  between holds.
- **Screen:** progress (lines of target), one live hint (no laser line seen:
  is the laser plugged in and the colour setting right / board not found /
  out of focus / hold still), and the fit's state when it is not good enough
  yet.
- **Done when:** a plane was fitted and saved in this session through this
  session's calibration (`PLANE_SAVED`, `PLANE_OK`). It saves on its own when
  the plane is pinned down; *Force fit* saves it early with enough lines.
- **Saved values:** a plane is bound to the calibration it was fitted with.
  Since step 3 always produces a new calibration, a plane from an earlier
  session never fits and is not offered.
- **Exceptions:**
  - No laser line seen (not plugged in, wrong colour, detection off): the hint
    names the cause to check.
  - The fit is not good enough: the message says what to vary; the user may
    *Force fit*.
  - Something on the board (the object placed too early): the fit's inliers
    drop; the message asks whether the board is empty.
  - Focus or calibration change: lines are dropped, the plane is invalid.
  - Board shape changed (board moved): lines collected so far are dropped
    (they were met with the old shape); a saved plane stays valid.

### 3.5 Step 5: Scan

- **Known at entry:** everything above.
- **User does:** places the object on the board without moving the board,
  presses *Start*, sweeps the laser over the object while walking slowly
  around it, keeping part of the board in view; *Pause* / *Resume*; *Finish*
  saves; *Discard* throws away.
- **Screen:** point count, one live hint (board not found / out of focus / no
  laser line / points not kept and why), the motion correction state, the
  board shape state, the laser-plane check, photo state when photos are on.
- **Done when:** the user taps *Finish*; the session is written and copied to
  Download/EasyScanner. The flow shows the Saved step.
- **Exceptions:**
  - Board moved (the shape changed): the core stops the scan and closes the
    session (its points are in the old placement's frame); a note says so; the
    session's files are copied to Download.
  - Laser moved in its holder (on-board stripe off the plane): the scan pauses;
    a note says so; the user re-calibrates the laser (step 4) or resumes.
  - Cloud full: the scan stops; a note says so; only *Finish* goes on.
  - Any other change of section 5 that closes the session: a note names it
    and says the points went into the session's files. In expert mode a
    scan without a session has nowhere to keep its points: they are dropped,
    and the note says so too, also when the scan was paused.
  - Back while a scan session is open: asks *Finish / Discard / Keep scanning*.
  - App paused: the scan pauses and its cloud is checkpointed to disk; it
    resumes into the same session.
  - Process killed: on the next start the unsaved sessions are offered for
    copying to Download.

### 3.6 Saved

Shows where the scan was copied and what it holds, *Share PLY* and *New scan*.
*New scan* returns to step 5 with an empty cloud; steps 1–4 stay done.
A change that breaks a step before the scan (section 5) leaves Saved for
that step; the copy to Download carries on and reports in a note.

## 4. Navigation

1. The step on screen follows `Readiness.firstOpen`: a step that becomes done
   moves the flow on; a step that becomes undone (section 5) moves it back.
2. The step list (tap on the step label) shows all steps as done / current /
   to do. A tap opens any done step, the first open step, and always the
   Focus step (P3). Later steps say which step must be finished first.
3. *Back* opens the previous step; on step 1 and on Saved it leaves the app
   (except during an open scan session, see 3.5).
4. Opening a done step to redo it keeps it on screen until it completes again
   (the user is not pushed forward while redoing it).
5. Leaving a step stops what it runs (calibration collection, plane
   collection, scan) except the scan session, which only pauses.

## 5. Invalidation

| Event | Invalidates | The flow returns to |
|---|---|---|
| App process starts | everything (P1) | 1 |
| Board changed (here or in Settings) | 1–5, open scan session closed | 1 |
| Camera changed in Settings | 2–5, scan session closed | 2 |
| Focus unlocked or changed | 3–5, scan session closed | 2 |
| New camera calibration saved, or a saved one adopted (expert mode) | board shape (re-measured through the new K), laser plane, scan session | 3 (shape part) |
| Board moved (shape replaced) | shape re-measured automatically; laser lines in progress; scan session closed | stays (no step undone) |
| Laser moved (plane check) | scan paused | 5, with a hint to redo 4; step 4 then offers *Start*, not *Next* |
| Laser plane re-fitted | scan session with points closed | 5 |
| App paused and resumed | nothing | same step |

## 6. Persistence

| Value | Stored | Across app starts |
|---|---|---|
| Board selection | settings | kept, must be confirmed (step 1) |
| Focus lock | settings | reset to autofocus at start (P2) |
| Camera calibration (per camera and focus) | `intrinsics.json` | kept on disk, not used by the guided flow without a new solve |
| Board shape | `board_surface.json` | kept on disk, re-measured every session |
| Gyro calibration | memory | lost |
| Laser plane (per calibration) | `plane.json` | kept, invalid after a new calibration |
| Scan sessions | `sessions/` | unsaved ones offered for copying at start |

## 7. Platform and lifecycle exceptions

- **Camera permission denied:** a dialog explains why and opens the app's
  settings; *Ask again* asks again. No retry loop from `onResume`.
- **No back camera / camera service error:** a persistent note says so.
- **Another app takes the camera:** a persistent note; the camera reopens when
  free; the step's state is kept.
- **Analysis size refused:** the next smaller size is used, with a note.
- **Settings opened and closed:** the camera reopens with the new settings;
  section 5 applies to what changed; the focus lock of this session is
  re-applied, not reset (P2 applies to process starts only).
- **Expert mode toggled:** leaving it returns to the guided flow at
  `firstOpen` (a step being redone before is left; a finished scan's Saved
  step stays); calibrations saved in expert mode count as done in this
  session (they are the user's action in this process).
- **Laser not plugged in / ESP32 not connected:** only visible as *no laser
  line seen* in steps 4 and 5.

## 8. Tests

Every transition in sections 3–5 has a unit test of the pure logic (`Wizard`,
`SessionProgress`, focus decision, panel content) and, where the core decides,
an engine test. Every panel state of every step is rendered in a screenshot
test at Pixel 10 Pro size and at 360 × 640 dp, which fails if the essential
line (P6) lies outside the visible panel.
