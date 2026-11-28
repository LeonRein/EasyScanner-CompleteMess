# First test on the real scanner

A checklist for the first scan with the printed scanner: what to prepare,
what the app calibrates by itself, which steps need you, and what to bring
back so the pipeline can be tuned on real data.

| What | Who | When |
|---|---|---|
| Gyro mount (IMU→camera rotation) | app, automatic: from Android's sensor axes and `SENSOR_ORIENTATION`, refined against the board while you move | always |
| Gyro ↔ camera clock offset | app, automatic: fitted against the board poses | always |
| Rolling-shutter correction | app, automatic: from the gyro and the board poses | always |
| Board | you: pick the printed board, point the phone at it | once per board |
| Focus | you: lock it at the scanning distance | once, and after every focus change |
| Camera intrinsics | you move the phone, the app solves | once per focus |
| Laser plane (where the laser sheet lies) | you hold the stripe on the empty board at many heights and tilts, the app fits | after every camera calibration and whenever the laser moves in its holder (a scan pauses by itself when the stripe on the board leaves the saved plane) |

The laser is modelled as a flat sheet of light. Its shape is not
calibrated; the plane fit's RMS shows how flat it is.

## Before you start

- **Install the app**: the APK is an artifact of the newest green *Android
  build* run on `main` (Actions → the run → Artifacts →
  `easyscanner-debug-<commit>`). The artifact is a zip: unzip it on the
  computer and copy the APK to the phone (or `adb install -r <apk>`), then
  open it in Files and allow installs from that app; Play Protect may ask
  once. Builds from before the shared signing key need one uninstall first;
  from then on every build is signed with the same key, so a newer APK
  installs over an older one and keeps the calibrations.
- **Print a board**: `charuco/boards/charuco_A3_6x8_45mm.pdf` (or A4, or A2) at
  100 % ("Actual size"), check the 100 mm scale bar with a ruler, and glue
  the sheet flat onto something stiff. If the scale bar is off, enter the
  measured square and marker sizes in Settings → ChArUco board.
- **A reference object**: a ball of known diameter (a 40 mm table tennis
  ball, a steel ball) next to something with flat faces (a small box). The
  ball's radius is what the accuracy is scored on.

## Without the laser

1. **Board**: *Change board* and pick the printed board's preset (A2, A3
   or A4), then point the phone at it; *Board OK* becomes available once
   enough corners are found. Pick the exact preset: a smaller board than
   the print is found too (its rows are the first rows of the larger one),
   so the app warns when it sees markers that are not on the chosen board.
2. **Focus**: the camera starts on autofocus at every app start. Hold the
   phone just far enough from the board that the object would fit completely
   in the picture (the scanning distance), wait until it is sharp and lock
   the focus. The step list opens this step from any other step.
   Lock it about 35 cm above the board (a little closer for tall objects):
   with the main camera's f/1.7 lens, everything from about 30 to 43 cm
   then stays within 3 px of blur at 1920 px. Every later step happens in
   that range. The whole A2 board only fits the picture from about 38 cm
   on, and it does not need to: the camera calibration and the board
   shape work from part of the board.
3. **Camera**: Start, then move the phone around the board at varied tilts
   within the focus range, and hold it steady for a moment at each one: a
   moving phone blurs the corners, and the rolling shutter shears them into
   the calibration. The wizard moves on by itself once it is saved.
   Tilt the phone about 30° to each side: the solve waits until the board was
   seen from the left, the right, above and below, and the panel names the
   sides still missing. A rejected solve stops with its reason; *Add views*
   goes on with the views so far, *Start over* drops them.
   The RMS stays in the HUD's camera line (`calibrated <size> rms <x>px`);
   below 0.5 px is good.

Worth reporting: the camera RMS, the frame rate and resolution the HUD
shows, and anything that looks wrong (screenshots help).

## With the laser

4. **Flash the laser switch** (`firmware/README.md`) and check it on the
   computer: the laser lights up a second after plugging in. Without the
   firmware the MOSFET module keeps the laser off. The app does not switch
   the laser yet: it is on whenever the scanner is plugged into the phone,
   so unplug it for the camera calibration if the stripe gets in the way.
5. **Mount the laser**: start with the 90° module (focus 250 mm, the
   thinnest line at scanning distance). Turn it in its clamp so the stripe
   runs across the profile, not along it: a sheet of light that contains
   the line from the camera to the laser leaves depth unmeasurable. Tilt it
   so the stripe crosses the middle of the image at about 35 cm, then
   tighten the knob. Every later
   change of the laser in its holder needs a new laser plane (step 7).
6. **Connect** the scanner's USB-C to the phone. If Android asks which app
   should open the USB device, dismiss it.
7. **Laser plane**: Start, then hold the stripe on the *empty* board and
   change the phone's height (within the focus range) and tilt between
   holds. Sliding the phone sideways over the board adds nothing: the
   stripe then lies on the same line in the camera's frame. The plane is
   saved once its tilt and offset are pinned down (one sigma at most 0.1°
   and 0.3 mm, about 40 well-spread lines), not at the first fit
   (`SAVED plane | rms <x> mm, tilt ±<y>°, offset ±<z> mm` in the laser
   step's messages). Note the numbers; the phone scan in the README had an
   RMS of 0.35 mm, lower is better.
8. **Scan**: put the objects on the board, Start, and sweep the stripe over
   them slowly (the scan gate keeps frames below 120 mm/s and 25 °/s) while
   walking around them; keep part of the board in view and stay in the
   focus range. 30–60 s is plenty. Finish. If the scan pauses with *the
   laser line on the board no longer matches the laser calibration*, the
   laser moved in its holder: calibrate the laser plane again.
   Dim room light makes the red stripe easier to find. While scanning, the
   HUD shows the frames the gate kept and rejected (counted only while the
   stripe hits the scan volume) and the gyro state: it goes from
   *calibrating (turn the phone)* to *calibrated (…)* once the phone has
   turned a little; *off* means the camera does not share the gyro's clock
   and the gyro is not used. On a Pixel, stay on the main camera (camera 0).

## What to bring back

Finish copies the session to `Download/EasyScanner/<yyyyMMdd-HHmmss>/` on the phone
(visible from a computer over USB):

| File | What it is for |
|---|---|
| `scan.ply` | the cloud, Z up over the board: `scan_bench eval-ply scan.ply --radius <ball radius mm>` |
| `recording.jsonl` | every scanning frame's corners, pose, stripe pixels and timing, plus the gyro: replayed offline with `scan_bench eval` (see [accuracy-benchmark.md](accuracy-benchmark.md)) |
| `session.json`, `photos.jsonl`, `photos/` | the camera model and the posed photos |

`recording.jsonl` grows by about 20–40 MB per minute of scanning; it can be
switched off in Settings → Diagnostics → *Save raw scan data*. A
resolution switch continues the same recording. Also note the calibration numbers
(camera RMS, laser-plane RMS) and the ball's true diameter.
