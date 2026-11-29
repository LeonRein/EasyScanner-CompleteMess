# Field tape: real sessions for development

The synthetic tests show that the code does what it was designed to do. They
cannot show what a real phone, a real print and a real hand do to it. The
field tape closes that gap: a debug build records a real session, a computer
summarises it, plays it back through the engine, and keeps the frames that
show a problem as a fixed regression case.

It is a development aid. Only **debug builds** have it (the cargo feature
`field-tape` and the app's `src/debug` source set); a release build contains
none of its code. It sits outside the guided flow and outside the step ×
component matrix of [workflow.md](workflow.md) (section 9, notes): it records
what the engine is given and says, and changes nothing the engine decides.

## Recording on the phone

1. Settings → *Development (debug build)* → **Field tape** (on by default in debug builds: every real test is a regression source).
   From the next return to the scanner, every session is recorded.
2. Use the app as usual. When something goes wrong or looks odd, tap the
   **red flag** over the picture (*Mark problem*). The full frames of the
   last 3 s and the next 1 s are saved with the mark.
3. Nothing has to be saved by hand. Each time the app goes to the
   background (home, Settings, screen off) the tape is closed, its summary
   written, and it is saved as one zip in `Download/EasyScanner/tapes/`; a
   new tape starts on return. Upload the zips as they are. A long press on
   the flag → *Save tapes to Downloads* does the same at once.

Diagnostics must be complete exactly when things fail, so the tape is
written failure-first:

- every record reaches the file when it happens (written through, no
  buffer), so a killed or crashed app loses at most the line it was writing;
- a tape the app left open (killed, crashed, force-stopped) is closed at
  the next start: the cut-off line is dropped, an `end` saying so is added,
  the summary written, and the tape saved to Downloads like any other;
- `summary.md` is brought up to date at every step change and every
  automatic mark, so a tape pulled off the phone mid-session says what
  happened up to then;
- the recorder marks by itself, with a clip, when a camera calibration
  solve is not accepted (refused, or more poses asked for), the engine
  stops a scan, or a call fails: at most 6 times a tape, 20 s apart. A state
  the engine was already in when the tape started is no new mark.

### What is recorded, and what it costs

| what | when | size |
|---|---|---|
| configuration, commands and their replies, gyro samples | always | small |
| each frame's clock, engine time and result header (all slots) | every frame | ~0.7 MB/min |
| each frame's overlay layers | once a second, and every clip frame | small |
| status messages, guided step, panel text, notices, taps, pause/resume | when they change | small |
| a luma thumbnail (1/4 size) | once a second | ~2 MB/min |
| full frames (I420, lossless, stored as a grey PNG `width × height·3/2`) | 3 s before and 1 s after a mark; at most 8 clips | ~2 MB per megapixel |

The frames before a mark are held in memory only (up to 600 MB, so fewer
seconds at large frame sizes). The app keeps the newest 5 unsaved tapes and
deletes a tape once its zip is saved.

## On the computer

Unzip the tape, then (with the host OpenCV of README → Toolchain):

```sh
cd android/core
T="cargo run --release -p easyscanner-core --features field-tape --bin tape --"
$T summary  path/to/tape-20261129-101500    # what to look at first
$T timeline path/to/tape-20261129-101500    # every event
$T replay   path/to/tape-20261129-101500    # this build vs the phone
$T trim     path/to/tape-… cases/new-case --mark 2 --every 3
$T corpus   android/tests/field-corpus [--update]
```

### The summary

Written next to the tape when it is finished (`summary.md`), so it is in the
zip, and printed anew by `tape summary`. It has:

- **Marks**, each with the events 5 s around it and the step it was in;
- **Problems the records show** by themselves: errors, refused calibrations,
  stopped scans, foreign markers, warning notices, pauses over 2 s, frames
  slower than 50 ms;
- **Steps**: time, frames and how often the board was seen, per step;
- **Frames**: frame rate, engine time, exposure, frame sizes;
- **Calibration targets**: per target, time on screen, aligning and
  holding, captures, and how long each check (aim, range, tilt, still, sharp)
  kept the target from fitting;
- the **timeline**: steps, panel texts, notices, taps, commands, setting
  changes, status messages, engine state changes (settled, so one-frame
  flicker is not listed), engine events, frame-size changes, gaps, marks.

### The replay

The engine starts from the tape's snapshot of its saved files and the
configuration in force, and gets every configuration, command and gyro batch
in the phone's order. Frames with pixels (the clips) are processed; the
others are skipped as dropped. Per compared slot the report shows how many
frames agreed, the largest difference, and the first frame that differed.

- **Pixel slots** (corners, markers, stripe points, sharp corners) depend on
  the frame alone: the same engine must give the same values. `tape replay`
  fails when one differs.
- **State slots** (calibration, pose, gyro, shape, gate) depend on what the
  engine collected before. They agree only where the replay saw the frames
  that built that state: a clip from the session's start, or a tape with
  every frame in clips.
- Background jobs (calibration solve, shape fit) finish after a different
  number of frames than on the phone, since the replay does not run in real
  time: state slots may differ around them.

A newer engine replaying an older tape shows what a change does on real
frames: that is the point of keeping tapes.

## Corpus

**Privacy:** a real recording's frames, clips and thumbnails may show the
user's home, and the corpus is in the public repository. They never go in:
`tape trim` keeps pixels only of a simulated tape (the engine tests mark
theirs `"source": "simulation"` in the header's `app`), so a real tape
becomes an image-free case of its records (commands, headers, events,
marks), and `tape corpus` fails a real case that holds any image file.
Real tapes and calibration records themselves are git-ignored.

`android/core/android/tests/field-corpus/` holds real cases that every build
must replay as expected; the engine tests replay them in CI
(`field_corpus_replays_as_expected`). It grows by problems, not by
recordings: a recording earns a case only when it shows a failure no case
covers yet.

1. `tape trim <tape> <corpus>/<name> --mark N [--every K]`: the records of
   the mark's clip (a simulated tape's also with every K-th frame's
   pixels). A case may hold at most 8 MB.
2. Write `<case>/case.json`: what it shows and where it came from, and the
   checks that state the expected behaviour:

   ```json
   {
     "about": "Leon 2026-11-30: board lost at a steep tilt, target 7",
     "checks": [
       { "check": "slot_share", "slot": "DETECTED", "min": 1, "share": 0.9 },
       { "check": "slot_share", "slot": "N_CORNERS", "frames": [120, 140], "min": 12 },
       { "check": "story_lacks", "text": "CALIB_EXHAUSTED = 1" }
     ]
   }
   ```

   `slot_share`: on at least `share` (default 1) of the replayed frames in
   `frames` (default all), `slot` lies in `min..=max`. `story_contains` /
   `story_lacks`: an engine event line, as `tape timeline` prints it.
3. `tape corpus <corpus> --update` writes `baseline.json`, the pixel slots
   of every replayed frame. From then on any change of them fails the case
   until the baseline is updated again: what the engine sees in real frames
   changes only as a reviewed diff.

A case's checks fail first; once the fix is in, they pass and stay passing.

## Format

A tape is a directory (`scan_algo::tape`):

| path | what |
|---|---|
| `tape.jsonl` | JSON lines, one record each, tagged by `kind`, in the order they happened |
| `clips/<clip>/<seq>.png` | full frames: packed planar I420 as an 8-bit grey image `width × height·3/2` (luma, then U, then V) |
| `thumbs/<seq>.png` | the luma plane at 1/4 size |
| `summary.md` | the summary, when the tape was finished |

Records: `header` (version, start time, app and phone, settings, the
engine's frame count before the tape, the configuration in force, the
snapshot of the engine's saved files, and the names of the build's header
slots, command codes, event bits and coded values), `configure`, `command`,
`gyro`, `frame`, `messages`, `app`, `mark`, `clip`, `error`, `end`. Times are
milliseconds since the tape started; frames also carry their sensor clock.

The header's name tables make a tape readable by later builds whatever slots
they add. `version` changes only when a record changes meaning; new fields
(with defaults) and new kinds keep it, and readers skip kinds they do not
know. A tape cut off mid-line (the app was killed) reads up to its last
whole line; it has no `end` record.

A slot added to `frame_out::h` must be added to `tape::names::slots` too; a
test checks the table covers every slot.

## Limits

- Only clip frames can be replayed. A whole session at full rate would be
  tens of GB; marks keep the tape small enough to upload and to read.
- The replay does not reproduce the phone's thread timing (background jobs).
- Thumbnails are for looking, not for the engine.
