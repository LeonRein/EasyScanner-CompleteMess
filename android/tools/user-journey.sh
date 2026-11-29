#!/usr/bin/env bash
# The user journey (app/src/test/.../journey/UserJourneyTest) on this
# machine, for whatever is checked out: builds the core for the host with
# the `sim` feature, runs the journeys on the JVM (Robolectric; no device or
# emulator needed) and makes a video per journey.
#
#   android/tools/user-journey.sh [--strict] [--only careful|shaky|close-up|wandering]
#
# Needs: a JDK 17, the Android SDK (the platform and build-tools that
# app/build.gradle.kts pins; ANDROID_HOME or android/local.properties), Rust, libclang, and a host
# OpenCV 4.7+ with objdetect: the system's (found through pkg-config, e.g.
# Arch's `opencv` package), or a build of its own given by
#   OPENCV_PREFIX=<install prefix>   (lib/ and include/opencv4/ below it;
#                                     tools/build-host-opencv.sh makes one)
# ffmpeg is optional (videos).
#
# Results: android/app/build/journey/<journey>/{report.md, findings.json,
# timeline.jsonl, moments/, frames/, journey.mp4}. --strict fails on any
# blocking finding.
set -euo pipefail

android="$(cd "$(dirname "$0")/.." && pwd)"
strict=false
filter='*UserJourneyTest*'
while [ $# -gt 0 ]; do
  case "$1" in
    --strict) strict=true ;;
    --only)
      shift
      case "${1:-}" in
        careful) filter='*UserJourneyTest.aCarefulPerson*' ;;
        shaky) filter='*UserJourneyTest.aShakyPerson*' ;;
        close-up) filter='*UserJourneyTest.aPersonWhoLockedTheFocusCloseUp*' ;;
        wandering) filter='*UserJourneyTest.aWanderingPerson*' ;;
        *) echo "--only takes careful, shaky, close-up or wandering" >&2; exit 2 ;;
      esac
      ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
  shift
done

if [ -n "${OPENCV_PREFIX:-}" ]; then
  export OPENCV_LINK_LIBS=opencv_core,opencv_imgproc,opencv_calib3d,opencv_features2d,opencv_flann,opencv_objdetect
  export OPENCV_LINK_PATHS="$OPENCV_PREFIX/lib"
  export OPENCV_INCLUDE_PATHS="$OPENCV_PREFIX/include/opencv4"
  export LD_LIBRARY_PATH="$OPENCV_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
else
  # the system's OpenCV, which the opencv crate finds through pkg-config
  version="$(pkg-config --modversion opencv4 2> /dev/null)" || {
    echo "no OpenCV found: install the system's (pkg-config opencv4) or set OPENCV_PREFIX" >&2
    exit 1
  }
  if [ "$(printf '%s\n4.7.0\n' "$version" | sort -V | head -n 1)" != 4.7.0 ]; then
    echo "OpenCV $version is too old for the ChArUco detector (4.7+): set OPENCV_PREFIX to a newer build" >&2
    exit 1
  fi
fi

# the debug app's core features (the journey runs the debug build), plus the simulation
debug="$(sed -n 's/^ *"debug" to listOf(\(.*\)),.*/\1/p' "$android/app/build.gradle.kts" | tr -d '" ')"
echo "== core with the simulation and the debug features ($debug), for the host"
(cd "$android/core" && cargo build --locked -p easyscanner-core --features "sim,$debug" --release)

echo "== journeys"
# no ABIs: the unit tests need no Android build of the core
(cd "$android" && ./gradlew :app:testDebugUnitTest --tests "$filter" \
  -Peasyscanner.journeyLib="$android/core/target/release" \
  -Peasyscanner.journeyStrict="$strict" \
  -Peasyscanner.abis=)

out="$android/app/build/journey"
if command -v ffmpeg > /dev/null; then
  for d in "$out"/*/; do
    [ -d "$d/frames" ] || continue
    ffmpeg -loglevel error -y -framerate 5 -pattern_type glob -i "$d/frames/*.jpg" \
      -vf "scale=trunc(iw/2)*2:trunc(ih/2)*2" -c:v libx264 -pix_fmt yuv420p "$d/journey.mp4"
  done
fi
for d in "$out"/*/; do
  echo "== $(basename "$d"): $d"
  head -n 8 "$d/report.md" 2>/dev/null || true
done
