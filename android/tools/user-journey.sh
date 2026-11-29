#!/usr/bin/env bash
# The user journey (app/src/test/.../journey/UserJourneyTest) on this
# machine, for whatever is checked out: builds the core for the host with
# the `sim` feature, runs the journeys on the JVM (Robolectric; no device or
# emulator needed) and makes a video per journey.
#
#   android/tools/user-journey.sh [--strict] [--only careful|shaky]
#
# Needs: a JDK 17, the Android SDK (platform android-36, build-tools 36.1.0;
# ANDROID_HOME or android/local.properties), Rust, libclang, and a host
# OpenCV 4.7+ with objdetect (README -> Toolchain -> host OpenCV), given by
#   OPENCV_PREFIX=<install prefix>   (lib/ and include/opencv4/ below it)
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
        *) echo "--only takes careful or shaky" >&2; exit 2 ;;
      esac
      ;;
    -h|--help) sed -n '2,18p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
  shift
done

: "${OPENCV_PREFIX:?set OPENCV_PREFIX to a host OpenCV 4.7+ install (README -> Toolchain)}"
export OPENCV_LINK_LIBS=opencv_core,opencv_imgproc,opencv_calib3d,opencv_features2d,opencv_flann,opencv_objdetect
export OPENCV_LINK_PATHS="$OPENCV_PREFIX/lib"
export OPENCV_INCLUDE_PATHS="$OPENCV_PREFIX/include/opencv4"
export LD_LIBRARY_PATH="$OPENCV_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

echo "== core with the simulation, for the host"
(cd "$android/core" && cargo build --locked -p easyscanner-core --features sim --release)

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
