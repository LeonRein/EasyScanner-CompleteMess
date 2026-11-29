#!/usr/bin/env bash
# The release APK contains no development aid (docs/workflow.md, P12): no
# code or resource of Record sessions (recording.jsonl, calibration.jsonl,
# frame dumps), the debug HUD, the field tape or expert mode, in the Rust
# core or in the app. Without their code, a release build cannot write
# their files.
#
# Usage: release-has-no-dev-aids.sh [--known-deviation] <release.apk>
#
# --known-deviation holds the check as a strict expected failure while
# section 11 lists the deviation (items 8 and 20): it fails when the APK is
# clean, so the flag is removed once the deviation is fixed.
set -euo pipefail

expect_failure=false
if [ "${1:-}" = --known-deviation ]; then
  expect_failure=true
  shift
fi
apk=$1
work=$(mktemp -d)
unzip -q -o "$apk" 'lib/*' 'classes*.dex' 'res/*' resources.arsc -d "$work"

# what names a development aid in the APK's strings (UTF-8 and UTF-16)
patterns=(
  'recording\.jsonl'
  'calibration\.jsonl'
  'field.?tape'
  'record_sessions'
  'debug_overlay'
  'expert_mode'
  'Lcom/rawmechatronics/easyscanner/(DebugHud|ExpertPanels|FieldTape)'
)
found=0
while IFS= read -r -d '' f; do
  for p in "${patterns[@]}"; do
    hits=$({ strings -a "$f"; strings -a -el "$f"; } | grep -Eio "$p" | sort -u || true)
    if [ -n "$hits" ]; then
      echo "${f#"$work"/}: $(tr '\n' ' ' <<<"$hits")"
      found=1
    fi
  done
done < <(find "$work" -type f -print0)

if [ "$found" = 1 ]; then
  echo "the release APK contains development aids (P12)"
  if $expect_failure; then echo "expected: docs/workflow.md section 11 lists this deviation"; exit 0; fi
  exit 1
fi
echo "the release APK contains no development aid"
if $expect_failure; then
  echo "::error::the deviation is fixed: remove --known-deviation from the call"
  exit 1
fi
