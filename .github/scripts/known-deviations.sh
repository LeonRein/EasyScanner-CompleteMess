#!/usr/bin/env bash
# Runs the engine's known-deviation tests (docs/workflow.md, section 11):
# the tests marked #[ignore = "spec §11.N …"], which fail until the code
# catches up with the specification. They are expected failures, held
# strictly:
#
# - a deviation test that fails is expected; it is listed in the summary;
# - a deviation test that passes means the deviation is fixed: this script
#   fails, so its mark is removed and the test joins the normal suite;
# - a build failure fails the script.
#
# Otherwise it only reports: a known deviation is no failure of the build.
#
# Run from android/core, with the host OpenCV set up.
set -uo pipefail

log=$(mktemp)
cargo test --locked -p easyscanner-core -- --ignored 2>&1 | tee "$log"
status=${PIPESTATUS[0]}

passed=$(grep -E '^test .* \.\.\. ok$' "$log" | sed -E 's/^test (.*) \.\.\. ok$/\1/')
failed=$(grep -E '^test .* \.\.\. FAILED$' "$log" | sed -E 's/^test (.*) \.\.\. FAILED$/\1/')

if ! grep -qE '^test result:' "$log"; then
  echo "::error::the deviation tests did not run (exit $status)"
  exit 1
fi

summary=${GITHUB_STEP_SUMMARY:-/dev/stdout}
{
  echo "### Known deviations (docs/workflow.md, section 11)"
  echo
  echo "Still deviating (expected to fail): $(grep -c . <<<"$failed")"
  sed 's/^/- `/; s/$/`/' <<<"$failed" | grep -v '^- ``$'
  if [ -n "$passed" ]; then
    echo
    echo "**Fixed, remove their \`#[ignore]\` mark:**"
    sed 's/^/- `/; s/$/`/' <<<"$passed"
  fi
} >> "$summary"

if [ -n "$passed" ]; then
  while read -r t; do echo "::error::deviation test $t passes: the deviation is fixed, remove its #[ignore] mark"; done <<<"$passed"
  exit 1
fi
