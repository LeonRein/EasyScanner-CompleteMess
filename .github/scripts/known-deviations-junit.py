#!/usr/bin/env python3
"""The app's known-deviation tests (docs/workflow.md, section 11; the
KnownDeviation category), held as strict expected failures like the
engine's (known-deviations.sh): a failing one is expected and listed, a
passing one means the deviation is fixed and fails this check, so its
category is removed.

Usage: known-deviations-junit.py <dir with TEST-*.xml> ...
"""

import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def main(dirs: list[str]) -> int:
    failing, passing = [], []
    for d in dirs:
        for report in sorted(Path(d).glob("**/TEST-*.xml")):
            for case in ET.parse(report).getroot().iter("testcase"):
                name = f"{case.get('classname')}.{case.get('name')}"
                if case.find("skipped") is not None:
                    continue
                broken = case.find("failure") is not None or case.find("error") is not None
                (failing if broken else passing).append(name)
    if not failing and not passing:
        print("::error::no known-deviation test ran")
        return 1
    lines = ["### Known deviations of the app (docs/workflow.md, section 11)", ""]
    lines += [f"Still deviating (expected to fail): {len(failing)}"] + [f"- `{n}`" for n in failing]
    if passing:
        lines += ["", "**Fixed, remove their `KnownDeviation` category:**"] + [f"- `{n}`" for n in passing]
    with open(os.environ.get("GITHUB_STEP_SUMMARY", "/dev/stdout"), "a", encoding="utf-8") as out:
        out.write("\n".join(lines) + "\n")
    for n in passing:
        print(f"::error::deviation test {n} passes: the deviation is fixed, remove its KnownDeviation category")
    return 1 if passing else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
