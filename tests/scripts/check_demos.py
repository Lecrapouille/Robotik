#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
"""Play the scenarios and the factories of the plugins that are built.

The unit tests load four plugins. A change of the core may break the others
without a word: this script plays each scenario once, without a window, as
fast as possible, and fails when one does not end as its file says.

Usage: check_demos.py <host> <plugins folder> [plugin ...]
"""

import concurrent.futures
import os
import pathlib
import subprocess
import sys
import time

# What cannot end by itself, or needs something a build machine does not have.
SKIPPED = {
    "Webcam/look": "a USB camera",
    "Webcam/watch": "a USB camera",
}
LIMIT_S = 900


def play(host, file):
    """Play one file. Return its name, its exit code, its time and its text."""
    start = time.monotonic()
    try:
        done = subprocess.run(
            [host, "--headless", str(file)],
            capture_output=True,
            text=True,
            timeout=LIMIT_S,
            check=False,
        )
        code, text = done.returncode, done.stdout + done.stderr
    except subprocess.TimeoutExpired:
        code, text = "timeout", ""
    return code, time.monotonic() - start, text


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    host, root, wanted = sys.argv[1], pathlib.Path(sys.argv[2]), sys.argv[3:]
    files = []
    for file in sorted(root.glob("*/*/*.yaml")):
        plugin = file.relative_to(root).parts[0]
        role = file.name.split(".", 1)[1]
        if role not in ("scenario.yaml", "factory.yaml") or (
            wanted and plugin not in wanted
        ):
            continue
        name = f"{plugin}/{file.name.split('.', 1)[0]}"
        if name in SKIPPED:
            print(f"skipped  {name}: needs {SKIPPED[name]}")
            continue
        files.append((name, file))
    if not files:
        sys.exit(f"no scenario in {root}: build the plugins first")

    failed = []
    jobs = max(1, (os.cpu_count() or 2) // 2)
    with concurrent.futures.ThreadPoolExecutor(jobs) as pool:
        runs = {name: pool.submit(play, host, file) for name, file in files}
        for name, run in runs.items():
            code, elapsed, text = run.result()
            print(f"{'ok' if code == 0 else 'FAILED':8} {name} ({elapsed:.1f} s)")
            if code != 0:
                failed.append(name)
                print(f"         exit code {code}")
                print("\n".join("         " + line for line in text.splitlines()[-25:]))
    print(f"{len(files) - len(failed)} of {len(files)} scenarios pass")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
