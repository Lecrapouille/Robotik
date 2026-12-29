#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. It is available under the GNU GPL v3 or,
# for users who cannot use the GPL, under a commercial license.
# See LICENSING.md for details.
"""Check that the robot library (librobotik-runtime) compiles without exceptions.

A hard real-time program is often built with -fno-exceptions: a throw has no
bounded duration and needs memory. The sources of runtime (Common, Hal, Robot)
therefore never throw themselves. A mistake in the calling code is checked by
an inline function of a header, which calls robotik::raise: it throws where
the caller has exceptions (the simulator, the tests) and aborts where it has
none (doc/architecture/14-the-real-time-core.md).

What it checks, with the flags of compile_commands.json (run make first):

- every source file of runtime, and every public header of runtime compiled alone,
  passes -fsyntax-only -fno-exceptions;
- no source file of runtime calls robotik::raise itself: the caller decides, so the
  check belongs in a header.

The files in WAIT still throw, or include a third party that throws; each one
has its line in ROADMAP-TEMPS-REEL.md ("Errors without exceptions").

Usage: check_no_exceptions.py [repository root]. Exit with code 1 when a file
breaks a rule.
"""
import json
import pathlib
import re
import shlex
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

LAYERS = ("Common", "Hal", "Robot")
# Sources that keep exceptions for now, and why.
WAIT = {
    "src/runtime/Robot/Kinematics.cpp": "Pinocchio throws in its headers",
    "src/runtime/Robot/Motion/Ruckig/RuckigLaw.cpp": "Ruckig throws in its headers",
    "src/runtime/Robot/RobotModelFile.cpp": "an URDF that cannot be read throws",
}


def compile_flags(root: pathlib.Path):
    """The flags and folder of each source of runtime, from compile_commands.json."""
    database = root / "compile_commands.json"
    if not database.exists():
        sys.exit(f"{database} not found: run make first")
    found = {}
    for entry in json.loads(database.read_text()):
        path = pathlib.Path(entry["directory"], entry["file"]).resolve()
        try:
            relative = path.relative_to(root).as_posix()
        except ValueError:
            continue
        if not relative.startswith("src/runtime/"):
            continue
        arguments = entry.get("arguments") or shlex.split(entry["command"])
        flags = []
        skip = False
        for argument in arguments[1:]:
            if skip:
                skip = False
                continue
            if argument in ("-o", "-MF", "-MT", "-MQ"):
                skip = True
                continue
            if argument == "-c" or argument.startswith("-M") or argument == entry["file"]:
                continue
            if argument.endswith((".cpp", ".cc")):
                continue
            flags.append(argument)
        found[relative] = (arguments[0], flags, entry["directory"])
    return found


def run(job):
    """Compile one file without exceptions; return the first errors."""
    name, compiler, flags, folder, path, header = job
    command = [compiler, *flags, "-fsyntax-only", "-fno-exceptions", "-w"]
    if header:
        command += ["-x", "c++"]
    command.append(str(path))
    result = subprocess.run(command, cwd=folder, capture_output=True, text=True)
    if result.returncode == 0:
        return name, []
    errors = [line for line in result.stderr.splitlines() if "error" in line]
    return name, errors[:3] or result.stderr.splitlines()[:3]


def main() -> int:
    root = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
    sources = compile_flags(root)
    if not sources:
        sys.exit("no source of runtime in compile_commands.json: run make first")
    jobs = []
    for name, (compiler, flags, folder) in sorted(sources.items()):
        if name not in WAIT:
            jobs.append((name, compiler, flags, folder, root / name, False))
    # A header alone, with the flags of any of its sources.
    compiler, flags, folder = next(iter(sources.values()))
    for layer in LAYERS:
        for header in sorted((root / "include/RobotIK" / layer).rglob("*.hpp")):
            name = header.relative_to(root).as_posix()
            jobs.append((name, compiler, flags, folder, header, True))

    broken = 0
    with ThreadPoolExecutor() as pool:
        for name, errors in pool.map(run, jobs):
            if errors:
                broken += 1
                print(f"{name}: does not compile without exceptions")
                for line in errors:
                    print(f"    {line[:200]}")

    call = re.compile(r"\braise\s*<")
    for name in sorted(sources):
        if name in WAIT:
            continue
        for number, line in enumerate((root / name).read_text().splitlines(), 1):
            if call.search(line) and not line.lstrip().startswith("//"):
                broken += 1
                print(f"{name}:{number}: calls raise; put the check in a header")

    for name, why in WAIT.items():
        print(f"waits: {name} ({why})")
    print(f"{len(jobs)} files compiled without exceptions, {broken} broken")
    return 1 if broken else 0


if __name__ == "__main__":
    sys.exit(main())
