#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. It is available under the GNU GPL v3 or,
# for users who cannot use the GPL, under a commercial license.
# See LICENSING.md for details.
"""Use the compiler to check which library layers each file can access.

The allowed dependencies are listed in LAYERS below. The layers follow the
four libraries: Common < Hal < Robot is librobotik-runtime (what runs on the
robot); Autonomy and Mission form librobotik-autonomy. Backends, Sim (scenes,
files), Cell and Package form librobotik-simulation. Cell and Autonomy
use Robot independently. Package combines Cell and Mission and adds
files and plugins. Viewer (librobotik-viewer) draws a simulation with the
Compages renderer; no other layer may include it, so a program without a
screen carries no OpenGL.

Common contains shared helpers. Hal defines the interfaces for motor drivers
and physics engines. Backends implements those interfaces. Robot runs one
robot. Cell runs robots and objects in shared physics. Autonomy makes
decisions from estimates. Mission runs a job. Package reads files and plugins.
Each layer works without the layers above it.

Compile each source and header separately with -fsyntax-only. Expose only
its allowed include folders. An include from a forbidden layer then gives
a compiler error. This also finds headers with missing includes of their own.

Cell and Autonomy cannot include each other. Autonomy also cannot include
Backends or Robot/RobotRuntime.hpp. Robot (with RoboticCell, the cell of
real robots) sees neither Backends nor Sim. A skill therefore cannot read actual
simulated positions, call the physics engine or change measurements.
It can use only its robot API and estimates.

Usage: check_layers.py [repository root]. Exit with code 1 for a broken rule.
"""
import json
import os
import pathlib
import shlex
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

# Each layer and the layers it may include (itself included).
LAYERS = {
    # librobotik-runtime: what runs on the robot.
    "Common": ["Common"],
    "Hal": ["Common", "Hal"],
    "Robot": ["Common", "Hal", "Robot"],
    # librobotik-autonomy: what decides, on real robots as in a simulation.
    "Autonomy": ["Common", "Hal", "Robot", "Autonomy"],
    "Mission": ["Common", "Hal", "Robot", "Autonomy", "Mission"],
    # librobotik-simulation: engines, scenes, cells, simulated missions,
    # files.
    "Backends": ["Common", "Hal", "Backends"],
    "Sim": ["Common", "Hal", "Backends", "Robot", "Sim"],
    "Cell": ["Common", "Hal", "Backends", "Robot", "Sim", "Cell"],
    "Package": ["Common", "Hal", "Backends", "Robot", "Sim", "Cell",
                "Autonomy", "Mission", "Package"],
    # librobotik-viewer: the 3D view of a simulation (Compages renderer,
    # OpenGL). No other layer lists it: nothing below includes it.
    "Viewer": ["Common", "Hal", "Backends", "Robot", "Sim", "Cell",
               "Autonomy", "Mission", "Package", "Viewer"],
}
# Folders of each layer, under the names that the public headers use
# (include/RobotIK/<folder>/). Keep the compiler boundaries inside Simulation
# too. A backend must still build without Robot.
SIMULATION = {
    "Backends": ("Backends",),
    "Sim": ("Scene", "Assets", "Config"),
    "Cell": ("Cell",),
    "Package": ("Package", "Story", "Faults", "Learning", "Scenario"),
}
FOLDERS = {layer: ["Simulation/" + name for name in names]
           for layer, names in SIMULATION.items()}
for layer in LAYERS:
    FOLDERS.setdefault(layer, [layer])
# Where the sources and the private headers of these folders are: one folder
# of src/ for each library. The first match wins: Mission is inside autonomy/.
LIBRARIES = {
    "src/runtime/": "",
    "src/autonomy/Mission/": "Mission/",
    "src/autonomy/": "Autonomy/",
    "src/simulation/": "Simulation/",
    "src/viewer/": "Viewer/",
}


def public_name(path):
    """Name a file from its layer folder: src/autonomy/Beliefs.cpp and
    include/RobotIK/Autonomy/Beliefs.hpp are both in Autonomy/."""
    if path.startswith("include/RobotIK/"):
        return path.removeprefix("include/RobotIK/")
    for folder, name in LIBRARIES.items():
        if path.startswith(folder):
            return name + path.removeprefix(folder)
    # Not checked is not the same as correct.
    sys.exit(f"check_layers: no library for {path}: add its folder to "
             "LIBRARIES")


def layer_of(rel):
    """Find the logical layer of a public or private file."""
    for layer, folders in FOLDERS.items():
        if any(rel.startswith(folder + "/") for folder in folders):
            return layer
    if "/" in rel:
        sys.exit(f"check_layers: no layer for {rel}")
    return None  # The umbrella header includes every layer.


# Parts of a layer that must not see some files of the layers they see. A
# part is a folder (Autonomy) or a file name without extension; a hidden
# entry that ends with / hides a whole folder.
HIDDEN = {
    "Autonomy": ["Robot/RobotRuntime.hpp"],
}


def is_hidden(rel, hidden):
    """Tell whether the file rel (from the layer folders) is in the hidden list."""
    return any(rel == h or (h.endswith("/") and rel.startswith(h))
               for h in hidden)


def is_library(folder):
    """Tell whether an include folder of make holds the headers of RobotIK."""
    return os.path.normpath(folder) in ("src", "include")


def compile_flags(root, target="robotik-simulation"):
    """Read the compiler options of a target in compile_commands.json, which
    'make compile-commands' writes: the language version, the definitions and
    the include paths of its dependencies. The default target sees every
    layer."""
    database = root / "compile_commands.json"
    if not database.exists():
        sys.exit("check_layers: no compile_commands.json: "
                 "run 'make compile-commands'")
    for entry in json.loads(database.read_text()):
        words = entry.get("arguments") or shlex.split(entry["command"])
        if any(f"/obj/{target}/" in word for word in words):
            break
    else:
        sys.exit(f"check_layers: no source of {target} in {database}")
    compiler = [w for w in words if not w.endswith("ccache")][0]
    flags, keep = [], False
    for word in words:
        if keep:
            flags.append(word)
            keep = False
        elif word in ("-isystem", "-include"):
            flags.append(word)
            keep = True
        elif word.startswith(("-std=", "-D")) or (
                word.startswith("-I") and not is_library(word[2:])):
            flags.append(word)
    return compiler, flags


def part_of(rel):
    """Return the matching HIDDEN group for a file, or its layer when no group matches."""
    for part in HIDDEN:
        if rel.startswith(part + "/") or rel.startswith(part + "."):
            return part
    return layer_of(rel)


def library_files(root):
    """List the sources and the headers of the libraries: each path, from the
    root of the project, and its name from its layer folder."""
    files = []
    for side in ("include/RobotIK", "src"):
        for path in sorted((root / side).rglob("*")):
            if path.suffix not in (".hpp", ".h", ".cpp"):
                continue
            where = path.relative_to(root).as_posix()
            files.append((where, public_name(where)))
    return files


def stage(root, build, files, part):
    """Link the files that a part may see in a folder of its own, and return
    this folder. The links are one per file: a path with .. stays inside."""
    allowed = LAYERS[part if part in LAYERS else layer_of(part + "/")]
    hidden = set(HIDDEN.get(part, []))
    top = build / "layers" / part.replace("/", "_")
    if top.exists():
        subprocess.run(["rm", "-rf", str(top)], check=True)
    for where, name in files:
        if layer_of(name) in allowed and not is_hidden(name, hidden):
            link = top / where
            link.parent.mkdir(parents=True, exist_ok=True)
            link.symlink_to(root / where)
    return top


def main():
    root = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
    build = root / "build" / "linux-gcc-debug"
    compiler, flags = compile_flags(root)

    jobs = []
    staged = {}
    files = library_files(root)
    for where, name in files:
        if layer_of(name) not in LAYERS:
            continue
        part = part_of(name)
        if part not in staged:
            staged[part] = stage(root, build, files, part)
        jobs.append((where, part))

    def check(job):
        where, part = job
        top = staged[part]
        command = [compiler, "-fsyntax-only", "-w", "-x", "c++"] + flags
        command += [f"-I{top}/include", f"-I{top}/src", str(top / where)]
        done = subprocess.run(command, cwd=root, capture_output=True, text=True)
        if done.returncode == 0:
            return None
        first = next((l for l in done.stderr.splitlines() if "error" in l),
                     done.stderr.strip())
        return f"{where}: {part} sees only " \
               f"{', '.join(LAYERS[part.split('/')[0]])}" \
               f"{' (without ' + ', '.join(HIDDEN[part]) + ')' if part in HIDDEN else ''}" \
               f":\n    {first}"

    with ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as pool:
        errors = [e for e in pool.map(check, jobs) if e]
    for error in errors:
        print(error)
    print(f"{len(errors)} layer rule(s) broken in {len(jobs)} files"
          if errors else f"layers ok ({len(jobs)} files compiled alone)")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
