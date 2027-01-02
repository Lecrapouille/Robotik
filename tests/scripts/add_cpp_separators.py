#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. It is available under the GNU GPL v3 or,
# for users who cannot use the GPL, under a commercial license.
# See LICENSING.md for details.
"""Add an 80-column separator before named function definitions in .cpp files.

Requires Python 3 and Universal Ctags with JSON support (Debian: universal-ctags).
Run from the repository root, for example:
    python3 tests/scripts/add_cpp_separators.py demos/Painter/src
    python3 tests/scripts/add_cpp_separators.py --check src demos tests doc/tutorials

Exit codes: 0 = success, 1 = --check found changes, 2 = input/parser error.
Ctags parses definitions without a compilation database. Lambdas, declarations,
and defaulted/deleted methods are left alone. Macro-generated definitions must
be handled manually. This does not run clang-format or alter function bodies.
"""

import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys


SEPARATOR = "// " + "-" * 77
EXCLUDED = {"external", "build", ".git", "node_modules", "__pycache__"}
# Mask comments and literals so that their punctuation cannot end a declaration.
NON_CODE = re.compile(
    r'R"(?P<delimiter>[^\s()\\]{0,16})\(.*?\)(?P=delimiter)"'
    r'|"(?:\\.|[^"\\])*"'
    r"|'(?:\\.|[^'\\\r\n])*'"
    r'|//[^\r\n]*|/\*.*?\*/',
    re.DOTALL,
)


def collect_files(paths):
    """Collect explicit .cpp files or recurse through source directories."""
    files = set()
    for path in paths:
        if path.is_symlink():
            raise ValueError(f"refusing symlink: {path}")
        if path.is_file():
            if path.suffix != ".cpp":
                raise ValueError(f"expected a .cpp file: {path}")
            files.add(path.resolve())
        elif path.is_dir():
            for directory, folders, names in os.walk(path):
                folders[:] = sorted(
                    name for name in folders
                    if name not in EXCLUDED
                    and not (Path(directory) / name).is_symlink()
                )
                for name in names:
                    candidate = Path(directory) / name
                    if candidate.suffix == ".cpp" and not candidate.is_symlink():
                        files.add(candidate.resolve())
        else:
            raise ValueError(f"path does not exist: {path}")
    if not files:
        raise ValueError("no .cpp files found")
    return sorted(files)


def definitions(path):
    """Ask Universal Ctags for named definitions, without user configuration."""
    result = subprocess.run(
        ["ctags", "--quiet", "--options=NONE", "--output-format=json",
         "--language-force=C++", "--kinds-C++=f", "--fields=+ne",
         "--sort=no", "-f", "-", str(path)],
        capture_output=True, text=True, check=True,
    )
    tags = [json.loads(line) for line in result.stdout.splitlines()]
    return [tag for tag in tags if tag.get("kind") == "function"
            and not tag["name"].startswith("__anon")]


def add_separators(source, tags):
    """Insert before the declaration and its attached comments; preserve bytes."""
    lines = source.splitlines(keepends=True)
    masked = NON_CODE.sub(
        lambda match: re.sub(r"[^\r\n]", " ", match.group()), source
    ).splitlines(keepends=True)
    insertions = {}
    definition_lines = set()
    for tag in tags:
        start = tag["line"] - 1
        if start in definition_lines:
            raise ValueError(
                f"several definitions share line {start + 1}; split that line first"
            )
        definition_lines.add(start)
        # Ctags reports the name line. Include a split return type, template,
        # and attributes above it. A blank line or a C++ boundary ends the scan.
        while start > 0:
            previous = masked[start - 1].strip()
            if (not previous or previous.startswith("#")
                    or re.search(r"[;{}]", previous)
                    or re.fullmatch(r"(?:public|protected|private)\s*:", previous)):
                break
            start -= 1
        indent = re.match(r"[ \t]*", lines[start]).group()
        # A definition must start on its own line. Refuse ambiguous edits.
        if re.search(r"[;{}]", masked[start].split("(", 1)[0]):
            raise ValueError(
                f"definition {tag['name']} at line {start + 1} shares a line "
                "with other code; split that line first"
            )
        # Keep Doxygen and ordinary attached comments with their function.
        while (start > 0 and lines[start - 1].strip()
               and not masked[start - 1].strip()):
            if re.fullmatch(r"\s*//\s*-{3,}\s*", lines[start - 1]):
                break
            start -= 1
        previous = start - 1
        while previous >= 0 and not lines[previous].strip():
            previous -= 1
        if previous >= 0 and re.fullmatch(
                r"\s*//\s*-{3,}\s*", lines[previous]):
            continue
        newline = "\r\n" if lines[start].endswith("\r\n") else "\n"
        insertions[start] = indent + SEPARATOR + newline
    return "".join(insertions.get(i, "") + line
                   for i, line in enumerate(lines)), len(insertions)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true",
                        help="report missing separators without writing files")
    parser.add_argument("paths", nargs="+", type=Path,
                        help=".cpp files or directories (recursive)")
    args = parser.parse_args()
    try:
        # Prepare every edit before writing, so a parser/input error writes nothing.
        changes = []
        files = collect_files(args.paths)
        for path in files:
            source = path.read_bytes().decode("utf-8")
            updated, count = add_separators(source, definitions(path))
            if count:
                changes.append((path, updated, count))
        for path, updated, count in changes:
            if not args.check:
                path.write_bytes(updated.encode("utf-8"))
            print(f"{path}: {count} separator(s) "
                  + ("missing" if args.check else "added"))
        print(f"{len(files)} file(s) checked; {len(changes)} file(s) "
              + ("need changes" if args.check else "updated"))
        return int(args.check and bool(changes))
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        print(f"add_cpp_separators: {error}", file=sys.stderr)
        if isinstance(error, subprocess.CalledProcessError):
            print(error.stderr.strip(), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
