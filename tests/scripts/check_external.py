#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. It is available under the GNU GPL v3 or,
# for users who cannot use the GPL, under a commercial license.
# See LICENSING.md for details.
"""Play a scenario of another simulator with robotik-run --external.

Acts as the other simulator: the robot says hello at 0.5 s and its CheckIn
skill succeeds at 2 s; the visitor of the scenario answers and walks to the
desk. Checks the answers over the TCP port and the exit code.

Usage: check_external.py <robotik-run> <x.scenario.yaml>. Exit with code 1
when a check fails.
"""
import json
import re
import socket
import subprocess
import sys


def main(executable: str, scenario: str) -> int:
    process = subprocess.Popen(
        [executable, scenario, "--external", "0"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    )
    found = re.search(r"listening on port (\d+)", process.stderr.readline())
    if found is None:
        print("check-external: robotik-run did not listen")
        return 1
    with socket.create_connection(("127.0.0.1", int(found.group(1))), timeout=30) as connection:
        stream = connection.makefile("rw")

        ids = iter(range(1, 1_000_000))

        def call(method: str, params: dict | None = None) -> dict:
            request = {"jsonrpc": "2.0", "id": next(ids), "method": method, "params": params or {}}
            stream.write(json.dumps(request) + "\n")
            stream.flush()
            answer = json.loads(stream.readline())
            assert answer.get("id") == request["id"], answer
            return answer

        answer = call("reset", {"poses": {"visitor": {"position": [0.5, 0, 0]}, "unknown_model": {"position": [0, 0, 0]}}})["result"]
        heard = []
        time = 0.0
        while answer.get("outcome") == "running" and time < 20.0:
            time = round(time + 0.05, 2)
            message = {"time": time}
            if time == 0.5:
                message["said"] = [{"speaker": "robot", "id": "hello", "text": "Hello"}]
            if time == 2.0:
                message["values"] = {"(skill_succeeded CheckIn)": 1}
            reply = call("step", message)
            if "error" in reply:
                print("check-external:", reply["error"]["message"])
                return 1
            answer = reply["result"]
            heard += [sentence["text"] for sentence in answer["said"]]
        refused = call("step", {"time": time + 0.05, "poses": {"visitor": {"position": [0, 0, 0]}}})
        stream.write(json.dumps({"jsonrpc": "2.0", "method": "quit"}) + "\n")
        stream.flush()
    process.wait(timeout=30)
    checks = {
        "the visitor answers the robot": heard == ["Hi robot"],
        "every assertion passed": answer.get("passed") is True,
        "the pose of an actor is refused after the reset": "is an actor" in refused.get("error", {}).get("message", ""),
        "robotik-run exits with 0": process.returncode == 0,
    }
    failed = [name for name, ok in checks.items() if not ok]
    for name in failed:
        print("check-external: failed:", name)
    if not failed:
        print("check-external: passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
