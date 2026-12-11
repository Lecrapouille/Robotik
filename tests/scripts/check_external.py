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
desk. Checks the answers over the TCP port and the exit code. With an
experiment, lists its runs (method runs), asks for each of them (method next) and
plays them one after the other on the same connection, then plays the first
one again (method next with its index). Every request is JSON-RPC 2.0.

Usage: check_external.py <robotik-run> <x.scenario.yaml> [<x.experiment.yaml>].
Exit with code 1 when a check fails.
"""
import json
import re
import socket
import subprocess
import sys


def serve(executable: str, file: str) -> tuple:
    """Starts robotik-run on a port the system chooses; returns the process and a connection."""
    process = subprocess.Popen(
        [executable, file, "--external", "0"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    )
    found = re.search(r"listening on port (\d+)", process.stderr.readline())
    if found is None:
        process.kill()
        return process, None
    return process, socket.create_connection(("127.0.0.1", int(found.group(1))), timeout=30)


def connect(connection: socket.socket) -> tuple:
    """Returns call(method, params), which sends a JSON-RPC 2.0 request and returns its answer, and notify(method)."""
    stream = connection.makefile("rw")
    ids = iter(range(1, 1_000_000))

    def call(method: str, params: dict | None = None) -> dict:
        request = {"jsonrpc": "2.0", "id": next(ids), "method": method, "params": params or {}}
        stream.write(json.dumps(request) + "\n")
        stream.flush()
        answer = json.loads(stream.readline())
        assert answer.get("id") == request["id"], answer
        return answer

    def notify(method: str) -> None:
        stream.write(json.dumps({"jsonrpc": "2.0", "method": method}) + "\n")
        stream.flush()

    return call, notify


def play(call) -> tuple:
    """Plays the desk story from a reset; returns the last result (or error answer), the time and what the actors said."""
    answer = call("reset", {"poses": {"visitor": {"position": [0.5, 0, 0]}, "unknown_model": {"position": [0, 0, 0]}}})
    answer = answer.get("result", answer)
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
            return reply, time, heard
        answer = reply["result"]
        heard += [sentence["text"] for sentence in answer["said"]]
    return answer, time, heard


def check_scenario(executable: str, scenario: str) -> dict:
    process, connection = serve(executable, scenario)
    if connection is None:
        return {"robotik-run listens": False}
    with connection:
        call, notify = connect(connection)
        answer, time, heard = play(call)
        refused = call("step", {"time": time + 0.05, "poses": {"visitor": {"position": [0, 0, 0]}}})
        notify("quit")
    process.wait(timeout=30)
    return {
        "the visitor answers the robot": heard == ["Hi robot"],
        "every assertion passed": answer.get("passed") is True,
        "the pose of an actor is refused after the reset": "is an actor" in refused.get("error", {}).get("message", ""),
        "robotik-run exits with 0": process.returncode == 0,
    }


def check_experiment(executable: str, experiment: str) -> dict:
    process, connection = serve(executable, experiment)
    if connection is None:
        return {"robotik-run listens to an experiment": False}
    runs = []
    with connection:
        call, notify = connect(connection)
        listed = call("runs")["result"]["runs"]
        while (run := call("next")["result"]["run"]) is not None and len(runs) < 10:
            answer, _, heard = play(call)
            runs.append((run, answer, heard))
        again = call("next", {"index": 0})["result"]["run"]
        answer, _, heard = play(call)
        notify("quit")
    output, _ = process.communicate(timeout=30)
    return {
        "runs lists the two runs of the experiment": [(run["index"], run["count"], run["seed"]) for run in listed]
        == [(0, 2, 1), (1, 2, 2)],
        "next of index 0 plays the first run again": (again["index"], again["seed"]) == (0, 1)
        and answer.get("passed") is True,
        "next tells the two runs of the experiment": [(run["index"], run["count"], run["seed"]) for run, _, _ in runs]
        == [(0, 2, 1), (1, 2, 2)],
        "every run passed": all(answer.get("passed") is True and heard == ["Hi robot"] for _, answer, heard in runs),
        "the report has the three runs played": output.count("[PASS] desk seed=") == 3,
        "robotik-run exits with 0 after the experiment": process.returncode == 0,
    }


def main(executable: str, scenario: str, experiment: str = "") -> int:
    checks = check_scenario(executable, scenario)
    if experiment:
        checks.update(check_experiment(executable, experiment))
    failed = [name for name, ok in checks.items() if not ok]
    for name in failed:
        print("check-external: failed:", name)
    if not failed:
        print("check-external: passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:4]))
