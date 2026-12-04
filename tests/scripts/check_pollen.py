#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
"""Check the Pollen transport through the built MicroDuck plugin.

Usage: check_pollen.py <robotik-run> <staged MicroDuck package>.
Local fake peers exercise protocol failures without installing Pollen or Python
packages. The real MuJoCo run remains a separate integration check.
"""

import json
import pathlib
import shutil
import socket
import socketserver
import subprocess
import sys
import tempfile
import threading


class Body(socketserver.StreamRequestHandler):
    def handle(self):
        peer = self.server.peer
        for line in self.rfile:
            message = json.loads(line)
            peer.body_requests.append(message["op"])
            if message["op"] == "hello":
                reply = {"protocol": 2 if peer.mode == "protocol" else 1}
            else:
                peer.reads += 1
                if peer.mode == "truncated" or (peer.mode == "disconnect" and peer.reads > 5):
                    self.wfile.write(b'{"positions":[')
                    self.wfile.flush()
                    self.request.shutdown(socket.SHUT_RDWR)
                    return
                peer.time += 0.02
                if peer.mode == "rewind" and peer.reads > 5:
                    peer.time = 0.0
                if peer.mode != "stationary":
                    peer.x += peer.velocity * 0.02
                reply = {
                    "sim_time": peer.time,
                    "positions": [0.0] * (14 if peer.mode == "joints" else 15),
                    "trunk": [peer.x, 0.0, 0.12],
                    "imu": {"quat": [0.0 if peer.mode == "quaternion" else 1.0, 0.0, 0.0, 0.0]},
                }
            self.wfile.write((json.dumps(reply) + "\n").encode())
            self.wfile.flush()


class Controller(socketserver.StreamRequestHandler):
    def handle(self):
        peer = self.server.peer
        for line in self.rfile:
            message = json.loads(line)
            peer.commands.append(message)
            if message["method"] != "robot.move":
                continue
            peer.velocity = message["params"]["vx"]
            if "id" in message:
                # robotd may send notifications between the answers: the
                # adapter must skip them and match the answer by its id.
                self.wfile.write(b'{"jsonrpc":"2.0","method":"robot.state","params":{}}\n')
                reply = {
                    "jsonrpc": "2.0",
                    "id": message["id"],
                    "result": {"accepted": peer.mode != "rejected" and
                               not (peer.mode == "refused_later" and peer.velocity != 0.0)},
                }
                data = (json.dumps(reply) + "\n").encode()
                # TCP/Unix streams do not preserve message boundaries.
                self.wfile.write(data[:7])
                self.wfile.flush()
                self.wfile.write(data[7:])
                self.wfile.flush()


class Peers:
    def __init__(self, path, mode):
        self.mode = mode
        self.commands = []
        self.body_requests = []
        self.velocity = 0.0
        self.x = 0.0
        self.time = 0.0
        self.reads = 0
        self.controller = socketserver.UnixStreamServer(str(path), Controller)
        self.body = socketserver.TCPServer(("127.0.0.1", 0), Body)
        self.threads = []
        for server in (self.controller, self.body):
            server.peer = self
            worker = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01})
            worker.start()
            self.threads.append(worker)

    def close(self):
        for server in (self.controller, self.body):
            server.shutdown()
            server.server_close()
        for worker in self.threads:
            worker.join(timeout=3)
            assert not worker.is_alive(), "a fake Pollen peer did not stop"


def main(executable, staged):
    executable = str(pathlib.Path(executable).resolve())
    with tempfile.TemporaryDirectory(prefix="robotik-pollen-") as temporary:
        root = pathlib.Path(temporary)
        package = root / "MicroDuck"
        shutil.copytree(staged, package)
        scenario = package / "scenarios/pollen_walk_forward.scenario.yaml"
        original = scenario.read_text()
        for mode, expected, message in (
            ("normal", 0, ""),
            ("stationary", 2, "duck.displacement"),
            ("protocol", 2, "protocol 1"),
            ("rejected", 2, "did not accept"),
            ("truncated", 2, "connection closed"),
            ("joints", 2, "expected 15 numbers"),
            ("quaternion", 2, "unit quaternion"),
            ("disconnect", 2, "duck.connected = 0"),
            ("rewind", 2, "duck.connected = 0"),
            ("refused_later", 2, "duck.connected = 0"),
            ("fault", 2, "controller.success = 0"),
        ):
            path = root / (mode + ".sock")
            peers = Peers(path, mode)
            source = original.replace(".cache/microduck-env/state/duck-a.sock", str(path))
            source = source.replace("body_port: 7801", f"body_port: {peers.body.server_address[1]}")
            source = source.replace("walk_duration: 8.0", "walk_duration: 0.3")
            source = source.replace("duck.displacement 0.3", "duck.displacement 0.03")
            if mode == "fault":
                source = source.replace("  parameters:",
                                        "  faults:\n"
                                        "    - { at: 0.1, resource: pollen_drive, action: disable }\n"
                                        "  parameters:")
            scenario.write_text(source)
            try:
                result = subprocess.run([executable, str(scenario)], capture_output=True,
                                        text=True, timeout=15)
            finally:
                peers.close()
            output = result.stdout + result.stderr
            assert result.returncode == expected, (mode, result.returncode, output)
            assert message in output, (mode, output)
            assert set(peers.body_requests) <= {"hello", "read"}, "the adapter wrote to the body"
            moves = [command for command in peers.commands if command["method"] == "robot.move"]
            assert moves and moves[-1]["params"] == {"vx": 0, "vy": 0, "vyaw": 0}, (
                mode, "missing stop on exit", peers.commands
            )
            assert all(command["method"] in ("robot.move", "robot.head")
                       for command in peers.commands)
            assert all("id" not in command for command in peers.commands
                       if command["method"] == "robot.head"), "robot.head must be a notification"
            if mode in ("normal", "stationary", "disconnect"):
                assert any(command["params"]["vx"] == 0.4 for command in moves), mode
            print(f"check-pollen: {mode} passed")

        # No Pollen simulator: a failed run that says how to start it.
        source = original.replace(".cache/microduck-env/state/duck-a.sock",
                                  str(root / "absent.sock"))
        scenario.write_text(source)
        result = subprocess.run([executable, str(scenario)], capture_output=True,
                                text=True, timeout=15)
        output = result.stdout + result.stderr
        assert result.returncode == 2, ("absent", result.returncode, output)
        assert "duck.connected = 0" in output, ("absent", output)
        print("check-pollen: absent passed")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
