# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. It is available under the GNU GPL v3 or,
# for users who cannot use the GPL, under a commercial license.
# See LICENSING.md for details.

"""Play the story of a RobotIK scenario for another simulator.

RobotIK-Story plays the story of a scenario: where the actors (people) are and what they say. This module runs it
and speaks its JSON lines (doc/reference/story-player.md), so that a bridge to another simulator only says where
its entities are and what its robot said, and moves the actors as the answers say.

    from robotik_story import Pose, Sentence, StoryPlayer

    with StoryPlayer("my_package/scenarios/greeter.scenario.yaml") as story:
        answer = story.reset(poses={"robot": Pose.from_yaw(0.0, 0.0, 0.0, 0.0)})
        while running:
            answer = story.step(now, poses={"robot": robot_pose()}, said=[Sentence("robot", "hello", "Hello!")])
            for actor in answer.actors.values():
                move_person(actor.id, actor.position, actor.heading, actor.shown)

The executable is the argument `executable`, else the environment variable ROBOTIK_STORY, else RobotIK-Story on the
PATH. Calls block until RobotIK-Story answers, which takes well under a millisecond: an asyncio program may call
them from its event loop.
"""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

__all__ = ["Actor", "Answer", "Check", "Pose", "Sentence", "StoryError", "StoryPlayer"]


class StoryError(RuntimeError):
    """RobotIK-Story could not start, refused a message, or exited."""


@dataclass(frozen=True)
class Pose:
    """Where an entity is: a position (m, world frame) and a (w, x, y, z) unit quaternion."""

    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)

    @staticmethod
    def from_yaw(x: float, y: float, z: float, yaw: float) -> Pose:
        """A pose turned about Z only (rad, 0 faces +X)."""
        return Pose((x, y, z), (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)))

    def message(self) -> dict[str, list[float]]:
        return {"position": list(self.position), "quaternion": list(self.orientation)}


@dataclass(frozen=True)
class Sentence:
    """A sentence: who said it, its id for the conditions (said speaker id), the words, to whom."""

    speaker: str
    id: str
    text: str
    to: str = ""


@dataclass(frozen=True)
class Actor:
    """An actor as the story shows it now."""

    id: str
    position: tuple[float, float, float]
    heading: float
    shown: bool
    clip: str
    speed: float
    speech: str
    expression: str
    weight: float


@dataclass(frozen=True)
class Check:
    """An assertion of the scenario: its verdict (pending, passed, failed), and whether it looks good now."""

    name: str
    phase: str
    verdict: str
    ok: bool
    detail: str
    time: float


@dataclass(frozen=True)
class Answer:
    """The answer to a message: the actors now, what happened since the last answer, and the assertions.

    `outcome` is "running" until the run ends (timeout, stop_when, assertion_failed, concluded); `passed` is None
    until then, and then True when every assertion passed.
    """

    time: float
    actors: dict[str, Actor]
    said: list[Sentence]
    log: list[str]
    checks: list[Check]
    # The assertions (and stop_when) RobotIK-Story cannot judge, with the reason: what only a RobotIK mission
    # measures, such as a metric of a plugin.
    skipped: list[tuple[str, str]]
    outcome: str
    passed: bool | None

    @property
    def finished(self) -> bool:
        return self.outcome != "running"


class StoryPlayer:
    """RobotIK-Story run as a child process.

    Not thread-safe: send the messages from one thread. The process ends with `close()` or the `with` block.
    """

    def __init__(self, scenario: str | os.PathLike, executable: str | os.PathLike | None = None):
        self._scenario = Path(scenario)
        self._executable = _find_executable(executable)
        self._process: subprocess.Popen[str] | None = None

    def __enter__(self) -> StoryPlayer:
        self.start()
        return self

    def __exit__(self, *_exception: object) -> None:
        self.close()

    def start(self) -> None:
        """Run RobotIK-Story; it reads the scenario at once, and a scenario it cannot read fails the first reset."""
        # Its error stream goes to ours: a pipe nobody reads would block it once full.
        self._process = subprocess.Popen(
            [str(self._executable), str(self._scenario)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

    def close(self) -> None:
        """Ask RobotIK-Story to quit, and wait for it."""
        process, self._process = self._process, None
        if process is None:
            return
        if process.poll() is None:
            try:
                process.stdin.write('{"op": "quit"}\n')
                process.stdin.close()
                process.wait(timeout=5.0)
            except (BrokenPipeError, subprocess.TimeoutExpired):
                process.kill()
                process.wait()

    def reset(
        self,
        *,
        time: float = 0.0,
        seed: int = 1,
        poses: Mapping[str, Pose] | None = None,
        values: Mapping[str, float] | None = None,
    ) -> Answer:
        """Start the story again. The names of `values` are the only values its conditions may read."""
        return self._send({"op": "reset", "seed": seed, "time": time}, poses, values)

    def step(
        self,
        time: float,
        *,
        poses: Mapping[str, Pose] | None = None,
        values: Mapping[str, float] | None = None,
        said: Iterable[Sentence] = (),
    ) -> Answer:
        """Play the story up to `time` (s, never back), after the robot said `said`."""
        message: dict[str, Any] = {"op": "step", "time": time}
        sentences = [{"speaker": s.speaker, "id": s.id, "text": s.text, "to": s.to} for s in said]
        if sentences:
            message["said"] = sentences
        return self._send(message, poses, values)

    def conclude(self) -> Answer:
        """End the run now: every pending assertion gets its final verdict."""
        return self._send({"op": "conclude"}, None, None)

    def _send(
        self, message: dict[str, Any], poses: Mapping[str, Pose] | None, values: Mapping[str, float] | None
    ) -> Answer:
        if self._process is None:
            raise StoryError("the story player is not started")
        if poses:
            message["poses"] = {entity: pose.message() for entity, pose in poses.items()}
        if values:
            message["values"] = dict(values)
        try:
            self._process.stdin.write(json.dumps(message) + "\n")
            self._process.stdin.flush()
        except BrokenPipeError:
            pass  # the process exited: readline returns nothing and the error below names it
        line = self._process.stdout.readline()
        if not line:
            raise StoryError(f"RobotIK-Story exited with code {self._process.wait()} (its message is above)")
        answer = json.loads(line)
        if "error" in answer:
            raise StoryError(f"RobotIK-Story refused {message['op']}: {answer['error']}")
        return Answer(
            time=answer["time"],
            actors={
                actor["id"]: Actor(
                    id=actor["id"],
                    position=tuple(actor["position"]),
                    heading=actor["heading"],
                    shown=actor["shown"],
                    clip=actor["clip"],
                    speed=actor["speed"],
                    speech=actor["speech"],
                    expression=actor["expression"],
                    weight=actor["weight"],
                )
                for actor in answer["actors"]
            },
            said=[Sentence(s["speaker"], s["id"], s["text"], s["to"]) for s in answer["said"]],
            log=list(answer["log"]),
            checks=[Check(c["name"], c["phase"], c["verdict"], c["ok"], c["detail"], c["time"]) for c in answer["checks"]],
            skipped=[(s["name"], s["reason"]) for s in answer["skipped"]],
            outcome=answer["outcome"],
            passed=answer["passed"],
        )


def _find_executable(executable: str | os.PathLike | None) -> Path:
    found = executable or os.environ.get("ROBOTIK_STORY") or shutil.which("RobotIK-Story")
    if not found:
        raise StoryError("RobotIK-Story not found: give its path, set ROBOTIK_STORY, or put it on the PATH")
    return Path(found).expanduser()
