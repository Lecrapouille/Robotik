#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.

"""Plays the Reception story with the Python client of RobotIK-Story, as a
bridge would: the woman walks to the desk and speaks, then the robot's answer
lets her go on. Usage: check_story_client.py <RobotIK-Story> <welcome.scenario.yaml>"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "python"))

from robotik_story import Pose, Sentence, StoryError, StoryPlayer  # noqa: E402


def main(executable: str, scenario: str) -> None:
    robot = {"robot": Pose.from_yaw(0.0, 0.0, 0.0, 0.0)}
    with StoryPlayer(scenario, executable) as story:
        answer = story.reset(poses=robot)
        assert set(answer.actors) == {"woman", "man", "child"}, answer.actors
        heard = []
        for i in range(1, 600):
            said = [Sentence("robot", "registered", "You are registered.", "woman")] if i == 240 else []
            answer = story.step(i * 0.05, poses=robot, said=said)
            heard += [(s.speaker, s.id) for s in answer.said]
        assert ("woman", "hello") in heard, heard
        assert ("woman", "thanks") in heard, heard
        assert abs(answer.actors["woman"].position[0] - 8.0) > 1.0, answer.actors["woman"]
        assert not answer.finished and answer.passed is None, answer.outcome
        assert any("reception.gaze_error" in name for name, _ in answer.skipped), answer.skipped
        assert any(check.name == "(said woman hello)" and check.ok for check in answer.checks), answer.checks
        answer = story.conclude()
        assert answer.outcome == "concluded" and answer.passed is False, answer.checks
        try:
            story.step(0.0)
        except StoryError as error:
            assert "the time went back" in str(error), error
        else:
            raise AssertionError("a step back in time was accepted")
    print("story client ok")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
