# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Plays the story of a scenario for another program (one JSON message per
# line on stdin/stdout). Paths are relative to this directory.

TARGETS += RobotIK-Story
RobotIK-Story.DESCRIPTION := Plays the story of a scenario for another simulator
RobotIK-Story.SOURCES := main.cpp
RobotIK-Story.INCLUDES := .
RobotIK-Story.DEPENDS := robotik-core
RobotIK-Story.LIBS := -ldl
