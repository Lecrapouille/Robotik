# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Small programs that use the RobotIK libraries as an application would. They
# are built with the project, so that they keep compiling, and not run by the
# tests. Paths are relative to this directory.

ifeq ($(TARGET_OS),Linux)
TARGETS += robotik-example-view
robotik-example-view.DESCRIPTION := Shows a scenario of a plugin in a window, with robotik::Viewer
robotik-example-view.SOURCES := ViewScenario.cpp
robotik-example-view.DEPENDS := robotik-viewer robotik-simulation

# The program of a robot in service: librobotik-runtime alone, no YAML. The tests
# read the same header.
TARGETS += robotik-example-compiled-robot
robotik-example-compiled-robot.DESCRIPTION := A mobile base set up by generated C++, without YAML
robotik-example-compiled-robot.SOURCES := CompiledRobot.cpp
robotik-example-compiled-robot.DEPENDS := robotik-runtime
robotik-example-compiled-robot.GENERATED_HEADERS := robots/MecanumBase.hpp
$(eval $(call ROBOTIK_GENERATE,robots/MecanumBase.hpp,demos/LineFollower/worlds/grid_mecanum.world.yaml,base))
endif
