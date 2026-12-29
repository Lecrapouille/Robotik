# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Small programs that use the RobotIK libraries as an application would. They
# are built with the project. Run the five headless lessons with
# make check-examples from the project root. Paths here are relative to examples/.

ifeq ($(TARGET_OS),Linux)
TARGETS += robotik-example-joint
robotik-example-joint.DESCRIPTION := Move one joint and check its measured angle
robotik-example-joint.SOURCES := MoveJoint.cpp
robotik-example-joint.DEPENDS := robotik-simulation

TARGETS += robotik-example-cell
robotik-example-cell.DESCRIPTION := Drop a cube while the arm moves in a shared world
robotik-example-cell.SOURCES := DropCube.cpp
robotik-example-cell.DEPENDS := robotik-simulation

TARGETS += robotik-example-skill
robotik-example-skill.DESCRIPTION := Run a single skill with a deadline
robotik-example-skill.SOURCES := RunSkill.cpp
robotik-example-skill.DEPENDS := robotik-simulation

TARGETS += robotik-example-scenario
robotik-example-scenario.DESCRIPTION := Check the verdict of a packaged scenario
robotik-example-scenario.SOURCES := RunScenario.cpp
robotik-example-scenario.DEPENDS := robotik-simulation

TARGETS += robotik-example-learn
robotik-example-learn.DESCRIPTION := Teach the sorter a fact and retry a goal
robotik-example-learn.SOURCES := LearnFact.cpp
robotik-example-learn.DEPENDS := robotik-simulation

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
