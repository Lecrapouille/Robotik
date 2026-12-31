# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Small programs that use the RobotIK libraries as an application would. They
# are built with the project. Run the headless lessons with
# make check-examples from the project root. Paths here are relative to examples/.

ifeq ($(TARGET_OS),Linux)
# One row per lesson, with the smallest library it needs. The number of a file is its
# place in the reading order of README.md; the name of a program has no number.
define ROBOTIK_LESSON
TARGETS += robotik-example-$(1)
robotik-example-$(1).SOURCES := $(2).cpp
robotik-example-$(1).DEPENDS := robotik-$(3)
robotik-example-$(1).DESCRIPTION := $(4)
endef

$(eval $(call ROBOTIK_LESSON,joint,01-MoveJoint,simulation,Command the joints in seven ways and check what they measure))
$(eval $(call ROBOTIK_LESSON,fk,02-ForwardKinematics,simulation,Predict the tool position without moving))
$(eval $(call ROBOTIK_LESSON,ik,03-InverseKinematics,simulation,Solve for a point and check the position error))
$(eval $(call ROBOTIK_LESSON,trajectory,04-FollowTrajectory,simulation,Follow two waypoints))
$(eval $(call ROBOTIK_LESSON,sensor,05-ReadSensor,simulation,Measure the age of an IMU sample))
$(eval $(call ROBOTIK_LESSON,cell,06-DropCube,simulation,Drop a cube while the arm moves in a shared world))
$(eval $(call ROBOTIK_LESSON,skill,07-RunSkill,simulation,Run a single skill with a deadline))
$(eval $(call ROBOTIK_LESSON,write-skill,08-WriteSkill,simulation,Register and reuse a custom skill))
$(eval $(call ROBOTIK_LESSON,tree,09-BehaviorTree,simulation,Call a custom skill from a sequence))
$(eval $(call ROBOTIK_LESSON,scenario,10-RunScenario,simulation,Check the verdict of a packaged scenario))
$(eval $(call ROBOTIK_LESSON,replan,11-PlanAndReplan,autonomy,Replace a plan with a stale departure point))
$(eval $(call ROBOTIK_LESSON,learn,12-LearnFact,simulation,Teach the sorter a fact and retry a goal))
$(eval $(call ROBOTIK_LESSON,ask,13-AskHuman,autonomy,Resolve an ambiguous request))
$(eval $(call ROBOTIK_LESSON,backend,14-CustomBackend,runtime,Test a driver without a simulator))

TARGETS += robotik-example-view
robotik-example-view.DESCRIPTION := Shows a scenario of a plugin in a window, with robotik::Viewer
robotik-example-view.SOURCES := 16-ViewScenario.cpp
robotik-example-view.DEPENDS := robotik-viewer robotik-simulation

# The program of a robot in service: librobotik-runtime alone, no YAML. The tests
# read the same header.
TARGETS += robotik-example-compiled-robot
robotik-example-compiled-robot.DESCRIPTION := A mobile base set up by generated C++, without YAML
robotik-example-compiled-robot.SOURCES := 15-CompiledRobot.cpp
robotik-example-compiled-robot.DEPENDS := robotik-runtime
robotik-example-compiled-robot.GENERATED_HEADERS := robots/MecanumBase.hpp
$(eval $(call ROBOTIK_GENERATE,robots/MecanumBase.hpp,demos/LineFollower/worlds/grid_mecanum.world.yaml,base))
endif
