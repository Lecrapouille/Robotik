# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Demo: pick and place as N parallel reinforcement learning environments.

TARGETS += robotik-demo-pick-and-place-rl
robotik-demo-pick-and-place-rl.DESCRIPTION := Demo: pick and place as N parallel reinforcement learning environments
robotik-demo-pick-and-place-rl.SOURCES := *.cpp ../src/ColorDetector.cpp ../src/PickPlaceScenario.cpp \
    ../src/PickPlaceSkills.cpp ../src/PickPlaceControl.cpp ../src/PickPlacePlanning.cpp
robotik-demo-pick-and-place-rl.INCLUDES := . ../src
robotik-demo-pick-and-place-rl.DEPENDS := robotik-simulation
robotik-demo-pick-and-place-rl.LIBS := $(if $(filter Windows,$(TARGET_OS)),,-ldl)
