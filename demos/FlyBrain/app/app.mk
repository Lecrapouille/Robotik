# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Demo: a fly brain closed loop, headless or in Compages (a window of GLFW
# and GLEW: not in the web page).

EXCLUDE_OS := Emscripten
TARGETS += RobotIK-Fly
RobotIK-Fly.DESCRIPTION := Demo: a fly brain closed loop, headless or in Compages
RobotIK-Fly.SOURCES := main.cpp $(filter-out ../src/Plugin.cpp,$(patsubst $(HERE)%,%,$(wildcard $(HERE)../src/*.cpp)))
RobotIK-Fly.INCLUDES := . ../src
RobotIK-Fly.DEPENDS := robotik-core Compages
RobotIK-Fly.PKG_CONFIG := glfw3 glew gl
