# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Demo: a fly brain closed loop, headless or in Compages (a window of GLFW
# and GLEW: not in the web page).

EXCLUDE_OS := Emscripten
TARGETS += robotik-demo-fly
robotik-demo-fly.DESCRIPTION := Demo: a fly brain closed loop, headless or in Compages
robotik-demo-fly.SOURCES := main.cpp $(filter-out ../src/Plugin.cpp,$(patsubst $(HERE)%,%,$(wildcard $(HERE)../src/*.cpp)))
robotik-demo-fly.INCLUDES := . ../src
robotik-demo-fly.DEPENDS := robotik-simulation Compages
robotik-demo-fly.PKG_CONFIG := glfw3 glew gl
