# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Demo: AprilTag localization and line following, without a window. The
# simulator shows the same run in 3D; this program writes the map in a PNG
# (stb_image_write, as the simulator screenshots).

EXCLUDE_OS := Emscripten
ifneq ($(filter robotik_line_follower,$(TARGETS)),)
    TARGETS += robotik-demo-line-follower
    robotik-demo-line-follower.DESCRIPTION := Demo: AprilTag localization and line following, headless
    robotik-demo-line-follower.SOURCES := main.cpp $(filter-out ../src/Plugin.cpp,$(patsubst $(HERE)%,%,$(wildcard $(HERE)../src/*.cpp)))
    robotik-demo-line-follower.INCLUDES := . ../src
    robotik-demo-line-follower.DEPENDS := robotik-simulation apriltag stb
    robotik-demo-line-follower.LIBS := $(LINE_FOLLOWER_OPENCV_LIBS)
    robotik-demo-line-follower.CXXFLAGS := $(robotik_line_follower.CXXFLAGS)
endif
