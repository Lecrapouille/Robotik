# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The C interface of RobotIK (robotik_c.h): what another language calls
# (PyRobotIK with ctypes, Rust, Julia, C#). Only the rk_* functions are
# exported; nlohmann/json stays private to it. Desktop only: the web page
# has no shared library. Paths are relative to this directory.

ifneq ($(TARGET_OS),Emscripten)
    TARGETS += robotik-c
    robotik-c.TYPE := shared
    robotik-c.DESCRIPTION := C interface of RobotIK for other languages
    robotik-c.SOURCES := robotik_c.cpp
    robotik-c.PUBLIC_INCLUDES := .
    robotik-c.DEFINES := ROBOTIK_C_BUILD
    robotik-c.CXXFLAGS := $(ROBOTIK_CXXFLAGS) -fvisibility=hidden -fvisibility-inlines-hidden
    robotik-c.LDFLAGS := $(ROBOTIK_LDFLAGS) $(if $(filter Linux,$(TARGET_OS)),-Wl$(COMMA)--exclude-libs$(COMMA)ALL)
    robotik-c.DEPENDS := robotik-simulation robotik-llm-http json $(ROBOTIK_PROLOG)

    # The 3D view, apart: only this library links OpenGL (robotik_viewer_c.h).
    TARGETS += robotik-viewer-c
    robotik-viewer-c.TYPE := shared
    robotik-viewer-c.DESCRIPTION := C interface of the 3D view of RobotIK: a window and pictures without a screen
    robotik-viewer-c.SOURCES := robotik_viewer_c.cpp
    robotik-viewer-c.PUBLIC_INCLUDES := .
    robotik-viewer-c.DEFINES := ROBOTIK_C_BUILD
    robotik-viewer-c.CXXFLAGS := $(ROBOTIK_CXXFLAGS) -fvisibility=hidden -fvisibility-inlines-hidden
    robotik-viewer-c.LDFLAGS := $(ROBOTIK_LDFLAGS) $(if $(filter Linux,$(TARGET_OS)),-Wl$(COMMA)--exclude-libs$(COMMA)ALL)
    robotik-viewer-c.DEPENDS := robotik-viewer
endif
