# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# robotik-viewer: the 3D view of a simulation, drawn by the Compages renderer
# (OpenGL). No library below it and not the C interface link it: a program
# without a screen carries no OpenGL.

$(eval $(call ROBOTIK_LIBRARY,robotik-viewer))
robotik-viewer.DESCRIPTION := RobotIK viewer: the 3D view of a simulation, drawn by Compages
# An OpenGL context without a window: EGL on Linux, a refusal elsewhere.
robotik-viewer.SOURCES := $(filter-out OffscreenGpu$(if $(filter Linux,$(TARGET_OS)),None).cpp,$(robotik-viewer.SOURCES))
robotik-viewer.DEPENDS := robotik-simulation Compages
# The window of robotik::Viewer (GLFW) and the context without a window of
# robotik::OffscreenGpu (EGL, Linux only). On the web, GLFW comes with the
# page (-sUSE_GLFW=3).
ifeq ($(TARGET_OS),Linux)
    robotik-viewer.DEPENDS += Compages-Headless
    robotik-viewer.PKG_CONFIG := glfw3 egl
else ifneq ($(TARGET_OS),Emscripten)
    robotik-viewer.PKG_CONFIG := glfw3
endif
