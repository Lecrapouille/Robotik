# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Small programs that use the RobotIK libraries as an application would. They
# are built with the project, so that they keep compiling, and not run by the
# tests (they open a window). Paths are relative to this directory.

ifeq ($(TARGET_OS),Linux)
TARGETS += robotik-example-view
robotik-example-view.DESCRIPTION := Shows a scenario of a plugin in a window, with robotik::Viewer
robotik-example-view.SOURCES := ViewScenario.cpp
robotik-example-view.DEPENDS := robotik-viewer robotik-simulation
endif
