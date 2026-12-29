# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Headless robot runtime (Pinocchio + MuJoCo + Compages). Paths are
# relative to this directory. Desktop only: it needs robotik-host, which the
# web page does not build.

ifneq ($(TARGET_OS),Emscripten)
    TARGETS += robotik-run
    robotik-run.DESCRIPTION := Headless robot runtime (Pinocchio + MuJoCo + Compages)
    robotik-run.SOURCES := main.cpp
    robotik-run.INCLUDES := .
    robotik-run.DEPENDS := robotik-simulation robotik-host robotik-llm-http $(ROBOTIK_PROLOG)
    robotik-run.LIBS := $(if $(filter Windows,$(TARGET_OS)),,-ldl)
endif
