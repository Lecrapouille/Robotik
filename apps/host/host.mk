# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# What the two hosts share: the headless run (robotik-run, and robotik-sim
# --headless) and the TCP socket of another simulator (--external). The core
# knows no transport and no command line. Desktop only. Paths are relative
# to this directory.

ifneq ($(TARGET_OS),Emscripten)
    TARGETS += robotik-host
    robotik-host.TYPE := static
    robotik-host.DESCRIPTION := Headless run and TCP socket shared by the hosts
    robotik-host.SOURCES := Headless.cpp ExternalServer.cpp
    robotik-host.PUBLIC_INCLUDES := .
    robotik-host.PUBLIC_DEFINES := ROBOTIK_HAS_HOST=1
    robotik-host.DEPENDS := robotik-simulation
    robotik-host.PKG_CONFIG := sfml-network
endif
