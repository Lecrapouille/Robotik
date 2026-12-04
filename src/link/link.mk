# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The TCP socket of another simulator, for the hosts (robotik-run,
# robotik-sim): the core knows no transport. Desktop only. Paths are
# relative to this directory.

ifneq ($(TARGET_OS),Emscripten)
    TARGETS += robotik-link
    robotik-link.TYPE := static
    robotik-link.DESCRIPTION := TCP socket of another simulator
    robotik-link.SOURCES := ExternalServer.cpp
    robotik-link.PUBLIC_INCLUDES := .
    robotik-link.PUBLIC_DEFINES := ROBOTIK_HAS_EXTERNAL_LINK=1
    robotik-link.DEPENDS := robotik-core
    robotik-link.PKG_CONFIG := sfml-network
endif
