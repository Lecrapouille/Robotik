# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Rules in Prolog (planner.rules: x.pl): an option of the program, not of the
# core nor of a plugin. Built only when SWI-Prolog is installed
# (apt install swi-prolog-nox); without it the hosts and the tests build the
# same, and a scenario with rules is refused with a message that says why.
# ROBOTIK_PROLOG is empty or the name of the library, for DEPENDS. Paths are
# relative to this directory.

ROBOTIK_PROLOG :=
ifeq ($(TARGET_OS),Linux)
    ifeq ($(shell pkg-config --exists swipl 2>/dev/null && echo yes),yes)
        ROBOTIK_PROLOG := robotik-prolog
    endif
endif

ifneq ($(ROBOTIK_PROLOG),)
    TARGETS += robotik-prolog
    robotik-prolog.TYPE := shared
    robotik-prolog.DESCRIPTION := Rules in Prolog for the planner and the role of a robot
    robotik-prolog.SOURCES := PrologRules.cpp
    robotik-prolog.PUBLIC_INCLUDES := .
    robotik-prolog.PUBLIC_DEFINES := ROBOTIK_HAS_PROLOG=1
    robotik-prolog.CXXFLAGS := $(ROBOTIK_CXXFLAGS)
    robotik-prolog.DEPENDS := robotik-core
    robotik-prolog.PKG_CONFIG := swipl
endif
