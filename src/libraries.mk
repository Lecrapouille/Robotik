# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# What the four libraries of RobotIK share. Each library is a folder of src/
# with its own .mk file, and uses only the ones above it in this list:
#
#   runtime/     robotik-runtime      Common, Hal, Robot
#   autonomy/    robotik-autonomy     skills, beliefs, planner, dialog, Mission
#   simulation/  robotik-simulation   engines, scenes, cells, scenarios, plugins
#   viewer/      robotik-viewer       the 3D view (OpenGL)
#
# tests/scripts/check_layers.py checks the includes, --no-undefined checks
# the links. The libraries are shared, so that the simulator and the plugins
# it loads have one copy of each (its registries, its signals).

# Every source below the folder of the .mk file that calls it, relative to it.
robotik-sources = $(patsubst $(HERE)%,%,$(call rwildcard,$(patsubst %/,%,$(HERE)),*.cpp))

# The warnings, for the libraries, the extensions and the bindings.
ROBOTIK_CXXFLAGS := -Wno-switch-enum -Wno-old-style-cast -Wno-sign-conversion \
    -Wno-duplicated-branches -Wno-useless-cast -Wno-ctor-dtor-privacy -Wno-float-equal
# GCC 11 to 14 crash (internal compiler error) on the sparse headers of Eigen
# 3.4, included by Pinocchio, with -Wmismatched-tags (seen with GCC 13.3 and 14).
ROBOTIK_CXXFLAGS += $(if $(call gcc-ge,15),,-Wno-mismatched-tags)
ifeq ($(TARGET_OS),Emscripten)
    ROBOTIK_CXXFLAGS += -Wno-unknown-warning-option -Wno-unused-command-line-argument
endif
# Physics brings Pinocchio and MuJoCo in one target (external/external.mk):
# the real-time library takes only the libraries it calls (--as-needed). A
# library that calls a symbol of a library above it does not link
# (--no-undefined): the layers hold at the link too.
ifeq ($(TARGET_OS),Linux)
    ROBOTIK_LDFLAGS := -Wl,--no-undefined -Wl,--as-needed
else ifeq ($(TARGET_OS),Windows)
    # A DLL exports everything, unless one object says dllexport: a third
    # party does, and nothing of RobotIK would be exported.
    ROBOTIK_LDFLAGS := -Wl,--export-all-symbols
endif

# Declares the library $(1). The public headers are in include/RobotIK/. The
# private ones stay beside the code: the libraries and the tests write their
# path from src/ ("runtime/Common/Text.hpp"); a plugin and an application
# cannot include them.
define ROBOTIK_LIBRARY
TARGETS += $(1)
$(1).TYPE := shared
$(1).SOURCES := $$(call robotik-sources)
$(1).INCLUDES := ..
$(1).CXXFLAGS := $$(ROBOTIK_CXXFLAGS)
$(1).LDFLAGS := $$(ROBOTIK_LDFLAGS)
endef
