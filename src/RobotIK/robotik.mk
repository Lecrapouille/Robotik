# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The core library: robots, worlds, planning, behavior trees.
# Shared, so that the simulator and the plugins it loads share one copy.
# Paths are relative to this directory.

TARGETS += robotik-core
robotik-core.TYPE := shared
robotik-core.DESCRIPTION := Core library for RobotIK
robotik-core.SOURCES := $(patsubst $(HERE)%,%,$(call rwildcard,$(patsubst %/,%,$(HERE)),*.cpp))
# Plugins and apps see include/ only; src/ holds the private headers of the
# core, for the core, its tests and its hosts.
robotik-core.INCLUDES := ..
robotik-core.PUBLIC_INCLUDES := ../../include
robotik-core.DEPENDS := Compages-World blackthorn pugixml kairos TimedPetriNet TimedPetriIO TimedPetriMaxPlus TimedPetriAnalysis ruckig \
    $(if $(filter forge,$(TARGETS)),forge,eigen physics)
robotik-core.CXXFLAGS := -Wno-switch-enum -Wno-old-style-cast -Wno-sign-conversion \
    -Wno-duplicated-branches -Wno-useless-cast -Wno-ctor-dtor-privacy -Wno-float-equal
# GCC 11 crashes (internal compiler error) on the Eigen headers of Pinocchio
# with -Wmismatched-tags.
robotik-core.CXXFLAGS += $(if $(call gcc-ge,12),,-Wno-mismatched-tags)
ifneq ($(TARGET_OS),Emscripten)
    robotik-core.LIBS := -ldl
else
    robotik-core.CXXFLAGS += -Wno-unknown-warning-option -Wno-unused-command-line-argument
endif
robotik-core.PROJECT_INFO := 1
# The executables of BUILD/bin find the asset packs in ../share/robotik/packs
# and the language models in ../share/robotik/llms, as once installed: links
# to data/packs and data/llms.
ROBOTIK_PACKS := $(abspath $(HERE)../../data/packs)
ROBOTIK_LLMS := $(abspath $(HERE)../../data/llms)
robotik-core.POST_BUILD := mkdir -p $$(BUILD)/share/robotik && ln -sfn $(ROBOTIK_PACKS) $$(BUILD)/share/robotik/packs && ln -sfn $(ROBOTIK_LLMS) $$(BUILD)/share/robotik/llms
