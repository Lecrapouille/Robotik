# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# robotik-gen writes the C++ of a robot from its world file. It runs during
# the build, on this computer: not when the build is for another one (a web
# page). Paths are relative to this directory.

ifneq ($(TARGET_OS),Emscripten)
    TARGETS += robotik-gen
    robotik-gen.DESCRIPTION := Writes the C++ that sets up a robot, from its world file
    robotik-gen.SOURCES := main.cpp
    robotik-gen.DEPENDS := robotik-simulation
endif

# The C++ of a robot, made again when its world, a robot file or a model of
# the asset packs changes.
#   $(1): header, in GEN_DIR    $(2): world file, from the root of the project
#   $(3): id of the robot
#
#   app.GENERATED_HEADERS := robots/Base.hpp
#   $(eval $(call ROBOTIK_GENERATE,robots/Base.hpp,worlds/base.world.yaml,base))
define ROBOTIK_GENERATE
$$(GEN_DIR)/$(1): $(2) $$(wildcard data/packs/*/*.yaml data/packs/*/*.urdf) $$(BUILD)/bin/robotik-gen$$(EXE_EXT)
	$$(call print-to,Generating,$(3),$$@)
	$$(Q)$$(BUILD)/bin/robotik-gen$$(EXE_EXT) $$< --output $$@ --robot $(3)
endef
