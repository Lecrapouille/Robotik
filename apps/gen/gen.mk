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

# The program that generates. To build for another processor, give the one built
# for this computer: make ROBOTIK_GEN=/path/to/robotik-gen
ROBOTIK_GEN ?= $(BUILD)/bin/robotik-gen$(EXE_EXT)

# The C++ of a robot, made again when a file that it comes from changes: the
# world, its robot files, its model, their pack.yaml. robotik-gen writes this
# list beside the header (x.d). Without the list, the header is made again.
#   $(1): header, in GEN_DIR    $(2): world file, from the root of the project
#   $(3): id of the robot       $(4): other options of robotik-gen (optional)
#
#   app.GENERATED_HEADERS := generated/robots/Base.hpp
#   $(eval $(call ROBOTIK_GENERATE,generated/robots/Base.hpp,worlds/base.world.yaml,base,--strict))
.PHONY: robotik-gen-again
define ROBOTIK_GENERATE
$$(GEN_DIR)/$(1): $(2) $$(ROBOTIK_GEN) $$(if $$(wildcard $$(GEN_DIR)/$(1:.hpp=.d)),,robotik-gen-again)
	$$(call print-to,Generating,$(3),$$@)
	$$(Q)$$(ROBOTIK_GEN) $$< --output $$@ --depfile $$(@:.hpp=.d) --robot $(3) $(4)
-include $$(GEN_DIR)/$(1:.hpp=.d)
endef

# The same for all the robots of a world (--cell).
#   $(1): header, in GEN_DIR    $(2): world file    $(3): other options (optional)
#
#   app.GENERATED_HEADERS := generated/cells/Table.hpp
#   $(eval $(call ROBOTIK_GENERATE_CELL,generated/cells/Table.hpp,worlds/table.world.yaml))
define ROBOTIK_GENERATE_CELL
$$(GEN_DIR)/$(1): $(2) $$(ROBOTIK_GEN) $$(if $$(wildcard $$(GEN_DIR)/$(1:.hpp=.d)),,robotik-gen-again)
	$$(call print-to,Generating,$(2),$$@)
	$$(Q)$$(ROBOTIK_GEN) $$< --cell --output $$@ --depfile $$(@:.hpp=.d) $(3)
-include $$(GEN_DIR)/$(1:.hpp=.d)
endef
