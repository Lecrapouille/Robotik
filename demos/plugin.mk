# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# What the plugins share. A plugin is a module of MyMakefile: a shared
# library loaded by the simulator and the headless runtime, staged with its
# plugin.yaml and its content in BUILD/lib/robotik/plugins/<Name>/, where
# the executables of BUILD/bin look for them (as once installed).
#
#   TARGETS += robotik_hello_world
#   robotik_hello_world.SOURCES := src/*.cpp
#   $(eval $(call ROBOTIK_PLUGIN,robotik_hello_world,HelloWorld))
#
# A plugin that cannot be built for a platform says it at the top of its
# file, for all the targets of the file (MyMakefile skips them, and the
# third parties used only by them, before fetching anything):
#   EXCLUDE_OS := Emscripten
# A plugin needing system packages not found by pkg-config is not built:
#   ifeq ($(call robotik-missing,opencv4),)

ROBOTIK_PLUGINS_DIR = $(BUILD)/lib/robotik/plugins

# The pkg-config packages not installed.
robotik-missing = $(strip $(foreach p,$1,$(if $(shell $(PKG_CONFIG) --exists $p && echo y),,$p)))

# The targets of the plugins declared, and the ones built for this platform.
ROBOTIK_PLUGIN_TARGETS :=
ROBOTIK_BUILT_PLUGINS = $(filter-out $(SKIPPED_TARGETS),$(ROBOTIK_PLUGIN_TARGETS))

# $(1): target, $(2): name of the plugin. Read in the file of the plugin.
#
# A web build links plugin object files into robotik-sim with LINK_INTO.
# ROBOTIK_EXPORT_PLUGIN registers each plugin by its library name; see
# BuiltinPlugins.hpp. sim.mk includes its installed files in the page. Copy
# the plugin files again when any of them change, even without relinking the
# library. World and scenario edits need no C++ compilation. List generated
# files, such as models or meshes, in STAGE_DEPENDS so they exist before
# copying.
define ROBOTIK_PLUGIN
ROBOTIK_PLUGIN_TARGETS += $(1)
$(1).TYPE := module
$(1).LINK_INTO := robotik-sim
$(1).INCLUDES += src
$(1).DEPENDS += robotik-simulation
$(1).INSTALL := no
$(1).STAGE := lib/robotik/plugins/$(2)
$(1).STAGE_FILES := plugin.yaml worlds scenarios controllers experiments factories data
ifeq ($$(SHARED_SUPPORTED),)
$(1).DEFINES += ROBOTIK_PLUGIN_LIBRARY="lib$(1).so"
endif
endef
