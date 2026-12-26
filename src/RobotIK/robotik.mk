# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The three libraries of RobotIK, one per part of the layers
# (ROADMAP-TEMPS-REEL.md, P4; tests/scripts/check_layers.py checks the
# includes, --no-undefined checks the links):
#
#   robotik-rt          Common, Hal, Robot: what runs on the robot. No
#                       physics engine, no 3D world, no YAML.
#   robotik-core        Autonomy, Mission: what decides (skills, beliefs,
#                       trees, planner, dialog, the mission of a team).
#                       Uses robotik-rt.
#   robotik-simulation  Simulation: engines, assets, scenes,
#                       cells, simulated missions, files, plugins. Uses
#                       robotik-core. The hosts and the plugins link it.
#   robotik-viewer      Viewer: the 3D view of a simulation, drawn by the
#                       Compages renderer (OpenGL). Uses robotik-simulation.
#                       No library below it and not the C interface link
#                       it: a program without a screen carries no OpenGL.
#
# Shared, so that the simulator and the plugins it loads share one copy of
# each (its registries, its signals). Paths are relative to this directory.

# The sources of the folders $(1) of src/RobotIK, relative to this directory.
robotik-sources = $(patsubst $(HERE)%,%,$(foreach d,$(1),$(call rwildcard,$(HERE)$(d),*.cpp)))

# What the three libraries share: warnings, private headers, link checks.
# Plugins and apps see include/ only; src/ holds the private headers of the
# core, for the core, its tests and its hosts.
ROBOTIK_LIBS := robotik-rt robotik-core robotik-simulation robotik-viewer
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
ROBOTIK_PHYSICS := $(if $(filter forge,$(TARGETS)),forge,eigen physics)

TARGETS += $(ROBOTIK_LIBS)
$(foreach t,$(ROBOTIK_LIBS),$(eval $(t).TYPE := shared) \
    $(eval $(t).INCLUDES := ..) $(eval $(t).CXXFLAGS := $(ROBOTIK_CXXFLAGS)) \
    $(eval $(t).LDFLAGS := $(ROBOTIK_LDFLAGS)))

robotik-rt.DESCRIPTION := RobotIK on the robot: joints, sensors, actuators, kinematics, motion, the hardware interface
robotik-rt.SOURCES := $(call robotik-sources,Common Hal Robot)
robotik-rt.PUBLIC_INCLUDES := ../../include
# pugixml inside the library, under another name: Compages World brings its
# own copy, and the dynamic linker could mix them.
robotik-rt.DEFINES := PUGIXML_HEADER_ONLY pugi=robotik_rt_pugixml
robotik-rt.DEPENDS := Compages pugixml ruckig $(ROBOTIK_PHYSICS)

robotik-core.DESCRIPTION := RobotIK decisions: skills, beliefs, behavior trees, planner, dialog, missions
robotik-core.SOURCES := $(call robotik-sources,Autonomy Mission)
robotik-core.DEPENDS := robotik-rt blackthorn kairos TimedPetriNet TimedPetriIO

robotik-simulation.DESCRIPTION := RobotIK simulation: physics, scenes, cells, simulated missions, scenarios, plugins
robotik-simulation.SOURCES := $(call robotik-sources,Simulation)
robotik-simulation.DEPENDS := robotik-core Compages-World pugixml TimedPetriMaxPlus TimedPetriAnalysis
ifneq ($(TARGET_OS),Emscripten)
    robotik-simulation.LIBS := $(if $(filter Windows,$(TARGET_OS)),,-ldl)
endif

robotik-viewer.DESCRIPTION := RobotIK viewer: the 3D view of a simulation, drawn by Compages
robotik-viewer.SOURCES := $(call robotik-sources,Viewer)
# An OpenGL context without a window: EGL on Linux, a refusal elsewhere.
robotik-viewer.SOURCES := $(filter-out Viewer/OffscreenGpu$(if $(filter Linux,$(TARGET_OS)),None).cpp,$(robotik-viewer.SOURCES))
robotik-viewer.DEPENDS := robotik-simulation Compages
# The window of robotik::Viewer (GLFW) and the context without a window of
# robotik::OffscreenGpu (EGL, Linux only). On the web, GLFW comes with the
# page (-sUSE_GLFW=3).
ifeq ($(TARGET_OS),Linux)
    robotik-viewer.DEPENDS += Compages-Headless
    robotik-viewer.PKG_CONFIG := glfw3 egl
else ifneq ($(TARGET_OS),Emscripten)
    robotik-viewer.PKG_CONFIG := glfw3
endif
robotik-simulation.PROJECT_INFO := 1
# The executables of BUILD/bin find the asset packs in ../share/robotik/packs
# and the language models in ../share/robotik/llms, as once installed: links
# to data/packs and data/llms.
ROBOTIK_PACKS := $(abspath $(HERE)../../data/packs)
ROBOTIK_LLMS := $(abspath $(HERE)../../data/llms)
robotik-simulation.POST_BUILD := mkdir -p $$(BUILD)/share/robotik && ln -sfn $(ROBOTIK_PACKS) $$(BUILD)/share/robotik/packs && ln -sfn $(ROBOTIK_LLMS) $$(BUILD)/share/robotik/llms
# Windows looks for a DLL beside the program: MuJoCo goes there.
ifeq ($(TARGET_OS),Windows)
    robotik-simulation.POST_BUILD += && cp -f $$(BUILD)/obj/physics/prefix/bin/libmujoco.dll $$(BUILD)/bin/
endif
