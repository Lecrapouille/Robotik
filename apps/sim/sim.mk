# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Operator interface: world, robot camera, behavior tree and skills. Paths
# are relative to this directory.

TARGETS += robotik-sim
robotik-sim.DESCRIPTION := Operator interface: world, robot camera, behavior tree and skills
# App (the run and the state of the panels), MainLoop and main are here; the
# rest is sorted in the folders below.
SIMULATOR_FOLDERS := Panels Views Workspace Display UI
robotik-sim.SOURCES := *.cpp $(SIMULATOR_FOLDERS:%=%/*.cpp)
robotik-sim.INCLUDES := .
robotik-sim.DEPENDS := robotik-viewer robotik-simulation Compages imgui implot stb TimedPetriViewer
robotik-sim.DEFINES = ROBOTIK_FONTS_DIR="$(imgui.DIR)misc/fonts"
robotik-sim.CXXFLAGS := -Wno-old-style-cast -Wno-sign-conversion -Wno-conversion \
    -Wno-float-equal -Wno-undef -Wno-shadow -Wno-double-promotion -Wno-cast-qual \
    -Wno-switch-default -Wno-useless-cast -Wno-zero-as-null-pointer-constant \
    -Wno-format-nonliteral -Wno-suggest-attribute=noreturn
ifeq ($(TARGET_OS),Emscripten)
    robotik-sim.CXXFLAGS += -Wno-unknown-warning-option -Wno-unused-parameter
    ifdef EXAEQUOS
        PKG_CONFIG_STATIC := 1
        robotik-sim.PKG_CONFIG := exa-wayland glfw
        robotik-sim.LDFLAGS := -sMIN_WEBGL_VERSION=2 -sMAX_WEBGL_VERSION=2 -sFULL_ES3
    else
        # imgui.DIR is known later: LDFLAGS is expanded when used.
        SIMULATOR_DIR := $(HERE)
        # Include the Dear ImGui fonts in the web files. Without them, the
        # default pixel font looks blurred on high-resolution screens. Each
        # linked plugin supplies its files before the page links. Its
        # STAGE_EXCLUDE selects files to leave out. The page excludes the
        # asset-pack STL meshes.
        robotik-sim.DEFINES = ROBOTIK_FONTS_DIR="/fonts"
        robotik-sim.LDFLAGS = -sUSE_GLFW=3 -sMIN_WEBGL_VERSION=2 -sMAX_WEBGL_VERSION=2 -sFULL_ES3 \
            --shell-file $(abspath $(SIMULATOR_DIR)web/shell.html) \
            $(foreach t,$(ROBOTIK_BUILT_PLUGINS),--preload-file $(abspath $($t._STAGE_DIR))@/plugins/$(notdir $($t._STAGE_DIR))) \
            --preload-file $(abspath $(SIMULATOR_DIR)../../data/packs)@/data/packs \
            --preload-file $(imgui.DIR)misc/fonts/Roboto-Medium.ttf@/fonts/Roboto-Medium.ttf \
            --preload-file $(imgui.DIR)misc/fonts/Cousine-Regular.ttf@/fonts/Cousine-Regular.ttf \
            --exclude-file '*.stl' \
            -sFORCE_FILESYSTEM=1 -sASYNCIFY -sALLOW_MEMORY_GROWTH=1 -sGL_ENABLE_GET_PROC_ADDRESS \
            -sSTACK_SIZE=1048576
    endif
else
    robotik-sim.DEPENDS += robotik-host robotik-llm-http $(ROBOTIK_PROLOG)
    robotik-sim.PKG_CONFIG := glfw3
    robotik-sim.LIBS := $(if $(filter Windows,$(TARGET_OS)),,-ldl)
endif

# Editor lifecycle regression checks use ImGui without a window or GPU.
ifneq ($(TARGET_OS),Emscripten)
TARGETS += robotik-sim-tests
robotik-sim-tests.TYPE := test
robotik-sim-tests.DESCRIPTION := Simulator editor identity and layout restoration
robotik-sim-tests.SOURCES := tests/*.cpp $(filter-out main.cpp,$(notdir $(wildcard $(HERE)*.cpp))) $(SIMULATOR_FOLDERS:%=%/*.cpp)
robotik-sim-tests.INCLUDES := .
robotik-sim-tests.DEPENDS := $(robotik-sim.DEPENDS)
robotik-sim-tests.DEFINES = $(robotik-sim.DEFINES)
robotik-sim-tests.CXXFLAGS := $(robotik-sim.CXXFLAGS)
robotik-sim-tests.PKG_CONFIG := glfw3 gtest_main
robotik-sim-tests.LIBS := $(if $(filter Windows,$(TARGET_OS)),,-ldl)
endif
