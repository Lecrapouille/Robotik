# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Operator interface: world, robot camera, behavior tree and skills. Paths
# are relative to this directory.

TARGETS += RobotIK-Simulator
RobotIK-Simulator.DESCRIPTION := Operator interface: world, robot camera, behavior tree and skills
RobotIK-Simulator.SOURCES := *.cpp
RobotIK-Simulator.INCLUDES := .
RobotIK-Simulator.DEPENDS := robotik-core Compages imgui implot stb
RobotIK-Simulator.DEFINES = ROBOTIK_FONTS_DIR="$(imgui.DIR)misc/fonts"
RobotIK-Simulator.CXXFLAGS := -Wno-old-style-cast -Wno-sign-conversion -Wno-conversion \
    -Wno-float-equal -Wno-undef -Wno-shadow -Wno-double-promotion -Wno-cast-qual \
    -Wno-switch-default -Wno-useless-cast -Wno-zero-as-null-pointer-constant \
    -Wno-format-nonliteral -Wno-suggest-attribute=noreturn
ifeq ($(TARGET_OS),Emscripten)
    RobotIK-Simulator.CXXFLAGS += -Wno-unknown-warning-option -Wno-unused-parameter
    ifdef EXAEQUOS
        PKG_CONFIG_STATIC := 1
        RobotIK-Simulator.PKG_CONFIG := exa-wayland glfw
        RobotIK-Simulator.LDFLAGS := -sMIN_WEBGL_VERSION=2 -sMAX_WEBGL_VERSION=2 -sFULL_ES3
    else
        # imgui.DIR is known later: LDFLAGS is expanded when used.
        SIMULATOR_DIR := $(HERE)
        # The fonts of Dear ImGui are in the files of the page: without them,
        # the page falls back on the pixel font, blurred on a dense screen.
        # Each plugin linked into the page gives its stage (plugin.yaml and
        # its folders, made before the link by MyMakefile): what a plugin
        # leaves out of the page is its own STAGE_EXCLUDE. The page does not
        # hold the STL meshes of the asset packs.
        RobotIK-Simulator.DEFINES = ROBOTIK_FONTS_DIR="/fonts"
        RobotIK-Simulator.LDFLAGS = -sUSE_GLFW=3 -sMIN_WEBGL_VERSION=2 -sMAX_WEBGL_VERSION=2 -sFULL_ES3 \
            --shell-file $(abspath $(SIMULATOR_DIR)shell.html) \
            $(foreach t,$(ROBOTIK_BUILT_PLUGINS),--preload-file $(abspath $($t._STAGE_DIR))@/plugins/$(notdir $($t._STAGE_DIR))) \
            --preload-file $(abspath $(SIMULATOR_DIR)../../data/packs)@/data/packs \
            --preload-file $(imgui.DIR)misc/fonts/Roboto-Medium.ttf@/fonts/Roboto-Medium.ttf \
            --preload-file $(imgui.DIR)misc/fonts/Cousine-Regular.ttf@/fonts/Cousine-Regular.ttf \
            --exclude-file '*.stl' \
            -sFORCE_FILESYSTEM=1 -sASYNCIFY -sALLOW_MEMORY_GROWTH=1 -sGL_ENABLE_GET_PROC_ADDRESS \
            -sSTACK_SIZE=1048576
    endif
else
    RobotIK-Simulator.PKG_CONFIG := glfw3
    RobotIK-Simulator.LIBS := -ldl
endif

# Editor lifecycle regression checks use ImGui without a window or GPU.
ifneq ($(TARGET_OS),Emscripten)
TARGETS += RobotIK-Simulator-tests
RobotIK-Simulator-tests.TYPE := test
RobotIK-Simulator-tests.DESCRIPTION := Simulator editor identity and layout restoration
RobotIK-Simulator-tests.SOURCES := tests/*.cpp $(filter-out main.cpp,$(notdir $(wildcard $(HERE)*.cpp)))
RobotIK-Simulator-tests.INCLUDES := .
RobotIK-Simulator-tests.DEPENDS := $(RobotIK-Simulator.DEPENDS)
RobotIK-Simulator-tests.DEFINES = $(RobotIK-Simulator.DEFINES)
RobotIK-Simulator-tests.CXXFLAGS := $(RobotIK-Simulator.CXXFLAGS)
RobotIK-Simulator-tests.PKG_CONFIG := glfw3 gtest_main
RobotIK-Simulator-tests.LIBS := -ldl
endif
