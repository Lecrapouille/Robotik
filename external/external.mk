# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Third parties, fetched on the first build; their commits are locked in
# external/versions.lock (commit it). Compages and BlackThorn are built
# by MyMakefile 3: their own .mk files declare
# their libraries and third parties. For a local copy of one of them:
#   make CompagesProject.PATH=$$HOME/MyGithub/Compages
#   make TimedPetriNetEditor.PATH=$$HOME/MyGithub/TimedPetriNetEditor
#
# MuJoCo and Pinocchio are built from their sources (target physics), for the
# desktop as for the web page. On the desktop, 'make forge' installs them from
# conda-forge in external/forge instead: faster, and then used in place of
# the sources.

# The file of a shared library built by CMake, linked by its path: the
# import library on Windows (the .dll goes into bin/).
PHYSICS_LIB_EXT := $(if $(filter Windows,$(TARGET_OS)),.dll.a,$(SHARED_EXT))

################################################################################
### Compages: the GPU, world and renderer layers. License: GPL-3.0
TARGETS += CompagesProject
CompagesProject.GIT := https://github.com/Lecrapouille/Compages.git
CompagesProject.MAKEFILES := Compages.mk external/external.mk

################################################################################
### BlackThorn: behavior trees (with rapidyaml). License: GPL-3.0
TARGETS += BlackThorn
BlackThorn.GIT := https://github.com/Lecrapouille/BlackThorn.git
BlackThorn.MAKEFILES := BlackThorn.mk external/external.mk

################################################################################
### TimedPetriNetEditor: its libraries (Petri nets, GRAFCET, (max,+)
### algebra, analyses, viewer), not its editor. License: GPL-3.0
TARGETS += TimedPetriNetEditor
TimedPetriNetEditor.GIT := https://github.com/Lecrapouille/TimedPetriNetEditor.git
TimedPetriNetEditor.VERSION := master
TimedPetriNetEditor.MAKEFILES := TimedPetriNet.mk external/external.mk

################################################################################
### Dear ImGui, with the GLFW and OpenGL 3 backends: the one of the
### simulator, also used by BlackThorn. License: MIT
TARGETS += imgui
imgui.GIT := https://github.com/ocornut/imgui.git
imgui.VERSION := docking
imgui.TYPE := static
imgui.SOURCES := imgui.cpp imgui_draw.cpp imgui_tables.cpp imgui_widgets.cpp \
    misc/cpp/imgui_stdlib.cpp backends/imgui_impl_glfw.cpp backends/imgui_impl_opengl3.cpp
imgui.PUBLIC_INCLUDES := . backends misc/cpp
ifeq ($(TARGET_OS),Emscripten)
    ifdef EXAEQUOS
        imgui.PKG_CONFIG := glfw
    endif
else
    imgui.PKG_CONFIG := glfw3
endif

################################################################################
### Immediate Mode Plotting. License: MIT
TARGETS += implot
implot.GIT := https://github.com/epezent/implot.git
implot.TYPE := static
implot.SOURCES := implot.cpp implot_items.cpp
implot.PUBLIC_INCLUDES := .
implot.DEPENDS := imgui

################################################################################
### Ruckig: time law of a move under velocity, acceleration and jerk
### limits (community version). Only src/RobotIK/Robot/Motion/Ruckig/
### includes it. License: MIT
TARGETS += ruckig
ruckig.GIT := https://github.com/pantor/ruckig.git
ruckig.VERSION := v0.19.4
ruckig.TYPE := static
# Not the cloud client (Ruckig Pro over the network).
ruckig.SOURCES := src/ruckig/brake.cpp src/ruckig/position_*.cpp src/ruckig/velocity_*.cpp
ruckig.PUBLIC_INCLUDES := include
ruckig.CXXFLAGS := -w -D_USE_MATH_DEFINES

################################################################################
### cpp-httplib: HTTP client of the language models, header only, with
### OpenSSL for https. Only src/llm/ (robotik-llm-http) includes it. Desktop
### only. License: MIT
ifneq ($(TARGET_OS),Emscripten)
TARGETS += cpp-httplib
cpp-httplib.GIT := https://github.com/yhirose/cpp-httplib.git
cpp-httplib.PUBLIC_INCLUDES := .
endif

################################################################################
### Kairos: task planning. License: Apache-2.0
TARGETS += kairos
kairos.GIT := https://github.com/PlanSys2/kairos.git
kairos.VERSION := 1.0.7
kairos.TYPE := cmake
ifneq ($(filter Emscripten Windows,$(TARGET_OS)),)
    # The page has no shared library, and the DLL of Kairos exports nothing
    # to its own libraries: Kairos is its static libraries.
    kairos.CMAKE_ARGS := -DKAIROS_BUILD_TESTS=OFF -DKAIROS_BUILD_CLI=OFF -DKAIROS_SHARED=OFF
    kairos.PUBLIC_DEFINES := KAIROS_STATIC_DEFINE
    ifeq ($(TARGET_OS),Windows)
        # Two POSIX functions Windows does not have.
        kairos.CMAKE_ARGS += "-DCMAKE_CXX_FLAGS=-isystem $(abspath $(HERE)windows)"
    endif
    kairos.LIBRARIES := kairos kairos_orchestrator kairos_validate kairos_temporal kairos_plan \
        kairos_search kairos_heuristics kairos_sas kairos_normalize kairos_ground kairos_lift \
        kairos_state kairos_semantic kairos_pddl kairos_core
else
    kairos.CMAKE_ARGS := -DKAIROS_BUILD_TESTS=OFF -DKAIROS_BUILD_CLI=ON -DKAIROS_SHARED=ON
    kairos.LIBRARIES := libkairos$(PHYSICS_LIB_EXT)
endif

# conda-forge on the desktop when 'make forge' made external/forge, else the
# sources (always on the web page).
ifeq ($(TARGET_OS),Emscripten)
    ROBOTIK_FORGE :=
else
    ROBOTIK_FORGE := $(wildcard $(HERE)forge/include/pinocchio/parsers/urdf.hpp)
endif

ifeq ($(ROBOTIK_FORGE),)

################################################################################
### Eigen: linear algebra, header only. License: MPL-2.0
TARGETS += eigen
# Keep source builds on GitHub for environments that block GitLab.
eigen.GIT := https://github.com/eigen-mirror/eigen.git
eigen.VERSION := 3.4.0
eigen.PUBLIC_INCLUDES := .

################################################################################
### MuJoCo: physics. License: Apache-2.0
TARGETS += mujoco-src
mujoco-src.GIT := https://github.com/google-deepmind/mujoco.git
mujoco-src.VERSION := 3.16.0

################################################################################
### Pinocchio: kinematics. License: BSD-2-Clause
TARGETS += pinocchio-src
pinocchio-src.GIT := https://github.com/stack-of-tasks/pinocchio.git
pinocchio-src.VERSION := v4.1.0
pinocchio-src.SUBMODULES := 1

################################################################################
### urdfdom: URDF reader of Pinocchio. License: BSD-3-Clause
TARGETS += urdfdom-src urdfdom_headers-src console_bridge-src
urdfdom-src.GIT := https://github.com/ros/urdfdom.git
urdfdom-src.VERSION := 6.0.2
urdfdom_headers-src.GIT := https://github.com/ros/urdfdom_headers.git
urdfdom_headers-src.VERSION := 3.0.1
console_bridge-src.GIT := https://github.com/ros/console_bridge.git
console_bridge-src.VERSION := 1.0.2

################################################################################
### Boost: used by Pinocchio. License: BSL-1.0
TARGETS += boost-src
boost-src.URL := https://github.com/boostorg/boost/releases/download/boost-1.90.0/boost-1.90.0-cmake.tar.xz
boost-src.SHA256 := aca59f889f0f32028ad88ba6764582b63c916ce5f77b31289ad19421a96c555f
boost-src.SUBDIR := boost-1.90.0

################################################################################
### physics: MuJoCo, Pinocchio and the libraries above, built in order by
### external/cmake/CMakeLists.txt in one prefix (static libraries for the
### page, shared ones on the desktop). The targets above are only their
### sources.
TARGETS += physics
physics.TYPE := cmake
physics.PATH := cmake
# = and not :=, the folders are known once the sources are fetched.
# The checksum of external/cmake/ builds again when its files change.
PHYSICS_SUM := $(firstword $(shell cat $(sort $(wildcard $(HERE)cmake/*)) | cksum))
physics.CMAKE_ARGS = -DROBOTIK_PHYSICS_FILES=$(PHYSICS_SUM) -DMUJOCO_SOURCE=$(abspath $(mujoco-src.DIR)) \
    -DPINOCCHIO_SOURCE=$(abspath $(pinocchio-src.DIR)) -DEIGEN_SOURCE=$(abspath $(eigen.DIR)) \
    -DURDFDOM_SOURCE=$(abspath $(urdfdom-src.DIR)) -DURDFDOM_HEADERS_SOURCE=$(abspath $(urdfdom_headers-src.DIR)) \
    -DCONSOLE_BRIDGE_SOURCE=$(abspath $(console_bridge-src.DIR)) -DBOOST_SOURCE=$(abspath $(boost-src.DIR))
physics.PUBLIC_INCLUDES := include include/urdfdom_headers
ifeq ($(TARGET_OS),Emscripten)
    # Static libraries: every one, in the order of the link.
    physics.LIBRARIES := pinocchio_parsers pinocchio_default urdfdom_model console_bridge \
        boost_filesystem boost_serialization boost_atomic \
        mujoco ccd qhullstatic_r tinyobjloader miniz tinyxml2
else
ifeq ($(TARGET_OS),Windows)
    # MuJoCo is a DLL, the others are static (external/cmake/CMakeLists.txt).
    physics.LIBRARIES := pinocchio_parsers pinocchio_default urdfdom_model console_bridge \
        boost_filesystem boost_serialization boost_atomic libmujoco.dll.a tinyxml2
else
    # Shared libraries: they bring the ones they need.
    physics.LIBRARIES := libpinocchio_parsers$(PHYSICS_LIB_EXT) libpinocchio_default$(PHYSICS_LIB_EXT) \
        libmujoco$(PHYSICS_LIB_EXT)
endif
endif
physics.PUBLIC_DEFINES := PINOCCHIO_ENABLE_TEMPLATE_INSTANTIATION PINOCCHIO_WITH_URDFDOM \
    PINOCCHIO_URDFDOM_HEADERS_MAJOR_VERSION=3 PINOCCHIO_URDFDOM_HEADERS_MINOR_VERSION=0 \
    PINOCCHIO_URDFDOM_HEADERS_PATCH_VERSION=1 BOOST_FUSION_INVOKE_MAX_ARITY=12 \
    BOOST_VARIANT_LIMIT_TYPES=30 BOOST_MPL_LIMIT_LIST_SIZE=30 BOOST_MPL_LIMIT_VECTOR_SIZE=30 \
    BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
ifeq ($(TARGET_OS),Windows)
    # An object file of Windows holds 65535 sections at most; the templates of
    # Eigen and Pinocchio make more.
    CXXFLAGS += -Wa,-mbig-obj
    # A static library used by two DLL is in both, and a program that links
    # both sees it twice: the first copy is taken.
    LDFLAGS += -Wl,--allow-multiple-definition
    # The headers of Pinocchio take every Windows compiler for MSVC. M_PI is
    # not in the standard: MinGW hides it with -std=c++20.
    physics.PUBLIC_DEFINES += __FUNCSIG__=__PRETTY_FUNCTION__ _USE_MATH_DEFINES \
        PINOCCHIO_STATIC PINOCCHIO_PARSERS_STATIC \
        PINOCCHIO_EXPLICIT_INSTANTIATION_DECLARATION_DLLAPI= \
        PINOCCHIO_EXPLICIT_INSTANTIATION_DEFINITION_DLLAPI= \
        URDFDOM_STATIC CONSOLE_BRIDGE_STATIC_DEFINE
endif

else

################################################################################
### forge: Pinocchio, MuJoCo and Eigen from conda-forge in external/forge
### ('make forge'), in place of the sources. License: those of the packages
TARGETS += forge
forge.PATH := forge
forge.PUBLIC_INCLUDES := include include/eigen3
# What the CMake package of Pinocchio gives its users: without them,
# Boost cannot hold its 25 joint types in one variant.
forge.PUBLIC_DEFINES := BOOST_VARIANT_LIMIT_TYPES=30 BOOST_MPL_LIMIT_LIST_SIZE=30 BOOST_MPL_LIMIT_VECTOR_SIZE=30 \
    BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS BOOST_FUSION_INVOKE_MAX_ARITY=12 \
    PINOCCHIO_ENABLE_TEMPLATE_INSTANTIATION
# Pinocchio of conda-forge is built for the baseline x86_64. Code built for
# AVX (-march=native, or a system that targets x86-64-v3 by default, as
# Ubuntu 26.04) aligns and frees the Eigen matrices in another way, and a
# matrix made by Pinocchio crashes in our code. Build for the same CPU.
ifeq ($(TARGET_ARCH),x86_64)
    CXXFLAGS += -march=x86-64
    CFLAGS += -march=x86-64
endif
# The libraries of conda need its libstdc++, newer than the one of an
# older system. A DT_RPATH (--disable-new-dtags) is searched before
# LD_LIBRARY_PATH, a DT_RUNPATH after it: a LD_LIBRARY_PATH that names
# the system folder would load the old libstdc++ first.
forge.LIBS := -L$(abspath $(HERE)forge/lib) -Wl,-rpath,$(abspath $(HERE)forge/lib) \
    -Wl,--disable-new-dtags -lpinocchio_parsers -lpinocchio_default -lmujoco

endif

################################################################################
### Under AddressSanitizer Eigen aligns its heap blocks by hand, but Pinocchio
### was built without it: a matrix allocated in Pinocchio and freed in our
### code would free a wrong address.
ifneq ($(filter address,$(subst $(COMMA), ,$(SANITIZER))),)
    $(if $(ROBOTIK_FORGE),forge,physics).PUBLIC_DEFINES += EIGEN_MALLOC_ALREADY_ALIGNED=1
endif
