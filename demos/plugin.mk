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
ifeq ($(TARGET_OS),Windows)
# As in src/RobotIK/robotik.mk: a static library may be in two DLL.
$(1).LDFLAGS += -Wl,--allow-multiple-definition
endif
ifeq ($$(SHARED_SUPPORTED),)
$(1).DEFINES += ROBOTIK_PLUGIN_LIBRARY="lib$(1).so"
endif
endef

# ONNX Runtime executes the learned walking controllers for MicroDuck and
# HumanoidWalk. Its license is MIT. Download the NuGet package, which contains
# headers and libraries for each platform. Check its SHA256 and extract it
# once into the MyMakefile cache. MyMakefile handles only .tar* and .zip
# archives, so this rule extracts the package and passes the folder as PATH.
# Download only when building a target that needs it. Disabled plugins cause
# no download.
ORT_VERSION := 1.20.1
ORT_SHA256 := 9c32108e9a1c78b090a95c2a219f244dd5f067d4caf68fb0f967103f3f20839c
ORT_URL := https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime/$(ORT_VERSION)/microsoft.ml.onnxruntime.$(ORT_VERSION).nupkg
ORT_ARCH := $(if $(filter aarch64 arm64,$(HOST_ARCH)),arm64,x64)
ORT_CACHE := $(or $(EXTERNAL_CACHE),$(MYMAKEFILE_CACHE),$(or $(XDG_CACHE_HOME),$(HOME)/.cache)/mymakefile)
ORT_ZIP := $(ORT_CACHE)/downloads/$(notdir $(ORT_URL))
ORT_HOME := $(ORT_CACHE)/sources/onnxruntime-nuget/$(ORT_VERSION)-linux-$(ORT_ARCH)
ORT_LIBDIR := runtimes/linux-$(ORT_ARCH)/native
ORT_DONE := $(ORT_HOME)/.robotik-ok

# Downloads (unless done), checks and unpacks the package. The library has
# the soname libonnxruntime.so.1: a link gives that name to the loader.
ORT_FETCH := set -e; mkdir -p $(dir $(ORT_ZIP)) $(ORT_HOME); \
    test -f $(ORT_ZIP) || curl -fsSL --retry 5 --retry-all-errors -o $(ORT_ZIP) $(ORT_URL); \
    echo "$(ORT_SHA256)  $(ORT_ZIP)" | sha256sum -c --quiet -; \
    unzip -q -o $(ORT_ZIP) 'build/native/include/*' '$(ORT_LIBDIR)/*' -d $(ORT_HOME); \
    ln -sf libonnxruntime.so $(ORT_HOME)/$(ORT_LIBDIR)/libonnxruntime.so.1; \
    echo $(ORT_URL) > $(ORT_DONE)

# The marker is a generated header of the target: MyMakefile makes it
# before compiling the targets depending on onnxruntime. Read once, by the
# first plugin asking for it.
define ROBOTIK_ONNXRUNTIME
ifeq ($$(filter onnxruntime,$$(TARGETS)),)
TARGETS += onnxruntime
onnxruntime.PATH := $$(ORT_HOME)
onnxruntime.PUBLIC_INCLUDES := build/native/include
onnxruntime.LIBRARIES := $$(ORT_LIBDIR)/libonnxruntime.so
onnxruntime.GENERATED_HEADERS := $$(ORT_DONE)
$$(ORT_DONE):
	@echo "*** Downloading: onnxruntime $$(ORT_VERSION) => $$(ORT_HOME)"
	@$$(ORT_FETCH)
$$(ORT_HOME)/$$(ORT_LIBDIR)/libonnxruntime.so: $$(ORT_DONE) ;
endif
endef
