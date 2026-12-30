# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Neural networks in ONNX files, for the plugins that see or walk with one:
# headers only, on ONNX Runtime. A plugin asks for them in its .mk, and the
# others cost nothing:
#
#   $(eval $(ROBOTIK_ONNX))
#   robotik_my_robot.DEPENDS := robotik-onnx
#
# Then #include "onnx/YoloxDetector.hpp". Paths are relative to this
# directory. Linux only today (the package of ONNX Runtime below).

# ONNX Runtime executes the networks. Its license is MIT. Download the NuGet package, which contains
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
ROBOTIK_ONNX_INCLUDES := $(abspath $(HERE)..)

define ROBOTIK_ONNX
ifeq ($$(filter onnxruntime,$$(TARGETS)),)
TARGETS += onnxruntime robotik-onnx
robotik-onnx.TYPE := header-only
robotik-onnx.DESCRIPTION := Networks in ONNX files: detectors and learned controllers
robotik-onnx.PUBLIC_INCLUDES := $$(ROBOTIK_ONNX_INCLUDES)
robotik-onnx.INSTALL := no
robotik-onnx.DEPENDS := onnxruntime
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
