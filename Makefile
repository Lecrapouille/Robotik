# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. It is available under the GNU GPL v3 or,
# for users who cannot use the GPL, under a commercial license.
# See LICENSING.md for details.

###############################################################################
# The project.
###############################################################################

PROJECT_NAME := RobotIK
PROJECT_VERSION := 0.4.0
COMPILATION_MODE ?= debug
CXX_STANDARD := c++20

###############################################################################
# The plugins to build.
#
# MicroDuck and HumanoidWalk download their models and ONNX Runtime on the
# first build; Reception needs the humanoid of HumanoidWalk. FlyBrain uses
# the whole connectome of the fly (about 100 MB) with FLYBRAIN_CONNECTOME=1.
#
# A plugin that cannot run on a platform says it in its own .mk file
# (EXCLUDE_OS := Emscripten): the web page (TOOLCHAIN=emscripten) holds the
# light plugins only, linked into it. 'make list-targets' shows the ones not
# built and why.
###############################################################################

#? The plugins to build: PLUGINS="A B" builds only A and B.
PLUGINS ?= HelloWorld Painter PickAndPlace DualArm LineFollower FlyBrain FactoryLine \
    MicroDuck HumanoidWalk Reception
override PLUGINS := $(sort $(PLUGINS))

#? The folders of the sources of the plugins: PLUGIN_DIRS="demos ~/my_plugins".
PLUGIN_DIRS ?= demos doc/tutorials

# The source folder of the plugin $(1), with a trailing slash: the first
# <dir>/<Name>/<Name>.mk found in PLUGIN_DIRS.
plugin-dir = $(dir $(firstword $(foreach d,$(PLUGIN_DIRS),$(wildcard $d/$(1)/$(1).mk))))

# A plugin asked for but not found stops make at once.
$(foreach p,$(PLUGINS),$(if $(call plugin-dir,$p),,$(error plugin $p is not in PLUGIN_DIRS ($(PLUGIN_DIRS)))))

###############################################################################
# The core library, its applications, the plugins and the tests, each
# declared in the directory of its sources. Compages and BlackThorn are
# compiled from their sources (external/external.mk).
###############################################################################

# A plugin is its <Name>.mk, and its app/app.mk when it has a program of its
# own.
SUBMAKEFILES := external/external.mk src/RobotIK/robotik.mk src/sim/sim.mk \
    src/link/link.mk src/run/run.mk src/story/story.mk demos/plugin.mk \
    $(foreach p,$(PLUGINS),$(call plugin-dir,$p)$p.mk $(wildcard $(call plugin-dir,$p)app/app.mk)) \
    tests/tests.mk

# MyMakefile reads SUBMAKEFILES and makes the rules of every target.
M ?= .makefile
include $(M)/MyMakefile.mk

###############################################################################
# Third parties from conda-forge.
###############################################################################

# Pinocchio and MuJoCo are installed with micromamba in external/forge: no
# sudo, nothing outside external/. Native builds only.
FORGE_DIR := external/forge
MAMBA_ROOT := external/.micromamba

#? Install Pinocchio and MuJoCo from conda-forge in external/forge.
.PHONY: forge
forge:
	$(Q)mkdir -p $(MAMBA_ROOT)
	$(Q)[ -x $(MAMBA_ROOT)/bin/micromamba ] || \
	    curl -Ls https://micro.mamba.pm/api/micromamba/linux-64/latest | tar -xj -C $(MAMBA_ROOT) bin/micromamba
	$(Q)$(MAMBA_ROOT)/bin/micromamba create -y -p $(FORGE_DIR) -c conda-forge pinocchio mujoco

###############################################################################
# Checks of the sources and of the documentation.
###############################################################################

#? Check the dependencies between the layers of the sources.
.PHONY: check-layers
check-layers:
	@python3 tests/scripts/check_layers.py .

#? Check that the relative links of the Markdown files resolve.
.PHONY: check-links
check-links:
	@python3 tests/scripts/check_links.py .

#? Play a scenario of another simulator with robotik-run --external: the
#? story hears the robot, the assertions pass, a wrong message is refused.
.PHONY: check-external
check-external: robotik-run
	@python3 tests/scripts/check_external.py $(BUILD)/bin/robotik-run \
	    tests/Plugin/fixtures/scenarios_only/scenarios/desk_external.scenario.yaml

#? Play a short session of the Reception story with robotik-story: two
#? answers that show the actors, no error.
.PHONY: check-story
check-story: robotik-story robotik_reception
	@printf '%s\n' '{"op": "reset", "seed": 1}' '{"op": "step", "time": 0.5}' '{"op": "quit"}' | \
	    $(BUILD)/bin/robotik-story $(BUILD)/lib/robotik/plugins/Reception/scenarios/welcome.scenario.yaml > $(BUILD)/check-story.jsonl
	@test "$$(grep -c '"actors": \[{' $(BUILD)/check-story.jsonl)" = 2 && ! grep -q '"error"' $(BUILD)/check-story.jsonl \
	    && echo "check-story: passed" || (cat $(BUILD)/check-story.jsonl; exit 1)

###############################################################################
# Checks of the memory.
###############################################################################

# SANITIZER=auto of MyMakefile: AddressSanitizer, with UndefinedBehaviorSanitizer
# when the compiler can link it, in a build folder of its own
# (build/linux-gcc-debug-address-undefined/); 'make check' sets the options
# of their reports. The tests run twice, the second time in a random order:
# a test that passes only after another one hides a shared state.
#? Run the tests with AddressSanitizer, then once more in a random order.
.PHONY: check-asan
check-asan:
	$(Q)$(MAKE) --no-print-directory SANITIZER=auto all check
	$(Q)$(MAKE) --no-print-directory SANITIZER=auto check TEST_ARGS=--gtest_shuffle

# 'make memcheck' of MyMakefile runs the tests in valgrind: it sees the
# values read before they are written (ASan does not). Leaks are left to
# ASan.
VALGRIND_FLAGS := --error-exitcode=1 --track-origins=yes --leak-check=no

#? Run the tests under valgrind memcheck (the same as 'make memcheck').
.PHONY: check-valgrind
check-valgrind: memcheck
