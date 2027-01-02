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
PLUGINS ?= HelloWorld Chatbot Painter PickAndPlace DualArm LineFollower FlyBrain FactoryLine \
    MicroDuck HumanoidWalk Reception MachineTending TidyRoom Webcam Sorter
override PLUGINS := $(sort $(PLUGINS))

#? The folders of the sources of the plugins: PLUGIN_DIRS="demos ~/my_plugins".
PLUGIN_DIRS ?= demos doc/tutorials

# The source folder of the plugin $(1), with a trailing slash: the first
# <dir>/<Name>/<Name>.mk found in PLUGIN_DIRS.
plugin-dir = $(dir $(firstword $(foreach d,$(PLUGIN_DIRS),$(wildcard $d/$(1)/$(1).mk))))

# A plugin asked for but not found stops make at once.
$(foreach p,$(PLUGINS),$(if $(call plugin-dir,$p),,$(error plugin $p is not in PLUGIN_DIRS ($(PLUGIN_DIRS)))))

###############################################################################
# The libraries (src/), what a program may add to them (extensions/), the
# applications (apps/), the C interface (bindings/), the plugins and the tests,
# each declared in the directory of its sources. Compages and BlackThorn are
# compiled from their sources (external/external.mk).
###############################################################################

# A plugin is its <Name>.mk, and its app/app.mk when it has a program of its
# own.
SUBMAKEFILES := external/external.mk \
    src/libraries.mk src/runtime/runtime.mk src/autonomy/autonomy.mk src/simulation/simulation.mk src/viewer/viewer.mk \
    extensions/llm-http/llm-http.mk extensions/prolog/prolog.mk extensions/onnx/onnx.mk \
    apps/sim/sim.mk apps/host/host.mk apps/run/run.mk apps/gen/gen.mk bindings/c/c.mk \
    doc/examples/examples.mk demos/plugin.mk \
    $(foreach p,$(PLUGINS),$(call plugin-dir,$p)$p.mk $(wildcard $(call plugin-dir,$p)app/app.mk)) \
    tests/tests.mk

# One job per 2 GiB of RAM, at most one per core: with one job per core,
# a machine with little memory swaps and stops answering. JOBS=n or -jn wins.
ifeq ($(origin JOBS),undefined)
    ROBOTIK_MEM_GIB := $(shell awk '/^MemTotal:/ { print int($$2 / 1048576) }' /proc/meminfo 2>/dev/null)
    ROBOTIK_CORES := $(shell getconf _NPROCESSORS_ONLN 2>/dev/null)
    JOBS := $(shell n=$$(( $(or $(ROBOTIK_MEM_GIB),2) / 2 )); c=$(or $(ROBOTIK_CORES),1); \
        [ $$n -lt 1 ] && n=1; [ $$n -gt $$c ] && n=$$c; echo $$n)
endif

# MyMakefile reads SUBMAKEFILES and makes the rules of every target.
M ?= .makefile
include $(M)/MyMakefile.mk

# make also writes compile_commands.json for clangd and the IDEs.
all: compile-commands

###############################################################################
# Third parties from conda-forge.
###############################################################################

# By default MuJoCo and Pinocchio are built from their sources
# (external/cmake). 'make forge' installs them with micromamba in
# external/forge instead, faster: no sudo, nothing outside external/. The next
# builds then use external/forge; remove it to go back to the sources.
# Native builds only.
FORGE_DIR := external/forge
MAMBA_ROOT := external/.micromamba

# The objects of the sources and of the forge use other headers and defines
# of Pinocchio. When the origin changes (make forge, or external/forge
# removed), remove the objects of RobotIK (core, hosts, plugins, tests), not
# those of the third parties: make compiles them again with the new origin.
PHYSICS_ORIGIN_STAMP := $(BUILD)/physics-origin
PHYSICS_ORIGIN := $(if $(ROBOTIK_FORGE),forge,sources)
ifneq ($(MAKECMDGOALS),forge)
ifneq ($(call read-stamp,$(PHYSICS_ORIGIN_STAMP)),$(PHYSICS_ORIGIN))
    ifneq ($(wildcard $(BUILD)/obj),)
        $(call print-warning,MuJoCo and Pinocchio now come from the $(PHYSICS_ORIGIN): compile RobotIK again)
        $(shell find $(wildcard $(BUILD)/obj/robotik* $(BUILD)/obj/RobotIK*) -name '*.o' -delete)
    endif
    $(call write-stamp,$(PHYSICS_ORIGIN_STAMP),$(PHYSICS_ORIGIN))
endif
endif

# Say where MuJoCo and Pinocchio come from, once, when make builds something.
ifeq ($(MAKELEVEL)$(PROGRESS_COUNTING),0)
ifneq ($(filter-out $(PASSIVE_GOALS) forge,$(or $(MAKECMDGOALS),all)),)
    ifneq ($(ROBOTIK_FORGE),)
        $(call print-info,MuJoCo and Pinocchio: conda-forge (external/forge). Remove external/forge to build them from their sources)
    else ifeq ($(TARGET_OS),Emscripten)
        $(call print-info,MuJoCo and Pinocchio: built from their sources (external/cmake))
    else
        $(call print-info,MuJoCo and Pinocchio: built from their sources (external/cmake). For a faster build with less memory: make forge)
    endif
endif
endif

#? Remove the MuJoCo and Pinocchio of conda-forge: the next make builds them from their sources.
.PHONY: clean-forge remove-forge
clean-forge: remove-forge
remove-forge:
	$(call print-simple,Cleaning,forge,$(SPACE)$(FORGE_DIR) $(MAMBA_ROOT))
	$(Q)$(call remove-dir,$(FORGE_DIR))
	$(Q)$(call remove-dir,$(MAMBA_ROOT))

# veryclean removes the third parties: those of conda-forge too.
CLEAN_FILES += $(FORGE_DIR) $(MAMBA_ROOT)

#? Install Pinocchio and MuJoCo from conda-forge in external/forge (faster than the sources).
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
check-layers: compile-commands
	@python3 tests/scripts/check_layers.py .

#? Check that librobotik-runtime compiles without exceptions (-fno-exceptions).
.PHONY: check-no-exceptions
check-no-exceptions: compile-commands
	@python3 tests/scripts/check_no_exceptions.py .

#? Build the witness of the real-time core (one robot, a fake driver) with
#? only Common, Hal, Robot and the libraries allowed there; list what else
#? it needs, count the allocations of its cycle; then link a mission with
#? librobotik-autonomy and librobotik-runtime alone (ROADMAP-TEMPS-REEL.md, P0-P7).
#? A failed check fails the command, after the report.
.PHONY: rt-witness
rt-witness: robotik-simulation compile-commands
	@python3 tests/scripts/check_rt_witness.py .

#? Check that the relative links of the Markdown files resolve.
.PHONY: check-links
check-links:
	@python3 tests/scripts/check_links.py .

ifeq ($(TARGET_OS),Linux)
#? Build and run the headless C++ lessons from doc/examples/ (needs HelloWorld).
.PHONY: check-examples
check-examples: robotik-example-inspect robotik-example-open \
                robotik-example-joint robotik-example-ways robotik-example-fk \
                robotik-example-ik robotik-example-trajectory robotik-example-sensor \
                robotik-example-straight robotik-example-cell robotik-example-base \
                robotik-example-camera robotik-example-skill robotik-example-write-skill \
                robotik-example-two-robots robotik-example-fault robotik-example-tree \
                robotik-example-scenario robotik-example-replan robotik-example-learn \
                robotik-example-ask robotik-example-learning robotik-example-backend \
                robotik-example-teleop robotik-example-same-mission robotik-example-compiled-robot \
                robotik-example-calibrate robotik-example-recover robotik-example-degraded \
                robotik_hello_world
	$(BUILD)/bin/robotik-example-inspect
	$(BUILD)/bin/robotik-example-joint
	$(BUILD)/bin/robotik-example-ways
	$(BUILD)/bin/robotik-example-open
	$(BUILD)/bin/robotik-example-fk
	$(BUILD)/bin/robotik-example-ik
	$(BUILD)/bin/robotik-example-trajectory
	$(BUILD)/bin/robotik-example-sensor
	$(BUILD)/bin/robotik-example-straight
	$(BUILD)/bin/robotik-example-cell
	$(BUILD)/bin/robotik-example-base
	$(BUILD)/bin/robotik-example-camera
	$(BUILD)/bin/robotik-example-skill
	$(BUILD)/bin/robotik-example-write-skill
	$(BUILD)/bin/robotik-example-two-robots
	$(BUILD)/bin/robotik-example-fault
	$(BUILD)/bin/robotik-example-tree
	$(BUILD)/bin/robotik-example-scenario \
	    $(BUILD)/lib/robotik/plugins/HelloWorld/scenarios/hello.scenario.yaml
	$(BUILD)/bin/robotik-example-replan
	$(BUILD)/bin/robotik-example-learn
	$(BUILD)/bin/robotik-example-ask
	$(BUILD)/bin/robotik-example-learning
	$(BUILD)/bin/robotik-example-backend
	$(BUILD)/bin/robotik-example-teleop
	$(BUILD)/bin/robotik-example-same-mission
	$(BUILD)/bin/robotik-example-compiled-robot
	$(BUILD)/bin/robotik-example-calibrate
	$(BUILD)/bin/robotik-example-recover
	$(BUILD)/bin/robotik-example-degraded
endif

#? Play every scenario of the plugins that are built, without a window
#? (DEMOS="TidyRoom DualArm" plays only those of these plugins).
.PHONY: check-demos
check-demos: robotik-sim
	@python3 tests/scripts/check_demos.py $(BUILD)/bin/robotik-sim \
	    $(BUILD)/lib/robotik/plugins $(DEMOS)

#? Play a scenario of another simulator with robotik-run --external: the
#? story hears the robot, the assertions pass, a wrong message is refused;
#? then the runs of an experiment, one after the other on one connection.
.PHONY: check-external
check-external: robotik-run
	@python3 tests/scripts/check_external.py $(BUILD)/bin/robotik-run \
	    tests/Plugin/fixtures/scenarios_only/scenarios/desk_external.scenario.yaml \
	    tests/Plugin/fixtures/scenarios_only/experiments/desk_external.experiment.yaml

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
