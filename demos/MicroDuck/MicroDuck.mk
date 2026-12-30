# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The plugin MicroDuck: a microduck walking by a learned policy (not in the
# web page: no ONNX Runtime there). Paths are relative to this directory.

# Nor on macOS and Windows yet: ONNX Runtime is taken for Linux only
# (extensions/onnx/onnx.mk).
EXCLUDE_OS := Emscripten Darwin Windows
$(eval $(ROBOTIK_ONNX))
TARGETS += microduck_rl robotik_microduck

### Microduck body and scenes (meshes CC BY-NC-SA 4.0). License: Apache-2.0
microduck_rl.GIT := https://github.com/pollen-robotics/microduck_rl.git
microduck_rl.VERSION := develop

### Pollen's simulator of the whole robot (the services robotd, tof, sounds,
### ... in Rust; scripts/duck-sim), fetched only: its build is in
### doc/guides/install-microduck-simulator.md. License: Apache-2.0
TARGETS += microduck
microduck.GIT := https://github.com/pollen-robotics/microduck.git
microduck.COMMIT := 600d1236da80cde78352cdf07cb6efb3da3f2020

robotik_microduck.DESCRIPTION := Microduck walking by a learned policy
robotik_microduck.SOURCES := src/*.cpp
robotik_microduck.DEPENDS := robotik-onnx onnxruntime
$(eval $(call ROBOTIK_PLUGIN,robotik_microduck,MicroDuck))

# The body, the scenes and the policy, made from microduck_rl.
DUCK_DIR := $(HERE)
robotik_microduck.STAGE_DEPENDS := $(abspath $(HERE)data/microduck)/walk.onnx
$(abspath $(HERE)data/microduck)/walk.onnx: $(HERE)prepare_assets.py $(HERE)data/microduck.robot.yaml | microduck_rl
	python3 -I $(DUCK_DIR)prepare_assets.py $(microduck_rl.DIR) $(DUCK_DIR)

# make veryclean removes the pack made above and the Rust and Python tools of
# the Pollen simulator (doc/guides/install-microduck-simulator.md).
robotik_microduck.CLEAN := data/microduck $(abspath .cache/microduck-env)
