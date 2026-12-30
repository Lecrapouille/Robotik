# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The plugin HumanoidWalk: a LimX humanoid walking by a learned policy (not
# in the web page: no ONNX Runtime there). Paths are relative to this
# directory.

EXCLUDE_OS := Emscripten Darwin Windows
$(eval $(ROBOTIK_ONNX))
TARGETS += humanoid-description humanoid-rl-deploy-cpp robotik_humanoid_walk

### LimX HU_D04 humanoid: URDF and meshes. License: Apache-2.0
humanoid-description.GIT := https://github.com/limxdynamics/humanoid-description.git
### LimX controllers: the trained walking policy. License: Apache-2.0
humanoid-rl-deploy-cpp.GIT := https://github.com/limxdynamics/humanoid-rl-deploy-cpp.git

robotik_humanoid_walk.DESCRIPTION := Humanoid walking by a learned policy
robotik_humanoid_walk.SOURCES := src/*.cpp
robotik_humanoid_walk.DEPENDS := robotik-onnx onnxruntime
$(eval $(call ROBOTIK_PLUGIN,robotik_humanoid_walk,HumanoidWalk))

# The body and the policy, made from the two repositories of LimX, in the
# pack data/limx/. data/house/ (the room and the mugs) is ours, in git.
HU_D04_DIR := $(HERE)
HUMANOID_LIMX := $(abspath $(HERE)data/limx)
robotik_humanoid_walk.STAGE_DEPENDS := $(HUMANOID_LIMX)/hu_d04/walk.onnx \
    $(HUMANOID_LIMX)/pack.yaml $(HUMANOID_LIMX)/models/yolox_nano.onnx
$(HUMANOID_LIMX)/hu_d04/walk.onnx: | humanoid-description humanoid-rl-deploy-cpp
	python3 -I $(HU_D04_DIR)prepare_assets.py $(humanoid-description.DIR) $(humanoid-rl-deploy-cpp.DIR) $(HU_D04_DIR)data/limx
# The pack lists its models again when the script changes.
$(HUMANOID_LIMX)/pack.yaml: $(HU_D04_DIR)prepare_assets.py | $(HUMANOID_LIMX)/hu_d04/walk.onnx
	python3 -I $(HU_D04_DIR)prepare_assets.py --pack $(HUMANOID_LIMX)

# The eyes of the head camera, in the pack robotik.limx: YOLOX-Nano
# (Apache-2.0), downloaded once and checked by its SHA256. HumanoidWalk
# finds the cups with it, Reception the people.
HUMANOID_YOLOX_URL := https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx
HUMANOID_YOLOX_SHA256 := c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d
$(HUMANOID_LIMX)/models/yolox_nano.onnx:
	@mkdir -p $(dir $@)
	curl -fsSL --retry 5 --retry-all-errors -o $@ $(HUMANOID_YOLOX_URL)
	@echo "$(HUMANOID_YOLOX_SHA256)  $@" | sha256sum -c --quiet - || (rm -f $@; false)

# make veryclean removes the pack made above and the model downloaded.
robotik_humanoid_walk.CLEAN := data/limx/hu_d04 data/limx/pack.yaml data/limx/models
