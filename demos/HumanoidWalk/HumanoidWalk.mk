# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The plugin HumanoidWalk: a LimX humanoid walking by a learned policy. The
# policy needs no library (demos/common/SmallNetwork.hpp), so the robot walks
# in the web page too. The network that finds the cups needs ONNX Runtime,
# taken for Linux only: elsewhere, IdealEyes finds them by geometry. Paths are
# relative to this directory.

TARGETS += humanoid-description humanoid-rl-deploy-cpp robotik_humanoid_walk

### LimX HU_D04 humanoid: URDF and meshes. License: Apache-2.0
humanoid-description.GIT := https://github.com/limxdynamics/humanoid-description.git
### LimX controllers: the trained walking policy. License: Apache-2.0
humanoid-rl-deploy-cpp.GIT := https://github.com/limxdynamics/humanoid-rl-deploy-cpp.git

robotik_humanoid_walk.DESCRIPTION := Humanoid walking by a learned policy
robotik_humanoid_walk.SOURCES := src/*.cpp
ifeq ($(TARGET_OS),Linux)
    $(eval $(ROBOTIK_ONNXRUNTIME))
    robotik_humanoid_walk.DEPENDS := onnxruntime
    robotik_humanoid_walk.DEFINES := ROBOTIK_HAS_ONNXRUNTIME
endif
$(eval $(call ROBOTIK_PLUGIN,robotik_humanoid_walk,HumanoidWalk))

# The body and the policy, made from the two repositories of LimX, in the
# pack data/limx/. data/house/ (the room and the mugs) is ours, in git.
HU_D04_DIR := $(HERE)
HUMANOID_LIMX := $(abspath $(HERE)data/limx)
HUMANOID_YOLOX := $(abspath $(HERE)data/yolox)/yolox_nano.onnx
robotik_humanoid_walk.STAGE_DEPENDS := $(HUMANOID_LIMX)/hu_d04/walk.onnx \
    $(HUMANOID_LIMX)/pack.yaml
ifeq ($(TARGET_OS),Linux)
    robotik_humanoid_walk.STAGE_DEPENDS += $(HUMANOID_YOLOX)
    robotik_humanoid_walk.STAGE_EXCLUDE := pack.yaml.in
else
    robotik_humanoid_walk.STAGE_EXCLUDE := yolox
endif
$(HUMANOID_LIMX)/hu_d04/walk.onnx: | humanoid-description humanoid-rl-deploy-cpp
	python3 -I $(HU_D04_DIR)prepare_assets.py $(humanoid-description.DIR) $(humanoid-rl-deploy-cpp.DIR) $(HU_D04_DIR)data/limx
# The pack lists its models again when the script changes.
$(HUMANOID_LIMX)/pack.yaml: $(HU_D04_DIR)prepare_assets.py | $(HUMANOID_LIMX)/hu_d04/walk.onnx
	python3 -I $(HU_D04_DIR)prepare_assets.py --pack $(HUMANOID_LIMX)

# The eyes of the head camera, in the pack robotik.yolox: YOLOX-Nano
# (Apache-2.0), downloaded once and checked by its SHA256; its pack.yaml comes
# after it. HumanoidWalk
# finds the cups with it, Reception the people.
HUMANOID_YOLOX_URL := https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx
HUMANOID_YOLOX_SHA256 := c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d
$(HUMANOID_YOLOX):
	@mkdir -p $(dir $@)
	curl -fsSL --retry 5 --retry-all-errors -o $@ $(HUMANOID_YOLOX_URL)
	@echo "$(HUMANOID_YOLOX_SHA256)  $@" | sha256sum -c --quiet - || (rm -f $@; false)
	@cp $(dir $@)pack.yaml.in $(dir $@)pack.yaml

# The page downloads its files before it shows anything: the meshes of the body
# (18 MB) are made lighter, a 5 mm grid, for it alone.
ifeq ($(TARGET_OS),Emscripten)
    HUMANOID_PAGE_MESHES := $(abspath $(BUILD))/page/hu_d04_meshes
    robotik_humanoid_walk.STAGE_EXCLUDE += *.stl
    robotik_humanoid_walk.STAGE_DEPENDS += $(HUMANOID_PAGE_MESHES)/done
    ROBOTIK_PAGE_FILES += --preload-file \
        $(HUMANOID_PAGE_MESHES)@/plugins/HumanoidWalk/data/limx/hu_d04/meshes
$(HUMANOID_PAGE_MESHES)/done: $(HUMANOID_LIMX)/hu_d04/walk.onnx
	python3 -I $(HU_D04_DIR)lighten_meshes.py $(HUMANOID_LIMX)/hu_d04/meshes $(HUMANOID_PAGE_MESHES) 0.005
	@touch $@
endif

# make veryclean removes the pack made above and the model downloaded.
robotik_humanoid_walk.CLEAN := data/limx/hu_d04 data/limx/pack.yaml data/yolox/yolox_nano.onnx data/yolox/pack.yaml
