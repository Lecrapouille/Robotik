# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The plugin Reception: people walk, queue and talk in the hall of a
# reception robot, as its story says. Paths are relative to this directory.
# Not in the web page: its people are large meshes, and it reads the
# humanoid of HumanoidWalk.

# Nor on macOS and Windows yet: ONNX Runtime is taken for Linux only
# (demos/plugin.mk).
EXCLUDE_OS := Emscripten Darwin Windows
$(eval $(ROBOTIK_ONNXRUNTIME))
TARGETS += robotik_reception
robotik_reception.DESCRIPTION := A reception robot greets the people a story plays
robotik_reception.SOURCES := src/*.cpp
robotik_reception.DEPENDS := onnxruntime
$(eval $(call ROBOTIK_PLUGIN,robotik_reception,Reception))

RECEPTION_DIR := $(abspath $(HERE))

# Soldier.glb of three.js: a Mixamo character with the clips Idle, Walk and
# Run. It is not in git: copied from Compages-data when it is there, else
# downloaded, and checked by its SHA256.
RECEPTION_SOLDIER := $(RECEPTION_DIR)/data/people/Soldier.glb
RECEPTION_SOLDIER_URL := https://raw.githubusercontent.com/mrdoob/three.js/dev/examples/models/gltf/Soldier.glb
RECEPTION_SOLDIER_SHA256 := dfb230fc1f942f259dd00281a1186953ad602fc5d69067ce63e24b2aa439736b
RECEPTION_SOLDIER_LOCAL := $(firstword $(wildcard $(COMPAGES_DATA_PATH)/Soldier.glb \
    $(HOME)/MyGithub/Compages/external/Compages-data/Soldier.glb))

# Create the woman, man and child models with MakeHuman, Blender and MPFB by
# running make reception-people. Download three CC0 MakeHuman packages once
# into RECEPTION_PACKS: system assets, 280 MB, and face units and mouth
# shapes, 0.5 MB. Install them in MPFB. Write data/people/<name>.glb with
# Soldier.glb animations. Use Soldier.glb as a replacement when the models are
# absent. Also install extra clothes or skin packages placed in
# RECEPTION_PACKS.
RECEPTION_PEOPLE := $(addprefix $(RECEPTION_DIR)/data/people/,woman.glb man.glb child.glb)
RECEPTION_PACKS ?= $(HOME)/.cache/robotik/mpfb-packs
RECEPTION_PACK_URLS := \
    functional/faceunits01.zip functional/visemes01.zip \
    asset_packs/makehuman_system_assets/makehuman_system_assets_cc0.zip

# The faces: two ONNX networks, downloaded once and checked by their SHA256
# (doc/concepts/10-perceiving-people.md). YuNet finds the faces (MIT), SFace
# tells them apart (Apache-2.0). YOLOX-Nano, which finds the people, is in
# the pack robotik.yolox, downloaded by HumanoidWalk.mk.
RECEPTION_MODELS_DIR := $(RECEPTION_DIR)/data/models
RECEPTION_MODELS := face_detection_yunet_2023mar.onnx face_recognition_sface_2021dec.onnx
face_detection_yunet_2023mar.onnx.URL := https://github.com/opencv/opencv_zoo/raw/main/models/face_detection_yunet/face_detection_yunet_2023mar.onnx
face_detection_yunet_2023mar.onnx.SHA256 := 8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4
face_recognition_sface_2021dec.onnx.URL := https://github.com/opencv/opencv_zoo/raw/main/models/face_recognition_sface/face_recognition_sface_2021dec.onnx
face_recognition_sface_2021dec.onnx.SHA256 := 0ba9fbfa01b5270c96627c4ef784da859931e02f04419c829e83484087c34e79

# Xbot.glb of three.js: a Mixamo character whose clips idle, walk and run
# move as a person does. make_people.py moves them onto the people.
RECEPTION_CLIPS := $(RECEPTION_DIR)/data/people/Xbot.glb
RECEPTION_CLIPS_URL := https://raw.githubusercontent.com/mrdoob/three.js/dev/examples/models/gltf/Xbot.glb
RECEPTION_CLIPS_SHA256 := 002f8d269de68e5dce3d25195caf390d1aa359bbfaae3fcf4c8dc78ec36c3ba5

$(RECEPTION_CLIPS):
	@mkdir -p $(dir $@)
	curl -fsSL --retry 5 --retry-all-errors -o $@ $(RECEPTION_CLIPS_URL)
	@echo "$(RECEPTION_CLIPS_SHA256)  $@" | sha256sum -c --quiet - || (rm -f $@; false)

robotik_reception.STAGE_DEPENDS := $(RECEPTION_SOLDIER) $(RECEPTION_PEOPLE) \
    $(addprefix $(RECEPTION_MODELS_DIR)/,$(RECEPTION_MODELS))

# make veryclean removes what is downloaded again. Not the people made by
# make reception-people with Blender: long to make again.
robotik_reception.CLEAN := data/people/Soldier.glb data/people/Xbot.glb data/models

$(RECEPTION_MODELS_DIR)/%.onnx:
	@mkdir -p $(dir $@)
	curl -fsSL --retry 5 --retry-all-errors -o $@ $($(notdir $@).URL)
	@echo "$($(notdir $@).SHA256)  $@" | sha256sum -c --quiet - || (rm -f $@; false)

$(RECEPTION_SOLDIER):
	@mkdir -p $(dir $@)
	$(if $(RECEPTION_SOLDIER_LOCAL),cp $(RECEPTION_SOLDIER_LOCAL) $@,curl -fsSL --retry 5 --retry-all-errors -o $@ $(RECEPTION_SOLDIER_URL))
	@echo "$(RECEPTION_SOLDIER_SHA256)  $@" | sha256sum -c --quiet - || (rm -f $@; false)

# The people made by make reception-people are in Compages-data/people/:
# copied from there when it is cloned, else Soldier.glb stands in.
RECEPTION_PEOPLE_LOCAL = $(firstword $(wildcard $(COMPAGES_DATA_PATH)/people/$(notdir $@) \
    $(HOME)/MyGithub/Compages/external/Compages-data/people/$(notdir $@)))

$(RECEPTION_PEOPLE): | $(RECEPTION_SOLDIER)
	$(if $(RECEPTION_PEOPLE_LOCAL),cp $(RECEPTION_PEOPLE_LOCAL) $@,\
	    @echo "*** $(notdir $@): Soldier.glb stands in (make reception-people makes it with MakeHuman)"; \
	    cp $(RECEPTION_SOLDIER) $@)

.PHONY: reception-people
reception-people: $(RECEPTION_SOLDIER) $(RECEPTION_CLIPS)
	@mkdir -p $(RECEPTION_PACKS)
	@for u in $(RECEPTION_PACK_URLS); do f=$(RECEPTION_PACKS)/$$(basename $$u); \
	    test -s $$f || curl -fsSL --retry 5 --retry-all-errors -o $$f https://files.makehumancommunity.org/$$u || exit 1; done
	blender -b --python $(RECEPTION_DIR)/people/make_people.py -- \
	    --people $(RECEPTION_DIR)/people/people.json --packs $(RECEPTION_PACKS) \
	    --clips $(RECEPTION_CLIPS) --out $(RECEPTION_DIR)/data/people
	python3 $(RECEPTION_DIR)/people/compress_glb.py $(RECEPTION_PEOPLE)
	$(MAKE) robotik_reception
