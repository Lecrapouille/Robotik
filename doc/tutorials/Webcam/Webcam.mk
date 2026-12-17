# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The plugin Webcam: a real USB camera feeds a robot camera, OpenCV finds the
# faces, the simulated arm looks at them. Paths are relative to this
# directory. Not in the web page: a page has no /dev/video and no threads.
#
# Only the OpenCV modules used are linked (see LineFollower.mk for why not
# 'PKG_CONFIG := opencv4'): videoio reads the camera, objdetect and dnn run
# YuNet, imgproc converts and resizes the images.

EXCLUDE_OS := Emscripten
ifeq ($(call robotik-missing,opencv4),)
    TARGETS += robotik_webcam
    robotik_webcam.DESCRIPTION := Tutorial plugin: a real USB camera and a face to look at
    robotik_webcam.SOURCES := src/*.cpp
    WEBCAM_OPENCV_CFLAGS := $(patsubst -I%,-isystem %,$(shell pkg-config --cflags opencv4))
    WEBCAM_OPENCV_LIBS := $(shell pkg-config --libs-only-L opencv4) \
        -lopencv_objdetect -lopencv_dnn -lopencv_videoio -lopencv_imgproc -lopencv_core
    robotik_webcam.LIBS := $(WEBCAM_OPENCV_LIBS)
    robotik_webcam.CXXFLAGS := $(WEBCAM_OPENCV_CFLAGS) -Wno-old-style-cast -Wno-sign-conversion -Wno-conversion \
        -Wno-double-promotion -Wno-useless-cast
    $(eval $(call ROBOTIK_PLUGIN,robotik_webcam,Webcam))

    # YuNet (MIT, OpenCV Zoo), downloaded once and checked by its SHA256.
    WEBCAM_MODEL := $(abspath $(HERE))/data/models/face_detection_yunet_2023mar.onnx
    WEBCAM_MODEL_URL := https://github.com/opencv/opencv_zoo/raw/main/models/face_detection_yunet/face_detection_yunet_2023mar.onnx
    WEBCAM_MODEL_SHA256 := 8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4
    robotik_webcam.STAGE_DEPENDS := $(WEBCAM_MODEL)
    robotik_webcam.CLEAN := data/models

$(WEBCAM_MODEL):
	@mkdir -p $(dir $@)
	curl -fsSL -o $@ $(WEBCAM_MODEL_URL)
	@echo "$(WEBCAM_MODEL_SHA256)  $@" | sha256sum -c --quiet - || (rm -f $@; false)
else
    $(call print-warning,Webcam skipped: system library $(call robotik-missing,opencv4) not found by pkg-config)
endif
