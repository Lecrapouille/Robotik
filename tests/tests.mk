# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# Unit tests, with Google Test, also of the sources of demo plugins. Paths
# are relative to this directory.

# Tests on Linux only: they need EGL (Compages-Headless).
ifeq ($(TARGET_OS),Linux)
TARGETS += RobotIK-tests
RobotIK-tests.TYPE := test
RobotIK-tests.DESCRIPTION := Unit tests for RobotIK
RobotIK-tests.SOURCES := **/*.cpp \
    ../demos/Reception/src/VisitorRegister.cpp ../demos/Reception/src/Escort.cpp \
    ../demos/Reception/src/PlanarBase.cpp \
    ../demos/Reception/src/ReceptionSkills.cpp \
    ../demos/PickAndPlace/src/ColorDetector.cpp ../demos/PickAndPlace/src/PickPlaceScenario.cpp \
    ../demos/PickAndPlace/src/PickPlaceSkills.cpp ../demos/PickAndPlace/src/PickPlaceControl.cpp \
    ../demos/PickAndPlace/src/PickPlacePlanning.cpp \
    ../demos/Painter/src/PainterScenario.cpp ../demos/Painter/src/PainterSkills.cpp \
    ../demos/FlyBrain/src/FlyScenario.cpp ../demos/FlyBrain/src/FlyVision.cpp \
    ../demos/FlyBrain/src/FlyController.cpp ../demos/FlyBrain/src/ShiuNetwork.cpp \
    ../demos/FlyBrain/src/FlyBrain.cpp ../demos/FlyBrain/src/FlyEnvironment.cpp \
    ../demos/FlyBrain/src/FlyTrace.cpp ../demos/FlyBrain/src/FlyBrainScenario.cpp
# ../src: the tests also check the private headers of the core.
RobotIK-tests.INCLUDES := . ../src ../demos/Reception/src ../demos/PickAndPlace/src ../demos/FlyBrain/src ../demos/Painter/src
RobotIK-tests.DEPENDS := robotik-simulation robotik-viewer Compages Compages-Headless robotik-llm-http cpp-httplib robotik-c robotik-viewer-c $(ROBOTIK_PROLOG)
# tests/Llm: a fake HTTP server, with the cpp-httplib of robotik-llm-http (same macro).
RobotIK-tests.DEFINES := CPPHTTPLIB_OPENSSL_SUPPORT
RobotIK-tests.PKG_CONFIG := gtest gmock glfw3 glew gl openssl
RobotIK-tests.CXXFLAGS := -Wno-old-style-cast -Wno-sign-conversion -Wno-duplicated-branches \
    -Wno-useless-cast -Wno-ctor-dtor-privacy -Wno-float-equal -Wno-switch-enum -Wno-null-dereference
RobotIK-tests.LIBS := -ldl
# tests/Cell/TestRobotSource.cpp: the generated C++ against the YAML.
RobotIK-tests.GENERATED_HEADERS := generated/robots/MecanumBase.hpp generated/robots/TestArm.hpp generated/robots/TestCart.hpp generated/robots/TestPicker.hpp generated/cells/TestPair.hpp generated/cells/TestCarrier.hpp
$(eval $(call ROBOTIK_GENERATE,generated/robots/TestArm.hpp,tests/data/worlds/generated.world.yaml,arm))
$(eval $(call ROBOTIK_GENERATE,generated/robots/TestCart.hpp,tests/data/worlds/generated.world.yaml,cart-2))
$(eval $(call ROBOTIK_GENERATE,generated/robots/TestPicker.hpp,tests/data/worlds/generated.world.yaml,picker,--strict))
$(eval $(call ROBOTIK_GENERATE_CELL,generated/cells/TestPair.hpp,tests/data/worlds/pair.world.yaml,--strict))
$(eval $(call ROBOTIK_GENERATE_CELL,generated/cells/TestCarrier.hpp,demos/LineFollower/worlds/grid_mecanum_arm.world.yaml,--namespace carrier))
endif
