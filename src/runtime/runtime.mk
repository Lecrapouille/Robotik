# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# robotik-runtime: what runs on the robot (joints, sensors, actuators,
# kinematics, motion, the interface of the motor drivers). No physics engine,
# no 3D world, no YAML.

ROBOTIK_PHYSICS := $(if $(filter forge,$(TARGETS)),forge,eigen physics)

$(eval $(call ROBOTIK_LIBRARY,robotik-runtime))
robotik-runtime.DESCRIPTION := RobotIK on the robot: joints, sensors, actuators, kinematics, motion, the hardware interface
robotik-runtime.PUBLIC_INCLUDES := ../../include
# pugixml inside the library, under another name: Compages World brings its
# own copy, and the dynamic linker could mix them.
robotik-runtime.DEFINES := PUGIXML_HEADER_ONLY pugi=robotik_runtime_pugixml
robotik-runtime.DEPENDS := Compages pugixml ruckig $(ROBOTIK_PHYSICS)
