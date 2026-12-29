# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# robotik-simulation: engines, assets, scenes, cells, simulated missions,
# scenario files, plugins. The applications and the plugins link it.

$(eval $(call ROBOTIK_LIBRARY,robotik-simulation))
robotik-simulation.DESCRIPTION := RobotIK simulation: physics, scenes, cells, simulated missions, scenarios, plugins
robotik-simulation.DEPENDS := robotik-autonomy Compages-World pugixml TimedPetriMaxPlus TimedPetriAnalysis
ifneq ($(TARGET_OS),Emscripten)
    robotik-simulation.LIBS := $(if $(filter Windows,$(TARGET_OS)),,-ldl)
endif
robotik-simulation.PROJECT_INFO := 1
# The executables of BUILD/bin find the asset packs in ../share/robotik/packs
# and the language models in ../share/robotik/llms, as once installed: links
# to data/packs and data/llms.
ROBOTIK_PACKS := $(abspath $(HERE)../../data/packs)
ROBOTIK_LLMS := $(abspath $(HERE)../../data/llms)
robotik-simulation.POST_BUILD := mkdir -p $$(BUILD)/share/robotik && ln -sfn $(ROBOTIK_PACKS) $$(BUILD)/share/robotik/packs && ln -sfn $(ROBOTIK_LLMS) $$(BUILD)/share/robotik/llms
# Windows looks for a DLL beside the program: MuJoCo goes there.
ifeq ($(TARGET_OS),Windows)
    robotik-simulation.POST_BUILD += && cp -f $$(BUILD)/obj/physics/prefix/bin/libmujoco.dll $$(BUILD)/bin/
endif
