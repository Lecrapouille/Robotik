# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The plugin FactoryLine: two stations of a factory line
# (factories/line.factory.yaml). Paths are relative to this directory.

TARGETS += robotik_factory_line
robotik_factory_line.DESCRIPTION := Demo plugin: two cells of a factory line joined by a belt
robotik_factory_line.SOURCES := src/*.cpp
$(eval $(call ROBOTIK_PLUGIN,robotik_factory_line,FactoryLine))
