# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The plugin Sorter. Paths are relative to this directory.

TARGETS += robotik_sorter
robotik_sorter.DESCRIPTION := Tutorial plugin: a robot that reasons, in a few lines
robotik_sorter.SOURCES := src/*.cpp
$(eval $(call ROBOTIK_PLUGIN,robotik_sorter,Sorter))
