# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The plugin MachineTending: one arm serves two machines, in the order a
# GRAFCET gives. Paths are relative to this directory.

TARGETS += robotik_machine_tending
robotik_machine_tending.DESCRIPTION := Demo plugin: an arm tends two machines, cycle time and critical circuit
robotik_machine_tending.SOURCES := src/*.cpp
$(eval $(call ROBOTIK_PLUGIN,robotik_machine_tending,MachineTending))
