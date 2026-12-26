# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
#
# The plugin TidyRoom: a robot keeps a room tidy, one toy at a time. Paths
# are relative to this directory.

TARGETS += robotik_tidy_room
robotik_tidy_room.DESCRIPTION := Demo plugin: a robot keeps a room tidy
robotik_tidy_room.SOURCES := src/*.cpp
$(eval $(call ROBOTIK_PLUGIN,robotik_tidy_room,TidyRoom))
