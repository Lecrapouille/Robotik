# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# robotik-autonomy: what decides (skills, beliefs, behavior trees, planner,
# dialog, the mission of a team). It runs the same on real robots and in a
# simulation: it does not see the simulator.

$(eval $(call ROBOTIK_LIBRARY,robotik-autonomy))
robotik-autonomy.DESCRIPTION := RobotIK decisions: skills, beliefs, behavior trees, planner, dialog, missions
robotik-autonomy.DEPENDS := robotik-runtime blackthorn kairos TimedPetriNet TimedPetriIO
