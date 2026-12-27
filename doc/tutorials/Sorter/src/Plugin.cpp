// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/Observers.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

// ****************************************************************************
//! All the C++ of a robot that reasons: what it can do, what it sees, and how
//! an action of the domain becomes skills. The goals, the rules and the words
//! are in the files of scenarios/.
// ****************************************************************************
class SorterLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void setup(robotik::SimulatedMission& p_mission) override
    {
        // What it can do: Hover(?object), Reach(?object), Grasp(?object) and
        // Release, for every object of the world.
        robotik::addGripperSkills(p_mission.skills(), p_mission.cell().robot());

        // What it sees.
        robotik::PlanningDomain& domain = p_mission.planning();
        domain.observe("holding", robotik::observers::isHolding);
        domain.observe("hand_empty", robotik::observers::isHandEmpty);
        domain.observe("in", robotik::observers::isInside);

        // What a person may tell it, and ask for.
        domain.ask("belongs", "Where does the {0} go?");
        domain.offer("sorted");

        // How an action becomes skills: {0} is its first argument.
        domain.bind("pick",
                    { "Hover({0})", "Reach({0})", "Grasp({0})", "Hover({0})" });
        domain.bind("place", { "Hover({1})", "Release" });
    }
};

using SorterPlugin = robotik::LogicPlugin<SorterLogic, "robotik.sorter">;

ROBOTIK_EXPORT_PLUGIN(SorterPlugin)
