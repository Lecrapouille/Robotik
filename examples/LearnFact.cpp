// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file LearnFact.cpp
//! Give the planner a missing fact and retry the same goal.
// ****************************************************************************

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/Observers.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Package/StandaloneMission.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <exception>
#include <filesystem>
#include <iostream>
#include <utility>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Connect the predicates and actions of sorter.domain.pddl to the simulated arm.
static void configureSorter(robotik::SimulatedMission& p_mission)
{
    robotik::addGripperSkills(p_mission.skills(), p_mission.cell().robot());
    auto& domain = p_mission.planning();

    // Read the effects of actions from observations after each move.
    domain.observe("holding", robotik::observers::isHolding);
    domain.observe("hand_empty", robotik::observers::isHandEmpty);
    domain.observe("in", robotik::observers::isInside);

    // Argument 0 is the object. Argument 1 of place is the destination.
    domain.bind("pick", { "Hover({0})", "Reach({0})", "Grasp({0})", "Hover({0})" });
    domain.bind("place", { "Hover({1})", "Release" });
}

// -----------------------------------------------------------------------------
int main()
try
{
    // Reuse the tutorial's table and domain without loading a plugin.
    std::filesystem::path const root = "doc/tutorials/Sorter";
    auto cell = robotik::require(robotik::loadWorld(
        root / "worlds/table.world.yaml", robotik::AssetResolver::standard()));
    robotik::SimulatedMissionSpec spec;
    spec.knowledge.domain = root / "scenarios/sorter.domain.pddl";
    spec.perception.fidelity = robotik::PerceptionFidelity::Truth;
    spec.knowledge.facts = {
        robotik::require(robotik::parseLiteral("(belongs apple fruit_box)"))
    };
    auto world = robotik::require(robotik::StandaloneMission::open(
        std::move(cell), std::move(spec), configureSorter));
    auto& mission = world.mission();

    // First establish that the arm can sort an object with a known destination.
    robotik::require(mission.run("(sorted apple)", 60.0_s));
    std::cout << "Apple sorted. Trying the pear.\n";

    // Seeing the pear does not tell the planner which box it belongs in.
    auto const attempt = mission.run("(sorted pear)", 60.0_s);
    if (attempt)
    {
        std::cerr << "Unexpected success before teaching the destination\n";
        return 2;
    }
    std::cout << "First attempt failed: " << attempt.error() << '\n';

    // Supply one fact, then ask for the same outcome on the same table.
    mission.learn({ "belongs", { "pear", "fruit_box" }, "operator" });
    robotik::require(mission.run("(sorted pear)", 60.0_s));
    if (mission.requireQuery("inside", { "pear", "fruit_box" }) != 1.0)
    {
        std::cerr << "The simulated pear is outside the fruit box\n";
        return 2;
    }
    std::cout << "Pear verified in the fruit box.\n";
    return 0;
}
catch (std::exception const& p_error)
{
    std::cerr << p_error.what() << '\n';
    return 1;
}
