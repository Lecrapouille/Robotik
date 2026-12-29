// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PlanAndReplan.cpp
//! Change the observed departure point while a plan is pending.
// ****************************************************************************

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include <exception>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

using namespace robotik::literals;

// Only b is requested. This stand-in for navigation changes the observation
// immediately, so planning can be studied without a map or a physics backend.
class GoToB final: public robotik::Skill
{
public:

    explicit GoToB(std::string& p_place)
        : m_place(p_place)
    {
    }

    robotik::Status tick(robotik::RobotContext&, robotik::Seconds) override
    {
        m_place = "b";
        return robotik::Status::SUCCESS;
    }

private:

    std::string& m_place;
};

// -----------------------------------------------------------------------------
int main()
try
{
    robotik::RobotRuntime robot(
        std::filesystem::path("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf"));
    std::string place = "a";
    robotik::SkillScheduler skills(robot.getResources());
    skills.add<GoToB>({ .name = "Go(b)" }, place);

    // The observer reads the current place. Argument 1 of go is its destination.
    robotik::PlanningDomain domain;
    domain.observe("at", [&place](robotik::CellContext const&, robotik::Args p_args)
                   { return p_args[0] == place; });
    domain.bind("go", { "Go({1})" });
    std::vector<robotik::PlanningEntity> const places{
        { "a", "place" }, { "b", "place" }, { "c", "place" }
    };
    robotik::Knowledge knowledge(
        robotik::KnowledgeSpec{ .domain = "examples/walk.domain.pddl" }, places, domain);

    // Simulated latency gives us a reproducible window to change the world.
    bt::NodeFactory factory;
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot.robot() };
    robotik::PlanExecutor executor({ .latency = 0.1_s }, knowledge, domain, factory, skills);
    auto const goal = robotik::require(robotik::parseLiteral("(at b)"));
    robotik::require(executor.start({ { goal } }, robotik::Seed(1U)));

    context.dt = 0.1_s;
    for (int tick = 0; tick < 30; ++tick)
    {
        if (tick == 1)
        {
            // The first plan assumes (at a). It must now be discarded.
            place = "c";
            std::cout << "Observation changed from a to c\n";
        }
        executor.tick(context);
        skills.update(context);
        context.time = context.time + context.dt;
        if (executor.state() == robotik::PlanState::Succeeded)
        {
            break;
        }
    }

    // Reaching b alone would hide a stale departure point.
    if (executor.plan().size() != 1)
    {
        std::cerr << "Expected one action\n";
        return 2;
    }
    auto const action = robotik::toPddl(executor.plan().front());
    std::cout << "Accepted action: " << action << ", observed place: " << place << '\n';
    bool const done = executor.state() == robotik::PlanState::Succeeded;
    return done && action == "(go c b)" && place == "b" ? 0 : 2;
}
catch (std::exception const& p_error)
{
    std::cerr << p_error.what() << '\n';
    return 1;
}
