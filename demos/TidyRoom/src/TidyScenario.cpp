// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TidyScenario.hpp"

#include "TidySkills.hpp"

#include "RobotIK/Autonomy/Planning/Observers.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <utility>

//! Height of the cup above an object when it comes from far (m).
#define HOVER 0.15
//! Height of the cup above a box when it lets a toy go (m): the toy hangs
//! under the cup.
#define OVER_BOX 0.10
//! Side of the room, width of a board, radius of the carpet (m).
#define ROOM 5.6
#define BOARD 0.14
#define CARPET 0.9
#define ROOM_PIXELS 1120U

namespace tidy_room
{

// -----------------------------------------------------------------------------
//! A floor of boards with a round carpet, so that the room looks like one.
static void paintFloor(robotik::SimulatedCell& p_cell)
{
    robotik::Image floor(ROOM_PIXELS, ROOM_PIXELS, robotik::PixelFormat::RGB8);
    std::span<std::uint8_t> const bytes = floor.bytes();
    std::size_t at = 0U;
    constexpr double METRE = ROOM_PIXELS / ROOM;
    for (std::uint32_t row = 0U; row < ROOM_PIXELS; ++row)
    {
        for (std::uint32_t column = 0U; column < ROOM_PIXELS; ++column)
        {
            double const x = column / METRE - 0.5 * ROOM;
            double const y = 0.5 * ROOM - row / METRE;
            double const board = y / BOARD;
            bool const joint = board - std::floor(board) < 0.04;
            double const shade =
                joint ? 0.55 : 0.92 + 0.08 * std::sin(7.0 * std::floor(board));
            bool const carpet = std::hypot(x, y) < CARPET;
            std::array<double, 3> const color =
                carpet ? std::array<double, 3>{ 96.0, 122.0, 150.0 }
                       : std::array<double, 3>{ 176.0 * shade,
                                                138.0 * shade,
                                                98.0 * shade };
            for (double const channel : color)
            {
                bytes[at++] = static_cast<std::uint8_t>(channel);
            }
        }
    }
    p_cell.paintGround(
        std::move(floor), robotik::Length(ROOM), robotik::Length(ROOM));
}

// -----------------------------------------------------------------------------
void TidyScenario::setup(robotik::Simulation& p_simulation)
{
    paintFloor(p_simulation.cell());
    addSkills(p_simulation);
    addPlanning(p_simulation.mission().planning());
}

// -----------------------------------------------------------------------------
void TidyScenario::addSkills(robotik::Simulation& p_simulation)
{
    // One line per skill, whatever the number of toys: ?object is any of them.
    robotik::SkillScheduler& skills = p_simulation.mission().skills();
    robotik::Robot const& arm = p_simulation.cell().requireRobot("arm");
    // Reserve the same drive that receives each GoTo command.
    auto& base = p_simulation.cell().requireRobot("base");
    auto& drive = base.requireActuator<robotik::MobileBase>("drive");
    robotik::addGripperSkills(skills,
                              arm,
                              { .hover = robotik::Length(HOVER),
                                .contact = robotik::Length(0.0),
                                .priority = robotik::priority::TASK });
    robotik::ActuatorSet const& joints = arm.actuators();
    skills.add({ .name = "Over(?box)",
                 .resources = { { joints.requireFirstResource<robotik::JointGroup>() } },
                 .priority = robotik::priority::TASK,
                 .robot = "arm" },
               [](robotik::Args p_args)
               {
                   return std::make_unique<robotik::AboveSkill>(
                       p_args[0], robotik::Length(OVER_BOX));
               });
    skills.add({ .name = "GoTo(?object)",
                 .resources = { { base.actuators().resource(drive) } },
                 .priority = robotik::priority::TASK,
                 .robot = "base" },
               [&drive](robotik::Args p_args)
               { return std::make_unique<GoToSkill>(drive, p_args[0]); });
}

// -----------------------------------------------------------------------------
void TidyScenario::addPlanning(robotik::PlanningDomain& p_domain)
{
    using robotik::Args;
    using robotik::CellContext;
    p_domain.observe("holding", robotik::observers::isHolding);
    p_domain.observe("hand_empty", robotik::observers::isHandEmpty);
    p_domain.observe("inside", robotik::observers::isInside);
    p_domain.ask("belongs", "Where does the {0} go?");
    // The nearest toy first.
    p_domain.estimate(
        "tidy",
        [](CellContext const& p_context, Args p_args) -> std::optional<double>
        {
            robotik::WorldObject const* toy = p_context.beliefs.find(p_args[0]);
            robotik::Robot const* base =
                robotik::findRobot(p_context, "base");
            if (toy == nullptr || base == nullptr)
            {
                return std::nullopt;
            }
            robotik::Vector3 const& from = base->base().pose.position;
            return std::hypot(toy->position.x - from.x,
                              toy->position.y - from.y);
        });
    p_domain.bind("pick",
                  { "GoTo({0})",
                    "Hover({0})",
                    "Reach({0})",
                    "Grasp({0})",
                    "Hover({0})" });
    p_domain.bind("store", { "GoTo({1})", "Over({1})", "Release", "arm.Home" });
}

} // namespace tidy_room
