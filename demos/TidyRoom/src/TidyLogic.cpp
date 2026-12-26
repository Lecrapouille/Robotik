// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TidyLogic.hpp"

#include "TidySkills.hpp"

#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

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
#define PRIORITY 100
//! Side of the room, width of a board, radius of the carpet (m).
#define ROOM 5.6
#define BOARD 0.14
#define CARPET 0.9
#define ROOM_PIXELS 1120U

namespace tidy_room
{

// -----------------------------------------------------------------------------
//! A floor of boards with a round carpet, so that the room looks like one.
static void paintFloor(robotik::RoboticCell& p_cell)
{
    robotik::Image floor(ROOM_PIXELS, ROOM_PIXELS, robotik::PixelFormat::RGB8);
    std::span<std::uint8_t> const bytes = floor.getBytes();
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
void TidyLogic::setup(robotik::SimulatedMission& p_mission)
{
    paintFloor(p_mission.cell());
    addSkills(p_mission);
    addPlanning(p_mission.planning());
}

// -----------------------------------------------------------------------------
void TidyLogic::addSkills(robotik::SimulatedMission& p_mission)
{
    robotik::RoboticCell& cell = p_mission.cell();
    robotik::SkillScheduler& skills = p_mission.skills();
    robotik::ActuatorSet const& arm = cell.requireRobot("arm").getActuators();
    robotik::ActuatorSet const& base = cell.requireRobot("base").getActuators();
    robotik::ResourceId const drive =
        base.getResource(*base.findFirst<robotik::MobileBase>());
    robotik::ResourceId const joints =
        arm.getResource(*arm.findFirst<robotik::JointGroup>());
    robotik::ResourceId const cup =
        arm.getResource(*arm.findFirst<robotik::VacuumGripper>());
    auto describe = [](std::string p_name,
                       std::string p_robot,
                       robotik::ResourceId p_resource)
    {
        robotik::SkillSpec spec;
        spec.name = std::move(p_name);
        spec.robot = std::move(p_robot);
        spec.resources = { { p_resource } };
        spec.priority = PRIORITY;
        return spec;
    };
    skills.add<ReleaseSkill>(describe("Release", "arm", cup));
    m_boxes.clear();
    for (robotik::EntityDesc const& entity : cell.getDesc().entities)
    {
        if (entity.type != robotik::EntityDesc::Type::Prop)
        {
            continue;
        }
        std::string const& id = entity.id;
        skills.add<GoToSkill>(describe("GoTo(" + id + ")", "base", drive), id);
        if (entity.kind == "box")
        {
            m_boxes.push_back(id);
            skills.add<AboveSkill>(describe("Over(" + id + ")", "arm", joints),
                                   id,
                                   robotik::Length(OVER_BOX));
            continue;
        }
        skills.add<AboveSkill>(describe("Hover(" + id + ")", "arm", joints),
                               id,
                               robotik::Length(HOVER));
        skills.add<AboveSkill>(describe("Reach(" + id + ")", "arm", joints),
                               id,
                               robotik::Length(0.0));
        skills.add<GraspSkill>(describe("Grasp(" + id + ")", "arm", cup), id);
    }
}

// -----------------------------------------------------------------------------
//! What the robot holds: only one of its parts has a cup.
static std::string held(robotik::CellContext const& p_context)
{
    for (robotik::Robot const* robot : p_context.team)
    {
        if (std::string id = heldBy(*robot); !id.empty())
        {
            return id;
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
void TidyLogic::addPlanning(robotik::PlanningDomain& p_domain)
{
    using robotik::Args;
    using robotik::CellContext;
    using robotik::Truth;
    p_domain.observe("holding",
                     [](CellContext const& p_context, Args p_args)
                     { return robotik::truth(held(p_context) == p_args[0]); });
    p_domain.observe("hand_empty",
                     [](CellContext const& p_context, Args)
                     { return robotik::truth(held(p_context).empty()); });
    p_domain.observe(
        "tidy",
        [this](CellContext const& p_context, Args p_args)
        {
            robotik::WorldObject const* toy = p_context.beliefs.find(p_args[0]);
            if (toy == nullptr)
            {
                return Truth::Unknown;
            }
            for (std::string const& id : m_boxes)
            {
                robotik::WorldObject const* box = p_context.beliefs.find(id);
                if (box != nullptr && held(p_context) != p_args[0] &&
                    std::abs(toy->position.x - box->position.x) <
                        0.5 * box->size.x &&
                    std::abs(toy->position.y - box->position.y) <
                        0.5 * box->size.y)
                {
                    return Truth::True;
                }
            }
            return Truth::False;
        });
    p_domain.ask("belongs", "Where does the {0} go?");
    // The nearest toy first.
    p_domain.estimate(
        "tidy",
        [](CellContext const& p_context, Args p_args) -> std::optional<double>
        {
            robotik::WorldObject const* toy = p_context.beliefs.find(p_args[0]);
            robotik::Robot const* base =
                robotik::findTeammate(p_context, "base");
            if (toy == nullptr || base == nullptr)
            {
                return std::nullopt;
            }
            robotik::Vector3 const& from = base->getBase().pose.position;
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

// -----------------------------------------------------------------------------
void TidyLogic::reset(robotik::SimulatedMission& p_mission, robotik::Seed)
{
    robotik::ConfigNode const& mess = p_mission.getParameters().at("mess");
    m_mess = {};
    if (mess.isMap())
    {
        m_mess.at = robotik::Seconds(robotik::require(mess.number("at", 0.0)));
        m_mess.toy = mess.text("toy");
        m_mess.x = robotik::require(mess.number("x", 0.0));
        m_mess.y = robotik::require(mess.number("y", 0.0));
        m_mess.done = false;
    }
}

// -----------------------------------------------------------------------------
void TidyLogic::simulate(robotik::RoboticCell& p_cell, robotik::Seconds)
{
    if (m_mess.done || p_cell.time() < m_mess.at)
    {
        return;
    }
    m_mess.done = true;
    compages::world::Entity toy = p_cell.entity(m_mess.toy);
    if (toy)
    {
        // It lies on the floor of its box: the same height on this one.
        auto at = toy.position();
        at.x = static_cast<float>(m_mess.x);
        at.y = static_cast<float>(m_mess.y);
        toy.position(at);
    }
}

} // namespace tidy_room
