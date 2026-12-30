// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PickPlaceScenario.hpp"

#include "ColorDetector.hpp"

#include "PickPlacePlanning.hpp"
#include "PickPlaceSkills.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

static constexpr double APPROACH_CLEARANCE = 0.10;
//! The lift after a grasp ends this close to its goal, without a stop: the
//! carry to the box cuts the corner (blending).
static constexpr double LIFT_ZONE = 0.03;
static constexpr double TRANSIT_CLEARANCE = 0.22;

// -----------------------------------------------------------------------------
//! What a skill needs to use a device: its resource, or nothing for a device
//! that the world removed (sensors: { wrist_camera: ~ }).
template <typename Set, typename Device>
static std::vector<robotik::ResourceRequirement>
need(Set const& p_devices,
     Device const* p_device,
     robotik::Access p_access = robotik::Access::Exclusive)
{
    if (p_device == nullptr)
    {
        return {};
    }
    return { { p_devices.resource(*p_device), p_access } };
}

// -----------------------------------------------------------------------------
//! The cup may take something: it is there, and holds nothing.
static bool isGripperEmpty(robotik::RobotContext const& p_context)
{
    auto const* cup = robotik::findGripper(p_context.robot);
    return cup != nullptr && !cup->isHolding();
}

// -----------------------------------------------------------------------------
void PickPlaceScenario::setup(robotik::Simulation& p_simulation)
{
    using robotik::Args;
    using robotik::Length;

    // Perception: map each prop colour to a Detect(label) target. An open box:
    // its walls, from the world file, set how deep the cup goes.
    using Boxes = std::map<std::string, robotik::ecs::Shape, std::less<>>;
    Boxes boxes;
    for (robotik::EntityDesc const& prop : p_simulation.cell().desc().entities)
    {
        if (prop.type != robotik::EntityDesc::Type::Prop)
        {
            continue;
        }
        if (m_detector == nullptr)
        {
            m_detector =
                &p_simulation.mission().perception().add<ColorDetector>();
        }
        m_detector->add(prop.id, prop.shape->color);
        if (prop.shape->type == robotik::ShapeDesc::Type::Container)
        {
            robotik::Vector3 const& size = prop.shape->size;
            boxes.emplace(
                prop.id,
                robotik::ecs::Shape{
                    prop.id,
                    robotik::ecs::Shape::Type::CONTAINER,
                    { Length(size.x), Length(size.y), Length(size.z) },
                    prop.shape->color });
        }
    }

    robotik::SkillScheduler& skills = p_simulation.mission().skills();
    robotik::Robot const& robot = p_simulation.cell().robot();
    // Resolve resources once for all parameterized skills. Detection can
    // share a camera while the arm and cup require exclusive access.
    robotik::ActuatorSet const& actuators = robot.actuators();
    auto const arm =
        need(actuators, actuators.findFirst<robotik::JointGroup>());
    auto const gripper = need(actuators, robotik::findGripper(robot));
    auto const camera = need(robot.sensors(),
                             robot.findSensor<robotik::Camera>("wrist_camera"),
                             robotik::Access::Shared);

    // One skill for every object: ?object is a cube, or the box.
    skills.add({ .name = "Detect(?object)",
                 .resources = camera,
                 .priority = robotik::priority::TASK },
               [](Args p_args)
               { return std::make_unique<robotik::DetectSkill>(p_args[0]); });
    for (auto const& [name, clearance, zone] :
         { std::tuple{ "Approach(?object)", APPROACH_CLEARANCE, LIFT_ZONE },
           std::tuple{ "Reach(?object)", 0.0, 0.0 },
           std::tuple{ "Transit(?box)", TRANSIT_CLEARANCE, 0.0 } })
    {
        skills.add(
            { .name = name,
              .resources = arm,
              .priority = robotik::priority::TASK },
            [boxes, clearance, zone](Args p_args)
            {
                auto const box = boxes.find(p_args[0]);
                return std::make_unique<robotik::ApproachSkill>(
                    p_args[0],
                    Length(clearance),
                    box == boxes.end() ? std::nullopt
                                       : std::optional(box->second),
                    Length(zone));
            });
    }
    skills.add({ .name = "Grasp(?object)",
                 .resources = gripper,
                 .priority = robotik::priority::TASK,
                 .wait = false,
                 .preconditions = { { "gripper is empty", isGripperEmpty } } },
               [](Args p_args)
               { return std::make_unique<robotik::GraspSkill>(p_args[0]); });
    skills.add<robotik::ReleaseSkill>({ .name = "Release",
                                        .resources = gripper,
                                        .priority = robotik::priority::TASK });

    registerPlanning(p_simulation.mission().planning());
}
