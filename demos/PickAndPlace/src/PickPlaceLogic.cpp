// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PickPlaceLogic.hpp"

#include "ColorDetector.hpp"

#include "PickPlacePlanning.hpp"
#include "PickPlaceSkills.hpp"
#include "RobotIK/Robot/Components/Objects.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"

static constexpr double APPROACH_CLEARANCE = 0.10;
//! The lift after a grasp ends this close to its goal, without a stop: the
//! carry to the box cuts the corner (blending).
static constexpr double LIFT_ZONE = 0.03;
static constexpr double TRANSIT_CLEARANCE = 0.22;
static constexpr int SKILL_PRIORITY = 100;

// -----------------------------------------------------------------------------
void PickPlaceLogic::setup(robotik::Mission& p_mission,
                           robotik::SceneView* /*p_view*/)
{
    if (!m_skills)
    {
        return;
    }

    // Perception: map each prop colour to a Detect(label) target.
    std::vector<robotik::EntityDesc const*> props;
    for (robotik::EntityDesc const& entity :
         p_mission.cell().getDesc().entities)
    {
        if (entity.type == robotik::EntityDesc::Type::Prop)
        {
            props.push_back(&entity);
        }
    }
    for (robotik::EntityDesc const* prop : props)
    {
        if (m_detector == nullptr)
        {
            m_detector = &p_mission.perception().add<ColorDetector>();
        }
        m_detector->add(prop->id, prop->shape->color);
    }

    robotik::ActuatorSet const& actuators = p_mission.cell().robot().getActuators();
    robotik::SkillScheduler& skills = p_mission.skills();

    std::vector<robotik::ResourceRequirement> arm;
    if (auto const* group = actuators.findFirst<robotik::JointGroup>())
    {
        arm.push_back({ actuators.getResource(*group) });
    }
    std::vector<robotik::ResourceRequirement> gripper;
    if (auto const* vacuum = actuators.findFirst<robotik::VacuumGripper>())
    {
        gripper.push_back({ actuators.getResource(*vacuum) });
    }
    std::vector<robotik::ResourceRequirement> camera;
    // The camera of the robot file (robotik.robots.generic.arm6.arm_6axis_camera); a
    // world may remove it (sensors: { wrist_camera: ~ }).
    robotik::Robot const& robot = p_mission.cell().robot();
    if (robotik::Camera const* found =
            robot.findSensor<robotik::Camera>("wrist_camera"))
    {
        camera.push_back({ robot.getSensors().getResource(*found),
                           robotik::Access::Shared });
    }

    auto describe = [](std::string p_name,
                       std::vector<robotik::ResourceRequirement> p_resources)
    {
        robotik::SkillSpec description;
        description.name = std::move(p_name);
        description.resources = std::move(p_resources);
        description.priority = SKILL_PRIORITY;
        return description;
    };

    skills.add<robotik::ReleaseSkill>(describe("Release", gripper));

    // One skill family per prop; containers also get Transit (carry height).
    for (robotik::EntityDesc const* prop : props)
    {
        std::string const& name = prop->id;
        skills.add<robotik::DetectSkill>(
            describe("Detect(" + name + ")", camera), name);
        // An open box: its walls, from the world file, set how deep the
        // cup goes.
        std::optional<robotik::ecs::Shape> container;
        if (prop->shape->type == robotik::ShapeDesc::Type::Container)
        {
            robotik::Vector3 const& size = prop->shape->size;
            container =
                robotik::ecs::Shape{ name,
                                     robotik::ecs::Shape::Type::CONTAINER,
                                     { robotik::Length(size.x),
                                       robotik::Length(size.y),
                                       robotik::Length(size.z) },
                                     prop->shape->color };
        }
        skills.add<robotik::ApproachSkill>(
            describe("Approach(" + name + ")", arm),
            name,
            robotik::Length(APPROACH_CLEARANCE),
            std::string{},
            container,
            robotik::ApproachSkill::Path::Auto,
            robotik::Length(LIFT_ZONE));
        skills.add<robotik::ApproachSkill>(describe("Reach(" + name + ")", arm),
                                           name,
                                           robotik::Length{},
                                           std::string{},
                                           container);

        robotik::SkillSpec grasp =
            describe("Grasp(" + name + ")", gripper);
        grasp.wait = false;
        grasp.preconditions.push_back(
            { "gripper is empty",
              [](robotik::RobotContext const& p_context)
              {
                  robotik::VacuumGripper const* vacuum =
                      robotik::findGripper(p_context.robot, std::string{});
                  return vacuum != nullptr && !vacuum->isHolding();
              } });
        skills.add<robotik::GraspSkill>(std::move(grasp), name);
        if (prop->shape->type == robotik::ShapeDesc::Type::Container)
        {
            skills.add<robotik::ApproachSkill>(
                describe("Transit(" + name + ")", arm),
                name,
                robotik::Length(TRANSIT_CLEARANCE),
                std::string{},
                container);
        }
    }

    if (m_planner)
    {
        registerPlanning(p_mission.planning());
    }
    if (p_mission.findDialog() != nullptr)
    {
        robotik::MissionDialog& dialog = p_mission.dialog();
        bindTools(dialog.tools());
    }
}

// -----------------------------------------------------------------------------
// What a person may ask in words (scenario chat_pick). The signature of each
// function gives the arguments; the scenario chooses which tools it offers.
void PickPlaceLogic::bindTools(robotik::DialogTools& p_tools)
{
    using robotik::Param;
    // A goal with a default bin: the robot never asks for it.
    p_tools.bind(
        "put",
        "Put an object into a bin.",
        [](robotik::Entity<"graspable"> p_object, robotik::Entity<"bin"> p_bin)
        {
            return robotik::Launch::achieve({ robotik::Literal{
                robotik::Atom{ "in", { p_object.id, p_bin.id } } } });
        },
        Param{ .name = "object",
               .description = "The object to move",
               .question = "Quel objet ?" },
        Param{ .name = "bin",
               .description = "Where to put it",
               .fallback = "box" });
    p_tools.bind("home",
                 "Go back to the rest pose.",
                 [] { return robotik::Launch::skill("Home"); });
    // Stop never waits for the model.
    p_tools.bind("stop",
                 "Stop at once.",
                 [] { return robotik::Launch::skill("Stop"); });
    p_tools.keywords("stop", { "stop", "arrête", "stoppe" });
}
