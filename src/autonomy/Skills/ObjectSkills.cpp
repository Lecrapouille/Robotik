// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"

#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! What a skill that closes or opens a gripper reserves.
static std::vector<ResourceRequirement> gripperNeeds(Robot const& p_robot,
                                                     std::string const& p_name)
{
    VacuumGripper const* const cup = findGripper(p_robot, p_name);
    return cup == nullptr ? std::vector<ResourceRequirement>{}
                          : std::vector<ResourceRequirement>{
                                { p_robot.getActuators().getResource(*cup) }
                            };
}

// -----------------------------------------------------------------------------
std::string heldObject(Robot const& p_robot, std::string_view p_gripper)
{
    VacuumGripper const* gripper = findGripper(p_robot, p_gripper);
    return gripper != nullptr && gripper->isHolding() ? gripper->getLabel()
                                                      : std::string{};
}

// -----------------------------------------------------------------------------
Quaternion pointingDown(Vector3 const& p_at)
{
    // Half a turn about z from the yaw that faces the point.
    double const yaw = std::atan2(p_at.y, p_at.x) + std::numbers::pi;
    return { 0.0, std::cos(yaw * 0.5), std::sin(yaw * 0.5), 0.0 };
}

// -----------------------------------------------------------------------------
DetectSkill::DetectSkill(std::string p_object, Seconds p_timeout)
    : m_object(std::move(p_object)), m_timeout(p_timeout)
{
}

// -----------------------------------------------------------------------------
Status DetectSkill::tick(RobotContext& p_context, Seconds /*p_dt*/)
{
    WorldObject const* object = p_context.beliefs.find(m_object);
    if (!m_start)
    {
        m_start = p_context.time;
        m_before = object == nullptr ? 0U : object->observations;
    }
    if (object == nullptr)
    {
        return fail("unknown_object", m_object + " is not in the beliefs");
    }
    if (object->observations > m_before && object->seen >= *m_start)
    {
        return Status::SUCCESS;
    }
    return p_context.time - *m_start <= m_timeout
               ? Status::RUNNING
               : fail("not_seen",
                      m_object + " not seen by the camera within " +
                          std::to_string(static_cast<int>(m_timeout.value())) +
                          " s");
}

// -----------------------------------------------------------------------------
AboveSkill::AboveSkill(std::string p_object,
                       Length p_clearance,
                       std::string p_gripper)
    : m_object(std::move(p_object)),
      m_clearance(p_clearance),
      m_gripper(std::move(p_gripper))
{
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
AboveSkill::getNeeds(Robot const& p_robot) const
{
    VacuumGripper const* const cup = findGripper(p_robot, m_gripper);
    return cup == nullptr ? std::vector<ResourceRequirement>{}
                          : MoveTCPSkill(cup->getLink(), {}).getNeeds(p_robot);
}

// -----------------------------------------------------------------------------
void AboveSkill::reset()
{
    m_planned = false;
    m_move.reset();
}

// -----------------------------------------------------------------------------
Status AboveSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    if (!m_planned)
    {
        // Believed pose, never the ground truth.
        WorldObject const* object = p_context.beliefs.find(m_object);
        if (object == nullptr)
        {
            return fail("unknown_object", m_object + " is not in the beliefs");
        }
        VacuumGripper const* cup = findGripper(p_context.robot, m_gripper);
        if (cup == nullptr)
        {
            return fail("no_gripper", "no vacuum gripper on the robot");
        }
        Vector3 const at =
            toBase(p_context,
                   { object->position.x,
                     object->position.y,
                     (top(*object) + m_clearance + cup->getLength()).value() });
        m_move = MoveTCPSkill(cup->getLink(), { at, pointingDown(at) });
        m_planned = true;
    }
    Status const status = m_move.tick(p_context, p_dt);
    return status == Status::FAILURE ? fail(m_move.failure()) : status;
}

// -----------------------------------------------------------------------------
void AboveSkill::cancel(RobotContext& p_context)
{
    m_move.cancel(p_context);
}

// -----------------------------------------------------------------------------
GraspSkill::GraspSkill(std::string p_object,
                       std::string p_gripper,
                       Seconds p_timeout)
    : m_object(std::move(p_object)),
      m_gripper(std::move(p_gripper)),
      m_timeout(p_timeout)
{
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
GraspSkill::getNeeds(Robot const& p_robot) const
{
    return gripperNeeds(p_robot, m_gripper);
}

// -----------------------------------------------------------------------------
Status GraspSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    VacuumGripper* gripper = findGripper(p_context.robot, m_gripper);
    if (gripper == nullptr)
    {
        return fail("no_gripper", "no vacuum gripper on the robot");
    }
    gripper->setSuction(true);
    if (gripper->isHolding())
    {
        // The cup took the object it was sent to.
        gripper->setLabel(m_object);
        return Status::SUCCESS;
    }
    m_waited += p_dt;
    if (m_waited <= m_timeout)
    {
        return Status::RUNNING;
    }
    gripper->setSuction(false);
    return fail("grasp_not_confirmed",
                "suction holds nothing after " +
                    std::to_string(m_timeout.value()) + " s");
}

// -----------------------------------------------------------------------------
void GraspSkill::cancel(RobotContext& p_context)
{
    if (VacuumGripper* gripper = findGripper(p_context.robot, m_gripper);
        gripper != nullptr && !gripper->isHolding())
    {
        gripper->setSuction(false);
    }
}

// -----------------------------------------------------------------------------
ReleaseSkill::ReleaseSkill(std::string p_gripper, Seconds p_timeout)
    : m_gripper(std::move(p_gripper)), m_timeout(p_timeout)
{
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
ReleaseSkill::getNeeds(Robot const& p_robot) const
{
    return gripperNeeds(p_robot, m_gripper);
}

// -----------------------------------------------------------------------------
Status ReleaseSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    VacuumGripper* gripper = findGripper(p_context.robot, m_gripper);
    if (gripper == nullptr)
    {
        return fail("no_gripper", "no vacuum gripper on the robot");
    }
    gripper->setSuction(false);
    if (!gripper->isHolding())
    {
        return Status::SUCCESS;
    }
    m_waited += p_dt;
    return m_waited <= m_timeout
               ? Status::RUNNING
               : fail("release_not_confirmed",
                      "the object is still held after the suction stopped");
}

// -----------------------------------------------------------------------------
void addGripperSkills(SkillScheduler& p_skills,
                      Robot const& p_robot,
                      GripperSkillsSpec const& p_spec)
{
    ActuatorSet const& actuators = p_robot.getActuators();
    auto const* arm = actuators.findFirst<JointGroup>();
    auto const* cup = actuators.findFirst<VacuumGripper>();
    if (arm == nullptr || cup == nullptr)
    {
        throw std::invalid_argument(
            "robot '" + p_robot.getId() + "' has no " +
            (arm == nullptr ? "joint group" : "vacuum gripper") +
            ": it cannot take an object");
    }
    auto const describe = [&](char const* p_name, Actuator const& p_actuator)
    {
        SkillSpec spec;
        spec.name = p_spec.prefix + p_name;
        spec.resources = { { actuators.getResource(p_actuator) } };
        spec.priority = p_spec.priority;
        spec.robot = p_robot.getId();
        return spec;
    };
    p_skills.add(describe("Hover(?object)", *arm),
                 [height = p_spec.hover](Args p_args)
                 { return std::make_unique<AboveSkill>(p_args[0], height); });
    p_skills.add(describe("Reach(?object)", *arm),
                 [height = p_spec.contact](Args p_args)
                 { return std::make_unique<AboveSkill>(p_args[0], height); });
    p_skills.add(describe("Grasp(?object)", *cup),
                 [](Args p_args)
                 { return std::make_unique<GraspSkill>(p_args[0]); });
    p_skills.add<ReleaseSkill>(describe("Release", *cup));
}

} // namespace robotik
