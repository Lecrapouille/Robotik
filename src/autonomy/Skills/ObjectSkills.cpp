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

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace robotik
{

//! How far a believed position may be from the true one.
static constexpr double SEEN_ERROR_M = 0.03;

// -----------------------------------------------------------------------------
//! What a skill that closes or opens a gripper reserves.
static std::vector<ResourceRequirement> gripperNeeds(Robot const& p_robot,
                                                     std::string const& p_name)
{
    VacuumGripper const* const cup = findGripper(p_robot, p_name);
    return cup == nullptr ? std::vector<ResourceRequirement>{}
                          : std::vector<ResourceRequirement>{
                                { p_robot.actuators().resource(*cup) }
                            };
}

// -----------------------------------------------------------------------------
std::string heldObject(Robot const& p_robot, std::string_view p_gripper)
{
    VacuumGripper const* gripper = findGripper(p_robot, p_gripper);
    return gripper != nullptr && gripper->isHolding() ? gripper->label()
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
AboveSkill::needs(Robot const& p_robot) const
{
    VacuumGripper const* const cup = findGripper(p_robot, m_gripper);
    return cup == nullptr ? std::vector<ResourceRequirement>{}
                          : MoveTCPSkill(cup->link(), {}).needs(p_robot);
}

// -----------------------------------------------------------------------------
void AboveSkill::prepare(Robot const& p_robot)
{
    if (VacuumGripper const* const cup = findGripper(p_robot, m_gripper))
    {
        m_move = MoveTCPSkill(cup->link());
        m_move.prepare(p_robot);
        m_prepared = true;
    }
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
                     (top(*object) + m_clearance + cup->length()).value() });
        if (!m_prepared)
        {
            prepare(p_context.robot);
        }
        m_move.setGoal({ at, pointingDown(at) });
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
GraspSkill::needs(Robot const& p_robot) const
{
    return gripperNeeds(p_robot, m_gripper);
}

// -----------------------------------------------------------------------------
//! What the cup holds, by the beliefs: a vacuum tells that something is held,
//! not what. The answer is the asked object, unless the cup is away from it
//! and touches another one.
//! @return A name of the beliefs, or @p p_asked when they tell nothing else.
static std::string identify(RobotContext const& p_context,
                            VacuumGripper const& p_cup,
                            std::string const& p_asked)
{
    Vector3 const tip = p_cup.tip(p_context.robot);
    auto const isTouched = [&](WorldObject const& p_object)
    {
        // Under the cup, by the size of the object and the error of a camera.
        Vector3 const at = toBase(p_context,
                                  { p_object.position.x,
                                    p_object.position.y,
                                    top(p_object).value() });
        double const reach =
            0.5 * std::max(p_object.size.x, p_object.size.y) + SEEN_ERROR_M;
        return std::hypot(at.x - tip.x, at.y - tip.y) <= reach &&
               std::abs(at.z - tip.z) <= SEEN_ERROR_M;
    };
    WorldObject const* const asked = p_context.beliefs.find(p_asked);
    if (asked == nullptr || isTouched(*asked))
    {
        return p_asked;
    }
    auto const objects = p_context.beliefs.objects();
    auto const other = std::ranges::find_if(
        objects,
        [&](WorldObject const& p_object)
        { return observed(p_object) && isTouched(p_object); });
    return other != objects.end() ? other->name : p_asked;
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
        // The label says what is held, not what was asked: a plan that goes on
        // with the wrong name would put the wrong object in the box.
        std::string const taken = identify(p_context, *gripper, m_object);
        gripper->setLabel(taken);
        return taken == m_object
                   ? Status::SUCCESS
                   : fail("wrong_object",
                          "the cup took " + taken + " instead of " + m_object);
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
ReleaseSkill::needs(Robot const& p_robot) const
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
    ActuatorSet const& actuators = p_robot.actuators();
    auto const* arm = actuators.findFirst<JointGroup>();
    auto const* cup = actuators.findFirst<VacuumGripper>();
    if (arm == nullptr || cup == nullptr)
    {
        throw std::invalid_argument(
            "robot '" + p_robot.id() + "' has no " +
            (arm == nullptr ? "joint group" : "vacuum gripper") +
            ": it cannot take an object");
    }
    auto const describe = [&](char const* p_name, Actuator const& p_actuator)
    {
        SkillSpec spec;
        spec.name = p_spec.prefix + p_name;
        spec.resources = { { actuators.resource(p_actuator) } };
        spec.priority = p_spec.priority;
        spec.robot = p_robot.id();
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
