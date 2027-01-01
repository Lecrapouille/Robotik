// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ObjectSkills.hpp
//! What a robot does with an object: wait until a camera sees it, put a vacuum
//! cup above it or on it, hold it, let it go. What every arm with a cup does
//! the same way.
//!
//! @code
//! // Hover(?object), Reach(?object), Grasp(?object) and Release, for every
//! // object of the world.
//! robotik::addGripperSkills(mission.skills(), mission.robot());
//! @endcode
//!
//! @par Contract
//! - Promises: a grasp succeeds when the vacuum holds, a release when it holds
//!   nothing; each failure has a code.
//! - Expects: an arm with an inverse kinematics that can point its cup down.
//! - Limits: the moves are joint moves from where the arm is: no obstacle is
//!   avoided. The vacuum sensor says that something is held, not what: the
//!   name is the one the skill was sent for.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace robotik
{

// ----------------------------------------------------------------------------
//! @param p_robot A robot, read only or not.
//! @param p_name Name of the gripper; empty: the first one.
//! @return The gripper, or null.
// ----------------------------------------------------------------------------
template <typename R>
[[nodiscard]] auto* findGripper(R& p_robot, std::string_view p_name = {})
{
    return p_name.empty()
               ? p_robot.actuators().template findFirst<VacuumGripper>()
               : p_robot.template findActuator<VacuumGripper>(p_name);
}

// ----------------------------------------------------------------------------
//! @return Id of the object a gripper holds: its label while the vacuum
//!   holds, or an empty text.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string heldObject(Robot const& p_robot,
                                     std::string_view p_gripper = {});

// ----------------------------------------------------------------------------
//! @return The orientation of a tool that points down at @p_at, a point in
//!   the frame of the robot base. The last joint of a 6-axis arm stays near
//!   zero, away from its limits: a cup or a pointer turned about its own axis
//!   works the same.
// ----------------------------------------------------------------------------
[[nodiscard]] Quaternion pointingDown(Vector3 const& p_at);

// ****************************************************************************
//! Waits until a sensor sees an object: an observation newer than the start of
//! the skill, so an old picture does not count. Failures: @c unknown_object,
//! @c not_seen.
// ****************************************************************************
class DetectSkill final: public Skill
{
public:

    //! @param p_object An object of the beliefs.
    //! @param p_timeout Time given to the sensors.
    explicit DetectSkill(std::string p_object,
                         Seconds p_timeout = Seconds(2.0));

    void reset() override
    {
        m_start.reset();
    }

    Status tick(RobotContext& p_context, Seconds p_dt) override;

private:

    std::string m_object;
    Seconds m_timeout;
    //! Time of the first tick.
    std::optional<Seconds> m_start;
    //! Observations before it.
    std::uint32_t m_before = 0U;
};

// ****************************************************************************
//! Brings the cup above the top of an object (a part, the walls of a box),
//! pointing down. Failures: @c unknown_object, @c no_gripper, or the one of
//! the move (@ref MoveTCPSkill).
// ****************************************************************************
class AboveSkill final: public Skill
{
public:

    //! @param p_object An object of the beliefs.
    //! @param p_clearance Gap between the cup and the top of the object.
    //! @param p_gripper Name of the gripper; empty: the first one.
    AboveSkill(std::string p_object,
               Length p_clearance,
               std::string p_gripper = {});

    //! The actuators of the arm.
    [[nodiscard]] std::vector<ResourceRequirement>
    needs(Robot const& p_robot) const override;
    //! Finds the gripper and the joints that move it.
    void prepare(Robot const& p_robot) override;
    void reset() override;
    Status tick(RobotContext& p_context, Seconds p_dt) override;
    void cancel(RobotContext& p_context) override;

private:

    std::string m_object;
    Length m_clearance;
    std::string m_gripper;
    MoveTCPSkill m_move;
    //! @ref m_move knows the link of the gripper.
    bool m_prepared = false;
    bool m_planned = false;
};

// ****************************************************************************
//! Starts the suction and waits until the cup holds something, then writes the
//! name of what is held with @c VacuumGripper::setLabel: the object asked, or
//! another one when the beliefs show that the cup touches that one. The cup
//! keeps the wrong object, so that a plan can put it back. Failures:
//! @c no_gripper, @c grasp_not_confirmed, @c wrong_object.
// ****************************************************************************
class GraspSkill final: public Skill
{
public:

    //! @param p_object What the gripper was sent to take, an entity id.
    //! @param p_gripper Name of the gripper; empty: the first one.
    //! @param p_timeout Time given to the vacuum.
    explicit GraspSkill(std::string p_object,
                        std::string p_gripper = {},
                        Seconds p_timeout = Seconds(0.5));

    //! The gripper.
    [[nodiscard]] std::vector<ResourceRequirement>
    needs(Robot const& p_robot) const override;
    void reset() override
    {
        m_waited = Seconds{};
    }

    Status tick(RobotContext& p_context, Seconds p_dt) override;
    //! Stops the suction, unless something is held already.
    void cancel(RobotContext& p_context) override;

private:

    std::string m_object;
    std::string m_gripper;
    Seconds m_timeout;
    Seconds m_waited{};
};

// ****************************************************************************
//! Stops the suction and waits until nothing is held. Failures:
//! @c no_gripper, @c release_not_confirmed.
// ****************************************************************************
class ReleaseSkill final: public Skill
{
public:

    //! @param p_gripper Name of the gripper; empty: the first one.
    //! @param p_timeout Time given to the vacuum.
    explicit ReleaseSkill(std::string p_gripper = {},
                          Seconds p_timeout = Seconds(0.5));

    //! The gripper.
    [[nodiscard]] std::vector<ResourceRequirement>
    needs(Robot const& p_robot) const override;
    void reset() override
    {
        m_waited = Seconds{};
    }

    Status tick(RobotContext& p_context, Seconds p_dt) override;

private:

    std::string m_gripper;
    Seconds m_timeout;
    Seconds m_waited{};
};

class SkillScheduler;

// ****************************************************************************
//! Settings of @ref addGripperSkills.
// ****************************************************************************
struct GripperSkillsSpec
{
    //! Put before the names: @c "left." gives @c left.Hover(?object).
    std::string prefix{};
    //! Height of @c Hover above the object.
    Length hover = Length(0.1);
    //! Gap left by @c Reach between the cup and the object.
    Length contact = Length(0.005);
    //! Priority of the skills.
    Priority priority = priority::TASK;
};

// ----------------------------------------------------------------------------
//! Adds four skills for one arm and its first gripper, for every object of the
//! world: @c Hover(?object), @c Reach(?object), @c Grasp(?object) and
//! @c Release.
//! @throws std::invalid_argument for a robot without joint group or gripper.
// ----------------------------------------------------------------------------
void addGripperSkills(SkillScheduler& p_skills,
                      Robot const& p_robot,
                      GripperSkillsSpec const& p_spec = {});

} // namespace robotik
