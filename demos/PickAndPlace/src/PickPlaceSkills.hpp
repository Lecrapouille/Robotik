// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PickPlaceSkills.hpp
//! Pick-and-place skills with a vacuum gripper.
//!
//! Object positions come from the @ref Beliefs (what the robot believes),
//! never from the simulator.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <optional>
#include <string>

namespace robotik
{

class VacuumGripper;

// ****************************************************************************
//! Brings the suction cup @p_clearance above the top of an object,
//! pointing down. Over an open box, the cup goes down to the inner floor
//! plus the height of what it carries.
//!
//! The kind of move: a joint move (MoveJ) to come from far, a straight
//! line (MoveL) to go down onto the object or up from it, where a curve
//! could hit it. With @c Path::Auto the skill chooses: a straight line
//! when the cup is already above or below the goal (less than
//! @ref VERTICAL_TOLERANCE apart horizontally), a joint move otherwise.
//!
//! A lift (a straight line up) may end within @p_zone of its goal without
//! a stop: the joint move that follows (@c Transit) cuts the corner
//! (blending). A descent always stops: the cup must be on the object.
// ****************************************************************************
class ApproachSkill final: public Skill
{
public:

    //! The kind of move to the goal.
    enum class Path
    {
        Joint,  //!< Always a joint move (MoveJ).
        Linear, //!< Always a straight line (MoveL).
        Auto,   //!< A straight line when the move is vertical.
    };

    //! Largest horizontal distance of a vertical move (@c Path::Auto).
    static constexpr robotik::Length VERTICAL_TOLERANCE{ 0.01 };

    //! @param p_gripper @ref VacuumGripper name; empty for the first one.
    //! @param p_container Shape of the object when it is an open box, from
    //!   the world file (known before the run, not measured).
    ApproachSkill(std::string p_object,
                  robotik::Length p_clearance,
                  std::string p_gripper = {},
                  std::optional<ecs::Shape> p_container = {},
                  Path p_path = Path::Auto,
                  robotik::Length p_zone = robotik::Length{});

    void reset() override;
    Status tick(RobotContext& p_context, robotik::Seconds p_dt) override;
    void cancel(RobotContext& p_context) override;

private:

    std::string m_object;
    robotik::Length m_clearance;
    std::string m_gripper;
    std::optional<ecs::Shape> m_container;
    Path m_path;
    robotik::Length m_zone;
    MoveTCPSkill m_move;
    MoveLinearSkill m_line;
    //! The move of this run is a straight line.
    bool m_linear = false;
    bool m_planned = false;
};

// ****************************************************************************
//! Start suction and wait until the cup reports that it holds something. Then
//! save the intended object name with @c VacuumGripper::setLabel. The vacuum
//! sensor detects a hold, but cannot identify the object.
// ****************************************************************************
class GraspSkill final: public Skill
{
public:

    explicit GraspSkill(std::string p_object,
                        std::string p_gripper = {},
                        robotik::Seconds p_timeout = robotik::Seconds(0.5));

    void reset() override
    {
        m_waited = robotik::Seconds{};
    }

    Status tick(RobotContext& p_context, robotik::Seconds p_dt) override;
    void cancel(RobotContext& p_context) override;

private:

    std::string m_object;
    std::string m_gripper;
    robotik::Seconds m_timeout;
    robotik::Seconds m_waited{};
};

// ****************************************************************************
//! Turns the suction off and waits until nothing is held.
// ****************************************************************************
class ReleaseSkill final: public Skill
{
public:

    explicit ReleaseSkill(std::string p_gripper = {},
                          robotik::Seconds p_timeout = robotik::Seconds(0.5));

    void reset() override
    {
        m_waited = robotik::Seconds{};
    }

    Status tick(RobotContext& p_context, robotik::Seconds p_dt) override;

private:

    std::string m_gripper;
    robotik::Seconds m_timeout;
    robotik::Seconds m_waited{};
};

// ****************************************************************************
//! Waits for a fresh observation of an object in the @ref Beliefs.
// ****************************************************************************
class DetectSkill final: public Skill
{
public:

    explicit DetectSkill(std::string p_object,
                         robotik::Seconds p_timeout = robotik::Seconds(2.0));

    void reset() override
    {
        m_started = false;
        m_observations_at_start = 0U;
    }

    Status tick(RobotContext& p_context, robotik::Seconds p_dt) override;

private:

    std::string m_object;
    robotik::Seconds m_timeout;
    robotik::Seconds m_start{};
    bool m_started = false;
    std::uint32_t m_observations_at_start = 0U;
};

//! Gripper named @p_name, or the first one when empty.
[[nodiscard]] VacuumGripper* findGripper(Robot& p_robot,
                                         std::string const& p_name);

//! @copydoc findGripper(Robot&, std::string const&), read only.
[[nodiscard]] VacuumGripper const* findGripper(Robot const& p_robot,
                                               std::string const& p_name);

//! Id of the object the gripper @p_name holds: its label while the vacuum
//! holds, or empty.
[[nodiscard]] std::string heldObject(Robot const& p_robot,
                                     std::string const& p_name = {});

} // namespace robotik
