// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TidySkills.hpp
//! What the robot of the tidy room can do: roll near an object, put the
//! vacuum cup above it or on it, hold it, let it go.
//!
//! Positions come from the beliefs, in the world frame (two robots share
//! them: the base and the arm it carries).
//!
//! @par Contract
//! - Promises: the base slides around the objects it knows; a skill fails
//!   with a code when it cannot do its work.
//! - Expects: a base with Mecanum wheels, an arm with a vacuum cup.
//! - Limits: the base does not plan a path: a corner
//!   closed by objects stops it, and @c no_way tells it.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Robot/Actuators.hpp"

#include <optional>
#include <string>

namespace tidy_room
{

//! The vacuum cup of the arm, or null.
[[nodiscard]] robotik::VacuumGripper const*
cupOf(robotik::Robot const& p_robot);
//! What the cup holds, or an empty text.
[[nodiscard]] std::string heldBy(robotik::Robot const& p_robot);

// ****************************************************************************
//! Rolls the base until the arm can reach an object.
// ****************************************************************************
class GoToSkill final: public robotik::Skill
{
public:

    explicit GoToSkill(std::string p_object);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    std::string m_object;
    //! Where the base goes, chosen at the first tick.
    std::optional<robotik::Vector3> m_goal;
    robotik::Seconds m_elapsed{};
};

// ****************************************************************************
//! Puts the cup above the top of an object, pointing down.
// ****************************************************************************
class AboveSkill final: public robotik::Skill
{
public:

    //! @param p_clearance Height of the cup above the top of the object.
    AboveSkill(std::string p_object, robotik::Length p_clearance);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    std::string m_object;
    robotik::Length m_clearance;
    robotik::MoveTCPSkill m_move;
    bool m_planned = false;
};

// ****************************************************************************
//! Starts the vacuum, and succeeds when the cup holds something.
// ****************************************************************************
class GraspSkill final: public robotik::Skill
{
public:

    explicit GraspSkill(std::string p_object);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    std::string m_object;
    robotik::Seconds m_waited{};
};

// ****************************************************************************
//! Stops the vacuum, and succeeds when the cup holds nothing.
// ****************************************************************************
class ReleaseSkill final: public robotik::Skill
{
public:

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;

private:

    robotik::Seconds m_waited{};
};

} // namespace tidy_room
