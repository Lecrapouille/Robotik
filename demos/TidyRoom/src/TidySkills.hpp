// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TidySkills.hpp
//! What only the robot of the tidy room does: roll near an object. To take it
//! and to let it go are skills of the core (ObjectSkills.hpp).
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

#include "RobotIK/Robot/Mobility/MobileBase.hpp"

#include <optional>
#include <vector>
#include <string>

namespace tidy_room
{

// ****************************************************************************
//! Rolls the base until the arm can reach an object.
// ****************************************************************************
class GoToSkill final: public robotik::Skill
{
public:

    GoToSkill(robotik::MobileBase& p_drive, std::string p_object);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    robotik::Status driveToGoal(robotik::Pose const& p_pose,
                                robotik::Vector3 const& p_object);
    void chooseGoal(robotik::Vector3 const& p_position,
                    robotik::Vector3 const& p_object,
                    double p_away);
    bool avoid(robotik::Vector3 const& p_position, double& p_vx, double& p_vy) const;

    robotik::MobileBase& m_drive;
    std::string m_object;
    std::vector<robotik::Vector3> m_obstacles;
    //! Where the base goes, chosen at the first tick.
    std::optional<robotik::Vector3> m_goal;
    robotik::Seconds m_elapsed{};
};

} // namespace tidy_room
