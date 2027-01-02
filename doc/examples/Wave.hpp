// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Wave.hpp
//! A skill written by hand: the arm waves. Lessons 12 and 15 use it.
//!
//! The scheduler calls @c reset before a run, then @c tick at each step until
//! the skill ends. It calls @c cancel when the skill must stop before its end.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <utility>

namespace lesson
{

// ****************************************************************************
//! Swing the arm twice. One tick commands one target and never waits for it.
// ****************************************************************************
class Wave final: public robotik::Skill
{
public:

    //! @param p_joint Joint that waves. A handle, found once, not a name.
    explicit Wave(robotik::Revolute p_joint) : m_joint(p_joint) {}

    //! Before each run: forget the run before.
    void reset() override
    {
        m_swings = 0;
    }

    //! One step (10 ms here). Read, command, answer, and never wait: the other
    //! skills and the physics run between two calls.
    //! @return RUNNING to be called again, SUCCESS or FAILURE to end.
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds) override
    {
        // The context gives the robot, and what the robot believes of its world.
        robotik::Axis<robotik::Radians> const shoulder(p_context.robot.joints(),
                                                       m_joint);

        // An even swing goes to one side, an odd swing goes to the other side.
        robotik::Radians const target(m_swings % 2 == 0 ? 0.5 : -0.5);
        shoulder.moveTo(target);

        // Only a measured arrival changes the direction of the next swing.
        if (shoulder.hasReached(robotik::Radians(0.02)))
        {
            ++m_swings;
        }
        // Four swings: two to each side.
        return m_swings >= 4 ? robotik::Status::SUCCESS
                             : robotik::Status::RUNNING;
    }

    //! The skill must stop now: leave the arm in a safe state.
    void cancel(robotik::RobotContext& p_context) override
    {
        // Discard the outstanding target if another skill needs the arm.
        p_context.robot.joints().hold();
    }

private:

    robotik::Revolute m_joint; //!< Joint that waves.
    int m_swings = 0;          //!< Swings done in this run.
};

// -----------------------------------------------------------------------------
//! The arm of the HelloWorld tutorial. The path starts at the repository root.
inline constexpr char ARM_WORLD[] =
    "doc/tutorials/HelloWorld/worlds/arm.world.yaml";

// -----------------------------------------------------------------------------
//! Resolve names once at setup. The scheduler calls tick with the typed handle.
inline robotik::SkillId addWave(robotik::Mission& p_mission)
{
    robotik::Robot& arm = p_mission.cell().robot();
    robotik::SkillSpec spec;
    spec.name = "Wave";
    // Reserve the arm: two skills never command it at the same time.
    spec.resources = { arm.resources().require("arm") };
    // A skill with a higher priority can take the arm: `cancel` is then called.
    spec.priority = robotik::priority::TASK;
    // The last argument goes to the constructor of Wave.
    return p_mission.skills().add<Wave>(std::move(spec),
                                        arm.joints().requireRevolute("joint1"));
}

} // namespace lesson
