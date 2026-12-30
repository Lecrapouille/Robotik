// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MissionLogic.hpp
//! The C++ code of a job, for what a behavior tree, a GRAFCET or a plan does
//! not say: a control law, a learned policy, the skills of the job. It is the
//! same code on real robots and in the simulator.
//!
//! @par Contract
//! - Promises: @c setup once, before the start of the mission; @c reset at each
//!   new run; @c act then @c status after each step of the robots, never while
//!   an operator holds them (@ref robotik::Mission::suspend).
//! - Expects: @c act decides from the robot and its beliefs only: a
//!   @ref robotik::RobotContext gives nothing else.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Common/Status.hpp"

namespace robotik
{

class Mission;

// ****************************************************************************
//! What a robot does at each step, in C++.
//!
//! Why apart from @ref ScenarioLogic: a scenario also moves the world and
//! measures the truth, and a real robot has neither. The part that commands
//! the robots is here, without any word of the simulation, so that it runs on
//! hardware as it is. A @ref ScenarioLogic is a MissionLogic with the side of
//! the simulated world added.
//!
//! When: a policy or a control law that runs at each step. For an action with
//! a beginning and an end, write a @ref Skill: the scheduler then reserves the
//! resources, and other skills may take their turn.
//!
//! @code
//! class Follow final: public robotik::MissionLogic
//! {
//!     void act(robotik::RobotContext& p_context, robotik::Seconds) override
//!     {
//!         m_law.drive(p_context.robot);
//!     }
//! };
//! Follow follow;
//! robotik::Mission mission(cell, spec);
//! mission.useLogic(follow);
//! while (running)
//! {
//!     robotik::stepMission(mission, dt); // decides, moves, then acts
//! }
//! @endcode
// ****************************************************************************
class MissionLogic
{
public:

    virtual ~MissionLogic() = default;

    // -------------------------------------------------------------------------
    //! Called once, before the mission starts. Add the skills, the detectors
    //! and the bindings of the planner here.
    //! @param p_mission The mission, not started.
    // -------------------------------------------------------------------------
    virtual void setup(Mission& /*p_mission*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Called at the start of each run. Clear the memory of the last one.
    //! @param p_seed Seed of the run; derive random streams from it.
    // -------------------------------------------------------------------------
    virtual void reset(Seed /*p_seed*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Robot side of a step: command the robot, update what the robot
    //! itself knows (odometry, a control law). Called after each step of the
    //! robots, once per robot with its own context (its teammates are in
    //! @c p_context.robots).
    //! @param p_context Robot API, beliefs and time; no ground truth.
    //! @param p_dt Duration of the step.
    // -------------------------------------------------------------------------
    virtual void act(RobotContext& /*p_context*/, Seconds /*p_dt*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Outcome for a mission without behavior tree nor planner. Ignored
    //! otherwise. It is a decision of the robot, so it sees what @ref act
    //! sees.
    //! Called once per robot: a @ref Status::FAILURE of one robot ends the
    //! run, a @ref Status::SUCCESS ends it when every robot answers it.
    //! @param p_context Robot API, beliefs and time of one robot.
    //! @return @ref Status::SUCCESS, @ref Status::FAILURE, or any other value
    //!   to go on.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Status status(RobotContext const& /*p_context*/) const
    {
        return Status::IDLE;
    }
};

} // namespace robotik
