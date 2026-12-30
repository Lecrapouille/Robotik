// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ScenarioLogic.hpp
//! Adds the C++ behavior of a project to a Simulation: its skills, image
//! readers, measurements and actions at each update.
//!
//! A scenario logic does not judge the run: it publishes numbers, and the
//! assertions of the scenario decide (see doc/reference/glossary.md:
//! "Metric", "Assertion").
//!
//! Why three methods per step rather than one: the code that decides
//! (@c act) must also run on a real robot, where no truth exists. Giving it
//! only a @ref robotik::RobotContext makes the compiler refuse a read of the
//! truth there. What the world does by itself (@c simulate: a belt moves a
//! part) and what judges the run (@c observe) get the truth, but cannot
//! command a skill. A mistake of side is then a compile error, not a test
//! that passes in simulation and fails on the robot
//! (doc/architecture/10-truth-and-belief.md).
//!
//! @par Contract
//! - Promises: @c setup once, @c reset at each episode; after each physics
//!   step @c act, @c simulate, then @c observe; @c measure publishes
//!   numbers, never a verdict.
//! - Expects: @c act decides from the robot and its beliefs only (it gets a
//!   @ref robotik::RobotContext); @c simulate changes the world only (it gets
//!   the @ref robotik::SimulatedCell, no skill nor belief); @c observe reads the
//!   truth and commands nothing (it gets a const @ref robotik::Simulation). The
//!   scenario logic does not keep entities between calls.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Common/Status.hpp"

#include "RobotIK/Common/Math.hpp"

namespace robotik
{

class SimulatedCell;
class Simulation;
class Mission;

// ****************************************************************************
//! The C++ code of one scenario: what a YAML file cannot describe (its
//! skills, its detectors, the metrics it publishes).
//!
//! A scenario file describes the world, the controller and the verdict, but
//! it cannot say how a robot paints a stroke or what "a lap" is. The
//! scenario logic brings this code to a generic @ref Simulation, so that the
//! core keeps no demo object. Write one per scenario of a plugin (the table
//! of @c ScenarioPlugin), or give one to
//! @ref robotik::Simulation::open from a C++ program. A program that
//! runs only the built-in skills needs no scenario logic.
//!
//! The simulation calls @ref setup once, then for each episode @ref reset, and
//! after each physics step @ref act, @ref simulate and @ref observe. The run
//! calls @ref measure when it needs the numbers: assertions, reports, RL
//! rewards.
//!
//! The types keep the three update methods separate:
//! - @ref act commands the robot through @ref RobotContext, with the same
//!   measurements and estimates as a skill. It cannot read actual simulated
//!   object positions.
//! - @ref observe receives a const @ref Simulation. It reads actual positions
//!   and skill states for measurements, but cannot send commands.
//! - @ref simulate changes the surrounding world, such as a conveyor or
//!   paint. It receives only @ref SimulatedCell, without skills or estimates.
//!   It runs only in simulation.
//!
//! Unused methods do nothing by default. The simulation owns the world and robots.
//! The scenario logic owns its counters and must remain alive while the simulation
//! refers to it.
//!
//! A scenario logic does not judge the run: it publishes numbers, and the
//! assertions of the scenario decide. @ref status ends a run only when the
//! scenario has no behavior tree and no planner. Entities are found by id at
//! each call, never kept.
//!
//! @code
//! class Walk final: public robotik::ScenarioLogic
//! {
//!     void act(robotik::RobotContext& p_context, robotik::Seconds) override
//!     {
//!         m_policy.drive(p_context.robot);      // what the robot measures
//!     }
//!     void observe(robotik::Simulation const& p_simulation, robotik::Seconds) override
//!     {
//!         m_lowest = std::min(m_lowest,
//!                             p_simulation.cell().requirePose("base").position.z);
//!     }
//!     void measure(robotik::Simulation const&,
//!                  robotik::Metrics& p_metrics) const override
//!     {
//!         p_metrics.set("walk.height_min", m_lowest);
//!     }
//! };
//! @endcode
// ****************************************************************************
class ScenarioLogic
{
public:

    virtual ~ScenarioLogic() = default;

    // -------------------------------------------------------------------------
    //! Called once, after the scenario is built and before the first reset.
    //! Add the skills, the detectors and the extra world entities here.
    //! Tune the physics of the cell here (@c cell().physicsOptions()): it is
    //! built just after. What only the eye sees (a picture on the ground, a
    //! sheet to paint) is data in the world, drawn by a view if one watches:
    //! @c cell().paintGround, @c cell().openCanvas.
    //! @param p_simulation The simulation running the scenario logic.
    // -------------------------------------------------------------------------
    virtual void setup(Simulation& p_simulation);

    //! A portable configuration only needs the mission. The default
    //! simulation setup calls this overload before connecting physics.
    virtual void setup(Mission& /*p_mission*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Called at each episode start, after the robot and the objects are
    //! reset. Clear the counters of the scenario logic here.
    //! @param p_simulation The simulation running the scenario logic.
    //! @param p_seed Seed of the episode; derive random streams from it.
    // -------------------------------------------------------------------------
    virtual void reset(Simulation& /*p_simulation*/, Seed /*p_seed*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Robot side of a step: command the robot, update what the robot
    //! itself knows (odometry, a control law). Called after each physics
    //! step, once per robot with its own context (its teammates are in
    //! @c p_context.robots).
    //! @param p_context Robot API, beliefs and time; no ground truth.
    //! @param p_dt Duration of the step.
    // -------------------------------------------------------------------------
    virtual void act(RobotContext& /*p_context*/, Seconds /*p_dt*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! World side of a step, in simulation only: what the world does by
    //! itself (a conveyor carries a part, ink lands on a canvas). Called after
    //! @ref act. It may read and change the entities; it must not command the
    //! robots nor request skills.
    //! @param p_cell The cell of the mission: robots, objects, physics.
    //! @param p_dt Duration of the step.
    // -------------------------------------------------------------------------
    virtual void simulate(SimulatedCell& /*p_cell*/, Seconds /*p_dt*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Judge side of a step: read the truth and accumulate the counters that
    //! @ref measure publishes (a minimum height, a time in contact). Called
    //! after @ref simulate.
    //! @param p_simulation The simulation, read only: no command is possible; the
    //!   truth is on @c p_simulation.cell().
    //! @param p_dt Duration of the step.
    // -------------------------------------------------------------------------
    virtual void observe(Simulation const& /*p_simulation*/, Seconds /*p_dt*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Publishes the plugin metrics (called on demand). The scenario
    //! assertions read them; do not decide pass or fail here.
    //! @param p_simulation The simulation running the scenario logic, read only.
    //! @param p_metrics Table receiving the values.
    // -------------------------------------------------------------------------
    virtual void measure(Simulation const& /*p_simulation*/,
                         Metrics& /*p_metrics*/) const
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Outcome for scenario logics without behavior tree nor planner. Ignored
    //! otherwise. It is a decision of the robot, so it sees what @ref act
    //! sees.
    //! Called once per robot: a @ref Status::FAILURE of one robot ends the
    //! episode, a @ref Status::SUCCESS ends it when every robot answers it.
    //! @param p_context Robot API, beliefs and time of one robot.
    //! @return @ref Status::SUCCESS, @ref Status::FAILURE, or any other value
    //!   to go on.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Status status(RobotContext const& /*p_context*/) const
    {
        return Status::IDLE;
    }
};

// Use this name for new plugins. Keeping the original class preserves the
// existing virtual interface, mangled names and forward declarations.
using ScenarioHooks = ScenarioLogic;

} // namespace robotik
