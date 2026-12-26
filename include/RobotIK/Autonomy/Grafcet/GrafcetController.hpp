// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file GrafcetController.hpp
//! A GRAFCET that drives the skills of a cell, in place of a behavior tree.
//!
//! The GRAFCET (IEC 60848) is the language of the automation engineers: a
//! step does actions, a transition fires when its condition (receptivity)
//! is true. A GEMMA (start and stop modes of a machine) is a GRAFCET of
//! several graphs: safety, control, production. The file is drawn with
//! TimedPetriNetEditor and saved as @c x.grafcet.json (@c "type": "GRAFCET").
//! The evolution rules are the ones of TimedPetriNetEditor: what the editor
//! shows is what runs.
//!
//! @code
//! step X1   action Approach(red_cube)      (requested while X1 is active)
//!   |  done(Approach(red_cube))            (the skill succeeded)
//! step X2   action Grasp(red_cube)
//!   |  holding(red_cube) + 3s/X2           (an observer, or 3 s in X2)
//! @endcode
//!
//! @par Contract
//! - Promises: an action named like a skill requests the skill when it
//!   becomes true and cancels this run when it becomes false while the run
//!   waits or runs. Receptivities read the beliefs only: skill states
//!   (@c done(S), @c failed(S), @c running(S)), predicates of the
//!   observers of the @ref PlanningDomain, and operator inputs (buttons).
//!   @c done(S) and @c failed(S) of a skill that is an action tell about
//!   the run the GRAFCET requested only.
//! - Expects: the scheduler and the planning domain outlive the controller;
//!   @ref tick once per decision step, before the scheduler update.
//! - Errors: @ref load returns a failure for a file that cannot be read, is
//!   not a GRAFCET, has a syntax error, an action that is not a skill, a
//!   @c done(S) on an unknown skill, or an event on an input no
//!   receptivity reads.
//! - Limits: the graphs are not shown to the plugins: the simulator reads
//!   them through @ref graphs, which needs the TimedPetriNetEditor headers.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Grafcet/GrafcetSpec.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Common/Status.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace tpne
{
class GrafcetEngine;
class Net;
} // namespace tpne

namespace robotik
{

class Knowledge;
class SkillScheduler;
class PlanningDomain;
struct CellContext;

// ****************************************************************************
//! Runs a GRAFCET file on the skills of a cell (see the file comment).
//!
//! Why: on an industrial cell the sequence is written by an automation
//! engineer, not found by a planner; the GRAFCET is the chart they read.
//! When: @c controller.grafcet in a scenario; the @ref Mission builds it.
//!
//! @code
//! auto loaded = robotik::GrafcetController::load(spec, scheduler, domain);
//! if (!loaded)
//!     return robotik::failure(loaded.error());
//! std::unique_ptr<robotik::GrafcetController> grafcet = loaded.take();
//! grafcet->pulse("Dcy");                        // the operator presses "cycle"
//! robotik::Status status = grafcet->tick(context);
//! @endcode
// ****************************************************************************
class GrafcetController: private compages::NotCopiable
{
public:

    //! Implementation: hides TimedPetriNetEditor from the users.
    struct Impl;

    // -------------------------------------------------------------------------
    //! Reads the GRAFCET file and checks its names against the skills and
    //! the observers.
    //! @param p_spec File, end conditions and operator inputs.
    //! @param p_skills Skills the actions request.
    //! @param p_domain Observers the receptivities may read, without a
    //!   planner.
    //! @param p_knowledge What the robot believes, rules and told facts
    //!   included: read in place of the observers. It outlives the
    //!   controller. Null without a planner.
    //! @return The controller, or what is wrong in the file.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<std::unique_ptr<GrafcetController>>
    load(GrafcetSpec const& p_spec,
         SkillScheduler& p_skills,
         PlanningDomain const& p_domain,
         Knowledge const* p_knowledge = nullptr);

    ~GrafcetController();

    // -------------------------------------------------------------------------
    //! One cycle: reads the beliefs, evolves the graphs, requests or cancels
    //! the skills of the actions.
    //! @param p_context Beliefs, time and time step of the cell.
    //! @return SUCCESS or FAILURE when the end conditions hold, RUNNING
    //!   otherwise.
    // -------------------------------------------------------------------------
    [[nodiscard]] Status tick(CellContext const& p_context);

    // -------------------------------------------------------------------------
    //! Back to the initial situation and the initial inputs.
    // -------------------------------------------------------------------------
    void reset();

    // -------------------------------------------------------------------------
    //! Cancels the skills it requested and that still run: call it before
    //! something else drives the robot.
    // -------------------------------------------------------------------------
    void cancel();

    // -------------------------------------------------------------------------
    //! Sets an operator input (a latched button: @c AU).
    //! @param p_name Input name, as in the receptivities.
    //! @param p_value New value (0 or 1 for a button).
    //! @return False if the name is not an operator input.
    // -------------------------------------------------------------------------
    bool setInput(std::string const& p_name, int p_value);

    // -------------------------------------------------------------------------
    //! Presses a push button: the input is 1 during the next cycle only,
    //! then 0 again, even if the simulation is paused until then.
    //! @param p_name Input name (@c Dcy, @c Rearm).
    //! @return False if the name is not an operator input.
    // -------------------------------------------------------------------------
    bool pulse(std::string const& p_name);

    // -------------------------------------------------------------------------
    //! @return Operator inputs and their values (the other inputs are
    //!   computed from the beliefs).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::map<std::string, int> getOperatorInputs() const;

    // -------------------------------------------------------------------------
    //! @return Active steps as "Graph:Xn", in the order of the graphs.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string> getActiveSteps() const;

    // -------------------------------------------------------------------------
    //! @return Transitions fired since the start of the run.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t countFirings() const;

    // -------------------------------------------------------------------------
    //! @return Warnings met while running (unstable graphs ...).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string> const& getWarnings() const;

    // -------------------------------------------------------------------------
    //! @return Graphs of the file, with their current marking, for viewers
    //!   that include the TimedPetriNetEditor headers (the simulator).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<tpne::Net> const& graphs() const;

    // -------------------------------------------------------------------------
    //! @return The engine (inputs, outputs, action states), for viewers.
    // -------------------------------------------------------------------------
    [[nodiscard]] tpne::GrafcetEngine const& engine() const;

private:

    GrafcetController();

    std::unique_ptr<Impl> m_impl;
};

} // namespace robotik
