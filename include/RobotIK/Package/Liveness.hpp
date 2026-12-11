// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Liveness.hpp
//! Finds before a run whether the GRAFCET of a cell can block: a robot
//! that waits for a machine that waits for the robot.
//!
//! A cell blocks when parts occupy the hardware in an order that nobody can
//! leave: the robot waits until M2 has finished a part, and M2 waits until
//! the robot brings it one. Two skills never block each other on resources:
//! the scheduler gives a skill all its resources at once, or none
//! (ResourceManager::acquire). So the blocking is in the GRAFCET: the
//! steps of a machine say whether it is empty, works or holds a finished
//! part, and the steps of the robot wait for them.
//!
//! @ref checkLiveness explores every situation the GRAFCET of a mission can
//! reach (its reachability graph), with the GRAFCET rules: the transitions
//! that can fire fire together, until the situation is stable. Between two
//! evolutions, one thing happens: a requested skill gets its resources and
//! starts, a running skill succeeds, or an input changes. A situation is a
//! blocking when no skill runs, a step still waits, and no value of the
//! inputs lets a transition fire.
//!
//! @par Contract
//! - Promises: reads the mission, runs nothing, changes nothing; the same
//!   answer for the same files.
//! - Expects: a mission set up with a GRAFCET controller (no step needed).
//!   The check assumes that every skill succeeds; operator inputs,
//!   observers, and receptivities with a time or an edge (3s/X2) may take
//!   any value at any time. A blocking that needs a skill to fail is not
//!   found; a value that the cell cannot give may hide a blocking.
//! - Errors: a failure when the mission has no GRAFCET.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace robotik
{

class Mission;

// ****************************************************************************
//! What @ref checkLiveness found.
//!
//! @code
//! // tests/Scenario/TestLiveness.cpp
//! robotik::LivenessReport const report =
//!     robotik::require(robotik::checkLiveness(simulation.mission()));
//! for (robotik::LivenessReport::Blocking const& b : report.blockings)
//!     for (std::string const& wait : b.waits)
//!         std::cout << wait << '\n'; // Robot waits in X2 (Wait M2) for M2:X2
//! @endcode
// ****************************************************************************
struct LivenessReport
{
    //! A situation the cell cannot leave, and how it gets there.
    struct Blocking
    {
        //! What happened from the start, one line per event: a skill that
        //! starts or succeeds, an input that changes, the transitions fired.
        std::vector<std::string> trace;
        //! Each step that waits, and for what: "Robot waits in X2 (Wait M2)
        //! for M2:X2".
        std::vector<std::string> waits;
    };

    //! Situations explored.
    std::size_t situations = 0U;
    //! False when the exploration stopped at its limit: then the blockings
    //! are only those met before.
    bool complete = true;
    //! The shortest ways to block, at most three.
    std::vector<Blocking> blockings;
    //! Transitions of the GRAFCET that never fire (a branch for a failed
    //! skill, a mistake): "Robot T3 (failed(Load))".
    std::vector<std::string> never_fired;
    //! The inputs taken as free (any value), to read the result with them.
    std::vector<std::string> free_inputs;
};

// ----------------------------------------------------------------------------
//! Explores the situations of the GRAFCET of @p p_mission and the resources
//! of its skills (see the file).
//! @param p_mission A mission set up with a GRAFCET controller.
//! @param p_limit Situations explored at most.
//! @return The report, or a failure when the mission has no GRAFCET.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<LivenessReport> checkLiveness(Mission const& p_mission,
                                                   std::size_t p_limit = 200000U);

} // namespace robotik
