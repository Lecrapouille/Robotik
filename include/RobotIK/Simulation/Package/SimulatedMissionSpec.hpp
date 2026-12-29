// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SimulatedMissionSpec.hpp
//! Describes the job of a simulated run: the job of the robots
//! (@ref robotik::MissionSpec), plus what only a simulation has: the faults
//! it injects, the story of the people and the values of the scenario logic.
//!
//! Why two descriptions: @ref robotik::MissionSpec must run on real robots,
//! where faults are not injected and nobody plays a story. What only a
//! simulation has stays here, so librobotik-autonomy never needs it.
//!
//! @par Contract
//! - Promises: plain data and free functions; nothing here reads a file.
//! - Expects: a robot named by a skill or a fault exists in the cell.
//! - Errors: @ref robotik::validate returns a @c Result. The YAML readers
//!   and @c StandaloneMission::open call it, so a wrong description is a
//!   message, not an abort; building a @c SimulatedMission from it directly
//!   throws that message.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Mission/MissionSpec.hpp"
#include "RobotIK/Simulation/Cell/CellDesc.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Faults/Faults.hpp"
#include "RobotIK/Simulation/Story/StorySpec.hpp"

#include <vector>

namespace robotik
{

// ****************************************************************************
//! The job of a simulated run: the fields of @ref MissionSpec (controller,
//! beliefs, dialog...) and the fields only a simulation reads.
//!
//! Why a derived struct: a scenario file describes both in one section,
//! and the readers fill one value; the @c SimulatedMission gives the
//! @ref MissionSpec part to the @ref Mission it derives from.
//!
//! @code
//! robotik::SimulatedMissionSpec spec;
//! spec.controller.behavior_tree = "trees/pick.bt.yaml"; // the robots
//! spec.faults.push_back({ .at = 2.0_s, .resource = "camera" }); // the simulation
//! @endcode
// ****************************************************************************
struct SimulatedMissionSpec: MissionSpec
{
    //! Faults at fixed times.
    std::vector<Fault> faults;
    //! Faults drawn at random.
    std::vector<RandomFault> random_faults;
    //! What the actors of the world do (see StorySpec.hpp).
    StorySpec story;
    //! Values the scenario logic reads (gains, model choices...).
    ConfigNode parameters;
};

// ----------------------------------------------------------------------------
//! Checks a simulated job against its world: the rules of the world
//! (@c validate(CellDesc)), then those of the story (events, actors,
//! places).
//! @param p_cell The world.
//! @param p_mission The job.
//! @return Fails with the first broken rule, named by its place.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> validate(CellDesc const& p_cell,
                                    SimulatedMissionSpec const& p_mission);

} // namespace robotik
