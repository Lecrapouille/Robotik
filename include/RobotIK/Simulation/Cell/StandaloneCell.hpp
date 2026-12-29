// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StandaloneCell.hpp
//! Opens a robot work area and its simulated world in one call. Use it when the
//! program controls the robots itself, without a Mission.
//!
//! @ref robotik::StandaloneCell::open creates a work area and its simulated
//! world together. It builds the physics and keeps both alive for the caller.
//! This suits a custom control loop, a gripper test or a physics benchmark. Use
//! @ref robotik::StandaloneMission when the program also needs skills and
//! decisions.
//!
//! @code
//! // In a function that returns a robotik::Result
//! ROBOTIK_TRY_LET(opened, robotik::StandaloneCell::open(std::move(cell_desc)));
//! robotik::RoboticCell& cell = opened.cell();
//! robotik::JointSet& joints = cell.robot().getJoints();
//! joints.moveTo(joints.requireRevolute("joint2"), robotik::Radians(0.3));
//! opened.run(robotik::Seconds(1.0));
//! double const z = cell.requirePose("cube").position.z;   // truth
//! @endcode
//!
//! @par Contract
//! - Promises: @c open returns a @c Result: a world that cannot be built
//!   (unknown model, broken rule) is a message, not an exception. The world
//!   lives longer than the cell, whatever the caller does: both are private.
//! - Expects: a description whose files (URDF) exist.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Hal/Clock.hpp"
#include "RobotIK/Simulation/Cell/RoboticCell.hpp"

#include "Compages/Core/NotCopiable.hpp"
#include "Compages/World/World.hpp"

#include <memory>

namespace robotik
{

// ****************************************************************************
//! A robot cell alone, with the ECS world it lives in, headless: robots and
//! objects in one physics, no controller, no skill, no belief.
//!
//! Why a class: the cell keeps a reference to the world, so the world must
//! be destroyed after it. Both are private, the world is declared first (so
//! destroyed last), and the class moves but is not assigned (an assignment
//! would destroy the old world before the old cell). Same shape as
//! @ref StandaloneRobot (one layer below) and @ref StandaloneMission (one
//! layer above).
//!
//! @code
//! robotik::StandaloneCell opened =
//!     robotik::require(robotik::StandaloneCell::open(std::move(cell_desc)));
//! opened.step(robotik::Seconds(0.01));
//! @endcode
// ****************************************************************************
class StandaloneCell final: private compages::NotCopiable
{
public:

    // -------------------------------------------------------------------------
    //! Builds a cell, its world and its physics, headless, then starts the
    //! first episode.
    //! @param p_desc Robots, objects, physics fidelity.
    //! @param p_seed Seed of the first episode (layout of the objects, noise
    //!   of the sensors).
    //! @return The cell, or why it could not be built.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<StandaloneCell> open(CellDesc p_desc,
                                                     Seed p_seed = Seed{ 0U });

    // -------------------------------------------------------------------------
    //! One step of the world: the physics, the sensors, the grasps (see
    //! @ref RoboticCell::step).
    //! @param p_dt Duration of the step.
    // -------------------------------------------------------------------------
    void step(Seconds p_dt)
    {
        m_cell->step(p_dt);
    }

    // -------------------------------------------------------------------------
    //! Steps the world for a time.
    //! @param p_duration Simulated time to pass.
    //! @param p_dt Duration of each step.
    // -------------------------------------------------------------------------
    void run(Seconds p_duration, Seconds p_dt = Seconds(0.01))
    {
        for (std::size_t left = countSteps(p_duration, p_dt); left > 0U; --left)
        {
            step(p_dt);
        }
    }

    StandaloneCell(StandaloneCell&&) = default;
    StandaloneCell& operator=(StandaloneCell&&) = delete;
    ~StandaloneCell();

    //! @return The cell: robots, objects, physics, truth.
    [[nodiscard]] RoboticCell& cell()
    {
        return *m_cell;
    }

    //! @copydoc cell()
    [[nodiscard]] RoboticCell const& cell() const
    {
        return *m_cell;
    }

    //! @return The ECS world of the cell (its entities).
    [[nodiscard]] compages::world::World& getWorld()
    {
        return *m_world;
    }

private:

    StandaloneCell();

    //! ECS world holding the entities; declared first, destroyed last.
    std::unique_ptr<compages::world::World> m_world;
    //! The cell.
    std::unique_ptr<RoboticCell> m_cell;
};

} // namespace robotik
