// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file StandaloneMission.hpp
/// The shortest way to get a robot cell: one call, no world to create.
///
/// A @ref robotik::Mission and its cell live in an ECS world (Compages) that the
/// simulator shares with its rendering. A program that only wants robots,
/// objects and skills should not have to know it: @ref robotik::StandaloneMission::open
/// creates the world and keeps it with the mission.
///
/// @code
/// robotik::EntityDesc arm;
/// arm.id = "arm";
/// arm.type = robotik::EntityDesc::Type::Robot;
/// arm.model = "robot_6axis.urdf";
/// robotik::CellDesc cell_desc;
/// cell_desc.entities = { arm };
/// // In a function that returns a robotik::Result
/// ROBOTIK_TRY_LET(opened, robotik::StandaloneMission::open(std::move(cell_desc)));
/// robotik::Mission& mission = opened.mission();
/// auto const raise = mission.skills().add<robotik::MoveJointSkill>(
///     { .name = "Raise" }, "joint2", robotik::Radians(0.5));
/// mission.run(raise, robotik::Seconds(10.0));
/// @endcode
///
/// This is the second layer of RobotIK: robots doing a job, next to
/// @ref robotik::StandaloneRobot (one robot) and
/// @ref robotik::StandaloneSimulation (a scenario file and its verdict). The
/// three have the same shape: @c open returns a @c Result, the world is
/// private and destroyed last, @c step makes time pass. The scenario logic
/// is given in C++ and not owned: loading it from a plugin library is a
/// matter of packages, so it is done one layer above, by
/// @ref robotik::StandaloneSimulation::openPlugin.
///
/// @par Contract
/// - Promises: @c StandaloneMission::open returns a @c Result: a world that cannot be built
///   (unknown model, bad goal) is a message, not an exception. The world
///   lives longer than the cell, whatever the caller does: both are private.
/// - Expects: a description whose files (URDF, PDDL) exist.
#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Mission/Mission.hpp"

#include "Compages/World/World.hpp"

#include <memory>

namespace robotik
{

// ****************************************************************************
/// A robot cell alone, with the ECS world it lives in, headless: for a C++
/// program without YAML files, a test, an RL environment.
///
/// Why a class: the cell keeps a reference to the world, so the world must
/// be destroyed after it. Both are private, the world is declared first
/// (so destroyed last), and the class moves but is not assigned (an
/// assignment would destroy the old world before the old cell).
///
/// @code
/// ROBOTIK_TRY_LET(opened, robotik::StandaloneMission::open(std::move(cell_desc)));
/// opened.mission().step(robotik::Seconds(0.01));
/// @endcode
// ****************************************************************************
class StandaloneMission final
{
public:

    // -------------------------------------------------------------------------
    /// Builds a cell and its world, headless.
    /// @param p_desc Robots, objects, physics fidelity.
    /// @param p_spec What the robots must do (controller, faults); empty
    ///   by default: the caller runs the skills itself.
    /// @param p_logic Scenario logic (skills, detectors, metrics), or null;
    ///   not owned: it must outlive the cell.
    /// @return The cell, or why it could not be built.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<StandaloneMission>
    open(CellDesc p_desc,
         MissionSpec p_spec = {},
         ScenarioLogic* p_logic = nullptr);

    // -------------------------------------------------------------------------
    /// One step of the mission: the controller, the physics, the sensors,
    /// the scenario logic (see @ref Mission::step).
    // -------------------------------------------------------------------------
    void step(Seconds p_dt)
    {
        m_mission->step(p_dt);
    }

    StandaloneMission(StandaloneMission&&) = default;
    StandaloneMission& operator=(StandaloneMission&&) = delete;
    StandaloneMission(StandaloneMission const&) = delete;
    StandaloneMission& operator=(StandaloneMission const&) = delete;
    ~StandaloneMission();

    /// @return The mission: controller, skills, beliefs, and its cell.
    [[nodiscard]] Mission& mission()
    {
        return *m_mission;
    }

    /// @copydoc mission()
    [[nodiscard]] Mission const& mission() const
    {
        return *m_mission;
    }

    /// @return The cell of the mission: robots, objects, physics, truth.
    [[nodiscard]] RoboticCell& cell()
    {
        return m_mission->cell();
    }

    /// @return The ECS world of the cell (its entities).
    [[nodiscard]] compages::world::World& getWorld()
    {
        return *m_world;
    }

private:

    StandaloneMission();

    /// ECS world holding the entities; declared first, destroyed last.
    std::unique_ptr<compages::world::World> m_world;
    /// The mission and its cell.
    std::unique_ptr<Mission> m_mission;
};

} // namespace robotik
