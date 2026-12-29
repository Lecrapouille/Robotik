// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StandaloneMission.hpp
//! Opens a mission and its robot work area in one call. The caller does not
//! need to create the simulated world.
//!
//! A @ref robotik::SimulatedMission and its cell live in an ECS world (Compages) that the
//! simulator shares with its rendering. A program that only wants robots,
//! objects and skills should not have to know it: @ref robotik::StandaloneMission::open
//! creates the world and keeps it with the mission.
//!
//! @code
//! robotik::EntityDesc arm;
//! arm.id = "arm";
//! arm.type = robotik::EntityDesc::Type::Robot;
//! arm.model = "robot_6axis.urdf";
//! robotik::CellDesc cell_desc;
//! cell_desc.entities = { arm };
//! // In a function that returns a robotik::Result
//! ROBOTIK_TRY_LET(opened, robotik::StandaloneMission::open(std::move(cell_desc)));
//! robotik::SimulatedMission& mission = opened.mission();
//! auto const raise = mission.skills().add<robotik::MoveJointSkill>(
//!     { .name = "Raise" }, "joint2", robotik::Radians(0.5));
//! mission.run(raise, robotik::Seconds(10.0));
//! @endcode
//!
//! The three entry points serve different needs: @ref robotik::StandaloneRobot
//! opens one robot; this class opens a job; @ref robotik::StandaloneSimulation
//! opens a scenario and its checks. Each @c open returns a @c Result. Each
//! object keeps its world alive until the other owned objects have been
//! destroyed. This class uses caller-provided scenario logic without owning it.
//! Use @ref robotik::StandaloneSimulation::openPlugin to load logic from a
//! plugin.
//!
//! @par Contract
//! - Promises: @c StandaloneMission::open returns a @c Result: a world that cannot be built
//!   (unknown model, bad goal) is a message, not an exception. The world
//!   lives longer than the cell, whatever the caller does: both are private.
//! - Expects: a description whose files (URDF, PDDL) exist.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Scene/SceneFeed.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

#include "Compages/Core/NotCopiable.hpp"
#include "Compages/World/World.hpp"

#include <filesystem>
#include <functional>
#include <string_view>
#include <memory>

namespace robotik
{

// ****************************************************************************
//! A robot cell alone, with the ECS world it lives in, headless: for a C++
//! program without YAML files, a test, an RL environment.
//!
//! Why a class: the cell keeps a reference to the world, so the world must
//! be destroyed after it. Both are private, the world is declared first
//! (so destroyed last), and the class moves but is not assigned (an
//! assignment would destroy the old world before the old cell).
//!
//! @code
//! ROBOTIK_TRY_LET(opened, robotik::StandaloneMission::open(std::move(cell_desc)));
//! opened.mission().step(robotik::Seconds(0.01));
//! @endcode
// ****************************************************************************
class StandaloneMission final: private compages::NotCopiable
{
public:

    // -------------------------------------------------------------------------
    //! Opens a mission with one robot, named @c "robot".
    //! @code
    //! auto world = require(StandaloneMission::openRobot(
    //!     "robotik.robots.generic.arm6.arm_6axis"));
    //! auto& mission = world.mission();
    //! auto raise = mission.skills().add<MoveJointSkill>(
    //!     { .name = "Raise" }, "joint2", 0.5_rad);
    //! mission.run(raise, 10.0_s);
    //! @endcode
    //! @param p_robot A robot of an asset pack, with its posture and its
    //!   devices (@c arm_6axis), or a model of a pack (@c robot_6axis): its
    //!   joints are then one group named @c joints. Both have the skills
    //!   @c Home, @c Stop and @c EmergencyStop.
    //! @return The mission, or why the robot could not be opened. For objects
    //!   beside the robot, give @ref parseWorld to @ref open.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<StandaloneMission>
    openRobot(std::string_view p_robot);

    // -------------------------------------------------------------------------
    //! Load a world with the standard asset resolver, then call open.
    //! @param p_path Path to the world YAML file.
    //! @param p_spec Mission settings, with paths as supplied by the caller.
    //! @param p_setup Optional setup before the controller starts.
    //! @return The mission, or the world or cell error.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<StandaloneMission>
    openWorld(std::filesystem::path const& p_path,
              SimulatedMissionSpec p_spec = {},
              std::function<void(SimulatedMission&)> p_setup = {});

    // -------------------------------------------------------------------------
    //! Builds a cell and its world, headless.
    //! @param p_desc Robots, objects, physics fidelity.
    //! @param p_spec What the robots must do (controller, faults); empty
    //!   by default: the caller runs the skills itself.
    //! @param p_logic Scenario logic (skills, detectors, metrics), or null;
    //!   not owned: it must outlive the cell.
    //! @return The cell, or why it could not be built.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<StandaloneMission>
    open(CellDesc p_desc,
         SimulatedMissionSpec p_spec = {},
         ScenarioLogic* p_logic = nullptr);

    // -------------------------------------------------------------------------
    //! The same, for a program that needs no class of its own: one function
    //! gives the skills and what the robot sees, before the mission starts.
    //!
    //! @code
    //! StandaloneMission::open(cell, spec, [](SimulatedMission& p_mission)
    //! {
    //!     p_mission.skills().add<MoveJointSkill>({ .name = "Raise" },
    //!                                            "joint2", 0.5_rad);
    //! });
    //! @endcode
    //! @param p_setup Called once, as @ref ScenarioLogic::setup.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<StandaloneMission>
    open(CellDesc p_desc,
         SimulatedMissionSpec p_spec,
         std::function<void(SimulatedMission&)> p_setup);

    // -------------------------------------------------------------------------
    //! One step of the mission: the controller, the physics, the sensors,
    //! the scenario logic (see @ref SimulatedMission::step).
    // -------------------------------------------------------------------------
    void step(Seconds p_dt)
    {
        m_mission->step(p_dt);
    }

    StandaloneMission(StandaloneMission&&) = default;
    StandaloneMission& operator=(StandaloneMission&&) = delete;
    ~StandaloneMission();

    //! @return The mission: controller, skills, beliefs, and its cell.
    [[nodiscard]] SimulatedMission& mission()
    {
        return *m_mission;
    }

    //! @copydoc mission()
    [[nodiscard]] SimulatedMission const& mission() const
    {
        return *m_mission;
    }

    //! @return The cell of the mission: robots, objects, physics, truth.
    [[nodiscard]] RoboticCell& cell()
    {
        return m_mission->cell();
    }

    //! @return The ECS world of the cell (its entities).
    [[nodiscard]] compages::world::World& getWorld()
    {
        return *m_world;
    }

    //! @return What a 3D view attaches to (@c RenderedScene::attach).
    [[nodiscard]] SceneFeed& getFeed()
    {
        return m_mission->cell().getFeed();
    }

private:

    StandaloneMission();

    //! ECS world holding the entities; declared first, destroyed last.
    std::unique_ptr<compages::world::World> m_world;
    //! The logic around a setup function, or null.
    std::unique_ptr<ScenarioLogic> m_logic;
    //! The mission and its cell.
    std::unique_ptr<SimulatedMission> m_mission;
};

} // namespace robotik
