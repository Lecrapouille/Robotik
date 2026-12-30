// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StandaloneRobot.hpp
//! Opens one robot and prepares it to move, without requiring the caller to
//! create a simulated world or connect a physics engine.
//!
//! In a function that returns a @c robotik::Result (a test writes
//! @c robotik::require instead, see tests/Robot/TestStandaloneRobot.cpp):
//! @code
//! ROBOTIK_TRY_LET(arm, robotik::StandaloneRobot::open("robotik.robots.generic.arm6.robot_6axis"));
//! robotik::JointSet& joints = arm.robot().getJoints();
//! joints.moveTo(joints.requireRevolute("joint2"), robotik::Radians(0.3));
//! arm.run(robotik::Seconds(2.0)); // MuJoCo moves it; returns OK, or why not
//! @endcode
//!
//! This is the Robot layer of RobotIK: one robot, its joints, sensors and
//! physics. The layers above add other robots and objects (Cell), a job to
//! do (Mission) and files to describe it (Package); nothing here needs them.
//!
//! @par Contract
//! - Promises: @c StandaloneRobot::open returns a @c Result: a missing model
//!   or a wrong URDF is a message, not an exception. The world lives longer
//!   than the robot, whatever the caller does: both are private.
//! - Expects: a model id (@c pack.key) or a path to a URDF file.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Hal/Clock.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"
#include "RobotIK/Simulation/Scene/SceneFeed.hpp"

#include "Compages/Core/NotCopiable.hpp"
#include "Compages/World/World.hpp"

#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace robotik
{

// ****************************************************************************
//! One robot alone, with the ECS world it lives in: no cell, no other
//! robot, no object. For a program that has its own control loop, a test,
//! a benchmark.
//!
//! Why a class: the scene that draws the robot keeps a reference to the
//! world and to the runtime, so it must be destroyed first and the world
//! last. All three are private, the world is declared first (so destroyed
//! last), and the class moves but is not assigned (an assignment would
//! destroy the old world before the old robot).
//!
//! @code
//! using namespace robotik::literals;
//! // A walking robot: a free base, a floor, MuJoCo with its defaults.
//! auto legs = robotik::StandaloneRobot::open(
//!     "legs.urdf",
//!     { .physics = robotik::MujocoOptions{ .floating_base = true,
//!                                          .floor = true } });
//! // An arm without physics: the joints move when the code places them.
//! auto arm = robotik::StandaloneRobot::open("robotik.robots.generic.arm6.robot_6axis",
//!                                           { .physics = std::nullopt });
//! // Another backend: a driver of real motors, a kinematic model.
//! auto real = robotik::StandaloneRobot::open(
//!     "robotik.robots.generic.arm6.robot_6axis",
//!     { .backend = [](std::filesystem::path const&, robotik::ToolMount const&)
//!       { return std::make_unique<MyDriver>("/dev/ttyUSB0"); } });
//! @endcode
// ****************************************************************************
class StandaloneRobot final: private compages::NotCopiable
{
public:

    // ************************************************************************
    //! How @ref open builds the robot. Every field has a default: an
    //! empty setup gives a bolted robot, without tool, simulated by MuJoCo.
    // ************************************************************************
    struct Setup
    {
        //! Tool model file and mounting links. No tool is mounted by default,
        //! as for a hexapod or a mobile base.
        ToolMount tool{};
        //! Position held at the start and at each reset; the joints not
        //! named stay at zero.
        JointPosture home{};
        //! The MuJoCo physics (free base, floor, friction, time step...);
        //! @c std::nullopt for none: the joints then move only when the
        //! code places them (kinematics, tests of sensors).
        std::optional<MujocoOptions> physics = MujocoOptions{};
        //! Creates an alternative to MuJoCo, such as a motor driver or a
        //! simpler movement model. It receives the robot model file and tool
        //! settings. When provided, @ref physics is ignored. Empty by default.
        std::function<std::unique_ptr<RobotBackend>(
            std::filesystem::path const& p_urdf, ToolMount const& p_tool)>
            backend{};
    };

    // -------------------------------------------------------------------------
    //! Load a robot, mount its tool and connect its physics or driver. Send
    //! commands that hold its home position.
    //! @param p_model URDF file, or a model name of an asset pack
    //!   (@c robotik.robots.generic.arm6.robot_6axis, see @ref AssetResolver).
    //! @param p_setup Tool, home position and physics.
    //! @return The robot, or why it could not be loaded.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<StandaloneRobot>
    open(std::string const& p_model, Setup const& p_setup);

    // -------------------------------------------------------------------------
    //! @copydoc open(std::string const&, Setup const&)
    //! With the default @ref Setup: a bolted robot, no tool, MuJoCo.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<StandaloneRobot>
    open(std::string const& p_model);

    // -------------------------------------------------------------------------
    //! One control period: the physics moves the joints, then the sensors
    //! read (see @ref RobotRuntime::step).
    //! @param p_dt Duration of the step.
    //! @return What happened: a lost link or a bad period is said here, not
    //!   thrown (see @ref RobotRuntime::StepStatus).
    // -------------------------------------------------------------------------
    RobotRuntime::StepStatus step(Seconds p_dt)
    {
        RobotRuntime::StepStatus const status = m_scene->step(p_dt);
        m_feed->step(m_runtime->getTime());
        return status;
    }

    // -------------------------------------------------------------------------
    //! Steps for a time: the motors reach the targets already given.
    //! @code
    //! joints.moveTo(joint, 0.3_rad);
    //! arm.run(4.0_s);
    //! @endcode
    //! @param p_duration Simulated time to pass.
    //! @param p_dt Duration of each step.
    //! @return @c OK, or the first other answer of @ref step, which ends the
    //!   run.
    // -------------------------------------------------------------------------
    RobotRuntime::StepStatus run(Seconds p_duration,
                                 Seconds p_dt = Seconds(0.01))
    {
        for (std::size_t left = countSteps(p_duration, p_dt); left > 0U; --left)
        {
            if (auto const status = step(p_dt);
                status != RobotRuntime::StepStatus::OK)
            {
                return status;
            }
        }
        return RobotRuntime::StepStatus::OK;
    }

    StandaloneRobot(StandaloneRobot&&) = default;
    StandaloneRobot& operator=(StandaloneRobot&&) = delete;
    ~StandaloneRobot();

    // -------------------------------------------------------------------------
    //! @return The robot as its skills see it: joints, read-only sensors,
    //!   actuators, kinematics.
    // -------------------------------------------------------------------------
    [[nodiscard]] Robot& robot()
    {
        return m_runtime->robot();
    }

    // -------------------------------------------------------------------------
    //! @copydoc robot()
    // -------------------------------------------------------------------------
    [[nodiscard]] Robot const& robot() const
    {
        return m_runtime->robot();
    }

    // -------------------------------------------------------------------------
    //! Use @ref step on the standalone robot to update the scene too.
    //! @return What runs the robot: @c reset, the devices to add,
    //!   the truth (see @ref RobotRuntime).
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime& runtime()
    {
        return *m_runtime;
    }

    // -------------------------------------------------------------------------
    //! @copydoc runtime()
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime const& runtime() const
    {
        return *m_runtime;
    }

    // -------------------------------------------------------------------------
    //! @return The ECS world of the robot (its drawn links).
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::world::World& getWorld()
    {
        return *m_world;
    }

    // -------------------------------------------------------------------------
    //! @return The entities that draw the robot (links, root, sensors).
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotScene& getScene()
    {
        return *m_scene;
    }

    // -------------------------------------------------------------------------
    //! @return What a 3D view attaches to (@c RenderedScene::attach): the
    //!   world and each @ref step. A robot alone has no camera pictures.
    // -------------------------------------------------------------------------
    [[nodiscard]] SceneFeed& getFeed()
    {
        return *m_feed;
    }

private:

    StandaloneRobot();

    //! ECS world holding the robot entities; declared first, destroyed last.
    std::unique_ptr<compages::world::World> m_world;
    //! The robot.
    std::unique_ptr<RobotRuntime> m_runtime;
    //! Its entities in the world.
    std::unique_ptr<RobotScene> m_scene;
    //! Destroyed first: the views let go of the world.
    std::unique_ptr<SceneFeed> m_feed;
};

} // namespace robotik
