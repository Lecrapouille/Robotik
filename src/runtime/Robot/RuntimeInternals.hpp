// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2027 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RuntimeInternals.hpp
//! The parts of a step of a robot, and what a simulation writes in it, for the
//! libraries and the tests.
//!
//! A program calls @c RobotRuntime::step or @c RoboticCell::step. The drawn
//! world of a simulation must act between the measures and the sensors, and a
//! test must cut a link between two parts. Nobody else needs them.
//!
//! @par Contract
//! For the libraries and the tests only. Each function calls the private method
//! of the same name: read its comment in RobotRuntime.hpp.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/RobotRuntime.hpp"

namespace robotik
{

// ****************************************************************************
//! The door to the private part of @ref RobotRuntime.
// ****************************************************************************
struct RuntimeInternals
{
    //! All the step but the sensors.
    static RobotRuntime::StepStatus move(RobotRuntime& p_robot, Seconds p_dt)
    {
        return p_robot.move(p_dt);
    }

    //! Failed devices go to their safe state.
    static void secure(RobotRuntime& p_robot)
    {
        p_robot.secure();
    }

    //! Sends the commands.
    static void write(RobotRuntime& p_robot, Seconds p_dt)
    {
        p_robot.write(p_dt);
    }

    //! Takes the measures and the health.
    static void read(RobotRuntime& p_robot, Seconds p_dt)
    {
        p_robot.read(p_dt);
    }

    //! Writes what the encoder of a joint reads.
    template <class Position>
    static void measureJoint(RobotRuntime& p_robot,
                             JointHandle<Position> p_joint,
                             Position p_position,
                             VelocityOf<Position> p_velocity)
    {
        p_robot.measureJoint(p_joint, p_position, p_velocity);
    }

    //! Writes what the vacuum sensor of a cup reads.
    static void measureHolding(RobotRuntime& p_robot,
                               VacuumGripper& p_gripper,
                               bool p_holding)
    {
        p_robot.measureHolding(p_gripper, p_holding);
    }

    //! The tool on the robot, to draw it.
    static ToolMount const& toolMount(RobotRuntime const& p_robot)
    {
        return p_robot.toolMount();
    }

    //! Reads the sensors.
    static void sense(RobotRuntime& p_robot)
    {
        p_robot.sense();
    }
};

} // namespace robotik
