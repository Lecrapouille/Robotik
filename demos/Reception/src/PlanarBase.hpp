// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PlanarBase.hpp
//! Test the escort protocol independently of a navigation stack.
//! @par Contract
//! The scenario author supplies clear segments in world XY. The base follows
//! them exactly, without yaw, path planning, obstacle avoidance or wheel slip.
//! Use MobileBase with a wheel model to test locomotion instead.
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Robot/Actuators.hpp"

#include <string>

namespace reception
{

// ****************************************************************************
//! A simulated mobile platform commanded in the world X/Y plane.
//! The scheduler reserves its resource. A fault clears its command.
//! @code
//! auto& base = runtime.addActuator<reception::PlanarBase>("navigation");
//! base.drive(robotik::LinearVelocity(0.2), robotik::LinearVelocity(0.0));
//! @endcode
// ****************************************************************************
class PlanarBase final: public robotik::Actuator
{
public:

    explicit PlanarBase(std::string p_name);
    void drive(robotik::LinearVelocity p_x, robotik::LinearVelocity p_y);
    void disable(robotik::Robot& p_robot) noexcept override;
    void stop();
    [[nodiscard]] robotik::Vector3mps const& velocity() const
    {
        return m_velocity;
    }

private:

    robotik::Vector3mps m_velocity = robotik::Vector3mps::ZERO;
};

// ****************************************************************************
//! Moves the base without dynamics and makes joint position commands exact.
//! Only accompaniment scenarios install this backend. The platform keeps its
//! orientation and height. Routes must avoid obstacles; contacts are not modeled.
//! @code
//! runtime.connect(std::make_unique<reception::PlanarBackend>(base));
//! @endcode
// ****************************************************************************
class PlanarBackend final: public robotik::RobotBackend
{
public:

    explicit PlanarBackend(PlanarBase& p_base);
    void attach(robotik::RobotIo& p_robot) override;
    void reset(robotik::RobotIo& p_robot) override;
    void write(robotik::RobotIo& p_robot, robotik::Seconds p_dt) noexcept override;
    [[nodiscard]] bool isSimulated() const noexcept override
    {
        return true;
    }
    void read(robotik::RobotIo& /*p_robot*/) noexcept override
    {
        // Measured in write: the model moves the robot there.
    }

private:

    PlanarBase& m_base;
};

} // namespace reception
