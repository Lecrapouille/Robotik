// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ForceTorqueSensor.hpp
//! Measures the force and turning force on a robot part, such as a wrist or
//! ankle. The turning force is called torque.
//!
//! Skills use it to feel a contact: stop when the tool touches the table,
//! press with a given force.
//!
//! @par Contract
//! - Promises: no reading when the backend cannot measure the wrench (a
//!   kinematic backend).
//! - Expects: the link exists in the physics.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Hal/Measurements.hpp"
#include "RobotIK/Robot/Sensors/Noise.hpp"
#include "RobotIK/Robot/Sensors/Sensor.hpp"

#include "Compages/World/Entity.hpp"

#include <string>

namespace robotik
{

// ****************************************************************************
//! Which link is measured and how noisy the measure is.
//!
//! @code
//! robotik::ForceTorqueDesc config;
//! config.link = "wrist_link";
//! config.frequency = 1000.0;
//! config.force.sigma = 0.1; // N
//! @endcode
// ****************************************************************************
struct ForceTorqueDesc
{
    //! Link whose wrench from its parent link is measured.
    std::string link;
    //! Sampling rate in Hz.
    Frequency frequency{ 500.0 };
    //! Delay between a capture and its delivery.
    Seconds latency{ 0.0 };
    //! Force channels (SI: N).
    NoiseModel<Force> force;
    //! Torque channels (SI: N.m).
    NoiseModel<Torque> torque;
};

// ****************************************************************************
//! Measures the force and turning force a robot part receives from the part
//! supporting it. These readings let a gripper detect a table or a foot detect
//! the ground. The two values together are called a wrench.
//!
//! How: in simulation it reads the wrench from the physics
//! (@ref PhysicsWorld::wrench), then adds the noise. Without a physics (on
//! hardware, or a kinematic backend) the sensor takes no sample.
//!
//! @code
//! auto& ft =
//!     runtime.addSensor<robotik::ForceTorqueSensor>("wrist_ft", config);
//! // later, in a skill:
//! if (ft.getReading().valid && ft.getReading().wrench.force.z > 5.0)
//!     return robotik::Status::SUCCESS; // touched
//! @endcode
// ****************************************************************************
class ForceTorqueSensor final: public Sensor
{
public:

    // -------------------------------------------------------------------------
    //! @param p_name Sensor name, also its resource name.
    //! @param p_config Measured link, rate, latency and noise.
    // -------------------------------------------------------------------------
    ForceTorqueSensor(std::string p_name, ForceTorqueDesc p_config);

    // -------------------------------------------------------------------------
    //! Marks the current reading invalid: the resource of the sensor failed.
    // -------------------------------------------------------------------------
    void invalidate() override
    {
        m_readings.getCurrent().valid = false;
    }

    // -------------------------------------------------------------------------
    //! Restarts the noise generator (a new run): the same seed gives the
    //! same noise.
    //! @param p_seed Seed of the noise.
    // -------------------------------------------------------------------------
    void setSeed(Seed p_seed)
    {
        m_random = Random(p_seed);
    }

    // -------------------------------------------------------------------------
    //! @return Last delivered reading, in the frame of the measured link.
    //!   Check @c valid before use.
    // -------------------------------------------------------------------------
    [[nodiscard]] ForceTorqueReading const& getReading() const
    {
        return m_readings.getCurrent();
    }

    // -------------------------------------------------------------------------
    //! @return The configuration given at construction (mount, rate,
    //!   latency, noise).
    // -------------------------------------------------------------------------
    [[nodiscard]] ForceTorqueDesc const& getConfig() const
    {
        return m_config;
    }

protected:

    //! Reads the wrench from the backend and adds the noise.
    bool sample(RobotRuntime const& p_robot, Seconds p_now) override;
    //! Clears the readings waiting for their latency.
    void restart() override;
    //! Publishes the readings whose latency has elapsed.
    void deliver(Seconds p_now) override;

private:

    //! Configuration given at construction.
    ForceTorqueDesc m_config;
    //! Readings waiting for their latency, and the current one.
    LatencyBuffer<ForceTorqueReading> m_readings;
    //! Link entity the delivered reading is attached to, found at the first
    //! sample of an episode.
    compages::world::Entity m_holder;
    //! True once @ref m_holder is found.
    bool m_resolved = false;
    //! Noise generator.
    Random m_random;
};

} // namespace robotik
