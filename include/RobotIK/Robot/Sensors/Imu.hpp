// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Imu.hpp
//! Describes a sensor that measures movement and tilt. This sensor is called an
//! inertial measurement unit, or IMU.
//!
//! Drones, legged robots and phones use one to keep their balance. In
//! simulation the true motion of the link is measured, then the noise model
//! spoils it.
//!
//! @par Contract
//! - Promises: the reading is in the IMU frame; the first two samples of an
//!   episode have no velocity or acceleration yet (finite differences).
//! - Expects: the parent link exists in the robot.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Hal/Measurements.hpp"
#include "RobotIK/Robot/LinkRef.hpp"
#include "RobotIK/Robot/Sensors/Noise.hpp"
#include "RobotIK/Robot/Sensors/Sensor.hpp"


#include <string>

namespace robotik
{

// ****************************************************************************
//! Where the IMU is and how noisy it is.
//!
//! @code
//! robotik::ImuDesc config;
//! config.parent = "torso";
//! config.frequency = 200.0;
//! config.gyroscope.sigma = 0.002; // rad/s
//! @endcode
// ****************************************************************************
struct ImuDesc
{
    //! Link carrying the IMU; empty for the robot base.
    std::string parent;
    //! Sensor frame in the parent link frame.
    Pose mount;
    //! Sampling rate in Hz.
    Frequency frequency{ 100.0 };
    //! Delay between a capture and its delivery.
    Seconds latency{ 0.0 };
    //! Specific force channels (SI: m/s^2).
    NoiseModel<LinearAcceleration> accelerometer;
    //! Angular velocity channels (SI: rad/s).
    NoiseModel<AngularVelocity> gyroscope;
};

// ****************************************************************************
//! An IMU: the acceleration felt, the turn rate and the tilt of a link, for
//! a robot that keeps its balance (a drone, legs).
//!
//! How: in simulation it reads the motion of its frame in the world (true
//! base, then link, then mount), so it works with any backend that measures
//! the base. The speed and the acceleration are differences of the last
//! poses (finite differences), as a real IMU sums over its period. The first
//! sample after a reset reads the robot at rest.
//!
//! @code
//! auto& imu = runtime.addSensor<robotik::Imu>(
//!     "imu", robotik::ImuDesc{ .parent = "base_link" });
//! double const heading = imu.getReading().orientation.yaw().value();
//! @endcode
// ****************************************************************************
class Imu final: public Sensor
{
public:

    // -------------------------------------------------------------------------
    //! @param p_name Sensor name, also its resource name.
    //! @param p_config Mount, rate, latency and noise.
    // -------------------------------------------------------------------------
    Imu(std::string p_name, ImuDesc p_config = {});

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
    //! @return Last delivered reading. Check @c valid before use.
    // -------------------------------------------------------------------------
    [[nodiscard]] ImuReading const& getReading() const
    {
        return m_readings.getCurrent();
    }

    // -------------------------------------------------------------------------
    //! @return The configuration given at construction (mount, rate,
    //!   latency, noise).
    // -------------------------------------------------------------------------
    [[nodiscard]] ImuDesc const& getConfig() const
    {
        return m_config;
    }

    // -------------------------------------------------------------------------
    //! Finds the link of the sensor once (see @c Sensor::prepare).
    // -------------------------------------------------------------------------
    void prepare(RobotRuntime const& p_robot) override;

protected:

    //! Measures the motion of the IMU frame and adds the noise.
    bool sample(RobotRuntime const& p_robot, Seconds p_now) override;
    //! Forgets the previous poses (the next sample reads the robot at rest).
    void restart() override;
    //! Publishes the readings whose latency has elapsed.
    void deliver(Seconds p_now) override;

private:

    //! Configuration given at construction.
    ImuDesc m_config;
    //! Readings waiting for their latency, and the current one.
    LatencyBuffer<ImuReading> m_readings;
    //! Link carrying the sensor, found at the first sample of an episode.
    LinkRef m_link;
    //! True once @ref m_link is found.
    bool m_resolved = false;
    //! Noise generator.
    Random m_random;
    //! World pose of the IMU frame at the previous sample.
    Pose m_previous_pose;
    //! Linear velocity at the previous sample (m/s).
    Vector3 m_previous_velocity = Vector3::ZERO;
    //! Time of the previous sample.
    Seconds m_previous_stamp{};
    //! Number of previous samples known (0, 1 or 2): the finite differences
    //! need two.
    int m_history = 0;
};

} // namespace robotik
