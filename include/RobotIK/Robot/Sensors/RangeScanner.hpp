// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RangeScanner.hpp
//! Measures distances to obstacles around the robot with a set of light beams.
//! This sensor is called a lidar.
//!
//! Mobile robots use it to see walls and obstacles around them.
//!
//! @par Contract
//! - Promises: a beam that hits nothing reads the maximum range, without noise.
//! - Expects: the scan plane is the XY plane of the mounted frame.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Hal/Measurements.hpp"
#include "RobotIK/Robot/LinkRef.hpp"
#include "RobotIK/Robot/Sensors/Noise.hpp"
#include "RobotIK/Robot/Sensors/Sensor.hpp"


#include <cstdint>
#include <numbers>
#include <string>

namespace robotik
{

// ****************************************************************************
//! Where the scanner is and how it samples.
//!
//! @code
//! robotik::RangeScannerDesc config;
//! config.parent = "base_link";
//! config.beams = 360;
//! config.field_of_view = Radians(std::numbers::pi); // 180 deg in front
//! config.noise.sigma = 0.01;                        // 1 cm
//! @endcode
// ****************************************************************************
struct RangeScannerDesc
{
    //! Link carrying the scanner; empty for the robot base.
    std::string parent;
    //! Scan plane: the XY plane of this frame, in the parent link frame.
    Pose mount;
    //! Number of beams, spread evenly over the field of view.
    std::uint32_t beams = 180;
    //! Angular span, centered on +X.
    Radians field_of_view{ 2.0 * std::numbers::pi };
    //! Beams longer than this see nothing.
    Length max_range{ 10.0 };
    //! Scan rate in Hz.
    Frequency frequency{ 10.0 };
    //! Delay between a scan and its delivery.
    Seconds latency{ 0.0 };
    //! Range channel (SI: m), applied to hits only and saturated to
    //! [0, max_range].
    NoiseModel<Length> noise;
};

// ****************************************************************************
//! A planar lidar: it measures the distance to the first obstacle along
//! each beam of a fan, to see walls and obstacles around a mobile robot.
//!
//! How: in simulation it casts each beam in the physics
//! (@ref PhysicsWorld::raycast) and against the objects of the world, then
//! adds the noise.
//!
//! @code
//! auto& lidar = runtime.addSensor<robotik::RangeScanner>(
//!     "lidar", robotik::RangeScannerDesc{ .parent = "base_link" });
//! robotik::RangeScanReading const& reading = lidar.getReading();
//! Lengthf const front = reading.ranges[reading.ranges.size() / 2];
//! @endcode
// ****************************************************************************
class RangeScanner final: public Sensor
{
public:

    // -------------------------------------------------------------------------
    //! @param p_name Sensor name, also its resource name.
    //! @param p_config Mount, beams, range, rate and noise.
    // -------------------------------------------------------------------------
    RangeScanner(std::string p_name, RangeScannerDesc p_config = {});

    // -------------------------------------------------------------------------
    //! Marks the current scan invalid: the resource of the sensor failed.
    // -------------------------------------------------------------------------
    void invalidate() override
    {
        m_scans.getCurrent().valid = false;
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
    //! @return Last delivered scan. Check @c valid before use.
    // -------------------------------------------------------------------------
    [[nodiscard]] RangeScanReading const& getReading() const
    {
        return m_scans.getCurrent();
    }

    // -------------------------------------------------------------------------
    //! @return The configuration given at construction (mount, rate,
    //!   latency, noise).
    // -------------------------------------------------------------------------
    [[nodiscard]] RangeScannerDesc const& getConfig() const
    {
        return m_config;
    }

    // -------------------------------------------------------------------------
    //! Finds the link of the sensor once (see @c Sensor::prepare).
    // -------------------------------------------------------------------------
    void prepare(RobotRuntime const& p_robot) override;

protected:

    //! Casts every beam and adds the noise.
    bool sample(RobotRuntime const& p_robot, Seconds p_now) override;
    //! Clears the scans waiting for their latency.
    void restart() override;
    //! Publishes the scans whose latency has elapsed.
    void deliver(Seconds p_now) override;

private:

    //! Configuration given at construction.
    RangeScannerDesc m_config;
    //! Scans waiting for their latency, and the current one.
    LatencyBuffer<RangeScanReading> m_scans;
    //! Link carrying the sensor, found at the first sample of an episode.
    LinkRef m_link;
    //! True once @ref m_link is found.
    bool m_resolved = false;
    //! Noise generator.
    Random m_random;
};

} // namespace robotik
