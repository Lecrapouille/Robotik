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
//! Mobile robots use it to see walls and obstacles around them. The same
//! class runs in the simulator, where it computes the distances, and on a
//! robot, where a driver gives them (@ref robotik::SensorSource).
//!
//! @par Contract
//! - Promises: a beam that hits nothing reads the maximum range, without noise.
//! - Promises: after @c RobotRuntime::prepare, a scan allocates no memory:
//!   the reading has its beams from the start and the delayed readings turn
//!   in a ring (checked by @c make @c rt-witness).
//! - Expects: the scan plane is the XY plane of the mounted frame.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Hal/Measurements.hpp"
#include "RobotIK/Robot/LinkRef.hpp"
#include "RobotIK/Robot/Sensors/Noise.hpp"
#include "RobotIK/Robot/Sensors/TypedSensor.hpp"

#include <cstdint>
#include <functional>
#include <numbers>
#include <optional>
#include <string>
#include <utility>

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
//! adds the noise. On hardware its driver is a @ref SensorSource
//! (@ref setSource) that writes one distance per beam: the scan has its
//! beams from the start, so a scan allocates nothing.
//!
//! @code
//! auto& lidar = runtime.addSensor<robotik::RangeScanner>(
//!     "lidar", robotik::RangeScannerDesc{ .parent = "base_link" });
//! robotik::RangeScanReading const& reading = lidar.getReading();
//! Lengthf const front = reading.ranges[reading.ranges.size() / 2];
//! @endcode
// ****************************************************************************
class RangeScanner final: public TypedSensor<RangeScanReading>
{
public:

    // -------------------------------------------------------------------------
    //! Distance to the nearest object along one beam, among the objects that
    //! the physics engine does not know: from a world origin, along a unit
    //! direction, up to a maximum distance; empty when nothing is hit.
    using Raycast = std::function<
        std::optional<Length>(Vector3 const&, Vector3 const&, Length)>;

    // -------------------------------------------------------------------------
    //! @param p_name Sensor name, also its resource name.
    //! @param p_config Mount, beams, range, rate and noise.
    // -------------------------------------------------------------------------
    RangeScanner(std::string p_name, RangeScannerDesc p_config = {});

    // -------------------------------------------------------------------------
    //! Adds the objects of the 3D scene to the simulated scan.
    //!
    //! Why: some objects of a world have no body in the physics engine (a
    //! box without physics, the shapes of a kinematic simulation), so
    //! @ref PhysicsWorld::raycast cannot see them. The scene of the robot
    //! (@c RobotScene, simulation only) gives this query; the scan keeps
    //! the nearest of the two hits.
    //!
    //! When: only a simulation calls it; on hardware the beams come from
    //! the driver and the query is never called.
    //!
    //! Limits: the query is a @c std::function called once per beam in the
    //! step. Calling it does not allocate, but it is a hook of the
    //! simulation inside a sensor of librobotik-runtime (ROADMAP-TEMPS-REEL.md).
    //! Clear it with an empty function before destroying the objects it
    //! reads.
    // -------------------------------------------------------------------------
    void setObstacleQuery(Raycast p_query)
    {
        m_query = std::move(p_query);
    }

    // -------------------------------------------------------------------------
    //! Restarts the noise generator (a new run): the same seed gives the
    //! same noise.
    //! @param p_seed Seed of the noise.
    // -------------------------------------------------------------------------
    void setSeed(Seed p_seed) override
    {
        m_random = Random(p_seed);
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
    //! Finds the link of the sensor once and reserves its scans (see
    //! @c Sensor::prepare).
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> prepare(RobotRuntime const& p_robot) override;

protected:

    //! Casts every beam and adds the noise.
    bool simulate(RobotRuntime const& p_robot,
                  RangeScanReading& p_scan) noexcept override;
    //! One distance per beam, and the fixed fields of the fan.
    void shape(RangeScanReading& p_scan) const override;

private:

    //! Configuration given at construction.
    RangeScannerDesc m_config;
    //! Link carrying the sensor, found by @ref prepare.
    LinkRef m_link;
    //! Noise generator.
    Random m_random;
    Raycast m_query; //!< Optional geometry for simulated beams.
};

} // namespace robotik
