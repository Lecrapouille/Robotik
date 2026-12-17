// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Measurements.hpp
//! Describes what the robot measures, with units and the time of each reading.
//!
//! These plain structs are what sensors produce and what backends report. Every
//! sensor reading starts with a @ref robotik::Measurement header: when it was
//! captured, in which frame its data are expressed, its rank and whether it is
//! valid. In the simulator, the scene of the robot (RobotScene) also sets the
//! last reading on the entity of the sensor link, as an ECS component, so a
//! viewer or a logger can query the world without knowing the sensors:
//! @code
//! world.each<robotik::ImuReading>([](auto p_link, auto const& p_imu) { ... });
//! @endcode
//!
//! @par Contract
//! - Promises: SI units; every reading carries its time, its frame and a
//!   @c valid flag.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Header shared by every sensor reading.
//!
//! Always check @ref valid first: a failed sensor keeps its last values.
//!
//! @code
//! robotik::ImuReading const& r = imu.getReading();
//! if (r.valid && r.stamp > last_used)
//!     use(r);
//! @endcode
// ****************************************************************************
struct Measurement
{
    //! Capture time on the robot clock. With latency, the reading is
    //! delivered later but keeps this stamp.
    Seconds stamp{};
    //! Frame the data are expressed in: the sensor frame, named after the
    //! sensor, unless the reading says otherwise.
    std::string frame;
    //! Samples captured since the last reset, this one included.
    std::uint64_t sequence = 0;
    //! False before the first sample and while the sensor is unavailable.
    bool valid = false;
};

// ----------------------------------------------------------------------------
//! How old a reading is: a driver that stops sending leaves the last
//! reading in place, and only its age tells it.
//! @param p_reading A sensor reading.
//! @param p_now The robot clock now.
//! @return The time since the capture.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Seconds getAge(Measurement const& p_reading, Seconds p_now)
{
    return p_now - p_reading.stamp;
}

// ----------------------------------------------------------------------------
//! Tells whether a reading can still be used: valid, and captured less than
//! @p p_max_age ago. Each reader chooses its age: a balance loop wants a
//! few milliseconds, a map of the room accepts a second.
//! @code
//! if (robotik::isFresh(imu.getReading(), context.time(), 0.02_s))
//!     balance(imu.getReading());
//! @endcode
//! @param p_reading A sensor reading.
//! @param p_now The robot clock now.
//! @param p_max_age The oldest capture accepted.
//! @return True when the reading is valid and recent enough.
// ----------------------------------------------------------------------------
[[nodiscard]] inline bool
isFresh(Measurement const& p_reading, Seconds p_now, Seconds p_max_age)
{
    return p_reading.valid && getAge(p_reading, p_now) <= p_max_age;
}

// ****************************************************************************
//! Velocity of a frame.
//!
//! @code
//! robotik::Twist const& v = robot.getBase().twist;
//! robotik::LinearVelocity const speed = robotik::norm(v.linear);
//! @endcode
// ****************************************************************************
struct Twist
{
    //! Linear velocity.
    Vector3mps linear = Vector3mps::ZERO;
    //! Angular velocity.
    Vector3radps angular = Vector3radps::ZERO;
};

// ****************************************************************************
//! Force and torque applied at the origin of a frame.
//!
//! @code
//! robotik::Wrench const& w = ft.getReading().wrench;
//! bool const contact = robotik::norm(w.force) > robotik::Force(2.0);
//! @endcode
// ****************************************************************************
struct Wrench
{
    //! Force.
    Vector3N force = Vector3N::ZERO;
    //! Torque about the frame origin.
    Vector3Nm torque = Vector3Nm::ZERO;
};

// ****************************************************************************
//! Pose and velocity of the robot base in the world frame.
//!
//! Ground truth in simulation, identity for a robot bolted to the world. A
//! mobile robot does not know it: it estimates it (odometry, localization).
//!
//! @code
//! robotik::BaseState const& base = robot.getBase();
//! double const heading = robotik::yaw(base.pose.rotation).value();
//! @endcode
// ****************************************************************************
struct BaseState
{
    Pose pose;   //< Base frame in the world frame.
    Twist twist; //< Expressed in the world frame.
};

// ****************************************************************************
//! One inertial measurement, in the sensor frame.
//!
//! @code
//! robotik::ImuReading const& r = imu.getReading();
//! robotik::AngularVelocity const spin = r.angular_velocity.z; // sensor Z
//! @endcode
// ****************************************************************************
struct ImuReading: Measurement
{
    //! Specific force: acceleration minus gravity, so +9.81 along the up
    //! axis at rest (SI: m/s^2), in the sensor frame.
    Vector3mps2 acceleration = Vector3mps2::ZERO;
    //! Angular velocity, in the sensor frame.
    Vector3radps angular_velocity = Vector3radps::ZERO;
    //! Sensor frame in the world frame (fused attitude).
    Quaternion orientation;
};

// ****************************************************************************
//! One sweep of a planar range scanner.
//!
//! Beam @c i points at @c angle_min + @c i * @c increment.
//!
//! @code
//! robotik::RangeScanReading const& s = lidar.getReading();
//! for (std::size_t i = 0; i < s.ranges.size(); ++i)
//!     if (s.ranges[i] < Lengthf(0.3F))
//!         std::cout << "obstacle at " << (s.angle_min + double(i) *
//!         s.increment).value() << '\n';
//! @endcode
// ****************************************************************************
struct RangeScanReading: Measurement
{
    //! One distance per beam (SI: m); max_range when nothing was hit.
    std::vector<Lengthf> ranges;
    //! Angle of the first beam in the scan plane (XY of the sensor frame).
    Radians angle_min{};
    //! Angle between two beams.
    Radians increment{};
    //! Distance reported when a beam hits nothing.
    Length max_range{};
};

// ****************************************************************************
//! Wrench a link receives from its parent link.
//!
//! @code
//! double const fz = ft.getReading().wrench.force.z;
//! @endcode
// ****************************************************************************
struct ForceTorqueReading: Measurement
{
    //! In the frame of the measured link.
    Wrench wrench;
};

// ****************************************************************************
//! What a camera publishes on its link entity (no pixels).
//!
//! Enough for a viewer to draw the camera frustum; the image itself is in
//! the @ref CameraFrame of the camera.
// ****************************************************************************
struct CameraReading: Measurement
{
    //! Optical frame in the robot base frame.
    Pose pose;
    //! Image width in pixels.
    std::uint32_t width = 0;
    //! Image height in pixels.
    std::uint32_t height = 0;
};

} // namespace robotik
