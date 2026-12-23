// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Mobility/WheelLayout.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include <string>

// Planar pose of the robot base in the map.
struct Pose2
{
    robotik::Length x{ 0.0 };
    robotik::Length y{ 0.0 };
    robotik::Radians yaw{ 0.0 };
};

// Wheel layout of a differential drive robot.
struct DriveGeometry
{
    robotik::Length radius{ 0.1 };
    robotik::Length track{ 0.3 };
    // Axle midpoint along the base X axis (m).
    robotik::Length axle{ -0.15 };
    // Base frame origin above the floor (m).
    robotik::Length height{ 0.075 };
    // The model wheel axes point towards -Y. A positive joint speed therefore
    // drives backwards.
    double sign = -1.0;

    // Forward speed (m/s) and yaw rate (rad/s) of wheel speeds (rad/s).
    void twist(robotik::AngularVelocity p_left,
               robotik::AngularVelocity p_right,
               robotik::LinearVelocity& p_speed,
               robotik::AngularVelocity& p_yaw_rate) const;
    // Wheel speeds (rad/s) of a forward speed and a yaw rate.
    void wheels(robotik::LinearVelocity p_speed,
                robotik::AngularVelocity p_yaw_rate,
                robotik::AngularVelocity& p_left,
                robotik::AngularVelocity& p_right) const;
    // Base pose after @p_dt at constant twist (exact arc of the axle midpoint).
    [[nodiscard]] Pose2 integrate(Pose2 const& p_pose,
                                  robotik::LinearVelocity p_speed,
                                  robotik::AngularVelocity p_yaw_rate,
                                  robotik::Seconds p_dt) const;
    // The equations of these two wheels (robotik::WheelLayout). Built on
    // each call: the geometry changes with the calibration error. The
    // shared base actuator of the mobility roadmap (P2) will keep one.
    [[nodiscard]] robotik::WheelLayout layout() const;

private:

    // Side speed of the base origin for a yaw rate (the axle cannot slide).
    [[nodiscard]] robotik::LinearVelocity
    sideOf(robotik::AngularVelocity p_yaw_rate) const;
};

// Kinematic backend: wheels follow their velocity targets through a first
// order lag, the base rolls without slipping. Holds the ground truth pose.
class DiffDriveBackend final: public robotik::RobotBackend
{
public:

    DiffDriveBackend(std::string p_left,
                     std::string p_right,
                     DriveGeometry p_geometry = {});

    void attach(robotik::RobotIo& p_robot) override;
    void reset(robotik::RobotIo& p_robot) override;
    void write(robotik::RobotIo& p_robot,
               robotik::Seconds p_dt) noexcept override;
    void read(robotik::RobotIo& /*p_robot*/) noexcept override
    {
        // Measured in write: the model moves the robot there.
    }

    void start(Pose2 const& p_pose)
    {
        m_start = p_pose;
    }

    [[nodiscard]] Pose2 const& truth() const
    {
        return m_truth;
    }

    // Base frame in the map, at its height above the floor.
    [[nodiscard]] robotik::Pose pose() const;

    [[nodiscard]] DriveGeometry const& geometry() const
    {
        return m_geometry;
    }

private:

    std::string m_left_name;
    std::string m_right_name;
    DriveGeometry m_geometry;
    robotik::Revolute m_left;
    robotik::Revolute m_right;
    double m_speeds[2] = { 0.0, 0.0 };
    Pose2 m_start;
    Pose2 m_truth;
};
