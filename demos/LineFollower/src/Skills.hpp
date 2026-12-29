// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "Base.hpp"
#include "Track.hpp"

#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"
#include "RobotIK/Autonomy/Perception/Localization.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/Mobility/WheelOdometry.hpp"

#include <cstdint>

// Estimate the robot position from wheel movement. The real wheels differ from
// the sizes of the robot file (a calibration error that the robot does not
// know), so the estimate drifts. AprilTag markers correct this estimate. After the first
// position is known, ignore a marker reading that is too far away. Several such
// readings in a row mean the estimate is probably wrong; use them to find the
// position again.
struct Navigation
{
    explicit Navigation(Track const& p_track) : track(p_track) {}

    Track const& track;
    //! Where the robot thinks it is: the wheels, then the tags.
    robotik::WheelOdometry wheels;
    std::uint32_t fixes = 0;
    std::uint32_t rejected = 0;
    std::uint32_t streak = 0;
    robotik::Seconds last_fix{ -1.0 };

    // @return False when the fix is rejected.
    bool fix(robotik::Localization const& p_fix, robotik::Seconds p_stamp);
    // @param p_velocity What the wheel encoders say (MobileBase::getVelocity).
    void odometry(robotik::PlanarVelocity const& p_velocity,
                  robotik::Seconds p_dt);
    // Starts again from @p p_pose, before any fix.
    void restart(Pose2 const& p_pose);
    // @return The estimated pose on the floor.
    [[nodiscard]] Pose2 estimate() const
    {
        return toPose2(wheels.getPose());
    }
};

// The two wheels, commanded as a unicycle: a speed of the axle and a yaw rate.
struct Wheels
{
    robotik::MobileBase& base;

    void drive(robotik::LinearVelocity p_speed,
               robotik::AngularVelocity p_yaw_rate);
    void stop();
};

// Turns in place until an AprilTag gives a pose fix; after a full turn
// without one, moves ahead a little and tries again.
class LocalizeSkill final: public robotik::Skill
{
public:

    LocalizeSkill(Wheels p_wheels, Navigation& p_navigation)
        : m_wheels(p_wheels), m_navigation(p_navigation)
    {
    }

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    Wheels m_wheels;
    Navigation& m_navigation;
    std::uint32_t m_fixes = 0;
    double m_elapsed = 0.0;
    double m_phase = 0.0;
};

// Drives on the estimated pose to a point of the track a little ahead of the
// closest one, so that the line is in view and roughly aligned.
class ReachLineSkill final: public robotik::Skill
{
public:

    ReachLineSkill(Wheels p_wheels, Navigation& p_navigation)
        : m_wheels(p_wheels), m_navigation(p_navigation)
    {
    }

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    Wheels m_wheels;
    Navigation& m_navigation;
    Track::Point m_goal;
    bool m_started = false;
    double m_elapsed = 0.0;
};

// Pure pursuit on the line seen by the camera; succeeds after @p_laps laps of
// the track measured on the estimated pose, fails when the line stays out of
// sight (the behavior tree then reaches it again).
class FollowLineSkill final: public robotik::Skill
{
public:

    FollowLineSkill(Wheels p_wheels,
                    Navigation& p_navigation,
                    robotik::PerceptionPipeline const& p_perception,
                    double p_laps,
                    double p_speed)
        : m_wheels(p_wheels),
          m_navigation(p_navigation),
          m_perception(p_perception),
          m_laps(p_laps),
          m_speed(p_speed)
    {
    }

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

    [[nodiscard]] double progress() const
    {
        return m_progress;
    }

private:

    Wheels m_wheels;
    Navigation& m_navigation;
    robotik::PerceptionPipeline const& m_perception;
    double m_laps;
    double m_speed;
    double m_progress = 0.0;
    robotik::Length m_last_s{};
    double m_elapsed = 0.0;
    double m_turn = 0.0;
    robotik::Seconds m_seen{ -1.0 };
};
