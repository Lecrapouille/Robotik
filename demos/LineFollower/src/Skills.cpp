// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Skills.hpp"

#include "RobotIK/Autonomy/RobotContext.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#define LOCALIZE_YAW_RATE 0.6
#define LOCALIZE_TIMEOUT_S 40.0
#define LOCALIZE_SPEED 0.2
#define LOCALIZE_ADVANCE_S 2.5
#define NAVIGATION_GATE_M 0.30
#define NAVIGATION_RELOCALIZE 5U
#define REACH_LOOKAHEAD_M 0.45
#define REACH_SPEED 0.25
#define REACH_GAIN 2.0
#define REACH_TOLERANCE_M 0.08
#define REACH_TIMEOUT_S 20.0
#define FOLLOW_MAX_YAW_RATE 2.5
#define FOLLOW_LOST_S 0.3
#define FOLLOW_SEARCH_YAW_RATE 0.8
#define FOLLOW_GIVE_UP_S 4.0

// -----------------------------------------------------------------------------
bool Navigation::fix(robotik::Localization const& p_fix,
                     robotik::Seconds p_stamp)
{
    if (fixes > 0U &&
        std::hypot(p_fix.pose.position.x - estimate.x.value(),
                   p_fix.pose.position.y - estimate.y.value()) >
            NAVIGATION_GATE_M &&
        ++streak < NAVIGATION_RELOCALIZE)
    {
        ++rejected;
        return false;
    }
    streak = 0;
    estimate = { robotik::Length(p_fix.pose.position.x),
                 robotik::Length(p_fix.pose.position.y),
                 robotik::yaw(p_fix.pose.rotation) };
    ++fixes;
    last_fix = p_stamp;
    return true;
}

// -----------------------------------------------------------------------------
void Navigation::odometry(robotik::AngularVelocity p_left,
                          robotik::AngularVelocity p_right,
                          robotik::Seconds p_dt)
{
    robotik::LinearVelocity speed{};
    robotik::AngularVelocity yaw_rate{};
    model.twist(robotik::AngularVelocity(p_left),
                robotik::AngularVelocity(p_right),
                speed,
                yaw_rate);
    estimate =
        model.integrate(estimate, speed, yaw_rate, robotik::Seconds(p_dt));
}

// -----------------------------------------------------------------------------
void Wheels::drive(robotik::LinearVelocity p_speed,
                   robotik::AngularVelocity p_yaw_rate)
{
    robotik::AngularVelocity left_speed{};
    robotik::AngularVelocity right_speed{};
    model.wheels(robotik::LinearVelocity(p_speed),
                 robotik::AngularVelocity(p_yaw_rate),
                 left_speed,
                 right_speed);
    left.spin(robotik::AngularVelocity(left_speed));
    right.spin(robotik::AngularVelocity(right_speed));
}

// -----------------------------------------------------------------------------
void Wheels::stop()
{
    left.stop();
    right.stop();
}

// -----------------------------------------------------------------------------
void LocalizeSkill::reset()
{
    m_fixes = m_navigation.fixes;
    m_elapsed = 0.0;
    m_phase = 0.0;
}

// -----------------------------------------------------------------------------
robotik::Status LocalizeSkill::tick(robotik::RobotContext& /*p_context*/,
                                    robotik::Seconds p_dt)
{
    if (m_navigation.fixes > m_fixes)
    {
        m_wheels.stop();
        return robotik::Status::SUCCESS;
    }
    m_elapsed += p_dt.value();
    if (m_elapsed > LOCALIZE_TIMEOUT_S)
    {
        m_wheels.stop();
        return fail("not_localized",
                    "no position estimate after " +
                        std::to_string(static_cast<int>(LOCALIZE_TIMEOUT_S)) +
                        " s");
    }
    // A full turn, then a short straight run.
    double const turn = 2.0 * std::numbers::pi / LOCALIZE_YAW_RATE;
    m_phase += p_dt.value();
    if (m_phase > turn + LOCALIZE_ADVANCE_S)
    {
        m_phase = 0.0;
    }
    if (m_phase < turn)
    {
        m_wheels.drive(robotik::LinearVelocity(0.0),
                       robotik::AngularVelocity(LOCALIZE_YAW_RATE));
    }
    else
    {
        m_wheels.drive(robotik::LinearVelocity(LOCALIZE_SPEED),
                       robotik::AngularVelocity(0.0));
    }
    return robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
void LocalizeSkill::cancel(robotik::RobotContext& /*p_context*/)
{
    m_wheels.stop();
}

// -----------------------------------------------------------------------------
void ReachLineSkill::reset()
{
    m_started = false;
    m_elapsed = 0.0;
}

// -----------------------------------------------------------------------------
robotik::Status ReachLineSkill::tick(robotik::RobotContext& /*p_context*/,
                                     robotik::Seconds p_dt)
{
    Pose2 const& pose = m_navigation.estimate;
    if (!m_started)
    {
        m_started = true;
        Track const& track = m_navigation.track;
        m_goal = track.at(
            robotik::Length(track
                                .closest(robotik::Length(pose.x.value()),
                                         robotik::Length(pose.y.value()))
                                .s +
                            robotik::Length(REACH_LOOKAHEAD_M)));
    }
    m_elapsed += p_dt.value();
    if (m_elapsed > REACH_TIMEOUT_S)
    {
        m_wheels.stop();
        return fail("timeout",
                    "the line is not reached after " +
                        std::to_string(static_cast<int>(REACH_TIMEOUT_S)) +
                        " s");
    }
    double const dx = m_goal.x.value() - pose.x.value();
    double const dy = m_goal.y.value() - pose.y.value();
    double const distance = std::hypot(dx, dy);
    if (distance < REACH_TOLERANCE_M)
    {
        m_wheels.stop();
        return robotik::Status::SUCCESS;
    }
    double const bearing = std::remainder(std::atan2(dy, dx) - pose.yaw.value(),
                                          2.0 * std::numbers::pi);
    m_wheels.drive(
        robotik::LinearVelocity(REACH_SPEED * std::max(std::cos(bearing), 0.0)),
        robotik::AngularVelocity(REACH_GAIN * bearing));
    return robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
void ReachLineSkill::cancel(robotik::RobotContext& /*p_context*/)
{
    m_wheels.stop();
}

// -----------------------------------------------------------------------------
void FollowLineSkill::reset()
{
    Pose2 const& pose = m_navigation.estimate;
    m_last_s = m_navigation.track
                   .closest(robotik::Length(pose.x.value()),
                            robotik::Length(pose.y.value()))
                   .s.value();
    m_progress = 0.0;
    m_elapsed = 0.0;
    m_turn = 0.0;
    m_seen = robotik::Seconds(-1.0);
}

// -----------------------------------------------------------------------------
robotik::Status FollowLineSkill::tick(robotik::RobotContext& p_context,
                                      robotik::Seconds p_dt)
{
    Track const& track = m_navigation.track;
    Pose2 const& pose = m_navigation.estimate;
    double const s = track
                         .closest(robotik::Length(pose.x.value()),
                                  robotik::Length(pose.y.value()))
                         .s.value();
    m_progress +=
        track.advance(robotik::Length(m_last_s), robotik::Length(s)).value();
    m_last_s = s;
    if (m_progress >= m_laps * track.getPerimeter().value())
    {
        m_wheels.stop();
        return robotik::Status::SUCCESS;
    }
    m_elapsed += p_dt.value();
    if (m_elapsed > 3.0 * m_laps * track.getPerimeter().value() / m_speed)
    {
        m_wheels.stop();
        return fail("timeout", "the laps take three times too long");
    }

    // Lift the line centroid onto the floor, in the base frame.
    robotik::Detections const& detections = m_perception.detections();
    robotik::Detection const* line = robotik::findDetection(detections, "line");
    if (line != nullptr && detections.stamp > m_seen)
    {
        m_seen = detections.stamp;
        robotik::Vector3 const ray =
            detections.camera.rotation *
            detections.intrinsics.getRay(line->center[0], line->center[1]);
        double const floor = -m_wheels.model.height.value();
        if (ray.z < -1e-6)
        {
            double const t = (floor - detections.camera.position.z) / ray.z;
            double const x = detections.camera.position.x + t * ray.x -
                             m_wheels.model.axle.value();
            double const y = detections.camera.position.y + t * ray.y;
            m_turn = 2.0 * y / (x * x + y * y);
        }
    }
    double const age =
        m_seen.value() < 0.0 ? m_elapsed : (p_context.time - m_seen).value();
    if (age > FOLLOW_GIVE_UP_S)
    {
        m_wheels.stop();
        return fail("line_lost",
                    "the line is not seen for " +
                        std::to_string(static_cast<int>(FOLLOW_GIVE_UP_S)) +
                        " s");
    }
    if (m_seen.value() < 0.0 || age > FOLLOW_LOST_S)
    {
        m_wheels.drive(robotik::LinearVelocity(0.0),
                       robotik::AngularVelocity(m_turn >= 0.0
                                                    ? FOLLOW_SEARCH_YAW_RATE
                                                    : -FOLLOW_SEARCH_YAW_RATE));
        return robotik::Status::RUNNING;
    }
    m_wheels.drive(robotik::LinearVelocity(m_speed),
                   robotik::AngularVelocity(std::clamp(m_speed * m_turn,
                                                       -FOLLOW_MAX_YAW_RATE,
                                                       FOLLOW_MAX_YAW_RATE)));
    return robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
void FollowLineSkill::cancel(robotik::RobotContext& /*p_context*/)
{
    m_wheels.stop();
}
