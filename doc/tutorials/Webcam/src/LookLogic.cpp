// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "LookLogic.hpp"

#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

//! Default of the parameter lost_after: a face not seen for this long is
//! lost, the arm goes back home.
static constexpr robotik::Seconds LOST_AFTER{ 1.0 };
//! Default of the parameter smoothing: time constant of the smoothing of the
//! targets; the detector jitters by a few pixels from one image to the next.
static constexpr robotik::Seconds SMOOTHING{ 0.3 };

// -----------------------------------------------------------------------------
void LookLogic::setup(robotik::SimulatedMission& p_mission,
                      robotik::SceneView* p_view)
{
    WatchLogic::setup(p_mission, p_view);
    robotik::ConfigNode const& parameters = p_mission.getParameters();
    m_lost_after =
        robotik::require(parameters.quantity("lost_after", LOST_AFTER));
    m_smoothing = robotik::require(parameters.quantity("smoothing", SMOOTHING));
}

// -----------------------------------------------------------------------------
void LookLogic::reset(robotik::SimulatedMission& p_mission,
                      robotik::Seed p_seed)
{
    WatchLogic::reset(p_mission, p_seed);
    robotik::JointSet const& joints = p_mission.cell().robot().getJoints();
    m_yaw = joints.requireRevolute("joint1");
    m_pitch = joints.requireRevolute("joint5");
    m_shoulder = joints.requireRevolute("joint2");
    m_elbow = joints.requireRevolute("joint3");
    m_yaw_home = joints.getHome(m_yaw);
    m_pitch_home = joints.getHome(m_pitch);
    m_pitch_limits = joints.getLimits(m_pitch);
    m_yaw_target = m_yaw_home;
    m_pitch_target = m_pitch_home;
}

// -----------------------------------------------------------------------------
void LookLogic::act(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    robotik::Robot& robot = p_context.robot;
    robotik::JointSet& joints = robot.getJoints();
    robotik::Radians yaw = joints.getHome(m_yaw);
    robotik::Radians pitch = joints.getHome(m_pitch);

    if (robotik::WorldObject const* face = p_context.beliefs.find("face");
        face != nullptr && robotik::observed(*face) &&
        p_context.time - face->seen < m_lost_after)
    {
        // The face in the base frame of the robot, seen from the tool.
        robotik::Vector3 const at = robotik::toBase(p_context, face->position);
        robotik::Vector3 const tool =
            robot.requireFramePose(robot.getTool()).position;
        yaw = robotik::Radians(std::atan2(at.y, at.x));
        double const ahead = std::hypot(at.x - tool.x, at.y - tool.y);
        // joint2, joint3 and joint5 turn about the same axis (y): the tool
        // (z of the flange) points at an angle q2 + q3 + q5 from up, so
        // forward is pi/2 and a face above the tool by an angle e asks for
        // q5 = pi/2 - e - q2 - q3. joint4 stays at home (0).
        double const elevation =
            std::atan2(at.z - tool.z, std::max(ahead, 0.1));
        double const arm =
            (joints.getPosition(m_shoulder) + joints.getPosition(m_elbow))
                .value();
        pitch = robotik::Radians(
            std::clamp(std::numbers::pi / 2.0 - elevation - arm,
                       m_pitch_limits.lower.value(),
                       m_pitch_limits.upper.value()));
    }

    // First-order smoothing toward the target, then the joint controllers.
    double const alpha = std::clamp((p_dt / m_smoothing).value(), 0.0, 1.0);
    m_yaw_target = m_yaw_target + (yaw - m_yaw_target) * alpha;
    m_pitch_target = m_pitch_target + (pitch - m_pitch_target) * alpha;
    joints.moveTo(m_yaw, m_yaw_target);
    joints.moveTo(m_pitch, m_pitch_target);
}

// -----------------------------------------------------------------------------
void LookLogic::measure(robotik::SimulatedMission const& p_mission,
                        robotik::Metrics& p_metrics) const
{
    WatchLogic::measure(p_mission, p_metrics);
    // Where the arm looks, from its home pose (rad): left is positive.
    p_metrics.set("webcam.yaw", (m_yaw_target - m_yaw_home).value());
    p_metrics.set("webcam.pitch", (m_pitch_target - m_pitch_home).value());
}
