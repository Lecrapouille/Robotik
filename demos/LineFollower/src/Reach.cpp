// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Reach.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Common/Mobility/WheelLayout.hpp"
#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

using namespace robotik;

//! The tool is on the target closer than this (m) and turned less than
//! ANGLE_DONE (rad).
static constexpr double DISTANCE_DONE = 0.002;
static constexpr double ANGLE_DONE = 0.005;
//! Periods on the target before success.
static constexpr unsigned SETTLE = 50;

// -----------------------------------------------------------------------------
void ReachScenario::setup(SimulatedMission& p_mission)
{
    auto& cell = p_mission.cell();
    m_base = &cell.requireRuntime("base");
    m_arm = &cell.requireRuntime("arm");
    m_drive = &m_base->robot().requireActuator<MobileBase>("drive");
    Robot const& arm = m_arm->robot();
    Kinematics const& model = arm.getKinematics();
    m_tool = model.getFrameId(arm.getTool());
    m_tool_link = arm.requireLink(arm.getTool());
    JointSet const& joints = arm.getJoints();
    m_q_index.clear();
    m_v_index.clear();
    for (JointId id = 0; id < joints.countJoints(); ++id)
    {
        m_q_index.push_back(model.getQIndex(joints.getName(id)));
        m_v_index.push_back(model.getVIndex(joints.getName(id)));
    }
    std::span<double const> const now = model.getConfiguration();
    m_q.assign(now.begin(), now.end());
    ecs::Shape shape;
    shape.name = "reach_target";
    shape.size = { Length(0.03), Length(0.03), Length(0.03) };
    shape.color = { 0.96F, 0.47F, 0.1F };
    m_mark = cell.decorate(shape);
}

// -----------------------------------------------------------------------------
void ReachScenario::reset(SimulatedMission& p_mission, Seed)
{
    ConfigNode const& parameters = p_mission.getParameters();
    double const x = require(parameters.number("reach_x", 1.5));
    double const y = require(parameters.number("reach_y", 0.5));
    double const z = require(parameters.number("reach_z", 0.0));
    double const yaw_deg = require(parameters.number("reach_yaw_deg", 30.0));

    // Where the arm stands on the deck: fixed by the world (attach), read
    // once here from the placed robots.
    Pose const base = m_base->getTrueBase().pose;
    Pose const mount = base.inverse() * m_arm->getTrueBase().pose;
    bool const holonomic = m_drive->getLayout().isHolonomic();
    m_body.emplace(m_arm->robot().getKinematics(), m_tool, mount, holonomic);
    m_body->setLimits({ .linear = LinearVelocity(0.4),
                        .turn = AngularVelocity(0.8),
                        .joint = AngularVelocity(0.8) });

    // The target: the start pose of the tool, moved and turned.
    Pose const tool = m_arm->getTrueWorldPose(m_tool_link);
    double const angle = yaw_deg * std::numbers::pi / 180.0;
    m_target = Pose{ tool.position + Vector3(x, y, z),
                     Quaternion::rotation(Radians(angle), 0.0, 0.0, 1.0) *
                         tool.rotation };
    m_mark.position(static_cast<float>(m_target.position[0]),
                    static_cast<float>(m_target.position[1]),
                    static_cast<float>(m_target.position[2]));
    std::span<double const> const positions =
        m_arm->robot().getJoints().getPositions();
    m_reference.assign(positions.begin(), positions.end());
    m_base_start = base.position;
    m_base_travel = 0;
    m_settled = 0;
    m_distance = distance(tool, m_target).value();
    m_angle = 0;
}

// -----------------------------------------------------------------------------
void ReachScenario::act(RobotContext& p_context, Seconds p_dt)
{
    if (&p_context.robot != &m_base->robot() || !m_body)
    {
        return;
    }
    JointSet& joints = m_arm->robot().getJoints();
    std::span<double const> const positions = joints.getPositions();
    for (std::size_t id = 0; id < positions.size(); ++id)
    {
        if (m_q_index[id] >= 0)
        {
            m_q[static_cast<std::size_t>(m_q_index[id])] = positions[id];
        }
    }
    MobileManipulator::Command const command =
        m_body->track(m_target, p_context.robot.getBase().pose, m_q);
    m_drive->drive(command.base);
    // The joint speeds move a position reference: the stiff position loop
    // of the drives beats the dry friction of the joints, which a small
    // speed command of the soft speed loop would not move.
    for (std::size_t id = 0; id < positions.size(); ++id)
    {
        if (m_v_index[id] >= 0)
        {
            m_reference[id] +=
                command.joints[static_cast<std::size_t>(m_v_index[id])] *
                p_dt.value();
            joints.moveTo(static_cast<JointId>(id), m_reference[id]);
        }
    }
    bool const there = command.distance.value() < DISTANCE_DONE &&
                       command.angle.value() < ANGLE_DONE;
    m_settled = there ? m_settled + 1 : 0;
}

// -----------------------------------------------------------------------------
void ReachScenario::observe(SimulatedMission const&, Seconds)
{
    Pose const tool = m_arm->getTrueWorldPose(m_tool_link);
    m_distance = distance(tool, m_target).value();
    Quaternion error = m_target.rotation * tool.rotation.conjugate();
    m_angle = 2.0 * std::acos(std::min(1.0, std::abs(error[0])));
    m_base_travel = std::max(
        m_base_travel,
        distance(m_base->getTrueBase().pose.position, m_base_start).value());
}

// -----------------------------------------------------------------------------
void ReachScenario::measure(SimulatedMission const&, Metrics& p_metrics) const
{
    p_metrics.set("reach.distance", m_distance);
    p_metrics.set("reach.angle", m_angle);
    p_metrics.set("reach.base_travel", m_base_travel);
}

// -----------------------------------------------------------------------------
Status ReachScenario::status(RobotContext const&) const
{
    return m_settled >= SETTLE ? Status::SUCCESS : Status::RUNNING;
}
