// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "DuckScenario.hpp"
#include "DuckSkills.hpp"

#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

//! IMU of the policy: on the trunk, at the origin of trunk_base.
#define IMU_NAME "imu"
//! Link whose ground truth pose feeds the metrics.
#define TRUNK "trunk_base"
//! Skill priority, as the other plugins.
#define SKILL_PRIORITY 100
//! Largest host time simulated in one update (s): a slow frame does not pile
//! up a lag the simulation never catches up.
#define MAX_LAG_S 0.05
// -----------------------------------------------------------------------------
//! Reproduce the training physics before the simulator builds the world.
void DuckScenario::configurePhysics(robotik::SimulatedMission& p_mission,
                                    DuckContract const& p_contract)
{
    // A free base on a floor, no gravity compensation. The rotors are far
    // below the default floor, so the given inertia is kept as written. The
    // core builds the physics after setup, with the room of the world.
    robotik::MujocoOptions& options = p_mission.cell().physicsOptions();
    options.floating_base = true;
    options.floor = true;
    options.timestep = m_step;
    options.gravity_compensation = false;
    options.exact_inertia = true;
    for (std::size_t i = 0; i < p_contract.joints.size(); ++i)
    {
        options.armature.emplace(p_contract.joints[i], p_contract.armature[i]);
        options.damping.emplace(p_contract.joints[i], p_contract.damping[i]);
    }
}

// -----------------------------------------------------------------------------
//! Preserve the order of the policy outputs when resolving motor IDs.
static DuckBody bindBody(robotik::JointSet& p_joints, DuckContract const& p_contract)
{
    // Use the learned position targets directly, without another target speed
    // limit. MuJoCo supplies the joint resistance to speed. The position-loop
    // kd is zero here.
    DuckBody body{ {}, IMU_NAME };
    for (std::size_t i = 0; i < p_contract.joints.size(); ++i)
    {
        robotik::JointId const id = p_joints.require(p_contract.joints[i]);
        robotik::JointGains& gains = p_joints.getGains(id);
        gains.kp = p_contract.kp[i];
        gains.kd = p_contract.kd[i];
        gains.speed_ratio = std::numeric_limits<double>::infinity();
        gains.velocity_kp = p_contract.damping[i];
        body.joints.push_back(id);
    }

    return body;
}

// -----------------------------------------------------------------------------
//! Read typed speeds once for the three walking commands.
void DuckScenario::readCommands(robotik::ConfigNode const& p_parameters)
{
    m_command = { robotik::require(
                      p_parameters.quantity("vx", robotik::LinearVelocity(0.25))),
                  robotik::require(
                      p_parameters.quantity("vy", robotik::LinearVelocity(0.0))),
                  robotik::require(p_parameters.quantity(
                      "yaw_rate", robotik::AngularVelocity(0.0))) };
    m_forward = { robotik::require(p_parameters.quantity(
                      "forward_speed", robotik::LinearVelocity(0.25))),
                  robotik::LinearVelocity(0.0),
                  robotik::AngularVelocity(0.0) };
    m_turn = { robotik::LinearVelocity(0.0),
               robotik::LinearVelocity(0.0),
               robotik::require(p_parameters.quantity(
                   "turn_rate", robotik::AngularVelocity(0.8))) };
}

// ----------------------------------------------------------------------------
void DuckScenario::setup(robotik::SimulatedMission& p_mission)
{
    robotik::CellDesc const& cell = p_mission.cell().getDesc();
    m_base = robotik::onlyRobot(cell).id + "." + TRUNK;
    // The policy is beside the model in the pack, not beside its copy.
    std::filesystem::path const& folder = robotik::onlyRobot(cell).model_folder;
    DuckContract contract =
        DuckContract::load(folder / "walk.yaml");
    m_step = robotik::Seconds(contract.physics_step);

    configurePhysics(p_mission, contract);
    robotik::RobotRuntime& robot = p_mission.cell().runtime();

    auto& joints = robot.robot().getJoints();
    DuckBody body = bindBody(joints, contract);

    robotik::ConfigNode const& parameters = p_mission.getParameters();
    readHead(parameters);
    m_head_yaw = joints.require("head_yaw");
    readCommands(parameters);

    // Copy timing and posture before the policy takes ownership of the contract.
    robotik::Seconds const stand(
        robotik::require(parameters.number("stand_duration", 0.02)));
    robotik::Seconds const walk(
        robotik::require(parameters.number("walk_duration", 0.0)));
    robotik::Seconds const forward(
        robotik::require(parameters.number("forward_duration", 3.0)));
    robotik::Seconds const turn(
        robotik::require(parameters.number("turn_duration", 2.0)));
    robotik::Seconds const period(contract.physics_step * contract.decimation);
    std::vector<double> const posture = contract.default_angle;

    std::filesystem::path const model = folder / "walk.onnx";
    m_policy = std::make_unique<DuckPolicy>(model, std::move(contract));

    robotik::SkillSpec describe;
    describe.priority = SKILL_PRIORITY;
    describe.resources = { robot.getResources().require("body") };
    robotik::SkillScheduler& skills = p_mission.skills();
    describe.name = "Stand";
    skills.add<StandSkill>(describe, body, posture, stand);
    describe.name = "Walk";
    skills.add<WalkSkill>(
        describe, body, *m_policy, m_command, m_head, walk, period);
    addActivities(
        skills,
        describe,
        [this, body, period](robotik::PlanarVelocity const& p_command)
        {
            return std::make_unique<WalkSkill>(
                body, *m_policy, p_command, m_head, robotik::Seconds{}, period);
        });
    describe.name = "Forward";
    skills.add<WalkSkill>(
        describe, body, *m_policy, m_forward, m_head, forward, period);
    describe.name = "TurnLeft";
    skills.add<WalkSkill>(
        describe, body, *m_policy, m_turn, m_head, turn, period);
}

// ----------------------------------------------------------------------------
void DuckScenario::reset(robotik::SimulatedMission& p_mission,
                      robotik::Seed /*p_seed*/)
{
    m_policy->reset();
    m_lag = 0.0;
    robotik::Pose const base = p_mission.cell().requirePose(m_base);
    m_height = base.position.z;
    m_height_min = base.position.z;
    m_distance = 0.0;
    m_last_x = base.position.x;
    m_last_y = base.position.y;
    m_start_x = base.position.x;
    m_start_y = base.position.y;
    restartSpeeds(p_mission.cell().time(), base);
}

// ----------------------------------------------------------------------------
void DuckScenario::observe(robotik::SimulatedMission const& p_mission,
                        robotik::Seconds /*p_dt*/)
{
    robotik::Pose const base = p_mission.cell().requirePose(m_base);
    m_height = base.position.z;
    m_height_min = std::min(m_height_min, base.position.z);
    double const x = base.position.x;
    double const y = base.position.y;
    m_distance += std::hypot(x - m_last_x, y - m_last_y);
    m_last_x = x;
    m_last_y = y;
    sampleSpeeds(p_mission.cell().time(), base);
    m_head_yaw_now =
        p_mission.cell().robot().getJoints().getPosition(m_head_yaw);
}

// ----------------------------------------------------------------------------
void DuckScenario::measure(robotik::SimulatedMission const& /*p_mission*/,
                        robotik::Metrics& p_metrics) const
{
    p_metrics.set("duck.height_min", m_height_min);
    p_metrics.set("duck.distance", m_distance);
    p_metrics.set("duck.head_yaw", m_head_yaw_now);
    p_metrics.set("duck.displacement",
                  std::hypot(m_last_x - m_start_x, m_last_y - m_start_y));
}

// ----------------------------------------------------------------------------
void DuckScenario::advance(robotik::Simulation& p_simulation,
                        robotik::Seconds p_dt)
{
    m_lag = std::min(m_lag + p_dt.value(), MAX_LAG_S);
    // The physics goes on after the end of the run, so the simulator shows a
    // fall. The verdict is already frozen; the headless host stops at the end.
    while (m_lag + 1e-9 >= m_step.value())
    {
        p_simulation.step(m_step);
        m_lag -= m_step.value();
    }
}
