// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "WalkScenario.hpp"

#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Robot/Sensors/Image.hpp"
#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <cmath>
#include <limits>
#include <numbers>

//! Physics step of the policy training (s).
#define PHYSICS_STEP_S 0.001
//! IMU of the policy: on the pelvis, at the origin of the base link.
#define IMU_NAME "imu"
//! Link whose ground truth pose feeds the metrics.
#define BASE_LINK "base_link"
//! Skill priority, as the other plugins.
//! The walked path is sampled at this period (s) for the circle fit.
#define PATH_PERIOD_S 0.05
//! Painted ground in the simulator: side and tile (m).
#define GROUND_SIZE_M 12U
#define GROUND_TILE_M 1U

// -----------------------------------------------------------------------------
robotik::Seconds WalkScenario::physicsStep()
{
    return robotik::Seconds(PHYSICS_STEP_S);
}

// ----------------------------------------------------------------------------
void WalkScenario::setup(robotik::Simulation& p_simulation)
{
    robotik::CellDesc const& cell = p_simulation.cell().desc();
    m_base = robotik::onlyRobot(cell).id + "." + BASE_LINK;
    std::filesystem::path const& urdf = robotik::onlyRobot(cell).model;
    // The policy is beside the model in the pack, not beside its copy.
    std::filesystem::path const& folder = robotik::onlyRobot(cell).model_folder;
    WalkContract contract =
        WalkContract::load(folder / "walk.yaml");

    // A free base on a floor, no gravity compensation, the rotor inertia.
    robotik::MujocoOptions options;
    options.floating_base = true;
    options.floor = true;
    options.floor_friction = cell.floor_friction;
    options.timestep = physicsStep();
    options.gravity_compensation = false;
    for (std::size_t i = 0; i < contract.joints.size(); ++i)
    {
        options.armature.emplace(contract.joints[i], contract.armature[i]);
    }
    auto physics = std::make_unique<robotik::MujocoBackend>(std::move(options));
    (void)physics->load(urdf);
    robotik::RobotRuntime& robot = p_simulation.cell().runtime();
    robot.connect(std::move(physics));

    // Use the motor gains of the learned controller. Apply its smooth targets
    // directly, without another target speed limit.
    WalkBody body{ {}, robot.robot().findSensor<robotik::Imu>(IMU_NAME) };
    robotik::JointSet& joints = robot.robot().joints();
    for (std::size_t i = 0; i < contract.joints.size(); ++i)
    {
        robotik::JointId const id = joints.require(contract.joints[i]);
        robotik::JointGains& gains = joints.gains(id);
        gains.kp = contract.kp[i];
        gains.kd = contract.kd[i];
        gains.speed_ratio = std::numeric_limits<double>::infinity();
        // Damping mode (velocity loop toward zero) after a failure.
        gains.velocity_kp = contract.kd[i];
        body.joints.push_back(id);
    }

    robotik::ConfigNode const& parameters = p_simulation.parameters();
    m_command = { robotik::require(
                      parameters.quantity("vx", robotik::LinearVelocity(0.3))),
                  robotik::require(
                      parameters.quantity("vy", robotik::LinearVelocity(0.0))),
                  robotik::require(parameters.quantity(
                      "yaw_rate", robotik::AngularVelocity(0.3))) };
    robotik::Seconds const stand(
        robotik::require(parameters.number("stand_duration", 1.0)));
    robotik::Seconds const walk(
        robotik::require(parameters.number("walk_duration", 25.0)));
    robotik::Seconds const period(PHYSICS_STEP_S * contract.decimation);
    std::vector<double> const posture = contract.default_angle;

    std::filesystem::path const model = folder / "walk.onnx";
    m_policy = std::make_unique<WalkPolicy>(model, std::move(contract));

    robotik::SkillSpec describe;
    describe.priority = robotik::priority::TASK;
    describe.resources = { robot.resources().require("body") };
    m_drive = std::make_unique<WalkDrive>(body, *m_policy, period);
    describe.name = "Stand";
    p_simulation.mission().skills().add<robotik::onnx::StandSkill>(
        describe, body.joints, posture, stand, &m_cafe.ready);
    m_planned = robotik::hasGoals(p_simulation.mission().spec());
    if (m_planned)
    {
        m_cafe.setup(p_simulation, describe, *m_drive);
    }
    else
    {
        describe.name = "Walk";
        m_walk = p_simulation.mission().skills().add<WalkSkill>(
            describe, *m_drive, m_command, walk);
    }

    // The room of the house brings its own floor.
    if (robotik::require(parameters.flag("tiled_ground", true)))
    {
        paintGround(p_simulation.cell());
    }
}

// ----------------------------------------------------------------------------
void WalkScenario::paintGround(robotik::SimulatedCell& p_cell)
{
    // Grey tiles of one metre: the circle of one metre is easy to read.
    constexpr std::uint32_t TILES = GROUND_SIZE_M / GROUND_TILE_M;
    constexpr std::uint32_t PIXELS = 8U;
    robotik::Image ground(
        TILES * PIXELS, TILES * PIXELS, robotik::PixelFormat::RGB8);
    std::span<std::uint8_t> bytes = ground.bytes();
    for (std::uint32_t row = 0; row < ground.height(); ++row)
    {
        for (std::uint32_t column = 0; column < ground.width(); ++column)
        {
            bool const dark = ((row / PIXELS) + (column / PIXELS)) % 2U == 0U;
            std::uint8_t const level = dark ? 96U : 140U;
            std::size_t const at = 3U * (row * ground.width() + column);
            bytes[at] = level;
            bytes[at + 1U] = level;
            bytes[at + 2U] = static_cast<std::uint8_t>(level + 8U);
        }
    }
    p_cell.paintGround(std::move(ground),
                       robotik::Length(static_cast<double>(GROUND_SIZE_M)),
                       robotik::Length(static_cast<double>(GROUND_SIZE_M)));
}

// ----------------------------------------------------------------------------
void WalkScenario::reset(robotik::Simulation& p_simulation,
                         robotik::Seed /*p_seed*/)
{
    m_drive->reset();
    m_cafe.reset();
    m_next_sample = 0.0;
    robotik::Pose const base = p_simulation.cell().requirePose(m_base);
    m_height = base.position.z;
    m_height_min = base.position.z;
    m_distance = 0.0;
    m_yaw_turned = 0.0;
    m_last_x = base.position.x;
    m_last_y = base.position.y;
    m_last_yaw = robotik::yaw(base.rotation).value();
    m_path.clear();
}

// ----------------------------------------------------------------------------
void WalkScenario::act(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    if (m_planned)
    {
        // Keep balancing between planned skills, including while waiting.
        m_cafe.balance(p_context, p_dt);
    }
}

// ----------------------------------------------------------------------------
void WalkScenario::simulate(robotik::SimulatedCell& p_cell, robotik::Seconds /*p_dt*/)
{
    if (m_planned)
    {
        // Only the simulation moves the tray and the cups in the world.
        m_cafe.simulate(p_cell);
    }
}

// ----------------------------------------------------------------------------
void WalkScenario::observe(robotik::Simulation const& p_simulation,
                           robotik::Seconds /*p_dt*/)
{
    if (m_planned)
    {
        m_cafe.observe(p_simulation);
    }
    robotik::Pose const base = p_simulation.cell().requirePose(m_base);
    m_height = base.position.z;
    m_height_min = std::min(m_height_min, base.position.z);

    bool const walking =
        m_planned || p_simulation.mission().skills().state(m_walk) ==
                         robotik::SkillState::Running;
    double const yaw = robotik::yaw(base.rotation).value();
    double const x = base.position.x;
    double const y = base.position.y;
    if (walking)
    {
        m_distance += std::hypot(x - m_last_x, y - m_last_y);
        m_yaw_turned +=
            std::remainder(yaw - m_last_yaw, 2.0 * std::numbers::pi);
        double const now = p_simulation.cell().time().value();
        if (!m_planned && (m_path.empty() || now >= m_next_sample))
        {
            m_path.push_back({ x, y });
            m_next_sample = now + PATH_PERIOD_S;
        }
    }
    m_last_x = x;
    m_last_y = y;
    m_last_yaw = yaw;
}

// ----------------------------------------------------------------------------
double WalkScenario::radius() const
{
    // Mean distance to the centre of the path: the radius once a full turn
    // is walked.
    if (m_path.empty())
    {
        return 0.0;
    }
    double cx = 0.0;
    double cy = 0.0;
    for (auto const& [x, y] : m_path)
    {
        cx += x;
        cy += y;
    }
    cx /= static_cast<double>(m_path.size());
    cy /= static_cast<double>(m_path.size());
    double sum = 0.0;
    for (auto const& [x, y] : m_path)
    {
        sum += std::hypot(x - cx, y - cy);
    }
    return sum / static_cast<double>(m_path.size());
}

// -----------------------------------------------------------------------------
double WalkScenario::turns() const
{
    return std::abs(m_yaw_turned) / (2.0 * std::numbers::pi);
}

// -----------------------------------------------------------------------------
double WalkScenario::commandedRadius() const
{
    return std::abs(m_command.yaw.value()) > 1e-6
               ? std::abs(m_command.forward.value() / m_command.yaw.value())
               : 0.0;
}

// ----------------------------------------------------------------------------
void WalkScenario::measure(robotik::Simulation const& /*p_simulation*/,
                           robotik::Metrics& p_metrics) const
{
    p_metrics.set("humanoid.height_min", m_height_min);
    p_metrics.set("humanoid.distance", m_distance);
    p_metrics.set("humanoid.turns", turns());
    if (m_planned)
    {
        m_cafe.measure(p_metrics);
        return;
    }
    p_metrics.set("humanoid.radius", radius());
    p_metrics.set("humanoid.commanded_radius", commandedRadius());
}
