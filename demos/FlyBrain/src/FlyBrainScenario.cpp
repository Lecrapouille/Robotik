// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "FlyBrainScenario.hpp"

#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Image.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

static constexpr std::size_t TRAIL = 240;

// -----------------------------------------------------------------------------
//! Converts a double vector to the float vector the scene stores.
static compages::Vector3f toFloat(robotik::Vector3 const& p_v)
{
    return { static_cast<float>(p_v.x),
             static_cast<float>(p_v.y),
             static_cast<float>(p_v.z) };
}

// -----------------------------------------------------------------------------
//! Converts a double quaternion to the float quaternion the scene stores.
static compages::Quatf toFloat(robotik::Quaternion const& p_q)
{
    return { static_cast<float>(p_q.w),
             static_cast<float>(p_q.x),
             static_cast<float>(p_q.y),
             static_cast<float>(p_q.z) };
}

// -----------------------------------------------------------------------------
//! Writes a measured angle on a named joint when it exists.
static void poseJoint(robotik::RobotIo& p_robot,
                      std::string const& p_name,
                      robotik::Radians p_angle)
{
    robotik::JointId const id = p_robot.findJoint(p_name);
    if (id != robotik::NO_JOINT && !p_robot.isPrismatic(id))
    {
        p_robot.measureJoint(robotik::Revolute{ id },
                             p_angle,
                             robotik::AngularVelocity(0.0));
    }
}

// -----------------------------------------------------------------------------
//! A colored box the fly scenario adds to the scene.
static robotik::ecs::Shape decoration(std::string p_name,
                                      robotik::Vector3 const& p_size,
                                      std::array<float, 3> const& p_color)
{
    robotik::ecs::Shape object;
    object.name = std::move(p_name);
    object.size = { robotik::Length(p_size.x),
                    robotik::Length(p_size.y),
                    robotik::Length(p_size.z) };
    object.color = p_color;
    return object;
}

// --- Backend ----------------------------------------------------------------

// -----------------------------------------------------------------------------
FlyBackend::FlyBackend(FlyEnvironment& p_environment)
    : m_environment(p_environment)
{
}

// -----------------------------------------------------------------------------
void FlyBackend::restart()
{
    m_command = {};
    m_lag = 0.0;
    m_return = 0.0;
    m_done = false;
}

// -----------------------------------------------------------------------------
void FlyBackend::reset(robotik::RobotIo& p_robot)
{
    pose(p_robot);
}

// -----------------------------------------------------------------------------
void FlyBackend::write(robotik::RobotIo& p_robot, robotik::Seconds p_dt) noexcept
{
    double const dt = m_environment.dt();
    m_lag += p_dt.value();
    // The fly model keeps its own step; the host step should be the same.
    while (!m_done && m_lag >= dt - 1e-9)
    {
        std::array<float, FlyAction::SIZE> action{};
        m_command.write(action);
        robotik::StepResult const result =
            m_environment.step(action, m_observation);
        m_return += static_cast<double>(result.reward);
        m_done = robotik::done(result);
        m_lag -= dt;
    }
    pose(p_robot);
}

// -----------------------------------------------------------------------------
void FlyBackend::pose(robotik::RobotIo& p_robot) const
{
    FlySnapshot const& snapshot = m_environment.snapshot();
    FlyPosture const& posture = snapshot.posture;

    // Left and right share the posture: the URDF mirrors the signs.
    for (char const* leg : FLY_LEG_NAMES)
    {
        std::string const name(leg);
        poseJoint(p_robot,
                  name + "_coxa_pitch",
                  robotik::Radians(posture.coxa_pitch));
        poseJoint(p_robot, name + "_coxa_roll", robotik::Radians(0.0));
        poseJoint(p_robot, name + "_coxa_yaw", robotik::Radians(0.0));
        poseJoint(p_robot,
                  name + "_femur_pitch",
                  robotik::Radians(posture.femur_pitch));
        poseJoint(p_robot, name + "_femur_roll", robotik::Radians(0.0));
        poseJoint(p_robot,
                  name + "_tibia_pitch",
                  robotik::Radians(posture.tibia_pitch));
        poseJoint(p_robot,
                  name + "_tarsus_pitch",
                  robotik::Radians(posture.tarsus_pitch));
    }
    for (char const* side : { "L", "R" })
    {
        std::string const wing = std::string("wing_") + side;
        poseJoint(
            p_robot, wing + "_sweep", robotik::Radians(posture.wing_sweep));
        poseJoint(p_robot,
                  wing + "_deviation",
                  robotik::Radians(posture.wing_deviation));
        poseJoint(
            p_robot, wing + "_pitch", robotik::Radians(posture.wing_pitch));
        poseJoint(p_robot,
                  std::string("haltere_") + side + "_flap",
                  robotik::Radians(posture.haltere));
    }
    poseJoint(p_robot, "neck_yaw", robotik::Radians(posture.neck_yaw));
    poseJoint(p_robot, "neck_pitch", robotik::Radians(posture.neck_pitch));
    poseJoint(p_robot, "neck_roll", robotik::Radians(0.0));
    poseJoint(
        p_robot, "abdomen_pitch", robotik::Radians(posture.abdomen_pitch));

    robotik::Pose pose;
    pose.position =
        robotik::Vector3(snapshot.plant.x, snapshot.plant.y, snapshot.plant.z);
    pose.rotation =
        robotik::Quaternion::fromRpy(robotik::Radians(0.0),
                                     robotik::Radians(0.0),
                                     robotik::Radians(snapshot.plant.yaw));
    p_robot.measureBase(robotik::BaseState{ pose, {} });
}

// --- Scenario hooks ----------------------------------------------------------------

// -----------------------------------------------------------------------------
void FlyBrainScenario::setup(robotik::SimulatedMission& p_mission)
{
    m_simulation = &p_mission;
    // The FlyWire tables sit in the pack of the fly body (the plugin's own).
    if (robotik::AssetPack const* pack =
            p_mission.cell().getDesc().assets.find("robotik.fly"))
    {
        m_tables = pack->root / "flywire";
    }
    FlyScenario scenario = FlyScenario::from(p_mission.cell().getDesc(),
                                             p_mission.getSimulatedSpec());
    m_dt = scenario.dt;
    m_kind = scenario.agent == "reflex" ? FlyBrain::Kind::Reflex
                                        : FlyBrain::Kind::Shiu;
    float const cruise = static_cast<float>(scenario.target.z);
    robotik::Vector3 const arena = scenario.arena;
    m_environment = std::make_unique<FlyEnvironment>(std::move(scenario), 0U);
    m_brain = std::make_unique<FlyBrain>(m_kind, cruise);

    // The runtime owns the plant. Keep a handle for commands and observations.
    auto backend = std::make_unique<FlyBackend>(*m_environment);
    m_backend = backend.get();
    p_mission.cell().runtime().connect(std::move(backend));

    // A meadow under the arena, then the beams of the eyes and the trail:
    // data in the world, drawn by a view if one watches.
    robotik::Image meadow(2U, 2U, robotik::PixelFormat::RGB8);
    for (std::size_t i = 0; i < meadow.getBytes().size(); i += 3U)
    {
        meadow.getBytes()[i] = 140;
        meadow.getBytes()[i + 1U] = 158;
        meadow.getBytes()[i + 2U] = 97;
    }
    double const extent = 2.0 * (std::max(arena.x, arena.y) + 2.0);
    p_mission.cell().paintGround(
        std::move(meadow), robotik::Length(extent), robotik::Length(extent));

    std::array<std::array<float, 3>, 3> const colors = {
        { { 0.95F, 0.75F, 0.2F },
          { 0.95F, 0.25F, 0.2F },
          { 0.25F, 0.45F, 1.0F } }
    };
    char const* names[3] = { "ray_left", "ray_center", "ray_right" };
    for (std::size_t ray = 0; ray < 3U; ++ray)
    {
        // Unit length along x, stretched toward the hit at each step.
        m_beams[ray] = p_mission.cell().decorate(decoration(
            names[ray], robotik::Vector3(1.0, 0.02, 0.02), colors[ray]));
    }
    for (std::size_t i = 0; i < TRAIL; ++i)
    {
        m_trail.push_back(
            p_mission.cell().decorate(decoration("trail_" + std::to_string(i),
                                       robotik::Vector3(0.04, 0.04, 0.04),
                                       { 0.95F, 0.95F, 0.9F })));
    }
}

// -----------------------------------------------------------------------------
void FlyBrainScenario::reset(robotik::SimulatedMission& p_mission, robotik::Seed p_seed)
{
    m_seed = p_seed;
    m_collided = false;
    m_brain->reset(p_seed);
    m_environment->reset(p_seed, m_backend->observation());
    m_backend->restart();

    // The blocks shift a little at each episode: the props follow.
    std::span<FlyBox const> const blocks = m_environment->obstacles();
    std::size_t index = 0;
    for (robotik::EntityDesc const& entity :
         p_mission.cell().getDesc().entities)
    {
        if (entity.type == robotik::EntityDesc::Type::Prop &&
            entity.id.starts_with("obstacle") && index < blocks.size())
        {
            p_mission.cell().entity(entity.id).position(
                toFloat(blocks[index].position));
            ++index;
        }
    }

    // Puts the body where the episode starts, then the first decision: the
    // first step flies with it, as in the standalone loop.
    FlyPlant const& plant = m_environment->snapshot().plant;
    p_mission.cell().runtime().setStartPose(robotik::Pose{
        robotik::Vector3(plant.x, plant.y, plant.z),
        robotik::Quaternion::fromRpy(robotik::Radians(0.0),
                                     robotik::Radians(0.0),
                                     robotik::Radians(plant.yaw)) });
    decide();
    drawBeamsAndTrail();
}

// -----------------------------------------------------------------------------
void FlyBrainScenario::act(robotik::RobotContext& /*p_context*/,
                   robotik::Seconds /*p_dt*/)
{
    // The brain reads the senses of the fly model and chooses the next move.
    if (!m_backend->done())
    {
        decide();
    }
}

// -----------------------------------------------------------------------------
void FlyBrainScenario::simulate(robotik::RoboticCell& /*p_cell*/,
                        robotik::Seconds /*p_dt*/)
{
    drawBeamsAndTrail();
}

// -----------------------------------------------------------------------------
void FlyBrainScenario::observe(robotik::SimulatedMission const& /*p_mission*/,
                       robotik::Seconds /*p_dt*/)
{
    // A collision counts even if the fly clears the obstacle on the next step.
    m_collided = m_collided || m_environment->snapshot().collided;
}

// -----------------------------------------------------------------------------
void FlyBrainScenario::decide()
{
    m_action = m_brain->update(FlyObservation::from(m_backend->observation()),
                               robotik::Seconds(m_dt));
    m_backend->command(m_action);
}

// -----------------------------------------------------------------------------
void FlyBrainScenario::drawBeamsAndTrail()
{
    if (!m_beams[0])
    {
        return;
    }
    FlyVision const& vision = m_environment->snapshot().vision;
    for (std::size_t ray = 0; ray < 3U; ++ray)
    {
        robotik::Vector3 const from = vision.origins[ray];
        robotik::Vector3 const span = vision.ends[ray] - from;
        double const length = robotik::norm(span);
        compages::world::Entity beam = m_beams[ray];
        if (length < 1e-6)
        {
            beam.position(0.0F, 0.0F, -20.0F);
            continue;
        }
        robotik::Vector3 const along = span * (1.0 / length);
        robotik::Vector3 const axis(0.0, -along.z, along.y); // x cross along
        double const angle = std::acos(std::clamp(along.x, -1.0, 1.0));
        robotik::Quaternion const turn =
            robotik::norm(axis) < 1e-9
                ? (along.x > 0.0 ? robotik::Quaternion{}
                                 : robotik::Quaternion::fromAngleAxis(
                                       robotik::Radians(3.14159265358979323846),
                                       robotik::Vector3(0.0, 0.0, 1.0)))
                : robotik::Quaternion::fromAngleAxis(robotik::Radians(angle),
                                                     axis);
        beam.position(toFloat(from + span * 0.5))
            .rotation(toFloat(turn))
            .scale(static_cast<float>(length), 1.0F, 1.0F);
    }
    std::span<robotik::Vector3 const> const trail = m_environment->trail();
    for (std::size_t i = 0; i < m_trail.size(); ++i)
    {
        compages::world::Entity crumb = m_trail[i];
        if (i < trail.size())
        {
            crumb.position(toFloat(trail[i]));
        }
        else
        {
            crumb.position(0.0F, 0.0F, -20.0F);
        }
    }
}

// -----------------------------------------------------------------------------
void FlyBrainScenario::measure(robotik::SimulatedMission const& /*p_mission*/,
                       robotik::Metrics& p_metrics) const
{
    FlySnapshot const& snapshot = m_environment->snapshot();
    std::span<float const> const observation = m_backend->observation();
    p_metrics.set("fly.reached", snapshot.reached ? 1.0 : 0.0);
    p_metrics.set("fly.collided", m_collided ? 1.0 : 0.0);
    p_metrics.set("fly.return", m_backend->episodeReturn());
    p_metrics.set("fly.steps", static_cast<double>(snapshot.steps));
    p_metrics.set("fly.target_distance", static_cast<double>(observation[8]));
    p_metrics.set("fly.neurons", static_cast<double>(m_brain->neurons()));
}

// -----------------------------------------------------------------------------
robotik::Status
FlyBrainScenario::status(robotik::RobotContext const& /*p_context*/) const
{
    if (m_environment->snapshot().reached)
    {
        return robotik::Status::SUCCESS;
    }
    return m_backend->done() ? robotik::Status::FAILURE
                             : robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
std::unique_ptr<FlyBrain>
FlyBrainScenario::buildBrain(bool p_connectome,
                     float p_cruise,
                     std::filesystem::path const& p_tables)
{
    auto brain = std::make_unique<FlyBrain>(FlyBrain::Kind::Shiu, p_cruise);
    if (p_connectome)
    {
        brain->loadConnectome(p_tables / "edges.csv", p_tables / "binding.txt");
    }
    return brain;
}

// -----------------------------------------------------------------------------
float FlyBrainScenario::cruise() const
{
    return static_cast<float>(m_environment->scenario().target.z);
}

// -----------------------------------------------------------------------------
void FlyBrainScenario::installBrain(std::unique_ptr<FlyBrain> p_brain)
{
    m_brain = std::move(p_brain);
    m_kind = FlyBrain::Kind::Shiu;
    if (m_simulation != nullptr)
    {
        m_simulation->reset(m_seed);
    }
}

// -----------------------------------------------------------------------------
void FlyBrainScenario::useConnectome(bool p_connectome)
{
    installBrain(buildBrain(p_connectome, cruise(), m_tables));
}
