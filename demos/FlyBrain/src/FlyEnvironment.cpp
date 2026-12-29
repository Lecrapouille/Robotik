// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "FlyEnvironment.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

static constexpr double BODY_RADIUS_M = 0.16;
static constexpr double REACH_M = 0.45;
static constexpr double REACH_Z_M = 0.4;
static constexpr double GROUND_Z_M = 0.19;
static constexpr std::size_t TRAIL_CAP = 240;

// -----------------------------------------------------------------------------
//! Brings an angle back to (-pi, pi], for the food bearing.
static double wrapPi(double p_angle)
{
    constexpr double pi = 3.14159265358979323846;
    while (p_angle > pi)
    {
        p_angle -= 2.0 * pi;
    }
    while (p_angle < -pi)
    {
        p_angle += 2.0 * pi;
    }
    return p_angle;
}

// -----------------------------------------------------------------------------
//! Distance in the ground plane. Height is checked apart from this.
static double horizontal(FlyPlant const& p_plant,
                         robotik::Vector3 const& p_target)
{
    double const dx = p_target.x - p_plant.x;
    double const dy = p_target.y - p_plant.y;
    return std::sqrt(dx * dx + dy * dy);
}

// -----------------------------------------------------------------------------
FlyEnvironment::FlyEnvironment(FlyScenario p_scenario,
                               std::uint32_t p_max_steps)
    : m_scenario(std::move(p_scenario)), m_max_steps(p_max_steps)
{
    if (m_scenario.dt <= 0.0)
    {
        throw std::invalid_argument("Fly scenario dt must be positive");
    }
    if (m_max_steps == 0U)
    {
        m_max_steps =
            static_cast<std::uint32_t>(m_scenario.horizon / m_scenario.dt);
    }
}

// -----------------------------------------------------------------------------
void FlyEnvironment::reset(robotik::Seed p_seed, std::span<float> p_observation)
{
    // "world" and "sensors" are separate streams, so one does not shift the
    // other.
    m_obstacles = m_scenario.obstacles;
    robotik::Random layout(p_seed.derive("world"));
    double const jitter = m_scenario.layout_jitter;

    // Jitter the obstacles.
    for (FlyBox& box : m_obstacles)
    {
        box.position.x += layout.uniform(-jitter, jitter);
        box.position.y += layout.uniform(-jitter, jitter);
    }

    // Create the noise generator.
    m_noise = robotik::Random(p_seed.derive("sensors"));

    // Reset the controller and the snapshot.
    m_controller.reset();
    m_snapshot.observation = {};
    m_snapshot.action = {};
    m_snapshot.posture = {};
    m_snapshot.vision.left = 0.0F;
    m_snapshot.vision.center = 0.0F;
    m_snapshot.vision.right = 0.0F;
    m_snapshot.vision.distance = 0.0F;

    // Reset the vision origins and ends.
    for (int ray = 0; ray < 3; ++ray)
    {
        m_snapshot.vision.origins[ray] = robotik::Vector3::ZERO;
        m_snapshot.vision.ends[ray] = robotik::Vector3::ZERO;
    }

    // Reset the collision and reach flags, the reward, the steps, the plant,
    // the trail and the previous distance.
    m_snapshot.collided = false;
    m_snapshot.reached = false;
    m_snapshot.reward = 0.0;
    m_snapshot.steps = 0;
    m_snapshot.plant = m_scenario.fly;

    m_trail.clear();
    m_trail.push_back(robotik::Vector3(
        m_snapshot.plant.x, m_snapshot.plant.y, m_snapshot.plant.z));
    m_previous_distance = horizontal(m_snapshot.plant, m_scenario.target);
    sense();
    write(p_observation);
}

// -----------------------------------------------------------------------------
//! Eyes first, then the quantities the eyes do not measure.
void FlyEnvironment::sense()
{
    // Sense the vision.
    FlyPlant const& plant = m_snapshot.plant;
    m_snapshot.vision = senseFly(plant,
                                 m_obstacles,
                                 &m_noise,
                                 m_scenario.sensor_noise,
                                 m_snapshot.posture.neck_yaw);

    // Calculate the target bearing.
    double const dx = m_scenario.target.x - plant.x;
    double const dy = m_scenario.target.y - plant.y;

    // Write the observation.
    FlyObservation& observation = m_snapshot.observation;
    observation.visual_left = m_snapshot.vision.left;
    observation.visual_center = m_snapshot.vision.center;
    observation.visual_right = m_snapshot.vision.right;
    observation.angular_velocity = static_cast<float>(plant.yaw_rate);
    observation.forward_velocity = static_cast<float>(plant.speed);
    observation.altitude = static_cast<float>(plant.z);
    observation.distance_to_obstacle = m_snapshot.vision.distance;
    observation.target_bearing =
        static_cast<float>(wrapPi(std::atan2(dy, dx) - plant.yaw));
    observation.target_distance =
        static_cast<float>(horizontal(plant, m_scenario.target));
}

// -----------------------------------------------------------------------------
//! Leave one body radius between the centre and each wall.
static bool limitAxis(double& p_position, double p_low, double p_high)
{
    if (p_position < p_low + BODY_RADIUS_M)
    {
        p_position = p_low + BODY_RADIUS_M;
        return true;
    }
    if (p_position > p_high - BODY_RADIUS_M)
    {
        p_position = p_high - BODY_RADIUS_M;
        return true;
    }
    return false;
}

// -----------------------------------------------------------------------------
//! Cancel only the vertical velocity that would drive the fly into the floor or roof.
static void limitAltitude(FlyPlant& p_plant, double p_ceiling)
{
    if (p_plant.z > p_ceiling)
    {
        p_plant.z = p_ceiling;
        p_plant.vertical_speed = std::min(0.0, p_plant.vertical_speed);
    }

    if (p_plant.z < GROUND_Z_M)
    {
        p_plant.z = GROUND_Z_M;
        p_plant.vertical_speed = std::max(0.0, p_plant.vertical_speed);
    }
}

using FlyPoint = std::array<double, 3>;

// -----------------------------------------------------------------------------
//! An interior point needs an exit face because clamping would leave it unchanged.
static FlyPoint nearestFace(FlyPoint p_point, FlyPoint const& p_low, FlyPoint const& p_high)
{
    // Strict comparisons keep the first face on ties (X before Y before Z).
    std::size_t best = 0;
    double gap = p_point[0] - p_low[0];
    double face = p_low[0];
    for (std::size_t axis = 0; axis < p_point.size(); ++axis)
    {
        for (double bound : { p_low[axis], p_high[axis] })
        {
            double const distance = std::abs(bound - p_point[axis]);
            if (distance < gap)
            {
                gap = distance;
                best = axis;
                face = bound;
            }
        }
    }
    p_point[best] = face;
    return p_point;
}

// -----------------------------------------------------------------------------
//! Resolve a single sphere-box contact before checking the next obstacle.
static bool separateBox(FlyPlant& p_plant, FlyBox const& p_box)
{
    robotik::Vector3 const half(
        p_box.size.x * 0.5, p_box.size.y * 0.5, p_box.size.z * 0.5);
    FlyPoint const lower = { p_box.position.x - half.x,
                          p_box.position.y - half.y,
                          p_box.position.z - half.z };
    FlyPoint const upper = { p_box.position.x + half.x,
                          p_box.position.y + half.y,
                          p_box.position.z + half.z };
    FlyPoint const point = { p_plant.x, p_plant.y, p_plant.z };

    FlyPoint closest{};
    // Clamp to the solid box. Only a strictly interior point needs an exit face.
    bool inside = true;
    for (std::size_t axis = 0; axis < point.size(); ++axis)
    {
        closest[axis] = std::clamp(point[axis], lower[axis], upper[axis]);
        inside = inside && point[axis] > lower[axis] &&
                 point[axis] < upper[axis];
    }

    if (inside)
    {
        closest = nearestFace(point, lower, upper);
    }
    double const delta[3] = { point[0] - closest[0],
                              point[1] - closest[1],
                              point[2] - closest[2] };
    double const distance = std::sqrt(
        delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]);
    if (!inside && distance >= BODY_RADIUS_M)
    {
        return false;
    }

    p_plant.speed *= 0.3;

    // Outside the box, delta points out of it. Inside, the way out is
    // toward the nearest face, so the opposite direction.
    double const sign = inside ? -1.0 : 1.0;
    double const travel =
        inside ? distance + BODY_RADIUS_M : BODY_RADIUS_M - distance;
    if (distance > 1.0e-6)
    {
        double const scale = sign * travel / distance;
        p_plant.x += delta[0] * scale;
        p_plant.y += delta[1] * scale;
        p_plant.z += delta[2] * scale;
    }
    else
    {
        // A point exactly on a face has no usable normal.
        p_plant.z += BODY_RADIUS_M;
    }
    return true;
}

// -----------------------------------------------------------------------------
//! Resolve contacts in scenario order and report lateral or obstacle impacts.
bool FlyEnvironment::separate()
{
    FlyPlant& plant = m_snapshot.plant;
    double const halfWidth = m_scenario.arena.y * 0.5;

    // Both walls slow the fly at a corner. Floor and ceiling only limit climb.
    bool const hitX = limitAxis(plant.x, -1.0, m_scenario.arena.x);
    bool const hitY = limitAxis(plant.y, -halfWidth, halfWidth);
    if (hitX)
    {
        plant.speed *= 0.2;
    }
    if (hitY)
    {
        plant.speed *= 0.2;
    }
    limitAltitude(plant, m_scenario.arena.z);

    // Every box must be tested even if an earlier contact already set the flag.
    bool collided = hitX || hitY;
    for (auto const& box : m_obstacles)
    {
        if (separateBox(plant, box))
        {
            collided = true;
        }
    }
    return collided;
}

// -----------------------------------------------------------------------------
robotik::StepResult FlyEnvironment::step(std::span<float const> p_action,
                                         std::span<float> p_observation)
{
    // Apply the action.
    m_snapshot.action = FlyAction::from(p_action);
    m_controller.apply(m_snapshot.action, m_snapshot.plant, m_scenario.dt);
    m_snapshot.posture = m_controller.posture();

    // Separate the thorax from the obstacles.
    bool const collided = separate();
    m_snapshot.collided = collided;

    // Sense the vision.
    sense();

    // Calculate the step.
    robotik::Vector3 const here(
        m_snapshot.plant.x, m_snapshot.plant.y, m_snapshot.plant.z);
    robotik::Vector3 const& last = m_trail.back();
    double const step_x = here.x - last.x;
    double const step_y = here.y - last.y;
    double const step_z = here.z - last.z;

    // A crumb every 8 cm. The cap drops the oldest sample.
    if (step_x * step_x + step_y * step_y + step_z * step_z > 0.08 * 0.08)
    {
        m_trail.push_back(here);
        if (m_trail.size() > TRAIL_CAP)
        {
            m_trail.erase(m_trail.begin());
        }
    }
    ++m_snapshot.steps;

    // Calculate the distance to the target and the progress toward it.
    double const distance = horizontal(m_snapshot.plant, m_scenario.target);
    double const progress = m_previous_distance - distance;
    m_previous_distance = distance;

    // Check if the thorax has reached the target.
    bool const reached =
        distance < REACH_M &&
        std::fabs(m_snapshot.plant.z - m_scenario.target.z) < REACH_Z_M;
    m_snapshot.reached = reached;

    // Progress toward the food, a small time cost, a collision penalty, a
    // bonus once the thorax is there.
    double reward = progress - 0.002;
    if (collided)
    {
        reward -= 0.15;
    }
    if (reached)
    {
        reward += 5.0;
    }
    m_snapshot.reward = reward;
    write(p_observation);

    // Create the result.
    robotik::StepResult result;
    result.reward = static_cast<float>(reward);
    if (reached)
    {
        result.end = robotik::EpisodeEnd::Success;
    }
    else if (m_snapshot.steps >= m_max_steps)
    {
        result.end = robotik::EpisodeEnd::TimeLimit;
    }
    return result;
}

// -----------------------------------------------------------------------------
void FlyEnvironment::write(std::span<float> p_observation) const
{
    m_snapshot.observation.write(p_observation);
}
