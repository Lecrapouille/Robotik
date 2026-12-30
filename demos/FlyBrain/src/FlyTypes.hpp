// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// @file FlyTypes.hpp
// Observation, action, posture and scenario of the fly demo.
//
// Metres, radians and seconds of the x100 model. The brain only sees
// @ref FlyObservation and @ref FlyAction.

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

// ****************************************************************************
//! What the fly brain may read.
//!
//! Target bearing is the food beacon: positive means the target is to the
//! left (+y).
// ****************************************************************************
struct FlyObservation
{
    //! Left eye, 1 when an obstacle touches the eye, 0 at the end of the ray.
    float visual_left = 0.0F;
    //! Centre eye, same scale as @ref visual_left.
    float visual_center = 0.0F;
    //! Right eye, same scale as @ref visual_left.
    float visual_right = 0.0F;
    //! Yaw rate of the thorax (SI: rad/s). Positive yaws left.
    float angular_velocity = 0.0F;
    //! Speed along the heading (SI: m/s).
    float forward_velocity = 0.0F;
    //! Thorax height (SI: m).
    float altitude = 0.0F;
    //! Range of the nearest obstacle along the three rays (SI: m).
    float distance_to_obstacle = 0.0F;
    //! Food direction relative to the heading (SI: rad). Positive is left.
    float target_bearing = 0.0F;
    //! Horizontal distance from the thorax to the food (SI: m).
    float target_distance = 0.0F;

    //! Number of floats @ref from and @ref write exchange.
    static constexpr std::size_t SIZE = 9;

    // ------------------------------------------------------------------------
    //! Reads the nine fields above, in the order they are declared.
    // ------------------------------------------------------------------------
    [[nodiscard]] static FlyObservation from(std::span<float const> p_values);

    // ------------------------------------------------------------------------
    //! Writes the nine fields above, in the order they are declared.
    // ------------------------------------------------------------------------
    void write(std::span<float> p_values) const;
};

// ****************************************************************************
//! What the fly brain decides.
//!
//! The controller maps this onto the body. The brain does not name joints.
// ****************************************************************************
struct FlyAction
{
    //! Forward command in [-1, 1]. Positive goes along the heading.
    float forward = 0.0F;
    //! Yaw command in [-1, 1]. Positive yaws left.
    float turn = 0.0F;
    //! Vertical command in [-1, 1]. Positive climbs. Zero holds altitude.
    float lift = 0.0F;

    //! Number of floats @ref from and @ref write exchange.
    static constexpr std::size_t SIZE = 3;

    // ------------------------------------------------------------------------
    //! Reads forward, turn, then lift.
    // ------------------------------------------------------------------------
    [[nodiscard]] static FlyAction from(std::span<float const> p_values);

    // ------------------------------------------------------------------------
    //! Writes forward, turn, then lift.
    // ------------------------------------------------------------------------
    void write(std::span<float> p_values) const;
};

// ****************************************************************************
//! Joint targets for the robot model.
//!
//! Left and right share one value: the model is mirrored, so equal commands
//! move both sides together.
// ****************************************************************************
struct FlyPosture
{
    //! Wing sweep (SI: rad). Zero holds the wing out to the side.
    double wing_sweep = 0.0;
    //! Wing deviation (SI: rad).
    double wing_deviation = 0.0;
    //! Wing pitch (SI: rad).
    double wing_pitch = 0.0;
    //! Haltere flap (SI: rad), both sides.
    double haltere = 0.0;
    //! Head yaw in the thorax (SI: rad). Positive yaws the head left.
    double neck_yaw = 0.0;
    //! Head pitch (SI: rad).
    double neck_pitch = 0.0;
    //! Abdomen pitch (SI: rad).
    double abdomen_pitch = 0.0;
    //! Coxa pitch of every leg (SI: rad).
    double coxa_pitch = 0.0;
    //! Femur pitch of every leg (SI: rad).
    double femur_pitch = 0.0;
    //! Tibia pitch of every leg (SI: rad).
    double tibia_pitch = 0.0;
    //! Tarsus pitch of every leg (SI: rad).
    double tarsus_pitch = 0.0;
};

// ****************************************************************************
//! Axis-aligned obstacle. Position is the centre, size the full extents.
//!
//! x forward, y left, z up, in metres.
// ****************************************************************************
struct FlyBox
{
    //! Centre of the box (SI: m).
    robotik::Vector3 position = robotik::Vector3::ZERO;
    //! Full width, depth and height (SI: m).
    robotik::Vector3 size = robotik::Vector3::ZERO;
};

// ****************************************************************************
//! Kinematic state of the thorax.
//!
//! x forward, y left, z up, in metres. Yaw is about z; positive yaws left.
// ****************************************************************************
struct FlyPlant
{
    //! Thorax position along the arena (SI: m).
    double x = 0.0;
    //! Thorax position, left of the arena centre (SI: m).
    double y = 0.0;
    //! Thorax height (SI: m).
    double z = 1.0;
    //! Heading about z (SI: rad).
    double yaw = 0.0;
    //! Speed along the heading (SI: m/s).
    double speed = 0.0;
    //! Yaw rate (SI: rad/s).
    double yaw_rate = 0.0;
    //! Climb rate (SI: m/s).
    double vertical_speed = 0.0;
};

// ****************************************************************************
//! One episode description, read from a YAML file.
// ****************************************************************************
struct FlyScenario
{
    //! Scenario name.
    std::string name = "fly_obstacle_avoidance";
    //! Master seed: obstacle jitter, sensor noise and Poisson draws.
    std::uint64_t seed = 123456;
    //! Environment step (SI: s).
    double dt = 0.01;
    //! Episode length (SI: s). The step limit is horizon / dt.
    double horizon = 40.0;
    //! Arena extents along x, y and z (SI: m).
    robotik::Vector3 arena{ 10.0, 10.0, 5.0 };
    //! Thorax at the start of an episode, before jitter.
    FlyPlant fly{};
    //! Obstacles before the per-episode jitter.
    std::vector<FlyBox> obstacles;
    //! Food position (SI: m).
    robotik::Vector3 target{ 8.0, 0.0, 1.0 };
    //! Standard deviation of the gaussian noise added to each eye.
    double sensor_noise = 0.01;
    //! Half-width of the uniform jitter applied to each obstacle (SI: m).
    double layout_jitter = 0.02;
    //! Brain driving the fly: "shiu" (13 neurons, or the connectome) or
    //! "reflex".
    std::string agent = "shiu";
    //! Robot model file for the body.
    std::filesystem::path robot_model;

    // ------------------------------------------------------------------------
    //! Read the fly settings from a RobotIK scenario. The robot starting
    //! position is the fly starting position. Props named @c obstacle* are
    //! obstacles; @c food is the target. The timeout sets the run length. Read
    //! brain, sensor_noise, layout_jitter, arena and horizon from @c
    //! parameters. The horizon is the episode length in seconds.
    //! @throws std::runtime_error when the world has no food.
    // ------------------------------------------------------------------------
    [[nodiscard]] static FlyScenario from(robotik::CellDesc const& p_cell,
                                          robotik::Scenario const& p_spec);
};

//! Names used for the six legs in the robot model: front to back, left then
//! right.
inline constexpr char const* FLY_LEG_NAMES[] = { "LF", "LM", "LH",
                                                 "RF", "RM", "RH" };
