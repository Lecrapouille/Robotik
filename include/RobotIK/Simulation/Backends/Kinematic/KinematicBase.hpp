// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file KinematicBase.hpp
//! Simulates a mobile base without a physics engine: each wheel follows its
//! speed command, and the base moves as the wheels say, without slip.
//!
//! It is the fast level of simulation of a mobile base: thousands of runs
//! in a test suite, no contact, no mass. The base moves with the same table
//! of wheels (@ref robotik::WheelLayout) that the robot uses to command and
//! to estimate, or with another table to simulate a robot whose real sizes
//! differ from what it believes (a calibration error).
//!
//! @par Contract
//! - Promises: @c write and @c read allocate nothing, take no lock and
//!   throw nothing. The true base is written in @c write, before any robot
//!   reads: a robot carried by this base sees its pose of the same step.
//! - Expects: the joints named exist and turn (@c attach throws
//!   otherwise, at load).
//! - Limits: no slip, no contact, no mass: a wall does not stop the base, a
//!   wheel lifted from the floor still pushes. A wheel without torque
//!   (@c Disabled or @c Effort mode) rolls as the other wheels push the
//!   base. A held wheel (@c Position or @c Track mode) brakes.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Mobility/WheelLayout.hpp"
#include "RobotIK/Hal/RobotBackend.hpp"

#include <array>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! A mobile base moved by its wheel speeds, without physics.
//!
//! Why: the logic of a mission (where to go, when to stop, what to do when
//! the line is lost) does not need contacts to be tested. A run of this
//! backend costs a few multiplications per step.
//!
//! How: in @c write, each wheel speed moves toward its command through a
//! delay of the first order (@p p_time_constant; zero: at once). The
//! velocity of the base is the least squares fit of the wheel speeds; a
//! free wheel has a small weight, then turns as the base rolls. The pose
//! moves along an exact arc (@ref robotik::integrate).
//!
//! Guarantees: the same commands give the same path on every machine.
//!
//! Limits: see the file contract. For contacts, masses and slip, use the
//! physics engine (MuJoCo).
//!
//! @code
//! // In the setup of a scenario logic: the base actuator gives the table
//! // and the joints of the wheels (demos/LineFollower).
//! robotik::Robot const& robot = runtime.robot();
//! auto const& base = robot.requireActuator<robotik::MobileBase>("drive");
//! std::vector<std::string> joints;
//! for (robotik::JointId const id : base.getJoints())
//! {
//!     joints.push_back(robot.getJoints().getName(id));
//! }
//! // Wheels 50 ms behind their commands; the cell then runs no physics.
//! runtime.connect(std::make_unique<robotik::KinematicBase>(
//!     base.getLayout(), std::move(joints), 0.05_s));
//! @endcode
// ****************************************************************************
class KinematicBase final: public RobotBackend
{
public:

    // -------------------------------------------------------------------------
    //! @param p_layout The real wheels of the base.
    //! @param p_joints One revolute joint per wheel, in the order of the table.
    //! @param p_time_constant Delay of the wheel speeds behind their commands
    //!   (time to reach 63 %); zero for an ideal base.
    //! @throws std::invalid_argument if the joints are not one per wheel.
    // -------------------------------------------------------------------------
    KinematicBase(WheelLayout const& p_layout,
                  std::vector<std::string> p_joints,
                  Seconds p_time_constant);

    // -------------------------------------------------------------------------
    //! Changes the real wheels, for example to simulate a calibration error
    //! drawn for each run. Call it before the reset of the run, not in the
    //! cycle.
    //! @throws std::invalid_argument if the number of wheels changes.
    // -------------------------------------------------------------------------
    void setLayout(WheelLayout const& p_layout);

    void attach(RobotIo& p_robot) override;
    void reset(RobotIo& p_robot) override;
    void write(RobotIo& p_robot, Seconds p_dt) noexcept override;
    void read(RobotIo& p_robot) noexcept override;

    //! @return The true pose and velocity of the base, as written to the
    //!   robot (the velocity in world axes).
    [[nodiscard]] BaseState const& getState() const noexcept
    {
        return m_state;
    }

    //! @return The real wheels of the base.
    [[nodiscard]] WheelLayout const& getLayout() const noexcept
    {
        return m_layout;
    }

private:

    WheelLayout m_layout;
    //! Joint names given at construction.
    std::vector<std::string> m_names;
    //! Joints found by attach, one per wheel.
    std::array<Revolute, WheelLayout::MAX_WHEELS> m_joints{};
    //! Speed of each wheel now.
    std::array<AngularVelocity, WheelLayout::MAX_WHEELS> m_speeds{};
    //! Weight of each wheel in the fit: 1, or small for a free wheel.
    std::array<double, WheelLayout::MAX_WHEELS> m_weights{};
    Seconds m_time_constant;
    BaseState m_state{};
};

} // namespace robotik
