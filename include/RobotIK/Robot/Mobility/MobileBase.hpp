// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MobileBase.hpp
//! Drives all the wheels of a mobile base from one velocity: forward,
//! sideways and turn.
//!
//! A skill that moves a base thinks of the base, not of four motors. This
//! actuator takes the velocity of the base, finds the speed of each wheel
//! with the table of the wheels (@ref robotik::WheelLayout), and commands the
//! wheel joints. The same code drives a differential drive, a Mecanum base
//! or a Kiwi base: the robot file says which (doc/reference/03-asset-packs.md).
//!
//! @par Contract
//! - Promises: @ref robotik::MobileBase::drive, @ref robotik::MobileBase::stop
//!   and @ref robotik::MobileBase::getVelocity allocate nothing and take no
//!   lock: they may run at every control period. The actuator owns all its
//!   wheel joints: no other actuator can drive one of them.
//! - Expects: one joint per wheel of the table, in the order of the table.
//! - Errors: @ref robotik::MobileBase::bind fails at load for an unknown or
//!   sliding joint, a wrong number of joints, or a joint that another
//!   actuator already drives. A command while another skill holds the
//!   resource throws @c std::logic_error (as every actuator).
//! - Limits: the acceleration of each wheel is limited by the joint, not
//!   here (@c joints: of the world file, doc/reference/02-world-file.md).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Mobility/WheelLayout.hpp"
#include "RobotIK/Robot/Actuators.hpp"

#include <array>
#include <span>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! The wheels of a mobile base, commanded as one device.
//!
//! Why: if each wheel is a motor, two skills may share the wheels of one
//! base, and every skill repeats the wheel equations with its own signs.
//! One actuator per base gives one resource (@c <robot>.<name>) and one
//! place for the equations.
//!
//! How: @ref drive limits the velocity (speed, turn rate, wheel speed), turns
//! it into one speed per wheel and spins the wheel joints. A velocity that
//! the base cannot make, such as a side speed for a differential drive, is
//! not refused in silence: @ref drive returns the velocity that the wheels
//! will really give, and the caller compares. @ref getVelocity reads the
//! measured wheel speeds back into a velocity of the base: it is what the
//! odometry integrates.
//!
//! Guarantees: when the resource fails, @ref disable lets the wheels turn
//! freely, as a failed @ref Motor does.
//!
//! Limits: rolling without slip is what the equations assume. On a real
//! floor the measured velocity is what the wheels did, not what the base
//! did: a slipping wheel lies. Steered wheels are not supported.
//!
//! @code
//! // Robot file: base: { type: mobile_base, kinematics: mecanum, ... }
//! auto& base = robot.requireActuator<robotik::MobileBase>("drive");
//! // 0.3 m/s forward and 0.2 m/s to the left, no turn.
//! base.drive({ 0.3_mps, 0.2_mps, 0.0_rad_per_s });
//! // What the encoders say the base does now.
//! robotik::PlanarVelocity const measured = base.getVelocity();
//! base.stop();
//! @endcode
// ****************************************************************************
class MobileBase final: public Actuator
{
public:

    // ************************************************************************
    //! Highest values that @ref drive lets through. A zero value means no
    //! limit.
    // ************************************************************************
    struct Limits
    {
        LinearVelocity speed{ 0.0 };  //!< Speed of the base, any direction.
        AngularVelocity turn{ 0.0 };  //!< Turn rate of the base.
        AngularVelocity wheel{ 0.0 }; //!< Speed of each wheel joint.
    };

    // -------------------------------------------------------------------------
    //! @param p_name Actuator name, also its resource name.
    //! @param p_layout The wheels and their equations.
    //! @param p_joints One revolute joint per wheel, in the order of
    //!   @p p_layout.
    //! @param p_limits Highest speeds; zero for none.
    // -------------------------------------------------------------------------
    MobileBase(std::string p_name,
               WheelLayout const& p_layout,
               std::vector<std::string> p_joints,
               Limits const& p_limits);

    // -------------------------------------------------------------------------
    //! A base without limits. (Two constructors: GCC refuses a default value
    //! of a nested struct with member initializers inside its own class.)
    // -------------------------------------------------------------------------
    MobileBase(std::string p_name,
               WheelLayout const& p_layout,
               std::vector<std::string> p_joints)
        : MobileBase(std::move(p_name), p_layout, std::move(p_joints), Limits{})
    {
    }

    // -------------------------------------------------------------------------
    //! Moves the base at a velocity until the next command. Call it at each
    //! control period, or when the velocity changes.
    //! @param p_velocity Velocity in the frame of the base (X forward, Y
    //!   left).
    //! @return The velocity that the wheels will give: @p p_velocity cut by
    //!   the limits, and without the part the base cannot make (a side speed
    //!   of a differential drive).
    // -------------------------------------------------------------------------
    PlanarVelocity drive(PlanarVelocity const& p_velocity);

    // -------------------------------------------------------------------------
    //! Commands a zero speed on every wheel: the base brakes.
    // -------------------------------------------------------------------------
    void stop();

    // -------------------------------------------------------------------------
    //! Finds the wheel joints and guards them by the resource of the base.
    //! @return Why not: an unknown or sliding joint, not one joint per wheel,
    //!   or a joint that another actuator already drives.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> bind(Robot& p_robot) override;

    // -------------------------------------------------------------------------
    //! Removes the torque of every wheel: a failed base rolls freely.
    // -------------------------------------------------------------------------
    void disable(Robot& p_robot) noexcept override;

    // -------------------------------------------------------------------------
    //! @return The velocity of the base that the measured wheel speeds give,
    //!   in the frame of the base (the input of the odometry).
    // -------------------------------------------------------------------------
    [[nodiscard]] PlanarVelocity getVelocity() const;

    //! @return The velocity of the last @ref drive, after the limits; zero
    //!   after @ref stop.
    [[nodiscard]] PlanarVelocity const& getCommand() const
    {
        return m_command;
    }

    //! @return The wheels and their equations, for a simulated base or an
    //!   odometry that must use the same table.
    [[nodiscard]] WheelLayout const& getLayout() const
    {
        return m_layout;
    }

    //! @return The wheel joints, in the order of the table (empty before
    //!   @ref bind).
    [[nodiscard]] std::span<JointId const> getJoints() const
    {
        return m_joints;
    }

    //! @return The limits given at construction.
    [[nodiscard]] Limits const& getLimits() const
    {
        return m_limits;
    }

private:

    WheelLayout m_layout;
    //! Joint names given at construction.
    std::vector<std::string> m_names;
    //! Joints found by @ref bind, one per wheel.
    std::vector<JointId> m_joints;
    //! Joints of the robot, set by @ref bind.
    JointSet* m_set = nullptr;
    Limits m_limits;
    //! Wheel speeds of the last command (no allocation in @ref drive).
    std::array<AngularVelocity, WheelLayout::MAX_WHEELS> m_speeds{};
    PlanarVelocity m_command{};
};

} // namespace robotik
