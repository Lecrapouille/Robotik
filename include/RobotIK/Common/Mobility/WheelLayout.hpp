// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file WheelLayout.hpp
//! Turns a velocity of a mobile base into one speed per wheel, and the
//! measured wheel speeds back into the velocity of the base.
//!
//! A mobile base on a flat floor moves forward, sideways and turns: three
//! numbers (@ref robotik::PlanarVelocity). Each wheel adds one equation
//! between these three numbers and its own speed. A table of wheels holds
//! these equations for any layout: two wheels and a caster (differential
//! drive), four Mecanum wheels, three omni wheels (Kiwi). The same table
//! commands the motors, simulates a base without physics, and estimates the
//! motion from the wheel encoders (the odometry). See the glossary:
//! doc/reference/glossary.md (holonomic, odometry).
//!
//! @par Contract
//! - Promises: @ref robotik::WheelLayout::toWheelSpeeds and
//!   @ref robotik::WheelLayout::toBaseVelocity allocate nothing, take no
//!   lock and throw nothing for spans of the right size: they may run at
//!   every control period. A layout is a plain value: copy it freely.
//! - Expects: the spans have one element per wheel, in the order of the
//!   table (a wrong size is a mistake in the code: @ref robotik::raise).
//! - Errors: @ref robotik::WheelLayout::create returns a failure for a table
//!   that cannot give the velocity of the base (no wheel, wheels on one
//!   line, a zero radius). It runs at load, never in the cycle.
//! - Limits: rolling without slip on a flat floor. The wheels have a fixed
//!   direction: steered wheels (swerve, car steering) need another model.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Raise.hpp"
#include "RobotIK/Common/Result.hpp"

#include <array>
#include <cstddef>
#include <span>
#include <stdexcept>

namespace robotik
{

// ****************************************************************************
//! The wheels of a mobile base, and the equations between their speeds and
//! the velocity of the base.
//!
//! Why: the controller, the simulated base and the odometry must use the
//! same equations, or the robot drifts for reasons nobody wrote. One table
//! for all layouts means a new layout is new data, not a new class.
//!
//! How: the velocity of the base is given at the origin of its frame
//! (X forward, Y left, Z up). A wheel touches the floor at (@c x, @c y). Its
//! rim speed (wheel speed times radius) is
//! @c forward × (speed of the contact point along X) +
//! @c lateral × (speed of the contact point along Y). A normal wheel
//! (@ref Wheel::Kind::Fixed) also cannot slide sideways: the speed of its
//! contact point across its rolling direction is zero. This is why a
//! differential drive cannot move sideways. A Mecanum or omni wheel
//! (@ref Wheel::Kind::Omni) has free rollers: it slides sideways without
//! effort. @ref toBaseVelocity solves these equations in the least squares
//! sense, with a matrix computed once by @ref create: when one wheel slips,
//! the result is the motion that agrees best with all the wheels.
//!
//! Guarantees: a velocity that the layout can make goes through
//! @ref toWheelSpeeds then @ref toBaseVelocity unchanged (up to rounding).
//! For a velocity it cannot make (a side speed for a differential drive),
//! @ref toWheelSpeeds still gives speeds, and @ref toBaseVelocity of these
//! speeds gives the nearest velocity that the base really makes.
//!
//! Limits: at most @ref MAX_WHEELS wheels, so that a layout is a value
//! without memory on the heap. No slip, no wheel lifted from the floor.
//!
//! Why this choice: a sign error in a wheel table is the usual bug of a
//! mobile robot. Giving the position of each wheel, and computing the effect
//! of the rotation from it, removes one number per wheel that a person could
//! get wrong.
//!
//! @code
//! using namespace robotik::literals;
//! // Four Mecanum wheels, 0.22 m ahead of and behind the centre, 0.25 m
//! // on each side, radius 0.1 m. In this order: FL, FR, RL, RR.
//! auto const layout = robotik::require(
//!     robotik::WheelLayout::mecanum(0.1_m, 0.22_m, 0.25_m));
//! // Command: 0.3 m/s sideways to the left.
//! std::array<robotik::AngularVelocity, 4> speeds{};
//! layout.toWheelSpeeds({ 0.0_mps, 0.3_mps, 0.0_rad_per_s }, speeds);
//! // Odometry: the velocity that the measured speeds give.
//! robotik::PlanarVelocity const measured = layout.toBaseVelocity(speeds);
//! @endcode
// ****************************************************************************
class WheelLayout
{
public:

    //! Most wheels in one layout; a layout keeps them without allocation.
    static constexpr std::size_t MAX_WHEELS = 8;

    // ************************************************************************
    //! One wheel of the base: where it touches the floor and what it pushes.
    //! The signs are for a positive speed of its joint: flip @c forward and
    //! @c lateral together when the axis of the joint points the other way.
    // ************************************************************************
    struct Wheel
    {
        //! Fixed: a normal wheel, it does not slide sideways. Omni: a
        //! Mecanum or omni wheel, its rollers slide freely.
        enum class Kind
        {
            Fixed,
            Omni
        };

        Length x{}; //!< Contact point, along X of the base.
        Length y{}; //!< Contact point, along Y of the base.
        double forward =
            1.0; //!< Share of the X speed of the contact point in the rim speed.
        double lateral =
            0.0; //!< Share of the Y speed of the contact point in the rim speed.
        Length radius{ 0.1 }; //!< Rolling radius (to the tips of the rollers).
        Kind kind = Kind::Omni; //!< Fixed adds the rule "no side slip".
    };

    // ------------------------------------------------------------------------
    //! Checks a table of wheels and prepares the odometry. Call it at load.
    //! @param p_wheels The wheels, in the order of the speeds of the other
    //!   methods.
    //! @return The layout, or why the wheels cannot give the velocity of the
    //!   base (no wheel, more than @ref MAX_WHEELS, a radius not above zero,
    //!   a wheel that pushes nowhere, all the wheels on one line).
    // ------------------------------------------------------------------------
    [[nodiscard]] static Result<WheelLayout>
    create(std::span<Wheel const> p_wheels);

    // ------------------------------------------------------------------------
    //! Two normal wheels on one axle, in the order left, right. The base can
    //! also have casters, which push nothing and are not in the table.
    //! @param p_radius Radius of both wheels.
    //! @param p_track Distance between the two wheels.
    //! @param p_axle Position of the middle of the axle along X of the base
    //!   (negative: the axle is behind the origin of the base).
    // ------------------------------------------------------------------------
    [[nodiscard]] static Result<WheelLayout>
    differential(Length p_radius, Length p_track, Length p_axle = Length(0.0));

    // ------------------------------------------------------------------------
    //! Four Mecanum wheels in the X layout (the rollers seen from above draw
    //! an X), in the order front left, front right, rear left, rear right.
    //! @param p_radius Rolling radius of the wheels.
    //! @param p_half_length Distance from the centre to the front axle.
    //! @param p_half_track Distance from the centre to the left wheels.
    // ------------------------------------------------------------------------
    [[nodiscard]] static Result<WheelLayout>
    mecanum(Length p_radius, Length p_half_length, Length p_half_track);

    // ------------------------------------------------------------------------
    //! Three omni wheels at 0°, 120° and 240° around the centre (Kiwi), in
    //! the order front, rear left, rear right. A positive speed turns the
    //! base anticlockwise seen from above.
    //! @param p_radius Rolling radius of the wheels.
    //! @param p_distance Distance from the centre to each contact point.
    // ------------------------------------------------------------------------
    [[nodiscard]] static Result<WheelLayout> kiwi(Length p_radius,
                                                  Length p_distance);

    // ------------------------------------------------------------------------
    //! Speed of each wheel joint that makes the base move at @p p_velocity
    //! (the inverse kinematics of the base). Call it at each control period.
    //! @param p_velocity Velocity of the base, in the frame of the base.
    //! @param p_speeds One speed per wheel, written in the order of the table.
    //! @throws std::invalid_argument if @p p_speeds has not one element per
    //!   wheel (a mistake in the code).
    // ------------------------------------------------------------------------
    void toWheelSpeeds(PlanarVelocity const& p_velocity,
                       std::span<AngularVelocity> p_speeds) const
    {
        checkSize(p_speeds.size());
        writeWheelSpeeds(p_velocity, p_speeds);
    }

    // ------------------------------------------------------------------------
    //! Velocity of the base that the measured wheel speeds give (the
    //! odometry, or the motion of a simulated base). Call it at each control
    //! period. When the wheels disagree (a slip, a blocked wheel), the
    //! result is the least squares fit of all of them.
    //! @param p_speeds One measured speed per wheel joint.
    //! @throws std::invalid_argument if @p p_speeds has not one element per
    //!   wheel (a mistake in the code).
    // ------------------------------------------------------------------------
    [[nodiscard]] PlanarVelocity
    toBaseVelocity(std::span<AngularVelocity const> p_speeds) const
    {
        checkSize(p_speeds.size());
        return readBaseVelocity(p_speeds);
    }

    // ------------------------------------------------------------------------
    //! Velocity of the base when the wheels are not all trusted the same: a
    //! wheel whose motor has no torque turns as the others push the base, so
    //! its speed says little. Allocates nothing: call it at each period.
    //! @param p_speeds One measured speed per wheel joint.
    //! @param p_weights One weight per wheel: 1 for a wheel that pushes, a
    //!   small value (1e-4) for a free wheel. A weight of zero or less is
    //!   taken as 1e-6, so that the answer stays defined. The rule of no side
    //!   slip of a normal wheel keeps its full weight.
    //! @throws std::invalid_argument if a span has not one element per wheel.
    // ------------------------------------------------------------------------
    [[nodiscard]] PlanarVelocity
    toBaseVelocity(std::span<AngularVelocity const> p_speeds,
                   std::span<double const> p_weights) const
    {
        checkSize(p_speeds.size());
        checkSize(p_weights.size());
        return readWeightedVelocity(p_speeds, p_weights);
    }

    //! @return True when the base can move in any direction without a turn
    //!   first: every wheel is an omni or Mecanum wheel.
    [[nodiscard]] bool isHolonomic() const noexcept;

    //! @return The number of wheels, the size of the spans of speeds.
    [[nodiscard]] std::size_t countWheels() const noexcept
    {
        return m_count;
    }

    //! @return The wheel at @p p_index, as given to @ref create.
    [[nodiscard]] Wheel const& getWheel(std::size_t p_index) const
    {
        if (p_index >= m_count)
        {
            raise<std::out_of_range>("WheelLayout: no wheel at this index");
        }
        return m_wheels[p_index];
    }

private:

    WheelLayout() = default;

    //! Raises if a span of speeds has not one element per wheel.
    void checkSize(std::size_t p_size) const
    {
        if (p_size != m_count)
        {
            raise<std::invalid_argument>(
                "WheelLayout: the span of speeds needs one element per wheel");
        }
    }

    void writeWheelSpeeds(PlanarVelocity const& p_velocity,
                          std::span<AngularVelocity> p_speeds) const noexcept;
    [[nodiscard]] PlanarVelocity
    readBaseVelocity(std::span<AngularVelocity const> p_speeds) const noexcept;
    [[nodiscard]] PlanarVelocity
    readWeightedVelocity(std::span<AngularVelocity const> p_speeds,
                         std::span<double const> p_weights) const noexcept;

    std::array<Wheel, MAX_WHEELS> m_wheels{};
    std::size_t m_count = 0;
    //! Rim speed per unit of each velocity: [wheel][forward, lateral, yaw].
    std::array<std::array<double, 3>, MAX_WHEELS> m_rows{};
    //! Side speed of the contact point of a fixed wheel (zero rows for the
    //! omni wheels): the rule of no side slip.
    std::array<std::array<double, 3>, MAX_WHEELS> m_sides{};
    //! Least squares solution, wheel part: velocity = m_solve × rim speeds.
    std::array<std::array<double, MAX_WHEELS>, 3> m_solve{};
};

// ----------------------------------------------------------------------------
//! Scales all the wheel speeds by one factor so that none goes above
//! @p p_limit. The base then keeps its direction of motion and turns less
//! fast instead of drifting, as it would if each wheel were clipped alone.
//! Allocates nothing: call it at each control period.
//! @param p_speeds Speeds of the wheels, changed in place.
//! @param p_limit Highest speed of a wheel, above zero.
//! @return The factor applied: 1 when no wheel was too fast.
// ----------------------------------------------------------------------------
double limitWheelSpeeds(std::span<AngularVelocity> p_speeds,
                        AngularVelocity p_limit) noexcept;

// ----------------------------------------------------------------------------
//! Pose of a base after @p p_dt at a constant velocity (an exact arc, not
//! a straight step: the error does not grow with the turn rate). For a base
//! on a flat floor: the result keeps the height and turns about Z only.
//! Allocates nothing: call it at each control period.
//! @param p_pose Pose of the base in the world.
//! @param p_velocity Velocity of the base, in the frame of the base.
//! @param p_dt Duration of the step.
// ----------------------------------------------------------------------------
[[nodiscard]] Pose integrate(Pose const& p_pose,
                             PlanarVelocity const& p_velocity,
                             Seconds p_dt) noexcept;

} // namespace robotik
