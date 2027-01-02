// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Joints.hpp
//! Reads and commands the moving connections of one robot, called joints. It
//! also stores their limits and motor settings.
//!
//! The same joints have two views:
//! @li @ref robotik::JointSet stores one array per measured or commanded
//! quantity, indexed by @ref robotik::JointId. Motor calculations can read them
//! at 1 kHz.
//! @li Compages components on robot parts store model limits and a copy of the
//! measured state for the view and Inspector. @ref robotik::RobotRuntime
//! updates this copy after each step.
//! JointSet does not store world objects, so skills cannot use it to access the
//! simulator.
//!
//! Joint commands use SI types. A turning joint has a @ref robotik::Revolute
//! handle and uses @c Radians, @c AngularVelocity and @c Torque. A sliding
//! joint has a @ref robotik::Prismatic handle and uses @c Length, @c
//! LinearVelocity and @c Force. Algorithms that process both kinds use @ref
//! robotik::JointId and each joint base unit, radians or metres. Pinocchio and
//! MuJoCo use the same convention.
//!
//! @par Contract
//! - Promises: positions, velocities and efforts are in SI units; a typed
//!   handle (@ref robotik::Revolute, @ref robotik::Prismatic) cannot be used
//!   with the wrong unit.
//! - Expects: names found once (@c requireRevolute, @c requirePrismatic,
//!   @c require), then the handles used in loops.
//! - Errors: an unknown name, or a revolute name asked as prismatic, throws
//!   @c std::invalid_argument: it is a mistake in the code.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Raise.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Hal/JointTypes.hpp"
#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/Resources.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Units of a joint, found from the unit of its position (the same three
//! units as the Compages joint states).
//!
//! @code
//! using V = robotik::VelocityOf<Radians>; // AngularVelocity
//! using E = robotik::EffortOf<Length>;    // Force
//! @endcode
//!
//! @tparam Position @c Radians or @c Length.
// ****************************************************************************
template <class Position>
struct JointUnits;

// ****************************************************************************
//! Units of a joint that turns: rad, rad/s, N.m.
// ****************************************************************************
template <>
struct JointUnits<Radians>
{
    using Velocity = AngularVelocity;         //!< Speed unit.
    using Acceleration = AngularAcceleration; //!< Acceleration unit.
    using Jerk = AngularJerk;                 //!< Jerk unit.
    using Effort = Torque;                    //!< Effort unit.
};

// ****************************************************************************
//! Units of a joint that slides: m, m/s, N.
// ****************************************************************************
template <>
struct JointUnits<Length>
{
    using Velocity = LinearVelocity;         //!< Speed unit.
    using Acceleration = LinearAcceleration; //!< Acceleration unit.
    using Jerk = LinearJerk;                 //!< Jerk unit.
    using Effort = Force;                    //!< Effort unit.
};

//! Speed unit of a joint whose position is @p Position.
template <class Position>
using VelocityOf = typename JointUnits<Position>::Velocity;
//! Acceleration unit of a joint whose position is @p Position.
template <class Position>
using AccelerationOf = typename JointUnits<Position>::Acceleration;
//! Jerk unit of a joint whose position is @p Position.
template <class Position>
using JerkOf = typename JointUnits<Position>::Jerk;
//! Effort unit of a joint whose position is @p Position.
template <class Position>
using EffortOf = typename JointUnits<Position>::Effort;

// ****************************************************************************
//! Joint limits. The position, speed and effort come from the robot model
//! file (URDF); the acceleration and the jerk, which a URDF does not give,
//! from the world file (`joints:` of a robot). An infinite value means there
//! is no limit: a move then uses the cautious values of @ref limitsOf.
//!
//! @code
//! robotik::RevoluteLimits const l = joints.limits(elbow);
//! Radians const middle = 0.5 * (l.lower + l.upper);
//! @endcode
//!
//! @tparam Position @c Radians or @c Length.
// ****************************************************************************
template <class Position>
struct JointLimits
{
    //! Lowest position.
    Position lower{ -std::numeric_limits<double>::infinity() };
    //! Highest position.
    Position upper{ std::numeric_limits<double>::infinity() };
    //! Largest speed, in both directions.
    VelocityOf<Position> velocity{ std::numeric_limits<double>::infinity() };
    //! Largest acceleration, in both directions.
    AccelerationOf<Position> acceleration{
        std::numeric_limits<double>::infinity()
    };
    //! Largest jerk (how fast the acceleration changes), in both directions.
    JerkOf<Position> jerk{ std::numeric_limits<double>::infinity() };
    //! Largest torque or force, in both directions.
    EffortOf<Position> effort{ std::numeric_limits<double>::infinity() };
};

// ----------------------------------------------------------------------------
//! Tells whether a position can be clamped to the limits: a continuous
//! joint (a wheel) has none.
//! @param p_limits Limits of a joint.
//! @return True when the position range is finite and not empty.
// ----------------------------------------------------------------------------
template <class Position>
[[nodiscard]] bool isBounded(JointLimits<Position> const& p_limits)
{
    return p_limits.upper > p_limits.lower &&
           p_limits.upper.value() < std::numeric_limits<double>::infinity();
}

//! Limits of a joint that turns.
using RevoluteLimits = JointLimits<Radians>;
//! Limits of a joint that slides.
using PrismaticLimits = JointLimits<Length>;

// ****************************************************************************
//! Tuning of the small loop that drives one motor (a PD loop: a spring
//! toward the target, plus a damper). The units depend on the kind of the
//! joint, so the fields stay plain numbers.
//!
//! @code
//! robotik::JointGains& g = joints.gains(joints.require("joint1"));
//! g.kp = 300.0;   // stiffer
//! g.kd = 20.0;
//! g.speed_ratio = std::numeric_limits<double>::infinity(); // no slew
//! @endcode
// ****************************************************************************
struct JointGains
{
    //! Stiffness of the position loop (N.m/rad or N/m).
    double kp = 150.0;
    //! Damping of the position loop (N.m.s/rad or N.s/m).
    double kd = 15.0;
    //! Largest speed of the reference, as a fraction of the speed limit.
    //! Infinity: the reference jumps to the target at once (targets that
    //! are already smooth, for example from a learned policy).
    double speed_ratio = 0.5;
    //! Gain of the velocity loop (N.m.s/rad or N.s/m).
    double velocity_kp = 5.0;
};

//! Largest speed (rad/s or m/s) at which a joint counts as arrived, by
//! default (see @ref JointSet::hasReached). A plain number: the unit
//! depends on the kind of the joint.
inline constexpr double SETTLED_SPEED = 0.05;

// ****************************************************************************
//! Arrival thresholds for a group containing turning and sliding joints.
//! Each kind has its own distance and speed units.
//! @code
//! robotik::JointTolerance tolerance;
//! tolerance.angle = Radians(0.02);
//! tolerance.length = Length(0.001);
//! @endcode
// ****************************************************************************
struct JointTolerance
{
    Radians angle{ 0.01 };                          //!< Allowed angular error.
    Length length{ 0.01 };                          //!< Allowed linear error.
    AngularVelocity angular_speed{ SETTLED_SPEED }; //!< Settled turn rate.
    LinearVelocity linear_speed{ SETTLED_SPEED };   //!< Settled linear speed.
};

// ****************************************************************************
//! A position of the robot, joint by joint: a home, the targets of a move.
//! Write it with @ref set: the unit of the value chooses the table.
//!
//! Why two tables: the unit of a joint depends on its kind, an angle for a
//! joint that turns, a length for a joint that slides. One table of
//! @c double would let a length be given to a joint that turns. Here a
//! value of @ref angles is always @c Radians and a value of @ref lengths
//! always @c Length: the type of a value cannot change afterwards.
//!
//! A name alone cannot tell whether a joint turns or slides. The robot must
//! check the chosen table. @ref RobotRuntime::hold throws for the wrong kind.
//! The world reader uses the joint kind from the URDF through @ref
//! readJointTypes. @c MoveJointsSkill reports failure for a mismatch.
//!
//! @code
//! using namespace robotik::literals;
//! robotik::JointPosture home;
//! home.set("joint2", 0.3_rad);   // a joint that turns
//! home.set("finger", 0.02_m);    // a joint that slides
//! runtime.hold(home);
//! @endcode
// ****************************************************************************
struct JointPosture
{
    //! Joints that turn (revolute, continuous): name to angle.
    std::unordered_map<std::string, Radians> angles{};
    //! Joints that slide (prismatic): name to length.
    std::unordered_map<std::string, Length> lengths{};

    // -------------------------------------------------------------------------
    //! Gives its angle to a joint that turns. A second call replaces the value.
    //! @param p_joint Joint name in the URDF.
    //! @param p_angle Angle.
    //! @return This posture, to write several joints in one expression.
    // -------------------------------------------------------------------------
    JointPosture& set(std::string const& p_joint, Radians p_angle)
    {
        lengths.erase(p_joint);
        angles[p_joint] = p_angle;
        return *this;
    }

    // -------------------------------------------------------------------------
    //! Gives its length to a joint that slides.
    //! @copydetails set(std::string const&, Radians)
    // -------------------------------------------------------------------------
    JointPosture& set(std::string const& p_joint, Length p_length)
    {
        angles.erase(p_joint);
        lengths[p_joint] = p_length;
        return *this;
    }
};

// ----------------------------------------------------------------------------
//! @return True when the posture names no joint: the robot keeps where it
//!   is.
// ----------------------------------------------------------------------------
[[nodiscard]] inline bool isEmpty(JointPosture const& p_posture)
{
    return p_posture.angles.empty() && p_posture.lengths.empty();
}

// ****************************************************************************
//! @brief The largest acceleration and jerk of some joints, by name.
//!
//! Why: a URDF file gives the speed of a joint, never its acceleration nor
//! its jerk. Without them the planner derives cautious values from the
//! speed (@ref limitsOf). A world file gives the real ones (the data sheet
//! of the motor) in its @c joints: section; the cell writes them on the
//! joints with @ref JointSet::setRateLimits.
//!
//! Limits: a joint not named, or a value left infinite, keeps the value of
//! the model, or the estimate.
//!
//! @code
//! robotik::JointRateLimits rates;
//! rates.angles["joint1"] = { robotik::AngularAcceleration(5.0),
//!                            robotik::AngularJerk(50.0) };
//! @endcode
// ****************************************************************************
struct JointRateLimits
{
    //! Acceleration and jerk of one joint, in its unit.
    template <class Position>
    struct Of
    {
        AccelerationOf<Position> acceleration{
            std::numeric_limits<double>::infinity()
        };
        JerkOf<Position> jerk{ std::numeric_limits<double>::infinity() };
    };

    //! Joints that turn: name to their limits.
    std::unordered_map<std::string, Of<Radians>> angles{};
    //! Joints that slide: name to their limits.
    std::unordered_map<std::string, Of<Length>> lengths{};
};

// ----------------------------------------------------------------------------
//! Read the joint names and kinds from a robot model file without building the
//! robot. File readers use this to distinguish angle values from length values
//! in a @ref JointPosture.
//! @param p_urdf URDF file.
//! @return Joint name to kind, or why the file cannot be read.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::unordered_map<std::string, JointType>>
readJointTypes(std::filesystem::path const& p_urdf);

// ****************************************************************************
//! The name of a joint and the handle to fill (see @ref bindJoints). The type
//! of the handle says whether the joint must turn or slide.
// ****************************************************************************
struct JointBinding
{
    //! @param p_name Joint name in the URDF.
    //! @param p_handle Filled by @ref bindJoints; it must outlive the call.
    JointBinding(std::string_view p_name, Revolute& p_handle)
        : name(p_name), turns(&p_handle)
    {
    }

    //! @copydoc JointBinding(std::string_view, Revolute&)
    JointBinding(std::string_view p_name, Prismatic& p_handle)
        : name(p_name), slides(&p_handle)
    {
    }

    std::string_view name;       //!< Joint name.
    Revolute* turns = nullptr;   //!< Handle to fill, or null.
    Prismatic* slides = nullptr; //!< Handle to fill, or null.
};

class JointSet;

// ----------------------------------------------------------------------------
//! Finds several joints at once, by their names, before the robot moves.
//!
//! Why: a program that looks for its joints one by one stops at the first
//! wrong name. This function checks them all and says all that is wrong. The
//! loop then uses the handles, without a name and without a search.
//! @c robotik-gen writes the call for a robot known at the build
//! (doc/guides/compile-a-robot.md).
//!
//! @code
//! robotik::Revolute shoulder;
//! robotik::Prismatic rail;
//! ROBOTIK_TRY(robotik::bindJoints(robot.joints(),
//!                                 { { "shoulder", shoulder },
//!                                   { "rail", rail } }));
//! @endcode
//! @param p_joints Joints of the robot.
//! @param p_bindings Names and handles.
//! @return Every joint that is missing or of the other kind; no handle is then
//!   filled.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void>
bindJoints(JointSet const& p_joints,
           std::initializer_list<JointBinding> p_bindings);

// ****************************************************************************
//! All the joints of a robot: what they measure and what they are told.
//!
//! Why: a skill sends commands to the joints and reads what they measure,
//! in the same way on a simulated arm and on a real one. A skill cannot
//! write a measurement, a home or a placed position: these methods are
//! private, and only the @ref RobotRuntime reaches them. So a skill cannot
//! lie to itself about where the arm is.
//!
//! How: a skill writes commands (@ref moveTo, @ref spin, @ref push). At each
//! physics step the backend runs @ref control, which turns each command
//! into a motor effort, then writes the measurements with
//! @ref RobotRuntime::measureJoint.
//!
//! Fast data: one array per quantity (structure of arrays), so a loop over
//! all the joints reads memory in order. Find a handle once by its name,
//! then use the handle at every step.
//!
//! @code
//! robotik::JointSet& joints = robot.joints();
//! // Once: find the joints by their names.
//! robotik::Revolute const elbow = joints.requireRevolute("joint3");
//! robotik::Revolute const wheel = joints.requireRevolute("left_wheel_joint");
//! // At each step: send the commands, then read when the move is done.
//! joints.moveTo(elbow, Radians(0.8));
//! joints.spin(wheel, AngularVelocity(3.0));
//! if (joints.hasReached(elbow, Radians(0.01))) { ... }
//! @endcode
// ****************************************************************************
class JointSet
{
    // The runtime writes what is measured (the backend through
    // RobotRuntime::measureJoint, the reset); a skill only commands.
    friend class Robot;
    friend class RobotRuntime;
    // Runs the joint loops on a copy, in the thread of the motors.
    friend class ThreadedBackend;
    // The actuators say which resource guards their joints.
    friend class Actuator;
    // What the libraries and the tests use, and a program does not.
    friend struct JointInternals;

public:

    // -------------------------------------------------------------------------
    //! Servos a joint toward a position (position mode). The reference
    //! moves toward the target at @ref JointGains::speed_ratio of the speed
    //! limit, so the joint does not jump; the effort is clamped to the
    //! limit.
    //! @param p_joint Joint that turns or slides.
    //! @param p_position Target position.
    //! @throws std::logic_error when another skill holds the actuator of
    //!   the joint (see @ref ResourceManager::checkWrite).
    // -------------------------------------------------------------------------
    template <class Position>
    void moveTo(JointHandle<Position> p_joint, Position p_position)
    {
        moveTo(idOf(p_joint), p_position.value());
    }

    // -------------------------------------------------------------------------
    //! Tells whether a move is done. A joint that passes through its target
    //! at full speed has not arrived: it also has to be slow enough to stay
    //! there.
    //! @param p_joint Joint that turns or slides.
    //! @param p_tolerance Largest accepted error.
    //! @param p_speed Largest accepted speed (absolute value).
    //! @return True in position or track mode once |position - target| <=
    //!   @p_tolerance and |velocity| <= @p_speed; false in the other modes.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] bool hasReached(JointHandle<Position> p_joint,
                                  Position p_tolerance,
                                  VelocityOf<Position> p_speed =
                                      VelocityOf<Position>(SETTLED_SPEED)) const
    {
        return hasReached(
            idOf(p_joint), p_tolerance.value(), p_speed.value());
    }

    // -------------------------------------------------------------------------
    //! Turns a joint at a constant speed (velocity mode), for example a
    //! wheel. The joint keeps the speed until the next command.
    //! @param p_joint Joint that turns or slides.
    //! @param p_velocity Target speed.
    // -------------------------------------------------------------------------
    template <class Position>
    void spin(JointHandle<Position> p_joint, VelocityOf<Position> p_velocity)
    {
        spin(idOf(p_joint), p_velocity.value());
    }

    // -------------------------------------------------------------------------
    //! Applies a torque or a force with no loop (effort mode): for a learned
    //! policy, or a joint that must give way.
    //! @param p_joint Joint that turns or slides.
    //! @param p_effort Torque or force; @ref control clamps it to the limit.
    // -------------------------------------------------------------------------
    template <class Position>
    void push(JointHandle<Position> p_joint, EffortOf<Position> p_effort)
    {
        push(idOf(p_joint), p_effort.value());
    }

    // -------------------------------------------------------------------------
    //! Follows a reference given at each step (track mode), for a path that
    //! the program computes. See the version with an index for the details.
    //! @param p_joint Joint that turns or slides.
    //! @param p_position Reference position for the end of the step.
    //! @param p_velocity Reference speed.
    //! @param p_acceleration Reference acceleration.
    // -------------------------------------------------------------------------
    template <class Position>
    void follow(JointHandle<Position> p_joint,
                Position p_position,
                VelocityOf<Position> p_velocity,
                AccelerationOf<Position> p_acceleration =
                    AccelerationOf<Position>(0.0))
    {
        follow(idOf(p_joint),
               p_position.value(),
               p_velocity.value(),
               p_acceleration.value());
    }

    // -------------------------------------------------------------------------
    //! Servos a joint where it is now: the end of a move, a brake.
    //! @param p_joint Joint that turns or slides.
    // -------------------------------------------------------------------------
    template <class Position>
    void hold(JointHandle<Position> p_joint)
    {
        hold(idOf(p_joint));
    }

    // -------------------------------------------------------------------------
    //! Removes any effort on a joint: it becomes free and falls with
    //! gravity.
    //! @param p_joint Joint that turns or slides.
    // -------------------------------------------------------------------------
    template <class Position>
    void release(JointHandle<Position> p_joint)
    {
        release(idOf(p_joint));
    }

    // -------------------------------------------------------------------------
    //! Follows a reference given at each step (track mode), for a move
    //! computed in advance (@ref MotionPlayer). The reference is used as
    //! given, with no rate limit: a profile computed under the limits is
    //! the profile the motor gets. Its speed and its acceleration enter
    //! the loop, so the error does not grow with the speed:
    //! effort = M qdd_ref + kp (position - measured) + kd (velocity -
    //! measured speed) + bias, where M is the mass matrix the backend
    //! measured and bias the gravity compensation.
    //! Call it at each step; the reference is for the end of the step.
    //! When no call comes for longer than the time between the last two
    //! calls (a move that ended in its zone, a skill that stopped), the
    //! joint brakes its reference to zero speed under its acceleration
    //! limit (or its speed reached in 0.4 s): it never keeps a speed that
    //! nobody gives.
    //! @param p_id Joint.
    //! @param p_position Reference position (rad or m).
    //! @param p_velocity Reference speed (rad/s or m/s).
    //! @param p_acceleration Reference acceleration (rad/s² or m/s²): the
    //!   feedforward of the loop, and the start of the next move (see
    //!   @ref commandedState).
    //! @throws std::logic_error when another skill holds the actuator of
    //!   the joint (see @ref ResourceManager::checkWrite).
    // -------------------------------------------------------------------------
    void follow(JointId p_id,
                double p_position,
                double p_velocity,
                double p_acceleration = 0.0);

    // -------------------------------------------------------------------------
    //! @ref moveTo for code that walks joints of both kinds.
    //! @param p_id Joint.
    //! @param p_position Target in the unit of the joint (rad or m).
    // -------------------------------------------------------------------------
    void moveTo(JointId p_id, double p_position);

    // -------------------------------------------------------------------------
    //! Servos every joint toward its own position at once: the answer of
    //! @c Robot::inverseKinematics, or @ref positions kept earlier.
    //! @code
    //! if (auto const q = robot.inverseKinematics(robot.tool(), goal))
    //!     robot.joints().moveTo(*q);
    //! @endcode
    //! @param p_positions One position per joint, indexed by @ref JointId,
    //!   in the unit of each joint (rad or m).
    //! @throws std::invalid_argument when there is not one position per
    //!   joint.
    //! @throws std::logic_error when another skill holds the actuator of a
    //!   joint (see @ref ResourceManager::checkWrite).
    // -------------------------------------------------------------------------
    void moveTo(std::span<double const> p_positions)
    {
        if (p_positions.size() != countJoints())
        {
            raise<std::invalid_argument>(
                "moveTo: " + std::to_string(p_positions.size()) +
                " positions given for " + std::to_string(countJoints()) +
                " joints");
        }
        for (JointId id = 0; id < p_positions.size(); ++id)
        {
            moveTo(id, p_positions[id]);
        }
    }

    // -------------------------------------------------------------------------
    //! @ref hasReached for code that walks joints of both kinds.
    //! @param p_id Joint.
    //! @param p_tolerance Largest error (rad or m).
    //! @param p_speed Largest speed (rad/s or m/s).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasReached(JointId p_id,
                                  double p_tolerance,
                                  double p_speed = SETTLED_SPEED) const;

    // -------------------------------------------------------------------------
    //! @ref spin for code that walks joints of both kinds.
    //! @param p_id Joint.
    //! @param p_velocity Target speed (rad/s or m/s).
    // -------------------------------------------------------------------------
    void spin(JointId p_id, double p_velocity);

    //! Checks the thresholds for the kind of this joint.
    [[nodiscard]] bool hasReached(JointId p_id,
                                  JointTolerance const& p_tolerance) const
    {
        return isPrismatic(p_id)
                   ? hasReached(p_id,
                                p_tolerance.length.value(),
                                p_tolerance.linear_speed.value())
                   : hasReached(p_id,
                                p_tolerance.angle.value(),
                                p_tolerance.angular_speed.value());
    }

    // -------------------------------------------------------------------------
    //! @ref push for code that walks joints of both kinds.
    //! @param p_id Joint.
    //! @param p_effort Torque or force (N.m or N).
    // -------------------------------------------------------------------------
    void push(JointId p_id, double p_effort);

    // -------------------------------------------------------------------------
    //! Servos a joint where it is now: the end of a move, a brake.
    //! @param p_id Joint.
    // -------------------------------------------------------------------------
    void hold(JointId p_id);

    // -------------------------------------------------------------------------
    //! Stops a joint whose actuator failed. Call it at each step while the fault
    //! lasts: the joint stays where it was at the first call, and does not
    //! follow its own small errors.
    //!
    //! A joint that goes to a position, turns at a speed or pushes holds where it
    //! is. A planned move (@c JointMode::Track) brakes by itself when nobody
    //! continues it. A free joint stays free: a person may have it in hand.
    //! @param p_id Joint.
    // -------------------------------------------------------------------------
    void stop(JointId p_id) noexcept;

    // -------------------------------------------------------------------------
    //! Servos every joint where it is now (a failed group of joints brakes
    //! with it).
    // -------------------------------------------------------------------------
    void hold();

    // -------------------------------------------------------------------------
    //! Removes any effort on a joint: it becomes free and falls with
    //! gravity.
    //! @param p_id Joint.
    // -------------------------------------------------------------------------
    void release(JointId p_id);

    // -------------------------------------------------------------------------
    //! Finds a joint that turns, once, for code that commands it at every
    //! step.
    //! @param p_name Joint name in the URDF.
    //! @return The handle.
    //! @throws std::invalid_argument if the name is unknown or the joint
    //!   slides.
    // -------------------------------------------------------------------------
    [[nodiscard]] Revolute requireRevolute(std::string_view p_name) const
    {
        return requireRevolute(require(p_name));
    }

    // -------------------------------------------------------------------------
    //! Finds a joint that slides, once, for code that commands it at every
    //! step.
    //! @param p_name Joint name in the URDF.
    //! @return The handle.
    //! @throws std::invalid_argument if the name is unknown or the joint
    //!   turns.
    // -------------------------------------------------------------------------
    [[nodiscard]] Prismatic requirePrismatic(std::string_view p_name) const
    {
        return requirePrismatic(require(p_name));
    }

    // -------------------------------------------------------------------------
    //! Gives the typed handle of a joint met in a loop over the ids.
    //! @param p_id Joint.
    //! @return The handle.
    //! @throws std::invalid_argument if the joint slides.
    // -------------------------------------------------------------------------
    [[nodiscard]] Revolute requireRevolute(JointId p_id) const
    {
        if (p_id >= countJoints() || isPrismatic(p_id))
        {
            raise<std::invalid_argument>("Joint " + std::to_string(p_id) +
                                         " is not revolute");
        }
        return { p_id, m_owner };
    }

    // -------------------------------------------------------------------------
    //! Gives the typed handle of a joint met in a loop over the ids.
    //! @param p_id Joint.
    //! @return The handle.
    //! @throws std::invalid_argument if the joint turns.
    // -------------------------------------------------------------------------
    [[nodiscard]] Prismatic requirePrismatic(JointId p_id) const
    {
        if (p_id >= countJoints() || !isPrismatic(p_id))
        {
            raise<std::invalid_argument>("Joint " + std::to_string(p_id) +
                                         " is not prismatic");
        }
        return { p_id, m_owner };
    }

    // -------------------------------------------------------------------------
    //! Finds a joint whose name may be missing (a joint named in a file).
    //! @param p_name Joint name in the URDF.
    //! @return The joint, or @ref NO_JOINT.
    // -------------------------------------------------------------------------
    [[nodiscard]] JointId find(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! Finds a joint of either kind by a name written in the code.
    //! @param p_name Joint name in the URDF.
    //! @return The joint.
    //! @throws std::invalid_argument if the name is unknown.
    // -------------------------------------------------------------------------
    [[nodiscard]] JointId require(std::string_view p_name) const
    {
        JointId const id = find(p_name);
        if (id == NO_JOINT)
        {
            raise<std::invalid_argument>("Unknown joint '" +
                                         std::string(p_name) + "'");
        }
        return id;
    }

    // -------------------------------------------------------------------------
    //! @return Where the joint is now, as the encoder measured it.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] Position position(JointHandle<Position> p_joint) const
    {
        return Position(m_positions[idOf(p_joint)]);
    }

    // -------------------------------------------------------------------------
    //! @return How fast the joint moves now, as measured.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] VelocityOf<Position>
    velocity(JointHandle<Position> p_joint) const
    {
        return VelocityOf<Position>(m_velocities[idOf(p_joint)]);
    }

    // -------------------------------------------------------------------------
    //! @return The torque or force that the last @ref control asked of the
    //!   motor.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] EffortOf<Position>
    effort(JointHandle<Position> p_joint) const
    {
        return EffortOf<Position>(m_efforts[idOf(p_joint)]);
    }

    // -------------------------------------------------------------------------
    //! @return The position that the @c Home skill and a reset go back to.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] Position home(JointHandle<Position> p_joint) const
    {
        return Position(m_homes[idOf(p_joint)]);
    }

    // -------------------------------------------------------------------------
    //! @return Joint limits from the robot model, with the joint units. Use
    //! them to limit a target before @ref moveTo.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] JointLimits<Position>
    limits(JointHandle<Position> p_joint) const
    {
        Bounds const& bounds = m_bounds[idOf(p_joint)];
        return { Position(bounds.lower),
                 Position(bounds.upper),
                 VelocityOf<Position>(bounds.velocity),
                 AccelerationOf<Position>(bounds.acceleration),
                 JerkOf<Position>(bounds.jerk),
                 EffortOf<Position>(bounds.effort) };
    }

    // -------------------------------------------------------------------------
    //! Gives the largest acceleration and jerk of a joint, which the robot
    //! model does not give (the world file, a data sheet). The planner reads
    //! them through @ref limitsOf. An infinite value keeps the current one.
    //! @throws std::invalid_argument for a value that is not positive.
    // -------------------------------------------------------------------------
    template <class Position>
    void setRateLimits(JointHandle<Position> p_joint,
                       AccelerationOf<Position> p_acceleration,
                       JerkOf<Position> p_jerk)
    {
        JointId const id = idOf(p_joint);
        double const acceleration = p_acceleration.value();
        double const jerk = p_jerk.value();
        if (!(acceleration > 0.0) || !(jerk > 0.0))
        {
            raise<std::invalid_argument>("setRateLimits: the acceleration and "
                                        "the jerk of '" +
                                        m_names[id] +
                                        "' must be positive");
        }
        Bounds& bounds = m_bounds[id];
        if (std::isfinite(acceleration))
        {
            bounds.acceleration = acceleration;
        }
        if (std::isfinite(jerk))
        {
            bounds.jerk = jerk;
        }
    }

    // -------------------------------------------------------------------------
    //! @return The measured position of joint @p_id, in its unit (rad or m).
    // -------------------------------------------------------------------------
    [[nodiscard]] double position(JointId p_id) const
    {
        return m_positions[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The measured speed of joint @p_id (rad/s or m/s).
    // -------------------------------------------------------------------------
    [[nodiscard]] double velocity(JointId p_id) const
    {
        return m_velocities[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The effort of joint @p_id at the last @ref control (N.m or N).
    // -------------------------------------------------------------------------
    [[nodiscard]] double effort(JointId p_id) const
    {
        return m_efforts[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The home position of joint @p_id (rad or m).
    // -------------------------------------------------------------------------
    [[nodiscard]] double home(JointId p_id) const
    {
        return m_homes[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The measured positions of all the joints, indexed by
    //!   @ref JointId: the start of an inverse kinematics search.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double const> positions() const
    {
        return m_positions;
    }

    // -------------------------------------------------------------------------
    //! @return The measured speeds of all the joints, indexed by
    //!   @ref JointId.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double const> velocities() const
    {
        return m_velocities;
    }

    // -------------------------------------------------------------------------
    //! @return The efforts of the last @ref control, indexed by
    //!   @ref JointId: what the backend applies to the motors.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double const> efforts() const
    {
        return m_efforts;
    }

    // -------------------------------------------------------------------------
    //! @return Why the motor of joint @p_id is in fault, in words for the
    //!   operator ("too hot"); empty when it works (@ref RobotIo::measureFault).
    // -------------------------------------------------------------------------
    [[nodiscard]] char const* fault(JointId p_id) const
    {
        return m_faults[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return True when the motor of joint @p_id is in fault.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasFault(JointId p_id) const
    {
        return m_faults[p_id][0] != '\0';
    }

    // -------------------------------------------------------------------------
    //! @return Joint name from the model file, for messages and saved files.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& name(JointId p_id) const
    {
        return m_names[p_id];
    }

    // -------------------------------------------------------------------------
    //! @copydoc name(JointId)
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] std::string const& name(JointHandle<Position> p_joint) const
    {
        return m_names[idOf(p_joint)];
    }

    // -------------------------------------------------------------------------
    //! @return The kind of joint @p_id: it gives the unit of its values.
    // -------------------------------------------------------------------------
    [[nodiscard]] JointType type(JointId p_id) const
    {
        return m_types[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return True when joint @p_id slides (its unit is m, not rad).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isPrismatic(JointId p_id) const
    {
        return m_types[p_id] == JointType::Prismatic;
    }

    // -------------------------------------------------------------------------
    //! @return How @ref control reads the command of joint @p_id: a
    //!   position, a speed or an effort.
    // -------------------------------------------------------------------------
    [[nodiscard]] JointMode mode(JointId p_id) const
    {
        return m_modes[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The last command of joint @p_id, in the unit of its
    //!   @ref mode (a position, a speed or an effort; the reference
    //!   position in track mode).
    // -------------------------------------------------------------------------
    [[nodiscard]] double target(JointId p_id) const
    {
        return m_targets[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The reference speed of joint @p_id in track mode; zero in
    //!   the other modes.
    // -------------------------------------------------------------------------
    [[nodiscard]] double referenceVelocity(JointId p_id) const
    {
        return m_modes[p_id] == JointMode::Track ? m_reference_velocities[p_id]
                                                 : 0.0;
    }

    // -------------------------------------------------------------------------
    //! @return The reference acceleration of joint @p_id in track mode;
    //!   zero in the other modes.
    // -------------------------------------------------------------------------
    [[nodiscard]] double referenceAcceleration(JointId p_id) const
    {
        return m_modes[p_id] == JointMode::Track
                   ? m_reference_accelerations[p_id]
                   : 0.0;
    }

    // -------------------------------------------------------------------------
    //! @return The loop tuning of joint @p_id, writable: change it in place
    //!   before the first step (see @ref JointGains).
    // -------------------------------------------------------------------------
    [[nodiscard]] JointGains& gains(JointId p_id)
    {
        return m_gains[p_id];
    }

    // -------------------------------------------------------------------------
    //! @copydoc gains(JointId)
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] JointGains& gains(JointHandle<Position> p_joint)
    {
        return m_gains[idOf(p_joint)];
    }

    // -------------------------------------------------------------------------
    //! @return The number of moving joints: the ids go from 0 to this
    //!   number minus one.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t countJoints() const
    {
        return m_names.size();
    }

private:

    // -------------------------------------------------------------------------
    //! Limits in SI base units.
    // -------------------------------------------------------------------------
    struct Bounds
    {
        double lower;        //!< Lowest position.
        double upper;        //!< Highest position.
        double velocity;     //!< Largest speed.
        double acceleration; //!< Largest acceleration.
        double jerk;         //!< Largest jerk.
        double effort;       //!< Largest effort.
    };

    // -------------------------------------------------------------------------
    //! @return The index of a handle, once its owner is checked: an integer
    //!   compare. An empty handle has the owner zero, which no robot has. So the
    //!   index is always one of this robot, and of the right kind.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] JointId idOf(JointHandle<Position> p_joint) const
    {
        if (p_joint.m_owner != m_owner)
        {
            raise<std::logic_error>(p_joint
                                        ? "This joint handle comes from another "
                                          "robot: find the joint on this one"
                                        : "This joint handle is empty: find the "
                                          "joint first (requireRevolute, "
                                          "requirePrismatic or bindJoints)");
        }
        return p_joint.m_id;
    }

    // -------------------------------------------------------------------------
    //! @return A new number for a joint set, never zero. There are four billion
    //!   of them: a learning that opens a simulation each millisecond uses them
    //!   all after 49 days.
    // -------------------------------------------------------------------------
    [[nodiscard]] static std::uint32_t nextOwner() noexcept;

    // -------------------------------------------------------------------------
    //! Appends a joint that turns. The runtime calls it when it loads the
    //! URDF; a test calls it to build joints without a robot.
    //! @param p_name Joint name, unique in the robot.
    //! @param p_limits Position, speed and torque limits.
    //! @param p_continuous True for a joint without position limits (a
    //!   wheel).
    //! @return The handle of the new joint.
    //! @throws std::invalid_argument if the name is taken.
    // -------------------------------------------------------------------------
    Revolute add(std::string p_name,
                 RevoluteLimits const& p_limits,
                 bool p_continuous = false)
    {
        refuseDuplicate(p_name);
        return { append(std::move(p_name),
                        p_continuous ? JointType::Continuous
                                     : JointType::Revolute,
                        { p_limits.lower.value(),
                          p_limits.upper.value(),
                          p_limits.velocity.value(),
                          p_limits.acceleration.value(),
                          p_limits.jerk.value(),
                          p_limits.effort.value() }),
                 m_owner };
    }

    // -------------------------------------------------------------------------
    //! Appends a joint that slides (see the other @ref add).
    //! @param p_name Joint name, unique in the robot.
    //! @param p_limits Position, speed and force limits.
    //! @return The handle of the new joint.
    //! @throws std::invalid_argument if the name is taken.
    // -------------------------------------------------------------------------
    Prismatic add(std::string p_name, PrismaticLimits const& p_limits)
    {
        refuseDuplicate(p_name);
        return { append(std::move(p_name),
                        JointType::Prismatic,
                        { p_limits.lower.value(),
                          p_limits.upper.value(),
                          p_limits.velocity.value(),
                          p_limits.acceleration.value(),
                          p_limits.jerk.value(),
                          p_limits.effort.value() }),
                 m_owner };
    }

    // -------------------------------------------------------------------------
    //! Runs the loop of every joint once: turns each command into an effort,
    //! clamped to the limit (see @ref efforts). The backend calls it at
    //! each physics step, before it moves the joints.
    //! @param p_dt Duration of the physics step.
    // -------------------------------------------------------------------------
    void control(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! @return Lowest and highest position of joint @p_id, in its unit (rad or
    //!   m); infinite for a wheel. For a loop over joints of both kinds: with
    //!   a typed handle, use @ref limits.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::pair<double, double> range(JointId p_id) const
    {
        return { m_bounds[p_id].lower, m_bounds[p_id].upper };
    }

    // -------------------------------------------------------------------------
    //! Checks a computed position against the limits of a joint. An answer of
    //! the inverse kinematics may be a rounding error (1e-6) outside: it is
    //! moved to the limit, not refused.
    //! @param p_id Joint id.
    //! @param p_position Position, in the unit of the joint.
    //! @return The position to use, or nothing when it is outside.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<double> fitToRange(JointId p_id,
                                                   double p_position) const
    {
        constexpr double ROUNDING = 1e-6;
        auto const [lower, upper] = range(p_id);
        if (p_position < lower - ROUNDING || p_position > upper + ROUNDING)
        {
            return std::nullopt;
        }
        return std::min(std::max(p_position, lower), upper);
    }

    // -------------------------------------------------------------------------
    //! @return The resources of the actuators that move joint @p_id: a skill
    //!   that holds one of them alone may command it. Empty: any writer may.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<ResourceId const> guards(JointId p_id) const
    {
        return m_guards[p_id];
    }

    // -------------------------------------------------------------------------
    //! Among the actuators that move a joint, the one that moves the fewest
    //! joints: a fault or a move of the head then leaves the arms free, even
    //! when a group holds the whole body.
    //! @param p_id Joint id.
    //! @return Its resource, or @ref NO_RESOURCE when no actuator moves it.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceId findNarrowestGuard(JointId p_id) const;

    // -------------------------------------------------------------------------
    //! @return The manager of the resources of @ref guards, or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceManager const* arbiter() const
    {
        return m_arbiter;
    }

    // -------------------------------------------------------------------------
    //! Guards a joint by a resource: a command to it is then checked with
    //! @ref ResourceManager::checkWrite. A joint of two actuators (the groups
    //! @c head and @c body) has two guards, whose resources overlap
    //! (@ref ResourceManager::overlap).
    //! @param p_id Joint id.
    //! @param p_resources Manager of the resource.
    //! @param p_resource Resource of the actuator driving the joint.
    // -------------------------------------------------------------------------
    void
    guard(JointId p_id, ResourceManager& p_resources, ResourceId p_resource);

    // -------------------------------------------------------------------------
    //! Opens these joints to a backend: a view on the arrays, which keep
    //! their place once the model is loaded.
    //! @param p_base The base that the backend reads and measures.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotIo openIo(BaseState& p_base);

    // -------------------------------------------------------------------------
    //! Checks that the current writer may command joint @p_id.
    // -------------------------------------------------------------------------
    void checkWrite(JointId p_id) const
    {
        if (m_arbiter != nullptr)
        {
            m_arbiter->checkWrite(m_guards[p_id], m_names[p_id]);
        }
    }

    // -------------------------------------------------------------------------
    //! Forgets which joints were measured: @ref holdMeasured then asks for a
    //! new measure of each one.
    // -------------------------------------------------------------------------
    void forgetMeasures() noexcept;

    // -------------------------------------------------------------------------
    //! Whether a measured position may become the target of a motor.
    // -------------------------------------------------------------------------
    enum class Placement : std::uint8_t
    {
        GOOD,    //!< Measured, a number, inside the limits.
        UNKNOWN, //!< Not measured, or not a number.
        OUTSIDE  //!< Outside its limits by more than 0.05 rad or 5 mm.
    };

    //! What @ref holdMeasured found.
    struct Measured
    {
        Placement placement = Placement::GOOD;
        JointId joint = NO_JOINT; //!< The one that is not good.
    };

    //! @return The words for the operator (@c RobotBackend::Health::why).
    [[nodiscard]] static char const* describe(Placement p_placement) noexcept;

    // -------------------------------------------------------------------------
    //! Makes every joint hold the position that was measured: the old targets
    //! are forgotten. For a real robot that starts or whose link is back: a
    //! person may have moved it. A released joint stays free, a wheel driven in
    //! speed gets the speed zero. What was measured stays, the speed included.
    //!
    //! The only way for a measure to become a target: it checks all the joints
    //! first, and changes nothing if one of them is not good. The runtime and
    //! the thread of the motors both use it. No allocation.
    // -------------------------------------------------------------------------
    [[nodiscard]] Measured holdMeasured() noexcept;

    // -------------------------------------------------------------------------
    //! Writes a measurement (see @ref RobotRuntime::measureJoint).
    //! @param p_id Joint id.
    //! @param p_position Measured position (rad or m).
    //! @param p_velocity Measured speed.
    // -------------------------------------------------------------------------
    void measure(JointId p_id, double p_position, double p_velocity)
    {
        m_positions[p_id] = p_position;
        m_velocities[p_id] = p_velocity;
    }

    // -------------------------------------------------------------------------
    //! Teleports a joint at rest: state, reference and command (reset).
    //! @param p_id Joint id.
    //! @param p_position New position (rad or m).
    // -------------------------------------------------------------------------
    void place(JointId p_id, double p_position);

    // -------------------------------------------------------------------------
    //! Makes a joint hold a position, at rest: reference and command. What is
    //! measured stays.
    //! @param p_id Joint id.
    //! @param p_position Position to hold (rad or m).
    // -------------------------------------------------------------------------
    void rest(JointId p_id, double p_position) noexcept;

    // -------------------------------------------------------------------------
    //! Stops a joint at a position as its mode wants: @ref rest, the speed zero
    //! for a wheel, nothing for a released joint.
    // -------------------------------------------------------------------------
    void stand(JointId p_id, double p_position) noexcept;

    // -------------------------------------------------------------------------
    //! @ref stand for every joint.
    //! @param p_positions One position per joint.
    // -------------------------------------------------------------------------
    void holdAt(std::span<double const> p_positions) noexcept;

    // -------------------------------------------------------------------------
    //! Sets the home position of joint @p_id to @p_position (rad or m).
    // -------------------------------------------------------------------------
    void setHome(JointId p_id, double p_position)
    {
        m_homes[p_id] = p_position;
    }

    // -------------------------------------------------------------------------
    //! Appends a joint to every array. The name is new (see @ref add).
    // -------------------------------------------------------------------------
    JointId
    append(std::string p_name, JointType p_type, Bounds const& p_bounds);

    // -------------------------------------------------------------------------
    //! Raises when a joint is already named @p_name.
    // -------------------------------------------------------------------------
    void refuseDuplicate(std::string const& p_name) const
    {
        if (find(p_name) != NO_JOINT)
        {
            raise<std::invalid_argument>("Duplicated joint '" + p_name + "'");
        }
    }

private:

    //! Effort that the planned accelerations of the tracked joints need on
    //! joint @p_id: its row of the mass matrix times those accelerations.
    [[nodiscard]] double feedforward(JointId p_id) const;

    //! A tracked joint whose reference is older than the time between its
    //! last two references (a move that ended in its zone, a cancelled
    //! player) brakes its reference to zero speed under its acceleration
    //! limit, instead of keeping a speed nobody gives any more.
    void brakeIfStale(JointId p_id, double p_dt);

    // Cold data:

    //! Number that its handles carry (see @ref JointHandle). A copy keeps
    //! it: the same joints, the same handles.
    std::uint32_t m_owner = nextOwner();

    //! Joint names.
    std::vector<std::string> m_names;
    //! Loop tuning.
    std::vector<JointGains> m_gains;
    //! Home positions.
    std::vector<double> m_homes;
    //! 1 for each joint held by @ref stop, until its next command.
    std::vector<std::uint8_t> m_stopped;
    //! 1 for each joint measured since @ref forgetMeasures.
    std::vector<std::uint8_t> m_measured;
    //! What to add to each encoder (@c RobotRuntime::setCalibration).
    std::vector<double> m_offsets;

    // Hot data, walked every physics step:

    //! Joint kinds.
    std::vector<JointType> m_types;
    //! Command modes.
    std::vector<JointMode> m_modes;
    //! Limits.
    std::vector<Bounds> m_bounds;
    //! Measured positions.
    std::vector<double> m_positions;
    //! Measured speeds.
    std::vector<double> m_velocities;
    //! Efforts of the last control.
    std::vector<double> m_efforts;
    //! Setpoints of the current mode.
    std::vector<double> m_targets;
    //! Rate-limited position references moving toward the targets.
    std::vector<double> m_references;
    //! Reference speeds of the track mode.
    std::vector<double> m_reference_velocities;
    //! Reference accelerations of the track mode (feedforward).
    std::vector<double> m_reference_accelerations;
    //! Time since the last @ref follow of each joint (s).
    std::vector<double> m_track_ages;
    //! Time between the last two @ref follow of each joint (s); zero until
    //! the second one.
    std::vector<double> m_track_periods;
    //! Mass matrix (joints x joints, row-major), written by the backend;
    //! zero when unknown: no feedforward.
    std::vector<double> m_mass_matrix;
    //! Gravity and Coriolis efforts, written by the backend; zero when it
    //! does not compensate.
    std::vector<double> m_biases;
    //! Why each motor is in fault, written by the backend; empty when it works.
    std::vector<char const*> m_faults;
    //! Resources guarding each joint.
    std::vector<std::vector<ResourceId>> m_guards;
    //! Manager of the guards, or null when no actuator guards a joint.
    ResourceManager const* m_arbiter = nullptr;
};

// ----------------------------------------------------------------------------
//! Names joint positions: an angle for a joint that turns, a length for a
//! joint that slides. To keep the answer of @c Robot::inverseKinematics as
//! a waypoint, or to give it to @c MoveJointsSkill.
//! @code
//! robotik::JointPosture const now = robotik::postureOf(joints, joints.positions());
//! @endcode
//! @param p_joints Joints of the robot the positions belong to.
//! @param p_positions One position per joint, indexed by @ref JointId (rad
//!   or m); extra values are ignored, a joint without a value is left out.
//! @return The named posture.
// ----------------------------------------------------------------------------
[[nodiscard]] JointPosture postureOf(JointSet const& p_joints,
                                     std::span<double const> p_positions);

} // namespace robotik
