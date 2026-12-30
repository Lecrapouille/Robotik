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
//! robotik::RevoluteLimits const l = joints.getLimits(elbow);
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
//! robotik::JointGains& g = joints.getGains(joints.require("joint1"));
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
//! home.angles["joint2"] = 0.3_rad;     // a joint that turns
//! home.lengths["finger"] = 0.02_m;     // a joint that slides
//! runtime.hold(home);
//! @endcode
// ****************************************************************************
struct JointPosture
{
    //! Joints that turn (revolute, continuous): name to angle.
    std::unordered_map<std::string, Radians> angles{};
    //! Joints that slide (prismatic): name to length.
    std::unordered_map<std::string, Length> lengths{};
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
//! robotik::JointSet& joints = robot.getJoints();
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
        moveTo(p_joint.id, p_position.value());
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
        return hasReached(p_joint.id, p_tolerance.value(), p_speed.value());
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
        spin(p_joint.id, p_velocity.value());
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
        push(p_joint.id, p_effort.value());
    }

    // -------------------------------------------------------------------------
    //! Follows a reference given at each step (track mode), for a move
    //! computed in advance (@ref MotionPlayer). The reference is used as
    //! given, with no rate limit: a profile computed under the limits is
    //! the profile the motor gets. Its speed and its acceleration enter
    //! the loop, so the error does not grow with the speed:
    //! effort = M qdd_ref + kp (position - measured) + kd (velocity -
    //! measured speed) + bias, where M is the mass matrix the backend
    //! measured (@ref getInertia) and bias the gravity compensation.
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
    //! @c Robot::inverseKinematics, or @ref getPositions kept earlier.
    //! @code
    //! if (auto const q = robot.inverseKinematics(robot.getTool(), goal))
    //!     robot.getJoints().moveTo(*q);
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
        return { p_id };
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
        return { p_id };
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
                          p_limits.effort.value() }) };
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
                          p_limits.effort.value() }) };
    }

    // -------------------------------------------------------------------------
    //! Runs the loop of every joint once: turns each command into an effort,
    //! clamped to the limit (see @ref getEfforts). The backend calls it at
    //! each physics step, before it moves the joints.
    //! @param p_dt Duration of the physics step.
    // -------------------------------------------------------------------------
    void control(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! @return Where the joint is now, as the encoder measured it.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] Position getPosition(JointHandle<Position> p_joint) const
    {
        return Position(m_positions[p_joint.id]);
    }

    // -------------------------------------------------------------------------
    //! @return How fast the joint moves now, as measured.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] VelocityOf<Position>
    getVelocity(JointHandle<Position> p_joint) const
    {
        return VelocityOf<Position>(m_velocities[p_joint.id]);
    }

    // -------------------------------------------------------------------------
    //! @return The torque or force that the last @ref control asked of the
    //!   motor.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] EffortOf<Position>
    getEffort(JointHandle<Position> p_joint) const
    {
        return EffortOf<Position>(m_efforts[p_joint.id]);
    }

    // -------------------------------------------------------------------------
    //! @return The position that the @c Home skill and a reset go back to.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] Position getHome(JointHandle<Position> p_joint) const
    {
        return Position(m_homes[p_joint.id]);
    }

    // -------------------------------------------------------------------------
    //! @return Joint limits from the robot model, with the joint units. Use
    //! them to limit a target before @ref moveTo.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] JointLimits<Position>
    getLimits(JointHandle<Position> p_joint) const
    {
        Bounds const& bounds = m_bounds[p_joint.id];
        return { Position(bounds.lower),
                 Position(bounds.upper),
                 VelocityOf<Position>(bounds.velocity),
                 AccelerationOf<Position>(bounds.acceleration),
                 JerkOf<Position>(bounds.jerk),
                 EffortOf<Position>(bounds.effort) };
    }

    // -------------------------------------------------------------------------
    //! @return Lowest and highest position of joint @p_id, in its unit (rad or
    //!   m); infinite for a wheel. For a loop over joints of both kinds: with
    //!   a typed handle, use @ref getLimits.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::pair<double, double> getRange(JointId p_id) const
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
        auto const [lower, upper] = getRange(p_id);
        if (p_position < lower - ROUNDING || p_position > upper + ROUNDING)
        {
            return std::nullopt;
        }
        return std::min(std::max(p_position, lower), upper);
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
        double const acceleration = p_acceleration.value();
        double const jerk = p_jerk.value();
        if (!(acceleration > 0.0) || !(jerk > 0.0))
        {
            raise<std::invalid_argument>("setRateLimits: the acceleration and "
                                        "the jerk of '" +
                                        m_names[p_joint.id] +
                                        "' must be positive");
        }
        Bounds& bounds = m_bounds[p_joint.id];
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
    [[nodiscard]] double getPosition(JointId p_id) const
    {
        return m_positions[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The measured speed of joint @p_id (rad/s or m/s).
    // -------------------------------------------------------------------------
    [[nodiscard]] double getVelocity(JointId p_id) const
    {
        return m_velocities[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The effort of joint @p_id at the last @ref control (N.m or N).
    // -------------------------------------------------------------------------
    [[nodiscard]] double getEffort(JointId p_id) const
    {
        return m_efforts[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The home position of joint @p_id (rad or m).
    // -------------------------------------------------------------------------
    [[nodiscard]] double getHome(JointId p_id) const
    {
        return m_homes[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The measured positions of all the joints, indexed by
    //!   @ref JointId: the start of an inverse kinematics search.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double const> getPositions() const
    {
        return m_positions;
    }

    // -------------------------------------------------------------------------
    //! @return The measured speeds of all the joints, indexed by
    //!   @ref JointId.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double const> getVelocities() const
    {
        return m_velocities;
    }

    // -------------------------------------------------------------------------
    //! @return The efforts of the last @ref control, indexed by
    //!   @ref JointId: what the backend applies to the motors.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<double const> getEfforts() const
    {
        return m_efforts;
    }

    // -------------------------------------------------------------------------
    //! @return The resources of the actuators that move joint @p_id: a skill
    //!   that holds one of them alone may command it. Empty: any writer may.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<ResourceId const> getGuards(JointId p_id) const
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
    //! @return Why the motor of joint @p_id is in fault, in words for the
    //!   operator ("too hot"); empty when it works (@ref RobotIo::measureFault).
    // -------------------------------------------------------------------------
    [[nodiscard]] char const* getFault(JointId p_id) const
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
    //! @return The manager of the resources of @ref getGuards, or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceManager const* getArbiter() const
    {
        return m_arbiter;
    }

    // -------------------------------------------------------------------------
    //! @return Joint name from the model file, for messages and saved files.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& getName(JointId p_id) const
    {
        return m_names[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The kind of joint @p_id: it gives the unit of its values.
    // -------------------------------------------------------------------------
    [[nodiscard]] JointType getType(JointId p_id) const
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
    [[nodiscard]] JointMode getMode(JointId p_id) const
    {
        return m_modes[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The last command of joint @p_id, in the unit of its
    //!   @ref getMode (a position, a speed or an effort; the reference
    //!   position in track mode).
    // -------------------------------------------------------------------------
    [[nodiscard]] double getTarget(JointId p_id) const
    {
        return m_targets[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The reference speed of joint @p_id in track mode; zero in
    //!   the other modes.
    // -------------------------------------------------------------------------
    [[nodiscard]] double getReferenceVelocity(JointId p_id) const
    {
        return m_modes[p_id] == JointMode::Track ? m_reference_velocities[p_id]
                                                 : 0.0;
    }

    // -------------------------------------------------------------------------
    //! @return The apparent inertia of joint @p_id (kg·m² or kg): the
    //!   diagonal term of the mass matrix the backend measured. The track
    //!   mode adds mass matrix × reference accelerations to its effort.
    //!   Zero when the backend does not know it.
    // -------------------------------------------------------------------------
    [[nodiscard]] double getInertia(JointId p_id) const
    {
        return m_mass_matrix[p_id * m_names.size() + p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The effort the backend measured to hold joint @p_id against
    //!   gravity, Coriolis and centrifugal effects (N·m or N); every joint
    //!   loop adds it. Zero when the backend does not compensate.
    // -------------------------------------------------------------------------
    [[nodiscard]] double getBias(JointId p_id) const
    {
        return m_biases[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return The reference acceleration of joint @p_id in track mode;
    //!   zero in the other modes.
    // -------------------------------------------------------------------------
    [[nodiscard]] double getReferenceAcceleration(JointId p_id) const
    {
        return m_modes[p_id] == JointMode::Track
                   ? m_reference_accelerations[p_id]
                   : 0.0;
    }

    // -------------------------------------------------------------------------
    //! @return The loop tuning of joint @p_id, writable: change it in place
    //!   before the first step (see @ref JointGains).
    // -------------------------------------------------------------------------
    [[nodiscard]] JointGains& getGains(JointId p_id)
    {
        return m_gains[p_id];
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

    //! Joint names.
    std::vector<std::string> m_names;
    //! Loop tuning.
    std::vector<JointGains> m_gains;
    //! Home positions.
    std::vector<double> m_homes;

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
//! robotik::JointPosture const now = robotik::postureOf(joints, joints.getPositions());
//! @endcode
//! @param p_joints Joints of the robot the positions belong to.
//! @param p_positions One position per joint, indexed by @ref JointId (rad
//!   or m); extra values are ignored, a joint without a value is left out.
//! @return The named posture.
// ----------------------------------------------------------------------------
[[nodiscard]] JointPosture postureOf(JointSet const& p_joints,
                                     std::span<double const> p_positions);

} // namespace robotik
